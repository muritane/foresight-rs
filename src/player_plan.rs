//! Bounded incremental space-time search. All physics are approximate.
use crate::{Point,terrain::{Cell,Terrain},timeline::{Evidence,Frame,Session},level::Kind};
use serde::{Serialize,Deserialize};
use std::collections::{BTreeMap,BinaryHeap};
use std::cmp::Reverse;
pub const DT:f64=0.1;
const SUB:usize=12;

#[derive(Clone,Copy,Debug,Serialize,Deserialize)]
#[serde(default,deny_unknown_fields)]
pub struct Physics{
    pub gravity:f32,pub acceleration:f32,pub air_acceleration:f32,pub brake:f32,
    pub max_run_speed:f32,pub jump_speed:f32,pub max_fall_speed:f32,pub wall_slide_speed:f32,
    pub wall_jump_speed:f32,pub half_width:f32,pub half_height:f32,pub step_height:f32,
    pub landing_limit:f32,pub switch_radius:f32,pub exit_radius:f32,
    pub drone_clearance:f32,pub mine_clearance:f32,pub uncertain_margin:f32,
    pub drone_contact:f32,pub mine_contact:f32,
}
impl Default for Physics{fn default()->Self{Self{gravity:1000.,acceleration:1200.,air_acceleration:550.,brake:1500.,
    max_run_speed:340.,jump_speed:480.,max_fall_speed:700.,wall_slide_speed:120.,wall_jump_speed:260.,
    half_width:8.,half_height:16.,step_height:5.,landing_limit:620.,switch_radius:24.,exit_radius:28.,drone_clearance:32.,mine_clearance:24.,uncertain_margin:12.,drone_contact:18.,mine_contact:8.}}}
impl Physics{
    pub fn load(path:&std::path::Path)->Result<Self,String>{
        let p=match std::fs::read_to_string(path){
            Ok(raw)=>serde_json::from_str::<Self>(raw.trim_start_matches('\u{feff}')).map_err(|e|e.to_string())?,
            Err(e) if e.kind()==std::io::ErrorKind::NotFound=>Self::default(),
            Err(e)=>return Err(e.to_string()),
        };
        p.validate()
    }
    pub fn validate(self)->Result<Self,String>{
        let p=self;
        let positive=[p.gravity,p.acceleration,p.air_acceleration,p.brake,p.max_run_speed,p.jump_speed,p.max_fall_speed,p.wall_slide_speed,p.wall_jump_speed,p.half_width,p.half_height,p.landing_limit,p.switch_radius,p.exit_radius,p.drone_clearance,p.mine_clearance,p.drone_contact,p.mine_contact];
        if positive.iter().any(|v|!v.is_finite()||*v<=0.||*v>10000.)||!p.step_height.is_finite()||!(0. ..=20.).contains(&p.step_height)
            ||p.half_width>40.||p.half_height>50.||p.max_run_speed>1000.||p.max_fall_speed>1500.||p.jump_speed>1500.||p.wall_jump_speed>1000.||p.drone_clearance>100.||p.mine_clearance>100.||p.drone_contact>100.||p.mine_contact>100.||p.drone_clearance<p.drone_contact||p.mine_clearance<p.mine_contact||!p.uncertain_margin.is_finite()||!(0. ..=100.).contains(&p.uncertain_margin){
            return Err("physics values outside supported bounds".into());
        }
        Ok(p)
    }
}
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum Risk{Clear,Conditional,Unknown}
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Move{Wait,Left,Right,Jump,JumpLeft,JumpRight}
impl Move{
    const ALL:[Self;6]=[Self::Wait,Self::Left,Self::Right,Self::Jump,Self::JumpLeft,Self::JumpRight];
    fn dir(self)->f32{match self{Self::Left|Self::JumpLeft=>-1.,Self::Right|Self::JumpRight=>1.,_=>0.}}
    fn jumps(self)->bool{matches!(self,Self::Jump|Self::JumpLeft|Self::JumpRight)}
    pub fn name(self)->&'static str{match self{Self::Wait=>"wait/brake",Self::Left=>"left",Self::Right=>"right",Self::Jump=>"jump",Self::JumpLeft=>"jump left",Self::JumpRight=>"jump right"}}
}
#[derive(Clone,Copy,Debug)]
pub struct State{pub p:Point,pub v:Point,pub grounded:bool,pub wall:i8,pub stage:u8,pub risk:Risk}
#[derive(Clone,Debug)]
pub struct Node{pub state:State,pub parent:usize,pub action:Move}
pub struct Layer{pub nodes:Vec<Node>,pub attempted:usize,pub rejected:usize,pub merged:usize,pub pruned:usize}
#[derive(Clone,Copy,Debug)]
pub struct Goals{pub switch:Point,pub exit:Point}
#[derive(Clone,Copy,PartialEq,Eq)]
pub(crate) enum Space{Free,Unknown,Solid}
pub(crate) fn space(t:&Terrain,p:Point,hw:f32,hh:f32)->Space{
    if !p.finite()||p.x-hw<0.||p.y-hh<0.||p.x+hw>=t.width as f32||p.y+hh>=t.height as f32{return Space::Solid;}
    let c=t.step as f32;
    let (x0,x1)=(((p.x-hw)/c).floor() as usize,((p.x+hw)/c).floor() as usize);
    let (y0,y1)=(((p.y-hh)/c).floor() as usize,((p.y+hh)/c).floor() as usize);
    let mut unknown=false;
    for y in y0..=y1{for x in x0..=x1{match t.cell(x,y){Cell::Solid=>return Space::Solid,Cell::Unknown=>unknown=true,Cell::Free=>{}}}}
    if unknown{Space::Unknown}else{Space::Free}
}
fn touch(t:&Terrain,p:Point,hw:f32,hh:f32,dx:f32,dy:f32)->bool{
    space(t,Point::new(p.x+dx,p.y+dy),hw,hh)==Space::Solid
}
fn toward(x:f32,target:f32,a:f32)->f32{x+(target-x).clamp(-a,a)}
fn lerp(a:Point,b:Point,f:f32)->Point{Point::new(a.x+(b.x-a.x)*f,a.y+(b.y-a.y)*f)}
fn relative_distance(a:Point,b:Point,c:Point,d:Point)->f32{
    let x=Point::new(a.x-c.x,a.y-c.y);let y=Point::new(b.x-d.x,b.y-d.y);
    let dx=y.x-x.x;let dy=y.y-x.y;let len=dx*dx+dy*dy;
    let f=if len>1e-8{(-(x.x*dx+x.y*dy)/len).clamp(0.,1.)}else{0.};
    (x.x+dx*f).hypot(x.y+dy*f)
}
fn contacts_goal(t:&Terrain,p:Point,goal:Point,radius:f32,s:f32)->bool{
    let distance=p.distance(goal);
    if distance>radius{return false;}
    if distance<=3.*s{return true;}
    let q=lerp(p,goal,(1.-3.*s/distance).clamp(0.,1.));
    !t.crosses_solid(p,q)
}
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum HazardKind{Drone,Mine}
#[derive(Clone,Copy,Debug)]
pub struct Zone{pub id:usize,pub kind:HazardKind,pub center:Point,pub contact:f32,pub clearance:f32,pub uncertain:bool}
#[derive(Clone,Copy,Debug)]
pub struct Block{pub id:usize,pub kind:HazardKind,pub center:Point,pub distance:f32,pub contact:f32}
#[derive(Clone,Copy)]
struct Hazard{zone:Zone,b:Point,hard:bool}
struct Hazards{moving:Vec<Hazard>,risk:Risk}
fn conditional(e:Evidence)->bool{!matches!(e,Evidence::Observed|Evidence::Forecast)}
/// All radii are world/display pixels at the effective capture scale.
pub fn zones(frame:&Frame,s:f32,p:Physics)->Vec<Zone>{
    let mut result=vec![];
    for u in &frame.units{if let Some(center)=u.position{
        let uncertain=conditional(u.evidence);
        result.push(Zone{id:u.id,kind:HazardKind::Drone,center,contact:p.drone_contact*s,
            clearance:(p.drone_clearance+if uncertain{p.uncertain_margin}else{0.})*s,uncertain});
    }}
    for o in &frame.objects{if o.kind==Kind::Mine&&!o.collected{
        result.push(Zone{id:o.id,kind:HazardKind::Mine,center:o.position,contact:p.mine_contact*s,clearance:p.mine_clearance*s,uncertain:false});
    }}
    result
}
fn hazards(a:&Frame,b:&Frame,s:f32,p:Physics)->Hazards{
    let mut moving=vec![];let mut risk=Risk::Clear;
    for z in zones(a,s,p){
        if z.kind==HazardKind::Mine{moving.push(Hazard{zone:z,b:z.center,hard:true});continue;}
        let next=b.units.iter().find(|u|u.id==z.id);
        let mut z=z;
        if let Some(q)=next.and_then(|u|u.position){
            z.uncertain|=next.is_some_and(|u|conditional(u.evidence));
            z.clearance=(p.drone_clearance+if z.uncertain{p.uncertain_margin}else{0.})*s;
            if z.uncertain{risk=risk.max(Risk::Conditional);}
            moving.push(Hazard{zone:z,b:q,hard:true});
        }else{
            risk=Risk::Unknown;z.uncertain=true;z.clearance=(p.drone_clearance+p.uncertain_margin)*s;
            moving.push(Hazard{zone:z,b:z.center,hard:false});
        }
    }
    // Newly visible or missing tracks are unknown across this interval.
    if a.units.iter().any(|u|u.position.is_none())||b.units.iter().any(|u|!a.units.iter().any(|v|v.id==u.id&&v.position.is_some())){
        risk=Risk::Unknown;
        for mut z in zones(b,s,p){if z.kind==HazardKind::Drone&&!a.units.iter().any(|v|v.id==z.id&&v.position.is_some()){
            z.uncertain=true;z.clearance=(p.drone_clearance+p.uncertain_margin)*s;
            moving.push(Hazard{zone:z,b:z.center,hard:false});
        }}
    }
    Hazards{moving,risk}
}
fn box_distance(p:Point,hw:f32,hh:f32)->f32{(p.x.abs()-hw).max(0.).hypot((p.y.abs()-hh).max(0.))}
/// Exact minimum distance of a relative line segment to a fixed AABB.
/// Slab intersection handles crossings; otherwise the closest pair has
/// a segment endpoint or a rectangle corner.
fn swept_box_distance(a:Point,b:Point,hw:f32,hh:f32)->f32{
    let mut lo=0f32;let mut hi=1f32;let mut hits=true;
    for (x,y,r) in [(a.x,b.x,hw),(a.y,b.y,hh)]{
        let d=y-x;
        if d.abs()<1e-7{if x.abs()>r{hits=false;break;}}
        else{let t0=(-r-x)/d;let t1=(r-x)/d;lo=lo.max(t0.min(t1));hi=hi.min(t0.max(t1));if lo>hi{hits=false;break;}}
    }
    if hits{return 0.;}
    let mut best=box_distance(a,hw,hh).min(box_distance(b,hw,hh));
    for x in [-hw,hw]{for y in [-hh,hh]{let q=Point::new(x,y);best=best.min(relative_distance(a,b,q,q));}}
    best
}
fn assess(h:&Hazards,a:Point,b:Point,f0:f32,f1:f32,hw:f32,hh:f32)->(Risk,Option<Block>){
    let mut risk=h.risk;
    for v in &h.moving{
        let z=v.zone;let c=lerp(z.center,v.b,f0);let d=lerp(z.center,v.b,f1);
        // Cheap broad phase; exact rounded-rectangle contact below.
        if relative_distance(a,b,c,d)>z.clearance+hw.hypot(hh){continue;}
        let dist=swept_box_distance(Point::new(a.x-c.x,a.y-c.y),Point::new(b.x-d.x,b.y-d.y),hw,hh);
        if dist<z.contact&&v.hard{return (risk,Some(Block{id:z.id,kind:z.kind,center:c,distance:dist,contact:z.contact}));}
        if dist<z.clearance{risk=risk.max(if v.hard{Risk::Conditional}else{Risk::Unknown});}
    }
    (risk,None)
}
fn check(h:&Hazards,a:Point,b:Point,f0:f32,f1:f32,hw:f32,hh:f32)->Option<Risk>{
    let (risk,block)=assess(h,a,b,f0,f1,hw,hh);
    block.is_none().then_some(risk)
}
/// Identical instantaneous contact/clearance geometry for occupancy probes.
pub struct PointField<'a>{terrain:Option<&'a Terrain>,hazards:Hazards,hw:f32,hh:f32}
impl<'a> PointField<'a>{
    pub fn new(frame:&Frame,terrain:Option<&'a Terrain>,s:f32,physics:Physics)->Self{
        Self{terrain,hazards:hazards(frame,frame,s,physics),hw:physics.half_width*s,hh:physics.half_height*s}
    }
    pub fn risk(&self,p:Point)->Option<Risk>{
        if !p.finite(){return Some(Risk::Unknown);}
        let base=match self.terrain.map(|t|space(t,p,self.hw,self.hh)){
            Some(Space::Solid)=>return None,Some(Space::Free)=>Risk::Clear,_=>Risk::Unknown,
        };
        check(&self.hazards,p,p,0.,0.,self.hw,self.hh).map(|r|r.max(base))
    }
}
pub fn point_risk(frame:&Frame,terrain:Option<&Terrain>,p:Point,s:f32,physics:Physics)->Option<Risk>{
    PointField::new(frame,terrain,s,physics).risk(p)
}
// Reverse coarse distance field; heuristic only, not a walkable path.
struct Guide{step:f32,cols:usize,rows:usize,dist:Vec<u32>}
impl Guide{
    fn new(t:&Terrain,goal:Point,s:f32)->Self{
        let step=(24.*s).max(t.width.max(t.height) as f32/160.).max(4.);
        let cols=(t.width as f32/step).ceil() as usize;let rows=(t.height as f32/step).ceil() as usize;
        let mut g=Self{step,cols,rows,dist:vec![u32::MAX;cols*rows]};
        let pos=|i:usize|Point::new(((i%cols) as f32+0.5)*step,((i/cols) as f32+0.5)*step);
        let cells:Vec<_>=(0..cols*rows).map(|i|t.at(pos(i))).collect();
        let seed=(0..cells.len()).filter(|&i|cells[i]!=Cell::Solid&&pos(i).distance(goal)<=step*2.5)
            .min_by(|&a,&b|pos(a).distance(goal).total_cmp(&pos(b).distance(goal)));
        if let Some(i)=seed{
            let mut queue=BinaryHeap::new();g.dist[i]=0;queue.push((Reverse(0u32),i));
            while let Some((Reverse(d),i))=queue.pop(){
                if d!=g.dist[i]{continue;}
                let (x,y)=(i%cols,i/cols);
                for (nx,ny) in [(x.checked_sub(1),Some(y)),(x.checked_add(1),Some(y)),(Some(x),y.checked_sub(1)),(Some(x),y.checked_add(1))]{
                    let (Some(nx),Some(ny))=(nx,ny)else{continue;};
                    if nx>=cols||ny>=rows{continue;}
                    let j=ny*cols+nx;
                    if cells[j]==Cell::Solid||t.crosses_solid(pos(i),pos(j)){continue;}
                    let nd=d+if cells[j]==Cell::Unknown{3}else{1};
                    if nd<g.dist[j]{g.dist[j]=nd;queue.push((Reverse(nd),j));}
                }
            }
        }
        g
    }
    fn at(&self,p:Point,goal:Point)->f32{
        let x=(p.x/self.step).max(0.) as usize;let y=(p.y/self.step).max(0.) as usize;
        if x<self.cols&&y<self.rows{let d=self.dist[y*self.cols+x];if d!=u32::MAX{return d as f32*self.step+p.distance(goal)*0.1;}}
        p.distance(goal)+self.step*12.
    }
}
type Key=(i32,i32,i32,i32,bool,i8,u8);
/// Detached completed candidate, independent of the search's retained layers.
/// Only one selected chain is stored. Time remains relative to its frozen anchor.
#[derive(Clone,Debug)]
pub struct Solution{
    pub nodes:Vec<Node>,
    pub traces:Vec<(Risk,Vec<Point>)>,
    pub scale:f32,pub physics:Physics,pub assumed_origin:bool,
    pub goals:Goals,
}
impl Solution{
    pub fn duration(&self)->f64{self.nodes.len().saturating_sub(1) as f64*DT}
    pub fn risk(&self)->Risk{self.nodes.last().map_or(Risk::Unknown,|n|n.state.risk)}
    pub fn pose(&self,t:f64)->Option<&Node>{
        if !t.is_finite()||t<0.||t>self.duration()+1e-6{return None;}
        self.nodes.get((t/DT).round() as usize)
    }
    pub fn action_at(&self,t:f64)->Option<Move>{
        if !t.is_finite()||t<0.||t>=self.duration()-1e-6{return None;}
        self.nodes.get(((t+1e-8)/DT).floor() as usize+1).map(|n|n.action)
    }
    pub fn switch_time(&self)->Option<f64>{
        self.nodes.iter().position(|n|n.state.stage>=1).map(|i|i as f64*DT)
    }
    /// Compress continuous holds, but keep repeated jump impulses separate.
    pub fn actions(&self)->Vec<(f64,f64,Move)>{
        let mut result:Vec<(f64,f64,Move)>=vec![];
        for (i,n) in self.nodes.iter().enumerate().skip(1){
            let start=(i-1) as f64*DT;let end=i as f64*DT;
            if let Some(last)=result.last_mut(){if last.2==n.action&&!n.action.jumps(){last.1=end;continue;}}
            result.push((start,end,n.action));
        }
        result
    }
}

pub struct Planner{
    pub layers:Vec<Layer>,pub goals:Option<Goals>,pub origin:Point,pub assumed_origin:bool,
    pub completion:Option<(usize,usize)>,pub stopped:bool,pub initial_block:Option<Block>,
    pub physics:Physics,pub scale:f32,pub search:crate::model_config::Search,
    terrain:Terrain,hazards:Vec<Hazards>,
    switch_guide:Option<Guide>,exit_guide:Option<Guide>,
    pending:BTreeMap<Key,Node>,cursor:usize,attempted:usize,rejected:usize,
    // Only the currently inspected route retains detailed samples.
    trace_cache:std::cell::RefCell<Option<((usize,usize),Vec<(Risk,Vec<Point>)>)>>,
}
impl Planner{
    pub fn new(session:&Session,terrain:&Terrain,origin:Point,velocity:Point,scale:f32,physics:Physics,assumed_origin:bool)->Result<Self,String>{
        Self::with_search(session,terrain,origin,velocity,scale,physics,assumed_origin,crate::model_config::Search::default())
    }
    pub fn with_search(session:&Session,terrain:&Terrain,origin:Point,velocity:Point,scale:f32,physics:Physics,assumed_origin:bool,search:crate::model_config::Search)->Result<Self,String>{
        let physics=physics.validate()?;let search=search.validate()?;
        if !origin.finite()||!velocity.finite()||!scale.is_finite()||scale<=0.{return Err("invalid player origin or scale".into());}
        let anchor=session.anchor_frame().ok_or("no anchor frame")?;
        let hw=physics.half_width*scale;let hh=physics.half_height*scale;
        let mut p=origin;
        if space(terrain,p,hw,hh)==Space::Solid{
            p=(1..=(8.*scale).ceil().max(1.) as usize).map(|i|Point::new(origin.x,origin.y-i as f32))
                .find(|&q|space(terrain,q,hw,hh)!=Space::Solid).ok_or("player body intersects solid terrain; seed center again")?;
        }
        let switches:Vec<_>=anchor.objects.iter().filter(|o|o.kind==Kind::Switch).collect();
        let exits:Vec<_>=anchor.objects.iter().filter(|o|o.kind==Kind::Door).collect();
        let goals=if switches.len()==1&&exits.len()==1{Some(Goals{switch:switches[0].position,exit:exits[0].position})}else{None};
        let switch_guide=goals.map(|g|Guide::new(terrain,g.switch,scale));
        let exit_guide=goals.map(|g|Guide::new(terrain,g.exit,scale));
        let mut hz=Vec::new();let mut prev=anchor;
        for f in session.future_frames().iter().take(search.horizon_seconds as usize*10){hz.push(hazards(prev,f,scale,physics));prev=f;}
        let grounded=touch(terrain,p,hw,hh,0.,(4.*scale).max(terrain.step as f32));
        let mut v=Point::new(velocity.x.clamp(-physics.max_run_speed*scale,physics.max_run_speed*scale),
            velocity.y.clamp(-physics.jump_speed*scale,physics.max_fall_speed*scale));
        if grounded&&v.y>0.{v.y=0.;}
        let mut risk=if assumed_origin||space(terrain,p,hw,hh)==Space::Unknown{Risk::Unknown}else{Risk::Clear};
        let init=hazards(anchor,anchor,scale,physics);
        let (initial_risk,initial_block)=assess(&init,p,p,0.,0.,hw,hh);
        risk=risk.max(initial_risk);
        let stage=if goals.is_some_and(|g|contacts_goal(terrain,p,g.switch,physics.switch_radius*scale,scale)){1}else{0};
        let root=Node{state:State{p,v,grounded,wall:0,stage,risk},parent:0,action:Move::Wait};
        Ok(Self{layers:vec![Layer{nodes:vec![root],attempted:0,rejected:0,merged:0,pruned:0}],goals,origin:p,assumed_origin,completion:None,stopped:initial_block.is_some(),initial_block,
            terrain:terrain.clone(),physics,scale,search,hazards:hz,switch_guide,exit_guide,pending:BTreeMap::new(),cursor:0,attempted:0,rejected:0,trace_cache:std::cell::RefCell::new(None)})
    }
    pub fn latest(&self)->f64{(self.layers.len()-1) as f64*DT}
    pub fn horizon(&self)->f64{self.hazards.len() as f64*DT}
    pub fn done(&self)->bool{self.stopped||(self.search.stop_on_goal&&self.completion.is_some())||self.layers.len()>self.hazards.len()}
    pub fn status(&self)->&'static str{
        if self.initial_block.is_some(){"root blocked"}
        else if self.search.stop_on_goal&&self.completion.is_some(){"exit reached (model)"}
        else if self.stopped{"no retained successor"}
        else if self.layers.len()>self.hazards.len(){"time limit reached"}
        else{"expanding"}
    }
    pub fn retained_states(&self)->usize{self.layers.iter().map(|l|l.nodes.len()).sum()}
    pub fn state_buffer_bytes(&self)->usize{self.layers.iter().map(|l|l.nodes.capacity()*std::mem::size_of::<Node>()).sum()}
    /// Keep the capture/UI responsive while permitting multiple cheap layers
    /// per render. Check the soft wall-time budget between small batches.
    pub fn advance_frame(&mut self){
        let start=std::time::Instant::now();let mut remaining=self.search.parent_budget;
        while remaining>0&&!self.done(){
            let n=remaining.min(8);self.advance(n);remaining-=n;
            if start.elapsed()>=std::time::Duration::from_millis(self.search.work_ms as u64){break;}
        }
    }
    pub fn layer(&self,time:f64)->Option<&Layer>{if time< -1e-6{return None;}self.layers.get((time.max(0.)/DT).round() as usize)}
    fn key(&self,q:State)->Key{
        let s=self.scale;let pos=(self.search.position_resolution*s).max(1.);let vel=(self.search.velocity_resolution*s).max(1.);
        ((q.p.x/pos).round() as i32,(q.p.y/pos).round() as i32,(q.v.x/vel).round() as i32,(q.v.y/vel).round() as i32,q.grounded,q.wall,q.stage)
    }
    fn score(&self,q:State)->f32{
        let penalty=match q.risk{Risk::Clear=>0.,Risk::Conditional=>35.,Risk::Unknown=>100.}*self.scale;
        let Some(g)=self.goals else{return penalty;};
        let d=match q.stage{
            2=>-10000.*self.scale,
            1=>self.exit_guide.as_ref().map_or(q.p.distance(g.exit),|m|m.at(q.p,g.exit)),
            _=>self.switch_guide.as_ref().map_or(q.p.distance(g.switch),|m|m.at(q.p,g.switch))
                +self.exit_guide.as_ref().map_or(g.switch.distance(g.exit),|m|m.at(g.switch,g.exit))+30.*self.scale,
        };
        penalty+d
    }
    fn simulate(&self,mut q:State,m:Move,k:usize,mut trace:Option<&mut Vec<Point>>)->Option<State>{
        if q.stage==2{return None;}
        let t=&self.terrain;let p=self.physics;let s=self.scale;let dt=DT as f32/SUB as f32;
        let hw=p.half_width*s;let hh=p.half_height*s;let h=self.hazards.get(k)?;
        let dir=m.dir();
        if m.jumps(){
            if q.grounded{q.v.y= -p.jump_speed*s;q.grounded=false;}
            else if q.wall!=0{q.v.y= -p.jump_speed*s;q.v.x= -(q.wall as f32)*p.wall_jump_speed*s;}
            else{return None;}
        }
        if let Some(t)=trace.as_deref_mut(){t.push(q.p);}q.risk=q.risk.max(h.risk);
        for i in 0..SUB{
            let a=q.p;
            let accel=if dir==0.{if q.grounded{p.brake}else{p.air_acceleration*0.25}}else if q.grounded{p.acceleration}else{p.air_acceleration};
            q.v.x=toward(q.v.x,dir*p.max_run_speed*s,accel*s*dt);
            q.v.y=(q.v.y+p.gravity*s*dt).min(p.max_fall_speed*s);
            q.wall=0;
            let probe=(2.*s).max(0.5);let dx=q.v.x*dt;
            let nx=(dx.abs()/probe).ceil().max(1.) as usize;
            for _ in 0..nx{
                let target=Point::new(q.p.x+dx/nx as f32,q.p.y);
                if space(t,target,hw,hh)==Space::Solid{
                    let mut stepped=false;
                    if q.grounded&&p.step_height>0.{
                        for j in 1..=(p.step_height*s).ceil().max(1.) as usize{
                            let up=Point::new(q.p.x,q.p.y-j as f32);let over=Point::new(target.x,up.y);
                            if space(t,up,hw,hh)==Space::Solid{break;}
                            if space(t,over,hw,hh)!=Space::Solid{
                                let f=i as f32/SUB as f32;
                                q.risk=q.risk.max(check(h,q.p,up,f,f,hw,hh)?).max(check(h,up,over,f,f,hw,hh)?);
                                if space(t,up,hw,hh)==Space::Unknown{q.risk=Risk::Unknown;}
                                q.p=over;stepped=true;break;
                            }
                        }
                    }
                    if !stepped{q.wall=if dx>0.{1}else{-1};q.v.x=0.;break;}
                }else{q.p=target;}
                if space(t,q.p,hw,hh)==Space::Unknown{q.risk=Risk::Unknown;}
            }
            if q.wall==0&&dir!=0.&&touch(t,q.p,hw,hh,dir*probe,0.){q.wall=dir as i8;}
            if q.wall!=0&&q.v.y>0.&&dir==q.wall as f32{q.v.y=q.v.y.min(p.wall_slide_speed*s);}
            let mid=q.p;
            let dy=q.v.y*dt;let ny=(dy.abs()/probe).ceil().max(1.) as usize;
            q.grounded=false;
            for _ in 0..ny{
                let target=Point::new(q.p.x,q.p.y+dy/ny as f32);
                if space(t,target,hw,hh)==Space::Solid{
                    if dy>0.{if q.v.y>p.landing_limit*s{return None;}q.grounded=true;}
                    q.v.y=0.;break;
                }
                q.p=target;
                if space(t,q.p,hw,hh)==Space::Unknown{q.risk=Risk::Unknown;}
            }
            if q.v.y>=0.&&touch(t,q.p,hw,hh,0.,probe){q.grounded=true;}
            let f0=i as f32/SUB as f32;let f1=(i+1) as f32/SUB as f32;
            q.risk=q.risk.max(check(h,a,mid,f0,f1,hw,hh)?).max(check(h,mid,q.p,f0,f1,hw,hh)?);
            if space(t,q.p,hw,hh)==Space::Unknown{q.risk=Risk::Unknown;}
            if let Some(g)=self.goals{
                if q.stage==0&&contacts_goal(t,q.p,g.switch,p.switch_radius*s,s){q.stage=1;}
                if q.stage==1&&contacts_goal(t,q.p,g.exit,p.exit_radius*s,s){q.stage=2;}
            }
            if let Some(t)=trace.as_deref_mut(){t.push(q.p);}
            if q.stage==2{break;}
        }
        Some(q)
    }
    // Budgeted expansion; previous layers and parent links remain immutable.
    pub fn advance(&mut self,budget:usize){
        if self.done(){return;}
        let k=self.layers.len()-1;
        let end=(self.cursor+budget.max(1)).min(self.layers[k].nodes.len());
        while self.cursor<end{
            let parent=self.cursor;self.cursor+=1;
            let state=self.layers[k].nodes[parent].state;
            for action in Move::ALL{
                self.attempted+=1;
                if let Some(state)=self.simulate(state,action,k,None){
                    let key=self.key(state);let n=Node{state,parent,action};
                    let replace=self.pending.get(&key).is_none_or(|old|
                        n.state.risk<old.state.risk||(n.state.risk==old.state.risk&&self.score(n.state)<self.score(old.state)));
                    if replace{self.pending.insert(key,n);}
                }else{self.rejected+=1;}
            }
        }
        if self.cursor<self.layers[k].nodes.len(){return;}
        let mut candidates:Vec<_>=std::mem::take(&mut self.pending).into_values().collect();
        if candidates.is_empty(){self.stopped=true;return;}
        let distinct=candidates.len();
        candidates.sort_by(|a,b|self.score(a.state).total_cmp(&self.score(b.state)));
        let mut counts=BTreeMap::new();let mut chosen=vec![];let mut reserve=vec![];
        for n in candidates{
            let q=n.state;let bucket=((q.p.x/(self.search.diversity_cell*self.scale)).floor() as i32,(q.p.y/(self.search.diversity_cell*self.scale)).floor() as i32,q.stage);
            let count=counts.entry(bucket).or_insert(0usize);
            if *count<self.search.per_cell&&chosen.len()<self.search.beam_width{*count+=1;chosen.push(n);}else{reserve.push(n);}
        }
        let remaining=self.search.beam_width-chosen.len();chosen.extend(reserve.into_iter().take(remaining));
        let layer=self.layers.len();
        if let Some((i,n))=chosen.iter().enumerate().filter(|(_,n)|n.state.stage==2).min_by_key(|(_,n)|n.state.risk){
            if self.completion.is_none_or(|(l,j)|n.state.risk<self.layers[l].nodes[j].state.risk){self.completion=Some((layer,i));}
        }
        let pruned=distinct-chosen.len();let merged=self.attempted.saturating_sub(self.rejected).saturating_sub(distinct);
        self.layers.push(Layer{nodes:chosen,attempted:self.attempted,rejected:self.rejected,merged,pruned});self.cursor=0;self.attempted=0;self.rejected=0;
    }
    pub fn best(&self,time:f64)->Option<(usize,usize)>{
        if time<0.{return None;}
        let k=(time/DT).round() as usize;let l=self.layers.get(k)?;
        if let Some((c,i))=self.completion{if c<=k{return Some((c,i));}}
        let i=l.nodes.iter().enumerate().min_by(|(_,a),(_,b)|self.score(a.state).total_cmp(&self.score(b.state))).map(|(i,_)|i)?;
        Some((k,i))
    }
    pub fn path(&self,mut k:usize,mut i:usize)->Vec<&Node>{
        let mut result=vec![];
        loop{let Some(n)=self.layers.get(k).and_then(|l|l.nodes.get(i))else{break;};
            result.push(n);if k==0{break;}i=n.parent;k-=1;}
        result.reverse();result
    }
    /// Replay only the inspected parent chain using the frozen model. The
    /// retained graph has no per-edge heap allocations or physics samples.
    pub fn path_trace(&self,k:usize,i:usize)->std::cell::Ref<'_,Vec<(Risk,Vec<Point>)>>{
        let needs=self.trace_cache.borrow().as_ref().is_none_or(|(key,_)|*key!=(k,i));
        if needs{
            let path=self.path(k,i);let mut traces=Vec::with_capacity(path.len().saturating_sub(1));
            for (step,pair) in path.windows(2).enumerate(){
                let mut trace=Vec::with_capacity(SUB+1);
                if self.simulate(pair[0].state,pair[1].action,step,Some(&mut trace)).is_some(){
                    // Simplification is display-only, never used for collision checks.
                    traces.push((pair[1].state.risk,crate::patrol::simplify(&trace,0.5*self.scale)));
                }
            }
            *self.trace_cache.borrow_mut()=Some(((k,i),traces));
        }
        std::cell::Ref::map(self.trace_cache.borrow(),|v|&v.as_ref().unwrap().1)
    }
    pub fn solution(&self)->Option<Solution>{
        let (k,i)=self.completion?;let goals=self.goals?;
        let nodes:Vec<Node>=self.path(k,i).into_iter().cloned().collect();
        if nodes.len()!=k+1||nodes.last()?.state.stage!=2{return None;}
        let traces=self.path_trace(k,i).clone();
        if traces.len()!=k{return None;}
        Some(Solution{nodes,traces,scale:self.scale,physics:self.physics,assumed_origin:self.assumed_origin,goals})
    }
    pub fn terminal_rejections(&self)->Option<usize>{(self.stopped&&self.initial_block.is_none()).then_some(self.rejected)}
    pub fn at_probe(&self,p:Point)->Vec<Option<Risk>>{
        if self.initial_block.is_some(){return vec![None;self.layers.len()];}
        self.layers.iter().map(|l|l.nodes.iter().filter(|n|n.state.p.distance(p)<=self.search.probe_radius*self.scale)
            .map(|n|n.state.risk).min()).collect()
    }
}
#[cfg(test)]mod tests{
    use super::*;
    use crate::{level::{Level,Phase,StaticObject},timeline::History};
    fn floor()->Terrain{
        let mut t=Terrain::new(420,220,4);let mut rgb=vec![];
        for y in 0..220{for _ in 0..420{rgb.extend_from_slice(if y>=180{&[121,120,136]}else{&[203,201,209]});}}
        t.observe(&rgb);t.observe(&rgb);t
    }
    fn level()->Level{
        let mut l=Level::default();l.locked=true;l.phase=Phase::Running;l.ninja=Some(Point::new(80.,160.));l
    }
    #[test]fn cached_layers_branch_and_reach_switch_then_exit(){
        let t=floor();let mut l=level();
        l.statics.push(StaticObject{id:1,kind:Kind::Switch,position:Point::new(160.,160.),collected:false,missing:0});
        l.statics.push(StaticObject{id:2,kind:Kind::Door,position:Point::new(80.,160.),collected:false,missing:0});
        let s=History::default().freeze(&l,0.,Some(&t)).unwrap();
        let mut p=Planner::new(&s,&t,l.ninja.unwrap(),Point::default(),1.,Physics::default(),false).unwrap();
        for _ in 0..35{p.advance(192);if p.completion.is_some(){break;}}
        assert!(p.layers[1].nodes.len()>2);
        let (k,i)=p.completion.expect("round trip");
        let end=p.layers.len();p.advance(192);assert_eq!(p.layers.len(),end);
        let path=p.path(k,i);
        assert!(path.iter().any(|n|n.state.stage==1));assert_eq!(path.last().unwrap().state.stage,2);
        assert_eq!(p.layers[0].nodes[0].state.p,l.ninja.unwrap());
        assert!(p.done());assert_eq!(p.status(),"exit reached (model)");
        let solved=p.solution().expect("detached completed route");
        assert_eq!(solved.nodes.len(),k+1);assert_eq!(solved.duration(),k as f64*DT);
        assert!(solved.switch_time().unwrap()<=solved.duration());
        assert!(solved.action_at(0.).is_some());assert!(solved.action_at(solved.duration()).is_none());
        assert_eq!(solved.pose(solved.duration()).unwrap().state.stage,2);
        let traces=p.path_trace(k,i);assert_eq!(traces.len(),k);
        assert!(traces.last().unwrap().1.last().unwrap().distance(path.last().unwrap().state.p)<0.01);
    }
    #[test]fn search_runs_beyond_five_seconds_without_goal(){
        let t=floor();let l=level();
        let s=History::default().freeze_for(&l,0.,Some(&t),1.,60.).unwrap();
        let search=crate::model_config::Search{beam_width:8,horizon_seconds:6,..Default::default()};
        let mut p=Planner::with_search(&s,&t,l.ninja.unwrap(),Point::default(),1.,Physics::default(),false,search).unwrap();
        for _ in 0..65{p.advance(8);}
        assert!(p.solution().is_none());
        assert_eq!(p.latest(),6.);assert!(p.done());assert_eq!(p.status(),"time limit reached");
        assert!(p.retained_states()<=1+60*8);assert!(p.layer(5.5).is_some());
    }
    #[test]fn unknown_hazard_and_swept_crossing(){
        let a=Frame{time:0.,phase:Phase::Running,units:vec![crate::timeline::UnitState{id:1,position:None,evidence:Evidence::Unknown}],objects:vec![],ninja:None};
        assert_eq!(hazards(&a,&a,1.,Physics::default()).risk,Risk::Unknown);
        assert!(relative_distance(Point::new(0.,0.),Point::new(100.,0.),Point::new(100.,0.),Point::new(0.,0.))<0.01);
    }
    #[test]fn clearance_is_soft_contact_is_hard(){
        let t=floor();let mut l=level();
        let mut d=crate::level::Drone::new(1,Point::new(115.,160.));d.visible=true;l.drones.push(d);
        let s=History::default().freeze(&l,0.,Some(&t)).unwrap();
        let mut p=Planner::new(&s,&t,l.ninja.unwrap(),Point::default(),1.,Physics::default(),false).unwrap();
        assert!(p.initial_block.is_none());assert_eq!(p.layers[0].nodes[0].state.risk,Risk::Conditional);
        p.advance(192);assert!(p.layers.len()>1);
        l.drones[0].position=Point::new(100.,160.);
        let s=History::default().freeze(&l,0.,Some(&t)).unwrap();
        let p=Planner::new(&s,&t,l.ninja.unwrap(),Point::default(),1.,Physics::default(),false).unwrap();
        assert_eq!(p.initial_block.unwrap().id,1);assert!(p.done());
    }
    #[test]fn configured_contact_and_clearance_match_point_field(){
        let t=floor();let mut l=level();
        let mut d=crate::level::Drone::new(1,Point::new(100.,160.));d.visible=true;l.drones.push(d);
        let s=History::default().freeze(&l,0.,Some(&t)).unwrap();
        let frame=s.anchor_frame().unwrap();let origin=l.ninja.unwrap();
        assert_eq!(point_risk(frame,Some(&t),origin,1.,Physics::default()),None);
        let physics=Physics{drone_contact:10.,drone_clearance:20.,..Physics::default()};
        assert_eq!(point_risk(frame,Some(&t),origin,1.,physics),Some(Risk::Conditional));
        let p=Planner::new(&s,&t,origin,Point::default(),1.,physics,false).unwrap();
        assert!(p.initial_block.is_none());
        assert_eq!(p.layers[0].nodes[0].state.risk,Risk::Conditional);
    }
    #[test]fn exact_aabb_distance_and_crossing(){
        assert_eq!(swept_box_distance(Point::new(35.,0.),Point::new(35.,0.),8.,16.),27.);
        assert_eq!(swept_box_distance(Point::new(-40.,0.),Point::new(40.,0.),8.,16.),0.);
        assert!((swept_box_distance(Point::new(18.,26.),Point::new(18.,26.),8.,16.)-10f32.hypot(10.)).abs()<0.001);
    }
    #[test]fn jump_and_terrain(){
        let t=floor();let l=level();let s=History::default().freeze(&l,0.,Some(&t)).unwrap();
        let mut p=Planner::new(&s,&t,l.ninja.unwrap(),Point::default(),1.,Physics::default(),false).unwrap();
        for _ in 0..4{p.advance(192);}
        assert!(p.layers.iter().flat_map(|l|&l.nodes).any(|n|n.state.p.y<130.));
        assert!(p.layers.iter().flat_map(|l|&l.nodes).all(|n|space(&t,n.state.p,8.,16.)!=Space::Solid));
    }
}
