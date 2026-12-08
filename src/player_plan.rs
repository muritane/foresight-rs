//! Bounded incremental space-time search. All physics are approximate.
use crate::{Point,terrain::{Cell,Terrain},timeline::{Evidence,Frame,Session},level::Kind};
use serde::{Serialize,Deserialize};
use std::collections::{BTreeMap,BinaryHeap};
use std::cmp::Reverse;
pub const DT:f64=0.1;
const SUB:usize=12;
const BEAM:usize=192;
#[derive(Clone,Copy,Debug,Serialize,Deserialize)]
#[serde(default,deny_unknown_fields)]
pub struct Physics{
    pub gravity:f32,pub acceleration:f32,pub air_acceleration:f32,pub brake:f32,
    pub max_run_speed:f32,pub jump_speed:f32,pub max_fall_speed:f32,pub wall_slide_speed:f32,
    pub wall_jump_speed:f32,pub half_width:f32,pub half_height:f32,pub step_height:f32,
    pub landing_limit:f32,pub switch_radius:f32,pub exit_radius:f32,
    pub drone_clearance:f32,pub mine_clearance:f32,pub uncertain_margin:f32,
}
impl Default for Physics{fn default()->Self{Self{gravity:1000.,acceleration:1200.,air_acceleration:550.,brake:1500.,
    max_run_speed:340.,jump_speed:480.,max_fall_speed:700.,wall_slide_speed:120.,wall_jump_speed:260.,
    half_width:8.,half_height:16.,step_height:5.,landing_limit:620.,switch_radius:24.,exit_radius:28.,drone_clearance:32.,mine_clearance:24.,uncertain_margin:12.}}}
impl Physics{
    pub fn load(path:&std::path::Path)->Result<Self,String>{
        let p=match std::fs::read_to_string(path){
            Ok(raw)=>serde_json::from_str::<Self>(raw.trim_start_matches('\u{feff}')).map_err(|e|e.to_string())?,
            Err(e) if e.kind()==std::io::ErrorKind::NotFound=>Self::default(),
            Err(e)=>return Err(e.to_string()),
        };
        let positive=[p.gravity,p.acceleration,p.air_acceleration,p.brake,p.max_run_speed,p.jump_speed,p.max_fall_speed,p.wall_slide_speed,p.wall_jump_speed,p.half_width,p.half_height,p.landing_limit,p.switch_radius,p.exit_radius,p.drone_clearance,p.mine_clearance];
        if positive.iter().any(|v|!v.is_finite()||*v<=0.||*v>10000.)||!p.step_height.is_finite()||!(0. ..=20.).contains(&p.step_height)
            ||p.half_width>40.||p.half_height>50.||p.max_run_speed>1000.||p.max_fall_speed>1500.||p.jump_speed>1500.||p.wall_jump_speed>1000.||p.drone_clearance>100.||p.mine_clearance>100.||!p.uncertain_margin.is_finite()||!(0. ..=100.).contains(&p.uncertain_margin){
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
pub struct Node{pub state:State,pub parent:usize,pub action:Move,pub trace:Vec<Point>}
pub struct Layer{pub nodes:Vec<Node>}
#[derive(Clone,Copy,Debug)]
pub struct Goals{pub switch:Point,pub exit:Point}
#[derive(Clone,Copy,PartialEq,Eq)]
enum Space{Free,Unknown,Solid}
fn space(t:&Terrain,p:Point,hw:f32,hh:f32)->Space{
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
struct Hazard{a:Point,b:Point,r:f32}
struct Hazards{moving:Vec<Hazard>,risk:Risk}
fn hazards(a:&Frame,b:&Frame,s:f32,player:f32,physics:Physics)->Hazards{
    let mut moving=vec![];let mut risk=Risk::Clear;
    for u in &a.units{
        let next=b.units.iter().find(|v|v.id==u.id);
        let q=next.and_then(|v|v.position);
        let provisional=|e:Evidence|!matches!(e,Evidence::Observed|Evidence::Forecast);
        match (u.position,q){
            (Some(p),Some(q))=>{
                let conditional=provisional(u.evidence)||next.is_some_and(|v|provisional(v.evidence));
                if conditional{risk=risk.max(Risk::Conditional);}
                moving.push(Hazard{a:p,b:q,r:physics.drone_clearance*s+player+if conditional{physics.uncertain_margin*s}else{0.}});
            }
            (p,q)=>{risk=Risk::Unknown;if let Some(p)=p.or(q){moving.push(Hazard{a:p,b:p,r:(physics.drone_clearance+physics.uncertain_margin)*s+player});}}
        }
    }
    if b.units.iter().any(|u|!a.units.iter().any(|v|v.id==u.id)){risk=Risk::Unknown;}
    Hazards{moving,risk}
}
fn intersects(h:&Hazards,mines:&[Point],a:Point,b:Point,f0:f32,f1:f32,mine_radius:f32)->bool{
    mines.iter().any(|&p|relative_distance(a,b,p,p)<mine_radius)||
    h.moving.iter().any(|v|relative_distance(a,b,lerp(v.a,v.b,f0),lerp(v.a,v.b,f1))<v.r)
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
pub struct Planner{
    pub layers:Vec<Layer>,pub goals:Option<Goals>,pub origin:Point,pub assumed_origin:bool,
    pub completion:Option<(usize,usize)>,pub stopped:bool,
    terrain:Terrain,physics:Physics,scale:f32,hazards:Vec<Hazards>,mines:Vec<Point>,
    switch_guide:Option<Guide>,exit_guide:Option<Guide>,
    pending:BTreeMap<Key,Node>,cursor:usize,
}
impl Planner{
    pub fn new(session:&Session,terrain:&Terrain,origin:Point,velocity:Point,scale:f32,physics:Physics,assumed_origin:bool)->Result<Self,String>{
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
        let mines=anchor.objects.iter().filter(|o|o.kind==Kind::Mine&&!o.collected).map(|o|o.position).collect::<Vec<_>>();
        let mut hz=Vec::new();let mut prev=anchor;
        for f in session.future_frames(){hz.push(hazards(prev,f,scale,hw.max(hh),physics));prev=f;}
        let grounded=touch(terrain,p,hw,hh,0.,(4.*scale).max(terrain.step as f32));
        let mut v=Point::new(velocity.x.clamp(-physics.max_run_speed*scale,physics.max_run_speed*scale),
            velocity.y.clamp(-physics.jump_speed*scale,physics.max_fall_speed*scale));
        if grounded&&v.y>0.{v.y=0.;}
        let mut risk=if assumed_origin||space(terrain,p,hw,hh)==Space::Unknown{Risk::Unknown}else{Risk::Clear};
        let init=hazards(anchor,anchor,scale,hw.max(hh),physics);
        if intersects(&init,&mines,p,p,0.,0.,physics.mine_clearance*scale+hw.max(hh)){return Err("player starts inside modeled hazard clearance".into());}
        risk=risk.max(init.risk);
        let stage=if goals.is_some_and(|g|contacts_goal(terrain,p,g.switch,physics.switch_radius*scale,scale)){1}else{0};
        let root=Node{state:State{p,v,grounded,wall:0,stage,risk},parent:0,action:Move::Wait,trace:vec![p]};
        Ok(Self{layers:vec![Layer{nodes:vec![root]}],goals,origin:p,assumed_origin,completion:None,stopped:false,
            terrain:terrain.clone(),physics,scale,hazards:hz,mines,switch_guide,exit_guide,pending:BTreeMap::new(),cursor:0})
    }
    pub fn latest(&self)->f64{(self.layers.len()-1) as f64*DT}
    pub fn done(&self)->bool{self.stopped||self.layers.len()>self.hazards.len()}
    pub fn layer(&self,time:f64)->Option<&Layer>{if time< -1e-6{return None;}self.layers.get((time.max(0.)/DT).round() as usize)}
    fn key(&self,q:State)->Key{
        let s=self.scale;let pos=(8.*s).max(1.);let vel=(45.*s).max(1.);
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
    fn simulate(&self,mut q:State,m:Move,k:usize)->Option<(State,Vec<Point>)>{
        if q.stage==2{return None;}
        let t=&self.terrain;let p=self.physics;let s=self.scale;let dt=DT as f32/SUB as f32;
        let hw=p.half_width*s;let hh=p.half_height*s;let mine_radius=p.mine_clearance*s+hw.max(hh);let h=self.hazards.get(k)?;
        let dir=m.dir();
        if m.jumps(){
            if q.grounded{q.v.y= -p.jump_speed*s;q.grounded=false;}
            else if q.wall!=0{q.v.y= -p.jump_speed*s;q.v.x= -(q.wall as f32)*p.wall_jump_speed*s;}
            else{return None;}
        }
        let mut trace=vec![q.p];q.risk=q.risk.max(h.risk);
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
                                if intersects(h,&self.mines,q.p,up,f,f,mine_radius)||intersects(h,&self.mines,up,over,f,f,mine_radius){return None;}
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
            if intersects(h,&self.mines,a,mid,f0,f1,mine_radius)||intersects(h,&self.mines,mid,q.p,f0,f1,mine_radius){return None;}
            if space(t,q.p,hw,hh)==Space::Unknown{q.risk=Risk::Unknown;}
            if let Some(g)=self.goals{
                if q.stage==0&&contacts_goal(t,q.p,g.switch,p.switch_radius*s,s){q.stage=1;}
                if q.stage==1&&contacts_goal(t,q.p,g.exit,p.exit_radius*s,s){q.stage=2;}
            }
            trace.push(q.p);
            if q.stage==2{break;}
        }
        Some((q,trace))
    }
    // Budgeted expansion; previous layers and parent traces remain immutable.
    pub fn advance(&mut self,budget:usize){
        if self.done(){return;}
        let k=self.layers.len()-1;
        let end=(self.cursor+budget.max(1)).min(self.layers[k].nodes.len());
        while self.cursor<end{
            let parent=self.cursor;self.cursor+=1;
            let state=self.layers[k].nodes[parent].state;
            for action in Move::ALL{
                if let Some((state,trace))=self.simulate(state,action,k){
                    let key=self.key(state);let n=Node{state,parent,action,trace};
                    let replace=self.pending.get(&key).is_none_or(|old|
                        n.state.risk<old.state.risk||(n.state.risk==old.state.risk&&self.score(n.state)<self.score(old.state)));
                    if replace{self.pending.insert(key,n);}
                }
            }
        }
        if self.cursor<self.layers[k].nodes.len(){return;}
        let mut candidates:Vec<_>=std::mem::take(&mut self.pending).into_values().collect();
        if candidates.is_empty(){self.stopped=true;return;}
        candidates.sort_by(|a,b|self.score(a.state).total_cmp(&self.score(b.state)));
        let mut counts=BTreeMap::new();let mut chosen=vec![];let mut reserve=vec![];
        for n in candidates{
            let q=n.state;let bucket=((q.p.x/(28.*self.scale)).floor() as i32,(q.p.y/(28.*self.scale)).floor() as i32,q.stage);
            let count=counts.entry(bucket).or_insert(0usize);
            if *count<6&&chosen.len()<BEAM{*count+=1;chosen.push(n);}else{reserve.push(n);}
        }
        let remaining=BEAM-chosen.len();chosen.extend(reserve.into_iter().take(remaining));
        let layer=self.layers.len();
        if let Some((i,n))=chosen.iter().enumerate().filter(|(_,n)|n.state.stage==2).min_by_key(|(_,n)|n.state.risk){
            if self.completion.is_none_or(|(l,j)|n.state.risk<self.layers[l].nodes[j].state.risk){self.completion=Some((layer,i));}
        }
        self.layers.push(Layer{nodes:chosen});self.cursor=0;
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
    pub fn at_probe(&self,p:Point)->Vec<Option<Risk>>{
        self.layers.iter().map(|l|l.nodes.iter().filter(|n|n.state.p.distance(p)<=18.*self.scale)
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
        let path=p.path(k,i);
        assert!(path.iter().any(|n|n.state.stage==1));assert_eq!(path.last().unwrap().state.stage,2);
        assert_eq!(p.layers[0].nodes[0].state.p,l.ninja.unwrap());
    }
    #[test]fn unknown_hazard_and_swept_crossing(){
        let a=Frame{time:0.,phase:Phase::Running,units:vec![crate::timeline::UnitState{id:1,position:None,evidence:Evidence::Unknown}],objects:vec![],ninja:None};
        assert_eq!(hazards(&a,&a,1.,16.,Physics::default()).risk,Risk::Unknown);
        assert!(relative_distance(Point::new(0.,0.),Point::new(100.,0.),Point::new(100.,0.),Point::new(0.,0.))<0.01);
    }
    #[test]fn jump_and_terrain(){
        let t=floor();let l=level();let s=History::default().freeze(&l,0.,Some(&t)).unwrap();
        let mut p=Planner::new(&s,&t,l.ninja.unwrap(),Point::default(),1.,Physics::default(),false).unwrap();
        for _ in 0..4{p.advance(192);}
        assert!(p.layers.iter().flat_map(|l|&l.nodes).any(|n|n.state.p.y<130.));
        assert!(p.layers.iter().flat_map(|l|&l.nodes).all(|n|space(&t,n.state.p,8.,16.)!=Space::Solid));
    }
}
