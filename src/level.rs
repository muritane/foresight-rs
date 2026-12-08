//! Persistent level state, distinct from frame observations. IDs are local
//! to a calibration epoch, not internal Flash object identifiers.
use crate::{Point,ninja::{self,Scene},vision::Detection};
use std::collections::VecDeque;
use crate::patrol::Learner;
use crate::attempt::AttemptMemory;
use crate::assignment::assign;
use crate::encounter::{Body,advance_group};

#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Phase { Calibrating, Waiting, Running, Unknown }
impl Phase {
    pub fn name(self)->&'static str { match self {
        Self::Calibrating=>"CALIBRATING",Self::Waiting=>"WAIT / DEAD DIALOG",
        Self::Running=>"RUNNING",Self::Unknown=>"UNKNOWN",
    } }
}
#[derive(Clone,Copy,Debug,PartialEq,Eq,serde::Serialize,serde::Deserialize)]
pub enum Kind { Gold, Mine, Door, Switch }
#[derive(Clone,Debug)]
pub struct StaticObject {
    pub id:usize,pub kind:Kind,pub position:Point,pub collected:bool,pub missing:u8,
}
#[derive(Clone,Debug)]
pub struct Drone {
    pub id:usize,pub position:Point,pub initial:Point,pub velocity:Point,
    pub visible:bool,pub samples:VecDeque<(f64,Point)>,
    pub last_seen:Option<f64>,pub occluded:bool,pub association_velocity:Point,
    pub heading:Option<Point>,
    association_hypothesis:Option<(f64,Body)>,
    pub observed_min:Point,pub observed_max:Point,
    pub patrol:Learner,
    pub attempts:AttemptMemory,
}
impl Drone {
    pub(crate) fn new(id:usize,p:Point)->Self{Self{id,position:p,initial:p,velocity:Point::default(),
        visible:true,samples:VecDeque::new(),last_seen:None,occluded:false,association_velocity:Point::default(),heading:None,association_hypothesis:None,observed_min:p,observed_max:p,patrol:Learner::default(),attempts:AttemptMemory::default()}}
    fn stop(&mut self){self.velocity=Point::default();self.association_velocity=Point::default();self.samples.clear();self.patrol.suspend();self.last_seen=None;self.occluded=false;self.association_hypothesis=None;}
    fn observe(&mut self,p:Point,heading:Option<Point>,now:f64,s:f32,running:bool){
        self.visible=true;self.occluded=false;self.association_hypothesis=None;
        self.heading=heading;
        if running {
            if let Some(t)=self.last_seen{
                let dt=(now-t) as f32;
                if dt>0. && dt<=1.25 {
                    let v=Point::new((p.x-self.position.x)/dt,(p.y-self.position.y)/dt);
                    if v.distance(Point::default())<=650.*s{
                        // Recent displacement gives association direction even
                        // when the longer-window display velocity is near zero.
                        let a=if dt>0.25{0.25}else{0.65};
                        let old_speed=self.association_velocity.distance(Point::default());
                        let speed=v.distance(Point::default());
                        self.association_velocity=if let Some(h)=heading{
                            let speed=old_speed*(1.-a)+speed*a;
                            Point::new(h.x*speed,h.y*speed)
                        }else{Point::new(self.association_velocity.x*(1.-a)+v.x*a,self.association_velocity.y*(1.-a)+v.y*a)};
                    }
                }
            }
            self.last_seen=Some(now);
        }
        // Center is the bounding box midpoint, not color centroid (eye motion).
        if self.position.distance(p)>1.25*s { self.position=p; }
        if !running {return;}
        self.patrol.observe(self.position,now,s);
        self.observed_min.x=self.observed_min.x.min(p.x);
        self.observed_min.y=self.observed_min.y.min(p.y);
        self.observed_max.x=self.observed_max.x.max(p.x);
        self.observed_max.y=self.observed_max.y.max(p.y);
        self.samples.push_back((now,self.position));
        while self.samples.len()>7||self.samples.front().is_some_and(|a|now-a.0>0.6){
            self.samples.pop_front();
        }
        self.velocity=Point::default();
        if self.samples.len()<4{return;}
        let (t,a)=*self.samples.front().unwrap();
        let dt=(now-t) as f32;
        if dt<0.15{return;}
        let dx=self.position.x-a.x;let dy=self.position.y-a.y;
        if dx.hypot(dy)<4.*s{return;}
        let (vx,vy)=(dx/dt,dy/dt);
        if vx.hypot(vy)>650.*s{return;}
        // Suppress arrows on uncertain turns: recent displacement must agree.
        let (_,mid)=self.samples[self.samples.len()/2];
        let recent=Point::new(self.position.x-mid.x,self.position.y-mid.y);
        if recent.x*dx+recent.y*dy<=0.{return;}
        self.velocity=Point::new(vx,vy);
    }
    pub fn association_position(&self,now:f64)->Point{
        if let Some((t,b))=self.association_hypothesis{
            let dt=(now-t).clamp(0.,1.25) as f32;
            return Point::new(b.position.x+b.velocity.x*dt,b.position.y+b.velocity.y*dt);
        }
        if let Some(p)=self.patrol.coast(now){return p;}
        let dt=self.last_seen.map_or(0.,|t|(now-t).clamp(0.,1.25)) as f32;
        Point::new(self.position.x+self.association_velocity.x*dt,self.position.y+self.association_velocity.y*dt)
    }
    pub fn coasting(&self,now:f64)->bool{
        self.last_seen.is_some_and(|t|now>=t&&now-t<=1.25)
    }
    fn miss(&mut self,now:f64,running:bool){
        self.visible=false;
        if running&&self.coasting(now){self.occluded=true;}
        else{self.stop();}
    }
    pub fn predicted(&self,horizon:f32)->Option<Point>{
        if !self.visible||self.samples.len()<4||self.velocity.distance(Point::default())<1.{return None;}
        Some(Point::new(self.position.x+self.velocity.x*horizon,self.position.y+self.velocity.y*horizon))
    }
}
#[derive(Debug)]
pub struct Level {
    pub epoch:u64,pub phase:Phase,pub statics:Vec<StaticObject>,pub drones:Vec<Drone>,
    pub ninja:Option<Point>,pub spawn:Option<Point>,
    previous_counts:Option<[usize;5]>,stable:u8,absent_dialog:u8,
    last_time:Option<f64>,pub locked:bool,pub raw_drone_count:usize,
    pub world_moving:bool, last_world_motion:Option<f64>, previous_drone_centers:Vec<Point>,
    attempt_start:Option<f64>,attempt_scale:f32,
}
impl Default for Level {
    fn default()->Self{Self{epoch:1,phase:Phase::Calibrating,statics:vec![],drones:vec![],
        ninja:None,spawn:None,previous_counts:None,stable:0,absent_dialog:0,last_time:None,locked:false,raw_drone_count:0,world_moving:false,last_world_motion:None,previous_drone_centers:vec![],attempt_start:None,attempt_scale:1.}}
}
fn points(ds:&[Detection])->Vec<Point>{
    let mut p:Vec<_>=ds.iter().map(ninja::center).collect();
    p.sort_by(|a,b|a.y.total_cmp(&b.y).then(a.x.total_cmp(&b.x)));p
}
impl Level {
    pub fn reset(&mut self){let epoch=self.epoch+1;*self=Self::default();self.epoch=epoch;}
    pub fn suspend(&mut self){
        // Keep the valid measured opening even if capture is interrupted;
        // never append a later observation across the interruption.
        if self.attempt_start.take().is_some(){for d in &mut self.drones{d.attempts.finish(self.attempt_scale);}}
        self.phase=if self.locked{Phase::Unknown}else{Phase::Calibrating};
        self.absent_dialog=0;self.last_time=None;self.ninja=None;
        self.world_moving=false;self.last_world_motion=None;self.previous_drone_centers.clear();
        for d in &mut self.drones{d.stop();d.visible=false;}
    }
    pub fn seed_ninja(&mut self,p:Point){self.ninja=Some(p);}
    pub fn update(&mut self,scene:&Scene,now:f64,s:f32){
        if !now.is_finite(){return;}
        let dt=self.last_time.map_or(0.0,|t|now-t);
        if dt>0.7||dt<0.0 {self.suspend();}
        self.last_time=Some(now);
        self.raw_drone_count=scene.drones.len();
        let counts=[scene.gold.len(),scene.mines.len(),scene.doors.len(),scene.switches.len(),scene.drones.len()];
        if !self.locked{
            if counts.iter().sum::<usize>()==0{self.stable=0;self.previous_counts=None;return;}
            if self.previous_counts==Some(counts){self.stable=self.stable.saturating_add(1);}
            else{self.stable=1;self.previous_counts=Some(counts);}
            if self.stable<3{return;}
            let mut id=1;
            for (kind,ds) in [(Kind::Gold,&scene.gold),(Kind::Mine,&scene.mines),
                (Kind::Door,&scene.doors),(Kind::Switch,&scene.switches)]{
                for p in points(ds){self.statics.push(StaticObject{id,kind,position:p,collected:false,missing:0});id+=1;}
            }
            for p in points(&scene.drones){self.drones.push(Drone::new(id,p));id+=1;}
            self.locked=true;
        }
        if scene.dialog.is_some(){
            // A player death is NOT a world pause. Save the opening but
            // retain the ongoing drone tracker and periodic learner.
            if self.phase!=Phase::Waiting&&self.attempt_start.is_some(){for d in &mut self.drones{d.attempts.checkpoint(s);}}
            self.absent_dialog=0;self.phase=Phase::Waiting;self.ninja=None;
        }else if counts.iter().sum::<usize>()==0{
            self.suspend();return;
        }else{
            self.absent_dialog=self.absent_dialog.saturating_add(1);
            if self.absent_dialog>=3||self.phase==Phase::Waiting{
                if self.phase==Phase::Waiting {
                    // New attempt: restore static collectibles only if visibly present.
                    for o in &mut self.statics{if o.kind==Kind::Gold{
                        o.collected=!scene.gold.iter().any(|d|ninja::center(d).distance(o.position)<8.*s);
                        o.missing=0;
                    }}
                    // A respawn is a discontinuity, not a velocity sample.
                    if self.attempt_start.take().is_some(){for d in &mut self.drones{d.attempts.finish(s);}}
                    self.attempt_start=Some(now);self.attempt_scale=s;
                    for d in &mut self.drones{d.attempts.begin();d.position=d.attempts.best.first().map_or(d.initial,|s|s.position);d.stop();d.visible=false;}
                }
                self.phase=Phase::Running;
            }
        }
        let running=self.phase==Phase::Running;
        if running {
            let candidates=&scene.ninja_candidates;
            self.ninja=match self.ninja{
                Some(p)=>candidates.iter().copied().filter(|c|c.distance(p)<75.*s)
                    .min_by(|a,b|a.distance(p).total_cmp(&b.distance(p))),
                None if candidates.len()==1=>Some(candidates[0]),
                _=>None,
            };
            if self.spawn.is_none(){self.spawn=self.ninja;}
        }
        // Static identities never grow during an attempt. A missing gold is
        // marked collected only after repeated absence near a tracked ninja.
        for o in &mut self.statics{
            if o.kind!=Kind::Gold||o.collected||!running{continue;}
            if scene.gold.iter().any(|d|ninja::center(d).distance(o.position)<8.*s){o.missing=0;}
            else if self.ninja.is_some_and(|p|p.distance(o.position)<45.*s)||o.missing>0{
                o.missing=o.missing.saturating_add(1);
                if o.missing>=5{o.collected=true;}
            }
        }
        // Fixed number of identities. Merged components are not evidence
        // of a reversal, collision or disappearance.
        // Do not sort independently of the corresponding visual headings.
        let obs:Vec<_>=scene.drones.iter().map(ninja::center).collect();
        let headings:Vec<_>=(0..obs.len()).map(|i|scene.drone_headings.get(i).copied().flatten()).collect();
        let moved=!self.previous_drone_centers.is_empty()&&obs.iter().any(|p|{
            self.previous_drone_centers.iter().map(|q|p.distance(*q)).fold(f32::INFINITY,f32::min)>1.5*s
        });
        if moved{self.last_world_motion=Some(now);}
        // Accumulate small displacements against a reference instead of
        // resetting it every frame; slow visible motion must still count.
        if moved||self.previous_drone_centers.len()!=obs.len()||self.previous_drone_centers.is_empty(){
            self.previous_drone_centers=obs.clone();
        }
        self.world_moving=self.last_world_motion.is_some_and(|t|now-t<=0.5);
        // Sample during a running attempt or actual visible movement, even
        // with a death modal. On a genuinely frozen frame keep the track,
        // but do not append indefinitely many duplicate time samples.
        let tracking=running||self.world_moving;
        let mut bodies:Vec<_>=self.drones.iter().map(|d|{
            if !tracking||!d.coasting(now){return None;}
            // Synchronize last observations to previous frame time.
            let (t,b)=d.association_hypothesis.or_else(||d.last_seen.map(|t|(t,Body{position:d.position,velocity:d.association_velocity})))?;
            let elapsed=(now-dt-t).clamp(0.,1.25) as f32;
            Some(Body{position:Point::new(b.position.x+b.velocity.x*elapsed,b.position.y+b.velocity.y*elapsed),velocity:b.velocity})
        }).collect();
        let turns=advance_group(&mut bodies,dt.clamp(0.,0.7) as f32,28.*s);
        let predicted:Vec<_>=self.drones.iter().enumerate().map(|(i,d)|{
            if turns[i]{bodies[i].unwrap().position}
            else if let Some(b)=bodies[i]{
                // During a gap use the encounter-aware state, not a stale
                // periodic model that may have learned swapped identities.
                if d.occluded{b.position}else{d.patrol.coast(now).unwrap_or(b.position)}
            }else{d.position}
        }).collect();
        let mut shared=vec![false;obs.len()];
        if tracking&&obs.len()<self.drones.len(){
            for i in 0..self.drones.len(){for j in i+1..self.drones.len(){
                if !self.drones[i].coasting(now)||!self.drones[j].coasting(now)
                    ||predicted[i].distance(predicted[j])>40.*s{continue;}
                let near:Vec<_>=obs.iter().enumerate().filter(|(_,p)|
                    p.distance(predicted[i])<30.*s||p.distance(predicted[j])<30.*s).map(|(k,_)|k).collect();
                if near.len()==1{shared[near[0]]=true;}
            }}
        }
        let costs:Vec<Vec<f64>>=self.drones.iter().enumerate().map(|(i,d)|{
            let continuous=tracking&&d.coasting(now);
            let elapsed=d.last_seen.map_or(0.,|t|(now-t).clamp(0.,1.25)) as f32;
            let gate=if continuous{(32.+160.*elapsed.min(0.6))*s}else{100.*s};
            obs.iter().enumerate().map(|(j,&p)|{
                if shared[j]{return f64::INFINITY;}
                let local=d.position.distance(p);
                let route=d.patrol.route_distance(p);
                let c=if continuous{
                    let error=predicted[i].distance(p);
                    if error>gate&&local>gate{return f64::INFINITY;}
                    let dx=p.x-d.position.x;let dy=p.y-d.position.y;
                    let v=d.association_velocity;let speed=v.distance(Point::default());let travel=dx.hypot(dy);
                    // In a detected head-on encounter favor the reflected
                    // position, not continuation through the neighboring unit.
                    // Net displacement may still be forward after a turn.
                    let opposite=if !turns[i]&&!d.occluded&&speed>12.*s&&travel>4.*s{
                        let cosine=(v.x*dx+v.y*dy)/(speed*travel);
                        if cosine<0.{(-cosine)*4.*s}else{0.}
                    }else{0.};
                    let expected=bodies[i].map(|b|b.velocity).unwrap_or(d.association_velocity);
                    let speed=expected.distance(Point::default());
                    let facing=if speed>8.*s{
                        headings[j].map_or(0.,|h|{
                            let dot=(h.x*expected.x+h.y*expected.y)/speed;
                            // Direction is evidence, not identity. Permit a
                            // real turn without forcing a different ID.
                            (1.-dot.clamp(-1.,1.))*9.*s
                        })
                    }else{0.};
                    error+opposite+facing+0.05*route.min(50.*s)
                }else if route.is_finite(){
                    if route>30.*s&&local>gate{return f64::INFINITY;}
                    route+0.12*d.initial.distance(p).min(100.*s)+0.05*local.min(100.*s)
                }else{
                    if local>gate{return f64::INFINITY;}
                    local
                };
                (c/s.max(0.15)) as f64
            }).collect()
        }).collect();
        let mut assignment=assign(&costs,110.,2.0);
        preserve_corridor_order(&self.drones,&obs,&headings,&costs,&mut assignment,s,now);
        for (i,(d,j)) in self.drones.iter_mut().zip(assignment).enumerate(){
            if let Some(j)=j{
                let had_hypothesis=d.association_hypothesis.is_some();
                d.observe(obs[j],headings[j],now,s,tracking);
                if let Some(start)=self.attempt_start{if tracking{d.attempts.record(now-start,obs[j]);}}
                if turns[i]||had_hypothesis{
                    // A modeled turn is a prior only. Apply it when the
                    // observed center actually supports the reflected state.
                    if let Some(b)=bodies[i]{if b.position.distance(obs[j])<12.*s&&headings[j].is_none_or(|h|h.x*b.velocity.x+h.y*b.velocity.y>=0.){
                        d.association_velocity=b.velocity;
                    }}
                }
            }else{
                if tracking{d.miss(now,true);}else{d.visible=false;d.occluded=false;}
                if d.occluded{d.association_hypothesis=bodies[i].map(|b|(now,b));}
                // Keep the last measured position/time intact. No predicted
                // positions are inserted into learning history.
            }
        }
        if self.phase==Phase::Waiting&&self.attempt_start.is_some(){for d in &mut self.drones{d.attempts.checkpoint(s);}}
    }
    pub fn count(&self,k:Kind)->usize{self.statics.iter().filter(|o|o.kind==k&&!o.collected).count()}
    pub fn objective(&self)->Option<&StaticObject>{
        // Switch first. Door open state is not verified by this visual profile.
        self.statics.iter().find(|o|o.kind==Kind::Switch)
            .or_else(||self.statics.iter().find(|o|o.kind==Kind::Door))
    }
}

/// Same-corridor head-on units cannot exchange spatial order under the
/// observed bounce behavior. Correct inversions in the global assignment
/// only if both tracks and detections support the same axis. Otherwise keep
/// them unresolved rather than feeding an impossible crossing into learning.
fn preserve_corridor_order(drones:&[Drone],obs:&[Point],headings:&[Option<Point>],cost:&[Vec<f64>],assigned:&mut [Option<usize>],s:f32,now:f64){
    let axis=|p:Point|if p.x.abs()>2.*p.y.abs()&&p.x.abs()>0.5{Some(true)}
        else if p.y.abs()>2.*p.x.abs()&&p.y.abs()>0.5{Some(false)}else{None};
    let project=|p:Point,h:bool|if h{(p.x,p.y)}else{(p.y,p.x)};
    for _ in 0..drones.len(){
        let mut changed=false;
        for i in 0..drones.len(){for j in i+1..drones.len(){
            let (Some(a),Some(b))=(assigned[i],assigned[j])else{continue;};
            let u=&drones[i];let v=&drones[j];
            if !u.coasting(now)||!v.coasting(now){continue;}
            let ax=u.heading.and_then(axis).or_else(||axis(u.association_velocity));
            let bx=v.heading.and_then(axis).or_else(||axis(v.association_velocity));
            let Some(h)=ax else{continue;};
            if bx!=Some(h)||headings[a].and_then(axis).is_some_and(|x|x!=h)
                ||headings[b].and_then(axis).is_some_and(|x|x!=h){continue;}
            let (ua,uy)=project(u.position,h);let (va,vy)=project(v.position,h);
            let (oa,oy)=project(obs[a],h);let (ob,oz)=project(obs[b],h);
            if (uy-vy).abs()>10.*s||(oy-uy).abs()>12.*s||(oz-vy).abs()>12.*s
                ||(ua-va).abs()<4.*s||(ua-va).abs()>120.*s{continue;}
            if (ua-va)*(oa-ob)<0.{
                if cost[i][b].is_finite()&&cost[j][a].is_finite()&&cost[i][b]<110.&&cost[j][a]<110.{
                    assigned.swap(i,j);
                }else{assigned[i]=None;assigned[j]=None;}
                changed=true;
            }
        }}
        if !changed{break;}
    }
}

#[cfg(test)]
mod tests{
    use super::*;
    use crate::ninja::Bounds;
    fn d(x:usize,y:usize)->Detection{Detection{center:Point::new(x as f32,y as f32),area:100,min:(x,y),max:(x,y)}}
    #[test]fn meeting_drones_keep_order_and_history(){
        let mut l=Level::default();
        let mut s=Scene{gold:vec![d(20,40)],drones:vec![d(20,100),d(100,100)],..Scene::default()};
        for i in 0..3{l.update(&s,i as f64*0.1,1.);}
        for i in 3..8{
            let x=(i-2)*6;s.drones=vec![d(20+x,100),d(100-x,100)];
            l.update(&s,i as f64*0.1,1.);
        }
        let ids:Vec<_>=l.drones.iter().map(|d|d.id).collect();
        let count=l.drones[0].patrol.sample_count();
        s.drones=vec![d(60,100)];l.update(&s,0.8,1.);
        assert_eq!(l.drones.len(),2);assert_eq!(l.raw_drone_count,1);
        assert!(l.drones.iter().all(|d|d.occluded&&!d.visible));
        assert_eq!(l.drones[0].patrol.sample_count(),count);
        s.drones=vec![d(48,100),d(72,100)];l.update(&s,0.9,1.);
        assert_eq!(l.drones.iter().map(|d|d.id).collect::<Vec<_>>(),ids);
        assert!(l.drones[0].position.x<l.drones[1].position.x);
        assert!(l.drones[0].patrol.sample_count()>count);
    }
    #[test]fn drone_learning_continues_with_death_dialog(){
        let mut l=Level::default();
        let mut scene=Scene{gold:vec![d(20,40)],drones:vec![d(50,100)],
            dialog:Some(Bounds{x:1,y:1,w:1,h:1}),..Scene::default()};
        for i in 0..3{l.update(&scene,i as f64*0.1,1.);}
        scene.dialog=None;
        for i in 3..13{scene.drones=vec![d(50+(i-3)*3,100)];scene.drone_headings=vec![Some(Point::new(1.,0.))];l.update(&scene,i as f64*0.1,1.);}
        let before=l.drones[0].patrol.sample_count();
        scene.dialog=Some(Bounds{x:1,y:1,w:1,h:1});
        for i in 13..23{scene.drones=vec![d(50+(i-3)*3,100)];l.update(&scene,i as f64*0.1,1.);}
        assert_eq!(l.phase,Phase::Waiting);assert!(l.world_moving);
        assert!(l.drones[0].patrol.sample_count()>before);
        assert!(l.drones[0].attempts.duration()>1.5);
    }
    #[test]fn slow_drone_motion_behind_dialog_is_detected(){
        let mut l=Level::default();
        let mut scene=Scene{gold:vec![d(20,40)],drones:vec![d(50,100)],
            dialog:Some(Bounds{x:1,y:1,w:1,h:1}),..Scene::default()};
        for i in 0..3{l.update(&scene,i as f64*0.1,1.);}
        for i in 3..30{
            scene.drones=vec![d(50+i-2,100)];
            scene.drone_headings=vec![Some(Point::new(1.,0.))];
            l.update(&scene,i as f64*0.1,1.);
        }
        assert_eq!(l.phase,Phase::Waiting);assert!(l.world_moving);
        assert!(l.drones[0].patrol.sample_count()>15);
    }
    #[test]fn corridor_order_overrides_pass_through_assignment(){
        let mut a=Drone::new(1,Point::new(40.,100.));let mut b=Drone::new(2,Point::new(60.,100.));
        a.heading=Some(Point::new(1.,0.));b.heading=Some(Point::new(-1.,0.));
        a.last_seen=Some(1.);b.last_seen=Some(1.);
        let obs=[Point::new(45.,100.),Point::new(55.,100.)];
        let mut assigned=[Some(1),Some(0)];
        preserve_corridor_order(&[a,b],&obs,&[Some(Point::new(-1.,0.)),Some(Point::new(1.,0.))],&[vec![10.,1.],vec![1.,10.]],&mut assigned,1.,1.1);
        assert_eq!(assigned,[Some(0),Some(1)]);
    }
    #[test]fn death_preserves_incomplete_opening(){
        let mut l=Level::default();
        let mut scene=Scene{gold:vec![d(20,40)],drones:vec![d(50,100)],
            dialog:Some(Bounds{x:1,y:1,w:1,h:1}),..Scene::default()};
        for i in 0..3{l.update(&scene,i as f64*0.1,1.);}
        scene.dialog=None;
        for i in 3..23{scene.drones=vec![d(50+(i-3)*3,100)];l.update(&scene,i as f64*0.1,1.);}
        scene.dialog=Some(Bounds{x:1,y:1,w:1,h:1});l.update(&scene,2.3,1.);
        assert_eq!(l.phase,Phase::Waiting);
        assert!(l.drones[0].attempts.duration()>1.5);
        assert!(l.drones[0].patrol.patterns.is_empty());
        let n=l.drones[0].attempts.best.len();
        l.update(&scene,2.4,1.);assert!(l.drones[0].attempts.best.len()>=n);
    }
    #[test]fn keeps_static_ids_and_suppresses_paused_motion(){
        let mut l=Level::default();let mut s=Scene{gold:vec![d(20,40)],mines:vec![d(90,40)],
            drones:vec![d(50,50)],dialog:Some(Bounds{x:1,y:1,w:1,h:1}),..Scene::default()};
        for i in 0..3{l.update(&s,i as f64*0.1,1.);}
        assert!(l.locked);assert_eq!(l.phase,Phase::Waiting);
        let id=l.drones[0].id;s.drones=vec![d(60,50)];s.gold.push(d(30,40));
        l.update(&s,0.3,1.);assert_eq!(l.count(Kind::Gold),1);assert_eq!(l.drones[0].id,id);
        assert!(l.drones[0].predicted(0.35).is_none());
        s.dialog=None;
        for i in 4..12{s.drones=vec![d(60+i*2,50)];l.update(&s,i as f64*0.1,1.);}
        assert_eq!(l.phase,Phase::Running);assert!(l.drones[0].predicted(0.35).is_some());
        l.reset();assert!(!l.locked);assert_eq!(l.epoch,2);
    }
}
