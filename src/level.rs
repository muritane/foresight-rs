//! Persistent level state, distinct from frame observations. IDs are local
//! to a calibration epoch, not internal Flash object identifiers.
use crate::{Point,ninja::{self,Scene},vision::Detection};
use std::collections::VecDeque;
use crate::patrol::Learner;
use crate::assignment::assign;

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
    pub observed_min:Point,pub observed_max:Point,
    pub patrol:Learner,
}
impl Drone {
    pub(crate) fn new(id:usize,p:Point)->Self{Self{id,position:p,initial:p,velocity:Point::default(),
        visible:true,samples:VecDeque::new(),observed_min:p,observed_max:p,patrol:Learner::default()}}
    fn stop(&mut self){self.velocity=Point::default();self.samples.clear();self.patrol.suspend();}
    fn observe(&mut self,p:Point,now:f64,s:f32,running:bool){
        self.visible=true;
        // Center is the bounding box midpoint, not color centroid (eye motion).
        if self.position.distance(p)>1.25*s { self.position=p; }
        if !running {self.stop();return;}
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
    last_time:Option<f64>,pub locked:bool,
}
impl Default for Level {
    fn default()->Self{Self{epoch:1,phase:Phase::Calibrating,statics:vec![],drones:vec![],
        ninja:None,spawn:None,previous_counts:None,stable:0,absent_dialog:0,last_time:None,locked:false}}
}
fn points(ds:&[Detection])->Vec<Point>{
    let mut p:Vec<_>=ds.iter().map(ninja::center).collect();
    p.sort_by(|a,b|a.y.total_cmp(&b.y).then(a.x.total_cmp(&b.x)));p
}
impl Level {
    pub fn reset(&mut self){let epoch=self.epoch+1;*self=Self::default();self.epoch=epoch;}
    pub fn suspend(&mut self){
        self.phase=if self.locked{Phase::Unknown}else{Phase::Calibrating};
        self.absent_dialog=0;self.last_time=None;self.ninja=None;
        for d in &mut self.drones{d.stop();d.visible=false;}
    }
    pub fn seed_ninja(&mut self,p:Point){self.ninja=Some(p);}
    pub fn update(&mut self,scene:&Scene,now:f64,s:f32){
        if !now.is_finite(){return;}
        let dt=self.last_time.map_or(0.0,|t|now-t);
        if dt>0.7||dt<0.0 {self.suspend();}
        self.last_time=Some(now);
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
            self.absent_dialog=0;self.phase=Phase::Waiting;self.ninja=None;
            for d in &mut self.drones{d.stop();}
        }else if counts.iter().sum::<usize>()==0{
            self.suspend();return;
        }else{
            self.absent_dialog=self.absent_dialog.saturating_add(1);
            if self.absent_dialog>=3{
                if self.phase==Phase::Waiting {
                    // New attempt: restore static collectibles only if visibly present.
                    for o in &mut self.statics{if o.kind==Kind::Gold{
                        o.collected=!scene.gold.iter().any(|d|ninja::center(d).distance(o.position)<8.*s);
                        o.missing=0;
                    }}
                    // A respawn is a discontinuity, not a velocity sample.
                    for d in &mut self.drones{d.position=d.initial;d.stop();d.visible=false;}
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
        // Global assignment with unmatched hypotheses. A learned path is a
        // spatial prior, not a hard constraint on changed motion.
        let obs=points(&scene.drones);
        let costs:Vec<Vec<f64>>=self.drones.iter().map(|d|{
            let continuous=running&&d.visible&&!d.samples.is_empty();
            let forecast=if continuous{
                d.patrol.predict(now,0.).or_else(||d.predicted(dt.clamp(0.,0.2) as f32))
            }else{None};
            let gate=if continuous{(40.+500.*dt.clamp(0.,0.15) as f32)*s}else{100.*s};
            obs.iter().map(|&p|{
                let local=d.position.distance(p);
                let route=d.patrol.route_distance(p);
                let c=if continuous{
                    let error=forecast.unwrap_or(d.position).distance(p);
                    if error>gate&&local>gate{return f64::INFINITY;}
                    // Keep the live trajectory dominant so novel extensions
                    // can be learned instead of rejected by the old loop.
                    error+0.12*route.min(50.*s)
                }else if route.is_finite(){
                    if route>30.*s&&local>gate{return f64::INFINITY;}
                    // After death/occlusion prefer known route geometry.
                    // Initial anchors are only a weak tie breaker: calibration
                    // can occur partway through a level.
                    route+0.12*d.initial.distance(p).min(100.*s)+0.05*local.min(100.*s)
                }else{
                    if local>gate{return f64::INFINITY;}
                    local
                };
                (c/s.max(0.15)) as f64
            }).collect()
        }).collect();
        let assignment=assign(&costs,110.,2.0);
        for (d,j) in self.drones.iter_mut().zip(assignment){
            if let Some(j)=j{d.observe(obs[j],now,s,running);}
            else{d.visible=false;d.stop();}
        }
    }
    pub fn count(&self,k:Kind)->usize{self.statics.iter().filter(|o|o.kind==k&&!o.collected).count()}
    pub fn objective(&self)->Option<&StaticObject>{
        // Switch first. Door open state is not verified by this visual profile.
        self.statics.iter().find(|o|o.kind==Kind::Switch)
            .or_else(||self.statics.iter().find(|o|o.kind==Kind::Door))
    }
}

#[cfg(test)]
mod tests{
    use super::*;
    use crate::ninja::Bounds;
    fn d(x:usize,y:usize)->Detection{Detection{center:Point::new(x as f32,y as f32),area:100,min:(x,y),max:(x,y)}}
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
