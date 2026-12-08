//! Persistent level state, distinct from frame observations. IDs are local
//! to a calibration epoch, not internal Flash object identifiers.
use crate::{Point,ninja::{self,Scene},vision::Detection};
use std::collections::VecDeque;
use crate::patrol::Learner;
use crate::attempt::AttemptMemory;
use crate::assignment::assign;
use crate::heading::HeadingState;
use crate::encounter::Body;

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
    pub id:usize,pub position:Point,pub initial:Point,pub initial_heading:Option<Point>,pub velocity:Point,
    pub visible:bool,pub samples:VecDeque<(f64,Point)>,
    pub last_seen:Option<f64>,pub occluded:bool,pub association_velocity:Point,
    pub heading:Option<Point>,
    pub orientation:HeadingState,pub dot_position:Option<Point>,pub dot_only:bool,
    pub sprite_scale:Option<f32>,
    association_hypothesis:Option<(f64,Body)>,
    pub observed_min:Point,pub observed_max:Point,
    pub patrol:Learner,
    pub attempts:AttemptMemory,
}
impl Drone {
    pub(crate) fn new(id:usize,p:Point)->Self{Self{id,position:p,initial:p,initial_heading:None,velocity:Point::default(),
        visible:true,samples:VecDeque::new(),last_seen:None,occluded:false,association_velocity:Point::default(),heading:None,orientation:HeadingState::default(),dot_position:None,dot_only:false,sprite_scale:None,association_hypothesis:None,observed_min:p,observed_max:p,patrol:Learner::default(),attempts:AttemptMemory::default()}}
    fn stop(&mut self){self.velocity=Point::default();self.association_velocity=Point::default();self.samples.clear();self.patrol.suspend();self.last_seen=None;self.occluded=false;self.association_hypothesis=None;self.orientation=HeadingState::default();self.heading=None;self.dot_position=None;self.dot_only=false;self.sprite_scale=None;}
    fn observe(&mut self,p:Point,heading:Option<Point>,dot_position:Option<Point>,now:f64,s:f32,running:bool){
        self.visible=true;self.occluded=false;self.association_hypothesis=None;
        self.heading=heading;self.dot_position=dot_position;self.dot_only=false;
        let delta=Point::new(p.x-self.position.x,p.y-self.position.y);
        let elapsed=if running{self.last_seen.map_or(0.,|t|(now-t) as f32)}else{0.};
        self.orientation.observe(heading,delta,elapsed,s);
        if running {
            if let Some(t)=self.last_seen{
                let dt=(now-t) as f32;
                if dt>0. && dt<=1.25 {
                    let v=Point::new((p.x-self.position.x)/dt,(p.y-self.position.y)/dt);
                    if v.distance(Point::default())<=650.*s{
                        // Recent displacement gives association direction even
                        // when the longer-window display velocity is near zero.
                        let a=if dt>0.25{0.25}else{0.65};
                        // Translation comes from fitted body centers. A dot
                        // turning is not a measured velocity reversal.
                        let old=self.association_velocity;
                        let reversal=old.x*v.x+old.y*v.y<0.&&v.distance(Point::default())>5.*s;
                        let a=if reversal{0.85}else{a};
                        self.association_velocity=Point::new(old.x*(1.-a)+v.x*a,old.y*(1.-a)+v.y*a);
                    }
                }
            }
            self.last_seen=Some(now);
        }
        // Center is the bounding box midpoint, not color centroid (eye motion).
        self.position=p;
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
        let dt=self.last_seen.map_or(0.,|t|(now-t).clamp(0.,1.25)) as f32;
        Point::new(self.position.x+self.association_velocity.x*dt,self.position.y+self.association_velocity.y*dt)
    }
    pub fn coasting(&self,now:f64)->bool{
        self.last_seen.is_some_and(|t|now>=t&&now-t<=1.25)
    }
    fn miss(&mut self,now:f64,running:bool){
        self.visible=false;
        if running&&self.coasting(now){self.occluded=true;}
        else{
            // A long occlusion invalidates phase/velocity, not the known
            // lane or the last visible orientation. Keep identity context.
            let orientation=self.orientation;
            let heading=self.heading;
            self.stop();
            self.orientation=orientation;self.heading=heading;
        }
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
    pub seed_verified:bool,pub restart_count:u64,
    pub world_moving:bool, last_world_motion:Option<f64>, previous_drone_centers:Vec<Point>,
    attempt_start:Option<f64>,attempt_scale:f32,
}
impl Default for Level {
    fn default()->Self{Self{epoch:1,phase:Phase::Calibrating,statics:vec![],drones:vec![],
        ninja:None,spawn:None,previous_counts:None,stable:0,absent_dialog:0,last_time:None,locked:false,raw_drone_count:0,seed_verified:false,restart_count:0,world_moving:false,last_world_motion:None,previous_drone_centers:vec![],attempt_start:None,attempt_scale:1.}}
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
    /// Commit only a verified first post-restart formation. Preserve learned
    /// routes on later resets and never use the death-frame coordinates.
    pub fn seed_opening(&mut self,scene:&Scene,now:f64,s:f32,reuse:bool)->bool{
        let f=crate::bootstrap::formation(scene);
        let mut ordered:Vec<usize>=(0..f.len()).collect();
        ordered.sort_by(|&a,&b|f[a].0.y.total_cmp(&f[b].0.y).then(f[a].0.x.total_cmp(&f[b].0.x)));
        if reuse{
            // The same static level and full initial formation must agree.
            for (kind,ds) in [(Kind::Gold,&scene.gold),(Kind::Mine,&scene.mines),
                (Kind::Door,&scene.doors),(Kind::Switch,&scene.switches)]{
                let a:Vec<_>=self.statics.iter().filter(|o|o.kind==kind).map(|o|(o.position,None)).collect();
                let b:Vec<_>=points(ds).into_iter().map(|p|(p,None)).collect();
                if crate::bootstrap::match_formation(&a,&b,s,8.).is_none(){return false;}
            }
            let anchors:Vec<_>=self.drones.iter().map(|d|(d.initial,d.initial_heading)).collect();
            let Some(matched)=crate::bootstrap::match_formation(&anchors,&f,s,25.)else{return false;};
            ordered=matched;
        }else{
            self.statics.clear();self.drones.clear();
            let mut id=1;
            for (kind,ds) in [(Kind::Gold,&scene.gold),(Kind::Mine,&scene.mines),
                (Kind::Door,&scene.doors),(Kind::Switch,&scene.switches)]{
                for p in points(ds){self.statics.push(StaticObject{id,kind,position:p,collected:false,missing:0});id+=1;}
            }
            for &j in &ordered{
                let mut d=Drone::new(id,f[j].0);d.initial_heading=f[j].1;
                self.drones.push(d);id+=1;
            }
        }
        if self.attempt_start.take().is_some(){for d in &mut self.drones{d.attempts.finish(s);}}
        self.phase=Phase::Running;self.locked=true;self.seed_verified=true;
        self.restart_count+=1;self.last_time=Some(now);self.absent_dialog=3;
        self.attempt_start=Some(now);self.attempt_scale=s;
        self.previous_drone_centers=f.iter().map(|x|x.0).collect();
        self.last_world_motion=None;self.world_moving=false;
        self.ninja=if scene.ninja_candidates.len()==1{Some(scene.ninja_candidates[0])}else{None};
        if self.ninja.is_some(){self.spawn=self.ninja;}
        for o in &mut self.statics{o.collected=false;o.missing=0;}
        for (d,j) in self.drones.iter_mut().zip(ordered){
            d.stop();d.attempts.begin();d.position=f[j].0;
            d.observe(f[j].0,f[j].1,scene.drone_dots.get(j).copied().flatten(),now,s,true);
            d.sprite_scale=scene.drone_sprites.get(j).map(|v|v.scale);
            d.attempts.record(0.,f[j].0);
        }
        true
    }
    pub fn attempt_elapsed(&self,now:f64)->Option<f64>{self.attempt_start.map(|t|(now-t).max(0.))}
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
        let obs:Vec<_>=scene.drones.iter().enumerate().map(|(i,d)|scene.drone_sprites.get(i).map_or_else(||ninja::center(d),|v|v.center)).collect();
        let headings:Vec<_>=(0..obs.len()).map(|i|scene.drone_headings.get(i).copied().flatten()).collect();
        let dots:Vec<_>=(0..obs.len()).map(|i|scene.drone_dots.get(i).copied().flatten()).collect();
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
        // Pass-through is the profile's observed interaction. A nearby
        // drone is NOT a reason to reflect velocity or lock spatial rank.
        let predicted:Vec<_>=self.drones.iter().map(|d|d.association_position(now)).collect();
        let costs:Vec<Vec<f64>>=self.drones.iter().enumerate().map(|(i,d)|{
            let continuous=tracking&&d.coasting(now);
            let elapsed=d.last_seen.map_or(0.,|t|(now-t).clamp(0.,1.25)) as f32;
            let gate=if continuous{(24.+95.*elapsed.min(0.7))*s}else{100.*s};
            obs.iter().enumerate().map(|(j,&p)|{
                let local=d.position.distance(p);
                let error=predicted[i].distance(p);
                if continuous{
                    if error>gate&&local>gate{return f64::INFINITY;}
                    // Coupled evidence: the fit gives a complete foreground
                    // outline and an eye relative to that same body center.
                    let orientation=d.orientation.cost(headings[j],false,local<12.*s);
                    let geom=error/s.max(0.15);
                    let dot_error=if let (Some(q),Some(old))=(dots[j],d.dot_position){
                        let translation=Point::new(predicted[i].x-d.position.x,predicted[i].y-d.position.y);
                        let expected=Point::new(old.x+translation.x,old.y+translation.y);
                        // Allow the eye to rotate at a true turn, without
                        // making the moving eye itself the body center.
                        q.distance(expected).min(18.*s)/s.max(0.15)*0.4
                    }else{0.};
                    (geom+orientation+dot_error) as f64
                }else{
                    if local>gate{return f64::INFINITY;}
                    (local/s.max(0.15)+d.orientation.cost(headings[j],false,true)*0.5) as f64
                }
            }).collect()
        }).collect();
        // Full sprites compete for one identity; a hidden unit is an
        // unmatched row, not a second measurement of the foreground.
        let assignment=assign(&costs,85.,6.);
        for (i,(d,j)) in self.drones.iter_mut().zip(assignment).enumerate(){
            if let Some(j)=j{
                d.observe(obs[j],headings[j],dots[j],now,s,tracking);
                d.sprite_scale=scene.drone_sprites.get(j).map(|v|v.scale);
                if let Some(start)=self.attempt_start{if tracking{d.attempts.record(now-start,obs[j]);}}
            }else{
                if tracking{d.miss(now,true);}else{d.visible=false;d.occluded=false;}
                d.dot_only=false;
                if d.occluded{
                    d.association_hypothesis=Some((now,Body{position:predicted[i],velocity:d.association_velocity}));
                }
                // Do not write a hidden estimate into patrol history.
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

#[cfg(test)]
mod tests{
    use super::*;
    use crate::ninja::Bounds;
    fn d(x:usize,y:usize)->Detection{Detection{center:Point::new(x as f32,y as f32),area:100,min:(x,y),max:(x,y)}}
    #[test]fn passing_drones_keep_ids_when_one_is_hidden(){
        let mut l=Level::default();
        let mut scene=Scene{gold:vec![d(20,40)],drones:vec![d(20,100),d(100,100)],
            drone_headings:vec![Some(Point::new(1.,0.)),Some(Point::new(-1.,0.))],..Scene::default()};
        for i in 0..3{l.update(&scene,i as f64*0.1,1.);}
        for i in 3..8{let x=(i-2)*6;scene.drones=vec![d(20+x,100),d(100-x,100)];l.update(&scene,i as f64*0.1,1.);}
        let ids:Vec<_>=l.drones.iter().map(|d|d.id).collect();
        let before=l.drones[1].patrol.sample_count();
        scene.drones=vec![d(56,100)];scene.drone_headings=vec![Some(Point::new(1.,0.))];
        l.update(&scene,0.8,1.);
        assert!(l.drones[0].visible);assert!(l.drones[1].occluded);
        assert_eq!(l.drones[1].patrol.sample_count(),before);
        // Keep only the foreground for two more frames, then separate.
        for i in 9..11{scene.drones=vec![d(56+(i-8)*6,100)];l.update(&scene,i as f64*0.1,1.);}
        scene.drones=vec![d(46,100),d(74,100)];
        scene.drone_headings=vec![Some(Point::new(-1.,0.)),Some(Point::new(1.,0.))];
        l.update(&scene,1.1,1.);
        assert_eq!(l.drones.iter().map(|d|d.id).collect::<Vec<_>>(),ids);
        assert!(l.drones.iter().all(|d|d.visible));
        assert!(l.drones[0].position.x>l.drones[1].position.x);
        assert!(l.drones[0].association_velocity.x>0.&&l.drones[1].association_velocity.x<0.);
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
