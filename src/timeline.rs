//! Read-only temporal reconstruction of a calibrated level. A scrub session
//! freezes its anchor and model predictions; it never changes the live tracker.
use crate::{Point,level::{Level,Kind,Phase},terrain::Terrain};
use std::collections::VecDeque;

pub const PAST:f64=30.;
pub const FUTURE:f64=60.;
const STEP:f64=0.1;
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Evidence{Observed,Coasting,Forecast,Provisional,Replay,Unknown}
#[derive(Clone,Debug)]
pub struct UnitState{pub id:usize,pub position:Option<Point>,pub evidence:Evidence}
#[derive(Clone,Debug)]
pub struct ObjectState{pub id:usize,pub kind:Kind,pub position:Point,pub collected:bool}
#[derive(Clone,Debug)]
pub struct Frame{
    pub time:f64,pub phase:Phase,pub units:Vec<UnitState>,pub objects:Vec<ObjectState>,
    pub ninja:Option<Point>,
}
impl Frame{
    pub fn observed(level:&Level,now:f64)->Self{
        let units=level.drones.iter().map(|d|{
            let (position,evidence)=if d.visible{(Some(d.position),Evidence::Observed)}
                else if d.occluded&&(level.phase==Phase::Running||level.world_moving){(Some(d.association_position(now)),Evidence::Coasting)}
                else{(None,Evidence::Unknown)};
            UnitState{id:d.id,position,evidence}
        }).collect();
        Self{time:now,phase:level.phase,units,ninja:level.ninja,
            objects:level.statics.iter().map(|o|ObjectState{id:o.id,kind:o.kind,position:o.position,collected:o.collected}).collect()}
    }
}
#[derive(Default)]
pub struct History{frames:VecDeque<Frame>,epoch:Option<u64>}
impl History{
    pub fn reset_if_changed(&mut self,epoch:u64)->bool{
        if self.epoch==Some(epoch){return false;}
        self.frames.clear();self.epoch=Some(epoch);true
    }
    pub fn record(&mut self,level:&Level,now:f64){
        self.reset_if_changed(level.epoch);
        if !level.locked||!now.is_finite(){return;}
        if self.frames.back().is_some_and(|f|now-f.time<STEP-1e-6){return;}
        self.frames.push_back(Frame::observed(level,now));
        while self.frames.front().is_some_and(|f|now-f.time>PAST)||self.frames.len()>400{self.frames.pop_front();}
    }
    pub fn freeze(&self,level:&Level,now:f64,terrain:Option<&Terrain>)->Option<Session>{
        self.freeze_scaled(level,now,terrain,1.)
    }
    pub fn freeze_scaled(&self,level:&Level,now:f64,terrain:Option<&Terrain>,scale:f32)->Option<Session>{
        self.freeze_for(level,now,terrain,scale,FUTURE)
    }
    pub fn freeze_for(&self,level:&Level,now:f64,terrain:Option<&Terrain>,scale:f32,horizon:f64)->Option<Session>{
        if !level.locked||!now.is_finite()||!horizon.is_finite(){return None;}
        let horizon=horizon.clamp(1.,FUTURE);
        if level.phase==Phase::Waiting{return Some(restart_session(level,now,terrain,scale,horizon));}
        self.freeze_live_for(level,now,terrain,scale,horizon)
    }
    pub fn freeze_live(&self,level:&Level,now:f64,terrain:Option<&Terrain>,scale:f32)->Option<Session>{
        self.freeze_live_for(level,now,terrain,scale,FUTURE)
    }
    pub fn freeze_live_for(&self,level:&Level,now:f64,terrain:Option<&Terrain>,scale:f32,horizon:f64)->Option<Session>{
        if !level.locked||!now.is_finite()||!horizon.is_finite(){return None;}
        let horizon=horizon.clamp(1.,FUTURE);
        let anchor=Frame::observed(level,now);
        let mut history:Vec<_>=self.frames.iter().filter(|f|f.time<=now&&now-f.time<=PAST).cloned().collect();
        if history.last().is_some_and(|f|(f.time-now).abs()<1e-6){history.pop();}
        history.push(anchor.clone());
        let mut future=Vec::new();
        let scale=scale.max(0.15);
        let running=level.phase==Phase::Running||level.world_moving;
        let mut previous:Vec<_>=anchor.units.iter().map(|d|d.position).collect();
        for k in 1..=(horizon/STEP).round() as usize{
            let ahead=k as f64*STEP;
            let units=level.drones.iter().enumerate().map(|(i,d)|{
                let mut evidence=Evidence::Unknown;
                let mut position=None;
                if running&&previous[i].is_some(){
                    if d.visible{
                        position=d.patrol.predict(now,ahead);
                        if position.is_some(){evidence=Evidence::Forecast;}
                    }
                    if position.is_none()&&d.samples.len()>=2&&d.coasting(now){
                        if let Some(origin)=anchor.units[i].position{
                            position=d.patrol.coverage.predict(origin,d.association_velocity,ahead,scale);
                            if position.is_some(){evidence=Evidence::Provisional;}
                        }
                    }
                }
                if let Some(p)=position{
                    if !p.finite()||terrain.is_some_and(|t|t.crosses_solid(previous[i].unwrap(),p)){
                        position=None;evidence=Evidence::Unknown;
                    }
                }
                previous[i]=position;
                UnitState{id:d.id,position,evidence}
            }).collect();
            future.push(Frame{time:now+ahead,phase:level.phase,units,objects:anchor.objects.clone(),ninja:None});
        }
        Some(Session{anchor:now,history,future,offset:0.,restart:false})
    }
}
/// A hypothetical restart uses the last compatible recorded opening of
/// each unit. This is not a continuation of the frozen death coordinates.
fn restart_session(level:&Level,now:f64,terrain:Option<&Terrain>,scale:f32,horizon:f64)->Session{
    let mut objects=Frame::observed(level,now).objects;
    for o in &mut objects{o.collected=false;}
    let alignments:Vec<_>=level.drones.iter().map(|d|{
        let mut learner=crate::patrol::Learner::default();
        learner.patterns=d.patrol.patterns.clone();
        for s in &d.attempts.best{learner.observe(s.position,s.time,scale);}
        learner
    }).collect();
    let mut previous=vec![None;level.drones.len()];
    let mut exhausted=vec![false;level.drones.len()];
    let mut frames=Vec::new();
    for k in 0..=(horizon/STEP).round() as usize{
        let t=k as f64*STEP;
        let mut units=Vec::new();
        for (i,d) in level.drones.iter().enumerate(){
            let mut evidence=Evidence::Unknown;let mut position=None;
            if let Some(p)=d.attempts.position(t){
                position=Some(p);evidence=Evidence::Replay;
            }else if k==0&&level.seed_verified{
                position=Some(d.initial);evidence=Evidence::Replay;
            }else if t>d.attempts.duration()&&!d.attempts.best.is_empty()&&!exhausted[i]{
                let end=d.attempts.duration();
                position=alignments[i].predict(end,t-end);
                if position.is_some(){evidence=Evidence::Forecast;}
                else if let (Some(last),Some(v))=(d.attempts.best.last(),d.attempts.velocity(end)){
                    position=d.patrol.coverage.predict(last.position,v,t-end,scale);
                    if position.is_some(){evidence=Evidence::Provisional;}
                }
                if let Some(p)=position{if !p.finite()||terrain.is_some_and(|m|p.x<0.||p.y<0.||p.x>=m.width as f32||p.y>=m.height as f32||previous[i].is_some_and(|b|m.crosses_solid(b,p))){
                    position=None;evidence=Evidence::Unknown;
                }}
                // Do not reappear after an unknown/blocked forecast merely
                // because a later independently evaluated point is in bounds.
                if position.is_none(){exhausted[i]=true;}
            }
            previous[i]=position;
            units.push(UnitState{id:d.id,position,evidence});
        }
        frames.push(Frame{time:now+t,phase:Phase::Waiting,units,objects:objects.clone(),ninja:if k==0{level.spawn}else{None}});
    }
    let anchor=frames.remove(0);
    Session{anchor:now,history:vec![anchor],future:frames,offset:0.,restart:true}
}

pub struct Session{pub anchor:f64,history:Vec<Frame>,future:Vec<Frame>,pub offset:f64,pub restart:bool}
impl Session{
    pub fn future_frames(&self)->&[Frame]{&self.future}
    pub fn anchor_frame(&self)->Option<&Frame>{self.history.last()}
    pub fn anchor_velocity(&self)->Option<Point>{
        if self.restart{return Some(Point::default());}
        let a=self.anchor_frame()?;let p=a.ninja?;
        let b=self.history.iter().rev().skip(1).find(|b|a.time-b.time>=0.08&&a.time-b.time<=0.25&&b.phase==Phase::Running&&b.ninja.is_some())?;
        let q=b.ninja?;let dt=(a.time-b.time) as f32;
        let v=Point::new((p.x-q.x)/dt,(p.y-q.y)/dt);v.finite().then_some(v)
    }
    pub fn horizon(&self)->f64{self.future.len() as f64*STEP}
    pub fn earliest(&self)->f64{self.history.first().map_or(0.,|f|f.time-self.anchor)}
    pub fn set_offset(&mut self,offset:f64){
        if offset.is_finite(){self.offset=offset.clamp(self.earliest(),self.horizon());}
    }
    /// Nearest stored state. Never fabricate past motion across missing data.
    /// Returns None for an observation gap > 0.25s.
    pub fn frame(&self)->Option<&Frame>{
        if self.offset>0.{let k=(self.offset/STEP).round() as usize;return if k==0{self.anchor_frame()}else{self.future.get(k-1)};}
        let target=self.anchor+self.offset;
        let set=if self.offset<=0.{&self.history}else{&self.future};
        let frame=set.iter().min_by(|a,b|(a.time-target).abs().total_cmp(&(b.time-target).abs()))?;
        if self.offset<=0.&&(frame.time-target).abs()>0.25{return None;}
        Some(frame)
    }
}
#[cfg(test)]mod tests{
    use super::*;use crate::{level::Drone,patrol::{Patrol,Sample}};
    #[test]fn timeline_freezes_and_preserves_unknown(){
        let mut level=Level::default();level.locked=true;level.phase=Phase::Running;
        level.drones.push(Drone::new(1,Point::new(10.,20.)));
        let mut h=History::default();h.record(&level,1.);
        level.drones[0].position=Point::new(20.,20.);h.record(&level,2.);
        let mut s=h.freeze(&level,2.,None).unwrap();
        level.drones[0].position=Point::new(90.,20.);h.record(&level,3.);
        s.set_offset(-1.);assert_eq!(s.frame().unwrap().units[0].position,Some(Point::new(10.,20.)));
        s.set_offset(-0.5);assert!(s.frame().is_none());
        s.set_offset(0.);assert_eq!(s.frame().unwrap().units[0].position,Some(Point::new(20.,20.)));
        s.set_offset(1.);assert_eq!(s.frame().unwrap().units[0].evidence,Evidence::Unknown);
        assert!(s.frame().unwrap().ninja.is_none());
    }
    #[test]fn partial_route_forecast_stays_within_observed_range(){
        let mut l=Level::default();l.locked=true;l.phase=Phase::Running;
        let mut d=Drone::new(1,Point::new(50.,30.));
        d.last_seen=Some(1.);d.association_velocity=Point::new(40.,0.);
        d.samples.push_back((0.9,Point::new(46.,30.)));
        d.samples.push_back((1.,d.position));
        for i in 0..21{d.patrol.coverage.observe(Point::new(i as f32*5.,30.),i as f64*0.1,1.);}
        l.drones.push(d);
        let mut s=History::default().freeze(&l,1.,None).unwrap();
        s.set_offset(1.);
        let u=&s.frame().unwrap().units[0];
        assert_eq!(u.evidence,Evidence::Provisional);
        assert!(u.position.unwrap().distance(Point::new(90.,30.))<1.);
        s.set_offset(2.);assert_eq!(s.frame().unwrap().units[0].evidence,Evidence::Unknown);
    }
    #[test]fn paused_restart_does_not_extrapolate_outside_recorded_route(){
        let mut l=Level::default();l.locked=true;l.phase=Phase::Waiting;
        let mut d=Drone::new(1,Point::new(999.,20.));
        for i in 0..21{let t=i as f64*0.1;d.attempts.record(t,Point::new(20.+t as f32*40.,20.));}
        d.attempts.finish(1.);l.drones.push(d);
        let mut s=History::default().freeze(&l,100.,None).unwrap();
        assert!(s.restart);assert_eq!(s.frame().unwrap().units[0].position,Some(Point::new(20.,20.)));
        s.set_offset(1.);assert_eq!(s.frame().unwrap().units[0].evidence,Evidence::Replay);
        s.set_offset(3.);let u=&s.frame().unwrap().units[0];
        assert_eq!(u.evidence,Evidence::Unknown);assert!(u.position.is_none());
    }
    #[test]fn epoch_resets_history(){
        let mut h=History::default();let mut l=Level::default();l.locked=true;
        h.record(&l,1.);l.reset();assert!(h.reset_if_changed(l.epoch));assert!(h.frames.is_empty());
    }
    #[test]fn configurable_horizon_and_scrub(){
        let mut l=Level::default();l.locked=true;l.phase=Phase::Waiting;
        let mut s=History::default().freeze_for(&l,0.,None,1.,60.).unwrap();
        assert_eq!(s.future_frames().len(),600);s.set_offset(59.9);
        assert!((s.frame().unwrap().time-59.9).abs()<1e-6);
        s.set_offset(100.);assert_eq!(s.offset,60.);
        let mut short=History::default().freeze_for(&l,0.,None,1.,12.).unwrap();
        short.set_offset(60.);assert_eq!(short.offset,12.);
    }
    #[test]fn synchronized_future_is_frozen(){
        let mut l=Level::default();l.locked=true;l.phase=Phase::Running;
        let mut d=Drone::new(1,Point::new(0.,0.));
        let a=Point::new(0.,0.);let b=Point::new(100.,0.);
        d.patrol.patterns.push(Patrol{period:4.,polyline:vec![a,b,a],samples:vec![Sample{time:0.,position:a},Sample{time:2.,position:b},Sample{time:4.,position:a}],fit_error:0.});
        for i in 0..20{let t=i as f64*0.1;d.position=Point::new(t as f32*50.,0.);d.patrol.observe(d.position,t,1.);}
        assert!(d.patrol.active_pattern().is_some());l.drones.push(d);
        let h=History::default();let mut s=h.freeze(&l,1.9,None).unwrap();
        l.drones[0].patrol.suspend();s.set_offset(1.);
        let f=s.frame().unwrap();assert_eq!(f.units[0].evidence,Evidence::Forecast);
        assert!(f.units[0].position.unwrap().distance(Point::new(55.,0.))<12.);
        let p=f.units[0].position.unwrap();s.set_offset(57.);
        let f=s.frame().unwrap();assert_eq!(f.units[0].evidence,Evidence::Forecast);
        assert!(f.units[0].position.unwrap().distance(p)<0.1);
    }
}
