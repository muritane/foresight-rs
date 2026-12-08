//! Model-based point occupancy and temporal opportunity intervals.
//! This is not reachability, a collision guarantee, or a movement planner.
use crate::{Point,terrain::Terrain,timeline::Frame,player_plan::{self,Physics,Risk}};
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Status{Blocked,Clear,Tentative,Unknown}
pub fn at(frame:&Frame,terrain:Option<&Terrain>,p:Point,scale:f32)->Status{
    at_with(frame,terrain,p,scale,Physics::default())
}
pub fn at_with(frame:&Frame,terrain:Option<&Terrain>,p:Point,scale:f32,physics:Physics)->Status{
    if !p.finite(){return Status::Unknown;}
    status(player_plan::point_risk(frame,terrain,p,scale,physics))
}
pub fn status(risk:Option<Risk>)->Status{
    match risk{
        None=>Status::Blocked,Some(Risk::Clear)=>Status::Clear,Some(Risk::Conditional)=>Status::Tentative,Some(Risk::Unknown)=>Status::Unknown,
    }
}
#[derive(Clone,Copy,Debug)]
pub struct Interval{pub start:f64,pub end:f64,pub status:Status}
pub fn windows(frames:&[Frame],anchor:f64,terrain:Option<&Terrain>,p:Point,scale:f32)->Vec<Interval>{
    windows_with(frames,anchor,terrain,p,scale,Physics::default())
}
pub fn windows_with(frames:&[Frame],anchor:f64,terrain:Option<&Terrain>,p:Point,scale:f32,physics:Physics)->Vec<Interval>{
    let mut result:Vec<Interval>=vec![];
    for f in frames{
        let time=f.time-anchor;let status=at_with(f,terrain,p,scale,physics);
        if let Some(last)=result.last_mut(){if last.status==status{last.end=time;continue;}}
        result.push(Interval{start:time,end:time,status});
    }
    result
}
#[cfg(test)]mod tests{
    use super::*;use crate::{level::Phase,timeline::{UnitState,Evidence}};
    #[test]fn unknown_drone_does_not_make_clear_space(){
        let mut t=Terrain::new(100,100,4);let mut rgb=vec![];for _ in 0..10000{rgb.extend_from_slice(&[203,201,209]);}
        t.observe(&rgb);t.observe(&rgb);
        let mut f=Frame{time:0.,phase:Phase::Waiting,units:vec![UnitState{id:1,position:None,evidence:Evidence::Unknown}],objects:vec![],ninja:None};
        let p=Point::new(20.,20.);
        assert_eq!(at(&f,Some(&t),p,1.),Status::Unknown);
        f.units[0].position=Some(Point::new(90.,90.));f.units[0].evidence=Evidence::Replay;
        assert_eq!(at(&f,Some(&t),p,1.),Status::Tentative);
        f.units[0].position=Some(p);assert_eq!(at(&f,Some(&t),p,1.),Status::Blocked);
    }
}
