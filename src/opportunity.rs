//! Model-based point occupancy and temporal opportunity intervals.
//! This is not reachability, a collision guarantee, or a movement planner.
use crate::{Point,terrain::{Terrain,Cell},timeline::{Frame,Evidence},level::Kind};
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Status{Blocked,Clear,Tentative,Unknown}
pub fn at(frame:&Frame,terrain:Option<&Terrain>,p:Point,scale:f32)->Status{
    if !p.finite(){return Status::Unknown;}
    let r=(12.*scale).max(2.);
    if let Some(t)=terrain{
        let points=[p,Point::new(p.x-r,p.y),Point::new(p.x+r,p.y),Point::new(p.x,p.y-r),Point::new(p.x,p.y+r)];
        if points.iter().any(|&q|t.at(q)==Cell::Solid){return Status::Blocked;}
        if points.iter().any(|&q|t.at(q)!=Cell::Free){return Status::Unknown;}
    }else{return Status::Unknown;}
    if frame.objects.iter().any(|o|o.kind==Kind::Mine&&!o.collected&&o.position.distance(p)<(24.+12.)*scale){return Status::Blocked;}
    let mut uncertain=false;let mut tentative=false;
    for u in &frame.units{
        if let Some(q)=u.position{
            let provisional=matches!(u.evidence,Evidence::Provisional|Evidence::Coasting|Evidence::Replay);
            let margin=if provisional{12.}else{0.};
            if q.distance(p)<(32.+12.+margin)*scale{return Status::Blocked;}
            tentative|=provisional;
        }else{uncertain=true;}
    }
    if uncertain{Status::Unknown}else if tentative{Status::Tentative}else{Status::Clear}
}
#[derive(Clone,Copy,Debug)]
pub struct Interval{pub start:f64,pub end:f64,pub status:Status}
pub fn windows(frames:&[Frame],anchor:f64,terrain:Option<&Terrain>,p:Point,scale:f32)->Vec<Interval>{
    let mut result:Vec<Interval>=vec![];
    for f in frames{
        let time=f.time-anchor;let status=at(f,terrain,p,scale);
        if let Some(last)=result.last_mut(){if last.status==status{last.end=time;continue;}}
        result.push(Interval{start:time,end:time,status});
    }
    result
}
#[cfg(test)]mod tests{
    use super::*;use crate::{level::Phase,timeline::UnitState};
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
