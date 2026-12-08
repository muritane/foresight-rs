//! Compact spatial evidence: union of approximately collinear measured
//! segments, independent of the bounded timestamped history.
//! No artificial edges across observation gaps; no automatic loop closure.
use crate::Point;
use serde::{Serialize,Deserialize};

const MAX_EDGES:usize=256;
const MAX_TURNS:usize=256;
fn sub(a:Point,b:Point)->Point{Point::new(a.x-b.x,a.y-b.y)}
fn dot(a:Point,b:Point)->f32{a.x*b.x+a.y*b.y}
fn along(a:Point,u:Point,x:f32)->Point{Point::new(a.x+u.x*x,a.y+u.y*x)}
fn unit(a:Point,b:Point)->Option<(Point,f32)>{
    let d=sub(b,a);let n=d.distance(Point::default());
    (n.is_finite()&&n>0.001).then(|| (Point::new(d.x/n,d.y/n),n))
}
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq)]
pub struct Segment{pub a:Point,pub b:Point}
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq)]
pub struct Turn{pub point:Point,pub incoming:Point,pub count:u16}
#[derive(Clone,Copy,Debug)]
struct Run{origin:Point,extreme:Point,axis:Point}
#[derive(Clone,Debug,Default,Serialize,Deserialize)]
pub struct Coverage{
    pub edges:Vec<Segment>,
    pub turns:Vec<Turn>,
    #[serde(skip)] last:Option<(f64,Point)>,
    #[serde(skip)] anchor:Option<Point>,
    #[serde(skip)] run:Option<Run>,
}
impl Coverage{
    pub fn valid(&self)->bool{
        self.edges.len()<=MAX_EDGES&&self.turns.len()<=MAX_TURNS
            &&self.edges.iter().all(|e|e.a.finite()&&e.b.finite()&&unit(e.a,e.b).is_some())
            &&self.turns.iter().all(|t|t.point.finite()&&t.incoming.finite()&&t.count>0
                &&(t.incoming.distance(Point::default())-1.).abs()<0.05)
    }
    pub fn suspend(&mut self){self.last=None;self.anchor=None;self.run=None;}
    pub fn observe(&mut self,p:Point,time:f64,s:f32){
        if !p.finite()||!time.is_finite()||!s.is_finite()||s<=0.{return;}
        let s=s.clamp(0.15,5.);
        if let Some((t,old))=self.last{
            let dt=time-t;
            if dt<=0.{return;}
            if dt>0.28||p.distance(old)>650.*s*dt as f32+8.*s{self.suspend();}
        }
        self.last=Some((time,p));
        let Some(a)=self.anchor else{self.anchor=Some(p);return;};
        if a.distance(p)<(3.*s).max(1.){return;}
        self.anchor=Some(p);
        self.add_segment(a,p,s);
        self.update_turn(a,p,s);
    }
    fn add_segment(&mut self,a:Point,b:Point,s:f32){
        let Some((u,n))=unit(a,b)else{return;};
        let tol=(3.*s).max(1.);
        // Prefer reusing an existing line, including short noisy movements.
        // Project both ends; a nearby parallel but disconnected segment is
        // not joined across a spatial gap.
        let mut candidate=Segment{a,b};
        if u.x.abs()>2.5*u.y.abs()&&(b.y-a.y).abs()<=tol{
            let y=(a.y+b.y)*0.5;candidate.a.y=y;candidate.b.y=y;
        }else if u.y.abs()>2.5*u.x.abs()&&(b.x-a.x).abs()<=tol{
            let x=(a.x+b.x)*0.5;candidate.a.x=x;candidate.b.x=x;
        }
        let mut index=0;
        while index<self.edges.len(){
            let e=self.edges[index];let Some((axis,len))=unit(e.a,e.b)else{index+=1;continue;};
            let da=sub(candidate.a,e.a);let db=sub(candidate.b,e.a);
            let x=dot(da,axis);let y=dot(db,axis);
            let off=|d:Point| (d.x*axis.y-d.y*axis.x).abs();
            let lo=x.min(y);let hi=x.max(y);
            // Do not fill an unobserved gap; a tiny tolerance only absorbs
            // raster rounding at a previously measured shared endpoint.
            let (cu,_)=unit(candidate.a,candidate.b).unwrap_or((u,n));
            if off(da)<=tol&&off(db)<=tol&&dot(cu,axis).abs()>=0.88
                &&lo<=len+0.5*s&&hi>= -0.5*s{
                if lo>= -0.5*s&&hi<=len+0.5*s{return;}
                candidate=Segment{a:along(e.a,axis,lo.min(0.)),b:along(e.a,axis,hi.max(len))};
                self.edges.swap_remove(index);index=0;
            }else{index+=1;}
        }
        if self.edges.len()<MAX_EDGES{self.edges.push(candidate);}
    }
    fn update_turn(&mut self,a:Point,b:Point,s:f32){
        let Some((axis,_))=unit(a,b)else{return;};
        let Some(mut r)=self.run else{
            self.run=Some(Run{origin:a,extreme:b,axis});return;
        };
        let progress=dot(sub(b,r.extreme),r.axis);
        let lateral=(sub(b,r.origin).x*r.axis.y-sub(b,r.origin).y*r.axis.x).abs();
        if lateral>6.*s{
            self.run=Some(Run{origin:a,extreme:b,axis});return;
        }
        if progress>0.{r.extreme=b;}
        if progress< -5.*s&&dot(sub(r.extreme,r.origin),r.axis)>12.*s&&dot(axis,r.axis)< -0.65{
            // A reversal must move back beyond jitter. Record the observed
            // extreme, not the sample at which the reversal was confirmed.
            if let Some(t)=self.turns.iter_mut().find(|t|t.point.distance(r.extreme)<=5.*s&&dot(t.incoming,r.axis)>0.8){
                t.count=t.count.saturating_add(1);
            }else if self.turns.len()<MAX_TURNS{
                self.turns.push(Turn{point:r.extreme,incoming:r.axis,count:1});
            }
            self.run=Some(Run{origin:r.extreme,extreme:b,axis:Point::new(-r.axis.x,-r.axis.y)});
        }else{self.run=Some(r);}
    }
    pub fn endpoint_known(&self,p:Point,incoming:Point,s:f32)->bool{
        self.turns.iter().any(|t|t.count>=2&&t.point.distance(p)<=5.*s&&dot(t.incoming,incoming)>0.8)
    }
    /// Provisional constant-speed traversal on ONE observed line, not a
    /// free-space extrapolation. Reflect only at repeatedly observed turns.
    /// No choice of branch at a crossing is invented.
    pub fn predict(&self,p:Point,v:Point,ahead:f64,s:f32)->Option<Point>{
        if !p.finite()||!v.finite()||!ahead.is_finite()||ahead<0.||!s.is_finite()||s<=0.{return None;}
        let speed=v.distance(Point::default());
        if speed<4.*s||speed>650.*s{return None;}
        let tol=(4.*s).max(2.);
        let mut candidates=Vec::new();
        for e in &self.edges{
            let Some((axis,len))=unit(e.a,e.b)else{continue;};
            let d=sub(p,e.a);let x=dot(d,axis);
            let off=(d.x*axis.y-d.y*axis.x).abs();
            let velocity=dot(v,axis);
            if off>tol||x< -tol||x>len+tol||velocity.abs()/speed<0.88{continue;}
            let score=off+(1.-velocity.abs()/speed)*tol+(x-x.clamp(0.,len)).abs();
            candidates.push((score,*e,axis,len,x.clamp(0.,len),velocity));
        }
        candidates.sort_by(|a,b|a.0.total_cmp(&b.0));
        let &(score,e,axis,len,mut x,velocity)=candidates.first()?;
        if candidates.get(1).is_some_and(|c|c.0-score<tol*0.5){return None;}
        let mut remaining=velocity.abs()*ahead as f32;
        if !remaining.is_finite(){return None;}
        // If both end reversals are known, fold arbitrary elapsed travel
        // into one period in O(1), even for short rapidly repeated routes.
        if self.endpoint_known(e.b,axis,s)&&self.endpoint_known(e.a,Point::new(-axis.x,-axis.y),s){
            let phase=(x+velocity*ahead as f32).rem_euclid(2.*len);
            return Some(along(e.a,axis,if phase<=len{phase}else{2.*len-phase}));
        }
        let mut dir=velocity.signum();
        // A short observed line can be traversed many times, but bound work.
        for _ in 0..3{
            let room=if dir>0.{len-x}else{x};
            if remaining<=room{return Some(along(e.a,axis,x+dir*remaining));}
            remaining-=room;
            let endpoint=if dir>0.{e.b}else{e.a};
            let incoming=Point::new(axis.x*dir,axis.y*dir);
            if !self.endpoint_known(endpoint,incoming,s){return None;}
            x=if dir>0.{len}else{0.};dir= -dir;
        }
        None
    }
    /// Rebuild older caches from real timestamped samples; never join
    /// different recordings or treat confirmed model samples as new turns.
    pub fn add_recording(&mut self,samples:&[crate::patrol::Sample],s:f32){
        self.suspend();
        for a in samples{self.observe(a.position,a.time,s);}
        self.suspend();
    }
}
#[cfg(test)]mod tests{
    use super::*;
    #[test]fn repeated_horizontal_passes_are_one_edge(){
        let mut c=Coverage::default();
        for i in 0..600{
            let k=i%100;let x=if k<=50{k}else{100-k};
            c.observe(Point::new(x as f32*2.,20.+(i%3) as f32*0.3),i as f64*0.1,1.);
        }
        assert_eq!(c.edges.len(),1);
        let e=c.edges[0];assert!(e.a.distance(e.b)>95.);
        assert!(c.turns.iter().any(|t|t.count>=2));
        let p=c.predict(Point::new(90.,20.),Point::new(20.,0.),1.,1.).unwrap();
        assert!(p.distance(Point::new(90.,20.))<6.);
    }
    #[test]fn repeated_short_route_forecasts_for_full_minute(){
        let mut c=Coverage::default();
        for i in 0..400{
            let k=i%20;let x=if k<=10{k}else{20-k};
            c.observe(Point::new(x as f32*3.,20.),i as f64*0.1,1.);
        }
        let p=c.predict(Point::new(15.,20.),Point::new(120.,0.),60.,1.).unwrap();
        assert!(p.distance(Point::new(15.,20.))<0.1);
    }
    #[test]fn unknown_endpoint_is_not_a_turn(){
        let mut c=Coverage::default();
        for i in 0..11{c.observe(Point::new(i as f32*5.,20.),i as f64*0.1,1.);}
        assert!(c.predict(Point::new(25.,20.),Point::new(20.,0.),1.,1.).is_some());
        assert!(c.predict(Point::new(45.,20.),Point::new(20.,0.),1.,1.).is_none());
    }
    #[test]fn gaps_and_distinct_rows_remain_separate(){
        let mut c=Coverage::default();
        for i in 0..10{c.observe(Point::new(i as f32*5.,20.),i as f64*0.1,1.);}
        c.suspend();
        for i in 0..10{c.observe(Point::new(100.+i as f32*5.,20.),2.+i as f64*0.1,1.);}
        c.suspend();
        for i in 0..10{c.observe(Point::new(i as f32*5.,35.),4.+i as f64*0.1,1.);}
        assert_eq!(c.edges.len(),3);
        assert!(c.predict(Point::new(40.,20.),Point::new(20.,0.),1.,1.).is_none());
    }
}
