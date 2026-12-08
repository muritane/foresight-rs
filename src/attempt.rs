//! Restart-relative measured observations. Never splice unrelated attempts
//! end-to-start or count repeated prefixes as independent patrol cycles.
use crate::{Point,patrol::Sample};

#[derive(Clone,Debug,Default)]
pub struct AttemptMemory{
    pub best:Vec<Sample>,
    current:Vec<Sample>,
}
impl AttemptMemory{
    pub fn begin(&mut self){self.current.clear();}
    pub fn record(&mut self,time:f64,position:Point){
        if !time.is_finite()||time<0.||time>60.||!position.finite()||self.current.len()>=800{return;}
        if self.current.last().is_some_and(|s|time-s.time<0.055){return;}
        self.current.push(Sample{time,position});
    }
    pub fn duration(&self)->f64{self.best.last().map_or(0.,|s|s.time)}
    pub fn checkpoint(&mut self,scale:f32){
        let candidate=self.current.clone();
        self.consider(candidate,scale);
    }
    pub fn finish(&mut self,scale:f32){
        let candidate=std::mem::take(&mut self.current);
        self.consider(candidate,scale);
    }
    fn consider(&mut self,candidate:Vec<Sample>,scale:f32){
        if candidate.len()<3||candidate[0].time>0.3{return;}
        if self.best.is_empty(){self.best=candidate;return;}
        if candidate.last().unwrap().time<=self.duration(){return;}
        // Require agreement over the shared first second. A different
        // response to player actions is not a longer version of this route.
        let mut matched=0;
        for s in candidate.iter().filter(|s|s.time<=1.0&&s.time<=self.duration()){
            if let Some(p)=sample_at(&self.best,s.time){
                if p.distance(s.position)>(10.*scale).max(3.){return;}
                matched+=1;
            }
        }
        if matched>=3{self.best=candidate;}
    }
    pub fn position(&self,t:f64)->Option<Point>{sample_at(&self.best,t)}
    pub fn velocity(&self,t:f64)->Option<Point>{
        let i=self.best.partition_point(|s|s.time<=t+1e-6);
        if i==0{return None;}
        let b=self.best[i-1];
        // At the start use forward observations; at later times use recent
        // observations, never a velocity spanning a long occlusion.
        let (a,b)=if i>=2{(self.best[i-2],b)}else{(b,*self.best.get(1)?)};
        let dt=(b.time-a.time) as f32;
        if dt<=0.||dt>0.3{return None;}
        Some(Point::new((b.position.x-a.position.x)/dt,(b.position.y-a.position.y)/dt))
    }
}
pub fn sample_at(samples:&[Sample],t:f64)->Option<Point>{
    if !t.is_finite(){return None;}
    let i=samples.partition_point(|s|s.time<t);
    if i<samples.len()&&(samples[i].time-t).abs()<1e-6{return Some(samples[i].position);}
    if i==samples.len(){return samples.last().filter(|s|(s.time-t).abs()<1e-6).map(|s|s.position);}
    if i==0{return None;}
    let(a,b)=(samples[i-1],samples[i]);let dt=b.time-a.time;
    if dt<=0.||dt>0.3{return None;}
    let f=((t-a.time)/dt) as f32;
    Some(Point::new(a.position.x+(b.position.x-a.position.x)*f,a.position.y+(b.position.y-a.position.y)*f))
}
#[cfg(test)]mod tests{
    use super::*;
    #[test]fn retains_and_extends_across_deaths(){
        let mut m=AttemptMemory::default();
        for n in [21,11,41]{
            m.begin();
            for i in 0..n{let t=i as f64*0.1;m.record(t,Point::new(t as f32*20.,20.));}
            m.finish(1.);
        }
        assert_eq!(m.best.len(),41);assert_eq!(m.duration(),4.);
        m.begin();for i in 0..60{m.record(i as f64*0.1,Point::new(500.,20.));}m.finish(1.);
        assert_eq!(m.duration(),4.);
        assert!(m.position(4.5).is_none());
    }
    #[test]fn gaps_not_interpolated(){
        let s=[Sample{time:0.,position:Point::new(0.,0.)},Sample{time:1.,position:Point::new(100.,0.)}];
        assert!(sample_at(&s,0.5).is_none());
    }
}
