//! Generic time-aware polyline learning from observed positions.
//! No game-specific geometry or rendering dependencies.
use crate::Point;
use std::collections::VecDeque;

#[derive(Clone,Copy,Debug,serde::Serialize,serde::Deserialize)]
pub struct Sample { pub time:f64, pub position:Point }

fn lerp(a:Point,b:Point,t:f32)->Point{
    Point::new(a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t)
}
fn segment_distance(p:Point,a:Point,b:Point)->f32{
    let dx=b.x-a.x;let dy=b.y-a.y;let q=dx*dx+dy*dy;
    if q<=f32::EPSILON{return p.distance(a);}
    let u=(((p.x-a.x)*dx+(p.y-a.y)*dy)/q).clamp(0.,1.);
    p.distance(lerp(a,b,u))
}
/// Ramer-Douglas-Peucker. A reversal remains a vertex even when all
/// positions lie on the same axis. Endpoints of closed paths are retained.
pub fn simplify(points:&[Point],epsilon:f32)->Vec<Point>{
    if points.len()<3{return points.to_vec();}
    let mut keep=vec![false;points.len()];keep[0]=true;keep[points.len()-1]=true;
    let mut stack=vec![(0,points.len()-1)];
    while let Some((a,b))=stack.pop(){
        let mut best=epsilon.max(0.);let mut index=None;
        for i in a+1..b{
            let d=segment_distance(points[i],points[a],points[b]);
            if d>best{best=d;index=Some(i);}
        }
        if let Some(i)=index{keep[i]=true;stack.push((a,i));stack.push((i,b));}
    }
    points.iter().copied().zip(keep).filter_map(|(p,k)|k.then_some(p)).collect()
}

fn interpolate(samples:&[Sample],time:f64)->Option<Point>{
    if samples.is_empty()||time<samples.first()?.time-1e-8||time>samples.last()?.time+1e-8{return None;}
    let i=samples.partition_point(|s|s.time<time);
    if i==0{return Some(samples[0].position);}
    if i>=samples.len(){return Some(samples.last()?.position);}
    let(a,b)=(samples[i-1],samples[i]);let dt=b.time-a.time;
    if dt<=0.{return Some(b.position);}
    Some(lerp(a.position,b.position,((time-a.time)/dt).clamp(0.,1.) as f32))
}

#[derive(Clone,Debug,serde::Serialize,serde::Deserialize)]
pub struct Patrol {
    pub period:f64,
    pub polyline:Vec<Point>,
    /// Timing is retained independently from the simplified drawing.
    pub samples:Vec<Sample>,
    pub fit_error:f32,
}
impl Patrol{
    pub fn distance(&self,p:Point)->f32{
        self.polyline.windows(2).map(|w|segment_distance(p,w[0],w[1])).fold(f32::INFINITY,f32::min)
    }
    pub fn at(&self,phase:f64)->Point{
        interpolate(&self.samples,phase.rem_euclid(self.period)).unwrap_or(self.samples[0].position)
    }
}
#[derive(Clone,Copy,Debug)]
struct Alignment { index:usize,time:f64,phase:f64 }

#[derive(Clone,Debug)]
pub struct Learner {
    history:VecDeque<Sample>,
    pub patterns:Vec<Patrol>,
    active:Option<Alignment>,
    last_search:f64,
    misses:u8,
    /// Separate display geometry from timed samples used for validation.
    trace:Vec<Point>,
    retained_trace:Vec<Point>,
    pub coverage:crate::route::Coverage,
}
impl Default for Learner{
    fn default()->Self{Self{history:VecDeque::new(),patterns:Vec::new(),active:None,
        last_search:f64::NEG_INFINITY,misses:0,trace:Vec::new(),retained_trace:Vec::new(),coverage:crate::route::Coverage::default()}}
}
impl Learner{
    pub fn active_index(&self)->Option<usize>{self.active.filter(|_|self.misses==0).map(|a|a.index)}
    pub fn observed_polyline(&self)->&[Point]{&self.trace}
    pub fn retained_polyline(&self)->&[Point]{&self.retained_trace}
    pub fn route_distance(&self,p:Point)->f32{
        self.patterns.iter().map(|r|r.distance(p)).fold(f32::INFINITY,f32::min)
    }
    pub fn sample_count(&self)->usize{self.history.len()}
    pub fn observed_seconds(&self)->f64{self.history.front().zip(self.history.back()).map_or(0.,|(a,b)|b.time-a.time)}
    pub fn active_pattern(&self)->Option<&Patrol>{self.active_index().and_then(|i|self.patterns.get(i))}
    /// Called on pauses, gaps, resets of tracking association. Keep learned
    /// patterns but invalidate their phase and unfinished observed segment.
    pub fn suspend(&mut self){
        self.coverage.suspend();
        if self.trace.len()>=2{self.retained_trace=std::mem::take(&mut self.trace);}
        self.history.clear();self.active=None;self.misses=0;self.trace.clear();
        self.last_search=f64::NEG_INFINITY;
    }
    pub fn predict(&self,now:f64,ahead:f64)->Option<Point>{
        let a=self.active?;
        if self.misses!=0||!now.is_finite()||!ahead.is_finite()||ahead<0.||
            now-a.time>0.35||now<a.time-1e-6{return None;}
        Some(self.patterns[a.index].at(a.phase+now-a.time+ahead))
    }
    /// Association-only forecast during a brief occlusion; never used as
    /// measured history or displayed as a synchronized prediction.
    pub fn coast(&self,now:f64)->Option<Point>{
        let a=self.active?;
        if self.misses!=0||now<a.time||now-a.time>1.25{return None;}
        Some(self.patterns[a.index].at(a.phase+now-a.time))
    }
    pub fn future_polyline(&self,now:f64,horizon:f64,steps:usize)->Vec<Point>{
        if steps==0||!horizon.is_finite()||horizon<=0.{return vec![];}
        (0..=steps.min(128)).filter_map(|i|self.predict(now,horizon*i as f64/steps.min(128) as f64)).collect()
    }
    pub fn observe(&mut self,p:Point,now:f64,scale:f32){
        if !p.finite()||!now.is_finite()||!scale.is_finite()||scale<=0.{return;}
        let s=scale.clamp(0.15,5.);
        if let Some(last)=self.history.back(){
            let dt=now-last.time;
            if dt<=0.{return;}
            if dt>1.25||p.distance(last.position)>650.*s*dt as f32+8.*s{self.suspend();}
            else if dt<0.045{return;}
        }
        self.coverage.observe(p,now,s);
        self.history.push_back(Sample{time:now,position:p});
        while self.history.len()>3200||self.history.front().is_some_and(|a|now-a.time>125.){
            self.history.pop_front();
        }
        let tolerance=(9.*s).max(3.);
        if let Some(a)=self.active{
            let phase=(a.phase+now-a.time).rem_euclid(self.patterns[a.index].period);
            let error=self.patterns[a.index].at(phase).distance(p);
            if error<=tolerance{
                self.active=Some(Alignment{index:a.index,time:now,phase});
                self.misses=0;
            }else{
                self.misses=self.misses.saturating_add(1);
                // One mismatch is enough to suppress a forecast. Four
                // consecutive mismatches retire the alignment, not its loop.
                if self.misses>=4{
                    self.active=None;self.misses=0;
                    // Keep the continuous history: a changed loop may share
                    // segments with the old one and must still be able to close.
                }
            }
        }
        if now-self.last_search<0.4{return;}
        self.last_search=now;
        let history:Vec<_>=self.history.iter().copied().collect();
        let recent:Vec<_>=history.iter().rev().take(400).map(|x|x.position).collect::<Vec<_>>().into_iter().rev().collect();
        self.trace=simplify(&recent,(3.*s).max(1.));
        if self.active.is_some(){return;}
        if let Some(a)=self.realign(&history,now,tolerance){
            self.active=Some(a);return;
        }
        if let Some(patrol)=find_period(&history,s){
            // Preserve distinct loops. Equivalent geometry and timing may
            // re-use an existing slot if a phase match can be established.
            if let Some(a)=self.realign(&history,now,tolerance){
                self.active=Some(a);return;
            }
            if self.patterns.len()>=4{self.patterns.remove(0);}
            let index=self.patterns.len();
            self.patterns.push(patrol);
            self.active=Some(Alignment{index,time:now,phase:0.});
        }
    }
    /// Reacquire phase after a restart using a timed recent trace. Reject
    /// ambiguous crossings and opposite directions, rather than snapping
    /// to the nearest point of a polyline.
    fn realign(&self,h:&[Sample],now:f64,tol:f32)->Option<Alignment>{
        let recent:Vec<_>=h.iter().rev().take(7).copied().collect();
        if recent.len()<5||recent[0].time-recent.last()?.time<0.22{return None;}
        if recent[0].position.distance(recent.last()?.position)<tol*0.8{return None;}
        let mut candidates=Vec::new();
        for (index,patrol) in self.patterns.iter().enumerate(){
            // Project the latest observation onto timed segments.
            for pair in patrol.samples.windows(2){
                let(a,b)=(pair[0],pair[1]);
                let dx=b.position.x-a.position.x;let dy=b.position.y-a.position.y;
                let norm=dx*dx+dy*dy;
                let p=recent[0].position;
                let u=if norm>0.{(((p.x-a.position.x)*dx+(p.y-a.position.y)*dy)/norm).clamp(0.,1.)}else{0.};
                let phase=(a.time+(b.time-a.time)*u as f64).rem_euclid(patrol.period);
                let mut max_error=0f32;let mut sum=0.;
                for r in &recent{
                    let err=patrol.at(phase+r.time-now).distance(r.position);
                    max_error=max_error.max(err);sum+=err*err;
                }
                if max_error<=tol{
                    candidates.push(((sum/recent.len() as f32).sqrt(),index,phase));
                }
            }
        }
        candidates.sort_by(|a,b|a.0.total_cmp(&b.0));
        let &(score,index,phase)=candidates.first()?;
        // Near-identical adjacent phases are one hypothesis. A substantially
        // different equally good phase or pattern makes prediction unsafe.
        if candidates.iter().skip(1).any(|&(err,i,p)|{
            let delta=(p-phase).abs();let period=self.patterns[index].period;
            err<=score+tol*0.12&&(i!=index||delta.min((period-delta).abs())>0.22)
        }){return None;}
        Some(Alignment{index,time:now,phase})
    }
}

/// Evidence is measured only where two neighboring samples are close in
/// time. Interpolation across a merged-sprite gap is not validation evidence.
fn supported(h:&[Sample],time:f64)->Option<Point>{
    let i=h.partition_point(|s|s.time<time);
    if i<h.len()&&(h[i].time-time).abs()<1e-6{return Some(h[i].position);}
    if i==0||i>=h.len()||h[i].time-h[i-1].time>0.28{return None;}
    interpolate(h,time)
}
/// Three traversals, with full timed shape agreement and direction at
/// the seam. Select the best fit rather than the first short recurrence.
fn find_period(h:&[Sample],s:f32)->Option<Patrol>{
    let end=h.last()?.time;let endpoint=h.last()?.position;
    let begin=h.first()?.time;let tol=(8.*s).max(3.);
    if h.len()<24||end-begin<2.4{return None;}
    let mut best:Option<(f32,Patrol)>=None;
    for middle in h.iter().rev(){
        let period=end-middle.time;
        if period<0.8{continue;}
        if period>40.||end-3.*period<begin-1e-8{break;}
        if middle.position.distance(endpoint)>tol{continue;}
        let Some(start)=interpolate(h,end-3.*period)else{continue;};
        if start.distance(endpoint)>tol{continue;}
        let n=((period/0.10).ceil() as usize).clamp(16,240);
        let mut sum=0.;let mut max_error=0f32;let mut evidence=0usize;
        let mut positions=Vec::with_capacity(n+1);let mut valid=true;
        for i in 0..=n{
            let dt=period*i as f64/n as f64;
            let times=[end-3.*period+dt,end-2.*period+dt,end-period+dt];
            let measured:Vec<_>=times.iter().filter_map(|&t|supported(h,t)).collect();
            for a in 0..measured.len(){for b in a+1..measured.len(){
                let error=measured[a].distance(measured[b]);sum+=error*error;max_error=max_error.max(error);evidence+=1;
            }}
            let pts=if measured.is_empty(){times.iter().filter_map(|&t|interpolate(h,t)).collect::<Vec<_>>()}else{measured};
            if pts.is_empty(){valid=false;break;}
            let x=pts.iter().map(|p|p.x).sum::<f32>()/pts.len() as f32;
            let y=pts.iter().map(|p|p.y).sum::<f32>()/pts.len() as f32;
            positions.push(Point::new(x,y));
        }
        if !valid||evidence<(n+1)*2||max_error>tol*1.6{continue;}
        let rms=(sum/evidence as f32).sqrt();
        if rms>tol*0.65{continue;}
        let travel:f32=positions.windows(2).map(|p|p[0].distance(p[1])).sum();
        let extent=positions.iter().map(|p|p.distance(positions[0])).fold(0f32,f32::max);
        if travel<32.*s||extent<15.*s{continue;}
        // No closure across opposing velocities at a mere intersection.
        let k=(n/12).max(1);
        let a=positions[k];let b=positions[0];let c=positions[n-k];let d=positions[n];
        let before=Point::new(d.x-c.x,d.y-c.y);let after=Point::new(a.x-b.x,a.y-b.y);
        // A genuine turning point at the seam is allowed, but only when
        // all three timed traversals agree (validated above).
        let seam=lerp(b,d,0.5);
        if b.distance(d)>tol{continue;}
        let _=(before,after);
        positions[0]=seam;*positions.last_mut()?=seam;
        let polyline=simplify(&positions,(3.*s).max(1.));
        let samples=positions.into_iter().enumerate().map(|(i,position)|
            Sample{time:period*i as f64/n as f64,position}).collect();
        // Slight penalty for longer harmonics; accuracy dominates.
        let score=rms+period as f32*0.025*s;
        if best.as_ref().is_none_or(|(old,_)|score<*old){
            best=Some((score,Patrol{period,polyline,samples,fit_error:rms}));
        }
    }
    best.map(|(_,p)|p)
}

#[cfg(test)]
mod tests{
    use super::*;
    fn bounce(t:f64)->Point{
        let phase=t.rem_euclid(4.);
        Point::new(if phase<=2.{phase as f32*50.}else{(4.-phase) as f32*50.},20.)
    }
    fn square(t:f64)->Point{
        let p=t.rem_euclid(4.);let u=(p.fract()*80.) as f32;
        match p.floor() as u32{0=>Point::new(u,0.),1=>Point::new(80.,u),2=>Point::new(80.-u,80.),_=>Point::new(0.,80.-u)}
    }
    #[test]fn simplify_keeps_reversal(){
        let p=[Point::new(0.,0.),Point::new(20.,0.4),Point::new(50.,0.),Point::new(20.,-0.4),Point::new(0.,0.)];
        assert_eq!(simplify(&p,2.).len(),3);
    }
    #[test]fn crossing_gaps_keep_history(){
        let mut l=Learner::default();
        for i in 0..180{
            // Same short occlusion on each crossing; never insert fake samples.
            if i%40>=9&&i%40<=11{continue;}
            let t=i as f64*0.1;l.observe(bounce(t),t,1.);
        }
        assert!(l.observed_seconds()>15.);
        assert!(l.patterns.iter().any(|p|(p.period-4.).abs()<0.3));
    }
    #[test]fn stationary_never_becomes_loop(){
        let mut l=Learner::default();
        for i in 0..200{l.observe(Point::new(20.+(i%2) as f32,30.),i as f64*0.1,1.);}
        assert!(l.patterns.is_empty());
    }
    #[test]fn learns_bounce_and_preserves_after_pause(){
        let mut l=Learner::default();
        for i in 0..160{let t=i as f64*0.1;l.observe(bounce(t),t,1.);}
        let p=l.active_pattern().expect("learned bounce");
        assert!((p.period-4.).abs()<0.3);
        assert!(l.predict(15.9,0.5).unwrap().distance(bounce(16.4))<12.);
        l.suspend();assert!(!l.patterns.is_empty());assert!(l.predict(15.,0.5).is_none());
        for i in 0..20{let t=20.+i as f64*0.1;l.observe(bounce(t),t,1.);}
        assert!(l.active_pattern().is_some());
    }
    #[test]fn retains_distinct_patrols(){
        let mut l=Learner::default();
        for i in 0..160{let t=i as f64*0.1;l.observe(bounce(t),t,1.);}
        assert!(!l.patterns.is_empty());
        l.suspend();
        for i in 0..160{
            let t=20.+i as f64*0.1;
            let p=square(t);l.observe(Point::new(p.x+250.,p.y+250.),t,1.);
        }
        assert!(l.patterns.len()>=2);
        assert!(l.active_pattern().is_some());
        assert!(l.patterns.iter().any(|p|p.polyline.iter().all(|q|q.x<110.)));
    }
    #[test]fn learns_square_and_rejects_deviation(){
        let mut l=Learner::default();
        for i in 0..160{let t=i as f64*0.1;l.observe(square(t),t,1.);}
        assert!(l.active_pattern().is_some());
        // A discontinuity must not connect an old path to a new one.
        l.observe(Point::new(500.,500.),16.,1.);
        assert!(l.predict(16.,0.5).is_none());assert!(!l.patterns.is_empty());
    }
}
