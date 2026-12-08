use crate::Point;
#[derive(Clone, Copy, Debug)]
pub struct Observation { pub position: Point, pub time: f64 }
#[derive(Clone, Copy, Debug)]
pub struct Track { pub position: Point, pub velocity: Point, pub time: f64 }
impl Track {
    pub fn new(o: Observation) -> Self { Self { position:o.position, velocity:Point::default(), time:o.time } }
    pub fn observe(&mut self, o: Observation, smoothing: f32) -> bool {
        let dt=(o.time-self.time) as f32;
        if !dt.is_finite() || dt<=0.0 || !o.position.finite() || !smoothing.is_finite() { return false; }
        let a=smoothing.clamp(0.0,1.0);
        let v=Point::new((o.position.x-self.position.x)/dt,(o.position.y-self.position.y)/dt);
        if !v.finite() { return false; }
        self.velocity=Point::new(self.velocity.x*(1.0-a)+v.x*a,self.velocity.y*(1.0-a)+v.y*a);
        self.position=o.position; self.time=o.time; true
    }
    pub fn confidence(&self, now:f64, lifetime:f64) -> f32 {
        if lifetime<=0.0 || !lifetime.is_finite() || !now.is_finite() { return 0.0; }
        (1.0-(now-self.time).max(0.0)/lifetime).clamp(0.0,1.0) as f32
    }
}
#[derive(Clone, Copy, Debug)]
pub struct MotionModel { pub acceleration:Point }
impl MotionModel {
    pub fn at(&self, t:&Track, seconds:f32) -> Point {
        Point::new(t.position.x+t.velocity.x*seconds+0.5*self.acceleration.x*seconds*seconds,
                   t.position.y+t.velocity.y*seconds+0.5*self.acceleration.y*seconds*seconds)
    }
    pub fn trajectory(&self,t:&Track,horizon:f32,steps:usize,blocked:impl Fn(Point,Point)->bool)->Vec<Point>{
        let mut path=vec![t.position];
        if !horizon.is_finite() || horizon<=0.0 || steps==0 { return path; }
        for i in 1..=steps.min(4096) {
            let p=self.at(t,horizon*i as f32/steps.min(4096) as f32);
            if !p.finite() || blocked(*path.last().unwrap(),p) { break; }
            path.push(p);
        }
        path
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test] fn predicts_and_stops() {
        let mut t=Track::new(Observation{position:Point::new(0.,0.),time:0.});
        assert!(t.observe(Observation{position:Point::new(10.,0.),time:1.},1.));
        let m=MotionModel{acceleration:Point::new(0.,2.)};
        assert_eq!(m.at(&t,2.),Point::new(30.,4.));
        assert_eq!(m.trajectory(&t,2.,4,|_,p|p.x>20.).len(),3);
        assert_eq!(t.confidence(6.,10.),0.5);
    }
}
