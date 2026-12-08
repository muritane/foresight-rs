use crate::Point;
#[derive(Clone, Copy, Debug)]
pub struct Circle { pub center:Point, pub radius:f32 }
impl Circle {
    pub fn contains(&self,p:Point)->bool { self.radius>=0.0 && self.center.distance(p)<=self.radius }
    pub fn intersects_segment(&self,a:Point,b:Point)->bool {
        let dx=b.x-a.x; let dy=b.y-a.y; let d=dx*dx+dy*dy;
        let t=if d>0.0 { (((self.center.x-a.x)*dx+(self.center.y-a.y)*dy)/d).clamp(0.,1.) } else {0.};
        self.contains(Point::new(a.x+t*dx,a.y+t*dy))
    }
}
#[cfg(test)] mod tests { use super::*; #[test] fn segment_crosses_circle(){let c=Circle{center:Point::new(5.,0.),radius:1.};assert!(c.intersects_segment(Point::new(0.,0.),Point::new(10.,0.)));assert!(!c.intersects_segment(Point::new(0.,2.),Point::new(10.,2.)));} }
