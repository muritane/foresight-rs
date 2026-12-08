//! Visual orientation is separate from translational velocity.
//! Classic N profile: horizontal movement may turn via a downward dot.
use crate::Point;
#[derive(Clone,Copy,Debug,Default)]
pub struct HeadingState{
    pub observed:Option<Point>,
    pub lateral:Option<Point>,
    pub turning:bool,
    pub horizontal:bool,
    pub speed:f32,
}
fn dot(a:Point,b:Point)->f32{a.x*b.x+a.y*b.y}
fn opposite(a:Point)->Point{Point::new(-a.x,-a.y)}
fn lateral(h:Point)->bool{h.x.abs()>h.y.abs()*1.5}
fn down(h:Point)->bool{h.y>0.45&&h.y>=h.x.abs()*0.8}
impl HeadingState{
    pub fn expected(&self)->Option<Point>{
        if self.turning{self.lateral.map(opposite)}else{self.lateral.filter(|_|self.horizontal).or(self.observed)}
    }
    /// A downward-facing dot during horizontal motion is a turn phase.
    /// Actual substantial vertical translation invalidates the corridor.
    pub fn observe(&mut self,heading:Option<Point>,delta:Point,dt:f32,s:f32){
        if dt>0.&&dt<=1.25{
            let speed=delta.distance(Point::default())/dt;
            if speed.is_finite()&&speed<=650.*s&&speed>3.*s{
                self.speed=if self.speed>0.{self.speed*0.7+speed*0.3}else{speed};
            }
            if delta.y.abs()>5.*s&&delta.y.abs()>1.5*delta.x.abs(){
                self.horizontal=false;self.turning=false;self.lateral=None;
            }
        }
        let Some(h)=heading else{return;};
        self.observed=Some(h);
        if lateral(h){
            if delta.y.abs()<=5.*s||delta.x.abs()>=delta.y.abs(){self.horizontal=true;}
            self.lateral=Some(Point::new(h.x.signum(),0.));self.turning=false;
        }else if self.horizontal&&down(h){
            self.turning=true;
        }else if !self.horizontal{
            self.turning=false;
        }
    }
    pub fn velocity(&self)->Option<Point>{
        if self.turning{return Some(Point::default());}
        let h=self.expected()?;
        Some(Point::new(h.x*self.speed,h.y*self.speed))
    }
    /// The observed turn state outweighs the old direction. An encounter
    /// allows either a direct reversal or the intermediate downward pose.
    pub fn cost(&self,h:Option<Point>,encounter:bool,near:bool)->f32{
        let Some(h)=h else{return 5.;};
        if self.horizontal&&down(h){return if self.turning||encounter||near{1.}else{8.};}
        let Some(expected)=self.expected()else{return 0.;};
        let same=dot(expected,h).clamp(-1.,1.);
        if same>0.7{return if encounter&&self.horizontal&&!self.turning{8.}else{0.};}
        if self.horizontal&&lateral(h)&&same< -0.7{
            return if self.turning{32.}else if encounter{0.}else if near{12.}else{32.};
        }
        (1.-same)*18.
    }
}
/// Identify a single visible heading among overlapping candidates only if
/// the best orientation is separated from the alternatives. No position
/// or direction is invented for any other candidate.
pub fn unique_visible(costs:&[(usize,f32)])->Option<usize>{
    let mut ranked=costs.to_vec();
    ranked.retain(|(_,c)|c.is_finite());
    ranked.sort_by(|a,b|a.1.total_cmp(&b.1));
    let &(id,c)=ranked.first()?;
    if c>12.||ranked.get(1).is_some_and(|(_,other)|*other-c<8.){None}else{Some(id)}
}
#[cfg(test)]mod tests{
    use super::*;
    #[test]fn down_is_turn_not_vertical_motion(){
        let mut h=HeadingState::default();
        h.observe(Some(Point::new(1.,0.)),Point::new(5.,0.),0.1,1.);
        h.observe(Some(Point::new(0.,1.)),Point::new(1.,0.),0.1,1.);
        assert!(h.horizontal&&h.turning);
        assert_eq!(h.velocity(),Some(Point::default()));
        assert_eq!(h.expected(),Some(Point::new(-1.,0.)));
        assert!(h.cost(Some(Point::new(-1.,0.)),true,true)<h.cost(Some(Point::new(1.,0.)),true,true));
        h.observe(Some(Point::new(-1.,0.)),Point::new(-5.,0.),0.1,1.);
        assert!(h.horizontal&&!h.turning);
        assert!(h.velocity().unwrap().x<0.);
    }
    #[test]fn visible_dot_by_elimination(){
        assert_eq!(unique_visible(&[(0,0.),(1,32.)]),Some(0));
        assert_eq!(unique_visible(&[(0,0.),(1,0.)]),None);
        assert_eq!(unique_visible(&[(0,20.),(1,40.)]),None);
    }
}
