//! Explicit, visually confirmed restart bootstrap. A key press is only
//! an intent; the first two nonmodal observations must support a formation.
use crate::{Point,ninja::{self,Scene},level::{Level,Phase},assignment::assign};
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Event{None,Seeded,Resynced,Rejected}
#[derive(Default)]
pub struct Bootstrap{
    pub seeded:bool,
    waiting:bool,
    pending:Option<f64>,
    opening:Option<(f64,Scene)>,
    last_count:usize,
    count_streak:u8,
    expected:usize,
    rejected:bool,
}
fn centers(s:&Scene)->Vec<Point>{
    s.drones.iter().enumerate().map(|(i,d)|s.drone_sprites.get(i).map_or_else(||ninja::center(d),|v|v.center)).collect()
}
fn separated(p:&[Point],s:f32)->bool{
    p.iter().enumerate().all(|(i,a)|a.finite()&&p[..i].iter().all(|b|a.distance(*b)>25.*s))
}
pub fn match_formation(a:&[(Point,Option<Point>)],b:&[(Point,Option<Point>)],s:f32,gate:f32)->Option<Vec<usize>>{
    if a.len()!=b.len(){return None;}
    let costs:Vec<Vec<f64>>=a.iter().map(|(p,h)|b.iter().map(|(q,k)|{
        let d=p.distance(*q)/s.max(0.15);
        if d>gate{return f64::INFINITY;}
        let facing=h.zip(*k).map_or(0.,|(x,y)|(1.-(x.x*y.x+x.y*y.y).clamp(-1.,1.))*5.);
        (d+facing) as f64
    }).collect()).collect();
    assign(&costs,gate as f64+15.,3.).into_iter().collect()
}
pub fn formation(scene:&Scene)->Vec<(Point,Option<Point>)>{
    centers(scene).into_iter().enumerate().map(|(i,p)|(p,scene.drone_headings.get(i).copied().flatten())).collect()
}
impl Bootstrap{
    pub fn status(&self)->&'static str{
        if self.opening.is_some(){"VERIFYING opening formation"}
        else if self.waiting&&self.pending.is_some(){"JUMP seen - awaiting reset frame"}
        else if self.waiting&&self.expected>0{"READY - press your configured JUMP key"}
        else if self.waiting{"Observing dialog / unit inventory"}
        else if self.rejected{"RESTART NOT VERIFIED - return to dialog and try again"}
        else if self.seeded{"SEEDED - persistent opening IDs"}
        else{"BOOTSTRAP - start from the restart dialog"}
    }
    pub fn ready(&self)->bool{self.seeded&&!self.rejected&&self.opening.is_none()}
    pub fn interrupt(&mut self){
        self.pending=None;self.opening=None;self.waiting=false;self.rejected=true;
    }
    pub fn update(&mut self,l:&mut Level,scene:&Scene,now:f64,s:f32,jump:Option<f64>)->Event{
        if let Some(t)=jump{if t.is_finite()&&self.waiting&&t<=now+0.5&&now-t<0.7{self.pending=Some(t);}}
        if scene.dialog.is_some(){
            if !self.waiting{
                self.pending=None;self.opening=None;self.last_count=0;self.count_streak=0;self.expected=0;
            }
            // A modal that returns before validation means the opening
            // was interrupted. Require a new key edge for the next attempt.
            if self.opening.take().is_some(){self.pending=None;self.rejected=true;if self.seeded{l.suspend();}}
            self.waiting=true;
            let count=scene.drones.len();
            if count==self.last_count{self.count_streak=self.count_streak.saturating_add(1);}
            else{self.last_count=count;self.count_streak=1;}
            if self.count_streak>=3{self.expected=self.expected.max(count);}
            if self.pending.is_some_and(|t|now-t>0.7){self.pending=None;}
            // Death does not interrupt learning of already seeded identities.
            if self.seeded&&!self.rejected{l.update(scene,now,s);}else{l.phase=Phase::Waiting;l.raw_drone_count=count;}
            return Event::None;
        }
        if !self.waiting{
            if self.seeded&&!self.rejected{l.update(scene,now,s);}
            return Event::None;
        }
        let reject=|this:&mut Self,l:&mut Level|{
            this.waiting=false;this.pending=None;this.opening=None;this.rejected=true;
            if this.seeded{l.suspend();}else{l.phase=Phase::Calibrating;}
            Event::Rejected
        };
        let Some(key)=self.pending else{return reject(self,l);};
        if now<key{return Event::None;}
        if now-key>0.7{return reject(self,l);}
        let expected=if self.seeded{l.drones.len()}else{self.expected};
        let f=formation(scene);
        let points:Vec<_>=f.iter().map(|x|x.0).collect();
        if expected==0||f.len()!=expected||!separated(&points,s){
            // A missing/overlapped sprite is not a valid new identity seed.
            return reject(self,l);
        }
        if let Some((t,first))=self.opening.take(){
            let dt=now-t;
            if dt<=0.||dt>0.35||match_formation(&formation(&first),&f,s, (650.*dt as f32+5.).min(45.)).is_none(){
                return reject(self,l);
            }
            let was_seeded=self.seeded;
            if !l.seed_opening(&first,t,s,was_seeded){return reject(self,l);}
            l.update(scene,now,s);
            self.seeded=true;self.waiting=false;self.pending=None;self.rejected=false;
            if was_seeded{Event::Resynced}else{Event::Seeded}
        }else{
            self.opening=Some((now,scene.clone()));
            Event::None
        }
    }
}
#[cfg(test)]mod tests{
    use super::*;use crate::{ninja::Bounds,vision::Detection};
    fn d(x:usize,y:usize)->Detection{Detection{center:Point::new(x as f32,y as f32),area:100,min:(x,y),max:(x,y)}}
    fn scene(dialog:bool,x:usize)->Scene{
        Scene{gold:vec![d(10,30),d(30,30),d(50,30)],drones:vec![d(x,100),d(x+100,100)],
            drone_headings:vec![Some(Point::new(1.,0.)),Some(Point::new(-1.,0.))],
            dialog:dialog.then_some(Bounds{x:1,y:1,w:1,h:1}),..Scene::default()}
    }
    #[test]fn requires_restart_and_preserves_ids(){
        let mut b=Bootstrap::default();let mut l=Level::default();
        for i in 0..3{b.update(&mut l,&scene(true,40),i as f64*0.1,1.,None);}
        assert!(!l.locked);
        b.update(&mut l,&scene(false,20),0.3,1.,Some(0.29));
        assert!(!l.locked);
        assert_eq!(b.update(&mut l,&scene(false,23),0.4,1.,None),Event::Seeded);
        let ids:Vec<_>=l.drones.iter().map(|d|d.id).collect();
        assert_eq!(l.drones[0].initial,Point::new(20.,100.));
        for i in 5..10{b.update(&mut l,&scene(true,23+i),i as f64*0.1,1.,None);}
        assert_eq!(l.phase,Phase::Waiting);
        b.update(&mut l,&scene(false,21),1.,1.,Some(0.99));
        assert_eq!(b.update(&mut l,&scene(false,24),1.1,1.,None),Event::Resynced);
        assert_eq!(ids,l.drones.iter().map(|d|d.id).collect::<Vec<_>>());
        assert_eq!(l.drones[0].initial,Point::new(20.,100.));
    }
    #[test]fn key_without_dialog_disappearance_does_not_seed(){
        let mut b=Bootstrap::default();let mut l=Level::default();
        for i in 0..3{b.update(&mut l,&scene(true,40),i as f64*0.1,1.,None);}
        b.update(&mut l,&scene(true,40),0.3,1.,Some(0.29));
        b.update(&mut l,&scene(true,40),1.1,1.,None);
        assert_eq!(b.update(&mut l,&scene(false,20),1.2,1.,None),Event::Rejected);
        assert!(!l.locked);
    }
    #[test]fn ordinary_jump_does_not_reset_and_bad_opening_does_not_relabel(){
        let mut b=Bootstrap::default();let mut l=Level::default();
        for i in 0..3{b.update(&mut l,&scene(true,40),i as f64*0.1,1.,None);}
        b.update(&mut l,&scene(false,20),0.3,1.,Some(0.29));
        assert_eq!(b.update(&mut l,&scene(false,23),0.4,1.,None),Event::Seeded);
        b.update(&mut l,&scene(false,26),0.5,1.,Some(0.49));
        assert_eq!(l.restart_count,1);
        for i in 6..9{b.update(&mut l,&scene(true,30),i as f64*0.1,1.,None);}
        b.update(&mut l,&scene(false,80),0.9,1.,Some(0.89));
        assert_eq!(b.update(&mut l,&scene(false,83),1.,1.,None),Event::Rejected);
        assert_eq!(l.restart_count,1);
        let old=l.drones[0].position;
        for i in 11..15{b.update(&mut l,&scene(true,80+i),i as f64*0.1,1.,None);}
        assert_eq!(l.drones[0].position,old);
        assert!(!b.ready());
        b.update(&mut l,&scene(false,20),1.5,1.,Some(1.49));
        assert_eq!(b.update(&mut l,&scene(false,23),1.6,1.,None),Event::Resynced);
        assert_eq!(l.restart_count,2);
    }
    #[test]fn incomplete_formation_rejected(){
        let mut b=Bootstrap::default();let mut l=Level::default();
        for i in 0..3{b.update(&mut l,&scene(true,40),i as f64*0.1,1.,None);}
        let mut s=scene(false,20);s.drones.pop();
        assert_eq!(b.update(&mut l,&s,0.3,1.,Some(0.29)),Event::Rejected);
        assert!(!l.locked);
    }
}
