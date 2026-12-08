//! Game-specific perception for the classic gray N Flash skin.
//! Reference dimensions are measured in pixels at the original 1920-wide screenshot.
use crate::{Point, vision::{ColorProfile, Detection, Detector}};

#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub struct Bounds { pub x:usize,pub y:usize,pub w:usize,pub h:usize }
impl Bounds {
    pub fn contains(self,p:Point)->bool {
        p.x>=self.x as f32 && p.x<(self.x+self.w) as f32 &&
        p.y>=self.y as f32 && p.y<(self.y+self.h) as f32
    }
}
#[derive(Clone,Copy,Debug)]
pub struct NinjaSpec {
    pub drone_body:f32, pub drone_clearance:f32,
    pub mine_body:f32, pub mine_clearance:f32, pub gold_marker:f32,
    // These are NOT known from screen pixels. Leave unset until verified against
    // the actual SWF/version. Clearance is a configurable display convention.
    pub ninja_collision_radius:Option<f32>,
    pub drone_contact_radius:Option<f32>, pub mine_trigger_radius:Option<f32>,
    pub gold_collection_radius:Option<f32>,
}
impl Default for NinjaSpec {
    fn default()->Self { Self {
        drone_body:18.,drone_clearance:32.,mine_body:8.,mine_clearance:24.,gold_marker:9.,
        ninja_collision_radius:None,drone_contact_radius:None,mine_trigger_radius:None,
        gold_collection_radius:None,
    } }
}
#[derive(Clone,Debug,Default)]
pub struct Scene {
    pub drones:Vec<Detection>,pub gold:Vec<Detection>,pub mines:Vec<Detection>,
    /// Parallel to drones; None means the internal dot was ambiguous.
    pub drone_headings:Vec<Option<Point>>,
    pub drone_dots:Vec<Option<Point>>,
    pub drone_sprites:Vec<crate::sprite::Sprite>,
    pub doors:Vec<Detection>,pub switches:Vec<Detection>,
    pub ninja_candidates:Vec<Point>,pub dialog:Option<Bounds>,
}

pub fn center(d:&Detection)->Point {
    Point::new((d.min.0 as f32+d.max.0 as f32)*0.5,(d.min.1 as f32+d.max.1 as f32)*0.5)
}
fn size(d:&Detection)->(f32,f32) {
    ((d.max.0-d.min.0+1) as f32,(d.max.1-d.min.1+1) as f32)
}
fn sized(d:&Detection,s:f32,lo:f32,hi:f32,fill:f32)->bool {
    let (w,h)=size(d);
    let lo=(lo*s).max(1.);let hi=(hi*s).max(lo);
    w>=lo&&h>=lo&&w<=hi&&h<=hi&&w/h>=0.65&&w/h<=1.55&&d.area as f32>=w*h*fill
}
fn dark(rgb:&[u8],w:usize,x:usize,y:usize)->bool {
    let i=(y*w+x)*3;
    rgb[i].max(rgb[i+1]).max(rgb[i+2])<100
}
// Recognize the bordered centered message panel, not its literal text.
// The death/restart prompt and other modal panels must suppress prediction.
fn dialog(w:usize,h:usize,rgb:&[u8],s:f32)->Option<Bounds>{
    let mid=w/2;
    let lo=(170.*s).max(35.) as usize;
    let hi=(450.*s).max(lo as f32) as usize;
    let mut runs:Vec<(usize,usize,usize)>=Vec::new();
    for y in h/10..h*9/10 {
        if !dark(rgb,w,mid,y){continue;}
        let mut a=mid;let mut b=mid;
        while a>0&&mid-a<=hi&&dark(rgb,w,a-1,y){a-=1;}
        while b+1<w&&b-mid<=hi&&dark(rgb,w,b+1,y){b+=1;}
        if (lo..=hi).contains(&(b-a+1)) {
            for &(xx,yy,ww) in runs.iter().rev(){
                let dy=y-yy;
                if dy>(75.*s) as usize {break;}
                if dy>=(28.*s).max(5.) as usize&&a.abs_diff(xx)<=(5.*s).max(2.) as usize
                    && (b-a+1).abs_diff(ww)<=(8.*s).max(2.) as usize {
                    return Some(Bounds{x:a.min(xx),y:yy,w:ww.max(b-a+1),h:dy+1})
                }
            }
            runs.push((a,y,b-a+1));
        }
    }
    None
}
fn red_near(p:Point,w:usize,h:usize,rgb:&[u8],s:f32)->bool{
    let r=(10.*s).round().max(3.) as usize;let x=p.x as usize;let y=p.y as usize;
    let mut quadrants=[0usize;4];
    for yy in y.saturating_sub(r)..=y.saturating_add(r).min(h-1){
        for xx in x.saturating_sub(r)..=x.saturating_add(r).min(w-1){
            let i=(yy*w+xx)*3;let (a,b,c)=(rgb[i] as i32,rgb[i+1] as i32,rgb[i+2] as i32);
            if a>45&&a-b>35&&a-c>12 {
                quadrants[(xx>=x) as usize+2*(yy>=y) as usize]+=1;
            }
        }
    }
    quadrants.iter().filter(|&&n|n>0).count()>=3 &&
        quadrants.iter().sum::<usize>()>=(6.*s*s).max(3.) as usize
}
fn gray_interior(d:&Detection,w:usize,rgb:&[u8])->bool{
    let p=center(d);let i=(p.y as usize*w+p.x as usize)*3;
    let c=&rgb[i..i+3];
    c[0]>=100&&c[0]<=215&&c[0].abs_diff(c[1])<24&&c[1].abs_diff(c[2])<28
}
fn switch_interior(d:&Detection,w:usize,rgb:&[u8])->bool{
    let p=center(d);let i=(p.y as usize*w+p.x as usize)*3;
    let (r,g,b)=(rgb[i] as i32,rgb[i+1] as i32,rgb[i+2] as i32);
    r>=70&&r<=190&&g-r>=8&&g-r<=50&&b-g>=12&&b-g<=65
}
/// Detect an isolated dark round component inside the cyan body. The outer
/// octagonal outline is deliberately excluded. Normalize and snap near-axis
/// headings to avoid a one-pixel vertical bias in horizontal sprites.
pub fn dot_observation(body:&Detection,dark_components:&[Detection])->Option<(Point,Point)>{
    let p=center(body);let (w,h)=size(body);let span=w.min(h);
    let mut candidates=dark_components.iter().filter_map(|d|{
        if d.min.0<=body.min.0||d.min.1<=body.min.1||d.max.0>=body.max.0||d.max.1>=body.max.1{return None;}
        let (a,b)=size(d);let q=center(d);
        if a<span*0.10||b<span*0.10||a>span*0.42||b>span*0.42||a/b<0.6||a/b>1.65|| (d.area as f32)<a*b*0.45{return None;}
        let x=q.x-p.x;let y=q.y-p.y;let len=x.hypot(y);
        if len<span*0.12||len>span*0.43{return None;}
        let dir=if x.abs()>2.5*y.abs(){Point::new(x.signum(),0.)}
            else if y.abs()>2.5*x.abs(){Point::new(0.,y.signum())}
            else{Point::new(x/len,y/len)};
        Some((q,dir))
    });
    let dir=candidates.next()?;
    if candidates.next().is_some(){None}else{Some(dir)}
}
pub fn dot_heading(body:&Detection,dark_components:&[Detection])->Option<Point>{dot_observation(body,dark_components).map(|(_,h)|h)}
pub fn detect(w:usize,h:usize,rgb:&[u8],scale:f32)->Scene {
    if w==0||h==0||w.checked_mul(h).and_then(|n|n.checked_mul(3))!=Some(rgb.len())
        ||!scale.is_finite()||scale<=0. {return Scene::default();}
    let s=scale.clamp(0.15,5.);
    let modal=dialog(w,h,rgb,s);
    let usable=|d:&Detection| !modal.is_some_and(|b|b.contains(center(d)));
    let components=|color,tolerance|ColorProfile{rgb:color,tolerance,min_area:2}.detect(w,h,rgb);
    let cyan_components=components([122,204,229],25);
    let gold=components([220,175,25],45).into_iter()
        .filter(|d|usable(d)&&sized(d,s,7.,17.,0.62)).collect();
    let darks=components([45,45,45],45);
    let dots=components([0,0,0],60);
    let drone_sprites:Vec<_>=crate::sprite::detect(w,h,rgb,&cyan_components,&dots,s).into_iter().filter(|v|usable(&v.body)).collect();
    let drones:Vec<_>=drone_sprites.iter().map(|v|v.body).collect();
    let drone_headings=drone_sprites.iter().map(|v|v.heading).collect();
    let drone_dots=drone_sprites.iter().map(|v|v.dot).collect();
    let mines=components([10,10,10],20).into_iter()
        .filter(|d|usable(d)&&sized(d,s,5.,12.,0.45)&&red_near(center(d),w,h,rgb,s)
            && !drones.iter().any(|a|center(a).distance(center(d))<25.*s)).collect();
    let doors:Vec<_>=darks.iter().copied().filter(|d|{
        let (a,b)=size(d);
        usable(d)&&sized(d,s,41.,57.,0.035)&&(d.area as f32)<a*b*0.3&&gray_interior(d,w,rgb)
            && !drones.iter().any(|x|center(x).distance(center(d))<35.*s)
    }).collect();
    let switches:Vec<_>=darks.iter().copied().filter(|d|{
        let(a,b)=size(d);
        usable(d)&&a>=13.*s&&a<=26.*s&&b>=7.*s&&b<=17.*s&&a/b>=1.25
            &&a/b<=2.4&&d.area as f32>=a*b*0.12&&(d.area as f32)<=a*b*0.65
            &&switch_interior(d,w,rgb)&&!drones.iter().any(|x|center(x).distance(center(d))<25.*s)
    }).collect();
    // Black stick-figure heuristic. Reject HUD, dialog, terrain-sized components
    // and known objects. Ambiguous detections are deliberately not selected.
    let mut ninja_candidates=Vec::new();
    for d in &darks {
        let(a,b)=size(d);let p=center(d);
        if !usable(d)||p.y<45.*s||a<3.*s||a>24.*s||b<15.*s||b>51.*s
            ||b<a*1.25||d.area as f32>a*b*0.85 {continue;}
        if drones.iter().any(|x|center(x).distance(p)<30.*s)
            ||doors.iter().any(|x|center(x).distance(p)<32.*s)
            ||switches.iter().any(|x|center(x).distance(p)<18.*s){continue;}
        ninja_candidates.push(p);
    }
    Scene{drones,drone_headings,drone_dots,drone_sprites,gold,mines,doors,switches,ninja_candidates,dialog:modal}
}
pub fn nearest_gold(scene:&Scene,from:Point,within:f32)->Option<Point>{
    scene.gold.iter().map(center).filter(|p|p.distance(from)<=within)
        .min_by(|a,b|a.distance(from).total_cmp(&b.distance(from)))
}

#[cfg(test)]
mod tests{
    use super::*;
    #[test]fn internal_dot_gives_direction(){
        let body=Detection{center:Point::new(14.,14.),area:650,min:(0,0),max:(27,28)};
        let dot=|x:usize|Detection{center:Point::new(x as f32+3.5,15.),area:44,min:(x,12),max:(x+7,18)};
        assert_eq!(dot_heading(&body,&[dot(18)]),Some(Point::new(1.,0.)));
        assert_eq!(dot_heading(&body,&[dot(2)]),Some(Point::new(-1.,0.)));
        assert!(dot_heading(&body,&[dot(2),dot(18)]).is_none());
        let down=Detection{center:Point::new(13.5,22.),area:44,min:(10,19),max:(17,25)};
        assert_eq!(dot_heading(&body,&[down]),Some(Point::new(0.,1.)));
    }
    #[test] fn strict_shapes_and_dialog(){
        let(w,h)=(500,250);let mut rgb=vec![203u8;w*h*3];
        let mut rect=|x:usize,y:usize,a:usize,b:usize,c:[u8;3]|{
            for yy in y..y+b{for xx in x..x+a{rgb[(yy*w+xx)*3..(yy*w+xx)*3+3].copy_from_slice(&c);}}
        };
        rect(80,80,11,11,[220,175,25]);
        rect(110,80,14,14,[150,25,35]);rect(113,83,8,8,[10,10,10]);
        rect(140,90,3,3,[220,175,25]); // reject tiny yellow noise
        rect(150,120,200,1,[10,10,10]);rect(150,164,200,1,[10,10,10]);
        let s=detect(w,h,&rgb,1.);
        assert_eq!((s.drones.len(),s.gold.len(),s.mines.len()),(0,1,1));
        assert!(s.dialog.is_some());
    }
}
