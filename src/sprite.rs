//! Fit the classic N octagonal drone outline and its internal eye together.
//! A clipped cyan component is a search hint, not a measured body center.
use crate::{Point,vision::Detection};

pub const VERTICES:[(f32,f32);8]=[(-7.,-17.),(7.,-17.),(17.,-7.),(17.,7.),(7.,17.),(-7.,17.),(-17.,7.),(-17.,-7.)];
#[derive(Clone,Copy,Debug)]
pub struct Sprite{
    pub body:Detection,pub center:Point,pub dot:Option<Point>,pub heading:Option<Point>,
    pub outline_support:u8,pub interior_support:u8,pub scale:f32,
}
fn pixel(rgb:&[u8],w:usize,h:usize,p:Point)->Option<[u8;3]>{
    let x=p.x.round() as isize;let y=p.y.round() as isize;
    if x<0||y<0||x as usize>=w||y as usize>=h{return None;}
    let i=(y as usize*w+x as usize)*3;
    Some([rgb[i],rgb[i+1],rgb[i+2]])
}
fn black(p:[u8;3])->bool{p.into_iter().max().unwrap_or(255)<100}
fn cyan(p:[u8;3])->bool{p[0].abs_diff(122)<=35&&p[1].abs_diff(204)<=35&&p[2].abs_diff(229)<=35}
fn midpoint(d:&Detection)->Point{Point::new((d.min.0 as f32+d.max.0 as f32)*0.5,(d.min.1 as f32+d.max.1 as f32)*0.5)}
fn evaluate(w:usize,h:usize,rgb:&[u8],p:Point,s:f32)->Option<(u8,u8)>{
    let mut outline=0;let mut interior=0;let mut sides=0;
    for i in 0..8{
        let (ax,ay)=VERTICES[i];let (bx,by)=VERTICES[(i+1)%8];
        let mut hits=0;
        for f in [0.2,0.5,0.8]{
            let x=(ax+(bx-ax)*f)*s;let y=(ay+(by-ay)*f)*s;
            if pixel(rgb,w,h,Point::new(p.x+x,p.y+y)).is_some_and(black){outline+=1;hits+=1;}
            if pixel(rgb,w,h,Point::new(p.x+x*0.76,p.y+y*0.76)).is_some_and(cyan){interior+=1;}
        }
        if hits>=2{sides+=1;}
    }
    // Require evidence all around the outline, not only one surviving arc.
    if outline>=20&&sides>=7&&interior>=18{Some((outline,interior))}else{None}
}
fn fit(w:usize,h:usize,rgb:&[u8],seed:Point,s:f32,dots:&[Detection])->Option<Sprite>{
    let mut best:Option<(f32,Sprite)>=None;
    for dy in [-2.,-1.,0.,1.,2.]{
        for dx in [-2.,-1.,0.,1.,2.]{
            let p=Point::new(seed.x+dx*s,seed.y+dy*s);
            if p.x<20.*s||p.y<20.*s||p.x+20.*s>=w as f32||p.y+20.*s>=h as f32{continue;}
            for factor in [0.90,0.96,1.02,1.08]{
                let z=s*factor;
                let Some((outline,interior))=evaluate(w,h,rgb,p,z)else{continue;};
                let mut eye=None;let mut ambiguous=false;
                for d in dots{
                    let q=midpoint(d);
                    let a=(d.max.0-d.min.0+1) as f32;let b=(d.max.1-d.min.1+1) as f32;
                    let len=q.distance(p);
                    if a<3.*z||b<3.*z||a>11.*z||b>11.*z||a/b<0.6||a/b>1.65||
                       (d.area as f32)<a*b*0.45||len<4.*z||len>11.*z{continue;}
                    // The eye must be fully inside the expected cyan interior.
                    if (q.x-p.x).abs()+a*0.5>14.*z||(q.y-p.y).abs()+b*0.5>14.*z{continue;}
                    if eye.is_some(){ambiguous=true;break;}
                    eye=Some(q);
                }
                if ambiguous{continue;}
                let heading=eye.map(|q|{
                    let x=q.x-p.x;let y=q.y-p.y;let len=x.hypot(y);
                    if x.abs()>2.5*y.abs(){Point::new(x.signum(),0.)}
                    else if y.abs()>2.5*x.abs(){Point::new(0.,y.signum())}
                    else{Point::new(x/len,y/len)}
                });
                let score=outline as f32*2.+interior as f32+if eye.is_some(){7.}else{0.}
                    -0.5*(dx*dx+dy*dy).sqrt()-2.*(factor-0.96).abs();
                let r=14.*z;
                let body=Detection{center:p,area:(700.*z*z) as usize,min:((p.x-r).round() as usize,(p.y-r).round() as usize),
                    max:((p.x+r).round() as usize,(p.y+r).round() as usize)};
                if best.as_ref().is_none_or(|(old,_)|score>*old){
                    best=Some((score,Sprite{body,center:p,dot:eye,heading,outline_support:outline,interior_support:interior,scale:z}));
                }
            }
        }
    }
    best.map(|(_,v)|v)
}
/// Search full cyan components and reconstruct plausible centers from an
/// isolated eye near a clipped/merged component. Full outline support is
/// mandatory; unobserved background bodies remain tracker hypotheses.
pub fn detect(w:usize,h:usize,rgb:&[u8],components:&[Detection],dots:&[Detection],s:f32)->Vec<Sprite>{
    if w.checked_mul(h).and_then(|n|n.checked_mul(3))!=Some(rgb.len())||!s.is_finite()||s<=0.{return vec![];}
    let mut seeds=Vec::new();
    let mut fragments=Vec::new();
    for d in components{
        let a=(d.max.0-d.min.0+1) as f32;let b=(d.max.1-d.min.1+1) as f32;
        if a<4.*s||b<4.*s||a>110.*s||b>110.*s{continue;}
        if (19.*s..=39.*s).contains(&a)&&(19.*s..=39.*s).contains(&b){
            seeds.push(midpoint(d));
        }
        fragments.push(d);
    }
    let mut out:Vec<Sprite>=Vec::new();
    let add=|out:&mut Vec<Sprite>,v:Sprite|{
        if let Some(old)=out.iter_mut().find(|old|
            old.center.distance(v.center)<14.*s||old.dot.zip(v.dot).is_some_and(|(a,b)|a.distance(b)<3.*s)){
            let quality=|a:&Sprite|a.outline_support as u32*2+a.interior_support as u32+if a.dot.is_some(){7}else{0};
            if quality(&v)>quality(old){*old=v;}
        }else{out.push(v);}
    };
    for p in seeds{
        if let Some(v)=fit(w,h,rgb,p,s,dots){add(&mut out,v);}
    }
    for d in dots{
        let q=midpoint(d);let a=(d.max.0-d.min.0+1) as f32;let b=(d.max.1-d.min.1+1) as f32;
        if a<3.*s||b<3.*s||a>11.*s||b>11.*s||a/b<0.6||a/b>1.65{continue;}
        if out.iter().any(|v|v.dot.is_some_and(|p|p.distance(q)<3.*s)){continue;}
        if !fragments.iter().any(|f|q.x>=f.min.0 as f32-5.*s&&q.x<=f.max.0 as f32+5.*s&&q.y>=f.min.1 as f32-5.*s&&q.y<=f.max.1 as f32+5.*s){continue;}
        let mut best:Option<Sprite>=None;
        for k in 0..8{
            let angle=k as f32*std::f32::consts::FRAC_PI_4;
            let p=Point::new(q.x-8.*s*angle.cos(),q.y-8.*s*angle.sin());
            if let Some(v)=fit(w,h,rgb,p,s,dots){
                if v.dot.is_none_or(|p|p.distance(q)>3.*s){continue;}
                if best.as_ref().is_none_or(|b|2*v.outline_support as u32+v.interior_support as u32>2*b.outline_support as u32+b.interior_support as u32){best=Some(v);}
            }
        }
        if let Some(v)=best{add(&mut out,v);}
    }
    out.sort_by(|a,b|a.center.y.total_cmp(&b.center.y).then(a.center.x.total_cmp(&b.center.x)));
    out
}
#[cfg(test)]mod tests{
    use super::*;
    use crate::vision::{ColorProfile,Detector};
    fn paint(rgb:&mut [u8],w:usize,h:usize,c:Point,heading:Point){
        for y in 0..h{for x in 0..w{
            let dx=x as f32-c.x;let dy=y as f32-c.y;
            if dx.abs()>18.||dy.abs()>18.||dx.abs()+dy.abs()>26.{continue;}
            let edge=dx.abs()>15.||dy.abs()>15.||dx.abs()+dy.abs()>22.;
            let eye=(dx-heading.x*8.).hypot(dy-heading.y*8.)<=4.;
            let color=if edge||eye{[8,8,8]}else{[122,204,229]};
            rgb[(y*w+x)*3..(y*w+x)*3+3].copy_from_slice(&color);
        }}
    }
    fn find(rgb:&[u8],w:usize,h:usize)->Vec<Sprite>{
        let c=ColorProfile{rgb:[122,204,229],tolerance:25,min_area:2}.detect(w,h,rgb);
        let d=ColorProfile{rgb:[0,0,0],tolerance:60,min_area:2}.detect(w,h,rgb);
        detect(w,h,rgb,&c,&d,1.)
    }
    #[test]fn complete_foreground_keeps_its_center_when_background_clipped(){
        let(w,h)=(160,100);let mut rgb=vec![203;w*h*3];
        paint(&mut rgb,w,h,Point::new(70.,50.),Point::new(1.,0.));
        paint(&mut rgb,w,h,Point::new(87.,50.),Point::new(-1.,0.));
        let v=find(&rgb,w,h);
        let front=v.iter().find(|v|v.center.distance(Point::new(87.,50.))<3.).expect("foreground");
        assert_eq!(front.heading,Some(Point::new(-1.,0.)));
        assert!(v.iter().all(|v|v.center.distance(Point::new(87.,50.))<3.||v.center.distance(Point::new(70.,50.))<3.));
    }
    #[test]fn rejects_plain_cyan_rectangle(){
        let(w,h)=(100,100);let mut rgb=vec![203;w*h*3];
        for y in 30..59{for x in 30..58{rgb[(y*w+x)*3..(y*w+x)*3+3].copy_from_slice(&[122,204,229]);}}
        assert!(find(&rgb,w,h).is_empty());
    }
}
