//! Capture-independent RGB component detector. Each color profile can
//! be replaced by a template or learned detector.
use crate::Point;
#[derive(Clone,Copy,Debug)]
pub struct ColorProfile { pub rgb:[u8;3],pub tolerance:u8,pub min_area:usize }
#[derive(Clone,Copy,Debug)]
pub struct Detection { pub center:Point,pub area:usize,pub min:(usize,usize),pub max:(usize,usize) }
pub trait Detector { fn detect(&self,width:usize,height:usize,rgb:&[u8])->Vec<Detection>; }
impl Detector for ColorProfile {
    fn detect(&self,w:usize,h:usize,rgb:&[u8])->Vec<Detection>{
        let Some(n)=w.checked_mul(h) else{return vec![]};
        if w==0||h==0||n.checked_mul(3)!=Some(rgb.len()){return vec![]}
        let mut seen=vec![false;n];let mut out=vec![];
        let matches=|i:usize| (0..3).all(|c|rgb[3*i+c].abs_diff(self.rgb[c])<=self.tolerance);
        for i in 0..n {
            if seen[i]||!matches(i){continue;}
            let mut queue=vec![i];seen[i]=true;let mut k=0;
            let(mut sx,mut sy)=(0f64,0f64);let(mut lo,mut hi)=((i%w,i/w),(i%w,i/w));
            while k<queue.len(){
                let j=queue[k];k+=1;let(x,y)=(j%w,j/w);
                sx+=x as f64;sy+=y as f64;
                lo=(lo.0.min(x),lo.1.min(y));hi=(hi.0.max(x),hi.1.max(y));
                for p in [x.checked_sub(1).map(|a|(a,y)),x.checked_add(1).map(|a|(a,y)),y.checked_sub(1).map(|a|(x,a)),y.checked_add(1).map(|a|(x,a))].into_iter().flatten(){
                    if p.0>=w||p.1>=h{continue;}let b=p.1*w+p.0;
                    if !seen[b]&&matches(b){seen[b]=true;queue.push(b);}
                }
            }
            if k>=self.min_area.max(1){out.push(Detection{center:Point::new((sx/k as f64)as f32,(sy/k as f64)as f32),area:k,min:lo,max:hi});}
        }out
    }
}
#[cfg(test)] mod tests{use super::*;#[test]fn separates_objects(){let p=ColorProfile{rgb:[255,0,0],tolerance:0,min_area:1};let d=p.detect(3,1,&[255,0,0,0,0,0,255,0,0]);assert_eq!(d.len(),2);assert_eq!(d[1].center,Point::new(2.,0.));}}
