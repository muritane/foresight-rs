//! Conservative classic-N screenshot terrain classification.
//! A visual mask, not the game's exact collision mesh.
use crate::Point;
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Cell { Unknown, Free, Solid }
#[derive(Debug,Clone)]
pub struct Terrain { pub width:usize,pub height:usize,pub step:usize,cols:usize,rows:usize,votes:Vec<i8> }
impl Terrain {
    pub fn new(width:usize,height:usize,step:usize)->Self{
        let step=step.max(1);let cols=width.div_ceil(step);let rows=height.div_ceil(step);
        Self{width,height,step,cols,rows,votes:vec![0;cols*rows]}
    }
    fn classify(p:&[u8])->Cell{
        let (r,g,b)=(p[0] as i32,p[1] as i32,p[2] as i32);
        if (r-121).abs()<=9&&(g-120).abs()<=9&&(b-136).abs()<=12{Cell::Solid}
        else if (r-203).abs()<=10&&(g-201).abs()<=10&&(b-209).abs()<=12{Cell::Free}
        else{Cell::Unknown}
    }
    /// Accumulate only recognizable background colors. Sprites and HUD
    /// are unknown, not obstacles. Stable cells resist one noisy frame.
    pub fn observe(&mut self,rgb:&[u8]){
        if self.width.checked_mul(self.height).and_then(|n|n.checked_mul(3))!=Some(rgb.len()){return;}
        for y in 0..self.rows{for x in 0..self.cols{
            let mut solid=0;let mut free=0;let mut total=0;
            let x0=x*self.step;let y0=y*self.step;
            for dy in [0,self.step/2,self.step-1]{for dx in [0,self.step/2,self.step-1]{
                let xx=(x0+dx).min(self.width-1);let yy=(y0+dy).min(self.height-1);
                let i=(yy*self.width+xx)*3;total+=1;
                match Self::classify(&rgb[i..i+3]){Cell::Solid=>solid+=1,Cell::Free=>free+=1,_=>{}}
            }}
            let vote=&mut self.votes[y*self.cols+x];
            if solid*3>=total*2{*vote=(*vote+1).min(5);}
            else if free*3>=total*2{*vote=(*vote-1).max(-5);}
        }}
    }
    pub fn cell(&self,x:usize,y:usize)->Cell{
        if x>=self.cols||y>=self.rows{return Cell::Unknown;}
        match self.votes[y*self.cols+x]{2..=5=>Cell::Solid,-5..=-2=>Cell::Free,_=>Cell::Unknown}
    }
    pub fn at(&self,p:Point)->Cell{
        if !p.finite()||p.x<0.||p.y<0.||p.x>=self.width as f32||p.y>=self.height as f32{return Cell::Unknown;}
        self.cell(p.x as usize/self.step,p.y as usize/self.step)
    }
    /// Strictly a sampled centerline check; not a swept body collision.
    pub fn crosses_solid(&self,a:Point,b:Point)->bool{
        if !a.finite()||!b.finite(){return true;}
        let n=(a.distance(b)/(self.step as f32*0.5)).ceil().clamp(1.,4096.) as usize;
        (1..=n).any(|i|{let t=i as f32/n as f32;self.at(Point::new(a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t))==Cell::Solid})
    }
    /// Merge contiguous edges. Bool indicates solid lies below the edge
    /// (a potential ground surface rather than a wall or ceiling).
    pub fn boundaries(&self)->Vec<(Point,Point,bool)>{
        let mut lines=Vec::new();let step=self.step as f32;
        for y in 1..self.rows{
            let mut x=0;
            while x<self.cols{
                let a=self.cell(x,y-1);let b=self.cell(x,y);
                if !matches!((a,b),(Cell::Free,Cell::Solid)|(Cell::Solid,Cell::Free)){x+=1;continue;}
                let start=x;x+=1;
                while x<self.cols&&self.cell(x,y-1)==a&&self.cell(x,y)==b{x+=1;}
                lines.push((Point::new(start as f32*step,y as f32*step),Point::new((x*self.step).min(self.width) as f32,y as f32*step),b==Cell::Solid));
            }
        }
        for x in 1..self.cols{
            let mut y=0;
            while y<self.rows{
                let a=self.cell(x-1,y);let b=self.cell(x,y);
                if !matches!((a,b),(Cell::Free,Cell::Solid)|(Cell::Solid,Cell::Free)){y+=1;continue;}
                let start=y;y+=1;
                while y<self.rows&&self.cell(x-1,y)==a&&self.cell(x,y)==b{y+=1;}
                lines.push((Point::new(x as f32*step,start as f32*step),Point::new(x as f32*step,(y*self.step).min(self.height) as f32),false));
            }
        }
        lines
    }
}
#[cfg(test)]mod tests{
    use super::*;
    #[test]fn learns_floor_and_ignores_sprite(){
        let mut t=Terrain::new(8,8,2);let mut rgb=vec![];
        for y in 0..8{for _ in 0..8{rgb.extend_from_slice(if y<4{&[203,201,209]}else{&[121,120,136]});}}
        for _ in 0..3{t.observe(&rgb);}
        assert_eq!(t.at(Point::new(2.,2.)),Cell::Free);assert_eq!(t.at(Point::new(2.,6.)),Cell::Solid);
        assert!(t.crosses_solid(Point::new(2.,2.),Point::new(2.,6.)));
        assert!(t.boundaries().iter().any(|e|e.2));
        t.observe(&vec![0;8*8*3]);assert_eq!(t.at(Point::new(2.,2.)),Cell::Free);
    }
}
