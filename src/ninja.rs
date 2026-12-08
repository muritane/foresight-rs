//! Screenshot-derived N profile. All radii are visual estimates, not engine hitboxes.
use crate::{Point, vision::{ColorProfile, Detection, Detector}};

#[derive(Debug, Default)]
pub struct Scene {
    pub drones: Vec<Detection>,
    pub gold: Vec<Detection>,
    pub mines: Vec<Detection>,
}

fn sized(d: &Detection, scale: f32, low: f32, high: f32) -> bool {
    let w = (d.max.0 - d.min.0 + 1) as f32;
    let h = (d.max.1 - d.min.1 + 1) as f32;
    let low = (low * scale).max(1.0);
    let high = (high * scale).max(low);
    w >= low && h >= low && w <= high && h <= high
        && w/h >= 0.45 && w/h <= 2.2
        && d.area as f32 >= (w*h*0.22).max(2.0)
}

pub fn detect(w: usize, h: usize, rgb: &[u8], scale: f32) -> Scene {
    if w == 0 || h == 0 || w.checked_mul(h).and_then(|n| n.checked_mul(3)) != Some(rgb.len())
        || !scale.is_finite() || scale <= 0.0 { return Scene::default(); }
    let scale = scale.clamp(0.15, 5.0);
    let components = |color, tolerance| ColorProfile { rgb: color, tolerance, min_area: 2 }.detect(w,h,rgb);
    let drones = components([122,204,229],43).into_iter()
        .filter(|d| sized(d,scale,9.,65.)).collect();
    let gold = components([220,175,25],65).into_iter()
        .filter(|d| sized(d,scale,3.,28.)).collect();
    let mines = components([10,10,10],20).into_iter()
        .filter(|d| sized(d,scale,3.,24.) && red_near(d.center,w,h,rgb,scale)).collect();
    Scene { drones,gold,mines }
}

fn red_near(p: Point, w: usize, h: usize, rgb: &[u8], scale: f32) -> bool {
    let r = (10.0 * scale).round().max(4.0) as usize;
    let x = p.x as usize;
    let y = p.y as usize;
    let mut red = 0;
    for yy in y.saturating_sub(r)..=y.saturating_add(r).min(h-1) {
        for xx in x.saturating_sub(r)..=x.saturating_add(r).min(w-1) {
            let i = (yy*w+xx)*3;
            let (a,b,c) = (rgb[i] as i32,rgb[i+1] as i32,rgb[i+2] as i32);
            if a > 50 && a-b > 30 && a-c > 10 { red += 1; }
        }
    }
    red >= (5.0*scale*scale).round().max(2.0) as usize
}

pub fn nearest_gold(scene: &Scene, from: Point, within: f32) -> Option<Point> {
    scene.gold.iter().map(|d| d.center).filter(|p| p.distance(from)<=within)
        .min_by(|a,b| a.distance(from).total_cmp(&b.distance(from)))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn separates_gold_drone_and_mine() {
        let (w,h) = (100,70);
        let mut pixels = vec![203u8;w*h*3];
        let mut rect = |x:usize,y:usize,a:usize,b:usize,c:[u8;3]| {
            for yy in y..y+b { for xx in x..x+a {
                pixels[(yy*w+xx)*3..(yy*w+xx)*3+3].copy_from_slice(&c);
            }}
        };
        rect(10,10,25,25,[122,204,229]);
        rect(40,10,10,10,[220,175,25]);
        rect(65,20,12,12,[150,25,35]);
        rect(67,22,8,8,[10,10,10]);
        let s=detect(w,h,&pixels,1.);
        assert_eq!((s.drones.len(),s.gold.len(),s.mines.len()),(1,1,1));
        assert!(nearest_gold(&s,Point::new(44.,15.),10.).is_some());
        assert!(nearest_gold(&s,Point::new(0.,0.),10.).is_none());
    }
}
