//! Generic nearest-neighbor association of timestamped point detections.
use crate::{Point, motion::{Observation, Track}};

#[derive(Clone, Debug)]
pub struct Tracked {
    pub id: u64,
    pub state: Track,
    pub observations: usize,
}

#[derive(Default)]
pub struct Tracker {
    pub tracks: Vec<Tracked>,
    next_id: u64,
}

impl Tracker {
    pub fn clear(&mut self) { self.tracks.clear(); }
    pub fn update(&mut self, detections: &[Point], now: f64, gate: f32) {
        if !now.is_finite() || !gate.is_finite() || gate<=0.0 { return; }
        self.tracks.retain(|t| now>=t.state.time && now-t.state.time<=0.5);
        let mut pairs=Vec::new();
        for (i,t) in self.tracks.iter().enumerate() {
            let dt=(now-t.state.time) as f32;
            let predicted=Point::new(t.state.position.x+t.state.velocity.x*dt,
                                     t.state.position.y+t.state.velocity.y*dt);
            for (j,p) in detections.iter().enumerate() {
                let d=predicted.distance(*p);
                if d<=gate { pairs.push((d,i,j)); }
            }
        }
        pairs.sort_by(|a,b| a.0.total_cmp(&b.0));
        let mut used_tracks=vec![false;self.tracks.len()];
        let mut used_detections=vec![false;detections.len()];
        for (_,i,j) in pairs {
            if used_tracks[i] || used_detections[j] { continue; }
            let t=&mut self.tracks[i];
            if t.state.observe(Observation{position:detections[j],time:now},0.45) {
                t.observations+=1;
            }
            used_tracks[i]=true;
            used_detections[j]=true;
        }
        for (j,&position) in detections.iter().enumerate() {
            if used_detections[j] || !position.finite() { continue; }
            self.next_id=self.next_id.wrapping_add(1);
            self.tracks.push(Tracked{id:self.next_id,state:Track::new(Observation{position,time:now}),observations:1});
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test] fn keeps_ids_and_expires() {
        let mut t=Tracker::default();
        t.update(&[Point::new(10.,0.),Point::new(80.,0.)],0.,20.);
        let first=t.tracks[0].id;
        t.update(&[Point::new(81.,0.),Point::new(12.,0.)],0.1,20.);
        assert_eq!(t.tracks[0].id,first);
        assert_eq!(t.tracks[0].state.position,Point::new(12.,0.));
        assert_eq!(t.tracks[0].observations,2);
        t.update(&[],0.7,20.);
        assert!(t.tracks.is_empty());
    }
}
