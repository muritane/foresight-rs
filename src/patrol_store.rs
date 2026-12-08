//! Disk cache of confirmed patrols per approximate visual level signature.
//! Never persists a live phase or assumes a restored track is visible.
use crate::{Point,level::{Level,Kind,Drone},patrol::{Patrol,Sample}};
use serde::{Serialize,Deserialize};
use std::{path::Path,fs,io};

const VERSION:u32=1;
#[derive(Clone,Debug,Serialize,Deserialize)]
struct Landmark{kind:Kind,position:Point}
#[derive(Clone,Debug,Serialize,Deserialize)]
struct SavedDrone{id:usize,initial:Point,#[serde(default)] initial_heading:Option<Point>,patterns:Vec<Patrol>,#[serde(default)] attempt:Vec<Sample>,#[serde(default)] coverage:crate::route::Coverage}
#[derive(Clone,Debug,Serialize,Deserialize)]
struct Entry{
    width:i32,height:i32,scale:f32,landmarks:Vec<Landmark>,drones:Vec<SavedDrone>,
    #[serde(default)] config_key:Option<String>,
}
#[derive(Debug,Serialize,Deserialize)]
pub struct Cache{version:u32,entries:Vec<Entry>}
impl Default for Cache{fn default()->Self{Self{version:VERSION,entries:vec![]}}}

fn valid_pattern(p:&Patrol)->bool{
    p.period.is_finite()&&(0.8..=40.0).contains(&p.period)&&p.fit_error.is_finite()&&p.fit_error>=0.
        &&(2..=241).contains(&p.samples.len())&&(2..=241).contains(&p.polyline.len())
        &&p.polyline.iter().all(|q|q.finite())&&p.samples.iter().all(|s|s.time.is_finite()&&s.position.finite())
        &&p.samples.first().is_some_and(|s|s.time.abs()<1e-6)
        &&p.samples.last().is_some_and(|s|(s.time-p.period).abs()<1e-6)
        &&p.samples.windows(2).all(|s|s[0].time<s[1].time)
}
fn valid_entry(e:&Entry)->bool{
    e.width>0&&e.height>0&&e.scale.is_finite()&&e.scale>0.
        &&(1..=4096).contains(&e.landmarks.len())&&e.landmarks.iter().all(|l|l.position.finite())
        &&e.drones.len()<=128&&e.drones.iter().all(|d|d.id>0&&d.initial.finite()
            &&d.patterns.len()<=4&&d.patterns.iter().all(valid_pattern)
            &&d.coverage.valid()&&d.attempt.len()<=800&&d.attempt.iter().all(|s|s.time.is_finite()&&(0. ..=60.).contains(&s.time)&&s.position.finite())
            &&d.attempt.windows(2).all(|s|s[0].time<s[1].time))
        &&e.drones.iter().enumerate().all(|(i,d)|!e.drones[..i].iter().any(|x|x.id==d.id))
}
fn signature(level:&Level,w:i32,h:i32,s:f32)->Entry{
    Entry{width:w,height:h,scale:s,config_key:None,
        landmarks:level.statics.iter().map(|o|Landmark{kind:o.kind,position:o.position}).collect(),
        drones:level.drones.iter().map(|d|SavedDrone{id:d.id,initial:d.initial,initial_heading:d.initial_heading,patterns:d.patrol.patterns.clone(),attempt:d.attempts.best.clone(),coverage:d.patrol.coverage.clone()}).collect()}
}
fn matches(a:&Entry,b:&Entry)->bool{
    if a.width!=b.width||a.height!=b.height||(a.scale-b.scale).abs()>0.02
        ||a.landmarks.len()!=b.landmarks.len()||a.drones.len()!=b.drones.len(){return false;}
    // One-to-one landmark agreement, tolerant of a few pixels of detector
    // jitter. Gold inventory must be complete, so calibrate at level start.
    let tol=(4.*a.scale).max(2.);
    let mut used=vec![false;b.landmarks.len()];
    for l in &a.landmarks{
        let Some((j,_))=b.landmarks.iter().enumerate().filter(|(j,r)|!used[*j]&&l.kind==r.kind)
            .filter_map(|(j,r)|{let d=l.position.distance(r.position);(d<=tol).then_some((j,d))})
            .min_by(|a,b|a.1.total_cmp(&b.1))else{return false;};
        used[j]=true;
    }
    let scale=a.scale;
    let a:Vec<_>=a.drones.iter().map(|d|(d.initial,d.initial_heading)).collect();
    let b:Vec<_>=b.drones.iter().map(|d|(d.initial,d.initial_heading)).collect();
    crate::bootstrap::match_formation(&a,&b,scale,25.).is_some()
}
// Deterministic visual key from normalized static landmarks and inventory.
// Cache matching supplies tolerance; once assigned a key never changes on merge.
fn visual_key(e:&Entry)->String{
    let mut rows:Vec<_>=e.landmarks.iter().map(|l|{
        let k=match l.kind{Kind::Gold=>0,Kind::Mine=>1,Kind::Door=>2,Kind::Switch=>3};
        (k,(l.position.x/e.scale/8.).round() as i32,(l.position.y/e.scale/8.).round() as i32)
    }).collect();
    rows.extend(e.drones.iter().map(|d|(4,(d.initial.x/e.scale/8.).round() as i32,(d.initial.y/e.scale/8.).round() as i32)));
    rows.sort_unstable();
    let mut hash=0xcbf29ce484222325u64;
    for n in [e.width,e.height,e.drones.len() as i32,rows.len() as i32].into_iter().chain(rows.into_iter().flat_map(|(a,b,c)|[a,b,c])){
        for byte in n.to_le_bytes(){hash^=byte as u64;hash=hash.wrapping_mul(0x100000001b3);}
    }
    format!("level-{hash:016x}")
}
impl Cache{
    pub fn configuration_key(&self,level:&Level,w:i32,h:i32,s:f32)->Result<String,String>{
        let sig=signature(level,w,h,s);if !valid_entry(&sig){return Err("level inventory not calibrated".into());}
        let mut m=self.entries.iter().filter(|e|matches(e,&sig));
        if let Some(e)=m.next(){if m.next().is_some(){return Err("ambiguous cached level identity".into());}return Ok(e.config_key.clone().unwrap_or_else(||visual_key(e)));}
        Ok(visual_key(&sig))
    }
    pub fn load(path:&Path)->io::Result<Self>{
        match fs::metadata(path){
            Ok(m) if m.len()>32*1024*1024=>return Err(io::Error::new(io::ErrorKind::InvalidData,"patrol cache too large")),
            Err(e) if e.kind()==io::ErrorKind::NotFound=>return Ok(Self::default()),
            Err(e)=>return Err(e),_=>{}
        }
        let mut c:Self=serde_json::from_slice(&fs::read(path)?).map_err(io::Error::other)?;
        if c.version!=VERSION{return Err(io::Error::new(io::ErrorKind::InvalidData,"unsupported patrol cache version"));}
        c.entries.retain(valid_entry);Ok(c)
    }
    pub fn save(&self,path:&Path)->io::Result<()>{
        use std::io::Write;
        let tmp=path.with_extension("tmp");
        let mut f=fs::File::create(&tmp)?;
        serde_json::to_writer(&mut f,self).map_err(io::Error::other)?;
        f.flush()?;f.sync_all()?;drop(f);
        fs::rename(tmp,path)
    }
    /// Restore saved IDs and route hypotheses together. The next live frame
    /// globally assigns observations to these rows; never trust sorted order.
    pub fn restore(&self,level:&mut Level,w:i32,h:i32,s:f32)->usize{
        let sig=signature(level,w,h,s);if !valid_entry(&sig){return 0;}
        let mut candidates=self.entries.iter().filter(|e|matches(e,&sig));
        let Some(e)=candidates.next()else{return 0;};
        if candidates.next().is_some(){return 0;}
        if level.seed_verified{
            let a:Vec<_>=e.drones.iter().map(|d|(d.initial,d.initial_heading)).collect();
            let b:Vec<_>=level.drones.iter().map(|d|(d.initial,d.initial_heading)).collect();
            let Some(m)=crate::bootstrap::match_formation(&a,&b,s,25.)else{return 0;};
            if e.drones.iter().any(|d|level.statics.iter().any(|o|o.id==d.id)){return 0;}
            let mut count=0;
            for (saved,j) in e.drones.iter().zip(m){
                let d=&mut level.drones[j];d.id=saved.id;d.initial=saved.initial;d.initial_heading=saved.initial_heading;
                d.patrol.patterns=saved.patterns.clone();d.attempts.best=saved.attempt.clone();d.patrol.coverage=saved.coverage.clone();
                if d.patrol.coverage.edges.is_empty(){d.patrol.coverage.add_recording(&d.attempts.best,s);}
                if !d.patrol.patterns.is_empty()||!d.attempts.best.is_empty()||!d.patrol.coverage.edges.is_empty(){count+=1;}
            }
            return count;
        }
        let mut drones=Vec::new();
        for saved in &e.drones{
            // Static IDs are assigned first; avoid collisions if the stored
            // file was edited or a different detector version is used.
            if level.statics.iter().any(|o|o.id==saved.id){return 0;}
            let mut d=Drone::new(saved.id,saved.initial);
            d.initial_heading=saved.initial_heading;d.visible=false;d.patrol.patterns=saved.patterns.clone();d.attempts.best=saved.attempt.clone();d.patrol.coverage=saved.coverage.clone();
            if d.patrol.coverage.edges.is_empty(){d.patrol.coverage.add_recording(&d.attempts.best,s);}
            drones.push(d);
        }
        let count=drones.iter().filter(|d|!d.patrol.patterns.is_empty()||!d.attempts.best.is_empty()||!d.patrol.coverage.edges.is_empty()).count();
        if count>0{level.drones=drones;}
        count
    }
    /// Update only when confirmed models change. Never replace a nonempty
    /// cache with a calibration containing no learned routes.
    pub fn remember(&mut self,level:&Level,w:i32,h:i32,s:f32)->bool{
        if !level.locked{return false;}
        let mut entry=signature(level,w,h,s);
        if !valid_entry(&entry)||(!level.seed_verified&&entry.drones.iter().all(|d|d.patterns.is_empty()&&d.attempt.is_empty()&&d.coverage.edges.is_empty())){return false;}
        entry.config_key=Some(visual_key(&entry));
        let indices:Vec<_>=self.entries.iter().enumerate().filter(|(_,e)|matches(e,&entry)).map(|(i,_)|i).collect();
        if indices.len()>1{return false;}
        if let Some(&i)=indices.first(){
            let old=&self.entries[i];
            // Restore is expected before learning; protect saved routes if
            // any individual unit has not yet been recovered.
            let mut merged=entry;
            merged.config_key=Some(old.config_key.clone().unwrap_or_else(||visual_key(old)));
            for d in &mut merged.drones{
                if let Some(previous)=old.drones.iter().find(|p|p.id==d.id){
                    if d.patterns.is_empty(){d.patterns=previous.patterns.clone();}
                    if d.coverage.edges.is_empty(){d.coverage=previous.coverage.clone();}
                    if d.attempt.last().map_or(0.,|s|s.time)<previous.attempt.last().map_or(0.,|s|s.time){d.attempt=previous.attempt.clone();}
                }
            }
            if serde_json::to_vec(old).ok()==serde_json::to_vec(&merged).ok(){return false;}
            self.entries[i]=merged;
        }else{
            if self.entries.len()>=64{self.entries.remove(0);}
            self.entries.push(entry);
        }
        true
    }
}
#[cfg(test)]mod tests{
    use super::*;use crate::{level::StaticObject,patrol::Sample};
    fn level()->Level{
        let mut l=Level::default();l.locked=true;
        for i in 0..3{l.statics.push(StaticObject{id:i+1,kind:Kind::Gold,position:Point::new(i as f32*24.,50.),collected:false,missing:0});}
        let mut d=Drone::new(4,Point::new(30.,80.));
        let p=Point::new(30.,80.);let q=Point::new(90.,80.);
        d.patrol.patterns.push(Patrol{period:2.,polyline:vec![p,q,p],samples:vec![Sample{time:0.,position:p},Sample{time:1.,position:q},Sample{time:2.,position:p}],fit_error:0.});
        l.drones.push(d);l
    }
    #[test]fn restores_unaligned_and_rejects_other_level(){
        let a=level();let mut c=Cache::default();assert!(c.remember(&a,1920,704,1.));assert!(!c.remember(&a,1920,704,1.));
        let mut b=level();b.drones[0].patrol.patterns.clear();assert_eq!(c.restore(&mut b,1920,704,1.),1);
        assert!(!b.drones[0].visible);assert!(b.drones[0].patrol.predict(0.,0.5).is_none());
        b.statics[0].position.x+=20.;assert_eq!(c.restore(&mut b,1920,704,1.),0);
    }
    #[test]fn saves_partial_opening_without_closed_loop(){
        let mut a=level();a.drones[0].patrol.patterns.clear();
        for i in 0..20{a.drones[0].attempts.record(i as f64*0.1,Point::new(30.+i as f32,80.));}
        a.drones[0].attempts.finish(1.);
        let mut c=Cache::default();assert!(c.remember(&a,1920,704,1.));
        let c:Cache=serde_json::from_slice(&serde_json::to_vec(&c).unwrap()).unwrap();
        let mut b=level();b.drones[0].patrol.patterns.clear();
        assert_eq!(c.restore(&mut b,1920,704,1.),1);
        assert!(b.drones[0].patrol.patterns.is_empty());
        assert_eq!(b.drones[0].attempts.best.len(),20);
    }
    #[test]fn persists_compact_coverage_without_period_or_attempt(){
        let mut a=level();let d=&mut a.drones[0];
        d.patrol.patterns.clear();
        for i in 0..21{d.patrol.coverage.observe(Point::new(30.+i as f32*3.,80.),i as f64*0.1,1.);}
        assert_eq!(d.patrol.coverage.edges.len(),1);
        let mut c=Cache::default();assert!(c.remember(&a,1920,704,1.));
        let c:Cache=serde_json::from_slice(&serde_json::to_vec(&c).unwrap()).unwrap();
        let mut b=level();b.drones[0].patrol.patterns.clear();
        assert_eq!(c.restore(&mut b,1920,704,1.),1);
        assert_eq!(b.drones[0].patrol.coverage.edges.len(),1);
        assert!(b.drones[0].patrol.patterns.is_empty());
    }
    #[test]fn verified_restore_uses_opening_positions_not_vector_order(){
        let mut a=level();let mut second=Drone::new(5,Point::new(160.,80.));
        a.drones[0].initial_heading=Some(Point::new(1.,0.));
        second.initial_heading=Some(Point::new(-1.,0.));a.drones.push(second);
        let mut c=Cache::default();assert!(c.remember(&a,1920,704,1.));
        let mut b=level();b.drones[0].patrol.patterns.clear();b.drones.push(Drone::new(5,Point::new(160.,80.)));
        b.drones.reverse();b.seed_verified=true;
        b.drones[1].position.x+=5.;
        assert_eq!(c.restore(&mut b,1920,704,1.),1);
        assert_eq!(b.drones[1].id,4);
        assert!(b.drones[1].visible);
        assert_eq!(b.drones[1].position,Point::new(35.,80.));
        assert_eq!(b.drones[1].patrol.patterns.len(),1);
    }
    #[test]fn different_opening_formation_has_different_key(){
        let mut a=level();let c=Cache::default();
        let key=c.configuration_key(&a,1920,704,1.).unwrap();
        a.drones[0].initial.x+=100.;
        assert_ne!(key,c.configuration_key(&a,1920,704,1.).unwrap());
    }
    #[test]fn configuration_key_survives_tolerated_jitter(){
        let mut a=level();let mut c=Cache::default();
        let key=c.configuration_key(&a,1920,704,1.).unwrap();assert!(c.remember(&a,1920,704,1.));
        a.statics[0].position.x+=2.;
        assert_eq!(c.configuration_key(&a,1920,704,1.).unwrap(),key);
        c.remember(&a,1920,704,1.);assert_eq!(c.configuration_key(&a,1920,704,1.).unwrap(),key);
    }
    #[test]fn json_roundtrip(){
        let mut c=Cache::default();c.remember(&level(),1920,704,1.);
        let bytes=serde_json::to_vec(&c).unwrap();
        let other:Cache=serde_json::from_slice(&bytes).unwrap();assert!(valid_entry(&other.entries[0]));
    }
}
