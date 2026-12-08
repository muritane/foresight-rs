//! Layered model settings. The live detector remains the classic-N adapter.
use crate::player_plan::Physics;
use serde::{Serialize,Deserialize};
use serde_json::Value;
use std::{path::{Path,PathBuf},fs};
pub const PROFILE:&str="n-classic";
#[derive(Clone,Copy,Debug,Serialize,Deserialize)]
#[serde(default,deny_unknown_fields)]
pub struct Search{
    pub beam_width:usize,pub parent_budget:usize,pub position_resolution:f32,pub velocity_resolution:f32,
    pub diversity_cell:f32,pub per_cell:usize,pub probe_radius:f32,
    pub horizon_seconds:u32,pub stop_on_goal:bool,pub work_ms:u32,
}
impl Default for Search{fn default()->Self{Self{beam_width:192,parent_budget:384,position_resolution:8.,velocity_resolution:45.,diversity_cell:28.,per_cell:6,probe_radius:18.,horizon_seconds:60,stop_on_goal:true,work_ms:20}}}
impl Search{
    pub fn validate(self)->Result<Self,String>{
        if !(1..=60).contains(&self.horizon_seconds)||!(8..=768).contains(&self.beam_width)||!(1..=768).contains(&self.parent_budget)||!(1..=100).contains(&self.work_ms)||!(1..=64).contains(&self.per_cell)
          ||[self.position_resolution,self.velocity_resolution,self.diversity_cell,self.probe_radius].iter().any(|v|!v.is_finite()||*v<1.||*v>500.){
            return Err("search settings outside supported bounds".into());
        }Ok(self)
    }
}
#[derive(Clone,Copy,Debug,Default,Serialize,Deserialize)]
#[serde(default,deny_unknown_fields)]
pub struct Model{pub physics:Physics,pub search:Search}
fn merge(base:&mut Value,patch:Value)->Result<(),String>{
    let obj=patch.as_object().ok_or("settings must be a JSON object")?;
    let dst=base.as_object_mut().ok_or("settings base must be an object")?;
    for (key,v) in obj{
        let old=dst.get_mut(key).ok_or_else(||format!("unknown setting {key}"))?;
        if old.is_object(){merge(old,v.clone()).map_err(|e|format!("{key}.{e}"))?;}
        else{*old=v.clone();}
    }Ok(())
}
fn apply(path:&Path,base:&mut Value,legacy:bool)->Result<(),String>{
    match fs::read_to_string(path){
        Ok(raw)=>{
            let v:Value=serde_json::from_str(raw.trim_start_matches('\u{feff}')).map_err(|e|format!("{}: {e}",path.display()))?;
            let patch=if legacy{serde_json::json!({"physics":v})}else{v};
            merge(base,patch).map_err(|e|format!("{}: {e}",path.display()))
        }
        Err(e) if e.kind()==std::io::ErrorKind::NotFound=>Ok(()),
        Err(e)=>Err(format!("{}: {e}",path.display())),
    }
}
pub fn profile_path(root:&Path)->PathBuf{root.join("config/profiles").join(format!("{PROFILE}.json"))}
pub fn level_path(root:&Path,key:&str)->PathBuf{root.join("config/levels").join(PROFILE).join(format!("{key}.json"))}
pub fn ensure_override(path:&Path)->Result<(),String>{
    use std::io::Write;
    if let Some(parent)=path.parent(){fs::create_dir_all(parent).map_err(|e|e.to_string())?;}
    match fs::OpenOptions::new().write(true).create_new(true).open(path){
        Ok(mut f)=>f.write_all(b"{}\n").map_err(|e|e.to_string()),
        Err(e) if e.kind()==std::io::ErrorKind::AlreadyExists=>Ok(()),
        Err(e)=>Err(e.to_string()),
    }
}
impl Model{
    pub fn resolve(root:&Path,level:Option<&str>)->Result<Self,String>{
        let mut v=serde_json::to_value(Self::default()).map_err(|e|e.to_string())?;
        let defaults:Value=serde_json::from_str(include_str!("../profiles/n-classic/defaults.json")).map_err(|e|e.to_string())?;
        merge(&mut v,defaults)?;
        apply(&root.join("foresight-physics.json"),&mut v,true)?;
        apply(&profile_path(root),&mut v,false)?;
        if let Some(key)=level{
            if key.is_empty()||!key.bytes().all(|b|b.is_ascii_alphanumeric()||b==b'-'){return Err("invalid visual level key".into());}
            apply(&level_path(root,key),&mut v,false)?;
        }
        let m:Self=serde_json::from_value(v).map_err(|e|e.to_string())?;
        Ok(Self{physics:m.physics.validate()?,search:m.search.validate()?})
    }
}
#[cfg(test)]mod tests{
    use super::*;
    #[test]fn partial_override_preserves_siblings_and_rejects_typo(){
        let mut v=serde_json::to_value(Model::default()).unwrap();
        merge(&mut v,serde_json::json!({"physics":{"gravity":900,"drone_contact":10}})).unwrap();
        merge(&mut v,serde_json::json!({"physics":{"gravity":800},"search":{"beam_width":96}})).unwrap();
        let m:Model=serde_json::from_value(v.clone()).unwrap();
        assert_eq!(m.physics.gravity,800.);assert_eq!(m.physics.drone_contact,10.);assert_eq!(m.search.beam_width,96);
        assert_eq!(m.physics.jump_speed,Physics::default().jump_speed);
        assert_eq!(m.search.horizon_seconds,60);assert!(m.search.stop_on_goal);
        assert!(Search{horizon_seconds:61,..Search::default()}.validate().is_err());
        assert!(merge(&mut v,serde_json::json!({"physics":{"typo":4}})).is_err());
    }
    #[test]fn actual_file_precedence(){
        let root=std::env::temp_dir().join(format!("foresight-model-{}",std::process::id()));
        let _=fs::remove_dir_all(&root);fs::create_dir_all(&root).unwrap();
        fs::write(root.join("foresight-physics.json"),r#"{"gravity":850,"jump_speed":400}"#).unwrap();
        let a=profile_path(&root);ensure_override(&a).unwrap();fs::write(&a,r#"{"physics":{"gravity":900,"drone_contact":12}}"#).unwrap();
        let b=level_path(&root,"level-test");ensure_override(&b).unwrap();fs::write(&b,r#"{"physics":{"gravity":950},"search":{"beam_width":64}}"#).unwrap();
        let m=Model::resolve(&root,Some("level-test")).unwrap();
        assert_eq!(m.physics.gravity,950.);assert_eq!(m.physics.jump_speed,400.);assert_eq!(m.physics.drone_contact,12.);assert_eq!(m.search.beam_width,64);
        ensure_override(&b).unwrap();assert_eq!(Model::resolve(&root,Some("level-test")).unwrap().physics.gravity,950.);
        fs::remove_dir_all(root).unwrap();
    }
}
