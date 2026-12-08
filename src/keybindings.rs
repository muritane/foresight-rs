//! Named input actions and a portable, validated keyboard configuration.
//! Key codes use Windows VK numbering; no OS calls in this module.
use std::{collections::BTreeMap,fs,io::Write,path::Path};
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
#[repr(usize)]
pub enum Action{SaveFrame,CaptureMode,ScaleDown,ScaleUp,SeedNinja,SelectTarget,ToggleOverlay,Attach,Recalibrate,Exit,Guide,PatrolDisplay,Terrain,Timeline,PatrolGraph,TimelineBack,TimelineForward,TimelineHome,OpportunityGrid,Probe,LiveTimeline,TimelineScrub,GameJump,PlayerPlan,PlanOrigin,PlanFollow,PlanDebug,ModelReload,SolutionOverlay}
impl Action{
    pub const ALL:[Self;29]=[Self::SaveFrame,Self::CaptureMode,Self::ScaleDown,Self::ScaleUp,Self::SeedNinja,Self::SelectTarget,Self::ToggleOverlay,Self::Attach,Self::Recalibrate,Self::Exit,Self::Guide,Self::PatrolDisplay,Self::Terrain,Self::Timeline,Self::PatrolGraph,Self::TimelineBack,Self::TimelineForward,Self::TimelineHome,Self::OpportunityGrid,Self::Probe,Self::LiveTimeline,Self::TimelineScrub,Self::GameJump,Self::PlayerPlan,Self::PlanOrigin,Self::PlanFollow,Self::PlanDebug,Self::ModelReload,Self::SolutionOverlay];
    pub fn name(self)->&'static str{match self{Self::SaveFrame=>"save_frame",Self::CaptureMode=>"capture_mode",Self::ScaleDown=>"scale_down",Self::ScaleUp=>"scale_up",Self::SeedNinja=>"seed_ninja",Self::SelectTarget=>"select_target",Self::ToggleOverlay=>"toggle_overlay",Self::Attach=>"attach",Self::Recalibrate=>"recalibrate",Self::Exit=>"exit",Self::Guide=>"guide",Self::PatrolDisplay=>"patrol_display",Self::Terrain=>"terrain",Self::Timeline=>"timeline",Self::PatrolGraph=>"patrol_graph",Self::TimelineBack=>"timeline_back",Self::TimelineForward=>"timeline_forward",Self::TimelineHome=>"timeline_home",Self::OpportunityGrid=>"opportunity_grid",Self::Probe=>"probe",Self::LiveTimeline=>"live_timeline",Self::TimelineScrub=>"timeline_scrub",Self::GameJump=>"game_jump",Self::PlayerPlan=>"player_plan",Self::PlanOrigin=>"plan_origin",Self::PlanFollow=>"plan_follow",Self::PlanDebug=>"plan_debug",Self::ModelReload=>"model_reload",Self::SolutionOverlay=>"solution_overlay"}}
    fn default_key(self)->&'static str{match self{Self::SaveFrame=>"F3",Self::CaptureMode=>"F4",Self::ScaleDown=>"F5",Self::ScaleUp=>"F6",Self::SeedNinja=>"F7",Self::SelectTarget=>"F8",Self::ToggleOverlay=>"F9",Self::Attach=>"F10",Self::Recalibrate=>"F11",Self::Exit=>"F12",Self::Guide=>"X",Self::PatrolDisplay=>"F2",Self::Terrain=>"F1",Self::Timeline=>"T",Self::PatrolGraph=>"G",Self::TimelineBack=>"OEM_4",Self::TimelineForward=>"OEM_6",Self::TimelineHome=>"HOME",Self::OpportunityGrid=>"O",Self::Probe=>"P",Self::LiveTimeline=>"SHIFT+T",Self::TimelineScrub=>"CTRL",Self::GameJump=>"Z",Self::PlayerPlan=>"B",Self::PlanOrigin=>"M",Self::PlanFollow=>"CTRL+B",Self::PlanDebug=>"V",Self::ModelReload=>"U",Self::SolutionOverlay=>"S"}}
}
pub const N:usize=Action::ALL.len();
pub const CTRL:u8=1;pub const SHIFT:u8=2;pub const ALT:u8=4;
fn modifier(key:i32)->u8{match key{0x11=>CTRL,0x10=>SHIFT,0x12=>ALT,_=>0}}
fn key_code(name:&str)->Option<i32>{
    let s=name.trim().to_ascii_uppercase();
    if s.len()==1&&s.as_bytes()[0].is_ascii_alphanumeric(){return Some(s.as_bytes()[0] as i32);}
    if let Some(n)=s.strip_prefix('F').and_then(|n|n.parse::<i32>().ok()){if (1..=24).contains(&n){return Some(0x6f+n);}}
    if let Some(n)=s.strip_prefix("NUMPAD").and_then(|n|n.parse::<i32>().ok()){if (0..=9).contains(&n){return Some(0x60+n);}}
    Some(match s.as_str(){
        "CTRL"|"CONTROL"=>0x11,"SHIFT"=>0x10,"ALT"=>0x12,
        "SPACE"=>0x20,"ENTER"|"RETURN"=>0x0d,"ESC"|"ESCAPE"=>0x1b,"TAB"=>9,"BACKSPACE"=>8,
        "LEFT"=>0x25,"UP"=>0x26,"RIGHT"=>0x27,"DOWN"=>0x28,"HOME"=>0x24,"END"=>0x23,
        "PAGEUP"=>0x21,"PAGEDOWN"=>0x22,"INSERT"=>0x2d,"DELETE"=>0x2e,
        "OEM_1"=>0xba,"OEM_PLUS"=>0xbb,"OEM_COMMA"=>0xbc,"OEM_MINUS"=>0xbd,"OEM_PERIOD"=>0xbe,
        "OEM_2"=>0xbf,"OEM_3"=>0xc0,"OEM_4"|"["=>0xdb,"OEM_5"=>0xdc,"OEM_6"|"]"=>0xdd,"OEM_7"=>0xde,"OEM_102"=>0xe2,
        _=>return None,
    })
}
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub struct Chord{pub key:i32,pub mods:u8}
impl Chord{
    pub fn parse(raw:&str)->Result<Self,String>{
        let mut mods=0;let mut key=None;
        for token in raw.split('+'){
            let k=key_code(token).ok_or_else(||format!("unknown key {:?}",token))?;
            let m=modifier(k);
            if m!=0{if mods&m!=0{return Err("duplicate modifier".into());}mods|=m;}
            else if key.replace(k).is_some(){return Err("only one non-modifier key allowed".into());}
        }
        let key=match key{
            Some(k)=>k,
            None=>match mods{CTRL=>0x11,SHIFT=>0x10,ALT=>0x12,_=>return Err("use a key or a single modifier".into())},
        };
        Ok(Self{key,mods:mods&!modifier(key)})
    }
    pub fn down(self,mods:u8,mut read:impl FnMut(i32)->bool)->bool{
        mods==(self.mods|modifier(self.key))&&read(self.key)
    }
}
#[derive(Clone,Debug)]
pub struct Bindings{names:[String;N],chords:[Option<Chord>;N]}
impl Default for Bindings{
    fn default()->Self{Self::parse("{}").expect("valid defaults")}
}
impl Bindings{
    pub fn parse(raw:&str)->Result<Self,String>{
        let map:BTreeMap<String,Option<String>>=serde_json::from_str(raw.trim_start_matches('\u{feff}')).map_err(|e|e.to_string())?;
        for key in map.keys(){if !Action::ALL.iter().any(|a|a.name()==key){return Err(format!("unknown action {key}"));}}
        let mut names=std::array::from_fn(|_|String::new());
        let mut chords=[None;N];
        for a in Action::ALL{
            let i=a as usize;
            let name=match map.get(a.name()){Some(None)=>None,Some(Some(s))=>Some(s.as_str()),None=>Some(a.default_key())};
            if let Some(name)=name{
                let c=Chord::parse(name).map_err(|e|format!("{}: {e}",a.name()))?;
                if let Some(j)=chords[..i].iter().position(|v|*v==Some(c)){
                    return Err(format!("{} conflicts with {}",a.name(),Action::ALL[j].name()));
                }
                chords[i]=Some(c);names[i]=name.trim().to_ascii_uppercase();
            }else{
                if matches!(a,Action::GameJump|Action::Exit){return Err(format!("{} cannot be disabled",a.name()));}
                names[i]="OFF".into();
            }
        }
        // A modifier-only jump would also trigger while constructing a
        // chord. Disallow chords using that modifier to avoid false resets.
        let jump=chords[Action::GameJump as usize].unwrap();
        let m=modifier(jump.key);
        if m!=0&&chords.iter().enumerate().any(|(i,c)|i!=Action::GameJump as usize&&c.is_some_and(|c|c.mods&m!=0)){
            return Err("modifier-only game_jump conflicts with a chord; remap the chord too".into());
        }
        Ok(Self{names,chords})
    }
    pub fn name(&self,a:Action)->&str{&self.names[a as usize]}
    pub fn chord(&self,a:Action)->Option<Chord>{self.chords[a as usize]}
    pub fn describe(&self)->String{Action::ALL.iter().map(|&a|format!("  {:22} {}",a.name(),self.name(a))).collect::<Vec<_>>().join("\n")}
    pub fn default_json()->String{
        let map:BTreeMap<_,_>=Action::ALL.iter().map(|&a|(a.name(),a.default_key())).collect();
        serde_json::to_string_pretty(&map).expect("serializable defaults")+"\n"
    }
    /// Create a personal file only when missing; never overwrite user edits.
    pub fn read_or_create(path:&Path)->Result<String,String>{
        match fs::read_to_string(path){
            Ok(raw)=>Ok(raw),
            Err(e) if e.kind()==std::io::ErrorKind::NotFound=>{
                let raw=Self::default_json();
                match fs::OpenOptions::new().write(true).create_new(true).open(path){
                    Ok(mut f)=>{f.write_all(raw.as_bytes()).map_err(|e|e.to_string())?;Ok(raw)}
                    Err(e) if e.kind()==std::io::ErrorKind::AlreadyExists=>fs::read_to_string(path).map_err(|e|e.to_string()),
                    Err(e)=>Err(e.to_string()),
                }
            }
            Err(e)=>Err(e.to_string()),
        }
    }
}
#[cfg(test)]mod tests{
    use super::*;
    #[test]fn defaults_and_partial_override(){
        let d=Bindings::default();assert_eq!(d.name(Action::GameJump),"Z");
        let b=Bindings::parse(r#"{"game_jump":"SPACE","timeline":"CTRL+T","patrol_graph":null}"#).unwrap();
        assert_eq!(b.name(Action::GameJump),"SPACE");assert_eq!(b.name(Action::Exit),"F12");assert!(b.chord(Action::PatrolGraph).is_none());
        assert_eq!(Bindings::parse(&Bindings::default_json()).unwrap().chords,d.chords);
    }
    #[test]fn rejects_conflicts_and_typos(){
        assert!(Bindings::parse(r#"{"game_jump":"T"}"#).is_err());
        assert!(Bindings::parse(r#"{"game_jmp":"Z"}"#).is_err());
        assert!(Bindings::parse(r#"{"game_jump":"SHIFT"}"#).is_err());
        assert!(Bindings::parse(r#"{"game_jump":"SHIFT","live_timeline":"CTRL+T"}"#).is_ok());
        assert!(Bindings::parse(r#"{"exit":null}"#).is_err());
        assert!(Chord::parse("Q+W").is_err());
    }
    #[test]fn exact_modifiers_distinguish_timeline_actions(){
        let plain=Chord::parse("T").unwrap();let shifted=Chord::parse("SHIFT+T").unwrap();
        assert!(plain.down(0,|_|true));assert!(!plain.down(SHIFT,|_|true));
        assert!(shifted.down(SHIFT,|_|true));assert!(!shifted.down(0,|_|true));
        assert!(Chord::parse("CTRL").unwrap().down(CTRL,|_|true));
    }
}
