pub mod motion;
pub mod navigation;
pub mod vision;
pub mod geometry;

#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Point { pub x: f32, pub y: f32 }
impl Point {
    pub const fn new(x: f32, y: f32) -> Self { Self { x, y } }
    pub fn distance(self, other: Self) -> f32 { (self.x-other.x).hypot(self.y-other.y) }
    pub fn finite(self) -> bool { self.x.is_finite() && self.y.is_finite() }
}

pub mod ninja;
pub mod tracking;

pub mod level;

pub mod patrol;

pub mod assignment;
pub mod patrol_store;

pub mod terrain;

pub mod spatial_graph;
pub mod timeline;

pub mod encounter;

pub mod attempt;
pub mod opportunity;

pub mod heading;

pub mod sprite;

pub mod route;

pub mod bootstrap;

pub mod keybindings;

pub mod player_plan;

pub mod model_config;
