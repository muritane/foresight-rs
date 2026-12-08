//! Shared spatial graph with per-patrol directed timed traversals.
//! A shared node does not imply a drone can switch patrols.
use crate::{Point,level::Level,patrol::Patrol};
use std::collections::{BTreeMap,BTreeSet};

#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord,Hash)]
pub struct NodeId(pub i32,pub i32);
#[derive(Clone,Copy,Debug)]
pub struct SpatialGrid { pub spacing:f32 }
impl SpatialGrid {
    pub fn new(spacing:f32)->Self{Self{spacing:if spacing.is_finite(){spacing.max(1.)}else{1.}}}
    pub fn node(self,p:Point)->NodeId{
        NodeId((p.x/self.spacing).round() as i32,(p.y/self.spacing).round() as i32)
    }
    pub fn position(self,n:NodeId)->Point{Point::new(n.0 as f32*self.spacing,n.1 as f32*self.spacing)}
}
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub struct RouteId{pub unit:usize,pub pattern:usize}
#[derive(Clone,Copy,Debug)]
pub struct Visit{pub node:NodeId,pub time:f64}
#[derive(Clone,Debug)]
pub struct Traversal{pub owner:RouteId,pub period:f64,pub visits:Vec<Visit>}
#[derive(Clone,Debug)]
pub struct Edge{pub from:NodeId,pub to:NodeId,pub owners:BTreeSet<RouteId>,pub min_seconds:f64,pub max_seconds:f64}
#[derive(Clone,Debug)]
pub struct PatrolGraph{
    pub grid:SpatialGrid,pub nodes:BTreeSet<NodeId>,
    pub edges:BTreeMap<(NodeId,NodeId),Edge>,pub routes:Vec<Traversal>,
    pub candidates:BTreeMap<(NodeId,NodeId),BTreeSet<usize>>,
}
impl PatrolGraph {
    pub fn new(spacing:f32)->Self{Self{grid:SpatialGrid::new(spacing),nodes:BTreeSet::new(),edges:BTreeMap::new(),routes:vec![],candidates:BTreeMap::new()}}
    pub fn add(&mut self,owner:RouteId,p:&Patrol){
        if p.samples.len()<2||!p.period.is_finite()||p.period<=0.{return;}
        let mut visits:Vec<Visit>=Vec::new();
        // Subdivide measured/modelled timed segments to avoid skipping cells.
        // Store traversal order separately, including revisits and reversals.
        for pair in p.samples.windows(2){
            let(a,b)=(pair[0],pair[1]);
            if !a.position.finite()||!b.position.finite()||!a.time.is_finite()||!b.time.is_finite()||b.time<=a.time{return;}
            let n=(a.position.distance(b.position)/(self.grid.spacing*0.4)).ceil().clamp(1.,1024.) as usize;
            for k in 0..=n{
                let f=k as f32/n as f32;
                let q=Point::new(a.position.x+(b.position.x-a.position.x)*f,a.position.y+(b.position.y-a.position.y)*f);
                let node=self.grid.node(q);let time=a.time+(b.time-a.time)*k as f64/n as f64;
                if visits.last().is_none_or(|v|v.node!=node){
                    visits.push(Visit{node,time});
                }
            }
        }
        // Keep the terminal time even if a unit waits in the same grid cell.
        if let Some(last)=visits.last().copied(){
            if last.time<p.period{visits.push(Visit{node:last.node,time:p.period});}
        }
        for v in &visits{self.nodes.insert(v.node);}
        for w in visits.windows(2){
            let(a,b)=(w[0],w[1]);let dt=(b.time-a.time).max(0.);
            let e=self.edges.entry((a.node,b.node)).or_insert_with(||Edge{
                from:a.node,to:b.node,owners:BTreeSet::new(),min_seconds:dt,max_seconds:dt});
            e.owners.insert(owner);e.min_seconds=e.min_seconds.min(dt);e.max_seconds=e.max_seconds.max(dt);
        }
        self.routes.push(Traversal{owner,period:p.period,visits});
    }
    /// Display-only undirected segment owner sets. Reciprocal travel does
    /// not create two lanes for the same unit. Keep actual graph unchanged.
    pub fn shared_segments(&self)->BTreeMap<(NodeId,NodeId),BTreeSet<usize>>{
        let mut segments:BTreeMap<(NodeId,NodeId),BTreeSet<usize>>=BTreeMap::new();
        for e in self.edges.values(){
            if e.from==e.to{continue;}
            let key=if e.from<e.to{(e.from,e.to)}else{(e.to,e.from)};
            segments.entry(key).or_default().extend(e.owners.iter().map(|r|r.unit));
        }
        segments
    }
    pub fn add_candidate(&mut self,unit:usize,trace:&[Point]){
        for pair in trace.windows(2){
            let(a,b)=(pair[0],pair[1]);
            if !a.finite()||!b.finite(){continue;}
            let n=(a.distance(b)/(self.grid.spacing*0.4)).ceil().clamp(1.,1024.) as usize;
            let mut last=self.grid.node(a);
            for k in 1..=n{
                let f=k as f32/n as f32;
                let node=self.grid.node(Point::new(a.x+(b.x-a.x)*f,a.y+(b.y-a.y)*f));
                if node==last{continue;}
                let edge=if last<node{(last,node)}else{(node,last)};
                self.candidates.entry(edge).or_default().insert(unit);
                last=node;
            }
        }
    }
    pub fn from_level(level:&Level,spacing:f32)->Self{
        let mut graph=Self::new(spacing);
        for d in &level.drones{for (pattern,p) in d.patrol.patterns.iter().enumerate(){
            graph.add(RouteId{unit:d.id,pattern},p);
        }}
        for d in &level.drones{
            let saved:Vec<_>=d.attempts.best.iter().map(|s|s.position).collect();
            graph.add_candidate(d.id,&crate::patrol::simplify(&saved,3.));
            graph.add_candidate(d.id,d.patrol.retained_polyline());
            graph.add_candidate(d.id,d.patrol.observed_polyline());
        }
        graph
    }
}
#[cfg(test)]mod tests{
    use super::*;use crate::patrol::Sample;
    fn bounce(a:Point,b:Point)->Patrol{
        Patrol{period:2.,polyline:vec![a,b,a],samples:vec![Sample{time:0.,position:a},Sample{time:1.,position:b},Sample{time:2.,position:a}],fit_error:0.}
    }
    #[test]fn candidates_do_not_become_confirmed_routes(){
        let mut g=PatrolGraph::new(10.);
        let trace=[Point::new(0.,0.),Point::new(30.,0.)];
        for id in 1..=8{g.add_candidate(id,&trace);}
        assert!(g.routes.is_empty());assert!(g.edges.is_empty());
        assert_eq!(g.candidates.values().next().unwrap().len(),8);
    }
    #[test]fn shared_nodes_do_not_merge_routes(){
        let mut g=PatrolGraph::new(10.);
        g.add(RouteId{unit:1,pattern:0},&bounce(Point::new(0.,10.),Point::new(20.,10.)));
        g.add(RouteId{unit:2,pattern:0},&bounce(Point::new(10.,0.),Point::new(10.,20.)));
        assert!(g.nodes.contains(&NodeId(1,1)));
        assert_eq!(g.routes.len(),2);
        assert!(g.edges.contains_key(&(NodeId(0,1),NodeId(1,1))));
        assert!(g.edges.contains_key(&(NodeId(1,1),NodeId(0,1))));
        assert_eq!(g.routes[0].visits.first().unwrap().node,g.routes[0].visits.last().unwrap().node);
        assert_eq!(g.routes[0].visits.last().unwrap().time,2.);
    }
}
