//! Weighted four-neighbor A* for a top-down occupancy grid. Platformers
//! require a separate movement graph with jump/fall edges.
use std::collections::BinaryHeap;
use std::cmp::Reverse;
pub type Cell=(usize,usize);
#[derive(Clone, Debug)]
pub struct Grid { width:usize,height:usize,costs:Vec<Option<u32>> }
impl Grid {
    pub fn new(width:usize,height:usize)->Self { Self{width,height,costs:vec![Some(1);width.checked_mul(height).expect("grid overflow")]} }
    pub fn width(&self)->usize { self.width }
    pub fn height(&self)->usize { self.height }
    fn index(&self,c:Cell)->Option<usize>{ if c.0<self.width&&c.1<self.height {Some(c.1*self.width+c.0)}else{None} }
    pub fn set(&mut self,c:Cell,cost:Option<u32>)->bool {if let Some(i)=self.index(c){self.costs[i]=cost.map(|v|v.max(1));true}else{false}}
    pub fn cost(&self,c:Cell)->Option<u32>{ self.index(c).and_then(|i|self.costs[i]) }
    fn neighbors(&self,(x,y):Cell)->impl Iterator<Item=Cell> + '_ {
        [x.checked_sub(1).map(|a|(a,y)),x.checked_add(1).map(|a|(a,y)),y.checked_sub(1).map(|a|(x,a)),y.checked_add(1).map(|a|(x,a))].into_iter().flatten().filter(|&c|self.cost(c).is_some())
    }
    pub fn route(&self,start:Cell,goal:Cell)->Option<Vec<Cell>> {
        self.cost(start)?; self.cost(goal)?;
        let h=|c:Cell| (c.0.abs_diff(goal.0) as u64).saturating_add(c.1.abs_diff(goal.1) as u64);
        let mut queue=BinaryHeap::new(); let mut dist=vec![u64::MAX;self.costs.len()]; let mut prev=vec![None;self.costs.len()];
        dist[self.index(start)?]=0; queue.push(Reverse((h(start),0u64,start)));
        while let Some(Reverse((_,g,c)))=queue.pop(){
            let i=self.index(c)?;
            if g!=dist[i]{continue;}
            if c==goal {
                let mut path=vec![c]; let mut cursor=c;
                while cursor!=start {cursor=prev[self.index(cursor)?]?;path.push(cursor);}
                path.reverse();return Some(path)
            }
            for n in self.neighbors(c){
                let j=self.index(n)?; let next=g.saturating_add(self.cost(n)? as u64);
                if next<dist[j]{dist[j]=next;prev[j]=Some(c);queue.push(Reverse((next.saturating_add(h(n)),next,n)));}
            }
        }
        None
    }
}
#[cfg(test)] mod tests{
    use super::*;
    #[test] fn routes_around_wall_and_risk(){let mut g=Grid::new(5,3);g.set((2,1),None);g.set((2,0),Some(100));let p=g.route((0,1),(4,1)).unwrap();assert_eq!(p.len(),7);assert!(p.contains(&(2,2)));assert!(!p.contains(&(2,1)));}
    #[test] fn unreachable(){let mut g=Grid::new(3,1);g.set((1,0),None);assert!(g.route((0,0),(2,0)).is_none());assert!(g.route((0,0),(4,0)).is_none());}
}
