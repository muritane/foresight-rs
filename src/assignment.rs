//! Minimum-cost simultaneous one-to-one assignment, with optional unmatched
//! rows and explicit ambiguity detection. Costs use caller-defined units.
const INF:f64=1e12;

fn solve(cost:&[Vec<f64>],miss:f64,forbid:Option<(usize,usize)>)->(Vec<Option<usize>>,f64){
    let n=cost.len();if n==0{return (vec![],0.);}
    let real=cost[0].len();let m=real+n;
    // Rectangular Hungarian algorithm, with one dummy per row.
    let mut u=vec![0.;n+1];let mut v=vec![0.;m+1];
    let mut p=vec![0usize;m+1];let mut way=vec![0usize;m+1];
    let value=|i:usize,j:usize|->f64{
        if j>=real{return miss;}
        if forbid==Some((i,j)){return INF;}
        let c=cost[i][j];if c.is_finite()&&c>=0.&&c<miss{c}else{INF}
    };
    for i in 1..=n{
        p[0]=i;let mut j0=0;let mut minv=vec![INF;m+1];let mut used=vec![false;m+1];
        loop{
            used[j0]=true;let i0=p[j0];let mut delta=INF;let mut j1=0;
            for j in 1..=m{
                if used[j]{continue;}
                let cur=value(i0-1,j-1)-u[i0]-v[j];
                if cur<minv[j]{minv[j]=cur;way[j]=j0;}
                if minv[j]<delta{delta=minv[j];j1=j;}
            }
            for j in 0..=m{if used[j]{u[p[j]]+=delta;v[j]-=delta;}else{minv[j]-=delta;}}
            j0=j1;if p[j0]==0{break;}
        }
        loop{let j1=way[j0];p[j0]=p[j1];j0=j1;if j0==0{break;}}
    }
    let mut result=vec![None;n];let mut total=0.;
    for j in 1..=m{if p[j]!=0{
        let i=p[j]-1;let col=j-1;total+=value(i,col);
        if col<real{result[i]=Some(col);}
    }}
    (result,total)
}

/// Ambiguous rows are withheld, not greedily reassigned. Alternatives are
/// evaluated globally by forbidding the winning edge and solving again.
pub fn assign(cost:&[Vec<f64>],miss:f64,margin:f64)->Vec<Option<usize>>{
    if cost.is_empty(){return vec![];}
    if !miss.is_finite()||miss<=0.||miss>=INF/4.||cost.iter().any(|r|r.len()!=cost[0].len()){
        return vec![None;cost.len()];
    }
    let (best,total)=solve(cost,miss,None);
    best.iter().enumerate().map(|(i,j)|{
        let j=(*j)?;
        if margin>0.{
            let (_,alternative)=solve(cost,miss,Some((i,j)));
            if alternative-total<=margin{return None;}
        }
        Some(j)
    }).collect()
}
#[cfg(test)]mod tests{
    use super::*;
    #[test]fn global_beats_greedy(){
        assert_eq!(assign(&[vec![1.,2.],vec![1.1,100.]],50.,0.1),vec![Some(1),Some(0)]);
    }
    #[test]fn ambiguous_and_missing(){
        assert_eq!(assign(&[vec![1.,1.],vec![1.,1.]],50.,0.1),vec![None,None]);
        assert_eq!(assign(&[vec![2.],vec![20.]],10.,0.1),vec![Some(0),None]);
        assert_eq!(assign(&[vec![],vec![]],10.,1.),vec![None,None]);
    }
}
