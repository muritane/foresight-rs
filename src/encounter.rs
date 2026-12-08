//! Approximate head-on encounter model for the observed N drone behavior.
//! Contact spacing is a profile assumption, not a measured game hitbox.
use crate::Point;
#[derive(Clone,Copy,Debug)]
pub struct Body{pub position:Point,pub velocity:Point}
fn dot(a:Point,b:Point)->f32{a.x*b.x+a.y*b.y}
fn sub(a:Point,b:Point)->Point{Point::new(a.x-b.x,a.y-b.y)}
fn advance(b:&mut Body,dt:f32){b.position.x+=b.velocity.x*dt;b.position.y+=b.velocity.y*dt;}

/// Only approximately collinear, mutually approaching, opposite-moving
/// units reverse. Perpendicular crossings and receding pairs do not.
pub fn step(bodies:&mut [Option<Body>],dt:f32,spacing:f32)->Vec<bool>{
    let mut turned=vec![false;bodies.len()];
    if !dt.is_finite()||dt<=0.||!spacing.is_finite()||spacing<=0.{return turned;}
    let mut candidates=Vec::new();
    for i in 0..bodies.len(){for j in i+1..bodies.len(){
        let (Some(a),Some(b))=(bodies[i],bodies[j])else{continue;};
        let va=a.velocity;let vb=b.velocity;
        let sa=va.distance(Point::default());let sb=vb.distance(Point::default());
        if sa<1.||sb<1.||dot(va,vb)/(sa*sb)> -0.75{continue;}
        let delta=sub(b.position,a.position);
        let rel=sub(vb,va);
        let approach=dot(delta,rel);let rr=dot(rel,rel);
        if approach>=0.||rr<=0.{continue;}
        let closest=-approach/rr;
        let perp=sub(delta,Point::new(-rel.x*closest,-rel.y*closest));
        if dot(perp,perp)>(spacing*0.45).powi(2){continue;}
        let c=dot(delta,delta)-spacing*spacing;
        let time=if c<=0.{0.}else{
            let disc=approach*approach-rr*c;
            if disc<0.{continue;}
            (-approach-disc.sqrt())/rr
        };
        if time>=0.&&time<=dt{candidates.push((time,i,j));}
    }}
    candidates.sort_by(|a,b|a.0.total_cmp(&b.0));
    // At most one encounter per unit per substep; dense multi-body
    // simultaneous impacts are approximate. All others advance normally.
    for (time,i,j) in candidates{
        if turned[i]||turned[j]{continue;}
        for k in [i,j]{
            let b=bodies[k].as_mut().unwrap();
            advance(b,time);
            b.velocity.x= -b.velocity.x;b.velocity.y= -b.velocity.y;
            advance(b,dt-time);turned[k]=true;
        }
    }
    for (i,b) in bodies.iter_mut().enumerate(){if !turned[i]{if let Some(b)=b{advance(b,dt);}}}
    turned
}
pub fn advance_group(bodies:&mut [Option<Body>],dt:f32,spacing:f32)->Vec<bool>{
    let mut turned=vec![false;bodies.len()];
    if !dt.is_finite()||dt<=0.{return turned;}
    let n=(dt/0.025).ceil().clamp(1.,100.) as usize;
    for _ in 0..n{for (i,b) in step(bodies,dt/n as f32,spacing).into_iter().enumerate(){turned[i]|=b;}}
    turned
}
#[cfg(test)]mod tests{
    use super::*;
    #[test]fn approaching_pair_reverses_and_keeps_order(){
        let mut b=[Some(Body{position:Point::new(0.,0.),velocity:Point::new(50.,0.)}),
            Some(Body{position:Point::new(40.,0.),velocity:Point::new(-50.,0.)})];
        assert_eq!(advance_group(&mut b,0.5,20.),vec![true,true]);
        assert!(b[0].unwrap().position.x<b[1].unwrap().position.x);
        assert!(b[0].unwrap().velocity.x<0.);
    }
    #[test]fn perpendicular_crossing_does_not_reverse(){
        let mut b=[Some(Body{position:Point::new(0.,10.),velocity:Point::new(50.,0.)}),
            Some(Body{position:Point::new(10.,0.),velocity:Point::new(0.,50.)})];
        assert_eq!(advance_group(&mut b,0.4,20.),vec![false,false]);
    }
}
