use foresight_rs::{Point,geometry::Circle,motion::{Track,Observation,MotionModel},navigation::{Grid,Cell},vision::{ColorProfile,Detector}};
use macroquad::prelude::*;
const W:usize=24;const H:usize=16;const S:f32=32.;
fn center(c:Cell)->Point{Point::new((c.0 as f32+0.5)*S,(c.1 as f32+0.5)*S)}
fn cell(p:Point)->Cell{((p.x/S).max(0.) as usize,(p.y/S).max(0.) as usize)}
fn conf()->Conf{Conf{window_title:"Foresight | Navigation lab".into(),window_width:768,window_height:600,window_resizable:false,..Default::default()}}
#[macroquad::main(conf)]
async fn main(){
    let mut grid=Grid::new(W,H);
    let hazard=Circle{center:center((13,8)),radius:77.};
    for y in 0..H{for x in 0..W{
        let c=(x,y);
        if x==9&&(3..13).contains(&y)&&y!=10{grid.set(c,None);}
        else if hazard.contains(center(c)){grid.set(c,Some(25));}
    }}
    let mut player=(2,8);let mut target=(21,8);let mut show=true;
    let mut track=Track::new(Observation{position:Point::new(400.,100.),time:get_time()});
    let detector=ColorProfile{rgb:[255,140,0],tolerance:0,min_area:1};
    let model=MotionModel{acceleration:Point::default()};
    let mut rgb=vec![0u8;W*H*3];
    let mut sample_at=get_time();
    loop{
        let now=get_time();
        if is_key_pressed(KeyCode::X){show=!show;}
        let (mx,my)=mouse_position();
        if is_mouse_button_pressed(MouseButton::Left)&&mx>=0.&&my>=0.&&mx<W as f32*S&&my<H as f32*S{
            let c=cell(Point::new(mx,my));if grid.cost(c).is_some(){target=c;show=true;}
        }
        for (key,dx,dy) in [(KeyCode::Left,-1,0),(KeyCode::Right,1,0),(KeyCode::Up,0,-1),(KeyCode::Down,0,1)]{
            if is_key_pressed(key){let x=player.0 as i32+dx;let y=player.1 as i32+dy;if x>=0&&y>=0&&grid.cost((x as usize,y as usize)).is_some(){player=(x as usize,y as usize);}}
        }
        // Synthetic RGB input: a moving orange dot, sampled by the same
        // detector interface that a future screen-capture adapter will use.
        let dot=(12.+8.*(now as f32*0.55).sin(),2.+(now as f32*0.7).sin());
        if now-sample_at>=0.15{
            rgb.fill(0);let i=(dot.1 as usize*W+dot.0 as usize)*3;rgb[i..i+3].copy_from_slice(&[255,140,0]);
            if let Some(d)=detector.detect(W,H,&rgb).first(){track.observe(Observation{position:Point::new((d.center.x+0.5)*S,(d.center.y+0.5)*S),time:now},0.45);}
            sample_at=now;
        }
        clear_background(Color::from_rgba(14,20,30,255));
        for y in 0..H{for x in 0..W{let c=(x,y);let p=center(c);draw_rectangle_lines(p.x-S/2.,p.y-S/2.,S,S,1.,Color::from_rgba(35,47,63,255));if grid.cost(c).is_none(){draw_rectangle(p.x-S/2.,p.y-S/2.,S,S,DARKGRAY);}}}
        draw_circle(hazard.center.x,hazard.center.y,hazard.radius,Color::from_rgba(240,60,55,35));
        draw_circle_lines(hazard.center.x,hazard.center.y,hazard.radius,2.,RED);
        let cyan=Color::from_rgba(60,200,255,255);
        let route=grid.route(player,target);
        if show{if let Some(path)=&route{
            for pair in path.windows(2){let a=center(pair[0]);let b=center(pair[1]);draw_line(a.x,a.y,b.x,b.y,10.,Color::from_rgba(30,130,255,45));draw_line(a.x,a.y,b.x,b.y,3.,cyan);}
            for (i,c) in path.iter().enumerate(){if i%3==0{let p=center(*c);draw_circle(p.x,p.y,3.,WHITE);}}
        }}
        let p=center(player);let goal=center(target);
        draw_circle(p.x,p.y,11.,WHITE);draw_circle_lines(goal.x,goal.y,13.,3.,cyan);draw_circle(goal.x,goal.y,5.,cyan);
        let path=model.trajectory(&track,0.8,12,|_,p|p.x<0.||p.y<0.||p.x>=W as f32*S||p.y>=H as f32*S);
        for pair in path.windows(2){draw_line(pair[0].x,pair[0].y,pair[1].x,pair[1].y,2.,ORANGE);}
        draw_circle((dot.0.floor()+0.5)*S,(dot.1.floor()+0.5)*S,8.,ORANGE);
        draw_text("FORESIGHT / NAVIGATION LAB",12.,540.,23.,WHITE);
        draw_text("Arrows: move  |  Click: target  |  X: toggle blue guide",12.,565.,19.,LIGHTGRAY);
        let status=if !show{"Guide hidden"}else if route.is_some(){"Estimated route / red zone penalized"}else{"No route found"};
        draw_text(status,12.,588.,18.,cyan);
        next_frame().await;
    }
}
