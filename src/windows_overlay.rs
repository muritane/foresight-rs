//! Windows-only capture and click-through GDI overlay.
use foresight_rs::{Point, ninja, level::{Level,Kind,Phase}};
use std::{mem::{size_of, zeroed}, ptr::{null, null_mut}, slice, thread, time::{Duration, Instant}};
use winapi::{
    shared::{minwindef::{LPARAM,LRESULT,UINT,WPARAM},windef::{HBITMAP,HDC,HGDIOBJ,HWND,POINT,RECT}},
    um::{libloaderapi::GetModuleHandleW,dwmapi::DwmFlush,wingdi::*,winuser::*},
};

const CYAN:u32=0x00ffca28; // COLORREF: blue, green, red
const BLUE:u32=0x00ff8820;
const GOLD:u32=0x0000dfff;
const RED:u32=0x004848ff;
const ORANGE:u32=0x0020aaff;
const WHITE:u32=0x00ffffff;

fn wide(s:&str)->Vec<u16>{s.encode_utf16().chain(Some(0)).collect()}
fn title(hwnd:HWND)->String{
    let mut text=[0u16;512];
    let len=unsafe{GetWindowTextW(hwnd,text.as_mut_ptr(),text.len() as i32)};
    String::from_utf16_lossy(&text[..len.max(0) as usize])
}
fn matches_game(hwnd:HWND)->bool{
    let t=title(hwnd).to_lowercase();
    t.contains("flash player") || t.contains("way of the ninja") || t.contains("ruffle")
}
fn client_rect(hwnd:HWND)->Option<(i32,i32,i32,i32)>{
    unsafe{
        let mut r:RECT=zeroed();
        let mut p=POINT{x:0,y:0};
        if GetClientRect(hwnd,&mut r)==0 || ClientToScreen(hwnd,&mut p)==0 {return None;}
        let (w,h)=(r.right-r.left,r.bottom-r.top);
        if w<100||h<100||w>7680||h>4320{return None;}
        // Screen capture requires a fully visible client area.
        let (sx,sy)=(GetSystemMetrics(SM_XVIRTUALSCREEN),GetSystemMetrics(SM_YVIRTUALSCREEN));
        if p.x<sx||p.y<sy||p.x+w>sx+GetSystemMetrics(SM_CXVIRTUALSCREEN)
            ||p.y+h>sy+GetSystemMetrics(SM_CYVIRTUALSCREEN){return None;}
        Some((p.x,p.y,w,h))
    }
}
fn cursor(x:i32,y:i32,w:i32,h:i32)->Option<Point>{
    unsafe{
        let mut p:POINT=zeroed();
        if GetCursorPos(&mut p)==0{return None;}
        let (a,b)=(p.x-x,p.y-y);
        if a<0||b<0||a>=w||b>=h{None}else{Some(Point::new(a as f32,b as f32))}
    }
}

unsafe extern "system" fn wndproc(hwnd:HWND,msg:UINT,w:WPARAM,l:LPARAM)->LRESULT{
    match msg {
        WM_NCHITTEST => HTTRANSPARENT as LRESULT,
        WM_MOUSEACTIVATE => MA_NOACTIVATE as LRESULT,
        WM_ERASEBKGND => 1,
        WM_PAINT => {let mut ps:PAINTSTRUCT=zeroed();BeginPaint(hwnd,&mut ps);EndPaint(hwnd,&ps);0}
        WM_DESTROY => {PostQuitMessage(0);0}
        _ => DefWindowProcW(hwnd,msg,w,l),
    }
}
struct Overlay(HWND);
impl Overlay{
    fn new()->Result<Self,String>{
        unsafe{
            let instance=GetModuleHandleW(null());
            let name=wide("ForesightNOverlay");
            let mut wc:WNDCLASSW=zeroed();
            wc.lpfnWndProc=Some(wndproc);
            wc.hInstance=instance;
            wc.lpszClassName=name.as_ptr();
            if RegisterClassW(&wc)==0{return Err("RegisterClassW failed".into());}
            let hwnd=CreateWindowExW(
                WS_EX_LAYERED|WS_EX_TRANSPARENT|WS_EX_TOOLWINDOW|WS_EX_NOACTIVATE|WS_EX_TOPMOST,
                name.as_ptr(),wide("Foresight overlay").as_ptr(),WS_POPUP,
                0,0,1,1,null_mut(),null_mut(),instance,null_mut());
            if hwnd.is_null(){return Err("CreateWindowExW failed".into());}
            if SetLayeredWindowAttributes(hwnd,0,0,LWA_COLORKEY)==0{
                DestroyWindow(hwnd);return Err("SetLayeredWindowAttributes failed".into());
            }
            Ok(Self(hwnd))
        }
    }
    fn hide(&self){unsafe{ShowWindow(self.0,SW_HIDE);}}
}
impl Drop for Overlay{fn drop(&mut self){unsafe{DestroyWindow(self.0);}}}

struct WindowDc{hwnd:HWND,dc:HDC}
impl WindowDc{
    fn new(hwnd:HWND)->Option<Self>{
        let dc=unsafe{GetDC(hwnd)};
        if dc.is_null(){None}else{Some(Self{hwnd,dc})}
    }
}
impl Drop for WindowDc{fn drop(&mut self){unsafe{ReleaseDC(self.hwnd,self.dc);}}}

struct Dib{dc:HDC,bitmap:HBITMAP,previous:HGDIOBJ,bits:*mut u8,w:i32,h:i32}
impl Dib{
    fn new(w:i32,h:i32)->Result<Self,String>{
        unsafe{
            let dc=CreateCompatibleDC(null_mut());
            if dc.is_null(){return Err("CreateCompatibleDC failed".into());}
            let mut info:BITMAPINFO=zeroed();
            info.bmiHeader.biSize=size_of::<BITMAPINFOHEADER>() as u32;
            info.bmiHeader.biWidth=w;info.bmiHeader.biHeight=-h;
            info.bmiHeader.biPlanes=1;info.bmiHeader.biBitCount=32;
            info.bmiHeader.biCompression=BI_RGB;
            let mut bits=null_mut();
            let bitmap=CreateDIBSection(dc,&info,DIB_RGB_COLORS,&mut bits,null_mut(),0);
            if bitmap.is_null()||bits.is_null(){
                if !bitmap.is_null(){DeleteObject(bitmap as _);}
                DeleteDC(dc);return Err("CreateDIBSection failed".into());
            }
            let previous=SelectObject(dc,bitmap as _);
            if previous.is_null()||previous as isize == -1{
                DeleteObject(bitmap as _);DeleteDC(dc);return Err("SelectObject failed".into());
            }
            Ok(Self{dc,bitmap,previous,bits:bits as *mut u8,w,h})
        }
    }
    fn capture(&self,x:i32,y:i32,out:&mut Vec<u8>)->bool{
        let Some(screen)=WindowDc::new(null_mut()) else{return false;};
        unsafe{
            // Caller hides the overlay and flushes composition before desktop capture.
            if BitBlt(self.dc,0,0,self.w,self.h,screen.dc,x,y,SRCCOPY)==0{return false;}
            GdiFlush();
            let bytes=slice::from_raw_parts(self.bits,self.w as usize*self.h as usize*4);
            out.clear();
            for p in bytes.chunks_exact(4){out.extend_from_slice(&[p[2],p[1],p[0]]);}
        }
        true
    }
    fn copy_pixels(&self,out:&mut Vec<u8>){
        unsafe{
            GdiFlush();
            let bytes=slice::from_raw_parts(self.bits,self.w as usize*self.h as usize*4);
            out.clear();
            for p in bytes.chunks_exact(4){out.extend_from_slice(&[p[2],p[1],p[0]]);}
        }
    }
    fn capture_window(&self,hwnd:HWND,out:&mut Vec<u8>)->bool{
        self.clear();
        // PW_CLIENTONLY: ask the target to paint into our off-screen DIB.
        // Never sample the overlay window in this mode.
        if unsafe{PrintWindow(hwnd,self.dc,1)}==0{return false;}
        self.copy_pixels(out);
        looks_like_n(out)
    }
    fn clear(&self){
        unsafe{let r=RECT{left:0,top:0,right:self.w,bottom:self.h};
            FillRect(self.dc,&r,GetStockObject(BLACK_BRUSH as i32) as _);}
    }
    fn present(&self,hwnd:HWND){
        if let Some(target)=WindowDc::new(hwnd){
            unsafe{BitBlt(target.dc,0,0,self.w,self.h,self.dc,0,0,SRCCOPY);}
        }
    }
}
impl Drop for Dib{fn drop(&mut self){unsafe{SelectObject(self.dc,self.previous);DeleteObject(self.bitmap as _);DeleteDC(self.dc);}}}

fn line(dc:HDC,a:Point,b:Point,color:u32,width:i32){
    unsafe{
        let pen=CreatePen(PS_SOLID as i32,width,color);
        if pen.is_null(){return;}
        let prev=SelectObject(dc,pen as _);
        MoveToEx(dc,a.x.round() as i32,a.y.round() as i32,null_mut());
        LineTo(dc,b.x.round() as i32,b.y.round() as i32);
        SelectObject(dc,prev);DeleteObject(pen as _);
    }
}
fn ring(dc:HDC,p:Point,r:f32,color:u32,width:i32){
    unsafe{
        let pen=CreatePen(PS_SOLID as i32,width,color);
        if pen.is_null(){return;}
        let old_pen=SelectObject(dc,pen as _);
        let old_brush=SelectObject(dc,GetStockObject(NULL_BRUSH as i32));
        Ellipse(dc,(p.x-r).round() as i32,(p.y-r).round() as i32,
            (p.x+r).round() as i32,(p.y+r).round() as i32);
        SelectObject(dc,old_brush);SelectObject(dc,old_pen);DeleteObject(pen as _);
    }
}
fn label(dc:HDC,x:i32,y:i32,text:&str,color:u32){
    let s=wide(text);
    unsafe{SetBkMode(dc,TRANSPARENT as i32);SetTextColor(dc,color);
        TextOutW(dc,x,y,s.as_ptr(),(s.len()-1) as i32);}
}
fn arrow(dc:HDC,a:Point,b:Point,color:u32){
    let d=a.distance(b);
    if d<3.0{return;}
    let (ux,uy)=((b.x-a.x)/d,(b.y-a.y)/d);
    line(dc,a,b,color,2);
    let p=Point::new(b.x-10.*ux+5.*uy,b.y-10.*uy-5.*ux);
    let q=Point::new(b.x-10.*ux-5.*uy,b.y-10.*uy+5.*ux);
    line(dc,p,b,color,2);line(dc,q,b,color,2);
}

fn looks_like_n(rgb:&[u8])->bool{
    // Reject blank/black PrintWindow captures. Classic N is mostly cool gray.
    let mut gray=0;let mut n=0;
    for p in rgb.chunks_exact(3).step_by(97){
        n+=1;
        if p[0]>=100&&p[0]<=215&&p[0].abs_diff(p[1])<=12&&p[1].abs_diff(p[2])<=24{gray+=1;}
    }
    n>0&&gray*4>n
}
fn save_frame(w:i32,h:i32,rgb:&[u8])->std::io::Result<()>{
    use std::io::Write;
    let mut f=std::fs::File::create("foresight-clean-frame.ppm")?;
    write!(f,"P6\n{} {}\n255\n",w,h)?;
    f.write_all(rgb)
}
fn draw_box(dc:HDC,p:Point,w:f32,h:f32,color:u32){
    let a=Point::new(p.x-w/2.,p.y-h/2.);let b=Point::new(p.x+w/2.,p.y-h/2.);
    let c=Point::new(p.x+w/2.,p.y+h/2.);let d=Point::new(p.x-w/2.,p.y+h/2.);
    for (a,b) in [(a,b),(b,c),(c,d),(d,a)]{line(dc,a,b,color,2);}
}
fn unit_color(id:usize)->u32{
    const COLORS:[u32;10]=[0x00ffca28,0x0052d860,0x00d88cdb,0x0020aaff,0x00ff8888,0x0080e8ff,0x00ad75ff,0x00f0e090,0x009be5a0,0x00e0a0f0];
    COLORS[id%COLORS.len()]
}
fn draw_patrol_graph(dc:HDC,graph:&foresight_rs::spatial_graph::PatrolGraph){
    let mut labeled=std::collections::BTreeSet::new();
    let confirmed=graph.shared_segments();
    let mut segments=confirmed.clone();
    for (key,owners) in &graph.candidates{segments.entry(*key).or_default().extend(owners.iter().copied());}
    for ((a,b),owners) in segments{
        let key=(a,b);
        let a=graph.grid.position(a);let b=graph.grid.position(b);
        let dx=b.x-a.x;let dy=b.y-a.y;let len=dx.hypot(dy);
        if len<0.1{continue;}
        let nx= -dy/len;let ny=dx/len;
        for (i,id) in owners.iter().enumerate(){
            let offset=(i as f32-(owners.len()-1) as f32*0.5)*3.;
            let p=Point::new(a.x+nx*offset,a.y+ny*offset);
            let q=Point::new(b.x+nx*offset,b.y+ny*offset);
            if confirmed.get(&key).is_some_and(|ids|ids.contains(id)){
                line(dc,p,q,unit_color(*id),2);
            }else{
                let m=Point::new(p.x+(q.x-p.x)*0.55,p.y+(q.y-p.y)*0.55);
                line(dc,p,m,unit_color(*id),1);
            }
            if labeled.insert(*id){label(dc,p.x as i32+4,p.y as i32-12,&format!("D{}",id),unit_color(*id));}
        }
    }
    for &node in &graph.nodes{ring(dc,graph.grid.position(node),2.,0x009bca55,1);}
}
/// Spread labels, not positions, along a shared horizontal band. Leader
/// lines show the true unit centers. Sorting by x reduces crossed leaders.
fn label_units(dc:HDC,units:&[(usize,Point,String,u32)],scale:f32){
    let mut ordered=units.to_vec();
    ordered.sort_by(|a,b|a.1.y.total_cmp(&b.1.y).then(a.1.x.total_cmp(&b.1.x)));
    let mut end=0;
    while end<ordered.len(){
        let start=end;end+=1;
        while end<ordered.len()&&(ordered[end].1.y-ordered[start].1.y).abs()<25.*scale{end+=1;}
        let mut band=ordered[start..end].to_vec();
        band.sort_by(|a,b|a.1.x.total_cmp(&b.1.x).then(a.0.cmp(&b.0)));
        let mut last_x=f32::NEG_INFINITY;let mut row=0usize;
        for (_,p,text,color) in band{
            if p.x-last_x<110.*scale.max(0.7){row=(row+1)%8;}else{row=0;}
            last_x=p.x;
            let above=p.y-25.-row as f32*16.;
            let y=if p.y>=220.{above}else{p.y+20.+row as f32*16.};
            let q=Point::new(p.x+5.,y);
            line(dc,p,q,color,1);label(dc,q.x as i32,q.y as i32,&text,color);
        }
    }
}
fn timeline_bar(dc:HDC,w:i32,h:i32,session:Option<&foresight_rs::timeline::Session>,keys:&Bindings,horizon:f64,plan:Option<&foresight_rs::player_plan::Planner>){
    let left=24.;let right=(w-24).max(25) as f32;let y=(h-24).max(0) as f32;
    // Dedicated overlay band: game remains visible behind color-key areas.
    let low=session.map_or(-foresight_rs::timeline::PAST,|s|s.earliest());
    let high=session.map_or(horizon,|s|s.horizon());
    let x=|t:f64|left+(right-left)*((t-low)/(high-low)) as f32;
    line(dc,Point::new(left,y),Point::new(x(0.),y),CYAN,4);
    line(dc,Point::new(x(0.),y),Point::new(right,y),ORANGE,4);
    if let Some(p)=plan{
        line(dc,Point::new(x(0.),y-7.),Point::new(x(p.latest()),y-7.),BLUE,3);
        if let Some((k,_))=p.completion{ring(dc,Point::new(x(k as f64*foresight_rs::player_plan::DT),y-7.),5.,GOLD,2);}
    }
    for tick in (10..=high.floor() as i32).step_by(10){let px=x(tick as f64);line(dc,Point::new(px,y-3.),Point::new(px,y+4.),WHITE,1);if (tick as f64)<high{label(dc,px as i32-9,y as i32+3,&format!("{tick}"),WHITE);}}
    ring(dc,Point::new(x(0.),y),5.,WHITE,2);
    let offset=session.map_or(0.,|s|s.offset);
    ring(dc,Point::new(x(offset),y),8.,WHITE,3);
    label(dc,left as i32,y as i32-23,&format!("{:+.1}s history",low),CYAN);
    label(dc,(x(0.) as i32-22).max(0),y as i32-23,if session.is_some_and(|s|s.restart){"START"}else{"NOW"},WHITE);
    label(dc,(right as i32-70).max(0),y as i32-23,&format!("+{high:.0}s model"),ORANGE);
    if session.is_none(){
        label(dc,24,h-70,&format!("{} timeline | {} graph | {} areas | {} probe",keys.name(Action::Timeline),keys.name(Action::PatrolGraph),keys.name(Action::OpportunityGrid),keys.name(Action::Probe)),WHITE);
    }else{
        label(dc,24,h-70,&format!("INSPECT {:+.1}s | hold {} over bar or {} / {} | {} anchor | {} live",offset,keys.name(Action::TimelineScrub),keys.name(Action::TimelineBack),keys.name(Action::TimelineForward),keys.name(Action::TimelineHome),keys.name(Action::Timeline)),WHITE);
    }
}
fn draw_opportunities(dc:HDC,s:&foresight_rs::timeline::Session,t:Option<&foresight_rs::terrain::Terrain>,probe:Option<Point>,scale:f32,w:i32,h:i32,physics:foresight_rs::player_plan::Physics){
    use foresight_rs::opportunity::{self,Status};
    let Some(frame)=s.frame()else{return;};
    let color=|status|match status{Status::Blocked=>RED,Status::Clear=>0x0052d860,Status::Tentative=>GOLD,Status::Unknown=>0x00808080};
    let field=foresight_rs::player_plan::PointField::new(frame,t,scale,physics);
    // Coarse dot mask avoids painting opaque regions over gameplay.
    let step=(24.*scale).round().max(16.) as usize;
    for y in (90..(h-85).max(90) as usize).step_by(step){
        for x in (8..w.max(8) as usize).step_by(step){
            let p=Point::new(x as f32,y as f32);
            let status=opportunity::status(field.risk(p));
            if matches!(status,Status::Clear|Status::Tentative){ring(dc,p,2.,color(status),1);}
        }
    }
    label(dc,12,69,"Areas: green = model-clear / amber = provisional / no dot = blocked or unknown",WHITE);
    if let Some(p)=probe{
        let status=opportunity::status(field.risk(p));
        ring(dc,p,10.,color(status),2);
        label(dc,p.x as i32+12,p.y as i32+12,&format!("PROBE: {:?}",status),color(status));
        let windows=opportunity::windows_with(s.future_frames(),s.anchor,t,p,scale,physics);
        let left=24.;let right=(w-24).max(25) as f32;
        let y=(h-78).max(0) as f32;
        let x=|time:f64|left+(right-left)*((time-s.earliest())/(s.horizon()-s.earliest())) as f32;
        for interval in &windows{
            line(dc,Point::new(x((interval.start-0.05).max(0.)),y),Point::new(x((interval.end+0.05).min(s.horizon())),y),color(interval.status),4);
        }
        let next=windows.iter().find(|i|matches!(i.status,Status::Clear|Status::Tentative)&&i.end>=s.offset.max(0.));
        let msg=next.map_or_else(||"Probe: no known opening in horizon".to_string(),|i|format!("Probe: {:?} {:.1}-{:.1}s (sampled, not reachable guarantee)",i.status,i.start,i.end));
        label(dc,24,(y-19.) as i32,&msg,WHITE);
    }
}

// Boundary of the player's forbidden center region: hazard circle
// Minkowski-summed with the axis-aligned player rectangle.
fn expanded_box(dc:HDC,p:Point,hw:f32,hh:f32,r:f32,color:u32){
    let mut points=Vec::with_capacity(36);
    for corner in 0..4{
        let start=corner as f32*std::f32::consts::FRAC_PI_2;
        let (x,y)=match corner{0=>(hw,hh),1=>(-hw,hh),2=>(-hw,-hh),_=>(hw,-hh)};
        for j in 0..=8{let a=start+j as f32*std::f32::consts::FRAC_PI_2/8.;
            points.push(Point::new(p.x+x+r*a.cos(),p.y+y+r*a.sin()));}
    }
    for i in 0..points.len(){line(dc,points[i],points[(i+1)%points.len()],color,1);}
}
fn draw_model_geometry(dc:HDC,frame:&foresight_rs::timeline::Frame,physics:foresight_rs::player_plan::Physics,scale:f32){
    let hw=physics.half_width*scale;let hh=physics.half_height*scale;
    for z in foresight_rs::player_plan::zones(frame,scale,physics){
        ring(dc,z.center,z.contact,RED,2);
        expanded_box(dc,z.center,hw,hh,z.contact,RED);
        expanded_box(dc,z.center,hw,hh,z.clearance,GOLD);
    }
    if let Some(p)=frame.ninja{draw_box(dc,p,hw*2.,hh*2.,WHITE);}
}
fn draw_player_box(dc:HDC,n:&foresight_rs::player_plan::Node,physics:foresight_rs::player_plan::Physics,s:f32,color:u32){
    let p=n.state.p;let hw=physics.half_width*s;let hh=physics.half_height*s;
    draw_box(dc,p,hw*2.,hh*2.,color);
    let v=n.state.v;
    if v.distance(Point::default())>2.{arrow(dc,p,Point::new(p.x+v.x*0.15,p.y+v.y*0.15),color);}
    if n.state.grounded{line(dc,Point::new(p.x-hw,p.y+hh+2.),Point::new(p.x+hw,p.y+hh+2.),WHITE,3);}
    if n.state.wall!=0{let x=p.x+n.state.wall as f32*(hw+2.);line(dc,Point::new(x,p.y-hh),Point::new(x,p.y+hh),WHITE,3);}
}

struct SavedSolution{
    route:foresight_rs::player_plan::Solution,
    epoch:u64,attempt:u64,restart_based:bool,
    source_completion:(usize,usize),
}
fn draw_solution(dc:HDC,solution:&foresight_rs::player_plan::Solution,time:Option<f64>,live:bool,observed:Option<Point>,keys:&Bindings){
    use foresight_rs::player_plan::Risk;
    let color=|r|match r{Risk::Clear=>0x0052d860,Risk::Conditional=>GOLD,Risk::Unknown=>0x00909090};
    let route_color=color(solution.risk());
    // Each edge uses its cumulative evidence; dark backing keeps the line
    // distinguishable over bright terrain and other game sprites.
    for (risk,points) in &solution.traces{for pair in points.windows(2){
        line(dc,pair[0],pair[1],0x00282828,5);
        line(dc,pair[0],pair[1],color(*risk),3);
    }}
    let dt=foresight_rs::player_plan::DT;
    let stride=if solution.duration()>30.{50}else if solution.duration()>12.{20}else{10};
    for (i,n) in solution.nodes.iter().enumerate().step_by(stride){
        let p=n.state.p;ring(dc,p,4.,WHITE,2);
        label(dc,p.x as i32+5,p.y as i32-17,&format!("{:.0}s",i as f64*dt),WHITE);
        if let Some(next)=solution.nodes.get(i+3){
            if p.distance(next.state.p)>4.{arrow(dc,p,next.state.p,route_color);}
        }
    }
    // Always label the actual state transitions, not only the detected art.
    if let Some(n)=solution.nodes.first(){ring(dc,n.state.p,9.,WHITE,2);label(dc,n.state.p.x as i32+12,n.state.p.y as i32+9,"START",WHITE);}
    if let Some(t)=solution.switch_time(){if let Some(n)=solution.pose(t){
        ring(dc,n.state.p,11.,GOLD,3);
        label(dc,n.state.p.x as i32+12,n.state.p.y as i32+12,&format!("SWITCH ~{t:.1}s"),GOLD);
    }}
    if let Some(n)=solution.nodes.last(){
        ring(dc,n.state.p,12.,route_color,3);
        label(dc,n.state.p.x as i32+14,n.state.p.y as i32-25,&format!("EXIT ~{:.1}s",solution.duration()),route_color);
    }
    label(dc,12,145,&format!("SOLUTION CANDIDATE | {:.1}s | {:?} | {} hide / show",solution.duration(),solution.risk(),keys.name(Action::SolutionOverlay)),route_color);
    let context=if live{"LIVE reference - compare with observed player; no automatic inputs"}else{"Frozen route preview - modeled switch then exit"};
    label(dc,12,164,context,WHITE);
    if let Some(t)=time.filter(|t|t.is_finite()&&*t>=0.){
        let selected=t.min(solution.duration());
        if let Some(n)=solution.pose(selected){
            draw_player_box(dc,n,solution.physics,solution.scale,route_color);
            label(dc,n.state.p.x as i32+12,n.state.p.y as i32-32,&format!("PLANNED {:.1}s",selected),route_color);
            if t<solution.duration(){
                let action=solution.action_at(t).map_or("end",|a|a.name());
                let upcoming=solution.actions().into_iter().filter(|(_,end,_)|*end>t+1e-6).take(4)
                    .map(|(start,end,a)|format!("{:.1}-{:.1}: {}",start,end,a.name())).collect::<Vec<_>>().join(" | ");
                label(dc,12,183,&format!("At {:.1}s: {} | {}",t,action,upcoming),WHITE);
            }else{label(dc,12,183,"Planned finish time reached (actual game completion not verified).",WHITE);}
            if live{if let Some(actual)=observed{
                let error=actual.distance(n.state.p);
                if error>12.*solution.scale{line(dc,actual,n.state.p,RED,2);}
                label(dc,12,202,&format!("Player deviation {:.1} px{}",error,if error>12.*solution.scale{" - timing/path has diverged"}else{""}),if error>12.*solution.scale{GOLD}else{WHITE});
            }else{label(dc,12,202,"Observed ninja unavailable; reference only.",GOLD);}}
        }
    }else{
        let initial=solution.actions().into_iter().take(4).map(|(a,b,m)|format!("{a:.1}-{b:.1}: {}",m.name())).collect::<Vec<_>>().join(" | ");
        label(dc,12,183,&format!("First actions: {initial}"),WHITE);
    }
    if solution.assumed_origin{label(dc,12,221,"Hypothetical origin/velocity - not synchronized guidance.",GOLD);}
}

fn draw_player_plan(dc:HDC,plan:&foresight_rs::player_plan::Planner,time:f64,probe:Option<Point>,w:i32,h:i32,keys:&Bindings,debug:bool,horizon:f64,earliest:f64){
    use foresight_rs::player_plan::Risk;
    let color=|r|match r{Risk::Clear=>BLUE,Risk::Conditional=>GOLD,Risk::Unknown=>0x00909090};
    let Some(layer)=plan.layer(time)else{
        label(dc,12,145,&format!("PLAYER: computed through {:.1}s / {:.0}s | {} | selected time not computed",plan.latest(),plan.horizon(),plan.status()),WHITE);return;
    };
    let index=(time.max(0.)/foresight_rs::player_plan::DT).round() as usize;
    if let Some(block)=plan.initial_block{
        draw_box(dc,plan.origin,2.*plan.physics.half_width*plan.scale,2.*plan.physics.half_height*plan.scale,RED);
        line(dc,plan.origin,block.center,RED,2);
        label(dc,12,145,&format!("ROOT BLOCKED: {:?} {} | body-edge distance {:.1} < contact {:.1} px",block.kind,block.id,block.distance,block.contact),RED);
        label(dc,12,164,"Check the red contact envelope, seed center or tune profile/level contact radius.",WHITE);return;
    }
    for (i,n) in layer.nodes.iter().enumerate(){
        if debug&&index>0{
            if let Some(prev)=plan.layers.get(index-1).and_then(|l|l.nodes.get(n.parent)){
                line(dc,prev.state.p,n.state.p,color(n.state.risk),1);
            }
            if i%12==0{let p=n.state.p;let v=n.state.v;if v.distance(Point::default())>2.{arrow(dc,p,Point::new(p.x+v.x*0.07,p.y+v.y*0.07),color(n.state.risk));}}
        }
        ring(dc,n.state.p,2.5,color(n.state.risk),1);
    }
    if let Some(g)=plan.goals{
        ring(dc,g.switch,plan.physics.switch_radius*plan.scale,GOLD,2);ring(dc,g.exit,plan.physics.exit_radius*plan.scale,BLUE,2);
        label(dc,g.switch.x as i32+12,g.switch.y as i32+5,"1 SWITCH",GOLD);
        label(dc,g.exit.x as i32+12,g.exit.y as i32+5,"2 EXIT",BLUE);
    }
    if let Some((k,i))=plan.best(time){
        let path=plan.path(k,i);
        for (risk,trace) in plan.path_trace(k,i).iter(){for pair in trace.windows(2){line(dc,pair[0],pair[1],color(*risk),2);}}
        if let Some(n)=path.last(){
            draw_player_box(dc,n,plan.physics,plan.scale,color(n.state.risk));
            label(dc,n.state.p.x as i32+12,n.state.p.y as i32-20,&format!("NINJA {:.1}s / {}",k as f64*foresight_rs::player_plan::DT,n.action.name()),color(n.state.risk));
            let stage=if plan.goals.is_none(){"local only: need one switch and one exit"}else{match n.state.stage{0=>"toward switch",1=>"switch reached; toward exit",_=>"candidate round trip found"}};
            label(dc,12,164,&format!("{} | {:?} | vx {:.0} vy {:.0} | {}",stage,n.state.risk,n.state.v.x,n.state.v.y,if n.state.grounded{"ground"}else if n.state.wall!=0{"wall"}else{"air"}),WHITE);
        }
        if path.len()>1{
            let mut actions=Vec::new();let mut last=None;
            for (j,n) in path.iter().enumerate().skip(1){if last!=Some(n.action){actions.push(format!("{:.1}:{}",(j-1) as f64*0.1,n.action.name()));last=Some(n.action);}}
            label(dc,12,183,&format!("Actions: {}",actions.into_iter().take(7).collect::<Vec<_>>().join(" | ")),WHITE);
        }
    }
    label(dc,12,145,&format!("PLAYER {:.1}/{:.1}/{:.0}s | {} states | {} total ({:.2} MiB node buffers) | {}",
        time,plan.latest(),plan.horizon(),layer.nodes.len(),plan.retained_states(),plan.state_buffer_bytes() as f64/1048576.,plan.status()),WHITE);
    label(dc,12,202,&format!("{} planner | {} cursor origin | {} follow | estimated physics / no inputs sent",keys.name(Action::PlayerPlan),keys.name(Action::PlanOrigin),keys.name(Action::PlanFollow)),WHITE);
    label(dc,12,221,&format!("{} debug | {} attempted / {} rejected / {} merged / {} pruned | red=contact, amber=clearance",keys.name(Action::PlanDebug),layer.attempted,layer.rejected,layer.merged,layer.pruned),WHITE);
    if plan.assumed_origin{label(dc,12,240,"Origin or velocity assumed; all paths are hypothetical.",GOLD);}
    if let Some(n)=plan.terminal_rejections(){label(dc,12,259,&format!("No successor layer: {n} controls rejected (or completed)."),GOLD);}
    if let Some(p)=probe{
        let values=plan.at_probe(p);
        let left=24.;let right=(w-24).max(25) as f32;let y=(h-112).max(0) as f32;
        let x=|t:f64|left+(right-left)*((t-earliest)/(horizon-earliest)) as f32;
        line(dc,Point::new(left,y),Point::new(right,y),0x00484848,2);
        for (i,r) in values.iter().enumerate(){if let Some(r)=r{
            let t=i as f64*0.1;
            line(dc,Point::new(x((t-0.05).max(0.)),y),Point::new(x((t+0.05).min(horizon)),y),color(*r),5);
        }}
        let first=values.iter().enumerate().find_map(|(i,r)|r.map(|r|(i,r)));
        let msg=first.map_or("Reachability probe: not found in retained states".into(),|(i,r)|format!("Reachability probe: first {:.1}s {:?} (colored intervals = reached)",i as f64*0.1,r));
        label(dc,24,y as i32-17,&msg,WHITE);
    }
}

fn draw_reconstruction(dc:HDC,session:&foresight_rs::timeline::Session,scale:f32,spec:&ninja::NinjaSpec){
    use foresight_rs::timeline::Evidence;
    let Some(frame)=session.frame()else{
        label(dc,12,12,"HISTORY GAP: no recorded state at selected time",WHITE);return;
    };
    let predicted=session.offset>0.;
    let heading=if session.restart{"RESTART PREVIEW - prior attempt + hypothetical future"}else if predicted{"MODEL FORECAST - not actual gameplay"}else{"RECORDED MODEL STATE - live game behind overlay"};
    label(dc,12,12,&format!("{} | {:+.1}s | {}",heading,frame.time-session.anchor,frame.phase.name()),WHITE);
    let mut unknown=0;let mut confirmed=0;let mut provisional=0;let mut replay=0;
    let mut labels=Vec::new();
    for u in &frame.units{
        if let Some(p)=u.position{
            let color=match u.evidence{Evidence::Observed=>CYAN,Evidence::Coasting=>0x00a0a0a0,Evidence::Forecast=>ORANGE,Evidence::Replay=>0x00d4b68a,Evidence::Provisional=>0x00d88cdb,Evidence::Unknown=>0x00a0a0a0};
            ring(dc,p,(spec.drone_body*scale).max(4.),color,2);
            ring(dc,p,spec.drone_clearance*scale,color,1);
            if u.evidence==Evidence::Forecast{confirmed+=1;}
            if u.evidence==Evidence::Provisional{provisional+=1;}
            if u.evidence==Evidence::Replay{replay+=1;}
            labels.push((u.id,p,format!("D{}{}",u.id,if u.evidence==Evidence::Provisional{" ?"}else if u.evidence==Evidence::Replay{" R"}else{""}),color));
        }else{unknown+=1;}
    }
    label_units(dc,&labels,scale);
    for o in frame.objects.iter().filter(|o|!o.collected){
        match o.kind{
            Kind::Gold=>ring(dc,o.position,(spec.gold_marker*scale).max(3.),GOLD,1),
            Kind::Mine=>ring(dc,o.position,spec.mine_clearance*scale,RED,2),
            Kind::Door=>draw_box(dc,o.position,48.*scale,48.*scale,BLUE),
            Kind::Switch=>draw_box(dc,o.position,26.*scale,18.*scale,BLUE),
        }
    }
    if let Some(p)=frame.ninja{ring(dc,p,2.,WHITE,2);}
    label(dc,12,31,&format!("{} of {} located | {} periodic | {} replay | {} provisional | {} unknown",frame.units.len()-unknown,frame.units.len(),confirmed,replay,provisional,unknown),WHITE);
    if predicted{label(dc,12,50,if session.restart{"R = prior attempt | purple ? = simulation | unknown if no opening recorded"}else if frame.phase!=Phase::Running&&confirmed+provisional==0{"No moving-world forecast at anchor."}else{"Orange = periodic forecast | purple ? = bounded route estimate | no player forecast"},WHITE);}
}

// Fast, non-consuming input sampling, independent of capture/rendering.
// Only Attach and Exit are global; all other bindings require target focus.
use foresight_rs::keybindings::{Action,Bindings,N,CTRL,SHIFT,ALT};
struct InputState{
    bindings:Bindings,target:usize,armed:bool,generation:u64,
    pressed:[Option<f64>;N],held:[bool;N],
}
struct InputMonitor{
    state:std::sync::Arc<std::sync::Mutex<InputState>>,
    stop:std::sync::Arc<std::sync::atomic::AtomicBool>,
    worker:Option<thread::JoinHandle<()>>,
}
impl InputMonitor{
    fn new(bindings:Bindings,clock:Instant)->Self{
        use std::sync::{Arc,Mutex,atomic::{AtomicBool,Ordering}};
        let state=Arc::new(Mutex::new(InputState{bindings,target:0,armed:false,generation:0,pressed:[None;N],held:[false;N]}));
        let stop=Arc::new(AtomicBool::new(false));
        let (shared,stopping)=(state.clone(),stop.clone());
        let worker=thread::spawn(move||{
            let mut active=[false;N];let mut prev_key=[false;N];let mut generation=u64::MAX;
            while !stopping.load(Ordering::Relaxed){
                if let Ok(mut s)=shared.lock(){
                    if s.generation!=generation{generation=s.generation;active.fill(false);prev_key.fill(false);}
                    let focused=s.target!=0&&unsafe{GetForegroundWindow()} as usize==s.target;
                    let down=|k:i32|unsafe{GetAsyncKeyState(k)}<0;
                    let mods=(if down(VK_CONTROL){CTRL}else{0})|(if down(VK_SHIFT){SHIFT}else{0})|(if down(VK_MENU){ALT}else{0});
                    for a in Action::ALL{
                        let i=a as usize;
                        let eligible=matches!(a,Action::Attach|Action::Exit)||(focused&&(a!=Action::GameJump||s.armed));
                        let chord=s.bindings.chord(a);
                        let base_down=eligible&&chord.is_some_and(|c|down(c.key));
                        let held=eligible&&chord.is_some_and(|c|c.down(mods,down));
                        // Require a new base-key press. Releasing Shift
                        // while T is still held cannot fire plain T.
                        if eligible&&active[i]&&held&&!prev_key[i]{s.pressed[i]=Some(clock.elapsed().as_secs_f64());}
                        // A jump may have occurred just before the dialog
                        // disappeared; preserve it until the main loop reads.
                        if !eligible&&a!=Action::GameJump{s.pressed[i]=None;}
                        s.held[i]=held;prev_key[i]=base_down;active[i]=eligible;
                    }
                }
                thread::sleep(Duration::from_millis(5));
            }
        });
        Self{state,stop,worker:Some(worker)}
    }
    fn configure(&self,hwnd:HWND,armed:bool){
        if let Ok(mut s)=self.state.lock(){
            if s.target!=hwnd as usize{s.pressed.fill(None);s.held.fill(false);s.generation+=1;}
            s.target=hwnd as usize;s.armed=armed;
        }
    }
    fn replace(&self,bindings:Bindings){
        if let Ok(mut s)=self.state.lock(){s.bindings=bindings;s.pressed.fill(None);s.held.fill(false);s.generation+=1;}
    }
    fn take(&self)->([Option<f64>;N],[bool;N]){
        if let Ok(mut s)=self.state.lock(){let p=s.pressed;s.pressed.fill(None);(p,s.held)}else{([None;N],[false;N])}
    }
    fn take_jump(&self)->Option<f64>{self.state.lock().ok()?.pressed[Action::GameJump as usize].take()}
    fn clear(&self){
        if let Ok(mut s)=self.state.lock(){s.target=0;s.armed=false;s.pressed.fill(None);s.held.fill(false);s.generation+=1;}
    }
}
impl Drop for InputMonitor{
    fn drop(&mut self){
        self.stop.store(true,std::sync::atomic::Ordering::Relaxed);
        if let Some(w)=self.worker.take(){let _=w.join();}
    }
}

pub fn run()->Result<(),String>{
    unsafe{SetProcessDPIAware();}
    let overlay=Overlay::new()?;
    println!("Foresight N v0.19 | focus Flash Player, wait at restart dialog, then press JUMP.");
    let binding_path=std::path::Path::new("foresight-keys.json");
    let mut binding_raw=Bindings::read_or_create(binding_path).map_err(|e|format!("{}: {e}",binding_path.display()))?;
    let mut bindings=Bindings::parse(&binding_raw).map_err(|e|format!("{}: {e}",binding_path.display()))?;
    let absolute=std::env::current_dir().map(|p|p.join(binding_path)).unwrap_or_else(|_|binding_path.to_path_buf());
    println!("Keys: {} (edit and save to reload)\n{}",absolute.display(),bindings.describe());
    let mut binding_check=Instant::now();
    let mut binding_error=None::<String>;
    let mut target:HWND=null_mut();
    let mut active=false;let mut enabled=true;let mut guide=false;
    let mut terrain_display=true;
    let mut terrain:Option<foresight_rs::terrain::Terrain>=None;
    let mut terrain_epoch=None;
    let mut terrain_update=0.0f64;
    let mut patrol_display=2u8; // 0 off, 1 learned only, 2 observed + learned
    let mut desktop_capture=false;
    let mut scale_adjust=1.0f32;
    let mut selected:Option<usize>=None;
    let mut previous_rect:Option<(i32,i32,i32,i32)>=None;
    let mut buffers:Option<(Dib,Dib)>=None;
    let mut rgb=Vec::new();
    let mut level=Level::default();
    let mut bootstrap=foresight_rs::bootstrap::Bootstrap::default();
    let mut history=foresight_rs::timeline::History::default();
    let mut session:Option<foresight_rs::timeline::Session>=None;
    let mut player_plan:Option<foresight_rs::player_plan::Planner>=None;
    let mut saved_solution:Option<SavedSolution>=None;
    let mut solution_display=true;
    let mut plan_follow=true;
    let mut plan_error:Option<String>=None;
    let mut session_graph:Option<foresight_rs::spatial_graph::PatrolGraph>=None;
    let mut graph_display=false;
    let mut opportunity_display=true;
    let mut probe:Option<Point>=None;
    let mut session_terrain:Option<foresight_rs::terrain::Terrain>=None;
    let mut graph=foresight_rs::spatial_graph::PatrolGraph::new(12.);
    let mut graph_update=f64::NEG_INFINITY;
    let cache_path=std::path::Path::new("foresight-patrols-v7.json");
    let (mut cache,cache_writable)=match foresight_rs::patrol_store::Cache::load(cache_path){
        Ok(c)=>(c,true),Err(e)=>{eprintln!("Patrol cache unavailable: {e}; disk writes disabled.");(foresight_rs::patrol_store::Cache::default(),false)}
    };
    let mut restored_epoch=None;
    
    let mut last_save=0.0f64;
    let mut cache_dirty=false;
    let mut spec=ninja::NinjaSpec::default();
    let root=std::path::Path::new(".");
    let mut effective=foresight_rs::model_config::Model::default();
    let mut model_key:Option<String>=None;
    let mut model_error:Option<String>=None;
    let mut model_debug=true;
    if let Err(e)=foresight_rs::model_config::ensure_override(&foresight_rs::model_config::profile_path(root)){eprintln!("Profile override unavailable: {e}");}
    match foresight_rs::model_config::Model::resolve(root,None){Ok(m)=>effective=m,Err(e)=>model_error=Some(e)}
    let clock=Instant::now();
    let input=InputMonitor::new(bindings.clone(),clock);
    loop{
        let begin=Instant::now();
        unsafe{
            let mut msg:MSG=zeroed();
            while PeekMessageW(&mut msg,null_mut(),0,0,PM_REMOVE)!=0{
                if msg.message==WM_QUIT{return Ok(());}
                TranslateMessage(&msg);DispatchMessageW(&msg);
            }
        }
        if binding_check.elapsed()>=Duration::from_millis(750){
            binding_check=Instant::now();
            match std::fs::read_to_string(binding_path){
                Ok(raw) if raw!=binding_raw=>{
                    binding_raw=raw;
                    match Bindings::parse(&binding_raw){
                        Ok(next)=>{bindings=next;input.replace(bindings.clone());binding_error=None;println!("Reloaded keys:\n{}",bindings.describe());}
                        Err(e)=>{eprintln!("Key config rejected: {e}; keeping previous bindings.");binding_error=Some(e);}
                    }
                }
                Ok(_)=>{if binding_error.is_some(){binding_error=Bindings::parse(&binding_raw).err();}},
                Err(e)=>{let msg=e.to_string();if binding_error.as_ref()!=Some(&msg){eprintln!("Key config unavailable: {msg}; keeping previous bindings.");binding_error=Some(msg);}}
            }
        }
        let (events,held)=input.take();
        let pressed=|a:Action|events[a as usize].is_some();
        let foreground=unsafe{GetForegroundWindow()};
        if pressed(Action::Exit){if cache_dirty&&cache_writable{if let Err(e)=cache.save(cache_path){eprintln!("Cache save failed: {e}");}}return Ok(());}
        if !target.is_null()&&unsafe{IsWindow(target)}==0{target=null_mut();}
        if !foreground.is_null()&&foreground!=overlay.0
            &&(pressed(Action::Attach)||(target.is_null()&&matches_game(foreground))){
            if target!=foreground{
                target=foreground;previous_rect=None;level.reset();bootstrap=foresight_rs::bootstrap::Bootstrap::default();input.clear();selected=None;desktop_capture=false;
                println!("Attached: {}",title(target));
            }
        }
        if target.is_null()||target!=foreground||unsafe{IsIconic(target)}!=0{
            if active{overlay.hide();active=false;level.suspend();bootstrap.interrupt();input.clear();}
            thread::sleep(Duration::from_millis(40));continue;
        }
        if !active{input.configure(target,false);}
        if pressed(Action::ToggleOverlay){enabled=!enabled;}
        if pressed(Action::Guide){guide=!guide;}
        if pressed(Action::PatrolDisplay){patrol_display=(patrol_display+1)%3;}
        if pressed(Action::Terrain){terrain_display=!terrain_display;}
        if pressed(Action::PatrolGraph){graph_display=!graph_display;}
        if pressed(Action::OpportunityGrid){opportunity_display=!opportunity_display;}
        if pressed(Action::PlanDebug){model_debug=!model_debug;}
        if pressed(Action::SolutionOverlay){solution_display=!solution_display;}
        if pressed(Action::CaptureMode){desktop_capture=!desktop_capture;level.suspend();bootstrap.interrupt();input.clear();}
        if pressed(Action::ScaleDown)||pressed(Action::ScaleUp)||pressed(Action::Recalibrate){
            if pressed(Action::ScaleDown){scale_adjust=(scale_adjust/1.15).max(0.25);}
            if pressed(Action::ScaleUp){scale_adjust=(scale_adjust*1.15).min(4.);}
            level.reset();bootstrap=foresight_rs::bootstrap::Bootstrap::default();input.clear();selected=None;
        }
        if !enabled{
            if active{overlay.hide();active=false;level.suspend();bootstrap.interrupt();input.clear();}
            input.configure(target,false);
            thread::sleep(Duration::from_millis(40));continue;
        }
        let Some(rect)=client_rect(target) else{
            if active{overlay.hide();active=false;level.suspend();bootstrap.interrupt();input.clear();}
            thread::sleep(Duration::from_millis(40));continue;
        };
        let(x,y,w,h)=rect;
        if previous_rect!=Some(rect){
            if previous_rect.map(|r|(r.2,r.3))!=Some((w,h)){
                buffers=Some((Dib::new(w,h)?,Dib::new(w,h)?));
                level.reset();bootstrap=foresight_rs::bootstrap::Bootstrap::default();input.clear();selected=None;
            }
            previous_rect=Some(rect);overlay.hide();active=false;
        }
        let(capture,canvas)=buffers.as_ref().expect("buffers initialized");
        let captured_at=clock.elapsed().as_secs_f64();
        let mut ok=!desktop_capture&&capture.capture_window(target,&mut rgb);
        if !ok{
            // The desktop path must never capture our own visible overlay.
            // DwmFlush waits for composition of the hidden window.
            if !desktop_capture{
                println!("PrintWindow unavailable/blank: using hidden-overlay desktop capture (may flicker). {} retries.",bindings.name(Action::CaptureMode));
                desktop_capture=true;
            }
            overlay.hide();active=false;
            unsafe{DwmFlush();}
            ok=capture.capture(x,y,&mut rgb);
        }
        if !ok||!looks_like_n(&rgb){
            overlay.hide();active=false;level.suspend();bootstrap.interrupt();input.clear();
            thread::sleep(Duration::from_millis(100));continue;
        }
        if pressed(Action::SaveFrame){
            match save_frame(w,h,&rgb){Ok(())=>println!("Saved foresight-clean-frame.ppm"),Err(e)=>eprintln!("Save failed: {e}")}
        }
        let scale=(w as f32/1920.).min(h as f32/704.).max(0.15)*scale_adjust;
        let scene=ninja::detect(w as usize,h as usize,&rgb,scale);
        let now=captured_at;
        // A seed selects a real nearby black-player candidate if available;
        // it does not establish a permanent mouse-coordinate origin.
        if pressed(Action::SeedNinja){
            if let Some(p)=cursor(x,y,w,h){
                if let Some(candidate)=scene.ninja_candidates.iter().copied()
                    .filter(|c|c.distance(p)<45.*scale)
                    .min_by(|a,b|a.distance(p).total_cmp(&b.distance(p))){
                    level.seed_ninja(candidate);
                }else{println!("No black ninja candidate near cursor.");}
            }
        }
        let previous_phase=level.phase;
        let key_event=input.take_jump().or(events[Action::GameJump as usize]);
        let key_event=if pressed(Action::Recalibrate)||pressed(Action::ScaleDown)||pressed(Action::ScaleUp)||pressed(Action::CaptureMode){None}else{key_event};
        let event=bootstrap.update(&mut level,&scene,now,scale,key_event);
        input.configure(target,scene.dialog.is_some());
        if matches!(event,foresight_rs::bootstrap::Event::Seeded|foresight_rs::bootstrap::Event::Resynced){
            session=None;session_graph=None;session_terrain=None;probe=None;player_plan=None;plan_error=None;
            println!("Restart {} confirmed; {} seeded drone IDs.",level.restart_count,level.drones.len());
        }
        if event==foresight_rs::bootstrap::Event::Rejected{eprintln!("Opening not verified; return to restart dialog and press the configured jump key.");}
        if terrain_epoch!=Some(level.epoch){
            terrain=Some(foresight_rs::terrain::Terrain::new(w as usize,h as usize,(4.*scale).round().max(2.) as usize));
            terrain_epoch=Some(level.epoch);terrain_update=now-1.;
        }
        if now-terrain_update>=0.25{
            if let Some(t)=&mut terrain{t.observe(&rgb);}
            terrain_update=now;
        }
        if bootstrap.ready()&&level.locked&&restored_epoch!=Some(level.epoch){
            restored_epoch=Some(level.epoch);
            let restored_count=cache.restore(&mut level,w,h,scale);
            match cache.configuration_key(&level,w,h,scale){
                Ok(key)=>{
                    let path=foresight_rs::model_config::level_path(root,&key);
                    if let Err(e)=foresight_rs::model_config::ensure_override(&path){eprintln!("Level override unavailable: {e}");}
                    println!("Profile settings: {} | Level settings: {}",foresight_rs::model_config::profile_path(root).display(),path.display());
                    model_key=Some(key);
                    match foresight_rs::model_config::Model::resolve(root,model_key.as_deref()){Ok(m)=>{effective=m;model_error=None;},Err(e)=>{effective=foresight_rs::model_config::Model::default();model_error=Some(e);}}
                },Err(e)=>{model_key=None;eprintln!("Level override not identified: {e}; using profile settings.");
                    match foresight_rs::model_config::Model::resolve(root,None){Ok(m)=>{effective=m;model_error=None;},Err(e)=>{effective=foresight_rs::model_config::Model::default();model_error=Some(e);}}
                }
            }
            if restored_count>0{println!("Restored {} drone models/recordings; synchronizing IDs.",restored_count);}
        }
        if bootstrap.ready()&&level.locked&&(now-last_save>=1.0||(previous_phase!=Phase::Waiting&&level.phase==Phase::Waiting)){
            last_save=now;
            cache_dirty|=cache.remember(&level,w,h,scale);
            if cache_dirty&&cache_writable{
                match cache.save(cache_path){Ok(())=>cache_dirty=false,Err(e)=>eprintln!("Cache save failed: {e}")}
            }
        }
        if history.reset_if_changed(level.epoch){
            saved_solution=None;
            session=None;session_graph=None;session_terrain=None;probe=None;player_plan=None;plan_error=None;graph_update=f64::NEG_INFINITY;
        }
        if pressed(Action::ModelReload){
            match foresight_rs::model_config::Model::resolve(root,model_key.as_deref()){
                Ok(m)=>{if m.search.horizon_seconds!=effective.search.horizon_seconds{session=None;session_graph=None;session_terrain=None;probe=None;}
                    effective=m;model_error=None;player_plan=None;saved_solution=None;plan_error=None;println!("Model settings reloaded: {:?}",effective);},
                Err(e)=>{eprintln!("Model settings rejected: {e}");model_error=Some(e);}
            }
        }
        spec.drone_clearance=effective.physics.drone_clearance;spec.mine_clearance=effective.physics.mine_clearance;
        history.record(&level,now);
        if now-graph_update>=0.5{
            graph=foresight_rs::spatial_graph::PatrolGraph::from_level(&level,(12.*scale).max(3.));
            graph_update=now;
        }
        if (pressed(Action::Timeline)||pressed(Action::LiveTimeline))&&bootstrap.ready(){
            if session.is_some(){session=None;session_graph=None;session_terrain=None;probe=None;player_plan=None;plan_error=None;}
            else{
                session=if pressed(Action::LiveTimeline){history.freeze_live_for(&level,now,terrain.as_ref(),scale,effective.search.horizon_seconds as f64)}else{history.freeze_for(&level,now,terrain.as_ref(),scale,effective.search.horizon_seconds as f64)};
                if session.is_some(){session_terrain=terrain.clone();probe=None;session_graph=Some(foresight_rs::spatial_graph::PatrolGraph::from_level(&level,(12.*scale).max(3.)));}
            }
        }
        if let Some(s)=&mut session{
            if pressed(Action::PlayerPlan)&&player_plan.is_some(){player_plan=None;plan_error=None;}
            else if pressed(Action::PlayerPlan)||pressed(Action::PlanOrigin){
                let manual=pressed(Action::PlanOrigin);
                let origin=if manual{cursor(x,y,w,h)}else{s.anchor_frame().and_then(|f|f.ninja)};
                let velocity=if manual{None}else{s.anchor_velocity()};
                let result=(||{
                    let p=origin.ok_or("Ninja not found: use cursor origin shortcut in timeline")?;
                    let t=session_terrain.as_ref().ok_or("Terrain unavailable")?;
                    if let Some(e)=&model_error{return Err(format!("Model config: {e}"));}
                    foresight_rs::player_plan::Planner::with_search(s,t,p,velocity.unwrap_or_default(),scale,effective.physics,manual||velocity.is_none(),effective.search)
                })();
                match result{Ok(p)=>{player_plan=Some(p);saved_solution=None;solution_display=true;plan_follow=true;plan_error=None;s.set_offset(0.);},Err(e)=>{player_plan=None;plan_error=Some(e);}}
            }
            if pressed(Action::PlanFollow){plan_follow=!plan_follow;}
            if let Some(p)=&mut player_plan{
                p.advance_frame();if plan_follow{s.set_offset(p.latest());}
                if let Some(completion)=p.completion{
                    if saved_solution.as_ref().is_none_or(|old|old.source_completion!=completion){
                        if let Some(route)=p.solution(){
                            println!("Solution candidate: {:.1}s, {:?}. {} toggles route.",route.duration(),route.risk(),bindings.name(Action::SolutionOverlay));
                            saved_solution=Some(SavedSolution{route,epoch:level.epoch,attempt:level.restart_count,restart_based:s.restart,source_completion:completion});
                        }
                    }
                }
            }
            if pressed(Action::Probe){probe=cursor(x,y,w,h);}
            if pressed(Action::TimelineBack){plan_follow=false;s.set_offset(s.offset-0.1);}
            if pressed(Action::TimelineForward){plan_follow=false;s.set_offset(s.offset+0.1);}
            if pressed(Action::TimelineHome){plan_follow=false;s.set_offset(0.);}
            if held[Action::TimelineScrub as usize]{
                if let Some(p)=cursor(x,y,w,h){
                    if p.y>=(h-55) as f32{
                        plan_follow=false;
                        let frac=((p.x-24.)/((w-48).max(1) as f32)).clamp(0.,1.);
                        s.set_offset(s.earliest()+(s.horizon()-s.earliest())*frac as f64);
                    }
                }
            }
        }
        if pressed(Action::SelectTarget){
            if let Some(p)=cursor(x,y,w,h){
                selected=level.statics.iter().filter(|o|!o.collected&&o.kind!=Kind::Mine)
                    .filter(|o|o.position.distance(p)<55.*scale)
                    .min_by(|a,b|a.position.distance(p).total_cmp(&b.position.distance(p))).map(|o|o.id);
                guide=true;
            }
        }
        canvas.clear();let dc=canvas.dc;
        if terrain_display{if let Some(t)=&terrain{
            for (a,b,floor) in t.boundaries(){line(dc,a,b,if floor{0x0052d860}else{0x00d88cdb},1);}
        }}
        if let Some(e)=&binding_error{label(dc,12,126,&format!("Keys error: {e} (previous bindings active)"),RED);}
        if !bootstrap.ready(){
            // No timed guidance until a verified opening is available again.
            session=None;session_graph=None;session_terrain=None;probe=None;player_plan=None;plan_error=None;
            label(dc,12,12,bootstrap.status(),WHITE);
            label(dc,12,31,&format!("Jump key: {} | {} recalibrate | detected drones {}",bindings.name(Action::GameJump),bindings.name(Action::Recalibrate),scene.drones.len()),WHITE);
            label(dc,12,50,"Wait for READY at the death/restart prompt, then press jump normally.",WHITE);
            if !active{unsafe{SetWindowPos(overlay.0,HWND_TOPMOST,x,y,w,h,SWP_NOACTIVATE|SWP_SHOWWINDOW);}active=true;}
            canvas.present(overlay.0);
            thread::sleep(Duration::from_millis(80).saturating_sub(begin.elapsed()));continue;
        }
        if let Some(s)=&session{
            let showing_solution=solution_display&&saved_solution.as_ref().is_some_and(|sol|sol.epoch==level.epoch);
            if graph_display&&!showing_solution{if let Some(g)=&session_graph{draw_patrol_graph(dc,g);}}
            if opportunity_display&&!showing_solution{draw_opportunities(dc,s,session_terrain.as_ref(),probe,scale,w,h,effective.physics);}
            draw_reconstruction(dc,s,scale,&spec);
            if model_debug&&!showing_solution{if let Some(frame)=s.frame(){draw_model_geometry(dc,frame,effective.physics,scale);}}
            label(dc,12,126,&format!("{} | {} reload settings | {} debug",model_key.as_deref().unwrap_or("unseeded"),bindings.name(Action::ModelReload),bindings.name(Action::PlanDebug)),WHITE);
            if let Some(e)=&model_error{label(dc,12,107,&format!("Model config: {e}"),RED);}
            if showing_solution{
                let sol=saved_solution.as_ref().unwrap();
                // A different inspection anchor is not the route's clock.
                let time=if player_plan.is_some(){Some(s.offset)}else{None};
                draw_solution(dc,&sol.route,time,false,None,&bindings);
            }
            else if let Some(p)=&player_plan{draw_player_plan(dc,p,s.offset,probe,w,h,&bindings,model_debug,s.horizon(),s.earliest());}
            else if let Some(e)=&plan_error{label(dc,12,145,&format!("PLAYER: {e}"),GOLD);}
            else{label(dc,12,145,&format!("{} player reachability | {} cursor origin",bindings.name(Action::PlayerPlan),bindings.name(Action::PlanOrigin)),WHITE);}
            let samples:usize=level.drones.iter().map(|d|d.patrol.sample_count()).sum();
            let learned=level.drones.iter().filter(|d|!d.patrol.patterns.is_empty()).count();
            label(dc,12,88,&format!("LIVE tracker: {} | {} samples | {} learned | {} refresh inspection",if level.world_moving{"MOVING"}else{"STILL / uncertain"},samples,learned,bindings.name(Action::Timeline)),WHITE);
            timeline_bar(dc,w,h,Some(s),&bindings,effective.search.horizon_seconds as f64,player_plan.as_ref());
            if !active{
                unsafe{SetWindowPos(overlay.0,HWND_TOPMOST,x,y,w,h,SWP_NOACTIVATE|SWP_SHOWWINDOW);}
                active=true;
            }
            canvas.present(overlay.0);
            thread::sleep(Duration::from_millis(80).saturating_sub(begin.elapsed()));
            continue;
        }
        if graph_display{draw_patrol_graph(dc,&graph);}
        for o in level.statics.iter().filter(|o|!o.collected){
            let p=o.position;
            match o.kind{
                Kind::Gold=>ring(dc,p,(spec.gold_marker*scale).max(3.),GOLD,1),
                Kind::Mine=>{
                    ring(dc,p,(spec.mine_body*scale).max(3.),RED,1);
                    ring(dc,p,spec.mine_clearance*scale,RED,2);
                    label(dc,p.x as i32+8,p.y as i32-23,&format!("M{}",o.id),RED);
                }
                Kind::Door=>{
                    draw_box(dc,p,48.*scale,48.*scale,BLUE);
                    label(dc,p.x as i32+8,p.y as i32-25,"EXIT (state unknown)",BLUE);
                }
                Kind::Switch=>{
                    draw_box(dc,p,26.*scale,18.*scale,BLUE);
                    label(dc,p.x as i32+8,p.y as i32-23,"SWITCH?",BLUE);
                }
            }
        }
        // Draw learned paths behind the current objects. Timed samples drive
        // prediction; simplified polylines are only a visual representation.
        if patrol_display>0{
            for d in &level.drones{
                for (i,p) in d.patrol.patterns.iter().enumerate(){
                    let color=if d.patrol.active_index()==Some(i){unit_color(d.id)}else{0x00a5a58a};
                    for pair in p.polyline.windows(2){line(dc,pair[0],pair[1],color,2);}
                }
                if patrol_display==2{
                    let coverage=&d.patrol.coverage;
                    for e in &coverage.edges{
                        line(dc,e.a,e.b,unit_color(d.id),2);
                        ring(dc,e.a,3.,unit_color(d.id),1);ring(dc,e.b,3.,unit_color(d.id),1);
                    }
                    for turn in &coverage.turns{
                        ring(dc,turn.point,if turn.count>=2{6.}else{4.},if turn.count>=2{0x0052d860}else{0x00ffca28},1);
                    }

                }
            }
        }
        let mut labels=Vec::new();
        for d in &level.drones{
            if !d.visible{
                if d.occluded&&(level.phase==Phase::Running||level.world_moving){
                    let p=d.association_position(now);
                    ring(dc,p,(spec.drone_body*scale).max(4.),0x00a0a0a0,1);
                    labels.push((d.id,p,format!("D{} hidden?",d.id),0x00a0a0a0));
                    if d.dot_only{if let Some(q)=d.dot_position{ring(dc,q,5.,WHITE,2);}}
                    if let Some(h)=d.orientation.expected(){let b=Point::new(p.x+h.x*20.*scale,p.y+h.y*20.*scale);arrow(dc,p,b,0x00a0a0a0);}
                }
                continue;
            }
            let p=d.position;
            let z=d.sprite_scale.unwrap_or(scale);
            let vertices=foresight_rs::sprite::VERTICES;
            for i in 0..8{let(a,b)=vertices[i];let(c,e)=vertices[(i+1)%8];
                line(dc,Point::new(p.x+a*z,p.y+b*z),Point::new(p.x+c*z,p.y+e*z),CYAN,1);
            }
            ring(dc,p,spec.drone_clearance*scale,RED,1);
            if let Some(h)=d.heading{
                let a=Point::new(p.x+h.x*7.*scale,p.y+h.y*7.*scale);
                let b=Point::new(p.x+h.x*25.*scale,p.y+h.y*25.*scale);
                arrow(dc,a,b,WHITE);
            }
            if let Some(q)=d.dot_position{ring(dc,q,4.,WHITE,1);}
            let status=if d.orientation.turning{format!("D{} / TURN",d.id)}else if let Some(loop_model)=d.patrol.active_pattern(){
                format!("D{} / {:.1}s",d.id,loop_model.period)
            }else if !d.patrol.patterns.is_empty(){format!("D{} / syncing",d.id)}
            else{format!("D{} / {} edges",d.id,d.patrol.coverage.edges.len())};
            labels.push((d.id,p,status,unit_color(d.id)));
            if level.phase==Phase::Running||level.world_moving{
                let mut future=d.patrol.future_polyline(now,0.8,16);
                let mut forecast_color=ORANGE;
                if future.len()<2{
                    forecast_color=0x00d88cdb;
                    future.clear();
                    for i in 0..=16{
                        if let Some(q)=d.patrol.coverage.predict(p,d.association_velocity,i as f64*0.05,scale){future.push(q);}
                        else{break;}
                    }
                }
                if future.len()>1{
                    let mut b=future[0];
                    for pair in future.windows(2){
                        if terrain.as_ref().is_some_and(|t|t.crosses_solid(pair[0],pair[1])){break;}
                        line(dc,pair[0],pair[1],forecast_color,3);b=pair[1];
                    }
                    ring(dc,b,(spec.drone_body*scale).max(4.),forecast_color,1);

                }
            }
        }
        label_units(dc,&labels,scale);
        if let Some(p)=level.ninja{
            ring(dc,p,(16.*scale).max(5.),WHITE,2);
            label(dc,p.x as i32+12,p.y as i32-15,"NINJA?",WHITE);
        }
        if guide{
            let goal=selected.and_then(|id|level.statics.iter().find(|o|o.id==id&&!o.collected))
                .or_else(||level.objective());
            if let Some(o)=goal{
                ring(dc,o.position,12.*scale,BLUE,3);
                if let Some(a)=level.ninja{arrow(dc,a,o.position,BLUE);}
                label(dc,o.position.x as i32+12,o.position.y as i32+12,"TARGET / bearing only",BLUE);
            }
        }
        let remaining=level.count(Kind::Gold);
        let total=level.statics.iter().filter(|o|o.kind==Kind::Gold).count();
        let learned=level.drones.iter().filter(|d|!d.patrol.patterns.is_empty()).count();
        let matched=level.drones.iter().filter(|d|d.visible).count();
        label(dc,12,12,&format!("N / level {} / {} / gold {}/{} / drones {} fixed / {} blobs / {} matched / {} coasting / {} unknown / learned {} / mines {}",
            level.epoch,level.phase.name(),remaining,total,level.drones.len(),level.raw_drone_count,matched,level.drones.iter().filter(|d|d.occluded).count(),level.drones.iter().filter(|d|!d.visible&&!d.occluded).count(),learned,level.count(Kind::Mine)),WHITE);
        label(dc,12,31,"Cyan = fitted octagon | white = its measured dot | gray = hidden track | no forced reversal",WHITE);
        label(dc,12,50,&format!("{} restart preview | {} live timeline | {} graph | {} recalibrate",bindings.name(Action::Timeline),bindings.name(Action::LiveTimeline),bindings.name(Action::PatrolGraph),bindings.name(Action::Recalibrate)),WHITE);
        if !level.locked{label(dc,12,69,&format!("Waiting for consistent frames. Use {} at a fresh level.",bindings.name(Action::Recalibrate)),WHITE);}
        else if level.ninja.is_none()&&level.phase==Phase::Running{label(dc,12,69,"Ninja not confidently recognized: guide origin unavailable.",WHITE);}
        let directed=level.drones.iter().filter(|d|d.visible&&d.heading.is_some()).count();
        let fitted=scene.drone_sprites.len();
        let edges:usize=level.drones.iter().map(|d|d.patrol.coverage.edges.len()).sum();
        let samples:usize=level.drones.iter().map(|d|d.patrol.sample_count()).sum();
        label(dc,12,88,&format!("Drone world: {} | dot headings {}/{} | outline fits {} | {} route edges | {} learning samples",if level.world_moving{"MOVING"}else{"STILL / uncertain"},directed,matched,fitted,edges,samples),WHITE);
        label(dc,12,107,&format!("{} | attempt {} | t={:.2}s | jump {}",bootstrap.status(),level.restart_count,level.attempt_elapsed(now).unwrap_or(0.),bindings.name(Action::GameJump)),WHITE);
        if solution_display{
            if let Some(sol)=saved_solution.as_ref().filter(|sol|sol.epoch==level.epoch){
                let synced=sol.restart_based&&!sol.route.assumed_origin&&level.seed_verified&&level.restart_count>sol.attempt&&level.phase==Phase::Running;
                let time=if synced{level.attempt_elapsed(now)}else{None};
                draw_solution(dc,&sol.route,time,synced,level.ninja,&bindings);
                if !synced{label(dc,12,240,"Static route reference; timing requires a verified restart-based solution and new attempt.",WHITE);}
            }
        }
        timeline_bar(dc,w,h,None,&bindings,effective.search.horizon_seconds as f64,None);
        if !active{
            unsafe{SetWindowPos(overlay.0,HWND_TOPMOST,x,y,w,h,SWP_NOACTIVATE|SWP_SHOWWINDOW);}
            active=true;
        }
        canvas.present(overlay.0);
        thread::sleep(Duration::from_millis(80).saturating_sub(begin.elapsed()));
    }
}
