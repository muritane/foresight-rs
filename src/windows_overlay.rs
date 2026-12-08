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
fn timeline_bar(dc:HDC,w:i32,h:i32,session:Option<&foresight_rs::timeline::Session>){
    let left=24.;let right=(w-24).max(25) as f32;let y=(h-24).max(0) as f32;
    // Dedicated overlay band: game remains visible behind color-key areas.
    let low=session.map_or(-foresight_rs::timeline::PAST,|s|s.earliest());
    let high=foresight_rs::timeline::FUTURE;
    let x=|t:f64|left+(right-left)*((t-low)/(high-low)) as f32;
    line(dc,Point::new(left,y),Point::new(x(0.),y),CYAN,4);
    line(dc,Point::new(x(0.),y),Point::new(right,y),ORANGE,4);
    ring(dc,Point::new(x(0.),y),5.,WHITE,2);
    let offset=session.map_or(0.,|s|s.offset);
    ring(dc,Point::new(x(offset),y),8.,WHITE,3);
    label(dc,left as i32,y as i32-23,&format!("{:+.1}s history",low),CYAN);
    label(dc,(x(0.) as i32-22).max(0),y as i32-23,if session.is_some_and(|s|s.restart){"START"}else{"NOW"},WHITE);
    label(dc,(right as i32-70).max(0),y as i32-23,"+5s model",ORANGE);
    if session.is_none(){
        label(dc,24,h-70,"T inspect timeline | G patrol graph | O areas | P probe",WHITE);
    }else{
        label(dc,24,h-70,&format!("INSPECT {:+.1}s | hold Ctrl over bar or [ / ] | Home = anchor | T live",offset),WHITE);
    }
}
fn draw_opportunities(dc:HDC,s:&foresight_rs::timeline::Session,t:Option<&foresight_rs::terrain::Terrain>,probe:Option<Point>,scale:f32,w:i32,h:i32){
    use foresight_rs::opportunity::{self,Status};
    let Some(frame)=s.frame()else{return;};
    let color=|status|match status{Status::Blocked=>RED,Status::Clear=>0x0052d860,Status::Tentative=>GOLD,Status::Unknown=>0x00808080};
    // Coarse dot mask avoids painting opaque regions over gameplay.
    let step=(24.*scale).round().max(16.) as usize;
    for y in (90..(h-85).max(90) as usize).step_by(step){
        for x in (8..w.max(8) as usize).step_by(step){
            let p=Point::new(x as f32,y as f32);
            let status=opportunity::at(frame,t,p,scale);
            if matches!(status,Status::Clear|Status::Tentative){ring(dc,p,2.,color(status),1);}
        }
    }
    label(dc,12,69,"O areas: green = model-clear / amber = provisional / no dot = blocked or unknown",WHITE);
    if let Some(p)=probe{
        let status=opportunity::at(frame,t,p,scale);
        ring(dc,p,10.,color(status),2);
        label(dc,p.x as i32+12,p.y as i32+12,&format!("PROBE: {:?}",status),color(status));
        let windows=opportunity::windows(s.future_frames(),s.anchor,t,p,scale);
        let left=24.;let right=(w-24).max(25) as f32;
        let y=(h-78).max(0) as f32;
        let x=|time:f64|left+(right-left)*(time/foresight_rs::timeline::FUTURE) as f32;
        for interval in &windows{
            line(dc,Point::new(x((interval.start-0.05).max(0.)),y),Point::new(x((interval.end+0.05).min(foresight_rs::timeline::FUTURE)),y),color(interval.status),4);
        }
        let next=windows.iter().find(|i|matches!(i.status,Status::Clear|Status::Tentative)&&i.end>=s.offset.max(0.));
        let msg=next.map_or_else(||"Probe: no known opening in horizon".to_string(),|i|format!("Probe: {:?} {:.1}-{:.1}s (sampled, not reachable guarantee)",i.status,i.start,i.end));
        label(dc,24,(y-19.) as i32,&msg,WHITE);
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
            ring(dc,p,(spec.drone_clearance*scale).max(7.),color,1);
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
            Kind::Mine=>ring(dc,o.position,(spec.mine_clearance*scale).max(7.),RED,2),
            Kind::Door=>draw_box(dc,o.position,48.*scale,48.*scale,BLUE),
            Kind::Switch=>draw_box(dc,o.position,26.*scale,18.*scale,BLUE),
        }
    }
    if let Some(p)=frame.ninja{ring(dc,p,16.*scale,WHITE,2);}
    label(dc,12,31,&format!("{} of {} located | {} periodic | {} replay | {} provisional | {} unknown",frame.units.len()-unknown,frame.units.len(),confirmed,replay,provisional,unknown),WHITE);
    if predicted{label(dc,12,50,if session.restart{"R = prior attempt | purple ? = simulation | unknown if no opening recorded"}else if frame.phase!=Phase::Running&&confirmed+provisional==0{"No moving-world forecast at anchor."}else{"Orange = periodic forecast | purple ? = bounded route estimate | no player forecast"},WHITE);}
}

// Observe only the configured jump key, only while the attached game is
// foreground and a restart dialog is visible. No input is swallowed or sent.
struct JumpMonitor{
    target:std::sync::Arc<std::sync::atomic::AtomicUsize>,
    armed:std::sync::Arc<std::sync::atomic::AtomicBool>,
    stop:std::sync::Arc<std::sync::atomic::AtomicBool>,
    event:std::sync::Arc<std::sync::Mutex<Option<f64>>>,
    worker:Option<thread::JoinHandle<()>>,
}
impl JumpMonitor{
    fn new(key:i32,clock:Instant)->Self{
        use std::sync::{Arc,Mutex,atomic::{AtomicUsize,AtomicBool,Ordering}};
        let target=Arc::new(AtomicUsize::new(0));let armed=Arc::new(AtomicBool::new(false));
        let stop=Arc::new(AtomicBool::new(false));let event=Arc::new(Mutex::new(None));
        let (t,a,s,e)=(target.clone(),armed.clone(),stop.clone(),event.clone());
        let worker=thread::spawn(move||{
            let mut active=false;let mut previous=false;
            while !s.load(Ordering::Relaxed){
                let hwnd=t.load(Ordering::Relaxed);
                let listening=hwnd!=0&&a.load(Ordering::Relaxed)&&unsafe{GetForegroundWindow()} as usize==hwnd;
                if listening{
                    let down=unsafe{GetAsyncKeyState(key)}<0;
                    if active&&down&&!previous{
                        if let Ok(mut value)=e.lock(){*value=Some(clock.elapsed().as_secs_f64());}
                    }
                    previous=down;
                }
                active=listening;
                thread::sleep(Duration::from_millis(5));
            }
        });
        Self{target,armed,stop,event,worker:Some(worker)}
    }
    fn configure(&self,hwnd:HWND,armed:bool){
        use std::sync::atomic::Ordering;
        self.target.store(hwnd as usize,Ordering::Relaxed);
        self.armed.store(armed,Ordering::Relaxed);
    }
    fn take(&self)->Option<f64>{self.event.lock().ok()?.take()}
    fn clear(&self){self.configure(null_mut(),false);let _=self.take();}
}
impl Drop for JumpMonitor{
    fn drop(&mut self){
        self.stop.store(true,std::sync::atomic::Ordering::Relaxed);
        if let Some(w)=self.worker.take(){let _=w.join();}
    }
}
fn jump_key()->(i32,String){
    let name=std::env::var("FORESIGHT_JUMP_KEY").unwrap_or_else(|_|"SHIFT".into()).to_ascii_uppercase();
    let key=match name.as_str(){"SHIFT"=>VK_SHIFT,"SPACE"=>VK_SPACE,"CTRL"=>VK_CONTROL,
        _ if name.len()==1&&name.as_bytes()[0].is_ascii_alphanumeric()=>name.as_bytes()[0] as i32,
        _=>VK_SHIFT};
    (key,if key==VK_SHIFT{"SHIFT".into()}else{name})
}

pub fn run()->Result<(),String>{
    unsafe{SetProcessDPIAware();}
    let overlay=Overlay::new()?;
    println!("Foresight N v0.14 | focus Flash Player, wait at restart dialog, then press JUMP.");
    println!("T timeline | O opportunity grid | P location probe | G graph | F1 terrain | F2 patrol display | F11 reset level | F3 save clean frame | F4 switch capture | F7 seed ninja | F8 select object | X guide | F9 hide | F10 attach | F12 exit");
    let keys=[VK_F3,VK_F4,VK_F5,VK_F6,VK_F7,VK_F8,VK_F9,VK_F10,VK_F11,VK_F12,0x58,VK_F2,VK_F1,0x54,0x47,0xDB,0xDD,VK_HOME,0x4F,0x50];
    let mut old_keys=[false;20];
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
    let spec=ninja::NinjaSpec::default();
    let clock=Instant::now();
    let (jump_vk,jump_name)=jump_key();
    let jump=JumpMonitor::new(jump_vk,clock);
    println!("Configured jump: {} (FORESIGHT_JUMP_KEY overrides)",jump_name);
    loop{
        let begin=Instant::now();
        unsafe{
            let mut msg:MSG=zeroed();
            while PeekMessageW(&mut msg,null_mut(),0,0,PM_REMOVE)!=0{
                if msg.message==WM_QUIT{return Ok(());}
                TranslateMessage(&msg);DispatchMessageW(&msg);
            }
        }
        let current=keys.map(|k|unsafe{GetAsyncKeyState(k)<0});
        let pressed=std::array::from_fn::<bool,20,_>(|i|current[i]&&!old_keys[i]);
        old_keys=current;
        let foreground=unsafe{GetForegroundWindow()};
        if pressed[9]{if cache_dirty&&cache_writable{if let Err(e)=cache.save(cache_path){eprintln!("Cache save failed: {e}");}}return Ok(());}
        if !target.is_null()&&unsafe{IsWindow(target)}==0{target=null_mut();}
        if !foreground.is_null()&&foreground!=overlay.0
            &&(pressed[7]||(target.is_null()&&matches_game(foreground))){
            if target!=foreground{
                target=foreground;previous_rect=None;level.reset();bootstrap=foresight_rs::bootstrap::Bootstrap::default();jump.clear();selected=None;desktop_capture=false;
                println!("Attached: {}",title(target));
            }
        }
        if target.is_null()||target!=foreground||unsafe{IsIconic(target)}!=0{
            if active{overlay.hide();active=false;level.suspend();bootstrap.interrupt();jump.clear();}
            thread::sleep(Duration::from_millis(40));continue;
        }
        if pressed[6]{enabled=!enabled;}
        if pressed[10]{guide=!guide;}
        if pressed[11]{patrol_display=(patrol_display+1)%3;}
        if pressed[12]{terrain_display=!terrain_display;}
        if pressed[14]{graph_display=!graph_display;}
        if pressed[18]{opportunity_display=!opportunity_display;}
        if pressed[1]{desktop_capture=!desktop_capture;level.suspend();bootstrap.interrupt();jump.clear();}
        if pressed[2]||pressed[3]||pressed[8]{
            if pressed[2]{scale_adjust=(scale_adjust/1.15).max(0.25);}
            if pressed[3]{scale_adjust=(scale_adjust*1.15).min(4.);}
            level.reset();bootstrap=foresight_rs::bootstrap::Bootstrap::default();jump.clear();selected=None;
        }
        if !enabled{
            if active{overlay.hide();active=false;level.suspend();bootstrap.interrupt();jump.clear();}
            thread::sleep(Duration::from_millis(40));continue;
        }
        let Some(rect)=client_rect(target) else{
            if active{overlay.hide();active=false;level.suspend();bootstrap.interrupt();jump.clear();}
            thread::sleep(Duration::from_millis(40));continue;
        };
        let(x,y,w,h)=rect;
        if previous_rect!=Some(rect){
            if previous_rect.map(|r|(r.2,r.3))!=Some((w,h)){
                buffers=Some((Dib::new(w,h)?,Dib::new(w,h)?));
                level.reset();bootstrap=foresight_rs::bootstrap::Bootstrap::default();jump.clear();selected=None;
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
                println!("PrintWindow unavailable/blank: using hidden-overlay desktop capture (may flicker). F4 retries.");
                desktop_capture=true;
            }
            overlay.hide();active=false;
            unsafe{DwmFlush();}
            ok=capture.capture(x,y,&mut rgb);
        }
        if !ok||!looks_like_n(&rgb){
            overlay.hide();active=false;level.suspend();bootstrap.interrupt();jump.clear();
            thread::sleep(Duration::from_millis(100));continue;
        }
        if pressed[0]{
            match save_frame(w,h,&rgb){Ok(())=>println!("Saved foresight-clean-frame.ppm"),Err(e)=>eprintln!("Save failed: {e}")}
        }
        let scale=(w as f32/1920.).min(h as f32/704.).max(0.15)*scale_adjust;
        let scene=ninja::detect(w as usize,h as usize,&rgb,scale);
        let now=captured_at;
        // A seed selects a real nearby black-player candidate if available;
        // it does not establish a permanent mouse-coordinate origin.
        if pressed[4]{
            if let Some(p)=cursor(x,y,w,h){
                if let Some(candidate)=scene.ninja_candidates.iter().copied()
                    .filter(|c|c.distance(p)<45.*scale)
                    .min_by(|a,b|a.distance(p).total_cmp(&b.distance(p))){
                    level.seed_ninja(candidate);
                }else{println!("No black ninja candidate near cursor.");}
            }
        }
        let previous_phase=level.phase;
        let key_event=jump.take();
        let event=bootstrap.update(&mut level,&scene,now,scale,key_event);
        jump.configure(target,scene.dialog.is_some());
        if matches!(event,foresight_rs::bootstrap::Event::Seeded|foresight_rs::bootstrap::Event::Resynced){
            session=None;session_graph=None;session_terrain=None;probe=None;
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
            session=None;session_graph=None;session_terrain=None;probe=None;graph_update=f64::NEG_INFINITY;
        }
        history.record(&level,now);
        if now-graph_update>=0.5{
            graph=foresight_rs::spatial_graph::PatrolGraph::from_level(&level,(12.*scale).max(3.));
            graph_update=now;
        }
        if pressed[13]&&bootstrap.ready(){
            if session.is_some(){session=None;session_graph=None;session_terrain=None;probe=None;}
            else{
                session=if unsafe{GetAsyncKeyState(VK_SHIFT)}<0{history.freeze_live(&level,now,terrain.as_ref(),scale)}else{history.freeze_scaled(&level,now,terrain.as_ref(),scale)};
                if session.is_some(){session_terrain=terrain.clone();probe=None;session_graph=Some(foresight_rs::spatial_graph::PatrolGraph::from_level(&level,(12.*scale).max(3.)));}
            }
        }
        if let Some(s)=&mut session{
            if pressed[19]{probe=cursor(x,y,w,h);}
            if pressed[15]{s.set_offset(s.offset-0.1);}
            if pressed[16]{s.set_offset(s.offset+0.1);}
            if pressed[17]{s.set_offset(0.);}
            if unsafe{GetAsyncKeyState(VK_CONTROL)}<0{
                if let Some(p)=cursor(x,y,w,h){
                    if p.y>=(h-55) as f32{
                        let frac=((p.x-24.)/((w-48).max(1) as f32)).clamp(0.,1.);
                        s.set_offset(s.earliest()+(foresight_rs::timeline::FUTURE-s.earliest())*frac as f64);
                    }
                }
            }
        }
        if pressed[5]{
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
        if !bootstrap.ready(){
            session=None;session_graph=None;session_terrain=None;probe=None;
            label(dc,12,12,bootstrap.status(),WHITE);
            label(dc,12,31,&format!("Jump key: {} | F11 recalibrate | detected drones {}",jump_name,scene.drones.len()),WHITE);
            label(dc,12,50,"Wait for READY at the death/restart prompt, then press jump normally.",WHITE);
            if !active{unsafe{SetWindowPos(overlay.0,HWND_TOPMOST,x,y,w,h,SWP_NOACTIVATE|SWP_SHOWWINDOW);}active=true;}
            canvas.present(overlay.0);
            thread::sleep(Duration::from_millis(80).saturating_sub(begin.elapsed()));continue;
        }
        if let Some(s)=&session{
            if graph_display{if let Some(g)=&session_graph{draw_patrol_graph(dc,g);}}
            if opportunity_display{draw_opportunities(dc,s,session_terrain.as_ref(),probe,scale,w,h);}
            draw_reconstruction(dc,s,scale,&spec);
            let samples:usize=level.drones.iter().map(|d|d.patrol.sample_count()).sum();
            let learned=level.drones.iter().filter(|d|!d.patrol.patterns.is_empty()).count();
            label(dc,12,88,&format!("LIVE tracker: {} | {} samples | {} learned | T refresh inspection",if level.world_moving{"MOVING"}else{"STILL / uncertain"},samples,learned),WHITE);
            timeline_bar(dc,w,h,Some(s));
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
                    ring(dc,p,(spec.mine_clearance*scale).max(7.),RED,2);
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
            ring(dc,p,(spec.drone_clearance*scale).max(7.),RED,1);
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
        label(dc,12,50,"T restart preview | Shift+T live timeline | G graph | F11 recalibrate",WHITE);
        if !level.locked{label(dc,12,69,"Waiting for 3 consistent frames. Use F11 at a fresh level.",WHITE);}
        else if level.ninja.is_none()&&level.phase==Phase::Running{label(dc,12,69,"Ninja not confidently recognized: guide origin unavailable.",WHITE);}
        let directed=level.drones.iter().filter(|d|d.visible&&d.heading.is_some()).count();
        let fitted=scene.drone_sprites.len();
        let edges:usize=level.drones.iter().map(|d|d.patrol.coverage.edges.len()).sum();
        let samples:usize=level.drones.iter().map(|d|d.patrol.sample_count()).sum();
        label(dc,12,88,&format!("Drone world: {} | dot headings {}/{} | outline fits {} | {} route edges | {} learning samples",if level.world_moving{"MOVING"}else{"STILL / uncertain"},directed,matched,fitted,edges,samples),WHITE);
        label(dc,12,107,&format!("{} | attempt {} | t={:.2}s | jump {}",bootstrap.status(),level.restart_count,level.attempt_elapsed(now).unwrap_or(0.),jump_name),WHITE);
        timeline_bar(dc,w,h,None);
        if !active{
            unsafe{SetWindowPos(overlay.0,HWND_TOPMOST,x,y,w,h,SWP_NOACTIVATE|SWP_SHOWWINDOW);}
            active=true;
        }
        canvas.present(overlay.0);
        thread::sleep(Duration::from_millis(80).saturating_sub(begin.elapsed()));
    }
}
