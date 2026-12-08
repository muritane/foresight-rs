//! Windows-only capture and click-through GDI overlay.
use foresight_rs::{Point, motion::MotionModel, ninja, tracking::Tracker};
use std::{mem::{size_of, zeroed}, ptr::{null, null_mut}, slice, thread, time::{Duration, Instant}};
use winapi::{
    shared::{minwindef::{LPARAM,LRESULT,UINT,WPARAM},windef::{HBITMAP,HDC,HGDIOBJ,HWND,POINT,RECT}},
    um::{libloaderapi::GetModuleHandleW,wingdi::*,winuser::*},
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
            // SRCCOPY deliberately omits CAPTUREBLT, which includes layered
            // windows. Capture while the target is foreground.
            if BitBlt(self.dc,0,0,self.w,self.h,screen.dc,x,y,SRCCOPY)==0{return false;}
            GdiFlush();
            let bytes=slice::from_raw_parts(self.bits,self.w as usize*self.h as usize*4);
            out.clear();
            for p in bytes.chunks_exact(4){out.extend_from_slice(&[p[2],p[1],p[0]]);}
        }
        true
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

pub fn run()->Result<(),String>{
    // Set DPI awareness before creating windows so capture and overlay use physical pixels.
    unsafe{SetProcessDPIAware();}
    let overlay=Overlay::new()?;
    println!("Foresight N overlay: open Flash Player and focus the game.");
    println!("F10 attach focused window | F7 set origin | F8 target | X guide | F5/F6 scale | F9 overlay | F12 exit");
    let keys=[VK_F5,VK_F6,VK_F7,VK_F8,VK_F9,VK_F10,VK_F12,0x58];
    let mut old_keys=[false;8];
    let mut target:HWND=null_mut();
    let mut active=false;
    let mut enabled=true;
    let mut guide=true;
    let mut scale_adjust=1.0f32;
    let mut origin=None;
    let mut goal=None;
    let mut previous_rect=None;
    let mut buffers:Option<(Dib,Dib)>=None;
    let mut rgb=Vec::new();
    let mut tracker=Tracker::default();
    let clock=Instant::now();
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
        let pressed=std::array::from_fn::<bool,8,_>(|i|current[i]&&!old_keys[i]);
        old_keys=current;
        let foreground=unsafe{GetForegroundWindow()};
        if pressed[6]{return Ok(());}
        if !target.is_null()&&unsafe{IsWindow(target)}==0{target=null_mut();}
        if !foreground.is_null()&&foreground!=overlay.0
            && (pressed[5] || (target.is_null()&&matches_game(foreground))){
            if target!=foreground{
                target=foreground;previous_rect=None;tracker.clear();origin=None;goal=None;
                println!("Attached: {}",title(target));
            }
        }
        if target.is_null()||target!=foreground||unsafe{IsIconic(target)}!=0{
            if active{overlay.hide();active=false;tracker.clear();}
            thread::sleep(Duration::from_millis(40));continue;
        }
        if pressed[4]{enabled=!enabled;}
        if pressed[7]{guide=!guide;}
        if pressed[0]{scale_adjust=(scale_adjust/1.15).max(0.25);}
        if pressed[1]{scale_adjust=(scale_adjust*1.15).min(4.);}
        if !enabled{
            if active{overlay.hide();active=false;tracker.clear();}
            thread::sleep(Duration::from_millis(40));continue;
        }
        let Some(rect)=client_rect(target) else{
            if active{overlay.hide();active=false;tracker.clear();}
            thread::sleep(Duration::from_millis(40));continue;
        };
        let (x,y,w,h)=rect;
        if previous_rect!=Some(rect){
            // Reset pixel-space state on resize; moving alone preserves local coordinates.
            if previous_rect.map(|r:(i32,i32,i32,i32)|(r.2,r.3))!=Some((w,h)){
                buffers=Some((Dib::new(w,h)?,Dib::new(w,h)?));
                origin=None;goal=None;tracker.clear();
            }
            previous_rect=Some(rect);
            overlay.hide();active=false;
        }
        let (capture,canvas)=buffers.as_ref().expect("buffers initialized");
        if !capture.capture(x,y,&mut rgb){
            overlay.hide();active=false;tracker.clear();
            thread::sleep(Duration::from_millis(80));continue;
        }
        let scale=(w as f32/1920.).min(h as f32/704.).max(0.15)*scale_adjust;
        let scene=ninja::detect(w as usize,h as usize,&rgb,scale);
        let now=clock.elapsed().as_secs_f64();
        let detections:Vec<_>=scene.drones.iter().map(|d|d.center).collect();
        tracker.update(&detections,now,(100.*scale).max(12.));
        if pressed[2]{origin=cursor(x,y,w,h);}
        if pressed[3]{
            if let Some(p)=cursor(x,y,w,h){
                goal=Some(ninja::nearest_gold(&scene,p,32.*scale).unwrap_or(p));guide=true;
            }
        }
        canvas.clear();
        let dc=canvas.dc;
        for d in &scene.gold{
            let r=((d.max.0-d.min.0+1).max(d.max.1-d.min.1+1) as f32*0.75).max(3.);
            ring(dc,d.center,r,GOLD,1);
        }
        for d in &scene.mines{
            let r=((d.max.0-d.min.0+1).max(d.max.1-d.min.1+1) as f32*2.0).max(5.);
            ring(dc,d.center,r,RED,2);
        }
        let model=MotionModel{acceleration:Point::default()};
        for t in tracker.tracks.iter().filter(|t|t.state.time==now){
            let p=t.state.position;
            ring(dc,p,(22.*scale).max(5.),CYAN,2);
            if t.observations>=2 && t.state.velocity.distance(Point::default())>5.*scale{
                let b=model.at(&t.state,0.35);
                if b.finite(){
                    let b=Point::new(b.x.clamp(0.,(w-1) as f32),b.y.clamp(0.,(h-1) as f32));
                    arrow(dc,p,b,ORANGE);
                }
            }
        }
        if guide{
            if let Some(p)=origin{ring(dc,p,7.,BLUE,2);}
            if let Some(p)=goal{
                ring(dc,p,12.,BLUE,3);
                label(dc,p.x as i32+12,p.y as i32-15,"TARGET",BLUE);
                if let Some(a)=origin{arrow(dc,a,p,BLUE);}
            }
        }
        label(dc,12,12,&format!("FORESIGHT / N | gold {} | cyan drones {} | mines {} | scale {:.2}",
            scene.gold.len(),scene.drones.len(),scene.mines.len(),scale),WHITE);
        label(dc,12,31,"Estimated rings & 0.35s motion | F7 origin / F8 target / X guide | F5/F6 scale",WHITE);
        if guide&&goal.is_some(){label(dc,12,50,"Blue = manual bearing, NOT a walkable or jump route",BLUE);}
        if scene.gold.is_empty()&&scene.drones.is_empty()&&scene.mines.is_empty(){
            label(dc,12,69,"No matching objects: try a visible N level or adjust scale.",WHITE);
        }
        if !active{
            unsafe{SetWindowPos(overlay.0,HWND_TOPMOST,x,y,w,h,SWP_NOACTIVATE|SWP_SHOWWINDOW);}
            active=true;
        }
        canvas.present(overlay.0);
        // Keep capture overhead modest and avoid claiming game-tick precision.
        thread::sleep(Duration::from_millis(65).saturating_sub(begin.elapsed()));
    }
}
