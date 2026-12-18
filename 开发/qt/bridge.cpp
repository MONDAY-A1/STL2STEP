// UI adapter. Keep queue ownership, export transactions and the original camera in one place.
#include "ui_host.inc"
#define API extern "C" __declspec(dllexport)
static int serial=0;
static bool dirty=true;
static LRESULT CALLBACK monitor(HWND h,UINT m,WPARAM w,LPARAM l,UINT_PTR,DWORD_PTR){
 auto result=DefSubclassProc(h,m,w,l);
 if(m==viewer::Loaded||m==WM_TIMER||m==WM_SETTEXT)dirty=true;
 return result;
}
API bool attach(HWND parent,const wchar_t*worker,double factor){
 owner=parent;engine=worker;dpi=factor;
 OleInitialize(nullptr);
 INITCOMMONCONTROLSEX common{sizeof(common),ICC_PROGRESS_CLASS};InitCommonControlsEx(&common);
 small=type(13,400);bold=font=title=small;bg=CreateSolidBrush(Bg);white=CreateSolidBrush(White);
 WNDCLASSW cls{};cls.lpfnWndProc=windowProc;cls.hInstance=GetModuleHandleW(nullptr);cls.lpszClassName=L"StlQueueHost";
 RegisterClassW(&cls);
 auto h=CreateWindowW(cls.lpszClassName,L"",WS_POPUP,0,0,10,10,owner,nullptr,cls.hInstance,nullptr);
 if(!h||!viewer::canvas)return false;
 SetWindowSubclass(viewer::canvas,monitor,1,0);sync();return true;
}
API void appendFiles(int n,const wchar_t**p){
 vector<fs::path> files;for(int i=0;i<n;i++)files.emplace_back(p[i]);enqueue(files);dirty=true;
}
API void command(int id,int value,const wchar_t*text){
 dirty=true;
 if(id==20){selectItem(value);return;}
 if(id==21||id==29){SetWindowTextW(id==21?edit:curveEdit,text);return;}
 if(id==22){SendMessage(unit,CB_SETCURSEL,value,0);if(hasSelection()&&items[selected].state==Pending)view(false,true);return;}
 if(id==4){folder=text;return;}
 if(id==23||(id>=25&&id<=28)){
  SendMessage(GetDlgItem(wnd,id),BM_SETCHECK,value,0);sync();return;
 }
 if(id>=1&&id<=17&&IsWindowEnabled(buttons[id]))action(id);
}
API const char* stateJson(){
 static string result;
 J j;J enabled=J::array(),titles=J::array(),queue=J::array();
 for(int k=0;k<=17;k++){
  wchar_t t[128]={};if(k)GetWindowTextW(buttons[k],t,128);
  enabled.push_back(bool(k&&IsWindowEnabled(buttons[k])));titles.push_back(str(t));
 }
 for(auto&i:items)queue.push_back({str(i.input),int(i.state),str(i.output),str(i.topology),str(i.notice),i.unmeasured});
 auto note=msg;
 if(!running&&hasSelection()&&!items[selected].notice.empty())note=items[selected].notice;
 if(!running&&!feedback.empty())note=feedback;
 auto m=viewer::model;bool step=viewer::showingStep;
 auto summary=m?m->categories(step&&hasOutput()?items[selected].helixFaces:0):wstring{};
 if(dirty){serial++;dirty=false;}
 j={{"enabled",enabled},{"titles",titles},{"queue",queue},{"row",selected},{"running",running},
    {"progress",int(SendMessage(bar,PBM_GETPOS,0,0))},{"status",str(note)},{"folder",str(folder)},
    {"frame",serial},{"step",step},{"edges",viewer::edges[step]},{"loading",viewer::loading},{"failed",viewer::failed},
    {"caption",m?str(m->caption):""},{"summary",str(summary)},{"warning",bool(m&&m->warning)},
    {"quality",step?str(viewer::quality):""},{"marks",viewer::hasMarks()}};
 if(viewer::hasMarks()){
  auto&m=viewer::locations[viewer::active];
  j["mark"]={viewer::active+1,viewer::locations.size(),m.curved,m.distance,m.target,m.p.x(),m.p.y(),m.p.z()};
 }
 result=j.dump(-1,' ',false,J::error_handler_t::replace);return result.c_str();
}
API void drawFrame(int w,int h,double factor,void*dest){
 dpi=factor;
 BITMAPINFO bi{};auto&b=bi.bmiHeader;b.biSize=sizeof(b);b.biWidth=w;b.biHeight=-h;b.biPlanes=1;b.biBitCount=32;
 void*p=nullptr;auto dc=CreateCompatibleDC(nullptr);
 auto bitmap=CreateDIBSection(dc,&bi,DIB_RGB_COLORS,&p,nullptr,0);
 if(!bitmap){DeleteDC(dc);return;}
 auto old=SelectObject(dc,bitmap);
 RECT r{0,0,w,h};viewer::Camera camera;
 viewer::raster.render(dc,r,camera);
 if(viewer::model){viewer::drawAxes(dc,h-px(92),camera);viewer::drawMarkers(dc,r,camera);}
 GdiFlush();memcpy(dest,p,size_t(w)*h*4);
 SelectObject(dc,old);DeleteObject(bitmap);DeleteDC(dc);
}
API void motion(int mode,double x,double y,int w,int h){
 using namespace viewer;
 if(!model)return;
 if(mode==0||mode==1)rotateView(x,y,mode==1);
 if(mode==2){panX+=x/w;panY+=y/h;}
 if(mode==3||mode==4)zoomAt(mode==3?1.13:1/1.13,x/w-.5,y/h-.5);
 if(mode==5)pick(int(x),int(y),RECT{0,0,w,h+px(40)});
 if(mode==6&&hasMarks()){int n=locations.size();active=(active+n+int(x))%n;centerNext=true;}
 if(mode<5)interactive();dirty=true;
}
API bool detach(){
 if(running)KillTimer(wnd,1);
 if(!mayDiscard(exportCount())){if(running)SetTimer(wnd,1,90,nullptr);return false;}
 if(running)stop();
 viewer::loader.close();
 for(auto&i:items)discard(i);
 retryCleanup();DestroyWindow(wnd);DeleteObject(small);DeleteObject(bg);DeleteObject(white);OleUninitialize();return true;
}
