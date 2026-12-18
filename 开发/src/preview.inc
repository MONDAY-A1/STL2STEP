// Local software renderer.  STEP colours and edge IDs come from its actual
// topological faces, never from the triangles used for display.
namespace viewer {
using Vec=Eigen::Vector3f;
constexpr UINT Loaded=WM_APP+41;
constexpr uint32_t Sky=0xEAE8E2,Grid=0xCDCAC2;
struct Model {
 V center=V::Zero();double extent=1;
 bool warning=false;
 vector<Vec> points,normals;
 vector<Tri> tris;
 Ids faceId,kind;
 bool step=false;
 wstring caption,summary;
 int splineFaces=0;
 wstring categories(int screwFaces=0)const{
  wstring text=summary;
  auto add=[&](const wchar_t*name,int n){
   if(n){if(!text.empty())text+=L"    ";text+=name;text+=to_wstring(n);}
  };
  if(screwFaces<0||screwFaces>splineFaces)screwFaces=0;
  add(L"螺旋面 ",screwFaces);add(L"样条 ",splineFaces-screwFaces);return text;
 }
};
wstring dimension(double x){
 wchar_t s[64];swprintf(s,64,L"%.3f",x);
 wstring v=s;while(v.ends_with(L"0"))v.pop_back();if(v.ends_with(L"."))v.pop_back();return v;
}
shared_ptr<Model> read(const fs::path& path,bool step,double scale){
 auto out=make_shared<Model>();out->step=step;
 Mesh m;
 if(step){
  FaceSpans spans;
  if(path.extension()==L".view")snapshot::load(path,m,spans);
  else m=triangulate(readStep(path),.08,&spans);
  int count=0;int types[11]{};
  for(auto span:spans){
   types[clamp(span.kind,0,10)]++;
   out->faceId.insert(out->faceId.end(),span.triangles,count++);
  }
  if(out->faceId.size()!=m.t.size())throw runtime_error("Face order mismatch");
  out->kind=move(m.kind);
  out->caption=wstring(path.filename()==L"draft.view"?L"重建预览":L"STEP")+L"   /   "+to_wstring(count)+L" 个面";
  auto category=[&](const wchar_t*name,int n){
   if(n){if(!out->summary.empty())out->summary+=L"    ";out->summary+=name;out->summary+=L" "+to_wstring(n);}
  };
  category(L"平面",types[0]);category(L"圆柱",types[1]);category(L"圆锥",types[2]);
  category(L"圆环",types[4]);category(L"球面",types[3]);category(L"旋转",types[7]);
  out->splineFaces=types[5]+types[6];category(L"其他",types[8]+types[9]+types[10]);
 }else{
  m=loadStl(path,scale);out->warning=m.open||m.nonman;
  out->caption=L"STL   /   "+to_wstring(m.t.size())+L" 个三角面";
  out->summary=L"顶点 "+to_wstring(m.p.size())+L"    开放边 "+to_wstring(m.open)+L"    非流形边 "+to_wstring(m.nonman);
 }
 V ext=m.hi-m.lo,center=(m.hi+m.lo)*.5;
 if(!ext.allFinite()||ext.maxCoeff()<=0)throw runtime_error("Empty bounds");
 out->caption+=(step?L"      ≈ ":L"      ")+dimension(ext.x())+L" × "+dimension(ext.y())+L" × "+dimension(ext.z())+L" mm";
 out->center=center;out->extent=ext.maxCoeff();
 out->points.reserve(m.p.size());out->normals.reserve(m.t.size());
 for(auto&p:m.p)out->points.push_back(((p-center)/ext.maxCoeff()).cast<float>());
 out->tris=move(m.t);
 for(auto f:out->tris){
  auto a=out->points[f[0]],b=out->points[f[1]],c=out->points[f[2]];
  out->normals.push_back((b-a).cross(c-a).normalized());
 }
 return out;
}
// A single worker serializes OCCT reads. Ignore late results after a change
// of selection. Keep only the current item's two views for instant A/B toggles.
struct Request {fs::path path;bool step;double scale;uint64_t id;};
class Loader {
 mutex lock;condition_variable cv;thread worker;
 bool closing=false;uint64_t seq=0;optional<Request> todo;
 shared_ptr<Model> result;bool complete=false;
 public:
 void start(HWND canvas){
  worker=thread([this,canvas]{
   unique_lock guard(lock);
   for(;;){
    cv.wait(guard,[&]{return closing||todo.has_value();});
    if(closing)return;
    auto req=move(*todo);todo.reset();guard.unlock();
    shared_ptr<Model> item;
    try{item=read(req.path,req.step,req.scale);}catch(...){}
    guard.lock();
    if(req.id==seq&&!closing){
     result=move(item);complete=true;PostMessageW(canvas,Loaded,0,0);
    }
   }
  });
 }
 void request(const fs::path&path,bool step,double scale){
  lock_guard guard(lock);seq++;complete=false;result.reset();todo.reset();
  if(!path.empty()){todo=Request{path,step,scale,seq};cv.notify_one();}
 }
 bool get(shared_ptr<Model>&item){
  lock_guard guard(lock);if(!complete)return false;item=move(result);complete=false;return true;
 }
 void close(){
  {lock_guard guard(lock);closing=true;cv.notify_all();}
  if(worker.joinable())worker.join();
 }
 ~Loader(){close();}
}loader;
HWND canvas;
wstring quality;
struct Marker{V p;double distance,target;bool curved;};
vector<Marker> locations;
int active=0;
bool marking=false,centerNext=false;
vector<POINT> dots;
wstring precise(double x){
 wchar_t buf[48];swprintf(buf,48,L"%.6g",x);return buf;
}


shared_ptr<Model> models[2],model;
shared_ptr<Model> previous;
bool showingStep=false,edges[2]={false,true},loading=false,failed=false;
bool hasMarks(){return showingStep&&marking&&!locations.empty();}
// World -> screen space (right, up, toward the eye). The startup view
// matches the previous camera, but subsequent drags have no world-up axis.
Eigen::Quaterniond homeView(){
 constexpr double yaw=-1.07,pitch=.54;
 return Eigen::AngleAxisd(pitch-pi/2,V::UnitX())*Eigen::AngleAxisd(-yaw-pi/2,V::UnitZ());
}
Eigen::Quaterniond orientation=homeView();
void rotateView(double dx,double dy,bool roll){
 // Apply the rotation in screen coordinates, even when upside down.
 // The front of the model follows the pointer. Alt rolls in the view plane.
 V axis=roll?V(0,0,-dx):V(dy,dx,0);
 double length=axis.norm();
 if(length==0)return;
 auto delta=Eigen::AngleAxisd(length*.009/dpi,axis/length);
 orientation=(delta*orientation).normalized();
}
double zoom=1.,panX=0.,panY=0.;
enum class Drag{None,Orbit,Roll,Pan};
Drag drag=Drag::None;
UINT releaseButton=0;
POINT anchor{};bool moving=false;
void reset(){centerNext=false;orientation=homeView();zoom=1.;panX=panY=0;}
void redraw(){InvalidateRect(canvas,nullptr,FALSE);}
void show(fs::path path,bool step,double scale,bool change=false){
 if(change||!step){marking=false;locations.clear();dots.clear();active=0;centerNext=false;}
 if(change){models[0].reset();models[1].reset();reset();}
 if(change||!step)previous.reset();
 showingStep=step;model=models[step];failed=false;loading=!path.empty()&&!model;
 if(loading&&previous)model=previous;
 loader.request(loading?path:fs::path{},step,scale);
 SetWindowTextW(canvas,model?model->caption.c_str():loading?L"载入中":L"模型预览");
 redraw();
}
void upgradeOutput(){previous=models[1];models[1].reset();}
void interactive(){moving=true;SetTimer(canvas,1,110,nullptr);redraw();}
void zoomAt(double factor,double x,double y){
 double next=clamp(zoom*factor,.3,16.);
 panX=x-(x-panX)*(next/zoom);panY=y-(y-panY)*(next/zoom);zoom=next;interactive();
}
struct Camera{
 Vec dirEye,right,up;
 Camera(){
  const Eigen::Matrix3f axes=orientation.toRotationMatrix().cast<float>();
  right=axes.row(0).transpose();
  up=axes.row(1).transpose();
  dirEye=axes.row(2).transpose();
 }
};
uint32_t shade(Vec n,const Camera&cam,int kind){
 if(n.dot(cam.dirEye)<0)n=-n;
 // Soft studio light with a cool hemisphere and a narrow specular band.
 float x=n.dot(cam.right),y=n.dot(cam.up),z=n.dot(cam.dirEye);
 float diffuse=clamp(-.42f*x+.71f*y+.53f*z,0.f,1.f);
 float t=max(0.f,-.24f*x+.41f*y+.879f*z),t2=t*t,t4=t2*t2,t8=t4*t4;float spec=t8*t8*t2;
 float intensity=.55f+.12f*y+.4f*diffuse+.08f*z,add=8+38*spec;
 uint32_t base=0xA4AFB5;
 if(kind>=0){
  constexpr uint32_t colors[]={0xB4B9BC,0x75ADA7,0xDBA968,0x939FC0,0xB89FC1,0x9BACC0,0x9BACC0,0xBA9BDD,0x76B3BD,0x9BACC0,0x9BACC0};
  base=colors[min(kind,10)];
 }
 auto channel=[&](int k){return uint32_t(min(255.f,float((base>>k)&255)*intensity+add));};
 return (channel(16)<<16)|(channel(8)<<8)|channel(0);
}
struct Raster{
 int w,h;
 float projection=1;
 vector<uint32_t> rgb;vector<float> depth;vector<int> ids;vector<Vec> screen;
 void triangle(const Vec&a,const Vec&b,const Vec&c,uint32_t paint,int face){
  float x1=b.x()-a.x(),y1=b.y()-a.y(),x2=c.x()-a.x(),y2=c.y()-a.y();
  float det=x1*y2-x2*y1;if(abs(det)<1e-8f)return;
  int xl=max(0,int(floor(min({a.x(),b.x(),c.x()})))),xr=min(w-1,int(ceil(max({a.x(),b.x(),c.x()}))));
  int yl=max(0,int(floor(min({a.y(),b.y(),c.y()})))),yr=min(h-1,int(ceil(max({a.y(),b.y(),c.y()}))));
  if(xl>xr||yl>yr)return;
  float dz1=b.z()-a.z(),dz2=c.z()-a.z(),inv=1/det;
  for(int y=yl;y<=yr;y++){
   float yy=y+.5f-a.y();
   int first=xl,last=xr;
   // Thin STL triangles can span most of the window. Clip the candidate
   // interval on each scan line before the exact barycentric depth test.
   if(xr-xl>12){
    float l=float(w),r=0,scan=y+.5f;
    auto intersect=[&](const Vec&p,const Vec&q){
     if(scan<min(p.y(),q.y())||scan>max(p.y(),q.y())||p.y()==q.y())return;
     float t=(scan-p.y())/(q.y()-p.y()),hit=p.x()+(q.x()-p.x())*t;
     l=min(l,hit);r=max(r,hit);
    };
    intersect(a,b);intersect(b,c);intersect(c,a);
    first=max(first,int(floor(l))-1);last=min(last,int(ceil(r))+1);
   }
   for(int x=first;x<=last;x++){
    float xx=x+.5f-a.x();
    float u=(xx*y2-yy*x2)*inv,v=(yy*x1-xx*y1)*inv;
    if(u< -1.e-5f||v< -1.e-5f||u+v>1.00001f)continue;
    float z=a.z()+dz1*u+dz2*v;int i=y*w+x;
    if(z>depth[i]){depth[i]=z;rgb[i]=paint;ids[i]=face;}
   }
  }
 }
 void render(HDC dc,RECT r,const Camera&cam){
  int W=r.right-r.left,H=r.bottom-r.top;
  if(W<1||H<1)return;
  double scale=clamp(sqrt((moving?260000.:1800000.)/(W*double(H))),.25,moving?1.:2.);
  w=max(1,int(W*scale));h=max(1,int(H*scale));
  rgb.assign(w*h,Sky);ids.assign(w*h,-1);depth.assign(w*h,-1000);
  int dot=max(8,int(px(18)*scale)),d=max(1,int(round(scale*dpi)));
  for(int y=dot/2;y<h-d;y+=dot)for(int x=dot/2;x<w-d;x+=dot)
   for(int j=0;j<d;j++)for(int i=0;i<d;i++)rgb[(y+j)*w+x+i]=Grid;
  if(model){
   // Fit the projected geometry once per frame; rotate about the bounding centre.
   screen.resize(model->points.size());float mx=.0001f,my=.0001f;
   for(size_t i=0;i<screen.size();i++){
    auto p=model->points[i];Vec q(p.dot(cam.right),-p.dot(cam.up),p.dot(cam.dirEye));
    screen[i]=q;mx=max(mx,abs(q.x()));my=max(my,abs(q.y()));
   }
   float k=.40f*min<double>(w/mx,(h-2.f*px(13)*scale)/my)*zoom;
   projection=k;
   if(hasMarks()&&centerNext){
    Vec v=((locations[active].p-model->center)/model->extent).cast<float>();
    panX=-k*v.dot(cam.right)/w;panY=k*v.dot(cam.up)/h;centerNext=false;
   }
   for(auto&p:screen){p.x()=p.x()*k+w*(.5+panX);p.y()=p.y()*k+h*(.5+panY);}
   bool wire=edges[showingStep];
   for(size_t i=0;i<model->tris.size();i++){
    auto t=model->tris[i];int f=wire?(showingStep?model->faceId[i]:int(i)):0;
    int kind=showingStep?model->kind[i]:-1;
    triangle(screen[t[0]],screen[t[1]],screen[t[2]],shade(model->normals[i],cam,kind),f);
   }
   // Visible silhouette and face breaks only. Occluded edges never bleed through.
   int width=max(1,int(round(.55*dpi*scale)));
   for(int y=width;y<h-width;y++)for(int x=width;x<w-width;x++){
    int i=y*w+x,id=ids[i];if(id<0)continue;
    if(ids[i-width]!=id||ids[i-width*w]!=id||(ids[i+width]<0||ids[i+width*w]<0))
     rgb[i]=0x2D2C29;
   }
  }
  BITMAPINFO bi{};bi.bmiHeader.biSize=sizeof(BITMAPINFOHEADER);
  bi.bmiHeader.biWidth=w;bi.bmiHeader.biHeight=-h;bi.bmiHeader.biPlanes=1;bi.bmiHeader.biBitCount=32;
  SetStretchBltMode(dc,HALFTONE);SetBrushOrgEx(dc,0,0,nullptr);
  StretchDIBits(dc,r.left,r.top,W,H,0,0,w,h,rgb.data(),&bi,DIB_RGB_COLORS,SRCCOPY);
 }
}raster;
// Reuse the exact projection applied to the displayed STEP triangles.
void drawMarkers(HDC dc,RECT r,const Camera&cam){
 dots.clear();if(!model||!hasMarks())return;
 const auto W=r.right,H=r.bottom;
 vector<bool> hidden;
 for(auto&mark:locations){
  Vec v=((mark.p-model->center)/model->extent).cast<float>();
  double x=raster.projection*v.dot(cam.right)/raster.w+.5+panX;
  double y=-raster.projection*v.dot(cam.up)/raster.h+.5+panY;
  int ix=clamp(int(x*raster.w),0,raster.w-1),iy=clamp(int(y*raster.h),0,raster.h-1);
  hidden.push_back(raster.depth[iy*raster.w+ix]>v.dot(cam.dirEye)+max(.0015, .022/model->extent));
  dots.push_back({LONG(lround(x*W)),LONG(lround(y*H))});
 }
 auto dot=[&](int idx){
  auto p=dots[idx];bool selected=idx==active;
  if(p.x<0||p.x>=W||p.y<px(31)||p.y>=H-px(34))return;
  int radius=px(selected?6:3);
  COLORREF color=hidden[idx]?RGB(210,103,25):RGB(211,44,46);
  auto pen=CreatePen(PS_SOLID,max(1,px(1)),hidden[idx]?color:White);
  auto brush=CreateSolidBrush(color);
  auto oldPen=SelectObject(dc,pen);
  auto oldBrush=SelectObject(dc,hidden[idx]?GetStockObject(NULL_BRUSH):HGDIOBJ(brush));
  Ellipse(dc,p.x-radius,p.y-radius,p.x+radius+1,p.y+radius+1);
  SelectObject(dc,oldPen);DeleteObject(pen);SelectObject(dc,oldBrush);DeleteObject(brush);
  if(!selected)return;
  auto ring=CreatePen(PS_SOLID,max(1,px(2)),RGB(138,22,47));
  oldPen=SelectObject(dc,ring);oldBrush=SelectObject(dc,GetStockObject(NULL_BRUSH));
  int t=px(10);Ellipse(dc,p.x-t,p.y-t,p.x+t+1,p.y+t+1);
  SelectObject(dc,oldBrush);SelectObject(dc,oldPen);DeleteObject(ring);
 };
 for(int i=0;i<int(dots.size());i++)if(i!=active&&hidden[i])dot(i);
 for(int i=0;i<int(dots.size());i++)if(i!=active&&!hidden[i])dot(i);
 dot(active);
}
void details(HDC dc,RECT r){
 int W=r.right,H=r.bottom;
 auto&m=locations[active];
 card(dc,{px(4),H-px(34),W-px(4),H-px(2)},RGB(255,245,232));
 auto nav=[&](int x,const wchar_t*t){
  RECT b{x,H-px(31),x+px(54),H-px(5)};
  card(dc,b,RGB(252,225,189),6);label(dc,small,t,b,Orange,DT_CENTER);
 };
 nav(px(8),L"上一处");nav(W-px(62),L"下一处");
 wstring status=to_wstring(active+1)+L" / "+to_wstring(locations.size())+
  (m.curved?L"   曲面 ":L"   平面 ")+precise(m.distance)+L" / "+precise(m.target)+L" mm   ("+dimension(m.p.x())+L", "+dimension(m.p.y())+L", "+dimension(m.p.z())+L")";
 label(dc,small,status,{px(66),H-px(33),W-px(66),H-px(3)},Orange,DT_CENTER);
}
bool pick(int x,int y,RECT r){
 if(!hasMarks()||!model)return false;
 int id=-1,n=locations.size();
 if(y>=r.bottom-px(34)){
  if(x<=px(65))id=(active+n-1)%n;
  else if(x>=r.right-px(65))id=(active+1)%n;
  else id=active;
  centerNext=true;
 }else{
  double best=px(10);
  for(int i=0;i<int(dots.size());i++){
   double d=hypot(double(x-dots[i].x),double(y-dots[i].y));
   if(d<best){best=d;id=i;}
  }
 }
 if(id<0)return false;
 active=id;redraw();return true;
}
void drawAxes(HDC dc,int H,const Camera&cam){
 int cx=px(42),cy=H-px(43);
 for(int i=0;i<3;i++){
  COLORREF color=i==0?RGB(186,82,53):i==1?RGB(0,118,99):RGB(43,102,175);
  auto pen=CreatePen(PS_SOLID,px(2),color);auto old=SelectObject(dc,pen);
  MoveToEx(dc,cx,cy,nullptr);LineTo(dc,cx+int(px(22)*cam.right[i]),cy-int(px(22)*cam.up[i]));
  SelectObject(dc,old);DeleteObject(pen);
  int x=cx+int(px(31)*cam.right[i]),y=cy-int(px(31)*cam.up[i]);
  label(dc,small,wstring(1,L"XYZ"[i]),{x-px(8),y-px(10),x+px(8),y+px(10)},color,DT_CENTER);
 }
}
void paint(HWND h){
 PAINTSTRUCT ps;auto front=BeginPaint(h,&ps);RECT r;GetClientRect(h,&r);
 auto dc=CreateCompatibleDC(front);auto bitmap=CreateCompatibleBitmap(front,r.right,r.bottom);auto old=SelectObject(dc,bitmap);
 Camera cam;raster.render(dc,r,cam);
 if(model){
  drawAxes(dc,r.bottom-(hasMarks()?px(27):0),cam);drawMarkers(dc,r,cam);
  int detail=showingStep&&!quality.empty()?px(322):0;
  card(dc,{px(3),px(3),r.right-px(3),px(30)},RGB(234,232,226));
  label(dc,small,model->caption,{px(12),px(5),r.right-px(12)-detail,px(30)},Ink);
  if(detail)label(dc,small,quality,{r.right-detail,px(5),r.right-px(12),px(30)},Ink,DT_RIGHT);
  if(hasMarks())details(dc,r);
  else{
  card(dc,{px(83),r.bottom-px(32),r.right-px(3),r.bottom-px(3)},RGB(234,232,226));
  label(dc,small,(model->warning?L"输入警告    ":L"")+model->categories(),{px(86),r.bottom-px(32),r.right-px(14),r.bottom-px(6)},model->warning?Orange:Ink,DT_RIGHT);
  }
 }else{
  int y=r.bottom/2;
  auto main=loading?(showingStep?L"正在读取 STEP 曲面…":L"正在读取 STL 网格…"):
            failed?L"无法预览此文件":L"将 STL 文件或文件夹拖到这里";
  if(!loading&&!failed){
   auto pen=CreatePen(PS_SOLID,max(1,px(2)),Ink);auto prev=SelectObject(dc,pen);
   int x=r.right/2;y-=px(28);
   auto pt=[&](int a,int b){return POINT{x+LONG(a*dpi),y+LONG(b*dpi)};};
   POINT cube[]={pt(0,-31),pt(28,-16),pt(28,16),pt(0,31),pt(-28,16),pt(-28,-16),pt(0,-31)};
   Polyline(dc,cube,7);
   POINT rim[]={cube[5],pt(0,0),cube[1]};Polyline(dc,rim,3);
   MoveToEx(dc,x,y,nullptr);LineTo(dc,x,cube[3].y);
   SelectObject(dc,prev);DeleteObject(pen);y+=px(43);
  }
  label(dc,bold,main,{0,y,r.right,y+px(34)},Ink,DT_CENTER);
 }
 BitBlt(front,0,0,r.right,r.bottom,dc,0,0,SRCCOPY);
 SelectObject(dc,old);DeleteObject(bitmap);DeleteDC(dc);EndPaint(h,&ps);
}
LRESULT CALLBACK proc(HWND h,UINT msg,WPARAM w,LPARAM l){
 RECT rc;GetClientRect(h,&rc);int x=GET_X_LPARAM(l),y=GET_Y_LPARAM(l);
 switch(msg){
  case WM_PAINT:paint(h);return 0;
  case WM_ERASEBKGND:return 1;
  case Loaded:
   if(loader.get(model)){
    loading=false;if(!model&&previous)model=previous;previous.reset();failed=!model;models[showingStep]=model;
    SetWindowTextW(h,model?model->caption.c_str():L"预览失败");redraw();
   }return 0;
  case WM_LBUTTONDBLCLK:reset();redraw();return 0;
  case WM_LBUTTONDOWN:case WM_MBUTTONDOWN:case WM_RBUTTONDOWN:
   if(!model||drag!=Drag::None)return 0;
   if(msg==WM_LBUTTONDOWN&&pick(x,y,rc))return 0;
   SetFocus(h);SetCapture(h);anchor={x,y};
   releaseButton=msg==WM_LBUTTONDOWN?WM_LBUTTONUP:msg==WM_MBUTTONDOWN?WM_MBUTTONUP:WM_RBUTTONUP;
   drag=msg==WM_RBUTTONDOWN?Drag::Pan:(GetKeyState(VK_MENU)&0x8000)?Drag::Roll:Drag::Orbit;
   return 0;
  case WM_MOUSEMOVE:
   if(drag!=Drag::None&&model){
    int dx=x-anchor.x,dy=y-anchor.y;anchor={x,y};
    if(drag==Drag::Pan){panX+=double(dx)/max(1L,rc.right);panY+=double(dy)/max(1L,rc.bottom);}
    else rotateView(dx,dy,drag==Drag::Roll);
    interactive();
   }return 0;
  case WM_LBUTTONUP:case WM_MBUTTONUP:case WM_RBUTTONUP:
   if(msg==releaseButton&&GetCapture()==h)ReleaseCapture();
   return 0;
  case WM_CAPTURECHANGED:drag=Drag::None;releaseButton=0;moving=false;redraw();return 0;
  case WM_TIMER:KillTimer(h,1);moving=false;redraw();return 0;
  case WM_MOUSEWHEEL:{
   POINT p{x,y};ScreenToClient(h,&p);
   if(model)zoomAt(pow(1.13,GET_WHEEL_DELTA_WPARAM(w)/120.),p.x/double(max(1L,rc.right))-.5,p.y/double(max(1L,rc.bottom))-.5);
   return 0;
  }
  case WM_DROPFILES:return SendMessageW(GetParent(h),msg,w,l);
 }
 return DefWindowProcW(h,msg,w,l);
}
void create(HWND parent){
 WNDCLASSW cls{};cls.hInstance=GetModuleHandleW(nullptr);cls.lpszClassName=L"STL2STEP_Model";
 cls.lpfnWndProc=proc;cls.style=CS_DBLCLKS|CS_HREDRAW|CS_VREDRAW;cls.hCursor=LoadCursorW(nullptr,IDC_HAND);RegisterClassW(&cls);
 canvas=CreateWindowExW(WS_EX_ACCEPTFILES,cls.lpszClassName,L"模型预览",WS_CHILD|WS_VISIBLE,0,0,0,0,parent,(HMENU)30,cls.hInstance,nullptr);
 loader.start(canvas);
}
} // namespace viewer
