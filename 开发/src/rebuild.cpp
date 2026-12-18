#include "core.hpp"
#include "domains.hpp"
#include "rotation.hpp"
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Cone.hxx>
#include <gp_Pln.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopExp_Explorer.hxx>
#include <BRep_Tool.hxx>
#include <ShapeFix_Shell.hxx>
Shape primitive(const Mesh&,const Opt&,J&);
Shape gridPatch(const Seg&,const Region&,double);
Shape meridian(const Seg&,const Region&,const Ring&,const Ring&,double);
namespace {
struct Border{Ids points;Ring circle;bool full;optional<V> middle={};};
struct Patch{Shape shape;vector<Border> borders;};
struct Builder {
 const Seg&g;const Mesh&m;const Opt&o;double tol;J&log;
 vector<Patch> patches;map<Edge,int> borders;vector<Border> table;
 int analytic=0,splines=0;
 Builder(const Seg&seg,const Opt&opt,J&j):g(seg),m(seg.m),o(opt),tol(clamp(min(o.tol*.15,m.eps*6),1e-6,.001)),log(j),patches(seg.r.size()){}
 // Regions bounded by complete section circles. Test every supporting vertex
 // against the common-axis profile, including interior samples and apexes.
 Patch lathe(const Region&z){
  if(z.loops.empty()||z.loops.size()>2)return {};
  if(z.loops.size()==2&&min(z.loops[0].size(),z.loops[1].size())>=24){
   auto&low=z.loops[0];auto&high=z.loops[1];
   auto a=circle(m,low,arcLimit),b=circle(m,high,arcLimit);
   if(a&&b&&max(a->err,b->err)>tol&&a->ax.cross(b->ax).norm()<1.e-5){
    V axis=a->ax;if(axis.dot(b->c-a->c)<0)axis=-axis;
    bool supported=true;
    for(auto&loop:z.loops)for(size_t j=0;j<loop.size();++j){
     int t=g.across(loop[j],loop[(j+1)%loop.size()]);
     if(t>=0&&!g.r[t].flat)supported=false;
    }
    double endRadius=0;
    if(supported)if(auto fit=roundFit(m,g.points(z.faces),low,high,axis,endRadius)){
     double h=(b->c-a->c).dot(axis);Ring top=*fit;top.c+=h*axis;
     gp_Ax3 frame(pt(fit->c),dir(axis));top.r=endRadius;
     double dr=endRadius-fit->r;
     Shape side=dr==0?BRepBuilderAPI_MakeFace(gp_Cylinder(frame,fit->r),0,2*pi,0,h).Shape():
       BRepBuilderAPI_MakeFace(gp_Cone(frame,atan2(dr,h),fit->r),0,2*pi,0,hypot(h,dr)).Shape();
     log["layout_relaxed"]=true;
     const char* key=dr==0?"max_cylinder_error_mm":"max_cone_error_mm";
     log[key]=max(log.value(key,0.),fit->err);
     return {side,{{low,*fit,true},{high,top,true}}};
    }
   }
  }
  vector<Border> edges;
  for(auto&q:z.loops){
   auto fit=circle(m,q,tol);if(!fit||q.size()<10)return {};
   V area=V::Zero();for(size_t i=0;i<q.size();i++)area+=(m.p[q[i]]-fit->c).cross(m.p[q[(i+1)%q.size()]]-fit->c);
   if(area.norm()<5.6*fit->r*fit->r)return {};
   edges.push_back({q,*fit,true});
  }
  auto a=edges[0].circle;Ring b;
  auto points=g.points(z.faces);
  if(edges.size()==2)b=edges[1].circle;
  else{
   int apex=-1;
   for(int i:points)if((m.p[i]-a.c).cross(a.ax).norm()<tol){if(apex!=-1)return {};apex=i;}
   if(apex<0)return {};b={m.p[apex],a.ax,0,0};
  }
  V w=b.c-a.c;double h=w.norm();if(h<tol)return {};V axis=w/h;
  if(max(axis.cross(a.ax).norm(),axis.cross(b.ax).norm())>1e-4)return {};
  if(abs(a.r-b.r)<tol&&o.constraints)a.r=b.r=(a.r+b.r)/2;
  bool linear=true;
  for(int i:points){
   V p=m.p[i]-a.c;double t=p.dot(axis)/h;
   if(t< -tol/h||t>1+tol/h)return {};
   if(abs(p.cross(axis).norm()-a.r-(b.r-a.r)*t)>tol*2)linear=false;
  }
  if(!linear){
   if(!b.r)return {};
   auto s=meridian(g,z,a,b,tol);if(s.IsNull())return {};return {s,edges};
  }
  gp_Ax2 ax(pt(a.c),dir(axis));Shape body;
  if(abs(a.r-b.r)<1e-7)body=BRepPrimAPI_MakeCylinder(ax,a.r,h).Shape();
  else body=BRepPrimAPI_MakeCone(ax,a.r,b.r,h).Shape();
  for(TopExp_Explorer it(body,TopAbs_FACE);it.More();it.Next())
   if(BRepAdaptor_Surface(TopoDS::Face(it.Current())).GetType()!=GeomAbs_Plane)return {it.Current(),edges};
  return {};
 }
 Patch band(const Region&z){
  if(z.loops.size()!=1)return {};auto&q=z.loops[0];int n=q.size();if(n<10)return {};
  vector<Ids> chains;int start=0;
  auto neighbor=[&](int i){return g.across(q[i%n],q[(i+1)%n]);};
  while(start<n&&neighbor(start)==neighbor(start+n-1))start++;
  if(start==n)return {};
  for(int i=start;i<start+n;){
   int k=neighbor(i);Ids c{q[i%n]};
   do{c.push_back(q[++i%n]);}while(i<start+n&&neighbor(i)==k);
   if(c.size()>=5&&k>=0&&g.r[k].flat)chains.push_back(c);
  }
  if(chains.size()!=2)return {};
  auto&a=chains[0];auto&b=chains[1];auto x=circle(m,a,tol),y=circle(m,b,tol);
  if((!x||!y)&&min(a.size(),b.size())>=9){
   // Keep the two shared end generators fixed. Fit only the center's
   // coordinate on the chord bisector, and share its true arc with caps.
   V p=m.p[a.front()],q=m.p[a.back()],delta=m.p[b.back()]-p;
   double h=delta.norm();if(h<tol*10||(m.p[b.front()]-q-delta).norm()>tol)return {};
   V axis=delta/h,mid=(p+q)*.5;
   double half=(q-p).norm()*.5;
   if(half<tol*100||abs((q-p).dot(axis))>tol)return {};
   V bisect=axis.cross(q-p).normalized();
   double lhs=0,rhs=0;
   for(int k:a){
    V d=m.p[k]-mid;double u=2*d.dot(bisect);
    lhs+=u*u;rhs+=u*(d.squaredNorm()-half*half);
   }
   if(lhs<1.e-10)return {};
   V center=mid+bisect*(rhs/lhs);
   double r=(p-center).norm(),worst=0,theta=0;
   V xdir=(p-center).normalized(),ydir=axis.cross(xdir);
   for(int k:g.points(z.faces)){
    V d=m.p[k]-center;
    worst=max(worst,abs(d.cross(axis).norm()-r));
    if(d.dot(axis)<-tol||d.dot(axis)>h+tol||worst>min(arcLimit,.015*r))return {};
   }
   for(auto chain:{&a,&b}){
    double angle=0,mean=0;
    for(int j=0;j<int(chain->size());++j){
     V d=m.p[(*chain)[chain==&a?j:chain->size()-1-j]]-center;
     if(abs(d.dot(axis)-(chain==&a?0:h))>tol)return {};
     double dt=remainder(atan2(d.dot(ydir),d.dot(xdir))-angle,2*pi);
     if(abs(dt)>.4||dt*angle< -1.e-6)return {};
     angle+=dt;mean+=d.cross(axis).norm()-r;
    }
    if(abs(mean/chain->size())>.01||abs(angle)<(worst>arcPreferred?1.5:.8)||
       abs(angle)>2*pi-.1||abs(angle-theta)>.0001&&chain==&b)return {};
    theta=angle;
   }
   V control=center+r*(cos(theta*.5)*xdir+sin(theta*.5)*ydir);
   auto surface=BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(pt(center),dir(axis),dir(xdir)),r),
                                         min(0.,theta),max(0.,theta),0,h).Shape();
   log["layout_relaxed"]=true;
   log["max_cylinder_error_mm"]=max(log.value("max_cylinder_error_mm",0.),worst);
   return {surface,{{a,{center,axis,r,worst},false,control},{b,{center+delta,axis,r,worst},false,V(control+delta)}}};
  }
  if(!x||!y||abs(x->r-y->r)>tol||x->r<tol*100)return {};
  V axis=y->c-x->c;double h=axis.norm();if(h<tol)return {};axis/=h;
  if(axis.cross(x->ax).norm()>1e-4||axis.cross(y->ax).norm()>1e-4)return {};
  if((m.p[a.front()]+h*axis-m.p[b.back()]).norm()>tol||(m.p[a.back()]+h*axis-m.p[b.front()]).norm()>tol)return {};
  double r=(x->r+y->r)/2;V u=(m.p[a[0]]-x->c).normalized(),v=axis.cross(u);
  double prev=0;auto angle=[&](V p){return atan2(p.dot(v),p.dot(u));};
  for(int i:a){double d=remainder(angle(m.p[i]-x->c)-prev,2*pi);if(abs(d)>.48||d*prev< -1e-6)return {};prev+=d;}
  if(abs(prev)<.05||abs(prev)>2*pi-1e-4)return {};
  for(int i:g.points(z.faces)){
   V p=m.p[i]-x->c;if(abs(p.cross(axis).norm()-r)>tol||p.dot(axis)<-tol||p.dot(axis)>h+tol)return {};
  }
  gp_Cylinder surf(gp_Ax3(pt(x->c),dir(axis),dir(u)),r);
  auto s=BRepBuilderAPI_MakeFace(surf,min(0.,prev),max(0.,prev),0,h).Shape();
  return {s,{{a,*x,false},{b,*y,false}}};
 }
 void detect(){
  for(int i=0;i<(int)g.r.size();i++){
   auto&z=g.r[i];if(z.flat||z.faces.size()<6)continue;
   try{
    auto p=lathe(z);if(p.shape.IsNull())p=band(z);
    if(p.shape.IsNull()&&z.faces.size()>1200)p.shape=loftGrid(g,z,o,log);
    if(p.shape.IsNull()&&z.faces.size()<=10000)p.shape=gridPatch(g,z,tol);
    patches[i]=p;
   }catch(const Standard_Failure&){}
  }
  bool changed=true;
  while(changed){
   changed=false;
   for(auto&p:patches)if(!p.shape.IsNull()){
    bool ok=true;
    for(auto&e:p.borders)if(e.full){
     for(size_t i=0;i<e.points.size();i++){
      int j=g.across(e.points[i],e.points[(i+1)%e.points.size()]);
      if(j>=0&&!g.r[j].flat&&patches[j].shape.IsNull()){ok=false;break;}
     }
    }
    if(!ok){p={};changed=true;}
   }
  }
  for(auto&p:patches)if(!p.shape.IsNull())for(auto&e:p.borders){
   int k=table.size();table.push_back(e);
   for(size_t i=0;i<e.points.size()-(!e.full);i++)borders[key(e.points[i],e.points[(i+1)%e.points.size()])]=k;
  }
 }
 TopoDS_Wire contour(Ids q,V normal){
  if(q.size()>8){
   Ids corners;
   for(size_t i=0;i<q.size();i++){
    int l=q[(i+q.size()-1)%q.size()],b=q[i],r=q[(i+1)%q.size()];
    V u=m.p[b]-m.p[l],v=m.p[r]-m.p[b];
    if(borders.count(key(l,b))||borders.count(key(b,r))||g.across(l,b)!=g.across(b,r)||
       u.dot(v)<=0||u.cross(v).norm()>1.e-9*u.norm()*v.norm())corners.push_back(b);
   }
   if(corners.size()>=3)q=move(corners);
  }
  int n=q.size();auto edge=[&](int i){auto it=borders.find(key(q[i%n],q[(i+1)%n]));return it==borders.end()?-1:it->second;};
  if(edge(0)>=0&&table[edge(0)].full){
   // A full round trim must cover the entire loop, never a prefix.
   int idx=edge(0);
   if(table[idx].points.size()!=q.size())throw runtime_error("Incomplete circular trim");
   for(int k=1;k<n;++k)if(edge(k)!=idx)throw runtime_error("Mixed circular trim");
   auto r=table[idx].circle;V area=V::Zero();
   for(int i=0;i<n;i++)area+=(m.p[q[i]]-r.c).cross(m.p[q[(i+1)%n]]-r.c);
   V ax=area.dot(normal)>0?normal:-normal;
   return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(pt(r.c),dir(ax)),r.r)).Edge()).Wire();
  }
  int start=0;while(start<n&&edge(start)>=0&&edge(start)==edge(start+n-1))start++;
  if(start==n)throw runtime_error("Bad boundary");
  BRepBuilderAPI_MakeWire wire;
  for(int i=start;i<start+n;){
   int j=i+1,k=edge(i);
   if(k>=0)while(j<start+n&&edge(j)==k)j++;
   auto a=pt(m.p[q[i%n]]),b=pt(m.p[q[j%n]]);
   if(j>i+1)wire.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(a,pt(table[k].middle.value_or(m.p[q[((i+j)/2)%n]])),b).Value()).Edge());
   else wire.Add(BRepBuilderAPI_MakeEdge(a,b).Edge());
   if(!wire.IsDone())throw runtime_error("Disconnected boundary");i=j;
  }
  return wire.Wire();
 }
 Shape plane(const Ids&faces,const vector<Ids>&loops){
  if(loops.empty())throw runtime_error("Open boundary");
  int seed=faces[0];V nor=m.n[seed],p=m.p[m.t[seed][0]];
  int outer=-1;double best=0;
  for(int i=0;i<(int)loops.size();i++){
   auto&q=loops[i];double a=0;
   for(size_t j=0;j<q.size();j++)a+=(m.p[q[j]]-p).cross(m.p[q[(j+1)%q.size()]]-p).dot(nor);
   if(a>best){best=a;outer=i;}
  }
  if(outer<0)throw runtime_error("Inconsistent winding");
  BRepBuilderAPI_MakeFace face(gp_Pln(pt(p),dir(nor)),contour(loops[outer],nor),true);
  for(int i=0;i<(int)loops.size();i++)if(i!=outer)face.Add(contour(loops[i],nor));
  if(!face.IsDone())throw runtime_error("Planar trimming failed");return face.Shape();
 }
 Shape run(){
  detect();vector<Shape> faces;vector<bool> done(m.t.size());
  for(int i=0;i<(int)g.r.size();i++){
   auto&z=g.r[i];auto&p=patches[i];
   if(!p.shape.IsNull()){
    faces.push_back(p.shape);if(p.borders.empty())splines++;else analytic++;
   }else if(z.flat){faces.push_back(plane(z.faces,z.loops));}
   else continue;
   for(int a:z.faces)done[a]=true;
  }
  if(any_of(done.begin(),done.end(),[](bool v){return !v;}))return {};
  log["strategy"]="analytic_sections";log["analytic_regions"]=analytic;log["spline_patches"]=splines;
  log["sewing_mm"]=tol;
  return sewFaces(faces);
 }
 Shape sewFaces(const vector<Shape>&faces){
  progress(46,"sew");
  BRepBuilderAPI_Sewing sew(tol,true,true,true,false);
  for(auto&s:faces)sew.Add(s);sew.Perform();auto shape=sew.SewedShape();
  log["free_edges"]=sew.NbFreeEdges();
  if(shape.IsNull()||sew.NbDeletedFaces())throw runtime_error("Incomplete sewing result");
  if(sew.NbFreeEdges()||m.open||sew.NbMultipleEdges())return shape;
  vector<Shape> solids;
  for(TopExp_Explorer it(shape,TopAbs_SHELL);it.More();it.Next()){
   auto shell=TopoDS::Shell(it.Current());if(!BRep_Tool::IsClosed(shell))return shape;
   ShapeFix_Shell fix(shell);fix.FixFaceOrientation(shell);
   auto fixed=fix.Shell();if(fixed.IsNull())fixed=shell;
   TopoDS_Solid solid=BRepBuilderAPI_MakeSolid(fixed).Solid();
   if(!BRepLib::OrientClosedSolid(solid))return shape;solids.push_back(solid);
  }
  if(solids.size()!=1||TopExp_Explorer(shape,TopAbs_FACE,TopAbs_SHELL).More())return shape;
  return solids.front();
 }
};
}
Shape rebuild(const Mesh&m,const Opt&o,J&j){
 j=J::object();auto s=primitive(m,o,j);if(!s.IsNull())return s;
 if(!m.open){s=rotational(m,o,j);if(!s.IsNull())return s;}
 s=roundedBands(m,o,j);if(!s.IsNull())return s;
 if(o.industrial){s=industrialPrism(m,o,j);if(!s.IsNull())return s;}
 progress(21,"loft");
 if(m.t.size()>=48)try{J log=J::object();s=sections(m,o,log);if(!s.IsNull()){j=log;return s;}}
 catch(const Standard_Failure&){}catch(const exception&){}
 if(!o.industrial){s=industrialPrism(m,o,j);if(!s.IsNull())return s;}
 Seg g(m);j["regions"]=g.r.size();progress(24,"fit");
 if(!m.open&&m.t.size()>=72)try{
  s=countersinks(g,o,j);if(!s.IsNull())return s;
 }catch(const Standard_Failure&){}catch(const exception&){}
 if(o.constraints&&!m.open)try{s=stock(g,o,j);if(!s.IsNull())return s;}catch(const Standard_Failure&){}catch(const exception&){}
 if(g.r.size()>12&&m.t.size()>1200){
  Seg smooth(m,true);
  if(smooth.r.size()<=12)try{
   J entry=J::object();Builder b(smooth,o,entry);auto form=b.run();
   if(!form.IsNull()&&(m.open?BRepCheck_Analyzer(form).IsValid():validSolid(form))){j=entry;return form;}
  }catch(const Standard_Failure&){}catch(const exception&){}
 }
 // A section-based solution is eligible only when it covers the whole mesh.
 Shape surface;J simple=J::object();
 if(g.r.size()<=12)try{
  Builder b(g,o,simple);auto shape=b.run();
  if(!shape.IsNull()&&BRepCheck_Analyzer(shape).IsValid()){
   if(m.open||validSolid(shape)){j=simple;return shape;}
   surface=shape;
  }
 }catch(const Standard_Failure&){}catch(const exception&){}
 s=domains::reconstruct(g,o,j);
 if(!s.IsNull()&&(surface.IsNull()||!j.contains("recovery")))return s;
 // A different segmentation may give a whole closed shell even if
 // graph trimming failed. Never substitute an approximate cap or a skip.
 if(!m.open&&!m.nonman&&m.t.size()>=24&&m.t.size()<=60000)try{
  Opt alt=o;alt.quick=true;alt.keepSurfaces=alt.quickPatch=false;J retry=J::object();
  auto full=quickRebuild(m,alt,retry);
  if(!full.IsNull()&&!retry.value("omitted_regions",0)&&!retry.value("patched_regions",0)){
   full=integrate(full,m,o,retry);
   if(validSolid(full)){
    retry["closed_region_retry"]=true;j=move(retry);return full;
   }
  }
 }catch(const Standard_Failure&){}catch(const runtime_error&){}
 if(!surface.IsNull()){j=simple;return surface;}
 throw runtime_error("No valid surface reconstruction.");
}

#include "quick.inc"
