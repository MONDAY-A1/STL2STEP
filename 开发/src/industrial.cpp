#include "industrial.hpp"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Torus.hxx>
#include <gp_Cone.hxx>
#include <gp_Pln.hxx>
#include <TopoDS_Face.hxx>

namespace {
struct Bend {
 int end;
 V start,finish,c;
 double r,error;
};
// Vertices i..j must lie on the arc tangent to BOTH measured supports.
// Equal tangent lengths determine the two contact points. Never extend
// a support beyond the allowed displacement to make a candidate fit.
optional<Bend> bend(const vector<V>&p,int i,int j,double limit){
 V a=p[i]-p[i-1],b=p[j+1]-p[j],chord=p[j]-p[i];
 double left=a.norm(),right=b.norm();
 if(min(left,right)<chord.norm()*.32||min(left,right)<1.e-6)return {};
 a/=left;b/=right;
 double cs=a.dot(b);
 if(cs>.985||cs<-.95)return {};
 V n=a.cross(b).normalized();
 double shift=chord.dot(a-b)/(2*(1-cs));
 double d=chord.dot(a+b)/(2*(1+cs));
 double r=d*sqrt((1+cs)/(1-cs));
 if(r<=1.e-5||abs(shift)>min(limit,.002*r))return {};
 V start=p[i]+shift*a,finish=p[j]+shift*b,center=start+r*n.cross(a);
 double error=abs(shift),theta=0,largest=0;
 V prev=start-center;
 for(int k=i+1;k<=j;++k){
  V v=p[k]-center;
  error=max(error,abs(v.norm()-r));
  if(error>min(limit,arcAllowance(r)))return {};
  double step=atan2(n.dot(prev.cross(v)),prev.dot(v));
  if(step<1.e-6||step>1.14)return {};
  largest=max(largest,(p[k]-p[k-1]).norm());
  theta+=step;prev=v;
 }
 if(min(left,right)<1.15*largest||abs(theta-acos(cs))>.004||
    r*(1-sqrt((1+cs)/2))<=max(3*error,1.e-6))return {};
 return Bend{j,start,finish,center,r,error};
}
map<int,Bend> fillets(vector<V>&p,double limit,J&log){
 map<int,Bend> arcs;
 int n=int(p.size());
 for(int i=1;i+3<n;){
  double support=(p[i]-p[i-1]).norm();
  if(support<1.15*(p[i+1]-p[i]).norm()){++i;continue;}
  int j=i+2;
  for(;j<=min(n-2,i+256);++j){
   if((p[j+1]-p[j]).norm()<1.15*(p[j]-p[j-1]).norm())continue;
   auto arc=bend(p,i,j,limit);
   if(!arc)continue;
   arcs.emplace(i,*arc);
   log["fillets"].push_back({{"radius_mm",arc->r},{"residual_mm",arc->error},{"segments",j-i}});
   p[i]=arc->start;p[j]=arc->finish;
   break;
  }
  i=arcs.count(i)?j+1:i+1;
 }
 return arcs;
}
// Remove redundant straight samples with a bound against the original
// points, not just the angle at the last vertex.
vector<V> simplify(const vector<V>&p,double eps){
 vector<V> out{p.front()};int i=0;
 while(i+1<int(p.size())){
  int j=i+1;V line=(p[j]-p[i]).normalized();
  while(j+1<int(p.size())){
   V d=p[j+1]-p[i];
   if(d.cross(line).norm()>eps||d.dot(line)<=(p[j]-p[i]).dot(line))break;
   ++j;
  }
  out.push_back(p[j]);i=j;
 }
 return out;
}
TopoDS_Wire outline(const Mesh&m,const Ids&q,V a,double limit,J&log){
 int n=q.size(),first=0;double longest=0;
 for(int i=0;i<n;i++){
  double d=(m.p[q[(i+1)%n]]-m.p[q[i]]).norm();
  if(d>longest){longest=d;first=i;}
 }
 V o=m.p[q.front()];
 auto project=[&](V p)->V{return p-a*(p-o).dot(a);};
 if(n>=24)if(auto r=circle(m,q,a,limit);r&&r->err<=.0006*r->r){
  double angle=0;bool ok=true;
  for(int i=0;i<n;++i){
   V u=m.p[q[i]]-r->c,v=m.p[q[(i+1)%n]]-r->c;
   double t=atan2(a.dot(u.cross(v)),u.dot(v));
   if(t<=0||t>.4){ok=false;break;}
   angle+=t;
  }
  if(ok&&abs(angle-2*pi)<1.e-5){
   log["circles"].push_back({{"vertices",n},{"radius_mm",r->r},{"residual_mm",r->err}});
   return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(pt(project(r->c)),dir(a)),r->r)).Edge()).Wire();
  }
 }
 vector<V> raw;
 for(int k=0;k<=n;++k)raw.push_back(project(m.p[q[(first+k)%n]]));
 auto p=simplify(raw,min(1.e-4,3*m.eps));
 n=int(p.size())-1;if(n<3||n>2048)return {};
 p.push_back(p[1]);
 auto arcs=fillets(p,limit,log);
 p[0]=p[n]; // final bend may touch the first support
 BRepBuilderAPI_MakeWire wire;
 for(int i=0;i<n;){
  auto it=arcs.find(i);
  if(it!=arcs.end()){
   auto&b=it->second;
   V mid=b.c+b.r*(b.start+b.finish-2*b.c).normalized();
   wire.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(pt(p[i]),pt(mid),pt(p[b.end])).Value()).Edge());
   i=b.end;
  }else{
   V u=p[i]-p[(i+n-1)%n],v=p[i+1]-p[i],w=p[i+2]-p[i+1];
   if(v.norm()<.45*min(u.norm(),w.norm())&&u.cross(v).dot(v.cross(w))>0&&
      min(u.normalized().cross(v.normalized()).norm(),v.normalized().cross(w.normalized()).norm())>.15)
    log["planar_chamfers"]=log.value("planar_chamfers",0)+1;
   wire.Add(BRepBuilderAPI_MakeEdge(pt(p[i]),pt(p[i+1])).Edge());++i;
  }
  if(!wire.IsDone())return {};
 }
 return wire.Wire();
}

// A two-level prism must have a one-to-one axial edge for each rim
// vertex and exactly two side triangles for every translated rim segment.
Shape prism(const Mesh&m,V a,const Opt&o,J&record){
 double low=1.e100,high=-low,eps=min(o.tol*.1,6*m.eps);
 for(auto&p:m.p){low=min(low,p.dot(a));high=max(high,p.dot(a));}
 if(high-low<20*eps)return {};
 Ids level;
 for(auto&p:m.p){
  double h=p.dot(a);
  if(min(h-low,high-h)>eps)return {};
  level.push_back(h-low<eps?0:1);
 }
 V delta=(high-low)*a;
 map<int,int> link;Ids sides;int lids[2]={};
 for(int i=0;i<int(m.t.size());++i){
  auto t=m.t[i];int s=level[t[0]]+level[t[1]]+level[t[2]];
  if(s==0||s==3){++lids[s/3];continue;}
  sides.push_back(i);
  for(int k=0;k<3;++k){
   int u=t[k],v=t[(k+1)%3];if(level[u]==level[v])continue;
   if(level[u])swap(u,v);
   if((m.p[v]-m.p[u]-delta).norm()>eps)continue;
   if((link.count(u)&&link[u]!=v)||(link.count(v)&&link[v]!=u))return {};
   link[u]=v;link[v]=u;
  }
 }
 if(!lids[0]||!lids[1]||sides.size()!=link.size())return {};
 map<int,int> next;map<Edge,int> uses;
 for(int i:sides){
  auto t=m.t[i];bool matched=false;
  for(int k=0;k<3;++k){
   int u=t[k],v=t[(k+1)%3],w=t[(k+2)%3];
   if(!link.count(u))return {};
   if(level[u]!=level[v])continue;
   if(link[u]!=w&&link[v]!=w)return {};
   if(level[u]){u=link[u];v=link[v];swap(u,v);}
   else if(!next.emplace(u,v).second)return {};
   ++uses[{u,v}];matched=true;
  }
  if(!matched)return {};
 }
 if(next.size()*2!=sides.size())return {};
 for(auto&[e,k]:uses)if(k!=2)return {};
 vector<TopoDS_Wire> holes;TopoDS_Wire outer;
 double limit=arcLimit;
 while(!next.empty()){
  Ids q;int start=next.begin()->first,u=start;V area=V::Zero();
  do{
   auto it=next.find(u);if(it==next.end())return {};
   int v=it->second;q.push_back(u);next.erase(it);
   area+=(m.p[u]-m.p[start]).cross(m.p[v]-m.p[start]);u=v;
  }while(u!=start);
  if(q.size()<3)return {};
  bool hole=area.dot(a)<0;
  if(hole)reverse(q.begin(),q.end());
  auto wire=outline(m,q,a,limit,record);
  if(wire.IsNull())return {};
  if(hole){wire.Reverse();holes.push_back(wire);}
  else if(!outer.IsNull())return {};
  else outer=wire;
 }
 if(outer.IsNull()||(!record.contains("fillets")&&!record.contains("circles")&&!record.contains("planar_chamfers")))return {};
 BRepBuilderAPI_MakeFace face(outer,true);
 for(auto&w:holes)face.Add(w);
 if(!face.IsDone()||!BRepCheck_Analyzer(face.Shape()).IsValid())return {};
 auto s=BRepPrimAPI_MakePrism(face.Face(),gp_Vec(delta.x(),delta.y(),delta.z())).Shape();
 if(!validSolid(s))return {};
 for(auto key:{"fillets","circles"})if(record.contains(key))for(auto&q:record[key])
  if(q.at("residual_mm").get<double>()>min(.4*o.tol,.02))record["layout_relaxed"]=true;
 record["strategy"]="industrial_prism";return s;
}
}
Shape industrialPrism(const Mesh&m,const Opt&o,J&log){
 if(m.open||m.nonman||m.p.size()<10)return {};
 vector<V> axes{V::UnitX(),V::UnitY(),V::UnitZ()};
 Ids order(m.t.size());iota(order.begin(),order.end(),0);
 int top=min(48,int(order.size()));
 partial_sort(order.begin(),order.begin()+top,order.end(),[&](int i,int j){return m.area[i]>m.area[j];});
 for(int i=0;i<top&&axes.size()<9;++i){
  V n=m.n[order[i]];
  if(none_of(axes.begin(),axes.end(),[&](V v){return n.cross(v).norm()<1.e-6;}))axes.push_back(n);
 }
 for(auto a:axes)try{
  J entry=J::object();auto s=prism(m,a,o,entry);
  if(!s.IsNull()){log=entry;return s;}
 }catch(const Standard_Failure&){}catch(const runtime_error&){}
 return {};
}

Shape industrial::turning(const vector<V>&rz,V origin,V axis,V radial,bool bottom,bool top,
                           double eps,J&record,TopoDS_Wire (&rim)[2]){
 // Only supported lines and tangent arcs are eligible. A variable-radius
 // profile with no straight support stays on the freeform path.
 auto p=simplify(rz,min(eps*.25,1.e-4));
 int n=int(p.size());
 if(n<2||n>258)return {};
 // Float STL and an oblique axis can perturb the same stock diameter
 // by a few microns. Snap only a near-vertical support, before tangency.
 for(int i=1;i<n;i++){
  double dz=p[i].y()-p[i-1].y();
  if(abs(p[i].x()-p[i-1].x())<min(eps*.1,1.e-5*dz)){
   double r=.5*(p[i].x()+p[i-1].x());p[i].x()=p[i-1].x()=r;
  }
 }
 V first=p[0],last=p.back();
 double dx0=copysign(first.x(),p[1].x()-first.x()),dx1=copysign(last.x(),last.x()-p[n-2].x());
 p.insert(p.begin(),first-V(bottom?dx0:0.,0,0));
 p.push_back(last+V(top?dx1:0.,0,0));
 J entry=J::object();auto arcs=fillets(p,eps,entry);
 vector<Shape> faces;int cylinders=0,cones=0;
 auto frame=[&](double z){return gp_Ax3(pt(origin+z*axis),dir(axis),dir(radial));};
 for(int i=1;i<n;){
  auto it=arcs.find(i);int end=it==arcs.end()?i+1:it->second.end;
  V u=p[i],v=p[end];
  double dz=v.y()-u.y(),dr=v.x()-u.x();
  if(dz<=1.e-7||min(u.x(),v.x())<=1.e-5)return {};
  if(it!=arcs.end()){
   auto&b=it->second;
   if(b.c.x()<=b.r+eps)return {};
   double t0=atan2(u.y()-b.c.y(),u.x()-b.c.x());
   double t1=t0+remainder(atan2(v.y()-b.c.y(),v.x()-b.c.x())-t0,2*pi);
   gp_Torus surface(frame(b.c.y()),b.c.x(),b.r);
   faces.push_back(BRepBuilderAPI_MakeFace(surface,0,2*pi,min(t0,t1),max(t0,t1)).Face());
  }else if(abs(dr)<1.e-7){
   faces.push_back(BRepBuilderAPI_MakeFace(gp_Cylinder(frame(u.y()),u.x()),0,2*pi,0,dz).Face());
   ++cylinders;
  }else{
   if(n>2&&((i!=1&&end!=n)||hypot(dz,dr)>.4*last.y()))return {};
   auto cone=gp_Cone(frame(u.y()),atan2(dr,dz),u.x());
   faces.push_back(BRepBuilderAPI_MakeFace(cone,0,2*pi,0,hypot(dr,dz)).Face());
   ++cones;
  }
  i=end;
 }
 if(n>2&&(!cylinders||faces.size()>5))return {};
 for(int k:{0,1}){
  V v=p[k?n:1];
  gp_Circ c(gp_Ax2(pt(origin+axis*v.y()),dir(axis),dir(radial)),v.x());
  rim[k]=BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c).Edge()).Wire();
 }
 entry["kind"]=n>2?"industrial_turning":cones?"cone":"cylinder";
 entry["conical_chamfers"]=n>2?cones:0;
 record=entry;return combine(faces);
}
