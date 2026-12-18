// Recover a stack of parallel trimmed planes and constant-radius edge blends.
// No profile is accepted on the strength of a silhouette alone.
#include "core.hpp"
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepLib.hxx>
#include <BRep_Tool.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Torus.hxx>
#include <gp_Circ.hxx>
#include <gp_Pln.hxx>
namespace {
struct Cap{double h;TopoDS_Wire outer;vector<TopoDS_Wire> holes;};
struct Band{
 const Mesh&m;
 V z;
 double eps,layoutLimit;
 vector<Cap> caps;
 vector<Shape> surfaces;
 J profiles=J::array();
 struct Rim{int cap=-1;Ids q;bool hole=false;};
 struct Rect{
  V c,x,y,z;
  double hx,hy,r;
  V corner(int i)const{
   return c+(i==0||i==3?hx:-hx)*x+(i<2?hy:-hy)*y;
  }
  V radial(int i)const{
   if(i==0)return x;if(i==1)return y;if(i==2)return -x;return -y;
  }
  double offset(V p)const{
   double a=abs(x.dot(p-c))-hx,b=abs(y.dot(p-c))-hy;
   return hypot(max(a,0.),max(b,0.))+min(0.,max(a,b));
  }
  TopoDS_Wire wire(double h,double radius)const{
   BRepBuilderAPI_MakeWire w;
   for(int i=0;i<4;i++){
    V d=radial(i),o=corner(i)+h*z;
    w.Add(BRepBuilderAPI_MakeEdge(pt(corner((i+3)%4)+h*z+radius*d),pt(o+radius*d)).Edge());
    if(radius>0)w.Add(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(pt(o),dir(z),dir(d)),radius),0,pi/2).Edge());
   }
   return w.Wire();
  }
 };
 bool attach(const Rim&e,TopoDS_Wire w){
  auto&cap=caps[e.cap];
  if(e.hole){w.Reverse();cap.holes.push_back(w);}
  else if(cap.outer.IsNull())cap.outer=w;
  else return false;
  return true;
 }
 // Fit the four supporting lines in the local plane. A rounded rectangle
 // has a common corner radius at all eight line/arc contact vertices.
 optional<Rect> rectangle(const Ids&q)const{
  int n=q.size();
  if(n!=4&&n<12)return {};
  V d=V::Zero();
  for(int i=0;i<n;++i){
   V e=m.p[q[(i+1)%n]]-m.p[q[i]];e-=z*z.dot(e);
   if(e.norm()>d.norm())d=e;
  }
  if(d.norm()<eps*20)return {};
  V x=d.normalized(),y=z.cross(x);
  double l=1.e100,r=-l,b=l,t=-l;
  for(int k:q){
   double u=m.p[k].dot(x),v=m.p[k].dot(y);
   l=min(l,u);r=max(r,u);b=min(b,v);t=max(t,v);
  }
  double X=(r-l)*.5,Y=(t-b)*.5;
  V c=x*((r+l)*.5)+y*((t+b)*.5);
  double a=0,h=0;
  for(int k:q){
   double u=abs(x.dot(m.p[k]-c)),v=abs(y.dot(m.p[k]-c));
   if(X-u<eps)a=max(a,v);
   if(Y-v<eps)h=max(h,u);
  }
  double radius=n==4?0:.5*(X-h+Y-a);
  if((n>4&&radius<eps*12)||abs((X-h)-(Y-a))>eps*2||min(X,Y)-radius<eps*10)return {};
  Rect rect{c,x,y,z,X-radius,Y-radius,radius};
  int counts[4]={};double winding=0;
  for(int i=0;i<n;++i){
   V p=m.p[q[i]],next=m.p[q[(i+1)%n]];
   if(abs(rect.offset(p)-radius)>eps)return {};
   double u=(p-c).dot(x),v=(p-c).dot(y),s=(next-c).dot(x),w=(next-c).dot(y);
   double angle=atan2(u*w-v*s,u*s+v*w);
   if(angle<=0)return {};
   winding+=angle;
   if(abs(u)>rect.hx+eps&&abs(v)>rect.hy+eps)++counts[2*(u>0)+(v>0)];
  }
  if(abs(winding-2*pi)>1.e-5||(radius>0&&*min_element(counts,counts+4)==0))return {};
  return rect;
 }
 void wall(const Rect&f,double r,double lo,double hi){
  auto w=f.wire(lo,r);
  gp_Vec delta(z.x()*(hi-lo),z.y()*(hi-lo),z.z()*(hi-lo));
  surfaces.push_back(BRepPrimAPI_MakePrism(w,delta).Shape());
 }
 // For each quarter of the contour use exactly one tangent cylinder
 // along the straight and one torus over the rounded corner.
 void blend(const Rect&f,double endRadius,double wallRadius,double level,int side){
  double fillet=abs(wallRadius-endRadius);
  double a=wallRadius>endRadius?0.:pi;
  double b=side>0?pi/2:-pi/2;
  if(a>0&&b<0)b+=2*pi;
  if(b<a)swap(a,b);
  for(int i=0;i<4;i++){
   V d=f.radial(i),c=f.corner(i)+level*z;
   V along=d.cross(z);
   double span=(f.corner((i+3)%4)-f.corner(i)).norm();
   gp_Ax3 frame(pt(c+endRadius*d),dir(along),dir(d));
   surfaces.push_back(BRepBuilderAPI_MakeFace(gp_Cylinder(frame,fillet),a,b,0,span).Face());
   gp_Ax3 turn(pt(c),dir(z),dir(d));
   surfaces.push_back(BRepBuilderAPI_MakeFace(gp_Torus(turn,endRadius,fillet),0,pi/2,a,b).Face());
  }
 }
 bool skin(const Ids&faces,Rim (&e)[2]){
  if(caps[e[0].cap].h>caps[e[1].cap].h)swap(e[0],e[1]);
  double lo=caps[e[0].cap].h,hi=caps[e[1].cap].h;
  if(hi-lo<=10*eps)return false;
  auto f=rectangle(e[0].q),g=rectangle(e[1].q);
  if(!f||!g){
   // Straight circular aperture or wall.
   auto a=circle(m,e[0].q,z,eps),b=circle(m,e[1].q,z,eps);
   if(!a||!b||min(e[0].q.size(),e[1].q.size())<12||abs(a->r-b->r)>eps||
      (a->c-b->c).cross(z).norm()>eps)return false;
   for(int i:faces)for(int v:m.t[i])if(abs((m.p[v]-a->c).cross(z).norm()-a->r)>eps)return false;
   V origin=a->c-z*z.dot(a->c);V x=z.unitOrthogonal();
   for(int i=0;i<2;i++){
    gp_Circ ring(gp_Ax2(pt(origin+z*(i?hi:lo)),dir(z),dir(x)),a->r);
    if(!attach(e[i],BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(ring).Edge()).Wire()))return false;
   }
   surfaces.push_back(BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(pt(origin+z*lo),dir(z),dir(x)),a->r),0,2*pi,0,hi-lo).Face());
   return true;
  }
  for(int k:e[1].q)if(abs(f->offset(m.p[k])-g->r)>eps)return false;
  if(!attach(e[0],f->wire(lo,f->r))||!attach(e[1],f->wire(hi,g->r)))return false;
  // Measure the uninterrupted vertical wall, then verify the contact
  // heights and all intermediate arc samples against the same profile.
  double span=0,r=-1;
  for(int i:faces)for(int j=0;j<3;++j){
   V p=m.p[m.t[i][j]],q=m.p[m.t[i][(j+1)%3]];
   if((q-p).cross(z).norm()>eps)continue;
   double h=abs(z.dot(q-p));
   if(h>span){span=h;r=f->offset(p);}
  }
  if(span<10*eps||r< -eps)return false;
  if(abs(r-f->r)<eps)r=f->r;
  double dr[2]={r-f->r,r-g->r};
  for(auto&d:dr)if(abs(d)<eps)d=0;
  double h0=lo+abs(dr[0]),h1=hi-abs(dr[1]);
  if(h1-h0<10*eps)return false;
  if((dr[0]||dr[1])&&(min({f->r,g->r,r})<=eps*10||f->r<=abs(dr[0])+eps||g->r<=abs(dr[1])+eps))return false;
  int samples[2]={};double residual=0;
  for(int i:faces)for(int v:m.t[i]){
   V p=m.p[v];double h=p.dot(z),rho=f->offset(p);
   if(h<lo-eps||h>hi+eps)return false;
   double err=abs(rho-r);
   if(h<h0-eps||h>h1+eps){
    int j=h>h1;double center=j?g->r:f->r;
    if((rho-center)*copysign(1.,dr[j])< -eps)return false;
    err=abs(hypot(h-(j?h1:h0),rho-center)-abs(dr[j]));
    // Only interior samples on the tangent arc get a layout allowance.
    // Keep the endpoints and long straight supports at strict tolerance.
    if(err>max(eps,min(layoutLimit,.025*abs(dr[j]))))return false;
    if(h>lo+eps&&h<hi-eps)++samples[j];
   }
   else if(err>eps)return false;
   residual=max(residual,err);
  }
  if((dr[0]&&!samples[0])||(dr[1]&&!samples[1]))return false;
  if(dr[0])blend(*f,f->r,r,h0,-1);
  if(dr[1])blend(*f,g->r,r,h1,1);
  wall(*f,r,h0,h1);
  if(dr[0]||dr[1])profiles.push_back({{"wall_corner_mm",r},{"lower_blend_mm",abs(dr[0])},
     {"upper_blend_mm",abs(dr[1])},{"residual_mm",residual},{"height_mm",hi-lo},{"relaxed_fit",residual>eps},{"layout_limit_mm",layoutLimit},{"extended_arc_fit",residual>arcPreferred}});
  return true;
 }

 Shape run(J&info){
  // Horizontal faces are cap supports. Separate the remaining triangles
  // by shared edges, with exactly two complete boundary cycles per band.
  Ids label(m.t.size(),-1);
  auto flat=[&](int i){return z.cross(m.n[i]).norm()<2.e-5;};
  for(int i=0;i<int(m.t.size());++i)if(label[i]<0&&flat(i)){
   if(caps.size()>=64)return {};
   double h=z.dot(m.p[m.t[i][0]]);
   Ids q{i};int id=caps.size();label[i]=id;
   for(size_t j=0;j<q.size();++j){
    for(int k:m.t[q[j]])if(abs(z.dot(m.p[k])-h)>eps)return {};
    for(int k:m.adj[q[j]])if(k>=0&&label[k]<0&&flat(k)){label[k]=id;q.push_back(k);}
   }
   caps.push_back({h});
  }
  if(caps.size()<2)return {};
  for(int i=0;i<int(m.t.size());++i)if(label[i]==-1){
   Ids q{i};label[i]=-2;
   map<int,pair<int,int>> links;
   for(size_t j=0;j<q.size();++j)for(int k=0;k<3;++k){
    int t=q[j],b=m.adj[t][k];if(b<0)return {};
    if(label[b]==-1){label[b]=-2;q.push_back(b);}
    if(label[b]>=0&&!links.emplace(m.t[t][k],make_pair(m.t[t][(k+1)%3],b)).second)return {};
   }
   Rim pair[2];
   for(Rim&rim:pair){
    if(links.empty())return {};
    int first=links.begin()->first,k=first;
    int capFace=links.begin()->second.second;rim.cap=label[capFace];
    V area=V::Zero();
    do{
     auto it=links.find(k);if(it==links.end()||label[it->second.second]!=rim.cap)return {};
     int next=it->second.first;links.erase(it);rim.q.push_back(k);
     area+=(m.p[k]-m.p[first]).cross(m.p[next]-m.p[first]);k=next;
    }while(k!=first);
    if(rim.q.size()<4||abs(z.dot(area))<eps*eps)return {};
    // Cap area sign follows the neighboring cap normal, not the global axis.
    if(z.dot(area)<0)reverse(rim.q.begin(),rim.q.end());
    rim.hole=(z.dot(area)>0)==(m.n[capFace].dot(z)>0);
   }
   if(!links.empty()||pair[0].cap==pair[1].cap)return {};
   if(!skin(q,pair))return {};
  }
  if(profiles.empty())return {};
  BRepBuilderAPI_Sewing sew(1.e-6);
  for(auto&cap:caps){
   if(cap.outer.IsNull())return {};
   BRepBuilderAPI_MakeFace face(gp_Pln(pt(cap.h*z),dir(z)),cap.outer,true);
   for(auto&h:cap.holes)face.Add(h);
   if(!face.IsDone())return {};
   sew.Add(face.Face());
  }
  for(auto&s:surfaces)sew.Add(s);
  sew.Perform();Shape shell=sew.SewedShape();
  if(shell.IsNull()||shell.ShapeType()!=TopAbs_SHELL||sew.NbDeletedFaces()||sew.NbFreeEdges()||
     sew.NbMultipleEdges()||!BRep_Tool::IsClosed(shell))return {};
  auto body=BRepBuilderAPI_MakeSolid(TopoDS::Shell(shell)).Solid();
  if(!BRepLib::OrientClosedSolid(body)||!validSolid(body))return {};
  for(const auto&entry:profiles)if(entry.at("relaxed_fit").get<bool>())info["layout_relaxed"]=true;
  info["strategy"]="rounded_parallel_sections";info["rounded_profiles"]=profiles;
  info["free_edges"]=0;return body;
 }
};
}
Shape roundedBands(const Mesh&m,const Opt&o,J&info){
 if(m.open||m.nonman||m.t.size()<80)return {};
 // Try only high-area plane normals. Reject unrelated meshes early.
 map<Tri,pair<double,int>> bins;
 for(int i=0;i<int(m.t.size());++i){
  V n=m.n[i];int k;n.cwiseAbs().maxCoeff(&k);if(n[k]<0)n=-n;
  Tri key;for(int j=0;j<3;j++)key[j]=int(round(n[j]*1.e4));
  auto&b=bins[key];b.first+=m.area[i];++b.second;
  if(bins.size()>12000)return {};
 }
 vector<pair<double,Tri>> order;
 for(auto&[k,b]:bins)if(b.second>=4)order.emplace_back(b.first,k);
 sort(order.rbegin(),order.rend());
 for(int i=0;i<min(3,int(order.size()));++i)try{
  auto b=order[i].second;V guess=V(b[0],b[1],b[2]).normalized(),sum=V::Zero();
  for(int t=0;t<int(m.t.size());++t)if(m.n[t].cross(guess).norm()<1.e-4)
    sum+=copysign(m.area[t],m.n[t].dot(guess))*m.n[t];
  if(sum.norm()<1.e-12)continue;
  Band band{m,sum.normalized(),min(o.tol*.2,max(1.e-6,m.eps*6)),arcLimit};
  auto s=band.run(info);if(!s.IsNull())return s;
 }catch(const Standard_Failure&){}catch(const runtime_error&){}
 return {};
}
