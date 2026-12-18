#include "atlas.hpp"
#include <future>
#include <atomic>
#include "chart.hpp"
#include <Geom_Plane.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
namespace domains{
namespace {
struct Atlas{
 const Seg&g;const Mesh&m;const Opt&o;
 vector<Chart> result;
 vector<Ids> components(const Ids&faces,const vector<int>&tag){
  set<int> rest(faces.begin(),faces.end());vector<Ids> out;
  while(!rest.empty()){
   int i=*rest.begin();rest.erase(i);Ids q{i};
   for(size_t k=0;k<q.size();k++)for(int a:m.adj[q[k]])if(a>=0&&tag[a]==tag[i]&&rest.erase(a))q.push_back(a);
   out.push_back(move(q));
  }return out;
 }
 V normal(const Ids&q){
  V x=V::Zero();for(int i:q)x+=m.n[i]*sqrt(m.area[i]);
  if(x.norm()<1e-10)x=m.n[q.front()];x.normalize();
  // Project the viewing direction into the cone of positive Jacobians.
  for(int k=0;k<28;k++){
   double worst=1;V n=x;
   for(int i:q){double d=x.dot(m.n[i]);if(d<worst){worst=d;n=m.n[i];}}
   if(worst>.18)break;x=(x+(.2-worst)*n).normalized();
  }
  return x;
 }
 bool simple(const vector<Ids>&loops){
  set<int> seen;
  for(auto&q:loops)for(int v:q)if(!seen.insert(v).second)return false;
  return !loops.empty();
 }
 void add(Ids q,Model f,int depth=0){
  if(q.empty())return;
  if(depth>24)throw runtime_error("Ambiguous surface partition");
  auto pts=g.points(q);V mean=V::Zero();for(int i:pts)mean+=m.p[i];mean/=pts.size();
  V n=normal(q);
  Chart d;d.faces=q;d.loops=g.loops(q);bool ok=simple(d.loops);
  if(f.k==FREE){
   Model plane{PL,mean,n};double dev=0;for(int i:pts)dev=max(dev,abs(plane.distance(m.p[i])));
   if(dev<max(m.eps*2,1e-7))f=plane;
  }
  if(f.k==FREE){
   f.c=mean;f.a=n;
   for(int i:q)if(m.n[i].dot(n)<.04)ok=false;
  }
  if(f.k==SP)f.a=n.unitOrthogonal();
  V xx=f.a.unitOrthogonal(),yy=f.a.cross(xx);
  if(f.k!=PL&&f.k!=FREE){
   vector<double> a;
   for(int i:pts){V v=m.p[i]-f.c;if(f.k==CO&&v.cross(f.a).norm()<=m.eps*8){d.apex=i;continue;}a.push_back(atan2(v.dot(yy),v.dot(xx)));}
   sort(a.begin(),a.end());a.push_back(a[0]+2*pi);double gap=-1,mid=0;
   for(size_t i=1;i<a.size();i++)if(a[i]-a[i-1]>gap){gap=a[i]-a[i-1];mid=(a[i]+a[i-1])*.5;}
   xx=(-cos(mid)*xx-sin(mid)*yy).normalized();yy=f.a.cross(xx);
  }
  if(f.k==FREE){
   M cov=M::Zero();for(int i:pts){V t=m.p[i]-mean; t-=t.dot(n)*n;cov+=t*t.transpose();}
   Eigen::SelfAdjointEigenSolver<M> eig(cov);xx=eig.eigenvectors().col(2);yy=n.cross(xx).normalized();xx=yy.cross(n).normalized();
  }
  d.f=f;d.x=xx;d.y=yy;
  if(f.k==TO){V mid=V::Zero();for(int i:pts){V x=m.p[i]-f.c;mid+=V(x.cross(f.a).norm()-f.r,x.dot(f.a),0);}d.vRef=atan2(mid.y(),mid.x());}
  bool angular=false,flip=false;
  if(f.k!=PL&&f.k!=FREE){
   for(int i:q){
    auto t=m.t[i];UV a=d.uv(m.p[t[0]]),b=d.uv(m.p[t[1]]),c=d.uv(m.p[t[2]]);
    bool crosses=false;
    for(int j=0;j<3;j++)if(t[j]!=d.apex&&t[(j+1)%3]!=d.apex&&abs(d.uv(m.p[t[j]]).x()-d.uv(m.p[t[(j+1)%3]]).x())>pi)crosses=true;
    if(crosses){angular=true;ok=false;break;}
    if(f.k==TO&&max({abs(a.y()-b.y()),abs(b.y()-c.y()),abs(c.y()-a.y())})>pi){flip=true;ok=false;break;}
   }
  }
  if(ok){
   gp_Ax3 ax(pt(f.c),dir(f.a),dir(xx));
   switch(f.k){
    case PL:d.surf=new Geom_Plane(ax);break;
    case CY:d.surf=new Geom_CylindricalSurface(ax,f.r);break;
    case CO:d.surf=new Geom_ConicalSurface(ax,atan(f.s),f.r);break;
    case SP:d.surf=new Geom_SphericalSurface(ax,f.r);break;
    case TO:d.surf=new Geom_ToroidalSurface(ax,f.r,f.s);break;
    default:{
     Ids edge;for(auto&loop:d.loops)edge.insert(edge.end(),loop.begin(),loop.end());
     d.surf=graphChart(m,pts,edge,mean,xx,yy,(o.broad?.010:.003),d.residual,&q);
     if(d.surf.IsNull()||d.residual>(o.broad?.045:.005)){ok=false;break;}
     for(int i:q){
      V c=V::Zero();for(int k:m.t[i])c+=m.p[k];c/=3;
      double dep=(d.pos(d.uv(c))-c).norm();
      if(dep>(o.broad?curvedTarget:.028)||abs(d.normal(c).dot(m.n[i]))<.70){ok=false;break;}
     }
    }
   }
  }
  if(ok){result.push_back(move(d));return;}
  if(q.size()<=1){if(f.k==FREE||f.k==PL)throw runtime_error("Degenerate chart");add(q,{},depth+1);return;}
  // Split by dominant normal spread or projected extent. The topology is
  // partitioned on existing mesh edges, never by an arbitrary planar slice.
  V avg=V::Zero();M cov=M::Zero();for(int i:q)avg+=m.n[i];avg/=q.size();
  bool byNorm=avg.norm()<.89;
  for(int i:q){V a=V::Zero();for(int j:m.t[i])a+=m.p[j]-mean;if(byNorm)a=m.n[i]-avg;cov+=a*a.transpose();}
  Eigen::SelfAdjointEigenSolver<M> eig(cov);V axis=eig.eigenvectors().col(2);
  vector<pair<double,int>> values;
  for(int i:q){
   V c=V::Zero();for(int j:m.t[i])c+=m.p[j];c/=3;
   double val=byNorm?(m.n[i]-avg).dot(axis):(c-mean).dot(axis);
   if(angular)val=(c-f.c).dot(yy);if(flip)val=(c-f.c).dot(f.a);
   values.emplace_back(val,i);
  }
  sort(values.begin(),values.end());Ids tag(m.t.size(),0);
  int cut=q.size()/2;
  if(angular||flip){auto pos=lower_bound(values.begin(),values.end(),make_pair(0.,-1))-values.begin();if(pos>0&&pos<(int)q.size())cut=pos;}
  for(int j=0;j<cut;j++)tag[values[j].second]=1;
  auto children=components(q,tag);
  for(auto&c:children)add(c,f,depth+1);
 }
};
}
vector<Chart> charts(const Seg&g,const Opt&o,const vector<Patch>&patches,J&j){
 Atlas a{g,g.m,o};
 if(g.m.t.size()>=15000&&patches.size()>12){
  vector<vector<Chart>> byPatch(patches.size());
  atomic<size_t> next{0};
  auto work=[&]{
   for(size_t i=next++;i<patches.size();i=next++){
    Atlas local{g,g.m,o};local.add(patches[i].faces,patches[i].model);
    byPatch[i]=move(local.result);
   }
  };
  auto first=async(launch::async,work);auto second=async(launch::async,work);
  work();first.get();second.get();
  for(auto&batch:byPatch)for(auto&d:batch)a.result.push_back(move(d));
 }else for(auto&p:patches)a.add(p.faces,p.model);
 J types=J::object();double worst=0;
 for(auto&d:a.result){string k=vector<string>{"plane","cylinder","cone","sphere","torus","spline"}[d.f.k];
  types[k]=types.value(k,0)+1;worst=max(worst,d.residual);}
 j["chart_types"]=types;j["chart_count"]=a.result.size();j["spline_vertex_residual_mm"]=worst;
 return move(a.result);
}
}
