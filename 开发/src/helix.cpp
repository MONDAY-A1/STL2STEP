#include "core.hpp"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <GProp_GProps.hxx>
#include <Geom_BSplineSurface.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shell.hxx>
#include <TopExp_Explorer.hxx>
#include <complex>
#include <Geom_Curve.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Pln.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Circ.hxx>
#include <TopoDS_Solid.hxx>

namespace {
constexpr double tau=2*pi;
double wrap(double a){return a-tau*floor(a/tau);}
struct Frame{
 V c,axis,x,y;
 double z(V p)const{return (p-c).dot(axis);}
 double radius(V p)const{return (p-c).cross(axis).norm();}
 double angle(V p)const{return atan2((p-c).dot(y),(p-c).dot(x));}
 void basis(){x=axis.unitOrthogonal();y=axis.cross(x);}
};
struct Rail{
 double r,a,z,sweep,rise,err;
 int first,last;
};
// Split feature edges at junctions and abrupt direction changes. A cap circle
// and a helix are different paths even when the triangulation shares a vertex.
vector<Ids> tracks(const Mesh&m){
 vector<Ids> adj(m.p.size());
 for(int i=0;i<int(m.t.size());i++)for(int k=0;k<3;k++){
  int j=m.adj[i][k];
  if(j>=0&&(i>j||m.n[i].dot(m.n[j])>.88))continue;
  int a=m.t[i][k],b=m.t[i][(k+1)%3];adj[a].push_back(b);adj[b].push_back(a);
 }
 vector<bool> through(adj.size()),visited(adj.size());
 for(int i=0;i<int(adj.size());i++)if(adj[i].size()==2){
  V a=m.p[adj[i][0]]-m.p[i],b=m.p[adj[i][1]]-m.p[i];
  through[i]=a.dot(b)<-.88*a.norm()*b.norm();
 }
 vector<Ids> out;
 for(int i=0;i<int(adj.size());i++)if(!through[i])for(int j:adj[i]){
  if(!through[j]||visited[j])continue;
  Ids q{i};int prev=i;
  while(through[j]&&!visited[j]){
   visited[j]=true;q.push_back(j);
   int next=adj[j][0]==prev?adj[j][1]:adj[j][0];prev=j;j=next;
  }
  q.push_back(j);
  if(q.size()>=23&&q.front()!=q.back())out.push_back(move(q));
 }
 sort(out.begin(),out.end(),[](auto&a,auto&b){return a.size()>b.size();});
 return out;
}
// Helical unit tangents lie on a small circle of the unit sphere. Fit its
// normal first, then refine the axis against radial residuals of the points.
optional<Frame> fitAxis(const Mesh&m,const Ids&q){
 V mean=V::Zero(),c=V::Zero();M cov=M::Zero();
 for(size_t k=0;k<q.size();k++){
  c+=m.p[q[k]];if(!k)continue;
  V d=(m.p[q[k]]-m.p[q[k-1]]).normalized();
  mean+=d;cov+=d*d.transpose();
 }
 c/=q.size();cov-=mean*mean.transpose()/double(q.size()-1);
 Eigen::SelfAdjointEigenSolver<M> eig(cov);
 if(eig.info()!=Eigen::Success||eig.eigenvalues()[1]<.08*q.size())return {};
 V axis=eig.eigenvectors().col(0);
 if(abs(axis.dot(mean))<.0002*(q.size()-1))return {};
 int dominant;axis.cwiseAbs().maxCoeff(&dominant);if(axis[dominant]<0)axis=-axis;
 Frame f{c,axis};f.basis();M lhs=M::Zero();V rhs=V::Zero();
 for(int i:q){
  V d=m.p[i]-c;double a=d.dot(f.x),b=d.dot(f.y);V row(2*a,2*b,1);
  lhs+=row*row.transpose();rhs+=row*(a*a+b*b);
 }
 V v=lhs.ldlt().solve(rhs);f.c+=f.x*v.x()+f.y*v.y();
 double radius=sqrt(max(0.,v.z()+v.x()*v.x()+v.y()*v.y()));
 if(!(radius>m.eps*50))return {};
 using Row=Eigen::Matrix<double,5,1>;
 for(int pass=0;pass<4;pass++){
  Eigen::Matrix<double,5,5> A=Eigen::Matrix<double,5,5>::Zero();Row b=Row::Zero();
  for(int i:q){
   V d=m.p[i]-f.c;double z=f.z(m.p[i]),r=f.radius(m.p[i]);
   if(r<.5*radius)return {};
   double u=d.dot(f.x)/r,v=d.dot(f.y)/r;Row row;row<<u,v,z*u,z*v,1;
   A+=row*row.transpose();b+=row*(r-radius);
  }
  Row step=A.ldlt().solve(b);
  if(!step.allFinite()||hypot(step[2],step[3])>.05)return {};
  f.c+=step[0]*f.x+step[1]*f.y;radius+=step[4];
  f.axis=(f.axis+step[2]*f.x+step[3]*f.y).normalized();f.basis();
  if(step.norm()<1.e-11)break;
 }
 return f;
}
optional<Rail> fitRail(const Mesh&m,const Ids&q,const Frame&f,double limit){
 int n=q.size();vector<double> t(n);
 double r=0,z=0,a=0,prev=f.angle(m.p[q.front()]);
 for(int i=0;i<n;i++){
  V p=m.p[q[i]];double angle=f.angle(p),delta=remainder(angle-prev,tau);
  if(i&&(abs(delta)>.48||abs(delta)<1.e-8||(i>1&&delta*t[i-1]<=0)))return {};
  if(i)t[i]=t[i-1]+delta;
  r+=f.radius(p);z+=f.z(p);a+=t[i];prev=angle;
 }
 if(abs(t.back())<.95*tau||abs(t.back())>80*tau)return {};
 a/=n;r/=n;z/=n;
 double den=0,num=0;
 for(int i=0;i<n;i++){den+=pow(t[i]-a,2);num+=(t[i]-a)*(f.z(m.p[q[i]])-z);}
 double h=num/den,err=0;
 if(abs(h)*tau<max(limit*15,r*.002)||abs(h)>r*2)return {};
 for(int i=0;i<n;i++){
  auto&p=m.p[q[i]];err=max(err,hypot(f.radius(p)-r,f.z(p)-z-h*(t[i]-a)));
 }
 if(err>limit)return {};
 bool reverse=h*t.back()<0;int start=reverse?q.back():q.front();
 return Rail{r,f.angle(m.p[start]),z+h*((reverse?t.back():0)-a),reverse?-t.back():t.back(),h,err,start,reverse?q.front():q.back()};
}

// Construct the AP214 carrier from the screw law, never from a free-form
// control net fitted to triangles. Each span has degree seven. Match the
// position and first three derivatives at both ends (Hermite -> Bernstein).
using Z=complex<double>;
struct Basis{
 int count;
 TColStd_Array1OfReal knots;TColStd_Array1OfInteger mult;
 Basis(int n):count(n),knots(1,n+1),mult(1,n+1){
  for(int i=0;i<=n;i++){knots(i+1)=double(i)/n;mult(i+1)=(i==0||i==n)?8:7;}
 }
 vector<Z> controls(double a,double sweep,double r0,double r1)const{
  vector<Z> out(7*count+1);
  for(int k=0;k<=count;k++)for(int sign:{-1,1}){
   if((k==0&&sign<0)||(k==count&&sign>0))continue;
   double u=double(k)/count,r=r0+u*(r1-r0),dr=sign*(r1-r0)/count;
   Z e=polar(1.,a+sweep*u),d(0,sign*sweep/count);
   Z b=r*e,b1=e*(dr+r*d)/7.,b2=e*(2.*dr*d+r*d*d)/42.,b3=e*(3.*dr*d*d+r*d*d*d)/210.;
   int p=7*k;out[p]=b;out[p+sign]=b+b1;out[p+2*sign]=b+2.*b1+b2;
   out[p+3*sign]=b+3.*b1+3.*b2+b3;
  }
  return out;
 }
};
using Surface=Handle(Geom_BSplineSurface);
Surface sweepFace(const Frame&f,double sweep,const Rail&a,const Rail&b,double twist,double rise){
 Basis u(max(1,int(ceil(abs(sweep)/.65)))),v(max(1,int(ceil(abs(twist)/.65))));
 auto U=u.controls(0,sweep,1,1),W=v.controls(a.a,twist,a.r,b.r);
 TColgp_Array2OfPnt poles(1,U.size(),1,W.size());
 for(int i=0;i<int(U.size());i++)for(int j=0;j<int(W.size());j++){
  Z p=U[i]*W[j];double z=a.z+rise*i/(U.size()-1)+(b.z-a.z)*j/(W.size()-1);
  poles(i+1,j+1)=pt(f.c+f.x*p.real()+f.y*p.imag()+f.axis*z);
 }
 Surface surf=new Geom_BSplineSurface(poles,u.knots,v.knots,u.mult,v.mult,7,7);
 // The Bernstein spans were joined with identical end derivatives. Remove
 // redundant knots so CAD readers also see C3 continuity in the knot vector.
 for(int i=surf->NbUKnots()-1;i>1;--i)surf->RemoveUKnot(i,4,1.e-9);
 for(int i=surf->NbVKnots()-1;i>1;--i)surf->RemoveVKnot(i,4,1.e-9);
 return surf;
}

// A thread clipped by perpendicular planes has periodic radial profile
// r(theta-z/h). A swept ridge has a polygonal section in (r,z-h*theta).
Shape build(const Mesh&m,const Frame&f,vector<Rail> rails,double limit,double alternativeArea,J&entry){
 int n=rails.size();
 if(n<2||n>32)return {};
 double sweep=0,rise=0,zMin=1e100,zMax=-1e100,rMin=1e100,rMax=0,worst=0;
 for(auto&a:rails){
  sweep+=a.sweep/n;rise+=a.sweep*a.rise/n;
  zMin=min(zMin,a.z);zMax=max(zMax,a.z);rMin=min(rMin,a.r);rMax=max(rMax,a.r);worst=max(worst,a.err);
 }
 if(!isfinite(sweep)||abs(sweep)<tau*.95||rise<limit*15||rMax-rMin<limit*5)return {};
 double h=rise/sweep,lead=tau*abs(h);
 for(auto&a:rails)if(abs(a.sweep-sweep)*a.r>limit*3||abs(a.sweep*a.rise-rise)>limit*2)return {};
 bool flat=!m.open&&zMax-zMin<limit*2;
 if(flat){
  for(auto&a:rails){a.a=wrap(a.a+(zMin-a.z)/h);a.z=zMin;}
  sort(rails.begin(),rails.end(),[](const Rail&a,const Rail&b){return a.a<b.a;});
 }else{
  if(zMax-zMin>=.999*lead)return {};
  double angle=rails[0].a;
  for(auto&a:rails){
   if(abs(remainder(a.a-angle,tau))*a.r>limit)return {};
   a.a=angle;
  }
  if(m.open){
   if(n!=2)return {};
   // Do not close holes or manufacture a full flank from a damaged sheet.
   map<int,int> openDegree;int euler=int(m.p.size())-int(m.t.size()+m.open)/2;
   for(int i=0;i<int(m.t.size());++i)for(int k=0;k<3;k++)if(m.adj[i][k]<0){
    openDegree[m.t[i][k]]++;openDegree[m.t[i][(k+1)%3]]++;
   }
   if(euler!=1||any_of(openDegree.begin(),openDegree.end(),[](auto&p){return p.second!=2;}))return {};
  }
  // Recover the ordering of the section from the end-cap perimeter.
  if(!m.open){
   if(n<3)return {};
   map<int,int> index;
   for(int i=0;i<n;i++)index[rails[i].first]=i;
   map<Edge,int> edges;
   for(auto&t:m.t)if(index.count(t[0])&&index.count(t[1])&&index.count(t[2]))
    for(int k=0;k<3;k++)edges[key(index[t[k]],index[t[(k+1)%3]])]++;
   vector<Ids> next(n);
   for(auto&[e,c]:edges)if(c==1){next[e.first].push_back(e.second);next[e.second].push_back(e.first);}
   vector<Rail> ordered;int i=0,prev=-1;
   do{
    if(next[i].size()!=2||ordered.size()>=rails.size())return {};
    ordered.push_back(rails[i]);int j=next[i][next[i][0]==prev];prev=i;i=j;
   }while(i);
   if(int(ordered.size())!=n)return {};
   rails=move(ordered);
  }
 }
 int bands=m.open?1:n;
 auto width=[&](int i){return flat?wrap(rails[(i+1)%n].a-rails[i].a):0.;};
 for(int i=0;i<bands;i++)if(flat&&width(i)<.003)return {};
 // Reject missing or extra material. Check all side vertices, not only
 // the two rails that seeded a hypothesis. A concentric bore or outer
 // wall must be a complete cylinder with both end rings present.
 double plain=0;int sideCount=0;Ids rims[2];vector<bool> used(m.p.size());
 for(auto&t:m.t){
  bool bottom=true,top=true;
  for(int v:t){
   double z=f.z(m.p[v]);
   bottom&=abs(z-zMin)<limit*2;top&=abs(z-zMin-rise)<limit*2;
  }
  if(flat&&(bottom||top))continue;
  for(int v:t)if(!used[v]){
   used[v]=true;auto&p=m.p[v];double z=f.z(p),r=f.radius(p),a=f.angle(p);
   if(z<zMin-limit*2||z>zMax+rise+limit*2)return {};
   double distance=1.e100;
   if(flat&&(r<rMin-limit*2||r>rMax+limit*2)){
    if(r<limit*5)return {};
    if(!plain)plain=r;
    if(abs(r-plain)>limit)return {};
    if(abs(z-zMin)<limit*2)rims[0].push_back(v);
    if(abs(z-zMin-rise)<limit*2)rims[1].push_back(v);
    continue;
   }
   for(int i=0;i<bands;i++){
    auto&l=rails[i];auto&b=rails[(i+1)%n];
    double dx=b.r-l.r,dy=flat?-h*width(i):b.z-l.z;
    double x=r-l.r,y=remainder(z-l.z-h*(a-l.a),lead);
    for(int k=-1;k<=1;k++){
     double Y=y+k*lead;
     double u=clamp((x*dx+Y*dy)/(dx*dx+dy*dy),0.,1.);
     double along=z-l.z-u*(b.z-l.z);
     if(along< -2*limit||along>rise+2*limit)continue;
     distance=min(distance,hypot(x-u*dx,Y-u*dy));
    }
   }
   if(!(distance<limit*2))return {};
   worst=max(distance,worst);sideCount++;
  }
 }
 if(sideCount<46)return {};
 if(!m.open){
  int euler=int(m.p.size())-int(m.t.size())/2;
  if(euler!=(plain?0:2))return {};
 }
 if(plain)for(auto&q:rims){
  if(q.size()<20)return {};
  vector<double> angles;for(int i:q)angles.push_back(f.angle(m.p[i]));
  sort(angles.begin(),angles.end());double prev=angles.back()-tau;
  for(double t:angles){if(t-prev>.4)return {};prev=t;}
 }
 BRepBuilderAPI_Sewing sew(2.e-6,true,true,true,false);
 BRepBuilderAPI_MakeWire cap[2];
 for(int i=0;i<bands;i++){
  auto surf=sweepFace(f,sweep,rails[i],rails[(i+1)%n],width(i),rise);
  BRepBuilderAPI_MakeFace face(surf,1.e-7);
  if(!face.IsDone())return {};
  sew.Add(face.Shape());
  if(!m.open)for(int end:{0,1}){
   cap[end].Add(BRepBuilderAPI_MakeEdge(surf->UIso(end)).Edge());
   if(!cap[end].IsDone())return {};
  }
 }
 if(plain)sew.Add(BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(pt(f.c+zMin*f.axis),dir(f.axis)),plain),0,tau,0,rise).Shape());
 if(!m.open)for(int end:{0,1}){
  V center=f.c+(zMin+rise*end)*f.axis;
  if(flat){
   gp_Ax2 frame(pt(center),dir(f.axis));
   auto wire=cap[end].Wire();TopoDS_Wire hole;
   if(plain){
    hole=BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(frame,plain)).Edge()).Wire();
    if(plain>rMax)swap(hole,wire);
   }
   BRepBuilderAPI_MakeFace plane(gp_Pln(pt(center),dir(f.axis)),wire,true);
   if(plain){hole.Reverse();plane.Add(hole);}
   if(!plane.IsDone())return {};
   sew.Add(plane.Shape());
  }else sew.Add(BRepBuilderAPI_MakeFace(cap[end].Wire(),true).Shape());
 }
 sew.Perform();Shape result=sew.SewedShape();
 if(result.IsNull()||sew.NbDeletedFaces()||sew.NbMultipleEdges())return {};
 if(!m.open){
  if(sew.NbFreeEdges()||result.ShapeType()!=TopAbs_SHELL)return {};
  auto solid=BRepBuilderAPI_MakeSolid(TopoDS::Shell(result)).Solid();
  if(!BRepLib::OrientClosedSolid(solid)||!validSolid(solid))return {};
  GProp_GProps vol;BRepGProp::VolumeProperties(solid,vol,1e-6);
  if(abs(vol.Mass()-m.vol)>.035*m.vol)return {};
  result=solid;
 }else if(!BRepCheck_Analyzer(result).IsValid())return {};
 GProp_GProps props;BRepGProp::SurfaceProperties(result,props,1e-6);
 double area=alternativeArea>0?alternativeArea:accumulate(m.area.begin(),m.area.end(),0.);
 if(abs(props.Mass()-area)>.055*area)return {};
 J info={{"axis",xyz(f.axis)},{"radial_reference",xyz(f.x)},{"axis_point_mm",xyz(f.c+zMin*f.axis)},{"lead_mm",lead},
  {"handedness",h>0?"right":"left"},{"turns",abs(sweep)/tau},{"max_residual_mm",worst},
  {"min_radius_mm",rMin},{"max_radius_mm",rMax},{"sweep_faces",bands},{"profile_edges",n},
  {"termination",flat?"axial_planes":"radial_sections"},{"representation","AP214_B_SPLINE_SURFACE_WITH_KNOTS"}};
 if(plain)info["concentric_radius_mm"]=plain;
 if(flat){
  // Pitch is only reported for a repeated single-valued tooth profile.
  int starts=1;
  for(int k=2;k<=n/2;k++)if(n%k==0){
   bool repeat=true;
   for(int i=0;i<n;i++){
    auto&a=rails[i];auto&b=rails[(i+n/k)%n];
    if(abs(a.r-b.r)>limit||abs(wrap(b.a-a.a)-tau/k)*rMax>limit)repeat=false;
   }
   if(repeat)starts=k;
  }
  // Count distinct rising flanks before treating the period as a thread.
  int rising=0;
  for(int i=0;i<n;i++)if(rails[(i+1)%n].r>rails[i].r+limit)++rising;
  if(rising==starts){info["starts"]=starts;info["pitch_mm"]=lead/starts;}
 }
 for(auto&a:rails)info["profile"].push_back({{"radius_mm",a.r},{"angle_rad",a.a},{"z_mm",a.z-zMin}});
 entry={{"strategy","helical_sweep"},{"helix",info}};
 return result;
}

// A badly chosen long diagonal across a narrow strip gives two misleading
// normals. Flip only unambiguous pairs on a private recognition mesh.
vector<Ids> alternateTracks(const Mesh&m,double&area){
 if(m.t.size()>200000)return {};
 Mesh trial;trial.p=m.p;trial.t=m.t;
 vector<bool> done(m.t.size());int flips=0;
 for(int i=0;i<int(m.t.size());++i)if(!done[i])for(int k=0;k<3;k++){
  int j=m.adj[i][k];
  if(j<=i||done[j])continue;
  int a=m.t[i][k],b=m.t[i][(k+1)%3],c=m.t[i][(k+2)%3],d=-1;
  for(int v:m.t[j])if(v!=a&&v!=b)d=v;
  if(d<0||d==c)continue;
  auto len=[&](int p,int q){return (m.p[p]-m.p[q]).squaredNorm();};
  double l=len(a,b);
  if(l<2.25*len(c,d)||l<=max({len(a,c),len(a,d),len(b,c),len(b,d)}))continue;
  V normal=m.n[i]+m.n[j];
  V nc=(m.p[d]-m.p[c]).cross(m.p[b]-m.p[c]);
  V nd=(m.p[c]-m.p[d]).cross(m.p[a]-m.p[d]);
  if(nc.dot(normal)<=0||nd.dot(normal)<=0||nc.dot(nd)<.97*nc.norm()*nd.norm())continue;
  trial.t[i]={c,d,b};trial.t[j]={d,c,a};done[i]=done[j]=true;flips++;break;
 }
 if(flips<24)return {};
 trial.init();
 if(trial.nonman||trial.open!=m.open)return {};
 area=accumulate(trial.area.begin(),trial.area.end(),0.);
 return tracks(trial);
}
}
Shape screwSweep(const Mesh&m,const Opt&o,J&entry){
 if(m.nonman||m.t.size()<44||m.t.size()>600000)return {};
 try{
  auto paths=tracks(m);
  double alternativeArea=0;
  if((paths.size()<2||paths.size()>256)&&m.t.size()>=100){
   size_t rough=0;
   for(size_t i=0;i<m.t.size();i++)for(int j:m.adj[i])
    if(j>int(i)&&m.n[i].dot(m.n[j])<.80)rough++;
   if(rough<m.t.size()/2)return {};
   paths=alternateTracks(m,alternativeArea);
  }
  if(paths.size()<2||paths.size()>256)return {};
  double limit=clamp(max(6*m.eps,o.tol*.15),1e-5,.012);
  for(size_t i=0;i<min(size_t(6),paths.size());i++){
   auto f=fitAxis(m,paths[i]);if(!f)continue;
   if(!fitRail(m,paths[i],*f,limit))continue;
   vector<Rail> rails;
   for(auto&q:paths)if(auto rail=fitRail(m,q,*f,limit))rails.push_back(*rail);
   if(rails.size()<2)continue;
   J tmp;auto result=build(m,*f,move(rails),limit,alternativeArea,tmp);
   if(result.IsNull())return {};
   if(alternativeArea>0)tmp["helix"]["alternate_diagonals"]=true;
   if(o.quick){
    for(auto name:{"omitted_regions","patched_regions","omitted_triangles","patched_triangles","omitted_area_mm2","patched_area_mm2"})tmp[name]=0;
    tmp["kept_triangles"]=m.t.size();tmp["source_area_mm2"]=accumulate(m.area.begin(),m.area.end(),0.);
   }
   entry=move(tmp);return result;
  }
 }catch(const Standard_Failure&){}catch(const exception&){}
 return {};
}
