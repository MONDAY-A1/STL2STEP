#include "core.hpp"
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <Geom_BSplineSurface.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineCurve.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <gp_GTrsf.hxx>
namespace {
// An ellipsoid is a single affine image of a sphere. Fit all six quadratic
// terms in a normalized frame and check full coverage before transforming
// the rational surface. Tiny error alone cannot promote a partial skin.
Shape ellipsoid(const Mesh&m,V mean,J&log){
 if(m.t.size()+4!=2*m.p.size()||m.p.size()<128)return {};
 using Row=Eigen::Matrix<double,9,1>;
 Eigen::Matrix<double,9,9> A=Eigen::Matrix<double,9,9>::Zero();
 Row b=Row::Zero();double scale=(m.hi-m.lo).norm();
 for(auto&p:m.p){
  V d=(p-mean)/scale;double x=d.x(),y=d.y(),z=d.z();
  Row row;row<<x*x,y*y,z*z,2*x*y,2*x*z,2*y*z,2*x,2*y,2*z;
  A+=row*row.transpose();b+=row;
 }
 auto ld=A.ldlt();
 if(ld.vectorD().minCoeff()<1e-10)return {};
 Row h=ld.solve(b);if(!h.allFinite())return {};
 M Q;Q<<h[0],h[3],h[4],h[3],h[1],h[5],h[4],h[5],h[2];
 Eigen::SelfAdjointEigenSolver<M> eig(Q);
 if(eig.info()!=Eigen::Success||eig.eigenvalues().minCoeff()<=0)return {};
 V c=-Q.ldlt().solve(h.tail<3>()),center=mean+scale*c;
 V radii=scale*((1+c.dot(Q*c))/eig.eigenvalues().array()).sqrt().matrix();
 if(!radii.allFinite()||radii.minCoeff()<.06*radii.maxCoeff()||
    abs(m.vol/(4*pi*radii.prod()/3)-1)>.045)return {};
 M basis=eig.eigenvectors();
 double worst=0;
 for(auto&p:m.p){
  V d=basis.transpose()*(p-center);
  double rho=d.cwiseQuotient(radii).norm();
  if(!(rho>.5))return {};
  worst=max(worst,d.norm()*abs(1-1/rho));
  if(worst>min(.018,.0015*radii.minCoeff()))return {};
 }
 for(int i=0;i<int(m.t.size());i++){
  V mid=V::Zero();for(int k:m.t[i])mid+=m.p[k]-center;
  if((Q*mid).normalized().dot(m.n[i])<.91)return {};
 }
 M tf=basis*radii.asDiagonal()*basis.transpose();
 gp_GTrsf transform(gp_Mat(tf(0,0),tf(0,1),tf(0,2),tf(1,0),tf(1,1),tf(1,2),
                  tf(2,0),tf(2,1),tf(2,2)),gp_XYZ(center.x(),center.y(),center.z()));
 auto body=BRepBuilderAPI_GTransform(BRepPrimAPI_MakeSphere(1.).Shape(),transform,true).Shape();
 if(!validSolid(body))return {};
 log["strategy"]="ellipsoid";log["radii_mm"]=xyz(radii);log["ellipsoid_fit_mm"]=worst;
 return body;
}
}
Shape primitive(const Mesh&m,const Opt&o,J&log){
 if(m.open||m.p.size()<32)return {};
 V mean=V::Zero();for(auto&p:m.p)mean+=p;mean/=m.p.size();
 V b=V::Zero();M a=M::Zero();double sum=0;for(auto&p:m.p){V d=p-mean;a+=d*d.transpose();sum+=d.squaredNorm();b+=d*d.squaredNorm();}
 double tol=min(.005,o.tol*.5);
 if(abs(a.determinant())<1e-15)return {};
 V off=a.ldlt().solve(b)*.5;double r=sqrt(sum/m.p.size()+off.squaredNorm());
 // Preserve the exact cases. A relaxed primitive must cover a closed
 // surface of the correct genus, without coherent low-order distortion.
 if(m.t.size()+4==2*m.p.size()&&abs(m.vol/(4*pi*r*r*r/3)-1)<.1){
  double worst=0,total=0;M anisotropy=M::Zero();
  for(auto&p:m.p){
   V d=p-mean-off;double e=d.norm()-r;
   worst=max(worst,abs(e));if(worst>max(tol,arcAllowance(r)))break;
   total+=e*e;V n=d.normalized();anisotropy+=e*(n*n.transpose()-M::Identity()/3.);
  }
  if(worst<=tol||(m.p.size()>=96&&worst<=arcAllowance(r)&&sqrt(total/m.p.size())<.075&&
     anisotropy.norm()/m.p.size()<.09*worst)){
   log["strategy"]="sphere";log["sphere_fit_max_mm"]=worst;
   log["layout_relaxed"]=worst>tol;log["extended_arc_fit"]=worst>arcPreferred;
   return BRepPrimAPI_MakeSphere(pt(mean+off),r).Shape();
  }
 }
 if(m.t.size()!=2*m.p.size()){
  try{return ellipsoid(m,mean,log);}catch(const Standard_Failure&){return {};}
 }
 Eigen::SelfAdjointEigenSolver<M> eigen(a);
 optional<Ring> best;V direction=V::Zero(),center=V::Zero();
 for(int k=0;k<6;k++){
  V ax;if(k<3)ax=V::Unit(k);else ax=eigen.eigenvectors().col(k-3);
  V c=(m.lo+m.hi)*.5;Mesh profile;Ids ids;
  for(auto&p:m.p){V x=p-c;ids.push_back(profile.p.size());profile.p.emplace_back(x.cross(ax).norm(),x.dot(ax),0);}
  auto fit=circle(profile,ids,V::UnitZ(),arcLimit);
  if(!fit||fit->c.x()<=fit->r||abs(m.vol/(2*pi*pi*fit->c.x()*fit->r*fit->r)-1)>=.1)continue;
  if(fit->err>tol){
   if(fit->err>arcAllowance(fit->r)||m.p.size()<128)continue;
   double total=0,c2=0,s2=0,majorCos=0,majorSin=0;
   V u=ax.unitOrthogonal(),v=ax.cross(u);array<bool,16> sector{},tube{};
   for(int i:ids){
    V d=profile.p[i]-fit->c;
    double theta=atan2(d.y(),d.x()),az=atan2((m.p[i]-c).dot(v),(m.p[i]-c).dot(u));
    sector[clamp(int((az+pi)*8/pi),0,15)]=true;
    tube[clamp(int((theta+pi)*8/pi),0,15)]=true;
    double e=d.norm()-fit->r;total+=e*e;
    c2+=e*cos(2*theta);s2+=e*sin(2*theta);
    majorCos+=e*cos(2*az);majorSin+=e*sin(2*az);
   }
   if(count(sector.begin(),sector.end(),true)<15||count(tube.begin(),tube.end(),true)<14||
       sqrt(total/ids.size())>.075||2*max(hypot(c2,s2),hypot(majorCos,majorSin))/ids.size()>.55*fit->err)continue;
  }
  if(!best||fit->err<best->err){best=fit;direction=ax;center=c+ax*fit->c.y();}
  if(best->err<1.e-6)break;
 }
 if(best){
  log["strategy"]="torus";log["torus_fit_max_mm"]=best->err;
  log["layout_relaxed"]=best->err>tol;log["extended_arc_fit"]=best->err>arcPreferred;
  return BRepPrimAPI_MakeTorus(gp_Ax2(pt(center),dir(direction)),best->c.x(),best->r).Shape();
 }
 return {};
}
// Fit a single-valued tensor-product patch when samples form a complete grid.
// Preserve straight borders exactly so neighbouring planes can share them.
Shape gridPatch(const Seg&g,const Region&z,double tol){
 const auto&m=g.m;auto pts=g.points(z.faces);if(pts.size()<16||z.loops.size()!=1)return {};
 for(int k=0;k<3;k++){
  int u=(k+1)%3,v=(k+2)%3;map<double,int>x,y;
  for(int i:pts){x[m.p[i][u]]=0;y[m.p[i][v]]=0;}
  if(x.size()<4||y.size()<4||x.size()*y.size()!=pts.size()||z.faces.size()!=2*(x.size()-1)*(y.size()-1))continue;
  int n=0;for(auto&[a,b]:x)b=++n;n=0;for(auto&[a,b]:y)b=++n;
  TColgp_Array2OfPnt grid(1,x.size(),1,y.size());set<Edge> unique;
  for(int i:pts){auto p=m.p[i];int a=x[p[u]],b=y[p[v]];grid(a,b)=pt(p);unique.emplace(a,b);}
  if(unique.size()!=pts.size())continue;
  GeomAPI_PointsToBSplineSurface fit;fit.Interpolate(grid,Approx_IsoParametric);
  if(!fit.IsDone())continue;
  BRepBuilderAPI_MakeFace face(fit.Surface(),1e-7);
  if(face.IsDone()&&BRepCheck_Analyzer(face.Shape()).IsValid())return face.Shape();
 }
 return {};
}
// Collapse complete coaxial sample rings into a meridian spline, then revolve.
Shape meridian(const Seg&g,const Region&z,const Ring&a,const Ring&b,double tol){
 V axis=(b.c-a.c).normalized(),u=axis.unitOrthogonal();
 auto pts=g.points(z.faces);vector<pair<double,double>> profile;
 for(int i:pts){V d=g.m.p[i]-a.c;profile.emplace_back(d.dot(axis),d.cross(axis).norm());}
 sort(profile.begin(),profile.end());vector<V> nodes;
 for(size_t i=0,j;i<profile.size();i=j){
  double h=0,r=0;j=i;
  while(j<profile.size()&&profile[j].first-profile[i].first<tol){
   if(abs(profile[j].second-profile[i].second)>tol)return {};
   h+=profile[j].first;r+=profile[j].second;++j;
  }
  if(j-i<8)return {};
  nodes.push_back(a.c+axis*(h/(j-i))+u*(r/(j-i)));
 }
 if(nodes.size()<4||nodes.size()>512)return {};
 nodes.front()=a.c+u*a.r;nodes.back()=b.c+u*b.r;
 Handle(TColgp_HArray1OfPnt) points=new TColgp_HArray1OfPnt(1,nodes.size());
 for(int i=0;i<(int)nodes.size();i++)points->SetValue(i+1,pt(nodes[i]));
 GeomAPI_Interpolate curve(points,false,1e-7);curve.Perform();if(!curve.IsDone())return {};
 BRepBuilderAPI_MakeEdge e(curve.Curve());
 return BRepPrimAPI_MakeRevol(e.Edge(),gp_Ax1(pt(a.c),dir(axis))).Shape();
}
