#include "industrial.hpp"
#include <Geom_BSplineSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_Curve.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepLib.hxx>
#include <BRep_Tool.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <gp_Pln.hxx>

namespace {
using Matrix=Eigen::MatrixXd;
using Surface=Handle(Geom_BSplineSurface);
struct Basis {
 int n,degree,spans;bool periodic;
 TColStd_Array1OfReal knots;
 TColStd_Array1OfInteger mult;
 Basis(int count,bool closed):n(count),degree(min(3,count-1)),spans(closed?n:n-degree),periodic(closed),
   knots(1,spans+1),mult(1,spans+1){
  for(int i=0;i<=spans;i++){
   knots(i+1)=double(i)/spans;mult(i+1)=!periodic&&(i==0||i==spans)?degree+1:1;
  }
 }
 int weights(double t,double* b)const{
  t=clamp(t,0.,1.)*spans;
  int k=min(spans-1,int(t));
  b[0]=1.;
  for(int r=1;r<=degree;r++){
   double carry=0;
   for(int j=0;j<r;j++){
    double l=k+1-r+j,h=k+1+j;
    if(!periodic){l=max(0.,l);h=min(double(spans),h);}
    double q=b[j]/(h-l);
    b[j]=carry+(h-t)*q;carry=(t-l)*q;
   }
   b[r]=carry;
  }
  return k;
 }
 // Solve one direction at a time. Only degree+1 controls contribute at a sample.
 Matrix solve(const vector<double>&params,const Matrix&data)const{
  Matrix gram=Matrix::Zero(n,n),rhs=Matrix::Zero(n,data.cols());
  for(int i=0;i<int(params.size());i++){
   double b[4];int k=weights(params[i],b);
   double w=!periodic&&(i==0||i+1==int(params.size()))?10000.:1.;
   for(int j=0;j<=degree;j++){
    int a=(k+j)%n;
    rhs.row(a)+=(b[j]*w)*data.row(i);
    for(int l=0;l<=degree;l++)gram(a,(k+l)%n)+=w*b[j]*b[l];
   }
  }
  auto ld=gram.ldlt();
  if(ld.info()!=Eigen::Success||ld.vectorD().minCoeff()<1e-10)return {};
  Matrix x=ld.solve(rhs);if(!x.allFinite())return {};
  return x;
 }
};
struct Profile{
 double t=0;V center=V::Zero();
 vector<V> p;vector<double> u;
};
// Fit compatible section curves, then loft corresponding control points.
Surface loft(const vector<Profile>&rows,int nu,int nv,bool closed){
 Basis u(nu,closed),v(nv,false);
 Matrix net(rows.size(),3*nu);
 vector<double> heights;
 for(int i=0;i<int(rows.size());i++){
  auto&r=rows[i];heights.push_back(r.t);
  Matrix data(r.p.size(),3);
  for(int j=0;j<int(r.p.size());j++)data.row(j)=r.p[j].transpose();
  Matrix fit=u.solve(r.u,data);if(!fit.size())return {};
  for(int k=0;k<nu;k++)net.block<1,3>(i,k*3)=fit.row(k);
 }
 Matrix control=v.solve(heights,net);if(!control.size())return {};
 TColgp_Array2OfPnt poles(1,nu,1,nv);
 for(int i=0;i<nu;i++)for(int j=0;j<nv;j++)
  poles(i+1,j+1)=pt(control.block<1,3>(j,3*i).transpose());
 return new Geom_BSplineSurface(poles,u.knots,v.knots,u.mult,v.mult,u.degree,v.degree,closed,false);
}
struct Skin {
 Shape face;
 TopoDS_Wire rim[2];
 double extent=0;
 J record;
};
struct Sections {
 const Mesh&m;const Opt&o;
 V a,x,y;double bottom=0,height=0,eps=0;
 vector<double> h;
 vector<int> side;
 bool cap[2]={};
 Sections(const Mesh&mesh,const Opt&options):m(mesh),o(options),h(m.p.size()),side(m.t.size(),-1){}
 double angle(V p)const{
  double t=atan2(p.dot(y),p.dot(x))/(2*pi);return t<0?t+1:t;
 }
 // For a ring, polar order must agree with the actual edge cycle. This also
 // excludes cutouts, folded contours, branches, and accidentally joined rings.
 bool arrange(Profile&r,const vector<pair<V,V>>&segments)const{
  int n=r.p.size();if(n<10||segments.size()!=r.p.size())return false;
  V c=V::Zero();double lx=1e100,hx=-lx,ly=lx,hy=hx;
  for(auto&p:r.p){
   double u=p.dot(x),v=p.dot(y);
   lx=min(lx,u);hx=max(hx,u);ly=min(ly,v);hy=max(hy,v);
  }
  c=x*((lx+hx)*.5)+y*((ly+hy)*.5)+a*(bottom+height*r.t);
  r.center=c;
  double turn=0;
  for(auto&[p,q]:segments){
   double d=remainder(angle(q-c)-angle(p-c),1.);
   if(abs(d)>.13||abs(d)<1.e-12)return false;
   turn+=abs(d);
  }
  if(abs(turn-1.)>1e-5)return false;
  sort(r.p.begin(),r.p.end(),[&](V p,V q){return angle(p-c)<angle(q-c);});
  for(auto&p:r.p){r.u.push_back(angle(p-c));p+=a*(bottom+height*r.t-a.dot(p));}
  for(int i=0;i<n;i++){
   V b=r.p[i]-r.p[(i+n-1)%n],d=r.p[(i+1)%n]-r.p[i];
   if(b.norm()<1e-9||d.norm()<1e-9||b.dot(d)<.76*b.norm()*d.norm())return false;
  }
  return true;
 }
 vector<Profile> stations(const Ids&faces,const Ids&vertices)const{
  Ids order=vertices;sort(order.begin(),order.end(),[&](int i,int j){return h[i]<h[j];});
  vector<Profile> rows;Ids level(h.size(),-1);
  for(int i:order){
   if(rows.empty()||h[i]-rows.back().t>eps){
    if(rows.size()>1024||(!rows.empty()&&rows.back().p.size()<10))return {};
    rows.emplace_back();rows.back().t=h[i];
   }
   level[i]=rows.size()-1;rows.back().p.push_back(m.p[i]);
  }
  if(rows.size()<2)return {};
  vector<vector<pair<V,V>>> seg(rows.size());
  for(int i:faces){
   auto t=m.t[i];
   auto [l,r]=minmax({level[t[0]],level[t[1]],level[t[2]]});if(r-l!=1)return {};
   for(int k=0;k<3;k++){
    int p=t[k],q=t[(k+1)%3];
    if(level[p]==level[q]&&(level[p]==l||r+1==int(rows.size())))seg[level[p]].push_back({m.p[p],m.p[q]});
   }
  }
  rows.front().t=0;rows.back().t=1;
  for(int i=0;i<int(rows.size());i++)if(!arrange(rows[i],seg[i]))return {};
  return rows;
 }
 // Intersect triangles with transverse planes when the STL has no exact
 // station rows. Interior cuts avoid vertex-aligned planes to disambiguate edges.
 vector<Profile> slice(const Ids&faces,int count)const{
  vector<Profile> rows(count);vector<vector<pair<V,V>>> seg(count);
  for(int i=0;i<count;i++)rows[i].t=(i==0||i==count-1)?double(i)/(count-1):(i+.0172345)/(count-1);
  for(int id:faces){
   auto t=m.t[id];auto [l,r]=minmax({h[t[0]],h[t[1]],h[t[2]]});
   for(int k=0;k<3;k++){
    int p=t[k],q=t[(k+1)%3];
    if(h[p]==h[q]&&(h[p]==0||h[p]==1))seg[h[p]==0?0:count-1].push_back({m.p[p],m.p[q]});
   }
   int start=max(1,int(l*(count-1))-1),stop=min(count-2,int(r*(count-1))+1);
   for(int j=start;j<=stop;j++){
    double z=rows[j].t;if(z<=l||z>r)continue;
    V hit[2];int num=0;
    for(int k=0;k<3;k++){
     int p=t[k],q=t[(k+1)%3];
     if((h[p]<z)==(h[q]<z))continue;
     num++;hit[h[p]<h[q]?0:1]=m.p[p]+(m.p[q]-m.p[p])*((z-h[p])/(h[q]-h[p]));
    }
    if(num==2&&(hit[0]-hit[1]).norm()>1e-9)seg[j].push_back({hit[0],hit[1]});
   }
  }
  for(int i=0;i<count;i++){
   for(auto&line:seg[i])rows[i].p.push_back(line.first);
   if(!arrange(rows[i],seg[i]))return {};
  }
  return rows;
 }
 V center(double t,const vector<Profile>&rows)const{
  auto it=upper_bound(rows.begin(),rows.end(),t,[](double t,const Profile&r){return t<r.t;});
  if(it==rows.begin())return it->center;if(it==rows.end())return rows.back().center;
  auto&u=*(it-1);return u.center+(it->center-u.center)*((t-u.t)/(it->t-u.t));
 }
 bool makeSkin(const Ids&faces,const Ids&vertices,Skin&out)const{
  auto rows=stations(faces,vertices);bool sliced=rows.empty();
  if(sliced)rows=slice(faces,33);
  if(rows.size()<2)return false;
  // Extrema of an odd or unevenly sampled circle do not define its centre.
  // Fit the exact first section before testing all radii against a common axis.
  double strict=min(o.tol*.12,max(m.eps*5,1.e-6));
  V c=rows.front().center;
  Ids base;for(int i:vertices)if(h[i]==0)base.push_back(i);
  auto start=circle(m,base,a,strict);
  if(start)c=start->c+a*(bottom-start->c.dot(a));
  Handle(Geom_Surface) surf;double uMax=1,vMax=1;
  double r0=0,r1=0;
  for(auto&p:rows.front().p)r0+=(p-c).norm()/rows.front().p.size();
  for(auto&p:rows.back().p)r1+=(p-c-a*height).norm()/rows.back().p.size();
  double analytic=0;
  for(int v:vertices)analytic=max(analytic,abs((m.p[v]-c).cross(a).norm()-r0-(r1-r0)*h[v]));
  out.extent=r0;out.record["linear_radius_error_mm"]=analytic;
  Ids upper;for(int i:vertices)if(h[i]==1)upper.push_back(i);
  double endRadius=0;
  auto stock=analytic>strict?roundFit(m,vertices,base,upper,a,endRadius):optional<Ring>{};
  if(stock&&!sliced){
   // Reject a shoulder or taper even when every sample individually
   // lies within the cylinder allowance.
   for(auto&r:rows){
    double bias=0;
    for(auto&p:r.p)bias+=((p-stock->c).cross(a).norm()-stock->r-(endRadius-stock->r)*r.t);
    if(abs(bias/r.p.size())>.006){stock.reset();break;}
   }
  }
  if(stock){
   c=stock->c+a*(bottom-stock->c.dot(a));uMax=2*pi;vMax=height;
   gp_Ax3 frame(pt(c),dir(a),dir(x));
   double dr=endRadius-stock->r;
   if(dr==0){
    surf=new Geom_CylindricalSurface(frame,stock->r);
    out.record["kind"]="cylinder";out.record["cylinder_error_mm"]=stock->err;
    out.record["extended_cylinder_fit"]=stock->err>arcPreferred;
   }else{
    surf=new Geom_ConicalSurface(frame,atan2(dr,height),stock->r);
    vMax=hypot(height,dr);out.record["kind"]="cone";out.record["cone_error_mm"]=stock->err;
   }
   out.record["radius_mm"]=stock->r;out.record["end_radius_mm"]=endRadius;
   out.record["extended_arc_fit"]=stock->err>arcPreferred;
   out.extent=stock->r;
  }else if(analytic<=strict){
   gp_Ax3 axis(pt(c),dir(a),dir(x));uMax=2*pi;vMax=height;
   if(abs(r1-r0)<strict){
    surf=new Geom_CylindricalSurface(axis,.5*(r0+r1));out.record["kind"]="cylinder";
   }else{
    double beta=atan2(r1-r0,height);vMax=hypot(height,r1-r0);
    surf=new Geom_ConicalSurface(axis,beta,r0);out.record["kind"]="cone";
   }
  }else{
   // Test the measured station rings before fitting a single spline
   // across a shoulder. Interpolated cuts cannot establish a fillet.
   if(!sliced&&base.size()>=24){
    double limit=arcAllowance(r0);
    auto first=circle(m,base,a,limit);
    if(first){
     V origin=first->c+a*(bottom-first->c.dot(a));
     vector<V> rz;double worst=0;
     for(auto&r:rows){
      if(r.p.size()<24)break;
      double radius=0;
      V center=origin+a*(height*r.t);
      for(auto&p:r.p)radius+=(p-center).norm()/r.p.size();
      bool ok=true;double c2=0,s2=0,peak=0;
      V last=r.p.back()-center;
      for(auto&p:r.p){
       V d=p-center;double error=abs(d.norm()-radius);
       double theta=2*atan2(d.dot(y),d.dot(x));
       c2+=(d.norm()-radius)*cos(theta);s2+=(d.norm()-radius)*sin(theta);
       peak=max(peak,error);
       if(error>min(limit,arcAllowance(radius))||last.cross(d).dot(a)<=0||
          last.dot(d)<.92*last.norm()*d.norm()){ok=false;break;}
       worst=max(worst,error);last=d;
      }
      if(!ok||2*hypot(c2,s2)/r.p.size()>max(.003,.55*peak))break;
      rz.emplace_back(radius,r.t*height,0.);
     }
     if(rz.size()==rows.size()&&rz.size()>2)try{
      J candidate;
      auto s=industrial::turning(rz,origin,a,x,cap[0],cap[1],arcLimit,candidate,out.rim);
      double total=worst;
      if(candidate.contains("fillets"))for(auto&fillet:candidate["fillets"])
       total=max(total,worst+fillet.at("residual_mm").get<double>());
      if(!s.IsNull()&&total<=arcLimit){
       candidate["profile_error_bound_mm"]=total;
       candidate["extended_arc_fit"]=total>arcPreferred;
       out.face=s;out.record.update(candidate);out.record["profiles"]=rows.size();
       out.record["ring_error_mm"]=worst;out.record["sliced"]=false;return true;
      }
     }catch(const Standard_Failure&){}
    }
   }
   int width=100000;for(auto&r:rows)width=min(width,int(r.p.size()));
   int lastU=0,lastV=0;
   for(auto [nu,nv]:{pair{12,5},{18,8},{26,12},{38,17},{56,25},{80,36},{112,54}}){
    nu=min(nu,width);nv=min(nv,int(rows.size()));if(nu==lastU&&nv==lastV)continue;
    lastU=nu;lastV=nv;auto s=loft(rows,nu,nv,true);if(s.IsNull())continue;
    double worst=0,sum=0,limit=(o.broad?curvedTarget:.02)*(sliced?1.0:.65);bool ok=true;
    for(int i:vertices){
     auto p=m.p[i];double t=h[i],u=angle(p-center(t,rows));
     double e=(p-vec(s->Value(u,t))).norm();sum+=e*e;worst=max(worst,e);if(worst>limit){ok=false;break;}
    }
    if(!ok||sqrt(sum/vertices.size())>(o.broad?.035:.0084))continue;
    // Guard the seam and the space between stations against overshoot or folds.
    for(int j=0;j<=nv*3&&ok;j++)for(int i=0;i<nu*3;i++){
     double u=double(i)/(nu*3),t=double(j)/(nv*3);
     gp_Pnt p;gp_Vec du,dv;s->D1(u,t,p,du,dv);
     // Very uneven station spacing can yield an interpolant that
     // passes through each ring but balloons between two of them.
     V at=vec(p);double margin=max(o.broad?curvedTarget:.02,(m.hi-m.lo).norm()*.025);
     if(!at.allFinite()||(at-m.hi).maxCoeff()>margin||(m.lo-at).maxCoeff()>margin){ok=false;break;}
     V radial=at-center(t,rows),tangent(du.X(),du.Y(),du.Z());
     if(radial.cross(tangent).dot(a)<=0||V(dv.X(),dv.Y(),dv.Z()).dot(a)<=0){ok=false;break;}
    }
    if(!ok)continue;
    surf=s;out.record["kind"]="loft";out.record["controls"]={nu,nv};out.record["fit_max_mm"]=worst;out.record["fit_rms_mm"]=sqrt(sum/vertices.size());break;
   }
  }
  if(surf.IsNull())return false;
  out.record["profiles"]=rows.size();out.record["sliced"]=sliced;
  out.face=BRepBuilderAPI_MakeFace(surf,0.,uMax,0.,vMax,1.e-7).Face();
  for(int i:{0,1}){
   auto e=BRepBuilderAPI_MakeEdge(surf->VIso(i*vMax),0.,uMax).Edge();
   out.rim[i]=BRepBuilderAPI_MakeWire(e).Wire();
  }
  return true;
 }
 Shape run(V axis,J&log){
  a=axis.normalized();x=a.unitOrthogonal();y=a.cross(x);bottom=1.e100;double top=-bottom;
  for(int i=0;i<int(m.p.size());i++){h[i]=a.dot(m.p[i]);bottom=min(bottom,h[i]);top=max(top,h[i]);}
  height=top-bottom;if(height<=m.eps*100)return {};
  eps=max(1e-9,min(m.eps*5,o.tol*.1)/height);
  int low=0,high=0;
  for(auto&z:h){z=(z-bottom)/height;if(z<eps){z=0;low++;}if(z>1-eps){z=1;high++;}}
  if(min(low,high)<10)return {};
  cap[0]=cap[1]=false;fill(side.begin(),side.end(),-1);
  for(int i=0;i<int(m.t.size());i++){
   auto t=m.t[i];double z=h[t[0]];
   if((z==0||z==1)&&z==h[t[1]]&&z==h[t[2]]){side[i]=-2;cap[int(z)]=true;}
  }
  if(!m.open&&(!cap[0]||!cap[1]))return {};
  vector<Skin> skins;
  for(int i=0;i<int(m.t.size());i++)if(side[i]==-1){
   if(skins.size()>=8)return {};
   Ids q{i};side[i]=int(skins.size());
   for(size_t k=0;k<q.size();k++)for(int b:m.adj[q[k]])if(b>=0&&side[b]==-1){side[b]=side[i];q.push_back(b);}
   Ids v;vector<bool> have(m.p.size());
   int boundary=0;
   for(int k:q)for(int j=0;j<3;j++){
    auto t=m.t[k];int idx=t[j],b=m.adj[k][j];
    if(!have[idx]){v.push_back(idx);have[idx]=true;}
    if(b<0||side[b]==-2){
     boundary++;if((h[idx]!=0&&h[idx]!=1)||h[idx]!=h[t[(j+1)%3]])return {};
    }
   }
   if(boundary<20||2*v.size()!=q.size()+boundary)return {};
   skins.emplace_back();if(!makeSkin(q,v,skins.back()))return {};
  }
  if(skins.empty())return {};
  sort(skins.begin(),skins.end(),[](auto&l,auto&r){return l.extent>r.extent;});
  BRepBuilderAPI_Sewing sew(1.e-6);int count=0;
  for(auto&s:skins){sew.Add(s.face);log["surfaces"].push_back(s.record);count+=s.record["kind"]=="loft";}
  for(int i:{0,1})if(cap[i]){
   gp_Pln plane(pt(a*(bottom+height*i)),dir(a));
   BRepBuilderAPI_MakeFace face(plane,skins[0].rim[i],true);
   for(size_t j=1;j<skins.size();j++){auto hole=skins[j].rim[i];hole.Reverse();face.Add(hole);}
   if(!face.IsDone())return {};sew.Add(face.Face());
  }
  sew.Perform();auto s=sew.SewedShape();if(s.IsNull()||sew.NbMultipleEdges())return {};
  if(!m.open){
   if(sew.NbFreeEdges()||s.ShapeType()!=TopAbs_SHELL||!BRep_Tool::IsClosed(s))return {};
   auto solid=BRepBuilderAPI_MakeSolid(TopoDS::Shell(s)).Solid();
   if(!BRepLib::OrientClosedSolid(solid)||!validSolid(solid))return {};s=solid;
  }else if(!BRepCheck_Analyzer(s).IsValid())return {};
  for(auto&s:skins)if(s.record.contains("cylinder_error_mm")){
   log["max_cylinder_error_mm"]=max(log.value("max_cylinder_error_mm",0.),s.record.at("cylinder_error_mm").get<double>());
   log["layout_relaxed"]=true;
  }
  for(auto&s:skins){
   if(s.record.contains("cone_error_mm")){
    log["max_cone_error_mm"]=max(log.value("max_cone_error_mm",0.),s.record.at("cone_error_mm").get<double>());
    log["layout_relaxed"]=true;
   }
   if(s.record.value("profile_error_bound_mm",0.)>min(.005,o.tol*.5))log["layout_relaxed"]=true;
  }
  log["strategy"]=count?"section_loft":"coaxial_sections";log["loft_faces"]=count;
  log["free_edges"]=sew.NbFreeEdges();return s;
 }
};
}
Shape sections(const Mesh&m,const Opt&o,J&log){
 if(!m.open&&(m.t.size()+4<2*m.p.size()||m.t.size()>2*m.p.size()+24))return {};
 vector<V> axes{V::UnitX(),V::UnitY(),V::UnitZ()};
 Ids order(m.t.size());iota(order.begin(),order.end(),0);
 partial_sort(order.begin(),order.begin()+min<size_t>(96,order.size()),order.end(),[&](int i,int j){return m.area[i]>m.area[j];});
 // A fan triangulation can make every lid triangle smaller than a side
 // triangle. Rank parallel supports by their accumulated area as well.
 {
  struct Support{V sum=V::Zero();double area=0;};
  map<Tri,Support> groups;
  for(int i=0;i<int(m.t.size());i++){
   V n=m.n[i];int major=0;n.cwiseAbs().maxCoeff(&major);if(n[major]<0)n=-n;
   Tri bin;for(int k=0;k<3;k++)bin[k]=int(round(n[k]*5000));
   auto&g=groups[bin];g.sum+=m.area[i]*n;g.area+=m.area[i];
   if(groups.size()>8192)break;
  }
  vector<Support> ranked;
  if(groups.size()<=8192)for(auto&[k,g]:groups)ranked.push_back(g);
  sort(ranked.begin(),ranked.end(),[](auto&u,auto&v){return u.area>v.area;});
  for(int i=0;i<min(3,int(ranked.size()));++i){
   V n=ranked[i].sum.normalized();
   if(none_of(axes.begin(),axes.end(),[&](V p){return p.cross(n).norm()<1.e-7;}))axes.push_back(n);
  }
 }
 for(int i=0;i<min(96,int(order.size()));i++){
  V n=m.n[order[i]];
  if(none_of(axes.begin(),axes.end(),[&](V p){return p.cross(n).norm()<2e-4;})){
   V normal=V::Zero();
   for(int k=0;k<int(m.t.size());k++)if(m.n[k].cross(n).norm()<2.e-4)
     normal+=copysign(m.area[k],n.dot(m.n[k]))*m.n[k];
   axes.push_back(normal.normalized());
  }
  if(axes.size()>=13)break;
 }
 // Retain the original fine layout whenever it succeeds. Only widen
 // the skin budget after trying every plausible section direction.
 for(bool relax:{false,true}){
 Opt trial=o;trial.broad=relax;
 Sections extractor(m,trial);
 for(auto axis:axes)try{
  J entry=J::object();auto sh=extractor.run(axis,entry);
  if(!sh.IsNull()){log=entry;if(relax)log["relaxed_loft"]=true;return sh;}
 }catch(const Standard_Failure&){}
 }
 return {};
}

Shape loftGrid(const Seg&g,const Region&z,const Opt&o,J&log){
 if(z.loops.size()!=1)return {};
 auto&mesh=g.m;auto ids=g.points(z.faces);
 for(int axis=0;axis<3;axis++){
  int u=(axis+1)%3,v=(axis+2)%3;map<double,int> xs,ys;
  for(int i:ids){xs[mesh.p[i][u]]=0;ys[mesh.p[i][v]]=0;}
  if(min(xs.size(),ys.size())<4||xs.size()*ys.size()!=ids.size()||z.faces.size()!=2*(xs.size()-1)*(ys.size()-1))continue;
  vector<Profile> rows(ys.size());int n=0;
  for(auto&[t,index]:ys){index=n;rows[n++].t=(t-ys.begin()->first)/(ys.rbegin()->first-ys.begin()->first);}
  for(int i:ids)rows[ys[mesh.p[i][v]]].p.push_back(mesh.p[i]);
  bool good=true;
  for(auto&r:rows){
   sort(r.p.begin(),r.p.end(),[&](V a,V b){return a[u]<b[u];});
   if(r.p.size()!=xs.size()){good=false;break;}
   for(auto&p:r.p)r.u.push_back((p[u]-xs.begin()->first)/(xs.rbegin()->first-xs.begin()->first));
   for(int i=1;i<int(r.u.size());i++)if(r.u[i]<=r.u[i-1])good=false;
  }
  if(!good)continue;
  for(int n:{5,8,12,18,26,38,55,80}){
   int nu=min(n,int(xs.size())),nv=min(n,int(ys.size()));
   auto s=loft(rows,nu,nv,false);if(s.IsNull())continue;
   double worst=0;
   for(auto&r:rows)for(int i=0;i<int(r.p.size());i++)worst=max(worst,(vec(s->Value(r.u[i],r.t))-r.p[i]).norm());
   if(worst>(o.broad?.04:.008))continue;
   auto f=BRepBuilderAPI_MakeFace(s,1.e-7).Face();
   if(!BRepCheck_Analyzer(f).IsValid())continue;
   log["loft_faces"]=log.value("loft_faces",0)+1;
   log["surfaces"].push_back({{"kind","grid_loft"},{"profiles",rows.size()},{"controls",{nu,nv}},{"fit_max_mm",worst}});
   return f;
  }
 }
 return {};
}
