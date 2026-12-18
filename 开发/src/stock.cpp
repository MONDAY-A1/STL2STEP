#include "core.hpp"
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRep_Tool.hxx>
#include <TopExp.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <gp_Ax2.hxx>
namespace {
// A round-bottom offset of a planar floor.  Infer the two end centres
// independently before enforcing equal radii, parallel walls and tangency.
Shape pocket(const Mesh&m,const Ids&q,V n,double depth,double tol){
 int a=0,b=0;double longest=0;
 for(size_t i=0;i<q.size();i++){
  V x=m.p[q[i]],y=m.p[q[(i+1)%q.size()]];
  if((x-y).norm()>longest){longest=(x-y).norm();a=q[i];b=q[(i+1)%q.size()];}
 }
 V u=(m.p[b]-m.p[a]).normalized(),v=n.cross(u).normalized();
 V o=(m.p[a]+m.p[b])/2;
 double xmin=0,xmax=0,ymin=0,ymax=0;
 for(int i:q){V x=m.p[i]-o;xmin=min(xmin,x.dot(u));xmax=max(xmax,x.dot(u));ymin=min(ymin,x.dot(v));ymax=max(ymax,x.dot(v));}
 bool open=false;int k=0;v.cwiseAbs().maxCoeff(&k);
 if(abs(v[k])>.999999){
  auto edge=[&](double y){double t=(o+y*v)[k];return min(abs(t-m.lo[k]),abs(t-m.hi[k]))<tol;};
  if(edge(ymin)||edge(ymax)){
   open=true;if(edge(ymin)){v=-v;double t=ymin;ymin=-ymax;ymax=-t;}
  }
 }
 Ids L,R;
 for(int i:q){V x=m.p[i]-o;if(open&&abs(x.dot(v)-ymax)<tol)continue;(x.dot(u)<0?L:R).push_back(i);}
 auto l=circle(m,L,n,tol),r=circle(m,R,n,tol);
 if(!l||!r||abs(l->r-r->r)>tol||abs((l->c-r->c).dot(v))>tol)return {};
 double rad=(l->r+r->r)/2+depth,w=(r->c-l->c).dot(u);
 if(w<=tol)return {};
 V c=(l->c+r->c)/2-u*w/2;
 auto p=[&](double x,double y){return pt(c+x*u+y*v);};
 BRepBuilderAPI_MakeWire wire;
 auto line=[&](gp_Pnt x,gp_Pnt y){wire.Add(BRepBuilderAPI_MakeEdge(x,y).Edge());};
 auto arc=[&](gp_Pnt x,gp_Pnt y,gp_Pnt z){wire.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(x,y,z).Value()).Edge());};
 double d=rad/sqrt(2.);
 line(p(0,-rad),p(w,-rad));
 if(open){
  double h=ymax-(c-o).dot(v)+rad+1;
  arc(p(w,-rad),p(w+d,-d),p(w+rad,0));line(p(w+rad,0),p(w+rad,h));
  line(p(w+rad,h),p(-rad,h));line(p(-rad,h),p(-rad,0));arc(p(-rad,0),p(-d,-d),p(0,-rad));
 }else{
  arc(p(w,-rad),p(w+rad,0),p(w,rad));line(p(w,rad),p(0,rad));arc(p(0,rad),p(-rad,0),p(0,-rad));
 }
 if(!wire.IsDone())return {};
 Shape body=BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire.Wire()).Face(),gp_Vec(dir(n))*(depth+1)).Shape();
 BRepFilletAPI_MakeFillet fil(body);
 for(TopExp_Explorer it(body,TopAbs_EDGE);it.More();it.Next()){
  auto e=TopoDS::Edge(it.Current());BRepAdaptor_Curve cr(e);
  V x=vec(cr.Value(cr.FirstParameter())),y=vec(cr.Value(cr.LastParameter()));
  if(abs((x-c).dot(n))>tol||abs((y-c).dot(n))>tol||abs((x-c).dot(v)+rad)>tol||abs((y-c).dot(v)+rad)>tol)continue;
  fil.Add(depth,e);break;
 }
 if(!fil.NbContours())return {};
 fil.Build();if(!fil.IsDone())return {};return fil.Shape();
}
Shape cut(Shape a,Shape b){
 BRepAlgoAPI_Cut c(a,b);if(!c.IsDone())throw runtime_error("Intersection failed");return c.Shape();
}
}
Shape stock(const Seg&g,const Opt&o,J&log){
 auto&m=g.m;double tol=max(m.eps*2,min(.002,o.tol*.25));vector<Ring> drills;int mask=0;
 struct Floor{Ids q;V n;double depth;};vector<Floor> floors;
 for(auto&z:g.r)if(z.flat){
  V n=m.n[z.seed];int k=0;n.cwiseAbs().maxCoeff(&k);if(abs(n[k])<.999999)return {};
  n=V::Unit(k)*(n[k]>0?1:-1);
  double depth=abs((n[k]>0?m.hi[k]:m.lo[k])-m.p[m.t[z.seed][0]][k]);
  if(depth<tol){
   mask|=1<<(2*k+(n[k]>0));
   for(auto&q:z.loops){
    auto fit=circle(m,q,n,tol);if(!fit||q.size()<12)continue;
    V s=V::Zero();for(size_t j=0;j<q.size();j++)s+=(m.p[q[j]]-fit->c).cross(m.p[q[(j+1)%q.size()]]-fit->c);
    if(s.dot(n)<-5.5*fit->r*fit->r)drills.push_back(*fit);
   }
  }else if(z.loops.size()==1&&z.loops[0].size()>=10)floors.push_back({z.loops[0],n,depth});
  else return {};
 }
 if(mask!=63||(floors.empty()&&drills.empty())||drills.size()>256)return {};
 Shape result=BRepPrimAPI_MakeBox(pt(m.lo),pt(m.hi)).Shape();int holes=0;
 for(auto&f:floors){
  Shape tool=pocket(m,f.q,f.n,f.depth,tol);if(tool.IsNull())return {};result=cut(result,tool);
 }
 vector<Ring> done;
 for(auto ring:drills){
  V ax=-ring.ax;bool duplicate=false;
  for(auto&d:done)if(d.ax.dot(ax)>.999999&&abs(d.r-ring.r)<tol&&(d.c-ring.c).cross(ax).norm()<tol)duplicate=true;
  if(duplicate)continue;
  vector<double> levels,tips;
  for(auto&x:m.p){V p=x-ring.c;double h=p.dot(ax);if(h<tol)continue;
   double r=p.cross(ax).norm();if(abs(r-ring.r)<tol)levels.push_back(h);if(r<tol)tips.push_back(h);
  }
  sort(levels.begin(),levels.end());double H=0;
  for(size_t i=0,j=0;i<levels.size();i++){
   while(levels[i]-levels[j]>tol)j++;
   if(i-j>=7){H=levels[i];break;}
  }
  if(H<=tol)return {};
  int k;ax.cwiseAbs().maxCoeff(&k);bool through=abs(H-(m.hi[k]-m.lo[k]))<tol;
  if(through)done.push_back(ring);Shape cyl=BRepPrimAPI_MakeCylinder(gp_Ax2(pt(ring.c-ax),dir(ax)),ring.r,H+1+(through?1:0)).Shape();
  result=cut(result,cyl);++holes;
  if(!through)for(double tip:tips)if(tip>H+tol&&tip-H<ring.r*3){
   result=cut(result,BRepPrimAPI_MakeCone(gp_Ax2(pt(ring.c+ax*H),dir(ax)),ring.r,0,tip-H).Shape());break;
  }
 }
 if(!validSolid(result))return {};
 auto eval=compare(m,triangulate(result,o.tol),30000);
 log["stock_vertex_max_mm"]=eval.vertices.mx;log["worst"]=xyz(eval.vertices.at);log["reverse"]=eval.reverse.mx;
 if(eval.vertices.mx>max(.005,o.tol)||eval.reverse.mx>max(.08,o.tol*3))return {};
 log["strategy"]="analytic_stock";log["rounded_pockets"]=floors.size();log["drills"]=holes;
 return result;
}
