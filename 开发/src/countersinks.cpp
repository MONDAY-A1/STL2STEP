#include "domains.hpp"
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopoDS_Edge.hxx>
#include <BRep_Tool.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Pln.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Ax1.hxx>

// Recover through countersinks before flat strips on a densely tessellated cone
// have a chance to take ownership of its triangles. No world axes are assumed.
namespace {
struct Band {
 Ids faces,large,small;
 Ring start,end;
 int id=-1;
};
struct Hole {
 int cone,bore;
 V p,axis;
 double outer,inner,depth,length,error;
};
struct Search {
 const Seg& g;
 const Mesh& m;
 double tol;
 Ids component;
 vector<Band> bands;
 vector<Hole> holes;
 Search(const Seg& seg,const Opt& opt):g(seg),m(seg.m),
  tol(min(opt.tol*.1,clamp(m.eps*5,2.e-6,.0005))),component(m.t.size(),-1){}
 bool full(const Ids&loop,const Ring&r)const{
  double angle=0;
  for(size_t j=0;j<loop.size();j++){
   V p=m.p[loop[j]]-r.c,q=m.p[loop[(j+1)%loop.size()]]-r.c;
   double a=atan2(r.ax.dot(p.cross(q)),p.dot(q));
   if(abs(a)>.55||a*angle<0)return false;
   angle+=a;
  }
  return abs(abs(angle)-2*pi)<1e-5;
 }
 int across(const Ids&q)const{
  int adj=-1;
  for(size_t i=0;i<q.size();i++){
   auto it=g.owner.find({q[(i+1)%q.size()],q[i]});
   if(it==g.owner.end())return -1;
   int k=component[it->second];
   if(adj>=0&&k!=adj)return -1;
   adj=k;
  }
  return adj;
 }
 bool planarRim(const Ids&q,V outward)const{
  for(size_t i=0;i<q.size();i++){
   auto it=g.owner.find({q[(i+1)%q.size()],q[i]});
   if(it==g.owner.end()||m.n[it->second].dot(outward)<.99999)return false;
  }
  return true;
 }
 void scan(){
  // Only connected bands with two complete circular borders can qualify.
  // A profile must also pass the interior and orientation tests below.
  int count=0;
  for(int seed=0;seed<int(m.t.size());++seed)if(component[seed]<0){
   Ids q{seed};int id=count++;component[seed]=id;
   for(size_t i=0;i<q.size();i++)for(int v:m.adj[q[i]])
    if(v>=0&&component[v]<0&&m.n[v].dot(m.n[q[i]])>.94){
     component[v]=id;q.push_back(v);
    }
   if(q.size()<24||q.size()==m.t.size())continue;
   auto loops=g.loops(q);
   if(loops.size()!=2||min(loops[0].size(),loops[1].size())<12)continue;
   auto a=circle(m,loops[0],tol),b=circle(m,loops[1],tol);
   if(!a||!b||!full(loops[0],*a)||!full(loops[1],*b))continue;
   if(a->r<b->r){swap(a,b);swap(loops[0],loops[1]);}
   V span=b->c-a->c;
   if(span.norm()<tol*20||span.cross(a->ax).norm()>tol||span.cross(b->ax).norm()>tol)continue;
   bands.push_back({move(q),move(loops[0]),move(loops[1]),*a,*b,id});
  }
 }
 bool profile(const Band&b,Hole&h,bool cone)const{
  double slope=cone?(h.inner-h.outer)/h.depth:0;
  for(int i:b.faces){
   V sum=V::Zero();
   for(int v:m.t[i]){
    V d=m.p[v]-h.p;double z=d.dot(h.axis);
    if(z<(cone?0:h.depth)-tol||z>(cone?h.depth:h.length)+tol)return false;
    double err=abs(d.cross(h.axis).norm()-(cone?h.outer+slope*z:h.inner));
    if(err>tol)return false;
    h.error=max(h.error,err);sum+=d;
   }
   V n=(sum-h.axis*sum.dot(h.axis)).normalized()-slope*h.axis;
   if(n.normalized().dot(m.n[i])>-.94)return false;
  }
  return true;
 }
 void match(){
  map<int,int> byId;set<int> taken;
  for(int k=0;k<int(bands.size());k++)byId[bands[k].id]=k;
  for(int i=0;i<int(bands.size());i++){
   auto&c=bands[i];
   if(c.start.r-c.end.r<20*tol)continue;
   auto adj=byId.find(across(c.small));if(adj==byId.end())continue;
   int j=adj->second;auto&b=bands[j];
   if(taken.count(j)||abs(b.start.r-b.end.r)>tol)continue;
   if(across(b.small)==c.id){swap(b.small,b.large);swap(b.start,b.end);}
   if(across(b.large)!=c.id||b.large.size()!=c.small.size())continue;
   V axis=-c.start.ax;
   if(axis.dot(c.end.c-c.start.c)<0)axis=-axis;
   double depth=(c.end.c-c.start.c).dot(axis),len=(b.end.c-c.start.c).dot(axis);
   if(depth<=20*tol||len-depth<=20*tol||!planarRim(c.large,-axis)||!planarRim(b.small,axis))continue;
   if((b.end.c-c.start.c).cross(axis).norm()>tol||abs(c.end.r-b.end.r)>tol)continue;
   Hole h{i,j,c.start.c,axis,c.start.r,(c.end.r+b.end.r)*.5,depth,len,0};
   if(!profile(c,h,true)||!profile(b,h,false))continue;
   holes.push_back(h);taken.insert(j);
  }
 }
 Mesh capped()const{
  Mesh part;part.p=m.p;vector<bool> drop(m.t.size());
  for(auto&h:holes)for(int k:{h.cone,h.bore})for(int f:bands[k].faces)drop[f]=true;
  for(size_t i=0;i<drop.size();i++)if(!drop[i])part.t.push_back(m.t[i]);
  auto cap=[&](const Ids&q,V center){
   int v=part.p.size();part.p.push_back(center);
   for(size_t i=0;i<q.size();i++)part.t.push_back({q[i],q[(i+1)%q.size()],v});
  };
  for(auto&h:holes){
   cap(bands[h.cone].large,h.p);
   cap(bands[h.bore].small,bands[h.bore].end.c);
  }
  part.init();return part;
 }
 // The STL ring and its surrounding plane are fitted from different samples.
 // A minute axis mismatch turns the exact circle into a trimmed ellipse at cut.
 // Use the actual support plane after checking that every triangle still fits.
 bool align(const Shape&base,Hole&h)const{
  for(TopExp_Explorer it(base,TopAbs_FACE);it.More();it.Next()){
   auto face=TopoDS::Face(it.Current());BRepAdaptor_Surface surf(face);
   if(surf.GetType()!=GeomAbs_Plane)continue;
   auto plane=surf.Plane();auto normal=plane.Axis().Direction();
   V axis(normal.X(),normal.Y(),normal.Z());if(axis.dot(h.axis)<0)axis=-axis;
   if(plane.Distance(pt(h.p))>tol||axis.cross(h.axis).norm()*max(h.outer,h.length)>tol)continue;
   V p=h.p+axis*axis.dot(vec(plane.Location())-h.p);
   if(BRepClass_FaceClassifier(face,pt(p),tol).State()!=TopAbs_IN)continue;
   Hole test=h;test.p=p;test.axis=axis;test.error=0;
   test.depth=(bands[h.cone].end.c-p).dot(axis);
   test.length=(bands[h.bore].end.c-p).dot(axis);
   if(!profile(bands[h.cone],test,true)||!profile(bands[h.bore],test,false))continue;
   h=test;return true;
  }
  return false;
 }
 Shape tool(const Hole&h)const{
  V e=h.axis.unitOrthogonal();
  double pad=min(h.length*.01,max(tol*4,.0001));
  // Extend the cone along its own generatrix, never the nominal mouth radius.
  BRepBuilderAPI_MakePolygon wire;
  auto add=[&](double z,double r){wire.Add(pt(h.p+z*h.axis+r*e));};
  add(-pad,0);add(-pad,h.outer+pad*(h.outer-h.inner)/h.depth);
  add(h.depth,h.inner);add(h.length+pad,h.inner);add(h.length+pad,0);wire.Close();
  auto face=BRepBuilderAPI_MakeFace(wire.Wire()).Face();
  return BRepPrimAPI_MakeRevol(face,gp_Ax1(pt(h.p),dir(h.axis))).Shape();
 }
};
int count(const Shape&s,GeomAbs_SurfaceType type){
 int n=0;
 for(TopExp_Explorer it(s,TopAbs_FACE);it.More();it.Next())
  if(BRepAdaptor_Surface(TopoDS::Face(it.Current())).GetType()==type)++n;
 return n;
}
}
Shape countersinks(const Seg&g,const Opt&o,J&log){
 Search a(g,o);a.scan();a.match();if(a.holes.empty()||a.holes.size()>128)return {};
 Mesh stock=a.capped();if(stock.nonman||stock.open)return {};
 Seg support(stock);Opt strict=o;strict.keepSurfaces=false;
 J info=J::object();auto base=domains::reconstruct(support,strict,info);
 if(!validSolid(base))return {};
 progress(64,"countersinks");
 BRepAlgoAPI_Cut op;TopTools_ListOfShape bodies,tools;bodies.Append(base);
 J profiles=J::array();
 for(auto&h:a.holes){
  if(!a.align(base,h))return {};
  auto tool=a.tool(h);if(!validSolid(tool))return {};tools.Append(tool);
  profiles.push_back({{"mouth_center_mm",xyz(h.p)},{"axis",xyz(h.axis)},
   {"mouth_radius_mm",h.outer},{"bore_radius_mm",h.inner},{"depth_mm",h.depth},
   {"length_mm",h.length},{"included_angle_deg",360/pi*atan((h.outer-h.inner)/h.depth)},
   {"max_radial_residual_mm",h.error}});
 }
 op.SetArguments(bodies);op.SetTools(tools);op.SetNonDestructive(true);op.Build();
 if(!op.IsDone()||op.HasErrors())return {};
 auto shape=op.Shape();if(!validSolid(shape))return {};
 int n=int(a.holes.size());
 for(auto k:{GeomAbs_Cone,GeomAbs_Cylinder})if(count(shape,k)-count(base,k)!=n)return {};
 // Reject any unintended change to disconnected material or adjacent features.
 TopExp_Explorer it(shape,TopAbs_SOLID);if(!it.More())return {};it.Next();if(it.More())return {};
 auto d=compare(g.m,triangulate(shape,o.tol*.25),40000);
 if(d.vertices.mx>o.tol||max(d.forward.mx,d.reverse.mx)>o.tol)return {};
 info["strategy"]="countersunk_sheet";info["countersinks"]=profiles;
 log=move(info);return shape;
}

// Validate each feature against the *imported* B-Rep. A group of partial
// conical patches with the same aggregate area must not pass this test.
void verifyCountersinks(const Shape&shape,J&parts,double tol){
 size_t expected=0;
 for(auto&p:parts)if(p.contains("countersinks"))expected+=p["countersinks"].size();
 if(!expected)return;
 TopTools_IndexedDataMapOfShapeListOfShape owners;
 TopExp::MapShapesAndAncestors(shape,TopAbs_EDGE,TopAbs_FACE,owners);
 struct Rim{V center;double r;GeomAbs_SurfaceType neighbor;};
 struct Check{Rim mouth,shoulder;double angle;bool used=false;};
 vector<Check> found;
 for(TopExp_Explorer it(shape,TopAbs_FACE);it.More();it.Next()){
  auto face=TopoDS::Face(it.Current());BRepAdaptor_Surface s(face);
  if(s.GetType()!=GeomAbs_Cone||abs(s.LastUParameter()-s.FirstUParameter()-2*pi)>1e-6)continue;
  vector<Rim> rims;
  for(TopExp_Explorer edge(face,TopAbs_EDGE);edge.More();edge.Next()){
   auto e=TopoDS::Edge(edge.Current());
   if(BRep_Tool::Degenerated(e))continue;
   BRepAdaptor_Curve curve(e);
   if(curve.GetType()!=GeomAbs_Circle||abs(curve.LastParameter()-curve.FirstParameter()-2*pi)>1e-6)continue;
   const auto&adj=owners.FindFromKey(e);if(adj.Extent()!=2)continue;
   for(auto&other:adj)if(!other.IsSame(face)){
    auto circle=curve.Circle();
    rims.push_back({vec(circle.Location()),circle.Radius(),BRepAdaptor_Surface(TopoDS::Face(other)).GetType()});
   }
  }
  if(rims.size()!=2)continue;
  if(rims[0].r<rims[1].r)swap(rims[0],rims[1]);
  if(rims[0].neighbor!=GeomAbs_Plane||rims[1].neighbor!=GeomAbs_Cylinder)continue;
  found.push_back({rims[0],rims[1],abs(s.Cone().SemiAngle())*360/pi});
 }
 for(auto&p:parts)if(p.contains("countersinks"))for(auto&h:p.at("countersinks")){
  auto read=[](const J&a){return V(a.at(0).get<double>(),a.at(1).get<double>(),a.at(2).get<double>());};
  V center=read(h.at("mouth_center_mm")),axis=read(h.at("axis"));
  double depth=h.at("depth_mm"),outer=h.at("mouth_radius_mm"),inner=h.at("bore_radius_mm");
  for(auto&c:found)if(!c.used){
   double delta=max({(center-c.mouth.center).norm(),(center+depth*axis-c.shoulder.center).norm(),
                     abs(outer-c.mouth.r),abs(inner-c.shoulder.r)});
   if(delta>tol||abs(c.angle-h.at("included_angle_deg").get<double>())>.001)continue;
   c.used=true;h["step_readback"]={{"full_cone",true},{"circular_boundaries",2},
    {"plane_and_cylinder_adjacent",true},{"mouth_diameter_mm",2*c.mouth.r},
    {"bore_diameter_mm",2*c.shoulder.r},{"depth_mm",(c.shoulder.center-c.mouth.center).norm()},
    {"included_angle_deg",c.angle},{"max_ring_delta_mm",delta}};
   break;
  }
  if(!h.contains("step_readback"))throw runtime_error("Countersink lost a complete cone or circular boundary in STEP");
 }
}
