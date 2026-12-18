#include "atlas.hpp"
#include "quality.hpp"
#include "roundtrip.hpp"
#include <future>
#include <atomic>
#include "consolidate.hpp"
#include <gp_Circ.hxx>
#include "chart.hpp"
#include <BRep_Builder.hxx>
#include <BRepLib.hxx>
#include <BRep_Tool.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepCheck_Result.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <TopExp_Explorer.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Geom_Line.hxx>
#include <Geom_Circle.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom2d_Line.hxx>
#include <BRepTools.hxx>
namespace domains{
namespace {
struct Trace{
 Ids verts;
 int left,right;
 TopoDS_Edge edge;
 Handle(Geom_Curve) curve;
 double first=0,last=0;
};
struct Stitch{
 const Seg&g;const Mesh&m;const Opt&o;vector<Chart>&cs;
 Ids owner;vector<Trace>edges;
 vector<vector<Ids>> outlines;
 vector<TopoDS_Vertex> vert;
 vector<TopoDS_Face> fs;
 map<Edge,int> uses;
 BRep_Builder b;
 double worst=0;int lineCount=0,arcCount=0;
 Stitch(const Seg&sg,const Opt&opt,vector<Chart>&charts):g(sg),m(sg.m),o(opt),cs(charts),owner(m.t.size(),-1),outlines(cs.size()),vert(m.p.size()),fs(cs.size()){
  for(int i=0;i<int(cs.size());i++)for(int t:cs[i].faces)owner[t]=i;
 }
 int other(int a,int b){
  auto it=g.owner.find({b,a});return it==g.owner.end()?-1:owner[it->second];
 }
 void outline(){
  set<int> split;
  for(auto&c:cs)if(c.apex>=0)split.insert(c.apex);
  for(auto&c:cs)for(auto&q:c.loops){
   int n=q.size();
   for(int i=0;i<n;i++){
    int a=q[(i+n-1)%n],v=q[i],e=q[(i+1)%n];
    if(other(a,v)!=other(v,e)||(m.p[v]-m.p[a]).normalized().dot((m.p[e]-m.p[v]).normalized())<.94)split.insert(v);
   }
  }
  for(auto&c:cs)for(auto&q:c.loops){
   int n=q.size(),k=0,start=0;
   for(int i=0;i<n;i++)if(split.count(q[i])){k++;start=i;}
   if(!k){start=min_element(q.begin(),q.end())-q.begin();split.insert(q[start]);}
   if(k<2)split.insert(q[(start+n/2)%n]);
  }
  for(int h=0;h<int(cs.size());h++)for(auto&q:cs[h].loops){
   int n=q.size(),start=0;while(start<n&&!split.count(q[start]))start++;
   if(start==n)throw runtime_error("Unbounded contour");
   Ids path;
   for(int i=start;i<start+n;){
    Ids ids{q[i%n]};do{ids.push_back(q[(++i)%n]);}while(!split.count(ids.back()));
    int a=ids[0],v=ids[1],adj=other(a,v);auto found=uses.find({v,a});
    if(found!=uses.end()){
     int k=found->second;auto&z=edges[k];
     if(z.verts.size()!=ids.size()||!equal(ids.begin(),ids.end(),z.verts.rbegin()))throw runtime_error("Inconsistent boundary pair");
     path.push_back(-k-1);
    }else{
     int k=edges.size();for(int j=1;j<int(ids.size());j++)uses[{ids[j-1],ids[j]}]=k;
     edges.push_back({ids,h,adj});path.push_back(k+1);
    }
   }
   outlines[h].push_back(path);
  }
 }
 V project(V p,int h,int k,double cap)const{
  V start=p;
  for(int i=0;i<5;i++){
   const auto&x=cs[h];V u=x.normal(p);double a=u.dot(x.pos(x.uv(p))-p);
   V upd=u*a;
   if(k>=0){
    const auto&y=cs[k];V v=y.normal(p);double d=v.dot(y.pos(y.uv(p))-p),c=u.dot(v);
    if(abs(c)<.993)upd=((a-d*c)*u+(d-a*c)*v)/(1-c*c);
    else upd=(upd+d*v)*.5;
   }
   if((p+upd-start).norm()>cap)break;p+=upd;if(upd.norm()<1e-10)break;
  }
  return p;
 }
 double residual(V p,const Trace&e)const{
  double v=0;for(int k:{e.left,e.right})if(k>=0&&cs[k].f.k!=FREE)v=max(v,abs(cs[k].f.distance(p)));return v;
 }
 void curve(Trace&e){
  auto&q=e.verts;int n=q.size();V a=m.p[q.front()],z=m.p[q.back()];
  V d=z-a;double L=d.norm();if(L<1e-9)throw runtime_error("Zero length coedge");
  double tol=max(2*m.eps,min(.0001,o.tol*.01));
  double dev=0;for(int i:q)dev=max(dev,(m.p[i]-a).cross(d).norm()/L);
  if(dev<tol&&residual((a+z)/2,e)<tol*3){
   e.curve=new Geom_Line(pt(a),dir(d));e.last=L;lineCount++;return;
  }
  // Retain circles as analytic STEP edges whenever the end planes and
  // section samples support the same arc (also recovers sparse two-point arcs).
  V mid=(a+z)*.5;
  bool arc=false;
  if(n>=3){mid=m.p[q[n/2]];arc=true;}
  else for(int h:{e.left,e.right})if(h>=0){
   auto&f=cs[h].f;
   if((f.k==CY||f.k==CO||f.k==TO)&&abs(d.dot(f.a))<tol){
    V base=f.c+f.a.dot(a-f.c)*f.a;
    if((mid-base).norm()<tol)continue;
    mid=base+(mid-base).normalized()*(a-base).norm();arc=true;break;
   }
  }
  if(arc&&(mid-a).cross(d).norm()>L*tol*.05){
   try{
    auto c=GC_MakeArcOfCircle(pt(a),pt(mid),pt(z)).Value();
    auto circ=Handle(Geom_Circle)::DownCast(c->BasisCurve());
    auto now=circ->Circ();double er=0;
    for(int v:q)er=max(er,now.Distance(pt(m.p[v])));
    for(int j=1;j<8;j++)er=max(er,residual(vec(c->Value(c->FirstParameter()+(c->LastParameter()-c->FirstParameter())*j/8.)),e));
    double length=0;for(int j=1;j<n;j++)length+=(m.p[q[j]]-m.p[q[j-1]]).norm();
    if(er<tol*3&&now.Radius()*(c->LastParameter()-c->FirstParameter())<length*1.05){
     e.curve=circ;e.first=c->FirstParameter();e.last=c->LastParameter();arcCount++;return;
    }
   }catch(const Standard_Failure&){}
  }
  vector<V> samples{a};
  for(int i=1;i<n;i++){
   V x=m.p[q[i-1]],y=m.p[q[i]],d=y-x;double len=d.norm();
   V ta=d,tb=d;
   if(i>1)ta=(d.normalized()+(x-m.p[q[i-2]]).normalized()).normalized()*len;
   if(i+1<n)tb=(d.normalized()+(m.p[q[i+1]]-y).normalized()).normalized()*len;
   for(int j=1;j<=4;j++){
    double t=j*.25;V p=x+t*d;
    if(i>1&&i+1<n)p+=t*(1-t)*((1-t)*(ta-d)-t*(tb-d));
    if(j<4&&cs[e.left].f.k!=FREE&&e.right>=0&&cs[e.right].f.k!=FREE)p=project(p,e.left,e.right,len*.15);
    else if(j<4)for(int k:{e.left,e.right})if(k>=0&&cs[k].f.k!=FREE){p=cs[k].pos(cs[k].uv(p));break;}
    samples.push_back(p);
   }
  }
  int count=samples.size();
  Handle(TColgp_HArray1OfPnt) values=new TColgp_HArray1OfPnt(1,count);
  Handle(TColStd_HArray1OfReal) times=new TColStd_HArray1OfReal(1,count);
  double t=0;
  for(int i=0;i<count;i++){if(i)t+=(samples[i]-samples[i-1]).norm();values->SetValue(i+1,pt(samples[i]));times->SetValue(i+1,t);}
  GeomAPI_Interpolate fit(values,times,false,1e-10);fit.Perform();if(!fit.IsDone())throw runtime_error("Cannot interpolate boundary");
  e.curve=fit.Curve();e.last=t;
 }
 // Refit the graph patches with shared coedges as additional interpolation
 // constraints. Interior samples and the neighbourhood stay in the fit.
 void refit(){
  vector<vector<V>> anchors(cs.size());
  for(auto&e:edges){
   for(int h:{e.left,e.right})if(h>=0&&cs[h].f.k==FREE){
    int amount=8*(e.verts.size()-1);
    for(int i=1;i<amount;i++)anchors[h].push_back(vec(e.curve->Value(e.first+(e.last-e.first)*i/amount)));
   }
  }
  atomic<int> next{0};
  auto worker=[&](){
  Mesh local;local.p=m.p;local.t=m.t;
  for(int i=next++;i<int(cs.size());i=next++)if(!anchors[i].empty()){
   auto&c=cs[i];auto pts=g.points(c.faces);Ids boundary;for(auto&q:c.loops)boundary.insert(boundary.end(),q.begin(),q.end());
   for(auto&p:anchors[i]){boundary.push_back(local.p.size());local.p.push_back(p);}
   double er=0;auto surf=graphChart(local,pts,boundary,c.f.c,c.x,c.y,(o.broad?.0025:.0017),er,&c.faces);
   if(!surf.IsNull()&&er<(o.broad?.045:.013)){c.surf=surf;c.residual=er;}
   local.p.resize(m.p.size());
  }
  };
  if(m.t.size()>=15000&&m.t.size()<=600000&&cs.size()>12){
   auto a=async(launch::async,worker);auto b2=async(launch::async,worker);
   worker();a.get();b2.get();
  }else worker();
 }
 void parameter(Trace&e,int h){
  auto&c=cs[h];
  auto uv=[&](double t){UV v=c.uv(vec(e.curve->Value(t)));
   if(e.verts.front()==c.apex)v.x()=c.uv(m.p[e.verts.back()]).x();
   if(e.verts.back()==c.apex)v.x()=c.uv(m.p[e.verts.front()]).x();
   return v;};
  int n=clamp(int(e.verts.size()-1)*6,10,600);
  Handle(TColgp_HArray1OfPnt2d) values=new TColgp_HArray1OfPnt2d(1,n+1);
  Handle(TColStd_HArray1OfReal) times=new TColStd_HArray1OfReal(1,n+1);
  for(int i=0;i<=n;i++){
   double t=e.first+(e.last-e.first)*i/n;UV p=uv(t);
   times->SetValue(i+1,t);values->SetValue(i+1,gp_Pnt2d(p.x(),p.y()));
  }
  // The parameter trace of a line on a plane or a circular section
  // on a cylinder is affine. Avoid cubic interpolation for exact traces.
  Handle(Geom2d_Curve) pc;
  UV a=uv(e.first),z=uv(e.last);
  bool linear=(z-a).norm()>1.e-10;
  for(int i=1;i<n&&linear;i++){
   auto p=values->Value(i+1);
   linear=(UV(p.X(),p.Y())-(a+(z-a)*(double(i)/n))).norm()<1.e-11;
  }
  if(linear){
   TColgp_Array1OfPnt2d points(1,2);points(1)=values->Value(1);points(2)=values->Value(n+1);
   TColStd_Array1OfReal times2(1,2);times2(1)=e.first;times2(2)=e.last;
   TColStd_Array1OfInteger mult(1,2);mult(1)=mult(2)=2;
   pc=new Geom2d_BSplineCurve(points,times2,mult,1);
  }else{
   Geom2dAPI_Interpolate fit(values,times,false,1e-12);fit.Perform();
   if(!fit.IsDone())throw runtime_error("UV interpolation failed");pc=fit.Curve();
  }
  double err=0;
  for(int i=0;i<=n*3;i++){
   double t=e.first+(e.last-e.first)*i/(n*3);auto p=pc->Value(t);
   err=max(err,c.surf->Value(p.X(),p.Y()).Distance(e.curve->Value(t)));
  }
  worst=max(worst,err);double tolerance=max(1e-7,err*1.2+1e-7);
  b.UpdateEdge(e.edge,pc,fs[h],tolerance);
  for(int v:{e.verts.front(),e.verts.back()})b.UpdateVertex(vert[v],tolerance);
 }
 // A bad shell is never handed to the writer. Keep only complete, independently
 // valid trimmed faces. No triangle padding and no enlargement of tolerances.
 Shape checkedFaces(J&log)const{
  vector<Shape> kept;Ids omitted;
  for(size_t i=0;i<fs.size();i++){
   try{
    if(!fs[i].IsNull()&&TopExp_Explorer(fs[i],TopAbs_WIRE).More()&&
       BRepCheck_Analyzer(fs[i]).IsValid()){
     kept.push_back(fs[i]);continue;
    }
   }catch(const Standard_Failure&){}
   omitted.push_back(int(i));
  }
  if(kept.empty())return {};
  auto candidate=combine(kept);
  if(!BRepCheck_Analyzer(candidate).IsValid())return {};
  log["recovery"]={{"kept_faces",kept.size()},{"omitted_faces",omitted.size()},
                   {"omitted_chart_ids",omitted},{"source_faces",fs.size()}};
  return candidate;
 }
 Shape build(J&j){
  if(find(owner.begin(),owner.end(),-1)!=owner.end())throw runtime_error("Incomplete chart coverage");
  outline();
  for(auto&e:edges)curve(e);
  progress(50,"refit");refit();progress(57,"seam");
  double residual=0;for(auto&c:cs)residual=max(residual,c.residual);j["spline_vertex_residual_mm"]=residual;
  // Detect a false crease where the input turns gently on both sides
  // of a shared boundary. Keep actual folds and chamfers intact.
  int creases=0;
  for(auto&e:edges)if(e.right>=0&&(cs[e.left].f.k==FREE||cs[e.right].f.k==FREE)){
   bool smooth=true;
   for(size_t k=1;k<e.verts.size();++k){
    int a=e.verts[k-1],v=e.verts[k];
    if(m.n[g.owner.at({a,v})].dot(m.n[g.owner.at({v,a})])<.96){smooth=false;break;}
   }
   if(!smooth)continue;
   for(double t:{.15,.5,.85}){
    V p=vec(e.curve->Value(e.first+(e.last-e.first)*t));
    if(abs(cs[e.left].normal(p).dot(cs[e.right].normal(p)))<.82){++creases;break;}
   }
  }
  j["unexpected_creases"]=creases;
  j["lines"]=lineCount;j["arcs"]=arcCount;j["coedges"]=edges.size();
  for(int i=0;i<int(cs.size());i++)b.MakeFace(fs[i],cs[i].surf,1.e-7);
  for(auto&e:edges){
   int a=e.verts.front(),z=e.verts.back();
   for(int v:{a,z})if(vert[v].IsNull())vert[v]=BRepBuilderAPI_MakeVertex(pt(m.p[v])).Vertex();
   e.edge=BRepBuilderAPI_MakeEdge(e.curve,vert[a],vert[z],e.first,e.last).Edge();
   parameter(e,e.left);if(e.right>=0)parameter(e,e.right);
   b.SameRange(e.edge,true);b.SameParameter(e.edge,true);
  }
  j["max_seam_mm"]=worst;
  TopoDS_Shell shell;b.MakeShell(shell);
  for(int h=0;h<int(cs.size());h++){
   auto&c=cs[h];auto&face=fs[h];
   double biggest=0;bool inverted=false;
   for(auto&q:c.loops){
    double area=0;for(int i=0;i<int(q.size());i++){
     UV u=c.uv(m.p[q[i]]),v=c.uv(m.p[q[(i+1)%q.size()]]);
     area+=u.x()*v.y()-u.y()*v.x();
    }
    if(abs(area)>biggest){biggest=abs(area);inverted=area<0;}
   }
   for(auto&loop:outlines[h]){
    TopoDS_Wire wire;b.MakeWire(wire);
    for(int k=0;k<int(loop.size());k++){
     int idx=loop[k],next=loop[(k+1)%loop.size()];
     auto&tr=edges[abs(idx)-1];auto edge=tr.edge;if(idx<0)edge.Reverse();b.Add(wire,edge);
     if(c.apex<0||(idx>0?tr.verts.back():tr.verts.front())!=c.apex)continue;
     auto&following=edges[abs(next)-1];
     double first=c.uv(m.p[idx>0?tr.verts.front():tr.verts.back()]).x();
     double last=c.uv(m.p[next>0?following.verts.back():following.verts.front()]).x();
     double hPole=c.uv(m.p[c.apex]).y();
     TopoDS_Edge pole;b.MakeEdge(pole);
     double length=abs(last-first);
     Handle(Geom2d_Curve) span=new Geom2d_Line(gp_Pnt2d(first,hPole),gp_Dir2d(last-first,0));
     b.UpdateEdge(pole,span,face,max(1e-7,m.eps));b.Range(pole,0.,length);b.Degenerated(pole,true);
     b.SameRange(pole,true);b.SameParameter(pole,true);
     auto vertex=vert[c.apex];b.Add(pole,vertex.Oriented(TopAbs_FORWARD));b.Add(pole,vertex.Oriented(TopAbs_REVERSED));
     b.Add(wire,pole);
    }
    wire.Closed(true);if(inverted)wire.Reverse();b.Add(face,wire);
   }
   if(inverted)face.Reverse();
   b.Add(shell,face);
  }
  j["free_edges"]=count_if(edges.begin(),edges.end(),[](auto&e){return e.right<0;});
  j["boundaries_complete"]=true;
  if(m.open)return shell;
  if(!BRep_Tool::IsClosed(shell))throw runtime_error("Open surface graph");
  shell.Closed(true);TopoDS_Solid s=BRepBuilderAPI_MakeSolid(shell).Solid();
  if(!BRepLib::OrientClosedSolid(s))throw runtime_error("Inconsistent shell");
  return s;
 }
};
}
static Shape attempt(const Seg&g,const Opt&o,J&j){
 J log=J::object();
 try{
  auto groups=partition(g,o);progress(39,"merge");
  if(o.broad){
   // Reconsider tiny accidental analytical islands only when completely
   // surrounded by smooth skin. Preserve real creases, planes and holes.
   Ids label(g.m.t.size(),-1);
   for(int i=0;i<int(groups.size());++i)for(int f:groups[i].faces)label[f]=i;
   int absorbed=0;
   for(int i=0;i<int(groups.size());++i){
    auto&p=groups[i];if(p.model.k==FREE||p.faces.size()>12)continue;
    int adjacent=0,soft=0;bool safe=true;
    for(int f:p.faces)for(int b:g.m.adj[f]){
     if(b<0||label[b]<0){safe=false;continue;}
     if(label[b]==i)continue;
     if(g.m.n[f].dot(g.m.n[b])<.965)safe=false;
     adjacent++;soft+=groups[label[b]].model.k==FREE;
    }
    if(safe&&soft>=2&&soft*2>=adjacent){p.model={};absorbed++;}
   }
   log["absorbed_islands"]=absorbed;
  }
  consolidate(g,o,groups);
  progress(42,"surface");auto cs=charts(g,o,groups,log);
  log["regions"]=groups.size();
  progress(44,"sew");
  Stitch work(g,o,cs);
  Shape shape;
  try{
   shape=work.build(log);
   progress(63,"shell_check");
   BRepCheck_Analyzer check(shape);bool valid=check.IsValid();
   log["valid"]=valid;
   if(valid&&o.broad&&work.worst>.005)return {};
   if(valid){j=log;j["strategy"]="surface_graph";return shape;}
   // Fix wires and p-curves on a deep copy before any face is excluded.
   // Reject a "repair" deleting loops, losing shell closure or changing area.
   try{
    auto fixed=roundtrip::heal(shape,o.tol);
    auto check=roundtrip::examine(fixed,roundtrip::Layout(shape),!g.m.open,false);
    if(check["status"]=="passed"&&roundtrip::sameArea(roundtrip::area(shape),fixed)&&
       (g.m.open||validSolid(fixed))&&work.worst<=.005){
     j=log;j["strategy"]="surface_graph";j["valid"]=true;j["trim_repair"]=true;return fixed;
    }
   }catch(const Standard_Failure&){}catch(const runtime_error&){}
   J errors=J::array();
   for(int i=0;i<int(cs.size());i++)if(!check.IsValid(work.fs[i])){
    J v=J::array();auto a=check.Result(work.fs[i]);if(!a.IsNull())for(auto status:a->Status())v.push_back(int(status));
    errors.push_back({i,cs[i].f.k,int(cs[i].faces.size()),v});
   }
   log["invalid"]=errors;
  }catch(const Standard_Failure&e){
   if(!o.keepSurfaces||!log.value("boundaries_complete",false))throw;
   log["shell_error"]=e.GetMessageString()?e.GetMessageString():"OCCT shell failure";
  }catch(const exception&e){
   if(!o.keepSurfaces||!log.value("boundaries_complete",false))throw;
   log["shell_error"]=e.what();
  }
  if(o.keepSurfaces&&log.value("boundaries_complete",false)){
   progress(64,"recover");
   auto checked=work.checkedFaces(log);
   if(!checked.IsNull()){
    j=log;j["valid"]=false;j["strategy"]="checked_faces";return checked;
   }
  }
 }catch(const Standard_Failure&e){log["error"]=e.GetMessageString()?e.GetMessageString():"OCCT failure";}
 catch(const exception&e){log["error"]=e.what();}
 j["surface_graph"]=log;return {};
}

// A complete face graph always outranks a set of surviving faces.
// Do not replace a successful layout merely to fit sample noise more closely.
Shape reconstruct(const Seg&g,const Opt&o,J&j){
 Shape first=attempt(g,o,j);
 bool partial=first.IsNull()||j.contains("recovery");
 if(!partial&&!j.value("unexpected_creases",0)&&
    (j.value("chart_count",0)<8||j.at("chart_types").value("spline",0)<2))return first;
 if(g.m.t.size()>120000||g.m.t.size()<24)return first;
 Opt retry=o;retry.broad=true;retry.keepSurfaces=false;
 J alt=J::object();Shape next=attempt(g,retry,alt);
 if(next.IsNull()||alt.contains("recovery")||(!g.m.open&&!validSolid(next)))return first;
 if(!partial){
  int creases=alt.value("unexpected_creases",0),prior=j.value("unexpected_creases",0);
  if(creases>prior||alt.value("chart_count",0)>j.value("chart_count",0)||
     (creases==prior&&alt.at("chart_count")==j.at("chart_count")))return first;
  try{
   auto before=quality(first),after=quality(next);
   if(after["area_errors"]!=0||after["tiny_faces"]["faces"]>before["tiny_faces"]["faces"]||
      after["faceted_panels"]["faces"]>before["faceted_panels"]["faces"]||
      abs(after["area_mm2"].get<double>()/before["area_mm2"].get<double>()-1)>.03)return first;
  }catch(const Standard_Failure&){return first;}
  for(auto key:{"cylinder","cone","sphere","torus"})
   if(alt.at("chart_types").value(key,0)<j.at("chart_types").value(key,0))return first;
 }
 alt["layout_retry"]={{"previous",partial?"incomplete":"fragmented"},
                      {"previous_faces",j.value("chart_count",0)},{"previous_creases",j.value("unexpected_creases",0)}};
 j=move(alt);return next;
}
}
