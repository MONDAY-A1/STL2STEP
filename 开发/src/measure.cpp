#include "core.hpp"
#include <future>
#include <thread>
#include <Geom2d_Curve.hxx>
#include <TopoDS_Edge.hxx>
#include <bit>
#include "quality.hpp"
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepBndLib.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopExp_Explorer.hxx>
#include <Poly_Triangulation.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRep_Builder.hxx>
#include <GProp_GProps.hxx>
#include <STEPControl_Writer.hxx>
#include <STEPConstruct.hxx>
#include <XSControl_WorkSession.hxx>
#include <XSControl_TransferWriter.hxx>
#include <StepShape_AdvancedFace.hxx>
#include <TCollection_HAsciiString.hxx>
#include <DESTEP_Parameters.hxx>
#include <STEPControl_Reader.hxx>
#include <Interface_Static.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Bnd_Box.hxx>
Shape combine(const vector<Shape>&items){
 if(items.empty())throw runtime_error("No reconstructed surfaces");
 if(items.size()==1)return items[0];
 BRep_Builder b;TopoDS_Compound c;b.MakeCompound(c);for(auto&s:items)b.Add(c,s);return c;
}
Shape readStep(const fs::path&f){
 Message::DefaultMessenger()->ChangePrinters().Clear();
 STEPControl_Reader r;ifstream in(f,ios::binary);
 if(!in||r.ReadStream("model.step",in)!=IFSelect_RetDone||r.TransferRoots()==0)throw runtime_error("STEP import failed");
 auto s=r.OneShape();if(s.IsNull())throw runtime_error("Empty STEP");return s;
}
void writeStep(const Shape&s,const fs::path&f,bool spaceCurvesOnly,const map<int,string>*faceNames){
 Message::DefaultMessenger()->ChangePrinters().Clear();
 STEPControl_Writer w;Interface_Static::SetCVal("write.step.schema","AP214IS");
 Interface_Static::SetCVal("write.step.unit","MM");w.Model(true);
 // Per-writer parameters keep a retry from changing subsequent batch jobs.
 DESTEP_Parameters params;
 params.WriteSurfaceCurMode=!spaceCurvesOnly;
 params.WriteAssembly=DESTEP_Parameters::WriteMode_Assembly_Off;
 auto status=w.Transfer(s,STEPControl_AsIs,params);
 if(status!=IFSelect_RetDone)throw runtime_error("STEP transfer failed");
 if(faceNames&&!faceNames->empty()){
  auto fp=w.WS()->TransferWriter()->FinderProcess();
  int i=0;
  for(TopExp_Explorer it(s,TopAbs_FACE);it.More();it.Next(),++i){
   auto name=faceNames->find(i);if(name==faceNames->end())continue;
   auto face=Handle(StepShape_AdvancedFace)::DownCast(STEPConstruct::FindEntity(fp,it.Current()));
   if(!face.IsNull())face->SetName(new TCollection_HAsciiString(name->second.c_str()));
  }
 }
 ofstream out(f,ios::binary);
 if(!out||w.WriteStream(out)!=IFSelect_RetDone||!out.flush())throw runtime_error("Cannot write STEP");
}
bool validSolid(const Shape&s){
 if(s.IsNull()||!TopExp_Explorer(s,TopAbs_SOLID).More()||TopExp_Explorer(s,TopAbs_FACE,TopAbs_SOLID).More())return false;
 for(TopExp_Explorer it(s,TopAbs_SHELL);it.More();it.Next())if(!BRep_Tool::IsClosed(it.Current()))return false;
 return BRepCheck_Analyzer(s).IsValid();
}
J describe(const Shape&s,bool bounds){
 J counts=J::object();int faces=0,solids=0,analytic=0;
 const char*names[]={"plane","cylinder","cone","sphere","torus","bezier","bspline","revolution","extrusion","offset","other"};
 for(TopExp_Explorer it(s,TopAbs_FACE);it.More();it.Next()){
  auto ty=BRepAdaptor_Surface(TopoDS::Face(it.Current())).GetType();
  string k=names[min(10,int(ty))];counts[k]=counts.value(k,0)+1;faces++;analytic+=int(ty)<=4;
 }
 for(TopExp_Explorer it(s,TopAbs_SOLID);it.More();it.Next())solids++;
 GProp_GProps props;BRepGProp::VolumeProperties(s,props,true);
 bool solid=validSolid(s);
 J result={{"quality",quality(s)},{"solid_valid",solid},{"solids",solids},{"faces",faces},{"analytic_faces",analytic},{"types",counts},{"volume_mm3",props.Mass()}};
 result.update(bodyCounts(s));
 if(bounds){
  Bnd_Box box;BRepBndLib::AddOptimal(s,box,false,false);
  result["min_mm"]=xyz(vec(box.CornerMin()));result["max_mm"]=xyz(vec(box.CornerMax()));
 }
 return result;
}
Mesh triangulate(const Shape&s,double tol,FaceSpans* spans){
 Mesh m;BRepTools::Clean(s);BRepMesh_IncrementalMesh mesher(s,clamp(tol*.2,.0005,.02),false,.1,true);
 for(TopExp_Explorer it(s,TopAbs_FACE);it.More();it.Next()){
  auto f=TopoDS::Face(it.Current());TopLoc_Location l;auto a=BRep_Tool::Triangulation(f,l);
  if(a.IsNull()||a->NbTriangles()==0){
   // Do a local, finer pass only on the face the whole-shape mesher missed.
   IMeshTools_Parameters local;
   local.Deflection=clamp(tol*.02,1e-6,.001);local.Angle=.06;
   local.MinSize=1e-7;local.AdjustMinSize=true;
   BRepMesh_IncrementalMesh retry(f,local);
   a=BRep_Tool::Triangulation(f,l);
   if(a.IsNull()||a->NbTriangles()==0)throw runtime_error("Cannot mesh reconstructed face");
  }
  int off=m.p.size()-1;
  int type=BRepAdaptor_Surface(f).GetType();
  if(spans)spans->push_back({type,a->NbTriangles()});
  for(int i=1;i<=a->NbNodes();i++)m.p.push_back(vec(a->Node(i).Transformed(l.Transformation())));
  for(int i=1;i<=a->NbTriangles();i++){int x,y,z;a->Triangle(i).Get(x,y,z);m.t.push_back({off+x,off+y,off+z});m.kind.push_back(type);}
 }
 if(m.t.empty())throw runtime_error("Empty triangulation");
 m.lo=m.hi=m.p[0];for(auto&p:m.p){m.lo=m.lo.cwiseMin(p);m.hi=m.hi.cwiseMax(p);}return m;
}
// STEP verification of a *generated* full tensor-product loft. Confirm
// that every trimming edge is an iso-boundary of its parameter rectangle.
// General trimmed surfaces always use the complete OCCT triangulator.
static bool regularFace(const TopoDS_Face&face,Mesh&mesh,double deflection){
 BRepAdaptor_Surface s(face);
 if(s.GetType()!=GeomAbs_BSplineSurface)return false;
 double u0=s.FirstUParameter(),du=s.LastUParameter()-u0;
 double v0=s.FirstVParameter(),dv=s.LastVParameter()-v0;
 if(!(du>0&&dv>0))return false;
 int mask=0,n=0;
 for(TopExp_Explorer it(face,TopAbs_EDGE);it.More();it.Next()){
  double a,b;auto curve=BRep_Tool::CurveOnSurface(TopoDS::Edge(it.Current()),face,a,b);
  if(curve.IsNull())return false;
  int e=15;
  for(int i=0;i<=8;i++){
   auto p=curve->Value(a+(b-a)*i/8.);
   double u=(p.X()-u0)/du,v=(p.Y()-v0)/dv;
   if(abs(u)>1.e-6)e&=~1;if(abs(u-1)>1.e-6)e&=~2;
   if(abs(v)>1.e-6)e&=~4;if(abs(v-1)>1.e-6)e&=~8;
  }
  if(!e)return false;mask|=e;n++;
 }
 if(mask!=15||n!=4)return false;
 double uu=0,vv=0,uv=0;
 for(int i=0;i<=24;i++)for(int j=0;j<=16;j++){
  gp_Pnt p;gp_Vec x,y,xx,yy,xy;
  s.D2(u0+du*i/24.,v0+dv*j/16.,p,x,y,xx,yy,xy);
  uu=max(uu,xx.Magnitude()*du*du);
  vv=max(vv,yy.Magnitude()*dv*dv);
  uv=max(uv,xy.Magnitude()*du*dv);
 }
 auto steps=[&](double f){return int(clamp(ceil(sqrt(f/(3.4*deflection))),4.,4096.));};
 int nx=steps(uu+uv),ny=steps(vv+uv);
 // Balance angular increments on high-aspect screw sweeps. Actual edge
 // and diagonal midpoint tests below still enforce the deflection.
 if(s.UDegree()==7&&s.VDegree()==7&&uv<=1.05*sqrt(uu*vv)){
  nx=steps(uu);ny=steps(vv);
 }
 for(int pass=0;pass<4;pass++){
  if(size_t(nx)*ny>1500000)throw runtime_error("Loft verification grid exceeds budget");
  vector<V> pts(size_t(nx+1)*(ny+1));
  auto value=[&](double i,double j){return vec(s.Value(u0+du*i/nx,v0+dv*j/ny));};
  for(int j=0;j<=ny;j++)for(int i=0;i<=nx;i++)pts[j*(nx+1)+i]=value(i,j);
  bool moreX=false,moreY=false;
  for(int j=0;j<=ny;j++)for(int i=0;i<=nx;i++){
   int k=j*(nx+1)+i;
   if(i<nx&&(value(i+.5,j)-.5*(pts[k]+pts[k+1])).norm()>deflection)moreX=true;
   if(j<ny&&(value(i,j+.5)-.5*(pts[k]+pts[k+nx+1])).norm()>deflection)moreY=true;
   if(i<nx&&j<ny&&(value(i+.5,j+.5)-.5*(pts[k]+pts[k+nx+2])).norm()>deflection)moreX=moreY=true;
  }
  if(moreX||moreY){if(moreX)nx+=nx/2;if(moreY)ny+=ny/2;continue;}
  int base=mesh.p.size();mesh.p.insert(mesh.p.end(),pts.begin(),pts.end());
  for(int j=0;j<ny;j++)for(int i=0;i<nx;i++){
   int a=base+j*(nx+1)+i;
   mesh.t.push_back({a,a+1,a+nx+2});mesh.t.push_back({a,a+nx+2,a+nx+1});
   mesh.kind.push_back(s.GetType());mesh.kind.push_back(s.GetType());
  }
  return true;
 }
 throw runtime_error("Loft verification grid did not converge");
}
Mesh verifyLoft(const Shape&shape,double tol,int&regular,FaceSpans* spans){
 Mesh m;regular=0;
 for(TopExp_Explorer it(shape,TopAbs_FACE);it.More();it.Next()){
  auto f=TopoDS::Face(it.Current());
  auto from=m.t.size();
  if(regularFace(f,m,clamp(tol*.2,.0005,.02))){
   if(spans)spans->push_back({int(GeomAbs_BSplineSurface),int(m.t.size()-from)});
   regular++;continue;
  }
  Mesh p=triangulate(f,tol,spans);int count=m.p.size();
  m.p.insert(m.p.end(),p.p.begin(),p.p.end());m.kind.insert(m.kind.end(),p.kind.begin(),p.kind.end());
  for(auto t:p.t){for(auto&v:t)v+=count;m.t.push_back(t);}
 }
 if(m.t.empty())throw runtime_error("Empty verification mesh");
 m.lo=m.hi=m.p[0];for(auto&p:m.p){m.lo=m.lo.cwiseMin(p);m.hi=m.hi.cwiseMax(p);}
 return m;
}
// Squared Euclidean point-to-triangle distance, including degenerate edges.
static double dist(V p,V a,V b,V c){
 V ab=b-a,bc=c-b,ca=a-c,n=ab.cross(c-a);
 if(n.squaredNorm()>1e-25&&ab.cross(p-a).dot(n)>=0&&bc.cross(p-b).dot(n)>=0&&ca.cross(p-c).dot(n)>=0)
  return pow(n.dot(p-a),2)/n.squaredNorm();
 auto line=[&](V u,V v){return (u-v*clamp(u.dot(v)/max(1e-30,v.squaredNorm()),0.,1.)).squaredNorm();};
 return min({line(p-a,ab),line(p-b,bc),line(p-c,ca)});
}
// The forward maximum is on the source mesh. Mark its closest STEP
// location, not a point in empty space. Reverse samples already lie on STEP.
static V closestPoint(V p,V a,V b,V c){
 V n=(b-a).cross(c-a);
 if(n.squaredNorm()>1e-25&&(b-a).cross(p-a).dot(n)>=0&&
    (c-b).cross(p-b).dot(n)>=0&&(a-c).cross(p-c).dot(n)>=0)
  return p-n*((p-a).dot(n)/n.squaredNorm());
 auto segment=[&](V x,V y)->V{
  V v=y-x;return x+v*clamp((p-x).dot(v)/max(1e-30,v.squaredNorm()),0.,1.);
 };
 V best=segment(a,b);
 for(V q:{segment(b,c),segment(c,a)})if((p-q).squaredNorm()<(p-best).squaredNorm())best=q;
 return best;
}
struct Mark {V sample,step;double error,target;bool forward,curved;double excess()const{return error-target;};};
static J markers(const Mesh&step,vector<Mark>&a,vector<Mark>&b,double tolerance,double curveTolerance){
 J result={{"threshold_mm",tolerance},{"plane_target_mm",tolerance},{"curve_target_mm",curveTolerance},{"over_samples",a.size()+b.size()},
           {"forward_samples_over",a.size()},{"reverse_samples_over",b.size()},
           {"positions",J::array()},{"placement","step_verification_mesh_mm"}};
 result["max_excess_mm"]=0.;
 if(a.empty()&&b.empty())return result;
 a.insert(a.end(),b.begin(),b.end());
 size_t curved=count_if(a.begin(),a.end(),[](auto&x){return x.curved;});
 result["curved_samples_over"]=curved;result["planar_samples_over"]=a.size()-curved;
 // Use one peak per spatial cell, coarsening for dense outliers. The
 // largest excess always survives. Counts are before spatial thinning.
 double span=max(1.e-12,(step.hi-step.lo).maxCoeff());
 map<Tri,size_t> peaks;
 int bins=48;
 for(;;){
  peaks.clear();
  for(size_t i=0;i<a.size();i++){
   V q=(a[i].step-step.lo)*(bins/span);
   Tri k;for(int j=0;j<3;j++)k[j]=clamp(int(floor(q[j])),0,bins-1);
   auto [it,fresh]=peaks.emplace(k,i);
   if(!fresh&&a[it->second].excess()<a[i].excess())it->second=i;
  }
  if(peaks.size()<=96)break;
  bins=max(4,bins*3/4);
 }
 vector<size_t> order;
 for(auto&[k,i]:peaks)order.push_back(i);
 stable_sort(order.begin(),order.end(),[&](auto i,auto j){return a[i].excess()>a[j].excess();});
 result["cell_mm"]=span/bins;result["max_excess_mm"]=a[order.front()].excess();
 for(auto i:order){
  auto&x=a[i];result["positions"].push_back({{"step_xyz_mm",xyz(x.step)},{"sample_xyz_mm",xyz(x.sample)},
   {"distance_mm",x.error},{"excess_mm",x.excess()},{"target_mm",x.target},{"surface",x.curved?"curved":"plane"},{"direction",x.forward?"forward":"reverse"}});
 }
 return result;
}
struct Tree{
 struct Node{V lo,hi;int l=-1,r=-1,a,b;double bound(V p)const{return (p-p.cwiseMax(lo).cwiseMin(hi)).squaredNorm();}};
 const Mesh&m;Ids ix;vector<Node> nodes;
 Tree(const Mesh&mesh):m(mesh){ix.resize(m.t.size());iota(ix.begin(),ix.end(),0);nodes.reserve(2*bit_ceil((ix.size()+7)/8));build(0,ix.size());}
 int build(int a,int b){
  int i=nodes.size();auto&n=nodes.emplace_back();n.a=a;n.b=b;n.lo=n.hi=m.p[m.t[ix[a]][0]];
  for(int j=a;j<b;j++)for(int v:m.t[ix[j]]){n.lo=n.lo.cwiseMin(m.p[v]);n.hi=n.hi.cwiseMax(m.p[v]);}
  if(b-a>8){
   int k=0,h=(a+b)/2;
   V cmin=V::Constant(1e100),cmax=-cmin;
   for(int j=a;j<b;j++){
    auto&t=m.t[ix[j]];V center=m.p[t[0]]+m.p[t[1]]+m.p[t[2]];
    cmin=cmin.cwiseMin(center);cmax=cmax.cwiseMax(center);
   }
   (cmax-cmin).maxCoeff(&k);
   auto c=[&](int x){auto t=m.t[x];return m.p[t[0]][k]+m.p[t[1]][k]+m.p[t[2]][k];};
   nth_element(ix.begin()+a,ix.begin()+h,ix.begin()+b,[&](int u,int v){return c(u)<c(v);});
   n.l=build(a,h);n.r=build(h,b);
  }return i;
 }
 double nearest(V p,int i=0,double best=1e100,int*hit=nullptr)const{
  auto&n=nodes[i];if(n.bound(p)>=best)return best;
  if(n.l<0){for(int j=n.a;j<n.b;j++){auto t=m.t[ix[j]];double d=dist(p,m.p[t[0]],m.p[t[1]],m.p[t[2]]);if(d<best){best=d;if(hit)*hit=ix[j];}}return best;}
  int l=n.l,r=n.r;if(nodes[l].bound(p)>nodes[r].bound(p))swap(l,r);
  return nearest(p,r,nearest(p,l,best,hit),hit);
 }
 bool nearCurve(V p,double limit2,int i=0)const{
  auto&n=nodes[i];if(n.bound(p)>limit2)return false;
  if(n.l>=0)return nearCurve(p,limit2,n.l)||nearCurve(p,limit2,n.r);
  for(int j=n.a;j<n.b;++j)if(m.kind[ix[j]]!=0){
   auto t=m.t[ix[j]];if(dist(p,m.p[t[0]],m.p[t[1]],m.p[t[2]])<=limit2)return true;
  }
  return false;
 }
 Stats sample(const Mesh&src,int cap,Stats*vertices,double tol,vector<Mark>*out,const Tree&step,double curveTolerance)const{
  size_t vs=max<size_t>(1,src.p.size()/cap),fs=max<size_t>(1,src.t.size()/cap);
  size_t nv=(src.p.size()+vs-1)/vs,nf=(src.t.size()+fs-1)/fs;
  vector<double> d(nv+nf*4);
  Ids targets(out?d.size():0,-1);
  auto at=[&](size_t i)->V{
   if(i<nv)return src.p[i*vs];
   i-=nv;auto t=src.t[(i/4)*fs];int k=i%4;
   if(k==0)return (src.p[t[0]]+src.p[t[1]]+src.p[t[2]])/3;
   return (src.p[t[k-1]]+src.p[t[k%3]])/2;
  };
  // Deterministic sample positions and serial reduction, even in parallel.
  int jobs=d.size()<16000?1:clamp(int(thread::hardware_concurrency()/2),1,5);
  vector<future<void>>tasks;
  auto part=[&](int offset){
   for(size_t i=offset;i<d.size();i+=jobs)d[i]=sqrt(nearest(at(i),0,1.e100,targets.empty()?nullptr:&targets[i]));
  };
  for(int i=1;i<jobs;i++)tasks.push_back(async(launch::async,part,i));
  part(0);for(auto&job:tasks)job.get();
  // Classify by the actual STEP face in either direction. STEP nodes are
  // face-local, including the two copies along a shared trim.
  Ids incident;
  if(out&&!vertices){
   incident.resize(src.p.size(),-1);
   for(size_t i=0;i<src.t.size();i++)for(int v:src.t[i])incident[v]=i;
  }
  if(out)for(size_t i=0;i<d.size();i++)if(d[i]>min(tol,curveTolerance)){
   int k=vertices?targets.at(i):i<nv?incident[i*vs]:int(((i-nv)/4)*fs);
   bool arc=k>=0&&step.m.kind.at(k)!=0;
   V p=at(i);auto t=m.t.at(targets.at(i));
   V foot=closestPoint(p,m.p[t[0]],m.p[t[1]],m.p[t[2]]);
   V onStep=vertices?foot:p;
   // A chord on the rim of a planar cap measures the arc in the
   // tangent direction. A normal displacement still belongs to the plane.
   if(!arc&&k>=0){
    auto face=step.m.t[k];const auto&v=step.m.p;
    V normal=(v[face[1]]-v[face[0]]).cross(v[face[2]]-v[face[0]]).normalized();
    double off=abs((p-foot).dot(normal));
    if(off<=min(tol,.35*d[i])&&step.nearCurve(onStep,curvedTarget*curvedTarget))arc=true;
   }
   double limit=arc?curveTolerance:tol;
   if(d[i]>limit)out->push_back({p,onStep,d[i],limit,vertices!=nullptr,arc});
  }
  auto reduce=[&](size_t n){
   Stats r;r.count=n;auto last=d.begin()+n;
   size_t idx=max_element(d.begin(),last)-d.begin();r.mx=d[idx];r.at=at(idx);
   r.rms=sqrt(inner_product(d.begin(),last,d.begin(),0.)/n);
   vector<double> q(d.begin(),last);auto pos=q.begin()+n*95/100;
   nth_element(q.begin(),pos,q.end());r.p95=*pos;return r;
  };
  if(vertices)*vertices=reduce(nv);return reduce(d.size());
 }
};
Measure compare(const Mesh&a,const Mesh&b,int cap,double tol,J*marks,double curveTolerance){
 vector<Mark> forward,reverse;
 Tree y(b);
 auto rev=async(launch::async,[&](){Tree x(a);return x.sample(b,cap,nullptr,tol,marks?&reverse:nullptr,y,curveTolerance);});
 Measure r;r.forward=y.sample(a,cap,&r.vertices,tol,marks?&forward:nullptr,y,curveTolerance);r.reverse=rev.get();
 if(marks)*marks=markers(b,forward,reverse,tol,curveTolerance);
 return r;
}
J Stats::json()const{return {{"max_mm",mx},{"rms_mm",rms},{"p95_mm",p95},{"samples",count},{"worst_xyz_mm",xyz(at)}};}
J Measure::json()const{return {{"forward",forward.json()},{"reverse",reverse.json()},{"vertices",vertices.json()}};}

J coverage(const Mesh&a,const Mesh&b,double tol){
 Tree tree(b);double total=0,fit=0,same=0;
 map<int,array<double,2>> byType;
 for(int k=0;k<(int)a.t.size();k++){
  auto t=a.t[k];V x=a.p[t[0]],y=a.p[t[1]],z=a.p[t[2]];
  double area=(y-x).cross(z-x).norm()*.5;if(area<1e-18)continue;
  int hit=-1;double d=tree.nearest((x+y+z)/3,0,1e100,&hit);
  total+=area;auto&entry=byType[a.kind[k]];entry[0]+=area;
  if(hit>=0&&d<=tol*tol){
   fit+=area;if(a.kind[k]==b.kind[hit]){same+=area;entry[1]+=area;}
  }
 }
 if(total<=0)return J::object();
 const char*names[]={"plane","cylinder","cone","sphere","torus","bezier","bspline","revolution","extrusion","offset","other"};
 J j={{"within_tolerance_area_pct",100*fit/total},{"same_type_within_tolerance_area_pct",100*same/total}};
 for(auto&[k,e]:byType)j["by_reference_type_pct"][names[min(k,10)]]=100*e[1]/e[0];
 return j;
}
