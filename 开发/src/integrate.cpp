#include "core.hpp"
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRep_Tool.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <GProp_GProps.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>

namespace {
int countOf(const Shape&s,TopAbs_ShapeEnum type,TopAbs_ShapeEnum avoid=TopAbs_SHAPE){
 int n=0;for(TopExp_Explorer it(s,type,avoid);it.More();it.Next())++n;
 return n;
}
int sheets(const Shape&s){return countOf(s,TopAbs_SHELL,TopAbs_SOLID)+countOf(s,TopAbs_FACE,TopAbs_SHELL);}
double mass(const Shape&s,bool volume=false){
 GProp_GProps p;
 if(volume)BRepGProp::VolumeProperties(s,p,true);
 else BRepGProp::SurfaceProperties(s,p);
 return p.Mass();
}
bool same(double a,double b){return isfinite(a)&&isfinite(b)&&abs(a-b)<=1e-6*max(1.e-12,abs(a));}
// Only remove internal planar seams. Mark every edge of a curved face as
// protected, so that analytic trims and the periodic seams survive unchanged.
bool protect(const Shape&s,ShapeUpgrade_UnifySameDomain&op){
 TopTools_IndexedMapOfShape edges;vector<V> normals(1);bool candidate=false;
 for(TopExp_Explorer it(s,TopAbs_FACE);it.More();it.Next()){
  BRepAdaptor_Surface f(TopoDS::Face(it.Current()));
  bool flat=f.GetType()==GeomAbs_Plane;
  V n=V::Zero();
  if(flat){auto d=f.Plane().Axis().Direction();n=V(d.X(),d.Y(),d.Z());}
  for(TopExp_Explorer e(it.Current(),TopAbs_EDGE);e.More();e.Next()){
   if(!flat){op.KeepShape(e.Current());continue;}
   int i=edges.Add(e.Current());
   if(i==int(normals.size()))normals.push_back(n);
   else if(normals[i].cross(n).norm()<1.e-7)candidate=true;
  }
 }
 return candidate;
}
}
J bodyCounts(const Shape&s){
 int open=0;
 for(TopExp_Explorer it(s,TopAbs_SHELL);it.More();it.Next())open+=!BRep_Tool::IsClosed(it.Current());
 return {{"shells",countOf(s,TopAbs_SHELL)},{"open_shells",open},
         {"loose_faces",countOf(s,TopAbs_FACE,TopAbs_SHELL)},{"surface_bodies",sheets(s)}};
}
Shape integrate(const Shape&input,const Mesh&m,const Opt&o,J&info){
 Shape best=input;
 int faces=countOf(input,TopAbs_FACE),before=sheets(input),solids=countOf(input,TopAbs_SOLID);
 auto&log=info["integration"];
 log={{"faces_before",faces},{"surface_bodies_before",before},{"solids_before",solids}};
 // Never bridge separate STL components or convert a repaired partial shell
 // to a solid. Even an incomplete region can still share edges with its peers.
 const double eps=clamp(min(o.tol*.1,m.eps*6),1.e-6,.001);
 const bool complete=!m.open&&!m.nonman&&!info.contains("recovery")&&
                     !info.value("omitted_regions",0)&&!info.value("patched_regions",0);
 // Relax only for an intact manifold and only inside the fit budget.
 // Use the original data each time. Do not accumulate edge drift.
 const double retry=clamp(o.tol*.25,eps,.005);
 const bool singleGap=complete&&before==1&&countOf(input,TopAbs_SHELL)==1&&
     !BRep_Tool::IsClosed(TopExp_Explorer(input,TopAbs_SHELL).Current());
 if(!solids&&(before>1||singleGap))for(int pass=0;pass<2;++pass)try{
  if(pass&&(!complete||retry<=eps||(sheets(best)<=1&&!singleGap)))break;
  double gap=pass?retry:eps;
  log["attempts_mm"].push_back(gap);
  Shape copy=BRepBuilderAPI_Copy(input,true,false).Shape();
  BRepBuilderAPI_Sewing sew(gap);sew.SetMaxTolerance(gap);
  for(TopExp_Explorer it(copy,TopAbs_FACE);it.More();it.Next())sew.Add(it.Current());
  sew.Perform();Shape joined=sew.SewedShape();
  bool mustClose=pass||singleGap;
  if(mustClose&&(sew.NbFreeEdges()||joined.IsNull()||countOf(joined,TopAbs_SHELL)!=1||
            sheets(joined)!=1||countOf(joined,TopAbs_FACE,TopAbs_SHELL)))continue;
  if(!joined.IsNull()&&!sew.NbMultipleEdges()&&!sew.NbDeletedFaces()&&
     countOf(joined,TopAbs_FACE)==faces&&countOf(joined,TopAbs_WIRE)==countOf(input,TopAbs_WIRE)&&
     (singleGap||sheets(joined)<sheets(best))&&same(mass(input),mass(joined))&&BRepCheck_Analyzer(joined).IsValid()){
   if(mustClose){
    TopExp_Explorer it(joined,TopAbs_SHELL);
    if(!BRep_Tool::IsClosed(it.Current()))continue;
    auto solid=BRepBuilderAPI_MakeSolid(TopoDS::Shell(it.Current())).Solid();
    if(!BRepLib::OrientClosedSolid(solid)||!validSolid(solid)||mass(solid,true)<=0)continue;
   }
   best=joined;log["sewn"]=true;log["free_edges"]=sew.NbFreeEdges();log["sew_mm"]=gap;if(singleGap)break;
  }else if(!pass)log["sewn"]=false;
 }catch(const Standard_Failure&){if(!pass)log["sewn"]=false;}
 if(!solids&&complete&&sheets(best)==1&&countOf(best,TopAbs_SHELL)==1)try{
  TopExp_Explorer it(best,TopAbs_SHELL);
  if(BRep_Tool::IsClosed(it.Current())){
   auto solid=BRepBuilderAPI_MakeSolid(TopoDS::Shell(it.Current())).Solid();
   if(BRepLib::OrientClosedSolid(solid)&&validSolid(solid)&&mass(solid,true)>0){
    best=solid;log["closed_to_solid"]=true;
   }
  }
 }catch(const Standard_Failure&){}
 if(faces>1&&countOf(best,TopAbs_SHELL))try{
  ShapeUpgrade_UnifySameDomain merge(best,false,true,false);
  if(protect(best,merge)){
   merge.SetSafeInputMode(true);merge.SetLinearTolerance(min(eps,1.e-6));merge.SetAngularTolerance(1.e-7);
   merge.Build();Shape united=merge.Shape();
   if(!united.IsNull()&&countOf(united,TopAbs_FACE)<faces&&bodyCounts(united)==bodyCounts(best)&&
      countOf(united,TopAbs_SOLID)==countOf(best,TopAbs_SOLID)&&same(mass(best),mass(united))&&
      (!countOf(best,TopAbs_SOLID)||(validSolid(united)&&same(mass(best,true),mass(united,true))))&&
      BRepCheck_Analyzer(united).IsValid())best=united;
  }
 }catch(const Standard_Failure&){log["unify_failed"]=true;}
 log["merged_planes"]=faces-countOf(best,TopAbs_FACE);
 log["surface_bodies_after"]=sheets(best);log["solids_after"]=countOf(best,TopAbs_SOLID);
 return best;
}
