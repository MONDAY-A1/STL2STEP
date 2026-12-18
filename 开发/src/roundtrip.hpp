#pragma once
#include "core.hpp"
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepLib.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <ShapeFix_Shape.hxx>
#include <TopExp_Explorer.hxx>
#include <BRep_Tool.hxx>

// Retry only from the pre-transfer B-Rep. Never discard faces or use the
// reader's repaired in-memory object as proof that a STEP file is valid.
namespace roundtrip {
struct Layout{
 int solids=0,surfaceBodies=0;
 vector<int> loops;
 explicit Layout(const Shape&s){
  surfaceBodies=bodyCounts(s).at("surface_bodies");
  for(TopExp_Explorer it(s,TopAbs_SOLID);it.More();it.Next())++solids;
  for(TopExp_Explorer it(s,TopAbs_FACE);it.More();it.Next()){
   int n=0;
   for(TopExp_Explorer w(it.Current(),TopAbs_WIRE);w.More();w.Next())++n;
   loops.push_back(n);
  }
  sort(loops.begin(),loops.end());
 }
};
inline bool closedSolids(const Shape&s){
 for(TopExp_Explorer solid(s,TopAbs_SOLID);solid.More();solid.Next()){
  TopExp_Explorer shell(solid.Current(),TopAbs_SHELL);
  if(!shell.More())return false;
  for(;shell.More();shell.Next())if(!BRep_Tool::IsClosed(shell.Current()))return false;
 }
 return true;
}
inline double area(const Shape&s){
 GProp_GProps props;
 BRepGProp::SurfaceProperties(s,props);
 return props.Mass();
}
inline bool sameArea(double before,const Shape&after){
 double a=area(after);
 return isfinite(before)&&isfinite(a)&&a>0&&before>0&&abs(a-before)<=1.e-4*before;
}
inline Shape heal(const Shape&source,double tol){
 // Work on a deep copy. Keep kernel tolerances far below the mesh fit goal.
 Shape copy=BRepBuilderAPI_Copy(source,true,false).Shape();
 double ceiling=clamp(tol*.05,1.e-6,1.e-3);
 double precision=min(ceiling*.1,1.e-5);
 ShapeFix_Shape fix(copy);
 fix.SetPrecision(precision);fix.SetMaxTolerance(ceiling);
 fix.FixSameParameterMode()=1;
 fix.Perform();
 auto shape=fix.Shape();
 if(shape.IsNull())throw runtime_error("Empty topology repair");
 BRepLib::SameParameter(shape,precision,true);
 return shape;
}
inline J examine(const Shape&back,const Layout&source,bool requireSolid,bool recovered){
 Layout found(back);
 J issues=J::array();
 if(found.loops.empty()||found.loops.front()==0)issues.push_back("empty_or_untrimmed");
 if(found.loops.size()!=source.loops.size())issues.push_back("face_count_changed");
 else if(found.loops!=source.loops)issues.push_back("boundary_loop_count_changed");
 if(found.surfaceBodies!=source.surfaceBodies)issues.push_back("surface_body_count_changed");
 if(found.solids!=source.solids)issues.push_back("solid_count_changed");
 if(requireSolid&&(!found.solids||TopExp_Explorer(back,TopAbs_FACE,TopAbs_SOLID).More()))
  issues.push_back("solid_lost");
 if(recovered&&found.solids&&!TopExp_Explorer(back,TopAbs_FACE,TopAbs_SOLID).More())
  issues.push_back("recovery_changed_type");
 if(!closedSolids(back))issues.push_back("open_solid_shell");
 try{
  if(!BRepCheck_Analyzer(back).IsValid())issues.push_back("invalid_step_topology");
 }catch(const Standard_Failure&){issues.push_back("topology_check_interrupted");}
 return {{"faces_before",source.loops.size()},{"faces_after",found.loops.size()},
         {"solids_before",source.solids},{"solids_after",found.solids},
         {"surface_bodies_before",source.surfaceBodies},{"surface_bodies_after",found.surfaceBodies},
         {"issues",issues},{"status",issues.empty()?"passed":"failed"}};
}
inline Shape verify(const Shape&body,const fs::path&partial,bool solid,bool recovered,double tol,J&j){
 const Layout original(body);
 Shape repaired;
 double originalArea=0;
 auto&history=j["roundtrip_attempts"]=J::array();
 for(int pass=0;pass<3;++pass){
  J entry={{"strategy",pass==0?"original":pass==1?"shape_fix":"space_curves_3d"}};
  const char*phase="step_import";
  try{
   if(pass){
    phase="repair";
    if(pass==1){
     originalArea=area(body);
     Shape candidate=heal(body,tol);
     Layout layout(candidate);
     if(layout.solids!=original.solids||layout.loops!=original.loops||
        !closedSolids(candidate)||!BRepCheck_Analyzer(candidate).IsValid()||
        !sameArea(originalArea,candidate))throw runtime_error("Repair changed or invalidated geometry");
     repaired=candidate;
    }
    // Alternative AP214 transfer omits redundant 2D p-curves. Readers
    // derive them from the 3D edges. Re-check the resulting bytes below.
    phase="rewrite";j["readback_completed"]=false;
    writeStep(repaired.IsNull()?body:repaired,partial,pass==2);
   }
   phase="step_import";j["verification_check"]=phase;
   auto back=readStep(partial);j["readback_completed"]=true;
   phase="topology";j["verification_check"]=phase;
   auto check=examine(back,original,solid,recovered);
   if(pass&&check["status"]=="passed"&&!sameArea(originalArea,back)){
    check["issues"].push_back("repair_area_changed");check["status"]="failed";
   }
   entry["topology"]=check;j["topology_check"]=check;
   if(check["status"]=="passed"){
    entry["status"]="passed";history.push_back(entry);
    if(pass)j["topology_repair"]=entry.at("strategy");
    return back;
   }
  }catch(const Standard_Failure&e){
   entry["error"]=e.GetMessageString()?e.GetMessageString():"CAD error";
  }catch(const runtime_error&e){entry["error"]=e.what();}
  entry["phase"]=phase;entry["status"]="failed";history.push_back(entry);
 }
 if(!j.value("readback_completed",false)){
  j["verification_check"]="step_import";throw runtime_error("STEP import failed");
 }
 j["verification_check"]="topology";
 throw runtime_error("Invalid STEP topology after import");
}
}
