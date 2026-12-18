// Link a separate test engine. Only the test writer supplies controlled
// STEP defects. The actual OCCT reader, checks, UI and export stay intact.
#define NOMINMAX
#include <windows.h>
#include "core.hpp"
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <TopoDS_Wire.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pln.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <gp_Circ.hxx>
#include <TopoDS_Edge.hxx>
#include <TopExp_Explorer.hxx>
// Include the healing code directly for the faulty inner-wire unit check.
static void writeFixture(const Shape&,const fs::path&,bool spatial=false);
#define writeStep writeFixture
#include "roundtrip.hpp"
#undef writeStep
static void writeFixture(const Shape&body,const fs::path&path,bool spatial){
 wchar_t mode[32]={};
 GetEnvironmentVariableW(L"ROUNDTRIP_FIXTURE",mode,32);
 wstring which(mode);
 if(which==L"orientation"){
  auto square=[](double a,double b){
   BRepBuilderAPI_MakePolygon w;
   for(auto p:vector<gp_Pnt>{{a,a,0},{b,a,0},{b,b,0},{a,b,0}})w.Add(p);
   w.Close();return TopoDS_Wire(w.Wire());
  };
  BRepBuilderAPI_MakeFace face(gp_Pln(gp_Pnt(0,0,0),gp_Dir(0,0,1)),square(0,10),true);
  face.Add(square(3,7)); // inner wire intentionally wound like the outer
  if(BRepCheck_Analyzer(face.Shape()).IsValid())throw runtime_error("Missing fixture defect");
  auto fixed=roundtrip::heal(face.Shape(),.02);
  if(!BRepCheck_Analyzer(fixed).IsValid()||abs(roundtrip::area(fixed)-84)>1.e-7)
   throw runtime_error("Hole repair failed");
  writeStep(fixed,path,spatial);return;
 }
 if(which==L"unreadable"){ofstream(path)<<"not a STEP file";return;}
 if(which==L"lost"){
  TopExp_Explorer f(body,TopAbs_FACE);
  writeStep(f.Current(),path);return;
 }
 static int attempts=0;
 if(which==L"once"&&attempts++==0)which=L"holes";
 if(which==L"spatial"&&!spatial)which=L"holes";
 if(which==L"holes"){
  auto loop=[](double x,double r,bool reverse){
   gp_Circ c(gp_Ax2(gp_Pnt(x,0,0),gp_Dir(0,0,reverse?-1:1)),r);
   return TopoDS_Wire(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c).Edge()).Wire());
  };
  BRepBuilderAPI_MakeFace face(gp_Pln(gp_Pnt(0,0,0),gp_Dir(0,0,1)),loop(20,7,false),true);
  face.Add(loop(18,3,true));face.Add(loop(22,3,true));
  writeStep(combine({body,face.Face()}),path);return;
 }
 if(which==L"invalid"){
  BRepBuilderAPI_MakePolygon rim;
  for(auto p:vector<gp_Pnt>{{14,0,0},{20,5,0},{14,5,0},{20,0,0}})rim.Add(p);
  rim.Close();
  BRepBuilderAPI_MakeFace face(gp_Pln(gp_Pnt(0,0,0),gp_Dir(0,0,1)),rim.Wire(),true);
  writeStep(combine({body,face.Face()}),path);return;
 }
 writeStep(body,path,spatial);
}
// Inject four independent planar faces around the square through-hole
// directly before the production integration step.
static Shape splitRim(const Shape&input,const Mesh&m,const Opt&o,J&info){
 wchar_t mode[32]={};
 GetEnvironmentVariableW(L"ROUNDTRIP_FIXTURE",mode,32);
 if(wstring(mode)==L"single_shell"){
  BRepBuilderAPI_Sewing sew(1.e-7);
  for(TopExp_Explorer it(input,TopAbs_FACE);it.More();it.Next()){
   const auto&face=TopoDS::Face(it.Current());
   auto plane=BRepAdaptor_Surface(face).Plane();
   if(abs(plane.Axis().Direction().Z())>.99&&plane.Location().Z()>3.99){
    BRepBuilderAPI_MakePolygon rim;
    for(auto p:vector<gp_Pnt>{{0,0,4},{10,0,4},{10.0002,8,4},{0,8,4}})rim.Add(p);
    rim.Close();sew.Add(BRepBuilderAPI_MakeFace(rim.Wire()).Face());
   }else sew.Add(face);
  }
  sew.Perform();auto shell=sew.SewedShape();
  if(bodyCounts(shell).at("open_shells")!=1||bodyCounts(shell).at("surface_bodies")!=1)
    throw runtime_error("Missing fixture seam");
  return integrate(shell,m,o,info);
 }
 if(wstring(mode)==L"near_seam"||wstring(mode)==L"large_gap"){
  vector<Shape> faces;
  for(TopExp_Explorer it(input,TopAbs_FACE);it.More();it.Next()){
   auto face=it.Current();
   if(faces.empty()){
    gp_Trsf shift;double d=wstring(mode)==L"near_seam"?.0002:.1;
    shift.SetTranslation(gp_Vec(d,d,d));
    face=face.Moved(TopLoc_Location(shift));
   }
   faces.push_back(face);
  }
  return integrate(combine(faces),m,o,info);
 }
 if(wstring(mode)!=L"split_rim")return integrate(input,m,o,info);
 gp_Pnt a[]={{0,0,0},{10,0,0},{10,10,0},{0,10,0}};
 gp_Pnt b[]={{3,3,0},{7,3,0},{7,7,0},{3,7,0}};
 vector<Shape> parts;
 for(int i=0;i<4;i++){
  int j=(i+1)%4;
  BRepBuilderAPI_MakePolygon w;
  for(auto p:{a[i],a[j],b[j],b[i]})w.Add(p);
  w.Close();
  parts.push_back(BRepBuilderAPI_MakeFace(w.Wire(),true).Face());
 }
 return integrate(combine(parts),m,o,info);
}
#define integrate splitRim
#undef NOMINMAX
#define writeStep writeFixture
#include "../src/main.cpp"
