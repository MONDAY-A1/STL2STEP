#pragma once
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <vector>
#include <numeric>
#include <optional>
#include <queue>
#include <sstream>
#include <unordered_map>
#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>
#include <gp_Dir.hxx>
#include <Standard_Failure.hxx>
namespace fs=std::filesystem;
using namespace std;
using V=Eigen::Vector3d;
using M=Eigen::Matrix3d;
using J=nlohmann::json;
using Tri=array<int,3>;
using Edge=pair<int,int>;
using Ids=vector<int>;
using Shape=TopoDS_Shape;
inline string str(const fs::path&p){auto s=p.u8string();return string((char*)s.data(),s.size());}
inline gp_Pnt pt(V a){return {a.x(),a.y(),a.z()};}
inline gp_Dir dir(V a){return {a.x(),a.y(),a.z()};}
inline V vec(gp_Pnt p){return {p.X(),p.Y(),p.Z()};}
inline J xyz(V p){return J::array({p.x(),p.y(),p.z()});}
inline Edge key(int a,int b){return minmax(a,b);}
inline constexpr double pi=3.141592653589793;
inline constexpr char version[]="2.1.0";
struct Mesh {
 Ids kind;vector<V> p,n;vector<Tri> t,adj;vector<double> area;
 V lo,hi;double eps=0,vol=0;int open=0,nonman=0,removed=0,flips=0;
 void init(); vector<Mesh> parts()const; J info()const;
};
Mesh loadStl(const fs::path&,double);
struct Region{Ids faces;vector<Ids> loops;bool flat;int seed;};
struct Seg {
 const Mesh&m;vector<Region> r;Ids id,plane;vector<Ids> panels;
 Seg(const Mesh&,bool smooth=false);
 vector<Ids> loops(const Ids&)const;
 Ids points(const Ids&)const;
 int across(int a,int b)const;
 map<Edge,int> owner;
};
struct Ring{V c,ax;double r,err;};
optional<Ring> circle(const Mesh&,const Ids&,V,double);
optional<Ring> circle(const Mesh&,const Ids&,double);
inline constexpr double curvedTarget=.10;
struct Opt {bool broad=false;double tol=.02,scale=1;bool industrial=true,constraints=true,keepSurfaces=false,quick=false,quickPatch=false;};
void verifyCountersinks(const Shape&,J&,double);
Shape countersinks(const Seg&,const Opt&,J&);
Shape stock(const Seg&,const Opt&,J&);
Shape industrialPrism(const Mesh&,const Opt&,J&);
Shape sections(const Mesh&,const Opt&,J&);
Shape loftGrid(const Seg&,const Region&,const Opt&,J&);
Shape screwSweep(const Mesh&,const Opt&,J&);
Shape rebuild(const Mesh&,const Opt&,J&);
Shape quickRebuild(const Mesh&,const Opt&,J&);
struct Stats{double mx=0,rms=0,p95=0;V at=V::Zero();int count=0;J json()const;};
struct Measure{Stats forward,reverse,vertices;J json()const;};
// One entry per topological face in the same order as the display mesh.
struct FaceSpan {int kind,triangles;};
using FaceSpans=vector<FaceSpan>;
Mesh triangulate(const Shape&,double,FaceSpans* spans=nullptr);
Mesh verifyLoft(const Shape&,double,int&,FaceSpans* spans=nullptr);
J coverage(const Mesh&,const Mesh&,double);
int constrain(Mesh&,double);
Measure compare(const Mesh&,const Mesh&,int,double tolerance=0,J*markers=nullptr,double curveTolerance=curvedTarget);
Shape readStep(const fs::path&);
void writeStep(const Shape&,const fs::path&,bool spaceCurvesOnly=false,const map<int,string>*faceNames=nullptr);
J describe(const Shape&,bool bounds=true);
bool validSolid(const Shape&);
Shape combine(const vector<Shape>&);
void progress(int,const string&);

J bodyCounts(const Shape&);
Shape integrate(const Shape&,const Mesh&,const Opt&,J&);
Shape roundedBands(const Mesh&,const Opt&,J&);

// Absolute limits on radial sample error. Never use these for edge sewing.
inline constexpr double arcPreferred=.05, arcLimit=.09999;
optional<Ring> roundFit(const Mesh&,const Ids&points,const Ids&base,const Ids&top,V axis,double&topRadius);

inline double arcAllowance(double r){return min(arcLimit,.035*r);}

// Recovery is per component and never changes the measured STL.
bool mendCracks(Mesh&,J&);
bool smoothSpikes(Mesh&,J&);
