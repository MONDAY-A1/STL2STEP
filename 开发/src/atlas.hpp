#pragma once
#include "domains.hpp"
#include <Geom_Surface.hxx>
namespace domains{
using UV=Eigen::Vector2d;
struct Chart{
 Model f;int apex=-1;
 V x,y; // local transverse directions
 Handle(Geom_Surface) surf;
 Ids faces;vector<Ids> loops;double residual=0,vRef=0;
 UV uv(V p)const{
  V d=p-f.c;double w=d.dot(f.a),s=d.dot(x),t=d.dot(y);
  if(f.k==PL||f.k==FREE)return {s,t};
  double u=atan2(t,s);
  if(f.k==CO)w*=hypot(1.,f.s);
  if(f.k==SP)w=atan2(w,hypot(s,t));
  if(f.k==TO)w=vRef+remainder(atan2(w,hypot(s,t)-f.r)-vRef,2*pi);
  return {u,w};
 }
 V pos(UV p)const{return vec(surf->Value(p.x(),p.y()));}
 V normal(V p)const{
  if(f.k!=FREE)return f.grad(p);
  gp_Pnt q;gp_Vec du,dv;UV h=uv(p);surf->D1(h.x(),h.y(),q,du,dv);
  auto n=du.Crossed(dv);return V(n.X(),n.Y(),n.Z()).normalized();
 }
};
vector<Chart> charts(const Seg&,const Opt&,const vector<Patch>&,J&);
}
