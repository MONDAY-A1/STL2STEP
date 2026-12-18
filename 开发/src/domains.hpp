#pragma once
#include "core.hpp"
namespace domains {
enum Kind{PL,CY,CO,SP,TO,FREE};
struct Model{
 Kind k=FREE; V c=V::Zero(),a=V::UnitZ();double r=0,s=0;
 double distance(V p)const{
  V d=p-c;double z=d.dot(a);
  switch(k){
   case PL:return z;
   case CY:return d.cross(a).norm()-r;
   case CO:return (d.cross(a).norm()-r-z*s)/hypot(1.,s);
   case SP:return d.norm()-r;
   case TO:return hypot(d.cross(a).norm()-r,z)-s;
   default:return 1e10;
  }
 }
 V grad(V p)const{
  V d=p-c;double z=d.dot(a);V x=d-z*a;
  if(k==PL)return a;if(k==SP)return d.normalized();
  if(k==CO)return (x.normalized()-a*s).normalized();
  if(k==TO)return (x-r*x.normalized()+z*a).normalized();
  return x.normalized();
 }
};
struct Patch{Ids faces;Model model;};
vector<Patch> partition(const Seg&,const Opt&);
Shape reconstruct(const Seg&,const Opt&,J&);
}
