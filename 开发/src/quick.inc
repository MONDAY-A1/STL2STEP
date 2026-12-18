// Independent, bounded reconstruction for reference geometry. This file is
// included by rebuild.cpp to share the exact same analytic and trim builders.
#include "chart.hpp"
#include <GCE2d_MakeSegment.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
namespace {
template<class F> Shape quickTry(F build){
 try{
  Shape face=build();
  if(!face.IsNull()&&TopExp_Explorer(face,TopAbs_FACE).More()&&BRepCheck_Analyzer(face).IsValid())
   return face;
 }catch(const Standard_Failure&){}catch(const runtime_error&){}
 return {};
}

struct QuickRun{
 const Mesh&m;const Opt&o;J&log;
 double total;
 int planar=0,keptPlanar=0,projected=0,separated=0;
 int missed=0,patched=0,missingTris=0,patchTris=0,graphs=0,attempts=0;
 double missingArea=0,patchArea=0;
 vector<Shape> output;
 QuickRun(const Mesh&mesh,const Opt&opt,J&j):m(mesh),o(opt),log(j),
   total(accumulate(m.area.begin(),m.area.end(),0.)){
  log["strategy"]="quick_regions";
 }
 double area(const Ids&faces)const{
  double a=0;for(int t:faces)a+=m.area[t];return a;
 }
 void record(const Ids&faces,const char*why,bool filled=false){
  double a=area(faces);
  if(filled){patchTris+=faces.size();patchArea+=a;++patched;}
  else{missingTris+=faces.size();missingArea+=a;++missed;}
  if(!log.contains("region_reasons"))log["region_reasons"]=J::object();
  auto&reasons=log["region_reasons"];
  reasons[why]=reasons.value(why,0)+1;
  if(missed+patched>128)return;
  V lo=m.p[m.t[faces.front()][0]],hi=lo;
  for(int t:faces)for(int v:m.t[t]){lo=lo.cwiseMin(m.p[v]);hi=hi.cwiseMax(m.p[v]);}
  log["changes"].push_back({{"action",filled?"planar_patch":"omit"},{"reason",why},
    {"triangles",faces.size()},{"area_mm2",a},{"min_mm",xyz(lo)},{"max_mm",xyz(hi)}});
 }
 void summary(){
  log["planar_regions"]=planar;log["kept_planar_regions"]=keptPlanar;
  log["invalid_planar_regions"]=planar-keptPlanar;log["projected_planes"]=projected;
  log["separated_planes"]=separated;
  log["omitted_regions"]=missed;log["patched_regions"]=patched;
  log["omitted_triangles"]=missingTris;log["patched_triangles"]=patchTris;
  log["kept_triangles"]=m.t.size()-missingTris-patchTris;
  log["source_area_mm2"]=total;log["omitted_area_mm2"]=missingArea;log["patched_area_mm2"]=patchArea;
  log["graph_patches"]=graphs;log["changes_truncated"]=missed+patched>128;
 }
 // Only replace a shallow disc which was actually present in the input.
 // The rim must be shared with retained neighbours on every edge. No scans
 // for holes on the resulting shell, so existing open boundaries stay open.
 Shape cap(Builder&b,const Region&z,const vector<bool>&present){
  if(z.loops.size()!=1||z.flat||z.faces.size()<4)return {};
  const auto&q=z.loops.front();
  if(q.size()<3||q.size()>512)return {};
  V p=m.p[q.front()],n=V::Zero(),lo=p,hi=p;
  set<int> seen;
  for(size_t k=0;k<q.size();++k){
   int a=q[k],c=q[(k+1)%q.size()],j=b.g.across(a,c);
   if(j<0||!present[j]||!seen.insert(a).second)return {};
   n+=(m.p[a]-p).cross(m.p[c]-p);
   lo=lo.cwiseMin(m.p[a]);hi=hi.cwiseMax(m.p[a]);
  }
  double width=(hi-lo).norm();
  if(n.norm()<width*width*.005||width<10*m.eps)return {};
  n.normalize();
  for(int a:q)if(abs(n.dot(m.p[a]-p))>b.tol)return {};
  for(int t:z.faces){
   if(n.dot(m.n[t])<.35)return {};
   for(int a:m.t[t])if(abs(n.dot(m.p[a]-p))>width*.06)return {};
  }
  auto w=b.contour(q,n);
  BRepBuilderAPI_MakeFace patch(gp_Pln(pt(p),dir(n)),w,true);
  if(!patch.IsDone())return {};
  GProp_GProps props;BRepGProp::SurfaceProperties(patch.Shape(),props);
  if(abs(props.Mass()/area(z.faces)-1)>.12)return {};
  return patch.Shape();
 }
 // One cubic height graph per broad, single-valued region. Fit a bounded
 // sample, check every source vertex and trim in parameter space. Never
 // recursively carve a poor fit into small faceted B-splines.
 Shape graph(const Seg&g,const Region&z){
  if(z.faces.size()<12||z.loops.size()!=1||z.loops[0].size()>8192||attempts>=32)return {};
  V n=V::Zero();
  for(int t:z.faces)n+=m.area[t]*m.n[t];
  if(n.norm()<m.eps*m.eps)return {};
  n.normalize();for(int t:z.faces)if(n.dot(m.n[t])<.26)return {};
  ++attempts;
  auto pts=g.points(z.faces);auto q=z.loops.front();
  if(pts.size()<=q.size()+2)return {};
  V origin=m.p[q.front()],u=n.unitOrthogonal(),v=n.cross(u);
  V lo=origin,hi=origin;
  Ids sample;size_t stride=(pts.size()+1499)/1500;
  for(size_t k=0;k<pts.size();++k){
   auto&p=m.p[pts[k]];lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);
   if(k%stride==0)sample.push_back(pts[k]);
  }
  double limit=max(o.tol,min(.5,(hi-lo).norm()*.003)),residual;
  if(q.size()>192){
   // Reduce an oversampled trim, never the verification mesh. Select the
   // farthest point from each chord until the allowed drift is met.
   int n=q.size();vector<bool> keep(n);
   vector<Edge> stack{{0,n}};
   while(!stack.empty()){
    auto [a,b]=stack.back();stack.pop_back();keep[a]=true;
    V p=m.p[q[a]],d=m.p[q[b%n]]-p;double largest=limit*.5;
    int split=-1;
    for(int k=a+1;k<b;++k){
     V delta=m.p[q[k]]-p;
     double error=(delta-d*clamp(delta.dot(d)/max(1.e-20,d.squaredNorm()),0.,1.)).norm();
     if(error>largest){largest=error;split=k;}
    }
    if(split>=0){stack.emplace_back(a,split);stack.emplace_back(split,b);}
   }
   Ids reduced;
   for(int k=0;k<n;++k)if(keep[k])reduced.push_back(q[k]);
   if(reduced.size()<3||reduced.size()>192)return {};
   q=move(reduced);
  }
  auto surface=graphChart(m,sample,q,origin,u,v,limit,residual);
  if(surface.IsNull()||residual>limit)return {};
  auto uv=[&](int id){V d=m.p[id]-origin;return gp_Pnt2d(d.dot(u),d.dot(v));};
  for(int id:pts){
   auto p=uv(id);
   if((vec(surface->Value(p.X(),p.Y()))-m.p[id]).norm()>limit)return {};
  }
  BRepBuilderAPI_MakeWire loop;
  for(size_t k=0;k<q.size();++k){
   auto a=uv(q[k]),b=uv(q[(k+1)%q.size()]);
   if(a.Distance(b)<1e-7)return {};
   auto seg=GCE2d_MakeSegment(a,b).Value();
   loop.Add(BRepBuilderAPI_MakeEdge(seg,surface).Edge());
   if(!loop.IsDone())return {};
  }
  BRepBuilderAPI_MakeFace face(surface,loop.Wire(),true);
  if(!face.IsDone()||!BRepLib::BuildCurves3d(face.Shape()))return {};
  return face.Shape();
 }
 // Closed organic components have no single UV rim. Use at most six
 // projection directions and retain only substantial connected patches.
 void splitSkin(const Seg&g,const Region&z){
  Ids side(m.t.size(),-1);
  for(int t:z.faces){
   int k=0;m.n[t].cwiseAbs().maxCoeff(&k);
   side[t]=k*2+(m.n[t][k]<0);
  }
  for(int seed:z.faces)if(side[seed]>=0){
   int label=side[seed];side[seed]=-1;Ids group{seed};
   for(size_t k=0;k<group.size();++k)for(int a:m.adj[group[k]])
    if(a>=0&&side[a]==label){side[a]=-1;group.push_back(a);}
   Shape f;
   if(group.size()>=12&&area(group)>=total*.005&&attempts<32){
    Region r{group,g.loops(group),false,seed};
    f=quickTry([&]{return graph(g,r);});
   }
   if(f.IsNull())record(group,"unsupported_skin");
   else{output.push_back(f);++graphs;}
  }
 }
 // Resolve translated, matching closed rims into a few long lines and
 // circular arcs. Only accept full coverage by the swept profile.
 Shape sweep(const Region&z,vector<Border>&bounds){
  if(z.loops.size()!=2)return {};
  const auto&a=z.loops[0];const auto&b=z.loops[1];int n=int(a.size());
  if(n<12||n>512||b.size()!=a.size()||z.faces.size()!=2*a.size())return {};
  V delta=V::Zero();for(int i=0;i<n;++i)delta+=m.p[b[i]]-m.p[a[i]];
  delta/=n;double h=delta.norm(),eps=m.eps*6;
  if(h<eps*10)return {};
  int offset=0;
  while(offset<n&&(m.p[a[0]]+delta-m.p[b[offset]]).norm()>eps)++offset;
  if(offset==n)return {};
  V axis=delta/h;
  int start=0;double longest=0;
  for(int i=0;i<n;++i){
   if((m.p[a[i]]+delta-m.p[b[(offset-i+n)%n]]).norm()>eps||
        abs((m.p[a[i]]-m.p[a[0]]).dot(axis))>eps)return {};
   double len=(m.p[a[(i+1)%n]]-m.p[a[i]]).norm();
   if(len>longest){longest=len;start=i;}
  }
  auto point=[&](int i)->const V&{return m.p[a[(start+i)%n]];};
  vector<Shape> strips;
  int arcs=0;
  for(int i=0;i<n;){
   if(strips.size()>=24)return {};
   int end=i+1;
   Ids chain;
   for(int j=i;j<=n;++j){
    chain.push_back(a[(start+j)%n]);
    if(j<i+4)continue;
    auto fit=circle(m,chain,axis,eps);
    if(!fit||fit->r<eps*10)break;
    V x=point(j-1)-fit->c,y=point(j)-fit->c;
    if(x.dot(y)<.85*fit->r*fit->r)break;
    if((point(j)-point(i)).norm()>eps)end=j;
   }
   TopoDS_Edge edge;
   if(end>i+1){
    auto arc=GC_MakeArcOfCircle(pt(point(i)),pt(point((i+end)/2)),pt(point(end))).Value();
    edge=BRepBuilderAPI_MakeEdge(arc).Edge();++arcs;
    Ids lower,upper;
    for(int j=i;j<=end;++j){
     int k=(start+j)%n;
     lower.push_back(a[k]);upper.push_back(b[(offset-k+n)%n]);
    }
    auto fit=circle(m,lower,axis,eps);if(!fit)return {};
    bounds.push_back({lower,*fit,false});fit->c+=delta;
    bounds.push_back({upper,*fit,false});
   }else{
    if((point(i+1)-point(i)).norm()<longest*.05)return {};
    edge=BRepBuilderAPI_MakeEdge(pt(point(i)),pt(point(i+1))).Edge();
   }
   strips.push_back(BRepPrimAPI_MakePrism(edge,gp_Vec(delta.x(),delta.y(),delta.z())).Shape());
   i=end;
  }
  if(!arcs||strips.size()*2>=a.size())return {};
  auto shape=combine(strips);GProp_GProps properties;
  BRepGProp::SurfaceProperties(shape,properties);
  if(abs(properties.Mass()/area(z.faces)-1)>.02)return {};
  return shape;
 }
 // Smooth segmentation can join a real plane to a fillet. Separate its
 // coplanar support before fitting a freeform surface. Repeated narrow
 // strips with similar neighbours are tessellation, not independent flats.
 void separatePlanes(Seg&g){
  vector<double> sizes;
  for(auto&q:g.panels)sizes.push_back(area(q));
  vector<bool> protect(g.panels.size()),seen(m.t.size());
  Builder probe(g,o,log);
  vector<Region> result;
  for(auto&z:g.r){
   if(z.flat){result.push_back(move(z));continue;}
   Ids candidates;
   // In a shallow corrugation the panels on opposite sides of a fold
   // have the same normal. In a curved strip they keep turning instead.
   auto fold=[&](int p,const set<int>&adjacent){
    if(adjacent.size()!=2)return false;
    int l=*adjacent.begin(),r=*adjacent.rbegin();
    const auto&left=g.panels[l];const auto&right=g.panels[r];
    if(left.size()<2||right.size()<2||m.n[left.front()].dot(m.n[right.front()])<.999998)return false;
    V u=V::Zero(),v=V::Zero();
    for(int a:g.panels[p])for(int j=0;j<3;++j){
     int b=m.adj[a][j];if(b<0)continue;
     V edge=m.p[m.t[a][(j+1)%3]]-m.p[m.t[a][j]];
     if(g.plane[b]==l)u+=edge;
     if(g.plane[b]==r)v+=edge;
    }
    return u.dot(v)<-.9999*u.norm()*v.norm();
   };
   for(int t:z.faces){
    int p=g.plane[t];const auto&q=g.panels[p];
    if(t!=q.front()||q.size()<2)continue;
    set<int> adjacent;
    bool boundary=false;
    for(int a:q)for(int b:m.adj[a]){
     if(b<0||g.id[b]!=g.id[t])boundary=true;
     else if(g.plane[b]!=p)adjacent.insert(g.plane[b]);
    }
    double largest=0;
    for(int j:adjacent)largest=max(largest,sizes[j]);
    // A pair of faces meeting at one shallow fold, or a plane with
    // only one transition to irregular triangles, has no repeated band.
    bool end=adjacent.size()==1&&boundary;
    bool singleFold=end&&z.faces.size()==q.size()+g.panels[*adjacent.begin()].size();
    bool irregular=end&&g.panels[*adjacent.begin()].size()==1;
    // A triangulated plate can be bordered by several small blends.
    // Interior vertices distinguish a filled planar area from a strip.
    bool filled=false;
    if(q.size()>=3){
     auto loops=g.loops(q);size_t rim=0;
     for(auto&loop:loops)rim+=loop.size();
     filled=!loops.empty()&&(loops.size()>1||g.points(q).size()>rim);
    }
    if(fold(p,adjacent)){
     candidates.insert(candidates.end(),adjacent.begin(),adjacent.end());
     candidates.push_back(p);
    }else if(singleFold||irregular||filled||sizes[p]>largest*2.5||
       (q.size()>=3&&adjacent.size()>=3&&sizes[p]>largest*1.25))
     candidates.push_back(p);
   }
   if(candidates.empty()){result.push_back(move(z));continue;}
   // A valid complete analytic region already accounts for all of its
   // faces. Keep it intact even with very uneven STL sampling.
   if(z.faces.size()>=6){
    auto whole=quickTry([&]{
     auto a=probe.lathe(z);if(a.shape.IsNull())a=probe.band(z);
     if(a.shape.IsNull()&&z.faces.size()>=18)a.shape=sweep(z,a.borders);
     return a.shape;
    });
    if(!whole.IsNull()){result.push_back(move(z));continue;}
   }
   sort(candidates.begin(),candidates.end());
   candidates.erase(unique(candidates.begin(),candidates.end()),candidates.end());
   for(int p:candidates){
    const auto&q=g.panels[p];protect[p]=true;
    result.push_back({q,g.loops(q),true,q.front()});++separated;
   }
   for(int t:z.faces)if(!protect[g.plane[t]]&&!seen[t]){
    Ids q{t};seen[t]=true;
    for(size_t k=0;k<q.size();++k)for(int b:m.adj[q[k]])
     if(b>=0&&!seen[b]&&!protect[g.plane[b]]&&g.id[b]==g.id[t]&&
        m.n[q[k]].dot(m.n[b])>.86){q.push_back(b);seen[b]=true;}
    result.push_back({q,g.loops(q),false,t});
   }
  }
  g.r=move(result);
  for(int i=0;i<int(g.r.size());++i)for(int t:g.r[i].faces)g.id[t]=i;
 }
 // If sharing analytic trim curves failed, retry the original loops on
 // their own plane. Do not bridge missing edges or discard inner loops.
 Shape independentPlane(const Region&z){
  if(z.loops.empty())return {};
  V normal=V::Zero(),origin=V::Zero();
  const double a=area(z.faces);
  for(int t:z.faces){
   normal+=m.area[t]*m.n[t];
   for(int v:m.t[t])origin+=m.area[t]*m.p[v]/3;
  }
  if(normal.norm()<.99999*a)return {};
  origin/=a;normal.normalize();
  auto point=[&](int v){
   double gap=(m.p[v]-origin).dot(normal);
   if(abs(gap)>min(o.tol,4*m.eps))throw runtime_error("Nonplanar rim");
   return pt(m.p[v]-gap*normal);
  };
  int outer=-1;vector<TopoDS_Wire> wires;
  for(auto&q:z.loops){
   BRepBuilderAPI_MakeWire w;V sum=V::Zero();
   for(size_t i=0;i<q.size();++i){
    int u=q[i],v=q[(i+1)%q.size()];
    sum+=(m.p[u]-origin).cross(m.p[v]-origin);
    w.Add(BRepBuilderAPI_MakeEdge(point(u),point(v)).Edge());
    if(!w.IsDone())return {};
   }
   if(sum.dot(normal)>0){
    if(outer>=0)return {};
    outer=int(wires.size());
   }
   wires.push_back(w.Wire());
  }
  if(outer<0)return {};
  BRepBuilderAPI_MakeFace face(gp_Pln(pt(origin),dir(normal)),wires[outer],true);
  for(int i=0;i<int(wires.size());++i)if(i!=outer)face.Add(wires[i]);
  if(!face.IsDone())return {};
  GProp_GProps props;BRepGProp::SurfaceProperties(face.Shape(),props);
  if(abs(props.Mass()/a-1)>1e-5)return {};
  return face.Shape();
 }
 Shape regions(){
  Seg g(m,true);separatePlanes(g);Builder b(g,o,log);int count=g.r.size();
  log["regions"]=count;Ids order(count);iota(order.begin(),order.end(),0);
  vector<double> areas;for(auto&z:g.r)areas.push_back(area(z.faces));
  stable_sort(order.begin(),order.end(),[&](int i,int j){return areas[i]>areas[j];});
  vector<bool> present(count);Ids failed;
  for(int i:order){
   auto&z=g.r[i];
   if(z.flat||z.faces.size()<6)continue;
   auto&patch=b.patches[i];
   Shape s=quickTry([&]{
    patch=b.lathe(z);if(patch.shape.IsNull())patch=b.band(z);
    return patch.shape;
   });
   if(s.IsNull()&&z.faces.size()>=18){
    patch={};
    s=quickTry([&]{return sweep(z,patch.borders);});
    if(!s.IsNull()){
     patch.shape=s;log["swept_regions"]=log.value("swept_regions",0)+1;
    }
   }
   if(s.IsNull()){patch={};continue;}
   for(auto&e:patch.borders){
    int index=b.table.size();b.table.push_back(e);
    for(size_t k=0;k<e.points.size()-(!e.full);++k)
     b.borders[key(e.points[k],e.points[(k+1)%e.points.size()])]=index;
   }
  }
  for(int i:order){
   auto&z=g.r[i];Shape f=b.patches[i].shape;
   if(z.flat){
    ++planar;
    f=quickTry([&]{return b.plane(z.faces,z.loops);});
    if(f.IsNull()){
     f=quickTry([&]{return independentPlane(z);});
     if(!f.IsNull())++projected;
    }
    if(!f.IsNull())++keptPlanar;
   }
   else if(f.IsNull()&&z.faces.size()>=18){
    f=quickTry([&]{return loftGrid(g,z,o,log);});
   }
   if(f.IsNull()&&!z.flat){
    f=quickTry([&]{return graph(g,z);});
    if(!f.IsNull())++graphs;
   }
   if(f.IsNull()){failed.push_back(i);continue;}
   present[i]=true;output.push_back(f);
  }
  for(int i:failed){
   auto&z=g.r[i];Shape f;
   if(o.quickPatch)f=quickTry([&]{return cap(b,z,present);});
   if(!f.IsNull()){output.push_back(f);record(z.faces,"shallow_closed_rim",true);}
   else if(!z.flat&&areas[i]>=total*.4&&z.faces.size()>=96)splitSkin(g,z);
   else record(z.faces,z.flat?"invalid_plane":"unsupported_surface");
  }
  if(output.empty())return {};
  // Consolidation now also runs for open, partial and large components.
  return combine(output);
 }
 Shape run(){
  auto body=quickTry([&]{return primitive(m,o,log);});
  if(body.IsNull()&&!m.open)body=quickTry([&]{return rotational(m,o,log);});
  if(body.IsNull())body=roundedBands(m,o,log);
  if(body.IsNull()&&o.industrial)body=industrialPrism(m,o,log);
  if(body.IsNull()&&m.t.size()>=48){
   J entry=J::object();body=quickTry([&]{return sections(m,o,entry);});
   if(!body.IsNull())log=move(entry);
  }
  if(body.IsNull()&&!o.industrial)body=industrialPrism(m,o,log);
  return body.IsNull()?regions():body;
 }
};
}
Shape quickRebuild(const Mesh&m,const Opt&o,J&log){
 QuickRun task(m,o,log);Shape result;
 try{result=task.run();}
 catch(const Standard_Failure&){log["component_error"]="kernel_failure";}
 catch(const runtime_error&e){log["component_error"]=e.what();}
 if(result.IsNull()&&task.missingTris!=int(m.t.size())){
  auto why=log.value("component_error","not_reconstructed");
  log={{"component_error",why}};QuickRun skip(m,o,log);Ids all(m.t.size());iota(all.begin(),all.end(),0);
  skip.record(all,"component_failure");skip.summary();
 }else task.summary();
 return result;
}
