#include "core.hpp"
#include <cstring>
Mesh loadStl(const fs::path&file,double scale){
 ifstream in(file,ios::binary|ios::ate);
 if(!in)throw runtime_error("Cannot read STL");
 auto size=in.tellg(); if(size<15||size>800000000)throw runtime_error("Unsupported STL size");
 in.seekg(80);uint32_t count=0;in.read((char*)&count,4);
 Mesh m;map<array<double,3>,int> idx;set<Tri> seen;
 auto insert=[&](V a,V b,V c){
  Tri tr;int i=0;
  for(V v:{a,b,c}){
   if(!v.allFinite()||v.norm()>1e9)throw runtime_error("Invalid coordinates");
   auto [it,newp]=idx.emplace(array<double,3>{v.x(),v.y(),v.z()},m.p.size());
   if(newp)m.p.push_back(scale*v);
   tr[i++]=it->second;
  }
  Tri k=tr;sort(k.begin(),k.end());
  if((b-a).cross(c-a).norm()*scale*scale<1e-13||!seen.insert(k).second){m.removed++;return;}
  m.t.push_back(tr);
 };
 if((uint64_t)size==84ULL+50ULL*count){
  for(unsigned i=0;i<count;i++){float d[12];in.read((char*)d,48);in.ignore(2);
   auto v=[&](int k){return V(d[k],d[k+1],d[k+2]);};insert(v(3),v(6),v(9));}
 }else{
  in.clear();in.seekg(0);string w;V v[3];int k=0;bool end=false;
  while(in>>w){
   if(w=="vertex"){if(!(in>>v[k][0]>>v[k][1]>>v[k][2]))throw runtime_error("Bad STL vertex");
    if(++k==3){insert(v[0],v[1],v[2]);k=0;}}
   else if(w=="endsolid")end=true;
  }
  if(k||!end)throw runtime_error("Invalid or truncated STL");
 }
 if(m.t.empty())throw runtime_error("Empty STL");
 m.init();return m;
}
void Mesh::init(){
 lo=hi=p[0];for(auto &v:p){lo=lo.cwiseMin(v);hi=hi.cwiseMax(v);}
 eps=clamp((hi-lo).norm()*2e-7,1e-7,0.0002);
 int nf=t.size();adj.assign(nf,{-1,-1,-1});open=nonman=0;
 map<Edge,pair<int,int>> table;
 for(int i=0;i<nf;i++)for(int j=0;j<3;j++){
  auto [it,fresh]=table.emplace(key(t[i][j],t[i][(j+1)%3]),make_pair(i,j));
  if(fresh)continue;
  auto [a,b]=it->second;
  if(adj[a][b]==-1){adj[i][j]=a;adj[a][b]=i;continue;}
  // An edge with three or more uses has no unique opposite triangle.
  // Break *all* pairs here, independent of triangle ordering. Only -1 is open.
  if(adj[a][b]!=-2){
   ++nonman;
   int second=adj[a][b];
   for(int k=0;k<3;k++)if(adj[second][k]==a)adj[second][k]=-2;
   adj[a][b]=-2;
  }
  adj[i][j]=-2;
 }
 Ids sign(nf);vol=0;
 for(int i=0;i<nf;i++)if(!sign[i]){
  sign[i]=1;Ids q{i};double v=0;
  for(size_t l=0;l<q.size();l++){
   int a=q[l];auto &u=t[a];v+=sign[a]*(p[u[0]]-lo).dot((p[u[1]]-lo).cross(p[u[2]]-lo))/6;
   for(int j=0;j<3;j++){
    int b=adj[a][j];if(b<0){if(b==-1)++open;continue;}if(sign[b])continue;
    for(int k=0;k<3;k++)if(t[b][k]==u[j])sign[b]=t[b][(k+1)%3]==u[(j+1)%3]?-sign[a]:sign[a];
    q.push_back(b);
   }
  }
  if(v<0)for(int a:q)sign[a]*=-1;
  vol+=abs(v);
 }
 area.resize(nf);n.resize(nf);
 for(int i=0;i<nf;i++){
  auto&u=t[i];if(sign[i]<0){swap(u[1],u[2]);swap(adj[i][0],adj[i][2]);flips++;}
  V x=(p[u[1]]-p[u[0]]).cross(p[u[2]]-p[u[0]]);area[i]=x.norm()/2;n[i]=x.normalized();
 }
}
J Mesh::info()const{return {{"triangles",t.size()},{"vertices",p.size()},{"open_edges",open},{"non_manifold",nonman},{"removed",removed},{"flipped",flips},{"mesh_volume",vol},{"min_mm",xyz(lo)},{"max_mm",xyz(hi)}};}
vector<Mesh> Mesh::parts()const{
 vector<Mesh> out;vector<bool> vis(t.size());
 for(int a=0;a<(int)t.size();a++)if(!vis[a]){
  Mesh m;unordered_map<int,int> ix;Ids q;
  // A second path around a junction can reach three sheets inside one
  // component. Limit each local edge to two uses and retain deferred faces
  // in a separate sheet. Every source triangle is assigned exactly once.
  map<Edge,int> used;
  auto append=[&](int f){
   if(f<0||vis[f])return;
   if(nonman){
    Edge keys[3];int count=0;
    for(int k=0;k<3;k++)if(adj[f][k]==-2){
     auto e=key(t[f][k],t[f][(k+1)%3]);
     if(used[e]>=2)return;
     keys[count++]=e;
    }
    for(int k=0;k<count;k++)++used[keys[k]];
   }
   vis[f]=true;q.push_back(f);
  };
  append(a);
  for(size_t i=0;i<q.size();i++)for(int h:adj[q[i]])append(h);
  sort(q.begin(),q.end());
  for(size_t i=0;i<q.size();i++){
   auto u=t[q[i]];for(int&v:u){auto [it,f]=ix.emplace(v,m.p.size());if(f)m.p.push_back(p[v]);v=it->second;}
   m.t.push_back(u);
  }
  m.init();out.push_back(move(m));
 }return out;
}
Seg::Seg(const Mesh&x,bool smooth):m(x){
 int n=m.t.size();Ids order(n);iota(order.begin(),order.end(),0);
 stable_sort(order.begin(),order.end(),[&](int i,int j){return m.area[i]>m.area[j];});
 for(int i=0;i<n;i++)for(int j=0;j<3;j++)owner[{m.t[i][j],m.t[i][(j+1)%3]}]=i;
 auto grow=[&](Ids&label,auto cond,auto save){
  label.assign(n,-1);int k=0;
  for(int seed:order)if(label[seed]<0){
   Ids q{seed};label[seed]=k;
   for(size_t i=0;i<q.size();i++){int a=q[i];for(int b:m.adj[a])if(b>=0&&label[b]<0&&cond(seed,a,b)){label[b]=k;q.push_back(b);}}
   save(q);++k;
  }
 };
 grow(plane,[&](int s,int a,int b){
  if(m.n[s].dot(m.n[b])<.999998)return false;
  for(int j:m.t[b])if(abs((m.p[j]-m.p[m.t[s][0]]).dot(m.n[s]))>m.eps*2)return false;
  return true;
 },[&](Ids&q){panels.push_back(move(q));});
 vector<bool> flat(panels.size());
 for(int i=0;i<(int)panels.size();i++){
  auto&q=panels[i];bool isolated=true;
  for(int a:q)for(int b:m.adj[a])if(b>=0&&plane[b]!=i&&m.n[a].dot(m.n[b])>.86)isolated=false;
  flat[i]=isolated||(!smooth&&q.size()>=5);
 }
 grow(id,[&](int s,int a,int b){
  if(flat[plane[a]]||flat[plane[b]])return plane[a]==plane[b];
  return m.n[a].dot(m.n[b])>.86;
 },[&](Ids&q){int a=q[0];r.push_back({q,loops(q),flat[plane[a]],a});});
}
int Seg::across(int a,int b)const{auto it=owner.find({b,a});return it==owner.end()?-1:id[it->second];}
Ids Seg::points(const Ids&faces)const{
 Ids pts;for(int i:faces)for(int j:m.t[i])pts.push_back(j);
 sort(pts.begin(),pts.end());pts.erase(unique(pts.begin(),pts.end()),pts.end());return pts;
}
vector<Ids> Seg::loops(const Ids&faces)const{
 set<int> f(faces.begin(),faces.end());multimap<int,int> links;
 for(int a:faces)for(int j=0;j<3;j++)if(!f.count(m.adj[a][j]))links.emplace(m.t[a][j],m.t[a][(j+1)%3]);
 vector<Ids> out;
 while(!links.empty()){
  int a=links.begin()->first;Ids q;
  do{auto it=links.find(a);if(it==links.end())return {};q.push_back(a);a=it->second;links.erase(it);}while(a!=q[0]);
  if(q.size()<3)return {};out.push_back(move(q));
 }return out;
}
optional<Ring> circle(const Mesh&m,const Ids&q,V ax,double tol){
 if(q.size()<5||ax.norm()<.9)return {};
 V cen=V::Zero();for(int i:q)cen+=m.p[i];cen/=q.size();
 V u=ax.unitOrthogonal(),v=ax.cross(u);
 M a=M::Zero();V b=V::Zero();
 for(int i:q){V d=m.p[i]-cen;V row(2*d.dot(u),2*d.dot(v),1);
  a+=row*row.transpose();b+=row*d.squaredNorm();}
 if(abs(a.determinant())<1e-14)return {};
 V sol=a.ldlt().solve(b);V c=cen+sol.x()*u+sol.y()*v;
 double r=0;for(int i:q)r+=(m.p[i]-c).norm();r/=q.size();
 double err=0;for(int i:q){V d=m.p[i]-c;err=max(err,hypot(d.dot(ax),d.norm()-r));}
 if(err>tol||r<1e-6||!isfinite(r))return {};
 return Ring{c,ax,r,err};
}
optional<Ring> circle(const Mesh&m,const Ids&q,double tol){
 if(q.size()<5)return {};V x=V::Zero();for(int i:q)x+=m.p[i];x/=q.size();
 M a=M::Zero();for(int i:q){V v=m.p[i]-x;a+=v*v.transpose();}
 Eigen::SelfAdjointEigenSolver<M> eig(a);return circle(m,q,eig.eigenvectors().col(0),tol);
}

// Check a full cylinder or cone independently from the optional industrial priors.
// A small radial residual alone is insufficient: test both rims and the
// interior separately and reject systematic taper, offset and ellipticity.
optional<Ring> roundFit(const Mesh&m,const Ids&points,const Ids&base,const Ids&top,V axis,double&topRadius){
 if(min(base.size(),top.size())<24||points.size()<48)return {};
 axis.normalize();
 auto a=circle(m,base,axis,arcLimit),b=circle(m,top,axis,arcLimit);
 if(!a||!b)return {};
 V delta=b->c-a->c;
 double height=delta.dot(axis);if(height<=m.eps*20)return {};
 V drift=delta-axis*height;
 if(drift.norm()>.015||abs(a->r-b->r)>height*5)return {};
 V center=a->c+.5*drift,x=axis.unitOrthogonal(),y=axis.cross(x);
 double radius=a->r;topRadius=b->r;
 if(abs(radius-topRadius)<=max(m.eps*6,1.e-5))topRadius=radius=(radius+topRadius)*.5;
 double slope=topRadius-radius;
 double worst=0,sum=0;
 struct Slice{
  int count=0;double bias=0;
 };
 array<Slice,16> slices{};
 for(int i:points){
  V d=m.p[i]-center;double h=d.dot(axis)/height;
  if(h< -m.eps*8/height||h>1+m.eps*8/height)return {};
  double err=d.cross(axis).norm()-(radius+slope*h);
  worst=max(worst,abs(err));sum+=err*err;
  if(worst>arcAllowance(min(radius,topRadius)))return {};
  auto&cell=slices[clamp(int(16*h),0,15)];cell.count++;cell.bias+=err;
 }
 if(!isfinite(sum)||sqrt(sum/points.size())>.075)return {};
 for(auto&s:slices)if(s.count>=12&&abs(s.bias/s.count)>.012)return {};
 bool extended=worst>arcPreferred;
 for(auto rim:{&base,&top}){
  vector<double> angles;angles.reserve(rim->size());
  double c2=0,s2=0;
  for(int i:*rim){
   V d=m.p[i]-center;
   double theta=atan2(d.dot(y),d.dot(x)),e=d.cross(axis).norm()-(rim==&base?radius:topRadius);
   angles.push_back(theta);c2+=e*cos(2*theta);s2+=e*sin(2*theta);
  }
  if(2*hypot(c2,s2)/rim->size()>max(.003,worst*.55))return {};
  sort(angles.begin(),angles.end());
  double prev=angles.back()-2*pi;
  for(double angle:angles){
   if(angle-prev>(extended?.32:.42)||angle-prev<1.e-8)return {};
   prev=angle;
  }
 }
 return Ring{center,axis,radius,worst};
}
