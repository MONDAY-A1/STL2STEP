#include "core.hpp"

// Close only uniquely paired crack lips within a single connected component.
// Rebuild adjacency from scratch and require every original facet to survive.
bool mendCracks(Mesh&m,J&log){
 if(m.nonman||m.open<4||m.open>40000)return false;
 const double gap=min(.005,(m.hi-m.lo).norm()*.0001);
 if(gap<1e-7)return false;
 set<int> rim;
 for(size_t i=0;i<m.t.size();++i)for(int j=0;j<3;++j)if(m.adj[i][j]==-1){
  rim.insert(m.t[i][j]);rim.insert(m.t[i][(j+1)%3]);
 }
 using Cell=array<long long,3>;
 map<Cell,Ids> cells;Ids mate(m.p.size(),-1);double worst=0;
 for(int i:rim){
  Cell c;for(int k=0;k<3;k++)c[k]=llround(floor((m.p[i][k]-m.lo[k])/gap));
  for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z){
   auto it=cells.find({c[0]+x,c[1]+y,c[2]+z});if(it==cells.end())continue;
   for(int j:it->second){
    double dist=(m.p[j]-m.p[i]).norm();if(dist>gap)continue;
    if(mate[i]>=0||mate[j]>=0)return false;
    mate[i]=j;mate[j]=i;worst=max(worst,dist);
   }
  }
  cells[c].push_back(i);
 }
 if(!worst)return false;
 Mesh copy;Ids index(m.p.size(),-1),votes(m.p.size());int paired=0;
 for(auto t:m.t)for(int v:t)votes[v]++;
 for(int i=0;i<int(m.p.size());++i){
  if(mate[i]>=0&&mate[i]<i){index[i]=index[mate[i]];paired++;continue;}
  index[i]=copy.p.size();
  V p=m.p[i];int j=mate[i];
  if(j>=0){
   if(votes[j]>votes[i])p=m.p[j];
   else if(votes[j]==votes[i])p=(p+m.p[j])*.5;
  }
  copy.p.push_back(p);
 }
 set<Tri> seen;
 for(size_t i=0;i<m.t.size();++i){
  auto t=m.t[i];for(int&v:t)v=index[v];
  V a=copy.p[t[0]],b=copy.p[t[1]],c=copy.p[t[2]];
  V n=(b-a).cross(c-a);
  if(n.dot(m.n[i])<.999*n.norm()||abs(n.norm()/(2*m.area[i])-1)>.015)return false;
  copy.t.push_back(t);sort(t.begin(),t.end());if(!seen.insert(t).second)return false;
 }
 copy.init();
 if(copy.open||copy.nonman||copy.vol<=0)return false;
 m=move(copy);log["crack"]={{"pairs",paired},{"max_gap_mm",worst}};return true;
}

namespace {
// Predict one point from an annulus around it, with the suspected sample
// excluded. A coherent ridge, step or crease must not pass this test.
optional<V> estimate(const Mesh&m,int id,const vector<Ids>&fan){
 const auto& star=fan[id];if(star.size()<5||star.size()>10)return {};
 V n=V::Zero();for(int f:star)n+=m.n[f]*m.area[f];
 if(n.norm()<1e-10)return {};
 n.normalize();
 double turn=1;for(int f:star)turn=min(turn,m.n[f].dot(n));
 if(turn>.988||turn<.30)return {};
 set<int> near,pts;
 for(int f:star)for(int v:m.t[f])if(v!=id)near.insert(v);
 if(near.size()!=star.size())return {};
 for(int v:near){
  if(fan[v].size()>12)return {};
  for(int f:fan[v]){
   if(find(m.t[f].begin(),m.t[f].end(),id)!=m.t[f].end())continue;
   if(m.n[f].dot(n)<.88)return {};
   for(int a:m.t[f])pts.insert(a);
  }
 }
 if(pts.size()<13||pts.size()>48)return {};
 V u=n.unitOrthogonal(),v=n.cross(u),p=m.p[id];
 double scale=0;
 for(int a:near)scale=max(scale,(m.p[a]-p).cross(n).norm());
 if(scale<.045||scale>8)return {};
 using Row=Eigen::Matrix<double,6,1>;
 Eigen::Matrix<double,6,6> A=Eigen::Matrix<double,6,6>::Zero();
 Row b=Row::Zero();
 auto basis=[&](V d)->Row{
  double x=d.dot(u)/scale,y=d.dot(v)/scale;
  Row row;row<<1,x,y,x*x,x*y,y*y;return row;
 };
 for(int a:pts){
  V d=m.p[a]-p;if(d.norm()>scale*3.5)return {};
  Row row=basis(d);A+=row*row.transpose();b+=row*d.dot(n);
 }
 auto ld=A.ldlt();if(ld.vectorD().minCoeff()<.01)return {};
 Row h=ld.solve(b);
 if(!h.allFinite()||abs(h[0])<.105||abs(h[0])>min(.65,scale*.85))return {};
 double noise=0;
 for(int a:pts){
  V d=m.p[a]-p;noise=max(noise,abs(basis(d).dot(h)-d.dot(n)));
 }
 if(noise>min(.012,.045*abs(h[0]))||hypot(h[1],h[2])>.18*scale)return {};
 V candidate=p+h[0]*n;
 for(int f:star){
  auto t=m.t[f];auto pos=[&](int i)->V{return i==id?candidate:m.p[i];};
  V cross=(pos(t[1])-pos(t[0])).cross(pos(t[2])-pos(t[0]));
  if(cross.norm()<1.e-10||cross.normalized().dot(n)<.967||cross.dot(m.n[f])<=0)return {};
 }
 return candidate;
}
}
bool smoothSpikes(Mesh&m,J&log){
 if(m.open||m.nonman||m.p.size()<96||m.p.size()>500000)return false;
 vector<Ids> fan(m.p.size());
 for(int f=0;f<int(m.t.size());f++)for(int i:m.t[f])fan[i].push_back(f);
 map<int,V> edits;
 for(int i=0;i<int(m.p.size());i++)if(auto p=estimate(m,i,fan)){
  edits.emplace(i,*p);
  if(edits.size()>min<size_t>(64,1+m.p.size()/500))return false;
 }
 if(edits.empty())return false;
 for(auto&[i,p]:edits)for(int f:fan[i])for(int a:m.t[f])if(a!=i&&edits.count(a))return false;
 for(auto&[i,p]:edits){
  log["isolated_spikes"].push_back({{"from_mm",xyz(m.p[i])},{"to_mm",xyz(p)},{"shift_mm",(p-m.p[i]).norm()}});
  m.p[i]=p;
 }
 m.init();return true;
}
