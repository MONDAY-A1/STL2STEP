#include "domains.hpp"
namespace domains {
namespace {
struct Finder{
 const Seg&g;const Mesh&m;const Opt&o;double eps;
 Ids label,marks;int stamp=0;vector<Patch> result;
 Finder(const Seg&seg,const Opt&opt):g(seg),m(seg.m),o(opt),eps(clamp(m.eps*3,1e-6,o.tol*.02)),label(m.t.size(),-1),marks(m.t.size()){}
 Ids hood(int seed,int limit){
  ++stamp;Ids q{seed};marks[seed]=stamp;
  for(size_t j=0;j<q.size()&&q.size()<limit;j++)for(int b:m.adj[q[j]])if(b>=0&&label[b]<0&&marks[b]!=stamp&&m.n[q[j]].dot(m.n[b])>.88){
   marks[b]=stamp;q.push_back(b);
  }
  return q;
 }
 V center(const Ids&v)const{V c=V::Zero();for(int i:v)c+=m.p[i];return c/v.size();}
 double err(const Model&f,const Ids&v)const{
  double e=0;for(int i:v)e=max(e,abs(f.distance(m.p[i])));return e;
 }
 // Algebraic least squares on centred coordinates. In a two-level frustum,
 // radius squared is linear on the two section planes.
 Model fit(const Ids&pts,V a,Kind k,double limit)const{
  V c=center(pts),u=a.unitOrthogonal(),v=a.cross(u);
  using Mat=Eigen::Matrix<double,5,5>;using Vec=Eigen::Matrix<double,5,1>;
  Mat A=Mat::Zero();Vec b=Vec::Zero();double lo=1e30,hi=-1e30;
  for(int i:pts){
   V d=m.p[i]-c;double x=d.dot(u),y=d.dot(v),z=d.dot(a);
   lo=min(lo,z);hi=max(hi,z);
   Vec p;p<<2*x,2*y,1,(k==CY?0:z),(k==CO?z*z:0);
   A+=p*p.transpose();b+=p*(x*x+y*y+(k==SP?z*z:0));
  }
  if(k!=SP&&hi-lo<limit*10)return {};
  if(k==CY)A(3,3)=1;if(k!=CO)A(4,4)=1;
  bool two=false;
  if(k==CO){
   two=true;for(int i:pts){double h=(m.p[i]-c).dot(a);if(min(h-lo,hi-h)>limit){two=false;break;}}
   if(two){A.row(4).setZero();A.col(4).setZero();A(4,4)=1;b[4]=0;}
  }
  auto ld=A.ldlt();if(ld.vectorD().cwiseAbs().minCoeff()<1e-15)return {};
  Vec sol=ld.solve(b);if(!sol.allFinite())return {};
  V off=sol[0]*u+sol[1]*v;if(k==SP)off+=.5*sol[3]*a;
  double h=sol[2]+off.squaredNorm(),slope=0;
  if(k==CO){
   double r0=sqrt(max(0.,h+sol[3]*lo+sol[4]*lo*lo));
   double r1=sqrt(max(0.,h+sol[3]*hi+sol[4]*hi*hi));
   slope=(r1-r0)/(hi-lo);if(abs(slope)<1e-4||abs(slope)>5.)return {};
   h=pow(r0-slope*lo,2);
  }
  if(h<limit*limit*9||sqrt(h)>50*(m.hi-m.lo).norm())return {};
  Model f{k,c+off,a,sqrt(h),slope};
  if(err(f,pts)>limit)return {};
  return f;
 }
 Ids grow(int seed,const Model&f,double e) {
  ++stamp;Ids q;
  auto add=[&](int i){
   if(i<0||label[i]>=0||marks[i]==stamp)return;marks[i]=stamp;
   for(int j:m.t[i])if(abs(f.distance(m.p[j]))>e)return;
   auto t=m.t[i];V c=(m.p[t[0]]+m.p[t[1]]+m.p[t[2]])/3;
   if(abs(f.grad(c).dot(m.n[i]))<(f.k==TO?.55:.87))return;q.push_back(i);
  };
  add(seed);
  for(size_t i=0;i<q.size();i++)for(int b:m.adj[q[i]])if(b>=0&&m.n[b].dot(m.n[q[i]])>(f.k==TO?.55:.76))add(b);
  return q;
 }
 void save(const Ids&q,Model f){for(int i:q)label[i]=result.size();result.push_back({q,f});}
 void planes(){
  for(auto&q:g.panels)if(q.size()>=4||(q.size()>1&&g.r[g.id[q.front()]].flat)){
   V n=V::Zero();for(auto i:q)n+=m.area[i]*m.n[i];n.normalize();auto v=g.points(q);
   Model f{PL,center(v),n};if(err(f,v)<=eps)save(q,f);
  }
 }
 struct Candidate{Model f;Ids q;double score;};
 void analytic(double threshold,bool loose,bool strong=false){
  vector<Candidate> candidates;
  Ids watch(m.t.size(),0);int num=m.t.size();
  for(int i=0;i<num;i++){
   if(label[i]>=0||watch[i]>1)continue;
   auto a=hood(i,loose?14:8);if(a.size()<5)continue;
   vector<Ids> seeds{a};
   if(!loose&&i+9<num){
    Ids ordered;
    for(int j=i;j<i+10&&j<num&&label[j]==-1;j++)ordered.push_back(j);
    if(ordered.size()>=6)seeds.push_back(ordered);
   }
   for(auto&faces:seeds){
    auto pts=g.points(faces);if(pts.size()<6)continue;
    M cov=M::Zero();for(int j:faces)cov+=m.n[j]*m.n[j].transpose();
    Eigen::SelfAdjointEigenSolver<M> eig(cov);V axis=eig.eigenvectors().col(0);
    vector<Model> tests;
    for(int k=0;k<3;k++){
     V ax=V::Unit(k);
     if(abs(axis.dot(ax))>.85)tests.push_back(fit(pts,ax,CY,threshold));
     if(!loose&&!strong)tests.push_back(fit(pts,ax,CO,threshold));
    }
    if(axis.cwiseAbs().maxCoeff()<.999999999)tests.push_back(fit(pts,axis,CY,threshold));
    if(!strong)tests.push_back(fit(pts,V::UnitZ(),SP,threshold));
    for(auto f:tests)if(f.k!=FREE){
     Ids q=grow(i,f,threshold*1.25);if(q.size()<(loose?15:5))continue;
     auto v=g.points(q);
     auto refit=fit(v,f.a,f.k,threshold*1.4);if(refit.k!=FREE){
      f=refit;q=grow(i,f,threshold*1.2);v=g.points(q);
     }
     if(q.size()<(loose?15:5)||v.size()<6)continue;
     double curvature=0;
     V first=f.grad(m.p[v[0]]);
     for(int j:v)curvature=max(curvature,(first-f.grad(m.p[j])).norm());
     if(curvature<(loose?.25:.04))continue;
     if(f.k==SP && (q.size()<24||q.size()<v.size()))continue;
     if(strong&&(f.k!=CY||q.size()<20))continue;
     if(f.k==CO&&abs(f.s)>2.0)continue;
     if(loose&&err(f,v)>threshold)continue;
     for(int h:q)watch[h]++;
     candidates.push_back({f,q,q.size()*(f.k==CY?1.02:1.0)});
    }
    if(watch[i]>1)break;
   }
  }
  stable_sort(candidates.begin(),candidates.end(),[](auto&x,auto&y){return x.score>y.score;});
  for(auto&c:candidates)for(int i:c.q)if(label[i]<0){
   auto q=grow(i,c.f,threshold*1.25);
   if(q.size()>=max<size_t>(loose?14:5,c.q.size()/4)){
    auto v=g.points(q);
    auto r=fit(v,c.f.a,c.f.k,threshold*1.4);save(q,r.k!=FREE?r:c.f);
   }
   break;
  }
 }
 // Look for a rolling-ball blend touching an already recovered cylinder.
 void blends(){
  size_t n=result.size();double e=min(o.tol*.12,max(50*eps,.002));
  vector<Candidate> candidates;
  for(size_t j=0;j<n;j++){
   auto f=result[j].model;if(f.k!=CY)continue;
   auto loops=g.loops(result[j].faces);
   for(auto&q:loops){
    vector<pair<double,int>> rims;
    for(int i=0;i<int(q.size());i++){
     int a=q[i],b=q[(i+1)%q.size()];auto it=g.owner.find({b,a});
     if(it==g.owner.end()||label[it->second]>=0)continue;
     if(abs((m.p[a]-m.p[b]).dot(f.a))<eps*4)rims.emplace_back((m.p[a]-f.c).dot(f.a),it->second);
    }
    sort(rims.begin(),rims.end());
    for(size_t i=0,k;i<rims.size();i=k){
     k=i+1;while(k<rims.size()&&rims[k].first-rims[i].first<eps*8)k++;
     if(k-i<3)continue;V base=f.c+f.a*rims[i].first;
     Ids around;for(size_t l=i;l<k;l+=max<size_t>(1,(k-i)/6)){auto ids=hood(rims[l].second,100);around.insert(around.end(),ids.begin(),ids.end());}
     auto pts=g.points(around);vector<double> radii;
     for(int v:pts){V x=m.p[v]-base;double z=x.dot(f.a),d=x.cross(f.a).norm()-f.r;
      if(abs(d)>e*3)radii.push_back((z*z+d*d)/(2*d));}
     if(radii.size()<8)continue;sort(radii.begin(),radii.end());
     for(int percent:{50,20,80}){
      double rad=radii[radii.size()*percent/100];if(f.r+rad<abs(rad)*.1||abs(rad)<e*10)continue;
      Model tor{TO,base,f.a,f.r+rad,abs(rad)};
      Ids group=grow(rims[(i+k)/2].second,tor,e);if(group.size()<24)continue;
      auto vv=g.points(group);if(group.size()<vv.size()+1)continue;double low=1e30,high=-1e30;for(int v:vv){double t=(m.p[v]-base).dot(f.a);low=min(low,t);high=max(high,t);}
      int mid=0;for(int v:vv){double t=(m.p[v]-base).dot(f.a);if(t>low+e&&t<high-e)mid++;}if(mid<max(3,int(vv.size())/10))continue;
      candidates.push_back({tor,group,double(group.size())});
     }
    }
   }
  }
  sort(candidates.begin(),candidates.end(),[](auto&x,auto&y){return x.score>y.score;});
  for(auto&c:candidates)for(int i:c.q)if(label[i]<0){
   auto q=grow(i,c.f,e);if(q.size()>=24&&q.size()>g.points(q).size())save(q,c.f);break;
  }
 }
 void remainder(){
  for(int i=0;i<int(m.t.size());i++)if(label[i]<0){
   Ids q{i};label[i]=result.size();
   for(size_t j=0;j<q.size();j++)for(int b:m.adj[q[j]])if(b>=0&&label[b]==-1&&m.n[q[j]].dot(m.n[b])>.84){
    label[b]=result.size();q.push_back(b);
   }
   auto pts=g.points(q);V center0=center(pts);M N=M::Zero();for(int h:q)N+=m.n[h]*m.n[h].transpose();
   Eigen::SelfAdjointEigenSolver<M> se(N);V axis=se.eigenvectors().col(0);
   Model fit0=fit(pts,axis,CY,max(o.tol*.5,eps*5));
   if(q.size()>=9&&fit0.k==CY&&se.eigenvalues()[0]<q.size()*.01){
    for(int j=0;j<10;j++){
     using Vec=Eigen::Matrix<double,5,1>;using Mat=Eigen::Matrix<double,5,5>;
     V u=fit0.a.unitOrthogonal(),v=fit0.a.cross(u);Mat mat=Mat::Identity()*1e-11;Vec rhs=Vec::Zero();
     for(int i:pts){
      V d=m.p[i]-fit0.c;double z=d.dot(fit0.a);V n=(d-z*fit0.a).normalized();Vec jac;jac<<n.dot(u),n.dot(v),1,z*n.dot(u),z*n.dot(v);
      mat+=jac*jac.transpose();rhs+=jac*fit0.distance(m.p[i]);
     }
     Vec delta=mat.ldlt().solve(rhs);if(!delta.allFinite()||delta.norm()>.1)break;
     fit0.c+=delta[0]*u+delta[1]*v;fit0.r+=delta[2];fit0.a=(fit0.a+delta[3]*u+delta[4]*v).normalized();
     if(delta.norm()<eps*.001)break;
    }
    if(err(fit0,pts)<max(o.tol*.05,eps*2)){save(q,fit0);continue;}
   }
   save(q,{});
  }
 }
};
}
vector<Patch> partition(const Seg&g,const Opt&o){
 Finder f(g,o);progress(28,"analytic");f.planes();f.analytic(f.eps,false,true);progress(31,"blend");f.blends();f.analytic(f.eps,false);progress(35,"residual");f.analytic(min(.0008,o.tol*.05),true);f.remainder();
 return move(f.result);
}
}
