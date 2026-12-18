#include "core.hpp"
// Recover an orthonormal reference frame from the strongest planar supports.
// Jointly project shared vertices on the accepted planes. Reject an entire
// constraint if its displacement would exceed the permitted correction.
int constrain(Mesh&m,double tol){
 if(m.t.size()<12||m.t.size()>90000)return 0;
 Seg g(m);
 struct Support{V n,c;double weight;Ids vertices;int axis=-1;double h=0;};
 vector<Support> surfaces;
 for(auto&z:g.r)if(z.flat&&z.faces.size()>=2){
  double area=0;V n=V::Zero(),c=V::Zero();
  for(int i:z.faces){area+=m.area[i];n+=m.area[i]*m.n[i];for(int v:m.t[i])c+=m.area[i]*m.p[v]/3;}
  if(area>1e-8)surfaces.push_back({n.normalized(),c/area,area,g.points(z.faces)});
 }
 if(surfaces.size()<3)return 0;
 sort(surfaces.begin(),surfaces.end(),[](auto&a,auto&b){return a.weight>b.weight;});
 M frame;frame.col(0)=surfaces[0].n;bool found=false;
 for(auto&s:surfaces)if(abs(s.n.dot(frame.col(0)))<2e-5){
  frame.col(2)=frame.col(0).cross(s.n).normalized();frame.col(1)=frame.col(2).cross(frame.col(0));found=true;break;
 }
 if(!found)return 0;
 M covariance=M::Zero();
 for(auto&s:surfaces){
  int axis=0;(frame.transpose()*s.n).cwiseAbs().maxCoeff(&axis);
  if(frame.col(axis).cross(s.n).norm()>2e-5)continue;
  s.axis=axis;covariance.col(axis)+=s.n*copysign(s.weight,frame.col(axis).dot(s.n));
 }
 if(abs(covariance.determinant())<1e-14)return 0;
 Eigen::JacobiSVD<M> svd(covariance,Eigen::ComputeFullU|Eigen::ComputeFullV);
 frame=svd.matrixU()*svd.matrixV().transpose();
 double limit=min(tol*.04,m.eps*3);
 vector<V> delta(m.p.size(),V::Zero());
 map<double,double> levels[3];
 for(auto&s:surfaces)if(s.axis>=0){
  V n=frame.col(s.axis);auto&l=levels[s.axis];double h=n.dot(s.c);
  auto hit=l.lower_bound(h-limit*.5);if(hit!=l.end()&&abs(hit->first-h)<limit*.5)h=hit->first;
  double worst=0;for(int v:s.vertices)worst=max(worst,abs(h-n.dot(m.p[v])));
  if(worst>limit)continue;
  l[h]=s.weight;for(int v:s.vertices)delta[v]+=n*(h-n.dot(m.p[v]+delta[v]));
 }
 int changed=0;
 for(int i=0;i<int(m.p.size());i++){
  if(delta[i].norm()<=max(1e-8,m.eps*.15))delta[i].setZero();
  else changed++;
 }
 if(!changed)return 0;
 for(auto&t:m.t){
  auto pos=[&](int j)->V{return m.p[t[j]]+delta[t[j]];};
  V cross=(pos(1)-pos(0)).cross(pos(2)-pos(0));
  if(cross.dot((m.p[t[1]]-m.p[t[0]]).cross(m.p[t[2]]-m.p[t[0]]))<=0)return 0;
 }
 for(int i=0;i<int(m.p.size());i++)m.p[i]+=delta[i];
 m.init();return changed;
}
