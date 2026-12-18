#include "rotation.hpp"
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepLib.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <gp_Ax2.hxx>
#include <gp_Pln.hxx>

namespace {
struct Station {
    double z=0,r=0;
    Ids rim;
};
struct Ball { int first=0,last=0; double z=0,r=0,residual=0; };

// Obtain full section circles from the boundaries between axial levels.
// A cap may contain interior vertices (fan centres, for example). They must
// not contribute to the circle fit. A singleton is only legal at a pole.
bool stations(const Mesh& m,V& axis,V& origin,double tol,vector<Station>& rings) {
    vector<double> h;
    for(auto& p:m.p)h.push_back((p-origin).dot(axis));
    Ids order(h.size()),level(h.size());
    iota(order.begin(),order.end(),0);
    sort(order.begin(),order.end(),[&](int a,int b){return h[a]<h[b];});
    for(int v:order) {
        if(rings.empty() || h[v]-rings.back().z>2*tol)rings.push_back({h[v]});
        if(rings.size()>m.p.size()/10+2)return false;
        level[v]=int(rings.size())-1;
    }
    int top=int(rings.size())-1;
    if(top<4)return false;
    vector<bool> outer(h.size());
    vector<set<Edge>> edges(rings.size());
    bool cap[2]={};
    for(auto t:m.t) {
        auto [lo,hi]=minmax({level[t[0]],level[t[1]],level[t[2]]});
        if(hi==lo) {
            if(lo!=0 && lo!=top)return false;
            cap[lo==top]=true;
        } else {
            if(hi!=lo+1)return false;
            for(int i=0;i<3;i++) {
                int a=t[i],b=t[(i+1)%3]; outer[a]=true;
                if(level[a]==level[b])edges[level[a]].insert(key(a,b));
            }
        }
    }
    M scatter=M::Zero();
    for(int v:order) {
        if(outer[v])rings[level[v]].rim.push_back(v);
        else if(level[v]!=0 && level[v]!=top)return false;
    }
    for(int k=0;k<=top;k++) {
        auto& q=rings[k].rim;
        if(q.size()==1) {
            if((k!=0&&k!=top)||cap[k==top])return false;
            continue;
        }
        if(q.size()<10 || edges[k].size()!=q.size() || ((k==0||k==top)&&!cap[k==top]))return false;
        V mean=V::Zero();for(int i:q)mean+=m.p[i];mean/=q.size();
        for(int i:q){V d=m.p[i]-mean;scatter+=d*d.transpose();}
    }
    // Pool all section normals, then enforce a common axis through the
    // independently measured centres. This is independent of STL face order.
    Eigen::SelfAdjointEigenSolver<M> es(scatter);
    if(es.info()!=Eigen::Success || es.eigenvalues()[1]<=tol*tol)return false;
    V n=es.eigenvectors().col(0);if(n.dot(axis)<0)n=-n;
    axis=n;
    V c=V::Zero();double weight=0;
    for(auto& ring:rings)if(ring.rim.size()>1) {
        auto fit=circle(m,ring.rim,axis,tol);
        if(!fit || fit->r<tol*20)return false;
        c+=fit->c*ring.rim.size();weight+=ring.rim.size();
    }
    if(weight<=0)return false;
    origin=c/weight;
    V u=axis.unitOrthogonal(),v=axis.cross(u);
    for(int k=0;k<=top;k++) {
        auto& ring=rings[k];
        ring.z=0;ring.r=0;
        vector<pair<double,int>> az;
        for(int i:ring.rim) {
            V d=m.p[i]-origin;
            ring.z+=d.dot(axis);ring.r+=d.cross(axis).norm();
            az.emplace_back(atan2(d.dot(v),d.dot(u)),i);
        }
        ring.z/=az.size();ring.r/=az.size();
        if(k && ring.z-rings[k-1].z<=tol)return false;
        if(az.size()==1){ring.r=0;continue;}
        sort(az.begin(),az.end());
        for(size_t i=0;i<az.size();i++) {
            auto [a,x]=az[i];auto [b,y]=az[(i+1)%az.size()];
            double span=b-a+(i+1==az.size()?2*pi:0.);
            if(span<=1e-9||span>pi/3 || !edges[k].count(key(x,y)))return false;
        }
    }
    for(int i:order) {
        auto& ring=rings[level[i]];
        V d=m.p[i]-origin;
        if(abs(d.dot(axis)-ring.z)>tol)return false;
        double deviation=d.cross(axis).norm()-ring.r;
        if((outer[i]?abs(deviation):deviation)>tol)return false;
    }
    // A folded, inward-facing or crossed strip cannot define this profile.
    for(size_t i=0;i<m.t.size();++i) {
        auto t=m.t[i];int k=level[t[0]];
        if(level[t[1]]==k && level[t[2]]==k) {
            if((k==0?-1.:1.)*axis.dot(m.n[i])<.999)return false;
        } else {
            V mid=(m.p[t[0]]+m.p[t[1]]+m.p[t[2]])/3.-origin;
            if((mid-axis*mid.dot(axis)).dot(m.n[i])<=0.)return false;
        }
    }
    return true;
}

// Each end may have at most one straight generatrix. Candidate breaks
// are constrained by the intersection of the observed slope intervals.
vector<int> lineEnds(const vector<Station>& rings,int start,int step,double tol) {
    vector<int> end{start};
    double low=-1e100,high=1e100;
    for(int k=start+step;k>=0 && k<int(rings.size());k+=step) {
        double dz=rings[k].z-rings[start].z;
        double slope=(rings[k].r-rings[start].r)/dz;
        low=max(low,slope-2*tol/abs(dz));
        high=min(high,slope+2*tol/abs(dz));
        if(low>high)break;
        if(slope>=low && slope<=high)end.push_back(k);
    }
    return end;
}

// In a meridional section, r²+z² = 2*c*z + R²-c² on a sphere.
// Require a substantial measured arc, checking the entire remaining
// profile rather than interpolating arbitrary points with little spheres.
optional<Ball> profile(const vector<Station>& rings,double tol) {
    auto left=lineEnds(rings,0,1,tol);
    auto right=lineEnds(rings,int(rings.size())-1,-1,tol);
    if(left.back()>=right.back())return {};
    for(int a:left)for(int b:right) {
        if(b-a<4)continue;
        double mean=0;
        for(int k=a;k<=b;k++)mean+=rings[k].z;
        mean/=b-a+1;
        double sq=0,num=0,den=0;
        for(int k=a;k<=b;k++) {
            double z=rings[k].z-mean,s=z*z+rings[k].r*rings[k].r;
            sq+=s;num+=z*s;den+=z*z;
        }
        if(den<tol*tol)continue;
        double off=num/(2*den),zc=mean+off,r=sqrt(sq/(b-a+1)+off*off);
        double last=0,span=0,err=0;
        for(int k=a;k<=b;k++) {
            double angle=atan2(rings[k].z-zc,rings[k].r);
            if(k>a) {
                if(angle<=last || angle-last>pi/4){err=1e100;break;}
                span+=angle-last;
            }
            last=angle;
            err=max(err,abs(hypot(rings[k].z-zc,rings[k].r)-r));
        }
        if(err<=tol && span>.14 && r*(1-cos(span*.5))>20*tol)
            return Ball{a,b,zc,r,err};
    }
    return {};
}

Shape assemble(vector<Station> rings,V origin,V axis,const Ball& ball,double tol,J& log) {
    int a=ball.first,b=ball.last,top=int(rings.size())-1;
    V u=axis.unitOrthogonal();
    auto frame=[&](double z){return gp_Ax2(pt(origin+z*axis),dir(axis),dir(u));};
    auto project=[&](Station& q) {
        double angle=atan2(q.z-ball.z,q.r);
        q.z=ball.z+ball.r*sin(angle);
        if(q.r>0)q.r=ball.r*cos(angle);
        return angle;
    };
    double lower=project(rings[a]),upper=project(rings[b]);
    vector<Shape> bodies;
    auto flank=[&](int i,int j) {
        auto& x=rings[i];auto& y=rings[j];double h=y.z-x.z;
        if(h<=tol || min(x.r,y.r)<tol)return false;
        bool cylindrical=abs(x.r-y.r)<2*tol;
        double r=cylindrical?(i==0?y.r:x.r):x.r;
        double slope=cylindrical?0.:(y.r-x.r)/h;
        for(int k=i;k<=j;k++)
            if(abs(rings[k].r-r-slope*(rings[k].z-x.z))>3*tol)return false;
        if(cylindrical)bodies.push_back(BRepPrimAPI_MakeCylinder(frame(x.z),r,h).Shape());
        else bodies.push_back(BRepPrimAPI_MakeCone(frame(x.z),x.r,y.r,h).Shape());
        return true;
    };
    if(a>0 && !flank(0,a))return {};
    bodies.push_back(BRepPrimAPI_MakeSphere(frame(ball.z),ball.r,lower,upper).Shape());
    if(b<top && !flank(b,top))return {};
    Shape result=bodies.front();
    if(bodies.size()>1) {
        // Keep the analytic faces and the two exterior caps. All primitives
        // share the same angular seam and the exact same junction circles.
        BRepBuilderAPI_Sewing sewing(1e-6);
        for(auto& body:bodies)for(TopExp_Explorer it(body,TopAbs_FACE);it.More();it.Next()) {
            auto f=TopoDS::Face(it.Current());BRepAdaptor_Surface surf(f);
            if(surf.GetType()==GeomAbs_Plane) {
                double z=(vec(surf.Plane().Location())-origin).dot(axis);
                if(min(abs(z-rings.front().z),abs(z-rings.back().z))>tol)continue;
            }
            sewing.Add(f);
        }
        sewing.Perform();auto shape=sewing.SewedShape();
        if(sewing.NbFreeEdges()||sewing.NbMultipleEdges()||shape.IsNull()||
           shape.ShapeType()!=TopAbs_SHELL)return {};
        auto solid=BRepBuilderAPI_MakeSolid(TopoDS::Shell(shape)).Solid();
        if(!BRepLib::OrientClosedSolid(solid))return {};
        result=solid;
    }
    if(!validSolid(result))return {};
    log["strategy"]="analytic_rotation";
    log["section_count"]=rings.size();
    log["spherical_stations"]=b-a+1;
    log["sphere_fit_max_mm"]=ball.residual;
    return result;
}
}

Shape rotational(const Mesh& m,const Opt& options,J& log) {
    if(m.open||m.nonman||m.p.size()<32 || m.t.size()!=2*m.p.size()-4)return {};
    double extent=max(m.lo.cwiseAbs().maxCoeff(),m.hi.cwiseAbs().maxCoeff());
    double tol=min(options.tol*.08,max({m.eps*3,extent*4.e-7,1.e-6}));
    V mean=V::Zero();for(auto& p:m.p)mean+=p;mean/=m.p.size();
    M cov=M::Zero();for(auto& p:m.p){V d=p-mean;cov+=d*d.transpose();}
    Eigen::SelfAdjointEigenSolver<M> eig(cov);
    if(eig.info()!=Eigen::Success)return {};
    vector<V> axes={V::UnitX(),V::UnitY(),V::UnitZ()};
    for(int i=0;i<3;i++)axes.push_back(eig.eigenvectors().col(i));
    auto dominant=max_element(m.area.begin(),m.area.end())-m.area.begin();
    V support=V::Zero();
    for(size_t i=0;i<m.area.size();i++) {
        double alignment=m.n[i].dot(m.n[dominant]);
        if(abs(alignment)>.9999999)support+=copysign(m.area[i],alignment)*m.n[i];
    }
    if(support.norm()>0)axes.push_back(support.normalized());
    for(V direction:axes)try {
        V origin=mean;vector<Station> rings;
        if(!stations(m,direction,origin,tol,rings))continue;
        auto ball=profile(rings,tol);
        if(!ball)continue;
        auto result=assemble(rings,origin,direction,*ball,tol,log);
        if(!result.IsNull())return result;
    }catch(const Standard_Failure&){}
    return {};
}
