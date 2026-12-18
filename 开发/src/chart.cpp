#include "chart.hpp"
#include <TColgp_Array2OfPnt.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>

namespace {
struct Sample { int index; double x,y,z,weight; };

// Clamped cubic basis, with Greville abscissae for exact linear precision.
// Knots are kept in the original physical UV coordinate system.
struct Cubic {
    int count;
    vector<double> knot,greville;
    TColStd_Array1OfReal distinct;
    TColStd_Array1OfInteger mult;
    Cubic(int n, double lo, double hi):count(n),knot(n+4),greville(n),
        distinct(1,n-2),mult(1,n-2) {
        for(int i=0;i<n+4;++i)
            knot[i]=lo+(hi-lo)*clamp(double(i-3)/(n-3),0.,1.);
        for(int i=0;i<n;++i)
            greville[i]=(knot[i+1]+knot[i+2]+knot[i+3])/3;
        for(int i=1;i<=n-2;++i) {
            distinct.SetValue(i,knot[i+2]);
            mult.SetValue(i,i==1||i==n-2?4:1);
        }
    }
    int basis(double x, double b[4]) const {
        int s=clamp(int(upper_bound(knot.begin(),knot.end(),x)-knot.begin())-1,3,count-1);
        b[0]=1;
        for(int d=1;d<=3;++d) {
            double carry=0;
            for(int j=0;j<d;++j) {
                double l=knot[s+1-d+j],r=knot[s+1+j];
                double q=b[j]/(r-l);
                b[j]=carry+(r-x)*q;
                carry=(x-l)*q;
            }
            b[d]=carry;
        }
        return s-3;
    }
};

// Symmetric positive definite normal matrix. A tensor sample touches only
// 4 x 4 poles, so Cholesky needs at most 3*rowStride+3 subdiagonals.
struct Banded {
    int size,width;
    vector<double> a,rhs;
    Banded(int n,int band):size(n),width(band+1),a(size*width,0),rhs(size,0){}
    double& at(int i,int j) {return a[i*width+i-j];}
    void row(int n,const int* ix,const double* coeff,double weight,double value=0) {
        for(int i=0;i<n;i++) {
            int k=ix[i]; double s=weight*coeff[i];
            rhs[k]+=value*s;
            for(int j=0;j<=i;j++)at(k,ix[j])+=s*coeff[j];
        }
    }
    bool solve() {
        for(int i=0;i<size;i++) {
            int first=max(0,i-width+1);
            for(int j=first;j<=i;j++) {
                double v=at(i,j);
                for(int k=first;k<j;k++)v-=at(i,k)*at(j,k);
                if(i==j) {
                    if(!(v>0))return false;
                    at(i,i)=sqrt(v);
                } else at(i,j)=v/at(j,j);
            }
            for(int k=first;k<i;k++)rhs[i]-=at(i,k)*rhs[k];
            rhs[i]/=at(i,i);
        }
        for(int i=size-1;i>=0;--i) {
            for(int k=i+1;k<min(size,i+width);k++)rhs[i]-=at(k,i)*rhs[k];
            rhs[i]/=at(i,i);
            if(!isfinite(rhs[i]))return false;
        }
        return true;
    }
};

struct BasisRow {
    int ix[16]; double c[16];
    BasisRow(const Cubic& x,const Cubic& y,const Sample& p) {
        double bx[4],by[4];int i=x.basis(p.x,bx),j=y.basis(p.y,by);
        for(int k=0;k<16;k++) {
            ix[k]=(i+k/4)*y.count+j+k%4;
            c[k]=bx[k/4]*by[k%4];
        }
    }
    double eval(const vector<double>& poles)const {
        double v=0;for(int k=0;k<16;k++)v+=c[k]*poles[ix[k]];return v;
    }
};

// Smooth control slopes rather than the raw second difference. The first
// and last knot intervals are clamped and have non-uniform Greville spacing.
void fairness(Banded& ls,const Cubic& x,const Cubic& y,double lambda) {
    auto second=[&](int k,int stride,const Cubic& axis,int i) {
        auto& g=axis.greville;
        double t=(g[i]-g[i-1])/(g[i+1]-g[i-1]);
        int ix[]={k-stride,k,k+stride};double c[]={2*(1-t),-2,2*t};
        ls.row(3,ix,c,lambda);
    };
    for(int i=0;i<x.count;i++)for(int j=0;j<y.count;j++) {
        int k=i*y.count+j;ls.at(k,k)+=lambda*1.e-7;
        if(i>0&&i+1<x.count)second(k,y.count,x,i);
        if(j>0&&j+1<y.count)second(k,1,y,j);
        if(i+1<x.count&&j+1<y.count) {
            int ix[]={k,k+1,k+y.count,k+y.count+1};
            double c[]={1,-1,-1,1};ls.row(4,ix,c,2*lambda);
        }
    }
}
}

Handle(Geom_BSplineSurface) graphChart(const Mesh& m,const Ids& vertexIds,
    const Ids& boundaryIds,V origin,V u,V v,double tol,double& maxErr,const Ids* faces) {
    maxErr=numeric_limits<double>::infinity();
    Handle(Geom_BSplineSurface) best;
    V w=u.cross(v);double det=w.squaredNorm();
    if(!(det>1.e-14)||!(tol>0)||!origin.allFinite())return {};
    // Dual basis also supports slightly non-orthogonal chart axes.
    V xu=v.cross(w)/det,yv=w.cross(u)/det;
    w.normalize();
    set<int> boundary(boundaryIds.begin(),boundaryIds.end());
    Ids all=vertexIds;all.insert(all.end(),boundaryIds.begin(),boundaryIds.end());
    sort(all.begin(),all.end());all.erase(unique(all.begin(),all.end()),all.end());
    if(all.size()<4)return {};
    vector<Sample> points;points.reserve(all.size());
    double lx=1.e100,hx=-1.e100,ly=lx,hy=hx,mean=0;
    for(int i:all) {
        if(i<0||i>=int(m.p.size())||!m.p[i].allFinite())return {};
        V d=m.p[i]-origin;
        Sample p{i,d.dot(u),d.dot(v),d.dot(w),boundary.count(i)?16.:2.};
        lx=min(lx,p.x);hx=max(hx,p.x);ly=min(ly,p.y);hy=max(hy,p.y);
        mean+=p.z;points.push_back(p);
    }
    double dx=hx-lx,dy=hy-ly;
    if(!(min(dx,dy)>1.e-8))return {};
    double padX=min(dx*.1,max(dx*.02,tol*.5));
    double padY=min(dy*.1,max(dy*.02,tol*.5));
    mean/=points.size();
    for(auto& p:points)p.z-=mean;

    // Mesh vertices on sparse, elongated patches often lie exclusively on
    // two rims. Heights between them are then underdetermined. Interior
    // chord samples act as a trust region, not interpolation constraints.
    vector<Sample> guides;
    const double slack=max(4.2*tol,.0004);
    if(faces&&!faces->empty()) {
        auto add=[&](V p,double factor) {
            V d=p-origin;
            guides.push_back({-1,d.dot(u),d.dot(v),d.dot(w)-mean,factor});
        };
        size_t step=1+(faces->size()-1)/3000;
        for(size_t k=0;k<faces->size();k+=step) {
            int id=(*faces)[k];if(id<0||id>=int(m.t.size()))continue;
            const auto& t=m.t[id];
            add((m.p[t[0]]+m.p[t[1]]+m.p[t[2]])/3,1.);
            // Sample the interior of sparse triangles in chart coordinates.
            // Long thin triangles may cross many complete knot spans.
            if(faces->size()<=600){
                V a=m.p[t[0]],b=m.p[t[1]],c=m.p[t[2]];
                auto scale=[&](V d){return hypot(d.dot(u)/dx,d.dot(v)/dy);};
                double width=max({scale(b-a),scale(c-a),scale(c-b)});
                int cap=m.t.size()<15000?64:clamp(int(sqrt(150000./faces->size())),8,64);
                int div=clamp(int(ceil(width*49)),2,cap);
                for(int i=0;i<=div;i++)for(int j=0;j<=div-i;j++)
                    add(a+((b-a)*i+(c-a)*j)/div,.2);
            }
            // Include long edges, where large between-sample deviations
            // occur. Suppress duplicates of short, well-supported edges.
            double longest2=0;
            for(int j=0;j<3;j++) {
                double length=(m.p[t[j]]-m.p[t[(j+1)%3]]).squaredNorm();
                longest2=max(longest2,length);
            }
            for(int j=0;j<3;j++){
                V a=m.p[t[j]],b=m.p[t[(j+1)%3]];
                double dist2=(a-b).squaredNorm();
                if(dist2<max(slack*slack*4,longest2*.1))continue;
                add((a+b)*.5,.4);
                if(dist2>slack*slack*80){
                   add(.25*a+.75*b,.25); add(.75*a+.25*b,.25);
                   if(dist2>slack*slack*800){
                    add(.125*a+.875*b,.3); add(.875*a+.125*b,.3);
                    add(.375*a+.625*b,.3); add(.625*a+.375*b,.3);
                   }
                }
            }
        }
    }
    // Keep a short tensor dimension for thin strips without starving the
    // narrow direction (fillets often bend more in that direction).
    double rx=clamp(sqrt(dx/dy),.62,1.),ry=clamp(sqrt(dy/dx),.62,1.);
    double bestScore=1.e100;
    int maxPoles=clamp(int(1.9*points.size()),25,729);
    for(int count:{4,5,7,10,14,19,24,27}) {
        int nx=3+lround((count-3)*rx),ny=3+lround((count-3)*ry);
        if(nx*ny>maxPoles&&count>5) {
            auto scale=sqrt(double(maxPoles)/(nx*ny));
            nx=max(4,int(nx*scale));ny=max(4,int(ny*scale));
        }
        Cubic x(nx,lx-padX,hx+padX),y(ny,ly-padY,hy+padY);
        vector<BasisRow> rows;rows.reserve(points.size());
        for(auto& p:points)rows.emplace_back(x,y,p);
        vector<BasisRow> check;check.reserve(guides.size());
        for(auto& p:guides)check.emplace_back(x,y,p);
        bool last=(nx+1)*(ny+1)>maxPoles||count==27;
        for(int retry=0;retry<(last?2:1);retry++) {
            Banded initial(nx*ny,3*ny+3);
            double lambda=(retry?3.e-5:4.e-4)*max(1.,double(points.size())/(nx*ny));
            fairness(initial,x,y,lambda);
            for(size_t i=0;i<points.size();i++)
                initial.row(16,rows[i].ix,rows[i].c,points[i].weight,points[i].z);
            Banded ls=initial;
            if(!ls.solve())continue;
            double interior=0;
            for(int trial=0;trial<=2;trial++) {
                interior=0;
                for(size_t i=0;i<check.size();i++)
                    interior=max(interior,abs(check[i].eval(ls.rhs)-guides[i].z));
                if(interior<=slack||trial==2)break;
                // No penalty inside the dead band. Only damp measured
                // excursions, and allow the fitted surface to curve.
                for(size_t i=0;i<check.size();i++) {
                    double drift=check[i].eval(ls.rhs)-guides[i].z;
                    if(abs(drift)<slack*.6)continue;
                    double weight=(trial?.75:.15)*guides[i].weight;
                    initial.row(16,check[i].ix,check[i].c,weight,
                        guides[i].z+clamp(drift,-slack*.28,slack*.28));
                }
                Banded next=initial;
                if(!next.solve())break;
                ls=move(next);
            }
            double err=0,edge=0;
            for(size_t i=0;i<points.size();i++) {
                double e=abs(rows[i].eval(ls.rhs)-points[i].z);
                err=max(err,e);
                if(points[i].weight>2)edge=max(edge,e);
            }
            double score=max({err,edge*1.5,.24*max(0.,interior-slack)});
            if(score>=bestScore)continue;
            TColgp_Array2OfPnt poles(1,nx,1,ny);
            for(int i=0;i<nx;i++)for(int j=0;j<ny;j++)
                poles(i+1,j+1)=pt(origin+xu*x.greville[i]+yv*y.greville[j]+w*(mean+ls.rhs[i*ny+j]));
            try {
                Handle(Geom_BSplineSurface) s=new Geom_BSplineSurface(
                    poles,x.distinct,y.distinct,x.mult,y.mult,3,3);
                // Report actual OCCT surface errors, including floating-point
                // effects in the original user coordinate frame.
                double actual=0;
                for(auto& p:points)
                    actual=max(actual,(vec(s->Value(p.x,p.y))-m.p[p.index]).norm());
                best=s;bestScore=score;maxErr=actual;
                if(actual<=tol*.70&&edge<=tol*.35&&interior<=slack*1.2)return best;
            }catch(const Standard_Failure&){}
        }
        if(last)break;
    }
    return best;
}
