#include "consolidate.hpp"
#include "chart.hpp"

namespace domains {
namespace {
constexpr double seamCos=.84;     // same sharp-edge barrier as Finder::remainder
constexpr double seedCos=.85;     // limit total turning, not just one edge
constexpr double impossible=numeric_limits<double>::infinity();

struct Groups {
    const Seg& g;
    const Mesh& m;
    const Opt& o;
    vector<Ids> groups;
    Ids label;
    explicit Groups(const Seg& seg,const Opt& opt):g(seg),m(seg.m),o(opt),
        label(m.t.size(),-1) {}

    // A region can be connected around the end of a sharp edge. Reject a
    // candidate touching any sharp edge of the current group even when the
    // particular edge used to reach it is smooth.
    bool touchesCrease(int triangle,int group) const {
        for(int k:m.adj[triangle])if(k>=0&&label[k]==group&&
            m.n[triangle].dot(m.n[k])<=seamCos)return true;
        return false;
    }
    void split(const Ids& ids) {
        if(ids.empty())return;
        int mark=int(groups.size());
        for(int f:ids)label[f]=mark;
        bool full=ids.size()<=(o.broad?2400:400);
        if(full)for(int f:ids)if(touchesCrease(f,mark)){full=false;break;}
        if(full){groups.push_back(ids);return;}
        for(int f:ids)label[f]=-2;
        Ids seeds=ids;
        stable_sort(seeds.begin(),seeds.end(),[&](int a,int b){return m.area[a]>m.area[b];});
        for(int seed:seeds)if(label[seed]==-2) {
            int index=int(groups.size());
            Ids q{seed};label[seed]=index;
            for(size_t i=0;i<q.size();i++)for(int b:m.adj[q[i]]) {
                if(b<0||label[b]!=-2||m.n[b].dot(m.n[seed])<seedCos||
                   touchesCrease(b,index))continue;
                q.push_back(b);
                label[b]=index;
            }
            groups.push_back(move(q));
        }
    }

    // Use a graph frame compatible with the downstream trimmed surface.
    // A single projection must preserve face orientation over the whole
    // domain, including every inner loop.
    double residual(const Ids& q)const {
        auto loops=g.loops(q);
        if(loops.empty())return impossible;
        Ids edge;
        for(auto& loop:loops)edge.insert(edge.end(),loop.begin(),loop.end());
        sort(edge.begin(),edge.end());
        if(adjacent_find(edge.begin(),edge.end())!=edge.end())return impossible;
        auto ids=g.points(q);
        V normal=V::Zero(),center=V::Zero();
        for(int i:ids)center+=m.p[i];
        center/=double(ids.size());
        for(int f:q)normal+=m.n[f]*sqrt(m.area[f]);
        if(normal.norm()<1.e-10)return impossible;
        normal.normalize();
        for(int it=0;it<28;it++) {
            double worst=1;int j=q.front();
            for(int i:q){
                double d=normal.dot(m.n[i]);
                if(d<worst){worst=d;j=i;}
            }
            if(worst>.18)break;
            normal=(normal+(.2-worst)*m.n[j]).normalized();
        }
        for(int f:q)if(normal.dot(m.n[f])<.1)return impossible;
        M cov=M::Zero();
        double dist=0;
        for(int i:ids) {
            V d=m.p[i]-center;
            dist=max(dist,abs(d.dot(normal)));
            d-=normal*d.dot(normal);
            cov+=d*d.transpose();
        }
        if(dist<max(m.eps*2,1.e-7))return dist;
        Eigen::SelfAdjointEigenSolver<M> es(cov);
        V u=es.eigenvectors().col(2),v=normal.cross(u).normalized();
        u=v.cross(normal).normalized();
        double err;
        auto surface=graphChart(m,ids,edge,center,u,v,(o.broad?.010:.003),err,&q);
        if(surface.IsNull()||err>(o.broad?.045:.005))return impossible;
        double inside=0;
        for(int f:q) {
            const auto& t=m.t[f];
            V p=(m.p[t[0]]+m.p[t[1]]+m.p[t[2]])/3;
            gp_Pnt hit;gp_Vec du,dv;
            surface->D1((p-center).dot(u),(p-center).dot(v),hit,du,dv);
            gp_Vec raw=du.Crossed(dv);
            V n=V(raw.X(),raw.Y(),raw.Z()).normalized();
            inside=max(inside,(vec(hit)-p).norm());
            if(inside>(o.broad?curvedTarget:.028)||n.dot(m.n[f])<.7)return impossible;
        }
        return err+.08*inside;
    }

    void merge(int limit) {
        Ids order(groups.size());iota(order.begin(),order.end(),0);
        stable_sort(order.begin(),order.end(),[&](int a,int b){
            return groups[a].size()<groups[b].size();
        });
        for(int i:order) {
            auto& q=groups[i];
            if(q.empty()||int(q.size())>limit)continue;
            map<int,int> seams;
            for(int f:q)for(int b:m.adj[f]) {
                if(b<0||label[b]<0||label[b]==i)continue;
                int& count=seams[label[b]];
                if(m.n[f].dot(m.n[b])<=seamCos)count=-1;
                else if(count>=0)count++;
            }
            int best=-1;double cost=impossible;
            for(auto [j,count]:seams)if(count>0) {
                Ids joined=groups[j];
                joined.insert(joined.end(),q.begin(),q.end());
                double r;
                try{r=residual(joined);}catch(const Standard_Failure&){continue;}
                // Prefer shared seams spanning several original edges. This
                // reduces narrow slivers and avoids attaching across a tip.
                double score=(r+max(1.e-8,o.tol*.01))/(1+count);
                if(score<cost){best=j;cost=score;}
            }
            if(best<0)continue;
            groups[best].insert(groups[best].end(),q.begin(),q.end());
            for(int f:q)label[f]=best;
            q.clear();
        }
    }
};
}
void consolidate(const Seg& g,const Opt& o,vector<Patch>& patches) {
    Groups groups(g,o);
    vector<Patch> out;out.reserve(patches.size());
    for(auto& patch:patches) {
        if(patch.model.k==FREE)groups.split(patch.faces);
        else out.push_back(move(patch));
    }
    groups.merge(30);
    groups.merge(60);
    if(o.broad)groups.merge(160);
    for(auto& ids:groups.groups)if(!ids.empty())out.push_back({move(ids),{}});
    patches=move(out);
}
}
