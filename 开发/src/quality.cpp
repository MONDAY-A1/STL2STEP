#include "quality.hpp"
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Edge.hxx>
#include <TopExp_Explorer.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <Geom2d_Curve.hxx>
#include <TopTools_IndexedMapOfShape.hxx>

namespace {
constexpr const char* types[] = {
    "plane", "cylinder", "cone", "sphere", "torus", "bezier", "bspline",
    "revolution", "extrusion", "offset", "other"
};
constexpr const char* groups[] = {"plane","analytic_curved","spline","other"};
constexpr double bins[] = {0.001,0.01,0.1,1.,10.,100.,1000.};
constexpr double tinyFraction = 1.e-4;
constexpr int minRun = 4;
constexpr double maxAngle = 30.;

int family(int type) {
    switch(type) {
    case GeomAbs_Plane: return 0;
    case GeomAbs_Cylinder: case GeomAbs_Cone:
    case GeomAbs_Sphere: case GeomAbs_Torus: return 1;
    case GeomAbs_BezierSurface: case GeomAbs_BSplineSurface: return 2;
    default: return 3;
    }
}
struct Count {
    int n=0;
    double area=0.;
    void add(double value) { ++n; area+=value; }
    J stats(const Count& total) const {
        return {{"faces",n},{"area_mm2",area},
                {"face_pct",total.n ? 100.*n/total.n : 0.},
                {"area_pct",total.area ? 100.*area/total.area : 0.}};
    }
};
struct FaceData {
    int type;
    double area;
    bool bilinear=false, panel=false;
    V normal=V::Zero();
};

// A genuine six-sided box has six quadrangles but no shallow chains.
// Use shared topology rather than spatial proximity to avoid connecting
// separate bodies or the skins of a thin part.
struct PanelRuns {
    TopTools_IndexedMapOfShape edgeIndex;
    vector<int> first{-1}, parent;
    int root(int a) {
        while(parent[a]>=0) {
            int b=parent[a];
            if(parent[b]>=0)parent[a]=parent[b];
            a=b;
        }
        return a;
    }
    void merge(int a,int b) {
        a=root(a); b=root(b);
        if(a==b)return;
        if(parent[a]>parent[b])swap(a,b);
        parent[a]+=parent[b]; parent[b]=a;
    }
    void check(const TopoDS_Face& f,BRepAdaptor_Surface& surf,vector<FaceData>& faces) {
        const int i=int(faces.size())-1;
        parent.push_back(-1);
        auto& curr=faces.back();
        if(family(curr.type)==2)
            curr.bilinear=surf.UDegree()==1 && surf.VDegree()==1 &&
                          surf.NbUPoles()==2 && surf.NbVPoles()==2;
        if(curr.type!=GeomAbs_Plane && !curr.bilinear)return;
        array<TopoDS_Edge,4> edges;
        int n=0;
        for(TopExp_Explorer it(f,TopAbs_EDGE);it.More();it.Next()) {
            const auto& e=TopoDS::Edge(it.Current());
            if(BRep_Tool::Degenerated(e))continue;
            if(n==4)return;
            BRepAdaptor_Curve curve(e);
            auto kind=curve.GetType();
            if(kind!=GeomAbs_Line && !((kind==GeomAbs_BSplineCurve || kind==GeomAbs_BezierCurve)
                                       && curve.Degree()==1 && curve.NbPoles()==2))return;
            edges[n++]=e;
        }
        if(n<3)return;
        gp_Pnt p;gp_Vec du,dv;
        surf.D1((surf.FirstUParameter()+surf.LastUParameter())*.5,
                (surf.FirstVParameter()+surf.LastVParameter())*.5,p,du,dv);
        auto normal=du.Crossed(dv);
        if(normal.SquareMagnitude()<1.e-28)return;
        normal.Normalize();
        if(f.Orientation()==TopAbs_REVERSED)normal.Reverse();
        curr.normal=V(normal.X(),normal.Y(),normal.Z());
        curr.panel=true;
        for(int k=0;k<n;k++) {
            int key=edgeIndex.Add(edges[k]);
            if(key==int(first.size()))first.push_back(i);
            else if(curr.normal.dot(faces[first[key]].normal)>=cos(maxAngle*pi/180.))
                merge(i,first[key]);
        }
    }
};

// Report continuity on shared torus edges after STEP import. This is
// diagnostic: some designs deliberately trim a torus at a sharp rim.
J torusEdges(const Shape&body){
    TopTools_IndexedDataMapOfShapeListOfShape edges;
    TopExp::MapShapesAndAncestors(body,TopAbs_EDGE,TopAbs_FACE,edges);
    int checked=0,unknown=0,sharp=0;double worst=0;
    for(int i=1;i<=edges.Extent();++i){
        const auto&pair=edges.FindFromIndex(i);
        if(pair.Size()!=2||pair.First().IsSame(pair.Last()))continue;
        const auto&edge=TopoDS::Edge(edges.FindKey(i));
        if(BRep_Tool::Degenerated(edge))continue;
        auto f=TopoDS::Face(pair.First()),g=TopoDS::Face(pair.Last());
        try{
            BRepAdaptor_Surface a(f),b(g);
            if(a.GetType()!=GeomAbs_Torus&&b.GetType()!=GeomAbs_Torus)continue;
            double t0,t1,s0,s1;
            auto u=BRep_Tool::CurveOnSurface(edge,f,t0,t1),v=BRep_Tool::CurveOnSurface(edge,g,s0,s1);
            if(u.IsNull()||v.IsNull()||!BRep_Tool::SameParameter(edge)){++unknown;continue;}
            double angle=0;
            for(double w:{.2,.5,.8}){
                auto p=u->Value(t0+w*(t1-t0)),q=v->Value(s0+w*(s1-s0));
                gp_Pnt A,B;gp_Vec x,y,r,s;
                a.D1(p.X(),p.Y(),A,x,y);b.D1(q.X(),q.Y(),B,r,s);
                gp_Vec n=x.Crossed(y),m=r.Crossed(s);
                if(f.Orientation()!=g.Orientation())m.Reverse();
                angle=max(angle,n.Angle(m)*180/pi);
            }
            ++checked;worst=max(worst,angle);if(angle>.1)++sharp;
        }catch(const Standard_Failure&){++unknown;}
    }
    return {{"checked",checked},{"unmeasured",unknown},{"over_0_1_deg",sharp},{"max_angle_deg",worst}};
}

double difference(const J& ref,const J& out,const char* stat) {
    return out.at(stat).get<double>()-ref.at(stat).get<double>();
}
// Total variation of a pair of distributions, in percentage points.
double distancePct(const J& ref,const J& out,const char* field) {
    double d=0.;
    if(ref.is_array()) {
        for(size_t i=0;i<ref.size();++i)d+=abs(difference(ref.at(i),out.at(i),field));
    } else {
        for(const auto& [k,v]:ref.items())d+=abs(difference(v,out.at(k),field));
    }
    return d*.5;
}
}

J quality(const Shape& shape) {
    vector<FaceData> faces;
    Count total,byType[size(types)],byGroup[size(groups)],hist[size(bins)+1];
    PanelRuns runs;
    int areaErrors=0,edgeErrors=0;
    for(TopExp_Explorer it(shape,TopAbs_FACE);it.More();it.Next()) {
        const auto& f=TopoDS::Face(it.Current());
        BRepAdaptor_Surface surf(f);
        int type=int(surf.GetType());
        if(type<0 || type>=int(size(types)))type=GeomAbs_OtherSurface;
        double area=0.;
        try {
            GProp_GProps props;
            BRepGProp::SurfaceProperties(f,props,1.e-5,false);
            area=abs(props.Mass());
            if(!isfinite(area)){++areaErrors;area=0.;}
        } catch(const Standard_Failure&) {++areaErrors;}
        total.add(area); byType[type].add(area); byGroup[family(type)].add(area);
        hist[upper_bound(begin(bins),end(bins),area)-begin(bins)].add(area);
        faces.push_back({type,area});
        try { runs.check(f,surf,faces); }
        catch(const Standard_Failure&) {++edgeErrors;}
    }
    Count tiny,tinyOther,bilinear,panels,smallPanels;
    int clusters=0,largest=0;
    // Two repeating plane directions on a folded sheet do not describe
    // an arc. Require both directions to recur before exempting a run.
    struct Directions { V a=V::Zero(),b=V::Zero();int na=0,nb=0;bool more=false; };
    map<int,Directions> dirs;
    for(int i=0;i<int(faces.size());++i){
        int root=runs.root(i);
        if(!faces[i].panel||-runs.parent[root]<minRun)continue;
        auto& d=dirs[root];auto n=faces[i].normal;
        if(!d.na||(d.a-n).norm()<1.e-6){if(!d.na)d.a=n;++d.na;}
        else if(!d.nb||(d.b-n).norm()<1.e-6){if(!d.nb)d.b=n;++d.nb;}
        else d.more=true;
    }
    vector<double> areas;
    for(int i=0;i<int(faces.size());++i) {
        auto& f=faces[i];
        areas.push_back(f.area);
        bool isSmall=f.area<total.area*tinyFraction;
        if(isSmall) {
            tiny.add(f.area);
            if(family(f.type)!=1)tinyOther.add(f.area);
        }
        if(f.bilinear)bilinear.add(f.area);
        if(!f.panel)continue;
        int root=runs.root(i),count=-runs.parent[root];
        if(count<minRun)continue;
        auto& d=dirs[root];
        if(!d.more&&min(d.na,d.nb)>=2&&(d.a-d.b).norm()>.001)continue;
        if(root==i)++clusters;
        largest=max(largest,count);
        panels.add(f.area);
        if(isSmall)smallPanels.add(f.area);
    }
    sort(areas.begin(),areas.end());
    auto quantile=[&](double q) {
        if(areas.empty())return 0.;
        double pos=q*(areas.size()-1);
        size_t k=size_t(pos);
        return areas[k]+(areas[min(k+1,areas.size()-1)]-areas[k])*(pos-k);
    };
    J result={{"faces",total.n},{"area_mm2",total.area},
              {"tiny_cutoff_mm2",total.area*tinyFraction},
              {"tiny_faces",tiny.stats(total)},{"tiny_nonanalytic_faces",tinyOther.stats(total)},
              {"bilinear_splines",bilinear.stats(total)},{"faceted_panels",panels.stats(total)},
              {"tiny_faceted_panels",smallPanels.stats(total)},
              {"face_area_mm2",{{"min",quantile(0.)},{"p10",quantile(.1)},
                                {"median",quantile(.5)},{"p90",quantile(.9)},{"max",quantile(1.)}}},
              {"area_errors",areaErrors},{"panel_check_errors",edgeErrors}};
    if(byType[GeomAbs_Torus].n)result["torus_edges"]=torusEdges(shape);
    auto& p=result["faceted_panels"];
    p["clusters"]=clusters; p["largest_cluster_faces"]=largest;
    p["min_cluster_faces"]=minRun; p["max_angle_deg"]=maxAngle;
    for(size_t k=0;k<size(types);k++)result["types"][types[k]]=byType[k].stats(total);
    for(size_t k=0;k<size(groups);k++)result["groups"][groups[k]]=byGroup[k].stats(total);
    for(size_t k=0;k<size(hist);k++) {
        J b=hist[k].stats(total);
        b["min_inclusive_mm2"]=k?bins[k-1]:0.;
        b["max_exclusive_mm2"]=k==size(bins)?J(nullptr):J(bins[k]);
        result["area_histogram"].push_back(b);
    }
    return result;
}

J qualityDelta(const J& ref,const J& out) {
    J delta={{"faces",out.at("faces").get<int>()-ref.at("faces").get<int>()},
             {"area_mm2",difference(ref,out,"area_mm2")},
             {"complete",ref.at("area_errors")==0 && out.at("area_errors")==0 &&
                         ref.at("panel_check_errors")==0 && out.at("panel_check_errors")==0}};
    auto changes=[&](const J& a,const J& b)->J{
        return {{"faces",b.at("faces").get<int>()-a.at("faces").get<int>()},
                {"area_mm2",difference(a,b,"area_mm2")},
                {"area_share_pp",difference(a,b,"area_pct")}};
    };
    for(auto key:{"tiny_faces","tiny_nonanalytic_faces","faceted_panels","tiny_faceted_panels","bilinear_splines"})
        delta[key]=changes(ref.at(key),out.at(key));
    for(auto key:{"types","groups"})
        for(const auto& [k,a]:ref.at(key).items())
            delta[key][k]=changes(a,out.at(key).at(k));
    delta["type_area_distance_pct"]=distancePct(ref.at("types"),out.at("types"),"area_pct");
    delta["size_area_distance_pct"]=distancePct(ref.at("area_histogram"),out.at("area_histogram"),"area_pct");
    delta["size_count_distance_pct"]=distancePct(ref.at("area_histogram"),out.at("area_histogram"),"face_pct");
    return delta;
}
