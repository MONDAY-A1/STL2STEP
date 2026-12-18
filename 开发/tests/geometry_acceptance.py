"""Geometry-first acceptance. Generates its own closed STL solids and exact surface-area budgets.

Run "py tests/geometry_acceptance.py" from the project or the development directory.
No user models are consumed. All run artifacts go in a fresh development/build/extra subdirectory.
"""
from __future__ import annotations
import argparse
import json
import os
import subprocess
import tempfile
from dataclasses import dataclass
from math import cos, sin, hypot, pi, tan
from pathlib import Path

import numpy as np

DEV = Path(__file__).resolve().parents[1]
ROOT = DEV.parent
DEFAULT_EXE = ROOT / "发布" / "STL2STEP.exe"
OUT = DEV / "build" / "extra"
TOLERANCE_MM = 0.02


@dataclass
class Model:
    name: str
    mesh: np.ndarray
    expected: dict  # STEP type -> (unsplit face count, exact total trimmed surface area in mm²)
    solids: int = 1

    def shuffled(self, seed: int) -> Model:
        rng = np.random.default_rng(seed)
        m = rng.permutation(self.mesh, axis=0)
        # Mix starting vertex and winding as well as facet order.
        m = np.take_along_axis(m, rng.random(m.shape[:2]).argsort(axis=1)[:, :, None], axis=1)
        return Model(self.name+"_shuffled", m, self.expected, self.solids)

    def tilted(self) -> Model:
        axis = np.array((.38, -.62, 1.43))
        axis /= np.linalg.norm(axis)
        x, y, z = axis
        k = np.array([[0,-z,y], [z,0,-x], [-y,x,0]])
        rotation = np.eye(3)+sin(1.27)*k+(1-cos(1.27))*k@k
        return Model(self.name+"_tilted", self.mesh@rotation.T + [26.73, -9.246, 4.376],
                     self.expected, self.solids)

    def write(self, folder: Path) -> Path:
        mesh = self.mesh.astype("<f4")
        _, xyz = np.unique(mesh.reshape(-1,3), axis=0, return_inverse=True)
        tri = xyz.reshape(-1,3)
        edges = np.concatenate([tri[:, (i, (i+1)%3)] for i in range(3)])
        _, counts = np.unique(np.sort(edges,axis=1), axis=0, return_counts=True)
        normals = np.cross(mesh[:,1]-mesh[:,0],mesh[:,2]-mesh[:,0])
        lengths = np.linalg.norm(normals,axis=1)
        if np.any(lengths < 1e-9) or np.any(counts != 2):
            raise ValueError(f"fixture is degenerate or open: {self.name}")
        rec = np.zeros(len(mesh), dtype=[("normal","<f4",3),("vertices","<f4",(3,3)),("attr","<u2")])
        rec["normal"] = normals / lengths[:,None]
        rec["vertices"] = mesh
        p = folder / (self.name+".stl")
        p.write_bytes(b"Analytic geometry test".ljust(80,b" ")+len(rec).to_bytes(4,"little")+rec.tobytes())
        return p


def connect(t, a, b):
    """Connect two corresponding loops with alternating diagonals."""
    assert len(a) == len(b)
    for j in range(len(a)):
        x, y, z, w = a[j-1], a[j], b[j], b[j-1]
        t.extend(((x,y,z),(x,z,w)) if j%2 else ((x,y,w),(w,y,z)))


def ring(n, r, z, phase=.038):
    a = np.arange(n)*2*pi/n+phase
    return np.column_stack((r*np.cos(a), r*np.sin(a), np.full(n,z)))


def radial(name, r, top, height, n=67):
    m = []
    base = ring(n,r,0)
    m.extend((base[j],base[j-1],(0.,0.,0.)) for j in range(n))
    if top:
        lid = ring(n,top,height)
        connect(m,base,lid)
        m.extend((lid[j-1],lid[j],(0.,0.,height)) for j in range(n))
    else:
        m.extend((base[j-1],base[j],(0.,0.,height)) for j in range(n))
    kind = "cylinder" if top==r else "cone"
    return Model(name,np.array(m),{"plane":(2 if top else 1,pi*(r*r+top*top)),
                                   kind:(1,pi*(r+top)*hypot(r-top,height))})


def torus():
    r, tube = 6.772, 1.427
    rings = [ring(80, r+tube*cos(t), tube*sin(t), phase=0) for t in 2*pi*np.arange(32)/32]
    m = []
    for i,t in enumerate(rings):
        connect(m,rings[i-1],t)
    return Model("torus",np.array(m),{"torus":(1,4*pi*pi*r*tube)})


def rounded_end(name, radius, start, stem=0., end=pi/2, taper=0.):
    """Revolve a spherical zone round Z. Optional cylinder and cone meet it tangentially."""
    n, m = 72, []
    def cap(loop, z, lower):
        for i in range(n):
            a,b = loop[i-1],loop[i]
            if lower:
                a,b = b,a
            m.append((a,b,(0.,0.,z)))
    if stem and start!=0:
        raise ValueError("an axially tangent cylinder must meet the equator")
    base_r=radius*cos(start)
    centre_z=stem-radius*sin(start)
    foot=ring(n,base_r,0)
    cap(foot,0.,True)
    current=foot
    expected={"plane":(1,pi*base_r**2)}
    if stem:
        current=ring(n,base_r,stem)
        connect(m,foot,current)
        expected["cylinder"]=(1,2*pi*base_r*stem)
    z_end=centre_z+radius*sin(end)
    expected["sphere"]=(1,2*pi*radius*(z_end-stem))
    for a in np.linspace(start,end,14)[1:]:
        if a==pi/2:
            cap(current,z_end,False)
            break
        new=ring(n,radius*cos(a),centre_z+radius*sin(a))
        connect(m,current,new)
        current=new
    if end<pi/2:
        r0=radius*cos(end)
        r1=r0-taper*tan(end)
        if r1<=0 or taper<=0:
            raise ValueError("invalid zone-to-cone tangent")
        lid=ring(n,r1,z_end+taper)
        connect(m,current,lid)
        cap(lid,z_end+taper,False)
        expected["plane"]=(2,pi*(base_r**2+r1**2))
        expected["cone"]=(1,pi*(r0+r1)*hypot(r0-r1,taper))
    return Model(name,np.array(m),expected)


def rounded_plate(first_radius, levels=1, slope=1.):
    """Four dissimilar tangent rounds and an off-centre, two-surface aperture."""
    width,depth,h = 37.2,21.5,5.37
    radii = (first_radius,2.862,3.443,1.993)
    xy = []
    for i, (r, (sx,sy)) in enumerate(zip(radii, ((1,1),(-1,1),(-1,-1),(1,-1)))):
        cx,cy = sx*(width*.5-r), sy*(depth*.5-r)
        for angle in np.linspace(i*pi/2,(i+1)*pi/2,17):
            xy.append((cx+r*cos(angle),cy+r*sin(angle)))
    lower = np.column_stack((xy,np.zeros(len(xy))))
    upper = lower + [0,0,h]
    m = []
    connect(m,lower,upper)
    r,lead = 2.327,1.162
    end_r = r+lead*slope
    offset = np.array([1.73,-.81,0.])
    inside = ring(71,r,0) + offset
    shoulder = ring(71,r,h-lead) + offset
    top = ring(71,end_r,h) + offset
    connect(m,shoulder,inside)
    prev=top
    for j in range(1,levels+1):
        nxt=shoulder if j==levels else ring(71,end_r-lead*slope*j/levels,h-lead*j/levels)+offset
        connect(m,prev,nxt)
        prev=nxt
    # Sweep edge mid-angles, not vertex angles. A long straight edge of the
    # plate spans many hole vertices, which need to see its nearer endpoint.
    for outer,inner,reverse in ((upper,top,False),(lower,inside,True)):
        def mids(loop):
            xy=loop[:,:2]-offset[:2]
            xy/=np.linalg.norm(xy,axis=1)[:,None]
            mid=xy+np.roll(xy,1,axis=0)
            return np.arctan2(mid[:,1],mid[:,0])%(2*pi)
        aa = mids(outer)
        bb = mids(inner)
        o = outer[np.argmax(aa)]
        p = inner[np.argmax(bb)]
        for idx in np.argsort(np.r_[aa,bb]):
            if idx<len(outer):
                tri=(o,outer[idx],p)
                o=outer[idx]
            else:
                tri=(o,inner[idx-len(outer)],p)
                p=inner[idx-len(outer)]
            a,b,c=tri
            if np.cross(b-a,c-a)[2]<=0:
                raise ValueError("overlapping annular triangles")
            m.append(tri[::-1] if reverse else tri)
    cap = width*depth - (1-pi/4.)*sum(r0*r0 for r0 in radii)
    planar = 2*cap-pi*(r*r+end_r*end_r) + 2*h*(width+depth-sum(radii))
    swept = h*pi/2.*sum(radii) + 2*pi*r*(h-lead)
    chamfer = pi*(r+end_r)*hypot(end_r-r,lead)
    name=f"plate_{first_radius:.3f}" if levels==1 else f"dense_sink_{levels}"
    return Model(name,np.array(m),
                 {"plane":(6,planar),"cylinder":(5,swept),"cone":(1,chamfer)})


def generated():
    cylinder = radial("axial_cylinder",7.32145,7.32145,12.417)
    cone = radial("cone",4.839,0.,10.45)
    frustum = radial("frustum",6.913,3.717,9.35)
    plate = rounded_plate(4.235)
    # A local change keeps the external box and all other features fixed.
    variant = rounded_plate(4.965)
    dense = rounded_plate(3.979,11,1.18)
    pair_types = {k:(int(n),a) for k,(n,a) in cylinder.expected.items()}
    for k,(n,a) in cone.expected.items():
        count,area=pair_types.get(k,(0,0.))
        pair_types[k]=(count+n,area+a)
    pair = Model("disjoint_bodies",np.concatenate((cylinder.mesh,cone.mesh+[26.,0.,0.])),pair_types,2)
    dome=rounded_end("spherical_cap",8.563,.417)
    head=rounded_end("hemispherical_end",4.893,0.,stem=7.72)
    shoulder=rounded_end("spherical_transition",6.427,0.,stem=4.831,end=.783,taper=2.244)
    return [cylinder,cone,frustum,cylinder.tilted(),cylinder.shuffled(312),
            torus(),plate,variant,plate.shuffled(742),pair,pair.shuffled(88),
            dome,head,shoulder,shoulder.shuffled(914),dense,dense.tilted(),dense.shuffled(371)]


def invoke(exe, folder, mode, args):
    env = dict(os.environ, PATH=os.environ["SystemRoot"]+r"\System32;"+os.environ["SystemRoot"])
    result = subprocess.run([str(exe),mode,*map(str,args)], cwd=folder,env=env,
                            capture_output=True,timeout=300)
    data = [json.loads(s) for s in result.stdout.decode("utf-8").splitlines()
            if s.startswith(("{","["))]
    if not data:
        raise RuntimeError(f"{mode} failed with {result.returncode}: {result.stderr!r}")
    if len(data)==1 and isinstance(data[0],list):
        return data[0]
    return data


def assess(model, converted, decoded):
    reasons = []
    record = {"name":model.name,"expected":model.expected,"triangles":len(model.mesh),
              "return_code":converted.get("exit_code"),"reasons":reasons}
    if converted.get("exit_code") not in (0,1) or not decoded:
        reasons.append(converted.get("error","no solid STEP"))
        return record
    q=decoded.get("quality")
    if not q:
        reasons.append("missing quality() in STEP readback")
        return record
    if decoded.get("solid_valid") is not True or decoded.get("solids")!=model.solids:
        reasons.append("invalid or missing solid")
    if q!=converted["result"].get("quality"):
        reasons.append("batch and fresh STEP inspection differ")
    if q["area_errors"] or q["panel_check_errors"]:
        reasons.append("incomplete quality statistics")
    if model.name.startswith("dense_sink"):
        holes=[h for part in converted['parts'] for h in part.get('countersinks',[])]
        record["countersinks"]=holes
        if (len(holes)!=1 or decoded["types"].get("cone")!=1 or
                not holes[0].get('step_readback',{}).get("full_cone")):
            reasons.append("missing a complete, round-tripped countersink")
    record["quality"]=q
    record["measured_types"]=decoded["types"]
    record["vertex_fit_mm"]=converted["distance_to_mesh"]["vertices"]["max_mm"]
    if record["vertex_fit_mm"]>TOLERANCE_MM:
        reasons.append("vertex fit above tolerance")
    for k in ("faceted_panels","bilinear_splines","tiny_nonanalytic_faces"):
        if q[k]["faces"]:
            reasons.append(f"{k} = {q[k]['faces']}")
    for kind,(expected_count,area) in model.expected.items():
        value=q["types"][kind]
        n=value["faces"]
        # Up to two analytic faces can represent a periodic primitive after a STEP split.
        if not expected_count<=n<=expected_count*(1 if kind=="plane" else 2):
            reasons.append(f"{kind}: found {n}, expected {expected_count} before seam splitting")
        if abs(value["area_mm2"]-area)>max(.003,.001*area):
            reasons.append(f"{kind} area error above 0.1%")
    if set(decoded["types"])-set(model.expected):
        reasons.append("unexpected surface family")
    return record


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe",type=Path,default=DEFAULT_EXE)
    parser.add_argument("--generate-only",action="store_true")
    args=parser.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    run=Path(tempfile.mkdtemp(prefix="acceptance-",dir=OUT))
    print(run,flush=True)
    models=generated()
    meshes=[m.write(run) for m in models]
    if args.generate_only:
        return
    exe=args.exe.resolve(strict=True)
    batch=invoke(exe,run,"convert",[*meshes,"--output",run,"--tolerance",TOLERANCE_MM])
    if len(batch)!=len(models):
        raise AssertionError("lost jobs in batch")
    by_name={Path(x["input"]).stem:x for x in batch}
    results=[x["output"] for x in batch if x.get("output")]
    checked=invoke(exe,run,"inspect",results) if results else []
    decoded={x["input"]:x.get("step") for x in checked}
    rows={}
    for m in models:
        item=by_name[m.name]
        rows[m.name]=assess(m,item,decoded.get(item.get("output")))

    # Geometry must be stable under reordering or rotation. Check the new
    # independent comparison command against the release's STEP readback.
    comparisons={}
    for m in models:
        base=m.name.removesuffix("_shuffled").removesuffix("_tilted")
        if base==m.name or any("quality" not in rows[i] for i in (m.name,base)):
            continue
        q=rows[m.name]["quality"]
        old=rows[base]["quality"]
        if abs(q["area_mm2"]/old["area_mm2"]-1)>1e-4:
            rows[m.name]["reasons"].append("total area changed under rigid transform or reordering")
        if m.name.endswith("_shuffled"):
            comparison=invoke(exe,run,"compare",[by_name[i]["output"] for i in (base,m.name)])[0]
            delta=comparison.get("quality_delta",{})
            comparisons[m.name]=delta
            if not delta.get("complete") or delta["type_area_distance_pct"]>.01:
                rows[m.name]["reasons"].append("reordering changed type-area distribution")
            elif max(comparison["distance"][k]["max_mm"] for k in ("forward","reverse"))>TOLERANCE_MM:
                rows[m.name]["reasons"].append("reordering changed shape")

    original,variant=rows["plate_4.235"],rows["plate_4.965"]
    if "quality" in original and "quality" in variant:
        for kind in ("plane","cylinder","cone"):
            expected=variant["expected"][kind][1]-original["expected"][kind][1]
            actual=variant["quality"]["types"][kind]["area_mm2"]-original["quality"]["types"][kind]["area_mm2"]
            if abs(actual-expected)>.02:
                variant["reasons"].append(f"local edit changed {kind} area by {actual}, expected {expected}")
    for k,row in rows.items():
        row["passed"]=not row["reasons"]
        print(k,"PASS" if row["passed"] else "FAIL",*row["reasons"],flush=True)
    report={"exe":str(exe),"version":batch[0].get("version"),"models":rows,
            "shuffle_quality_delta":comparisons,"passed":sum(r["passed"] for r in rows.values())}
    (run/"acceptance.json").write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf-8")
    if exe==DEFAULT_EXE.resolve():
        destination=ROOT/"验证结果"/"1.9.2"/"精度与性能报告"/"解析曲面回归.json"
        destination.parent.mkdir(exist_ok=True,parents=True)
        destination.write_bytes((run/"acceptance.json").read_bytes())
    if report["passed"]!=len(rows):
        raise SystemExit(1)


if __name__=="__main__":
    main()
