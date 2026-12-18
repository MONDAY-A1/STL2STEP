"""Independent helical surfaces. All input files are generated from equations."""
from geometry_acceptance import Model,radial
from pathlib import Path
from math import sin,cos,tau
import numpy as np
import json,os,subprocess,sys,tempfile,time
dev=Path(__file__).resolve().parents[1]
app=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else dev.parent/'发布/STL2STEP.exe'

def point(r,a,z):return (r*cos(a),r*sin(a),z)
def connect(t,bottom,top,closed=True):
    for k in range(0 if closed else 1,len(bottom)):
        a,b,c,d=bottom[k-1],bottom[k],top[k],top[k-1]
        t.extend([(a,b,d),(d,b,c)])
def ridge(name,turns=2.25,hand=1,strip=False,variable=False):
    section=[(5.,0.),(5.8,.46),(5.,.92)]
    if strip:section=section[:2]
    t=[];count=round(84*turns)
    for k in range(count+1):
        u=k/count
        pts=[point(r,hand*tau*turns*u,z+1.75*turns*u*(1+.15*u if variable else 1)) for r,z in section]
        if k:connect(t,prev,pts,not strip)
        if not strip and k in (0,count):t.append(pts)
        prev=pts
    return Model(name,np.array(t),{},0 if strip else 1)
def thread(name,hand=1,starts=1,turns=2,outer=0,steps=64):
    # Sweep a periodic linear tooth profile and clip to perpendicular end planes.
    profile=[(0,5.),(.32,5.8),(.48,5.8),(.8,5.),(1.,5.)]
    ring=[]
    for i in range(starts):
        for (a,r),(b,s) in zip(profile,profile[1:]):
            for u in np.linspace(0,1,round((b-a)*steps/starts),endpoint=False):
                ring.append(((i+a+(b-a)*u)*tau/starts,r+(s-r)*u))
    t=[];count=round(steps*turns)
    for k in range(count+1):
        z=k/count*turns*2*starts
        pts=[point(r,a+hand*tau*k/count*turns,z) for a,r in ring]
        if k:connect(t,prev,pts)
        if k in (0,count):
            if outer:
                rim=[point(outer,a+hand*tau*k/count*turns,z) for a,r in ring]
                connect(t,pts,rim)
                if k:connect(t,first,rim)
                first=rim
            else:
                for j in range(len(pts)):t.append([pts[j-1],pts[j],(0.,0.,z)])
        prev=pts
    return Model(name,np.array(t),{})
def run(model,*flags):
    if model.solids==0:
        from warning_review import save_stl
        path=out/(model.name+'.stl')
        save_stl(path,model.mesh)
    else:path=model.write(out)
    dst=path.with_suffix(".step")
    report=path.with_suffix(".json")
    now=time.perf_counter()
    r=subprocess.run([app,"convert",path,"--output",dst,"--report",report,*flags],capture_output=True,timeout=90)
    if not report.exists():raise RuntimeError((r.returncode,r.stderr))
    data=json.loads(report.read_bytes());part=data['parts'][0]
    print(model.name,len(model.mesh),r.returncode,part.get('strategy'),part.get('helix',{}).get('lead_mm'),data.get("result",{}).get("types"),data.get('error'),round(time.perf_counter()-now,2),flush=True)
    return data
def circular_grooves():
    from geometry_acceptance import ring,connect as link
    t=[]
    for i in range(9):
        pts=ring(72,5.+(i%2)*.6,i*.75)
        if i:link(t,prev,pts)
        if i in (0,8):
            for j in range(len(pts)):t.append([pts[j-1],pts[j],(0.,0.,i*.75)])
        prev=pts
    return Model("grooves",np.array(t),{})
if __name__=="__main__":
    out=Path(tempfile.mkdtemp(dir=dev/"build",prefix="screw-"))
    print(out,flush=True)
    rows=[]
    def positive(model,lead,hand,bands,pitch=None,*flags):
        result=run(model,*flags)
        p=result["parts"][0];assert p.get("strategy")=="helical_sweep",model.name
        h=p["helix"]
        assert h["handedness"]==hand and abs(h["lead_mm"]-lead)<.0001
        assert h["sweep_faces"]==bands and abs(h["min_radius_mm"]-5)<.0001 and abs(h["max_radius_mm"]-5.8)<.0001
        if pitch:
            assert abs(h["pitch_mm"]-pitch)<.0001 and h["starts"]==round(lead/pitch)
        assert result['step_published'] and result['readback_completed']
        assert result['topology_check']['status']=='passed' and result['measurement_status']=='complete'
        assert result['result']['solids']==model.solids
        if model.solids:assert result['result']['solid_valid']
        data=Path(result['output']).read_bytes()
        assert data.count(b"ADVANCED_FACE('Helical sweep ")==bands
        mx=max(result['distance_to_mesh'][k]['max_mm'] for k in ('forward','reverse'))
        assert mx<.10,(model.name,mx)
        rows.append(dict(name=model.name,faces=result['result']['faces'],solids=model.solids,helix=h,max_mm=mx,seconds=result['seconds']))
    positive(ridge("ridge"),1.75,'right',3)
    positive(thread("external"),2.,'right',4,2.)
    positive(thread("internal",outer=7),2.,'right',4,2.)
    positive(thread("left",hand=-1).tilted().shuffled(5),2.,'left',4,2.)
    positive(thread("double",starts=2),4.,'right',8,2.)
    positive(ridge("flank",strip=True),1.75,'right',1)
    positive(ridge("quick_left",hand=-1).tilted(),1.75,'left',3,None,'--quick')
    positive(thread("freeform",steps=52,turns=1.5),2.,'right',4,2.,'--freeform','--no-constraints')
    for case in [radial('cylinder',5.,5.,4.),circular_grooves(),ridge('variable',variable=True)]:
        result=run(case)
        assert all("helix" not in p for p in result['parts'])
        rows.append(dict(name=case.name,accepted=False,fallback=result['parts'][0].get('strategy')))
    (out/'results.json').write_text(json.dumps(rows,indent=2),encoding='utf8')
    print("PASS: screw law, readback, labels, negative controls",out)
