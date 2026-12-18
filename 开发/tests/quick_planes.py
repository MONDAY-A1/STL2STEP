"""Plane retention and local failure isolation on synthetic geometry."""
from pathlib import Path
import json, math, subprocess, time
import numpy as np
from regression import box, quad, dest, root, reports, exe, env, write
from warning_review import save_stl

def samples():
    yield '薄板', np.array(box())*[10,10,.0005], 6, 0, 16000.72
    t=[]
    for i in range(405):
        quad(t,(i,0,i%2),(i+1,0,1-i%2),(i+1,5,1-i%2),(i,5,i%2))
    yield '连续折板', t, 405, 0, 405*5*math.sqrt(2)
    yield '三角端面', t[:32]+[((0,0,0),(0,5,0),(-1,0,1))],17,0,82.5*math.sqrt(2)
    t=[]
    def ring(size):
        c=[(size,size),(-size,size),(-size,-size),(size,-size)]
        return [(x+(u-x)*i/320,y+(v-y)*i/320,0)
                for (x,y),(u,v) in zip(c,c[1:]+c[:1]) for i in range(320)]
    a,b=ring(20),ring(10)
    for i in range(len(a)):
        quad(t,a[i-1],a[i],b[i],b[i-1])
    yield '长轮廓通孔', t, 1, 0, 1200
    t=[]
    quad(t,(0,0,0),(20,0,0),(20,8,0),(0,8,0))
    quad(t,(20,0,0),(21,0,.2),(21,8,.25),(20,8,0))
    yield '平面接扭曲过渡',t.copy(),1,2,160
    quad(t,(21,0,.2),(29,0,3),(29,8,3.05),(21,8,.25))
    yield '双侧平面接扭曲过渡',t,2,2,160+64*math.sqrt(1+.35**2+(.05/8)**2)
    t=[]
    quad(t,(0,0,0),(10,0,0),(10,10,0),(0,10,0))
    quad(t,(10,0,0),(20,0,2),(20,10,2),(10,10,0))
    yield '浅折板',t,2,0,100+10*math.sqrt(104)
    t=[]
    for i in range(15):
        quad(t,(i,0,(i%2)*.125),(i+1,0,(1-i%2)*.125),(i+1,5,(1-i%2)*.125),(i,5,(i%2)*.125))
    yield '连续浅折板',t,15,0,75*math.sqrt(1+.125**2)
    t=[]
    # An irregular open bend with no reliable analytical trim. Its
    # uniform strips must not be emitted as independent flat faces.
    def pt(i,y):
        return (10*math.sin(i*.1),y,7*(1-math.cos(i*.1)))
    quad(t,(-10,0,0),pt(0,0),pt(0,5),(-10,5,0))
    for i in range(16):
        quad(t,pt(i,0),pt(i+1,0),pt(i+1,5),pt(i,5))
    yield '平面接连续弯带',t,1,32,50
    t=[]
    p=[(0,0,0),(10,0,0),(10,8,.000002),(0,8,0)]
    quad(t,*p)
    yield '微噪声平面',t,1,0,80

def main():
    folder=dest/'快速平面保留'
    folder.mkdir(parents=True,exist_ok=True)
    old=root/'开发/build/qa161/v160/STL2STEP.exe'
    rows={}
    for name,tri,count,omitted,area in samples():
        f=folder/(name+'.stl')
        save_stl(f,tri)
        rows[name]={}
        for version,binary,mode in [('1.6.0',old,'--quick'),('quick',exe,'--quick'),('patch',exe,'--quick-patch')]:
            if version=='1.6.0' and not old.is_file():continue
            target=folder/version
            target.mkdir(exist_ok=True)
            start=time.perf_counter()
            p=subprocess.run([binary,'convert',f,mode,'--output',target],capture_output=True,env=env,timeout=90)
            r=json.loads(p.stdout)
            r['wall_seconds']=time.perf_counter()-start
            rows[name][version]=r
            result=r.get('result',{})
            print(name,version,p.returncode,result.get('types'),r.get('error'),flush=True)
            if version=='1.6.0':continue
            assert p.returncode==(1 if name=='薄板' else 2),r
            assert r['step_published'] and r['readback_completed'] and r['verification_check']=='complete'
            assert result['types']=={'plane':count} and result['solid_valid']==(name=='薄板'),r
            assert math.isclose(result['quality']['area_mm2'],area,rel_tol=2e-6),(name,result['quality']['area_mm2'],area)
            q=r['quick_summary']
            assert q['omitted_triangles']==omitted and q['patched_triangles']==0
            assert q['kept_triangles']==len(tri)-omitted and r['component_count']==1
            part=r['parts'][0]
            assert part['kept_planar_regions']==part['planar_regions']==count
            assert not part['invalid_planar_regions']
            if name=='长轮廓通孔':
                assert Path(r['output']).read_bytes().count(b'FACE_BOUND(')>=1
    write(reports/'快速平面保留.json',rows)

    verify_outputs(rows)

def verify_outputs(rows):
    spec=[v[k] for v in rows.values() for k in ('quick','patch')]
    p=subprocess.run([exe,'inspect',*(r['output'] for r in spec)],capture_output=True,env=env,check=True,timeout=90)
    results=json.loads(p.stdout)
    assert len(results)==len(spec)
    for r,d in zip(spec,results):
        assert d['step']['types']==r['result']['types'] and d['step']['faces']==r['result']['faces']
        assert d['step']['solid_valid']==r['result']['solid_valid']
        assert abs(d['step']['quality']['area_mm2']-r['result']['quality']['area_mm2'])<1e-6
    write(reports/'平面保留独立复读.json',results)
    print('Independent readback PASS',len(results))

if __name__=='__main__':main()
