"""Paired tests on generic synthetic closed components and true openings."""
import json,subprocess,sys,os
from pathlib import Path
import numpy as np
from regression import box,dest,exe,env,reports,write,root
from industrial import stations
from warning_review import save_stl
dev=root/'开发'
old=dev/'build/qa190/v180/STL2STEP.exe'
folder=dest/'完整性专项'
folder.mkdir(exist_ok=True,parents=True)
def roof(noise=0.,flat=False,seed=5,n=16):
    rng=np.random.default_rng(seed)
    points=[]
    for i in range(n+1):
        for j in range(n+1):
            x,y=i*1.,j*1.
            if i*j and max(i,j)<n:x,y=np.array([x,y])+rng.uniform(-.22,.22,2)
            z=5 if flat else 5+1.4*np.sin(x*np.pi/n)*np.sin(y*np.pi/n)
            if min(i,j)>0 and max(i,j)<n:z+=rng.uniform(-noise,noise)
            points.append([x,y,z])
    a=np.array(points).reshape((n+1,n+1,3))
    t=[]
    for i in range(n):
        for j in range(n):
            u,v,w,x=a[i,j],a[i+1,j],a[i+1,j+1],a[i,j+1]
            t.extend([(u,v,w),(u,w,x)])
    for q in [a[:,0],a[-1],a[::-1,-1],a[0,::-1]]:
        l,r=(*q[0,:2],0),(*q[-1,:2],0)
        for u,v in zip(q,q[1:]):t.append((l,u,v))
        t.append((l,q[-1],r))
    t.extend([((0,0,0),(n,n,0),(n,0,0)),((0,0,0),(0,n,0),(n,n,0))])
    return np.array(t)
def cases():
    b=np.array(box(),float)
    for d,name in [(.0007,'crack'),(.08,'wide')]:
        v=b.copy();v[0,0,0]+=d
        yield name,v
    yield 'opening',b[:-2]
    for shape in ['cone','cylinder']:
        t=stations(shape,[(10-i*.15 if shape=='cone' else 10,i) for i in range(13)],64).mesh
        t[(t[:,:,2]==6)&(t[:,:,0]>9.-(shape=='cone'))&(abs(t[:,:,1])<.45),0]+=.43
        yield shape,t
    for flat in [True,False]:
        a=roof(flat=flat)
        a[(abs(a[:,:,0]-8)<.4)&(abs(a[:,:,1]-8)<.4),2]+=.5
        yield 'flat_spike' if flat else 'curved_spike',a
    yield 'irregular',roof()
    yield 'rough',roof(.024)
    yield 'rougher',roof(.038)
    yield 'ellipsoid',np.fromfile(dest/'标准件/sphere.stl',dtype=[('n','<f4',3),('t','<f4',(3,3)),('a','<u2')],offset=84)['t']*[1.1,1.3,.86]
def check(binary,path,flags=()):
    output=folder/('previous' if binary==old else 'trial' if binary!=exe else 'release')
    output.mkdir(exist_ok=True)
    p=subprocess.run([binary,'convert',path,*flags,'--output',output],env=env if binary in (exe,old) else None,capture_output=True,timeout=60)
    d=json.loads(p.stdout)
    r=d.get('result',{});a=d.get('parts',[{}])[0]
    print(path.stem,flags,d['version'],p.returncode,r.get('types'),a.get('strategy'),a.get('mesh_repair'),a.get('layout_retry'),a.get('quick_closure_retry'),d.get('error'),str(d.get('distance_to_mesh',{}).get('forward',{}).get('max_mm',''))[:7],flush=True)
    return d
def mixed_thresholds(binary):
    mesh=dict(cases())
    src=folder/'mixed.stl'
    save_stl(src,np.concatenate([mesh['flat_spike'],mesh['cylinder']+[35,0,0]]))
    rows=[]
    for flags in [(),('--freeform',),('--quick',),('--quick-patch','--freeform')]:
        for plane in (.02,.6):
            row=check(binary,src,(*flags,'--tolerance',str(plane)))
            assert row['component_count']==2 and row['result']['solids']==2 and row['result']['solid_valid']
            assert row['result']['types']==dict(plane=8,cylinder=1)
            markers=row['deviation_markers']
            assert row['over_tolerance'] and markers['curve_target_mm']==.1 and markers['plane_target_mm']==plane
            assert markers['curved_samples_over']>0 and bool(markers['planar_samples_over'])==(plane==.02)
            assert all(p['target_mm']==(.1 if p['surface']=='curved' else plane) for p in markers['positions'])
            assert abs(markers['max_excess_mm']-markers['positions'][0]['excess_mm'])<1.e-10
            rows.append(row)
    write(reports/'混合测量目标.json',rows)
    print('PASS mixed thresholds',len(rows))

def main():
    trial='--trial' in sys.argv
    binary=dev/'build/engine.exe' if trial else exe
    data={}
    for name,t in cases():
        p=folder/(name+'.stl');save_stl(p,t)
        for flags in [('--keep-surfaces',),('--quick',)]:
            key=name+flags[0]
            data[key]=[check(x,p,flags) for x in ([old,binary] if old.exists() else [binary])]
            current=data[key][-1]
            r=current['result']
            assert current['readback_completed'] and current['step_published'] and not current['topology_check']['issues']
            assert current['measurement_status']=='complete'
            if name in ('wide','opening'):
                assert not r['solid_valid'] and not r['solids'] and 'mesh_repair' not in current['parts'][0]
                continue
            assert r['solid_valid'] and r['solids']==1 and not r['surface_bodies'] and not r['open_shells']
            expected={'plane':5,'bspline':1}
            if name in ('crack','flat_spike'):expected={'plane':6}
            if name in ('cone','cylinder'):expected={'plane':2,name:1}
            if name=='ellipsoid':expected={'bspline':1}
            assert r['types']==expected and not r['quality']['tiny_faces']['faces'] and not r['quality']['faceted_panels']['faces']
            part=current['parts'][0]
            if flags[0]=='--quick':assert not current['quick_summary']['omitted_regions']
            if name=='crack':
                assert part['mesh_repair']['crack']['pairs']==1 and current['mesh']['open_edges']==4
            elif name in ('cone','cylinder','curved_spike','flat_spike'):
                assert len(part['mesh_repair']['isolated_spikes'])==1 and current['over_tolerance']
                top=current['deviation_markers']['positions'][0]
                assert top['distance_mm']>.4 and top['target_mm']==(.02 if name=='flat_spike' else .1)
            else:
                assert 'mesh_repair' not in part and not current['over_tolerance']
            assert not part.get('unexpected_creases')
            fresh=subprocess.run([binary,'inspect',current['output']],env=None if trial else env,capture_output=True,timeout=60,check=True)
            decoded=json.loads(fresh.stdout)['step']
            assert decoded['types']==expected and decoded['solid_valid'] and decoded['solids']==1
    print('PASS integrity',len(data))
    mixed_thresholds(binary)
    write(reports/('完整性试验.json' if trial else '完整性回归.json'),data)
if __name__=='__main__':main()
