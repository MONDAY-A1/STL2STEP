"""Synthetic, independent STEP re-import and product topology checks."""
from pathlib import Path
import math,subprocess,json
import numpy as np
from geometry_acceptance import Model,connect,ring,rounded_plate
from regression import root,exe,env,dest,write,reports,box
from warning_review import save_stl
from quick_planes import samples

def stations(name,rz,n=32,noise=0.,aspect=1.):
    t=[]
    previous=None
    for r,z in rz:
        q=ring(n,r+noise*np.cos(6*np.pi*np.arange(n)/n),z)
        q[:,1]*=aspect
        if previous is None:
            t.extend((q[i],q[i-1],(0,0,z)) for i in range(n))
        else:connect(t,previous,q)
        previous=q
    t.extend((q[i-1],q[i],(0,0,z)) for i in range(n))
    return Model(name,np.array(t),{})

def corner(k):
    xy=[(-10,-6),(8,-6),(10,-4)]
    for a in np.linspace(0,math.pi/2,k+1):xy.append((8+2*math.cos(a),4+2*math.sin(a)))
    xy.append((-10,6))
    t=[]
    base=np.c_[xy,np.zeros(len(xy))]
    top=base+[0,0,5]
    connect(t,base,top)
    for i in range(len(xy)):
        t.extend([(base[i],base[i-1],(0,0,0)),(top[i-1],top[i],(0,0,5))])
    return Model('圆角倒角'+str(k),np.array(t),{})

def cases():
    for k in (2,3,12):
        m=corner(k)
        yield m,dict(plane=7,cylinder=1)
        if k==2:yield m.tilted().shuffled(7),dict(plane=7,cylinder=1)
    arc=[(6+2*math.cos(t),8+2*math.sin(t)) for t in np.linspace(0,math.pi/2,4)]
    turn=stations('端面圆角锥倒角',[(7,0),(8,1)]+arc)
    yield turn,dict(plane=2,cone=1,torus=1,cylinder=1)
    yield turn.tilted().shuffled(9),dict(plane=2,cone=1,torus=1,cylinder=1)
    yield stations('双圆角',[(r,10-z) for r,z in arc[::-1]]+arc),dict(plane=2,torus=2,cylinder=1)
    yield stations('双倒角',[(7,0),(8,1),(8,9),(7,10)]),dict(plane=2,cone=2,cylinder=1)
    for n in (24,48):
        yield stations('近圆'+str(n),[(8,0),(8,10)],n,.0015),dict(plane=2,cylinder=1)
    yield stations('椭圆',[(8,0),(8,10)],48,aspect=.72),dict(plane=2,bspline=1)

def stats(f):
    b=Path(f).read_bytes()
    return {k:b.count(k.encode()+b'(') for k in ['PRODUCT','NEXT_ASSEMBLY_USAGE_OCCURRENCE','OPEN_SHELL','CLOSED_SHELL','MANIFOLD_SOLID_BREP']}

def main():
    folder=dest/'工业特征与体数'
    folder.mkdir(exist_ok=True,parents=True)
    rows={}
    def test(path,key,flags=(),binary=exe,expected=None,bodies=(1,0),control=False):
        out=folder/key
        out.mkdir(exist_ok=True)
        p=subprocess.run([binary,'convert',path,*flags,'--output',out],env=env,capture_output=True,timeout=90)
        d=json.loads(p.stdout)
        r=d.get('result',{})
        print(path.stem,key,p.returncode,r.get('types'),r.get('surface_bodies'),d.get('error'),flush=True)
        rows.setdefault(path.stem,{})[key]=d
        if d.get('output'):d['step_entities']=stats(d['output'])
        if control:return d
        assert p.returncode in (0,1,2) and d['readback_completed'] and d['step_published'],d.get('error')
        assert d['industrial_priority'] and not d['topology_check']['issues']
        assert d['step_entities']['PRODUCT']==1 and not d['step_entities']['NEXT_ASSEMBLY_USAGE_OCCURRENCE']
        assert (r['solids'],r['surface_bodies'])==bodies and not r['loose_faces']
        assert r['solid_valid']==(bodies[1]==0)
        if expected:assert r['types']==expected,(path,r['types'],expected)
        if '--quick' in flags:assert not d['quick_summary']['omitted_triangles']
        chk=subprocess.run([exe,'inspect',d['output']],env=env,capture_output=True,timeout=60,check=True)
        checked=json.loads(chk.stdout)['step']
        for k in ('solids','surface_bodies','shells','types','solid_valid','open_shells'):assert checked[k]==r[k]
        return d
    for m,expect in cases():
        path=m.write(folder)
        for key,flags in [('默认',()),('快速',('--quick',))]:
            d=test(path,key,flags,expected=expect)
            if '圆角' in m.name:
                part=d['parts'][0]
                src=part if 'fillets' in part else part['surfaces'][0]
                assert all(abs(a['radius_mm']-2)<.0001 for a in src['fillets'])
                if m.name.startswith('圆角倒角'):
                    assert part['planar_chamfers']==1
                    assert abs(d['result']['volume_mm3']-(240-2-4+math.pi)*5)<.002
            if '近圆' in m.name:
                assert abs(d['result']['volume_mm3']-640*math.pi)<.002
        if m.name in ('端面圆角锥倒角','圆角倒角2','近圆24'):
            ref=test(path,'自由曲面',('--freeform',),control=True)
            assert not ref['industrial_priority']
    old=root/'开发/build/qa170/v164/STL2STEP.exe'
    def compare(path,expect,bodies):
        test(path,'快速',('--quick',),expected=expect,bodies=bodies)
        if old.exists():test(path,'1.6.4',('--quick',),old,control=True)
    compare(rounded_plate(4.235).write(folder),dict(plane=6,cylinder=5,cone=1),(1,0))
    for name,t,n,_,area in samples():
        if name!='连续折板':continue
        path=folder/(name+'.stl');save_stl(path,t)
        compare(path,dict(plane=n),(0,1))
        assert math.isclose(rows[name]['快速']['result']['quality']['area_mm2'],area,rel_tol=2.e-6)
    for name,t,n,bodies in [('开放盒',box()[:-2],5,(0,1)),('双实体',box()+box(20),12,(2,0)),
                            ('实体和开放盒',box()+box(20)[:-2],11,(1,1))]:
        path=folder/(name+'.stl');save_stl(path,t)
        compare(path,dict(plane=n),bodies)
    write(reports/'工业特征与体数.json',rows)
    print('PASS',len(rows))

if __name__=='__main__':main()
