"""General synthetic rounded enclosures, machined steps, and genuine edges."""
import json, math, subprocess
from pathlib import Path
import numpy as np
from geometry_acceptance import connect,Model
from regression import exe,env,dest,reports,write

def ring(x,y,r,h,num):
    return np.array([(sx*x+r*math.cos(a),sy*y+r*math.sin(a),h)
       for k,(sx,sy) in enumerate(((1,1),(-1,1),(-1,-1),(1,-1)))
       for a in np.linspace(k*math.pi/2,(k+1)*math.pi/2,num+1)])

def example(name,step=False,num=10,detail=6,one=False):
    t=[]
    def cap(q):t.extend([(q[i-1],q[i],(0.,0.,q[0,2])) for i in range(len(q))])
    def run(x,y,profile,base=None):
        for r,h in profile:
            loop=ring(x,y,r,h,num)
            if base is None:cap(loop[::-1])
            else:connect(t,base,loop)
            base=loop
        return base
    start=run(17.,12.,[(3.,-4.),(3.,0.)]) if step else None
    r,h=4.,9.
    a=1.2
    b=1.75
    direction=-1 if step else 1
    lower=[(r-direction*a*(1-math.sin(u)),a*(1-math.cos(u))) for u in np.linspace(0,math.pi/2,detail+1)]
    upper=[(r-b*(1-math.cos(u)),h-b+b*math.sin(u)) for u in np.linspace(0,math.pi/2,detail+1)]
    cap(run(9.,5.,lower+([(r,h)] if one else upper),start))
    return Model(name,np.array(t),{})

def cylinder_checks(folder):
    from industrial import stations
    rows={}
    modes=[[],['--freeform'],['--quick'],['--quick','--freeform'],['--quick-patch'],['--quick-patch','--freeform'],['--keep-surfaces'],['--keep-surfaces','--freeform']]
    for noise in (.042,.081):
        m=stations('圆柱残差'+str(noise),[(12,0),(12,7),(12,18)],48,noise)
        path=m.write(folder)
        for options in modes:
            p=subprocess.run([exe,'convert',path,*options,'--output',folder],env=env,capture_output=True,timeout=45)
            row=json.loads(p.stdout)
            print(m.name,options,p.returncode,row.get('result',{}).get('types'),flush=True)
            assert p.returncode==1 and row['result']['types']=={'plane':2,'cylinder':1}
            assert row['result']['solid_valid'] and row['result']['solids']==1
            assert row['tolerance_mm']==.02 and row['curve_tolerance_mm']==.1
            assert row['over_tolerance']==bool(row['deviation_markers']['positions'])==(noise>.05)
            assert all(a['target_mm']==.1 for a in row['deviation_markers']['positions'])
            info=row['parts'][0]
            assert 'cylinder_layout_relaxed' in row['review_reasons']
            assert abs(info['max_cylinder_error_mm']-noise)<1.e-4
            assert info['surfaces'][0]['extended_cylinder_fit']==(noise>.05)
            rows.setdefault(m.name,[]).append(row)
    for model in [stations('微椭圆',[(12,0),(12,18)],48,aspect=.99),
                  stations('小锥度',[(12,0),(12.08,18)],48),
                  stations('超出放宽范围',[(12,0),(12,7),(12,18)],48,.115)]:
        path=model.write(folder)
        for options in [[],['--freeform']]:
            p=subprocess.run([exe,'convert',path,*options,'--output',folder],env=env,capture_output=True,timeout=60)
            row=json.loads(p.stdout)
            result=row.get('result',{}).get('types',{})
            print(model.name,options,p.returncode,result,flush=True)
            assert 'cylinder' not in result and p.returncode in (0,1,2)
            if model.name=='小锥度':assert result.get('cone')==1
            else:assert result.get('bspline')==1
            rows.setdefault(model.name,[]).append(row)
    write(reports/'全模式圆柱.json',rows)

def curved_checks(folder):
    from industrial import stations
    from geometry_acceptance import ring as hoop
    # Oscillatory radial noise does not change the design axis or taper.
    noise=.081
    theta=np.arange(48)*math.pi/24
    lat=np.linspace(-math.pi/2,math.pi/2,25)
    ts=[]
    rings=[hoop(48,14*np.cos(t)+noise*np.cos(4*theta)*np.cos(t)**3,
                 14*np.sin(t),0.) for t in lat[1:-1]]
    for a,b in zip(rings,rings[1:]):connect(ts,a,b)
    for q,z in [(rings[0][::-1],-14),(rings[-1],14)]:
        ts.extend((q[k-1],q[k],(0.,0.,z)) for k in range(len(q)))
    sphere=Model('带噪球面',np.array(ts),{})
    tt=[]
    rings=[]
    for a in np.arange(32)*math.pi/16:
        tube=5.+noise*math.cos(4*a)
        rings.append(hoop(48,16+tube*math.cos(a),tube*math.sin(a),0.))
    for i,r in enumerate(rings):connect(tt,rings[i-1],r)
    torus=Model('带噪圆环',np.array(tt),{})
    cone=stations('带噪圆锥',[(14,0),(12,10),(10,20)],48,noise)
    arc=[(10+4*math.cos(t),12+4*math.sin(t)) for t in np.linspace(0,math.pi/2,6)]
    blend=stations('带噪圆环过渡',[(14,0)]+arc,48,noise)
    rows={}
    for m,expected in [(cone,dict(plane=2,cone=1)),(torus,dict(torus=1)),(sphere,dict(sphere=1)),
                       (blend,dict(plane=2,cylinder=1,torus=1))]:
        path=m.write(folder)
        for flags in [[],['--freeform'],['--quick'],['--quick','--freeform'],['--quick-patch'],['--quick-patch','--freeform'],['--keep-surfaces'],['--keep-surfaces','--freeform']]:
            p=subprocess.run([exe,'convert',path,*flags,'--output',folder],env=env,capture_output=True,timeout=90)
            row=json.loads(p.stdout)
            r=row.get('result',{})
            print(m.name,flags,p.returncode,r.get('types'),row.get('error'),flush=True)
            assert p.returncode==1 and r['types']==expected and r['solids']==1 and r['solid_valid']
            assert row['over_tolerance'] and row['deviation_markers']['positions'] and row['tolerance_mm']==.02
            part=row['parts'][0]
            assert part['layout_relaxed']
            if m is blend:
                assert part['surfaces'][0]['extended_arc_fit'] and r['quality']['torus_edges']['max_angle_deg']<.001
            elif m is cone:
                assert .08<part['max_cone_error_mm']<.1
            else:assert part['extended_arc_fit']
            rows.setdefault(m.name,[]).append(row)
    write(reports/'全模式规则曲面.json',rows)

def main():
    folder=dest/'通用圆角'
    folder.mkdir(exist_ok=True,parents=True)
    results={}
    examples=[(example('圆角盒'),26,8),(example('粗采样圆角盒',num=3,detail=2),26,8),
              (example('单端圆角',one=True),18,4),(example('台阶试块',step=True),35,8),
              (example('斜置试块',step=True).tilted().shuffled(46),35,8)]
    noisy=example('局部扰动')
    # One intermediate station is 0.024 mm outside its nominal arc.
    z=noisy.mesh[:,:,2]
    z[np.isclose(z,1.2*(1-math.cos(math.pi/12)))]-=.024
    examples.append((noisy,26,8))
    for model,faces,tori in examples:
        src=model.write(folder)
        results[model.name]={}
        for key,options in [('normal',[]),('quick',['--quick'])]:
            p=subprocess.run([exe,'convert',src,*options,'--output',folder],env=env,capture_output=True,timeout=60)
            data=json.loads(p.stdout)
            r=data.get('result',{})
            info=data.get('parts',[{}])[0]
            print(model.name,key,p.returncode,info.get('strategy'),r.get('types'),data.get('error'),flush=True)
            results[model.name][key]=data
            assert p.returncode in (0,1) and data['step_published'] and data['readback_completed']
            assert info['strategy']=='rounded_parallel_sections'
            assert r['solid_valid'] and r['solids']==1 and not r['surface_bodies'] and r['shells']==1
            assert r['types']['torus']==tori and r['faces']==faces and r['types']['plane']==(11 if faces==35 else 6)
            assert r['quality']['faceted_panels']['faces']==0 and not data.get('surface_quality_warning')
            edge=r['quality']['torus_edges']
            assert edge['checked']==4*tori and not edge['unmeasured'] and edge['max_angle_deg']<.001,edge
            profile=info['rounded_profiles'][0]
            if model.name=='局部扰动':
                assert info['layout_relaxed'] and .02<profile['residual_mm']<.03
                assert 'tangent_layout_relaxed' in data['review_reasons'] and not data['over_tolerance']
                assert data['tolerance_mm']==.02 and not data['deviation_markers']['positions']
            assert abs(profile['lower_blend_mm']-1.2)<.0002 and abs(profile['wall_corner_mm']-4.)<.0002
            assert abs(profile['upper_blend_mm']-(0 if tori==4 else 1.75))<.0002
            if options:assert data['quick_summary']['omitted_regions']==0
            dec=json.loads(subprocess.run([exe,'inspect',data['output']],capture_output=True,env=env,check=True).stdout)['step']
            assert dec['types']==r['types'] and dec['solids']==1 and not dec['open_shells']
    write(reports/'通用圆角.json',results)
    print('PASS rounded profiles',len(results)*2)
    cylinder_checks(folder)
    curved_checks(folder)
if __name__=='__main__':main()
