"""Quick-mode acceptance with synthetic, non-production geometry only."""
import json,subprocess,time,math
import numpy as np
from pathlib import Path
from regression import box,dest,fixtures,exe,env,reports,write
from warning_review import save_stl
from recover import crossed_caps

def roof(path,closed=True):
    rim=[(0,0,4),(10,0,4),(10,8,4),(0,8,4)]
    triangles=[(a,b,(4,4,4.35)) for a,b in zip(rim,rim[1:]+rim[:1])]
    base=box()
    save_stl(path,base[:2]+base[4:]+triangles if closed else triangles)
    return triangles

def main():
    q=dest/'快速成型'
    q.mkdir(exist_ok=True,parents=True)
    shallow=q/'浅拱顶.stl'
    loose=q/'无支撑拱顶.stl'
    mixed=q/'混合分量.stl'
    star=q/'自交端面.stl'
    oval=q/'椭球外壳.stl'
    roof(shallow)
    skipped=roof(loose,False)
    save_stl(mixed,skipped+box(20))
    crossed_caps(star)
    dtype=[('normal','<f4',(3,)),('tri','<f4',(3,3)),('attr','<u2')]
    a=np.fromfile(fixtures/'sphere.stl',dtype=dtype,offset=84)['tri']
    save_stl(oval,a*np.array([1.1,1.3,.86]))
    results={}
    def test(key,path,mode,code,faces=None,omitted=0,patched=0):
        args=[exe,'convert',path,'--output',q]
        if mode:args.append(mode)
        t=time.perf_counter()
        p=subprocess.run(args,capture_output=True,env=env,timeout=60)
        timing=time.perf_counter()-t
        assert p.returncode==code,(key,p.returncode,p.stderr,p.stdout[:500])
        row=json.loads(p.stdout)
        if mode:
            assert row['quick_mode']==('open' if mode=='--quick' else 'planar_patch')
            summary=row['quick_summary']
            assert summary['omitted_regions']==omitted and summary['patched_regions']==patched,(key,summary)
            assert sum(summary[k+'_triangles'] for k in ['kept','patched','omitted'])==row['mesh']['triangles']
            assert 0<=summary['retained_source_area_pct']<=100
        else:assert 'quick_mode' not in row
        if code==3:
            assert not row['step_published'] and 'output' not in row
        else:
            assert row['step_written'] and row['readback_completed'] and row['step_published']
            assert row['validation_status']=='passed' and row['verification_check']=='complete'
            assert ('_quick' in Path(row['output']).stem)==bool(mode)
            if mode:assert 'quick_reference' in row['review_reasons'] and code!=0
            view=subprocess.run([exe,'inspect',row['output']],capture_output=True,env=env,check=True,timeout=60)
            checked=json.loads(view.stdout)['step']
            assert checked['faces']==row['result']['faces'] and checked['types']==row['result']['types']
            if faces:assert faces==checked['faces'],(key,checked['faces'])
        results[key]=dict(wall_seconds=timing,**row)
        print(key,code,row.get('result',{}).get('types'),round(timing,3),flush=True)
        return row
    missing=test('skip',shallow,'--quick',2,5,1)
    fixed=test('patch',shallow,'--quick-patch',2,6,0,1)
    assert missing['quick_summary']['omitted_triangles']==fixed['quick_summary']['patched_triangles']==4
    assert missing['over_tolerance'] and fixed['over_tolerance'] and 'approximate_planar_patches' in fixed['review_reasons']
    assert fixed['distance_to_mesh']['forward']['max_mm']<missing['distance_to_mesh']['forward']['max_mm']
    test('existing_opening',fixtures/'open.stl','--quick-patch',2,5)
    test('unsupported_only',loose,'--quick-patch',3,None,1)
    test('mixed_components',mixed,'--quick-patch',2,6,1)
    test('normal_strict',star,None,3)
    test('partial_without_keep_surfaces',star,'--quick',2,5,2)
    test('ordinary_box',fixtures/'box.stl',None,0,6)
    test('quick_box',fixtures/'box.stl','--quick',1,6)
    test('quick_cone',fixtures/'frustum.stl','--quick',1,3)
    test('quick_cylinder',fixtures/'cylinder96.stl','--quick',1,3)
    test('quick_nonmanifold',fixtures/'nonmanifold.stl','--quick',2,7)
    ell=test('freeform',oval,'--quick',1,1)
    assert ell['result']['types']=={'bspline':1} and ell['result']['solid_valid'] and ell['result']['solids']==1
    from geometry_acceptance import rounded_plate
    plate=rounded_plate(4.235).write(q)
    for mode,code in [('--quick',1),(None,0)]:
        d=test('rounded_quick' if mode else 'rounded_normal',plate,mode,code,12)
        assert d['result']['types']==dict(plane=6,cylinder=5,cone=1)
        assert d['result']['solid_valid'] and d['result']['solids']==1 and not d['result']['surface_bodies']
    batch=subprocess.run([exe,'convert',shallow,loose,fixtures/'box.stl','--quick','--output',q],
                         capture_output=True,env=env,timeout=45)
    rows=[json.loads(line) for line in batch.stdout.splitlines()]
    assert batch.returncode==3 and [r['exit_code'] for r in rows]==[2,3,1]
    assert [r['step_published'] for r in rows]==[True,False,True]
    write(reports/'快速成型混合队列.json',rows)
    from large_mesh import OUT
    if (OUT/'free120.stl').exists():
        test('large_loft',OUT/'free120.stl','--quick',1,3)
    assert not list(q.glob('*.tmp'))
    write(reports/'快速成型回归.json',{'passed':len(results),'tests':results})
if __name__=='__main__':main()
