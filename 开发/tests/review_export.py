"""Topology gate, readback repair and renderability checks on synthetic data."""
from regression import root,env,exe,reports,fixtures,quad,dest,write
from warning_review import save_stl
from pathlib import Path
import json,os,sys,subprocess,shutil
dev=root/'开发'
fixture=dev/'build/qa192/fixture/engine.exe'
out=dest/'拓扑修复'
out.mkdir(parents=True,exist_ok=True)
worker=dict(os.environ,PATH=str(dev/'build')+';'+str(Path(os.environ['LOCALAPPDATA'])/'STL2STEP-sdk/ucrt64/bin')+';'+os.environ['PATH'])
results={}
def convert(key,src,mode=None,flags=(),failure=None,unmeshed=False):
    binary=fixture if mode else exe
    settings=dict(worker,ROUNDTRIP_FIXTURE=mode) if mode else env
    before=set(out.glob('*.step'))
    p=subprocess.run([binary,'convert',src,*flags,'--output',out],capture_output=True,env=settings,timeout=60)
    row=results[key]=json.loads(p.stdout)
    print(key,p.returncode,row.get('verification_check'),row.get('topology_repair'),row.get('error'),flush=True)
    assert row['exit_code']==p.returncode
    if failure:
        assert p.returncode==3 and not row['step_published'] and 'output' not in row
        assert row['validation_status']=='failed' and row['verification_check']==failure
        assert '模型可能损坏或过于复杂' in row['diagnostic']['message_zh']
        assert before==set(out.glob('*.step')) and 'candidate' not in row
        assert len(row['roundtrip_attempts'])==3
        assert all(a['status']=='failed' for a in row['roundtrip_attempts'])
        if failure=='topology':
            assert row['readback_completed'] and row['topology_check']['status']=='failed'
            issues=row['topology_check']['issues']
            if mode=='holes':assert 'invalid_step_topology' in issues
            if mode=='lost':assert 'solid_lost' in issues
        else:assert not row['readback_completed']
        return
    assert row['step_published'] and row['readback_completed'] and row['verification_check']=='complete'
    if unmeshed:
        assert p.returncode==2 and row['validation_status']=='warning'
        assert row['verification_mesh_status']==row['measurement_status']=='unavailable'
        assert row['verification_triangles']==0 and 'verification_mesh_unavailable' in row['review_reasons']
        assert row['verification_warnings'][0]['check']=='remesh' and '无法评估拟合精度' in row['warning_zh']
        assert row['quality']=='unmeasured_review' and '_unmeasured_review' in Path(row['output']).stem
        assert all(k not in row for k in ('over_tolerance','distance_to_mesh','deviation_markers','verification_faces_adaptive'))
    else:
        assert row['validation_status']=='passed' and row['verification_triangles']>0
        assert row['measurement_status']==row['verification_mesh_status']=='complete'
    assert row['topology_check']['status']=='passed' and not row['topology_check']['issues']
    assert Path(row['output']).is_file() and len(set(out.glob('*.step'))-before)==1
    inspect=subprocess.run([exe,'inspect',row['output']],capture_output=True,env=env,check=True,timeout=45)
    data=json.loads(inspect.stdout)['step']
    assert data['faces']==row['result']['faces']
    if mode in ('once','spatial'):
        assert row['topology_repair']==('shape_fix' if mode=='once' else 'space_curves_3d')
        assert row['roundtrip_attempts'][0]['topology']['status']=='failed'
        assert 'step_repaired' in row['review_reasons'] and p.returncode==1
        assert data['faces']==6 and data['solid_valid'] and abs(data['volume_mm3']-320)<.0001
        assert 'AUTOMOTIVE_DESIGN { 1 0 10303 214 ' in Path(row['output']).read_text(encoding='latin1')
    if mode=='orientation':
        assert data['faces']==1 and abs(data['quality']['area_mm2']-84)<1.e-6
        assert p.returncode==2
def main():
    narrow=out/'极窄平面.stl'
    t=[]
    quad(t,(0,0,0),(10,0,0),(10,.00000025,0),(0,.00000025,0))
    save_stl(narrow,t)
    convert('release',narrow,unmeshed=True)
    convert('release_quick',narrow,flags=('--quick',),unmeshed=True)
    convert('release_patch',narrow,flags=('--quick-patch',),unmeshed=True)
    convert('release_keep',narrow,flags=('--keep-surfaces',),unmeshed=True)
    old=dev/'build/qa164/v163/STL2STEP.exe'
    if old.is_file():
        p=subprocess.run([old,'convert',narrow,'--output',out],capture_output=True,env=env,timeout=45)
        previous=json.loads(p.stdout)
        assert p.returncode==3 and previous['verification_check']=='remesh' and not previous['step_published']
        write(reports/'旧版网格失败.json',previous)
    p=subprocess.run([exe,'convert',narrow,fixtures/'box.stl','--output',out],capture_output=True,env=env,timeout=60)
    batch=[json.loads(a) for a in p.stdout.splitlines()]
    assert p.returncode==2 and [r['exit_code'] for r in batch]==[2,0]
    assert [r['validation_status'] for r in batch]==['warning','passed']
    assert all(r['step_published'] and Path(r['output']).is_file() for r in batch)
    assert batch[0]['output']!=results['release']['output']
    write(reports/'网格失败混合队列.json',batch)
    convert('regular',fixtures/'box.stl')
    convert('open',fixtures/'open.stl',flags=('--quick',))
    if '--fixture' in sys.argv:
        subprocess.run([sys.executable,dev/'tests/build_fixture.py'],check=True)
        for mode in ('holes','lost','invalid','unreadable','once','spatial'):
            failure={'holes':'topology','lost':'topology','invalid':'topology','unreadable':'step_import'}.get(mode)
            convert('fixture_'+mode,fixtures/'box.stl',mode,failure=failure)
        convert('fixture_quick',fixtures/'box.stl','holes',('--quick-patch',),'topology')
        convert('fixture_surface',fixtures/'box.stl','holes',('--keep-surfaces',),'topology')
        ring=out/'方孔平面.stl'
        t=[]
        a=[(0,0,0),(10,0,0),(10,10,0),(0,10,0)]
        b=[(3,3,0),(7,3,0),(7,7,0),(3,7,0)]
        for i in range(4):quad(t,a[i-1],a[i],b[i],b[i-1])
        save_stl(ring,t)
        convert('wire_orientation',ring,'orientation')
        convert('split_rim',ring,'split_rim')
        convert('near_seam',fixtures/'box.stl','near_seam')
        convert('large_gap',fixtures/'box.stl','large_gap')
        convert('single_shell',fixtures/'box.stl','single_shell')
        seam=results['single_shell']
        assert seam['parts'][0]['integration']['surface_bodies_before']==1
        assert seam['result']['solid_valid'] and seam['result']['solids']==1 and seam['result']['faces']==6
        joined=results['near_seam']
        assert len(joined['parts'][0]['integration']['attempts_mm'])==2
        assert joined['result']['solid_valid'] and joined['result']['solids']==1
        assert results['large_gap']['result']['solids']==0
        grouped=results['split_rim']
        assert grouped['parts'][0]['integration']['merged_planes']==3
        assert grouped['result']['types']=={'plane':1} and grouped['result']['surface_bodies']==1
        assert abs(grouped['result']['quality']['area_mm2']-84)<1.e-6
        assert b'FACE_BOUND(' in Path(grouped['output']).read_bytes()
    assert not list(out.glob('*.tmp'))
    write(reports/('拓扑修复专项.json' if '--fixture' in sys.argv else '网格检查.json'),results)
    for kind in (['remesh','topology','repaired'] if '--fixture' in sys.argv else ['remesh']):
        args=[sys.executable,dev/'tests/window_test.py','--sample',fixtures/'box.stl','--review-export',kind]
        if kind!='remesh':args+=['--exe',fixture]
        mode='spatial' if kind=='repaired' else 'holes'
        p=subprocess.run(args,env=dict(worker,ROUNDTRIP_FIXTURE=mode,PYTHONUTF8='1'),capture_output=True,timeout=130)
        print(p.stdout.decode(),p.stderr.decode(),flush=True)
        assert p.returncode==0
        folder=Path(p.stdout.decode().strip().split(kind+' ',1)[-1])
        for i in range(2):
            shutil.copy2(folder/(kind+str(i)+'.png'),out/(kind+str(i)+'.png'))
if __name__=='__main__':main()
