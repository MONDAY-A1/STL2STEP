"""Optional local benchmark. Only this named sheet sample is converted.
The old STEP is read independently for before/after counts, never for fitting.
"""
from diagnostics import root, dest, sha, write, env, exe
from pathlib import Path
import json, subprocess

def invoke(*args):
 proc=subprocess.run([exe,*args],cwd=root,capture_output=True,env=env,timeout=150)
 assert proc.returncode in [0,1],(proc.stdout[:500],proc.stderr[:500])
 return json.loads(proc.stdout)

def main():
 input_file=root/'重点测试'/'钣金A.stl'
 previous=input_file.with_name('钣金A_rebuilt_2.step')
 files=[p for p in [input_file,previous] if p.exists()]
 original={p.name:sha(p) for p in files}
 out=dest/'重建模型'
 out.mkdir(exist_ok=True,parents=True)
 row=invoke('convert',input_file,'--output',out)
 write('钣金A_转换.json',row)
 result=invoke('inspect',row['output'])['step']
 holes=[h for piece in row['parts'] for h in piece.get('countersinks',[])]
 old=invoke('inspect',previous)['step'] if previous.exists() else None
 assert original=={p.name:sha(p) for p in files}
 assert row['step_published'] and result['solid_valid'] and result['solids']==1
 assert not row['over_tolerance'] and result['types']['cone']==len(holes)==4
 assert all(h['step_readback']['full_cone'] and h['step_readback']['circular_boundaries']==2 and
            h['step_readback']['plane_and_cylinder_adjacent'] and
            h['step_readback']['max_ring_delta_mm']<row['tolerance_mm'] for h in holes)
 assert result['quality']['bilinear_splines']['faces']==0
 assert len({tuple(round(v,2) for v in h['mouth_center_mm']) for h in holes})==len(holes)
 check=dict(passed=True,version=row['version'],sha256=original,output=row['output'],
       previous_output=old,readback=result,countersinks=holes,distance=row['distance_to_mesh'],
       review_reasons=row['review_reasons'],seconds=row['seconds'],peak_MiB=row['peak_MiB'])
 write('钣金A_沉孔验收.json',check)
 print(row['output'],result['types'],result['faces'],row['seconds'],row['peak_MiB'])
 print('PASS: four whole cones, eight circular rims, adjacency, sampled error and input hashes')

if __name__=='__main__':main()
