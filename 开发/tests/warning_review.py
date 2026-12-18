"""Verify topology warnings and bidirectional sampling with manufactured test meshes."""
from diagnostics import run,dest,write
from pathlib import Path
import math,json,subprocess,os,struct
from diagnostics import exe,env,root
import numpy as np

def save_stl(path,tri):
 with path.open('wb') as f:
  f.write(struct.pack('<80sI',b'Warning and display regression',len(tri)))
  for a,b,c in tri:f.write(struct.pack('<12fH',0,0,0,*a,*b,*c,0))

def assert_points(row):
 points=row['deviation_markers']
 forward=row['distance_to_mesh']['forward']
 reverse=row['distance_to_mesh']['reverse']
 mx=max(forward['max_mm'],reverse['max_mm'])
 tol=row['tolerance_mm']
 assert row['over_tolerance']==bool(points['over_samples']) and row['curve_tolerance_mm']==.1
 assert points['over_samples']==points['forward_samples_over']+points['reverse_samples_over']
 rows=points['positions']
 assert bool(rows)==row["over_tolerance"] and len(rows)<=96 and len(rows)<=points['over_samples']
 if rows:
  assert abs(rows[0]['excess_mm']-points['max_excess_mm'])<1e-10
  assert all(x['excess_mm']>=y['excess_mm'] for x,y in zip(rows,rows[1:]))
 for p in rows:
  d=p['distance_mm']
  limit=tol if p['surface']=='plane' else .1
  assert d>limit==p['target_mm'] and abs(p['excess_mm']-(d-limit))<1.e-10
  delta=math.dist(p['sample_xyz_mm'],p['step_xyz_mm'])
  assert abs(delta-(d if p['direction']=='forward' else 0))<1.e-7
  assert all(math.isfinite(x) for x in p['step_xyz_mm'])
 return dict(peak=mx,over_samples=points['over_samples'],markers=len(rows))

def main():
 folder=dest/'警告与超差测试'
 folder.mkdir(parents=True,exist_ok=True)
 # Three and four rectangular sheets share one edge. This includes two
 # opposite coplanar pairs in the four-use case. No input triangle can vanish.
 custom=[]
 for n in (3,4):
  triangles=[]
  for k in range(n):
   a=2*math.pi*k/n
   x,y=round(math.cos(a)*4,6),round(math.sin(a)*4,6)
   p,q,r,s=(0,0,0),(0,0,7),(x,y,7),(x,y,0)
   triangles.extend([(p,q,r),(p,r,s)])
  for suffix,t in [('',triangles),('_mixed',np.random.default_rng(11).permutation(triangles))]:
   file=folder/f'panels_{n}{suffix}.stl'
   save_stl(file,t);custom.append(file)
 from geometry_acceptance import radial
 coarse=radial('coarse',7,7,11,16).write(folder)
 paths=custom+[coarse]+[dest/'标准件'/f'{k}.stl' for k in ['nonmanifold','open','cylinder16','box']]
 proc=subprocess.run([exe,'convert',*paths,'--output',folder],cwd=root,env=env,capture_output=True,timeout=90)
 rows=[json.loads(line) for line in proc.stdout.splitlines()]
 assert len(rows)==9 and proc.returncode==2,[r.get('error') for r in rows]
 out={}
 for row in rows:
  assert row['step_published'] and row['exit_code']<3 and 'failed_stage' not in row
  name=Path(row['input']).stem
  info=assert_points(row)
  assert sum(p['source_triangles'] for p in row['parts'])==row['mesh']['triangles']
  checked=run('inspect',row['output'])['step']
  assert checked['faces']==row['result']['faces']
  if name.startswith('panels_'):
   n=int(name.split('_')[1])
   assert row['mesh']['non_manifold']==1 and row['mesh']['open_edges']==3*n
   assert row['component_count']==n and checked['faces']==n
  if name.startswith('panels_') or name=='nonmanifold':
   assert row['input_status']=='non_manifold_input'
   assert set(row['input_warnings'])=={'open_edges','non_manifold_edges'}
   assert 'input_non_manifold_edges' in row['review_reasons']
  if name=='open':assert row['input_warnings']==['open_edges']
  if name=='cylinder16':
   assert not row['over_tolerance'] and .09<info['peak']<.1 and checked['solid_valid']
  if name=='coarse':
   assert row['over_tolerance'] and row['exit_code']==1 and checked['solid_valid']
   assert row['deviation_markers']['reverse_samples_over']>0
   for m in row['deviation_markers']['positions']:
    x,y,z=m['step_xyz_mm']
    assert min(abs(math.hypot(x,y)-7),abs(z),abs(z-11))<=.0011
  if name=='box':assert row['exit_code']==0 and not info['markers']
  out[name]=dict(info,faces=checked['faces'],warnings=row['input_warnings'],exit_code=row['exit_code'])
 # No marker leakage into a second run with a different target.
 loose=run('convert',paths[-2],'--tolerance','0.15','--output',folder)
 assert not assert_points(loose)['markers']
 saved=json.loads((dest/'精度与性能报告/曲面保留回归.json').read_bytes())['kept']
 assert assert_points(saved)['markers'] and saved['deviation_markers']['forward_samples_over']
 assert saved['deviation_markers']['positions'][0]['direction']=='forward'
 from regression import box
 # Closed rectangular blocks touch on one edge only. The input is
 # non-manifold with no single-use edge. Both volumes must be retained.
 closed=folder/'closed_touch.stl'
 save_stl(closed,box()+list(np.array(box())+[10,8,0]))
 joined=run('convert',closed,'--output',folder,expected=1)
 assert joined['mesh']['non_manifold']==1 and joined['mesh']['open_edges']==0
 assert joined['input_warnings']==['non_manifold_edges']
 assert joined['result']['solids']==2 and joined['result']['solid_valid']
 assert sum(p['source_triangles'] for p in joined['parts'])==24
 assert not list(folder.glob('*.tmp'))
 write('输入警告与超差定位.json',dict(passed=True,batch=out,closed_touch=dict(warnings=joined['input_warnings'],solids=joined['result']['solids']),loose=assert_points(loose),forward=assert_points(saved)))
 print('PASS: nonmanifold junctions, open edges, 9-item queue, both directions, maximum, projection, changed tolerance')

if __name__=='__main__':main()
