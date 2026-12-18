"""Exercise the delivered binary with a clean PATH. Original STEP is only used in compare and inspect."""
from pathlib import Path
import subprocess,sys,struct,os,json,math,hashlib,time,shutil
import numpy as np
root=Path(__file__).resolve().parents[2]
exe=root/'发布/STL2STEP.exe'
dest=root/'验证结果'/'1.9.2'
manifest=dest/'测试清单'
reports=dest/'精度与性能报告'
out=dest/'重建模型'
fixtures=dest/'标准件'
for d in (manifest,reports,out,fixtures):d.mkdir(exist_ok=True,parents=True)
env=dict(os.environ,PATH=os.environ['SystemRoot']+'\\System32;'+os.environ['SystemRoot'])
def write(f,data):
 f.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
def run(*args):
 res=subprocess.run([exe,*args],capture_output=True,env=env,cwd=root,timeout=420)
 if not res.stdout:raise RuntimeError((args,res.returncode,res.stderr[:300]))
 result=[json.loads(x) for x in res.stdout.decode().splitlines() if x.strip().startswith(('[','{'))]
 data=result[0] if len(result)==1 else result
 print(args[0],Path(args[1]).name,res.returncode,flush=True)
 return data
def fixture(name,tri):
 with (fixtures/(name+'.stl')).open('wb') as f:
  f.write(struct.pack('<80sI',b'generated engineering sample',len(tri)))
  for a,b,c in tri:f.write(struct.pack('<12fH',0,0,0,*a,*b,*c,0))
def quad(t,a,b,c,d):
 t.extend([(a,b,c),(a,c,d)])
def box(dx=0):
 p=[(10*(i&1)+dx,8*((i>>1)&1),4*((i>>2)&1)) for i in range(8)]
 t=[]
 for f in [(0,1,3,2),(4,5,7,6),(0,1,5,4),(1,3,7,5),(3,2,6,7),(2,0,4,6)]:quad(t,*[p[i] for i in f])
 return t
def revolution(name,n,r1,r2):
 t=[]
 def v(i,r,h):
  a=2*math.pi*(i%n)/n;return (r*math.cos(a),r*math.sin(a),h)
 for i in range(n):
  a,b,c,d=v(i,r1,0),v(i+1,r1,0),v(i+1,r2,11),v(i,r2,11)
  quad(t,a,b,c,d);t.extend([(a,b,(0,0,0)),(c,d,(0,0,11))])
 fixture(name,t)
def examples():
 t=box();fixture('box',t);fixture('open',t[:-2]);fixture('two_bodies',t+box(20));fixture('duplicates',t+t[:1])
 fixture('nonmanifold',t+[(t[0][0],t[0][1],(0,-5,2))])
 with (fixtures/'inch.stl').open('w') as f:
  f.write('solid box\n')
  for tri in t:
   f.write('facet normal 0 0 0\nouter loop\n')
   for v in tri:f.write('vertex %s %s %s\n'%v)
   f.write('endloop\nendfacet\n')
  f.write('endsolid box\n')
 for n in (16,96):revolution('cylinder'+str(n),n,5,5)
 revolution('frustum',40,6,3)
 t=[];n=18
 def surf(i,j):
  x=i/n;y=j/n;return (x*24,y*16,5+1.5*math.sin(math.pi*x)*math.sin(math.pi*y))
 for i in range(n):
  for j in range(n):quad(t,surf(i,j),surf(i+1,j),surf(i+1,j+1),surf(i,j+1))
 fixture('spline',t)
 for a,b in [((0,0),(1,0)),((n,0),(0,1)),((n,n),(-1,0)),((0,n),(0,-1))]:
  edge=[surf(a[0]+i*b[0],a[1]+i*b[1]) for i in range(n+1)]
  l,r=(*edge[0][:2],0),(*edge[-1][:2],0)
  for i in range(n):t.append((l,edge[i],edge[i+1]))
  t.append((l,edge[-1],r))
 quad(t,(0,0,0),(24,0,0),(24,16,0),(0,16,0))
 fixture('curved_cover',t)
 for kind in ['torus','sphere']:
  t=[];n=48;m=24
  def p(i,j):
   u=2*math.pi*(i%n)/n
   if kind=='torus':
    v=2*math.pi*(j%m)/m;r=7+2*math.cos(v);z=2*math.sin(v)
   else:
    if j in (0,m):return (0,0,-6 if j==0 else 6)
    v=math.pi*(j/m-.5);r=6*math.cos(v);z=6*math.sin(v)
   return (r*math.cos(u),r*math.sin(u),z)
  for i in range(n):
   for j in range(m):
    a,b,c,d=p(i,j),p(i+1,j),p(i+1,j+1),p(i,j+1)
    if a!=b:t.append((a,b,c))
    if c!=d:t.append((a,c,d))
  fixture(kind,t)
 (fixtures/'broken.stl').write_bytes(b'Incomplete data')
def main():
 if '--fixtures' not in sys.argv and '--rebuild' not in sys.argv:
  paired=sorted([p for p in root.iterdir() if p.suffix.lower() in ('.stl','.stp','.step') and '_rebuilt' not in p.stem],key=lambda p:p.name.lower())
  if not paired:print('No optional compatibility files present')
  else:
   data=run('inspect',*[p.name for p in paired])
   if isinstance(data,dict):data=[data]
   for p,row in zip(paired,data):row['sha256']=hashlib.sha256(p.read_bytes()).hexdigest()
   write(manifest/'文件兼容性.json',data)
   assert len(data)==len(paired) and all(row['exit_code']==0 for row in data)
 if '--compat' in sys.argv:return
 have_sources=all((root/(name+suffix)).is_file() for name in ('零件6','XT','背板') for suffix in ('.STL','.STEP'))
 if not have_sources and '--fixtures' not in sys.argv:
  print('SKIP engineering comparison: original pairs absent')
  write(reports/'几何验收.json',{'status':'skipped','reason':'reference pairs unavailable'})
 if '--fixtures' not in sys.argv and have_sources:
  batch=run('convert','零件6.STL','XT.STL','背板.STL','--output',out)
  assert len(batch)==3
  checks={}
  for row in batch:
   name=Path(row['input']).stem
   write(reports/(name+'_转换.json'),row)
   if row['exit_code'] not in [0,1]:continue
   compare=run('compare',name+'.STEP',row['output']);write(reports/(name+'_对比.json'),compare)
   assert compare['exit_code']==0,compare
   ref=compare['reference'];res=compare['reconstructed'];q=res['quality']
   kinds={'零件6':('plane','cone','cylinder'),'XT':('plane','cylinder','cone','torus'),
          '背板':('plane','cylinder','cone','sphere','torus','bspline')}
   checks[name]={
    'solid':res['solid_valid'] and res['solids']==1,
    'no_bilinear':q['bilinear_splines']['faces']==0,
    'no_panel_chains':q['faceted_panels']['faces']==0,
    'size':res['faces']<=ref['faces']*1.2,
    'analytic':all(res['types'].get(k,0)>0 for k in kinds[name]),
    'bidirectional_distance':max(compare['distance'][d]['max_mm'] for d in ('forward','reverse'))<=row['tolerance_mm']}
  write(reports/'几何验收.json',checks)
  assert len(checks)==3 and all(all(v.values()) for v in checks.values()),checks
 if '--samples' in sys.argv or '--rebuild' in sys.argv:return
 examples()
 mix=run('inspect',fixtures/'box.stl',fixtures/'broken.stl',fixtures/'sphere.stl')
 write(reports/'混合队列.json',mix)
 assert [r['exit_code'] for r in mix]==[0,3,0] and all(r.get('isolated_worker') for r in mix)
 rows=[];failed=[]
 for stl in sorted(fixtures.glob('*.stl')):
  name=stl.stem
  r=run('convert',stl,'--output',fixtures,*(['--unit','in'] if name=='inch' else []))
  rows.append(r)
  types=r.get('result',{}).get('types',{})
  valid=r['exit_code']<=1
  if name=='broken':valid=r['exit_code']==3
  elif name=='nonmanifold':valid=r['exit_code']==2 and r['step_published'] and r['component_count']==2 and r['result']['faces']==7
  elif name in ('open','spline'):valid=r['exit_code']==2
  elif name=='two_bodies':valid=valid and r['result']['solids']==2
  elif name=='inch':valid=valid and abs(r['result']['volume_mm3']-320*25.4**3)<.01
  if name.startswith('cylinder'):valid=valid and types.get('cylinder')==1
  if name=='frustum':valid=valid and types.get('cone')==1
  if name in ('spline','curved_cover'):valid=valid and types.get('bspline')==1
  if name in ('torus','sphere'):valid=valid and types.get(name)==1
  r['passed']=valid
  if not valid:failed.append(name)
 write(reports/'标准件回归.json',rows)
 if failed:raise AssertionError(failed)
if __name__=='__main__':main()
