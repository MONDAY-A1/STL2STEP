"""Neutral synthetic tests for analytic recovery and section lofts. No reference CAD input."""
from pathlib import Path
import numpy as np
import subprocess,os,sys,json,time,struct,tempfile,shutil
DEV=Path(__file__).resolve().parents[1]
OUT=DEV/'build'/'qa12'
OUT.mkdir(parents=True,exist_ok=True)
def write(name,t):
 a=np.zeros(len(t),dtype=[('normal','<f4',(3,)),('triangle','<f4',(3,3)),('attribute','<u2')])
 a['triangle']=t
 path=OUT/(name+'.stl')
 with path.open('wb') as f:
  f.write(struct.pack('<80sI',b'Loft and performance regression',len(t)));a.tofile(f)
 return path
def vessel(name,n,layers,mode='loft',tilt=False):
 a=np.arange(n)*2*np.pi/n
 h=(np.arange(layers+1)/layers)[:,None]
 if mode=='loft' and tilt and name!='noisy':
  h=np.repeat(h,n,axis=1)
  h[1:-1]+=np.random.default_rng(21).uniform(-.24,.24,h[1:-1].shape)/layers
 if mode=='loft':
  x=(18+3*np.sin(h*4.7)+1.2*h)*np.cos(a)+h**2*2
  y=(15+4*(h-.2)**2)*np.sin(a)+h*2.5
 elif mode=='oval':
  x=(17+1.2*h)*np.cos(a)+h**2*2
  y=(16.9+1.6*h)*np.sin(a)
 elif mode=='round':
  x=(15+0*h)*np.cos(a);y=(15+0*h)*np.sin(a)
 elif mode=='taper':
  x=(15+4*h)*np.cos(a);y=(15+4*h)*np.sin(a)
 z=h*40+0*x
 rings=np.stack([x,y,z],axis=2)
 if name=='noisy':
  rings[1:-1,:,2]+=np.random.default_rng(21).uniform(-.12,.12,rings[1:-1,:,2].shape)*40/layers
 p=rings[:-1];q=rings[1:]
 b=np.roll(p,-1,axis=1);c=np.roll(q,-1,axis=1)
 t=[np.stack(t,axis=2).reshape(-1,3,3) for t in [(p,b,c),(p,c,q)]]
 for hoop in [rings[0,::-1],rings[-1]]:
  t.append(np.stack([hoop,np.roll(hoop,-1,axis=0),np.tile(hoop.mean(axis=0),(n,1))],axis=1))
 t=np.concatenate(t)
 if tilt:
  t=t@np.array([[.8,0,.6],[0,1,0],[-.6,0,.8]])+np.array([5.,-12.,7.])
  np.random.default_rng(77).shuffle(t)
 return write(name,t)
def roof(name,n):
 x,y=np.meshgrid(np.linspace(0,60,n+1),np.linspace(0,50,n+1))
 p=np.stack([x,y,4+np.sin(np.pi*x/60)*np.sin(np.pi*y/50)*6],axis=2)
 a=p[:-1,:-1];b=p[:-1,1:];c=p[1:,1:];d=p[1:,:-1]
 t=[np.stack(tr,axis=2).reshape(-1,3,3) for tr in [(a,b,c),(a,c,d)]]
 for line in [p[0],p[:,-1],p[-1,::-1],p[::-1,0]]:
  l,r=line[[0,-1]].copy();l[2]=r[2]=0
  t.append(np.stack([np.tile(l,(n,1)),line[:-1],line[1:]],axis=1))
  t.append([[l,line[-1],r]])
 t.append([[[0,0,0],[60,0,0],[60,50,0]],[[0,0,0],[60,50,0],[0,50,0]]])
 return write(name,np.concatenate(t))
def sleeve():
 n=200
 a=2*np.pi*np.arange(n)/n
 t=np.linspace(0,1,66)[:,None]
 z=t*30+0*a
 outer=np.stack([(13+np.sin(t*np.pi)*2)*np.cos(a),(12+t)*np.sin(a),z],2)
 inner=np.stack([8*np.cos(a)+0*t,8*np.sin(a)+0*t,z],2)
 allrows=np.concatenate([outer,inner[::-1],outer[:1]])
 p=allrows[:-1];b=np.roll(p,-1,axis=1);c=np.roll(allrows[1:],-1,axis=1);d=allrows[1:]
 return write('sleeve52',np.concatenate([np.stack(tr,axis=2).reshape(-1,3,3) for tr in [(p,b,c),(p,c,d)]]))
def generate():
 sleeve()
 vessel('noisy',256,103,'loft',True)
 vessel('vase24',200,59)
 vessel('oval53',256,103,'oval',True)
 vessel('free120',400,149)
 vessel('oblique',256,103,'loft',True)
 vessel('tube200',400,249,'round')
 vessel('taper53',256,103,'taper',True)
 roof('cover98',220)
def convert(exe,name,timeout,folder):
 mesh=OUT/(name+'.stl')
 stamp=time.perf_counter();progress=folder.resolve()/f'STL2STEP_qa_{os.getpid()}.progress'
 changes=[]
 env=dict(os.environ,TEMP=str(folder.resolve()),TMP=str(folder.resolve()))
 if exe.name!='engine.exe':env['PATH']=os.environ['SystemRoot']+r'\System32;'+os.environ['SystemRoot']
 p=subprocess.Popen([exe,'convert',mesh,'--output',folder,'--progress',progress],env=env,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
 while True:
  try:out,err=p.communicate(timeout=.2);break
  except subprocess.TimeoutExpired:
   try:text=progress.read_text()
   except OSError:text=''
   dt=time.perf_counter()-stamp
   if text and (not changes or changes[-1][1]!=text):changes.append((round(dt,2),text))
   if dt>timeout:
    subprocess.run(['taskkill','/pid',str(p.pid),'/t','/f'],capture_output=True)
    out,err=p.communicate();break
 progress.unlink(missing_ok=True)
 row=json.loads(out) if out else {'exit_code':p.returncode,'error':('timeout' if time.perf_counter()-stamp>timeout else str(err[:200]))}
 row.update(name=name,wall=round(time.perf_counter()-stamp,3),progress=changes)
 print(name,row['exit_code'],row['wall'],str(row.get('error',''))[:340],row.get('result',{}).get('types'),[round(v['max_mm'],6) for v in row.get('distance_to_mesh',{}).values()],row.get('parts',[])[:1],changes[-3:],flush=True)
 return row
if __name__=='__main__':
 args=sys.argv[1:]
 release=(DEV.parent/'发布/STL2STEP.exe').resolve()
 exe=Path(args.pop(0)).resolve() if args else release
 full=not args and exe==release
 folder=Path(tempfile.mkdtemp(prefix='bench-',dir=OUT))
 print(folder,flush=True)
 if full or not (OUT/'sleeve52.stl').exists():generate()
 results=[]
 for name in args or ['vase24','oval53','free120','tube200','taper53','cover98','oblique','sleeve52','noisy']:
  results.append(convert(exe,name,50,folder))
  (folder/'summary.json').write_text(json.dumps(results,indent=2,ensure_ascii=False),encoding='utf8')

 if full:
  target=DEV.parent/'验证结果/1.9.2'
  models=target/'大网格标准件'
  reports=target/'精度与性能报告'
  for path in [models,reports]:path.mkdir(exist_ok=True,parents=True)
  for row in results:
   name=row['name']
   expected={'plane':2,'bspline':1}
   if name=='tube200':expected={'plane':2,'cylinder':1}
   if name=='taper53':expected={'plane':2,'cone':1}
   if name=='cover98':expected={'plane':5,'bspline':1}
   if name=='sleeve52':expected={'plane':2,'bspline':1,'cylinder':1}
   row['expected']=expected
   data=row.get('result',{})
   row['passed']=bool(row['exit_code'] in (0,1) and data.get('solid_valid') and
       data['solids']==1 and data['types']==expected and not row['over_tolerance'] and
       data['quality']['bilinear_splines']['faces']==0 and data['quality']['faceted_panels']['faces']==0)
   if row.get('output'):
    dest=models/Path(row['output']).name
    shutil.copy2(row['output'],dest)
    row['output']=str(dest)
  (reports/'大网格回归.json').write_text(json.dumps(results,indent=2,ensure_ascii=False),encoding='utf-8')
  failed=[r['name'] for r in results if not r['passed']]
  if failed:raise AssertionError(failed)
