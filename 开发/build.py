from pathlib import Path
import subprocess as sp,os,sys,shutil,concurrent.futures as cf
os.chdir(Path(__file__).resolve().parent)
sdk=Path(os.environ["LOCALAPPDATA"])/"STL2STEP-sdk"
prefix=sdk/"ucrt64"
os.environ["PATH"]=str(prefix/"bin")+os.pathsep+os.environ['PATH']
out=Path('build');out.mkdir(exist_ok=True)
runtime=sdk/"libTKService.dll"
if not (out/runtime.name).exists() or (out/runtime.name).read_bytes()!=runtime.read_bytes():shutil.copy2(runtime,out)
flags=['-std=gnu++20','-D_USE_MATH_DEFINES','-DUNICODE','-D_UNICODE','-O2','-DNDEBUG','-Wa,-mbig-obj','-I'+str(prefix/'include/opencascade'),'-I'+str(prefix/'include/eigen3'),'-Isrc']
def compile_one(p):
 o=out/(p.stem+'.o')
 if not o.exists() or max(p.stat().st_mtime,Path('src/core.hpp').stat().st_mtime,*(h.stat().st_mtime for h in Path('src').glob('*.hpp')),*(h.stat().st_mtime for h in Path('src').glob('*.inc')),Path(__file__).stat().st_mtime)>o.stat().st_mtime:
  print('Building',p,flush=True)
  with open(out/(p.stem+'.log'),'w') as f:
   r=sp.run(['g++',*flags,'-c',str(p),'-o',str(o)],stderr=f)
  if r.returncode:
   print((out/(p.stem+'.log')).read_text(errors='replace')[:3000]);raise SystemExit(1)
 return str(o)
files=[p for p in Path('src').glob('*.cpp') if p.stem!='launcher']
with cf.ThreadPoolExecutor(5) as pool:objects=list(pool.map(compile_one,files))
if '--obj' in sys.argv:sys.exit()
libs='TKDESTEP TKXSBase TKDE TKOffset TKFillet TKBool TKBO TKPrim TKMesh TKShHealing TKTopAlgo TKGeomAlgo TKBRep TKGeomBase TKG3d TKG2d TKMath TKernel user32 comdlg32 shell32 ole32 comctl32 gdi32 psapi uuid'.split()
sp.check_call([sys.executable,'icon.py'])
Path('build/icon.rc').write_text('1 ICON "build/app.ico"')
sp.check_call(['windres','build/icon.rc','-O','coff','-o','build/icon.o'])
sp.check_call(['g++','-s','-municode','-mwindows','build/icon.o',*objects,*['-l'+k for k in libs],'-o','build/engine.exe'])
if '--pack' in sys.argv or '--test' in sys.argv:sp.check_call([sys.executable,'pack.py'])
if '--test' in sys.argv:
 for test in ('regression','diagnostics','recover','warning_review','geometry_acceptance','large_mesh','quick','quick_planes','industrial','rounded','integrity','window_test'):sp.check_call([sys.executable,'tests/'+test+'.py'])
 for mode in ('--save-as','--export-conflicts','--export-retry','--quick','--failed-queue','--keep-surfaces','--markers','--targets','--topology','--validation','--cancel','--large-preview'):
  sp.check_call([sys.executable,'tests/window_test.py',mode])
 sp.check_call([sys.executable,'tests/review_export.py','--fixture'])
