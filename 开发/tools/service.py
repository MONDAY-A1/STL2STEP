from pathlib import Path
import subprocess as sp,os,concurrent.futures as cf
src=Path("OCCT-7_9_3/src")
packs=(src/"TKService/PACKAGES").read_text().split()
sp.check_call(["tar.exe","-xf","mingw-w64-opencascade/opencascade-7.9.3.tar.gz",*[str(src/p).replace(chr(92),'/') for p in packs]])
os.environ['PATH']=str(Path('ucrt64/bin').absolute())+os.pathsep+os.environ['PATH']
files=[f for p in packs for f in (src/p).glob('*.cxx')]
print(len(files),flush=True)
def build(f):
 obj=Path(f.stem+'.o')
 if obj.exists():return obj
 args='g++ -c -std=gnu++17 -fPIC -O1 -w -D_USE_MATH_DEFINES -DNDEBUG -DNo_Exception -DUNICODE -D_UNICODE -DHAVE_TBB -DOCC_CONVERT_SIGNALS -Iucrt64/include/opencascade'.split()+['-D__'+p+'_DLL' for p in packs]+[str(f),'-o',str(obj)]
 with open(f.stem+'.log','w') as log:
  if sp.call(args,stderr=log):print('FAIL',f,flush=True)
 return obj
objs=list(cf.ThreadPoolExecutor(14).map(build,files))
sp.check_call(['g++','-shared','-s','-Wl,--export-all-symbols','-o','libTKService.dll',*map(str,objs),'-lTKMath','-lTKernel','-lgdi32','-lwinmm','-lole32','-luser32','-ladvapi32','-lshell32','-luuid'])
