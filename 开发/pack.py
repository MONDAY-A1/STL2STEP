from pathlib import Path
import sys,os,hashlib,struct,subprocess as sp
from PIL import Image,ImageDraw
root=Path(__file__).resolve().parent
os.chdir(root)
sdk=Path(os.environ["LOCALAPPDATA"])/"STL2STEP-sdk"
os.environ['PATH']=str(sdk/'ucrt64/bin')+os.pathsep+os.environ['PATH']
sys.path[:0]=['tools',str(sdk/'libs')]
import zstandard,deps
payload=bytearray()
def add(name,b):
 payload.extend(name.encode()+b'\0'+struct.pack('<I',len(b))+b)
licenses=['STL2STEP 1.9.2 • Uses Open CASCADE Technology 7.9.3 (LGPL 2.1 with OCCT exception).',
 'https://dev.opencascade.org/  https://github.com/Open-Cascade-SAS/OCCT/tree/V7_9_3',
 'OCCT source distribution and patches: https://mirror.nju.edu.cn/msys2/mingw/sources/mingw-w64-opencascade-7.9.3-3.src.tar.zst',
 'TKService built from these sources without video, VR and font/image backends. No changes to OCCT source code.',
 'Run the unpacked engine.exe directly in a copied runtime folder to substitute compatible shared libraries.',
 'Eigen https://libeigen.gitlab.io/ • oneTBB https://github.com/uxlfoundation/oneTBB • nlohmann/json https://github.com/nlohmann/json',
 'GCC runtime and libwinpthread https://www.msys2.org/ • zstd https://github.com/facebook/zstd']
for name in ['opencascade','eigen','oneTBB','json','libgcc','libwinpthread','zstd']:
 for p in sorted((sdk/'ucrt64/share/licenses'/name).glob('*')):
  licenses.extend([name+' / '+p.name,p.read_text(errors='replace')])
add('LICENSES.txt','\n\n'.join(licenses).encode())
for path in deps.closure('build/engine.exe'):add(path.name,path.read_bytes())
digest=hashlib.sha256(payload).hexdigest()
ident='v1-'+digest[:16]
Path('build/runtime.zst').write_bytes(zstandard.ZstdCompressor(level=16,threads=5,write_checksum=True).compress(payload))
Path('build/runtime.sha256').write_text(digest+'\n',encoding='ascii')
Path('build/app.rc').write_text('1 ICON "build/app.ico"\n100 RCDATA "build/runtime.zst"\n')
sp.check_call(['windres','build/app.rc','-O','coff','-o','build/archive.o'])
dest=root.parent/'发布'/'STL2STEP.exe'
dest.parent.mkdir(exist_ok=True)
sp.check_call(['g++','-std=gnu++20','-Os','-s','-municode','-mwindows','-DUNICODE','-D_UNICODE',f'-DBUILD_ID=L"{ident}"','-static','src/launcher.cpp','build/archive.o','-lzstd','-lshell32','-o','build/STL2STEP.exe'])
os.replace('build/STL2STEP.exe',dest)
print('Packaged',ident,dest.stat().st_size,hashlib.sha256(dest.read_bytes()).hexdigest())
