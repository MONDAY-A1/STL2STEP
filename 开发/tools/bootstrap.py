"""Restore the private SDK from the MSYS2 package manifest. No system PATH changes."""
import os,sys,json,subprocess as sp,hashlib,tarfile,runpy
from pathlib import Path
import concurrent.futures as cf
here=Path(__file__).resolve().parent
target=Path(os.environ['LOCALAPPDATA'])/'STL2STEP-sdk'
target.mkdir(parents=True,exist_ok=True)
os.chdir(target)
sys.path.insert(0,str(target/'libs'))
import requests,zstandard
db=json.loads((here/'dependencies.json').read_text(encoding='utf-8-sig'))
def restore(item):
 name,digest=item
 p=Path(name)
 path='sources/mingw-w64-opencascade-7.9.3-3.src.tar.zst' if name=='src1' else 'ucrt64/'+name
 if not p.exists():
  for host in ('mirror.nju.edu.cn/msys2','mirrors.aliyun.com/msys2','repo.msys2.org'):
   try:
    data=requests.get('https://'+host+'/mingw/'+path,timeout=120).content
    if hashlib.sha256(data).hexdigest()==digest:p.write_bytes(data);break
   except requests.RequestException:pass
 if not p.exists() or hashlib.sha256(p.read_bytes()).hexdigest()!=digest:raise RuntimeError('Restore missing SDK file '+name)
 with p.open('rb') as stream,zstandard.ZstdDecompressor().stream_reader(stream) as reader,tarfile.open(fileobj=reader,mode='r|') as archive:
  for entry in archive:
   if entry.isfile() and entry.name.startswith(('ucrt64/','mingw-w64-opencascade/')):archive.extract(entry,filter='data')
 print('OK',name,flush=True)
with cf.ThreadPoolExecutor(6) as pool:list(pool.map(restore,db.items()))
runpy.run_path(str(here/'links.py'))
sp.check_call(['tar.exe','-xf','mingw-w64-opencascade/opencascade-7.9.3.tar.gz','OCCT-7_9_3/src/TKService','OCCT-7_9_3/src/Shaders'])
runpy.run_path(str(here/'service.py'))
