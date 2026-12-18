import pathlib as pl,pefile,sys,os
base=pl.Path(os.environ['LOCALAPPDATA'])/'STL2STEP-sdk'/'ucrt64'/'bin'
def closure(entry):
 found={}
 def visit(p):
  if p.name.lower() in found:return
  found[p.name.lower()]=p
  pe=pefile.PE(str(p),fast_load=True)
  pe.parse_data_directories(directories=[1])
  for imp in getattr(pe,'DIRECTORY_ENTRY_IMPORT',[]):
   k=imp.dll.decode()
   if (pl.Path(entry).parent/k).exists():visit(pl.Path(entry).parent/k)
   elif (base/k).exists():visit(base/k)
   elif not k.lower().startswith(('api-','ext-')) and not (pl.Path(os.environ['WINDIR'])/'System32'/k).exists():raise RuntimeError('Missing '+k+' in '+p.name)
  pe.close()
 visit(pl.Path(entry))
 return list(found.values())
if __name__=="__main__":
 out=closure(sys.argv[1]);print(len(out),sum(p.stat().st_size for p in out)/1e6,*(p.name for p in out))
