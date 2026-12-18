import os,pathlib,tarfile,zstandard
def arc(p):return tarfile.open(mode="r|",fileobj=zstandard.ZstdDecompressor().stream_reader(open(p,"rb")))
for p in pathlib.Path().glob('*.zst'):
 with arc(p) as t:
  for m in t:
   if m.islnk() and m.name.startswith('ucrt64/') and not os.path.exists(m.name):
    pathlib.Path(m.name).parent.mkdir(exist_ok=True,parents=True)
    os.link(m.linkname,m.name)
