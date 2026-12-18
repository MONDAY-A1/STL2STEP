from pathlib import Path
from tempfile import TemporaryDirectory
import json,subprocess,sys,shutil
root=Path(__file__).resolve().parents[2]
app=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else root/'开发/build/glass/STL2STEP.exe'
with TemporaryDirectory(dir=root/'开发/build/glass') as directory:
 p=Path(directory)
 def convert(*args):
    r=subprocess.run([app,"convert",*args],capture_output=True,timeout=60)
    assert r.returncode==0,(r.returncode,r.stderr,r.stdout[-300:])
    return [json.loads(line) for line in r.stdout.splitlines()] if len(args)==2 else json.loads(r.stdout)
 samples=[]
 for name in ['box','sphere']:
    samples.append(Path(shutil.copy2(root/'验证结果/1.9.2/标准件'/(name+'.stl'),p)))
 old=p/'box_rebuilt.json';old.write_bytes(b'keep')
 data=convert(*samples)
 assert len(data)==2 and all(Path(x["output"]).exists() for x in data)
 assert list(p.glob('*.json'))==[old] and old.read_bytes()==b'keep'
 old.unlink()
 x=convert(samples[0])
 assert Path(x["output"]).exists() and not list(p.glob('*.json'))
 report=p/'指定报告.json'
 x=convert(samples[0],'--report',report)
 assert json.loads(report.read_bytes())==x
 print('PASS: CLI single, batch, existing JSON preserved, explicit report')
