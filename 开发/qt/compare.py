"""Compare default STEP payloads against a supplied baseline release."""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess,sys,hashlib,json
root=Path(__file__).resolve().parents[2]
out=root/'验证结果/2.0.1'
(out/'精度与性能报告').mkdir(exist_ok=True,parents=True)
baseline=Path(sys.argv[1]).resolve(strict=True)
current=root/'发布/STL2STEP.exe'
rows={}
with TemporaryDirectory(dir=root/"开发/build") as tmp:
 for source in sorted((root/'验证结果/1.9.2/标准件').glob('*.stl')):
  records=[]
  for idx,app in enumerate([baseline,current]):
   step=Path(tmp)/f'{idx}_{source.stem}.step'
   args=[app,'convert',source,'--output',step,'--report',step.with_suffix('.json')]
   if source.stem=='inch':args+=['--unit','in']
   run=subprocess.run(args,capture_output=True,timeout=120)
   assert run.returncode==(3 if source.stem=='broken' else 2 if source.stem in ('open','nonmanifold','spline') else 0),(source,run.returncode,run.stderr[:500],run.stdout[-500:])
   digest=None
   if run.returncode!=3:
    report=json.loads(step.with_suffix('.json').read_bytes())
    data=Path(report['output']).read_bytes().split(b'DATA;',1)[1]
    assert len(data)>100
    digest=hashlib.sha256(data).hexdigest()
   records.append((run.returncode,digest))
  print(source.name,records[0]==records[1],flush=True)
  rows[source.name]=records
  assert records[0]==records[1],records
(out/'精度与性能报告/默认几何对照.json').write_text(json.dumps(rows,indent=2),encoding='utf8')
