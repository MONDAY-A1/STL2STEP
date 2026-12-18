"""Offline status and report checks. User input directories are read-only."""
import hashlib,json,subprocess,os,sys,tempfile
from pathlib import Path

root=Path(__file__).resolve().parents[2]
dest=root/'验证结果/1.9.2'
exe=root/'发布/STL2STEP.exe'
reports=dest/'精度与性能报告'
reports.mkdir(exist_ok=True,parents=True)
env=dict(os.environ,PATH=os.environ["SystemRoot"]+r"\System32;"+os.environ["SystemRoot"])

def run(mode,*args,expected=0):
 p=subprocess.run([exe,mode,*args],cwd=root,timeout=90,capture_output=True,env=env)
 assert p.returncode==expected,(p.returncode,p.stderr,p.stdout[:300])
 return json.loads(p.stdout)

def sha(file):
 return hashlib.sha256(file.read_bytes()).hexdigest()

def write(name,data):
 (reports/name).write_text(json.dumps(data,indent=2,ensure_ascii=False),encoding='utf8')

def check_history():
 folder=root/'重点测试'
 if not folder.is_dir():folder=root
 stls=sorted(folder.glob('*.stl'))
 history=sorted(folder.glob('*_rebuilt*.json'))
 before={p.name:sha(p) for p in folder.iterdir() if p.is_file()}
 if history:
  summary=run('diagnose',*[p.relative_to(root) for p in history])
  assert len(summary['reports'])==len(history)
  write('历史任务汇总.json',summary)
 if stls:
  rows=run('inspect',*[p.relative_to(root) for p in stls])
  if isinstance(rows,dict):rows=[rows]
  assert len(rows)==len(stls)
  checks=[]
  for row in rows:
   assert row['exit_code']==0 and 'input_status' in row and 'output' not in row
   checks.append({k:row[k] for k in ['input','version','exit_code','input_status','seconds','peak_MiB']})
  write('重点文件读取.json',checks)
 assert before=={p.name:sha(p) for p in folder.iterdir() if p.is_file()}
 write('原件校验.json',{'unchanged':True,'sha256':before})
 print('Read-only compatibility and historical summary',len(stls),len(history))

def check_synthetic():
 cases=dest/'标准件'
 with tempfile.TemporaryDirectory(prefix='diagnostics ',dir=dest) as path:
  temp=Path(path)
  paths=[cases/(s+'.stl') for s in ('broken','nonmanifold','box')]
  p=subprocess.run([exe,'convert',*paths,'--output',temp],cwd=root,env=env,capture_output=True,timeout=30)
  assert p.returncode==3
  rows=[json.loads(line) for line in p.stdout.splitlines()]
  assert [row['exit_code'] for row in rows]==[3,2,0]
  assert [row['step_published'] for row in rows]==[False,True,True]
  assert [row['step_written'] for row in rows]==[False,True,True]
  assert [row['readback_completed'] for row in rows]==[False,True,True]
  assert [row['validation_status'] for row in rows]==['not_run','passed','passed']
  for row in rows[1:]:assert row['verification_check']=='complete'
  # Test the diagnostic contract independently of any imported file.
  states=[]
  for index,(stage,error,written,read,phase) in enumerate([
   ('write','Cannot write STEP',False,False,None),
   ('verify','STEP import failed',True,False,'step_import'),
   ('verify','Invalid STEP topology after import',True,True,'topology'),
   ('verify','Too many faceted patches.',True,True,'surface_quality'),
   ('remesh','Cannot mesh reconstructed face',True,True,'remesh'),
   ('deviation','Synthetic failed measurement',True,True,'deviation')]):
   case=temp/f'case_{index}.json'
   case.write_text(json.dumps(dict(input='example.stl',exit_code=3,failed_stage=stage,error=error,step_published=False,
      step_written=written,readback_completed=read,verification_check=phase,validation_status='failed' if written else 'not_run')),encoding='utf-8')
   states.append(case)
  result=run('diagnose',*states)['reports']
  assert [x['readback_completed'] for x in result]==[False,False,True,True,True,True]
  assert [x['verification_check'] for x in result]==[None,'step_import','topology','surface_quality','remesh','deviation']
  assert '已写出并成功读回' in result[2]['diagnostic']['message_zh']
  assert '拓扑' in result[2]['diagnostic']['message_zh']
  write('阶段区分_模拟报告.json',result)
  assert len(list(temp.glob('*.step')))==2
  assert 'output' not in rows[0] and rows[1]['input_status']=='non_manifold_input'
  assert rows[0]['failed_stage']=='read' and 'failed_stage' not in rows[1]
  assert rows[0]['diagnostic']['code']=='read_error' and 'non_manifold_edges' in rows[1]['input_warnings']
  old=temp/'legacy_input.json'
  old.write_text(json.dumps(dict(input='mesh.stl',version='1.3.0',exit_code=3,failed_stage='input_check',error='Non-manifold input. Repair required')),encoding='utf8')
  legacy=temp/'上一版.json'
  legacy.write_text(json.dumps(dict(input='sample.stl',version='1.2.0',exit_code=3,
                   failed_stage='seam',error='No valid surface reconstruction. {truncated')),encoding='utf8')
  invalid=temp/'truncated.json'
  invalid.write_bytes(b'{"not":')
  result=temp/'summary.json'
  data=run('diagnose',legacy,invalid,old,*sorted(temp.glob('*_rebuilt.json')),'--report',result,expected=3)
  assert data==json.loads(result.read_bytes())
  assert data['unreadable']==1 and data['recorded_failures']==3
  assert data['failure_counts']==dict(input_topology=1,read_error=1,surface_rejected=1)
  assert not list(temp.glob('*.tmp'))
  p=subprocess.run([exe,'diagnose',legacy,'--report',result],env=env,capture_output=True)
  assert p.returncode==3 and data==json.loads(result.read_bytes())
  write('诊断回归.json',{'passed':True,'batch_exit_codes':[r['exit_code'] for r in rows],
    'failed_stages':[r['failed_stage'] for r in rows if r['exit_code']==3],'retained_previous_report':True,
    'malformed_reports':data['unreadable'],'failure_counts':data['failure_counts']})
  print('PASS: input checks, mixed queue, legacy and broken reports, output protection')

if __name__=='__main__':
 check_history()
 if '--history' not in sys.argv:check_synthetic()
