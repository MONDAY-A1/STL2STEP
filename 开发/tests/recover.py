"""Standalone surface export and strict mode checks, using synthetic inputs only."""
import struct,math
from pathlib import Path
def crossed_caps(file):
 def point(i,z):
  a=4*math.pi*(i%5)/5
  return (5*math.cos(a),5*math.sin(a),z)
 tri=[]
 for i in range(5):
  a,b,c,d=point(i,0),point(i+1,0),point(i+1,5),point(i,5)
  tri.extend([(a,b,c),(a,c,d),((0,0,0),b,a),((0,0,5),d,c)])
 with file.open('wb') as f:
  f.write(struct.pack('<80sI',b'QA synthetic intersecting cap wires',len(tri)))
  for a,b,c in tri:f.write(struct.pack('<12fH',0,0,0,*a,*b,*c,0))

def main():
 from diagnostics import dest,run,write
 folder=dest/'曲面复核'
 folder.mkdir(exist_ok=True,parents=True)
 source=folder/'交叉边界测试.stl'
 crossed_caps(source)
 strict=run('convert',source,expected=3)
 assert strict['failed_stage']=='shell_check' and not strict['step_published']
 opt=run('convert',source,'--keep-surfaces',expected=2)
 assert opt['quality']=='review_surfaces' and opt['step_published']
 assert opt['surface_recovery']['kept_faces']==5 and opt['surface_recovery']['omitted_faces']==2
 assert opt['over_tolerance'] and 'omitted_invalid_faces' in opt['review_reasons']
 assert '_review_surface' in opt['output']
 read=run('inspect',opt['output'])['step']
 assert not read['solid_valid'] and read['faces']==5 and read['solids']==0
 cases=dest/'标准件'
 warning=run('convert',cases/'nonmanifold.stl','--keep-surfaces','--output',folder,expected=2)
 assert warning['input_status']=='non_manifold_input' and warning['step_published']
 good=run('convert',cases/'box.stl','--keep-surfaces','--output',folder)
 assert good['result']['solid_valid'] and 'surface_recovery' not in good
 assert not list(folder.glob('*.tmp'))
 write('曲面保留回归.json',dict(passed=True,strict=strict,kept=opt,readback=read,
      warning_input=warning,unaffected_solid=good))
 print('PASS: strict failure, 5 independently checked faces kept, 2 discarded, STEP readback, input checks and normal solid')

if __name__=='__main__':main()
