from pathlib import Path
import os,subprocess as sp
os.chdir(Path(__file__).resolve().parents[1])
sdk=Path(os.environ['LOCALAPPDATA'])/'STL2STEP-sdk/ucrt64'
os.environ['PATH']=str(sdk/'bin')+os.pathsep+os.environ['PATH']
out=Path('build/glass')
out.mkdir(exist_ok=True)
# Forward native modal dialogs to the visible Qt window. Original source stays untouched.
s=Path('src/ui.cpp').read_text(encoding='utf-8-sig')
s=s.replace('HWND wnd,','HWND owner,wnd,').replace('MessageBoxW(wnd,','MessageBoxW(owner,').replace('dialog->Show(wnd)','dialog->Show(owner)').replace('PostQuitMessage(0);','')
# Restrict palette overrides to the Qt preview copy.
preview=Path('src/preview.inc').read_text(encoding='utf8')
preview=preview.replace('0xEAE8E2,Grid=0xCDCAC2','0xEEEEEE,Grid=0xCCCCCC').replace('0x2D2C29','0x2C2C2C').replace('0xA4AFB5','0xADADAD')
(out/'preview.inc').write_text(preview,encoding='utf8')
(out/'ui_host.inc').write_text(s,encoding='utf8')
libs='TKDESTEP TKXSBase TKDE TKOffset TKFillet TKBool TKBO TKPrim TKMesh TKShHealing TKTopAlgo TKGeomAlgo TKBRep TKGeomBase TKG3d TKG2d TKMath TKernel user32 comdlg32 shell32 ole32 comctl32 gdi32 psapi uuid'.split()
sp.check_call(['g++','-std=gnu++20','-D_USE_MATH_DEFINES','-DUNICODE','-D_UNICODE','-O2','-DNDEBUG','-Wa,-mbig-obj','-I'+str(sdk/'include/opencascade'),'-I'+str(sdk/'include/eigen3'),'-Isrc','-Ibuild/glass','-shared','-s','qt/bridge.cpp','build/integrate.o','build/mesh.o','build/quality.o','build/measure.o',*['-l'+k for k in libs],'-o',out/'controls.dll'])

import sys,struct
sys.path.insert(0,str(sdk.parent/'libs'))
import zstandard
blob=zstandard.ZstdDecompressor().decompress(Path('build/runtime.zst').read_bytes())
i=0
(out/'runtime').mkdir(exist_ok=True)
while i<len(blob):
 j=blob.index(b'\0',i)
 name=blob[i:j].decode()
 assert Path(name).name==name
 size=struct.unpack_from('<I',blob,j+1)[0]
 i=j+5
 (out/'runtime'/name).write_bytes(blob[i:i+size])
 i+=size
