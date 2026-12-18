"""Compile only the alternative writer and main, reusing normal build objects."""
import os,subprocess,sys
from pathlib import Path
os.chdir(Path(__file__).resolve().parents[1])
sdk=Path(os.environ['LOCALAPPDATA'])/'STL2STEP-sdk'/'ucrt64'
os.environ['PATH']=str(sdk/'bin')+os.pathsep+os.environ['PATH']
out=Path('build/qa192/fixture')
out.mkdir(parents=True,exist_ok=True)
libs=next(s for s in Path('build.py').read_text(encoding='utf8').splitlines() if s.startswith('libs=')).split("'")[1].split()
objects=[str(Path('build')/(p.stem+'.o')) for p in Path('src').glob('*.cpp') if p.stem not in ('main','launcher')]
subprocess.check_call(['g++','-std=gnu++20','-D_USE_MATH_DEFINES','-DUNICODE','-D_UNICODE','-O1','-DNDEBUG','-Wa,-mbig-obj','-I'+str(sdk/'include/opencascade'),'-I'+str(sdk/'include/eigen3'),'-Isrc','-municode','-mwindows','tests/roundtrip_fixture.cpp',*objects,'build/icon.o',*['-l'+k for k in libs],'-o',str(out/'engine.exe')])
