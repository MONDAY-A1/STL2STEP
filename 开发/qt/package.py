"""Wrap the immutable 1.9.2 runtime and Qt front end in a single desktop launcher."""
from pathlib import Path
import os, sys, hashlib, struct, subprocess as sp
os.chdir(Path(__file__).resolve().parents[1])
sdk=Path(os.environ["LOCALAPPDATA"])/"STL2STEP-sdk"
sys.path.insert(0,str(sdk/"libs"))
import zstandard
os.environ["PATH"]=str(sdk/"ucrt64/bin")+os.pathsep+os.environ["PATH"]
out=Path("build/glass")
studio=out/"dist/Studio"
blob=zstandard.ZstdDecompressor().decompress(Path("build/runtime.zst").read_bytes())
expected="9211df6bc46e196cfcd5ed5a5575440556c270e10170c971c451f7b78a8b9cf7"
if sys.argv[1:]==["--from-source"]:
    expected=Path("build/runtime.sha256").read_text(encoding="ascii").strip()
elif sys.argv[1:]:
    raise SystemExit("Usage: python qt/package.py [--from-source]")
if hashlib.sha256(blob).hexdigest()!=expected:
    raise SystemExit("Runtime checksum mismatch. For a local build, run build.py --pack and then qt/package.py --from-source.")
payload=bytearray(blob)
def add(name,data):
    payload.extend(name.encode("ascii")+b"\0"+struct.pack("<I",len(data))+data)
for f in sorted(studio.rglob("*")):
    if not f.is_file():continue
    name=f.relative_to(studio).as_posix()
    if "/plugins/" in name and f.name not in ("qico.dll","qwindows.dll"):continue
    if "/translations/" in name or f.name in ("opengl32sw.dll","Qt6Svg.dll"):continue
    add(name,f.read_bytes())
for f in [out/"controls.dll",Path("build/app.ico"),Path("qt/LGPL3.txt"),Path("qt/GPL3.txt"),Path(sys.base_prefix)/"LICENSE.txt"]:
    add("PYTHON-LICENSE.txt" if f.name=="LICENSE.txt" else f.name,f.read_bytes())
add("QT-NOTICES.txt",b"""Qt, PySide6 and Shiboken 6.11.2 (LGPL v3, see LGPL3.txt and GPL3.txt).
Copyright The Qt Company Ltd and contributors. Unmodified dynamic libraries.
Sources: https://download.qt.io/archive/qt/6.11/6.11.2/submodules/
https://code.qt.io/cgit/pyside/pyside-setup.git/tag/?h=v6.11.2
To substitute compatible libraries, copy this entire extracted directory, replace
the libraries under _internal and run Studio.exe from the copy.
Python 3.13.2 https://www.python.org/ ; PyInstaller 6.22.3 with bootloader exception.
""")
ident="qt-"+hashlib.sha256(payload).hexdigest()[:16]
(out/"release.zst").write_bytes(zstandard.ZstdCompressor(level=12,threads=4,write_checksum=True).compress(payload))
s=Path("src/launcher.cpp").read_text(encoding="utf8")
a=s.index("   if(i+length");b=s.index("   bool equal",a)
s=s[:a]+r"""
   fs::path relative(name);
   if(i+length>size||relative.has_root_path()||name.find(':')!=string::npos)throw runtime_error("bad entry");
   for(auto&part:relative)if(part==".."||part==".")throw runtime_error("bad path");
   auto f=dir/relative;
   fs::create_directories(f.parent_path());
"""+s[b:]
s=s.replace('auto exe=dir/L"engine.exe";',r"""
  int n=0;auto av=CommandLineToArgvW(GetCommandLineW(),&n);
  bool gui=n<=1||!wcscmp(av[1],L"gui")||!_wcsicmp(fs::path(av[1]).extension().c_str(),L".stl")||fs::is_directory(av[1]);
  bool ephemeral=!gui&&!wcscmp(av[1],L"convert");
  vector<wstring> files;wstring options;fs::path output;
  // Preserve Windows quoting, including trailing backslashes in a directory.
  auto quoted=[](const wstring&v){
   wstring r=L" \"";size_t slashes=0;
   for(auto c:v){
    if(c==L'\\'){++slashes;continue;}
    r.append(c==L'"'?slashes*2+1:slashes,L'\\');slashes=0;r+=c;
   }
   r.append(slashes*2,L'\\');return r+L"\"";
  };
  for(int i=2;ephemeral&&i<n;i++){
   wstring a=av[i];
   if(a==L"--report"){ephemeral=false;break;}
   if(!a.starts_with(L"--")){files.push_back(a);continue;}
   options+=quoted(a);
   if(a==L"--output"||a==L"--tolerance"||a==L"--curve-tolerance"||a==L"--unit"||a==L"--progress"){
    if(++i==n){ephemeral=false;break;}
    if(a==L"--output")output=av[i];
    options+=quoted(av[i]);
   }
  }
  LocalFree(av);
  auto exe=dir/(gui?L"Studio.exe":L"engine.exe");
""")
# Redirect the engine's optional CLI report into a private temporary directory.
s=s.replace("  STARTUPINFOW si",r"""
  if(ephemeral&&files.size()>1&&!output.empty()&&!fs::is_directory(output)){
   fprintf(stderr,"Batch requires existing output directory\n");return 3;
  }
  auto run=[&](wstring cmd){
  struct Scratch {
    fs::path folder,file;
    ~Scratch(){error_code ec;if(!file.empty())fs::remove(file,ec);if(!folder.empty())fs::remove(folder,ec);}
  } scratch;
  if(ephemeral){
   auto folder=fs::temp_directory_path()/(L"STL2STEP_cli_"+to_wstring(GetCurrentProcessId())+L"_"+to_wstring(GetTickCount64()));
   if(!fs::create_directory(folder))throw runtime_error("cannot create temporary report directory");
   scratch.folder=folder;scratch.file=folder/L"job.json";
   cmd+=L" --report \""+scratch.file.wstring()+L"\"";
  }
  STARTUPINFOW si""")
s=s.replace('return int(code);',r"""
  return int(code);
  };
  if(!ephemeral||files.size()<2)return run(cmd);
  int result=0;
  for(auto&file:files)result=max(result,run(L"\""+exe.wstring()+L"\" convert"+quoted(file)+options));
  return result;
""")
(out/"boot.cpp").write_text(s,encoding="utf8")
(out/"boot.rc").write_text('1 ICON "build/app.ico"\n100 RCDATA "build/glass/release.zst"\n#include "qt/version.rc"\n')
sp.check_call(['windres','-I','.',out/'boot.rc','-O','coff','-o',out/'boot.o'])
dest=out/'STL2STEP.exe'
sp.check_call(['g++','-std=gnu++20','-Os','-s','-municode','-mwindows','-DUNICODE','-D_UNICODE',f'-DBUILD_ID=L"{ident}"','-static',out/'boot.cpp',out/'boot.o','-lzstd','-lshell32','-o',dest])
print(ident,len(payload),dest.stat().st_size,hashlib.sha256(dest.read_bytes()).hexdigest())
