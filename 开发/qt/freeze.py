import os,sys,subprocess as sp
from pathlib import Path
os.chdir(Path(__file__).resolve().parents[1])
d=Path("build/glass")
sp.check_call([sys.executable,"-m","PyInstaller","--noconfirm","--windowed","--onedir","--name","Studio","--icon",Path("build/app.ico").resolve(),"--workpath",d/"work","--specpath",d,"--distpath",d/"dist","--exclude-module","numpy","--exclude-module","tkinter","--exclude-module","PIL","--exclude-module","PyQt6","--exclude-module","PyQt5","qt/studio.py"])
