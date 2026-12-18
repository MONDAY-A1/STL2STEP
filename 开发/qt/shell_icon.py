"""Refresh only the specified executable and read back the shell icon."""
import ctypes as c
from ctypes import wintypes as w
from pathlib import Path
from PIL import Image
import win32ui,win32gui
root=Path(__file__).resolve().parents[2]
exe=str(root/'发布/STL2STEP.exe')
class Info(c.Structure):
    _fields_=[('icon',w.HICON),('index',c.c_int),('attrs',w.DWORD),('name',w.WCHAR*260),('kind',w.WCHAR*80)]
shell=c.windll.shell32
def lookup(flags):
    info=Info()
    assert shell.SHGetFileInfoW(exe,0,c.byref(info),c.sizeof(info),flags)
    return info
idx=lookup(0x4000).index
if idx>0:shell.SHUpdateImageW(exe,0,0,idx)
shell.SHChangeNotify(0x2000,0x1005,exe,None)
shell.SHChangeNotify(0x1000,0x1005,str(Path(exe).parent),None)
for small in (0,1):
    info=lookup(0x100|small)
    size=c.windll.user32.GetSystemMetrics(49 if small else 11)
    h=win32gui.GetDC(0)
    dc=win32ui.CreateDCFromHandle(h)
    mem=dc.CreateCompatibleDC()
    bmp=win32ui.CreateBitmap();bmp.CreateCompatibleBitmap(dc,size,size)
    old=mem.SelectObject(bmp)
    mem.FillSolidRect((0,0,size,size),0xffffff)
    win32gui.DrawIconEx(mem.GetSafeHdc(),0,0,info.icon,size,size,0,0,3)
    img=Image.frombytes('RGB',(size,size),bmp.GetBitmapBits(True),'raw','BGRX')
    img.save(root/f'验证结果/2.0.2/Windows-{small}.png')
    print(size,idx,info.index)
    mem.SelectObject(old);win32gui.DeleteObject(bmp.GetHandle())
    mem.DeleteDC();win32gui.ReleaseDC(0,h);win32gui.DestroyIcon(info.icon)
