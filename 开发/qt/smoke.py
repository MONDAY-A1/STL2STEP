"""Exercise only the isolated release launched by this test."""
from pathlib import Path
import ctypes as ct, subprocess, time, os, json, tempfile, shutil, sys
import win32gui as gui,win32con as wc,win32api,win32process,win32ui,win32com.client
from PIL import Image
root=Path(__file__).resolve().parents[2]
exe=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else root/'开发/build/glass/STL2STEP.exe'
target=Path(tempfile.mkdtemp(prefix="界面验收 ",dir=root/"开发/build/glass"))
sys.path.insert(0,str(root/"开发/tests"))
from rounded import example
helical="--helix" in sys.argv
if helical:
    from helical import thread
    sample=thread("双线螺纹",starts=2).write(target)
else:sample=example("台阶试块",step=True).write(target)
ct.windll.user32.SetProcessDPIAware()
def shot(hwnd,name):
    l,t,r,b=gui.GetWindowRect(hwnd);width,height=r-l,b-t
    dc=gui.GetWindowDC(hwnd);buf=win32ui.CreateDCFromHandle(dc);mem=buf.CreateCompatibleDC()
    bmp=win32ui.CreateBitmap();bmp.CreateCompatibleBitmap(buf,width,height);mem.SelectObject(bmp)
    ct.windll.user32.PrintWindow(hwnd,mem.GetSafeHdc(),2)
    im=Image.frombuffer('RGB',(width,height),bmp.GetBitmapBits(True),'raw','BGRX',0,1)
    im.save(target/(name+'.png'))
    mem.DeleteDC();buf.DeleteDC();gui.ReleaseDC(hwnd,dc);gui.DeleteObject(bmp.GetHandle())
    return im
def wait(test,seconds=15):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        value=test()
        if value:return value
        time.sleep(.08)
    raise AssertionError('Timed out waiting for test window state')
def window(name,pids):
    hits=[]
    def visit(h,arg):
        if gui.GetClassName(h)==name and win32process.GetWindowThreadProcessId(h)[1] in pids:hits.append(h)
        return True
    gui.EnumWindows(visit,None)
    return hits and hits[0]

print(target,flush=True)
wm=win32com.client.GetObject('winmgmts:')
paired="--report" in sys.argv
batch="--batch" in sys.argv
sources=[sample]
if batch:
    sources.append(target/"副本.stl");shutil.copy2(sample,sources[-1])
proc=subprocess.Popen([exe,*sources],env=dict(os.environ,PATH=os.environ["SystemRoot"]+"\\System32;"+os.environ["SystemRoot"]))
def find_main():
    global pids
    assert proc.poll() is None,proc.returncode
    pids={int(p.ProcessId) for p in wm.ExecQuery('SELECT ProcessId FROM Win32_Process WHERE ParentProcessId=%d AND Name="Studio.exe"'%proc.pid)}
    hits=[]
    def visit(h,_):
        if win32process.GetWindowThreadProcessId(h)[1] in pids and gui.IsWindowVisible(h):
            if "STL → STEP" in gui.GetWindowText(h):hits.append(h)
            elif gui.GetClassName(h)=="#32770":shot(h,"error")
    gui.EnumWindows(visit,None)
    return hits and hits[0]
h=None;pids=set()
try:
    h=wait(find_main,30)
    gui.SetWindowPos(h,0,-5000,-5000,0,0,wc.SWP_NOACTIVATE|wc.SWP_NOSIZE|wc.SWP_NOZORDER)
    time.sleep(.9)
    shot(h,"before")
    def tap(x):
        _,_,w,ht=gui.GetClientRect(h)
        d=ct.windll.user32.GetDpiForWindow(h)/96
        xy=win32api.MAKELONG(w-round(x*d),ht-round(52*d))
        gui.PostMessage(h,wc.WM_MOUSEMOVE,0,xy)
        gui.PostMessage(h,wc.WM_LBUTTONDOWN,wc.MK_LBUTTON,xy)
        time.sleep(.12)
        gui.PostMessage(h,wc.WM_LBUTTONUP,0,xy)
    tap(95)
    time.sleep(3)
    shot(h,"after")
    tap(350 if batch else 223)
    dialog=wait(lambda:window('#32770',pids),6)
    wait(lambda:gui.IsWindowVisible(dialog))
    gui.SetWindowPos(dialog,0,-5200,-5200,0,0,wc.SWP_NOACTIVATE|wc.SWP_NOSIZE|wc.SWP_NOZORDER)
    choice=target/"自选导出.stp"
    shot(dialog,"dialog")
    checks=[]
    def collect(h,_):
        if "JSON" in gui.GetWindowText(h):checks.append(h)
    gui.EnumChildWindows(dialog,collect,None)
    assert checks, "Missing optional JSON checkbox"
    assert gui.SendMessage(checks[0],wc.BM_GETCHECK,0,0)==0
    if paired:
        gui.SendMessage(checks[0],wc.BM_CLICK,0,0)
        assert gui.SendMessage(checks[0],wc.BM_GETCHECK,0,0)==1
    if not batch:
        def edit_field():
            entries=[]
            def each(hwnd,arg):
                if gui.GetClassName(hwnd)=='Edit' and gui.IsWindowVisible(hwnd):entries.append(hwnd)
                return True
            gui.EnumChildWindows(dialog,each,None)
            return entries and entries[-1]
        edit=wait(edit_field)
        gui.SendMessage(edit,wc.WM_SETTEXT,0,str(choice.resolve()))

    time.sleep(.25)
    gui.PostMessage(gui.GetDlgItem(dialog,1),wc.BM_CLICK,0,0)
    outputs=[target/(p.stem+"_rebuilt.step") for p in sources] if batch else [choice]
    wait(lambda:all(p.exists() for p in outputs))
    time.sleep(.3)
    assert len(list(target.glob("*.json")))==(len(outputs) if paired else 0)
    for p in outputs:
        assert b"END-ISO-10303-21;" in p.read_bytes()
        if paired:
            data=json.loads(p.with_suffix(".json").read_bytes())
            assert data["step_published"] and data["readback_completed"] and data["result"]["faces"]==(10 if helical else 35)
            if helical:
                assert data["parts"][0]["helix"]["starts"]==2 and data["result"]["solid_valid"]
    print("PASS: packaged GUI, STEP",len(outputs),"JSON",paired,flush=True)
finally:
    if h:
        modal=window('#32770',pids)
        if modal:gui.PostMessage(modal,wc.WM_CLOSE,0,0)
        gui.PostMessage(h,wc.WM_CLOSE,0,0)
        for _ in range(50):
            if proc.poll()!=None:break
            modal=window('#32770',pids)
            if modal and gui.GetWindowText(modal)=='放弃未导出的结果？':
                gui.PostMessage(gui.GetDlgItem(modal,wc.IDYES),wc.BM_CLICK,0,0)
            time.sleep(.1)
    proc.wait(timeout=10)
