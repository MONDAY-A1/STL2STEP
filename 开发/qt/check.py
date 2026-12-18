from studio import *
import time, tempfile, shutil
from PySide6.QtTest import QTest
def stop_test(kind,exc,tb):
    sys.__excepthook__(kind,exc,tb)
    sys.stderr.flush()
    os._exit(1)
sys.excepthook=stop_test
app=QApplication([]);app.setStyle("Fusion")
qa=base/"glass"
temp=tempfile.TemporaryDirectory(dir=qa)
os.environ['TEMP']=os.environ['TMP']=temp.name
sys.path.insert(0,str(base.parent/"tests"))
from rounded import example
sample=example("台阶试块",step=True).write(Path(temp.name))
def wait(cond,t=25):
    end=time.monotonic()+t
    while not cond() and time.monotonic()<end:QTest.qWait(50)
    assert cond(),w.state
def snap(name):
    QTest.qWait(220);w.grab().save(str(qa/(name+".png")))
def click(n):w.btn[n].click();QTest.qWait(20)
w=Studio();w.move(-5000,-5000);w.show()
snap("empty")
w.add([sample]);wait(lambda:w.state["caption"].startswith("STL"))
snap("input")
w.options[26].click();assert w.options[27].isVisible()
w.options[26].click();assert w.options[25].isVisible()
click(5);assert w.state["running"];click(5)
assert not w.state["running"] and w.state["progress"]==0 and w.state["queue"][0][1]==0
click(5);wait(lambda:not w.state["running"]);assert w.btn[16].isEnabled(),w.state;wait(lambda:w.state["caption"].startswith("STEP"))
assert w.btn[16].isEnabled()
snap("output")
w.resize(945,635);snap("compact")
click(10);wait(lambda:not w.state["step"])
click(11);wait(lambda:w.state["step"])
before=w.view.image.copy()
QTest.mousePress(w.view,Qt.LeftButton,pos=QPoint(255,260))
QTest.mouseMove(w.view,QPoint(311,249))
QTest.mouseRelease(w.view,Qt.LeftButton,pos=QPoint(311,249))
QTest.qWait(200);assert before!=w.view.image
click(13)
for i in range(5):motion(3,300,320,625,635)
w.refresh();snap("glass")
from geometry_acceptance import radial
radial("稀疏圆柱",7,7,11,16).write(Path(temp.name))
w.add([Path(temp.name)/"稀疏圆柱.stl"]);assert "(1)" in w.btn[5].text()
click(5);wait(lambda:not w.state["running"])
assert w.btn[15].isEnabled()
click(15);wait(lambda:w.state["marks"]);snap("marks")
click(-2);assert w.state["mark"][0]==2
click(-1);assert w.state["mark"][0]==1
click(15);assert not w.state["marks"]
from helical import thread
w.resize(1190,756)
w.add([thread("双线螺纹",starts=2).write(Path(temp.name))])
click(5);wait(lambda:not w.state["running"])
wait(lambda:"螺旋面 8" in w.state["summary"])
assert "导程 4 mm" in w.state["quality"] and "螺距 2 mm" in w.state["quality"]
assert w.btn[16].isEnabled()
snap("helical")
print("PASS",w.state["summary"],w.state["quality"],flush=True)
# Close only this test and its disposable candidates.
import threading, win32gui as gui, win32process, win32con as wc
def confirm():
    for _ in range(100):
        def cb(h,arg):
            if gui.GetWindowText(h)=="放弃未导出的结果？" and win32process.GetWindowThreadProcessId(h)[1]==os.getpid():
                gui.PostMessage(gui.GetDlgItem(h,wc.IDYES),wc.BM_CLICK,0,0)
        gui.EnumWindows(cb,None);time.sleep(.04)
threading.Thread(target=confirm,daemon=True).start()
assert w.close()
temp.cleanup()
