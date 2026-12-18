"""STL2STEP desktop presentation. All jobs run in the existing engine."""
import ctypes as c
import json
import os
from pathlib import Path
import sys
from PySide6.QtCore import Qt, QTimer, QRectF, QSize, QPoint, QLineF
from PySide6.QtGui import (QColor, QPainter, QPainterPath, QPen, QImage, QPixmap, QIcon,
                          QFont, QShortcut, QKeySequence)
from PySide6.QtWidgets import (QApplication, QWidget, QFrame, QLabel, QToolButton,
    QPushButton, QHBoxLayout, QVBoxLayout, QListWidget, QListWidgetItem, QLineEdit,
    QComboBox, QProgressBar, QFileDialog, QSizePolicy, QAbstractItemView, QMessageBox)

frozen = getattr(sys, "frozen", False)
base = Path(sys.executable).parent if frozen else Path(__file__).resolve().parents[1]/"build"
if not frozen:
    dll_dirs = [os.add_dll_directory(str(d)) for d in
                [base/"glass/runtime"]]
dll = c.CDLL(str(base/("controls.dll" if frozen else "glass/controls.dll")))
def bind(name, result, *args):
    fn = getattr(dll, name)
    fn.argtypes, fn.restype = args, result
    return fn
I, D, S, P = c.c_int, c.c_double, c.c_wchar_p, c.c_void_p
attach = bind("attach", c.c_bool, P, S, D)
detach = bind("detach", c.c_bool)
command = bind("command", None, I, I, S)
append_files = bind("appendFiles", None, I, c.POINTER(S))
state_json = bind("stateJson", c.c_char_p)
draw = bind("drawFrame", None, I, I, D, P)
motion = bind("motion", None, I, D, D, I, I)

INK, MUTED, LINE, BASE, PAPER = "#262626", "#646464", "#dedede", "#ffffff", "#ffffff"
STYLE = """
QWidget {font: 14px "Microsoft YaHei UI"; color: @ink; outline: none;}
#side {background:@base; border-right:1px solid #cccccc;}
#heading {font-size:16px; font-weight:650;}
#minor {font-size:12px;color:@muted;}
#status {font-size:13px; font-weight:500;}
#divider {background:@line;}
QPushButton,QToolButton,QLineEdit,QComboBox {border-radius:8px;border:1px solid @line;background:@paper;padding:0 9px;}
QPushButton,QToolButton {font-weight:500;}
QPushButton:hover,QToolButton:hover,QComboBox:hover {background:#f1f1f1;border-color:#bbbbbb;}
QPushButton:pressed,QToolButton:pressed {background:#dcdcdc;}
QPushButton:disabled,QToolButton:disabled,QComboBox:disabled,QLineEdit:disabled {color:#898989;background:rgba(245,245,245,145);border-color:#e2e2e2;}
QPushButton[flatbar="true"] {background:transparent;border:1px solid transparent;}
QPushButton[flatbar="true"]:enabled:hover {background:rgba(255,255,255,160);}
QPushButton[flatbar="true"]:checked {background:white;border:1px solid #d7d7d7;font-weight:600;}
QPushButton[primary="true"]:enabled {background:@ink;color:white;border:1px solid @ink;font-weight:600;}
QPushButton[primary="true"]:enabled:hover {background:#404040;}
QPushButton:focus,QToolButton:focus,QLineEdit:focus,QComboBox:focus,QListWidget:focus {border:1px solid #747474;}
QPushButton[primary="true"]:focus {border:2px solid #858585;}
QComboBox::drop-down {width:25px;border:none;}
QComboBox QAbstractItemView {background:white;border:1px solid @line;selection-background-color:#eaeaea;selection-color:@ink;padding:4px;}
QListWidget {border:1px solid @line;border-radius:10px;background:#fafafa;padding:4px;}
QListWidget::item {border-radius:7px;}
QListWidget::item:hover {background:#f5f5f5;}
QListWidget::item:selected {background:#ebebeb;}
QScrollBar:vertical {width:7px;background:transparent;}
QScrollBar::handle:vertical {background:#c6c6c6;min-height:25px;border-radius:3px;}
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical {height:0;}
QProgressBar {border:none;background:#d5d5d5;border-radius:2px;}
QProgressBar::chunk {background:@ink;border-radius:2px;}
QToolTip {background:@ink;color:white;border:0;padding:5px;}
"""
for key, value in zip(("ink","muted","line","base","paper"),(INK,MUTED,LINE,BASE,PAPER)):
    STYLE=STYLE.replace("@"+key,value)

# Monoline icons on a 24-unit grid.
SIGNS = {
 "add":[(12,5,12,19),(5,12,19,12)],
 "folder":[(2,19,2,5,9,5,11,8,22,8,22,19,2,19)],
 "grid":[(12,2,21,7,21,17,12,22,3,17,3,7,12,2),(3,7,12,12,21,7),(12,12,12,22),(12,2,12,12,3,17),(12,12,21,17)],
 "home":[(3,9,3,4,8,4),(16,4,21,4,21,9),(3,15,3,20,8,20),(16,20,21,20,21,15),(8,9,12,7,16,9,16,15,12,17,8,15,8,9)],
 "report":[(5,2,14,2,19,7,19,22,5,22,5,2),(14,2,14,7,19,7),(9,12,15,12),(9,16,14,16)],
 "start":[(6,4,20,12,6,20,6,4)],"stop":[(5,5,19,5,19,19,5,19,5,5)],
 "export":[(12,3,12,15),(7,10,12,15,17,10),(4,15,4,20,20,20,20,15)],
 "arrow":[(7,10,12,15,17,10)],"back":[(9,6,3,12,9,18),(3,12,20,12)],
 "next":[(15,6,21,12,15,18),(21,12,4,12)],
 "open":[(12,5,4,5,4,20,19,20,19,12),(14,3,21,3,21,10),(21,3,10,14)],
 "reset":[(4,4,4,10,10,10),(4,10,9,5,16,5,20,9,20,15,16,19,9,19,5,16)],
}
icons={}
def icon(name, light=False):
    key=name,light
    if key not in icons:
        pix=QPixmap(72,72);pix.fill(Qt.transparent)
        p=QPainter(pix);p.setRenderHint(QPainter.Antialiasing);p.scale(3,3)
        p.setPen(QPen(QColor(PAPER if light else INK),1.65,Qt.SolidLine,Qt.RoundCap,Qt.RoundJoin))
        for seg in SIGNS[name]:
            for j in range(0,len(seg)-2,2):
                p.drawLine(QLineF(*seg[j:j+4]))
        p.end();icons[key]=QIcon(pix)
    return icons[key]

def layout(parent=None, vertical=False, gap=8, margin=0):
    a=(QVBoxLayout if vertical else QHBoxLayout)(parent)
    a.setContentsMargins(margin,margin,margin,margin);a.setSpacing(gap)
    return a

def label(text="",style=""):
    a=QLabel(text);a.setObjectName(style);a.setTextFormat(Qt.PlainText)
    return a

class Elide(QLabel):
    def __init__(self,text="",style=""):
        super().__init__();self.setObjectName(style);self.setTextFormat(Qt.PlainText)
        self.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Preferred)
        self.full="";self.put(text)
    def put(self,text):
        self.full=text;self.setToolTip(text);self.fit()
    def fit(self):
        self.setText(self.fontMetrics().elidedText(self.full,Qt.ElideMiddle,self.width()))
    def resizeEvent(self,e):
        super().resizeEvent(e);self.fit()

class Message(Elide):
    def fit(self):
        self.setWordWrap(True)
        self.setMaximumHeight(38)
        if self.fontMetrics().horizontalAdvance(self.full)<=self.width():
            self.setText(self.full)
        else:
            self.setText(self.fontMetrics().elidedText(self.full,Qt.ElideRight,max(self.width(),2*self.width()-32)))

class Units(QComboBox):
    def paintEvent(self,e):
        super().paintEvent(e)
        p=QPainter(self);icon("arrow").paint(p,self.width()-25,8,18,18);p.end()

class Switch(QPushButton):
    def __init__(self,text):
        super().__init__(text);self.setCheckable(True);self.setFixedHeight(34)
        self.setCursor(Qt.PointingHandCursor);self.setProperty("flatbar",True)
    def paintEvent(self,e):
        p=QPainter(self);p.setRenderHint(QPainter.Antialiasing)
        on=self.isChecked();x=self.width()-39
        if not self.isEnabled():p.setOpacity(.48)
        p.setPen(Qt.NoPen)
        if self.underMouse() or self.hasFocus():
            p.setBrush(QColor("#ececec"));p.drawRoundedRect(self.rect(),7,7)
        p.setPen(QColor(INK));p.drawText(4,0,x-6,34,Qt.AlignVCenter,self.text())
        p.setPen(Qt.NoPen);p.setBrush(QColor(INK if on else "#cccccc"))
        p.drawRoundedRect(x,7,36,20,10,10)
        p.setBrush(QColor(PAPER));p.drawEllipse(x+(19 if on else 3),10,14,14);p.end()

class Glass(QWidget):
    """Blur only the portion of the live viewport under the toolbar."""
    def __init__(self,parent):
        super().__init__(parent);self.setAttribute(Qt.WA_TranslucentBackground)
        self.row=layout(self,gap=4,margin=6)
    def paintEvent(self,e):
        p=QPainter(self);p.setRenderHint(QPainter.Antialiasing)
        p.setRenderHint(QPainter.SmoothPixmapTransform)
        r=QRectF(self.rect()).adjusted(.7,.7,-.7,-.7)
        shape=QPainterPath();shape.addRoundedRect(r,15,15)
        p.setClipPath(shape)
        img=self.parent().image
        if not img.isNull():
            d=img.devicePixelRatio()
            src=QRectF(self.geometry()).adjusted(-12,-12,12,12)
            crop=img.copy(QRectF(src.x()*d,src.y()*d,src.width()*d,src.height()*d).toRect())
            tiny=crop.scaled(max(2,int(src.width()/10)),max(2,int(src.height()/10)),Qt.IgnoreAspectRatio,Qt.SmoothTransformation)
            p.drawImage(src.translated(-self.x(),-self.y()),tiny)
        p.fillPath(shape,QColor(255,255,255,134))
        p.setClipping(False);p.setPen(QPen(QColor(255,255,255,235),1.2));p.drawPath(shape);p.end()

class View(QWidget):
    def __init__(self,host):
        super().__init__();self.host=host;self.image=QImage();self.anchor=None
        self.setMinimumWidth(625);self.setCursor(Qt.OpenHandCursor)
        self.setAttribute(Qt.WA_OpaquePaintEvent)
        self.lens=Glass(self);self.tools=Glass(self);self.dock=Glass(self);self.nav=Glass(self)
        self.hint=Elide("","minor");self.hint.setParent(self)
        self.info=Elide("","minor");self.info.setParent(self)
        for a in (self.hint,self.info):
            a.setStyleSheet("background:rgba(255,255,255,185);border-radius:6px;")
            a.setIndent(5)
    def place(self):
        w,h=self.width(),self.height()
        self.lens.setGeometry(18,18,220,46);self.tools.setGeometry(w-296,18,278,46)
        self.dock.setGeometry(18,h-86,w-36,68)
        self.nav.setGeometry(86,h-140,w-114,42)
        self.hint.setGeometry(19,72,min(w-38,395),24)
        self.info.setGeometry(94,h-120,w-115,24)
        for part in (self.lens,self.tools,self.dock,self.nav):part.update()
    def resizeEvent(self,e):
        self.place();self.render_model()
    def render_model(self):
        if not self.host.ready or not self.isVisible():return
        d=self.devicePixelRatioF();w,h=round(self.width()*d),round(self.height()*d)
        im=QImage(w,h,QImage.Format_RGB32)
        draw(w,h,d,int(c.addressof(c.c_char.from_buffer(im.bits()))))
        im.setDevicePixelRatio(d);self.image=im
        self.update()
        for part in (self.lens,self.tools,self.dock,self.nav):part.update()
    def paintEvent(self,e):
        p=QPainter(self);p.fillRect(self.rect(),QColor("#eeeeee"))
        p.drawImage(0,0,self.image)
        s=self.host.state
        if not s.get("caption"):
            p.setPen(QColor(MUTED))
            text="正在读取模型…" if s.get("loading") else "预览失败" if s.get("failed") else "拖入 STL 文件或文件夹"
            p.drawText(self.rect(),Qt.AlignCenter,text)
        for panel in (self.lens,self.tools,self.dock,self.nav):
            if not panel.isVisible():continue
            p.setRenderHint(QPainter.Antialiasing);p.setPen(Qt.NoPen)
            for i in range(1,7):
                p.setBrush(QColor(28,28,28,9-i));p.drawRoundedRect(QRectF(panel.geometry()).adjusted(-i,2-i,i,i+3),15+i,15+i)
        p.end()
    def move_model(self,k,pt):
        d=self.devicePixelRatioF()
        motion(k,pt.x()*d,pt.y()*d,round(self.width()*d),round(self.height()*d))
        self.host.refresh()
    def mousePressEvent(self,e):
        self.anchor=e.position();self.setCursor(Qt.ClosedHandCursor)
        if e.button()==Qt.LeftButton and self.host.state.get("marks"):self.move_model(5,self.anchor)
    def mouseMoveEvent(self,e):
        if self.anchor is None or not e.buttons():return
        k=2 if e.buttons()&Qt.RightButton else 1 if e.modifiers()&Qt.AltModifier else 0
        self.move_model(k,e.position()-self.anchor);self.anchor=e.position()
    def mouseReleaseEvent(self,e):
        self.anchor=None;self.setCursor(Qt.OpenHandCursor)
    def mouseDoubleClickEvent(self,e):self.host.act(13)
    def wheelEvent(self,e):self.move_model(3 if e.angleDelta().y()>0 else 4,e.position())


class Studio(QWidget):
    def __init__(self,paths=()):
        super().__init__();self.ready=False;self.state={};self.btn={};self.options={}
        self.setWindowTitle("STL → STEP    /    2.0.2")
        self.setWindowIcon(QIcon(str(base/"app.ico")))
        self.setAcceptDrops(True);self.setStyleSheet(STYLE)
        self.setMinimumSize(945,625);self.resize(1190,756)
        area=QApplication.primaryScreen().availableGeometry()
        self.resize(min(self.width(),area.width()-36),min(self.height(),area.height()-60))
        root=layout(self,gap=0)
        side=QFrame();side.setObjectName("side");side.setFixedWidth(320)
        root.addWidget(side);self.view=View(self);root.addWidget(self.view,1)
        col=layout(side,True,9,17)
        def row(gap=7):
            r=layout(gap=gap);col.addLayout(r);return r
        def divider():
            q=QFrame();q.setObjectName("divider");q.setFixedHeight(1);col.addWidget(q)
        def button(r,k,t,sign=None,stretch=0,tip="",flat=False,height=34):
            b=QPushButton(t);b.setCursor(Qt.PointingHandCursor);b.setFixedHeight(height)
            b.setProperty("flatbar",flat);b.setProperty("primary",k==5)
            if sign:b.setIcon(icon(sign,k==5));b.setIconSize(QSize(17,17))
            if tip:b.setToolTip(tip);b.setAccessibleName(tip)
            b.clicked.connect(lambda checked=False:self.act(k))
            r.addWidget(b,stretch);self.btn[k]=b
            return b
        r=row();r.addWidget(label("转换队列","heading"));r.addStretch()
        self.count=label("","minor");r.addWidget(self.count)
        r=row();button(r,1,"文件","add",1);button(r,2,"文件夹","folder",1);button(r,3,"清空",flat=True)
        self.queue=QListWidget();col.addWidget(self.queue,1)
        self.queue.setMinimumHeight(62);self.queue.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.queue.setVerticalScrollMode(QAbstractItemView.ScrollPerPixel)
        self.queue.currentRowChanged.connect(self.select)
        r=row();button(r,8,"重新排队","reset",1);button(r,9,"移除",stretch=1)
        divider()
        r=row();r.addWidget(label("转换参数","heading"));r.addStretch()
        button(r,15,"偏差检测",height=30).setStyleSheet("font-size:12px;padding:0 5px;")
        r=row();r.addWidget(label("输入单位"));r.addStretch()
        self.unit=Units();self.unit.addItems(["毫米  mm","英寸  in"]);self.unit.setFixedSize(146,34)
        self.unit.currentIndexChanged.connect(lambda i:self.act(22,i));r.addWidget(self.unit)
        self.fields={}
        for k,t,v in [(21,"平面目标","0.02"),(29,"曲面目标","0.10")]:
            r=row();r.addWidget(label(t));r.addStretch()
            box=QLineEdit(v);box.setAccessibleName(t);box.setFixedSize(107,34);box.setMaxLength(36)
            box.setAlignment(Qt.AlignCenter);box.setToolTip("0.0001 – 10 mm"+(" · 曲面偏差评定" if k==29 else ""))
            self.fields[k]=box;r.addWidget(box)
            u=label("mm","minor");u.setFixedWidth(32);r.addWidget(u)
        divider()
        opts=layout(vertical=True,gap=1);col.addLayout(opts)
        for k,t in [(23,"恢复几何约束"),(28,"工业特征优先"),(26,"快速成型"),(25,"检查失败时保留曲面"),(27,"尝试平面补缺")]:
            a=Switch(t);a.setChecked(k in (23,28));a.setVisible(k!=27)
            a.clicked.connect(lambda on,n=k:self.act(n,int(on)));opts.addWidget(a);self.options[k]=a
        divider()
        r=row(4);button(r,4,"导出时选择","folder",1,"设置导出起始目录")
        button(r,6,"","reset",tip="重置导出目录").setFixedWidth(35)
        button(r,7,"","open",tip="打开输出目录").setFixedWidth(35)
        r=self.view.lens.row
        button(r,10,"原始 STL",stretch=1,flat=True).setCheckable(True)
        button(r,11,"结果 STEP",stretch=1,flat=True).setCheckable(True)
        r=self.view.tools.row
        button(r,12,"三角网格","grid",1,flat=True).setCheckable(True)
        button(r,13,"复位","home",flat=True);button(r,14,"报告","report",flat=True)
        r=self.view.nav.row
        for k in [-1,-2]:
            button(r,k,"","back" if k==-1 else "next",tip="上一处" if k==-1 else "下一处",flat=True,height=30)
        self.point=Elide("","minor");self.point.setAlignment(Qt.AlignCenter);r.insertWidget(1,self.point,1)
        self.view.nav.hide()
        r=self.view.dock.row;r.setSpacing(7);r.setContentsMargins(14,10,10,10)
        progress=layout(vertical=True,gap=4);r.addLayout(progress,1)
        head=layout();progress.addLayout(head);self.percent=label("0%","status")
        self.note=Message("","status");head.addWidget(self.note,1);head.addWidget(self.percent)
        self.bar=QProgressBar();self.bar.setTextVisible(False);self.bar.setFixedHeight(5);progress.addWidget(self.bar)
        progress.setContentsMargins(0,4,8,6)
        button(r,17,"全部导出",height=42).setMinimumWidth(96)
        button(r,16,"导出 STEP","export",height=42).setMinimumWidth(114)
        button(r,5,"开始转换","start",height=42).setMinimumWidth(136)
        QShortcut(QKeySequence.Open,self,activated=lambda:self.act(1))
        QShortcut(QKeySequence("Ctrl+Return"),self,activated=lambda:self.act(5) if not self.state.get("running") else None)
        QShortcut(QKeySequence("Ctrl+S"),self,activated=lambda:self.act(16))
        if not attach(int(self.winId()),str(base/("engine.exe" if frozen else "glass/runtime/engine.exe")),self.devicePixelRatioF()):
            raise RuntimeError("无法初始化预览")
        self.ready=True;self.timer=QTimer(self);self.timer.timeout.connect(self.refresh)
        self.timer.start(65);self.add(paths);self.refresh()
    def showEvent(self,e):
        super().showEvent(e);QTimer.singleShot(0,self.view.render_model)
    def select(self,index):
        if index>=0:self.act(20,index)
    def add(self,paths):
        paths=[str(Path(p).absolute()) for p in paths if p]
        if paths:append_files(len(paths),(S*len(paths))(*paths));self.refresh()
    def dragEnterEvent(self,e):
        if e.mimeData().hasUrls():e.acceptProposedAction()
    def dropEvent(self,e):
        self.add([u.toLocalFile() for u in e.mimeData().urls() if u.isLocalFile()])
        e.acceptProposedAction()
    def act(self,k,value=0):
        if not self.ready:return
        if k in self.btn and not self.btn[k].isEnabled():return
        text=""
        if k==1:
            self.add(QFileDialog.getOpenFileNames(self,"添加 STL","","STL (*.stl)")[0]);return
        if k in (2,4):
            text=QFileDialog.getExistingDirectory(self,"选择文件夹",self.state["folder"])
            if not text:return
            if k==2:self.add([text]);return
        if k==5 and not self.state["running"]:
            for n,b in self.fields.items():
                t=b.text().strip()
                try:valid=0.0001<=float(t)<=10 and all(ch in "0123456789.+-eE" for ch in t)
                except ValueError:valid=False
                if not valid:
                    QMessageBox.warning(self,b.accessibleName(),"请输入 0.0001 到 10 之间的毫米数值。")
                    b.setFocus();b.selectAll();return
                command(n,0,t)
        if k==26:
            self.options[25].setVisible(not value);self.options[27].setVisible(bool(value))
        if k<0:motion(6,-1 if k==-1 else 1,0,1,1)
        else:command(k,value,text)
        self.refresh()
    def fill_queue(self,rows):
        self.queue.blockSignals(True);offset=self.queue.verticalScrollBar().value();self.queue.clear()
        for src,phase,out,topology,notice,unmeasured in rows:
            tag=["待处理","转换中","回读中","待导出","需复核","曲面结果","验证失败","转换失败"][phase]
            if out:tag="已导出"
            elif unmeasured:tag="未测量"
            item=QListWidgetItem(self.queue);item.setSizeHint(QSize(0,57));item.setToolTip("\n".join(filter(None,[src,topology,notice,out])))
            card=QWidget();card.setAttribute(Qt.WA_TransparentForMouseEvents)
            line=layout(card,gap=6,margin=7)
            desc=layout(vertical=True,gap=1);line.addLayout(desc,1)
            desc.addWidget(Elide(Path(src).name,"status"))
            desc.addWidget(Elide(topology or str(Path(src).parent),"minor"))
            status=label(tag,"minor");line.addWidget(status)
            if phase in (4,5,6,7):status.setStyleSheet("font-weight:bold;")
            self.queue.setItemWidget(item,card)
        self.queue.verticalScrollBar().setValue(offset);self.queue.blockSignals(False)
        self.count.setText(f"{len(rows)} 个文件   ·   {sum(r[1]==0 for r in rows)} 待处理")
    def refresh(self):
        if not self.ready:return
        s=json.loads(state_json());old=self.state
        if old==s:return
        self.state=s
        if old and all(old.get(k)==s[k] for k in s if k!="frame"):
            self.view.render_model()
            return
        rows=s["queue"]
        if rows!=old.get("queue"):self.fill_queue(rows)
        if self.queue.currentRow()!=s["row"]:
            self.queue.blockSignals(True);self.queue.setCurrentRow(s["row"]);self.queue.blockSignals(False)
        for k,b in self.btn.items():
            if k>0:b.setEnabled(s["enabled"][k])
        for k in [5,11,12,15,16,17]:
            self.btn[k].setText(s["titles"][k].replace("  ("," ("))
        primary=not self.btn[5].isEnabled() and self.btn[16].isEnabled()
        if self.btn[16].property("primary")!=primary:
            b=self.btn[16];b.setProperty("primary",primary);b.setIcon(icon("export",primary))
            b.style().unpolish(b);b.style().polish(b)
        self.btn[10].setChecked(not s["step"]);self.btn[11].setChecked(s["step"])
        self.btn[12].setChecked(s["edges"])
        self.btn[5].setIcon(icon("stop" if s["running"] else "start",self.btn[5].isEnabled()))
        for a in [self.unit,*self.fields.values(),*self.options.values()]:a.setEnabled(not s["running"])
        folder=s["folder"];dest=self.btn[4]
        dest.setText(dest.fontMetrics().elidedText(folder or "导出时选择",Qt.ElideMiddle,142))
        dest.setToolTip(folder or "设置导出起始目录")
        self.note.put(s["status"]);self.percent.setText(str(s["progress"])+"%");self.bar.setValue(s["progress"])
        v=self.view;v.nav.setVisible(s["marks"])
        if s["marks"]:
            i,n,curve,dist,limit,x,y,z=s["mark"]
            self.point.put(f"{i} / {n}   {'曲面' if curve else '平面'}   {dist:.5g} / {limit:.5g} mm    ({x:.4g}, {y:.4g}, {z:.4g})")
        v.hint.setFixedWidth(min(v.width()-38,v.hint.fontMetrics().horizontalAdvance(s["caption"])+19))
        v.hint.put(s["caption"]);v.hint.setVisible(bool(s["caption"]))
        v.info.put(("输入警告    " if s["warning"] else "")+"     ".join(filter(None,[s["quality"],s["summary"]])))
        v.info.setAlignment(Qt.AlignRight|Qt.AlignVCenter)
        v.info.setVisible(bool(s["caption"]) and not s["marks"])
        if old.get("frame")!=s["frame"] or old.get("caption")!=s["caption"]:v.render_model()
    def closeEvent(self,e):
        self.timer.stop()
        if detach():self.ready=False;e.accept()
        else:self.timer.start();e.ignore()

if __name__=="__main__":
    app=QApplication(sys.argv[:1]);app.setStyle("Fusion")
    win=Studio([f for f in sys.argv[1:] if f!="gui"]);win.show()
    sys.exit(app.exec())
