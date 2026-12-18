"""Run only against the process created by this test; no external CAD or shell model files."""
from pathlib import Path
import os, math, argparse, ctypes as ct, subprocess, time, shutil, json, tempfile
import win32gui as gui, win32ui, win32con as wc, win32process, win32api
from PIL import Image

root=Path(__file__).resolve().parents[2]
args=argparse.ArgumentParser()
args.add_argument('--exe',type=Path,default=root/'发布/STL2STEP.exe')
args.add_argument('--qa',type=Path,default=root/'开发/build/window-test')
args.add_argument('--review-export',choices=['topology','remesh','repaired'])
args.add_argument('--export-conflicts',action='store_true')
args.add_argument('--export-retry',action='store_true')
args.add_argument('--save-as',action='store_true')
args.add_argument('--quick',action='store_true')
args.add_argument('--large-preview',action='store_true')
args.add_argument('--validation',action='store_true')
args.add_argument('--cancel',action='store_true')
args.add_argument('--keep-surfaces',action='store_true')
args.add_argument('--targets',action='store_true')
args.add_argument('--markers',action='store_true')
args.add_argument('--topology',action='store_true')
args.add_argument('--failed-queue',action='store_true')
args.add_argument('--preview-only',type=Path,nargs=2)
args.add_argument('--sample',type=Path,default=root/'验证结果/1.9.2/标准件/curved_cover.stl')
opt=args.parse_args()
if opt.large_preview:
    opt.sample=root/'开发/build/qa12/free120.stl'
opt.qa.mkdir(exist_ok=True,parents=True)
target=Path(tempfile.mkdtemp(prefix='模型预览 ',dir=opt.qa))
if opt.preview_only:
    first,second=(f.resolve(strict=True) for f in opt.preview_only)
else:
    first=target/('预览 '+opt.sample.stem+'.stl');second=target/'标准圆柱.stl'
    if opt.review_export=='remesh':
        from warning_review import save_stl
        from regression import quad
        first=target/'极窄平面.stl'
        t=[]
        quad(t,(0,0,0),(10,0,0),(10,.00000025,0),(0,.00000025,0))
        save_stl(first,t)
    elif opt.quick:
        from quick import roof
        first=target/'浅拱顶.stl'
        roof(first)
    elif opt.validation or opt.cancel:
        # This synthetic open tessellated canopy has three panels sharing
        # one edge and >24 disjoint triangles. Real import succeeds, then
        # a one-to-one faceted result must warn and still allow export.
        from warning_review import save_stl
        first=target/'非流形网格 · 验证测试.stl'
        panels=[]
        def pt(x,y):
            return x,y,3*math.cos(x*.32)+2*math.sin(y*.25)
        for y in range(16):
            for x in range(15):
                panels.append((pt(x,y),pt(x+.96,y),pt(x,y+.96)))
                panels.append((pt(x+1,y+1),pt(x+.04,y+1),pt(x+1,y+.04)))
        a,b,c=panels[0]
        panels+=[(a,b,pt(0,-1)),(a,b,(0,0,1))]
        save_stl(first,panels)
    elif opt.keep_surfaces:
        from recover import crossed_caps
        first=target/'复核示例.stl'
        crossed_caps(first)
    elif opt.failed_queue:
        from recover import crossed_caps
        first=target/'自交端面.stl'
        crossed_caps(first)
    elif opt.topology:
        first=target/'非流形样例.stl'
        shutil.copy2(root/'验证结果/1.9.2/标准件/nonmanifold.stl',first)
    elif opt.markers or opt.targets:
        first=target/'稀疏圆柱.stl'
        from geometry_acceptance import radial
        radial(first.stem,7,7,11,16).write(target)
    else:shutil.copy2(opt.sample,first)
    shutil.copy2(root/'验证结果/1.9.2/标准件/cylinder96.stl',second)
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
def child_ids(pid):
    # The packaged launcher starts one engine child. A local test build may run the engine directly.
    if opt.exe.name.lower()=='engine.exe':return {pid}
    import win32com.client
    wm=win32com.client.GetObject('winmgmts:')
    return {int(proc.ProcessId) for proc in wm.ExecQuery('SELECT ProcessId FROM Win32_Process WHERE ParentProcessId=%d AND Name="engine.exe"'%pid)}
def save_dialog(i,choice=None,cancel=False,expect_failure=False):
    assert gui.IsWindowEnabled(ctrl(i))
    gui.PostMessage(ctrl(i),wc.BM_CLICK,0,0)
    dialog=wait(lambda:window('#32770',pids))
    wait(lambda:gui.IsWindowVisible(dialog))
    gui.SetWindowPos(dialog,0,-5200,-5200,0,0,wc.SWP_NOACTIVATE|wc.SWP_NOSIZE|wc.SWP_NOZORDER)
    if choice is not None:
        def edit_field():
            entries=[]
            def each(hwnd,arg):
                if gui.GetClassName(hwnd)=='Edit' and gui.IsWindowVisible(hwnd):entries.append(hwnd)
                return True
            gui.EnumChildWindows(dialog,each,None)
            return entries and entries[-1]
        edit=wait(edit_field)
        gui.SendMessage(edit,wc.WM_SETTEXT,0,str(choice.resolve()))
    button=wait(lambda:gui.GetDlgItem(dialog,2 if cancel else 1))
    wait(lambda:gui.IsWindowEnabled(button))
    time.sleep(.2)
    gui.PostMessage(button,wc.BM_CLICK,0,0)
    def dismissed():
        if not gui.IsWindow(dialog):return True
        prompts=[]
        def owned(c,arg):
            if c!=dialog and win32process.GetWindowThreadProcessId(c)[1] in pids and gui.GetClassName(c)=='#32770' and gui.IsWindowVisible(c):prompts.append(c)
            return True
        gui.EnumWindows(owned,None)
        if not prompts:return False
        prompt=prompts[0]
        if prompt!=dialog and gui.IsWindowVisible(prompt) and gui.GetClassName(prompt)=='#32770':
            msg=[]
            def collect(c,arg):
                if gui.GetClassName(c)=='Static':msg.append(gui.GetWindowText(c))
                return True
            gui.EnumChildWindows(prompt,collect,None)
            print('System dialog:',gui.GetWindowText(prompt),msg,flush=True)
            shot(prompt,'system-dialog')
            gui.PostMessage(prompt,wc.WM_CLOSE,0,0)
            time.sleep(.15)
            gui.PostMessage(dialog,wc.WM_CLOSE,0,0)
            raise AssertionError('Unexpected system save preflight')
        return False
    if opt.export_conflicts or opt.export_retry:wait(dismissed)
    else:wait(lambda:not gui.IsWindow(dialog))
    wait(lambda:gui.IsWindowEnabled(h))
    if expect_failure:
        time.sleep(.35)
        assert gui.IsWindowEnabled(ctrl(16)) and gui.IsWindowEnabled(ctrl(17))
        return
    # sync() updates the two controls in sequence after the modal loop.
    if not cancel:wait(lambda:not gui.IsWindowEnabled(ctrl(16)) and not gui.IsWindowEnabled(ctrl(17)))
def click(i):
    if i in (16,17):return save_dialog(i)
    assert gui.IsWindowEnabled(ctrl(i)),i
    gui.SendMessage(ctrl(i),wc.BM_CLICK,0,0)
def add_file(path):
    gui.PostMessage(ctrl(1),wc.BM_CLICK,0,0)
    dialog=wait(lambda:window('#32770',pids))
    def edit_field():
        entries=[]
        def each(hwnd,arg):
            if gui.GetClassName(hwnd)=='Edit' and gui.IsWindowVisible(hwnd):entries.append(hwnd)
            return True
        gui.EnumChildWindows(dialog,each,None)
        return entries and entries[-1]
    edit=wait(edit_field)
    gui.SendMessage(edit,wc.WM_SETTEXT,0,str(path))
    gui.PostMessage(gui.GetDlgItem(dialog,1),wc.BM_CLICK,0,0)
    wait(lambda:not gui.IsWindow(dialog))
def drop_file(hwnd,path):
    import struct
    blob=struct.pack('<Iiiii',20,30,25,0,1)+(str(path.resolve())+'\0\0').encode('utf-16-le')
    kernel=ct.windll.kernel32
    kernel.GlobalAlloc.restype=kernel.GlobalLock.restype=ct.c_void_p
    handle=ct.c_void_p(kernel.GlobalAlloc(0x42,len(blob)))
    assert handle.value
    addr=kernel.GlobalLock(handle)
    assert addr
    ct.memmove(addr,blob,len(blob))
    kernel.GlobalUnlock(handle)
    gui.PostMessage(hwnd,wc.WM_DROPFILES,handle.value,0)
def enable_export():
    wait(lambda:gui.IsWindowEnabled(ctrl(16)),180)
    wait(lambda:gui.GetWindowText(canvas).startswith('STEP'),60)
    assert not gui.IsWindowEnabled(ctrl(5))
    wait(lambda:gui.IsWindowEnabled(ctrl(14)) and gui.IsWindowEnabled(ctrl(17)))
def convert(path):
    assert not gui.IsWindowEnabled(ctrl(16))
    click(5)
    enable_export()
    assert not path.with_name(path.stem+'_rebuilt.step').exists()
    assert not path.with_name(path.stem+'_rebuilt.json').exists()
    assert '待' not in gui.GetWindowText(ctrl(16))
    shot(h,'ready-'+path.stem)
    click(16)
    assert not gui.IsWindowEnabled(ctrl(16)) and not gui.IsWindowEnabled(ctrl(17))
    f=path.with_name(path.stem+'_rebuilt.json')
    wait(lambda:f.exists() and f.stat().st_size,180)
    data=json.loads(f.read_text(encoding='utf8'))
    assert data['result']['solid_valid'],data
    assert data['step_written'] and data['step_published'] and not data['export_pending']
    assert data['readback_completed'] and data['validation_status']=='passed' and 'candidate' not in data
    assert data['preview_available'] and data['readback_preview']
    wait(lambda:gui.GetWindowText(canvas).startswith('STEP'),90)
    assert not gui.IsWindowEnabled(ctrl(5))
    print('Output topology:',data['result']['faces'],flush=True)
    return Path(data['output'])

ct.windll.user32.SetProcessDPIAware()
start=time.perf_counter()
scratch=target/'临时任务'
scratch.mkdir()
app=subprocess.Popen([opt.exe,first],env=dict(os.environ,TEMP=str(scratch.resolve()),TMP=str(scratch.resolve())),startupinfo=subprocess.STARTUPINFO(dwFlags=subprocess.STARTF_USESHOWWINDOW,wShowWindow=wc.SW_HIDE))
def started_pids():
    if app.poll() is not None:
        raise AssertionError(f'Test process exited before presenting a window: 0x{app.returncode & 0xffffffff:08x}, {target}')
    return child_ids(app.pid)
pids=wait(started_pids,30)
h=wait(lambda:window('StlRebuildWindow',pids))
ctrl=lambda i:gui.GetDlgItem(h,i)
try:
    wait(lambda:gui.FindWindowEx(h,0,"STL2STEP_Model",None))
    canvas=ctrl(30)
    gui.SetWindowPos(h,0,-5000,-5000,0,0,wc.SWP_SHOWWINDOW|wc.SWP_NOACTIVATE|wc.SWP_NOSIZE|wc.SWP_NOZORDER)
    wait(lambda:gui.GetWindowText(canvas).startswith('STL'),30)
    assert not gui.SendMessage(ctrl(25),wc.BM_GETCHECK,0,0)
    if opt.export_retry:
        # This test creates a private folder with no create-file permission.
        # Do not modify the security descriptor of any existing object.
        import win32security as sec,win32file,win32api,ntsecuritycon as rights,pywintypes
        token=sec.OpenProcessToken(win32api.GetCurrentProcess(),wc.TOKEN_QUERY)
        sid=sec.GetTokenInformation(token,sec.TokenUser)[0]
        acl=sec.ACL()
        acl.AddAccessDeniedAce(sec.ACL_REVISION,rights.FILE_ADD_FILE,sid)
        acl.AddAccessAllowedAce(sec.ACL_REVISION,rights.FILE_ALL_ACCESS,sid)
        sa=pywintypes.SECURITY_ATTRIBUTES()
        sa.SECURITY_DESCRIPTOR.SetSecurityDescriptorDacl(True,acl,False)
        denied=target/'不可新建'
        win32file.CreateDirectory(str(denied),sa)
        try:
            (denied/'probe').write_bytes(b'')
        except PermissionError:pass
        else:raise AssertionError('Missing permission fixture')
        click(5)
        enable_export()
        job=next(scratch.glob('STL2STEP_*/*.step'))
        original=job.read_bytes()
        print('Denied test:',target,flush=True)
        save_dialog(16,denied/'新文件.step',expect_failure=True)
        shot(h,'denied')
        assert not list(denied.iterdir()) and job.read_bytes()==original
        locked=win32file.CreateFile(str(job),wc.GENERIC_READ,0,None,wc.OPEN_EXISTING,0,None)
        try:
            save_dialog(16,target/'锁定时.step',expect_failure=True)
            shot(h,'locked')
            assert not list(target.glob('*.step')) and not list(target.glob('*.tmp'))
        finally:locked.Close()
        folder=target/('长目录'+'A'*max(1,222-len(str(target))))
        folder.mkdir()
        path=folder/'重试成功.step'
        assert len(str(path))<255 and len(str(folder/'STL2STEP_{00000000-0000-0000-0000-000000000000}.step.tmp'))>260
        save_dialog(16,path)
        assert path.read_bytes()==original and json.loads(path.with_suffix('.json').read_bytes())['step_published']
        assert not list(target.glob('*.tmp'))
        assert not list(folder.glob('*.tmp'))
        print('PASS: denied destination, busy candidate, long staging path, same-job retry',target)
        raise SystemExit(0)
    if opt.export_conflicts:
        import win32file
        click(5)
        enable_export()
        where=target/'中文 测试目录'
        where.mkdir()
        path=where/'已占用.stp'
        path.write_bytes(b'original')
        path.chmod(0o444)
        sibling=where/'已占用_2.json'
        sibling.write_bytes(b'old report')
        locked=win32file.CreateFile(str(path),wc.GENERIC_READ,0,None,wc.OPEN_EXISTING,0,None)
        try:
            print('Conflict test:',target,flush=True)
            save_dialog(16,path)
        finally:
            locked.Close()
            path.chmod(0o666)
        final=where/'已占用_3.stp'
        assert path.read_bytes()==b'original' and sibling.read_bytes()==b'old report'
        data=json.loads(final.with_suffix('.json').read_bytes())
        assert data['step_published'] and Path(data['output'])==final and final.is_file()
        assert final.read_bytes()==next(scratch.glob('STL2STEP_*/*.step')).read_bytes()
        assert not list(where.glob('*.tmp'))
        drop_file(h,second)
        wait(lambda:gui.IsWindowEnabled(ctrl(5)))
        click(5)
        enable_export()
        save_dialog(16,where/'无扩展名')
        output=where/'无扩展名.step'
        assert output.is_file() and Path(json.loads(output.with_suffix('.json').read_bytes())['output'])==output
        print('PASS: read-only locked STEP, JSON collision, paired automatic numbering, unchanged bytes, default extension',target)
        raise SystemExit(0)
    if opt.save_as:
        click(5)
        enable_export()
        save_dialog(16,cancel=True)
        assert not list(target.glob('*.step')) and gui.IsWindowEnabled(ctrl(16))
        where=target/'中文 自选目录'
        where.mkdir()
        path=where/'试样另存.stp'
        save_dialog(16,path)
        data=json.loads(path.with_suffix('.json').read_bytes())
        assert Path(data['output'])==path.resolve() and path.is_file() and data['step_published']
        assert not list(target.glob('*.step')) and not list(target.glob('*.json'))
        drop_file(h,second)
        wait(lambda:gui.IsWindowEnabled(ctrl(5)))
        click(5)
        enable_export()
        save_dialog(17,cancel=True)
        assert gui.IsWindowEnabled(ctrl(17))
        save_dialog(17)
        assert (where/(second.stem+'_rebuilt.step')).exists()
        print('PASS: cancel and retry, custom .stp, Chinese path and batch folder')
        raise SystemExit(0)
    if opt.review_export:
        kind=opt.review_export
        for i,button in enumerate([16,17]):
            if i:
                click(8)
                click(26)
            assert not gui.IsWindowEnabled(ctrl(16)) and not gui.IsWindowEnabled(ctrl(17))
            click(5)
            assert not gui.IsWindowEnabled(ctrl(16))
            if kind in ('repaired','remesh'):
                if kind=='repaired':
                    enable_export()
                else:
                    wait(lambda:gui.IsWindowEnabled(ctrl(16)),45)
                    wait(lambda:gui.IsWindowEnabled(ctrl(17)) and gui.IsWindowEnabled(ctrl(14)))
                    wait(lambda:gui.GetWindowText(ctrl(15))=='偏差未测量' and not gui.IsWindowEnabled(ctrl(15)))
                    assert gui.GetWindowText(canvas).startswith('STL') and not gui.IsWindowEnabled(ctrl(11))
                time.sleep(.2)
                shot(h,kind+str(i))
                assert len(list(target.glob('*.step')))==i
                click(button)
                rr=sorted(target.glob('*.json'),key=lambda f:f.stat().st_mtime_ns)
                assert len(rr)==i+1
                row=json.loads(rr[-1].read_bytes())
                assert row['topology_check']['status']=='passed' and row['step_published']
                if kind=='repaired':
                    assert row['topology_repair']=='space_curves_3d' and row['readback_preview']
                else:
                    assert row['exit_code']==2 and row['validation_status']=='warning' and row['readback_completed']
                    assert row['verification_mesh_status']==row['measurement_status']=='unavailable'
                    assert 'verification_mesh_unavailable' in row['review_reasons'] and 'over_tolerance' not in row
                    assert not row['export_pending'] and '_unmeasured_review' in row['output']
                assert Path(row['output']).exists()
            else:
                wait(lambda:gui.GetWindowText(ctrl(15))=='验证失败',45)
                wait(lambda:not gui.IsWindowEnabled(ctrl(5)))
                assert gui.IsWindowEnabled(ctrl(14))
                time.sleep(.25)
                shot(h,kind+str(i))
                for button_id in [16,17]:
                    assert not gui.IsWindowEnabled(ctrl(button_id))
                    gui.SendMessage(h,wc.WM_COMMAND,button_id,ctrl(button_id))
                assert not list(target.glob('*.step'))
                rr=sorted(target.glob('*.json'),key=lambda f:f.stat().st_mtime_ns)
                assert len(rr)==i+1
                row=json.loads(rr[-1].read_bytes())
                assert row['validation_status']=='failed' and not row['export_pending']
                assert row['verification_check']==kind and 'candidate' not in row
                assert '模型可能损坏或过于复杂' in row['diagnostic']['message_zh']
            assert not gui.IsWindowEnabled(ctrl(16)) and not gui.IsWindowEnabled(ctrl(17))
            assert ('quick_mode' in row)==bool(i)
        print('PASS: validation gate, regular single and quick batch, '+kind, target)
        raise SystemExit(0)
    if opt.quick:
        assert gui.SendMessage(ctrl(28),wc.BM_GETCHECK,0,0)
        assert not gui.SendMessage(ctrl(26),wc.BM_GETCHECK,0,0)
        assert gui.IsWindowVisible(ctrl(25)) and not gui.IsWindowVisible(ctrl(27))
        click(26)
        assert not gui.IsWindowVisible(ctrl(25)) and gui.IsWindowVisible(ctrl(27))
        assert '快速成型' in gui.GetWindowText(ctrl(5))
        for mode in ['open','planar_patch']:
            if mode=='planar_patch':
                click(8)
                click(27)
                click(28)
            click(5)
            assert not gui.IsWindowEnabled(ctrl(28))
            assert not gui.IsWindowEnabled(ctrl(26)) and not gui.IsWindowEnabled(ctrl(27))
            assert not gui.IsWindowEnabled(ctrl(16))
            enable_export()
            assert gui.IsWindowEnabled(ctrl(15))
            time.sleep(.22)
            shot(h,mode)
            click(16)
            report=max(target.glob('*quick_surface.json'),key=lambda p:p.stat().st_mtime_ns)
            d=json.loads(report.read_bytes())
            assert d['industrial_priority']==(mode=='open')
            assert d['quick_mode']==mode and d['step_published']
            assert d['result']['faces']==(5 if mode=='open' else 6)
            assert d['quick_summary']['patched_regions']==int(mode=='planar_patch')
            assert len(list(target.glob('*.step')))==(1 if mode=='open' else 2)
        click(26)
        assert gui.IsWindowVisible(ctrl(25)) and not gui.IsWindowVisible(ctrl(27))
        drop_file(h,second)
        wait(lambda:gui.GetWindowText(canvas).startswith('STL'))
        convert(second)
        normal=json.loads(next(target.glob('标准圆柱_rebuilt.json')).read_bytes())
        assert 'quick_mode' not in normal and normal['exit_code']==0
        print('PASS: quick toggle, open / patched STEP, export gate, separate names, normal mode restored')
        raise SystemExit(0)
    if opt.validation or opt.cancel:
        # Keep the first item selected while the second waits in the queue.
        drop_file(h,second)
        wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCOUNT,0,0)==2)
        drop_file(h,first)
        wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCURSEL,0,0)==0)
        assert not gui.IsWindowEnabled(ctrl(16)) and not gui.IsWindowEnabled(ctrl(17))
        click(5)
        wait(lambda:gui.GetWindowText(ctrl(16))=='回读验证中' and gui.GetWindowText(canvas).startswith('重建预览'),30)
        assert gui.IsWindowEnabled(ctrl(11)) and not gui.IsWindowEnabled(ctrl(14))
        assert not gui.IsWindowEnabled(ctrl(16)) and not gui.IsWindowEnabled(ctrl(17))
        assert not list(target.glob('*.step'))
        gui.SendMessage(h,wc.WM_COMMAND,16,0)
        assert not list(target.glob('*.step'))
        shot(h,'verifying')
        if opt.cancel:
            click(5)
            wait(lambda:gui.GetWindowText(canvas).startswith('STL'))
            assert not gui.IsWindowEnabled(ctrl(11)) and not gui.IsWindowEnabled(ctrl(16))
            assert not list(target.glob('*.step')) and not list(scratch.glob('STL2STEP_*'))
            assert '(2)' in gui.GetWindowText(ctrl(5))
            assert gui.SendMessage(ctrl(24),wc.WM_USER+8,0,0)==0
            assert not gui.IsWindowEnabled(ctrl(8))
            shot(h,'reset')
            click(5)
            print('PASS: cancellation during verification, scratch cleanup, zero progress, immediate restart')
        wait(lambda:not gui.IsWindowEnabled(ctrl(5)),120)
        wait(lambda:gui.IsWindowEnabled(ctrl(16)) and '(2)' in gui.GetWindowText(ctrl(17)))
        wait(lambda:gui.GetWindowText(canvas).startswith('STEP'))
        assert not list(target.glob('*.step')) and not list(target.glob('*.json'))
        shot(h,'faceted-warning')
        # Existing step and report names must never be reused, even separately.
        oldstep=target/(second.stem+'_rebuilt.step')
        oldjson=target/(second.stem+'_rebuilt_2.json')
        oldstep.write_bytes(b'previous step')
        oldjson.write_bytes(b'previous json')
        click(17)
        assert not gui.IsWindowEnabled(ctrl(17))
        assert oldstep.read_bytes()==b'previous step' and oldjson.read_bytes()==b'previous json'
        report=target/(second.stem+'_rebuilt_3.json')
        data2=json.loads(report.read_bytes())
        assert data2['step_published'] and data2['validation_status']=='passed'
        assert Path(data2['output'])==report.with_suffix('.step').resolve()
        assert len(list(target.glob('*.step')))==3
        data=json.loads(next(target.glob('*_surface.json')).read_bytes())
        assert data['step_published'] and data['readback_completed']
        assert 'no_face_reduction' in data['surface_quality_warning']['reasons']
        assert 'surface_quality_warning' in data['review_reasons'] and data['topology_check']['status']=='passed'
        assert data['input_status']=='non_manifold_input' and 'candidate' not in data
        print('PASS: live draft, export blocked before readback, faceted warning export, batch collision handling',target)
        raise SystemExit(0)
    if opt.targets:
        def field(i):return gui.GetWindowText(ctrl(i))
        assert (field(21),field(29))==('0.02','0.10')
        gui.SetWindowPos(h,0,-5000,-5000,500,400,wc.SWP_NOACTIVATE|wc.SWP_NOZORDER)
        shot(h,'compact')
        for i,v in [(21,'0.025'),(29,'0.10')]:gui.SendMessage(ctrl(i),wc.WM_SETTEXT,0,v)
        baseline=convert(first)
        assert '超差' in field(15)
        copy=target/'宽松目标.stl'
        shutil.copy2(first,copy)
        drop_file(h,copy)
        wait(lambda:gui.IsWindowEnabled(ctrl(5)))
        gui.SendMessage(ctrl(29),wc.WM_SETTEXT,0,'0.18')
        click(5)
        assert not gui.IsWindowEnabled(ctrl(29))
        click(5)
        assert gui.IsWindowEnabled(ctrl(29)) and '(1)' in field(5)
        assert gui.SendMessage(ctrl(24),wc.WM_USER+8,0,0)==0
        assert baseline.exists() and not gui.IsWindowEnabled(ctrl(16))
        modified=convert(copy)
        assert '达标' in field(15)
        data=json.loads(modified.with_suffix('.json').read_bytes())
        assert data['tolerance_mm']==.025 and data['curve_tolerance_mm']==.18
        assert data['deviation_markers']['curve_target_mm']==.18
        assert baseline.read_bytes().split(b'DATA;')[1]==modified.read_bytes().split(b'DATA;')[1]
        click(3)
        time.sleep(.2)
        shot(h,'empty')
        print('PASS: independent targets, changed markers, identical STEP DATA, compact layout',target)
        raise SystemExit(0)
    if opt.markers:
        import numpy as np
        def red_pixels(im):
            a=np.array(im.convert('RGB')).astype(int)
            return ((a[:,:,0]>155)&(a[:,:,1]<80)&(a[:,:,2]<90)).sum()
        result=convert(first)
        original_time=result.stat().st_mtime_ns
        time.sleep(.18)
        before=shot(h,'before')
        assert '超差' in gui.GetWindowText(ctrl(15)) and '+0.034' in gui.GetWindowText(ctrl(15))
        click(10)
        wait(lambda:gui.GetWindowText(canvas).startswith('STL'))
        click(15)
        wait(lambda:gui.GetWindowText(canvas).startswith('STEP'))
        # The caption changes before the newly selected mesh has painted.
        # Synchronize against the actual frame, including on a busy desktop.
        def marked_frame():
            im=shot(h,'markers')
            return im if red_pixels(im)>red_pixels(before)+20 else None
        marked=wait(marked_frame,5)
        assert red_pixels(marked)>red_pixels(before)+20
        x,y,w,ht=gui.GetClientRect(canvas)
        def tap(x,y):
            gui.SendMessage(canvas,wc.WM_LBUTTONDOWN,wc.MK_LBUTTON,win32api.MAKELONG(x,y))
            gui.SendMessage(canvas,wc.WM_LBUTTONUP,0,win32api.MAKELONG(x,y))
            time.sleep(.2)
        tap(w-39,ht-23)
        selected=shot(h,'next')
        assert selected.tobytes()!=marked.tobytes()
        tap(42,ht-23)
        gui.SendMessage(canvas,wc.WM_LBUTTONDOWN,wc.MK_LBUTTON,win32api.MAKELONG(50,80))
        gui.SendMessage(canvas,wc.WM_MOUSEMOVE,wc.MK_LBUTTON,win32api.MAKELONG(190,120))
        gui.SendMessage(canvas,wc.WM_LBUTTONUP,0,win32api.MAKELONG(190,120))
        time.sleep(.25)
        rotated=shot(h,'turned')
        assert red_pixels(rotated)>red_pixels(before)+20
        click(15)
        time.sleep(.15)
        assert red_pixels(shot(h,'hidden'))<=red_pixels(before)+3
        click(15)
        drop_file(h,second)
        wait(lambda:gui.GetWindowText(canvas).startswith('STL'))
        assert not gui.IsWindowEnabled(ctrl(15))
        convert(second)
        assert '达标' in gui.GetWindowText(ctrl(15)) and not gui.IsWindowEnabled(ctrl(15))
        assert result.stat().st_mtime_ns==original_time
        drop_file(h,first)
        wait(lambda:gui.IsWindowEnabled(ctrl(15)))
        assert '超差' in gui.GetWindowText(ctrl(15))
        print('PASS: STEP overlay, next, previous, rotation, hide, selection isolation, no requeue')
        raise SystemExit(0)
    if opt.topology:
        time.sleep(.25)
        shot(h,'warning')
        drop_file(h,second)
        wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCOUNT,0,0)==2)
        click(5)
        enable_export()
        assert '(2)' in gui.GetWindowText(ctrl(17)) and not list(target.glob('*.step'))
        click(17)
        wait(lambda:len(list(target.glob('*.step')))==2 and not gui.IsWindowEnabled(ctrl(5)),60)
        report=list(target.glob('*_surface.json'))[0]
        data=json.loads(report.read_bytes())
        assert data['step_published'] and data['exit_code']==2 and len(data['input_warnings'])==2
        drop_file(h,first)
        wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCURSEL,0,0)==0)
        wait(lambda:gui.GetWindowText(canvas).startswith('STEP'))
        time.sleep(.3)
        shot(h,'topology')
        print('PASS: warning only, no dialog, STEP readback and next file completed')
        raise SystemExit(0)
    if opt.keep_surfaces:
        click(25)
        assert gui.SendMessage(ctrl(25),wc.BM_GETCHECK,0,0)==1
        click(5)
        wait(lambda:gui.GetWindowText(canvas).startswith('STEP'),45)
        enable_export()
        click(16)
        record=wait(lambda:list(target.glob('*_review_surface.json')))
        data=json.loads(record[0].read_bytes())
        assert data['surface_recovery']['omitted_faces']==2 and data['exit_code']==2
        assert gui.IsWindowEnabled(ctrl(14)) and not gui.IsWindowEnabled(ctrl(5))
        time.sleep(.3)
        shot(h,'retained')
        print('PASS: opt-in, partial STEP, excluded face count, report, preview')
        raise SystemExit(0)
    if opt.failed_queue:
        drop_file(canvas,second)
        wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCOUNT,0,0)==2)
        click(5)
        af=first.with_name(first.stem+'_rebuilt.json')
        bf=second.with_name(second.stem+'_rebuilt.json')
        enable_export()
        click(16)
        wait(lambda:af.exists() and bf.exists() and not gui.IsWindowEnabled(ctrl(5)),60)
        bad=json.loads(af.read_bytes());good=json.loads(bf.read_bytes())
        assert bad['diagnostic']['code']=='surface_rejected' and not bad['step_published']
        assert good['step_published'] and len(list(target.glob('*.step')))==1
        drop_file(h,first)
        wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCURSEL,0,0)==0)
        wait(lambda:gui.GetWindowText(canvas).startswith('STL'))
        assert gui.IsWindowEnabled(ctrl(14)) and not gui.IsWindowEnabled(ctrl(5))
        time.sleep(.25)
        shot(h,'diagnostic')
        print('PASS: failed item retained, next item succeeded, report available, no requeue')
        raise SystemExit(0)
    if opt.preview_only:
        def check_preview():
            title=gui.GetWindowText(canvas)
            assert title.startswith('STL')
            tick=time.perf_counter()
            gui.SendMessage(canvas,wc.WM_LBUTTONDOWN,wc.MK_LBUTTON,win32api.MAKELONG(100,90))
            for i in range(10):
                gui.SendMessage(canvas,wc.WM_MOUSEMOVE,wc.MK_LBUTTON,win32api.MAKELONG(110+10*i,100+i*3))
                gui.RedrawWindow(canvas,None,None,wc.RDW_INVALIDATE|wc.RDW_UPDATENOW)
            gui.SendMessage(canvas,wc.WM_LBUTTONUP,0,win32api.MAKELONG(200,130))
            return round((time.perf_counter()-tick)*100,2)
        init=round(time.perf_counter()-start,3)
        a=check_preview()
        tick=time.perf_counter();drop_file(canvas,second)
        wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCOUNT,0,0)==2)
        wait(lambda:gui.GetWindowText(canvas).startswith('STL'),30)
        next_load=round(time.perf_counter()-tick,3)
        b=check_preview()
        drop_file(h,first)
        wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCURSEL,0,0)==0)
        wait(lambda:gui.GetWindowText(canvas).startswith('STL'),30)
        assert gui.SendMessage(ctrl(20),wc.LB_GETCOUNT,0,0)==2
        click(3)
        assert not gui.IsWindowEnabled(ctrl(5))
        print(json.dumps(dict(files=[first.name,second.name],startup_and_first_s=init,second_s=next_load,rotation_ms_per_refresh=[a,b],duplicate_and_clear=True,converted=False)))
        raise SystemExit(0)
    time.sleep(.25)
    l,t,r,b=gui.GetWindowRect(canvas)
    assert r-l>200 and b-t>100,'Preview did not receive a usable client rectangle'
    initial=shot(h,'input')
    def point(x,y):return win32api.MAKELONG(x,y)
    gui.SendMessage(canvas,wc.WM_LBUTTONDOWN,wc.MK_LBUTTON,point(90,90))
    gui.SendMessage(canvas,wc.WM_MOUSEMOVE,wc.MK_LBUTTON,point(210,170))
    gui.SendMessage(canvas,wc.WM_LBUTTONUP,0,point(210,170))
    time.sleep(.3)
    rotated=shot(h,'rotate')
    outer=gui.GetWindowRect(h)
    crop=(l-outer[0],t-outer[1],r-outer[0],b-outer[1])
    assert initial.crop(crop).tobytes()!=rotated.crop(crop).tobytes(),'No preview change after rotation'
    click(13)
    result=convert(first)
    timestamp=result.stat().st_mtime_ns
    time.sleep(.3)
    shot(h,'output')
    print('window snapshot',target/'output.png',flush=True)
    click(10);wait(lambda:gui.GetWindowText(canvas).startswith('STL'))
    click(11);wait(lambda:gui.GetWindowText(canvas).startswith('STEP'))
    drop_file(canvas,second)
    wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCOUNT,0,0)==2)
    wait(lambda:gui.GetWindowText(canvas).startswith('STL'))
    assert '(1)' in gui.GetWindowText(ctrl(5))
    convert(second)
    assert result.stat().st_mtime_ns==timestamp
    assert len(list(target.glob('*.step')))==2,'Completed jobs were submitted again'
    shot(h,'second')
    if opt.large_preview:
        # Re-select and immediately remove during a multi-MiB snapshot read.
        for _ in range(4):
            drop_file(h,first)
            wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCURSEL,0,0)==0)
            drop_file(h,second)
            wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCURSEL,0,0)==1)
        gui.SendMessage(ctrl(20),wc.LB_SETCURSEL,0,0)
        gui.SendMessage(h,wc.WM_COMMAND,win32api.MAKELONG(20,wc.LBN_SELCHANGE),ctrl(20))
    else:
        drop_file(h,first)
        wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCURSEL,0,0)==0)
        wait(lambda:gui.GetWindowText(canvas).startswith('STEP'),60)
    assert not gui.IsWindowEnabled(ctrl(5)),'Duplicate should only select existing job'
    click(8)
    assert gui.IsWindowEnabled(ctrl(5)) and '(1)' in gui.GetWindowText(ctrl(5))
    click(3)
    assert gui.SendMessage(ctrl(20),wc.LB_GETCOUNT,0,0)==0
    assert result.exists() and not gui.IsWindowEnabled(ctrl(5))
    add_file(second)
    wait(lambda:gui.SendMessage(ctrl(20),wc.LB_GETCOUNT,0,0)==1)
    print('PASS: preview, rotation, STEP, drop on preview/main window, pending-only batch, duplicate, requeue, clear, file picker')
finally:
    # Never address a window that was not created by this process tree.
    for modal in [window('#32770',pids)]:
        if modal:gui.PostMessage(modal,wc.WM_CLOSE,0,0)
    if gui.IsWindow(h) and win32process.GetWindowThreadProcessId(h)[1] in pids:gui.PostMessage(h,wc.WM_CLOSE,0,0)
    # On a test assertion, discard only this test's unexported files.
    end=time.monotonic()+6
    while app.poll() is None and time.monotonic()<end:
        prompt=window('#32770',pids)
        if prompt and gui.GetWindowText(prompt)=='放弃未导出的结果？':
            gui.PostMessage(gui.GetDlgItem(prompt,wc.IDYES),wc.BM_CLICK,0,0)
        time.sleep(.05)
    app.wait(timeout=35)
    assert not list(scratch.glob('STL2STEP_*')),'temporary job leaked'
    if opt.large_preview:print('PASS: large preview clean shutdown and requeue during load')
