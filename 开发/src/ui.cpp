#define NOMINMAX
#include <windows.h>
#include <windowsx.h>
#include <commctrl.h>
#include <commdlg.h>
#include <shlobj.h>
#include <shobjidl.h>
#include <shellapi.h>
#include <condition_variable>
#include <mutex>
#include <thread>
#include "core.hpp"
#include "diagnostics.hpp"
#include "snapshot.hpp"
#include <BRep_Tool.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopExp_Explorer.hxx>
#include <Poly_Triangulation.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>

namespace {
constexpr auto Ink=RGB(36,35,32),Teal=Ink,Bg=RGB(242,240,235),Mute=RGB(103,99,91),White=RGB(252,251,248);
constexpr auto Pale=RGB(232,229,221),Soft=RGB(207,204,196),Orange=RGB(153,76,12),Red=RGB(162,53,31);
HWND wnd,listbox,edit,curveEdit,unit,check,keep,quick,patch,industrial,bar,buttons[18]{};
HBRUSH bg,white;HFONT font,title,bold,small;double dpi=1;
int px(int x){return int(x*dpi+.5);}
RECT box(int x,int y,int w,int h){return {px(x),px(y),px(x+w),px(y+h)};}
HFONT type(int h,int weight){return CreateFontW(-px(h),0,0,0,weight,0,0,0,DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0,L"Microsoft YaHei UI");}
void label(HDC dc,HFONT ft,const wstring&s,RECT r,COLORREF c,UINT align=DT_LEFT){
 SetBkMode(dc,TRANSPARENT);SetTextColor(dc,c);auto old=SelectObject(dc,ft);
 DrawTextW(dc,s.c_str(),-1,&r,align|DT_SINGLELINE|DT_VCENTER|DT_END_ELLIPSIS|DT_NOPREFIX);SelectObject(dc,old);
}
void card(HDC dc,RECT r,COLORREF c,int radius=10){
 if(!radius){auto prev=SetDCBrushColor(dc,c);FillRect(dc,&r,(HBRUSH)GetStockObject(DC_BRUSH));SetDCBrushColor(dc,prev);return;}
 auto b=CreateSolidBrush(c);auto old=SelectObject(dc,b);auto pen=SelectObject(dc,GetStockObject(NULL_PEN));
 RoundRect(dc,r.left,r.top,r.right,r.bottom,px(radius),px(radius));SelectObject(dc,old);SelectObject(dc,pen);DeleteObject(b);
}
#include "preview.inc"

enum State{Pending,Converting,Verifying,Ready,Review,Surface,ValidationFailed,Failed};
struct Item {
 fs::path input,output,report,job,candidate,preview;
 // 'output' belongs to the user. Everything inside 'job' belongs to this attempt.
 bool validated()const{return (state==Ready||state==Review||state==Surface)&&!candidate.empty();}
 bool exportable()const{return validated()&&output.empty();}
 State state=Pending;
 double scale=1;
 wstring quality,notice,failedAt,topology;
 bool quickMode=false,unmeasured=false,meshUnavailable=false;
 vector<viewer::Marker> marks;
 int helixFaces=0;
 double target=0,curveTarget=curvedTarget,maximum=0,excess=0;int overSamples=0;
};
vector<Item> items;
int selected=-1;
vector<int> batch;
size_t cursor=0;
bool running=false;
HANDLE proc=nullptr;
int good=0,warned=0,fail=0,rejected=0;ULONGLONG started=0;
wstring tolerance,curveTolerance,feedback,msg=L"就绪";
fs::path folder,tmp,engine;
int W=1072,H=720;
constexpr int minimumWidth=996,minimumHeight=636,split=320;
wstring fromUtf8(const string&value){return fs::path(u8string(value.begin(),value.end())).wstring();}
bool hasSelection(){return selected>=0&&selected<int(items.size());}
bool hasOutput(){return hasSelection()&&items[selected].validated();}
bool hasPreview(){
 return hasSelection()&&(!items[selected].preview.empty()||(hasOutput()&&!items[selected].meshUnavailable));
}
int exportCount(){return count_if(items.begin(),items.end(),[](const Item&i){return i.exportable();});}
int pendingCount(){return count_if(items.begin(),items.end(),[](const Item&i){return i.state==Pending;});}
double scale(){return SendMessage(unit,CB_GETCURSEL,0,0)==1?25.4:1.;}
void view(bool step,bool change){
 if(!hasSelection()){viewer::show({},false,1.,true);return;}
 auto&i=items[selected];if(!hasPreview())step=false;
 auto display=!i.preview.empty()?i.preview:!i.output.empty()?i.output:i.candidate;
 viewer::quality=step?i.quality:L"";
 viewer::show(step?display:i.input,step,i.state==Pending?scale():i.scale,change);
}
HWND child(const wchar_t*cls,const wchar_t*t,DWORD style,int id){
 auto a=CreateWindowExW(0,cls,t,WS_CHILD|WS_VISIBLE|WS_TABSTOP|style,0,0,0,0,wnd,(HMENU)(INT_PTR)id,GetModuleHandleW(nullptr),nullptr);
 SendMessage(a,WM_SETFONT,(WPARAM)font,TRUE);return a;
}
void button(int i,const wchar_t*text){buttons[i]=child(L"BUTTON",text,BS_OWNERDRAW,i);}
void rect(HWND ctl,int x,int y,int w,int h){
 auto r=box(x,y,w,h);MoveWindow(ctl,r.left,r.top,r.right-r.left,r.bottom-r.top,TRUE);
}
void layout(){
 if(!viewer::canvas)return;
 int p=H-400;
 rect(buttons[1],18,51,103,32);rect(buttons[2],128,51,109,32);rect(buttons[3],244,51,58,32);
 rect(listbox,18,94,284,p-150);
 rect(buttons[8],18,p-46,137,32);rect(buttons[9],163,p-46,139,32);
 rect(buttons[15],141,p+10,161,30);
 rect(unit,146,p+51,156,150);
 rect(edit,146,p+90,113,24);rect(curveEdit,146,p+128,113,24);
 rect(check,18,p+173,284,34);rect(industrial,18,p+209,284,34);
 rect(quick,18,p+245,284,34);rect(keep,18,p+281,284,34);rect(patch,18,p+281,284,34);
 rect(buttons[10],split+18,13,98,33);rect(buttons[11],split+116,13,100,33);
 rect(buttons[12],W-284,13,101,33);rect(buttons[13],W-176,13,62,33);rect(buttons[14],W-107,13,89,33);
 rect(viewer::canvas,split+1,59,W-split-1,H-194);
 rect(buttons[4],W-273,H-123,88,31);rect(buttons[6],W-178,H-123,57,31);rect(buttons[7],W-114,H-123,96,31);
 rect(buttons[17],W-452,H-62,135,44);rect(buttons[16],W-309,H-62,124,44);
 rect(buttons[5],W-177,H-62,159,44);rect(bar,18,H-21,W-494,5);
 InvalidateRect(wnd,nullptr,FALSE);
}
bool quickEnabled(){return SendMessage(quick,BM_GETCHECK,0,0)==BST_CHECKED;}
void sync(){
 bool fast=quickEnabled();
 ShowWindow(keep,fast?SW_HIDE:SW_SHOWNA);
 ShowWindow(patch,fast?SW_SHOWNA:SW_HIDE);
 int pending=pendingCount();
 EnableWindow(buttons[5],running||pending>0);
 wstring act=running?L"取消本轮":pending?L"开始转换  ("+to_wstring(pending)+L")":L"开始转换";
 if(fast&&!running&&pending)act=L"快速成型  ("+to_wstring(pending)+L")";
 SetWindowTextW(buttons[5],act.c_str());
 EnableWindow(buttons[3],!running&&!items.empty());
 EnableWindow(buttons[8],!running&&hasSelection()&&items[selected].state!=Pending);
 EnableWindow(buttons[9],!running&&hasSelection());
 EnableWindow(buttons[7],hasSelection());
 EnableWindow(buttons[14],hasSelection()&&!items[selected].report.empty()&&items[selected].state!=Converting&&items[selected].state!=Verifying);
 bool current=hasSelection()&&items[selected].exportable();
 int count=exportCount();
 EnableWindow(buttons[16],current);EnableWindow(buttons[17],count>0);
 SetWindowTextW(buttons[16],hasSelection()&&!items[selected].output.empty()?L"已导出":
   hasSelection()&&items[selected].state==Verifying?L"回读验证中":L"导出 STEP");
 SetWindowTextW(buttons[17],count?(L"全部导出  ("+to_wstring(count)+L")").c_str():L"全部导出");
 SetWindowTextW(buttons[11],hasOutput()&&!items[selected].meshUnavailable?L"结果 STEP":L"重建预览");
 bool enable=hasOutput()&&!items[selected].marks.empty();
 wstring indicator=hasSelection()&&items[selected].state==ValidationFailed?L"验证失败":
   hasSelection()&&items[selected].state==Verifying?L"验证中":L"偏差检测";
 if(hasOutput()){
  auto&i=items[selected];
  if(enable){
   wchar_t peak[40];swprintf(peak,size(peak),L"%.3g",i.excess);
   indicator=viewer::hasMarks()?L"隐藏超差标记":L"超差 "+to_wstring(i.marks.size())+L" 点  +"+peak;
  }
  else if(i.unmeasured)indicator=L"偏差未测量";
  else indicator=i.quickMode?L"采样达标 · 需复核":L"偏差达标";
 }
 SetWindowTextW(buttons[15],indicator.c_str());
 EnableWindow(buttons[15],enable);InvalidateRect(buttons[15],nullptr,FALSE);
 EnableWindow(buttons[10],hasSelection());EnableWindow(buttons[11],hasPreview());
 EnableWindow(buttons[12],hasSelection());EnableWindow(buttons[13],hasSelection());
 SetWindowTextW(buttons[12],viewer::showingStep?L"面分界线":L"三角网格");
 for(auto h:{buttons[10],buttons[11],buttons[12]})InvalidateRect(h,nullptr,FALSE);
 for(auto h:{buttons[4],buttons[6],edit,curveEdit,unit,check,keep,quick,patch,industrial})EnableWindow(h,!running);
 InvalidateRect(wnd,nullptr,FALSE);InvalidateRect(listbox,nullptr,FALSE);
}
void updateList(){
 SendMessage(listbox,WM_SETREDRAW,FALSE,0);
 SendMessage(listbox,LB_RESETCONTENT,0,0);
 for(auto&i:items)SendMessageW(listbox,LB_ADDSTRING,0,(LPARAM)i.input.filename().c_str());
 SendMessage(listbox,LB_SETCURSEL,selected,0);
 SendMessage(listbox,WM_SETREDRAW,TRUE,0);sync();
}
void selectItem(int index){
 if(index<0||index>=int(items.size()))return;
 feedback.clear();selected=index;view(hasPreview(),true);sync();
}
void enqueue(const vector<fs::path>&paths){
 if(paths.empty())return;
 feedback.clear();
 size_t old=items.size();int duplicate=-1;
 auto add=[&](fs::path p){
  error_code ec;
  if(_wcsicmp(p.extension().c_str(),L".stl")||!fs::is_regular_file(p,ec))return;
  auto ab=fs::absolute(p,ec);if(!ec)p=ab.lexically_normal();
  for(size_t i=0;i<items.size();i++)if(!_wcsicmp(items[i].input.c_str(),p.c_str())){
   duplicate=int(i);return;
  }
  items.push_back({p});
 };
 for(auto&p:paths){
  error_code ec;
  if(fs::is_directory(p,ec)){
   vector<fs::path> found;
   for(fs::directory_iterator it(p,ec),end;it!=end&&!ec;it.increment(ec))if(it->is_regular_file(ec))found.push_back(it->path());
   sort(found.begin(),found.end());for(auto&f:found)add(f);
  }else add(p);
 }
 // Retain completed jobs for inspection. A duplicate drop only focuses the
 // existing entry, including for failed jobs.
 if(items.size()>old){
  selected=int(old);
  if(!running){
   msg=L"已添加 "+to_wstring(items.size()-old)+L" 个文件";
   SendMessage(bar,PBM_SETPOS,0,0);
  }
 }else if(duplicate>=0){
  selected=duplicate;
  if(!running)msg=items[selected].state==Pending?L"此文件已在待处理队列":L"已保留原有结果。如需再次转换，请点「重新排队」";
 }else if(!running)msg=L"未找到 STL 文件";
 updateList();view(hasPreview(),true);sync();
}
fs::path choose(){
 BROWSEINFOW bi{};bi.hwndOwner=wnd;bi.lpszTitle=L"选择文件夹";bi.ulFlags=BIF_NEWDIALOGSTYLE|BIF_RETURNONLYFSDIRS;
 auto id=SHBrowseForFolderW(&bi);wchar_t path[MAX_PATH]{};
 if(id){SHGetPathFromIDListW(id,path);CoTaskMemFree(id);}return path;
}
void openLocation(){
 if(!hasSelection())return;
 auto&i=items[selected];auto p=i.output.empty()?(folder.empty()?i.input.parent_path():folder):i.output.parent_path();
 if(!i.output.empty()){
  auto pidl=ILCreateFromPathW(i.output.c_str());if(pidl){auto ok=SHOpenFolderAndSelectItems(pidl,0,nullptr,0);ILFree(pidl);if(SUCCEEDED(ok))return;}
 }
 ShellExecuteW(wnd,L"open",p.c_str(),nullptr,nullptr,SW_SHOW);
}
void clearProgress(){error_code ec;if(!tmp.empty())fs::remove(tmp,ec);}
bool regular(const fs::path&p){error_code ec;return !p.empty()&&fs::is_regular_file(p,ec);}
fs::path makeJob(){
 GUID guid{};if(FAILED(CoCreateGuid(&guid)))return {};
 wchar_t id[48];StringFromGUID2(guid,id,size(id));
 error_code ec;auto temp=fs::temp_directory_path(ec);if(ec)return {};
 auto dir=temp/(wstring(L"STL2STEP_")+id);
 return fs::create_directory(dir,ec)?dir:fs::path{};
}
// Windows may deny removal while the preview thread is still reading.
// Keep the unique, internally-created directory until that handle closes.
set<fs::path> pendingCleanup;
bool cleanJob(const fs::path&job){
 if(job.empty())return true;
 error_code ec;
 for(fs::directory_iterator it(job,ec),end;!ec&&it!=end;it.increment(ec)){
  auto p=it->path();auto name=p.filename().wstring();
  if(name==L"job.json"||name==L"job.json.tmp"||name==L"checked.view"||name==L"draft.view"||
     ((name.starts_with(L"model")||name.starts_with(L"draft.")||name.starts_with(L"checked."))&&
     (p.extension()==L".tmp"||p.extension()==L".step"))){
    error_code ignored;fs::remove(p,ignored);
  }
 }
 fs::remove(job,ec);return !ec;
}
void retryCleanup(){
 for(auto it=pendingCleanup.begin();it!=pendingCleanup.end();){
  if(cleanJob(*it))it=pendingCleanup.erase(it);
  else ++it;
 }
}
void discard(const Item&i){
 if(!cleanJob(i.job)){
  pendingCleanup.insert(i.job);
  SetTimer(wnd,2,650,nullptr);
 }
}
bool mayDiscard(int n){
 if(!n)return true;
 auto prompt=L"还有 "+to_wstring(n)+L" 个结果尚未导出。继续将丢弃这些暂存结果。";
 return MessageBoxW(wnd,prompt.c_str(),L"放弃未导出的结果？",MB_YESNO|MB_DEFBUTTON2|MB_ICONWARNING)==IDYES;
}
// Both the completed worker and the export action must accept the same
// report. A warning is exportable only with an explicitly labelled file.
bool reviewable(const J&data,bool quickMode){
 if(!data.at("step_written").get<bool>()||!data.at("readback_completed").get<bool>()||
    data.at("verification_check")!="complete"||data.at("result").at("faces").get<int>()<=0||
    !data.at("export_pending").get<bool>()||data.at("step_published").get<bool>())return false;
 const auto&top=data.at("topology_check");
 if(top.at("status")!="passed"||!top.at("issues").empty()||
    top.at("faces_before")!=top.at("faces_after")||top.at("faces_after")!=data.at("result").at("faces")||
    top.at("solids_before")!=top.at("solids_after"))return false;
 const bool noMesh=data.at("verification_mesh_status")=="unavailable";
 if(noMesh){
  if(data.at("verification_triangles")!=0||data.at("validation_status")!="warning")return false;
 }else if(data.at("verification_mesh_status")!="complete"||data.at("verification_triangles").get<int>()<=0)return false;
 string name=data.at("candidate").get<string>();
 if(data.at("validation_status")=="warning"){
  if(data.at("exit_code")!=2||!data.at("verification_warnings").is_array()||
     data.at("verification_warnings").empty())return false;
  if(data.at("quality")!="unmeasured_review"||data.at("measurement_status")!="unavailable")return false;
  for(const auto&w:data.at("verification_warnings")){
   if(w.at("check")!=(noMesh?"remesh":"deviation")||
      w.at("reason")!=(noMesh?"verification_mesh_unavailable":"deviation_unavailable"))return false;
  }
  string suffix="_unmeasured_review.step";
  if(!name.ends_with(suffix))return false;
  name.resize(name.size()-suffix.size());name+=".step";
 }else if(data.at("validation_status")!="passed"||data.contains("verification_warnings"))return false;
 return quickMode?(name=="model_quick.step"||name=="model_quick_surface.step"):
        (name=="model.step"||name=="model_surface.step"||name=="model_review_surface.step");
}
// Both dialogs return an absolute filesystem path. A cancellation never
// touches the validated candidate, so the same job can be saved later.
fs::path exportDialog(bool all,const fs::path&initial,const wstring&suggested,bool&withReport){
 IFileDialog* dialog=nullptr;
 // Use the shell as a path picker only. FileSaveDialog can reject an
 // existing read-only item even with NOTESTFILECREATE. The actual output
 // is always new; no existing file is opened for writing.
 HRESULT hr=CoCreateInstance(CLSID_FileOpenDialog,nullptr,
                              CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&dialog));
 if(FAILED(hr)){feedback=L"无法打开系统保存窗口，请重试";return {};}
 FILEOPENDIALOGOPTIONS opts=0;
 hr=dialog->GetOptions(&opts);
 if(SUCCEEDED(hr)){
  opts|=FOS_FORCEFILESYSTEM|FOS_PATHMUSTEXIST|FOS_NOCHANGEDIR|FOS_DONTADDTORECENT|FOS_NODEREFERENCELINKS;
  if(all)opts|=FOS_PICKFOLDERS;
  else{
   // The dialog returns a proposed name. The publisher never writes to
   // an existing file, even when it is locked or marked read-only.
   opts|=FOS_NOTESTFILECREATE|FOS_NOVALIDATE;
   opts&=~(FOS_FILEMUSTEXIST|FOS_CREATEPROMPT|FOS_OVERWRITEPROMPT|FOS_NOREADONLYRETURN);
  }
  hr=dialog->SetOptions(opts);
 }
 if(SUCCEEDED(hr)){
  IShellItem* where=nullptr;
  if(SUCCEEDED(SHCreateItemFromParsingName(initial.c_str(),nullptr,IID_PPV_ARGS(&where)))){
   dialog->SetFolder(where);where->Release();
  }
  dialog->SetTitle(all?L"选择批量导出位置":L"导出 STEP（重名自动编号）");
  dialog->SetOkButtonLabel(all?L"选择文件夹":L"保存");
  if(!all){
   COMDLG_FILTERSPEC spec={L"STEP 模型 (*.step, *.stp)",L"*.step;*.stp"};
   dialog->SetFileTypes(1,&spec);dialog->SetDefaultExtension(L"step");
   dialog->SetFileName(suggested.c_str());
  }
  IFileDialogCustomize* custom=nullptr;
  constexpr DWORD reportId=4101;
  if(SUCCEEDED(dialog->QueryInterface(IID_PPV_ARGS(&custom))))
   custom->AddCheckButton(reportId,L"同时导出 JSON 报告",FALSE);
  hr=dialog->Show(wnd);
  if(custom){
   BOOL checked=FALSE;
   if(SUCCEEDED(hr)&&SUCCEEDED(custom->GetCheckButtonState(reportId,&checked)))withReport=checked!=FALSE;
   custom->Release();
  }
 }
 fs::path selection;
 if(SUCCEEDED(hr)){
  IShellItem* item=nullptr;
  hr=dialog->GetResult(&item);
  if(SUCCEEDED(hr)){
   PWSTR value=nullptr;hr=item->GetDisplayName(SIGDN_FILESYSPATH,&value);
   if(SUCCEEDED(hr)){selection=value;CoTaskMemFree(value);}
   item->Release();
  }
 }
 dialog->Release();
 if(selection.empty())feedback=hr==HRESULT_FROM_WIN32(ERROR_CANCELLED)?L"已取消导出，结果仍可保存":L"未能选择保存位置，请重试";
 else if(!all){
  // NOVALIDATE avoids the shell probing the old file. Validate the new
  // leaf explicitly, including device aliases and NTFS alternate streams.
  auto leaf=selection.filename().wstring();
  auto base=leaf.substr(0,leaf.find(L'.'));
  while(!base.empty()&&base.back()==L' ')base.pop_back();
  CharUpperBuffW(base.data(),DWORD(base.size()));
  bool device=base==L"CON"||base==L"PRN"||base==L"AUX"||base==L"NUL"||
              base==L"CONIN$"||base==L"CONOUT$"||
              (base.size()==4&&(base.starts_with(L"COM")||base.starts_with(L"LPT"))&&
              wcschr(L"0123456789¹²³",base.back()));
  if(!selection.is_absolute()||selection.native().starts_with(L"\\\\.\\")||device||leaf.empty()||
     leaf.back()==L'.'||leaf.back()==L' '||leaf.find_first_of(L"<>:\"/\\|?*")!=wstring::npos||
     any_of(leaf.begin(),leaf.end(),[](wchar_t c){return c<32;})){
   feedback=L"文件名无效，请换一个名称后再导出";return {};
  }
  if(selection.extension().empty())selection+=L".step";
  if(_wcsicmp(selection.extension().c_str(),L".step")&&_wcsicmp(selection.extension().c_str(),L".stp")){
   feedback=L"请使用 .step 或 .stp 扩展名";return {};
  }
 }
 return selection;
}
// Keep shell paths and the JSON human-readable. Only the Win32 file
// operations need extended absolute paths for a long staging filename.
fs::path ioPath(const fs::path&p){
 auto name=p.wstring();
 if(name.size()<MAX_PATH-1||name.starts_with(L"\\\\?\\")||!p.is_absolute())return p;
 return name.starts_with(L"\\\\")?L"\\\\?\\UNC\\"+name.substr(2):L"\\\\?\\"+name;
}
bool conflict(DWORD code){return code==ERROR_FILE_EXISTS||code==ERROR_ALREADY_EXISTS;}
bool busy(DWORD code){return code==ERROR_LOCK_VIOLATION||code==ERROR_SHARING_VIOLATION;}
struct ExportIssue{
 wstring reason;
 bool location=false;
 bool fail(const wstring&message){reason=message;return false;}
 bool system(const wchar_t*stage,DWORD code,bool destination=true){
  wstring prefix=wstring(stage)+L" ("+to_wstring(code)+L")  ";
  if(busy(code))return fail(prefix+L"文件被占用，关闭占用程序后重试");
  if(code==ERROR_DISK_FULL||code==ERROR_HANDLE_DISK_FULL||code==ERROR_DISK_QUOTA_EXCEEDED)
   return fail(prefix+L"磁盘空间或配额不足，请更换磁盘");
  if(code==ERROR_FILENAME_EXCED_RANGE||code==ERROR_INVALID_NAME||code==ERROR_BAD_PATHNAME)
   return fail(prefix+L"路径过长或名称无效，请缩短路径或文件名");
  if(!destination)return fail(prefix+L"暂存结果不可用，请重新排队转换");
  if(code==ERROR_PATH_NOT_FOUND||code==ERROR_BAD_NETPATH||code==ERROR_NOT_READY||
     code==ERROR_BAD_NET_NAME||code==ERROR_DIRECTORY||code==ERROR_FILE_NOT_FOUND){
   location=true;return fail(prefix+L"目录不可用，再点导出另选位置");
  }
  if(code==ERROR_ACCESS_DENIED||code==ERROR_WRITE_PROTECT||code==ERROR_NETWORK_ACCESS_DENIED){
   location=true;return fail(prefix+L"写入被拒绝，再点导出另选位置");
  }
  return fail(prefix+L"保存失败，请重试或另选位置");
 }
};
// Use a new, exclusive temporary pair on every click. Cleanup never
// removes an existing file which was not created by this attempt.
struct ExportStage{
 fs::path step,meta;
 bool ownStep=false,ownMeta=false;
 void clearMeta(){if(ownMeta&&DeleteFileW(meta.c_str()))ownMeta=false;}
 ~ExportStage(){clearMeta();if(ownStep)DeleteFileW(step.c_str());}
};
DWORD publishNew(const fs::path&from,const fs::path&to){
 for(int n=0;;++n){
  if(MoveFileW(from.c_str(),to.c_str()))return ERROR_SUCCESS;
  DWORD code=GetLastError();
  if(n==3||!busy(code))return code;
  Sleep(30u<<n);
 }
}
bool exportItem(Item&i,const fs::path&destination,bool all,bool withReport,ExportIssue&issue){
 if(!i.exportable())return issue.fail(L"结果尚未通过回读，无法导出");
 auto dir=all?destination:destination.parent_path();
 DWORD attr=GetFileAttributesW(ioPath(dir).c_str());
 if(attr==INVALID_FILE_ATTRIBUTES)return issue.system(L"打开目录",GetLastError());
 if(!(attr&FILE_ATTRIBUTE_DIRECTORY))return issue.system(L"打开目录",ERROR_DIRECTORY);
 J data;
 try{
  ifstream f(i.report,ios::binary);
  if(!f)return issue.fail(L"无法读取暂存报告，请检查文件占用后重试");
  f>>data;
  if(!reviewable(data,i.quickMode)||data.at("candidate")!=str(i.candidate.filename())||
     data.at("input")!=str(i.input)||data.at("exit_code").get<int>()>=3)
   return issue.fail(L"暂存结果与验证报告不匹配，请重新转换");
 }catch(...){return issue.fail(L"暂存报告不完整，请重新转换");}
 auto suffix=i.candidate.stem().wstring().substr(5);
 auto stem=all?i.input.stem().wstring()+L"_rebuilt":destination.stem().wstring();
 auto ext=all?wstring(L".step"):destination.extension().wstring();
 if(!all){
  if(!suffix.empty()&&stem.ends_with(suffix))stem.resize(stem.size()-suffix.size());
  else if(!i.unmeasured)suffix.clear();
  else suffix=L"_unmeasured_review";
 }
 GUID guid{};if(FAILED(CoCreateGuid(&guid)))return issue.fail(L"无法生成导出临时文件名，请重试");
 wchar_t id[48];StringFromGUID2(guid,id,size(id));
 auto name=wstring(L"STL2STEP_")+id;
 ExportStage stage{ioPath(dir/(name+L".step.tmp")),ioPath(dir/(name+L".json.tmp"))};
 // Detect missing or busy input separately from an unwritable destination.
 auto src=ioPath(i.candidate);
 HANDLE source=CreateFileW(src.c_str(),GENERIC_READ,FILE_SHARE_READ,nullptr,OPEN_EXISTING,FILE_ATTRIBUTE_NORMAL,nullptr);
 if(source==INVALID_HANDLE_VALUE)return issue.system(L"读取暂存 STEP",GetLastError(),false);
 stage.ownStep=CopyFileW(src.c_str(),stage.step.c_str(),TRUE);
 DWORD copyError=stage.ownStep?ERROR_SUCCESS:GetLastError();
 CloseHandle(source);
 if(!stage.ownStep)return issue.system(L"复制 STEP",copyError);
 for(int n=1;n<=10000;++n){
  auto base=stem+(n==1?wstring{}:L"_"+to_wstring(n))+suffix;
  auto dst=dir/(base+ext),report=dir/(base+L".json");
  if(base.size()+(withReport?max(ext.size(),size_t(5)):ext.size())>255)return issue.system(L"导出文件",ERROR_FILENAME_EXCED_RANGE);
  auto stepPath=ioPath(dst),reportPath=ioPath(report);
  if(GetFileAttributesW(stepPath.c_str())!=INVALID_FILE_ATTRIBUTES||
     (withReport&&GetFileAttributesW(reportPath.c_str())!=INVALID_FILE_ATTRIBUTES))continue;
  if(!withReport){
   DWORD err=publishNew(stage.step,stepPath);
   if(conflict(err))continue;
   if(err)return issue.system(L"保存 STEP",err);
   stage.ownStep=false;i.output=dst;
   // Reflect publication in the session report without touching the destination directory.
   data.erase("candidate");data["output"]=str(dst);data["step_published"]=true;data["export_pending"]=false;
   auto local=i.job/L"job.json.tmp";
   {ofstream out(local,ios::binary);out<<data.dump(2);out.close();
    if(out)MoveFileExW(local.c_str(),i.report.c_str(),MOVEFILE_REPLACE_EXISTING);}
   return true;
  }
  data.erase("candidate");data["output"]=str(dst);data["step_published"]=true;data["export_pending"]=false;
  auto json=data.dump(2);
  HANDLE file=CreateFileW(stage.meta.c_str(),GENERIC_WRITE,0,nullptr,CREATE_NEW,FILE_ATTRIBUTE_NORMAL,nullptr);
  if(file==INVALID_HANDLE_VALUE)return issue.system(L"创建报告",GetLastError());
  stage.ownMeta=true;
  DWORD written=0,err=ERROR_SUCCESS;
  if(!WriteFile(file,json.data(),DWORD(json.size()),&written,nullptr))err=GetLastError();
  else if(written!=json.size())err=ERROR_DISK_FULL;
  else if(!FlushFileBuffers(file))err=GetLastError();
  CloseHandle(file);
  if(err)return issue.system(L"写入报告",err);
  err=publishNew(stage.step,stepPath);
  if(err){
   stage.clearMeta();
   if(conflict(err)&&!stage.ownMeta)continue;
   return issue.system(L"保存 STEP",err);
  }
  stage.ownStep=false;
  err=publishNew(stage.meta,reportPath);
  if(err){
   if(publishNew(stepPath,stage.step)==ERROR_SUCCESS){
    stage.ownStep=true;stage.clearMeta();
    if(conflict(err)&&!stage.ownMeta)continue;
    return issue.system(L"保存报告",err);
   }
   i.output=dst;i.notice=L"STEP 已写出，报告未保存。请查看暂存报告";
   return issue.fail(L"STEP 已保存，报告提交失败 ("+to_wstring(err)+L")，请查看暂存报告");
  }
  stage.ownMeta=false;i.report=report;i.output=dst;return true;
 }
 return issue.fail(L"同名文件过多，请更换文件名");
}
void exportResults(bool all){
 // Capture only the results ready when the button was pressed. A worker
 // may finish another item while the modal dialog processes window events.
 vector<pair<size_t,fs::path>> ready;
 for(size_t k=0;k<items.size();++k)if((all||int(k)==selected)&&items[k].exportable())
  ready.emplace_back(k,items[k].candidate);
 if(ready.empty())return;
 auto index=ready.front().first;
 fs::path initial=folder.empty()?items[index].input.parent_path():folder;
 auto proposed=items[index].input.stem().wstring()+L"_rebuilt"+items[index].candidate.stem().wstring().substr(5)+L".step";
 bool withReport=false;
 auto path=exportDialog(all,initial,proposed,withReport);
 if(path.empty())return;
 int exported=0,errors=0;
 wstring firstError;bool denied=false;
 for(auto&[k,candidate]:ready){
  ExportIssue issue;
  bool ok=false;
  if(k>=items.size()||items[k].candidate!=candidate)issue.fail(L"任务已改变，请重新选择");
  else try{ok=exportItem(items[k],path,all,withReport,issue);}
       catch(const exception&){issue.fail(L"导出时无法处理文件名或报告，请重试");}
  if(ok){++exported;continue;}
  if(!errors)firstError=issue.reason;
  ++errors;denied|=issue.location;
 }
 if(exported)folder=all?path:path.parent_path();
 else if(denied){
  // Suggest a different location on the next click. Never silently
  // save to an unselected path or change any security settings.
  PWSTR downloads=nullptr;
  if(SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Downloads,0,nullptr,&downloads))){
   folder=downloads;CoTaskMemFree(downloads);
  }
 }
 if(errors)feedback=(all?to_wstring(errors)+L" 项未完整导出 · ":wstring{})+firstError;
 else if(exported)feedback=all?L"已导出 "+to_wstring(exported)+(withReport?L" 个 STEP 和报告":L" 个 STEP"):L"已导出  "+items[index].output.filename().wstring();
}
void checkPreview(Item&i){
 if(!i.preview.empty()||i.job.empty()||!regular(i.job/L"draft.view"))return;
 i.preview=i.job/L"draft.view";
 if(selected==batch[cursor])view(true,false);
 sync();
}
void stop(){
 KillTimer(wnd,1);running=false;
 if(proc){
  TerminateProcess(proc,3);WaitForSingleObject(proc,3000);CloseHandle(proc);proc=nullptr;
  auto index=batch[cursor];auto&i=items[index];
  discard(i);auto input=i.input;i=Item{input};
  if(selected==index)view(false,true);
 }
 clearProgress();tmp.clear();batch.clear();cursor=started=0;good=warned=fail=rejected=0;
 feedback.clear();msg=L"就绪";
 SendMessage(bar,PBM_SETPOS,0,0);sync();
}
void finish(Item&i,DWORD code){
 bool wasChecking=i.state==Verifying;
 bool hadPreview=!i.preview.empty();
 if(!hadPreview&&regular(i.job/L"draft.view"))i.preview=i.job/L"draft.view";
 i.state=code==0?Ready:code==1?Review:code==2?Surface:Failed;
 try{
  J result;
  // No result becomes exportable until the matching worker exits and its report is complete.
  {ifstream in(i.report,ios::binary);in>>result;}
  if(result.at("exit_code")!=code||result.at("input")!=str(i.input))throw runtime_error("Mismatched report");
  if(result.contains("mesh")){
   auto&m=result.at("mesh");int open=m.value("open_edges",0),nonman=m.value("non_manifold",0);
   if(open||nonman){
    i.topology=L"输入警告";
    if(open)i.topology+=L"  ·  开放边 "+to_wstring(open);
    if(nonman)i.topology+=L"  ·  非流形边 "+to_wstring(nonman);
   }
  }
  if(code>=3){
   if(result.value("validation_status","")=="failed"){
    i.state=ValidationFailed;
    auto phase=result.value("verification_check","");
    i.notice=result.value("readback_completed",false)?L"STEP 已写出并读回":L"STEP 已写出，未能读回模型";
    if(phase=="topology")i.notice+=L"  ·  拓扑检查未通过";
    if(phase=="features")i.notice+=L"  ·  特征检查未通过";
    if(phase=="surface_quality")i.notice+=L"  ·  碎面检查未通过";
    if(phase=="remesh")i.notice+=L"  ·  验证网格生成中断";
    if(phase=="deviation")i.notice+=L"  ·  偏差测量中断";
    i.notice+=L"。模型可能损坏或过于复杂";
   }else{
    auto&d=result.at("diagnostic");
    i.failedAt=fromUtf8(d.at("stage_zh").get<string>());
    i.notice=i.failedAt+L"失败  ·  "+fromUtf8(d.at("message_zh").get<string>())
             +L"  ·  "+viewer::dimension(result.value("seconds",0.))+L" 秒";
   }
   // Keep diagnostic reports in the session until the user requests a copy.
  }else{
   auto name=result.at("candidate").get<string>();
   if(!reviewable(result,i.quickMode)||!regular(i.job/name))throw runtime_error("Incomplete validation");
   i.unmeasured=result.at("measurement_status")=="unavailable";
   i.meshUnavailable=result.at("verification_mesh_status")=="unavailable";
   i.candidate=i.job/name;
   if(result.contains("result")&&result["result"].contains("quality")){
    auto&q=result["result"]["quality"];
    if(q.contains("tiny_faces")&&q.contains("faceted_panels"))
      i.quality=L"实体 "+to_wstring(result["result"].value("solids",0))+L"   曲面体 "+
        to_wstring(result["result"].value("surface_bodies",0))+L"   小面 "+to_wstring(q["tiny_faces"].value("faces",0))+L"   连续分片 "+to_wstring(q["faceted_panels"].value("faces",0));
   }
   int screws=0;wstring desc;
   for(auto&part:result.at("parts"))if(part.contains("helix")){
    auto&h=part.at("helix");
    ++screws;i.helixFaces+=h.at("sweep_faces").get<int>();
    desc=wstring(h.at("handedness")=="right"?L"右旋":L"左旋")+
      L"   导程 "+viewer::dimension(h.at("lead_mm").get<double>())+L" mm";
    if(h.contains("pitch_mm"))desc+=L"   螺距 "+viewer::dimension(h.at("pitch_mm").get<double>())+L" mm";
   }
   if(screws)i.quality=L"实体 "+to_wstring(result["result"].value("solids",0))+L"   "+
      (screws==1?desc:to_wstring(screws)+L" 组螺旋");
   i.target=result.at("tolerance_mm");i.curveTarget=result.value("curve_tolerance_mm",curvedTarget);
   if(result.contains("deviation_markers")){
    auto&markers=result.at("deviation_markers");i.excess=markers.value("max_excess_mm",0.);i.overSamples=markers.value("over_samples",0);
    for(auto&point:markers.at("positions")){
     auto&v=point.at("step_xyz_mm");
     i.marks.push_back({V(v.at(0).get<double>(),v.at(1).get<double>(),v.at(2).get<double>()),point.at("distance_mm").get<double>(),point.at("target_mm").get<double>(),point.at("surface")=="curved"});
    }
   }
   if(result.value("over_tolerance",false)){
    auto&dist=result.at("distance_to_mesh");
    double mx=max(dist.at("forward").at("max_mm").get<double>(),dist.at("reverse").at("max_mm").get<double>());
    i.maximum=mx;
    i.notice=L"最大偏差 "+viewer::precise(mx)+L" mm  ·  平面 "+viewer::precise(i.target)+L" / 曲面 "+viewer::precise(i.curveTarget)+L" mm";
   }else if(code==1){
    bool lofted=false;for(auto&p:result["parts"])lofted|=p.value("loft_faces",0)>0;
    i.notice=lofted?L"已使用截面放样，建议复核截面尺寸和曲率":L"拟合区域需复核，请查看报告中的曲面与接缝偏差";
   }
   int holes=0;
   for(auto&part:result["parts"])if(part.contains("countersinks"))holes+=int(part.at("countersinks").size());
   if(holes>0)i.notice=L"已复核 "+to_wstring(holes)+L" 处锥形沉孔"+(i.notice.empty()?wstring{}:L"  ·  "+i.notice);
   if(code==2)i.notice=L"曲面结果  ·  "+(i.marks.empty()?wstring(L"请检查开放边界"):i.notice);
   if(code==2&&result.contains("surface_recovery")){
    auto&r=result.at("surface_recovery");
    i.failedAt=L"曲面检查未通过，仅供复核";
    i.notice=L"仅供复核  ·  保留 "+to_wstring(r.at("kept_faces").get<int>())+L" 个面，排除 "
            +to_wstring(r.at("omitted_faces").get<int>())+L" 个面，未形成完整实体";
    if(result.value("over_tolerance",false))i.notice+=L"  ·  偏差超限";
   }
   if(i.quickMode){
    const auto&summary=result.at("quick_summary");
    auto missed=summary.at("omitted_regions").get<int>(),filled=summary.at("patched_regions").get<int>();
    i.quality=L"实体 "+to_wstring(result["result"].value("solids",0))+L"   曲面体 "+
        to_wstring(result["result"].value("surface_bodies",0))+L"   跳过 "+to_wstring(missed)+L"   补面 "+to_wstring(filled);
    wchar_t coverage[32];swprintf(coverage,size(coverage),L"%.2f%%",summary.at("retained_source_area_pct").get<double>());
    i.notice=L"仅供参考 · 保留源面积 "+wstring(coverage)+L"    跳过 "+to_wstring(missed)+L" 区，补面 "+to_wstring(filled)+L" 区";
    if(code==2)i.notice+=L"  曲面";
    if(!i.marks.empty())i.notice+=L"    存在超差";
   }else if(!i.topology.empty())i.notice=i.topology+L"    "+i.notice;
   if(result.contains("topology_repair"))i.notice=L"修复后回读通过 · "+i.notice;
   if(i.unmeasured){
    i.quality=L"偏差未测量 · 仅供复核";
    i.notice=fromUtf8(result.at("warning_zh").get<string>());
    if(i.quickMode)i.notice+=L" · 跳过 "+to_wstring(result.at("quick_summary").at("omitted_regions").get<int>())+L" 区";
   }
   for(auto&p:result["parts"])if(p.contains("mesh_repair")){i.notice=L"已修复输入网格，请复核 · "+i.notice;break;}
   if(result.contains("surface_quality_warning"))i.notice=L"碎面较多，可导出 · "+i.notice;
   if(result.value("readback_preview",false)&&regular(i.job/L"checked.view"))i.preview=i.job/L"checked.view";
   else if(i.meshUnavailable&&!i.preview.empty())i.quality+=L" · 重建预览";
   else i.preview.clear();
  }
 }catch(...){
  i.candidate.clear();i.marks.clear();i.report.clear();i.failedAt=L"任务报告";
  i.state=wasChecking&&code>=3?ValidationFailed:Failed;
  i.notice=i.state==ValidationFailed?L"验证失败":L"未收到完整报告  ·  进程退出码 "+to_wstring(code);
  i.notice+=L"。模型可能损坏或过于复杂";
 }
 if(i.state==Ready)good++;
 else if(i.state==ValidationFailed)rejected++;
 else if(i.state==Failed)fail++;
 else warned++;
 if(selected==batch[cursor]){
  // Do not move the user away from an explicitly selected STL tab.
  if(i.validated()&&viewer::showingStep)viewer::upgradeOutput();
  else if(i.validated())viewer::models[1].reset();
  if((!hadPreview||viewer::showingStep)&&hasPreview())view(true,false);
 }
}
void launch(Item&i){
 auto quote=[](const fs::path&p){return L"\""+p.wstring()+L"\"";};
 i.job=makeJob();
 if(i.job.empty()){
  i.state=Failed;i.failedAt=L"暂存目录";i.notice=L"无法创建临时目录，请检查空间和写入权限";
  fail++;cursor++;return;
 }
 tmp=i.job;tmp+=L".progress";
 auto dst=i.job/L"model.step";i.report=i.job/L"job.json";
 i.scale=scale();started=GetTickCount64();
 wstring cmd=quote(engine)+L" convert "+quote(i.input)+L" --tolerance "+tolerance+
             L" --curve-tolerance "+curveTolerance+L" --gui-stage --progress "+quote(tmp)+L" --output "+quote(dst)+L" --report "+quote(i.report);
 if(SendMessage(industrial,BM_GETCHECK,0,0)!=BST_CHECKED)cmd+=L" --freeform";
 if(i.scale>1)cmd+=L" --unit in";
 i.quickMode=quickEnabled();
 if(i.quickMode){
  cmd+=SendMessage(patch,BM_GETCHECK,0,0)==BST_CHECKED?L" --quick-patch":L" --quick";
  i.quality=L"快速成型 · 仅供参考";
 }else if(SendMessage(keep,BM_GETCHECK,0,0)==BST_CHECKED)cmd+=L" --keep-surfaces";
 if(!SendMessage(check,BM_GETCHECK,0,0))cmd+=L" --no-constraints";
 msg=to_wstring(cursor+1)+L" / "+to_wstring(batch.size())+L"    正在启动    "+i.input.filename().wstring();
 PROCESS_INFORMATION pi{};STARTUPINFOW si{};si.cb=sizeof(si);
 if(CreateProcessW(engine.c_str(),cmd.data(),nullptr,nullptr,FALSE,CREATE_NO_WINDOW,nullptr,nullptr,&si,&pi)){
  proc=pi.hProcess;CloseHandle(pi.hThread);i.state=Converting;
 }else{i.state=Failed;i.report.clear();i.failedAt=L"进程启动";i.notice=L"未能启动转换进程";fail++;cursor++;}
}
void tick(){
 if(proc){
  DWORD code=STILL_ACTIVE;GetExitCodeProcess(proc,&code);
  if(code==STILL_ACTIVE){
   auto&i=items[batch[cursor]];
   int n=0;string step;ifstream f(tmp);
   if(f>>n>>step){
    if(i.state==Converting&&diagnostic::validationStage(step)){i.state=Verifying;sync();}
    auto phase=fromUtf8(diagnostic::label(step));
    msg=to_wstring(cursor+1)+L" / "+to_wstring(batch.size())+L"    "+phase+L"    "+to_wstring((GetTickCount64()-started)/1000)+L" 秒    "+items[batch[cursor]].input.filename().wstring();
    SendMessage(bar,PBM_SETPOS,(cursor*100+n)/batch.size(),0);InvalidateRect(wnd,nullptr,FALSE);
   }
   checkPreview(i);return;
  }
  CloseHandle(proc);proc=nullptr;clearProgress();
  finish(items[batch[cursor]],code);cursor++;
 }
 if(cursor==batch.size()){
  KillTimer(wnd,1);SendMessage(bar,PBM_SETPOS,100,0);
  msg=L"本轮完成 "+to_wstring(good+warned)+L" 项    需复核 "+to_wstring(warned);
  if(rejected)msg+=L"    验证失败 "+to_wstring(rejected);
  if(fail)msg+=L"    转换失败 "+to_wstring(fail);
  running=false;
 }else launch(items[batch[cursor]]);
 sync();
}
void start(){
 if(running){stop();return;}
 // Freeze only the pending entries. Files dropped during a batch are left
 // pending until the next explicit Start, regardless of prior results.
 batch.clear();for(int i=0;i<int(items.size());i++)if(items[i].state==Pending)batch.push_back(i);
 if(batch.empty())return;
 auto readTarget=[](HWND field,wstring&value,const wchar_t*caption){
  wchar_t buf[40];GetWindowTextW(field,buf,40);wchar_t*end;double x=wcstod(buf,&end);
  if(*end||!(x>=.0001&&x<=10)||wcspbrk(buf,L" \t\r\n")){
   MessageBoxW(wnd,L"请输入 0.0001 到 10 之间的毫米数值。",caption,MB_ICONWARNING);
   SetFocus(field);SendMessage(field,EM_SETSEL,0,-1);return false;
  }
  value=buf;return true;
 };
 if(!readTarget(edit,tolerance,L"检查平面目标")||!readTarget(curveEdit,curveTolerance,L"检查曲面目标"))return;
 feedback.clear();good=warned=fail=rejected=0;cursor=0;running=true;clearProgress();
 SendMessage(bar,PBM_SETPOS,0,0);SetTimer(wnd,1,90,nullptr);tick();
}
void action(int id){
 if(id==1){
  vector<wchar_t>b(65536);OPENFILENAMEW of{};of.lStructSize=sizeof(of);of.hwndOwner=wnd;of.lpstrFilter=L"STL 网格文件\0*.stl\0\0";of.lpstrFile=b.data();of.nMaxFile=b.size();
  of.Flags=OFN_EXPLORER|OFN_ALLOWMULTISELECT|OFN_FILEMUSTEXIST|OFN_NOCHANGEDIR;
  if(GetOpenFileNameW(&of)){
   vector<fs::path> paths;auto p=b.data()+wcslen(b.data())+1;
   if(!*p)paths.emplace_back(b.data());
   else while(*p){paths.push_back(fs::path(b.data())/p);p+=wcslen(p)+1;}
   enqueue(paths);
  }
 }else if(id==2){auto p=choose();if(!p.empty())enqueue({p});}
 else if(id==3&&!running&&mayDiscard(exportCount())){for(auto&i:items)discard(i);feedback.clear();items.clear();selected=-1;msg=L"就绪";SendMessage(bar,PBM_SETPOS,0,0);updateList();view(false,true);}
 else if(id==4&&!running){auto d=choose();if(!d.empty())folder=d;}
 else if(id==5)start();
 else if(id==6&&!running)folder.clear();
 else if(id==7)openLocation();
 else if(id==8&&!running&&hasSelection()&&items[selected].state!=Pending){
  if(!mayDiscard(items[selected].exportable()))return;
  feedback.clear();discard(items[selected]);auto p=items[selected].input;items[selected]=Item{p};view(false,true);
  msg=L"已重新排队";SendMessage(bar,PBM_SETPOS,0,0);
 }else if(id==9&&!running&&hasSelection()){
  if(!mayDiscard(items[selected].exportable()))return;
  feedback.clear();discard(items[selected]);items.erase(items.begin()+selected);selected=min(selected,int(items.size())-1);
  updateList();view(hasPreview(),true);msg=L"已移除";
 }else if(id==10||id==11)view(id==11,false);
 else if(id==16||id==17)exportResults(id==17);
 else if(id==12){auto&e=viewer::edges[viewer::showingStep];e=!e;viewer::redraw();}
 else if(id==13){viewer::reset();viewer::redraw();}
 else if(id==15&&hasOutput()&&!items[selected].marks.empty()){
  if(viewer::hasMarks()){
   viewer::marking=false;viewer::reset();viewer::redraw();
  }else{
   if(!viewer::showingStep)view(true,false);
   viewer::locations=items[selected].marks;viewer::active=0;viewer::marking=true;
   viewer::reset();viewer::redraw();
  }
 }
 else if(id==14&&hasSelection()&&!items[selected].report.empty()){
  auto p=items[selected].report;
  ShellExecuteW(wnd,L"open",L"notepad.exe",(L"\""+p.wstring()+L"\"").c_str(),nullptr,SW_SHOW);
 }
 sync();
}
void paintRow(const DRAWITEMSTRUCT&d){
 if(d.itemID>=items.size())return;
 auto&i=items[d.itemID];auto r=d.rcItem;auto dc=d.hDC;
 bool chosen=int(d.itemID)==selected;
 card(dc,r,chosen?Pale:White,0);
 if(chosen)card(dc,{r.left,r.top+px(4),r.left+px(4),r.bottom-px(4)},Ink,0);
 constexpr const wchar_t* states[]={L"待处理",L"转换中",L"回读验证中",L"待导出",L"需复核",L"曲面结果",L"验证失败",L"转换失败"};
 COLORREF color=i.state==Review||i.state==Surface?Orange:(i.state==Failed||i.state==ValidationFailed)?Red:i.state==Pending?Mute:Teal;
 label(dc,bold,i.input.filename().wstring(),{r.left+px(11),r.top+px(2),r.right-px(79),r.top+px(30)},Ink);
 label(dc,small,i.unmeasured?L"未测量":!i.output.empty()&&i.state==Ready?L"已导出":states[i.state],{r.right-px(86),r.top+px(2),r.right-px(10),r.top+px(30)},color,DT_RIGHT);
 if(i.state==Failed&&!i.failedAt.empty())
  label(dc,small,i.failedAt+L"未通过",{r.left+px(11),r.top+px(27),r.right-px(9),r.bottom-px(2)},Red);
 else if(!i.topology.empty())
  label(dc,small,i.topology,{r.left+px(11),r.top+px(27),r.right-px(9),r.bottom-px(2)},Orange);
 else if(i.state==Surface&&!i.failedAt.empty())
  label(dc,small,i.failedAt,{r.left+px(11),r.top+px(27),r.right-px(9),r.bottom-px(2)},Orange);
 else label(dc,small,i.input.parent_path().wstring(),{r.left+px(11),r.top+px(27),r.right-px(9),r.bottom-px(2)},Mute,DT_PATH_ELLIPSIS);
}
void frame(HDC dc,RECT r,COLORREF c){
 auto b=CreateSolidBrush(c);FrameRect(dc,&r,b);DeleteObject(b);
}
void paintButton(const DRAWITEMSTRUCT&d){
 auto id=d.CtlID;bool disabled=d.itemState&ODS_DISABLED;
 bool active=hasSelection()&&((id==10&&!viewer::showingStep)||(id==11&&viewer::showingStep)||(id==12&&viewer::edges[viewer::showingStep]));
 bool dark=!disabled&&(active||id==5||(id==16&&!running&&!pendingCount())||(d.itemState&ODS_SELECTED));
 COLORREF fill=dark?(id==5&&running?Red:Ink):disabled?Bg:White;
 COLORREF line=disabled?Soft:Ink,fg=dark?White:disabled?RGB(142,138,130):Ink;
 if(id==15){
  if(!disabled){line=Orange;fill=viewer::hasMarks()?Orange:RGB(255,238,215);fg=viewer::hasMarks()?White:Orange;}
  else if(hasSelection()&&items[selected].state==ValidationFailed)fg=line=Red;
  else if(hasOutput())fg=items[selected].unmeasured?Orange:Ink;
 }
 auto dc=d.hDC;RECT r=d.rcItem;
 SetDCBrushColor(dc,fill);FillRect(dc,&r,(HBRUSH)GetStockObject(DC_BRUSH));frame(dc,r,line);
 wchar_t t[80];GetWindowTextW(d.hwndItem,t,80);
 label(dc,id==15?small:id==5||id==16?bold:font,t,r,fg,DT_CENTER);
 if((d.itemState&ODS_FOCUS)&&!(d.itemState&ODS_NOFOCUSRECT)){InflateRect(&r,-4,-4);DrawFocusRect(dc,&r);}
}
// Keep native keyboard, accessibility and notification semantics for checkboxes and progress.
LRESULT CALLBACK controlPaint(HWND h,UINT m,WPARAM w,LPARAM l,UINT_PTR,DWORD_PTR){
 if(m==WM_ERASEBKGND)return 1;
 if(m==WM_PAINT||m==WM_PRINTCLIENT){
  PAINTSTRUCT ps{};auto dc=m==WM_PAINT?BeginPaint(h,&ps):(HDC)w;
  RECT r;GetClientRect(h,&r);
  if(h==bar){
   card(dc,r,Soft,0);r.right=MulDiv(r.right,SendMessage(h,PBM_GETPOS,0,0),100);
   if(r.right)card(dc,r,Ink,0);
  }else{
   bool enabled=IsWindowEnabled(h),on=SendMessage(h,BM_GETCHECK,0,0)==BST_CHECKED;
   auto color=enabled?Ink:Mute;
   FillRect(dc,&r,white);
   wchar_t t[80];GetWindowTextW(h,t,80);
   label(dc,on?bold:font,t,r,color);
   auto sw=box(244,7,39,20);
   card(dc,sw,on?color:Pale,20);
   card(dc,box(on?266:247,10,14,14),on?White:Mute,14);
   if(GetFocus()==h&&!(SendMessage(h,WM_QUERYUISTATE,0,0)&UISF_HIDEFOCUS))DrawFocusRect(dc,&r);
  }
  if(m==WM_PAINT)EndPaint(h,&ps);return 0;
 }
 auto ret=DefSubclassProc(h,m,w,l);
 if(m==BM_SETCHECK||m==PBM_SETPOS||m==WM_ENABLE||m==WM_SETFOCUS||m==WM_KILLFOCUS||m==WM_LBUTTONUP||m==WM_KEYUP)
  InvalidateRect(h,nullptr,FALSE);
 return ret;
}
void paintMain(HWND h){
 PAINTSTRUCT ps;auto dc=BeginPaint(h,&ps);FillRect(dc,&ps.rcPaint,bg);
 auto panel=box(0,0,split,H-80);FillRect(dc,&panel,white);
 auto rule=[&](int x,int y,int len,COLORREF c){RECT r=box(x,y,len,1);r.bottom=r.top+1;SetDCBrushColor(dc,c);FillRect(dc,&r,(HBRUSH)GetStockObject(DC_BRUSH));};
 int p=H-400;
 rule(0,p,split,Ink);rule(18,p+164,284,Soft);rule(split,58,W-split,Ink);
 rule(split,H-135,W-split,Ink);rule(0,H-80,W,Ink);
 auto side=box(split,0,1,H-80);side.right=side.left+1;FillRect(dc,&side,(HBRUSH)GetStockObject(BLACK_BRUSH));
 label(dc,title,L"转换队列",box(18,7,110,39),Ink);
 label(dc,small,to_wstring(items.size())+L" 个文件    /    "+to_wstring(pendingCount())+L" 待处理",box(121,7,181,39),Mute,DT_RIGHT);
 frame(dc,box(17,93,286,p-148),Soft);
 label(dc,title,L"转换参数",box(18,p+5,118,39),Ink);
 label(dc,font,L"输入单位",box(18,p+47,110,32),Ink);
 label(dc,font,L"平面目标",box(18,p+86,110,32),Ink);
 label(dc,font,L"曲面目标",box(18,p+124,110,32),Ink);
 for(int y:{90,128})label(dc,small,L"mm",box(269,p+y,33,24),Mute);
 label(dc,bold,L"导出目录",box(split+18,H-126,80,37),Ink);
 label(dc,font,folder.empty()?L"导出时选择":folder.wstring(),box(split+104,H-126,W-split-392,37),Mute,DT_PATH_ELLIPSIS);
 bool alert=!running&&hasSelection()&&!items[selected].notice.empty();
 wstring note=alert?items[selected].notice:msg;
 if(!feedback.empty()&&!running){note=feedback;alert=false;}
 label(dc,title,to_wstring(SendMessage(bar,PBM_GETPOS,0,0))+L"%",box(18,H-71,65,44),Ink);
 auto info=box(85,H-72,W-561,46);
 SetTextColor(dc,alert?((items[selected].state==Failed||items[selected].state==ValidationFailed)?Red:Orange):Ink);
 SetBkMode(dc,TRANSPARENT);auto old=SelectObject(dc,font);
 auto bounds=info;DrawTextW(dc,note.c_str(),-1,&bounds,DT_WORDBREAK|DT_CALCRECT|DT_NOPREFIX);
 info.top+=max(0L,(info.bottom-bounds.bottom)/2);
 DrawTextW(dc,note.c_str(),-1,&info,DT_WORDBREAK|DT_END_ELLIPSIS|DT_NOPREFIX);SelectObject(dc,old);
 EndPaint(h,&ps);
}
LRESULT CALLBACK windowProc(HWND h,UINT m,WPARAM w,LPARAM l){
 switch(m){
 case WM_CREATE:{
  wnd=h;
  button(1,L"＋ 文件");button(2,L"＋ 文件夹");button(3,L"清空");
  listbox=child(L"LISTBOX",L"",LBS_NOINTEGRALHEIGHT|WS_VSCROLL|LBS_NOTIFY|LBS_OWNERDRAWFIXED|LBS_HASSTRINGS,20);
  SendMessage(listbox,LB_SETITEMHEIGHT,0,px(54));
  edit=child(L"EDIT",L"0.02",ES_CENTER|WS_BORDER|ES_AUTOHSCROLL,21);
  curveEdit=child(L"EDIT",L"0.10",ES_CENTER|WS_BORDER|ES_AUTOHSCROLL,29);
  for(auto field:{edit,curveEdit})SendMessage(field,EM_SETLIMITTEXT,36,0);
  unit=child(L"COMBOBOX",L"",CBS_DROPDOWNLIST,22);
  for(auto s:{L"毫米  mm",L"英寸  in"})SendMessageW(unit,CB_ADDSTRING,0,(LPARAM)s);
  SendMessage(unit,CB_SETCURSEL,0,0);
  check=child(L"BUTTON",L"恢复几何约束",BS_AUTOCHECKBOX,23);SendMessage(check,BM_SETCHECK,BST_CHECKED,0);
  industrial=child(L"BUTTON",L"工业特征优先",BS_AUTOCHECKBOX,28);
  SendMessage(industrial,BM_SETCHECK,BST_CHECKED,0);
  quick=child(L"BUTTON",L"快速成型",BS_AUTOCHECKBOX,26);
  keep=child(L"BUTTON",L"检查失败时保留曲面",BS_AUTOCHECKBOX,25);
  patch=child(L"BUTTON",L"尝试平面补缺",BS_AUTOCHECKBOX,27);
  ShowWindow(patch,SW_HIDE);
  button(4,L"选择目录");button(6,L"重置");button(5,L"开始转换");button(7,L"打开目录");
  button(8,L"重新排队");button(9,L"移除");
  button(10,L"原始 STL");button(11,L"结果 STEP");button(12,L"三角网格");button(13,L"复位");
  button(14,L"查看报告");button(15,L"偏差检测");button(16,L"导出 STEP");button(17,L"全部导出");
  bar=child(PROGRESS_CLASSW,L"",PBS_SMOOTH,24);SendMessage(bar,PBM_SETBARCOLOR,0,Teal);
  for(auto item:{check,industrial,quick,patch,keep,bar})SetWindowSubclass(item,controlPaint,1,0);
  viewer::create(h);DragAcceptFiles(h,TRUE);return 0;
 }
 case WM_SIZE:
  if(w!=SIZE_MINIMIZED){W=int(LOWORD(l)/dpi+.5);H=int(HIWORD(l)/dpi+.5);layout();}return 0;
 case WM_GETMINMAXINFO:{
  auto a=(MINMAXINFO*)l;auto r=box(0,0,minimumWidth,minimumHeight);
  AdjustWindowRect(&r,WS_OVERLAPPEDWINDOW,FALSE);a->ptMinTrackSize={r.right-r.left,r.bottom-r.top};return 0;}
 case WM_MEASUREITEM:((MEASUREITEMSTRUCT*)l)->itemHeight=px(54);return TRUE;
 case WM_DRAWITEM:{
  auto d=(DRAWITEMSTRUCT*)l;
  if(d->CtlType==ODT_BUTTON)paintButton(*d);
  else if(d->CtlType==ODT_LISTBOX)paintRow(*d);
  else break;return TRUE;
 }
 case WM_CTLCOLORLISTBOX:return (LRESULT)white;
 case WM_CTLCOLORBTN:case WM_CTLCOLORSTATIC:SetBkColor((HDC)w,White);return (LRESULT)white;
 case WM_ERASEBKGND:return 1;
 case WM_PAINT:paintMain(h);return 0;
 case WM_DROPFILES:{
  auto drop=(HDROP)w;UINT n=DragQueryFileW(drop,0xffffffff,nullptr,0);vector<fs::path> paths;
  for(UINT i=0;i<n;i++){wchar_t p[32768];if(DragQueryFileW(drop,i,p,32768))paths.emplace_back(p);}
  DragFinish(drop);enqueue(paths);return 0;}
 case WM_COMMAND:
  if(HIWORD(w)==BN_CLICKED&&(LOWORD(w)==26||LOWORD(w)==27)){feedback.clear();sync();return 0;}
  if(LOWORD(w)==20&&HIWORD(w)==LBN_SELCHANGE)selectItem(SendMessage(listbox,LB_GETCURSEL,0,0));
  if(LOWORD(w)==22&&HIWORD(w)==CBN_SELCHANGE&&hasSelection()&&items[selected].state==Pending)view(false,true);
  if(HIWORD(w)==BN_CLICKED&&LOWORD(w)>0&&LOWORD(w)<=17)action(LOWORD(w));return 0;
 case WM_TIMER:
  if(w==2){retryCleanup();if(pendingCleanup.empty())KillTimer(wnd,2);}
  else if(w==1&&running)tick();
  return 0;
 case WM_CLOSE:{
  if(running)KillTimer(wnd,1);
  if(!mayDiscard(exportCount())){if(running)SetTimer(wnd,1,100,nullptr);return 0;}
  if(running)stop();DestroyWindow(h);return 0;
 }
 case WM_DESTROY:PostQuitMessage(0);return 0;
 }
 return DefWindowProcW(h,m,w,l);
}
}
int gui(vector<fs::path> initial){
 SetProcessDPIAware();OleInitialize(nullptr);INITCOMMONCONTROLSEX common{sizeof(common),ICC_PROGRESS_CLASS};InitCommonControlsEx(&common);
 auto dc=GetDC(nullptr);dpi=GetDeviceCaps(dc,LOGPIXELSX)/96.;ReleaseDC(nullptr,dc);
 RECT desktop;SystemParametersInfoW(SPI_GETWORKAREA,0,&desktop,0);
 dpi=min({dpi,(desktop.bottom-desktop.top-75.)/H,(desktop.right-desktop.left-48.)/W});
 wchar_t exe[32768];GetModuleFileNameW(nullptr,exe,32768);engine=exe;
 font=type(15,400);bold=type(16,600);small=type(13,400);title=type(18,600);
 bg=CreateSolidBrush(Bg);white=CreateSolidBrush(White);
 WNDCLASSW wc{};wc.hInstance=GetModuleHandleW(nullptr);wc.lpfnWndProc=windowProc;wc.lpszClassName=L"StlRebuildWindow";wc.hCursor=LoadCursor(nullptr,IDC_ARROW);
 wc.hIcon=LoadIconW(wc.hInstance,MAKEINTRESOURCEW(1));RegisterClassW(&wc);
 RECT r=box(0,0,W,H);DWORD style=WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN;AdjustWindowRect(&r,style,FALSE);
 int width=r.right-r.left,height=r.bottom-r.top;
 auto h=CreateWindowW(wc.lpszClassName,(L"STL → STEP    /    "+fs::path(version).wstring()).c_str(),style,(desktop.right+desktop.left-width)/2,(desktop.bottom+desktop.top-height)/2,width,height,nullptr,nullptr,wc.hInstance,nullptr);
 if(!h)return 3;layout();enqueue(initial);sync();ShowWindow(h,SW_SHOW);UpdateWindow(h);
 MSG message;while(GetMessage(&message,nullptr,0,0)>0)if(!IsDialogMessageW(h,&message)){TranslateMessage(&message);DispatchMessage(&message);}
 viewer::loader.close();
 for(auto&i:items)if(!cleanJob(i.job))pendingCleanup.insert(i.job);
 for(int n=0;n<5&&!pendingCleanup.empty();++n){Sleep(50);retryCleanup();}
 OleUninitialize();return 0;
}
