#define NOMINMAX
#include <windows.h>
#include <shlobj.h>
#include <zstd.h>
#include <string>
#include <vector>
#include <filesystem>
#include <fstream>
#include <cstring>
#include <stdexcept>
#include <cstdio>
using namespace std;
namespace fs=std::filesystem;
// Probe actual file creation as some managed profiles expose directories
// that exist, yet cannot be written by the application. All changes to TEMP
// are inherited only by our own worker processes.
static bool writable(const fs::path&root){
 if(root.empty()||!root.is_absolute())return false;
 error_code ec;fs::create_directories(root,ec);if(ec)return false;
 auto name=root/(L"STL2STEP_probe_"+to_wstring(GetCurrentProcessId())+L".tmp");
 HANDLE file=CreateFileW(name.c_str(),GENERIC_WRITE,0,nullptr,CREATE_NEW,
   FILE_ATTRIBUTE_TEMPORARY|FILE_FLAG_DELETE_ON_CLOSE,nullptr);
 if(file==INVALID_HANDLE_VALUE)return false;
 CloseHandle(file);return true;
}
static fs::path runtime(){
 wchar_t path[MAX_PATH]={},exe[32768]={};
 fs::path dir;
 if(SUCCEEDED(SHGetFolderPathW(nullptr,CSIDL_LOCAL_APPDATA,nullptr,0,path)))
  dir=fs::path(path)/L"STL2STEP"/BUILD_ID;
 error_code ec;auto temp=fs::temp_directory_path(ec);
 bool hasTemp=!ec&&writable(temp);
 if(!writable(dir)){
  if(hasTemp)dir=temp/L"STL2STEP"/BUILD_ID;
  if(!hasTemp||!writable(dir)){
   auto n=GetModuleFileNameW(nullptr,exe,size(exe));
   if(!n||n>=size(exe))throw runtime_error("Cannot locate application");
   dir=fs::path(exe).parent_path()/L".STL2STEP-cache"/BUILD_ID;
   if(!writable(dir))throw runtime_error("No writable runtime directory");
  }
 }
 if(!hasTemp){
  auto tmp=dir/L"temp";
  if(!writable(tmp)||!SetEnvironmentVariableW(L"TEMP",tmp.c_str())||
    !SetEnvironmentVariableW(L"TMP",tmp.c_str()))throw runtime_error("Cannot initialize temporary directory");
 }
 return dir;
}
int WINAPI wWinMain(HINSTANCE inst,HINSTANCE,LPWSTR args,int){
 try{
  auto res=FindResourceW(inst,MAKEINTRESOURCEW(100),RT_RCDATA);
  auto data=LockResource(LoadResource(inst,res));auto sz=SizeofResource(inst,res);
  auto size=ZSTD_getFrameContentSize(data,sz);
  if(size>300000000)throw runtime_error("size");
  vector<char> bytes(size);if(ZSTD_decompress(bytes.data(),size,data,sz)!=size)throw runtime_error("archive");
  auto dir=runtime();
  size_t i=0;while(i<size){
   string name(bytes.data()+i);i+=name.size()+1;unsigned length;
   memcpy(&length,bytes.data()+i,4);i+=4;
   if(i+length>size||name.find_first_of("\\/:")!=string::npos)throw runtime_error("bad entry");
   auto f=dir/name;
   bool equal=false;
   if(fs::is_regular_file(f)&&fs::file_size(f)==length){
    ifstream input(f,ios::binary);vector<char> old(length);
    equal=input.read(old.data(),length)&&memcmp(old.data(),bytes.data()+i,length)==0;
   }
   if(!equal){
    auto tmp=f;tmp+=L"."+to_wstring(GetCurrentProcessId())+L".new";
    ofstream os(tmp,ios::binary);if(!os.write(bytes.data()+i,length)||!os.flush())throw runtime_error("write");os.close();
    if(!MoveFileExW(tmp.c_str(),f.c_str(),MOVEFILE_REPLACE_EXISTING)){fs::remove(tmp);if(!fs::exists(f))throw runtime_error("publish");}
   }
   i+=length;
  }
  vector<char>().swap(bytes);
  auto exe=dir/L"engine.exe";wstring cmd=L"\""+exe.wstring()+L"\" "+args;
  STARTUPINFOW si{};si.cb=sizeof(si);PROCESS_INFORMATION pi{};
  if(!CreateProcessW(exe.c_str(),cmd.data(),nullptr,nullptr,TRUE,0,nullptr,nullptr,&si,&pi))throw runtime_error("start");
  WaitForSingleObject(pi.hProcess,INFINITE);DWORD code=3;GetExitCodeProcess(pi.hProcess,&code);
  CloseHandle(pi.hProcess);CloseHandle(pi.hThread);return int(code);
 }catch(const exception&e){
  if(*args)fprintf(stderr,"STL2STEP runtime: %s\n",e.what());
  if(!*args)MessageBoxW(nullptr,L"不能初始化几何内核，请检查本地磁盘空间和写入权限。",L"STL → STEP",MB_ICONERROR);
  return 3;
 }
}
