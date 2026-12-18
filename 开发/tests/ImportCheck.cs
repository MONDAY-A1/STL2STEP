using System;
using SolidWorks.Interop.sldworks;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Runtime.InteropServices.ComTypes;
using System.Threading;
using System.Collections.Generic;
public static class ImportCheck{
 [STAThread] public static void Main(string[] args){try{Run(args[0]);}catch(Exception e){Console.WriteLine(e.GetType().Name+" "+e.Message);System.Environment.ExitCode=1;}}
 [DllImport("ole32.dll")] static extern int GetRunningObjectTable(int reserved,out IRunningObjectTable table);
 [DllImport("ole32.dll")] static extern int CreateBindCtx(int reserved,out IBindCtx context);
 // Never attach to a pre-existing desktop document. Match the ROT moniker of
 // the newly launched process, then verify its PID and document count.
 static ISldWorks NewInstance(){
  var start=new ProcessStartInfo(@"C:\Program Files\SW2024\SOLIDWORKS\SLDWORKS.exe","/r /b");
  start.WindowStyle=ProcessWindowStyle.Hidden;
  start.UseShellExecute=false;
  var child=Process.Start(start);
  string wanted="SolidWorks_PID_"+child.Id;
  for(int i=0;i<300 && !child.HasExited;i++){
   Thread.Sleep(300);
   IRunningObjectTable table;IBindCtx ctx;
   GetRunningObjectTable(0,out table);CreateBindCtx(0,out ctx);
   IEnumMoniker iter;table.EnumRunning(out iter);var entry=new IMoniker[1];
   try{
    while(iter.Next(1,entry,IntPtr.Zero)==0){
     try{
      string name;entry[0].GetDisplayName(ctx,null,out name);
      if(!String.Equals(name,wanted,StringComparison.OrdinalIgnoreCase))continue;
      object value;table.GetObject(entry[0],out value);
      var app=value as ISldWorks;
      if(app!=null && app.GetProcessID()==child.Id && app.GetDocumentCount()==0){
       app.Visible=false;return app;
      }
     }catch(COMException){}finally{Marshal.ReleaseComObject(entry[0]);}
    }
   }finally{Marshal.ReleaseComObject(iter);Marshal.ReleaseComObject(ctx);Marshal.ReleaseComObject(table);}
  }
  throw new Exception("Separate SW instance unavailable. Existing session protected");
 }
 public static void Run(string folder){
  var existing=new HashSet<int>();
  foreach(Process p in Process.GetProcessesByName("SLDWORKS"))existing.Add(p.Id);
  ISldWorks app;
  if(System.Environment.GetEnvironmentVariable("SW_VERIFY_COM")=="1"){
   app=(ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application.32",true));
  }else app=NewInstance();
  int pid=app.GetProcessID();
  if(existing.Contains(pid) || app.GetDocumentCount()!=0)throw new Exception("Existing SW session protected");
  Console.WriteLine("SW version="+app.RevisionNumber()+" pid="+pid);
  try{
   foreach(string path in System.IO.Directory.GetFiles(folder,"*.step")){
    int error=0;ModelDoc2 doc=null;
    try{
     string file=System.IO.Path.GetFullPath(path);
     Console.WriteLine("Loading "+file);
     object data=app.GetImportFileData(file);
     doc=(ModelDoc2)app.LoadFile4(file,"r",data,ref error);
     if(doc==null){System.Environment.ExitCode=1;Console.WriteLine("Failed error="+error);continue;}
     var part=(IPartDoc)doc;
     var bodies=part.GetBodies2(0,false) as object[];
     var sheets=part.GetBodies2(1,false) as object[];
     int faces=0,cones=0,cylinders=0,tori=0;
     if(bodies!=null)foreach(IBody2 b in bodies){
      faces+=b.GetFaceCount();
      object[] list=b.GetFaces() as object[];
      if(list!=null)foreach(IFace2 f in list){
       ISurface surf=f.GetSurface() as ISurface;
       if(surf!=null && surf.IsCone())cones++;
       if(surf!=null && surf.IsCylinder())cylinders++;
       if(surf!=null && surf.IsTorus())tori++;
      }
     }
     int sheetFaces=0;
     if(sheets!=null)foreach(IBody2 sheet in sheets)sheetFaces+=sheet.GetFaceCount();
     bool allowSheets=System.IO.Path.GetFileNameWithoutExtension(file).EndsWith("_surface",StringComparison.OrdinalIgnoreCase);
     bool present=(bodies!=null&&bodies.Length!=0)||(allowSheets&&sheetFaces>0);
     if(!present||error!=0)System.Environment.ExitCode=1;
     Console.WriteLine("Result error="+error+" solids="+(bodies==null?0:bodies.Length)+" sheets="+(sheets==null?0:sheets.Length)+" faces="+faces+" sheetFaces="+sheetFaces+" cones="+cones+" cylinders="+cylinders+" tori="+tori);
    }catch(Exception e){System.Environment.ExitCode=1;Console.WriteLine("Error "+e.Message);}
    finally{if(doc!=null)app.CloseDoc(doc.GetTitle());}
   }
  }finally{if(!existing.Contains(pid) && app.GetDocumentCount()==0)app.ExitApp();}
 }
}
