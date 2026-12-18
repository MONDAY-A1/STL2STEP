#define NOMINMAX
#include <windows.h>
#include <objbase.h>
#include "core.hpp"
#include "quality.hpp"
#include "diagnostics.hpp"
#include <psapi.h>
#include <shellapi.h>
#include <cstdlib>
#include <BRepCheck_Analyzer.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <TopoDS.hxx>
#include <iomanip>
#include <TopExp_Explorer.hxx>
int gui(vector<fs::path>);
#include "snapshot.hpp"
#include "roundtrip.hpp"
static fs::path statusPath;
static string stage;
static chrono::steady_clock::time_point stageStart;
static map<string,double> timings;
void progress(int n,const string&msg){
 if(stage!=msg){
  auto now=chrono::steady_clock::now();
  if(!stage.empty())timings[stage]+=chrono::duration<double>(now-stageStart).count();
  stage=msg;stageStart=now;
 }
 if(!statusPath.empty()){ofstream f(statusPath);f<<n<<" "<<msg;}
}
static double peak(){
 PROCESS_MEMORY_COUNTERS m{};GetProcessMemoryInfo(GetCurrentProcess(),&m,sizeof(m));return m.PeakWorkingSetSize/1048576.;
}
static fs::path uniqueName(fs::path p){
 auto f=p;for(int i=2;fs::exists(f);i++)f=p.parent_path()/(p.stem().wstring()+L"_"+to_wstring(i)+p.extension().wstring());
 return f;
}
static void save(const fs::path&f,const J&r){
 if(!f.empty()){ofstream out(f,ios::binary);if(!(out<<r.dump(2))||!out.flush())throw runtime_error("Cannot write report");}
 if(GetStdHandle(STD_OUTPUT_HANDLE)!=INVALID_HANDLE_VALUE)cout<<r.dump()<<endl;
}
// Keep each independent reader in its own address space. An exception in a
// native CAD reader must not discard other results in the same batch.
static J inspectSeparately(const fs::path&input,const Opt&o,bool retry=true){
 wchar_t exe[32768];DWORD n=GetModuleFileNameW(nullptr,exe,size(exe));
 if(!n||n>=size(exe))throw runtime_error("Cannot locate inspection worker");
 GUID guid{};if(FAILED(CoCreateGuid(&guid)))throw runtime_error("Cannot create job ID");
 wchar_t id[48];StringFromGUID2(guid,id,size(id));
 auto report=fs::temp_directory_path()/(wstring(L"STL2STEP_")+id+L".json");
 if(fs::exists(report))throw runtime_error("Temporary report already exists");
 wostringstream command;command.precision(17);
 command<<L"\""<<exe<<L"\" inspect \""<<fs::absolute(input).wstring()<<L"\" --report \""<<report.wstring()
        <<L"\" --unit "<<(o.scale==1?L"mm":L"in")<<L" --tolerance "<<o.tol;
 if(!o.constraints)command<<L" --no-constraints";
 auto cmd=command.str();
 STARTUPINFOW si{};si.cb=sizeof(si);PROCESS_INFORMATION pi{};
 if(!CreateProcessW(exe,cmd.data(),nullptr,nullptr,FALSE,CREATE_NO_WINDOW,nullptr,nullptr,&si,&pi))
  throw runtime_error("Cannot start inspection worker");
 CloseHandle(pi.hThread);
 DWORD code=3;
 WaitForSingleObject(pi.hProcess,INFINITE);GetExitCodeProcess(pi.hProcess,&code);CloseHandle(pi.hProcess);
 J result=J::value_t::discarded;
 {ifstream file(report,ios::binary);if(file)result=J::parse(file,nullptr,false);}
 error_code ec;fs::remove(report,ec);
 // One fresh read-only worker for an interrupted native reader. Never
 // retry a reported input error or any job that could publish a STEP.
 if(retry&&code==EXCEPTION_ACCESS_VIOLATION&&!result.is_object()){
  auto next=inspectSeparately(input,o,false);
  next["reader_retry_after_status"]=uint64_t(code);
  return next;
 }
 if(!result.is_object()||!result.contains("exit_code")||result["exit_code"]!=code)
  throw runtime_error("Inspection worker ended without a complete report. Status "+to_string(code));
 result["input"]=str(input);result["isolated_worker"]=true;
 return result;
}
static int run(vector<wstring> args){
 string mode=str(args[1]);Opt o;vector<fs::path> files;fs::path out,report;bool staged=false;double curveTolerance=curvedTarget;
 for(size_t i=2;i<args.size();i++){
  auto a=args[i];auto value=[&](){if(++i>=args.size())throw runtime_error("Missing argument");return args[i];};
  if(a==L"--tolerance")o.tol=stod(value());
  else if(a==L"--curve-tolerance"&&mode=="convert"){
   auto v=value();size_t n=0;curveTolerance=stod(v,&n);
   if(n!=v.size()||!(curveTolerance>=.0001&&curveTolerance<=10))throw runtime_error("Invalid curve tolerance");
  }
  else if(a==L"--unit"){auto v=value();if(v!=L"in"&&v!=L"mm")throw runtime_error("Expected mm/in");o.scale=v==L"in"?25.4:1;}
  else if(a==L"--gui-stage")staged=true;
  else if(a==L"--output")out=value();
  else if(a==L"--report")report=value();
  else if(a==L"--progress"){statusPath=value();if(statusPath.extension()!=L".progress"||!statusPath.filename().wstring().starts_with(L"STL2STEP_")||!fs::equivalent(statusPath.parent_path(),fs::temp_directory_path()))throw runtime_error("Invalid progress location");}
  else if(a==L"--industrial"&&mode=="convert")o.industrial=true;
  else if(a==L"--freeform"&&mode=="convert")o.industrial=false;
  else if(a==L"--quick"&&mode=="convert")o.quick=true;
  else if(a==L"--quick-patch"&&mode=="convert")o.quick=o.quickPatch=true;
  else if(a==L"--keep-surfaces"&&mode=="convert")o.keepSurfaces=true;
  else if(a==L"--no-constraints")o.constraints=false;
  else if(a.starts_with(L"--"))throw runtime_error("Unknown option");
  else files.push_back(a);
 }
 if(o.quick)o.keepSurfaces=false; // Independent face retention is already built into quick mode.
 if(files.empty()||!(o.tol>=.0001&&o.tol<=10))throw runtime_error("Invalid arguments");
 // Limit this private mode to the UI job directory and fixed filenames.
 if(staged){
  auto job=statusPath;job.replace_extension();
  if(mode!="convert"||files.size()!=1||statusPath.empty()||out!=job/L"model.step"||
     report!=job/L"job.json"||!fs::is_directory(job)||!fs::is_empty(job))
   throw runtime_error("Invalid GUI job location");
 }
 if(mode=="compare"&&files.size()!=2)throw runtime_error("compare original.step rebuilt.step");
 if(mode=="convert"&&files.size()>1&&(!report.empty()||(!out.empty()&&!fs::is_directory(out))))throw runtime_error("Batch requires existing output directory");
 if(mode!="convert"&&mode!="inspect"&&mode!="compare"&&mode!="diagnose")throw runtime_error("Unknown mode");
 if(!report.empty()&&(_wcsicmp(report.extension().c_str(),L".json")!=0||fs::exists(report)))throw runtime_error("Report must be a new .json file");
 if(mode=="diagnose"){
  if(!out.empty())throw runtime_error("diagnose uses --report, not --output");
  auto summary=diagnostic::summarizeAll(files);
  save(report,summary);return summary["exit_code"].get<int>();
 }
 J batch=J::array();int status=0;
 for(auto f:files){
  auto start=chrono::steady_clock::now();
  J j={{"version",version},{"input",str(f)},{"tolerance_mm",o.tol},{"scale",o.scale},{"constraints",o.constraints}};
  int code=3;fs::path dst,partial;bool written=false;
  try{
   timings.clear();stage.clear();progress(3,"read");
   if(mode=="inspect"&&files.size()>1){
    progress(5,"worker");j=inspectSeparately(f,o);
    code=j.at("exit_code").get<int>();
   }else if(mode=="compare"){
    auto a=readStep(files[0]),b=readStep(files[1]);auto x=describe(a,false),y=describe(b,false);
    auto u=triangulate(a,o.tol*.25),v=triangulate(b,o.tol*.25);
    j["meshing_deflection_mm"]=clamp(o.tol*.05,.0005,.02);
    V d=(v.lo+v.hi-u.lo-u.hi)/2;
    x["min_mm"]=xyz(u.lo);x["max_mm"]=xyz(u.hi);y["min_mm"]=xyz(v.lo);y["max_mm"]=xyz(v.hi);
    j["alignment"]="trimmed_mesh_center";for(auto&p:u.p)p+=d;
    j["quality_delta"]=qualityDelta(x.at("quality"),y.at("quality"));j["reference"]=x;j["reconstructed"]=y;j["translation_mm"]=xyz(d);
    j["distance"]=compare(u,v,60000).json();j["coverage"]=coverage(u,v,o.tol);
    double vol=x["volume_mm3"];if(abs(vol)>1e-12)j["volume_error_pct"]=abs(y["volume_mm3"].get<double>()/vol-1)*100;
    int hits=0;for(auto&[k,num]:x["types"].items())hits+=min(num.get<int>(),y["types"].value(k,0));
    j["type_count_overlap_pct"]=100.*hits/max(1,x["faces"].get<int>());code=0;
   }else if(mode=="inspect"){
    if(_wcsicmp(f.extension().c_str(),L".stl")==0)j["mesh"]=loadStl(f,o.scale).info();
    else j["step"]=describe(readStep(f));code=0;
   }else{
    if(_wcsicmp(f.extension().c_str(),L".stl")!=0)throw runtime_error("STL required");
    j["industrial_priority"]=o.industrial;
    j["curve_tolerance_mm"]=curveTolerance;
    j["arc_fit_mm"]={{"preferred",arcPreferred},{"maximum",arcLimit}};
    if(o.quick)j["quick_mode"]=o.quickPatch?"planar_patch":"open";
    j["keep_surfaces"]=o.keepSurfaces;j["step_written"]=false;j["readback_completed"]=false;
    dst=out.empty()||fs::is_directory(out)?(out.empty()?f.parent_path():out)/(f.stem().wstring()+L"_rebuilt.step"):out;
    if(_wcsicmp(dst.extension().c_str(),L".step")&&_wcsicmp(dst.extension().c_str(),L".stp"))throw runtime_error("Expected .step or .stp output");
    dst=uniqueName(dst);
    auto m=loadStl(f,o.scale);j["mesh"]=m.info();
    progress(10,"input_check");
    // Input warnings and post-import topology warnings are distinct.
    bool inputWarning=m.nonman>0||m.open>0;

    progress(15,"segment");auto parts=m.parts();j["component_count"]=parts.size();if(parts.size()>512)throw runtime_error("Too many disconnected components");
    vector<Shape> items;bool approx=false,hasLoft=false,recovered=false;int omitted=0,kept=0;
    int missingRegions=0,patchedRegions=0,droppedParts=0;
    size_t skippedTriangles=0,patchedTriangles=0;
    double sourceArea=0,skippedArea=0,patchedArea=0;
    if(o.quick)progress(22,"quick");
    bool allClosed=true;map<int,string> faceNames;int faceIndex=0;
    for(auto&piece:parts){
     j["parts"].push_back(J::object());auto&info=j["parts"].back();
     int adjusted=0;Shape s;bool integrated=false;
     auto make=[&](Mesh&mesh,J&entry){
      // The screw test uses unprojected vertices. A miss leaves the original path untouched.
      if(auto body=screwSweep(mesh,o,entry);!body.IsNull())return body;
      adjusted=o.constraints?constrain(mesh,o.tol):0;
      return o.quick?quickRebuild(mesh,o,entry):rebuild(mesh,o,entry);
     };
     if(!m.nonman&&(piece.open||piece.p.size()>=96))try{
      Mesh trial=piece;J fixes=J::object(),entry=J::object();
      if(trial.open)mendCracks(trial,fixes);
      if(!trial.open)smoothSpikes(trial,fixes);
      if(!fixes.empty()){
       Shape r=make(trial,entry);
       if(!r.IsNull()&&!entry.contains("recovery")&&!entry.value("omitted_regions",0)&&!entry.value("patched_regions",0)){
        r=integrate(r,trial,o,entry);
        if(validSolid(r)){
         s=r;piece=move(trial);entry["mesh_repair"]=fixes;info=move(entry);
         integrated=true;approx=true;
        }
       }
      }
     }catch(const Standard_Failure&){}catch(const runtime_error&){}
     if(s.IsNull())s=make(piece,info);
     allClosed&=!piece.open&&!piece.nonman;
     if(!integrated&&!s.IsNull())s=integrate(s,piece,o,info);
     // Before accepting an incomplete quick shell, try one full reconstruction
     // on bounded, closed components. Keep only a compact, complete solid.
     if(o.quick&&!piece.open&&!m.nonman&&piece.t.size()>=48&&piece.t.size()<=16000&&
        !info.contains("mesh_repair")&&!validSolid(s))try{
      Opt exact=o;exact.quick=exact.quickPatch=false;
      J full=J::object();auto body=rebuild(piece,exact,full);
      if(!body.IsNull()&&!full.contains("recovery")){
       body=integrate(body,piece,exact,full);
       int faces=0;for(TopExp_Explorer it(body,TopAbs_FACE);it.More();it.Next())faces++;
       if(validSolid(body)&&faces<=max(12,int(piece.t.size()/8))&&full.value("max_seam_mm",0.)<=.005){
        full["quick_closure_retry"]={{"previous_omissions",info.value("omitted_regions",0)},
                                    {"previous_patches",info.value("patched_regions",0)}};
        for(auto key:{"omitted_regions","patched_regions","omitted_triangles","patched_triangles","omitted_area_mm2","patched_area_mm2"})full[key]=0;
        full["source_area_mm2"]=accumulate(piece.area.begin(),piece.area.end(),0.);
        full["kept_triangles"]=piece.t.size();
        info=move(full);s=body;
       }
      }
     }catch(const Standard_Failure&){}catch(const runtime_error&){}
     info["source_triangles"]=piece.t.size();info["constrained_vertices"]=adjusted;
     if(o.quick){
      missingRegions+=info.at("omitted_regions").get<int>();patchedRegions+=info.at("patched_regions").get<int>();
      skippedTriangles+=info.at("omitted_triangles").get<size_t>();patchedTriangles+=info.at("patched_triangles").get<size_t>();
      sourceArea+=info.at("source_area_mm2").get<double>();skippedArea+=info.at("omitted_area_mm2").get<double>();
      patchedArea+=info.at("patched_area_mm2").get<double>();
      if(s.IsNull()){++droppedParts;continue;}
     }
     if(info.contains("recovery")){
      recovered=true;omitted+=info.at("recovery").at("omitted_faces").get<int>();
      kept+=info.at("recovery").at("kept_faces").get<int>();
     }
     if(info.contains("helix")){
      auto&feature=info.at("helix");ostringstream name;
      name<<"Helical sweep "<<(feature["handedness"]=="right"?"RH":"LH")
          <<" lead "<<setprecision(7)<<feature.at("lead_mm").get<double>()<<" mm";
      if(feature.contains("pitch_mm"))name<<" pitch "<<feature.at("pitch_mm").get<double>()<<" mm";
      for(TopExp_Explorer it(s,TopAbs_FACE);it.More();it.Next(),++faceIndex)
       if(BRepAdaptor_Surface(TopoDS::Face(it.Current())).GetType()==GeomAbs_BSplineSurface)
        faceNames[faceIndex]=name.str();
     }else for(TopExp_Explorer it(s,TopAbs_FACE);it.More();it.Next())++faceIndex;
     approx|=info.value("layout_relaxed",false)||info.value("trim_repair",false)||info.value("closed_region_retry",false);
     hasLoft|=info.value("loft_faces",0)>0||info.contains("helix");approx|=info.value("loft_faces",0)>0||info.value("spline_vertex_residual_mm",0.)>0||info.value("max_seam_mm",0.)>o.tol;items.push_back(s);
    }
    if(o.quick){
     j["quick_summary"]={{"omitted_regions",missingRegions},{"patched_regions",patchedRegions},
        {"omitted_components",droppedParts},{"kept_triangles",m.t.size()-skippedTriangles-patchedTriangles},
        {"omitted_triangles",skippedTriangles},{"patched_triangles",patchedTriangles},
        {"source_area_mm2",sourceArea},{"omitted_area_mm2",skippedArea},{"patched_area_mm2",patchedArea},
        {"retained_source_area_pct",clamp(100.*(sourceArea-skippedArea-patchedArea)/sourceArea,0.,100.)},
        {"warning_zh","快速成型仅供外形参考，可能缺面或含近似补面，需复核"}};
     if(items.empty())throw runtime_error("No usable surfaces for quick mode");
     approx=true;
    }
    Shape body=combine(items);
    progress(65,"check");bool solid=!recovered&&validSolid(body)&&allClosed;
    approx|=inputWarning;
    if(recovered)j["surface_recovery"]={{"kept_faces",kept},{"omitted_faces",omitted},
          {"warning_zh","原壳体未通过检查，仅保留有效曲面供复核，可能缺面"}};
    if(o.quick){
     if(missingRegions||patchedRegions)solid=false;
     dst=uniqueName(dst.parent_path()/(dst.stem().wstring()+(solid?L"_quick.step":L"_quick_surface.step")));
    }else if(!solid)dst=uniqueName(dst.parent_path()/(dst.stem().wstring()+(recovered?L"_review_surface.step":L"_surface.step")));
    partial=dst;partial+=L"."+to_wstring(GetCurrentProcessId())+L".tmp";
    progress(75,"write");writeStep(body,partial,false,&faceNames);j["step_written"]=true;
    if(staged){
     progress(80,"preview");
     // A draft is for display only. Validation always reads the STEP stream.
     try{
      FaceSpans spans;int regular=0;
      auto viewMesh=hasLoft?verifyLoft(body,.08,regular,&spans):triangulate(body,.08,&spans);
      j["preview_available"]=snapshot::store(dst.parent_path()/L"draft.view",viewMesh,spans);
     }catch(...){j["preview_available"]=false;}
    }
    progress(85,"verify");j["verification_check"]="step_import";
    auto back=roundtrip::verify(body,partial,solid,recovered,o.tol,j);
    auto data=describe(back,false);j["result"]=data;
    if(solid&&!data.at("solid_valid").get<bool>())throw runtime_error("Invalid STEP topology after import");
    if(j.contains("topology_repair"))approx=true;
    J warnings=J::array();
    j["verification_check"]="features";
    verifyCountersinks(back,j.at("parts"),o.tol);
    j["verification_check"]="surface_quality";
    const auto& q=data.at("quality");
    const auto& panels=q.at("faceted_panels");
    // Advisory only. Geometry reduction is not a topology failure.
    J flags=J::array();
    if(q.at("bilinear_splines").at("faces").get<int>()>0)flags.push_back("bilinear_splines");
    if(panels.at("largest_cluster_faces").get<int>()>=8&&panels.at("face_pct").get<double>()>15.)
     flags.push_back("large_faceted_cluster");
    if(m.t.size()>24&&data.at("faces").get<size_t>()>=m.t.size())flags.push_back("no_face_reduction");
    if(!flags.empty()){
     approx=true;
     j["surface_quality_warning"]={{"reasons",flags},{"message_zh","碎面较多，建议复核，可导出"}};
    }
    approx|=panels.at("faces").get<int>()>0;
    // Only the optional verification mesh and deviation calculation can
    // fail here. The STEP has already passed the mandatory B-Rep checks.
    bool over=false,measured=false;
    auto unavailable=[&](bool mesh,const char*detail){
     warnings.push_back({{"check",mesh?"remesh":"deviation"},
                         {"reason",mesh?"verification_mesh_unavailable":"deviation_unavailable"},
                         {"message_zh",mesh?"验证网格生成失败，偏差未测量":"偏差测量未完成"}});
     if(detail)warnings.back()["detail"]=detail;
    };
    j["verification_check"]="remesh";progress(90,"remesh");int regular=0;
    FaceSpans spans;auto capture=staged?&spans:nullptr;
    optional<Mesh> verification;
    try{
     auto mesh=hasLoft?verifyLoft(back,o.tol*.25,regular,capture):triangulate(back,o.tol*.25,capture);
     if(mesh.t.empty())throw runtime_error("Empty verification mesh");
     verification.emplace(move(mesh));
    }catch(const Standard_Failure&e){unavailable(true,e.GetMessageString());}
     catch(const runtime_error&e){unavailable(true,e.what());}
    j["verification_mesh_status"]=verification?"complete":"unavailable";
    j["verification_triangles"]=verification?verification->t.size():0;
    if(verification){
     const auto&checkMesh=*verification;
     if(staged){
      try{j["readback_preview"]=snapshot::store(dst.parent_path()/L"checked.view",checkMesh,spans);}
      catch(...){j["readback_preview"]=false;}
     }
     j["verification_faces_adaptive"]=regular;
     j["meshing_deflection_mm"]=clamp(o.tol*.05,.0005,.02);
     j["result"]["min_mm"]=xyz(checkMesh.lo);j["result"]["max_mm"]=xyz(checkMesh.hi);
     j["verification_check"]="deviation";progress(95,"deviation");
     try{
      J markers;auto dif=compare(m,checkMesh,50000,o.tol,&markers,curveTolerance);
      if(!isfinite(dif.forward.mx)||!isfinite(dif.reverse.mx))throw runtime_error("Non-finite deviation");
      j["distance_to_mesh"]=dif.json();j["deviation_markers"]=move(markers);
      over=j.at("deviation_markers").value("over_samples",0)>0;
      j["over_tolerance"]=over;measured=true;
     }catch(const Standard_Failure&e){unavailable(false,e.GetMessageString());}
      catch(const runtime_error&e){unavailable(false,e.what());}
    }
    j["measurement_status"]=measured?"complete":"unavailable";
    J reasons=J::array();
    for(auto&w:warnings)reasons.push_back(w.at("reason"));
    if(j.contains("topology_repair"))reasons.push_back("step_repaired");
    if(o.quick)reasons.push_back("quick_reference");
    if(missingRegions)reasons.push_back("omitted_regions");
    if(patchedRegions)reasons.push_back("approximate_planar_patches");
    if(m.open)reasons.push_back("input_open_edges");
    if(m.nonman)reasons.push_back("input_non_manifold_edges");
    if(over)reasons.push_back("mesh_distance_exceeds_target");
    if(!solid&&(!o.quick||!data.at("solid_valid").get<bool>()))reasons.push_back("open_surface");
    if(recovered)reasons.push_back("shell_check_failed");
    if(omitted)reasons.push_back("omitted_invalid_faces");
    if(!flags.empty())reasons.push_back("surface_quality_warning");
    if(panels.at("faces").get<int>())reasons.push_back("possible_faceted_strip");
    for(auto&part:j["parts"]){
     if(part.contains("trim_repair"))reasons.push_back("trim_repaired");
     if(part.contains("layout_retry"))reasons.push_back("surface_layout_retry");
     if(part.contains("closed_region_retry"))reasons.push_back("closed_region_retry");
     if(part.contains("mesh_repair"))reasons.push_back("source_mesh_repaired");
     if(part.value("layout_relaxed",false))reasons.push_back(part.contains("max_cylinder_error_mm")?
       "cylinder_layout_relaxed":part.contains("max_cone_error_mm")?"cone_layout_relaxed":part.contains("torus_fit_max_mm")||part.contains("sphere_fit_max_mm")?"primitive_layout_relaxed":"tangent_layout_relaxed");
     if(part.value("loft_faces",0)>0)reasons.push_back("section_loft");
     if(part.value("spline_vertex_residual_mm",0.)>0)reasons.push_back("fitted_freeform");
     if(part.value("max_seam_mm",0.)>o.tol)reasons.push_back("seam_exceeds_target");
    }
    j["review_reasons"]=reasons;
    code=!solid?2:over||approx?1:0;
    j["quality"]=o.quick?(solid?"quick_solid":"quick_surface"):recovered?"review_surfaces":!solid?"surface":code==1?"approximate":"within_mesh_tolerance";
    if(!warnings.empty()){
     j["verification_warnings"]=warnings;
     j["quality"]="unmeasured_review";
     j["warning_zh"]=verification?"拓扑验证通过，偏差未测量，请在 CAD 软件中复核。":
       "拓扑验证通过，验证网格生成失败，无法评估拟合精度，请在 CAD 软件中复核。";
     code=2;
     auto suffix=L"_unmeasured_review.step";
     dst=uniqueName(dst.parent_path()/(dst.stem().wstring()+suffix));
    }
    j["verification_check"]="complete";progress(99,"publish");
    if(!MoveFileW(partial.c_str(),dst.c_str()))throw runtime_error("Cannot publish STEP");
    written=true;
    if(staged)j["candidate"]=str(dst.filename());else j["output"]=str(dst);
    progress(100,"done");
   }
  }catch(const Standard_Failure&e){j["error"]=e.GetMessageString()?e.GetMessageString():"CAD error";code=3;}
   catch(const exception&e){j["error"]=e.what();code=3;}
   catch(...){j["error"]="Unexpected CAD failure";code=3;}
  if(code==3&&!j.contains("diagnostic")){
   j["failed_stage"]=stage;
   j["diagnostic"]=diagnostic::failure(stage,j.value("error",string{}));
  }
  if(j.contains("mesh")){
   auto&mesh=j["mesh"];j["input_status"]=diagnostic::check(mesh);
   auto&warnings=j["input_warnings"]=J::array();
   if(mesh.value("open_edges",0))warnings.push_back("open_edges");
   if(mesh.value("non_manifold",0))warnings.push_back("non_manifold_edges");
  }
  if(mode=="convert"){
   j["step_published"]=written&&!staged;
   j["validation_status"]=(written||stage=="publish")?(j.contains("verification_warnings")?"warning":"passed"):
                           diagnostic::validationStage(stage)?"failed":"not_run";
   if(staged)j["export_pending"]=written;
   progress(100,"done");j["stage_seconds"]=timings;
  }
  if(!written&&!partial.empty()){error_code ec;fs::remove(partial,ec);}
  j["exit_code"]=code;j["seconds"]=chrono::duration<double>(chrono::steady_clock::now()-start).count();if(!j.contains("peak_MiB"))j["peak_MiB"]=peak();
  status=max(status,code);batch.push_back(j);
  if(mode=="convert"&&report.empty()){if(dst.empty())dst=f;dst.replace_extension(".json");save(uniqueName(dst),j);}
  if(mode=="compare")break;
 }
 if(!report.empty()||mode!="convert")save(report,batch.size()==1?batch.at(0):batch);return status;
}
int WINAPI wWinMain(HINSTANCE,HINSTANCE,LPWSTR,int){
 SetErrorMode(SEM_FAILCRITICALERRORS|SEM_NOGPFAULTERRORBOX);
 int n;auto av=CommandLineToArgvW(GetCommandLineW(),&n);vector<wstring> a(av,av+n);LocalFree(av);
 try{
  if(n==1||a[1]==L"gui"||!_wcsicmp(fs::path(a[1]).extension().c_str(),L".stl")||fs::is_directory(a[1])){
   vector<fs::path> files;for(int i=1;i<n;i++)if(a[i]!=L"gui")files.emplace_back(a[i]);return gui(files);
  }
  if(a[1]==L"--help"){cout<<"STL2STEP convert file.stl ... [--tolerance 0.02] [--curve-tolerance 0.10] [--unit mm|in] [--output file.step] [--report new.json] [--no-constraints] [--industrial | --freeform] [--keep-surfaces | --quick | --quick-patch]\ninspect files... | compare original.step rebuilt.step | diagnose reports.json ... [--report new.json]"<<endl;return 0;}
  return run(a);
 }catch(const exception&e){cerr<<e.what()<<endl;return 3;}
}
