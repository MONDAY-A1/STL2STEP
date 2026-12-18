#pragma once
#include "core.hpp"

// Diagnostics operate on job states only. No model is opened by diagnose.
namespace diagnostic {
inline string label(const string& step){
 static const map<string,string> names={
  {"quick","快速成型"},{"preview","生成重建预览"},{"read","读取文件"},{"input_check","输入检查"},{"segment","划分区域"},{"fit","拟合几何"},
  {"loft","截面放样"},{"analytic","识别解析面"},{"blend","识别圆角"},{"residual","检查剩余区域"},
  {"merge","合并曲面区域"},{"surface","拟合曲面"},{"refit","约束公共边"},{"seam","重建接缝"},
  {"shell_check","曲面连接检查"},{"remesh","验证曲面网格"},{"deviation","测量双向偏差"},
  {"sew","缝合曲面"},{"check","检查拓扑"},{"write","写入 STEP"},{"verify","回读验证"},
  {"recover","筛选可用曲面"},{"countersinks","重建锥形沉孔"},{"publish","保存结果"},{"done","完成"},{"report","读取报告"},{"worker","运行进程"}
 };
 auto it=names.find(step);return it==names.end()?"处理中":it->second;
}
inline bool validationStage(const string&s){
 return s=="verify"||s=="remesh"||s=="deviation";
}
inline J failure(const string& stage,const string& error){
 string id="conversion_error",message="任务未完成";
 if(error.starts_with("Non-manifold input")){
  id="input_topology";message="输入网格未通过拓扑检查";
 }else if(error.starts_with("No valid surface reconstruction")){
  id="surface_rejected";message="内核未得到通过检查的曲面组合";
 }else if(error=="Invalid STEP topology after import"){
  id="roundtrip_error";message="STEP 已写出并成功读回，回读后的拓扑有效性检查未通过";
 }else if(error=="STEP import failed"||error=="Empty STEP"){
  id="roundtrip_error";message="STEP 已写出，但未能重新读取有效模型";
 }else if(error=="No usable surfaces for quick mode"){
  id="quick_no_surface";message="未找到可保留的主体曲面，请尝试常规重建";
 }else if(error.starts_with("Too many faceted")){
  id="quality_rejected";message="结果未通过碎面检查";
 }else if(error.starts_with("Too many disconnected")){
  id="component_limit";message="输入分量超过程序上限";
 }else if(stage=="recover"){
  id="recovery_failed";message="未找到可单独导出的有效曲面";
 }else if(stage=="input_check"){
  id="input_rejected";message="输入未通过检查";
 }else if(stage=="read"){
  id="read_error";message="无法读取文件或文件内容不完整";
 }else if(stage=="remesh"){
  id="roundtrip_error";message="STEP 已读回，验证网格生成中断";
 }else if(stage=="deviation"){
  id="roundtrip_error";message="STEP 已读回，偏差测量未完成";
 }else if(validationStage(stage)){
  id="roundtrip_error";message="STEP 回读验证未通过";
 }else if(stage=="publish"||stage=="write"){
  id="write_error";message="结果未能保存";
 }else if(stage=="report"){
  id="invalid_report";message="无法读取任务报告";
 }else if(stage=="worker"){
  id="worker_error";message="工作进程未返回完整报告";
 }
 if(stage!="publish"&&stage!="write"&&stage!="report"&&stage!="worker"&&
    error!="Cannot read STL"&&error!="Expected .step or .stp output"&&error!="STL required")
  message+="。模型可能损坏或过于复杂";
 return {{"code",id},{"stage",stage},{"stage_zh",label(stage)},{"message_zh",message}};
}
inline string check(const J& mesh){
 if(mesh.value("non_manifold",0)>0)return "non_manifold_input";
 if(mesh.value("open_edges",0)>0)return "open_input";
 return "readable";
}
inline J summarize(const fs::path& file){
 if(_wcsicmp(file.extension().c_str(),L".json")!=0)throw runtime_error("Expected a JSON job report");
 ifstream stream(file,ios::binary);
 if(!stream)throw runtime_error("Cannot open job report");
 auto row=J::parse(stream,nullptr,false);
 if(!row.is_object()||!row.contains("input")||!row.at("input").is_string()||
    !row.contains("exit_code")||!row.at("exit_code").is_number_integer())
  throw runtime_error("Expected a single job report");
 int status=row.at("exit_code").get<int>();
 string stage=row.value("failed_stage",string{}),error=row.value("error",string{});
 J summary={{"source",str(file)},{"input",row["input"]},{"job_version",row.value("version","unknown")},
            {"job_exit_code",status},{"seconds",row.value("seconds",0.)},{"peak_MiB",row.value("peak_MiB",0.)},
            {"reported_output",row.contains("output")&&status<3}};
 for(auto k:{"step_written","readback_completed","validation_status","verification_check","step_published","verification_warnings","topology_check","verification_mesh_status","measurement_status","roundtrip_attempts","topology_repair"})
  if(row.contains(k))summary[k]=row.at(k);
 if(status>=3){
  summary["failed_stage"]=stage;
  // Keep the recorded stage verbatim. Older versions shared progress labels
  // across multiple checks. Their human-readable category comes from the error.
  auto d=failure(stage,error);
  if(stage=="read" && d["code"]=="input_topology")d=failure("input_check",error);
  if(stage=="seam" && d["code"]=="surface_rejected")
   d["stage_zh"]="曲面连接及检查";
  summary["diagnostic"]=d;
 }else if(row.contains("review_reasons"))summary["review_reasons"]=row["review_reasons"];
 return summary;
}
inline J summarizeAll(const vector<fs::path>& files){
 J report={{"version",version},{"operation","diagnose"},{"reports",J::array()},
           {"unreadable",0},{"recorded_failures",0},{"failure_counts",J::object()}};
 for(const auto&path:files){
  try{
   J entry=summarize(path);
   if(entry.contains("diagnostic")){
    auto id=entry["diagnostic"]["code"].get<string>();auto&counts=report["failure_counts"];
    counts[id]=counts.value(id,0)+1;
    report["recorded_failures"]=report.at("recorded_failures").get<int>()+1;
   }
   report["reports"].push_back(entry);
  }catch(const exception&e){
   report["reports"].push_back({{"source",str(path)},{"diagnostic",failure("report",e.what())}});
   report["unreadable"]=report.at("unreadable").get<int>()+1;
  }
 }
 report["exit_code"]=report["unreadable"]==0?0:3;
 return report;
}
}
