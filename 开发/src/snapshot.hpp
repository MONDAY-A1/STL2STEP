#pragma once
#include "core.hpp"
// Private, same-build preview exchange. No STEP or source file is accepted
// here. Geometry is read only after the producer closes and renames the file.
namespace snapshot {
struct Header {uint32_t signature,vertices,triangles,faces;};
constexpr uint32_t id=0x31575653;
static_assert(sizeof(Tri)==12 && sizeof(FaceSpan)==8 && sizeof(Header)==16);
inline uint64_t bytes(const Header&h){
 return sizeof(Header)+24ull*h.vertices+sizeof(Tri)*uint64_t(h.triangles)+sizeof(FaceSpan)*uint64_t(h.faces);
}
inline bool sane(const Header&h){
 return h.signature==id&&h.vertices&&h.vertices<=6000000&&h.triangles&&
        h.triangles<=4000000&&h.faces&&h.faces<=1000000;
}
inline bool store(const fs::path&file,const Mesh&m,const FaceSpans&spans){
 if(m.p.size()>6000000||m.t.size()>4000000||spans.size()>1000000)return false;
 Header h{id,uint32_t(m.p.size()),uint32_t(m.t.size()),uint32_t(spans.size())};
 if(!sane(h))return false;
 auto temp=file;temp+=L".tmp";
 ofstream out(temp,ios::binary);
 if(!out)return false;
 out.write((const char*)&h,sizeof(h));
 // Keep exact doubles for marker projection, independent of Eigen alignment.
 for(const auto&v:m.p)out.write((const char*)v.data(),24);
 out.write((const char*)m.t.data(),m.t.size()*sizeof(Tri));
 out.write((const char*)spans.data(),spans.size()*sizeof(FaceSpan));
 out.close();
 error_code ec;
 if(out){fs::rename(temp,file,ec);if(!ec)return true;}
 fs::remove(temp,ec);return false;
}
inline void load(const fs::path&file,Mesh&m,FaceSpans&spans){
 auto check=[](bool ok){if(!ok)throw runtime_error("Incomplete model preview");};
 ifstream in(file,ios::binary);
 Header h{};
 check(bool(in.read((char*)&h,sizeof(h)))&&sane(h)&&bytes(h)==fs::file_size(file));
 m.p.resize(h.vertices);m.t.resize(h.triangles);spans.resize(h.faces);
 for(auto&v:m.p)check(bool(in.read((char*)v.data(),24))&&v.allFinite());
 check(bool(in.read((char*)m.t.data(),sizeof(Tri)*h.triangles)));
 check(bool(in.read((char*)spans.data(),sizeof(FaceSpan)*h.faces)));
 for(auto&tri:m.t)for(int v:tri)check(unsigned(v)<h.vertices);
 m.lo=m.hi=m.p.front();
 for(auto&v:m.p){m.lo=m.lo.cwiseMin(v);m.hi=m.hi.cwiseMax(v);}
 for(auto span:spans){
  check(unsigned(span.kind)<=10 && unsigned(span.triangles)<=h.triangles-m.kind.size());
  m.kind.insert(m.kind.end(),span.triangles,span.kind);
 }
 check(m.kind.size()==m.t.size());
}
}
