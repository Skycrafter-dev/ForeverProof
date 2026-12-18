// Differential vectors for the geometry layer (gm_*.cpp, geometry_helpers.cpp).
// Each line: <name> <input words...> ; <output words...>   (hex; floats as raw bits)
// To add a function: add a CASE(...) block below and the matching entry in
// Tests/GmVectors.lean. Inputs are random; keep the same input order on both sides.
#include "engine/core/gm_types.h"
#include "engine/core/binary32_math.h"
#include "engine/physics/geometry/geometry_helpers.h"
#include "engine/physics/geometry/physics_tolerances.h"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <random>
#include <vector>
#include <string>

static std::mt19937_64 rng(4242);
static uint32_t bits(float f){uint32_t b;std::memcpy(&b,&f,4);return b;}
static float fl(uint32_t b){float f;std::memcpy(&f,&b,4);return f;}

// ---- random inputs -------------------------------------------------------
static float rf(){
  std::uniform_real_distribution<double> u(-1,1);
  switch(rng()%8){
    case 0: return (float)(u(rng)*1000);
    case 1: return (float)(u(rng)*1e-3);
    case 2: return 0.0f;
    case 3: return (float)(u(rng)*2);
    case 4: return fl(0x80000000u);                 // -0
    default: return (float)u(rng);
  }}
static GmVec3 rv(){ return {rf(),rf(),rf()}; }
static GmVec3 runit(){ GmVec3 v=rv(); float l=std::sqrt(v.x*v.x+v.y*v.y+v.z*v.z); if(l<1e-6f) return {0,1,0}; return {v.x/l,v.y/l,v.z/l}; }
static GmQuat rq(){ GmQuat q{rf(),rf(),rf(),rf()}; if(rng()%2){ float l=std::sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z); if(l>1e-6f){q.w/=l;q.x/=l;q.y/=l;q.z/=l;} } return q; }
static GmMat3 rm(){ GmMat3 m; if(rng()%2){ m.basisX=rv(); m.basisY=rv(); m.basisZ=rv(); } else { GmQuat q=rq(); m.Set(q);} return m; }
static GmIso4 riso(){ GmIso4 t; t.rotation=rm(); t.translation=rv(); return t; }

// ---- output --------------------------------------------------------------
struct Line { std::string name; std::vector<uint32_t> in, out; };
static void w(std::vector<uint32_t>& o, float f){ o.push_back(bits(f)); }
static void w(std::vector<uint32_t>& o, uint32_t u){ o.push_back(u); }
static void w(std::vector<uint32_t>& o, const GmVec3& v){ w(o,v.x); w(o,v.y); w(o,v.z); }
static void w(std::vector<uint32_t>& o, const GmQuat& q){ w(o,q.w); w(o,q.x); w(o,q.y); w(o,q.z); }
static void w(std::vector<uint32_t>& o, const GmVec4& q){ w(o,q.x); w(o,q.y); w(o,q.z); w(o,q.w); }
static void w(std::vector<uint32_t>& o, const GmMat3& m){ w(o,m.basisX); w(o,m.basisY); w(o,m.basisZ); }
static void w(std::vector<uint32_t>& o, const GmIso4& t){ w(o,t.rotation); w(o,t.translation); }
static void emit(const Line& l){
  printf("%s", l.name.c_str());
  for(auto x: l.in) printf(" %08x", x);
  printf(" ;");
  for(auto x: l.out) printf(" %08x", x);
  printf("\n");
}
#define CASE(NAME) for(int i=0;i<n;i++){ Line L; L.name=NAME; auto& IN=L.in; auto& OUT=L.out; (void)IN; (void)OUT;
#define END emit(L); }

// ---- extra generators (added for the geometry port) ----
static GmVec4 rv4(){ return {rf(),rf(),rf(),rf()}; }
static GmVec4 rv4near(const GmVec4& a){ GmVec4 b=a; float e=(float)((int)(rng()%21)-10)*1e-6f; if(rng()%2){ b.x=a.x*(1+e); b.y=a.y*(1+e); b.z=a.z*(1+e); b.w=a.w*(1+e*5); } return b; }
static GmVec3 rvNear(const GmVec3& a){ if(rng()%3==0) return rv(); float e=(float)((int)(rng()%21)-10)*1e-6f; return {a.x*(1+e),a.y*(1+e),a.z*(1+e)}; }
static float rb(){ return rng()%3==0 ? rf() : (float)(rng()%1001)/1000.0f; }
static GmSpring<float> rsp(){ GmSpring<float> s; s.stiffness=(rng()%2)?std::fabs(rf()):rf(); s.damping=rf(); s.value=rf(); s.target=rf(); s.velocity=rf(); return s; }
static void w(std::vector<uint32_t>& o, const GmSpring<float>& s){ w(o,s.stiffness); w(o,s.damping); w(o,s.value); w(o,s.target); w(o,s.velocity); }

int main(int argc,char**argv){
  int n = argc>1?atoi(argv[1]):2000;

  // ---- GmMath (geometry_helpers.cpp) ----
  CASE("GmMath.dot") { GmVec3 a=rv(),b=rv(); w(IN,a); w(IN,b); w(OUT,GmMath::Dot(a,b)); } END
  CASE("GmMath.cross") { GmVec3 a=rv(),b=rv(); w(IN,a); w(IN,b); w(OUT,GmMath::Cross(a,b)); } END
  CASE("GmMath.normalizeOr") { GmVec3 a=rv(),b=rv(); float e=rf(); w(IN,a); w(IN,b); w(IN,e); w(OUT,GmMath::NormalizeOr(a,b,e)); } END
  CASE("GmMath.transformPoint") { GmIso4 t=riso(); GmVec3 p=rv(); w(IN,t); w(IN,p); w(OUT,GmMath::TransformPoint(t,p)); } END
  CASE("GmMath.multiplyByTranspose") { GmMat3 a=rm(),b=rm(); w(IN,a); w(IN,b); w(OUT,GmMath::MultiplyByTranspose(a,b)); } END
  CASE("GmMath.nearlyEqual") { float a=rf(),b=rf(); if(i%2) b=a*(1+(float)((int)(rng()%21)-10)*1e-6f); w(IN,a); w(IN,b); w(OUT,(uint32_t)GmMath::NearlyEqual(a,b)); } END

  // ---- ADD NEW CASES BELOW (keep names in sync with Tests/GmVectors.lean) ----

  // ---- geometry port: gm_vector / gm_matrix / gm_quaternion / gm_transform ----
  CASE("Vec4.planeEqIsNearlyEqual") { GmVec4 a; if(i%3==0){ GmVec3 n=runit(); a={n.x,n.y,n.z,rf()}; } else a=rv4(); GmVec4 b=(i%2)?rv4near(a):rv4(); float nd=rf(), dt=rf(); w(IN,a); w(IN,b); w(IN,nd); w(IN,dt); w(OUT,(uint32_t)a.PlaneEqIsNearlyEqual(b,nd,dt)); } END
  CASE("Vec4.planeEqMult") { GmVec4 v=rv4(); GmIso4 t=riso(); w(IN,v); w(IN,t); GmVec4 r=v; r.PlaneEqMult(t); w(OUT,r); } END
  CASE("Vec3.zero") { GmVec3 r=GmVec3::Zero(); w(OUT,r); } END
  CASE("Vec3.zeroForComputeCorpusForces") { GmVec3 r=GmVec3::ZeroForComputeCorpusForces(); w(OUT,r); } END
  CASE("Vec3.dot") { GmVec3 a=rv(),b=rv(); w(IN,a); w(IN,b); w(OUT,a.Dot(b)); } END
  CASE("Vec3.component") { GmVec3 a=rv(); GmAxis ax=(GmAxis)(rng()%3); w(IN,a); w(IN,(uint32_t)ax); w(OUT,a.Component(ax)); } END
  CASE("Vec3.lengthSquaredForCollision") { GmVec3 a=rv(); w(IN,a); w(OUT,a.LengthSquaredForCollision()); } END
  CASE("Vec3.lengthSquaredYXZ") { GmVec3 a=rv(); w(IN,a); w(OUT,a.LengthSquaredYXZ()); } END
  CASE("Vec3.negated") { GmVec3 a=rv(); w(IN,a); w(OUT,a.Negated()); } END
  CASE("Vec3.opSub") { GmVec3 a=rv(),b=rv(); w(IN,a); w(IN,b); w(OUT,a-b); } END
  CASE("Vec3.cross") { GmVec3 a=rv(),b=rv(); w(IN,a); w(IN,b); w(OUT,a.Cross(b)); } END
  CASE("Vec3.subtractForCollision") { GmVec3 a=rv(),b=rv(); w(IN,a); w(IN,b); w(OUT,a.SubtractForCollision(b)); } END
  CASE("Vec3.addForCollision") { GmVec3 a=rv(),b=rv(); w(IN,a); w(IN,b); w(OUT,a.AddForCollision(b)); } END
  CASE("Vec3.scaleForCollision") { GmVec3 a=rv(); float s=rf(); w(IN,a); w(IN,s); w(OUT,a.ScaleForCollision(s)); } END
  CASE("Vec3.normalizeForCollision") { GmVec3 a=rv(); float e=(i%2)?rf():1e-5f; w(IN,a); w(IN,e); w(OUT,a.NormalizeForCollision(e)); } END
  CASE("Vec3.minComponentForGmSurf") { GmVec3 a=rv(); w(IN,a); w(OUT,a.MinComponentForGmSurf()); } END
  CASE("Vec3.maxComponentForGmSurf") { GmVec3 a=rv(); w(IN,a); w(OUT,a.MaxComponentForGmSurf()); } END
  CASE("Vec3.multEllipsoidMeshWorldNormalForGmSurf") { GmVec3 a=rv(); GmMat3 m=rm(); w(IN,a); w(IN,m); GmVec3 r=a; r.MultEllipsoidMeshWorldNormalForGmSurf(m); w(OUT,r); } END
  CASE("Vec3.multMat3") { GmVec3 a=rv(); GmMat3 m=rm(); w(IN,a); w(IN,m); GmVec3 r=a; r.Mult(m); w(OUT,r); } END
  CASE("Vec3.multIso4") { GmVec3 a=rv(); GmIso4 t=riso(); w(IN,a); w(IN,t); GmVec3 r=a; r.Mult(t); w(OUT,r); } END
  CASE("Vec3.multTransposeMat3") { GmVec3 a=rv(); GmMat3 m=rm(); w(IN,a); w(IN,m); GmVec3 r=a; r.MultTranspose(m); w(OUT,r); } END
  CASE("Vec3.multInverseIso4") { GmVec3 a=rv(); GmIso4 t=riso(); w(IN,a); w(IN,t); GmVec3 r=a; r.MultInverse(t); w(OUT,r); } END
  CASE("Vec3.transformAndNormalizeDirectionForGmSurf") { GmVec3 a=rv(); GmIso4 t=riso(); float e=(i%2)?rf():1e-5f; w(IN,a); w(IN,t); w(IN,e); GmVec3 r=a; r.TransformAndNormalizeDirectionForGmSurf(t,e); w(OUT,r); } END
  CASE("Vec3.multInverseIso4LocalForGmSurf") { GmVec3 a=rv(); GmIso4 t=riso(); w(IN,a); w(IN,t); GmVec3 r=a; r.MultInverseIso4LocalForGmSurf(t); w(OUT,r); } END
  CASE("Vec3.localToWorldMat3ForSolveImpulse") { GmVec3 a=rv(); GmMat3 m=rm(); w(IN,a); w(IN,m); w(OUT,a.LocalToWorldMat3ForSolveImpulse(m)); } END
  CASE("Vec3.localToWorldMat3SideAForSolveImpulse") { GmVec3 a=rv(); GmMat3 m=rm(); w(IN,a); w(IN,m); w(OUT,a.LocalToWorldMat3SideAForSolveImpulse(m)); } END
  CASE("Vec3.scaleInPlaceForComputeCorpusForces") { GmVec3 a=rv(); float s=rf(); w(IN,a); w(IN,s); GmVec3 r=a; r.ScaleInPlaceForComputeCorpusForces(s); w(OUT,r); } END
  CASE("Vec3.accumulateForComputeCorpusForces") { GmVec3 a=rv(),b=rv(); w(IN,a); w(IN,b); GmVec3 r=a; r.AccumulateForComputeCorpusForces(b); w(OUT,r); } END
  CASE("Vec3.addScaledForComputeCorpusForces") { GmVec3 a=rv(),b=rv(); float s=rf(); w(IN,a); w(IN,b); w(IN,s); GmVec3 r=a; r.AddScaledForComputeCorpusForces(b,s); w(OUT,r); } END
  CASE("Vec3.physicsStep2LinearSpeedLength") { GmVec3 a=rv(); w(IN,a); w(OUT,a.PhysicsStep2LinearSpeedLength()); } END
  CASE("Vec3.physicsStep2AngularSpeedLength") { GmVec3 a=rv(); w(IN,a); w(OUT,a.PhysicsStep2AngularSpeedLength()); } END
  CASE("Vec3.normalizeIfAboveAngleEpsilon") { GmVec3 a=rv(); if(i%2){ a.x*=1e-3f; a.y*=1e-3f; a.z*=1e-3f; } w(IN,a); GmVec3 r=a; r.NormalizeIfAboveAngleEpsilon(); w(OUT,r); } END
  CASE("Vec3.getAngle") { GmVec3 a=(i%2)?runit():rv(), b; int k=rng()%3; if(k==0){ float s=rb(); b={a.x*s,a.y*s,a.z*s}; } else if(k==1) b=rvNear(a); else b=(i%4<2)?runit():rv(); w(IN,a); w(IN,b); w(OUT,GmVec3::GetAngle(a,b)); } END
  CASE("Vec3.setMultMat3") { GmVec3 s=rv(); GmMat3 m=rm(); w(IN,s); w(IN,m); GmVec3 r; r.SetMult(s,m); w(OUT,r); } END
  CASE("Vec3.setMultIso4") { GmVec3 s=rv(); GmIso4 t=riso(); w(IN,s); w(IN,t); GmVec3 r; r.SetMult(s,t); w(OUT,r); } END
  CASE("Vec3.setMultTransposeMat3") { GmVec3 s=rv(); GmMat3 m=rm(); w(IN,s); w(IN,m); GmVec3 r; r.SetMultTranspose(s,m); w(OUT,r); } END
  CASE("Vec3.isNearlyEqual") { GmVec3 a=rv(); GmVec3 b=rvNear(a); w(IN,a); w(IN,b); w(OUT,(uint32_t)a.IsNearlyEqual(b)); } END
  CASE("Iso4.getDir") { GmIso4 t=riso(); w(IN,t); GmVec3 out{}; t.GetDir(out); w(OUT,out); } END
  CASE("Mat3.getLine") { GmMat3 m=rm(); uint32_t k=(uint32_t)(rng()%4); w(IN,m); w(IN,k); GmVec3 v{}; m.GetLine(k,v); w(OUT,v); } END
  CASE("Mat3.setLine") { GmMat3 m=rm(); uint32_t k=(uint32_t)(rng()%4); GmVec3 v=rv(); w(IN,m); w(IN,k); w(IN,v); GmMat3 r=m; r.SetLine(k,v); w(OUT,r); } END
  CASE("Mat3.set") { GmMat3 m=rm(), x=rm(); w(IN,m); w(IN,x); GmMat3 r=m; r.Set(x); w(OUT,r); } END
  CASE("Mat3.setIdentity") { GmMat3 m=rm(); w(IN,m); GmMat3 r=m; r.SetIdentity(); w(OUT,r); } END
  CASE("Mat3.setQuat") { GmMat3 m=rm(); GmQuat q=rq(); w(IN,m); w(IN,q); GmMat3 r=m; r.Set(q); w(OUT,r); } END
  CASE("Mat3.multScale") { GmMat3 m=rm(); float s=rf(); w(IN,m); w(IN,s); GmMat3 r=m; r.Mult(s); w(OUT,r); } END
  CASE("Mat3.transpose") { GmMat3 m=rm(); w(IN,m); GmMat3 r=m; r.Transpose(); w(OUT,r); } END
  CASE("Mat3.setTranspose") { GmMat3 m=rm(), x=rm(); w(IN,m); w(IN,x); GmMat3 r=m; r.SetTranspose(x); w(OUT,r); } END
  CASE("Mat3.setMult") { GmMat3 m=rm(), a=rm(), b=rm(); w(IN,m); w(IN,a); w(IN,b); GmMat3 r=m; r.SetMult(a,b); w(OUT,r); } END
  CASE("Mat3.setBlend") { GmMat3 m=rm(), a=rm(), b=(i%2)?a:rm(); float t=rb(); w(IN,m); w(IN,a); w(IN,b); w(IN,t); GmMat3 r=m; r.SetBlend(a,b,t); w(OUT,r); } END
  CASE("Mat3.mult") { GmMat3 m=rm(), b=rm(); w(IN,m); w(IN,b); GmMat3 r=m; r.Mult(b); w(OUT,r); } END
  CASE("Mat3.leftMult") { GmMat3 m=rm(), b=rm(); w(IN,m); w(IN,b); GmMat3 r=m; r.LeftMult(b); w(OUT,r); } END
  CASE("Mat3.multTranspose") { GmMat3 m=rm(), b=rm(); w(IN,m); w(IN,b); GmMat3 r=m; r.MultTranspose(b); w(OUT,r); } END
  CASE("Mat3.rotateX") { GmMat3 m=rm(); float a=rf(); w(IN,m); w(IN,a); GmMat3 r=m; r.RotateX(a); w(OUT,r); } END
  CASE("Mat3.rotateY") { GmMat3 m=rm(); float a=rf(); w(IN,m); w(IN,a); GmMat3 r=m; r.RotateY(a); w(OUT,r); } END
  CASE("Mat3.rotateZ") { GmMat3 m=rm(); float a=rf(); w(IN,m); w(IN,a); GmMat3 r=m; r.RotateZ(a); w(OUT,r); } END
  CASE("Mat3.setRotateQuarterY") { GmMat3 m=rm(); uint32_t q=(uint32_t)(rng()%8); w(IN,m); w(IN,q); GmMat3 r=m; r.SetRotateQuarterY(q); w(OUT,r); } END
  CASE("Mat3.setUpVandDOV") { GmMat3 m=rm(); GmVec3 u=rv(), d=rv(); w(IN,m); w(IN,u); w(IN,d); GmMat3 r=m; r.SetUpVandDOV(u,d); w(OUT,r); } END
  CASE("Mat3.isNearlyEqual") { GmMat3 a=rm(), b=rm(); if(i%2){ b.basisX=rvNear(a.basisX); b.basisY=rvNear(a.basisY); b.basisZ=rvNear(a.basisZ); } w(IN,a); w(IN,b); w(OUT,(uint32_t)a.IsNearlyEqual(b)); } END
  CASE("Mat3.inverse") { GmMat3 m=rm(); if(i%5==0) m.basisZ={0.0f,0.0f,0.0f}; w(IN,m); GmMat3 r=m; unsigned long ok=r.Inverse(); w(OUT,(uint32_t)ok); w(OUT,r); } END
  CASE("Mat3.isOrthogonal") { GmMat3 m=rm(); w(IN,m); w(OUT,(uint32_t)m.IsOrthogonal()); } END
  CASE("Mat3.isIndirect") { GmMat3 m=rm(); w(IN,m); w(OUT,(uint32_t)m.IsIndirect()); } END
  CASE("Mat3.isOrthonormal") { GmMat3 m=rm(); w(IN,m); w(OUT,(uint32_t)m.IsOrthonormal()); } END
  CASE("Mat3.orthoNormalize") { GmMat3 m=rm(); w(IN,m); GmMat3 r=m; r.OrthoNormalize(); w(OUT,r); } END
  CASE("Quat.set") { GmQuat q=rq(), x=rq(); w(IN,q); w(IN,x); GmQuat r=q; r.Set(x); w(OUT,r); } END
  CASE("Quat.setIdentity") { GmQuat q=rq(); w(IN,q); GmQuat r=q; r.SetIdentity(); w(OUT,r); } END
  CASE("Quat.setMult") { GmQuat q=rq(), a=rq(), b=rq(); w(IN,q); w(IN,a); w(IN,b); GmQuat r=q; r.SetMult(a,b); w(OUT,r); } END
  CASE("Quat.mult") { GmQuat q=rq(), b=rq(); w(IN,q); w(IN,b); GmQuat r=q; r.Mult(b); w(OUT,r); } END
  CASE("Quat.setInverse") { GmQuat q=rq(), x=rq(); w(IN,q); w(IN,x); GmQuat r=q; r.SetInverse(x); w(OUT,r); } END
  CASE("Quat.normalize") { GmQuat q=rq(); w(IN,q); GmQuat r=q; r.Normalize(); w(OUT,r); } END
  CASE("Quat.setMat3") { GmQuat q=rq(); GmMat3 m=rm(); w(IN,q); w(IN,m); GmQuat r=q; r.Set(m); w(OUT,r); } END
  CASE("Quat.setSlerp") { GmQuat q=rq(), a=rq(), b=(i%2)?a:rq(); float t=rb(); w(IN,q); w(IN,a); w(IN,b); w(IN,t); GmQuat r=q; r.SetSlerp(a,b,t); w(OUT,r); } END
  CASE("Quat.getRotation") { GmQuat q=rq(); w(IN,q); float angle=0.0f; GmVec3 axis{}; q.GetRotation(angle,axis); w(OUT,angle); w(OUT,axis); } END
  CASE("Spring.ctor") { GmSpring<float> s; w(OUT,s); } END
  CASE("Spring.getCriticalKa") { GmSpring<float> s=rsp(); w(IN,s); w(OUT,s.GetCriticalKa()); } END
  CASE("Spring.clearVals") { GmSpring<float> s=rsp(); w(IN,s); s.ClearVals(); w(OUT,s); } END
  CASE("Spring.integrate") { GmSpring<float> s=rsp(); float dt=rf(); w(IN,s); w(IN,dt); s.Integrate(dt); w(OUT,s); } END
  CASE("Iso4.set") { GmIso4 t=riso(); GmMat3 m=rm(); GmVec3 v=rv(); w(IN,t); w(IN,m); w(IN,v); GmIso4 r=t; r.Set(m,v); w(OUT,r); } END
  CASE("Iso4.setTranslation") { GmIso4 t=riso(); GmVec3 v=rv(); w(IN,t); w(IN,v); GmIso4 r=t; r.SetTranslation(v); w(OUT,r); } END
  CASE("Iso4.setIdentity") { GmIso4 t=riso(); w(IN,t); GmIso4 r=t; r.SetIdentity(); w(OUT,r); } END
  CASE("Iso4.inverse") { GmIso4 t=riso(); w(IN,t); GmIso4 r=t; r.Inverse(); w(OUT,r); } END
  CASE("Iso4.setUScaleTrans") { GmIso4 t=riso(); float s=rf(); GmVec3 v=rv(); w(IN,t); w(IN,s); w(IN,v); GmIso4 r=t; r.SetUScaleTrans(s,v); w(OUT,r); } END
  CASE("Iso4.setNUScaleTrans") { GmIso4 t=riso(); GmVec3 s=rv(), v=rv(); w(IN,t); w(IN,s); w(IN,v); GmIso4 r=t; r.SetNUScaleTrans(s,v); w(OUT,r); } END
  CASE("Iso4.setInverse") { GmIso4 t=riso(), x=riso(); w(IN,t); w(IN,x); GmIso4 r=t; r.SetInverse(x); w(OUT,r); } END
  CASE("Iso4.uScaleSetInverse") { GmIso4 t=riso(), x=riso(); w(IN,t); w(IN,x); GmIso4 r=t; r.UScaleSetInverse(x); w(OUT,r); } END
  CASE("Iso4.nuScaleSetInverse") { GmIso4 t=riso(), x=riso(); w(IN,t); w(IN,x); GmIso4 r=t; r.NUScaleSetInverse(x); w(OUT,r); } END
  CASE("Iso4.setMult") { GmIso4 t=riso(), a=riso(), b=riso(); w(IN,t); w(IN,a); w(IN,b); GmIso4 r=t; r.SetMult(a,b); w(OUT,r); } END
  CASE("Iso4.mult") { GmIso4 t=riso(), b=riso(); w(IN,t); w(IN,b); GmIso4 r=t; r.Mult(b); w(OUT,r); } END
  CASE("Iso4.multInverse") { GmIso4 t=riso(), b=riso(); w(IN,t); w(IN,b); GmIso4 r=t; r.MultInverse(b); w(OUT,r); } END
  CASE("Iso4.leftMult") { GmIso4 t=riso(), b=riso(); w(IN,t); w(IN,b); GmIso4 r=t; r.LeftMult(b); w(OUT,r); } END
  CASE("Iso4.rotateX") { GmIso4 t=riso(); float a=rf(); w(IN,t); w(IN,a); GmIso4 r=t; r.RotateX(a); w(OUT,r); } END
  CASE("Iso4.rotateY") { GmIso4 t=riso(); float a=rf(); w(IN,t); w(IN,a); GmIso4 r=t; r.RotateY(a); w(OUT,r); } END
  CASE("Iso4.rotateZ") { GmIso4 t=riso(); float a=rf(); w(IN,t); w(IN,a); GmIso4 r=t; r.RotateZ(a); w(OUT,r); } END
  CASE("Iso4.setBlend") { GmIso4 t=riso(), a=riso(), b=(i%2)?a:riso(); float k=rb(); w(IN,t); w(IN,a); w(IN,b); w(IN,k); GmIso4 r=t; r.SetBlend(a,b,k); w(OUT,r); } END
  CASE("Iso4.isNearlyEqual") { GmIso4 a=riso(), b=a; if(i%2){ b.translation=rvNear(a.translation); b.rotation=a.rotation; } else b=riso(); w(IN,a); w(IN,b); w(OUT,(uint32_t)a.IsNearlyEqual(b)); } END
  return 0;
}
