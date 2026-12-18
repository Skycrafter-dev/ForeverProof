// Differential vectors for the rigid-body dynamics core (dyna_core.cpp).
// Each line: <name> <input words...> ; <output words...>   (hex; floats as raw bits)
// Object state is set and read through RuntimeClone (the class members are private):
//   RestoreRuntimeClone(random clone) sets every field; CaptureRuntimeClone reads every field.
// Sections written to the vector file (letter = section):
//   P = dynaParams, T = tempState, W = writeState, C = currentState,
//   M = maxAngularSpeed (flag, value), isDynamicActive, dynamicType,
//   N = pendingCollisionReplacements (count, vectors)
// The Lean side reads exactly the sections listed in each CASE, in the same order.
#include "engine/physics/dynamics/hms_dyna.h"
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <optional>
#include <random>
#include <string>
#include <vector>

// Same out-of-line definitions as simulation/runtime/replay_vehicle_body.cpp.
CHmsDyna::CHmsDyna(void) = default;
CHmsDyna::~CHmsDyna(void) = default;

using RC = CHmsDyna::RuntimeClone;
using ST = CHmsDyna::CHmsStateDyna;
using ET = CHmsDyna::EDynamicType;

static std::mt19937_64 rng(4243);
static uint32_t bits(float f){uint32_t b;std::memcpy(&b,&f,4);return b;}
static float fl(uint32_t b){float f;std::memcpy(&f,&b,4);return f;}
static double u01(){ std::uniform_real_distribution<double> u(-1,1); return u(rng); }

// ---- random inputs -------------------------------------------------------
static float rf(){
  switch(rng()%8){
    case 0: return (float)(u01()*1000);
    case 1: return (float)(u01()*1e-3);
    case 2: return 0.0f;
    case 3: return (float)(u01()*2);
    case 4: return fl(0x80000000u);                 // -0
    default: return (float)u01();
  }}
static GmVec3 rv(){ return {rf(),rf(),rf()}; }
static GmVec3 rvs(float s){ GmVec3 v=rv(); return {v.x*s,v.y*s,v.z*s}; }
static GmQuat runitq(){
  GmQuat q{(float)u01(),(float)u01(),(float)u01(),(float)u01()};
  float l=std::sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z);
  if(l<1e-3f) return {1,0,0,0};
  return {q.w/l,q.x/l,q.y/l,q.z/l};
}
static GmMat3 matq(const GmQuat& q){ GmMat3 m; m.Set(q); return m; }
// Orthonormal rotation from a random unit quaternion (80%) or a random basis (20%).
static GmMat3 rrot(){ return (rng()%5==0) ? GmMat3{rv(),rv(),rv()} : matq(runitq()); }
static GmIso4 riso(){ GmIso4 t; t.rotation=matq(runitq()); t.translation=rv(); return t; }
static float rdt(){ return 0.01f/(float)(1+rng()%10); }
static ET ren(){ return (ET)(rng()%3); }
static GmVec3 rangular(){
  int k=rng()%10;
  if(k<3) return rvs(1e-6f);            // below the low-speed threshold
  if(k==3) return {0,0,0};
  if(k<9) return rvs(3.0f);
  return rvs(40.0f);                    // large: clamp territory
}
static CHmsDynaParams rparams(){
  CHmsDynaParams p;
  p.mass=(float)(0.2+20*(u01()+1));
  p.bodyInertiaLike=rrot();
  p.linearDampingScale=rf(); p.angularDampingScale=rf();
  p.maxStepDistance=(float)(0.01+(u01()+1)); p.forceScale=rf();
  p.localCenterOfMass=rvs(0.5f);
  return p;
}
static ST rstate(){
  ST s{};
  GmQuat q=runitq();
  s.rotationQuat=q;
  s.rotation=matq(q);
  s.position=rv();
  s.linearSpeed=(rng()%3==0)?rvs(1e-3f):(rng()%4==0?rvs(100.0f):rv());
  s.linearCorrectionSpeed=(rng()%2)?rvs(1e-3f):rv();
  s.angularSpeed=rangular();
  s.force=rv();
  s.torque=(rng()%3==0)?GmVec3{0,0,0}:rv();
  s.inverseInertiaWorld=(rng()%2)?GmMat3{rv(),rv(),rv()}:matq(runitq());
  s.tweakedLinearSpeedValid=(rng()%2)!=0;
  s.tweakedLinearSpeed=rv();
  return s;
}
// Replacements: none, one, or several; some cancel each other, some project forward.
static std::vector<GmVec3> rpend(){
  int r=rng()%20;
  int k= r<3?0 : r<6?1 : 2+(int)(rng()%3);
  std::vector<GmVec3> v;
  for(int j=0;j<k;j++){
    int m=rng()%6;
    if(j>0 && m==0){ GmVec3 p=v.back(); v.push_back({-p.x,-p.y,-p.z}); }
    else if(j>0 && m==1){ GmVec3 p=v.back(); float s=(float)(0.5+(u01()+1)); v.push_back({p.x*s,p.y*s,p.z*s}); }
    else if(m==2){ v.push_back(rvs(1e-3f)); }
    else v.push_back(rv());
  }
  return v;
}
static RC rclone(){
  RC c;
  if(rng()%3==0) c.maxAngularSpeed.reset();
  else c.maxAngularSpeed=(float)(0.2+10*(u01()+1));
  c.dynaParams=rparams();
  c.tempState=rstate(); c.writeState=rstate(); c.currentState=rstate();
  c.pendingCollisionReplacements=rpend();
  c.isDynamicActive=(rng()%2)!=0;
  c.dynamicType=ren();
  return c;
}
static CHmsDyna mk(const RC& c){ CHmsDyna d; d.RestoreRuntimeClone(c); return d; }

// ---- output --------------------------------------------------------------
struct Line { std::string name; std::vector<uint32_t> in, out; };
static void w(std::vector<uint32_t>& o, float f){ o.push_back(bits(f)); }
static void w(std::vector<uint32_t>& o, uint32_t u){ o.push_back(u); }
static void w(std::vector<uint32_t>& o, const GmVec3& v){ w(o,v.x); w(o,v.y); w(o,v.z); }
static void w(std::vector<uint32_t>& o, const GmQuat& q){ w(o,q.w); w(o,q.x); w(o,q.y); w(o,q.z); }
static void w(std::vector<uint32_t>& o, const GmMat3& m){ w(o,m.basisX); w(o,m.basisY); w(o,m.basisZ); }
static void w(std::vector<uint32_t>& o, const GmIso4& t){ w(o,t.rotation); w(o,t.translation); }
static void w(std::vector<uint32_t>& o, const ST& s){
  w(o,s.rotationQuat); w(o,s.rotation); w(o,s.position); w(o,s.linearSpeed);
  w(o,s.linearCorrectionSpeed); w(o,s.angularSpeed); w(o,s.force); w(o,s.torque);
  w(o,s.inverseInertiaWorld); w(o,(uint32_t)(s.tweakedLinearSpeedValid?1:0)); w(o,s.tweakedLinearSpeed);
}
static void w(std::vector<uint32_t>& o, const CHmsDynaParams& p){
  w(o,p.mass); w(o,p.bodyInertiaLike); w(o,p.linearDampingScale); w(o,p.angularDampingScale);
  w(o,p.maxStepDistance); w(o,p.forceScale); w(o,p.localCenterOfMass);
}
static void w(std::vector<uint32_t>& o, const std::optional<float>& v){
  if(v){ w(o,1u); w(o,*v); } else { w(o,0u); w(o,0.0f); }
}
static void w(std::vector<uint32_t>& o, const std::vector<GmVec3>& v){
  w(o,(uint32_t)v.size()); for(const auto& x: v) w(o,x);
}
static void secs(std::vector<uint32_t>& o, const RC& c, const char* spec){
  for(const char* p=spec;*p;++p) switch(*p){
    case 'P': w(o,c.dynaParams); break;
    case 'T': w(o,c.tempState); break;
    case 'W': w(o,c.writeState); break;
    case 'C': w(o,c.currentState); break;
    case 'M': w(o,c.maxAngularSpeed); w(o,(uint32_t)(c.isDynamicActive?1:0)); w(o,(uint32_t)c.dynamicType); break;
    case 'N': w(o,c.pendingCollisionReplacements); break;
    default: break;
  }
}
static void emit(const Line& l){
  printf("%s", l.name.c_str());
  for(auto x: l.in) printf(" %08x", x);
  printf(" ;");
  for(auto x: l.out) printf(" %08x", x);
  printf("\n");
}
#define CASE(NAME) for(int i=0;i<n;i++){ Line L; L.name=NAME; auto& IN=L.in; auto& OUT=L.out; (void)IN; (void)OUT;
#define END emit(L); }
// Random object (sections given by spec are written as inputs) and output of the object's sections.
#define DIN(spec) RC c=rclone(); secs(IN,c,spec); CHmsDyna d=mk(c);
#define DOUT(spec) { RC r; d.CaptureRuntimeClone(r); secs(OUT,r,spec); }

int main(int argc,char**argv){
  int n = argc>1?atoi(argv[1]):2000;

  // ---- CHmsStateDyna / CHmsDyna state ----
  CASE("HmsStateDyna.reset") { ST s=rstate(); w(IN,s); ST r=s; r.Reset(); w(OUT,r); } END
  CASE("CHmsDyna.reset") { DIN("TWCMN") d.Reset(); DOUT("TWCMN") } END
  CASE("CHmsDyna.inverseMass") { DIN("P") w(OUT,d.InverseMass()); } END
  CASE("CHmsDyna.usesFullAngularDynamics") { DIN("M") w(OUT,(uint32_t)d.UsesFullAngularDynamics()); } END
  CASE("CHmsDyna.usesAngularIntegration") { DIN("M") w(OUT,(uint32_t)d.UsesAngularIntegration()); } END
  CASE("CHmsDyna.isKinematicOrFrozen") { DIN("M") w(OUT,(uint32_t)d.IsKinematicOrFrozen()); } END
  CASE("CHmsDyna.activate") { DIN("M") d.Activate(); DOUT("M") } END
  CASE("CHmsDyna.worldCenterOfMass") { DIN("P") ST s=rstate(); w(IN,s); w(OUT,d.WorldCenterOfMass(s)); } END
  CASE("CHmsDyna.worldCenterOfMassForAddForceAtPoint") { DIN("P") ST s=rstate(); w(IN,s); w(OUT,d.WorldCenterOfMassForAddForceAtPoint(s)); } END
  CASE("CHmsDyna.validateDynamicState") { DIN("C") d.ValidateDynamicState(); DOUT("W") } END
  CASE("CHmsDyna.copyStateToTemp") { DIN("C") d.CopyStateToTemp(); DOUT("T") } END
  CASE("CHmsDyna.copyTempToState") { DIN("T") d.CopyTempToState(); DOUT("W") } END
  CASE("CHmsDyna.setDynamicType") { DIN("MWC") ET t=ren(); w(IN,(uint32_t)t); d.SetDynamicType(t); DOUT("MWC") } END

  // ---- pose ----
  CASE("CHmsDyna.setLocation") { DIN("PWC") GmIso4 t=riso(); w(IN,t); d.SetLocation(t); DOUT("WC") } END
  CASE("CHmsDyna.setTranslation") { DIN("PWC") GmVec3 t=rv(); w(IN,t); d.SetTranslation(t); DOUT("WC") } END
  CASE("CHmsDyna.rotateOf") { DIN("PWC") GmMat3 m=rrot(); w(IN,m); d.RotateOf(m); DOUT("WC") } END
  CASE("CHmsDyna.applyReplacement") { DIN("C") GmVec3 v=rv(); w(IN,v); d.ApplyReplacement(v); DOUT("C") } END

  // ---- forces, torques ----
  CASE("CHmsDyna.setForce") { DIN("C") GmVec3 v=rv(); w(IN,v); d.SetForce(v); DOUT("C") } END
  CASE("CHmsDyna.setTorque") { DIN("C") GmVec3 v=rv(); w(IN,v); d.SetTorque(v); DOUT("C") } END
  CASE("CHmsDyna.addForceAtPoint") { DIN("PC") GmVec3 f=rv(), p=rv(); w(IN,f); w(IN,p); d.AddForce(f,p); DOUT("C") } END
  CASE("CHmsDyna.addForce") { DIN("C") GmVec3 f=rv(); w(IN,f); d.AddForce(f); DOUT("C") } END
  CASE("CHmsDyna.getForce") { DIN("C") GmVec3 r{}; d.GetForce(r); w(OUT,r); } END
  CASE("CHmsDyna.addTorque") { DIN("C") GmVec3 t=rv(); w(IN,t); d.AddTorque(t); DOUT("C") } END

  // ---- integration ----
  CASE("CHmsDyna.integrateStep") {
    DIN("PM") ST src=rstate(), dst=rstate(); float dt=rdt();
    w(IN,src); w(IN,dst); w(IN,dt);
    ST r=dst; d.IntegrateStep(src,r,dt); w(OUT,r);
  } END
  CASE("CHmsDyna.doPreCollisionDynamic") { DIN("PMCN") float dt=rdt(); w(IN,dt); d.DoPreCollisionDynamic(dt); DOUT("CN") } END

  // ---- impulses ----
  CASE("CHmsDyna.addImpulseAtPoint") { DIN("PMC") GmVec3 i=rv(), p=rv(); w(IN,i); w(IN,p); d.AddImpulse(i,p); DOUT("MC") } END
  CASE("CHmsDyna.addImpulse") { DIN("PMC") GmVec3 i=rv(); w(IN,i); d.AddImpulse(i); DOUT("MC") } END

  // ---- world-space speeds ----
  CASE("CHmsDyna.getSpeed") { DIN("PMC") GmVec3 p=rv(); w(IN,p); GmVec3 r{}; d.GetSpeed(p,r); w(OUT,r); } END
  CASE("CHmsDyna.getLinearSpeed") { DIN("C") GmVec3 r{}; d.GetLinearSpeed(r); w(OUT,r); } END
  CASE("CHmsDyna.setLinearSpeed") { DIN("C") GmVec3 v=rv(); w(IN,v); d.SetLinearSpeed(v); DOUT("C") } END
  CASE("CHmsDyna.getAngularSpeed") { DIN("C") GmVec3 r{}; d.GetAngularSpeed(r); w(OUT,r); } END
  CASE("CHmsDyna.setAngularSpeed") { DIN("C") GmVec3 v=rv(); w(IN,v); d.SetAngularSpeed(v); DOUT("C") } END

  // ---- local/world direction helpers ----
  CASE("CHmsDyna.localDirectionToWorld") { DIN("C") GmVec3 v=rv(); w(IN,v); w(OUT,d.LocalDirectionToWorld(v)); } END
  CASE("CHmsDyna.localPointToWorld") { DIN("C") GmVec3 v=rv(); w(IN,v); w(OUT,d.LocalPointToWorld(v)); } END
  CASE("CHmsDyna.worldDirectionToLocal") { DIN("C") GmVec3 v=rv(); w(IN,v); GmVec3 r=v; d.WorldDirectionToLocal(r); w(OUT,r); } END

  // ---- local-frame wrappers ----
  CASE("CHmsDyna.addLocalForceAtPoint") { DIN("PC") GmVec3 lf=rv(), lp=rv(); w(IN,lf); w(IN,lp); d.AddLocalForce(lf,lp); DOUT("C") } END
  CASE("CHmsDyna.setLocalForce") { DIN("C") GmVec3 v=rv(); w(IN,v); d.SetLocalForce(v); DOUT("C") } END
  CASE("CHmsDyna.addLocalForce") { DIN("C") GmVec3 v=rv(); w(IN,v); d.AddLocalForce(v); DOUT("C") } END
  CASE("CHmsDyna.getLocalForce") { DIN("C") GmVec3 r{}; d.GetLocalForce(r); w(OUT,r); } END
  CASE("CHmsDyna.setLocalTorque") { DIN("C") GmVec3 v=rv(); w(IN,v); d.SetLocalTorque(v); DOUT("C") } END
  CASE("CHmsDyna.addLocalTorque") { DIN("C") GmVec3 v=rv(); w(IN,v); d.AddLocalTorque(v); DOUT("C") } END
  CASE("CHmsDyna.addLocalImpulseAtPoint") { DIN("PMC") GmVec3 li=rv(), lp=rv(); w(IN,li); w(IN,lp); d.AddLocalImpulse(li,lp); DOUT("MC") } END
  CASE("CHmsDyna.addLocalImpulse") { DIN("PMC") GmVec3 li=rv(); w(IN,li); d.AddLocalImpulse(li); DOUT("MC") } END
  CASE("CHmsDyna.setLocalLinearSpeed") { DIN("C") GmVec3 v=rv(); w(IN,v); d.SetLocalLinearSpeed(v); DOUT("C") } END
  CASE("CHmsDyna.getLocalLinearSpeed") { DIN("C") GmVec3 r{}; d.GetLocalLinearSpeed(r); w(OUT,r); } END
  CASE("CHmsDyna.setLocalAngularSpeed") { DIN("C") GmVec3 v=rv(); w(IN,v); d.SetLocalAngularSpeed(v); DOUT("C") } END
  CASE("CHmsDyna.getLocalAngularSpeed") { DIN("C") GmVec3 r{}; d.GetLocalAngularSpeed(r); w(OUT,r); } END

  // ---- collision replacements ----
  CASE("CHmsDyna.addReplacement") { DIN("MN") GmVec3 v=rv(); w(IN,v); d.AddReplacement(v); DOUT("MN") } END
  CASE("CHmsDyna.clearCollisionReplacements") { DIN("N") d.ClearCollisionReplacements(); DOUT("N") } END
  CASE("CHmsDyna.computeSynthetizedReplacement") { DIN("N") GmVec3 r{}; d.ComputeSynthetizedReplacement(r); w(OUT,r); } END
  CASE("CHmsDyna.doPostCollisionDynamic") { DIN("CN") d.DoPostCollisionDynamic(); DOUT("C") } END

  // ---- runtime clone ----
  CASE("CHmsDyna.captureRuntimeClone") { DIN("PTWCMN") RC r=d.CaptureRuntimeClone(); secs(OUT,r,"PTWCMN"); } END
  CASE("CHmsDyna.captureRuntimeCloneInto") { DIN("PTWCMN") RC r; d.CaptureRuntimeClone(r); secs(OUT,r,"PTWCMN"); } END
  CASE("CHmsDyna.prepareRuntimeCloneRestore") { RC c=rclone(); secs(IN,c,"PTWCMN"); CHmsDyna d; w(OUT,(uint32_t)(d.PrepareRuntimeCloneRestore(c)?1:0)); } END
  CASE("CHmsDyna.restoreRuntimeClone") { RC c=rclone(); secs(IN,c,"PTWCMN"); CHmsDyna d; d.RestoreRuntimeClone(c); RC r; d.CaptureRuntimeClone(r); secs(OUT,r,"PTWCMN"); } END

  // ---- ADD NEW CASES ABOVE THIS LINE ----
  return 0;
}
