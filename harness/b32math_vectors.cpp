// Reference vectors from ForeverValidator's binary32_math.cpp.
#include "engine/core/binary32_math.h"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <random>
static uint32_t bits(float f){uint32_t b;std::memcpy(&b,&f,4);return b;}
static float fl(uint32_t b){float f;std::memcpy(&f,&b,4);return f;}
int main(int argc,char**argv){
  int n = argc>1?atoi(argv[1]):10000;
  std::mt19937_64 rng(12345);
  auto pick=[&](int kind)->float{
    std::uniform_real_distribution<double> u(-1,1);
    switch(kind%7){
      case 0: return fl((uint32_t)rng());                 // any encoding
      case 1: return (float)(u(rng)*10);
      case 2: return (float)(u(rng));                     // [-1,1]
      case 3: return (float)(u(rng)*200);
      case 4: return (float)(u(rng)*4e9);                 // large angles
      case 5: return (float)(u(rng)*1e-3);
      default: return (float)(u(rng)*120);               // exp range
    }};
  const char* names[]={"sqrt","sqrtn","exp","sin","cos","tan","atan2","acos","asin","fromd"};
  for(int fi=0;fi<10;fi++){
    for(int i=0;i<n;i++){
      float a=pick(i), b=pick(i+3);
      uint32_t r; uint64_t ad=0;
      switch(fi){
        case 0: r=bits(CIsqrt(a)); break;
        case 1: {Binary32::NativeSqrtScope s; r=bits(CIsqrt(a));} break;
        case 2: r=bits(CIexp(a)); break;
        case 3: r=bits(CIsin(a)); break;
        case 4: r=bits(CIcos(a)); break;
        case 5: r=bits(CItan(a)); break;
        case 6: r=bits(CIatan2(a,b)); break;
        case 7: r=bits(CIacos(a)); break;
        case 8: r=bits(CIasin(a)); break;
        default: { double d; uint64_t x=rng(); std::memcpy(&d,&x,8);
                   if(i%2){ std::uniform_real_distribution<double> u(-1,1); d=u(rng)*std::ldexp(1.0,(int)(rng()%300)-150);} 
                   std::memcpy(&ad,&d,8); r=bits(Binary32::FromDouble(d)); }
      }
      if(fi==9) printf("%s %016llx 0 %08x\n",names[fi],(unsigned long long)ad,r);
      else printf("%s %08x %08x %08x\n",names[fi],bits(a),bits(b),r);
    }
  }
}
