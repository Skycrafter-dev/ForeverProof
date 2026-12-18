// Exact SSE results (including NaN encodings) for binary32/binary64 arithmetic,
// compiled like ForeverValidator (-O2 -ffp-contract=off, scalar SSE).
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <random>
static std::mt19937_64 rng(777);
static uint32_t b32(float f){uint32_t b;std::memcpy(&b,&f,4);return b;}
static float f32(uint32_t b){float f;std::memcpy(&f,&b,4);return f;}
static uint64_t b64(double f){uint64_t b;std::memcpy(&b,&f,8);return b;}
static double f64(uint64_t b){double f;std::memcpy(&f,&b,8);return f;}
static uint32_t g32(){ uint32_t r=(uint32_t)rng(); switch(rng()%6){
  case 0: return (r&0x807FFFFFu)|0x7F800000u;        // NaN or inf (any payload, any sign)
  case 1: return (r&0x803FFFFFu)|0x7FC00000u;        // quiet NaN
  case 2: return r&0x807FFFFFu;                       // subnormal/zero
  default: return r; } }
static uint64_t g64(){ uint64_t r=rng(); switch(rng()%6){
  case 0: return (r&0x800FFFFFFFFFFFFFull)|0x7FF0000000000000ull;
  case 1: return (r&0x8007FFFFFFFFFFFFull)|0x7FF8000000000000ull;
  case 2: return r&0x800FFFFFFFFFFFFFull;
  default: return r; } }
int main(int argc,char**argv){
  int n=argc>1?atoi(argv[1]):20000;
  volatile float x,y; volatile double u,v;
  for(int i=0;i<n;i++){
    uint32_t a=g32(),b=g32(); x=f32(a); y=f32(b);
    printf("f add %08x %08x %08x\n",a,b,b32(x+y));
    printf("f sub %08x %08x %08x\n",a,b,b32(x-y));
    printf("f mul %08x %08x %08x\n",a,b,b32(x*y));
    printf("f div %08x %08x %08x\n",a,b,b32(x/y));
    printf("f sqrt %08x 0 %08x\n",a,b32(std::sqrt((float)x)));
    printf("f neg %08x 0 %08x\n",a,b32(-x));
    uint64_t c=g64(),d=g64(); u=f64(c); v=f64(d);
    printf("d add %016llx %016llx %016llx\n",(unsigned long long)c,(unsigned long long)d,(unsigned long long)b64(u+v));
    printf("d sub %016llx %016llx %016llx\n",(unsigned long long)c,(unsigned long long)d,(unsigned long long)b64(u-v));
    printf("d mul %016llx %016llx %016llx\n",(unsigned long long)c,(unsigned long long)d,(unsigned long long)b64(u*v));
    printf("d div %016llx %016llx %016llx\n",(unsigned long long)c,(unsigned long long)d,(unsigned long long)b64(u/v));
    printf("d sqrt %016llx 0 %016llx\n",(unsigned long long)c,(unsigned long long)b64(std::sqrt((double)u)));
    printf("c f2d %08x 0 %016llx\n",a,(unsigned long long)b64((double)x));
    printf("c d2f %016llx 0 %08x\n",(unsigned long long)c,b32((float)u));
  }
}
