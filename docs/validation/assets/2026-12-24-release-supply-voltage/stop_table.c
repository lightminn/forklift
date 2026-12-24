/* The stop distances of docs/validation/2026-12-24-release-supply-voltage.md: drive.c with the truck of test_drive.c.
   cc -std=c11 -O2 -w -DFW_CORE_BENCH=1 -DFW_CORE_SINGLE_AXIS=1 -Ifirmware/core/test -Ifirmware/core/include \
      stop_table.c <host build>/libfw_core.a -lm */
#define main test_main
#include "test_drive.c"
#undef main
static double G_=2.24;
static void at(double w0,int m){ lg_world(m==2?1000.f:5.f,m==1?0.06f:0.f); lg_give=G_; float x=10; int n=0;
 /* down to the speed as the host drives there */
 while(lg[0].truck>w0+0.02&&n++<4000){ x-=0.0118f*0.5f; if(x<0.5f)x=0.5f; lg_drive(x,1);} lg_drive(d.wheel_duty[0]*10,1); lg[0].peak=lg_v_peak=lg_way=0;}
int main(void){ double sp[]={0.5,1.0,1.56}; const char*nm[]={"#1136","new","cut"}; const char*hn[]={"let go","link lost","STOP"};
 for(int how=0;how<3;how++) for(int k=0;k<3;k++) for(int m=0;m<3;m++){ if(how==2&&m!=1)continue; double lo=99,hi=0,v=0,I=0,tl=99,th=0;int f=0;
  for(int c=0;c<4;c++){ G_=c&1?4.2:2.24; at(sp[k]/0.127,m); lg_load_w=c&2?10:41; int n=0; if(how==2){queue(simple(LINK_DISARM,dg_seq++));}
   while(lg[0].truck>0.05&&n<12000){ if(how==0&&d.mode==DRIVE_MODE_ARMED) lg_drive(0,1); else lg_tick(); n++;}
   lo=fmin(lo,lg_way);hi=fmax(hi,lg_way);v=fmax(v,lg_v_peak);I=fmax(I,lg[0].peak);tl=fmin(tl,n*1e-3);th=fmax(th,n*1e-3);f+=d.mode==DRIVE_MODE_FAULT;}
  printf("%-9s %.2f m/s %-6s way %.2f-%.2f m  %.1f-%.1f s  V<=%.1f I<=%.1f overcurrent %d/4\n",hn[how],sp[k],nm[m],lo,hi,tl,th,v,I,f);}
 return 0;}
