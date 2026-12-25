// Host only. The plant is deliberately synthetic and has no driver interface.
#include "stop_feedback.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static float model(int feedback,float angle,float speed,float tau){
 StopFeedback state={0};
 float x=speed*cosf(angle),y=speed*sinf(angle),rpm[3],initial[3];
 float distance=0,scale=6.283185307f*WHEEL_R/60.f;
 int demand[3];
 for(int i=0;i<3;i++){
  float a=-2.094395102f*i;
  initial[i]=rpm[i]=(-sinf(a)*x+cosf(a)*y)/scale;
 }
 // Clock wraps during braking. Use a symmetric first-order wheel model
 // with perfect ground contact and ideal angular rate feedback.
 for(int k=-30;k<130;k++){
  float gyro=(rpm[0]+rpm[1]+rpm[2])*scale/(3.f*BASE_R);
  StopFeedback_Step(&state,(uint32_t)(k*10-90),1,k<0?x:0,k<0?y:0,0,rpm,gyro,demand);
  if(k<0) continue;
  float vx=(rpm[1]-rpm[2])*scale/1.7320508f;
  float vy=(2*rpm[0]-rpm[1]-rpm[2])*scale/3.f;
  distance+=hypotf(vx,vy)*.01f;
  for(int i=0;i<3;i++){
   assert(demand[i]*rpm[i]<=0 && abs(demand[i])<=100);
   if(k<16 || k>=30) assert(!demand[i]);
   rpm[i]+=(-rpm[i]/tau+(feedback ? 4.f*demand[i] : 0.f))*.01f;
   assert(rpm[i]*initial[i]>=0);
  }
 }
 return distance;
}
int main(int argc,char **argv){
 (void)argv;
 if(argc>1){
  // Offline 20 Hz keyboard log, previous sample held between reports.
  unsigned now,previous=0;
  int valid,out[3];
  float x,y,w,r[3],g;
  StopFeedback s={0};
  while(scanf("%u%d%f%f%f%f%f%f%f",&now,&valid,&x,&y,&w,r,r+1,r+2,&g)==9){
   if(now-previous!=50U) s=(StopFeedback){0};
   for(unsigned j=0;j<50;j+=10){
    StopFeedback_Step(&s,now+j,valid,x,y,w,r,g,out);
    if(!j) printf("%u,%d,%d,%d\n",now,out[0],out[1],out[2]);
   }
   previous=now;
  }
  return 0;
 }
 int cases=0;
 for(int i=0;i<24;i++) for(int j=2;j<=5;j++) for(int k=1;k<=3;k++){
  float angle=.261799388f*i;
  float base=model(0,angle,.1f*j,.1f*k);
  float closed=model(1,angle,.1f*j,.1f*k);
  assert(closed<base);
  ++cases;
 }
 printf("PASS %d synthetic damping comparisons, time bounds, no reverse and tick wrap\n",cases);
 return 0;
}
