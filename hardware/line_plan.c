#include "line_plan.h"
#include "corexy.h"
#include <math.h>

static int32_t line_round(float value)
{ return (int32_t)(value >= 0.0f ? value + 0.5f : value - 0.5f); }

/* 从静止的实际编码器起点到量化后的目标规划；短线自动变为三角速度曲线。 */
void LinePlan_Init(LinePlan_t *p, const int32_t start_enc[2],
                   const int32_t target_pulse[2], float feed)
{
  uint8_t i;
  float motor_mm[2];
  for(i=0u;i<2u;++i) {
    p->start[i]=(float)start_enc[i]*PULSE_PER_MM/ENC_COUNTS_PER_MM;
    p->target[i]=target_pulse[i];
    p->delta[i]=(float)p->target[i]-p->start[i];
    motor_mm[i]=p->delta[i]/PULSE_PER_MM;
  }
  p->length=sqrtf((motor_mm[0]*motor_mm[0]+motor_mm[1]*motor_mm[1])*0.5f);
  p->feed=feed;
  p->ramp=feed/LINE_PLAN_ACC_MMPS2;
  if(p->ramp*p->ramp*LINE_PLAN_ACC_MMPS2>p->length)
    p->ramp=sqrtf(p->length/LINE_PLAN_ACC_MMPS2);
  p->coast=p->ramp>0.0f ?
    (p->length-p->ramp*p->ramp*LINE_PLAN_ACC_MMPS2)/(p->ramp*LINE_PLAN_ACC_MMPS2) : 0.0f;
  if(p->coast<0.0f)p->coast=0.0f;
  p->total=2.0f*p->ramp+p->coast;
}

static float line_distance(const LinePlan_t *p,float t,float *velocity)
{
  float peak=LINE_PLAN_ACC_MMPS2*p->ramp, rest;
  if(t<=0.0f){*velocity=0.0f;return 0.0f;}
  if(t>=p->total){*velocity=0.0f;return p->length;}
  if(t<p->ramp){*velocity=LINE_PLAN_ACC_MMPS2*t;return 0.5f*LINE_PLAN_ACC_MMPS2*t*t;}
  if(t<p->ramp+p->coast){*velocity=peak;return 0.5f*peak*p->ramp+peak*(t-p->ramp);}
  rest=p->total-t;*velocity=LINE_PLAN_ACC_MMPS2*rest;
  return p->length-0.5f*LINE_PLAN_ACC_MMPS2*rest*rest;
}

/* 前视位置仍在同一条连线上且不超过终点；不用无限速度模式。
 * 反馈修正抵消整数RPM舍入的累计误差；80ms前视避免每包位置命令都停稳再走。 */
void LinePlan_Sample(const LinePlan_t *p,uint32_t elapsed,const int32_t actual_enc[2],
                     int32_t target[2],uint16_t rpm[2])
{
  float t=(float)elapsed/1000.0f, v, unused, current, ahead, rate, correction, cap, motor;
  uint8_t i;
  current=line_distance(p,t,&v);
  ahead=line_distance(p,t+(float)LINE_PLAN_LOOKAHEAD_MS/1000.0f,&unused);
  for(i=0u;i<2u;++i) {
    motor=(float)actual_enc[i]*PULSE_PER_MM/ENC_COUNTS_PER_MM;
    if(p->length<0.5f/PULSE_PER_MM){target[i]=p->target[i];rpm[i]=1u;continue;}
    target[i]=line_round(p->start[i]+p->delta[i]*(ahead/p->length));
    correction=(p->start[i]+p->delta[i]*(current/p->length)-motor)/0.1f;
    rate=fabsf((p->delta[i]*(v/p->length)+correction)/PULSE_PER_MM)*60.0f/PULLEY_CIRC_MM;
    cap=fabsf(p->delta[i]/PULSE_PER_MM)*p->feed/p->length*60.0f/PULLEY_CIRC_MM+2.0f;
    if(rate>cap)rate=cap;
    if(rate<1.0f)rate=1.0f;
    rpm[i]=(uint16_t)(rate+0.5f);
  }
}

/* 电机空间垂距换算成滑块空间垂距；双电机位移不再要求相等。 */
float LinePlan_PathError(const LinePlan_t *p,const int32_t actual_enc[2])
{
  float a=(float)actual_enc[0]*PULSE_PER_MM/ENC_COUNTS_PER_MM-p->start[0];
  float b=(float)actual_enc[1]*PULSE_PER_MM/ENC_COUNTS_PER_MM-p->start[1];
  if(p->length<0.5f/PULSE_PER_MM)return 0.0f;
  return fabsf(a*p->delta[1]-b*p->delta[0])/(2.0f*p->length*PULSE_PER_MM*PULSE_PER_MM);
}
uint32_t LinePlan_DurationMs(const LinePlan_t *p) { return (uint32_t)(p->total*1000.0f+1.0f); }

static float path_min(float a,float b) { return a<b?a:b; }
static float path_max(float a,float b) { return a>b?a:b; }
/* Trapezoid with nonzero entry/exit speeds, shared by both motors. */
static float path_profile(const PathPlan_t *p,uint16_t i,float t,float *distance)
{
  float a=p->acceleration,vi=p->speed[i],vf=p->speed[i+1u],l=p->length[i];
  float peak=path_min(p->limit[i],sqrtf(a*l+0.5f*(vi*vi+vf*vf)));
  float ta=path_max(0.0f,(peak-vi)/a),td=path_max(0.0f,(peak-vf)/a);
  float da=(vi+peak)*ta*0.5f,dd=(vf+peak)*td*0.5f;
  float tc=peak>0.0f?path_max(0.0f,(l-da-dd)/peak):0.0f;
  if(distance) {
    if(t<=0.0f)*distance=0.0f;
    else if(t<ta)*distance=vi*t+0.5f*a*t*t;
    else if(t<ta+tc)*distance=da+peak*(t-ta);
    else if(t<ta+tc+td) {
      float rest=ta+tc+td-t;
      *distance=l-vf*rest-0.5f*a*rest*rest;
    } else *distance=l;
  }
  return ta+tc+td;
}
static uint16_t path_at(const PathPlan_t *p,float t,float point[2])
{
  uint16_t i=0u;
  float d,ratio;
  while(i+1u<p->count && t>=p->time[i+1u])++i;
  (void)path_profile(p,i,t-p->time[i],&d);
  ratio=d/p->length[i];
  point[0]=p->point[i][0]+(p->point[i+1u][0]-p->point[i][0])*ratio;
  point[1]=p->point[i][1]+(p->point[i+1u][1]-p->point[i][1])*ratio;
  return i;
}
uint8_t PathPlan_Init(PathPlan_t *p,const int32_t start[2],
                      const uint16_t xy[][2],uint16_t count,float feed,float acceleration)
{
  uint16_t i,j,n=0u;
  float x,y,a,b,da,db,l,cosine,sinhalf,v;
  if(!count || count>PATH_PLAN_MAX || !(feed>=5.0f && feed<=150.0f &&
      acceleration>=100.0f && acceleration<=4000.0f))return 0u;
  p->feed=feed;p->acceleration=acceleration;p->distance=0.0f;
  p->point[0][0]=(float)start[0]/ENC_COUNTS_PER_MM;
  p->point[0][1]=(float)start[1]/ENC_COUNTS_PER_MM;
  for(i=0u;i<count;++i) {
    x=(float)xy[i][0]*0.01f*COREXY_X_SIGN;
    y=(float)xy[i][1]*0.01f*COREXY_Y_SIGN;
    a=x+y;
#if COREXY_SWAP_XY
    b=y-x;
#else
    b=x-y;
#endif
    da=a-p->point[n][0];db=b-p->point[n][1];
    l=sqrtf((da*da+db*db)*0.5f);
    if(l<0.0001f)continue;
    p->length[n]=l;p->distance+=l;++n;
    p->point[n][0]=a;p->point[n][1]=b;
  }
  if(!n) { /* A travel target can already equal the measured origin. */
    p->point[1][0]=p->point[0][0];p->point[1][1]=p->point[0][1];
    p->length[0]=0.000001f;n=1u;
  }
  p->count=n;
  p->corner[0]=p->corner[n]=0u;
  p->speed[0]=p->speed[n]=0.0f;
  for(i=1u;i<n;++i) {
    cosine=((p->point[i][0]-p->point[i-1u][0])*(p->point[i+1u][0]-p->point[i][0])+
            (p->point[i][1]-p->point[i-1u][1])*(p->point[i+1u][1]-p->point[i][1]))/
            (2.0f*p->length[i-1u]*p->length[i]);
    cosine=path_max(-1.0f,path_min(1.0f,cosine));
    p->corner[i]=cosine<-0.5f?2u:(uint8_t)(cosine<0.98f);
    sinhalf=sqrtf(0.5f*(1.0f+cosine));
    v=sinhalf>0.9999f?feed:sqrtf(acceleration*PATH_PLAN_JUNCTION_MM*sinhalf/(1.0f-sinhalf));
    p->speed[i]=path_min(feed,v);
  }
  /* A direction change must exist for at least one CAN update. Otherwise a
   * sub-frame A-B-A stroke could be sampled only at A and never draw B. */
  for(i=0u;i<n;++i) {
    p->limit[i]=(p->corner[i]==2u || p->corner[i+1u]==2u)?path_min(feed,p->length[i]/0.04f):feed;
    p->speed[i]=path_min(p->speed[i],p->limit[i]);
    p->speed[i+1u]=path_min(p->speed[i+1u],p->limit[i]);
  }
  /* Backward braking pass followed by forward acceleration pass. */
  for(i=n;i>0u;--i) {
    j=i-1u;v=sqrtf(p->speed[i]*p->speed[i]+2.0f*acceleration*p->length[j]);
    p->speed[j]=path_min(p->speed[j],v);
  }
  for(i=0u;i<n;++i) {
    v=sqrtf(p->speed[i]*p->speed[i]+2.0f*acceleration*p->length[i]);
    p->speed[i+1u]=path_min(p->speed[i+1u],v);
  }
  p->time[0]=0.0f;
  for(i=0u;i<n;++i)p->time[i+1u]=p->time[i]+path_profile(p,i,0.0f,0);
  return p->time[n]<=30.0f;
}
void PathPlan_Sample(const PathPlan_t *p,uint32_t elapsed,const int32_t actual[2],
                     int32_t target[2],uint16_t rpm[2])
{
  float t=(float)elapsed*0.001f,now[2],ahead[2],rate,cap,horizon=PATH_PLAN_AHEAD_S;
  float da,db,a,b,u,norm;
  uint16_t segment,j;
  uint8_t i,attempt,bad;
  segment=path_at(p,t,now);
  for(j=segment+1u;j<p->count && p->time[j]<t+horizon;++j)
    if(p->corner[j]==2u) { horizon=path_max(0.001f,p->time[j]-t);break; }
  /* Cross ordinary vertices without a finite-target stop. Shorten lookahead
   * until the motor chord stays within the same 0.12 mm corner allowance. */
  for(attempt=0u;attempt<8u;++attempt) {
    (void)path_at(p,t+horizon,ahead);bad=0u;
    da=ahead[0]-now[0];db=ahead[1]-now[1];norm=da*da+db*db;
    for(j=segment+1u;j<p->count && p->time[j]<t+horizon;++j) {
      a=p->point[j][0]-now[0];b=p->point[j][1]-now[1];
      u=norm>0.00000001f?path_max(0.0f,path_min(1.0f,(a*da+b*db)/norm)):0.0f;
      a-=u*da;b-=u*db;
      if((a*a+b*b)*0.5f>PATH_PLAN_JUNCTION_MM*PATH_PLAN_JUNCTION_MM){bad=1u;break;}
    }
    if(!bad)break;
    horizon*=0.5f;
  }
  (void)path_at(p,t+horizon,ahead);
  for(i=0u;i<2u;++i) {
    target[i]=line_round(ahead[i]*PULSE_PER_MM);
    /* FD direction comes from the finite absolute target, never signed RPM. */
    rate=fabsf((ahead[i]-(float)actual[i]/ENC_COUNTS_PER_MM)/path_max(0.01f,horizon))*60.0f/PULLEY_CIRC_MM;
    cap=p->feed*1.41421356f*60.0f/PULLEY_CIRC_MM+2.0f;
    rate=path_max(1.0f,path_min(cap,rate));rpm[i]=(uint16_t)(rate+0.5f);
  }
}
float PathPlan_Error(const PathPlan_t *p,uint32_t elapsed,const int32_t actual[2])
{
  float reference[2],pos[2],da,db,a,b,u,d,best=10000.0f,tracking;
  uint16_t center,i,lo,hi;
  float t=(float)elapsed*0.001f;
  center=path_at(p,(float)elapsed*0.001f,reference);
  pos[0]=(float)actual[0]/ENC_COUNTS_PER_MM;
  pos[1]=(float)actual[1]/ENC_COUNTS_PER_MM;
  lo=hi=center;
  while(lo && p->time[lo]>t-0.12f)--lo;
  while(hi+1u<p->count && p->time[hi+1u]<t+0.08f)++hi;
  for(i=lo;i<=hi;++i) {
    da=p->point[i+1u][0]-p->point[i][0];db=p->point[i+1u][1]-p->point[i][1];
    a=pos[0]-p->point[i][0];b=pos[1]-p->point[i][1];
    u=path_max(0.0f,path_min(1.0f,(a*da+b*db)/(2.0f*p->length[i]*p->length[i])));
    a-=u*da;b-=u*db;d=(a*a+b*b)*0.5f;best=path_min(best,d);
  }
  da=pos[0]-reference[0];db=pos[1]-reference[1];
  tracking=sqrtf((da*da+db*db)*0.5f);
  /* Along-path lag is also bounded, including closed/retraced strokes. */
  return path_max(sqrtf(best),tracking-path_max(1.0f,p->feed*0.08f));
}
uint32_t PathPlan_DurationMs(const PathPlan_t *p)
{ return (uint32_t)(p->time[p->count]*1000.0f+1.0f); }
