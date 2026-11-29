/* Production stroke planner + finite CAN targets + simulated motor inertia. */
#include "jiang_path_fixture.h"
__declspec(dllexport) float get_path_peak_error(void) { return host_path_error; }
__declspec(dllexport) void path_serial_reset(void)
{
  line_at(0,0);BT_Init();host_servo_limit[0]=2250;host_servo_limit[1]=1975;
  host_servo_pulse=2250;host_servo_command_tick=0;
}
__declspec(dllexport) void path_serial_command(const char *command)
{ bluetooth_receive(command);App_Poll(); }
__declspec(dllexport) void path_serial_advance(void)
{ App_Poll();HAL_Delay(10u); }
static int simulate_jiang_at(uint8_t warm)
{
  uint16_t i=0u,j,n,xy[PATH_PLAN_MAX][2];
  uint32_t t0;
  uint8_t pen=9u;
  line_at(warm?10.85f:0.0f,warm?21.78f:0.0f);t0=tick;
  while(i<sizeof(jiang_fixture)/sizeof(jiang_fixture[0])) {
    if(jiang_fixture[i].kind<2u) {
      if(pen!=jiang_fixture[i].kind) {
        pen=jiang_fixture[i].kind;Servo_MoveToLimit(pen==1u);
        {uint32_t wait0=tick;while(tick-wait0<SERVO_WRITING_WAIT_MS)motion_tick();}
      }
      ++i;continue;
    }
    if(jiang_fixture[i].kind==2u) {
      Motion_PathTravel(jiang_fixture[i].x,jiang_fixture[i].y,120,4000,2u);
      ++i;
    } else if(jiang_fixture[i].kind==3u) {
      j=i;n=0u;
      while(j<sizeof(jiang_fixture)/sizeof(jiang_fixture[0]) && jiang_fixture[j].kind==3u) {
        xy[n][0]=jiang_fixture[j].x;xy[n][1]=jiang_fixture[j].y;++n;++j;
      }
      Motion_PathBegin(n,120,4000,1u);
      for(i=0u;i<n;++i){Motion_PathPoint(i,xy[i][0],xy[i][1]);corexy_poll_status();HAL_Delay(4u);}
      Motion_PathCommit(s_stroke_crc);i=j;
    } else {HAL_Delay(jiang_fixture[i].x);++i;continue;}
    motion_run(10000u);
    if(corexy_watch_stalled() || Motion_IsBusy())return -(int)s_bound_reason-1;
    pen=host_servo_pulse==host_servo_limit[0]?0u:1u;
  }
  return (int)(tick-t0);
}
__declspec(dllexport) int simulate_jiang(void) { return simulate_jiang_at(0u); }
__declspec(dllexport) int simulate_jiang_from_entry(void) { return simulate_jiang_at(1u); }
static void path_load(const uint16_t xy[][2],uint16_t n,float feed,float acc)
{
  uint16_t i;
  Motion_PathBegin(n,feed,acc,0u);
  for(i=0u;i<n;++i)Motion_PathPoint(i,xy[i][0],xy[i][1]);
}
static void path_launch(const uint16_t xy[][2],uint16_t n)
{
  path_load(xy,n,75.0f,600.0f);
  host_servo_pulse=host_servo_limit[1];
  Motion_PathCommit(s_stroke_crc);Motion_Poll();
}
__declspec(dllexport) int run_path_case(int which)
{
  uint16_t xy[PATH_PLAN_MAX][2];uint16_t i;
  uint32_t before,t0,stops;
  line_at(30,30);host_servo_pulse=host_servo_limit[1];
  xy[0][0]=4000;xy[0][1]=3000;
  xy[1][0]=5000;xy[1][1]=3000;
  xy[2][0]=6000;xy[2][1]=3000;
  if(which==0) {
    for(i=0u;i<60u;++i){xy[i][0]=3000u+50u*(i+1u);xy[i][1]=3000;}
    t0=tick;path_launch(xy,60);motion_run(4000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(60,30) &&
      tick-t0<1800 && host_path_error<0.5f && console_contains("LEG=PATH") &&
      s_stop_ack[0]==1 && s_stop_ack[1]==1 && console_contains("POS DONE");
  }
  if(which>=1 && which<=4) {
    if(which==1){xy[1][1]=3100;xy[2][1]=3300;}
    if(which==2){xy[1][0]=4000;xy[1][1]=4000;xy[2][0]=5000;xy[2][1]=4000;}
    if(which==3){xy[1][0]=3000;xy[2][0]=2000;}
    if(which==4){xy[1][0]=4000;xy[1][1]=4000;xy[2][0]=3000;xy[2][1]=3000;}
    path_launch(xy,3);motion_run(5000);
    return !Motion_IsBusy() && corexy_is_calibrated() &&
      actual_near((float)xy[2][0]*0.01f,(float)xy[2][1]*0.01f) &&
      host_path_error<1.0f && console_contains("POS DONE");
  }
  if(which==5) {
    xy[0][0]=3001;xy[0][1]=3001;path_launch(xy,1);motion_run(2000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(30.01f,30.01f);
  }
  if(which==6) {
    path_load(xy,3,75,600);before=starts;motion_run(1000);
    return starts==before && s_stroke_loading && !corexy_move_busy() && !console_contains("POS DONE");
  }
  if(which==7 || which==8 || which==9 || which==10) {
    Motion_PathBegin(3,75,600,0u);
    if(which==7)Motion_PathPoint(1,4000,3000);
    if(which==8)Motion_PathPoint(0,17000,3000);
    if(which==9){Motion_PathPoint(0,4000,3000);Motion_PathCommit(s_stroke_crc);}
    if(which==10){for(i=0u;i<3u;++i)Motion_PathPoint(i,xy[i][0],xy[i][1]);Motion_PathCommit(s_stroke_crc+1u);}
    Motion_Poll();return !Motion_IsBusy() && !starts && console_contains("PATH REJECT");
  }
  if(which==11) {
    Motion_PathBegin(PATH_PLAN_MAX+1u,75,600,0u);return !Motion_IsBusy() && !starts;
  }
  if(which==12) {
    path_load(xy,3,75,600);Motion_Stop();Motion_PathCommit(s_stroke_crc);
    return !Motion_IsBusy() && !starts && !console_contains("POS DONE");
  }
  if(which==13) {
    path_load(xy,3,75,600);HAL_Delay(5001);Motion_Poll();return !Motion_IsBusy() && !starts;
  }
  if(which==14 || which==15 || which==16 || which==17 || which==18 || which==19) {
    if(which==18){xy[1][0]=8000;xy[2][0]=12000;}
    path_launch(xy,3);
    while(!starts && corexy_move_busy() && tick<2000)motion_tick();
    before=starts;stops=s_stop_ack[0];
    if(which==14)ack_mask=1;
    if(which==15)feedback_mask=1;
    if(which==16){bluetooth_receive("S\r");App_Poll();}
    if(which==17){physical[1]+=4*ENC_COUNTS_PER_MM;}
    if(which==18){amps[0]=COREXY_WRITING_CURRENT_MA+1u;}
    if(which==19){skew_motor=3;}
    motion_run(4000);
    if(which==16)return starts==before && !Motion_IsBusy() && !corexy_is_calibrated();
    if(which==18)return motion_fault(1) && !console_contains("POS DONE");
    if(which==19)return (motion_fault(4)||motion_fault(2)) && !console_contains("POS DONE");
    return motion_fault(which==14?5:which==15?3:4) && !console_contains("POS DONE") &&
      (which!=14 || starts==before);
  }
  if(which==20) {
    path_launch(xy,3);while(!starts && tick<2000)motion_tick();
    return !Motion_SubmitXY(20,20,20,"OTHER") && !s_has_pending;
  }
  if(which==21) {
    path_load(xy,3,75,600);host_servo_pulse=host_servo_limit[0];
    Motion_PathCommit(s_stroke_crc);return !starts && !Motion_IsBusy();
  }
  if(which==22) {
    path_launch(xy,3);while(!s_run.post_stop && corexy_move_busy() && tick<4000)motion_tick();
    before=tick;Motion_Poll();
    if(console_contains("POS DONE"))return 0;
    motion_run(1000);return !Motion_IsBusy() && corexy_is_calibrated() && tick-before>=60 &&
      console_contains("POS DONE");
  }
  if(which==23) {
    path_launch(xy,3);while(!starts && tick<2000)motion_tick();
    before=starts;host_stop_inject_tick=tick+1;HAL_Delay(22);
    /* Inject S while a new target's FD ACK wait is running. */
    host_stop_inject_tick=tick+1;run_poll();Motion_Poll();
    BT_Poll();return !Motion_IsBusy() && !corexy_is_calibrated() && starts==before;
  }
  if(which>=24 && which<=28) {
    path_load(xy,3,120,3000);s_stroke_end_pen=1u;
    host_servo_pulse=host_servo_limit[1];Motion_PathCommit(s_stroke_crc);
    if(which==26)stop_ack_mask=1;
    Motion_Poll();
    while(!s_run.post_stop && corexy_move_busy() && tick<4000)motion_tick();
    if(which==26)return motion_fault(6) && host_servo_pulse==host_servo_limit[1];
    if(!s_run.post_stop)return 0;
    before=tick;
    if(which==27)feedback_mask=1;
    if(which==28)physical[0]-=0.65f*ENC_COUNTS_PER_MM;
    motion_run(2000);
    if(which==27)return motion_fault(3) && !console_contains("POS DONE");
    if(which==28)return motion_fault(8) && !console_contains("POS DONE");
    return !Motion_IsBusy() && corexy_is_calibrated() &&
      host_servo_pulse==host_servo_limit[0] && tick-before>=SERVO_WRITING_WAIT_MS &&
      console_contains("PATH PEN=UP WAIT=80") && console_contains("POS DONE");
  }
  if(which==29) {
    host_servo_pulse=host_servo_limit[0];
    Motion_PathTravel(4000,3000,120,3000,2u);motion_run(2000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(40,30) &&
      host_servo_pulse==host_servo_limit[1] && Servo_IsWritingReady();
  }
  if(which==30) {
    path_launch(xy,3);while(!starts && tick<2000)motion_tick();
    before=starts;HAL_Delay(130);position_packet(1,s_corexy.a_read);position_packet(2,s_corexy.b_read);
    run_poll();Motion_Poll();return motion_fault(3) && starts==before;
  }
  if(which==31) {
    bluetooth_receive("WF120,3000\r");BT_Poll();
    if(s_writing_feed!=120 || s_writing_acc!=3000)return 0;
    bluetooth_receive("WF151,3000\rWF100,4001\rWF-1,3000\rWF120.5,3000\r");BT_Poll();
    return s_writing_feed==120 && s_writing_acc==3000 && !starts;
  }
  if(which==32) {
    bluetooth_receive("WB1,1\r");BT_Poll();
    if(!s_stroke_loading || !console_contains("PATH READY N=1 END=1"))return 0;
    bluetooth_receive("WP0,4000,3000\r");BT_Poll();
    return s_stroke_have==1 && s_stroke_crc==11029 && !starts;
  }
  if(which==33) {
    host_servo_pulse=host_servo_limit[0];Motion_PathTravel(3000,3000,120,3000,2u);
    motion_run(2000);return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(30,30);
  }
  if(which==34) {
    for(i=0u;i<PATH_PLAN_MAX;++i){xy[i][0]=3000+20*(i+1);xy[i][1]=3000;}
    path_load(xy,PATH_PLAN_MAX,120,3000);s_stroke_end_pen=1u;
    Motion_PathCommit(s_stroke_crc);t0=tick;motion_run(3000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(55.6f,30) && tick-t0<1500;
  }
  if(which==35) {
    xy[0][0]=3400;xy[0][1]=3300;xy[1][0]=3700;xy[1][1]=3700;
    xy[2][0]=4000;xy[2][1]=4000;xy[3][0]=3700;xy[3][1]=4300;
    xy[4][0]=3300;xy[4][1]=4300;xy[5][0]=3000;xy[5][1]=4000;
    xy[6][0]=2700;xy[6][1]=3600;xy[7][0]=3000;xy[7][1]=3000;
    path_load(xy,8,120,4000);s_stroke_end_pen=1u;Motion_PathCommit(s_stroke_crc);motion_run(3000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(30,30) && host_path_error<0.5f;
  }
  if(which==36) {
    path_load(xy,3,75,600);bluetooth_receive("WF100,4000\r");BT_Poll();
    return s_stroke_loading && s_stroke_feed==75 && s_stroke_acc==600 && !starts;
  }
  if(which==37) {
    path_launch(xy,3);while(!starts && tick<2000)motion_tick();
    before=host_servo_writes;bluetooth_receive("TU\r");BT_Poll();
    return before==host_servo_writes && console_contains("SERVO BUSY: stroke owns motion");
  }
  if(which==38 || which==39) {
    xy[0][0]=3050;xy[0][1]=3000;xy[1][0]=3000;xy[1][1]=3000;
    path_load(xy,2,120,4000);s_stroke_end_pen=1u;
    Motion_PathCommit(s_stroke_crc);if(which==38)skew_motor=3;
    motion_run(3000);
    if(which==38)return (motion_fault(2)||motion_fault(4)) && !console_contains("POS DONE");
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(30,30) && s_run.path_travelled>=0.55f;
  }
  if(which>=40 && which<=42) {
    xy[1][0]=8000;xy[2][0]=12000;
    if(which==40)amps[0]=amps[1]=450u;
    if(which==41)amps[0]=amps[1]=COREXY_WRITING_CURRENT_MA;
    if(which==42)amps[1]=COREXY_WRITING_CURRENT_MA+1u;
    path_launch(xy,3);motion_run(4000);
    if(which==42)return motion_fault(1) && console_contains("MOTOR=B") && console_contains("TH=1500");
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(120,30) &&
      console_contains("TH=1500") && corexy_get_current_limit()==COREXY_MOVE_CURRENT_MA;
  }
  if(which==43) {
    path_launch(xy,3);while(!starts && tick<2000)motion_tick();
    if(corexy_get_current_limit()!=COREXY_WRITING_CURRENT_MA)return 0;
    s_web_telemetry=1u;host_saved_valid=1u;host_saved_x=300.0f;host_saved_y=300.0f;
    bt_web_snapshot();Motion_Stop();
    return corexy_get_current_limit()==300u && console_contains("WTH=1500 TH=1500") &&
      console_contains("SXMAX=300.00mm SYMAX=300.00mm");
  }
  if(which==44) {
    amps[0]=amps[1]=450u;skew_motor=3;
    xy[1][0]=8000;xy[2][0]=12000;path_launch(xy,3);motion_run(2000);
    return (motion_fault(2)||motion_fault(4)) && !console_contains("POS DONE");
  }

  return 0;
}
