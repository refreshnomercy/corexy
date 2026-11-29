/* Storage backend is a stub here; real flash commit/corruption has its own suite. */
__declspec(dllexport) int run_home_case(int which)
{
  float x,y;
  uint32_t n;
  reset(); automatic=wall_current=ramp_motion=1;
  corexy_clear_area();
  physical[0]=origin[0]=-130.0f*ENC_COUNTS_PER_MM;
  physical[1]=origin[1]=-10.0f*ENC_COUNTS_PER_MM;
  host_saved_valid=host_store_enabled=1u; host_saved_x=161; host_saved_y=144;
  if(which>=12 && which<=14) {
    host_servo_pulse=2000; host_servo_limit[0]=2250; host_servo_limit[1]=1975;
    host_boot_delay=5000; host_boot_start=tick; host_boot_done=0;
    if(which==14) {
      bluetooth_receive("TU\rTD\rTP2100\rT?\r"); BT_Poll();
      return host_servo_pulse==2000 && !host_servo_writes && console_contains("SERVO BUSY") && console_contains("SERVO US=2000");
    }
    if(which==13) host_stop_inject_tick=tick+2000;
    App_Init();
    if(host_servo_pulse!=2250 || host_servo_writes!=1 || tick-host_boot_start<5320) return 0;
    if(which==13) return starts==0 && !corexy_is_calibrated() && console_contains("BOOT HOME CANCELLED");
    return starts==4 && corexy_is_calibrated() && host_first_start_tick-host_boot_start>=5320 && host_first_start_pulse==2250;
  }
  if(which==0 || which==7 || which==10) host_saved_valid=0u;
  if(which==0) return corexy_home_saved()==COREXY_CAL_IDLE && starts==0 && !corexy_is_calibrated();
  if(which==2) feedback_mask=1;
  if(which==3) host_stop_inject_tick=tick+600;
  if(which==4) stop_ack_mask=1;
  if(which==8) host_servo_available=0;
  if(which==11) {
    feedback_mask=1;
    return corexy_home_and_calibrate()==COREXY_CAL_FAILED && host_saved_x==161 && host_saved_y==144 && host_saved_valid;
  }
  if(which==5) {
    host_saved_valid=0;
    if(corexy_home_and_calibrate()!=COREXY_CAL_DONE || !host_saved_valid) return 0;
    n=starts; corexy_clear_area();
    if(corexy_home_saved()!=COREXY_CAL_DONE) return 0;
    return starts==n+4 && s_x_max==host_saved_x && s_y_max==host_saved_y;
  }
  if(which==6 || which==7) {
    /* main already started PWM at installation 2000 us; App must not move it. */
    host_servo_pulse=2000u;
    App_Init();
    if(host_servo_pulse!=2000u || host_servo_writes!=0u) return 0;
    return which==7 ? starts==0 && !corexy_is_calibrated() : starts==4 && corexy_is_calibrated() && console_contains("HOME DONE");
  }
  if(which==9 || which==10) { bluetooth_receive("O\r"); App_Poll(); }
  else (void)corexy_home_saved();
  if(which==10) return starts==0 && !corexy_is_calibrated() && console_contains("HOME REJECT");
  if(which==2 || which==3 || which==4 || which==8)
    return !corexy_is_calibrated() && s_cal_state==COREXY_CAL_FAILED && host_saved_valid &&
      !enabled[0] && !enabled[1] && !console_contains("HOME DONE");
  corexy_get_area(&x,&y);
  return corexy_is_calibrated() && starts==4 && x==161 && y==144 &&
    host_servo_pulse==host_servo_limit[0] && console_contains("HOME DONE") &&
    !console_contains("probe +X") && !console_contains("probe +Y") && actual_near(0,0);
}
