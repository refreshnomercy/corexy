__declspec(dllexport) int run_feed_case(int which)
{
  uint32_t n;
  motion_reset();
  if(which==0) {
    bluetooth_receive("F40\r"); BT_Poll();
    if(s_web_feed!=40u || !console_contains("WEB FEED=40 MIN=5 MAX=50") || starts) return 0;
    bluetooth_receive("G1000,2000\r"); BT_Poll();
    return s_active && s_target.feed==40.0f;
  }
  if(which==1) {
    bluetooth_receive("F4\rF51\rF-5\rF20.5\rF500000\rF20junk\rF\r"); BT_Poll();
    return s_web_feed==20u && !starts && !s_active;
  }
  if(which==2) {
    bluetooth_receive("F5\r"); BT_Poll(); if(s_web_feed!=5u) return 0;
    bluetooth_receive("F50\r"); BT_Poll(); return s_web_feed==50u;
  }
  if(which==3) {
    if(!launch_target(100,80)) return 0;
    n=starts; bluetooth_receive("F40\r"); BT_Poll();
    return s_web_feed==20u && Motion_IsBusy() && s_target.feed==20.0f && starts==n;
  }
  if(which==4) {
    s_cal_state=COREXY_CAL_RUNNING; bluetooth_receive("F40\r"); BT_Poll();
    return s_web_feed==20u && !starts;
  }
  if(which==5) {
    bluetooth_receive("F40\r"); BT_Poll();
    bluetooth_receive("V\r"); BT_Poll();
    return console_contains("HOME=1 FEED=1") && console_contains(" FEED=40 SAVED=");
  }
  if(which==6) {
    bluetooth_receive("F40\r"); BT_Poll(); BT_Init();
    return s_web_feed==20u && !starts;
  }
  if(which==7) {
    bluetooth_receive("F40\r"); BT_Poll(); bluetooth_receive("X5\r"); BT_Poll();
    return s_active && s_target.feed==20.0f && COREXY_CAL_PROBE_FEED==30.0f;
  }
  return 0;
}
