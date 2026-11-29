/* Actual production planner/core/task with signed absolute CAN targets and motor ramp simulation. */
static void line_at(float x,float y)
{
  motion_reset();
  s_corexy.a_pulse=(int32_t)(-(x+y)*PULSE_PER_MM);
  s_corexy.b_pulse=(int32_t)(-(x-y)*PULSE_PER_MM);
  corexy_get_pos(&s_corexy.x,&s_corexy.y);
  physical[0]=origin[0]-(x+y)*ENC_COUNTS_PER_MM;
  physical[1]=origin[1]-(x-y)*ENC_COUNTS_PER_MM;
  position_packet(1,(int32_t)(physical[0]-origin[0]));
  position_packet(2,(int32_t)(physical[1]-origin[1]));
}
__declspec(dllexport) int run_line_case(int which)
{
  float dx[8]={40,40,-40,-40,15,15,-15,-15};
  float dy[8]={15,-15,15,-15,40,-40,40,-40};
  float x,y,expected;
  uint32_t count0,t0;
  int i;
  line_at(80,70);
  if(which<8) {
    x=80+dx[which];y=70+dy[which];
    expected=host_sqrtf(dx[which]*dx[which]+dy[which]*dy[which]);
    if(!Motion_SubmitXY(x,y,20,"LINE TEST"))return 0;
    motion_run(8000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(x,y) &&
      host_path_error<0.5f && host_path_length<expected+0.4f &&
      console_contains("LEG=LINE") && !console_contains("LEG=X") &&
      !console_contains("LEG=Y") && console_contains("POS DONE");
  }
  if(which>=8 && which<=11) {
    dx[0]=which<10 ? 20 : -20;dy[0]=(which==8 || which==10) ? 20 : -20;
    x=80+dx[0];y=70+dy[0];
    /* Unused motor needs no FD ACK, but must keep reporting positions. */
    ack_mask=dx[0]==dy[0] ? 1 : 2;
    Motion_SubmitXY(x,y,20,"LINE TEST");motion_run(8000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(x,y) &&
      s_line_mask==ack_mask && host_path_error<0.1f;
  }
  if(which==12 || which==13) {
    line_at(0,0);
    x=140;y=which==12 ? 139.99f : 140.01f;
    Motion_SubmitXY(x,y,20,"LINE TEST");motion_run(18000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(x,y) && host_path_error<0.2f;
  }
  if(which==14) {
    line_at(0,0);Motion_SubmitXY(0.001f,0.001f,20,"LINE TEST");motion_run(2000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(0.001f,0.001f);
  }
  if(which==15) {
    line_at(0,0);Motion_SubmitXY(2,1,20,"LINE TEST");motion_run(4000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(2,1) && host_path_error<0.2f;
  }
  if(which==16) {
    Motion_SubmitXY(150,110,20,"LINE TEST");Motion_Poll();
    while(!starts && tick<2000)motion_tick();
    for(i=0;i<50;++i)motion_tick();
    count0=starts;ack_mask=1;motion_run(1000);
    return motion_fault(5) && starts==count0 && !console_contains("POS DONE");
  }
  if(which==17) {
    Motion_SubmitXY(150,110,20,"LINE TEST");Motion_Poll();
    while(!starts && tick<2000)motion_tick();
    Motion_SubmitXY(20,20,20,"LINE TEST");
    /* A 3mm transverse physical displacement must fault instead of an unequal-RPM check. */
    physical[1]-=3*ENC_COUNTS_PER_MM;motion_run(2000);
    return motion_fault(4) && host_path_error>1.0f &&
      console_contains("POS LINE CHECK CROSS=") && !console_contains("POS DONE");
  }
  if(which==18) {
    line_at(0,0);Motion_SubmitXY(40,40,20,"LINE TEST");Motion_Poll();
    while(!starts && tick<2000)motion_tick();
    feedback_mask=1;motion_run(1000);
    return motion_fault(3) && !console_contains("POS DONE");
  }
  if(which==19) {
    Motion_SubmitXY(150,110,20,"LINE TEST");Motion_Poll();
    while(!starts && tick<2000)motion_tick();
    /* Already received S must win even when the next streaming update is due. */
    HAL_Delay(30);count0=starts;bluetooth_receive("S\r");App_Poll();
    return starts==count0 && !Motion_IsBusy() && !running[0] && !running[1] && !corexy_is_calibrated();
  }
  if(which==20) {
    /* CPU stalls past the planner deadline: do not send a late catch-up target. */
    Motion_SubmitXY(20,40,20,"LINE TEST");Motion_Poll();
    while(!starts && tick<2000)motion_tick();
    count0=starts;automatic=0;tick+=s_run.deadline+1;
    position_packet(1,s_corexy.a_read+1638);position_packet(2,s_corexy.b_read+546);run_poll();Motion_Poll();
    return motion_fault(8) && starts==count0;
  }
  if(which==21) {
    t0=tick;Motion_SubmitXY(150,110,20,"LINE TEST");Motion_Poll();
    while(!starts && tick-t0<1000)motion_tick();
    /* Every hardware target is finite, collinear and no farther than the final point. */
    for(i=0;i<120 && Motion_IsBusy();++i) {
      motion_tick();
      if(pending_pulses[0]>(uint32_t)abs_i32(s_line_plan.target[0]) ||
         pending_pulses[1]>(uint32_t)abs_i32(s_line_plan.target[1]))return 0;
      if(pending_acc[0]!=255 || pending_acc[1]!=255 || !pending_absolute[0] || !pending_absolute[1])return 0;
    }
    return Motion_IsBusy() && host_path_error<0.5f;
  }
  if(which>=39 && which<=46) {
    i=which-39; x=80+dx[i]; y=70+dy[i];
    Motion_SubmitXY(x,y,50,"FAST SLOPE"); motion_run(8000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(x,y) && host_path_error<0.5f;
  }
  if(which>=35 && which<=38) {
    int32_t a,b;
    line_at(0,0); Motion_SubmitXY(11,87,50,"FAST FEEDBACK"); Motion_Poll();
    while(!starts && tick<2000) motion_tick();
    if(!starts) return 0;
    automatic=0; t0=s_run.t0;
    a=(int32_t)(-98.0f*0.35f*ENC_COUNTS_PER_MM);
    b=(int32_t)(76.0f*0.35f*ENC_COUNTS_PER_MM);
    tick=t0+850; position_packet(1,a); position_packet(2,b); run_poll(); Motion_Poll();
    if(!Motion_IsBusy()) return 0;
    if(which==37) {
      for(i=0;i<22 && corexy_move_busy();++i) {
        tick=t0+870+i*20; position_packet(1,a);
        tick-=50; position_packet(2,b); tick+=50;
        run_poll(); Motion_Poll();
      }
      return motion_fault(3) && !console_contains("POS DONE");
    }
    if(which==38) {
      tick=t0+900; position_packet(1,a);
      position_packet(2,b+(int32_t)(3.0f*ENC_COUNTS_PER_MM));
      run_poll(); Motion_Poll(); return motion_fault(4) && !console_contains("POS DONE");
    }
    count0=starts;
    if(which==36) { tick=t0+850; position_packet(2,b); }
    tick=t0+900; a=(int32_t)(-98.0f*0.38f*ENC_COUNTS_PER_MM);
    position_packet(1,a); run_poll(); Motion_Poll();
    if(!Motion_IsBusy() || starts!=count0 || console_contains("POS FAULT")) return 0;
    tick=t0+903; b=(int32_t)(76.0f*0.38f*ENC_COUNTS_PER_MM);
    physical[0]=origin[0]+a; physical[1]=origin[1]+b;
    position_packet(2,b); run_poll(); Motion_Poll();
    if(!Motion_IsBusy() || starts<=count0) return 0;
    automatic=1; motion_run(8000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(11,87) && console_contains("POS DONE");
  }
  if(which>=31 && which<=34) {
    int small_axis=which<=32 ? 1 : 0;
    int32_t residual;
    line_at(80,70);
    x=which==31 ? 81.14f : which==33 ? 78.49f : 81.51f;
    y=which==31 ? 71.51f : which==34 ? 68.86f : 71.14f;
    Motion_SubmitXY(x,y,20,"SMALL AXIS SIGNS"); Motion_Poll();
    while(!starts && tick<2000) motion_tick();
    if(!starts) return 0;
    automatic=0; tick=s_run.t0+s_move_ms;
    for(i=0;i<3 && !s_run.post_stop && corexy_move_busy();++i) {
      position_packet(1,s_run.target[0]); position_packet(2,s_run.target[1]);
      run_poll(); Motion_Poll(); tick+=20;
    }
    if(!s_run.post_stop || !Motion_IsBusy()) return 0;
    residual=s_run.delta[small_axis]>0 ? 1081 : -1081;
    position_packet(1,s_run.target[0]+(small_axis==0 ? residual : 0));
    position_packet(2,s_run.target[1]+(small_axis==1 ? residual : 0));
    tick+=20; run_poll(); Motion_Poll();
    return Motion_IsBusy() && corexy_is_calibrated() && !console_contains("POS FAULT") && !console_contains("POS DONE");
  }
  if(which==28) {
    /* Field ID50: B moves -0.37 mm, not zero. Its stopped residual -1081
     * counts makes total B travel exceed 1 mm while cross error is 0.46 mm. */
    line_at(36.51f,70.62f);
    Motion_SubmitXY(38.02f,71.76f,20,"FIELD SMALL AXIS"); Motion_Poll();
    while(!starts && tick<2000) motion_tick();
    if(!starts) return 0;
    automatic=0; tick=s_run.t0+s_move_ms;
    for(i=0;i<3 && !s_run.post_stop && corexy_move_busy();++i) {
      position_packet(1,s_run.target[0]); position_packet(2,s_run.target[1]-600);
      run_poll(); Motion_Poll(); tick+=20;
    }
    if(!s_run.post_stop || !Motion_IsBusy()) return 0;
    physical[0]=origin[0]+s_run.target[0]-45;
    physical[1]=origin[1]+s_run.target[1]-1081;
    count0=starts;
    for(i=0;i<30 && s_run.post_stop && corexy_move_busy();++i) {
      tick+=20;
      position_packet(1,s_run.target[0]-45); position_packet(2,s_run.target[1]-1081);
      run_poll(); Motion_Poll();
    }
    if(!Motion_IsBusy() || console_contains("POS DONE") || starts<=count0) return 0;
    automatic=1; motion_run(3000);
    return !Motion_IsBusy() && corexy_is_calibrated() && actual_near(38.02f,71.76f) && console_contains("POS DONE");
  }
  if(which==29 || which==30) {
    line_at(80,70);
    Motion_SubmitXY(81.51f,which==29 ? 71.14f : 71.51f,20,"DIRECTION GUARD"); Motion_Poll();
    while(!starts && tick<2000) motion_tick();
    if(!starts) return 0;
    automatic=0; tick+=20;
    /* Tiny negative B command must still reject >1 mm opposite travel.
     * A truly static B must still reject >1 mm displacement. */
    position_packet(1,s_run.start[0]);
    position_packet(2,s_run.start[1]+(int32_t)(1.1f*ENC_COUNTS_PER_MM));
    run_poll(); Motion_Poll();
    return motion_fault(4) && !console_contains("POS DONE");
  }
  if(which==26 || which==27) {
    line_at(12.77f,20.95f);
    Motion_SubmitXY(19.91f,21.46f,20,"FIELD OSCILLATION"); Motion_Poll();
    while(!starts && tick<2000) motion_tick();
    if(!starts) return 0;
    automatic=0; tick=s_run.t0+s_move_ms;
    /* In-range chatter while repeatedly streaming FD must be stopped first. */
    for(i=0;i<100 && !s_run.post_stop && corexy_move_busy();++i) {
      position_packet(1,s_run.target[0]+1);
      position_packet(2,s_run.target[1]-500+(i%2 ? 100 : -100));
      run_poll(); Motion_Poll(); tick+=20;
    }
    if(!s_run.post_stop || !Motion_IsBusy() || console_contains("POS DONE")) return 0;
    count0=starts;
    for(i=0;i<200 && corexy_move_busy();++i) {
      position_packet(1,s_run.target[0]+1);
      position_packet(2,s_run.target[1]-626+(which==27 ? (i%2 ? 100 : -100) : 0));
      run_poll(); Motion_Poll(); tick+=20;
    }
    if(which==27) return motion_fault(8) && !console_contains("POS DONE") && starts==count0;
    return corexy_get_move_state()==COREXY_MOVE_DONE && console_contains("POS DONE") && starts==count0;
  }
  if(which==25) {
    /* Field log: target (78.64,86.72), stable A error +2, B error -654.
     * This is about 0.20 mm per XY coordinate, inside the existing 0.5 mm
     * positioning contract. Stop and verify fresh samples before DONE. */
    line_at(76.06f,76.06f);
    Motion_SubmitXY(78.64f,86.72f,20,"FIELD LOG"); Motion_Poll();
    while(!starts && tick<2000) motion_tick();
    if(!starts) return 0;
    automatic=0;
    tick=s_run.t0+s_move_ms;
    for(i=0;i<120 && corexy_move_busy();++i) {
      position_packet(1,s_run.target[0]+2);
      position_packet(2,s_run.target[1]-654);
      run_poll(); Motion_Poll(); tick+=20;
    }
    corexy_get_actual_pos(&x,&y);
    return corexy_get_move_state()==COREXY_MOVE_DONE && !Motion_IsBusy() &&
      s_run.post_stop && console_contains("POS DONE") &&
      host_fabsf(x-78.64f)<0.21f && host_fabsf(y-86.72f)<0.21f;
  }
  if(which==22 || which==23 || which==24) {
    line_at(10,10);
    Motion_SubmitXY(10.27f,9.50f,20,"LINE TEST");
    t0=tick;
    while(!s_run.post_stop && Motion_IsBusy() && tick-t0<2000) motion_tick();
    if(!s_run.post_stop || console_contains("POS DONE")) return 0;
    if(which==24) {
      feedback_mask=1;
      motion_run(1000);
      return motion_fault(3) && !console_contains("POS DONE");
    }
    if(which==22) {
      /* Both motor encoders shifting by 0.58 mm implies 0.58 mm X error. */
      physical[0]=origin[0]+s_run.target[0]-0.58f*ENC_COUNTS_PER_MM;
      physical[1]=origin[1]+s_run.target[1]-0.58f*ENC_COUNTS_PER_MM;
      count0=starts;
      while(s_run.post_stop && Motion_IsBusy() && tick-t0<2000) motion_tick();
      if(!Motion_IsBusy() || console_contains("POS DONE") || starts<=count0) return 0;
      motion_run(3000);
      corexy_get_actual_pos(&x,&y);
      return !Motion_IsBusy() && corexy_is_calibrated() && console_contains("POS DONE") &&
        host_fabsf(x-10.27f)<=COREXY_POSITION_TOL_MM && host_fabsf(y-9.50f)<=COREXY_POSITION_TOL_MM;
    }
    /* Stop ACK alone must not complete the task: fresh stable feedback is required. */
    count0=tick; motion_tick();
    if(!Motion_IsBusy() || console_contains("POS DONE")) return 0;
    motion_run(2000);
    return !Motion_IsBusy() && corexy_is_calibrated() && tick-count0>=COREXY_SETTLE_MS &&
      console_contains("POS DONE");
  }
  return 0;
}
