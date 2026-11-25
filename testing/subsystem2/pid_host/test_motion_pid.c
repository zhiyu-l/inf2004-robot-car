#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "motion_control.h"
#include "encoder.h"
#include "motion_pid_core.h"
static uint32_t clock_ms;
static int time_fail,stop_fail,write_fail;
static int duty[2];
static ENCODER_COUNTS counts;
static int32_t total_l,total_r;
ER tk_get_otm(SYSTIM *t) { if(time_fail)return -1;t->lo=clock_ms;t->hi=0;return E_OK; }
ER motor_set_duty(int n,INT v) {if(write_fail)return -1;assert(v>=-60 && v<=60);duty[n]=v;return E_OK;}
ER motor_stop_all(void) {duty[0]=duty[1]=0;return stop_fail ? -1:E_OK;}
void encoder_get_counts(ENCODER_COUNTS *c) {*c=counts;}
void encoder_reset_counts(void) {counts.left=counts.right=0;counts.faults=0;}
void encoder_get_odometer(int32_t *l,int32_t *r) {*l=total_l;*r=total_r;}
static void fresh(void) {
    time_fail=stop_fail=write_fail=0;motion_stop();motion_reset_encoders();motion_init();
}
static void tick(int l,int r) {
    counts.left=(int16_t)(counts.left+l);counts.right=(int16_t)(counts.right+r);
    total_l+=l;total_r+=r;clock_ms+=50;motion_update();
}
int main(void) {
    motion_feedback_t f;motion_pid_feedback_t p;float sum;int i;
    fresh();
    assert(motion_set_base_speed(3)==MOTION_INVALID_PARAM);
    assert(motion_get_base_speed()==10.0f);
    assert(!motion_is_busy());assert(duty[0]==0 && duty[1]==0);
    assert(move_forward(NAN)==MOTION_INVALID_PARAM);
    assert(move_forward(INFINITY)==MOTION_INVALID_PARAM);
    assert(move_forward(-1)==MOTION_INVALID_PARAM);
    assert(turn_left(0.1f)==MOTION_INVALID_PARAM);
    assert(motion_set_base_speed(10)==MOTION_OK);
    assert(move_forward(60)==MOTION_OK);
    assert(move_forward(1)==MOTION_BUSY);
    tick(-4,4);f=motion_get_feedback();assert(f.speed_valid);
    assert(f.left_speed_mm_s>0 && f.right_speed_mm_s>0);
    motion_reset_encoders();assert(motion_is_busy());
    motion_stop();clock_ms+=50;motion_update();assert(duty[0]==0 && duty[1]==0);
    assert(!motion_get_feedback().speed_valid);
    puts("PASS init, validation, busy, active-reset refusal, stop-no-restart");
    fresh();assert(move_backward(60)==MOTION_OK);tick(4,-4);
    f=motion_get_feedback();assert(f.left_speed_mm_s<0 && f.right_speed_mm_s<0);
    assert(duty[0]<=0 && duty[1]<=0);
    fresh();assert(turn_left(90)==MOTION_OK);tick(4,4);
    assert(duty[0]<=0 && duty[1]>=0);
    fresh();assert(turn_right(90)==MOTION_OK);tick(-4,-4);
    assert(duty[0]>=0 && duty[1]<=0);
    puts("PASS signed reverse speed and both turn directions");
    fresh();assert(move_backward(60)==MOTION_OK);
    assert(duty[0]==-20 && duty[1]==-36);
    tick(0,0);assert(duty[0]<=-20 && duty[1]<=-36);
    for(i=0;i<5;i++)tick(0,0);
    assert(motion_is_busy());
    puts("PASS bounded startup assistance and low-speed guard");
    fresh();assert(move_forward(1)==MOTION_OK);tick(-30,30);
    assert(!motion_is_busy() && duty[0]==0 && duty[1]==0);
    fresh();assert(move_forward(60)==MOTION_OK);counts.faults=1;motion_update();
    assert(motion_get_feedback().faults & MOTION_FAULT_LEFT_ENCODER);
    motion_stop();assert(move_forward(1)==MOTION_FAULTED);
    motion_reset_encoders();assert(move_forward(1)==MOTION_OK);
    puts("PASS distance completion and latched overflow recovery");
    fresh();write_fail=1;assert(move_forward(60)==MOTION_FAULTED);
    assert(motion_get_feedback().faults & MOTION_FAULT_MOTOR_IO);
    fresh();stop_fail=1;motion_stop();assert(motion_get_feedback().faults & MOTION_FAULT_MOTOR_IO);
    fresh();time_fail=1;assert(move_forward(60)==MOTION_FAULTED);
    time_fail=0;assert(motion_get_feedback().faults & MOTION_FAULT_CONTROL);
    fresh();assert(move_forward(60)==MOTION_OK);clock_ms+=251;motion_update();
    assert(motion_get_feedback().faults & MOTION_FAULT_CONTROL);
    fresh();assert(move_forward(60)==MOTION_OK);for(i=0;i<20;i++)tick(0,0);
    assert(motion_get_feedback().faults & MOTION_FAULT_CONTROL);
    puts("PASS motor/time errors, overdue update, missing-edge timeout");
    fresh();clock_ms=UINT32_MAX-20;assert(move_forward(60)==MOTION_OK);tick(-4,4);
    assert(motion_is_busy() && motion_get_feedback().speed_valid);
    clock_ms+=251;p=motion_get_pid_feedback();assert(!p.sample_valid);motion_stop();
    fresh();motion_odometer_reset();total_l-=630;total_r+=630;
    assert(motion_odometer_update()==232);
    total_l+=630;total_r-=630;assert(motion_odometer_update()==464);
    total_l+=630;total_r+=630;assert(motion_odometer_update()==464);
    puts("PASS time wrap, stale sample, odometer forward/reverse/spin");
    {s2_pid_t pid;s2_pid_reset(&pid);for(i=0;i<1000;i++) {
        float u=s2_pid_step(&pid,500,0,0.05f,60);assert(u>=0 && u<=60);
    } assert(fabsf(pid.integral)<0.001f);
    sum=0;for(i=0;i<20;i++)sum+=s2_pid_step(&pid,30,100,0.05f,20);
    assert(sum<20*20);s2_pid_reset(&pid);assert(pid.integral==0);
    }
    puts("PASS saturation anti-windup, overspeed response, integral reset");
    /* Simplified wheel model: regression check only, NOT car calibration. */
    { s2_pid_t pid;float speed=0,u=0;s2_pid_reset(&pid);
      for(i=0;i<400;i++) {u=s2_pid_step(&pid,60,speed,0.05f,20);
          speed+=0.05f/0.2f*(2.0f*u-speed);}
      assert(fabsf(speed-60)<2.0f);
    }
    puts("PASS illustrative first-order model convergence (not hardware evidence)");

    /* Stress assumptions only: these parameters are NOT identified car data. */
    {
        s2_pid_t left,right; float vl=0,vr=0,ul,ur;
        s2_pid_reset(&left);s2_pid_reset(&right);
        for(i=0;i<600;i++) {
            ul=s2_pid_step(&left,100,vl,0.05f,11);
            ur=s2_pid_step(&right,100,vr,0.05f,13);
            vl+=(0.05f/(0.034f+0.05f))*(9.3f*ul-vl);
            vr+=(0.05f/(0.2f+0.05f))*(6.0f*ur-vr);
            assert(isfinite(vl) && isfinite(vr));
            assert(ul>=0 && ul<=60 && ur>=0 && ur<=60);
        }
        assert(fabsf(vl-100)<3 && fabsf(vr-100)<3);
        assert(ur>ul);
    }
    puts("PASS assumed fast/weak asymmetric model bounds and convergence (not car validation)");
    return 0;
}
