#include <assert.h>
#include <stdio.h>
#include "motion_control.h"
#include "encoder.h"
static int duty[2];
static ENCODER_COUNTS counts;
ER tk_get_otm(SYSTIM *t) {(void)t;return -1;}
ER motor_set_duty(int n,INT v) {assert(v>=-100 && v<=100);duty[n]=v;return E_OK;}
ER motor_stop_all(void) {duty[0]=duty[1]=0;return E_OK;}
void encoder_get_counts(ENCODER_COUNTS *c) {*c=counts;}
void encoder_reset_counts(void) {counts.left=counts.right=0;counts.faults=0;}
void encoder_get_odometer(int32_t *l,int32_t *r) {*l=*r=0;}
int main(void) {
    motion_init();assert(motion_set_base_speed(3)==MOTION_OK);
    assert(move_forward(60)==MOTION_OK);assert(duty[0]==20 && duty[1]==22);
    motion_update();assert(motion_is_busy());assert(!motion_get_feedback().speed_valid);
    counts.left=-100;counts.right=0;motion_update();assert(duty[0]==13 && duty[1]==29);
    assert(motion_set_base_speed(10)==MOTION_OK);assert(duty[0]==30 && duty[1]==32);
    motion_stop();assert(motion_set_base_speed(3)==MOTION_OK);
    assert(move_backward(60)==MOTION_OK);assert(duty[0]==-20 && duty[1]==-36);motion_stop();
    assert(turn_left(90)==MOTION_OK);assert(duty[0]==-20 && duty[1]==22);motion_stop();
    assert(turn_right(90)==MOTION_OK);assert(duty[0]==20 && duty[1]==-36);motion_stop();
    assert(motion_set_base_speed(50)==MOTION_OK);
    assert(move_forward(60)==MOTION_OK);assert(duty[0]==100 && duty[1]==100);motion_stop();
    motion_update();assert(!motion_is_busy() && duty[0]==0 && duty[1]==0);
    assert(motion_set_base_speed(3)==MOTION_OK);assert(move_forward(1)==MOTION_OK);
    counts.left=-30;counts.right=30;motion_update();assert(!motion_is_busy());
    puts("PASS legacy duty mapping, trims, balance, speed update, completion, stop and clock independence");
    return 0;
}
