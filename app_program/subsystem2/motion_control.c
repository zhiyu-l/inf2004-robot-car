#include "motion_control.h"
#include "motor.h"
#include "encoder.h"
#include "motion_pid_core.h"
#include <limits.h>

/* One owner task only; no new task and no motor writes from encoder ISR. */
typedef struct {
    motion_state_t state;
    uint32_t speed_mm_s, target_mm, distance_mm;
    UINT faults;
    bool busy, sample_valid;
    int16_t last_left, last_right;
    uint32_t last_ms, left_edge_ms, right_edge_ms, start_ms;
    bool left_started, right_started;
    float measured_left, measured_right, target_left, target_right;
    int left_duty, right_duty;
    s2_pid_t left_pid, right_pid;
} motion_data_t;
static motion_data_t m = { .state=MOTION_IDLE, .speed_mm_s=100U };
static int32_t odo_left, odo_right;
static uint64_t odo_um;

static bool now_ms(uint32_t *value)
{
    SYSTIM t;
    if (tk_get_otm(&t)!=E_OK) return false;
    *value=(uint32_t)t.lo;
    return true;
}
static uint32_t magnitude(int16_t n)
{ return n<0 ? (uint32_t)(-(int32_t)n) : (uint32_t)n; }
static uint32_t travel_um(int16_t n, uint32_t cpr)
{ return (uint32_t)(((uint64_t)magnitude(n)*S2_PID_WHEEL_CIRCUMFERENCE_UM)/cpr); }
static uint32_t average_mm(const ENCODER_COUNTS *c)
{ return (travel_um(c->left,S2_PID_LEFT_CPR)+travel_um(c->right,S2_PID_RIGHT_CPR))/2000U; }
static void reset_loop(void)
{
    s2_pid_reset(&m.left_pid); s2_pid_reset(&m.right_pid);
    m.sample_valid=false;
    m.left_started=false; m.right_started=false;
    m.measured_left=0.0f; m.measured_right=0.0f;
    m.target_left=0.0f; m.target_right=0.0f;
    m.left_duty=0; m.right_duty=0;
}
static void latch(UINT fault)
{
    m.faults |= fault;
    m.busy=false; m.state=MOTION_FAULT;
    reset_loop();
    if (motor_stop_all()!=E_OK) m.faults |= MOTION_FAULT_MOTOR_IO;
}
static void read_counts(ENCODER_COUNTS *c)
{
    uint32_t distance;
    encoder_get_counts(c);
    distance=average_mm(c);
    m.distance_mm=distance>MOTION_FEEDBACK_DISTANCE_MAX_MM ?
        MOTION_FEEDBACK_DISTANCE_MAX_MM : distance;
    if (((UINT)c->faults & ~m.faults)!=0U) latch((UINT)c->faults);
}
static bool apply(int left, int right)
{
    if (motor_set_duty(MOTOR_1,left)!=E_OK || motor_set_duty(MOTOR_2,right)!=E_OK) {
        latch(MOTION_FAULT_MOTOR_IO); return false;
    }
    m.left_duty=left; m.right_duty=right;
    return true;
}
static bool quantise(float v,float lo,float hi,float scale,uint32_t *result)
{
    if (!(v>=lo && v<=hi)) return false;
    *result=(uint32_t)(v*scale+0.5f); return true;
}
static void directions(int *left,int *right)
{
    *left=(m.state==MOTION_BACKWARD || m.state==MOTION_TURN_LEFT) ? -1 : 1;
    *right=(m.state==MOTION_BACKWARD || m.state==MOTION_TURN_RIGHT) ? -1 : 1;
}
static float feedforward(float target,int sign,bool left)
{
    float duty=target*S2_PID_FF_DUTY_PER_MM_S;
    if (left) duty+=sign>0 ? S2_PID_FORWARD_LEFT_TRIM : S2_PID_REVERSE_LEFT_TRIM;
    else duty+=sign>0 ? S2_PID_FORWARD_RIGHT_TRIM : S2_PID_REVERSE_RIGHT_TRIM;
    return s2_limit(duty,0.0f,S2_PID_MAX_DUTY);
}
static void targets(uint32_t remaining,int dl,int dr)
{
    float speed=(float)m.speed_mm_s;
    /* Slow target near turn completion. No speed-up for already low targets. */
    if ((m.state==MOTION_TURN_LEFT || m.state==MOTION_TURN_RIGHT) && remaining<25U) {
        float floor=speed<(float)S2_PID_MIN_SPEED_MM_S ? speed : (float)S2_PID_MIN_SPEED_MM_S;
        speed=floor+(speed-floor)*(float)remaining/25.0f;
    }
    m.target_left=(float)dl*speed;
    m.target_right=(float)dr*speed;
}
static int round_duty(float value)
{ return (int)(value+0.5f); }

/* Compatibility path: preserve the former duty mapping and corrections. */
static int legacy_base(void)
{
    int duty=(int)(m.speed_mm_s*3U/10U);
    return duty<20 ? 20 : (duty>100 ? 100 : duty);
}
static int legacy_trim(int sign, bool left)
{
    if (left) return (int)(sign>0 ? S2_PID_FORWARD_LEFT_TRIM : S2_PID_REVERSE_LEFT_TRIM);
    return (int)(sign>0 ? S2_PID_FORWARD_RIGHT_TRIM : S2_PID_REVERSE_RIGHT_TRIM);
}
static void legacy_apply(const ENCODER_COUNTS *c, bool correction_enabled)
{
    int dl,dr,base=legacy_base(),ul,ur,correction=0;
    int32_t error=(int32_t)travel_um(c->left,S2_PID_LEFT_CPR)-
                  (int32_t)travel_um(c->right,S2_PID_RIGHT_CPR);
    bool turning=m.state==MOTION_TURN_LEFT || m.state==MOTION_TURN_RIGHT;
    directions(&dl,&dr);
    ul=base+legacy_trim(dl,true); ur=base+legacy_trim(dr,false);
    if (ul>100) ul=100;
    if (ur>100) ur=100;
    if (correction_enabled && turning) {
        uint32_t remaining=m.target_mm-m.distance_mm;
        int fl=16+legacy_trim(dl,true),fr=16+legacy_trim(dr,false);
        if (remaining<25U) {
            if (ul>fl) ul=fl+(ul-fl)*(int)remaining/25;
            if (ur>fr) ur=fr+(ur-fr)*(int)remaining/25;
        }
        correction=(int)(((int64_t)error*12)/1000000);
        ul=dl*ul-correction; ur=dr*ur+correction;
    } else {
        if (correction_enabled) {
            correction=(int)(error/5000);
            if (correction>8) correction=8;
            if (correction< -8) correction= -8;
        }
        ul=dl*(ul-correction); ur=dr*(ur+correction);
    }
    (void)apply((int)s2_limit((float)ul,-100,100),
                (int)s2_limit((float)ur,-100,100));
}
static int startup_output(float output, int sign, bool left, bool started, uint32_t now)
{
    if (!started && now-m.start_ms<S2_PID_STARTUP_MS) {
        float floor=left ? S2_PID_START_LEFT_DUTY :
            (sign>0 ? S2_PID_START_RIGHT_FORWARD_DUTY : S2_PID_START_RIGHT_REVERSE_DUTY);
        if (output<floor) output=floor;
    }
    return round_duty(s2_limit(output,0.0f,S2_PID_MAX_DUTY));
}

static motion_status_t begin(motion_state_t state,uint32_t target)
{
    ENCODER_COUNTS c;
    uint32_t now;
    int dl,dr;
    read_counts(&c);
    if (m.faults) return MOTION_FAULTED;
    if (m.busy) return MOTION_BUSY;
    if (S2_PID_ENABLED && m.speed_mm_s<S2_PID_MIN_SPEED_MM_S) return MOTION_INVALID_PARAM;
    if (motor_stop_all()!=E_OK) { latch(MOTION_FAULT_MOTOR_IO); return MOTION_FAULTED; }
    reset_loop();
    encoder_reset_counts(); read_counts(&c);
    if (m.faults) return MOTION_FAULTED;
    if (!S2_PID_ENABLED) {
        m.distance_mm=0U; m.target_mm=target; m.state=state; m.busy=true;
        legacy_apply(&c,false);
        return m.faults ? MOTION_FAULTED : MOTION_OK;
    }
    if (!now_ms(&now)) { latch(MOTION_FAULT_CONTROL); return MOTION_FAULTED; }
    m.last_left=c.left; m.last_right=c.right;
    m.start_ms=now; m.last_ms=now; m.left_edge_ms=now; m.right_edge_ms=now;
    m.distance_mm=0U; m.target_mm=target; m.state=state; m.busy=true;
    directions(&dl,&dr); targets(target,dl,dr);
    /* Initial feedforward is capped; feedback becomes valid after a sample. */
    if (!apply(dl*startup_output(feedforward((float)m.speed_mm_s,dl,true),dl,true,false,now),
               dr*startup_output(feedforward((float)m.speed_mm_s,dr,false),dr,false,false,now)))
        return MOTION_FAULTED;
    return MOTION_OK;
}
void motion_init(void)
{
    ENCODER_COUNTS c;
    m.busy=false; reset_loop();
    m.target_mm=0U; m.distance_mm=0U; m.speed_mm_s=100U;
    if (motor_stop_all()!=E_OK) latch(MOTION_FAULT_MOTOR_IO);
    read_counts(&c);
    m.state=m.faults ? MOTION_FAULT : MOTION_IDLE;
}
void motion_update(void)
{
    ENCODER_COUNTS c;
    uint32_t now,elapsed,remaining;
    int32_t delta_l,delta_r;
    int dl,dr;
    float dt,raw_l,raw_r,alpha,speed_l,speed_r,output_l,output_r;
    if (!m.busy) return;
    read_counts(&c);
    if (m.faults) return;
    if (m.distance_mm>=m.target_mm) { motion_stop(); return; }
    if (!S2_PID_ENABLED) { legacy_apply(&c,true); return; }
    if (!now_ms(&now)) { latch(MOTION_FAULT_CONTROL); return; }
    elapsed=now-m.last_ms;
    if (elapsed>S2_PID_MAX_GAP_MS) { latch(MOTION_FAULT_CONTROL); return; }
    if (elapsed<S2_PID_PERIOD_MS) return;
    delta_l=(int32_t)c.left-(int32_t)m.last_left;
    delta_r=(int32_t)c.right-(int32_t)m.last_right;
    if (delta_l) { m.left_edge_ms=now; m.left_started=true; }
    if (delta_r) { m.right_edge_ms=now; m.right_started=true; }
    if ((now-m.left_edge_ms>=S2_PID_NO_EDGE_MS) ||
        (now-m.right_edge_ms>=S2_PID_NO_EDGE_MS)) {
        latch(MOTION_FAULT_CONTROL); return;
    }
    dt=(float)elapsed/1000.0f;
    raw_l=(float)delta_l*S2_PID_LEFT_FORWARD_SIGN*
        ((float)S2_PID_WHEEL_CIRCUMFERENCE_UM/(float)S2_PID_LEFT_CPR)/(float)elapsed;
    raw_r=(float)delta_r*S2_PID_RIGHT_FORWARD_SIGN*
        ((float)S2_PID_WHEEL_CIRCUMFERENCE_UM/(float)S2_PID_RIGHT_CPR)/(float)elapsed;
    alpha=dt/(S2_PID_SPEED_FILTER_S+dt);
    if (!m.sample_valid) { m.measured_left=raw_l; m.measured_right=raw_r; }
    else { m.measured_left+=alpha*(raw_l-m.measured_left);
           m.measured_right+=alpha*(raw_r-m.measured_right); }
    m.sample_valid=true;
    m.last_left=c.left; m.last_right=c.right; m.last_ms=now;
    remaining=m.target_mm-m.distance_mm;
    directions(&dl,&dr); targets(remaining,dl,dr);
    speed_l=m.target_left*(float)dl; speed_r=m.target_right*(float)dr;
    output_l=s2_pid_step(&m.left_pid,speed_l,m.measured_left*(float)dl,dt,
                         feedforward(speed_l,dl,true));
    output_r=s2_pid_step(&m.right_pid,speed_r,m.measured_right*(float)dr,dt,
                         feedforward(speed_r,dr,false));
    (void)apply(dl*startup_output(output_l,dl,true,m.left_started,now),
                dr*startup_output(output_r,dr,false,m.right_started,now));
}
static motion_status_t straight(float value,motion_state_t state)
{
    uint32_t mm;
    if (!quantise(value,0.1f,1000.0f,10.0f,&mm)) return MOTION_INVALID_PARAM;
    return begin(state,mm);
}
static motion_status_t turn(float value,motion_state_t state)
{
    uint32_t angle,mm;
    const uint64_t denominator=100000ULL*3600U;
    if (!quantise(value,0.1f,360.0f,10.0f,&angle)) return MOTION_INVALID_PARAM;
    mm=(uint32_t)((314159ULL*110U*angle+denominator/2U)/denominator);
    if (!mm) return MOTION_INVALID_PARAM;
    return begin(state,mm);
}
motion_status_t move_forward(float v) { return straight(v,MOTION_FORWARD); }
motion_status_t move_backward(float v) { return straight(v,MOTION_BACKWARD); }
motion_status_t turn_left(float v) { return turn(v,MOTION_TURN_LEFT); }
motion_status_t turn_right(float v) { return turn(v,MOTION_TURN_RIGHT); }
motion_status_t motion_execute(motion_command_t cmd,float value)
{
    switch(cmd) {
    case CMD_FORWARD:return move_forward(value);
    case CMD_BACKWARD:return move_backward(value);
    case CMD_LEFT:return turn_left(value);
    case CMD_RIGHT:return turn_right(value);
    case CMD_STOP:motion_stop();return m.faults ? MOTION_FAULTED : MOTION_OK;
    default:return MOTION_INVALID_PARAM;
    }
}
void motion_stop(void)
{
    ENCODER_COUNTS c;
    if (motor_stop_all()!=E_OK) m.faults |= MOTION_FAULT_MOTOR_IO;
    m.busy=false; reset_loop(); read_counts(&c);
    m.state=m.faults ? MOTION_FAULT : MOTION_STOPPED;
}
motion_status_t motion_set_base_speed(float value)
{
    uint32_t speed;
    if (!quantise(value,0.1f,50.0f,10.0f,&speed)) return MOTION_INVALID_PARAM;
    if (m.faults) return MOTION_FAULTED;
    if (S2_PID_ENABLED && speed<S2_PID_MIN_SPEED_MM_S) return MOTION_INVALID_PARAM;
    m.speed_mm_s=speed;
    if (!S2_PID_ENABLED && m.busy) {
        ENCODER_COUNTS c; read_counts(&c);
        if (!m.faults) legacy_apply(&c,false);
        if (m.faults) return MOTION_FAULTED;
    }
    return MOTION_OK;
}
float motion_get_base_speed(void) { return (float)m.speed_mm_s/10.0f; }
int32_t motion_get_left_ticks(void) { ENCODER_COUNTS c;read_counts(&c);return c.left; }
int32_t motion_get_right_ticks(void) { ENCODER_COUNTS c;read_counts(&c);return c.right; }
float motion_get_distance_cm(void) { ENCODER_COUNTS c;read_counts(&c);return (float)m.distance_mm/10.0f; }
motion_state_t motion_get_state(void) { return m.state; }
bool motion_is_busy(void) { return m.busy; }
motion_pid_feedback_t motion_get_pid_feedback(void)
{
    motion_pid_feedback_t f={0};
    uint32_t now;
    f.left_target_mm_s=m.target_left; f.right_target_mm_s=m.target_right;
    f.left_measured_mm_s=m.measured_left; f.right_measured_mm_s=m.measured_right;
    f.left_duty=m.left_duty; f.right_duty=m.right_duty;
    f.sample_age_ms=UINT32_MAX;
    if (now_ms(&now)) f.sample_age_ms=now-m.last_ms;
    f.sample_valid=m.busy && m.sample_valid && !m.faults &&
        f.sample_age_ms<=S2_PID_MAX_GAP_MS;
    return f;
}
motion_feedback_t motion_get_feedback(void)
{
    ENCODER_COUNTS c;
    motion_feedback_t f={0};
    motion_pid_feedback_t p;
    read_counts(&c); p=motion_get_pid_feedback();
    f.left_ticks=c.left;f.right_ticks=c.right;
    if (p.sample_valid && p.left_measured_mm_s>=-500.0f && p.left_measured_mm_s<=500.0f &&
        p.right_measured_mm_s>=-500.0f && p.right_measured_mm_s<=500.0f) {
        f.left_speed_mm_s=(int32_t)p.left_measured_mm_s;
        f.right_speed_mm_s=(int32_t)p.right_measured_mm_s;
        f.speed_valid=1U;
    }
    f.distance_mm=m.distance_mm;f.state=m.state;f.busy=m.busy;f.faults=m.faults;
    return f;
}
void motion_reset_encoders(void)
{
    ENCODER_COUNTS c;
    if (m.busy) return;
    if (motor_stop_all()!=E_OK) { latch(MOTION_FAULT_MOTOR_IO);return; }
    reset_loop();encoder_reset_counts();encoder_get_counts(&c);
    m.faults=(UINT)c.faults;m.distance_mm=average_mm(&c);m.target_mm=0U;
    m.state=m.faults ? MOTION_FAULT : MOTION_STOPPED;
}
/* Defined modular difference avoids signed subtraction overflow at wrap. */
static int64_t edge_delta(int32_t current,int32_t previous)
{
    uint32_t d=(uint32_t)current-(uint32_t)previous;
    return d<=INT32_MAX ? (int64_t)d : (int64_t)d-4294967296LL;
}
void motion_odometer_reset(void)
{ encoder_get_odometer(&odo_left,&odo_right);odo_um=0U; }
uint32_t motion_odometer_update(void)
{
    int32_t left,right;
    int64_t lum,rum,centre;
    uint64_t distance;
    encoder_get_odometer(&left,&right);
    lum=edge_delta(left,odo_left)*S2_PID_LEFT_FORWARD_SIGN*S2_PID_WHEEL_CIRCUMFERENCE_UM/S2_PID_LEFT_CPR;
    rum=edge_delta(right,odo_right)*S2_PID_RIGHT_FORWARD_SIGN*S2_PID_WHEEL_CIRCUMFERENCE_UM/S2_PID_RIGHT_CPR;
    odo_left=left;odo_right=right;centre=(lum+rum)/2;
    distance=(uint64_t)(centre<0 ? -centre : centre);
    odo_um+=distance;
    return odo_um/1000U>UINT32_MAX ? UINT32_MAX : (uint32_t)(odo_um/1000U);
}
