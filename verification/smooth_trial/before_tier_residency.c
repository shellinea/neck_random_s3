#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>
#include <fcntl.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_random.h"

/* Operator-specified yaw center/sweep and measured pitch endpoints.
 * The commanded yaw endpoints and combined clearance require bench verification.
 * Key GPIO12 active HIGH: hold3s to run; release to arm hold5s shutdown.
 * Shutdown returns through the pitch tiers, waits1500ms, stops PWM and servo supply.
 * Logical standby keeps GPIO21 HIGH so S3 can detect the next press.
 */
#define BOARD_POWER_WAKEUP_PIN 12
#define POWER_ON_HOLD_MS 3000
#define POWER_OFF_HOLD_MS 5000
#define KEY_RELEASE_MS 30
#define HOME_SETTLE_MS 1500
#define SERVO_COUNT 2
#define BOARD_POWER_EN_PIN 21
#define BOARD_POWER_PWM_PIN 11
#define YAW_CENTER_US 1500
#define YAW_SWEEP_US 160
#define PITCH_CENTER_US 1800
#define PITCH_MEASURED_MIN_US 1580
#define PITCH_STEP_US 80
#define PITCH_MIDDLE_US (PITCH_CENTER_US + PITCH_STEP_US)
#define PITCH_YAW_TAPER_TOP_US 1900 /* Keep the existing low-pitch yaw envelope. */
#define LIMIT_MARGIN_US 20
#define YAW_MIN_US (YAW_CENTER_US - YAW_SWEEP_US)
#define YAW_MAX_US (YAW_CENTER_US + YAW_SWEEP_US)
#define PITCH_MIN_US PITCH_CENTER_US
#define PITCH_MAX_US (PITCH_MIDDLE_US + PITCH_STEP_US)
#define YAW_SLOW_US_S 125
#define YAW_MID_US_S 175
#define YAW_FAST_US_S 220
#define PITCH_SLOW_US_S 45
#define PITCH_MID_US_S 70
#define PITCH_FAST_US_S 90
#define HOLD_SHORT_MS 200
#define HOLD_MID_MS 650
#define HOLD_LONG_MS 850
#define UPDATE_MS 20
#define PWM_HZ 50
#define PWM_BITS 14
#define MOVE_MIN_MS 400
#define BRAKE_MS 160
#define ACTION_COUNT 5U
#define LEFT_HALF_QUOTA 5U
#define RIGHT_HALF_QUOTA 5U
#define FULL_SWEEP_QUOTA 6U
#define SWEEPS_PER_RAISED_VISIT 2U
#define SMALL_YAW_US 55
#define SMALL_OUT_HOLD_MS 150
#define WIDE_DEMO_YAW_US 160
#define SIDE_UP_YAW_US 55
#define JOG_REPEAT_US 150000LL
#define JOG_LEASE_US 110000LL
static const char *TAG="NECK_MOTIFS";
static const gpio_num_t servo_pins[SERVO_COUNT]={13,14};
static const ledc_channel_t servo_channels[SERVO_COUNT]={LEDC_CHANNEL_0,LEDC_CHANNEL_1};
typedef struct { int yaw; int pitch; } position_t;
typedef enum { LINE } path_t;
typedef enum { TEMPO_SLOW, TEMPO_MID, TEMPO_FAST } tempo_t;
typedef struct { position_t to; path_t path; int bow_us; int duration_ms; } segment_t;
typedef struct {
    /* Auto lift: one setup, four vertical legs and three visits of at most four yaw legs. */
    segment_t seg[17];
    unsigned count,hold_ms,raised_sweep_mask;
    const char *name;
    unsigned pause_after_segment,upper_short_hold_mask;
} action_t;
enum { MONITOR_CENTER=ACTION_COUNT+1, MONITOR_RESUME,
       MONITOR_JOG_LEFT, MONITOR_JOG_RIGHT, MONITOR_JOG_UP, MONITOR_JOG_DOWN, MONITOR_POSE };
typedef struct { unsigned pending; tempo_t tempo; unsigned hold_ms,sweep_select; bool hold_mode; } monitor_t;
typedef struct { unsigned slot; uint8_t left[ACTION_COUNT]; } schedule_t;
typedef struct {
    unsigned direction,phase;
    int64_t last_key_at,lease_until,next_step;
    bool dirty;
} jog_t;
typedef enum { FINISHED, REPLACED, SHUTDOWN } motion_result_t;
static int clamp(int x,int lo,int hi) { return x<lo?lo:x>hi?hi:x; }
/* Keep the old wide/low taper and allow only the approved narrow lane when raised.
 * Clip the yaw axis at the selected pitch; a sweep can never pull pitch off its tier. */
static int yaw_room_for_pitch(int pitch) {
    const int height=PITCH_YAW_TAPER_TOP_US-PITCH_CENTER_US;
    int old_room=YAW_SWEEP_US*clamp(PITCH_YAW_TAPER_TOP_US-pitch,0,height)/height;
    return old_room>SIDE_UP_YAW_US?old_room:SIDE_UP_YAW_US;
}
static position_t constrain(position_t p) {
    p.pitch=clamp(p.pitch,PITCH_MIN_US,PITCH_MAX_US);
    int room=yaw_room_for_pitch(p.pitch);
    p.yaw=clamp(p.yaw,YAW_CENTER_US-room,YAW_CENTER_US+room);
    return p;
}
static uint32_t duty_for(int pulse_us) {
    return ((uint32_t)pulse_us*(1U<<PWM_BITS)+10000U)/20000U;
}
static void output(position_t p,int report) {
    p=constrain(p);
    int pulses[2]={p.yaw,p.pitch};
    for(int i=0;i<SERVO_COUNT;i++) {
        ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE,servo_channels[i],duty_for(pulses[i])));
        ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE,servo_channels[i]));
        if(report) {
            ESP_LOGI(TAG,"GPIO%d pulse_us=%d duty_set=%lu duty_read=%lu hz=%lu",
                servo_pins[i],pulses[i],(unsigned long)duty_for(pulses[i]),
                (unsigned long)ledc_get_duty(LEDC_LOW_SPEED_MODE,servo_channels[i]),
                (unsigned long)ledc_get_freq(LEDC_LOW_SPEED_MODE,LEDC_TIMER_0));
        }
    }
}
static int min_duration(int delta,int speed) { return (delta*1875+speed-1)/speed; }
static segment_t plan_segment(position_t from,position_t to,int yaw_speed,int pitch_speed) {
    segment_t s={.to=constrain(to),.path=LINE};
    int y=min_duration(abs(s.to.yaw-from.yaw),yaw_speed);
    (void)pitch_speed; /* Planned vertical legs always use the existing middle cap. */
    int p=min_duration(abs(s.to.pitch-from.pitch),PITCH_MID_US_S);
    s.duration_ms=y>p?y:p;
    if(s.duration_ms<MOVE_MIN_MS) s.duration_ms=MOVE_MIN_MS;
    return s;
}
static void add_leg(action_t *a,position_t *from,position_t to,int ys,int ps) {
    to=constrain(to);
    if(to.yaw==from->yaw && to.pitch==from->pitch) return;
    a->seg[a->count++]=plan_segment(*from,to,ys,ps);
    *from=to;
}
static void add_raised_sweep(action_t *a,position_t *from,int ps) {
    int side=from->yaw<YAW_CENTER_US?-1:1;
    add_leg(a,from,(position_t){YAW_CENTER_US+side*SIDE_UP_YAW_US,from->pitch},YAW_MID_US_S,ps);
    a->raised_sweep_mask|=1U<<a->count;
    add_leg(a,from,(position_t){YAW_CENTER_US-side*SIDE_UP_YAW_US,from->pitch},YAW_MID_US_S,ps);
}
static void lower_to_level(action_t *a,position_t *from,int ys,int ps,bool sweep_middle) {
    if(from->pitch>PITCH_MIDDLE_US) {
        add_leg(a,from,(position_t){from->yaw,PITCH_MIDDLE_US},ys,ps);
        if(sweep_middle) add_raised_sweep(a,from,ps);
    }
    add_leg(a,from,(position_t){from->yaw,PITCH_CENTER_US},ys,ps);
}
static action_t plan_wide(position_t from,bool high) {
    action_t a={.name="continuous_level_sweep"};
    from=constrain(from);
    lower_to_level(&a,&from,YAW_FAST_US_S,PITCH_FAST_US_S,true);
    int offset=high?WIDE_DEMO_YAW_US:-WIDE_DEMO_YAW_US;
    /* If necessary approach the first edge, then cross the midpoint in one segment. */
    add_leg(&a,&from,(position_t){YAW_CENTER_US+offset,PITCH_CENTER_US},YAW_FAST_US_S,PITCH_FAST_US_S);
    add_leg(&a,&from,(position_t){YAW_CENTER_US-offset,PITCH_CENTER_US},YAW_FAST_US_S,PITCH_FAST_US_S);
    return a;
}
static action_t plan_action_kind(unsigned id,position_t from,tempo_t tempo,bool layered) {
    if(id==3) return plan_wide(from,from.yaw>YAW_CENTER_US);
    static const int yaw_speeds[]={YAW_SLOW_US_S,YAW_MID_US_S,YAW_FAST_US_S};
    static const int pitch_speeds[]={PITCH_SLOW_US_S,PITCH_MID_US_S,PITCH_FAST_US_S};
    static const char *names[]={"small_left_home","small_right_home","continuous_level_sweep","left_then_up","right_then_up"};
    action_t a={0};
    if(id<1 || id>ACTION_COUNT) return a;
    if(id>=4 && tempo==TEMPO_SLOW) tempo=TEMPO_MID;
    const int ys=yaw_speeds[tempo],ps=pitch_speeds[tempo];
    a.name=names[id-1];
    from=constrain(from);
    lower_to_level(&a,&from,ys,ps,true);
    int side=(id==1 || id==4)?-1:1;
    if(id<=2) {
        if((from.yaw-YAW_CENTER_US)*side<SMALL_YAW_US) {
            add_leg(&a,&from,(position_t){YAW_CENTER_US+side*SMALL_YAW_US,PITCH_CENTER_US},ys,ps);
            a.pause_after_segment=a.count;
        }
        /* An inward follow-up from beyond the shoulder has no artificial stop there. */
        add_leg(&a,&from,(position_t){YAW_CENTER_US,PITCH_CENTER_US},ys,ps);
    } else {
        add_leg(&a,&from,(position_t){YAW_CENTER_US+side*SIDE_UP_YAW_US,PITCH_CENTER_US},ys,ps);
        if(layered) {
            add_leg(&a,&from,(position_t){from.yaw,PITCH_MIDDLE_US},ys,ps);
            add_raised_sweep(&a,&from,ps);
        }
        add_leg(&a,&from,(position_t){from.yaw,PITCH_MAX_US},ys,ps);
        add_raised_sweep(&a,&from,ps);
    }
    return a;
}
/* Keep u/i deterministic: they demonstrate both raised tiers. */
static action_t plan_action(unsigned id,position_t from,tempo_t tempo) {
    return plan_action_kind(id,from,tempo,true);
}
static action_t plan_recenter(position_t from) {
    action_t a={.name="manual_center"};
    from=constrain(from);
    lower_to_level(&a,&from,YAW_MID_US_S,PITCH_MID_US_S,false);
    add_leg(&a,&from,(position_t){YAW_CENTER_US,PITCH_CENTER_US},YAW_MID_US_S,PITCH_MID_US_S);
    return a;
}
/* Returning from manual elevation or an interrupted motif is not an automatic draw. */
static action_t plan_auto_recovery(position_t from) {
    action_t a={.name="recover_auto_level"};
    from=constrain(from);
    lower_to_level(&a,&from,YAW_MID_US_S,PITCH_MID_US_S,false);
    return a;
}
static unsigned next_motif(schedule_t *s,position_t from,unsigned last,uint32_t ticket) {
    /* Left/right half-sweeps 25% each, full yaw sweep 30%, left/right lifts 10% each. */
    if(s->slot==0) *s=(schedule_t){.left={LEFT_HALF_QUOTA,RIGHT_HALF_QUOTA,FULL_SWEEP_QUOTA,2,2}};
    unsigned chosen=0;
    if(last==3) {
        unsigned same=from.yaw<YAW_CENTER_US?4U:5U;
        if(s->left[same-1]) chosen=same;
    }
    /* Prefer varied gestures and same-side returns; relax at the tail of a bag. */
    for(unsigned pass=0;!chosen && pass<3;pass++) {
        unsigned weight[ACTION_COUNT]={0},total=0;
        for(unsigned id=1;id<=ACTION_COUNT;id++) {
            bool small=id<=2, last_small=last>=1 && last<=2;
            bool wrong_side=small && abs(from.yaw-YAW_CENTER_US)>=SMALL_YAW_US &&
                ((id==1 && from.yaw>YAW_CENTER_US) || (id==2 && from.yaw<YAW_CENTER_US));
            if(pass<2 && id==3 && last==3) continue;
            if(pass==0 && (id==last || (small && last_small) || wrong_side)) continue;
            weight[id-1]=s->left[id-1]; total+=weight[id-1];
        }
        if(!total) continue;
        unsigned pick=ticket%total;
        for(unsigned id=1;id<=ACTION_COUNT;id++) {
            if(pick<weight[id-1]) { chosen=id; break; }
            pick-=weight[id-1];
        }
    }
    if(!chosen) return 1; /* Defensive; slot and remaining totals agree in normal operation. */
    s->left[chosen-1]--;
    s->slot=(s->slot+1U)%20U;
    return chosen;
}
/* Each pair of completed automatic lifts contains one direct and one layered route. */
typedef struct { unsigned remaining; } ascent_route_t;
static bool draw_ascent_route(ascent_route_t *bag,uint32_t ticket) {
    if(!bag->remaining) bag->remaining=3U;
    bool layered=bag->remaining==2U || (bag->remaining==3U && (ticket&1U));
    bag->remaining&=~(layered?2U:1U);
    return layered;
}
/* Independent shuffle: exactly one slow, two middle, one fast per four completions. */
typedef struct { unsigned remaining; } sweep_grade_t;
static unsigned draw_sweep_grade(sweep_grade_t *bag,uint32_t ticket) {
    static const unsigned grade[]={0,1,1,2};
    if(!bag->remaining) bag->remaining=15;
    unsigned n=0;
    for(unsigned i=0;i<4;i++) if(bag->remaining&(1U<<i)) n++;
    unsigned pick=ticket%n;
    for(unsigned i=0;i<4;i++) if(bag->remaining&(1U<<i)) {
        if(pick==0) { bag->remaining&=~(1U<<i); return grade[i]; }
        pick--;
    }
    return 1;
}
static void apply_sweep_grade(action_t *a,unsigned id,position_t from,unsigned grade) {
    for(unsigned i=0;i<a->count;i++) {
        segment_t *leg=&a->seg[i];
        bool horizontal=from.pitch==leg->to.pitch && from.yaw!=leg->to.yaw;
        bool raised=(a->raised_sweep_mask&(1U<<i))!=0;
        bool flat=from.pitch==PITCH_CENTER_US && (id<=2 || (id==3 && i+1==a->count));
        if(horizontal && (raised || flat)) {
            int ms=leg->duration_ms;
            if(grade==0) ms=(ms*130+99)/100;
            else if(grade==2 && (id!=3 || raised)) ms=(ms*75+99)/100;
            leg->duration_ms=ms<MOVE_MIN_MS?MOVE_MIN_MS:ms;
        }
        from=leg->to;
    }
}
typedef struct {
    uint8_t left[3];
    unsigned last;
    bool wide_start_high;
    sweep_grade_t grades;
} upper_rhythm_t;
static uint32_t rhythm_ticket(uint32_t *state) {
    uint32_t x=*state?*state:0x9e3779b9U;
    x^=x<<13; x^=x>>17; x^=x<<5;
    return *state=x;
}
static unsigned draw_upper_motif(upper_rhythm_t *r,uint32_t ticket) {
    unsigned left=r->left[0]+r->left[1]+r->left[2];
    if(!left) {
        r->left[0]=LEFT_HALF_QUOTA;
        r->left[1]=RIGHT_HALF_QUOTA;
        r->left[2]=FULL_SWEEP_QUOTA;
        left=LEFT_HALF_QUOTA+RIGHT_HALF_QUOTA+FULL_SWEEP_QUOTA;
    }
    /* Avoid repeating a motif when another type remains in the bag. */
    unsigned skip=r->last && left>r->left[r->last-1]?r->last:0;
    unsigned pick=ticket%(left-(skip?r->left[skip-1]:0));
    for(unsigned id=1;id<=3;id++) {
        if(id==skip) continue;
        if(pick<r->left[id-1]) { r->left[id-1]--; return r->last=id; }
        pick-=r->left[id-1];
    }
    return 1;
}
static int map_yaw(int yaw,int input_span,int output_span) {
    int delta=yaw-YAW_CENTER_US;
    int scaled=(abs(delta)*output_span+input_span/2)/input_span;
    return YAW_CENTER_US+(delta<0?-scaled:scaled);
}
/* Render exactly the flat yaw motifs at a reduced amplitude. Keep their duration,
 * direction rules, easing and half-sweep end pause; pitch never changes here. */
static void add_upper_motif(action_t *a,position_t *from,unsigned id,unsigned grade,bool wide_start_high) {
    position_t flat={map_yaw(from->yaw,SIDE_UP_YAW_US,WIDE_DEMO_YAW_US),PITCH_CENTER_US};
    action_t motif=id==3?plan_wide(flat,wide_start_high):plan_action_kind(id,flat,TEMPO_MID,false);
    apply_sweep_grade(&motif,id,flat,grade);
    for(unsigned i=0;i<motif.count;i++) {
        segment_t leg=motif.seg[i];
        leg.to=(position_t){map_yaw(leg.to.yaw,WIDE_DEMO_YAW_US,SIDE_UP_YAW_US),from->pitch};
        if(leg.to.yaw==from->yaw) continue;
        if(motif.pause_after_segment==i+1) a->upper_short_hold_mask|=1U<<a->count;
        a->seg[a->count++]=leg;
        *from=leg.to;
    }
}
static void add_upper_visit(action_t *a,position_t *from,upper_rhythm_t *r,uint32_t *seed,unsigned forced_grade) {
    if(!r->last) r->wide_start_high=from->yaw>YAW_CENTER_US;
    for(unsigned i=0;i<SWEEPS_PER_RAISED_VISIT;i++) {
        unsigned id=draw_upper_motif(r,rhythm_ticket(seed));
        unsigned grade=forced_grade?forced_grade-1:draw_sweep_grade(&r->grades,rhythm_ticket(seed));
        add_upper_motif(a,from,id,grade,r->wide_start_high);
        if(id==3) r->wide_start_high=!r->wide_start_high;
    }
}
static action_t plan_rhythmic_lift(unsigned id,position_t from,tempo_t tempo,bool layered,bool return_to_level,
        upper_rhythm_t upper[2],uint32_t seed,unsigned forced_grade) {
    action_t a={.name=id==4?"left_then_up":"right_then_up"};
    from=constrain(from);
    int ys=tempo==TEMPO_FAST?YAW_FAST_US_S:YAW_MID_US_S;
    /* A manual repeat can start raised; park in layers before re-entering. */
    lower_to_level(&a,&from,ys,PITCH_MID_US_S,false);
    add_leg(&a,&from,(position_t){YAW_CENTER_US+(id==4?-SIDE_UP_YAW_US:SIDE_UP_YAW_US),PITCH_CENTER_US},ys,PITCH_MID_US_S);
    if(layered) {
        add_leg(&a,&from,(position_t){from.yaw,PITCH_MIDDLE_US},ys,PITCH_MID_US_S);
        add_upper_visit(&a,&from,&upper[0],&seed,forced_grade);
    }
    add_leg(&a,&from,(position_t){from.yaw,PITCH_MAX_US},ys,PITCH_MID_US_S);
    add_upper_visit(&a,&from,&upper[1],&seed,forced_grade);
    if(return_to_level) {
        a.pause_after_segment=a.count;
        add_leg(&a,&from,(position_t){from.yaw,PITCH_MIDDLE_US},ys,PITCH_MID_US_S);
        add_upper_visit(&a,&from,&upper[0],&seed,forced_grade);
        add_leg(&a,&from,(position_t){from.yaw,PITCH_CENTER_US},ys,PITCH_MID_US_S);
    }
    return a;
}
static tempo_t pick_auto_tempo(unsigned id,uint32_t ticket) {
    if(id==3) return TEMPO_FAST;
    if(id>=4) return ticket%2U?TEMPO_FAST:TEMPO_MID;
    return TEMPO_MID;
}
static unsigned pick_hold_ms(unsigned id,uint32_t ticket) {
    if(id>=4 && id<=ACTION_COUNT) return ticket%2U?HOLD_LONG_MS:HOLD_SHORT_MS;
    return 0;
}
static const char *tempo_name(tempo_t tempo) {
    return tempo==TEMPO_SLOW?"SLOW":tempo==TEMPO_MID?"MID":"FAST";
}
static float unit(float t) { return t<0.0f?0.0f:t>1.0f?1.0f:t; }
static float ease(float t) { return t*t*t*(10.0f+t*(-15.0f+6.0f*t)); }
static position_t sample_segment(position_t from,segment_t s,float t) {
    if(t>=1.0f) return s.to;
    float e=ease(unit(t));
    return (position_t){from.yaw+(int)lroundf((s.to.yaw-from.yaw)*e),
                        from.pitch+(int)lroundf((s.to.pitch-from.pitch)*e)};
}
/* Integral of a smooth phase-speed ramp from 1 to 0 over BRAKE_MS. */
static float brake_elapsed(float since_ms) {
    float u=unit(since_ms/BRAKE_MS);
    return BRAKE_MS*(u-u*u*u+0.5f*u*u*u*u);
}
static bool monitor_byte(monitor_t *m,unsigned char ch) {
    if(ch=='0') m->pending=MONITOR_CENTER;
    else if((ch=='a' || ch=='A') && (m->hold_mode || m->pending==MONITOR_CENTER)) m->pending=MONITOR_RESUME;
    else if(ch>='1' && ch<='4') { m->hold_mode=true; m->pending=MONITOR_JOG_LEFT+(unsigned)(ch-'1'); }
    else if(ch>='5' && ch<='7') { m->sweep_select=(unsigned)(ch-'5')+1U; return true; }
    else if(ch=='p' || ch=='P') { m->hold_mode=true; m->pending=MONITOR_POSE; }
    else if(ch=='l' || ch=='L') { m->hold_mode=true; m->pending=1; }
    else if(ch=='r' || ch=='R') { m->hold_mode=true; m->pending=2; }
    else if(ch=='b' || ch=='B') { m->hold_mode=true; m->pending=3; }
    else if(ch=='u' || ch=='U') { m->hold_mode=true; m->pending=4; }
    else if(ch=='i' || ch=='I') { m->hold_mode=true; m->pending=5; }
    else if(ch=='s' || ch=='S') { m->tempo=TEMPO_SLOW; return true; }
    else if(ch=='m' || ch=='M') { m->tempo=TEMPO_MID; return true; }
    else if(ch=='f' || ch=='F') { m->tempo=TEMPO_FAST; return true; }
    else if(ch=='q' || ch=='Q' || ch=='w' || ch=='W') { m->hold_ms=HOLD_SHORT_MS; return true; }
    else if(ch=='e' || ch=='E') { m->hold_ms=HOLD_LONG_MS; return true; }
    return false;
}
static unsigned take_monitor_control(monitor_t *m) {
    unsigned command=m->pending;
    if(command!=MONITOR_CENTER && command!=MONITOR_RESUME) return 0;
    m->pending=0;
    m->hold_mode=command==MONITOR_CENTER;
    return command;
}
static bool monitor_hold_idle(const monitor_t *m) { return m->hold_mode && m->pending==0; }
static position_t jog_step(position_t from,unsigned command,int step) {
    position_t to=from;
    if(command==MONITOR_JOG_LEFT || command==MONITOR_JOG_RIGHT) {
        /* Stop only the moving axis at the envelope; don't drag pitch with yaw. */
        int span=yaw_room_for_pitch(from.pitch);
        if(command==MONITOR_JOG_LEFT && from.yaw>YAW_CENTER_US-span)
            to.yaw=clamp(from.yaw-step,YAW_CENTER_US-span,from.yaw);
        if(command==MONITOR_JOG_RIGHT && from.yaw<YAW_CENTER_US+span)
            to.yaw=clamp(from.yaw+step,from.yaw,YAW_CENTER_US+span);
    } else if(command==MONITOR_JOG_UP) {
        int yaw=abs(from.yaw-YAW_CENTER_US);
        int pmax=yaw<=SIDE_UP_YAW_US?PITCH_MAX_US:
            PITCH_YAW_TAPER_TOP_US-(yaw*(PITCH_YAW_TAPER_TOP_US-PITCH_CENTER_US)+YAW_SWEEP_US-1)/YAW_SWEEP_US;
        if(from.pitch<pmax) to.pitch=clamp(from.pitch+step,from.pitch,pmax);
    } else if(command==MONITOR_JOG_DOWN) {
        to.pitch=clamp(from.pitch-step,PITCH_CENTER_US,PITCH_MAX_US);
        if(from.pitch>PITCH_MIDDLE_US && to.pitch<PITCH_MIDDLE_US) to.pitch=PITCH_MIDDLE_US;
    }
    return constrain(to);
}
static bool jog_apply(jog_t *j,position_t *current,unsigned command,int step) {
    position_t next=jog_step(*current,command,step);
    if(next.yaw==current->yaw && next.pitch==current->pitch) return false;
    *current=next;
    j->dirty=true;
    return true;
}
static bool jog_receive(jog_t *j,position_t *current,unsigned command,int64_t now) {
    bool repeat=j->direction==command && now-j->last_key_at<=JOG_REPEAT_US;
    j->direction=command;
    j->last_key_at=now;
    if(repeat) { j->lease_until=now+JOG_LEASE_US; return false; }
    j->lease_until=0;
    j->next_step=now+UPDATE_MS*1000LL;
    return jog_apply(j,current,command,command<=MONITOR_JOG_RIGHT?4:3);
}
static bool jog_tick(jog_t *j,position_t *current,int64_t now) {
    if(!j->direction || now>=j->lease_until || now<j->next_step) return false;
    j->next_step=now+UPDATE_MS*1000LL;
    int step=j->direction<=MONITOR_JOG_RIGHT?2:(int)(1U+(j->phase++&1U));
    return jog_apply(j,current,j->direction,step);
}
#define STR_INNER(x) #x
#define STR(x) STR_INNER(x)
static int monitor_fds[2]={-1,-1};
static void open_monitor(void) {
#if CONFIG_ESP_CONSOLE_UART
    monitor_fds[0]=open("/dev/uart/" STR(CONFIG_ESP_CONSOLE_UART_NUM),O_RDONLY|O_NONBLOCK);
#elif CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    monitor_fds[0]=open("/dev/usbserjtag",O_RDONLY|O_NONBLOCK);
#endif
#if CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
    /* IDF 5.3.2 maps the USB device here; composite stdin is UART-only. */
    monitor_fds[1]=open("/dev/secondary",O_RDONLY|O_NONBLOCK);
#endif
    ESP_LOGI(TAG,"monitor input: primary=%d usb_secondary=%d",monitor_fds[0],monitor_fds[1]);
}
static void poll_monitor(monitor_t *m) {
    unsigned char bytes[16];
    bool settings_changed=false;
    for(unsigned i=0;i<sizeof(monitor_fds)/sizeof(monitor_fds[0]);i++) {
        if(monitor_fds[i]<0) continue;
        ssize_t n=read(monitor_fds[i],bytes,sizeof(bytes));
        if(m) for(ssize_t j=0;j<n;j++) if(monitor_byte(m,bytes[j])) settings_changed=true;
    }
    if(settings_changed) ESP_LOGI(TAG,"manual speed=%s hold_ms=%u sweep=%s",tempo_name(m->tempo),m->hold_ms,
        m->sweep_select?tempo_name((tempo_t)(m->sweep_select-1U)):"legacy");
}
/* All motion writes and key servicing run in the same FreeRTOS main task. */
static bool shutdown_armed;
static int64_t released_since=-1;
static int64_t off_pressed_since=-1;
static bool stop_requested(void) {
    int64_t now=esp_timer_get_time();
    bool pressed=gpio_get_level(BOARD_POWER_WAKEUP_PIN)!=0;
    if(!shutdown_armed) {
        if(!pressed) {
            if(released_since<0) released_since=now;
            if(now-released_since>=KEY_RELEASE_MS*1000LL) {
                shutdown_armed=true;
                ESP_LOGI(TAG,"KEY release confirmed; hold5s shutdown armed");
            }
        } else released_since=-1;
        return false;
    }
    if(!pressed) { off_pressed_since=-1; return false; }
    if(off_pressed_since<0) off_pressed_since=now;
    return now-off_pressed_since>=POWER_OFF_HOLD_MS*1000LL;
}
static bool run_wait(unsigned ms) {
    int64_t end=esp_timer_get_time()+ms*1000LL;
    for(;;) {
        if(stop_requested()) return false;
        poll_monitor(NULL); /* Discard keys while startup is settling. */
        if(esp_timer_get_time()>=end) return true;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
static void wait_for_start(void) {
    ESP_LOGI(TAG,"STANDBY: GPIO11=0 PWM OFF; GPIO21 held HIGH; hold GPIO12 for3s");
    int64_t pressed_since=-1,next_log=0;
    int last=-1;
    for(;;) {
        poll_monitor(NULL); /* Standby must not queue servo motion. */
        int64_t now=esp_timer_get_time();
        int key=gpio_get_level(BOARD_POWER_WAKEUP_PIN);
        if(key) { if(pressed_since<0) pressed_since=now; }
        else pressed_since=-1;
        if(key!=last || now>=next_log) {
            ESP_LOGI(TAG,"KEY standby GPIO12=%d held_ms=%lld",key,
                (long long)(pressed_since<0?0:(now-pressed_since)/1000));
            last=key; next_log=now+1000000;
        }
        if(key && now-pressed_since>=POWER_ON_HOLD_MS*1000LL) {
            shutdown_armed=false; released_since=-1; off_pressed_since=-1;
            ESP_LOGI(TAG,"KEY hold3s accepted; starting PWM (no release gate)");
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
static motion_result_t move_segment(position_t *current,segment_t s,monitor_t *m) {
    position_t from=*current;
    int64_t start=esp_timer_get_time();
    int64_t brake=-1;
    TickType_t wake=xTaskGetTickCount();
    for(;;) {
        /* NULL is the already-latched shutdown path: drain input, finish parking. */
        if(m && stop_requested()) return SHUTDOWN;
        poll_monitor(m);
        int64_t now=esp_timer_get_time();
        if(m && m->pending && brake<0) brake=now;
        float elapsed=(now-start)/1000.0f;
        if(brake>=0) elapsed=(brake-start)/1000.0f+brake_elapsed((now-brake)/1000.0f);
        float t=elapsed/s.duration_ms;
        *current=constrain(sample_segment(from,s,t));
        if(t>=1.0f) { output(*current,1); return m && m->pending?REPLACED:FINISHED; }
        output(*current,0);
        if(brake>=0 && now-brake>=BRAKE_MS*1000LL) return REPLACED;
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(UPDATE_MS));
    }
}
static void start_pwm(void) {
    ledc_timer_config_t timer={.speed_mode=LEDC_LOW_SPEED_MODE,
        .duty_resolution=LEDC_TIMER_14_BIT,.timer_num=LEDC_TIMER_0,
        .freq_hz=PWM_HZ,.clk_cfg=LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    const int centers[2]={YAW_CENTER_US,PITCH_CENTER_US};
    for(int i=0;i<SERVO_COUNT;i++) {
        ledc_channel_config_t channel={.gpio_num=servo_pins[i],.speed_mode=LEDC_LOW_SPEED_MODE,
            .channel=servo_channels[i],.timer_sel=LEDC_TIMER_0,.duty=duty_for(centers[i])};
        ESP_ERROR_CHECK(ledc_channel_config(&channel));
    }
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_PWM_PIN,1));
    ESP_LOGI(TAG,"RUNNING: servo power ON, yaw GPIO13/ch0 pitch GPIO14/ch1");
}
static void home_and_standby(position_t current) {
    action_t home=plan_recenter(current);
    /* Same pitch steps as Monitor 0, with inputs disabled after the shutdown latch. */
    for(unsigned i=0;i<home.count;i++) move_segment(&current,home.seg[i],NULL);
    ESP_LOGW(TAG,"KEY hold5s: action mode stopped; center command=%d,%d; settle_ms=%d",
        current.yaw,current.pitch,HOME_SETTLE_MS);
    vTaskDelay(pdMS_TO_TICKS(HOME_SETTLE_MS));
    for(int i=0;i<SERVO_COUNT;i++) {
        ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE,servo_channels[i],0));
    }
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_PWM_PIN,0));
    ESP_LOGI(TAG,"STANDBY: PWM stopped; servo power OFF; MCU kept ON");
    /* Do not count the shutdown press again as a new startup press. */
    int64_t release_start=-1;
    for(;;) {
        int64_t now=esp_timer_get_time();
        if(!gpio_get_level(BOARD_POWER_WAKEUP_PIN)) {
            if(release_start<0) release_start=now;
            if(now-release_start>=KEY_RELEASE_MS*1000LL) return;
        } else release_start=-1;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
void app_main(void) {
    _Static_assert(YAW_MIN_US<YAW_CENTER_US && YAW_CENTER_US<YAW_MAX_US,"yaw limits");
    _Static_assert(PITCH_MIN_US==PITCH_CENTER_US && PITCH_MIDDLE_US==1880 &&
        PITCH_MAX_US==1960,"pitch tiers");
    ESP_LOGW(TAG,"KEY_MODE3s/5s reset_reason=%d yaw=%d..%d pitch=%d..%d center=%d,%d",
        (int)esp_reset_reason(),YAW_MIN_US,YAW_MAX_US,PITCH_MIN_US,PITCH_MAX_US,YAW_CENTER_US,PITCH_CENTER_US);
    gpio_config_t key={.pin_bit_mask=1ULL<<BOARD_POWER_WAKEUP_PIN,.mode=GPIO_MODE_INPUT,
        .pull_up_en=GPIO_PULLUP_DISABLE,.pull_down_en=GPIO_PULLDOWN_DISABLE,.intr_type=GPIO_INTR_DISABLE};
    ESP_ERROR_CHECK(gpio_config(&key)); /* External pulldown, active HIGH. */
    const int low_pins[]={BOARD_POWER_PWM_PIN,13,14};
    for(int i=0;i<3;i++) {
        ESP_ERROR_CHECK(gpio_set_level(low_pins[i],0));
        ESP_ERROR_CHECK(gpio_set_direction(low_pins[i],GPIO_MODE_OUTPUT));
    }
    ESP_ERROR_CHECK(gpio_hold_dis(BOARD_POWER_EN_PIN));
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_EN_PIN,1));
    ESP_ERROR_CHECK(gpio_set_direction(BOARD_POWER_EN_PIN,GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_hold_en(BOARD_POWER_EN_PIN));
    open_monitor();
    bool first_boot=true;
    for(;;) {
        if(!first_boot) wait_for_start();
        first_boot=false;
        start_pwm();
        position_t current={YAW_CENTER_US,PITCH_CENTER_US};
        output(current,1);
        bool running=run_wait(600);
        monitor_t monitor={.tempo=TEMPO_MID,.hold_ms=HOLD_SHORT_MS,.hold_mode=false};
        schedule_t schedule={0};
        sweep_grade_t sweep_grades={0};
        ascent_route_t ascent_routes={0};
        upper_rhythm_t upper_rhythm[2]={0};
        jog_t jog={0};
        unsigned last=0;
        bool wide_start_high=(esp_random()&1U)!=0;
        if(running) ESP_LOGI(TAG,"AUTO READY: 0 center | hold 1/2/3/4 jog | p pose | l/r/b/u/i actions | 5/6/7 sweep grade | a auto");
        while(running) {
            if(stop_requested()) break;
            poll_monitor(&monitor);
            unsigned control=take_monitor_control(&monitor);
            if(control==MONITOR_RESUME) {
                jog=(jog_t){0};
                ESP_LOGI(TAG,"AUTO RESUMED");
                continue;
            }
            int64_t now=esp_timer_get_time();
            if(monitor.pending==MONITOR_POSE) {
                monitor.pending=0;
                jog=(jog_t){0};
                ESP_LOGI(TAG,"POSE yaw=%d pitch=%d us",current.yaw,current.pitch);
                continue;
            }
            if(monitor.pending>=MONITOR_JOG_LEFT && monitor.pending<=MONITOR_JOG_DOWN) {
                unsigned command=monitor.pending;
                monitor.pending=0;
                if(jog_receive(&jog,&current,command,now)) output(current,0);
            }
            bool center=control==MONITOR_CENTER;
            bool manual=monitor.pending!=0;
            if(!center && monitor_hold_idle(&monitor)) {
                if(jog_tick(&jog,&current,now)) output(current,0);
                if(jog.dirty && now-jog.last_key_at>=JOG_REPEAT_US) {
                    ESP_LOGI(TAG,"JOG HOLD yaw=%d pitch=%d us",current.yaw,current.pitch);
                    jog.dirty=false;
                }
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
            bool recovery=!center && !manual && current.pitch>PITCH_CENTER_US;
            bool auto_motif=!center && !manual && !recovery;
            jog=(jog_t){0};
            schedule_t reserved=schedule;
            unsigned id=auto_motif?next_motif(&reserved,current,last,esp_random()):manual?monitor.pending:0;
            tempo_t tempo=auto_motif?pick_auto_tempo(id,esp_random()):manual?monitor.tempo:TEMPO_MID;
            if(manual && monitor.sweep_select && id<=2) tempo=TEMPO_MID;
            if(id==3) tempo=TEMPO_FAST;
            if(id>=4 && tempo==TEMPO_SLOW) tempo=TEMPO_MID;
            ascent_route_t route_reserved=ascent_routes;
            bool layered=id>=4 && (manual || draw_ascent_route(&route_reserved,esp_random()));
            upper_rhythm_t upper_reserved[2]={0};
            if(auto_motif) {
                upper_reserved[0]=upper_rhythm[0];
                upper_reserved[1]=upper_rhythm[1];
            }
            action_t action;
            if(center) action=plan_recenter(current);
            else if(recovery) action=plan_auto_recovery(current);
            else if(id>=4) action=plan_rhythmic_lift(id,current,tempo,layered,auto_motif,upper_reserved,
                esp_random(),manual?monitor.sweep_select:0);
            else if(manual) action=plan_action(id,current,tempo);
            else action=id==3?plan_wide(current,wide_start_high):plan_action_kind(id,current,tempo,layered);
            sweep_grade_t grade_reserved=sweep_grades;
            if(auto_motif) apply_sweep_grade(&action,id,current,draw_sweep_grade(&grade_reserved,esp_random()));
            else if(manual && monitor.sweep_select) apply_sweep_grade(&action,id,current,monitor.sweep_select-1U);
            if(id>=4) {
                if(layered) ESP_LOGI(TAG,"pitch ascent=%d-%d-%d",PITCH_CENTER_US,PITCH_MIDDLE_US,PITCH_MAX_US);
                else ESP_LOGI(TAG,"pitch ascent=%d-%d",PITCH_CENTER_US,PITCH_MAX_US);
            }
            action.hold_ms=id>=4?(manual?monitor.hold_ms:pick_hold_ms(id,esp_random())):0;
            monitor.pending=0;
            ESP_LOGI(TAG,"%s action=%u %s speed=%s from=%d,%d hold_ms=%u",
                auto_motif?"AUTO":recovery?"RECOVERY":"MANUAL",id,action.name,tempo_name(tempo),current.yaw,current.pitch,action.hold_ms);
            motion_result_t result=FINISHED;
            for(unsigned i=0;i<action.count && result==FINISHED;i++) {
                segment_t leg=action.seg[i];
                ESP_LOGI(TAG,"segment=%u target=%d,%d duration_ms=%d",i+1,leg.to.yaw,leg.to.pitch,leg.duration_ms);
                result=move_segment(&current,leg,&monitor);
                bool main_pause=action.pause_after_segment==i+1;
                bool half_pause=(action.upper_short_hold_mask&(1U<<i))!=0;
                if(result==FINISHED && (main_pause || half_pause)) {
                    unsigned pause_ms=main_pause && id>=4?action.hold_ms:SMALL_OUT_HOLD_MS;
                    if(main_pause && half_pause) pause_ms+=SMALL_OUT_HOLD_MS;
                    int64_t deadline=esp_timer_get_time()+pause_ms*1000LL;
                    while(esp_timer_get_time()<deadline) {
                        if(stop_requested()) { result=SHUTDOWN; break; }
                        poll_monitor(&monitor);
                        if(monitor.pending) { result=REPLACED; break; }
                        vTaskDelay(pdMS_TO_TICKS(10));
                    }
                }
            }
            if(result==SHUTDOWN) break;
            if(result==REPLACED) {
                ESP_LOGI(TAG,"action=%u replaced at %d,%d",id,current.yaw,current.pitch);
                continue;
            }
            if(center) ESP_LOGI(TAG,"TEST READY: centered at %d,%d",current.yaw,current.pitch);
            else ESP_LOGI(TAG,"action=%u complete at %d,%d",id,current.yaw,current.pitch);
            if(auto_motif) {
                schedule=reserved;
                sweep_grades=grade_reserved;
                ascent_routes=route_reserved;
                upper_rhythm[0]=upper_reserved[0];
                upper_rhythm[1]=upper_reserved[1];
                last=id;
                if(id==3) wide_start_high=current.yaw>YAW_CENTER_US;
            }
        }
        home_and_standby(current);
    }
}
