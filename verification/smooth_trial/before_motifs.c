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
 * Shutdown commands center, waits1500ms, stops PWM and servo supply.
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
#define YAW_CENTER_US 1310
#define YAW_SWEEP_US 530
#define PITCH_CENTER_US 1800
#define PITCH_MEASURED_MIN_US 1580
#define PITCH_MEASURED_MAX_US 2100
#define LIMIT_MARGIN_US 20
#define YAW_MIN_US (YAW_CENTER_US - YAW_SWEEP_US)
#define YAW_MAX_US (YAW_CENTER_US + YAW_SWEEP_US)
#define PITCH_MIN_US (PITCH_MEASURED_MIN_US + LIMIT_MARGIN_US)
#define PITCH_MAX_US (PITCH_MEASURED_MAX_US - LIMIT_MARGIN_US)
#define YAW_SLOW_US_S 125
#define YAW_MID_US_S 175
#define YAW_FAST_US_S 220
#define PITCH_SLOW_US_S 45
#define PITCH_MID_US_S 70
#define PITCH_FAST_US_S 90
#define HOLD_SHORT_MS 200
#define HOLD_MID_MS 650
#define HOLD_LONG_MS 850
#define WIDE_YAW_US 350
#define CENTER_EVERY 5
#define CENTER_HOLD_MS 300
#define UPDATE_MS 20
#define PWM_HZ 50
#define PWM_BITS 14
#define MOVE_MIN_MS 400
#define BRAKE_MS 160
#define ACTION_COUNT 8U
#define UPPER_AUTO_MIRROR_US 165
#define UPPER_AUTO_NEAR_MIRROR_US 128
#define UPPER_ALIGN_PITCH_US 1920
#define UPPER_ALIGN_YAW_LIMIT_US 150
#define UPPER_ALIGN_STEP_US 10
static const char *TAG="NECK_BALANCED";
static const gpio_num_t servo_pins[SERVO_COUNT]={13,14};
static const ledc_channel_t servo_channels[SERVO_COUNT]={LEDC_CHANNEL_0,LEDC_CHANNEL_1};
typedef struct { int yaw; int pitch; } position_t;
typedef enum { LINE, ARC, LATE_PITCH, LATE_YAW } path_t;
typedef enum { TEMPO_SLOW, TEMPO_MID, TEMPO_FAST } tempo_t;
typedef struct { position_t to; path_t path; int bow_us; int duration_ms; } segment_t;
typedef struct { segment_t seg[2]; unsigned count, hold_ms; const char *name; } action_t;
enum { MONITOR_CENTER=ACTION_COUNT+1, MONITOR_RESUME, MONITOR_UPPER_AIM,
       MONITOR_UPPER_APPLY_POS, MONITOR_UPPER_APPLY_NEG };
typedef struct {
    unsigned pending;
    tempo_t tempo;
    unsigned hold_ms;
    bool hold_mode,upper_tuning,upper_settled;
    int upper_trial_us;
} monitor_t;
static int upper_face_center_us=YAW_CENTER_US;
static bool upper_face_calibrated;
static int upper_face_right_sign=1;
typedef struct {
    unsigned slot, horizontal_mask, down_slot;
    uint8_t horizontal[2], upper[3], lower[3];
} schedule_t;
typedef enum { FINISHED, REPLACED, SHUTDOWN } motion_result_t;
static int clamp(int x,int lo,int hi) { return x<lo?lo:x>hi?hi:x; }
static int yaw_span(int offset) {
    return offset<0?YAW_CENTER_US-YAW_MIN_US:YAW_MAX_US-YAW_CENTER_US;
}
static int pitch_span(int offset) {
    return offset<0?PITCH_CENTER_US-PITCH_MIN_US:PITCH_MAX_US-PITCH_CENTER_US;
}
/* Convex diamond: |yaw|/side_span + |pitch|/side_span <= 1.
 * Applies to BOTH targets and every intermediate output. It shrinks the
 * rectangle corners, but is NOT a substitute for mechanical calibration. */
static position_t constrain(position_t p) {
    p.yaw=clamp(p.yaw,YAW_MIN_US,YAW_MAX_US);
    p.pitch=clamp(p.pitch,PITCH_MIN_US,PITCH_MAX_US);
    int y=p.yaw-YAW_CENTER_US, t=p.pitch-PITCH_CENTER_US;
    float load=(float)abs(y)/yaw_span(y)+(float)abs(t)/pitch_span(t);
    if(load>1.0f) {
        p.yaw=YAW_CENTER_US+(int)(y/load);
        p.pitch=PITCH_CENTER_US+(int)(t/load);
    }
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
static bool inside(position_t p) {
    position_t bounded=constrain(p);
    return bounded.yaw==p.yaw && bounded.pitch==p.pitch;
}
static int min_duration(int delta,int speed) { return (delta*1875+speed-1)/speed; }
static segment_t plan_segment(position_t from,position_t to,path_t path,int yaw_speed,int pitch_speed) {
    segment_t s={.to=constrain(to),.path=path};
    int yd=abs(s.to.yaw-from.yaw);
    int pd=abs(s.to.pitch-from.pitch);
    if(path==LATE_PITCH) {
        /* During the first 30% pitch is fixed; only bound the remaining box. */
        int yaw_at_follow=from.yaw+(int)lroundf((s.to.yaw-from.yaw)*0.16308f);
        position_t a={yaw_at_follow,s.to.pitch},b={s.to.yaw,from.pitch};
        if(!inside(a) || !inside(b)) s.path=LINE;
        else pd=(10*pd+6)/7;  /* Pitch runs over the final 70%. */
    } else if(path==LATE_YAW) {
        /* Full box inside the convex envelope, otherwise blend both axes together. */
        position_t a={from.yaw,s.to.pitch},b={s.to.yaw,from.pitch};
        if(!inside(a) || !inside(b)) s.path=LINE;
        else yd=(10*yd+6)/7;
    }
    int y=min_duration(yd,yaw_speed);
    int p=min_duration(pd,pitch_speed);
    s.duration_ms=y>p?y:p;
    if(s.duration_ms<MOVE_MIN_MS) s.duration_ms=MOVE_MIN_MS;
    return s;
}
static bool upper_direction(unsigned id) { return id>=3 && id<=5; }
static int upper_diagonal_yaw(unsigned id,bool near) {
    /* 4 counter-looks right and 5 counter-looks left; both mirror one midpoint. */
    int side=(id==4?1:-1)*upper_face_right_sign;
    int offset=upper_face_calibrated?(near?85:110):(near?UPPER_AUTO_NEAR_MIRROR_US:UPPER_AUTO_MIRROR_US);
    return upper_face_center_us+side*offset;
}
/* Pure pitch keeps yaw when possible, otherwise only retracts within the same side. */
static int yaw_for_pitch(int yaw,int pitch) {
    int y=yaw-YAW_CENTER_US,p=pitch-PITCH_CENTER_US;
    int ps=pitch_span(p);
    int room=yaw_span(y)*clamp(ps-abs(p)-6,0,ps)/ps;
    return YAW_CENTER_US+(y<0?-1:1)*clamp(abs(y),0,room);
}
static action_t plan_action(unsigned key,position_t from,tempo_t tempo) {
    static const int yaw_speeds[]={YAW_SLOW_US_S,YAW_MID_US_S,YAW_FAST_US_S};
    static const int pitch_speeds[]={PITCH_SLOW_US_S,PITCH_MID_US_S,PITCH_FAST_US_S};
    if(upper_direction(key) && tempo==TEMPO_SLOW) tempo=TEMPO_MID;
    const int ys=yaw_speeds[tempo],ps=pitch_speeds[tempo];
    action_t a={.count=1};
    position_t to={YAW_CENTER_US,PITCH_CENTER_US};
    path_t path=LINE;
    switch(key) {
    case 1:
        a.name="left_level";
        to.yaw=abs(from.yaw-YAW_MIN_US)<35?YAW_MIN_US+50:YAW_MIN_US;
        break;
    case 2:
        a.name="right_level";
        to.yaw=abs(from.yaw-YAW_MAX_US)<35?YAW_MAX_US-50:YAW_MAX_US;
        break;
    case 3:
        a.name="look_up";
        to.pitch=abs(from.pitch-1990)<20?1945:1990;
        to.yaw=yaw_for_pitch(from.yaw,to.pitch);
        break;
    case 4:
        a.name="look_up_left"; to=(position_t){upper_diagonal_yaw(key,false),UPPER_ALIGN_PITCH_US}; path=LATE_YAW;
        if(abs(from.yaw-to.yaw)<20 && abs(from.pitch-to.pitch)<20) to=(position_t){upper_diagonal_yaw(key,true),1950};
        break;
    case 5:
        a.name="look_up_right"; to=(position_t){upper_diagonal_yaw(key,false),UPPER_ALIGN_PITCH_US}; path=LATE_YAW;
        if(abs(from.yaw-to.yaw)<20 && abs(from.pitch-to.pitch)<20) to=(position_t){upper_diagonal_yaw(key,true),1950};
        break;
    case 6:
        a.name="look_down";
        to.pitch=abs(from.pitch-1710)<20?1740:1710;
        to.yaw=yaw_for_pitch(from.yaw,to.pitch);
        break;
    case 7:
        a.name="look_down_left"; to=(position_t){YAW_CENTER_US-100,1725};
        if(abs(from.yaw-to.yaw)<20 && abs(from.pitch-to.pitch)<20) to=(position_t){YAW_CENTER_US-75,1750};
        break;
    case 8:
        a.name="look_down_right"; to=(position_t){YAW_CENTER_US+100,1725};
        if(abs(from.yaw-to.yaw)<20 && abs(from.pitch-to.pitch)<20) to=(position_t){YAW_CENTER_US+75,1750};
        break;
    default: a.count=0; return a;
    }
    a.seg[0]=plan_segment(from,to,path,ys,ps);
    return a;
}
static int action_yaw_span(position_t from,action_t a) {
    int lo=from.yaw,hi=from.yaw;
    for(unsigned i=0;i<a.count;i++) {
        int y=a.seg[i].to.yaw;
        if(y<lo) lo=y;
        if(y>hi) hi=y;
    }
    return hi-lo;
}
static action_t plan_scheduled_action(unsigned id,position_t from,tempo_t tempo,bool last_wide) {
    action_t a=plan_action(id,from,tempo);
    /* Manual insertions can shift group boundaries. Keep the auto follow-up short. */
    if(last_wide && id<=2 && action_yaw_span(from,a)>=WIDE_YAW_US) {
        position_t to={YAW_CENTER_US+(id==1?-120:120),PITCH_CENTER_US};
        int ys=tempo==TEMPO_FAST?YAW_FAST_US_S:YAW_MID_US_S;
        int ps=tempo==TEMPO_FAST?PITCH_FAST_US_S:PITCH_MID_US_S;
        a.seg[0]=plan_segment(from,to,LINE,ys,ps);
    }
    return a;
}
static unsigned draw_quota(uint8_t *slots,unsigned count,uint32_t ticket) {
    unsigned total=0;
    for(unsigned i=0;i<count;i++) total+=slots[i];
    if(!total) return 0;  /* All callers have a reserved nonempty category. */
    unsigned pick=ticket%total;
    for(unsigned i=0;i<count;i++) {
        if(pick<slots[i]) { slots[i]--; return i; }
        pick-=slots[i];
    }
    return 0;
}
static unsigned next_direction(schedule_t *s,uint32_t ticket) {
    if(s->slot==0) *s=(schedule_t){.upper={24,8,8},.lower={4,3,3}};
    unsigned j=s->slot%10U;
    if(j==0) {
        /* In every ten: 5 level, 4 above, 1 below, two groups of five.
         * Within a group, a level sweep never immediately follows another one. */
        static const unsigned two_level[]={0x05,0x09,0x0a,0x11,0x12,0x14};
        unsigned small=two_level[(ticket>>1)%6U],large=0x15;
        s->horizontal_mask=(ticket&1U)?(large|(small<<5)):(small|(large<<5));
        unsigned possible[6],count=0;
        for(unsigned k=2;k<8;k++) if(!(s->horizontal_mask&(1U<<k))) possible[count++]=k;
        s->down_slot=possible[(ticket>>10)%count];
        bool extra_left=((s->slot/10U)&1U)==0;
        s->horizontal[0]=extra_left?3:2;
        s->horizontal[1]=extra_left?2:3;
    }
    s->slot=(s->slot+1U)%100U;
    uint32_t draw=(ticket>>16)^(ticket<<16);
    if(s->horizontal_mask&(1U<<j)) return 1U+draw_quota(s->horizontal,2,draw);
    if(j==s->down_slot) return 6U+draw_quota(s->lower,3,draw);
    return 3U+draw_quota(s->upper,3,draw);
}
static unsigned choose_scheduled_direction(schedule_t *s,position_t from,bool last_wide,uint32_t ticket) {
    unsigned id=next_direction(s,ticket);
    if(last_wide && (id==4 || id==5)) {
        unsigned same=from.yaw>upper_face_center_us?5U:4U;
        if(upper_face_right_sign>0) same=same==4?5U:4U;
        if(id!=same) {
            unsigned preferred=s->upper[same-3]?same:3U;
            if(s->upper[preferred-3]) {
                s->upper[id-3]++;  /* Return the unused heading; don't distort quotas. */
                s->upper[preferred-3]--;
                id=preferred;
            }
        }
    }
    return id;
}
static tempo_t pick_auto_tempo(unsigned id,uint32_t ticket) {
    unsigned n=ticket%100U;
    if(upper_direction(id)) return n<50?TEMPO_MID:TEMPO_FAST;
    if(id<=2) return n<68?TEMPO_MID:TEMPO_FAST;
    return TEMPO_MID;
}
static tempo_t tune_auto_tempo(unsigned id,tempo_t tempo,int yaw_span_us) {
    /* Long crossings use the existing fast cap; no change to manual speed selection. */
    return id<=2 && yaw_span_us>=800?TEMPO_FAST:tempo;
}
static unsigned pick_hold_ms(unsigned id,uint32_t ticket) {
    return upper_direction(id) && ticket%100U>=50?HOLD_LONG_MS:HOLD_SHORT_MS;
}
static bool recenter_due(unsigned completed) { return completed>=CENTER_EVERY; }
static segment_t plan_recenter(position_t from) {
    return plan_segment(from,(position_t){YAW_CENTER_US,PITCH_CENTER_US},LINE,YAW_MID_US_S,PITCH_MID_US_S);
}
static segment_t plan_upper_alignment(position_t from,int yaw) {
    return plan_segment(from,(position_t){yaw,UPPER_ALIGN_PITCH_US},LINE,YAW_MID_US_S,PITCH_MID_US_S);
}
static const char *tempo_name(tempo_t tempo) {
    return tempo==TEMPO_SLOW?"SLOW":tempo==TEMPO_MID?"MID":"FAST";
}
static float unit(float t) { return t<0.0f?0.0f:t>1.0f?1.0f:t; }
static float ease(float t) { return t*t*t*(10.0f+t*(-15.0f+6.0f*t)); }
static position_t sample_segment(position_t from,segment_t s,float t) {
    if(t>=1.0f) return s.to;
    float e=ease(unit(t));
    float ye=s.path==LATE_YAW?ease(unit((t-0.3f)/0.7f)):e;
    float pe=s.path==LATE_PITCH?ease(unit((t-0.3f)/0.7f)):e;
    float bow=s.path==ARC?4.0f*s.bow_us*e*(1.0f-e):0.0f;
    return (position_t){from.yaw+(int)lroundf((s.to.yaw-from.yaw)*ye),
                        from.pitch+(int)lroundf((s.to.pitch-from.pitch)*pe-bow)};
}
/* Integral of a smooth phase-speed ramp from 1 to 0 over BRAKE_MS. */
static float brake_elapsed(float since_ms) {
    float u=unit(since_ms/BRAKE_MS);
    return BRAKE_MS*(u-u*u*u+0.5f*u*u*u*u);
}
static void request_upper_alignment(monitor_t *m,int yaw) {
    m->upper_trial_us=clamp(yaw,YAW_CENTER_US-UPPER_ALIGN_YAW_LIMIT_US,YAW_CENTER_US+UPPER_ALIGN_YAW_LIMIT_US);
    m->upper_tuning=true;
    m->upper_settled=false;
    m->pending=MONITOR_UPPER_AIM;
}
static bool apply_upper_alignment(monitor_t *m,unsigned command) {
    if(!m->upper_tuning || !m->upper_settled || !m->hold_mode ||
       (command!=MONITOR_UPPER_APPLY_POS && command!=MONITOR_UPPER_APPLY_NEG)) return false;
    upper_face_center_us=m->upper_trial_us;
    upper_face_right_sign=command==MONITOR_UPPER_APPLY_POS?1:-1;
    upper_face_calibrated=true;
    m->upper_tuning=false;
    m->upper_settled=false;
    return true;
}
static bool monitor_byte(monitor_t *m,unsigned char ch) {
    if(ch=='0') { m->upper_tuning=false; m->pending=MONITOR_CENTER; }
    else if((ch=='a' || ch=='A') && (m->hold_mode || m->pending==MONITOR_CENTER || m->upper_tuning)) {
        m->upper_tuning=false; m->pending=MONITOR_RESUME;
    }
    else if(ch>='1' && ch<='0'+ACTION_COUNT) { m->upper_tuning=false; m->pending=(unsigned)(ch-'0'); }
    else if(ch=='u' || ch=='U') request_upper_alignment(m,upper_face_center_us);
    else if(m->upper_tuning && (ch=='j' || ch=='J')) request_upper_alignment(m,m->upper_trial_us-UPPER_ALIGN_STEP_US);
    else if(m->upper_tuning && (ch=='k' || ch=='K')) request_upper_alignment(m,m->upper_trial_us+UPPER_ALIGN_STEP_US);
    else if(m->upper_tuning && m->upper_settled && (ch=='c' || ch=='C')) m->pending=MONITOR_UPPER_APPLY_POS;
    else if(m->upper_tuning && m->upper_settled && (ch=='v' || ch=='V')) m->pending=MONITOR_UPPER_APPLY_NEG;
    else if(ch=='s' || ch=='S') { m->tempo=TEMPO_SLOW; return true; }
    else if(ch=='m' || ch=='M') { m->tempo=TEMPO_MID; return true; }
    else if(ch=='f' || ch=='F') { m->tempo=TEMPO_FAST; return true; }
    else if(ch=='q' || ch=='Q') { m->hold_ms=HOLD_SHORT_MS; return true; }
    else if(ch=='w' || ch=='W') { m->hold_ms=HOLD_MID_MS; return true; }
    else if(ch=='e' || ch=='E') { m->hold_ms=HOLD_LONG_MS; return true; }
    return false;
}
static unsigned take_monitor_control(monitor_t *m) {
    unsigned command=m->pending;
    if(command<MONITOR_CENTER || command>MONITOR_UPPER_APPLY_NEG) return 0;
    m->pending=0;
    m->hold_mode=command!=MONITOR_RESUME;
    return command;
}
static bool monitor_hold_idle(const monitor_t *m) { return m->hold_mode && m->pending==0; }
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
    if(settings_changed) ESP_LOGI(TAG,"manual speed=%s hold_ms=%u",tempo_name(m->tempo),m->hold_ms);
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
        if(stop_requested()) return SHUTDOWN;
        poll_monitor(m);
        int64_t now=esp_timer_get_time();
        if(m->pending && brake<0) brake=now;
        float elapsed=(now-start)/1000.0f;
        if(brake>=0) elapsed=(brake-start)/1000.0f+brake_elapsed((now-brake)/1000.0f);
        float t=elapsed/s.duration_ms;
        *current=constrain(sample_segment(from,s,t));
        if(t>=1.0f) { output(*current,1); return m->pending?REPLACED:FINISHED; }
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
static void home_and_standby(void) {
    position_t center={YAW_CENTER_US,PITCH_CENTER_US};
    /* Immediate command, not position feedback; allow motor to physically settle. */
    output(center,1);
    ESP_LOGW(TAG,"KEY hold5s: action mode stopped; center command=%d,%d; settle_ms=%d",
        center.yaw,center.pitch,HOME_SETTLE_MS);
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
    _Static_assert(PITCH_MIN_US<PITCH_CENTER_US && PITCH_CENTER_US<PITCH_MAX_US,"pitch limits");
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
    for(;;) {
        wait_for_start();
        start_pwm();
        position_t current={YAW_CENTER_US,PITCH_CENTER_US};
        output(current,1);
        bool running=run_wait(600);
        monitor_t monitor={.tempo=TEMPO_MID,.hold_ms=HOLD_MID_MS};
        int64_t hold_until=0;
        schedule_t schedule={0};
        unsigned completed=0;
        bool last_wide=false;
        if(running) ESP_LOGI(TAG,"AUTO READY: 0 center | 1/2/4/5 test | u upper align, j/k step, c/v apply | a auto");
        while(running) {
            if(stop_requested()) break;
            poll_monitor(&monitor);
            unsigned control=take_monitor_control(&monitor);
            if(control==MONITOR_RESUME) {
                hold_until=0;
                ESP_LOGI(TAG,"AUTO RESUMED");
                continue;
            }
            if(control==MONITOR_UPPER_AIM) {
                segment_t align=plan_upper_alignment(current,monitor.upper_trial_us);
                motion_result_t result=move_segment(&current,align,&monitor);
                if(result==SHUTDOWN) break;
                if(result==FINISHED) {
                    monitor.upper_settled=true;
                    ESP_LOGI(TAG,"UPPER ALIGN READY yaw=%d pitch=%d | j/k step | c if k turns right, v if j turns right",
                        current.yaw,current.pitch);
                }
                continue;
            }
            if(control==MONITOR_UPPER_APPLY_POS || control==MONITOR_UPPER_APPLY_NEG) {
                if(apply_upper_alignment(&monitor,control)) {
                    ESP_LOGI(TAG,"UPPER ALIGNED yaw=%d pitch=%d | 4 yaw=%d, 5 yaw=%d | RAM until reboot",
                        upper_face_center_us,UPPER_ALIGN_PITCH_US,upper_diagonal_yaw(4,false),upper_diagonal_yaw(5,false));
                }
                continue;
            }
            bool manual_center=control==MONITOR_CENTER;
            bool manual=monitor.pending!=0;
            if(!manual_center && (monitor_hold_idle(&monitor) || (!manual && esp_timer_get_time()<hold_until))) {
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
            if(manual_center || (!manual && recenter_due(completed))) {
                segment_t center=plan_recenter(current);
                ESP_LOGI(TAG,"CENTER from=%d,%d target=%d,%d duration_ms=%d hold_ms=%u mode=%s",
                    current.yaw,current.pitch,center.to.yaw,center.to.pitch,center.duration_ms,(unsigned)CENTER_HOLD_MS,
                    manual_center?"TEST":"AUTO");
                motion_result_t result=move_segment(&current,center,&monitor);
                if(result==SHUTDOWN) break;
                if(result==FINISHED) {
                    if(!manual_center) completed=0;
                    last_wide=false;
                    hold_until=esp_timer_get_time()+CENTER_HOLD_MS*1000LL;
                    if(manual_center) ESP_LOGI(TAG,"TEST READY: centered at %d,%d; holds until next key",center.to.yaw,center.to.pitch);
                }
                continue;
            }
            schedule_t reserved=schedule;
            unsigned id=manual?monitor.pending:choose_scheduled_direction(&reserved,current,last_wide,esp_random());
            tempo_t tempo=manual?monitor.tempo:pick_auto_tempo(id,esp_random());
            if(upper_direction(id) && tempo==TEMPO_SLOW) tempo=TEMPO_MID;
            action_t action=manual?plan_action(id,current,tempo):plan_scheduled_action(id,current,tempo,last_wide);
            int span=action_yaw_span(current,action);
            tempo_t tuned=manual?tempo:tune_auto_tempo(id,tempo,span);
            if(tuned!=tempo) {
                tempo=tuned;
                action=plan_scheduled_action(id,current,tempo,last_wide);
                span=action_yaw_span(current,action);
            }
            action.hold_ms=manual?monitor.hold_ms:pick_hold_ms(id,esp_random());
            if(upper_direction(id) && action.hold_ms==HOLD_MID_MS) action.hold_ms=HOLD_SHORT_MS;
            monitor.pending=0;
            hold_until=0;
            ESP_LOGI(TAG,"%s action=%u %s speed=%s from=%d,%d yaw_span=%d hold_ms=%u",manual?"MANUAL":"AUTO",
                id,action.name,tempo_name(tempo),current.yaw,current.pitch,span,action.hold_ms);
            motion_result_t result=FINISHED;
            for(unsigned i=0;i<action.count && result==FINISHED;i++) {
                segment_t s=action.seg[i];
                ESP_LOGI(TAG,"segment=%u target=%d,%d duration_ms=%d bow_us=%d",
                    i+1,s.to.yaw,s.to.pitch,s.duration_ms,s.bow_us);
                result=move_segment(&current,s,&monitor);
            }
            if(result==SHUTDOWN) break;
            if(result==REPLACED) {
                ESP_LOGI(TAG,"action=%u replaced at %d,%d",id,current.yaw,current.pitch);
            } else {
                ESP_LOGI(TAG,"action=%u complete at %d,%d",id,current.yaw,current.pitch);
                last_wide=span>=WIDE_YAW_US;
                if(!manual) {
                    schedule=reserved;
                    completed++;
                }
                if(action.hold_ms) hold_until=esp_timer_get_time()+action.hold_ms*1000LL;
            }
        }
        home_and_standby();
    }
}
