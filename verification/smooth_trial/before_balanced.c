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

/* User-measured pulse endpoints and home positions; retain the GPIO/PWM setup.
 * Single-axis measurements do not verify combined mechanical clearance.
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
#define YAW_CENTER_US 1500
#define PITCH_CENTER_US 1800
#define YAW_MEASURED_MIN_US 950
#define YAW_MEASURED_MAX_US 1750
#define PITCH_MEASURED_MIN_US 1580
#define PITCH_MEASURED_MAX_US 2100
#define LIMIT_MARGIN_US 20
#define YAW_MIN_US (YAW_MEASURED_MIN_US + LIMIT_MARGIN_US)
#define YAW_MAX_US (YAW_MEASURED_MAX_US - LIMIT_MARGIN_US)
#define PITCH_MIN_US (PITCH_MEASURED_MIN_US + LIMIT_MARGIN_US)
#define PITCH_MAX_US (PITCH_MEASURED_MAX_US - LIMIT_MARGIN_US)
#define YAW_SLOW_US_S 125
#define YAW_MID_US_S 175
#define YAW_FAST_US_S 220
#define PITCH_SLOW_US_S 45
#define PITCH_MID_US_S 65
#define PITCH_FAST_US_S 90
#define HOLD_SHORT_MS 150
#define HOLD_MID_MS 650
#define HOLD_LONG_MS 1500
#define WIDE_YAW_US 350
#define PITCH_FEATURE_US 65
#define UPDATE_MS 20
#define PWM_HZ 50
#define PWM_BITS 14
#define MOVE_MIN_MS 400
#define BRAKE_MS 160
#define ACTION_COUNT 8U
static const char *TAG="NECK_CALIBRATED";
static const gpio_num_t servo_pins[SERVO_COUNT]={13,14};
static const ledc_channel_t servo_channels[SERVO_COUNT]={LEDC_CHANNEL_0,LEDC_CHANNEL_1};
typedef struct { int yaw; int pitch; } position_t;
typedef enum { LINE, ARC, LATE_PITCH, LATE_YAW } path_t;
typedef enum { TEMPO_SLOW, TEMPO_MID, TEMPO_FAST } tempo_t;
typedef struct { position_t to; path_t path; int bow_us; int duration_ms; } segment_t;
typedef struct { segment_t seg[2]; unsigned count, hold_ms; const char *name; } action_t;
typedef struct { unsigned pending; tempo_t tempo; unsigned hold_ms; } monitor_t;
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
static int pitch_room(int yaw,int sign) {
    int y=yaw-YAW_CENTER_US, span=yaw_span(y);
    return pitch_span(sign)*(span-abs(y))/span;
}
static int min_duration(int delta,int speed) { return (delta*1875+speed-1)/speed; }
static segment_t plan_segment(position_t from,position_t to,path_t path,int yaw_speed,int pitch_speed) {
    segment_t s={.to=constrain(to),.path=path};
    int yd=abs(s.to.yaw-from.yaw);
    int pd=abs(s.to.pitch-from.pitch);
    if(path==ARC) {
        /* Quadratic Bezier control point inside the convex envelope. */
        int mid_yaw=(from.yaw+s.to.yaw)/2;
        int mid_pitch=(from.pitch+s.to.pitch)/2;
        int lower=PITCH_CENTER_US-pitch_room(mid_yaw,-1);
        s.bow_us=clamp((mid_pitch-lower-2)/2,0,75);
        pd+=4*s.bow_us;  /* Conservative pitch derivative bound. */
    } else if(path==LATE_PITCH) {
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
static action_t plan_action(unsigned key,position_t from,tempo_t tempo) {
    static const int yaw_speeds[]={YAW_SLOW_US_S,YAW_MID_US_S,YAW_FAST_US_S};
    static const int pitch_speeds[]={PITCH_SLOW_US_S,PITCH_MID_US_S,PITCH_FAST_US_S};
    const int ys=yaw_speeds[tempo],ps=pitch_speeds[tempo];
    bool cross_high=from.yaw<YAW_CENTER_US,stay_high=from.yaw>YAW_CENTER_US;
    action_t a={.count=1};
    switch(key) {
    case 1:
        a.name="wide_scan";
        a.seg[0]=plan_segment(from,(position_t){cross_high?1695:1050,PITCH_CENTER_US},LINE,ys,ps);
        break;
    case 2: {
        int yaw=clamp(stay_high?1580:1320,from.yaw-280,from.yaw+280);
        a.name="same_side_look";
        a.seg[0]=plan_segment(from,(position_t){yaw,1835},LINE,ys,ps);
        break;
    }
    case 3:
        a.name="arc_scan";
        a.seg[0]=plan_segment(from,(position_t){cross_high?1650:1150,PITCH_CENTER_US},ARC,ys,ps);
        break;
    case 4: {
        position_t dip=from;
        int lo=PITCH_CENTER_US-pitch_room(from.yaw,-1)+3;
        dip.pitch-=clamp(from.pitch-lo,0,85);
        a.name="single_nod"; a.count=2;
        a.seg[0]=plan_segment(from,dip,LINE,ys,ps);
        a.seg[1]=plan_segment(dip,from,LINE,ys,ps*2/3);
        break;
    }
    case 5:
        a.name="same_side_look_up";
        a.seg[0]=plan_segment(from,(position_t){stay_high?1560:1360,1970},LATE_YAW,ys,ps);
        break;
    case 6:
        a.name="same_side_look_down";
        a.seg[0]=plan_segment(from,(position_t){stay_high?1570:1340,1680},LATE_PITCH,ys,ps);
        break;
    case 7:
        /* Inward only as much as needed to leave room for a visibly deeper pitch. */
        a.name="deep_pitch_inspect";
        a.seg[0]=plan_segment(from,(position_t){stay_high?1534:1420,1645},LINE,ys,ps);
        break;
    case 8: {
        position_t edge={cross_high?1680:1080,PITCH_CENTER_US};
        position_t look={cross_high?1620:1210,1820};
        a.name="wide_sweep_recheck"; a.count=2;
        a.seg[0]=plan_segment(from,edge,LINE,ys,ps);
        /* The only middle deceleration is the actual reversal; no dwell here. */
        a.seg[1]=plan_segment(edge,look,LINE,ys,ps);
        break;
    }
    default: a.count=0; break;
    }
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
static int action_pitch_span(position_t from,action_t a) {
    int lo=from.pitch,hi=from.pitch;
    for(unsigned i=0;i<a.count;i++) {
        int p=a.seg[i].to.pitch;
        if(p<lo) lo=p;
        if(p>hi) hi=p;
    }
    return hi-lo;
}
static bool pitch_feature(unsigned id,position_t from,action_t a) {
    return id>=4 && id<=7 && action_pitch_span(from,a)>=PITCH_FEATURE_US && action_yaw_span(from,a)<WIDE_YAW_US;
}
static unsigned pick_auto_action(position_t current,unsigned last,bool last_wide,unsigned since_pitch,uint32_t ticket) {
    static const unsigned base[ACTION_COUNT]={12,13,8,14,16,15,16,6};
    unsigned weight[ACTION_COUNT]={0},preferred[ACTION_COUNT]={0},total=0,pref_total=0;
    for(unsigned id=1;id<=ACTION_COUNT;id++) {
        if(id==last) continue;
        action_t a=plan_action(id,current,TEMPO_MID);
        int yaw=action_yaw_span(current,a),pitch=action_pitch_span(current,a);
        bool wide=yaw>=WIDE_YAW_US,feature=pitch_feature(id,current,a);
        if((last_wide && wide) || (yaw<20 && pitch<20) || (id>=4 && id<=7 && !feature)) continue;
        weight[id-1]=base[id-1];
        if(last==0?wide:feature) { preferred[id-1]=base[id-1]; pref_total+=preferred[id-1]; }
        total+=weight[id-1];
    }
    bool prefer=(last==0 || last_wide || since_pitch>=2) && pref_total>0;
    if(prefer) total=pref_total;
    unsigned slot=(ticket%100U)*total/100U;
    for(unsigned id=1;id<=ACTION_COUNT;id++) {
        unsigned w=prefer?preferred[id-1]:weight[id-1];
        if(slot<w) return id;
        slot-=w;
    }
    return 2; /* Bounded same-side observation if no gesture is eligible. */
}
static tempo_t pick_auto_tempo(unsigned id,bool wide,uint32_t ticket) {
    unsigned n=ticket%100U;
    if(wide || id==1 || id==3 || id==8) return n<55?TEMPO_MID:TEMPO_FAST;
    if(id==4) return n<12?TEMPO_SLOW:n<50?TEMPO_MID:TEMPO_FAST;
    return n<25?TEMPO_SLOW:n<70?TEMPO_MID:TEMPO_FAST;
}
static unsigned pick_hold_ms(unsigned id,uint32_t ticket) {
    unsigned n=ticket%100U;
    switch(id) {
    case 1: case 3: case 8: return n<80?HOLD_SHORT_MS:HOLD_MID_MS;
    case 4: return n<85?HOLD_SHORT_MS:HOLD_MID_MS;
    case 7: return n<10?HOLD_SHORT_MS:n<35?HOLD_MID_MS:HOLD_LONG_MS;
    default: return n<20?HOLD_SHORT_MS:n<75?HOLD_MID_MS:HOLD_LONG_MS;
    }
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
static bool monitor_byte(monitor_t *m,unsigned char ch) {
    if(ch>='1' && ch<='0'+ACTION_COUNT) m->pending=(unsigned)(ch-'0');
    else if(ch=='s' || ch=='S') { m->tempo=TEMPO_SLOW; return true; }
    else if(ch=='m' || ch=='M') { m->tempo=TEMPO_MID; return true; }
    else if(ch=='f' || ch=='F') { m->tempo=TEMPO_FAST; return true; }
    else if(ch=='q' || ch=='Q') { m->hold_ms=HOLD_SHORT_MS; return true; }
    else if(ch=='w' || ch=='W') { m->hold_ms=HOLD_MID_MS; return true; }
    else if(ch=='e' || ch=='E') { m->hold_ms=HOLD_LONG_MS; return true; }
    return false;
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
        unsigned last=0,since_pitch=0;
        bool last_wide=false;
        if(running) ESP_LOGI(TAG,"AUTO READY: calibrated 8 actions | 1-8 override | s/m/f tempo | q/w/e hold");
        while(running) {
            if(stop_requested()) break;
            poll_monitor(&monitor);
            bool manual=monitor.pending!=0;
            if(!manual && esp_timer_get_time()<hold_until) {
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
            unsigned id=manual?monitor.pending:pick_auto_action(current,last,last_wide,since_pitch,esp_random());
            action_t preview=plan_action(id,current,TEMPO_MID);
            int span=action_yaw_span(current,preview);
            bool wide=span>=WIDE_YAW_US;
            tempo_t tempo=manual?monitor.tempo:last==0?TEMPO_FAST:pick_auto_tempo(id,wide,esp_random());
            action_t action=tempo==TEMPO_MID?preview:plan_action(id,current,tempo);
            action.hold_ms=manual?monitor.hold_ms:pick_hold_ms(id,esp_random());
            last_wide=wide;
            since_pitch=pitch_feature(id,current,action)?0:since_pitch<2?since_pitch+1:2;
            last=id;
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
                if(action.hold_ms) hold_until=esp_timer_get_time()+action.hold_ms*1000LL;
            }
        }
        home_and_standby();
    }
}
