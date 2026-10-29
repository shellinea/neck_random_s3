from pathlib import Path
import re,sys
s=Path(sys.argv[1]).read_text(encoding='utf-8')
autostart=bool(re.search(r'^#define AUTO_START_DIAGNOSTIC 1$',s,re.M))
gated='wait_for_power_on();' in s and not autostart
if autostart:
 assert 'if (!AUTO_START_DIAGNOSTIC) wait_for_power_on();' in s
 assert '!AUTO_START_DIAGNOSTIC && gpio_get_level' in s
 assert '!AUTO_START_DIAGNOSTIC && !service_delay(5000)' in s
 assert s.index('power_gpio_init();') < s.index('ledc_timer_config_t timer=')
if gated:
 assert '#define BOARD_POWER_WAKEUP_PIN 12' in s
 assert '#define BOARD_POWER_EN_PIN 21' in s
 assert '#define BOARD_POWER_PWM_PIN 11' in s
 assert s.index('wait_for_power_on();') < s.index('ledc_timer_config_t timer=')
 assert 'ledc_stop(LEDC_LOW_SPEED_MODE,i,0)' in s
 assert 'gpio_set_level(BOARD_POWER_PWM_PIN,0)' in s
 assert 'gpio_set_level(BOARD_POWER_EN_PIN,0)' in s
 assert 'if (!service_delay(UPDATE_MS)) return;' in s
# Behavioral model, NOT execution of the compiled firmware.
class Model:
 def __init__(self):
  self.state='OFF' if gated else 'RUN';self.high=0;self.low=0
 def step(self,key,dt=10):
  if not gated:return
  if self.state=='OFF':
   self.high=self.high+dt if key else 0
   if self.high>=2500:self.state='RELEASE';self.low=0
  elif self.state=='RELEASE':
   self.low=self.low+dt if not key else 0
   if self.low>=30:self.state='RUN';self.high=0
  elif self.state=='RUN':
   self.high=self.high+dt if key else 0
   if self.high>=3000:self.state='SHUTDOWN';self.low=0
  elif self.state=='SHUTDOWN':
   self.low=self.low+dt if not key else 0
   if self.low>=30:self.state='OFF';self.high=0
 def feed(self,key,ms):
  for _ in range(ms//10):self.step(key)
 def pwm(self):return int(self.state=='RUN')
m=Model();m.feed(0,10000);print('battery/no-key: pwm='+str(m.pwm()))
m.feed(1,100);m.feed(0,100);print('short-press: pwm='+str(m.pwm()))
m.feed(1,2500);print('on-held-2500ms: pwm='+str(m.pwm()))
m.feed(0,40);print('on-released: pwm='+str(m.pwm()))
m.feed(1,3000);print('off-held-3000ms: pwm='+str(m.pwm()))
m.feed(0,40);m.feed(0,10000);print('after-off/no-key: pwm='+str(m.pwm()))
m.feed(1,2500);m.feed(0,40);print('new-long-press: pwm='+str(m.pwm()))
print('SOURCE STRUCTURE + HOST MODEL ONLY; no board execution')
