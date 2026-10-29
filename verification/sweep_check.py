from pathlib import Path
import re,sys
s=Path(sys.argv[1]).read_text(encoding='utf-8');v={k:int(n) for k,n in re.findall(r'^#define (\w+) (\d+)$',s,re.M)}
if v.get('SERVO_SWEEP_BENCH')==1:
 assert v['PULSE_MIN_US']==500 and v['PULSE_MAX_US']==2500 and v['TEST_SERVO_GPIO'] in [13,14]
 assert 'ledc_get_duty' in s and 'sweep_to(PULSE_MAX_US)' in s and 'sweep_to(PULSE_MIN_US)' in s
 if v.get('SERVO_COUNT')==2:
  assert v['TEST_SERVO_GPIO']==13 and v['TEST_SERVO2_GPIO']==14
  assert 'servo_channels[SERVO_COUNT]={LEDC_CHANNEL_0,LEDC_CHANNEL_1}' in s
  assert 'servo_pins[SERVO_COUNT]={TEST_SERVO_GPIO,TEST_SERVO2_GPIO}' in s
  assert 'ledc_set_duty(LEDC_LOW_SPEED_MODE,servo_channels[i]' in s
  assert '.gpio_num=servo_pins[i]' in s and '.channel=servo_channels[i]' in s
  assert 'for(int i=0;i<SERVO_COUNT;i++)' in s
  print('DUAL_SOURCE_MAPPING: GPIO13/channel0 GPIO14/channel1 PASS')
 cur=v['PULSE_CENTER_US'];steps=0;points=[]
 for target in [500,2500,500,2500,500]:
  while cur!=target:
   nxt=cur+(v['PULSE_STEP_US'] if target>cur else -v['PULSE_STEP_US'])
   cur=min(nxt,target) if target>cur else max(nxt,target)
   assert 500<=cur<=2500
   duty=(cur*(1<<v['PWM_BITS'])+10000)//20000
   assert 0<duty<(1<<v['PWM_BITS']);steps+=1
  points.append(cur)
 print('BENCH_SWEEP model: GPIO='+str(v['TEST_SERVO_GPIO'])+' endpoints='+str(points)+' steps='+str(steps)+' bounds=PASS')
else:
 print('LEGACY model: RANDOM_ENABLED='+str(v.get('RANDOM_ENABLED'))+'; full-range sweep absent')
print('HOST MODEL/SOURCE CHECK ONLY; no real waveform/servo verification')
