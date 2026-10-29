from pathlib import Path
import re,sys,math
s=Path(sys.argv[1]).read_text(encoding='utf-8');v={k:int(n) for k,n in re.findall(r'^#define (\w+) (\d+)$',s,re.M)}
if v.get('NECK_RANDOM_MODE')!=1:
 print('LEGACY: '+('dual full-range sweep' if v.get('SERVO_COUNT')==2 and v.get('SERVO_SWEEP_BENCH') else 'RANDOM_ENABLED='+str(v.get('RANDOM_ENABLED'))))
 print('HOST MODEL/SOURCE CHECK ONLY');sys.exit(0)
assert 'servo_pins[SERVO_COUNT]={13,14}' in s and 'servo_channels[SERVO_COUNT]={LEDC_CHANNEL_0,LEDC_CHANNEL_1}' in s
cy=v['YAW_CENTER_US'];cp=v['PITCH_CENTER_US'];margin=v['LIMIT_MARGIN_US'];yl=v['YAW_OLD_MIN_US']+margin;yh=v['YAW_OLD_MAX_US']-margin;pl=v['PITCH_OLD_MIN_US']+margin;ph=v['PITCH_OLD_MAX_US']-margin
assert (cy,cp,yl,yh,pl,ph)==(1350,1650,970,1730,1470,1730)
def ys(o):return cy-yl if o<0 else yh-cy
def ps(o):return cp-pl if o<0 else ph-cp
def load(p):return abs(p[0]-cy)/ys(p[0]-cy)+abs(p[1]-cp)/ps(p[1]-cp)
def constrain(p):
 y=max(yl,min(yh,p[0]));t=max(pl,min(ph,p[1]));z=load((y,t))
 return (cy+int((y-cy)/z),cp+int((t-cp)/z)) if z>1 else (y,t)
state=0x12345678
def nxt():
 global state
 state^=(state<<13)&0xffffffff;state^=state>>17;state^=(state<<5)&0xffffffff;state&=0xffffffff;return state
def rng(lo,hi):
 n=hi-lo+1;th=((-n)&0xffffffff)%n
 while True:
  x=nxt()
  if x>=th:return lo+x%n
dx=[-1,1,0,0,-1,1,-1,1];dy=[0,0,-1,1,-1,-1,1,1];seen=set();centers=0;current=(cy,cp)
def target(cur):
 for attempt in range(16):
  p=(cy,cp)
  if rng(0,5)!=0:
   d=rng(0,7);a=rng(350,1000) if dx[d] else 0;b=rng(350,1000) if dy[d] else 0
   if dx[d] and dy[d]:
    a=rng(350,650);b=rng(350,650);total=a+b
    if total>1000:a,b=a*1000//total,b*1000//total
   p=(cy+int(dx[d]*ys(dx[d])*a/1000),cp+int(dy[d]*ps(dy[d])*b/1000))
  p=constrain(p)
  if abs(p[0]-cur[0])>=40 or abs(p[1]-cur[1])>=20:return p
 return (yl if cur[0]>=cy else yh,cp)
for _ in range(20000):
 t=target(current);assert yl<=t[0]<=yh and pl<=t[1]<=ph and load(t)<=1+1e-9
 seen.add(((t[0]>cy)-(t[0]<cy),(t[1]>cp)-(t[1]<cp)));centers+=t==(cy,cp)
 delta=(abs(t[0]-current[0]),abs(t[1]-current[1]));duration=max(rng(1500,2800),(delta[0]*1875+v['YAW_SPEED_US_S']-1)//v['YAW_SPEED_US_S'],(delta[1]*1875+v['PITCH_SPEED_US_S']-1)//v['PITCH_SPEED_US_S'])
 assert delta[0]*1875/duration<=v['YAW_SPEED_US_S']+1e-9 and delta[1]*1875/duration<=v['PITCH_SPEED_US_S']+1e-9
 for i in range(21):
  f=i/20;e=f*f*f*(10+f*(-15+6*f));p=constrain((current[0]+round((t[0]-current[0])*e),current[1]+round((t[1]-current[1])*e)))
  assert yl<=p[0]<=yh and pl<=p[1]<=ph and load(p)<=1+1e-9
 current=t
assert len(seen)==9 and centers>0
print(f'RANDOM MODEL: 20000 moves, 8 directions+center, center_visits={centers}; limits/diamond/interpolation/theoretical-speed PASS')
if v.get('KEY_POWER_MODE')==1:
 assert (v['POWER_ON_HOLD_MS'],v['POWER_OFF_HOLD_MS'],v['HOME_SETTLE_MS'])==(3000,5000,1500)
 assert 'wait_for_start();\n        start_pwm();' in s and 'if(stop_requested()) return false;' in s
 assert 'output(center,1);' in s and 'ledc_stop(LEDC_LOW_SPEED_MODE,servo_channels[i],0)' in s
 assert s.index('output(center,1);')<s.index('ledc_stop(LEDC_LOW_SPEED_MODE,servo_channels[i],0)')
 assert 'gpio_set_level(BOARD_POWER_EN_PIN,0)' not in s
 class KeyModel:
  def __init__(self):self.state='STANDBY';self.press=None;self.release=None;self.armed=False;self.wait_release=False;self.home_at=None
  def step(self,now,key):
   if self.state=='STANDBY':
    if self.wait_release:
     if key:self.release=None
     else:
      if self.release is None:self.release=now
      if now-self.release>=30:self.wait_release=False;self.press=None
     return
    if not key:self.press=None
    else:
     if self.press is None:self.press=now
     if now-self.press>=3000:self.state='RUN';self.armed=False;self.release=None;self.press=None
   elif self.state=='RUN':
    if not self.armed:
     if key:self.release=None
     else:
      if self.release is None:self.release=now
      if now-self.release>=30:self.armed=True
    elif not key:self.press=None
    else:
     if self.press is None:self.press=now
     if now-self.press>=5000:self.state='HOME';self.home_at=now
   elif self.state=='HOME' and now-self.home_at>=1500:self.state='STANDBY';self.wait_release=True;self.release=None
 m=KeyModel();now=0
 def feed(key,ms):
  global now
  for _ in range(ms//10):now+=10;m.step(now,key)
 feed(0,10000);assert m.state=='STANDBY'
 feed(1,1000);feed(0,100);assert m.state=='STANDBY'
 feed(1,3010);assert m.state=='RUN'
 feed(1,10000);assert m.state=='RUN' and not m.armed
 feed(0,50);assert m.armed
 feed(1,4000);feed(0,50);assert m.state=='RUN'
 feed(1,5010);assert m.state=='HOME'
 feed(1,1500);assert m.state=='STANDBY'
 feed(1,6000);assert m.state=='STANDBY'
 feed(0,50);feed(1,3010);assert m.state=='RUN'
 print('KEY MODEL: standby/short-press/3s-start/release-arm/5s-home/1500ms-servo-off/no-held-restart/restart PASS')
else:print('KEY MODE absent: random autostart')
print('HOST MODEL/SOURCE CHECK ONLY, not compiled firmware execution or hardware measurement')
