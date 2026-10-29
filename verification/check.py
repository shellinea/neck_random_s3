from pathlib import Path
import re,random,math,sys
s=Path(sys.argv[1]).read_text(encoding='utf-8')
v={k:int(n) for k,n in re.findall(r'^#define (\w+) (\d+)$',s,re.M)}
random.seed(42); y=v['YAW_CENTER'];p=v['PITCH_CENTER'];count=0
for _ in range(10000):
 if not v['RANDOM_ENABLED']: continue
 ty=random.randint(v['YAW_MIN'],v['YAW_MAX']);tp=random.randint(v['PITCH_MIN'],v['PITCH_MAX'])
 delta=max(abs(ty-y),abs(tp-p));duration=max(1800,math.ceil(delta*1875/v['MAX_SPEED_US_S']))
 for t in [i/100 for i in range(101)]:
  e=t*t*t*(10+t*(-15+6*t));a=y+round((ty-y)*e);b=p+round((tp-p)*e)
  assert v['YAW_MIN']<=a<=v['YAW_MAX'] and v['PITCH_MIN']<=b<=v['PITCH_MAX']
 y,p=ty,tp;count+=1
print(f"RANDOM_ENABLED={v['RANDOM_ENABLED']} transitions={count} bounds=PASS")
print('MODEL ONLY: validates envelope/interpolation, not firmware execution or physical safety')
