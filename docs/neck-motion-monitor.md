# 双舵机动作设计与 Monitor 调试

当前版本用五个预设动作组织自动播放。左右动作按配额成对安排，减少反复回中和中途停顿。上电先停在调试模式，按 a 才进入自动播放。

## 行程与动作

偏航中位 1500 µs，范围 1340–1660 µs。俯仰中位 1800 µs，范围 1800–1900 µs。目标和插值都不低于俯仰中位；组合姿态还受双轴联合限幅。

- l / r 左右小扫：平视从中位扫到 1445 / 1555 µs，外侧停 150 ms，再平滑回中。若从同侧较远位置接入，可直接回中，不在中途补一个停点。
- b 贯穿扫：平视在 1340 和 1660 µs 之间走一段连续轨迹，经过 1500 不停车。视起点可能先接入一端；自动贯穿扫方向交替。
- u / i 左右转后抬头：先平视转到 1445 / 1555 µs，再固定偏航抬至 1860 µs。两段不重叠，拐角不额外等待；若原先抬着头，先固定偏航降到平视。

## 自动播放节奏

每 20 个完成动作：左小扫 5、右小扫 5、贯穿扫 2（两方向各 1）、左转后抬 4、右转后抬 4。手动动作和中断动作不消耗配额。贯穿扫优先接同侧抬头；上视落点自动停 200 或 850 ms。程序不再固定每五步回中。

每段使用五次平滑插值，约每 20 ms 更新指令。小扫用中档；贯穿扫用快档；转头后抬可选中或快档。平滑的是指令轨迹，实际姿态还取决于机构与负载。

## Monitor 如何连续控制

按 0 回到偏航 1500 / 俯仰 1800 µs。1 / 2 微调偏航，3 / 4 抬头 / 降回平视。p 停止续动并打印当前指令脉宽；a 开始自动。Monitor 中无需回车。

按键不是直接对应一个固定脉宽，而是对应一个方向。单击偏航走 4 µs、俯仰走 3 µs；长按时系统重复发送字符。如果同方向字符在 150 ms 内重复到达，固件续期 110 ms。在这段时间内，循环每约 20 ms 把当前目标加减一小步。停止收到字符后续期到期，目标不再改变；LEDC 仍按最后的占空比持续输出 50 Hz PWM。

例如从 1500 向左：首次点按变成 1496；连续阶段可按 1494、1492……逐步更新。p 记录的是最后下发的目标，不是舵机实际角度。

## 核心代码摘录

来自 main/neck_random.c 第 283–297 行。按键解码见第 231 行起，主循环调用及 PWM 更新见第 481–489 行。

```c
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
```
