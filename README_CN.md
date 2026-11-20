# 当前程序：A 版八方向平衡演示 + 五动作回中

## 连接及模式
GPIO13左右（LEDC0），GPIO14上下（LEDC1），50Hz/14bit。
GPIO12电源键高有效，外部下拉；GPIO21板级电源保持；GPIO11舵机供电使能。
上电是软件待机：S3保持供电、GPIO11关闭、无舵机PWM。长按3秒启用PWM和舵机供电，先发偏航1500/俯仰1800us中位，0.6秒后自动演示，无需打开 Monitor 或按数字。
启动按键必须先松开稳定30ms，才使能关机长按检测；运行中连续按住5秒，中断当前动作（轮询通常10~20ms），立即发送中位指令，等待1.5秒后停止PWM并关闭GPIO11，回到待机。
GPIO21保持高电平，因此不是整板断电/零功耗休眠；USB和电池都断开才确保完全断电。关机按键松开后才接受下一次3秒开机。
立即归位是立即发送目标脉宽，实际到位无传感器确认；1.5秒等待并不证明已经回中。

## 结构限制
偏航中位1500us，下限仍为970us，上限按最新设定改为2030us。2030us是软件指令上限，不是重新实测的机械极限，也不再从旧上限减20us。俯仰中位1800us、实测1580~2100us、软件限幅1600~2080us均不变。
偏航两侧按530/530us、俯仰按200/280us分别归一化，两轴幅度之和<=1（菱形包络）；目标和中间输出都有限制。标称左右扫视落点为1310/2030us。软件包络不证明组合动作无干涉，请实机确认方向和斜向余量。有顶住、异响或发热，立即断电。

## 验收演示及 Monitor 插播
在 VS Code 执行 ESP-IDF Flash 后，长按实体电源键3秒即可自动演示；日志提示 `AUTO READY`。若要手动插播，在 ESP-IDF Monitor（当前配置 COM10，换线时选实际端口）直接按数字，无需回车。

| 键 | 方向 | 从中位出发的偏航/俯仰目标（us） | 每100个自动动作 |
|---|---|---|---:|
| `1` | 左 | 1310 / 1800 | 25 |
| `2` | 右 | 2030 / 1800 | 25 |
| `3` | 上 | 1500 / 1990 | 24 |
| `4` | 左上 | 1390 / 1920 | 8 |
| `5` | 右上 | 1610 / 1920 | 8 |
| `6` | 下 | 1500 / 1710 | 4 |
| `7` | 左下 | 1400 / 1725 | 3 |
| `8` | 右下 | 1600 / 1725 | 3 |

从中位出发，标称左扫190us、右扫530us；已在右端附近时，可内收至1980us避免重复停在同一个位置。自动调度原有的缩短横扫条件未改，因此并非每次右扫都会到2030us。纯上/下尽量保持偏航，若组合余量不足则同侧内收。斜上可在包络允许时让俯仰先起。方向名称以实机安装为准。

每10个完成的自动方向动作有5个平视、4个上方、1个下方。每100个按表精确计数；左侧和右侧各36个，纯俯仰28个。每完成5个自动方向动作，两轴一段平滑回到1500/1800us，停300ms；回中、手动插播和中断动作不占方向配额。宽扫后缩短平视横扫的规则没改，但从新右端返回的其他动作也可能有较长行程。上方使用俯仰70/90us/s峰值两档、末端200/850ms两档，独立选择。低位动作短停200ms，其他不在途中额外等待。

手动 `s/m/f` 选慢/中/快档，`q/w/e` 选200/650/850ms；上方手动动作也只用中/快和200/850ms（慢速或650ms选项会替换为中速或200ms）。手动插播保留约160ms平滑减速接续。输出是指令位置，不是反馈；没有堵转、电压或电流检测。

## 终端对照动作和 PWM
`verification/smooth_trial/monitor_motion.py` 显示计划起终点、时长、末端PWM的设值/读回和由读回换算的脉宽。它不会发控制字符；寄存器读回不是示波器测量，更不是舵机角度反馈。CSV的 `observed_yaw_deg`、`observed_pitch_deg`、`measured_pulse_us` 可用于填写实测值并用事件号对照录像。

若串口已被 VS Code Monitor 打开，可保存 Monitor 输出到文本，用 `--log` 解析，不用关闭 Monitor：

```powershell
python verification/smooth_trial/monitor_motion.py --log monitor.log --csv motion.csv
```

或先退出 Monitor，再用 IDF 的 Python（含 pyserial）只读采样 30 秒：

```powershell
& D:/Espressif/python_env/idf5.3_py3.11_env/Scripts/python.exe verification/smooth_trial/monitor_motion.py --port COM10 --seconds 30 --csv motion-live.csv
```

## 构建和验证
ESP-IDF 5.3.2 的应用镜像为 `build/neck_random_s3.bin`（请用 ESP-IDF Flash 烧录项目，不做整片镜像写入）。日志标签 `NECK_BALANCED`，区分 `AUTO`、`CENTER` 和 `MANUAL`。
`verification/smooth_trial/check_balanced.py` 检查主机编译的动作、自动配额、回中节奏以及模拟输入；实机机构动作需上板确认。
不修改原xiaoquan项目，不自动git提交。

## 保留和回滚
`verification/smooth_trial/DIFF.patch` 从 `before_right_sweep.c`（偏航上限2030us、右扫落点1690us）重建当前源码；同目录 `ROLLBACK.sh TARGET_COPY` 在副本上恢复该版本，`--balanced` 恢复上限1730us的A版，其他选项可恢复更早历史。早于标定的历史版本可能输出超出实测范围的俯仰脉宽，不要直接烧回这套机构。

以下为更早的历史记录：用户提交acbed7c的双舵机全行程测试源码保存在verification/before_random_v7.c。
ROLLBACK.sh TARGET_COPY：保留之前语义，恢复最早禁用随机HOLD基线。
ROLLBACK.sh --previous-committed TARGET_COPY：恢复acbed7c的双舵机全行程测试版（仅可空载测试）。
两个回滚模式都只恢复指定源文件副本，需重新构建烧录，不会直接修改板上固件；主机已执行回滚并验证哈希。
项目根目录的DIFF.patch从verification/baseline.c重建旧V8；根目录VERIFICATION.txt和verification/random_v8_report.txt为历史验证记录。
旧README历史保存在verification/README_before_random_v8.md。
