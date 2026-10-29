# 当前程序：NECK_RANDOM_V8 双舵机随机脖子 + 3秒开机/5秒待机

## 连接及模式
GPIO13左右（LEDC0），GPIO14上下（LEDC1），50Hz/14bit。
GPIO12电源键高有效，外部下拉；GPIO21板级电源保持；GPIO11舵机供电使能。
上电是软件待机：S3保持供电、GPIO11关闭、无舵机PWM。长按3秒启用PWM和舵机供电，先发1350/1650us中位，0.6秒后随机运动。
启动按键必须先松开稳定30ms，才使能关机长按检测；运行中连续按住5秒，中断当前动作（轮询通常10~20ms），立即发送中位指令，等待1.5秒后停止PWM并关闭GPIO11，回到待机。
GPIO21保持高电平，因此不是整板断电/零功耗休眠；USB和电池都断开才确保完全断电。关机按键松开后才接受下一次3秒开机。
立即归位是立即发送目标脉宽，实际到位无传感器确认；1.5秒等待并不证明已经回中。

## 结构限制
参照 D:/xiaoquan-master/components/qmsd_motor/qmsd_motor_expression.c：左右950~1750us，上下1450~1750us；include/qmsd_motor.h启动中位1350/1650us。
旧程序左右另有1270us回位，本程序选定唯一1350us中位，与旧启动一致，不随方向切换中位。
当前每侧预留20us：左右970~1730us，上下1470~1730us。最外层还限制斜向归一化幅度之和<=1（菱形组合包络），避免两轴同时靠近矩形角点；目标和中间输出都有限制。
旧单轴范围和菱形包络不证明机构实际无干涉；首次装配应验证中位、方向、单轴和斜向，有顶住、异响、发热立即断电。

## 随机和速度
独立xorshift32算法，启动用硬件随机数播种一次；八个方向，从上一次指令位置向下一个目标插值，偶尔回中。约1/6候选为中位，近重复目标会重选，因此不是严格1/6动作回中。
不再扫0~180°。两轴同一五次平滑曲线、20ms更新；规划峰值速度上限左右220us/s、上下90us/s，长行程自动增加时间，随机停留400~1400ms。
随机动作输出是指令位置，不是实际位置反馈；无堵转、电压或电流检测。

## 构建和验证
ESP-IDF5.3.2：idf.py build；重新烧录当前工程后才会运行V8。尚未为用户烧录。
日志标签NECK_RANDOM_V8，包含按键计时、启动、目标、各路占空比读回、归位和待机。
verification/random_key_check.py是主机源结构/状态及数学模型，不执行编译后的固件。2万随机目标及插值限幅、理论速度、按键状态检查通过；实际电气/结构安全仍需实测。
不修改原xiaoquan项目，不自动git提交。

## 保留和回滚
用户提交acbed7c的双舵机全行程测试源码保存在verification/before_random_v7.c。
ROLLBACK.sh TARGET_COPY：保留之前语义，恢复最早禁用随机HOLD基线。
ROLLBACK.sh --previous-committed TARGET_COPY：恢复acbed7c的双舵机全行程测试版（仅可空载测试）。
两个回滚模式都只恢复指定源文件副本，需重新构建烧录，不会直接修改板上固件；主机已执行回滚并验证哈希。
DIFF.patch从verification/baseline.c重建当前main/neck_random.c。所有历史验证累计在VERIFICATION.txt，最新独立报告verification/random_v8_report.txt。
旧README历史保存在verification/README_before_random_v8.md。
