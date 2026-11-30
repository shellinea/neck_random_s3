# ESP32-S3 双舵机 C 与 C++ 源码对比

**这次不用改代码。** 左边读原 C，右边读新 C++。每次只找一个相同功能，问三个问题：**状态放在哪？谁有权修改？我要改一条规则，应该先打开哪个文件？** 不用从两个 `app_main` 同时往下逐行翻译。

## 怎么打开两边

1. 在 VS Code 打开仓库 `D:\Desktop\XQ_project\neck_random_s3`。左边打开 `main/neck_random.c`，这是原 C；按 `Ctrl+\` 分屏，右边打开 `cpp_handwrite/main/neck_app.cpp`，这是 C++ 入口。
2. 本文右侧路径若写成 `main/input.cpp`，均指 **`cpp_handwrite/main/input.cpp`**，不是根目录的 `main`。用 `Ctrl+P` 输入 `cpp_handwrite/main/input.cpp:53` 可直接跳到行；左边例如输入 `main/neck_random.c:329`。若你之后改过文件导致行号偏移，按本文的函数名搜索。
3. **第一遍只看对比 1、2、3**，各看十几到几十行。然后走一遍文末「按下 0」调用链。上电、随机和线程留到第二遍。文中短代码是阅读锚点；完整逻辑看源文件。

| 想理解什么 | 左边原 C 文件 | 右边 C++ 先打开哪里 |
|---|---|---|
| 1 谁能改命令状态 | `neck_random.c:329` | [main/input.cpp](main/input.cpp) 第 48–85 行，`Monitor` |
| 2 动作计划是如何组装的 | `neck_random.c:197` | [main/motion.cpp](main/motion.cpp) 第 19–43、87–98 行，`PlanBuilder`、`recenter` |
| 3 运动为什么能不接板测试 | `neck_random.c:476` | [main/runner.hpp](main/runner.hpp) 第 7–33 行，再看 [main/neck_app.cpp](main/neck_app.cpp) 第 114–125 行 |
| 4 哪些状态会在重新开机时重建 | `neck_random.c:622` | [main/neck_app.cpp](main/neck_app.cpp) 第 25–33、268–297 行 |
| 5 取消动作为什么不会用掉配额 | `neck_random.c:520` | [main/neck_app.cpp](main/neck_app.cpp) 第 154–167、190–205 行 |
| 6 限幅和板级驱动在哪里分开 | `neck_random.c:92` | [main/geometry.cpp](main/geometry.cpp) 第 5–16 行，再看 [main/board_io.c](main/board_io.c) 第 44–78 行 |
| 7 FreeRTOS 开关到底换了什么 | `neck_random.c:412` | [main/serial_input.hpp](main/serial_input.hpp) 第 22–66 行 |

## 对比 1 串口命令 从公开字段到有名的操作

**功能：** 收到字符时，更新一个待处理命令槽，或只更新速度等设置。先读这里，因为不需要先弄懂舵机运动。

**左 C：** `main/neck_random.c:83–85` 的 `monitor_t`；第 329–353 行的 `monitor_byte`、`take_monitor_control`；第 638–655、667–670 行的消费代码。解析函数拿 `monitor_t*`，应用也能读写 `monitor.pending`；例如打印姿态前，应用先手工写 `monitor.pending=0`。这本身没有错，但要确认“谁在什么时候清槽”，需要同时搜索解析函数和所有字段写入点。

**右 C++：** [main/input.hpp:14–30](main/input.hpp) 看 `Monitor` 的 public/private；[main/input.cpp:48–85](main/input.cpp) 看 `request_manual`、`feed`、`take`、`take_control`；[main/neck_app.cpp:207–235](main/neck_app.cpp) 看调用。先比这组小动作：

```text
C：   monitor.pending = 0;          // 应用直接改字段
C++：s.monitor.take();              // 应用调用消费操作；pending_ 由类管理
C++：s.monitor.pending();           // 只看，不清槽
```

重点不是 `.take()` 比赋值短，而是**读与消费成了两个不同的接口**。实际清槽集中在 `Monitor::take()`（`std::exchange` 返回旧值并换成 None），`take_control()` 专管 Center/Resume。业务层仍决定何时消费、何时开始运动，解析类不会写 PWM。

**拿一组输入验证你读对了没有：** 初始喂 `0` 时只留下 Center，消费后才进入保持；如果同一轮连发 `0a` 再消费，就直接拿到 Resume。`5` 只改扫视档、不覆盖一个已在槽内的动作。右侧现成的两个实例隔离用例在 [steps/02_objects.cpp:5–16](steps/02_objects.cpp)。

**维护题：** 新增一个和 `p` 等价的键，先到 `Monitor::feed`（`input.cpp:53–76`），不改 PWM 或调度。若新增的是一种完整动作，解析、`Command` 和 `NeckApp::step` 都可能要改；封装不是“任何变更都只改一行”。

## 对比 2 回中规划 从两根指针到一个构建器

**功能：** 从高处回到中心，先降俯仰，最后回正偏航；这里**只生成计划，不真的发舵机指令**。

**左 C：** `neck_random.c:124–150` 看 `plan_segment`、`add_leg`、`lower_to_level`，再看 `197–210` 的回中和自动回落。`add_leg(action_t *a, position_t *from, ...)` 同时更新动作列表和“下一段从哪开始”两份数据，调用者每次传入正确的一对指针。

**右 C++：** [main/motion.hpp:7–13](main/motion.hpp) 的 `Segment`、`Action`；[main/motion.cpp:19–43](main/motion.cpp) 的 `PlanBuilder` 持有 `cursor` 和 `action`；第 81–98 行是 `plan_segment`、`recenter`、`recover_level`。先对照第 87–92 行：构造构建器 → `drop` → `add` → 返回动作值。`add` 内统一执行「限目标 → 忽略重合 → 检容量 → 增段 → 推进游标」。

**可维护性在哪：** 用一个临时对象把“一起变化的两份数据”带在身边，调用者不用反复配对，容量检查也集中。不是给每种动作建一堆子类；`Action` 仍是带 `std::array<Segment,9>` 的值类型，不会为了构建计划自动申请堆。也别误以为此实现是严密的私有封装：`PlanBuilder` 的成员目前可访问，它是该 .cpp 内部的辅助类。

**对照数值：** `1555/1960` 回中应生成 `1555/1880 → 1555/1800 → 1500/1800`，段时长 `2143/2143/590 ms`。自动回落只有前两段，不强行回正。看 [steps/03_motion.cpp:5–13](steps/03_motion.cpp)。若要改“回中顺序”，先看 `recenter/PlanBuilder::drop`，不是 `board_write_us`；若改的是所有段的最短时长，则看 `motion.cpp:8、81–85`，因为那是共享规则。

## 对比 3 运行一拍 从硬件绑定到可换输出

**功能：** 根据经过的时间算姿态；若中途收到命令，平滑减速，再把该拍结果发给输出。

**左 C：** `neck_random.c:476–495` 的 `move_segment`。一个循环里直接读 ESP 时钟、判断串口/停机、算插值、调用 `output`、延时等待。第 109–121 行的 `output` 最终写 LEDC。想 Windows 上单测，需要自己给这些板级入口做替身。

**右 C++：** 先看 [main/runner.hpp:14–33](main/runner.hpp) 的 `SegmentRun::tick(now,pending)`：它只持有本段的起点、目标、起始和刹车时刻，返回 `Tick`，不读 UART、不写 PWM、不睡眠。再看 [main/neck_app.cpp:114–125](main/neck_app.cpp) 的 `move`：这一层才负责判断停机、读输入、传时刻、输出和 `vTaskDelayUntil`。

**多态要同时打开三处：** `runner.hpp:7–11` 的接口 `Output::write`；`neck_app.cpp:17–23` 的板端实现 `BoardOutput::write`；[steps/04_polymorphism.cpp:4–18](steps/04_polymorphism.cpp) 的 `Recorder::write`。控制侧 `out_.write(...)` 依实际对象走相应实现；桌面实验调用的是同一个 `SegmentRun`，但不运行整套 `NeckApp` / FreeRTOS。**这证明算轨迹可以测，不证明硬件时序已测试。**

**维护题：** 只想记录每拍发送的脉宽，桌面测试加记录实现，不改插值；若改的是制动曲线，查看 [main/motion.cpp:141–151](main/motion.cpp) 与 `runner.hpp:18–26`，先跑 `04_polymorphism.cpp`。现有用例的替换发生在 100 ms，模拟在 260 ms 停到 1504 µs。调度仍是 `vTaskDelayUntil`，不是改成了 C++ 睡眠。

## 对比 4 启动和待机 对象生命周期比变量搬家更重要

**左 C：** `neck_random.c:602–634` 初始化一批板级硬件和局部变量；`635–706` 是活动循环；`579–600` 是回中、停 PWM 和等待释放；`453–474` 是待机唤醒。初次上电跳过待机长按。

**右 C++：** [main/neck_app.cpp:290–297](main/neck_app.cpp) 负责组装；`25–33` 的 `Session` 收拢姿态、Monitor、Jog、平视/高位节奏、升程袋和下一侧；`268–287` 在每轮运行开始创建 `Session s{}`；`207–248` 是单次活动分派。`79–102` 是待机唤醒并重置 `power_` 的地方；`250–266` 做分层回中、等 1.5 秒、断舵机输出并等按键释放。

**别漏这一点：** 原 C 也在每次循环初始化会话变量，不是 C++ 才有这个能力。新结构的价值是你能沿 `Session` 明确查到“哪些状态一次运行有效”，而 `PowerKey` 是 `NeckApp` 的成员（`neck_app.cpp:55`），按唤醒路径明确重置。并不是把所有东西塞进一个永久对象。

**维护题：** “从待机回来的第一次扫描竟用了上一次的设置”，先查 `Session s{}` 和 `Monitor` 的成员初值，别先去改 PWM；“想修改关停/唤醒时间”，要分别找 [main/input.cpp:120–135](main/input.cpp) 的关停判断和 `wait_for_wake`，不能把两个门槛当成同一个值。

## 对比 5 随机节奏 保留预览和提交规则

**左 C：** `neck_random.c:520–535`，`reserved=*rhythm` 试抽，只有 `FINISHED` 才写回；`687–700` 是整次自动升程的更新点。取消动作不会提交配额。

**右 C++：** [main/motion.hpp:31–57](main/motion.hpp) 是三个节奏/配额对象；[main/motion.cpp:165–208](main/motion.cpp) 是实现；[main/neck_app.cpp:154–167](main/neck_app.cpp) 的 `auto preview = rhythm` 和 `if (result == Result::Finished)` 保持先试后提交；`190–205` 的 `auto_step` 在整次升程成功后才提交路线、两层节奏和下一侧。

**可维护性在哪：** 配额规则在对象里，调用者只操作副本、申请一张票并决定何时提交，不手动改袋里字段。C 已经有同样的按值复制策略；C++ 把它和命名更清晰的接口组合起来。**原 RNG 取走的票不会回滚**，撤销的是对象的配额状态。想改形状配额先找 `ScanRhythm::draw`（`motion.cpp:188–203`），想改取消后是否扣配额则找 `NeckApp::scan` 的提交分支，这不是一类修改。

## 对比 6 限幅和输出 有用的便利不等于全员改成类

**左 C：** `neck_random.c:72、92–105` 的 `position_t` 和几何函数；`106–121` 的脉宽换 duty 与 LEDC 输出；`565–577` 的 PWM 上电；`586–589` 的停 PWM 后关电。

**右 C++：** [main/geometry.hpp:5–17](main/geometry.hpp) 的 `Pose` 和常量；[main/geometry.cpp:5–16](main/geometry.cpp) 的 `clamp/max` 与限幅；[main/neck_app.cpp:17–23](main/neck_app.cpp) 的输出适配；[main/board_io.c:44–78](main/board_io.c) 仍是 C 驱动，相应 ABI 是 [main/board_io.h:3–15](main/board_io.h)。业务先算脉宽，进板端适配器时再限一次，底层负责 duty 和驱动调用。

**可维护性在哪：** `constrain(Pose)` 仍是纯函数，不为了“面向对象”做几何管理类；无硬件也可试输入 `1700/1850 → 1580/1850`。业务范围先找 geometry，PWM 计数或 GPIO 先找 board_io。若真改中心或范围，仍要检查日志、板级配置和测试是否存在固定值，不能只改一个常量就默认安全或同步。复核见 [steps/01_geometry.cpp](steps/01_geometry.cpp)。

## 对比 7 线程先看归属 不要把两版误读成天生不同

**左 C：** `neck_random.c:412–421` 非阻塞轮询，`423` 说明动作写入和按键同一任务，`476–495` 在运动中再轮询。`app_main` 没新建串口任务。

**右 C++：** [main/CMakeLists.txt:9–12](main/CMakeLists.txt) 的 `NECK_THREADED_SERIAL` **默认 OFF**；[main/serial_input.hpp:30–40](main/serial_input.hpp) 的默认分支直接读 C 驱动，所以默认仍单应用任务。只有开了选项才读这些点：

1. `serial_input.hpp:22–28`：`start()` 创建静态队列和 FreeRTOS 任务；`neck_app.cpp:294–295` 的对象是 static，后台入口传入的 `this` 不依赖临时对象寿命。
2. `serial_input.hpp:44–58`：普通任务入口将 `void*` 转回 `SerialInput*`；生产者只读串口并送出字节与时间戳。队列满时丢弃新字节。
3. `serial_input.hpp:30–37` 与 `neck_app.cpp:58–69`：原控制任务取消息、丢弃过期字节、调用 `Monitor::feed`。当前姿态、命令槽、关停和 PWM 仍归控制任务，不是“一轴一线程”。线程实验的队列时序不等同于原版按字符时序。

**维护题：** 要查“为什么连续命令丢字节”，先看队列和过期策略，再看 Monitor 单槽覆盖，两者是不同原因；要查 20 ms 运动节拍，仍从 `NeckApp::move` 看，不是串口生产者的 5 ms。若你想对照标准 C++ 的退出模型，看 [steps/06_threads.cpp:8–30、33–46](steps/06_threads.cpp) 的 `Channel`、条件变量和 `join`；它是独立桌面实验，板上这一常驻任务没有同样的退出流程。

## 把一条命令从头看到尾 按下 0

先假设正在自动扫描，单独发 `0` 并等待回中完成，不连发其它键。对照下面五步（左侧全在 `main/neck_random.c`）。

| 看哪一步 | 左侧 C | 右侧 C++ | 要看懂的点 |
|---|---|---|---|
| 1 字节变成请求 | 412–419 → 329–330 | `neck_app.cpp:58–65` → `input.cpp:53–56` | 收键只是写待处理槽，不是直接移动。 |
| 2 当前段开始制动 | 476–495 | `neck_app.cpp:114–125` → `runner.hpp:18–26` | 保留 pending；先完成本段的减速处理，返回替换结果。若正处于停顿，则走 `wait_motion/dwell` 的立即替换路径。 |
| 3 主循环消费请求 | 638、656–675 → 347–352 | `neck_app.cpp:207–238` → `input.cpp:81–85` | 取走 Center、进入保持，明确交给回中计划。 |
| 4 生成并执行回中段 | 197–203 → 507–518 | `motion.cpp:87–92` → `neck_app.cpp:139–151` | 规划只生成数据，执行器逐段运行。 |
| 5 输出并反馈 | 109–121、675 | `neck_app.cpp:17–23、236–238` → `board_io.c:61–72` | 发真实 PWM；完成后才有 `TEST READY` 日志。 |

看到这里先停。试着不用看文档回答：**“我想改 0 对应的字符”“我想改回中高度顺序”“我想在 PC 上看每拍脉宽”**，三件事是否该改同一个地方？如果你分别指到 `Monitor::feed`、`recenter/PlanBuilder::drop` 和测试里的 `Recorder`，就已经看懂了这次拆分的主要价值：**找代码更快，改动范围更清楚，纯逻辑可以独立验证。** C 本来也能模块化；不是换成 .cpp 后自动获得这些好处。

