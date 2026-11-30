# C++ 版阅读路径（保姆级）

目标：不是"逐行读懂 900 行"，而是**先建立形状感，再按依赖顺序一站一站往下走**。
每站只回答一个问题，答不上来就停下来，不要往前翻。

---

## 第一部分：先解决"为什么全在 hpp 里"

这是你卡住的第一个点，必须先拆掉。

### 1.1 hpp 是"目录页"，cpp 是"正文"

C 语言里，一个 `.c` 文件编译时，编译器只需要知道"有个函数叫 foo，参数是 int，返回 int"，就能生成调用它的机器码——真实现在哪个文件、长什么样，链接时才补上。

C++ 完全继承了这件事，只是把"有个函数叫 foo"换成了"有个类叫 Monitor，里面有这些成员"。所以：

```cpp
// input.hpp —— 目录页。只写"有什么"，不写"怎么做"
class Monitor {
public:
    bool feed(unsigned char byte);   // 有这么一个函数，签名如此
private:
    Command pending_ = Command::None; // 有这么一个成员变量，初值如此
};
```

```cpp
// input.cpp —— 正文。写"怎么做"
bool Monitor::feed(unsigned char c) {   // Monitor:: 表示"这是 Monitor 的那个 feed"
    ...
}
```

**编译 `neck_app.cpp` 时，编译器只看得见 `input.hpp`。** 它从目录页知道"`monitor.feed(x)` 合法、返回 bool、`Monitor` 占多大内存"，就够生成代码了。真正的函数体在链接阶段才拼进来。这就是"声明与定义分离"。

C 里你用 `static` 函数 + 头文件声明做类似的事，但那是**文件级**可见性；C++ 是**对象级**（谁可以碰这个成员）。粒度不一样。

> 一句话记住：**hpp 不需要被"读懂逻辑"，它是索引。** 第一次读代码时，hpp 只用来查"这个类型长什么样、有哪些成员"，别指望从里面看出流程。

### 1.2 为什么 `Monitor` / `Jog` / `PowerKey` 三个类挤在同一个 `input.hpp`

因为它们共享同一件事：**都是"从按键字节派生出来的状态"**，而且 `NeckApp` 要同时持有它们三个。放一个头文件，`#include "input.hpp"` 一次就够了。

这不是"按类一个文件"的教条，是按**变化原因**分文件：

| 文件 | 收的是什么 | 唯一的变化原因 |
|---|---|---|
| `geometry.hpp/.cpp` | `Pose`、常量、`constrain` | 机械限位改了 |
| `input.hpp/.cpp` | 按键 → 状态（3 个类） | 串口协议改了 |
| `motion.hpp/.cpp` | 动作数据 + 计划生成 + 抽签 | 动作编排改了 |
| `runner.hpp` | 一段怎么采样成每拍姿态 | 插值/刹车曲线改了 |
| `board_io.h/.c` | LEDC、GPIO、uart fd | 换板子了 |

### 1.3 为什么有些函数**只有声明**，有些**连函数体都写在 hpp 里**

```cpp
// input.hpp:19  只有声明，实现在 input.cpp:79
Command take();

// input.hpp:20  一行就写完了，直接把函数体放 hpp
bool hold_idle() const { return holding_ && pending_ == Command::None; }
```

写在 hpp 里的叫**内联函数**（inline）。规则很简单：**短到一行、且每个调用点都能看见实现，就放 hpp**。`#pragma once` 保证同一个头文件在一个编译单元里只被展开一次，所以不会重复定义。

判断标准不是"重要不重要"，是"值不值得为它开一个 .cpp 的往返"。

### 1.4 你会在 hpp 里撞到的 8 个符号，一次讲完

| 符号 | 出现在哪 | 什么意思 |
|---|---|---|
| `#pragma once` | 每个 hpp 第 1 行 | 这个头文件只展开一次（替代 `#ifndef` 三件套） |
| `namespace neck { }` | 每个 hpp/cpp | 名字加前缀，防止和 ESP-IDF 的 `Pose`、`Monitor` 撞车。调用时写 `neck::Pose` |
| `class X { public: ... private: ... };` | 全部 | `public:` 之后到下一个标签，外面能碰；`private:` 之后只有自己的成员函数能碰 |
| `xxx_ = 初值` | 成员变量 | 尾下划线是"我是成员"的命名惯例，和局部变量一眼分开。**`=` 后面的初值是默认成员初始化器**，构造对象时自动生效 |
| `const` 写在函数后面 | `pending() const` | "这个函数不修改对象"。编译器强制检查，改了会报错。C 没有等价物 |
| `= default` | `SerialInput() = default;` | "构造函数用编译器默认生成的"（啥也不做） |
| `= delete` | `SerialInput(const SerialInput&) = delete;` | "禁止拷贝"。防止有人复制一个持有硬件资源的对象 |
| `virtual ... = 0` / `override` | `runner.hpp:9-10` | 纯虚函数 = 接口；`override` = 我在实现父类的那个虚函数 |

---

## 第二部分：全局形状 —— 三层，不是一条主线

很多人读这份代码失败，是因为从 `app_main` 往下顺着读，立刻被 `Session`、`Result`、`SegmentRun` 淹没。
正确的形状是**从下往上三层**：

```
┌─────────────────────────────────────────────────────────────┐
│ 调度层   neck_app.cpp                                        │
│ NeckApp / Session                                            │
│ 唯一读时钟、唯一写 PWM、唯一 vTaskDelay 的地方                  │
└─────────────────────────────────────────────────────────────┘
                            ↓ 调用
┌─────────────────────────────────────────────────────────────┐
│ 规则层   input.cpp  motion.cpp  runner.hpp                   │
│ Monitor / Jog / PowerKey / PlanBuilder / 抽签袋 / SegmentRun  │
│ 纯逻辑：只算数和存状态，不碰硬件、不读时钟（时间由外传入）        │
└─────────────────────────────────────────────────────────────┘
                            ↓ 调用
┌─────────────────────────────────────────────────────────────┐
│ 数据层   geometry.cpp  board_io.c                            │
│ Pose / constrain / yaw_room ／ LEDC / GPIO / uart fd         │
│ 无状态：同样的输入永远给同样的输出                              │
└─────────────────────────────────────────────────────────────┘
```

**三条全篇最重要的规矩（读懂任何一处都靠它们）：**

1. **时间只从调度层往下传。** `SegmentRun::tick(now, pending)` 的 `now` 是参数，不是它自己去读 `esp_timer_get_time()`。这就是为什么规则层能在 PC 上跑单元测试（`steps/` 里那 6 个程序）。
2. **PWM 只在调度层写。** 规则层连 `board_write_us` 都看不见，它只返回 `Pose`。
3. **状态只属于一个类。** 一个变量要么归 `Monitor`，要么归 `Jog`，要么归 `Session`，没有"全局变量大家共用"。

---

## 第三部分：阅读路径（7 站，建议 2 小时内走完第一遍）

### 第 1 站 · `geometry.hpp` (18 行) + `geometry.cpp` (17 行)

**只回答：一个合法的姿态长什么样？**

这是全篇最小的文件，也是唯一没有状态的地方。读完你要能说出：

- `Pose` 就是两个 `int`：`yaw`（左右，1500 是正中）、`pitch`（上下，1800 起）。
- 合法范围：`pitch` 在 1800–1960；`yaw` 的左右余量由 `yaw_room(pitch)` **按高度收窄**——抬得越高，左右能摆的角度越小。这是为了防止机械干涉。
- `constrain(Pose)` 是**纯函数**：进去一个姿态，出来一个被夹到合法范围的姿态，不改任何全局东西。

**读完自测：** 姿态 `{1700, 1850}` 经过 `constrain` 会变成什么？答案在 `steps/01_geometry.cpp`。

---

### 第 2 站 · `board_io.h` (15 行)

**只回答：这块板子一共能干几件事？**

就 6 个函数，背下来都不难：

```c
void   board_init(void);              // 配 GPIO、开串口 fd
bool   board_key_pressed(void);       // 读 GPIO12（电源键）
void   board_start_pwm(int yaw, int pitch);   // 上电 + 设两个通道初值
void   board_write_us(int yaw, int pitch, bool report); // 写一拍脉宽
void   board_stop_pwm(void);          // 停 PWM + 断舵机供电
size_t board_read_input(unsigned char* data, size_t capacity); // 读串口
```

**注意 `extern "C"` 那几行**（第 4–6、13–15 行）：这是告诉 C++ 编译器"这个函数是用 C 的规则编译的，名字别做修饰"。因为 `board_io.c` 是 C 文件，C++ 默认会给函数名加类型信息（mangling），两边对不上就链接失败。**这是 C/C++ 混编唯一需要记住的事。**

**读完自测：** 想让舵机动，全项目最终只有哪一个函数在真正写硬件？→ `board_write_us`。

---

### 第 3 站 · `motion.hpp` 的**前 29 行**（先别看 class！）

**只回答：一条动作是怎么被表示成数据的？**

```cpp
struct Segment { Pose target; int duration_ms; };      // 一段：去哪、走多久
struct Action {                                         // 一条动作 = 若干段
    std::array<Segment, 9> legs{};   // 固定容量 9，不会申请堆内存
    std::size_t count = 0;           // 现在用了几段
    std::size_t pause_after = 0;     // 第几段后要停一下（0 = 不停）
    unsigned raised_mask = 0;        // 位图：哪几段是"高位横扫"
    const char* name = "none";       // 日志用
};
struct LiftStages { std::array<int,4> pitch{}; std::size_t count = 0; }; // 抬升的俯仰台阶
enum class Motif { Left, Right, Full };  // 三种扫描形状
```

**关键认知：整个项目里，"动作"从来不是一个函数调用，而是一个填好的 `Action` 值。** 计划层（`motion.cpp`）只负责**算出**这个值，执行层（`neck_app.cpp` 的 `play`）负责**放**这个值。两者之间只传数据。

这就是为什么你能在 PC 上跑 `steps/03_motion.cpp` 验证"回中应该是 3 段、时长 2143/2143/590 ms"——因为算计划不需要舵机。

**这一站先跳过 `GradeBag` / `RouteBag` / `ScanRhythm` 三个 class**，它们是随机节奏，第 6 站末尾再看。

---

### 第 4 站 · `runner.hpp` (33 行)

**只回答：一段计划，怎么变成"此时此刻应该是什么姿态"？**

这是全篇**最值得先读透**的 33 行，因为它同时教了你三件事：多态、时间注入、状态机。

```cpp
class Output {                        // 接口：谁能当"输出"
public:
    virtual ~Output() = default;
    virtual void write(Pose pose, bool report) = 0;   // = 0 表示"我不实现，子类必须实现"
};

class SegmentRun {                    // 一段的采样器
public:
    SegmentRun(Pose from, Segment leg, Micros start);
    struct Tick { Pose pose; bool report; bool done; Result result; };
    Tick tick(Micros now, bool pending);   // ← 时间从外面喂进来
private:
    Pose from_; Segment leg_; Micros start_; Micros brake_ = -1;
};
```

`tick()` 做四件事，按顺序：

1. `if (pending && brake_ < 0) brake_ = now;` —— 第一次看到"有新命令"，记下刹车时刻（只记一次）。
2. 算 `elapsed`：正常是 `now - start_`；一旦刹车，改成"刹到此刻已经走了多远"，用 `brake_elapsed()` 那条平滑曲线。
3. 用 `sample(from_, leg_, phase)` 算出这一拍的姿态，再 `constrain` 夹一次。
4. 返回 `Tick{姿态, 要不要打日志, 这段结束了没, 结果是完成还是被打断}`。

**注意它没有 `sleep`、没有 `vTaskDelay`、没有 `esp_timer_get_time()`、没有 `ledc_*`。** 它是个纯函数式的状态机：给时间，出姿态。`steps/04_polymorphism.cpp` 就是拿一个假的 `Recorder` 当 `Output`，在 PC 上把整段跑一遍。

**读完自测：** 如果我想在 PC 上记录每一拍的脉宽，要改哪里？→ 写一个新的 `Output` 子类，不动 `SegmentRun`。

---

### 第 5 站 · `input.hpp` + `input.cpp` (53 + 137 行)

**只回答：一个字节，最后变成了什么状态？**

三个类，互相独立，可以一个一个看：

| 类 | 管什么 | 一句话 |
|---|---|---|
| `Monitor` | **命令槽 + 三个设置** | 收到字节 → 写进 `pending_`（只存一个，后到覆盖）或改 `tempo_/hold_ms_/sweep_select_` |
| `Jog` | **点动的连发与节流** | 同一个方向键 150ms 内连按 → 不算新命令，只续租约；按住不放 → 每 20ms 走一小步 |
| `PowerKey` | **长按 3 秒开机 / 5 秒关机** | 先要求"松开确认"（`armed_`），再计时 5 秒 |

**这一站只需要看懂 `Monitor` 的 5 个方法**（`feed` / `take` / `take_control` / `pending` / `hold_idle`），`Jog` 和 `PowerKey` 扫一眼知道职责就行。

`Monitor` 的核心不变量（背下来）：

> **`pending_` 只能通过 `feed()` 写入、通过 `take()` 清空。** 别的任何地方都不许碰。

这条规则在 C 版里是"靠自觉"，C++ 里靠 `private` 让**编译器**替你检查。

**读完自测：** 按 `0` 之后是"保持不动"还是"继续自动扫描"？由谁决定？
→ 不是 `feed` 里的 `case '0'`，是 `take_control()` 里的 `holding_ = pending_ == Command::Center`。

---

### 第 6 站 · `motion.cpp` (209 行)

**只回答：一条动作的 N 段，是按什么顺序拼出来的？**

先只看这 5 个函数，**跳过所有 `Bag` / `Rhythm`**：

| 函数 | 行 | 干什么 |
|---|---|---|
| `plan_segment` | 81–85 | 从 A 到 B，走多久（取偏航、俯仰两个方向里较慢的那个，最少 400ms） |
| `PlanBuilder` | 19–43 | 临时助手：手上有 `cursor`（现在在哪）和 `action`（已攒的段），`add()` 一次就同时推进两者 |
| `recenter` | 87–92 | 回中：先降到 1880，再降到 1800，最后回正中 |
| `recover_level` | 94–98 | 只降高度，不回正中 |
| `prepare_lift` | 100–106 | 抬升前的准备：先降到平视，再挪到指定一侧 |

**`PlanBuilder` 为什么值得单独看：** C 版的 `add_leg(action_t *a, position_t *from, ...)` 要求调用者每次传一对指针（动作列表 + 当前游标），传错了就静默出错。`PlanBuilder` 把这两个"必须一起变化"的东西装进一个对象，谁都不会忘。

最后再回头看 `GradeBag` / `RouteBag` / `ScanRhythm`——它们只是"抽签袋"：保证每 4 次里有 1 慢 2 中 1 快、每 3 次里 1 直接 2 分层，而不是纯随机。**先不用看懂实现，知道它们是"有配额的随机"就够了。**

**读完自测：** 想把回中顺序改成"先回正中再降高度"，改哪个函数？→ `recenter` 和 `PlanBuilder::drop`，不是 `board_write_us`。

---

### 第 7 站 · `neck_app.cpp` (298 行) —— 最后读

**只回答：这些东西是按什么时间顺序被调用的？**

到这里你才发现，这个文件里**没有算法**，全是胶水。按这个顺序读：

```
app_main (290-298)          配板子、起串口、new 一个 NeckApp、run()
  └ run (268-286)           无限循环：待机 → 上电 → 建 Session → 死循环 step → 关机归位
      ├ wait_for_wake (79-102)   等长按 3 秒
      ├ boot_settle (104-112)    上电后 600ms 内允许按键丢弃
      ├ step (207-248)           ★ 单次分派：今天这一拍干什么
      └ park (250-266)           回中、等 1.5s、停 PWM、等松手
```

`step()` 是全篇的**决策中枢**，读它的时候按这个 if 顺序走（顺序本身就是优先级）：

```
1. 停机了？            → Shutdown
2. 读串口，喂 Monitor
3. 槽里是 Resume？      → 清 Jog，返回（继续自动）
4. 槽里是 Pose？        → 打印姿态，清槽，返回
5. 槽里是点动？         → Jog 走一步，写一次输出
6. 处于"手动保持"且没新命令？ → 只跑 Jog 心跳，10ms 后返回
7. 槽里有正式动作？     → 回中 / 恢复高度 / 手动动作 / 抬升
8. 什么都没有？         → auto_step：随机扫描一段，10% 概率抬升
```

**`Session` 是什么（25-33 行）：** 一次"从开机到关机"之间有效的所有状态。它每次 `run` 循环都重新 `Session s{}` 建一个，所以待机回来是干净的。这就是为什么你找不到"全局变量"——状态都在这个结构体里，作用域就是一次运行。

**读完自测：** 想在自动扫描的每一段结束后多停 100ms，改哪里？→ `play()` 的 `dwell`，不是 `step`。

---

## 第四部分：变量地图（读不懂某个名字时回来查这张表）

### 4.1 几何（`geometry.hpp`）

| 名字 | 类型 | 值 | 含义 |
|---|---|---|---|
| `yaw_center` | `int` | 1500 | 偏航正中（µs 脉宽） |
| `pitch_center` | `int` | 1800 | 俯仰最低/平视 |
| `pitch_middle` | `int` | 1880 | 中间层 |
| `pitch_top` | `int` | 1960 | 最高层 |
| `wide` | `int` | 160 | 平视时左右最大摆幅 |
| `raised` | `int` | 55 | 抬高后左右允许的窄摆幅 |
| `taper_top` | `int` | 1900 | 收窄起点：超过这个高度才开始收 |
| `update_ms` | `int` | 20 | 运动节拍（每 20ms 发一拍） |
| `Micros` | `int64_t` | — | 微秒时间戳的类型别名 |
| `Pose` | struct | — | `{yaw, pitch}`，两个脉宽值 |

### 4.2 输入状态（`input.hpp`）

| 名字 | 归谁 | 谁写 | 谁读 |
|---|---|---|---|
| `pending_` | `Monitor` | `feed()`（10 处）、`take()`（清空） | `pending()`、`take_control()`、`take()` |
| `tempo_` | `Monitor` | `feed()` 的 `s/m/f` | `tempo()` |
| `hold_ms_` | `Monitor` | `feed()` 的 `q/w/e` | `hold_ms()` |
| `sweep_select_` | `Monitor` | `feed()` 的 `5/6/7` | `sweep_select()` |
| `holding_` | `Monitor` | `request_manual()`、`take_control()` | `hold_idle()`、`case 'a'` |
| `direction_` / `lease_until_` / `next_step_` / `phase_` / `dirty_` | `Jog` | `receive()` / `tick()` | 自己 |
| `armed_` / `released_since_` / `pressed_since_` | `PowerKey` | `stop_requested()` | 自己 + `armed()` |

### 4.3 动作数据（`motion.hpp`）

| 名字 | 含义 | 一个具体例子 |
|---|---|---|
| `Segment::target` | 这一段走到哪 | `{1500, 1800}` |
| `Segment::duration_ms` | 走多久 | `2143` |
| `Action::count` | 现在有几段 | `3` |
| `Action::pause_after` | 第几段后停 150ms | `1` = 第一段后停 |
| `Action::raised_mask` | 位图，第 i 位 = 第 i 段是高位横扫 | `0b101` |
| `Action::name` | 日志里那个字符串 | `"manual_center"` |
| `Motif` | 扫描形状 | `Left` / `Right` / `Full` |
| `Tempo` | 速度档 + 也被借用来表示"扫视档" | `Slow` `Mid` `Fast` |
| `LiftStages` | 抬升的俯仰台阶序列 | `{1880, 1960, 1880, 1800}` |

### 4.4 运行期（`runner.hpp` / `neck_app.cpp`）

| 名字 | 归谁 | 含义 |
|---|---|---|
| `Result::Finished / Replaced / Shutdown` | 全局 | 一段/一条动作的三种结局：走完 / 被打断 / 要关机 |
| `Output` | 接口 | "能把姿态写到某处"的抽象；板上是 `BoardOutput`，测试里是 `Recorder` |
| `SegmentRun::brake_` | `SegmentRun` | 刹车开始的时刻，`-1` 表示还没刹 |
| `Tick` | `SegmentRun` | 一拍的产物：姿态 + 报不报日志 + 完没完 + 结果 |
| `Session` | `NeckApp::run` 的局部变量 | 一次运行的全部状态：`pose` `monitor` `jog` `flat` `upper` `ascent` `next_right` |

---

## 第五部分：一条完整调用链（按 0 键，从头到尾）

这是"打通接口和变量"最有效的一遍。左边是代码位置，右边是**此刻谁改了哪个变量**。

| 步 | 位置 | 发生了什么 | 被改的变量 |
|---|---|---|---|
| 1 | `neck_app.cpp:280` | 主循环调 `step(s)` | — |
| 2 | `neck_app.cpp:209` → `poll()` | `serial_.read()` 拿到 `'0'`，逐个 `monitor.feed()` | `Monitor::pending_ = Center` |
| 3 | `input.cpp:56` | `case '0'` 只写槽，**不动 `holding_`** | `pending_` |
| 4 | `neck_app.cpp:210` | `take_control()`：是 Center，通过筛选 | `pending_ = None`，`holding_ = true` |
| 5 | `neck_app.cpp:235` | `recenter(s.pose)` 生成 3 段 | 一个新的 `Action` 值（局部） |
| 6 | `motion.cpp:87-92` | `PlanBuilder` 依次 `drop` + `add` | `PlanBuilder::cursor`、`PlanBuilder::action` |
| 7 | `neck_app.cpp:139` `play()` | 逐段 `move()` | — |
| 8 | `neck_app.cpp:114-126` | 建 `SegmentRun(pose, leg, now())`，循环 tick | `SegmentRun::start_`、`brake_` |
| 9 | `runner.hpp:18-27` | 算 `elapsed` → `sample()` → `constrain()` | `Tick` 局部值 |
| 10 | `neck_app.cpp:121-122` | `pose = tick.pose`；`out_.write(pose, report)` | `Session::pose` |
| 11 | `neck_app.cpp:19-22` | `BoardOutput::write` → `constrain` → `board_write_us` | — |
| 12 | `board_io.c:61-72` | `duty()` 换算 → `ledc_set_duty` → 舵机真的动 | LEDC 硬件寄存器 |

**如果你能不看表把第 2→4 步和第 8→9 步重述一遍，这份代码的骨架你就已经拿到了。**

---

## 第六部分：读不懂时按"现象"查文件

| 现象 / 疑问 | 先去哪个文件 | 找什么 |
|---|---|---|
| 舵机抖、范围不对 | `geometry.cpp` | `constrain` / `yaw_room` |
| 按键没反应 | `input.cpp` | `feed` 里有没有这个 case |
| 按了键但动作立刻又变了 | `neck_app.cpp` | `step` 的 if 顺序（谁抢在谁前面） |
| 动作顺序不对 | `motion.cpp` | `PlanBuilder::drop` / 对应 `plan_*` |
| 动作太快/太慢 | `motion.cpp:81-85` | `plan_segment` 的最短时长和速度上限 |
| 打断时"咔"一下 | `runner.hpp:18-26` | `brake_elapsed` 的曲线 |
| 串口丢字符 | `input.cpp` 的 `Monitor` 单槽 | 后到覆盖先到（**设计如此**） |
| 待机回来设置没重置 | `neck_app.cpp:274` | `Session s{}` |
| 上电后能动但一动就重启 | `board_io.c:46-59` | 舵机供电时序 |

---

## 第七部分：配套的 6 个桌面实验（`steps/`）

这些文件**不用板子**就能编译运行，每个对应一站：

| 文件 | 对应第几站 | 验证什么 |
|---|---|---|
| `01_geometry.cpp` | 第 1 站 | `1700/1850 → 1580/1850` 的限幅 |
| `02_objects.cpp` | 第 5 站 | `Monitor` 两个实例互不干扰；`0a` 连发得到 Resume；Jog 的四次 step 与租约 |
| `03_motion.cpp` | 第 6 站 | 回中必须是 `1555/1880 → 1555/1800 → 1500/1800` |
| `04_polymorphism.cpp` | 第 4 站 | 用假 `Output` 记录每拍脉宽，不碰硬件 |
| `05_idf_smoke.cpp` | — | 只跑 IDF 初始化，不动舵机 |
| `06_threads.cpp` | — | 标准 C++ 的线程/队列（板上默认不用） |

**建议动作：** 读完第 5 站就去跑 `02_objects.cpp`，看着它打印 PASS，你对 `Monitor` 的理解会比读十遍代码更牢。

---

## 最后：一句话总结这份代码的设计

> **把"什么时候做"（`neck_app.cpp`）和"做什么"（`motion.cpp`）和"合法范围是什么"（`geometry.cpp`）和"硬件怎么响应"（`board_io.c`）彻底分开，让中间两层连时钟都看不见。**

看不懂某一行时，先问：**这行属于哪一层？** 如果它在规则层却在读时钟或写 PWM，那就是你记错了，不是代码错了。
