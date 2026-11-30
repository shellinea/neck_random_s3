# ESP32-S3 双舵机 C++ 手写板执行手册

这是一份**照着实际代码动手的手册**。新项目的入口是 `cpp_handwrite/main/neck_app.cpp`，不会编译或调用原来的 `main/neck_random.c`。原 C 代码只回答「原来该怎么动」；新代码从 `Pose` 开始，一层一层长出来。你不需要把原 C 文件复制过来改后缀，也不必背 C++ 语法。

**两份目录：** `cpp_handwrite` 是可运行参考答案；你自己在另一个目录手写。每关先写测试、看一次失败、只加本关最少的实现，运行通过后才看参考答案的差异。不要一开始把参考 `main` 整个复制过去。

## 00 从空目录写出第一个姿态对象

### 建目录和文件

1. 在普通 PowerShell 建你的练习工程（路径不在原仓库里）：
   ```powershell
   $lab = Join-Path $HOME 'neck_cpp_practice'
   New-Item -ItemType Directory -Force -Path "$lab\main","$lab\steps","$lab\build\host"
   code -n $lab
   ```
   若 `code` 不可用，打开 VS Code，点「文件 → 打开文件夹」选 `neck_cpp_practice`。
2. 右键 `steps` → 新建文件 → `00_first_pose.cpp`。手写：`#include <cstdio>`，一个有 `int yaw, pitch` 的 `struct Pose`，以及一个 `main()`。在 `main` 里先创建 `Pose current{1500,1800}`，再用当前值生成「右一步 +4」的新姿态，不修改 `current`。最后打印两个姿态。
3. 不从 F5 开始。打开 **x64 Native Tools Command Prompt**（不是 PowerShell），运行：
   ```cmd
   cd /d "%USERPROFILE%\neck_cpp_practice\build\host"
   cl /nologo /std:c++17 /EHsc /W4 ..\..\steps\00_first_pose.cpp /Fe:00.exe && 00.exe
   echo %ERRORLEVEL%
   ```

运行应看到当前 `1500,1800`、请求 `1504,1800`，退出为 `0`。参考文件：[00_first_pose.cpp](steps/00_first_pose.cpp)。练习：把 `requested` 改为 `const`，再尝试改它的成员，看编译器如何保护「已经计算好的目标值」。这一步还没有 ESP-IDF。

## 01 让姿态有边界 值类型和纯函数

### 从对照行为到 C++ 文件

1. 原 C 版仅对照 `constrain` 和 `yaw_room_for_pitch`；别把 GPIO、PWM 或宏一起搬。读完先写一句规则：**先夹俯仰，再用夹好的俯仰算可用偏航范围，最后夹偏航。**
2. 建 `main/geometry.hpp`。把 `Pose` 移到 `namespace neck`；分别提供两轴默认值，声明 `int yaw_room(int)` 和 `Pose constrain(Pose)`。先把设备级常量写成有意义的 `inline constexpr`，脉宽以 µs 为单位。
3. 建 `main/geometry.cpp`，先让 `constrain` 原样返回入参；手写或抄练习用例 [01_geometry.cpp](steps/01_geometry.cpp) 到你的 `steps`。这一版应该**编译成功但测试失败**；没有失败说明用例没测到限幅。
4. 分三小步写实现：用 `std::clamp` 夹俯仰到 `1800..1960`；算半宽 `max(55, 160*clamp(1900-pitch,0,100)/100)`；最后围绕 yaw 中心 `1500` 夹。实现 `operator==`，用于验收和下一关判断「姿态有没有变」。
   ```cmd
   cl /nologo /std:c++17 /EHsc /W4 /I..\..\main ..\..\steps\01_geometry.cpp ..\..\main\geometry.cpp /Fe:01.exe && 01.exe
   ```

**过关：** `1700,1800→1660,1800`，`1700,1850→1580,1850`，`1700,1880→1555,1880`，`1300,2000→1445,1960`；再夹一次不变。参考 [geometry.hpp](main/geometry.hpp) 和 [geometry.cpp](main/geometry.cpp)。思考：为什么这里适合函数而不是 `GeometryManager`？何时按值传、何时传引用？

## 02 加入持续状态 类与对象

### 02a 命令解析

1. 原 C 对照 `monitor_t`、`monitor_byte`、`take_monitor_control`。在纸上画一个 pending 槽，不是 FIFO。构造出两个对象 A、B 后，让 A 读 `5`，B 的状态不该变。
2. 建 `main/input.hpp`，写 `enum class Command`、`enum class Tempo`。给 `Monitor` 添私有成员：命令槽、保持模式、手动速度档、显式扫视档、保持时长。先只公开 `feed`、`pending() const`、`take`、`take_control`、`hold_idle() const`，配置用只读查询。明确初始值是 None、非保持、Mid、显式档 0、200 ms。
3. 建 `input.cpp`。先只实现 `0`、`a` 和 `take_control`：`0` 只请求 Center，消费时才置保持；`a` 在保持中或槽里正有 Center 才有效。手测一次输入 `0a`，之后只消费一次，得到 Resume，不会先回中。
4. 再实现 `1–4、l/r/b/u/i、p`，它们设保持并写命令槽。最后补 `5–7、s/m/f、q/w/e`，这些键更新配置而不覆盖动作请求，`feed` 只有对设置键返回真。重复同一设置仍报告；`hold_ms` 不是实际的 150 ms 外侧停顿。
5. 开始只跑 [02_objects.cpp](steps/02_objects.cpp) 的 Monitor 部分，等下面两类完成后再恢复其它用例。

### 02b 微调和按键门控

1. 写 `Jog`，让它持有方向、上次按键时刻、租约、下一步时间和是否需要报告，不持有当前姿态的第二份拷贝。`receive(Pose&, Command, now)` 单击动一步；`tick(Pose&, now)` 只在 110 ms 租约内按节拍续步。比较 C 的 `jog_step`：向上时不能偷偷用偏航换取俯仰空间。
2. 写 `PowerKey`，只收 `pressed` 和 `now`，不直接读 GPIO。未武装时连续松开 30 ms 才武装；武装后连续按 5 秒才请求停机；松开将此次长按计时清零。不要在构造和析构函数开关硬件。
3. 编译本关（工作目录仍是 `build\host`）：
   ```cmd
   cl /nologo /std:c++17 /EHsc /W4 /I..\..\main ..\..\steps\02_objects.cpp ..\..\main\geometry.cpp ..\..\main\input.cpp /Fe:02.exe && 02.exe
   ```
**过关：** 双实例互不影响；虚拟时钟 t=1000 µs 向右到 1504；t=21000 µs 复按并 tick 到 1506；t=41000 到 1508；t=131000 租约刚好到期，不再步进。按键测试必须卡住 29999/30000 µs 和 5 秒前后。参考 [input.hpp](main/input.hpp)、[input.cpp](main/input.cpp)。这里需要对象，因为多次调用之间必须记住状态；几何计算没有这个需要。

## 03 让小段组成动作 值对象与拷贝

1. 对照 C 版 `plan_segment`，先建 `motion.hpp/.cpp` 中的 `Segment`。只夹目标，按整数向上取整 `ceil(abs(差值)*1875/速度)`，取偏航/俯仰时长中较大值，且至少 400 ms。当前 C 的俯仰实际固定中档 `70`，不要把旧参数误接成真正变化的速度。
2. 添 `Action`：`std::array<Segment,9>`、有效长度、暂停位置、扫视位掩码和名字。先把「追加前夹目标、重合略过、追加后推进规划游标」写成一个内部 `PlanBuilder`，不要把这些责任散到每种动作中。暂停点是一基段号；掩码是零基位号。
3. **只写回中，再跑测试。** 高位 `1555/1960` 应走 `1555/1880 → 1555/1800 → 1500/1800`，三段 `2143/2143/590 ms`，中心回中返回空计划。写 `recover_level()` 时只落回平视，不强行回正。
4. 再添加平视半扫、贯穿扫、高位和档位。平视贯穿从中心先到 `1340` 后单段跨到 `1660`，不把中点变成单独的一段；高位全扫保持俯仰不变、范围 `1445..1555`。当前半扫有 150 ms 外侧暂停。分层抬头先只做 `lift_stages` 的四种数组（是否分层、是否落回平视）。
5. 最后写 `GradeBag`、`RouteBag`、`ScanRhythm`。先让测试传入固定的随机票，类不要依赖 ESP 随机函数。普通形状 16 次是 5/5/6；每四次档位是慢中中快的配额（顺序可变）。用一份副本抽签，执行成功才赋回原对象；如果动作取消，随机源已经读出的票不回滚。
   ```cmd
   cl /nologo /std:c++17 /EHsc /W4 /I..\..\main ..\..\steps\03_motion.cpp ..\..\main\geometry.cpp ..\..\main\input.cpp ..\..\main\motion.cpp /Fe:03.exe && 03.exe
   ```
参考 [motion.hpp](main/motion.hpp)、[motion.cpp](main/motion.cpp) 和 [03_motion.cpp](steps/03_motion.cpp)。你可以先留测试的一条黄金用例，逐项加回来，不必在一个提交里实现所有动作。

## 04 把计算与输出拆开 多态和假时钟

1. 加入 `sample` 的五次缓动和 `brake_elapsed`。不用硬件就能验证：50% 时 `1500→1555` 应为 1528；制动从启动后 0/80/160 ms 对应有效推进 0/65/80 ms。
2. 建 `runner.hpp` 写 `SegmentRun`：构造接收起点、目标段和开始时刻；`tick(now,pending)` 第一次出现 pending 时锁住刹车时刻，之后继续采样；给调用者返回本拍姿态、是否抵终点、是否退出以及退出原因。此类不调用睡眠、不读取串口、不直接写 PWM。
3. 在同一个头声明 `Output`：`virtual void write(Pose,bool) = 0;` 加虚析构。先写 `Recorder final : public Output`，实现 `write(...) override` 只记值。用 `Output&` 传入模拟函数，于是同一段算法可以接 Recorder 或接板驱动。**虚函数在这里是为了替换输出，不是为了让 5 个动作继承同一类。**
4. 跑 [04_polymorphism.cpp](steps/04_polymorphism.cpp)：在模拟时钟每次增加 20 ms。把上一关的编译命令中测试文件换成 `04_polymorphism.cpp`，输出名换成 `04.exe`。正常段 t=400 ms 到 `1510`；t=100 ms 收到替换命令则 t=260 ms 停在 `1504`。把派生类参数类型故意改错，看 `override` 如何阻止签名不符，再恢复。
5. 接实板之前，先解释谁拥有对象：控制任务拥有当前姿态；`SegmentRun` 只拥有这段轨迹参数；调用者拥有真正的 `Output` 实例，执行期间活着；`Output&` 并不接管销毁。参考 [runner.hpp](main/runner.hpp)。

## 05 从独立目录构建 ESP-IDF 工程

### 05a 先启动空应用 再接 C 板级驱动

1. 在你的项目根新建 `CMakeLists.txt` 和 `sdkconfig.defaults`，按参考 [CMakeLists.txt](CMakeLists.txt) 与 [sdkconfig.defaults](sdkconfig.defaults) 写。沿用 [05_idf_smoke.cpp](steps/05_idf_smoke.cpp) 的十来行作为你的 `main/neck_app.cpp` 起点：先写 `extern "C" void app_main()`，只用 `ESP_LOGI` 输出一次，不访问舵机。此时 `main/CMakeLists.txt` 只写 `idf_component_register(SRCS "neck_app.cpp" INCLUDE_DIRS ".")`。在第 5 小步的 IDF 终端运行一次 `idf.py -B build/solo build`；若以后选择烧录这一小步，预期为 `C++ app_main reached; actuators untouched`。
   参考工程也能直接构建这个起点：`idf.py -B build/smoke -D NECK_SMOKE_ONLY=ON build`。它只编译起步的 `app_main`，不带实际运动代码。
2. 新建 `board_io.h` 与 `board_io.c`。头文件以 `#ifdef __cplusplus` 包围 `extern "C"`，只跨边界传原生类型、普通缓冲区。按 [board_io.c](main/board_io.c) 的层次写：GPIO 和 FD 初始化 → 50 Hz / 14 bit PWM 初始化 → 写脉宽 → 停 PWM 再切供电。GPIO 13/14 两路舵机、12 实体键、11 舵机供电、21 MCU 保持；不替换校准值。先只注册驱动编译，不急着把 `board_start_pwm` 放入入口。
3. 现在实现真实 `BoardOutput`，转调 C 的 `board_write_us`，但在边界前再夹限。原 C 仅用于对照板级时序；生产 `SRCS` **不要指向原 `neck_random.c`**。候选目录不依赖原工程的 CMake。

### 05b 让控制器逐步长出行为

1. 最小版本：先实现 `SerialInput` 的默认路径（`start()` 空操作，`read()` 转调 `board_read_input`；看参考头文件的非线程分支）。`app_main` 中完成 `board_init`、构造串口和真实输出，先只做「启动 PWM → 初始中心 → 每 10 ms 轮询」，把 `p` 的日志打通；测试不接舵机也能观察日志。此时把 `geometry.cpp`、`input.cpp`、`motion.cpp` 和 `board_io.c` 加到 `SRCS`，通用依赖按参考 `REQUIRES driver esp_timer esp_hw_support` 补齐。确认台架安全前不烧录会自动动的版本。
2. 写 `NeckApp::move` 组合 `SegmentRun`、`Output` 与实际计时：每段取 `xTaskGetTickCount`，每拍 `vTaskDelayUntil`；实体关停在解析串口之前。写 `play` 按段执行，外侧暂停单独以 10 ms 检查指令。给 `0` 接回中，给 `1–4` 接 Jog，给 `l/r/b` 接计划；每接一条先编译再试下一条。
3. 加 `Session`：一次唤醒一次新对象，含姿态、Monitor、Jog、平视/高位节奏、升程袋。`step` 按优先级分派：关机、控制命令、姿态查询、Jog、保持、回中/恢复、手动、自动。再添加 `scan/lift/auto_step`，成功才提交抽签副本。`u/i` 按分层升到高位的规则运行，不借用自动节奏袋。
4. 最后接真实关机：通过 `PowerKey` 请求停止 → `park` 分层回中，停车时只丢弃串口字节 → 等 1.5 秒 → 停 PWM → 关 GPIO11 → 等实体键稳定松开 → 下次新长按 3 秒唤醒。冷启动不需要按 3 秒。完整对照 [neck_app.cpp](main/neck_app.cpp)；这个阶段继续保持一个控制任务。
5. 从自己的项目根，用 ESP-IDF PowerShell 构建。参考版同样可执行：
   ```powershell
   . 'D:\Espressif\frameworks\esp-idf-v5.3.2\export.ps1'
   idf.py -B build/solo -D NECK_THREADED_SERIAL=OFF build
   $LASTEXITCODE
   Get-Item .\build\solo\neck_cpp_handwrite.bin
   ```

若自己的 `project(...)` 名不同，末行改成你的镜像名。成功看退出 0 和本次镜像。**构建成功不是板测通过。** 检查实际 COM 口，确保供电接线和舵机活动范围；烧录/复位可能立即自动运行，安全条件不足就不烧录。可用 `idf.py -B build/solo -p COMx flash monitor`（换实际端口）。

| 板上测试 | 应观察的现象（本次未实测） |
|---|---|
| 首次上电 | `RUNNING`，中心 1500/1800，约 600 ms 后 `AUTO READY`、`SCAN`。 |
| 自动中发 `0`，完成后再发 `p` | 平滑接管和回中，`TEST READY`，随后 `POSE yaw=1500 pitch=1800 us`。 |
| 保持下单发 `2`，停后 `p`，再发 `a` | 一次右步到 `1504/1800`，随后 `AUTO RESUMED`。 |
| 释放后持续长按 5 秒 | 回中后有停机日志，再等约 1.5 秒停 PWM、关舵机供电；MCU 保持。 |
| 松开关机键，真待机后再长按 3 秒 | 重新启动，不能用尚未松开的上一轮按压唤醒。真待机中送少量 `p`/`0` 并先等排空，它们不该带到新会话。 |

## 06 多线程 写同一个有生产者和消费者的模型

### 06a Windows 先写线程生命周期

打开 [06_threads.cpp](steps/06_threads.cpp) 但先不要逐行照抄。自己先定义 `Channel` 的 `send/receive/close` 与 `queue/closed`；写出「空队列等待，关闭后不接新数据但先排空」的条件。加 `std::mutex` 保护队列和关闭位；`condition_variable::wait` 用谓词。生产者写 1..1000，消费者记录；主线程在两个 `join` 后才读结果。不要为等线程完成硬加 `sleep`。

```cmd
cl /nologo /std:c++17 /EHsc /W4 ..\..\steps\06_threads.cpp /Fe:06.exe && 06.exe
```

应有 1000 个严格有序编号，关闭后的提交失败，空队列关闭仍返回，退出 0。自己加一个容量为 3 的版本，想明白“队列满、发送者正在等，谁负责关闭后唤醒它”。Windows 的例子故意只演示退出与所有权，不等于板上的定时控制。

### 06b 把线程思想映射到 FreeRTOS 实码

1. 看 [serial_input.hpp](main/serial_input.hpp) 中默认路径：`SerialInput::read()` 直接在控制任务里调用 C 的 `board_read_input`。先在你自己的项目实现这个默认路径。
2. 再引入 `NECK_THREADED_SERIAL`：串口任务每约 5 ms 拉取字节和时间戳；控制任务非阻塞取队列，再让 Monitor 合并到其单槽。队列用可逐字节复制的 `Item`，不放带堆所有权的对象；示例容量 64，满了丢新，过期字节丢弃（阈值 100 ms）。这是**实验策略**，不声称和原单任务处理每个字符的时序完全相同。
3. 理解 `entry(void*)`：FreeRTOS 接收普通入口；它把 `this` 转回 `SerialInput*` 再调用成员。`SerialInput` 静态生命周期、不可复制，包含静态任务、栈和队列存储；本固件在复位前持续运行，没有等价于主机 `join` 的普通退出路径。不要把临时对象的地址传给永久任务。
4. 只有采集任务碰串口读；只有控制任务拥有 `pending`、当前姿态、PWM 与实体关停。所以板上不需要给舵机寄存器再套一把锁。不同任务绝不能各自更新一轴。按参考 [main/CMakeLists.txt](main/CMakeLists.txt) 加编译选项并构建：
   ```powershell
   idf.py -B build/threaded -D NECK_THREADED_SERIAL=ON build
   ```
5. 两种配置都先编译。真实板上用 05 表复验，并额外测连发、快速停手、按关停和待机丢弃；检查被丢字节是否影响预期、20 ms 控制节拍和栈余量。单任务验收没过前不要让实验版替换它。

## 快速核对参考板 不替代手写过程

在 **x64 Native Tools Command Prompt** 中打开参考工程，运行以下两项：

```cmd
cd /d D:\Desktop\XQ_project\neck_random_s3\cpp_handwrite
steps\BUILD_STEPS.cmd
python steps\compare_reference.py
```

第一条跑六个独立的主机练习；05 必须用 IDF。第二条只为对照，从原 C 提取纯函数，对同一组输入比较限幅、回中规划和刹车积分，不会把原 C 链进新固件。参考版的基线/运行结果详见 [VERIFICATION.txt](VERIFICATION.txt)。每关你还应记录一次「错误写法 → 看到什么 → 如何修复」；这比只跑最后的参考成品更能巩固 C++。正好卡在某个任务时，先把你的实现、编译命令和首条错误记下来，不用跳关。

