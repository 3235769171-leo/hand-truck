# Hand truck

基于 STM32F407VGTx、STM32 HAL 和 FreeRTOS 的控制板工程，使用 Keil 构建。

## 当前版本

WT61 PCTTL 接入 UART5，115200/8N1：WT61 TX → PD2（UART5 RX）、WT61 RX → PC12（UART5 TX），两端共地，供电按模块标注。原 UART5 的 `UART5 test: 456` 定时发送已替换为接收任务；USART1 继续接收鲁班猫数据。

小屏使用现有 ST7735 驱动，原按键计数区域改为 Roll/Pitch/Yaw（deg）、Gx/Gy/Gz（d/s，即°/s）、Ax/Ay/Az（g），保留电机状态、最近按键及鲁班猫显示。显示每100ms更新；未收到对应类型数据为 WAIT，超过1秒未更新为 TIMEOUT。WT61 应启用标准11字节主动输出：0x51 加速度、0x52 角速度、0x53 角度；本程序只接收，不修改传感器的保存参数。

实现依据[维特官方标准协议示例](https://github.com/WITMOTION/WitStandardProtocol_JY901)：11字节帧、前10字节累加取低8位校验、小端有符号16位数据，三个量程分别为±16g、±2000°/s、±180°。官方仓库提供 STM32 等平台示例、有66次提交及未关闭问题；网页未见明确许可证，未复制其源码。本项目采用独立的轻量接收解析，避免引入完整 SDK 的多协议和寄存器配置功能。

WT61 解析、显示换算/超时测试以及原电机任务和 Y42 回归通过。ARMCLANG 6.24 完整编译、链接和 HEX 导出通过，0错误、1条旧汇编器弃用警告；尚未烧录或实物验证。WT61 测试命令为 `python tests/run_wt61_tests.py`，执行前按下文设置 D 盘临时目录。

使用原生 FreeRTOS。按 K1，1 号舵机按梯形速度曲线转到 +12°（1588 μs）。按 K2，舵机平滑转到 −90°（841 μs）。两个位置都以 1500 μs 的逻辑零点为基准。

K3 控制底盘左移，K4 控制底盘右移。四轮同步加速至 80 RPM，从启动起 10 秒后同步减速到零。加速度档位为 10。按电机 1～4 的顺序，左移方向位为 `1011`，右移方向位为 `0100`。长按触发一次，底盘运行中的移动请求不排队。本次固件位于 `D:\Codex\build\servo-test-restored\HAND TRUCK\HAND TRUCK.hex`，待上车验证。

当前功能分支包含串口屏分批绘制修复与七段粗体显示优化：

电机6为 X42_V1.3（TTL、Emm 固件），软件路由为 USART2、地址 `02`，115200/8N1；用户已将电机本体地址设置为02。

- 上电后串口屏全白，等待数据。
- `321+123` 完整显示在屏幕上半部分。
- `321+123+456+654` 上半行显示 `321+123+`，下半行显示 `456+654`。
- 数字按字符分批绘制，每批等待处理时间，避免超长指令导致字符缺失。
- 数字采用七段粗体，实际笔画高度 84 像素，按 0.153 mm 像素间距换算为 12.852 mm。
- 大数字模式每行最多 8 字符，共两行；超过 16 字符仍沿用原有普通文字路径。
- 连续相同数据不清屏、不发送绘图指令；字符位置相同时，只重画变化字符。
- 行长度变化时，只清除并重画该行；清屏、外部绘图或部分绘制失败后，会重新恢复完整画面。

主机模拟等待对比：`321+123` 从 2970 ms 降至 1370 ms，双行示例从 5770 ms 降至 2870 ms；只将最后一位 `3` 改为 `4` 时为 200 ms。上述数值为同一测试环境下的协议等待预算，不包含真实串口传输开销，实际显示速度需烧录后确认。

![七段粗体的两行模拟画面](docs/seven-segment-preview.png)

## 工程与固件

- `Hand truck.ioc`：STM32CubeMX 配置。
- `MDK-ARM/HAND TRUCK.uvprojx`：Keil 工程。
- `Core/`：应用与板级代码。
- `Drivers/`、`Middlewares/`：STM32 驱动、CMSIS 和 FreeRTOS，保留各目录中的许可证文件。
- `firmware/HAND_TRUCK.hex`：2026-10-31 的显示测试固件，不包含本次 RTOS 与电机调整；使用当前功能应重新编译源码，或使用上述最新本机构建。
- `DISPLAY_REQUIREMENTS.md`：已记录的显示要求。
- `docs/superpowers/`：已确认设计、修改计划和验证记录。

## 构建与验证

用 Keil 打开 `MDK-ARM/HAND TRUCK.uvprojx`，构建 `Hand truck` 目标。本次使用 ARMCLANG V6.24 完整编译、链接及导出 HEX，0错误、1条旧汇编器弃用警告；电机任务与 Y42 主机回归测试通过，尚未上板验证。

安装 Python 和 GCC 后，在工程根目录执行主机回归测试：

```powershell
$env:TEMP = 'D:\Codex\build\rtos-resource-review'
New-Item -ItemType Directory -Force $env:TEMP | Out-Null
$env:TMP = $env:TEMP
$env:TMPDIR = $env:TEMP
$env:PYTHONDONTWRITEBYTECODE = '1'
python tests/run_jc014_tests.py
python tests/run_y42_tests.py
python tests/run_motor_task_tests.py
```

回归检查覆盖七段字形、实际字高、上下布局、指令长度、发送等待、重复数据、局部刷新、UART 错误恢复，以及电机回包的中断唤醒、超时与重试。主机测试不能代替烧录后的实物验证。

编译缓存、构建日志和本机调试配置不纳入版本控制。
