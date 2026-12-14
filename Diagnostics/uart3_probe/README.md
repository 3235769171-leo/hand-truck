# USART3 直连乱码排查

这是独立诊断程序，不加入车辆的 Keil 工程，不启动 FreeRTOS、屏幕或电机控制。
PD10 保持上电高电平。两份固件均使用 PLL 得到 168MHz 系统时钟、42MHz APB1，
USART3 为 PD8 TX / PD9 RX，115200、8N1、无流控。

在 PowerShell 运行 `Diagnostics/uart3_probe/build.ps1`，输出位于
`D:\Codex\build\uart3-direct-test`：

- `UART3_HSE_NO_RTOS.hex`：外部 8MHz 晶振，沿用车辆时钟参数。
- `UART3_HSI_NO_RTOS.hex`：内部 HSI 16MHz，经 PLL 得到相同总线频率。

依次烧录两份固件，烧录后复位运行；每份都将替换板上的车辆固件。
驱动器串口线保持断开，只接 PD8 → USB-TTL RX、板子 GND → USB-TTL GND。
USB-TTL TX 和 VCC 不接。电脑串口助手设 115200、8N1、无流控，关闭 HEX 显示。
两份程序都应每约 500ms 输出一行：

```text
UUUU UART3 123456789
```

若开启 HEX，完整一行应是：

```text
55 55 55 55 20 55 41 52 54 33 20 31 32 33 34 35 36 37 38 39 0D 0A
```

两份均正常：进一步定位原车辆工程配置和运行路径，不能单凭此断定 RTOS 有问题。
仅 HSI 正常：优先核实外部晶振的实际频率、起振和 PLL 时钟路径。
两份均乱码：继续核实波特率、共地、USB-TTL 转换器及 PD8 的实际电平和波形，
仍不能仅凭乱码判定芯片或晶振损坏。

示波器应在 PD8 看到 UART 空闲高电平，位宽约 8.68μs；开头的四个 U（0x55）便于测量。
软件计算的时钟频率不能代替实际测量。测试结束后重新烧录车辆固件。
