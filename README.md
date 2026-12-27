# 麦克纳姆轮小车 · Mecanum

两块 STM32 分别运行 FreeRTOS。视觉板从 MT9V034 采集 188 × 120 灰度图，识别黑线和前方矩形暗块，计算前进与转向指令。底盘板通过串口接收指令，驱动四轮并回传刹车状态、轮速和姿态。Wi-Fi 图传用于观察和标定，断网后循迹仍会运行。

> **上电后可能自动起步。** 默认固件允许驱动电机。H743 上电满 5 秒，底盘已确认刹车、链路正常且连续 3 个不同图像帧通过启动检查后，小车会自动起步。条件稍后满足也会启动。首次接线和静止标定时请断开电机动力电源。按键切页、进入标定页或关闭图传都不会停车。

| 工程 | 主控 | 代码入口 |
| --- | --- | --- |
| [视觉与循迹](mecanum_video/) | STM32H743VIT6 | [任务调度](mecanum_video/Core/Src/freertos.c) · [识别参数](mecanum_video/Application/Task/VISION/Inc/vision_config.h) · [运动参数](mecanum_video/Application/Task/CONTROL/Inc/video_control.h) · [CubeMX](mecanum_video/mecanum_video.ioc) |
| [底盘控制](mecanum_control/) | STM32G0B1RCT6 | [任务调度](mecanum_control/Core/Src/app_freertos.c) · [保护参数](mecanum_control/Application/Task/Control/Inc/control_config.h) · [CubeMX](mecanum_control/mecanum_control.ioc) |

## 预编译固件

| 目标 | Intel HEX |
| --- | --- |
| STM32G0B1RCT6 | [mecanum_control.hex](firmware/mecanum_control.hex) |
| STM32H743VIT6 | [mecanum_video.hex](firmware/mecanum_video.hex) |

两份 HEX 采用 Arm GNU GCC 13.3.1 的 Debug 配置，保留正常丢线制动。**已删除 Wi-Fi 名称、密码和电脑 IP，视觉板 HEX 未配置图传。** 未配置时图传初始化会报告 `config: invalid_argument` 并定期重试，视觉循迹和底盘控制仍可运行。

仓库只保留双板固件源码、构建依赖、CubeMX 配置、编译说明和 HEX。驱动及中间件按当前构建依赖裁剪。视觉板 DSP 库只保留用到的 6 个单精度矩阵模块，已移除调试信息。新增外设或改用其他工具链时可能需要补充相应文件。

## 编译固件

在 Windows 上安装 CMake 3.22 或更高版本、Ninja 和 Arm GNU Toolchain，将 `cmake`、`ninja`、`arm-none-eabi-gcc` 和 `arm-none-eabi-g++` 加入 `PATH`。仓库已包含 HAL、FreeRTOS 和所需的 CMSIS-DSP 文件，可以直接编译。

在仓库根目录打开 PowerShell。下面的命令把输出写到临时目录，避开仓库中带有原机器路径的 CMake 缓存。只调试一块板时，运行对应的两条命令即可。

```powershell
$out = Join-Path $env:TEMP "mecanum-build"

# 底盘控制板
cmake -S mecanum_control -B "$out/mecanum_control" -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build "$out/mecanum_control" --parallel

# 视觉板
cmake -S mecanum_video -B "$out/mecanum_video" -G Ninja -DCMAKE_BUILD_TYPE=Debug -DTRACK_LINE_LOSS_TEST=OFF
cmake --build "$out/mecanum_video" --parallel
```

产物分别为 `$out/mecanum_control/mecanum_control.elf` 和 `$out/mecanum_video/mecanum_video.elf`。下载固件前，请核对目标芯片与工程名。

普通视觉固件显式关闭丢线直行测试。若用 CLion 或已有构建目录，请核对 CMake 缓存中的 `TRACK_LINE_LOSS_TEST=OFF`。G0B1 的 `CONTROL_TEST_MODE` 在源码中默认为 `0`，允许驱动。该值改为 `1` 后，底盘始终刹车。视觉板的 `TRACK_LINE_LOSS_TEST=ON` 则允许已启动的小车在丢线时继续直行，仅用于架空测试。

## 首次联调

1. **先验证视觉板。** 用 H743 的 USART1（PB14 TX、PB15 RX，115200、8N1）查看每秒日志。`[CAPTURE] OK` 和 `[VISION] ID` 应持续增加。`[CONTROL] RX=1` 表示控制任务已读到视觉结果。只接视觉板时缺少底盘反馈，控制任务会等待链路就绪。
2. **再连接底盘。** 断电后按下表连接两板。板间使用 115200、8N1、无流控。先只给逻辑板供电，让相机看不到黑线。如已配置图传，CHASSIS 页应显示 `LINK OK / TX STOP / BRAKE`。
3. **检查自动启停。** 固定车身、架空四轮后再测试驱动。将直线置于画面中央，确认 `[LINE]` 中 `FOUND=1`、航向有效、`CONF≥0.70`。满足启动条件后，串口日志应出现 `STATE=RUN`，已配置图传时可看到 `TX RUN / ENABLED`。正常固件运行中丢线会请求刹车，短暂丢线和清障后均可能自动恢复。出现 `STATE=LOCKED` 时先记录 `WHY`，排除故障后复位 H743。

| H743 · USART2 | 方向 | G0B1 · USART1 |
| --- | :---: | --- |
| PA2 · TX | → | PC5 · RX |
| PA3 · RX | ← | PC4 · TX |
| GND | 共地 | GND |

H743 每 10 ms 尝试下发指令，自动循迹时 `VX=0`，用横偏 PID、航向 PD 和弯道前馈计算转向。G0B1 的通信和电机任务各以 5 ms 为周期，每 20 ms 检查是否有待发反馈。底盘上电先刹车，收到合法禁能帧后才允许使能。指令与图像更新分别受 100 ms 超时保护。

**当前驱动方式**　[分轮函数](mecanum_control/Application/Task/mecanum/Src/mecanum.c)读取编码器并计算轮速 PID，实际传给 [Motor_SetSpeed](mecanum_control/Hardware/Src/motor.c) 的是分轮目标值，PWM 仍为开环输出。运动指令尚未标定为实际车速。Xbox 手柄代码保留，当前任务只执行视觉串口控制。

G0B1 的 OLED 在 `IMU:` 后依次显示 ICM42688 和 IST8310 初始化状态。[姿态任务](mecanum_control/Application/Task/INS/Src/INS_Task.c)每 5 ms 更新一次。USART4 保留为标准输出，当前任务没有周期性 `INS:` 打印，偏航角和角速度可从底盘反馈帧读取。

## 配置可选图传

1. 电脑启动逐飞助手或自编 TCP 服务端，默认监听端口为 `8086`。H743 通过 SPI4 驱动 Wi-Fi 模块，主动连接电脑。
2. 在 [VIT_Test.c](mecanum_video/Application/Task/VIT/Src/VIT_Test.c) 同目录新建 `vit_wifi_local.h`，将下方三个空字符串分别填入 Wi-Fi 名称、密码和电脑局域网 IPv4 地址。该文件已被 `.gitignore` 排除。端口可在 `test_config` 修改。
3. 用新的构建目录编译视觉板，再烧录本地生成的固件。**本地编译的固件可能包含密码，请勿上传或替换仓库中已脱敏的 HEX。**
4. 两个按键保持松开再上电。默认 RESULT 页叠加识别结果。短按 BUTTON1（PE7）进入标定，短按 BUTTON2（PE8）从 RESULT 进入 CHASSIS。采集、识别、图传帧率分别看 `[CAPTURE]`、`[VISION]`、`[VIT]`。图传默认上限 15 FPS，初始化或发送失败后任务等待 2 秒再重试。

`vit_wifi_local.h` 的内容如下。

```c
#define VIT_WIFI_SSID     ""
#define VIT_WIFI_PASSWORD ""
#define VIT_TARGET_IP     ""
```

需要生成本地 HEX 时，从仓库根目录运行以下命令，输出保存在临时构建目录。

```powershell
arm-none-eabi-objcopy -O ihex "$out/mecanum_control/mecanum_control.elf" "$out/mecanum_control/mecanum_control.hex"
arm-none-eabi-objcopy -O ihex "$out/mecanum_video/mecanum_video.elf" "$out/mecanum_video/mecanum_video.hex"
```

### 电脑端如何读一帧

每帧由 8 字节帧头和一幅 8 位灰度图组成。默认分辨率为 **188 × 120**，共 **22,568 字节**，含帧头。

| 字节偏移 | 内容 | 默认值 |
| --- | --- | --- |
| 0–3 | 固定标识 | `AA 02 40 08` |
| 4–5 | 宽度，16 位小端序 | `BC 00` |
| 6–7 | 高度，16 位小端序 | `78 00` |
| 8 起 | 按行排列的灰度像素，每像素 1 字节 | 22,560 字节 |

TCP 接收时先凑齐 8 字节帧头，检查标识并解析宽高，再读满 `宽 × 高` 字节。一次 `recv()` 可能只返回半帧，也可能包含下一帧的数据，剩余字节应留给下一次解析。
