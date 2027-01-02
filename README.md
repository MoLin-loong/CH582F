# CH582F 休眠与 BLE 调试

运行 `build.cmd` 生成 `obj/CH582F_Sleep.hex`，用有线工具烧录到应用起始地址 `0x00000000`。构建使用沁恒 GCC 8，可通过环境变量 `WCH_TOOLCHAIN_BIN` 指定编译器的 `bin` 目录。`sdk` 中的驱动、启动代码和 BLE 协议栈来自 CH583EVT。

除调试服务与 OTA 服务外，固件还内置与参考提交 `c289661` 游戏端兼容的**游戏协议接口**（广播名仍为 `AI Reface`，配对/加密规则与固件其余部分一致）。

## 模块

- `modules/power` 构建为 `libpower.a`，封装 GPIO 中断、静止计时、Idle、Sleep 和唤醒原因。
- `modules/ble_debug` 构建为 `libble_debug.a`，封装广播、配对、绑定和调试通知，通过公开接口接收调试采样函数。
- `modules/status_led` 构建为 `libstatus_led.a`，封装 PB15 状态灯。广播时每 500 毫秒切换亮灭；链路建立但配对/加密未完成时继续闪烁，**配对完成（链路已加密）后才熄灭**，进入 Idle 或 Sleep 前熄灭。PB15 高电平点亮。
- `modules/board_sensors` 构建为 `libboard_sensors.a`，只负责模拟量采集：压力 1（PA8 / ADC 通道 12）、压力 2（PA9 / ADC 通道 13）和电池电压（PA4 / ADC 通道 0，1:1 分压），不碰 BLE 和 GPIO 中断。单次转换用 `SYS_DisableAllIrq`/`SYS_RecoverIrq`（U 模式安全的 CSR `0x800`）避让蓝牙射频 ADC 校准。
- `modules/game_protocol` 构建为 `libgame_protocol.a`，纯游戏协议编解码：解析 Control 命令字符串、打包 `game` ASCII 帧、格式化 `debug` ASCII 六元组和 11 字节 `Status` 帧。无 GATT/硬件依赖，可独立维护测试。
- `modules/game_service` 构建为 `libgame_service.a`，负责游戏 GATT 服务表、加密权限检查、游戏会话状态机与定时通知（TMOS reload task）。`game` 和 `debug` 共用 `board_sensors`、`imu` 采样，由 `game_protocol` 分别编码。
- `modules/imu` 构建为 `libimu.a`，封装 BMI220/BMI270 SPI0 驱动与 Madgwick 姿态解算，对外提供 `imu.h` C 接口。SPI0 使用 PA12（CS）、PA13（SCK）、PA14（MOSI）、PA15（MISO）。陀螺零偏存于 Data Flash 的 `0x5000` 和 `0x6000` 区。0.3.19 已在实板上验证 BMI270 采样、角度输出和静止校准。
- `modules/usb_debug` 在诊断构建中提供 USB CDC 串口，使用 PB10、PB11。USB 串口在进入 Sleep 前关闭，唤醒重启后重新枚举。
- `modules/ota` 构建为 `libota.a`，封装 OTA 服务、分块接收、Flash 校验和提交记录。`boot/installer.c` 在重启后从备用区安装应用。
- `app/main.c` 组装模块。`app/board_config.h` 管理板级引脚、传感器输入偏置和已确认空闲引脚的下拉配置。

## 上板行为

| 条件 | 行为 |
| --- | --- |
| PB12 为低 | 先停止广播（若已连接则主动断开），确认 BLE 空闲后进入 Shutdown，只接受 PB12 回高 |
| PB12 为高，未连接且 PB13 连续 20 秒无上升沿 | 停止广播并进入 Idle，PB13 上升沿恢复广播 |
| PB12 为高，BLE 已连接 | 保持连接，断开后重新开始 PB13 静止计时 |
| Idle 期间 PB12 变低 | 转入霍尔 Shutdown，屏蔽 PB13，等待 PB12 回高 |
| PB13 持续为高 | 只计上升沿，未连接时仍可在 20 秒后进入 Idle |

静止超时后进入浅层 Idle，保持 Flash 供电和中断使能。0.3.18 在检查引脚前设置 `SLEEPDEEP=0` 和 `WFITOWFE=1`，使每轮的单条 `wfi` 按 WFE 执行。GPIOB 中断通过 `__SEV()` 锁存事件，覆盖检查到等待之间的窗口。PB13 上升沿恢复广播并重新计时，PB12 拉低优先处理，其他中断处理完后继续等待。CH58x 的 `main` 在 U 模式运行，直接访问 `mstatus` 会触发非法指令异常。

PB12 拉低后，`BleDebug_PrepareForHall()` 关闭广播并主动断开已有连接。确认 BLE 空闲后，`Power_EnterHallShutdown()` 屏蔽 PB13 并将 PB12 改为上升沿。复查时若磁铁已移开，恢复 PB12 下降沿和 PB13 上升沿，主循环恢复广播并重新计时。若磁铁仍在，关闭输出并写入保留标记 `0xB2`。此后移开磁铁会触发复位，进入 `LowPower_Shutdown(0)` 前走软件复位，进入后走硬件唤醒复位。已保存的配对记录存于 Data Flash。

立创 EDA 的 BlowHero 工程「本体_1 → 外设」显示 PB12 由 DRV5032FBDBZR 推挽输出驱动。PB13 由 R3（10 kΩ）上拉到 VCC，S2（HX 0805-C2）闭合时接地，断开时产生上升沿。两脚均关闭内部上下拉，两路 USB 模拟功能和内部上拉均关闭。振动开关静止时可能闭合，此时 R3 的电流约为 VCC / 10 kΩ，3.3 V 时约 330 µA。测整板休眠电流时应同时记录 PB13 电平。

## 调试

所有板子都使用广播名 `AI Reface`。Just Works 配对由手机或电脑发起。手机可在 BLE 调试工具中读取调试特征或开启 Notify，系统会按需发起配对。首次配对会建立绑定，已绑定的设备重连时可用原密钥恢复加密。

完成加密后，读取服务 `6d93019c-0ada-477e-b41b-cd63efdd0001` 中的特征 `6d93019c-0ada-477e-b41b-cd63efdd0002`，或订阅通知每秒接收一组 ASCII 状态。默认 ATT MTU 下按行发送。手机调试工具的显示格式可选择 Text、ASCII 或 UTF-8。

```text
wake=motion hall=1
vib=0 idle_ms=1240
edges=3
pair=2 status=0
last_drop=19
```

- `wake` 为普通上电（`poweron`）、移开磁铁（`magnet`）或振动唤醒（`motion`）。
- `hall`、`vib` 分别为 PB12、PB13 当前电平。`idle_ms` 为当前休眠计时，`edges` 为本次开机以来的 PB13 上升沿计数。连接期间 `idle_ms` 保持为 `0`。
- `pair`、`status` 为沁恒配对状态和返回码，十进制 `255` 表示当前连接尚无配对事件。
- `last_drop` 为本次开机以来最近一次 BLE 断开的原因码，使用十进制，`0` 表示还没有断开记录。

主动读取调试特征 `...0002` 时，文本末尾附带电池诊断。`bat_mv` 是本次换算的电芯端毫伏数，`raw` 是未做偏移修正的平均 ADC 码，`pga_db` 为 `0` 或 `-6`。`sample` 为 `0` 未采样、`1` 有效、`2` ADC 超时、`3` ADC 饱和。无有效电压时 `bat_mv=-1`，从未成功时 `bat_last_mv=-1` 且 `age_ms=4294967295`。`bat_tick`、`ok`、`fail` 为开机累计的定时事件和采样计数，`last` 保留最近的采样失败类型。

`bat_link` 行记录连接句柄、加密状态、实际 CCCD、CCCD 写入、服务注册和定时器结果。`bat_tx` 记录成功交给蓝牙协议栈的次数及提交失败次数，`rc` 为最新提交结果，`last` 保留最近的提交失败码，`retry_timer_fail` 为无法启动短延时重试的次数。结果码以十六进制显示，`00` 为成功，`ff` 为尚未执行。若采样和提交计数都持续增长，到客户端核对通知回调、过滤和界面更新。

可用独立的 `CH582F_Sleep.hex` 检查断开后静置 20 秒能否熄灯。若仍持续广播，连接后查看上升沿计数，计数连续增加说明 PB13 有重复触发。结束 Idle 并恢复广播后，调试信息显示 `wake=motion`。

## 游戏端蓝牙协议

游戏命令沿用 `c289661` 的协议。**自 0.3.40 起，`game` / `gameN` 的回帧由小端 `int16` 二进制改为与 `debug` 同风格的 ASCII 文本**（压力整数 mN、角度整数度，正数不带符号），便于直接用串口/终端类工具观察。自 0.3.20 起，`debug` 按《BlowHero 固件文档》第 3.3 节输出姿态和零偏。霍尔、振动和休眠状态仍可通过独立的调试服务查看。

### GATT 服务与安全

广播名与 GATT 设备名均为 `AI Reface`。配对由中心设备发起（Just Works，开启绑定），**游戏和电量特征的值、订阅 CCCD 均要求已加密的链路**（`GATT_PERMIT_ENCRYPT_*`），未加密连接访问会被拒绝。

| 服务或特征 | UUID | 属性 / 权限 |
| --- | --- | --- |
| 游戏服务 | `7d1a0001-8f2b-4d31-9a62-4f1d96324000` | 主服务 |
| Input Data | `7d1a0002-8f2b-4d31-9a62-4f1d96324000` | Notify（需配对加密订阅） |
| Control | `7d1a0003-8f2b-4d31-9a62-4f1d96324000` | Write With Response（需配对加密） |
| Status | `7d1a0004-8f2b-4d31-9a62-4f1d96324000` | Read / Notify（需配对加密） |
| Battery Service / Battery Level | `0x180F` / `0x2A19` | Read / Notify，单字节 0–100%，约每秒通知 |
| 调试服务 | `6d93019c-0ada-477e-b41b-cd63efdd0001`（状态 `...0002`） | ASCII 状态，主动读取时附带电池诊断 |
| 原 OTA 服务（保留） | `6d93019c-0ada-477e-b41b-cd63efdc0001` | 原 OTA 协议，不变 |

### 客户端发送命令（写 Control）

小写、定长 ASCII，末尾不带空格、CR、LF 或 NUL。非法命令统一返回 ATT 错误 `0x13`（Value Not Allowed）。固件构建的 BLE 缓冲区支持 MTU 247（默认 `BLE_BUFF_MAX_LEN=251`）。

| 命令 | 含义 | Input Data 回发内容 | 尝试周期 |
| --- | --- | --- | --- |
| `game` / `game1` | 仅压力 1（掩码 bit0） | ASCII `(P1)`，如 `(2847)`，无换行 | 10 ms |
| `gameN`（`N` 为 1–15 十进制掩码） | bit0 压力 1 (mN)、bit1 压力 2 (mN)、bit2 Pitch (°)、bit3 Roll (°) | ASCII `(字段,字段,…)`：入选字段按 bit0→bit3 顺序，逗号分隔、括号包裹；压力为整数 mN，角度为整数度（四舍五入，负数带 `-`，正数不加符号），如 `game3` → `(2847,2653)`、`game12` → `(12,-6)`、`game15` → `(2847,2653,12,-6)`；无帧头/序号/换行 | 10 ms |
| `debug` | 调试文本流 | ASCII `(Pitch,Roll,压力1,压力2,电池电压,陀螺仪X轴零偏)`，如 `(+12.34,-5.67,2847,2653,3.30,+0.015)`，无换行 | 12 ms（实际 19 tick ≈ 84 帧/秒） |
| `std` | 停止数据流并校准陀螺零偏（静置约 1 秒） | 无数据帧；结果看 Status 的 `last_error` | — |
| `exit` | 停止数据流（回到空闲） | 停发 Input Data，Status 仍按订阅周期发送 | — |
| `ver` | 查询当前固件版本号（不改变当前推流/校准状态） | 一条版本号 ASCII 通知，如 `0.3.34`（无引号/换行/NUL），需已订阅 Input Data（未订阅时先挂起，订阅后补发一次） | 仅回 1 次 |

- 查看姿态文本时，先协商 MTU（建议 247）并订阅 Input Data，再向 Control 写入 `debug`。每次通知发送一整个六元组，MTU 装不下时丢弃整帧。前两项与 `game12` 同源，单位为度，带正负号并保留两位小数。压力字段与 `game3` 同源，均以毫牛（mN）为单位，电压单位为 V，末项为姿态坐标系 X 轴零偏（°/s，芯片 Z 轴零偏取反），未校准时为 `+0.000`。
- 混合压力和角度的 `gameN` 保持原字段位置。IMU 启动、超时或不可用期间，继续发真实压力，Pitch `91`、Roll `181` 表示无有效姿态。例如 `game15` 回 `(2847,2653,91,181)`。客户端照常使用压力并忽略越界角度。纯角度模式在没有有效姿态时暂停发帧。`debug` 用 `+91.00`、`+181.00` 表示无姿态，`-1.00` 表示本次电压采样无效或尚未采样。
- `game` 与 `game1` 均只发 P1，不启动 IMU。P1 使用 `round(172 × (4095 − x) / x)`，P2 使用 `round(318 × (4095 − x) / x)`。两路公式直接输出毫牛（mN），无需再乘换算系数。各自的 ADC 平均码为 x，输出范围 0–32767 mN，x 为 0 时取上限。采样失败时跳过整帧。
- 0.3.33 的 `game` 定时周期为 10 ms（16 tick，目标 100 帧/秒）。`debug` 配置为 12 ms（19 tick，实际 11.875 ms，约 84 帧/秒）。两种模式在当前连接间隔未知或大于 20 ms 时请求 12.5–20 ms。手机或电脑决定实际间隔。推流期间 Status 通知间隔至少 200 ms，仍可随时读取。Status 内的周期字段指 Input Data。定时触发、成功入队和客户端收到是三个独立计数。
- `game12` 只发 Pitch、Roll，格式为 `(12,-6)`，直接是整数度（四舍五入，负数带 `-`，正数不加符号），无需再除以 100。沿用原版坐标，加速度映射为 (+Z, −X, +Y)，陀螺仪扣除芯片零偏后映射为 (−Z, +X, −Y)，抬头为正。启动和采样中断超过 100 ms 后，用首个加速度模长在 0.75–1.25 g 的样本初始化倾角。上电或切换模式时放稳设备有利于首帧准确。`std` 校准陀螺零偏，倾角以重力方向为基准。
- `last_error` 值为 `0` 正常或校准进行中、`-11` 校准期间检测到移动、`-5` 零偏写入 Flash 失败、`-19` IMU 初始化或校准失败、`-61` 当前没有有效姿态（例如预热或采样过期）。
- 切换模式建议先发 `exit` 并稍等排空，再发下一条命令：BLE 写入响应不代表客户端通知队列已清空，仍可能先收到几条上一模式已入队的通知。

### Status 字节布局（共 11 字节，多字节小端）

| 偏移 | 类型 | 内容 |
| --- | --- | --- |
| 0 | uint8 | 流运行标志（`stream_mode != idle`） |
| 1 | uint8 | Input Data 通知已订阅标志 |
| 2–3 | uint16 LE | 配置的发送周期 ms（`game`=10，`debug`=12，空闲=50） |
| 4–5 | int16 LE | `last_error` |
| 6 | uint8 | 连接指示（已连接为 1，未连接为 0） |
| 7–10 | uint32 LE | 开机以来毫秒数 |

### 与低功耗 / OTA 的协同

- 游戏推流依赖 BLE 连接；连接期间 `main.c` 按原逻辑保持静止休眠抑制。断开连接或霍尔待休眠时自动停止游戏流和 IMU 采样并清理 CCCD。
- 霍尔磁铁靠近（`Power_IsHallPending()`）时，先 `GameService_Stop()` 再 `BleDebug_PrepareForHall()` 断连停播，随后进入原有 `LowPower_Shutdown`。
- OTA 进行中（`Ota_IsBusy()`）拒绝新的 Control 命令并暂停推流，保证升级带宽。
- **外设按命令按需启动（0.3.37 起，省电）**：
  - ADC 不常开。`BoardSensors_Init()` 做一次零偏校准，压力或电池采样按需上电，读完断电。
  - `2A19` 订阅成功或进入 `debug` 时立即安排首样，随后按约 1 秒采样。订阅期间同值也上报。协议栈暂忙（包含实测 `blePending` `0x16`）或缓冲区不足时，以 30 ms 间隔最多重试八次，累计等待约 240 ms。ADC 失败时保留最近有效读数并跳过本次电量通知。`2A19` 读取返回最近一次有效百分比，首次成功采样前返回 ATT `0x0E`。取消订阅且退出 `debug` 后，定时事件不再触发电池 ADC。
  - BMI270 只在 `gameN` 掩码包含 Pitch/Roll（bit2/bit3）或执行 `std` 校准时启动；`exit`、校准结束、断连、霍尔待休眠都会 `Imu_Stop()`，现在停止时无论处于初始化哪一步都会写 `PWR_CTRL=0` 让传感器进入 suspend，并关闭 SPI0 模块（`R8_SPI0_CTRL_MOD = RB_SPI_ALL_CLEAR`，CS 拉高）。
  - 压力只按 `gameN` 选中的字段读取；未选中的通道不触发 ADC 转换。

### 协议自测与绑定排障

电脑在 Windows 蓝牙中与 `AI Reface` 配对后，可运行自动化验收脚本（覆盖服务发现、非法命令 `0x13`、`game` 各掩码 ASCII 帧、`debug` 文本、Status、电量读写订阅和 `exit`）：

```powershell
python tools/test_game_ble.py <蓝牙地址>
```

已安装 IMU 的板子可运行 `python tools/test_game_ble.py --require-imu <蓝牙地址>`。保持设备静止，脚本会检查 `game5`、`game15`、`game12` 的实际回帧和角度范围，并在 `std` 后读取校准结果。校准成功会写入零偏。

单独测速可运行 `python tools/test_game_ble.py --game-fps <蓝牙地址>` 或 `python tools/test_game_ble.py --debug-fps <蓝牙地址>`。脚本预热 2 秒，分别以单订阅 Input Data、双订阅 Input Data 和 Status 各采集 10 秒。两段均要求至少 80 帧/秒、帧格式及配置周期正确、无设备错误，并检查 Status 限频。结束时发送 `exit`，不执行校准。

安装本机 GCC 后，可在项目根目录运行以下离线测试。它使用 SDK 的 BLE 声明和模拟传感器、连接、时钟及发送队列，不连接实板。

```powershell
New-Item -ItemType Directory -Force build | Out-Null
gcc -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter -DWITH_OTA -DWITH_USB_DEBUG -Itests/host -Isdk/BLE/LIB -Imodules/ble_debug -Imodules/game_protocol -Imodules/game_service -Imodules/imu -Imodules/board_sensors -Imodules/ota tests/host/game_service_test.c modules/game_protocol/game_protocol.c -o build/game_service_test.exe
.\build\game_service_test.exe
python tools/test_ota_flash.py
```

若遇到扫描能看到广播、但连接后反复在约 200 ms 内断开并报 `GATT services: Unreachable`，通常是多次硬复位后 Windows 缓存的绑定密钥与板子 SNV 不一致。在 Windows 蓝牙设备列表里删除/取消配对 `AI Reface` 后重新连接配对即可恢复。

### USB 休眠诊断

推流时 USB 诊断版每秒输出类似 `game ci12 m247 t1000 q998 d2 a42 p0 e16` 的统计，文本流前缀为 `dbg`。连接间隔为 `ci × 1.25 ms`，`m` 为 MTU。自本次命令起，`t` 为已订阅后的发送机会，`q` 为协议栈接受帧数，`d` 为帧提交失败数，`a` 为姿态不可用次数，`p` 为压力采样失败次数，`e` 为游戏帧最近一次提交失败的十六进制返回码。

USB 诊断版在 IMU 工作时轮流输出 `imu` 原始值和 `imus` 采样统计。`imu 24 01 358 763,3991,577 -1,-1,-1` 依次为十六进制芯片 ID 和内部状态、累计采样数、三轴加速度和陀螺仪原始值。加速度除以 4096 得到 g，角速度乘以 2000/32768 得到 °/s。`imus` 中 `s` 为状态机阶段（`8` 就绪、`9` 失败），`n` 为累计成功采样数，`miss` 为未取得数据的轮询次数，`spi` 为 SPI 字节超时次数。

`link` 行的 `r`、`k` 和 `d` 为十六进制复位原因、保留标记和断开原因。`tm` 为本连接内相邻两次 TMOS 调用起点的最大间隔，`im` 为单次 IMU 处理的最大耗时，单位均为微秒。`a` 为最新 IMU 样本年龄，单位为毫秒，`4294967295` 表示无样本。`bat` 行显示本次电压、ADC 原码、增益、采样状态、CCCD、成功入队数和最后一次通知结果。

排查 `game15` 时，USB 诊断版可在同一连接上依次测 `game3`、`diagimu`、`diagtx`、`game15`，切换前发送 `exit` 并等待约 500 ms。`diagimu` 运行采样、融合和角度计算，发两路压力。`diagtx` 关闭 IMU，发两路压力及固定调试角度 `-5,-1`。这两个命令只在 USB 诊断版提供，均不写校准数据。需要区分供电跌落与链路问题时，同步记录电芯端和主板供电轨波形。

运行 `build.cmd -OTA -UsbDebug` 后，用 `python tools\ota_flash.py` 上传该诊断包。Windows 将设备识别为 CDC 串口（VID `1A86`、PID `8040`），USB 序列号是板子的完整蓝牙地址。串口每 250 ms 输出一行 ASCII（进入 Idle 等待循环后串口暂停输出且 USB 不断开，唤醒后恢复）。格式示例：`w0 r1 k00 h1 v0 e0 ms20000 b0 i0 c0 d0 s0`。

- `w` 唤醒原因，`r` 芯片复位原因（`1` 为 RPOR/HardFault 复位，`2` 为看门狗，`5` 即 `RST_FLAG_GPWSM` 为 Shutdown 下电唤醒硬件全局复位），`k` 启动时的十六进制保留标记。注意霍尔 Shutdown 唤醒走硬件全局复位，可能清掉 `R8_GLOB_RESET_KEEP` 保留标记，因此霍尔唤醒重启的典型特征行是 `r5`（如 `w0 r5 k00 ... b1`，灯自动恢复慢闪、USB 自动重新枚举）。
- `h`、`v` 霍尔和振动电平，`e` 振动上升沿计数，`ms` 静止毫秒数。
- `b` 蓝牙状态（`0` 空闲、`1` 广播、`2` 连接），`i` 本次是否已进入静止 Idle（唤醒返回主循环重新计时后清 `0`）。
- `c` 累计从 Idle 等待返回的次数，包含其他中断。`d` 是最近一次等待的毫秒数，按 64 位中间值换算，适用于单次等待短于一个 RTC 计数周期的情况。`s` 是等待小于 5 ms 的累计次数。
- 若发生过 HardFault，重启后前 5 秒额外输出 `F mc=<mcause> pc=<mepc> tv=<mtval> k=<保留标记>` 行。

USB 在 Idle 期间保持启用，USB 中断处理后继续等待，串口输出和广播仍暂停。测待机电流请使用默认构建。

构建时可加 `-MotionSleep` 或 `-MotionHalt` 做深度低功耗对照，PB13 静止超时走对应模式。深度模式会在入口关闭 USB，唤醒复位后再枚举。

`build.cmd -OTA -MotionStopOnly` 用于隔离低功耗入口。静止超时后停止 BLE 广播，在 USB 短暂断开再接回的过程中保持 CPU 运行。串口收到单字节 `a` 时恢复广播并重新计时，便于从电脑继续 OTA。

## 空中升级

日常开发双击桌面「AI Reface 一键蓝牙升级」或项目内的 [一键蓝牙升级.cmd](一键蓝牙升级.cmd)。请保留此入口。它会编译当前源码的 OTA + USB 诊断版，编译结束时轻晃板子，断开手机调试连接。根据列表中的蓝牙地址输入目标编号并回车，直接回车取消。升级结束后窗口保留结果。需要测待机电流时使用下方的普通版 `ota.cmd`。

1. 首装运行 `build.cmd -OTA`，擦除旧 Code Flash 后，将 `obj/CH582F_OTA_FirstFlash.bin` 有线烧录到 `0x0000` 并做烧录校验。BIN 包含位于 `0x0000` 的启动入口和安装器，以及位于 `0x4000` 的应用。备用区从 `0x38000` 开始，每个应用槽 208 KiB。正常上电从启动入口直接进入应用，存在已提交且尚未安装的镜像时才进入安装器。烧录后移开磁铁并给板子重新上电，看到状态灯闪烁后即可运行 OTA 工具。
2. 在 Windows 的蓝牙设备列表中配对 `AI Reface`。多块板同时在场时，可以只唤醒待配对的板子。电脑端使用 Python 3.11 或以上和 `bleak`。若本机缺少依赖，运行 `python -m pip install bleak`。
3. 双击 `ota.cmd`。它构建当前 OTA 包，列出广播中的 `AI Reface`，未配对设备会标明并尝试配对。列表按蓝牙地址区分同名设备，选择编号后开始升级。`ota.cmd --scan-only` 仅列出已配对且正在广播的设备并显示广播中的固件版本，`ota.cmd --probe` 检查连接和 GATT 读取，`ota.cmd --check-only` 只验证打包流程。

PowerShell 入口 `./ota.ps1` 默认按地址排序自动升级列表第一台，可能包含未配对设备。多板环境请使用 `./ota.ps1 -Select` 手选编号。连接失败时工具可能解除目标的旧 Windows 配对并重新配对。等待广播超时只尝试唤醒，开始上传后不会自动重放升级命令。

传输请求 ATT MTU 247、尽可能使用 LE 2M 和较短连接间隔。电脑按实际协商结果发送，每次最多 240 字节固件数据，使用无响应写入，在每个 4 KiB 窗口末读取已接收和已经写入 Flash 的偏移。窗口内缺失数据从板子报告的偏移补发。吞吐按持久写入的固件字节除以本阶段耗时计算，目标为 10 KiB/s。程序单独打印 CRC 验证时间，以及重启后核对安装结果的总耗时。

调试特征、通知订阅和 OTA 写入需要已加密的 BLE 连接。OTA 状态可直接读取，用于确认链路和升级结果。CRC‑32 检测传输和 Flash 数据损坏。写入安装标志前，板子从备用区重新算 CRC；重启后，安装器再次验证备用区，复制并验证应用区。若复制时掉电，下次开机仍能从备用区重新安装。启动安装前的断开可重新运行升级。OTA 忙时暂停 PB13 的静止计时，PB12 磁铁信号继续优先。
