# AI 使用记录

> 规范见《任务书》附件三。评审以 `git log --grep="^AI:"` 逐条对照本文件。
> 规则：**没记录 = 不计分；记录与实际不符 = 违规；解释不清 = 该部分不计分。**

## 一、使用的工具

| 工具 | 版本/模型 | 使用时段 |
|---|---|---|
| DeepSeek（对话式，含文件访问） | DeepSeek 系列模型；会话内可直接读写仓库文件 | 2026-11-19 ~ 2026-12-03 |
| STM32CubeMX 内置生成器 | 6.18.0（非 LLM，仅代码生成器） | 2026-11-20 |

## 二、使用记录

| 日期 | 文件 / 模块 | 用途 | 是否采用 | 验证方式 | commit |
|---|---|---|---|---|---|
| 11-19 | `README.md`、`AI.MD`、`COST.md`、`docs/设计说明.md`、`docs/安全检查表.md`、`.gitignore`、`.gitattributes` | 生成仓库骨架与文档模板 | 采用（按实物改写） | 对照任务书 5.1 / 5.3 / 附件三逐条核对栏目是否齐全 | `7b2bf51` |
| 11-20 | `Core/Src/main.c`（`USER CODE` 区） | 生成 TIM3 输入捕获回调、`_write` 重定向、四路 PWM 启动与安全初值 | 采用（改端口与阈值） | 串口打印 CCR 1000/3000/5000 对应 500/1500/2500µs，偏差 ≤2µs；拔掉 PA0–PA6 跳线后读数归零，接回恢复 | `e73307f` |
| 11-20 | `.vscode/tasks.json`、`.vscode/launch.json` | 任务改为绝对路径调用 cmake、任务内重定向 TMP/TEMP、调试器改 CMSIS-DAP | 采用 | `Ctrl+Shift+B` 构建通过；OpenOCD 输出 `Programming Finished` + `Verified OK` | `945589b` |
| 11-20 | `bsp/bsp_pwm_measure.c/.h`、`Core/Src/main.c`、`CMakeLists.txt` | 把捕获回调抽成独立 bsp 模块、main 精简为三处调用、注册源文件与 include | 采用（宏默认 1，交付前可置 0） | 宏=1 构建通过且 `arm-none-eabi-nm` 可见 `T BSP_PwmMeasure_Init/Poll`；宏=0 时符号消失、Flash 由 43276B 降到 37576B | `3e32dde` |
| 11-20 | CubeMX 配置（TIM2 50Hz / TIM3 捕获 / I2C 400kHz / USB CDC） | 仅提供配置步骤与参数建议，未生成代码 | 采用（由本人在 CubeMX 内操作） | 逐项核对 `tim.c`（PSC=35, ARR=39999）、`i2c.c`（400000）、`usbd_desc.c`（VID 0x483 / PID 0x5740） | `700446a`、`6668588` |
| 11-23 | `bsp/bsp_pwm.c`、`Core/Src/main.c`、`CMakeLists.txt`、`application/arm_motion.h` | 新增 `pulse_safe` 每关节安全位与反算逻辑、串口标定控制台（CALIB_MODE）、注册 `arm_motion.c` 并链接 libm | 采用（标定数值为本人实测，AI 只改结构与命令分发） | 编译通过（FLASH 46452B）；上电四轴停在 1500/1980/2000/1495µs，不再顶机械极限；控制台 `o` 键超限时脉宽被钳到 `pulse_max` | `6fdc3c0` |
| 11-30 | `components/devices/mpu6050.c/.h`、`application/arm_imu.c/.h`、`bsp/bsp_pwm.c/.h`、`Core/Src/main.c` | 移植 MPU6050 驱动（HAL 版、只校陀螺零偏、总线恢复、互补滤波）；新增 `arm_imu` 应用层（初始化重试、I²C 扫描、连续失败 1s 判故障并自愈）；新增 `BSP_Pwm_GetAngleDeg` | 采用 | 串口 1Hz 打印 `tgt/imu/err`；拔 SDA 后 1s 内 `st` 应出现 bit2+bit4（0x14），重插后自动回 `0x00` | `1a18db7` |
| 11-30 | `bsp/bsp_usb_cdc.c/.h`、`protocol/protocol.c/.h`、`USB_DEVICE/App/usbd_cdc_if.c`、`Core/Src/main.c` | CDC 环形缓冲、帧解析状态机（A5/type/len/payload/CRC8）、0x10 上报组帧、0x20/0x21/0x22/0x23/0x24 分发 | 采用 | 发 `A5 20 0B 84 03 78 05 B0 04 2C 01 20 03 01 0C`，机械臂 800ms 到位且期间 `st=0x08`；ArmHost 能收到 0x10 | `b7ca24e` |
| 12-01 | `USB_DEVICE/App/usbd_cdc_if.c`、`bsp/bsp_usb_cdc.c` | 在 `CDC_Receive_FS` 补接收钩子；发送前检查 `dev_state`/`pClassData`；`TxState` 卡住 100ms 强制复位 | 采用 | 修复前 `dbg rx=0`、busy 持续增长；修复后 rx 每秒 +5（心跳帧 5 字节）、tx 20/s，busy 不再增长 | `7c1712f` |
| 12-01 | `bsp/bsp_pwm.c/.h` | 新增 `BSP_Pwm_ClampAngle10`（只判断、不改输出），供上层在规划前钳位 | 采用 | 编译通过并被 `protocol` 调用；发超限角度时 `lim=1`、目标被钳到软限位 | `cce4846` |
| 12-01 | `protocol/protocol.c/.h` | 发送改静态双缓冲、0x23 心跳纳入 3s 超时、0x20 目标帧去重、规划前钳位、profile 0/1 分支 | 采用 | 上位机 1Hz 心跳可回显且不再报警；20Hz 连发同一目标不再反复重启运动 | `fecf7b5` |
| 12-01 | `application/arm_imu.c/.h`、`application/arm_motion.c/.h` | IMU 安装偏移常量化（−17.4°）；补 `ArmMotion_Abort` 声明；删除无调用者的 `ArmImu_IsOk`/`Recalibrate`/`ArmMotion_IsRunning` | 采用 | 零位 `tgt=0.0` 时 `imu`/`err` 收敛到 ±0.3° 内 | `db98adf` |
| 12-01 | `Core/Src/main.c` | PA4 外接状态灯 1Hz 闪烁、按键 PB0 翻转、1Hz 行增加 `lim`、新增 `dbg` 计数行 | 采用 | PA4 外接 LED 1Hz 闪烁；按 PB0 状态翻转；`dbg` 行数值随收发变化 | `de1f0c4` |
| 12-02 | `Core/Src/main.c`、`application/arm_state.c`、`bsp/bsp_pwm.c`、`bsp/bsp_usb_cdc.c/.h`、`protocol/protocol.c/.h` | 开机自检行（工程名/SystemCoreClock/复位原因）、`g_limit` 上报 bit6、4 帧发送队列满丢最旧、删除调试计数与未使用接口 | 采用 | Debug 60076B / Release 32756B 编译通过；开机首行 `[boot] ec-round2-260132224 clk=72000000Hz rst=POR`；按复位键后 `rst=SW` | `54aaf12` |

| 12-03 | `application/arm_motion.c/.h`、`protocol/protocol.c` | 补 S 曲线速度规划（profile=2）：五次多项式 `s(u)=6u^5-15u^4+10u^3`，按峰值速度 1.875/T 与峰值加速度 5.7735/T² 逐轴反推最短时间；新增 `ArmMotion_PlanEx` 与 `profile` 字段 | 采用 | 数值验证：s(0)=0、s(1)=1、单调递增，峰值速度 1.8750、峰值加速度 5.7735（与理论值一致）；编译 Debug 60620B / Release 见提交说明 | `0665bf0` |

| 12-03 | `Core/Src/main.c`、`application/arm_home.c`、`protocol/protocol.c` | 修复“插补无推进者”：5ms 节拍无条件调用 `ArmMotion_Step`，回零 Poll 只判定是否结束；`g_limit` 按帧刷新；目标比较加 0.2° 死区 | 采用 | 选 S 曲线/梯形时按 duration 平滑运动（此前完全不动），阶跃仍立即到位；运动中状态帧 `q` 滞后于 `tgt` | `cc50e09` |
| 12-03 | `bsp/bsp_pwm.c`、`docs/设计说明.md` | 软限位内收：脉宽区间由实测极限 500/2500 等内收到 550/2450 等，避免 q=0/1800 时顶死结构导致堵转抖动 | 采用 | 上电静止时底座无嗡嗡声；手推连杆余量约 4~5°；1Hz 行 tgt 仍为 0.0 | `9b9a67d` |
| 12-03 | `docs/ArmHost配置.md`、`README.md` | 记录上位机联调配置：限位与固件对齐、曲线/时长建议、最短耗时表 | 采用 | 上位机 MinDeg 改为 [0,0,0,0]；发 0° 不再触发底座钳位与抖动 | `0abc8da` |
| 12-03 | `docs/设计说明.md`、`docs/安全检查表.md`、`COST.md`、`AI.MD` | 生成设计说明（框图/插补参数/关键取舍/资源实测）、采购清单与实际花销、安全检查表 8 项回答，并补 8 条历史 AI 记录 | 采用 | 参数取自代码实测（脉宽表、v/a 限速、Release 32756B）；安全检查表 8 项均能对着原理图指认 | `a533dbb` |
| 12-03 | `docs/原理图-野火小智F103C8双USB.pdf`、`README.md`、`LOG.md` | 原理图 PDF 入库、删除过期 LOG.md、README 增加文档索引并把状态灯改为 PA4 外接、烧录接口改 cmsis-dap | 采用 | PDF 328651 B 入库；设计说明/安全检查表/README 三处链接指向同一文件 | `a220321` |
| 12-04 | `bsp/bsp_pwm.c/.h`、`application/arm_motion.c`、`docs/设计说明.md`、`docs/ArmHost配置.md` | 肘关节软限位单独设为 135°：新增 q_lim_min/q_lim_max 与映射端点解耦，钳位改用限位字段，规划端点先钳位 | 采用 | 发肘 180° 被钳到 135°、lim=1、状态帧 bit6 置位；Release 编译通过 | `5d6586d` |
| 12-04 | `application/arm_imu.c` | 故障阈值由 1000ms 改为 950ms（50ms 轮询相位导致最坏 1050ms）；恢复瞬间调用 ResetPitch 重取基准 | 采用 | 拔 SDA 后 ≤1s 置 bit4+bit2；插回后 pitch 以加速度角重新起步 | `c12f55d` |
| 12-04 | `Core/Src/main.c` | 1Hz 对比行改为肩关节：新增 IMU_CMP_JOINT 宏，传感器装哪根连杆就选哪个关节 | 采用 | 串口 tgt 随肩关节变化；Release 编译通过 | `e738eda` |
> 验证方式要求可复现：写清“用什么测、测出什么数、判据是多少”，不要只写“测试通过”。

## 三、未采用的部分

| 方案 | 放弃原因 |
|---|---|
| STM32CubeCLT 官方工具链 | 官网脚本下载被网关拦截（HTTP 567），改用 xPack `arm-none-eabi-gcc 15.2.1` + 官方 CMake/Ninja + OpenOCD；编译链路等价，已记录版本号 |
| 用 `TMPDIR` 解决 gcc 临时文件失败 | Windows 版 gcc 不读 `TMPDIR`，实测无效；改为在 `env.cmd`/`env.ps1`/任务里重定向 `TMP`/`TEMP` |
| PWM Input 模式（硬件同时给周期与高电平） | HAL 无封装，需直接操作寄存器；改用单通道切换极性，代码更易讲解与调试 |
| `fputc` 重定向 printf | 那是 Keil/ARMCC 的路径，GCC + newlib 只认 `_write`，照抄会编译通过但无输出 |
| 发送时用栈上数组 | `CDC_Transmit_FS` 异步持有指针，栈数组函数返回即失效；改为静态双缓冲 + 发送队列 |
| 限位只做输出侧钳位 | 会导致按超限距离规划、插补时间与速度分配错误；改为规划前钳位，输出侧保留硬钳位 |

## 四、声明

本人能够解释每一处与 AI 相关的代码，包括原理、边界条件与失效表现。

- 捕获回调：为什么用 volatile、为什么一个通道切换极性、为什么相减要处理 16 位回绕。
- `_write`：newlib 的 printf 最终收敛到该系统调用，nano.specs 下不实现会导致无输出。
- PWM 启动顺序：先写 CCR 再 `HAL_TIM_PWM_Start`，否则上电瞬间输出 0µs 会顶到限位。
- 任务配置：为什么把 TMP/TEMP 指到工具链目录（本机 gcc 无法在 %TEMP% 建临时文件）。
- 发送双缓冲：USB 发送是异步的，缓冲区必须活到 `DataIn` 完成。
- 状态位 bit6：协议保留位，用于上报"发生软限位钳位"，已在设计说明中标注扩展。
