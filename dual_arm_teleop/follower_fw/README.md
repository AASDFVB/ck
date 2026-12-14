# 从臂固件（follower_fw）—— 大疆 C 板

七轴机械臂主从映射控制中的**从臂控制器固件**。运行于大疆 RoboMaster C 型
开发板（STM32F407IGH6，HSE 12MHz，168MHz 主频）：

- **CAN1**（PD0/PD1，1Mbps）控制从臂 j0-j3（电机 ID 1-4，反馈 ID 0x11-0x14）
- **CAN2**（PB5/PB6，1Mbps）控制从臂 j4-j6（电机 ID 5-7，反馈 ID 0x15-0x17）
- **UART1**（PA9/PA10，115200 8N1）接收 PC 发来的关节目标位置，回传实际状态
- **USB 虚拟串口（CDC，TinyUSB）**：micro-USB 线直连 PC 即为 `/dev/ttyACM0`，
  与 UART1 同一套二进制协议（RX 双路合并、TX 双路发送，UART1 保留作备用）
- 电机控制：默认达妙**位置控制模式**（POS-VEL，0x100+ID 帧），每关节可切 MIT
- LED（PH11，绿）：**常亮=待机**（DISABLED）/ 慢闪=保持（HOLD）/ 快闪=跟随（TRACKING）/ **灭=急停或故障**；HardFault=明暗交替闪烁

协议与设计文档见上级目录 [`docs/`](../docs/)；电机 CAN 协议细节见
[`docs/03_DM电机CAN协议摘要.md`](../docs/03_DM电机CAN协议摘要.md)。

## 1. 目录结构

```text
follower_fw/
├── Makefile              # 固件构建 + make test（主机测试）
├── Core/                 # CMSIS 头（ST BSD-3）、startup、链接脚本、系统文件
├── bsp/                  # 寄存器级驱动：时钟/CAN/UART/节拍/LED/中断
├── app/
│   ├── joint_config.c/h  # ★ 7 关节配置表（ID/减速比/方向/零位/限位/限速/增益）
│   ├── dm_motor.c/h      # 达妙 DM 电机协议编解码（MIT/POS-VEL/使能/反馈）
│   ├── joint_ctrl.c/h    # 关节↔电机换算、限位、逐周期限速
│   ├── serial_protocol.c/h # UART 二进制协议（帧+CRC16）
│   ├── safety.c/h        # 安全状态机（三重看门狗/急停/故障联锁）
│   ├── app.c/h           # 应用核心（命令处理 + 1kHz 控制循环 + 状态上报）
│   └── main.c            # 平台装配入口
├── host_test/            # x86 单元测试（mock BSP，112 项断言，无需硬件）
└── flash/                # OpenOCD 烧录脚本
```

## 2. 构建

```bash
# 交叉工具链（二选一）
sudo apt install gcc-arm-none-eabi      # 方式 A：系统安装（NEWLIB_DIR 置空）
# 方式 B：无 sudo 时用解包工具链，Makefile 里 NEWLIB_DIR 指向其 newlib 库目录

cd follower_fw
make                                    # 产物 build/follower_fw.{elf,bin,hex}
make test                               # x86 主机单元测试（应 PASS 112 FAIL 0）

# 系统安装的工具链：
# make NEWLIB_DIR= && make test
```

## 3. 烧录

```bash
sudo apt install openocd
make flash                 # ST-Link，或：
bash flash/flash.sh dap    # DAPLink / CMSIS-DAP
```

### USB 虚拟串口（CDC）

用 micro-USB 线把 C 板 USB 口直连 PC，无需任何转接板：

```bash
ls /dev/ttyACM*                         # 应出现 /dev/ttyACM0
python3 -m serial.tools.miniterm /dev/ttyACM0 115200
# 按 C 板复位键 → 看到 INFO 帧 + 100Hz STATUS 帧（协议与 UART1 完全相同）
```

- 数据双向合并：PC 发命令走 USB，板回状态也走 USB；UART1 同时保留（双发/双收）。
- 实机验证记录：大疆 C 板 USB 的 **VBUS 检测线未接 PA9**（该脚为 UART1_TX），
  必须在 `bsp_usb.c` 里置 `GCCFG.NOVBUSSENS=1`（RM0090 30.15.2：VBUS 视为
  始终有效，device-only 适用），否则 OTG 核永不进入 session、设备不上总线。
  本工程已内置该补丁。

接线：调试器 SWDIO→C 板 PA13(SWDIO)、SWCLK→PA14(SWCLK)、3V3、GND。

> 实机验证记录（2026-12-13）：v0.1 曾因链接了工具链自带的 `crti.o/crtn.o`
> （ARM 模式代码）导致上电即 HardFault（M4 只执行 Thumb）。已修复：去掉
> crti/crtn，`_init/_fini` 由固件提供 Thumb 空实现（`Core/system_stm32f4xx.c`）。
> 重新编译后 **务必重新烧录**，并用 OpenOCD 确认运行在 `app_poll`（无 HardFault）。

## 4. ★ 实机首次上电前必须完成的标定 ★

**以下全部写入 `app/joint_config.c` 或通过 UART 命令运行时修改。**

1. **电机 ID / Master ID / 控制参数（达妙调试助手）**
   - 每台电机 CAN ID = 1..7（全臂统一编号，见配置表）；
   - 每台电机 **Master ID（反馈 ID）= 0x10 + CAN ID**（0x11..0x17）；
   - 每台电机 P_MAX=12.5 / V_MAX / T_MAX 与配置表一致
     （DM4340: 10/28，DM8009: 45/54，DM4310: 30/10）；
   - 控制模式用达妙默认（MIT 兼容）即可，固件发的 POS-VEL 帧不受其限制；
   - **位置模式要求**：Damp（阻尼系数）设为非零正值；ACC/DEC 建议 20~50 rad/s²
     起步；TIMEOUT（通信丢失）建议 0.1~0.2 s（固件 1kHz 持续发帧，不会误触发）。
2. **direction（转向）**：逐关节 ENABLE 后发送小目标角（±0.05 rad），
   观察电机输出轴转向与 URDF 关节轴定义是否一致；不一致则 `direction` 取反。
3. **ratio（外部传动比）**：默认值来自 SW 导出 CSV（j0=2.0 皮带 50T/25T、
   j2=2.0 皮带 40T/20T、j3=1.0 皮带 20T/20T、j1=1.0 直连）；j4-j6 默认 1.0
   **必须实测**：命令关节转 90°，用量角器核对实际转角。
4. **zero_offset（零位）**：把各关节摆到 URDF 零位姿态，对每个电机发
   `CMD_SET_ZERO`（固件同步 offset 且读数不跳变）；或直接 `CMD_SET_OFFSETS`。
5. **限位/限速**：`limit_min/max` 默认 ±π；`vmax_joint` 默认 1.5~3.0 rad/s
   （保守起步值，标定后可逐步放开）。

## 5. 上电检查单（建议顺序）

1. 只接 CAN 和电源，**先不接主臂/UART**：上电后 LED **常亮**（DISABLED 待机），
   UART1 周期发 `INFO` 帧；
2. PC 发 `ENABLE`（先单关节 mask=0x01）→ 收到 ACK(0)，电机指示灯变绿（使能），
   固件 LED 慢闪（HOLD）；
3. 发 `SET_TARGET` 小幅值（当前值 ±0.02 rad）→ 电机缓慢转动，LED 快闪
   （TRACKING），STATUS 帧中 pos 随之变化；
4. 发 `ESTOP` → 立即冻结；再 `RESET_STOP` 恢复；
5. 拔掉 UART 线 0.5 s 后 → 自动冻结（通信看门狗），重插后需 RESET_STOP；
6. 全部确认后，再进行主从联调（第 2 步：PC 端主臂 MIT 控制与镜像映射）。

## 6. 已知边界与安全

- `DISABLE` 会让电机失去保持力矩，关节可能因重力坠落——仅在机械臂有支撑时使用；
  "急停"请用 `ESTOP`（位置冻结）。
- 位置控制模式无前馈重力补偿；电机内部位置级联环会自行输出保持力矩，
  但大负载关节（j1/j2）长时间保持会发热，注意 T_MOS 温度。
- 达妙 P 系列输出端为单圈绝对值编码器，位置范围 ±π rad 附近存在绕圈
  不连续——关节限位（±π）内使用不受影响，但不要接近边界做连续运动。
- 固件不做碰撞检测；PC 端 FollowerGate（第 2 步）负责越界锁停与对齐。
