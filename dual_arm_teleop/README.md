# 七轴机械臂主从映射控制（dual_arm_teleop）

主臂（Leader，7×DM4310，PC 经 USB-CAN 直控，MIT 模式）→ 镜像映射 →
从臂（Follower，7×达妙减速电机，大疆 C 板控制，默认位置控制模式）。
参考 [openarm-cross-side-teleop](https://github.com/Asukaandmeaaa/openarm-cross-side-teleop)
的主从镜像遥操作架构。

## 文档

| 文档 | 内容 |
|---|---|
| [docs/01_系统总体设计.md](docs/01_系统总体设计.md) | 拓扑、电机↔关节映射、控制模式、安全设计 |
| [docs/02_UART通信协议.md](docs/02_UART通信协议.md) | PC ↔ C 板二进制协议（帧格式/命令/状态/错误码） |
| [docs/03_DM电机CAN协议摘要.md](docs/03_DM电机CAN协议摘要.md) | 达妙 DM4310/4340/8009 的 CAN 协议（MIT/POS-VEL/反馈/使能） |
| [docs/04_联调状态与恢复清单.md](docs/04_联调状态与恢复清单.md) | 联调状态存档、踩坑记录、恢复步骤 |
| [docs/05_命令行手册.md](docs/05_命令行手册.md) | ★ 全部命令行速查（环境/固件/设零/联调/排障） |

## 进度

- [x] **第 1 步：从臂固件**（`follower_fw/`）——大疆 C 板，CAN1/CAN2 驱动 7 电机
      （位置控制模式默认），UART1 + **USB 虚拟串口（CDC）** 双通道，112 项主机
      测试 + 实机验证（枚举 cafe:4001、100Hz STATUS 数据流实测通过）
- [x] **第 2 步：主臂 PC 端程序**（`leader_pc/`）——主臂 7×DM4310 MIT 直控
      （**达妙 USB-CAN 私有协议驱动**，实测抓帧校正）+ 跨侧镜像映射 + FollowerGate
      + **主臂重力补偿（能量法，URDF 惯性参数，单摆解析解 + 有限差分双重验证）**。
      54 项单元测试 + dry-run 仿真 + **主臂 7 电机真机链路验证（被动帧+重力前馈，
      电机失能状态实测通过）**
- [x] **第 3 步：实机标定与联调**（2026-12-14 首次完整联调通过 ✅）——
      主臂 7 电机 MIT 直控 + 被动拖动（重力补偿）→ 镜像映射 →
      FollowerGate 对齐/跟随 → 从臂 7 电机位置模式跟踪收敛 ≤3mrad，
      急停冻结/优雅退出全流程验证。镜像符号表经实机验证正确，
      mirror_offset 残差已写入 config.yaml。主臂 CAN 线曾断线（已修复）。
- [ ] 后续可选：数据集录制、力反馈（bilateral）、碰撞规避、
      主臂 j2 越界映射的限位协调

## 快速开始（从臂固件）

```bash
cd follower_fw
make            # 需要 arm-none-eabi-gcc
make test       # x86 主机单元测试
make flash      # OpenOCD + ST-Link 烧录
```

详细构建/烧录/标定/上电检查单见 [follower_fw/README.md](follower_fw/README.md)。
