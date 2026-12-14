# 主臂 PC 端程序（leader_pc）—— 第 2 步

主臂 7×DM4310 由 PC 经 USB-CAN 以 **MIT 模式**直控；主臂实测关节角经
**跨侧镜像映射 + FollowerGate** 后，作为从臂目标下发大疆 C 板
（USB-CDC `/dev/ttyACM0` 或 USB-TTL，同一套二进制协议）。

## 文件

```text
leader_pc/
├── config.yaml        # ★ 全部可调参数（电机ID/增益/符号表/限位/限速/重力补偿）
├── dm_mit.py          # 达妙 MIT 编解码（与固件 dm_motor.c 逐字节一致，测试锁定）
├── damiao_can.py      # 达妙 USB-CAN 驱动（2e88:4603，私有协议，实测抓帧校正字节序）
├── socketcan_raw.py   # 纯标准库 SocketCAN（备用传输，无需 python-can）
├── serial_proto.py    # C 板二进制协议（帧+CRC16+STATUS 解析）
├── mapper.py          # 镜像映射（符号表 + 限位双射检查）
├── follower_gate.py   # 对齐/限速/看门狗/锁停（移植参考项目 FollowerGate）
├── gravity_comp.py    # ★ 主臂重力补偿（能量法，URDF 惯性参数，FD 数值验证）
├── leader_teleop.py   # 主程序（MIT 循环 + 键盘控制 + 状态显示）
└── test_pc.py         # 54 项单元测试（跨语言 MIT 向量 + 重力补偿解析/FD 验证）
```

## 依赖

```bash
pip install --user pyyaml pyserial    # 无需 can-utils（达妙 USB-CAN 是串口设备）
```

## 启动

```bash
cd leader_pc
python3 test_pc.py                          # 54 项单元测试
python3 leader_teleop.py --dry-run          # 无硬件仿真验证映射/门

# 真机（自动识别设备）：
#   主臂 CAN：达妙 USB-CAN（VID:PID=2e88:4603，/dev/ttyACMx）
#   从臂：    C 板 USB-CDC（cafe:4001，/dev/ttyACMx）——两个 CDC 靠 VID 区分
python3 leader_teleop.py
```

## 主臂重力补偿（新增）

- 实现：[gravity_comp.py](gravity_comp.py)，**能量法**：τ_comp,i = Σ m_j·g·(z_i×(p_j−p_i))_z
- 数据来源：`zhubi_urdf` 的 `<inertial>`（质量/质心）与 `<joint>`（原点/轴）
- 验证：单摆解析解 + 21 组有限差分（∂U/∂q 数值微分）比对，误差 <0.1%；
  零位力矩 j1=+2.34 / j2=−2.28 / j3=+0.91 / j4=−0.74 Nm（量级合理）
- 被动模式（kp=0）：τ = −kd·vel + **G(q)**——重力补偿是唯一托住主臂的力；
  刚性模式也叠加 G(q) 前馈（减小 kp 静差）
- 真机验证：7 电机被动帧循环 + 重力前馈实测通过（电机保持失能状态）
- ★ 标定项 `leader_urdf_sign`：若某关节电机正向与 URDF 轴相反，该关节取 −1
  （否则重力前馈方向反了会加速下垂——标定时先从小 gravity_scale 试起）

## 真机操作顺序（★ 安全第一）

1. 从臂机械臂有支撑/有人值守；先运行程序，**不按任何键**
2. `e` 主臂使能（刚性保持当前位姿）→ 手扶主臂确认无异常
3. `p` 被动拖动（kp=0+阻尼）→ 手拖主臂，观察终端里 leader 读数跟着动
4. `E` C 板使能从臂电机 → 从臂保持当前位置（C 板侧锚定，无跳变）
5. `f` 镜像跟随 → ALIGNING 低速对齐 → FOLLOWING；**随时 `s` 急停**
6. 结束：先 `g` 停跟随 → `s` 从臂急停 → `r` 主臂恢复刚性 → `q` 退出

## 键位

| 键 | 动作 |
|---|---|
| e / d | 主臂电机使能 / 失能 |
| p / r | 主臂被动拖动（kp=0+阻尼）/ 刚性保持 |
| E / D | C 板使能 / 失能从臂（0x7F） |
| f / g | 镜像跟随门使能 / 禁用 |
| s / x | 从臂急停（锁存）/ 复位 |
| q | 安全退出 |

## ★ 实机标定必做项（config.yaml）

1. **mirror_sign**：从臂 j6 轴 URDF 缺失（默认 -1），且所有符号都是
   "URDF 推导 + 物理零位对齐"的假设——逐关节拖主臂 10°，看从臂镜像是否
   正确，错就对该关节取反；
2. **mirror_offset**：两臂机械零位偏差（先把两臂摆到各自零位姿态，
   读 leader 与 follower 的差值填入）；
3. **leader_motor_ids / leader_fb_ids**：主臂电机实际 CAN ID 与 Master ID
   （反馈 ID 必须是 0x10+ID，在达妙上位机设置）；
4. **leader_kp/kd**：由小到大试（默认 kp=30 偏保守）；被动手感调 passive_kd；
5. **leader_urdf_sign**：电机正向 vs URDF 轴（重力前馈方向依赖它，★先小
   gravity_scale 验证方向再放到 1.0）；
6. 限位双射：主臂 **j2 限位 [-5.236, 0] 映射后超出从臂 ±π**——主臂 j2 拖到
   -3.14 以下时从臂目标越界、门会锁停（这是保护行为，不是故障）。

## 已知边界

- 单向、无力反馈；无碰撞检测；无动力学重力补偿（仅静态前馈占位）。
- 主臂电机通信丢失保护由电机自身 TIMEOUT 兜底（建议上位机设 0.1-0.2s），
  PC 程序异常退出时最后一帧 MIT 后无新帧，电机自动失能（下垂警告）。
