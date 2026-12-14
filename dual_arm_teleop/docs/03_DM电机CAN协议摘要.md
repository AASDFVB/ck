# 达妙 DM 电机 CAN 协议摘要（DM4310 / DM4340 / DM4340P / DM8009P）

> 依据：达妙官方手册（DM-J8009P-2EC V1.1 说明书、DM-J4340P-2EC、DM-J4310-2EC V1.1 产品页）
> 与 OpenArm 官方 CAN 库源码（[enactic/openarm_can](https://github.com/enactic/openarm_can)，Apache-2.0）
> 交叉验证。CAN 2.0 标准帧，**1 Mbps**。

## 1. 电机型号关键规格（内置减速比）

| 型号 | 内置减速比 | 额定/峰值扭矩（输出） | 额定转速（输出） | 编码器 |
|---|---|---|---|---|
| DM-J4310-2EC V1.1 | 10:1 | 3 / 7 N·m | 120 rpm | 输出端单圈绝对值(磁) |
| DM-J4340P-2EC | 40:1 | 9 / 27 N·m | 36 rpm | 双编码器，输出端单圈绝对值 |
| DM-J8009P-2EC | 9:1 | 20 / 40 N·m | 100 rpm | 双编码器，输出端单圈绝对值 |

p_des 与反馈 POS 均为**减速器输出端**角度（rad）。

## 2. 使能 / 失能 / 回零

CAN ID = 电机 ID（1..7），8 字节数据：

```text
使能   : FF FF FF FF FF FF FF FC
失能   : FF FF FF FF FF FF FF FD
设零点 : FF FF FF FF FF FF FF FE   （把当前输出位置记为 0）
```

## 3. 位置控制模式（POS-VEL，本项目从臂默认）

- CAN ID = **0x100 + 电机 ID**
- 8 字节：`p_des`(float32 LE, rad) + `v_des`(float32 LE, rad/s)
- `v_des` 为梯形轨迹最高速度；ACC/DEC 为电机参数（达妙上位机设置）
- **Damp 阻尼系数必须为非零正值**（上位机设置）

## 4. MIT 控制模式（主臂 PC 端使用；从臂可选）

CAN ID = 电机 ID，8 字节：

```text
D0 D1 : p_des[15:8] p_des[7:0]         位置 16bit
D2 D3 : v_des[11:4] | v_des[3:0] Kp[11:8]
D4    : Kp[7:0]
D5 D6 : Kd[11:4] | Kd[3:0] t_ff[11:8]
D7    : t_ff[7:0]
```

线性缩放（P_MAX/V_MAX/T_MAX 为电机可配置参数，须与代码一致）：

```text
p_uint = (p + P_MAX) / (2·P_MAX) × 65535      P_MAX = 12.5 rad（默认）
v_uint = (v + V_MAX) / (2·V_MAX) × 4095       V_MAX: 4310=30, 4340=10, 8009=45 rad/s
Kp_uint = Kp / 500 × 4095                     Kp ∈ [0, 500]
Kd_uint = Kd / 5 × 4095                       Kd ∈ [0, 5]，位置控制时 Kd≠0！
t_uint = (τ + T_MAX) / (2·T_MAX) × 4095       T_MAX: 4310=10, 4340=28, 8009=54 N·m
```

## 5. 反馈帧（所有模式相同）

- CAN ID = **MST_ID**（Master ID，达妙上位机设置，默认 0——本项目要求设为 **0x10+电机ID**）
- 8 字节：

```text
D0    : ID | ERR<<4     低 4 位电机 ID，高 4 位状态/故障码
D1 D2 : POS[15:8] POS[7:0]    位置（同 MIT 缩放，输出端 rad）
D3 D4 : VEL[11:4] | VEL[3:0] T[11:8]
D5    : T[7:0]                扭矩（12bit，同 MIT 缩放）
D6    : T_MOS  （℃）
D7    : T_Rotor（℃）
```

故障码（ERR，高 4 位）：0=失能，1=使能正常，8=过压，9=欠压，A=过流，
B=MOS 过温，C=线圈过温，D=通信丢失，E=过载。

## 6. 其他

- 通信丢失保护：超时（TIMEOUT 参数，上位机可设）未收到 CAN 指令自动失能——
  固件在 HOLD/TRACKING/STOPPED 下以 1 kHz 持续发帧，不受影响；
- 查询参数（可选）：ID=0x7FF，`{ID_L, ID_H, 0x33, RID, 0,0,0,0}`，RID 见手册
  （如 8=MST_ID, 9=TIMEOUT, 20=Gr 减速比, 4/5=ACC/DEC, 11=Damp）；
- 修改电机 ID/Master ID/P_MAX 等参数用达妙调试助手（串口）完成。
