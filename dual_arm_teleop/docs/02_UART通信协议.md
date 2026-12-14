# UART 通信协议（PC ↔ 大疆 C 板）

- 物理层：UART1（PA9=TX, PA10=RX），**115200 8N1**，无流控
- 接线：USB-TTL 的 TX → C 板 PA10(RX)；USB-TTL 的 RX ← C 板 PA9(TX)；共地
- 所有多字节字段**小端序**；float32 为 IEEE754 单精度

## 1. 帧格式

```text
┌──────┬─────┬─────┬─────┬──────────────┬──────────┐
│ SOF  │ CMD │ SEQ │ LEN │   PAYLOAD    │  CRC16   │
│ 1B   │ 1B  │ 1B  │ 1B  │   LEN 字节    │  2B (LE) │
│ 0xAA │     │     │     │              │          │
└──────┴─────┴─────┴─────┴──────────────┴──────────┘
```

- `CRC16`：CCITT-FALSE（poly=0x1021, init=0xFFFF, 无反射、无输出异或），
  计算范围 **CMD..PAYLOAD 末字节**（不含 SOF 和 CRC 本身）；
- `SEQ`：PC→板帧的递增序号（0-255 回绕），板在应答/状态帧中回显，用于测链路延迟；
- 帧长上限：LEN ≤ 120；收到非法帧（CRC 错/长度错/未知 CMD）丢弃并计数，不回 NACK
  （避免错帧风暴）；对格式正确但内容非法的命令回 NACK。

## 2. PC → C 板命令

| CMD | 名称 | PAYLOAD | 说明 |
|---|---|---|---|
| 0x01 | SET_TARGET | flags(1) + q[7]×f32 | 关节目标位置(rad)。flags bit0=1 时跳变直取（绕过固件限速，慎用） |
| 0x02 | ENABLE | mask(1) | bit i=1 使能关节 i；目标锚定为当前实际位置，无跳变 |
| 0x03 | DISABLE | mask(1) | 失能关节（电机失去保持力矩！） |
| 0x04 | SET_GAINS | kp[7]×f32 + kd[7]×f32 | MIT 模式增益（位置模式关节忽略） |
| 0x05 | SET_ZERO | mask(1) | 对所选电机发回零帧(0xFE)并同步固件 zero_offset |
| 0x06 | ESTOP | 无 | 立即 STOPPED（锁存冻结），须 RESET_STOP 清除 |
| 0x07 | RESET_STOP | 无 | 清除锁存 → HOLD |
| 0x08 | GET_STATUS | 无 | 立即回一帧 STATUS |
| 0x09 | SET_OFFSETS | off[7]×f32 | 运行时改零位偏移(rad)，标定用 |

## 3. C 板 → PC 帧

| CMD | 名称 | PAYLOAD | 说明 |
|---|---|---|---|
| 0x81 | STATUS | 见下 | 100 Hz 周期发送 + GET_STATUS 时立即回 |
| 0x82 | ACK | echo_cmd(1) + code(1) | code=0 成功；非 0 见错误码表 |
| 0x83 | NACK | echo_cmd(1) + code(1) | 格式正确但内容非法 |
| 0x84 | INFO | ASCII 字符串 | 上电版本信息、故障详情等 |

### STATUS 载荷（共 66 字节）

```text
[0]  state        0=DISABLED 1=HOLD 2=TRACKING 3=STOPPED 4=FAULT
[1]  stop_reason  0=无 1=ESTOP 2=目标看门狗 3=通信看门狗 4=电机故障 5=限位
[2]  flags        bit0=任一电机故障 bit1=目标被clamp bit2=固件限速生效
[3..]  7 组关节数据，每组 9 字节：
      pos  i32   实际关节角（1e-6 rad）
      vel  i16   实际关节角速度（0.01 rad/s）
      tau  i16   电机输出扭矩（0.01 Nm，电机输出侧）
      temp i8    驱动器 MOS 温度（℃，反馈 D[6]）
```

### 错误码（ACK/NACK code）

| 值 | 含义 |
|---|---|
| 0 | OK |
| 1 | LEN 与命令不符 |
| 2 | 载荷非法（NaN/Inf/超范围） |
| 3 | 未知命令 |
| 4 | 当前状态不允许该操作（如 STOPPED 下 SET_TARGET 被拒） |

## 4. 典型时序

```text
上电：板 → INFO("dual_arm_follower v0.1 ...")，状态 DISABLED，电机失能
1) PC → ENABLE(0x7F)          板使能 7 关节，锚定当前位，回 ACK，状态 HOLD
2) PC 每 10ms → SET_TARGET     板限速推进，状态 TRACKING，100Hz 回 STATUS
3) 异常/急停 → STOPPED(锁存)   目标冻结当前位，持续保持力矩
4) PC → RESET_STOP             → HOLD；PC 再发 SET_TARGET → TRACKING
```

115200 波特率带宽核算：STATUS 帧 72B≈6.3ms + SET_TARGET 帧 35B≈3.0ms，
100 Hz 双工 ≈ 9.3ms/10ms 周期，OK（板侧 TX 忙时跳过该周期，靠 seq 检测丢帧）。
