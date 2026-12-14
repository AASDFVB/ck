"""
达妙 DM 电机 MIT 模式编解码（PC 端，对应固件 dm_motor.c）。
依据达妙官方手册 + openarm_can 源码，字节布局：

MIT 命令帧（CAN ID = 电机 ID）：
  D0 D1 : p_des[15:8] p_des[7:0]
  D2 D3 : v_des[11:4] | v_des[3:0] Kp[11:8]
  D4    : Kp[7:0]
  D5 D6 : Kd[11:4] | Kd[3:0] t_ff[11:8]
  D7    : t_ff[7:0]
缩放：p∈[-P_MAX,+P_MAX]→[0,65535]；v∈[-V_MAX,+V_MAX]→[0,4095]；
      Kp∈[0,500]→[0,4095]；Kd∈[0,5]→[0,4095]；τ∈[-T_MAX,+T_MAX]→[0,4095]

反馈帧（CAN ID = Master ID，本项目约定 0x10+电机ID）：
  D0 = ID | ERR<<4；D1:2 = POS；D3:4 = VEL[11:4] | VEL[3:0] T[11:8]；D5 = T[7:0]
  D6 = T_MOS ℃；D7 = T_Rotor ℃
"""


def _scale_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    x = max(x_min, min(x, x_max))
    return int(round((x - x_min) / (x_max - x_min) * ((1 << bits) - 1)))


def _scale_from_uint(u: int, x_min: float, x_max: float, bits: int) -> float:
    return u / ((1 << bits) - 1) * (x_max - x_min) + x_min


def build_mit(p: float, v: float, kp: float, kd: float, tau: float,
              p_max: float = 12.5664, v_max: float = 10.0,
              t_max: float = 28.0) -> bytes:
    """MIT 控制帧（8 字节）"""
    p_u = _scale_to_uint(p, -p_max, p_max, 16)
    v_u = _scale_to_uint(v, -v_max, v_max, 12)
    kp_u = _scale_to_uint(kp, 0.0, 500.0, 12)
    kd_u = _scale_to_uint(kd, 0.0, 5.0, 12)
    t_u = _scale_to_uint(tau, -t_max, t_max, 12)
    return bytes([
        (p_u >> 8) & 0xFF, p_u & 0xFF,
        (v_u >> 4) & 0xFF,
        (((v_u & 0xF) << 4) | ((kp_u >> 8) & 0xF)) & 0xFF,
        kp_u & 0xFF,
        (kd_u >> 4) & 0xFF,
        (((kd_u & 0xF) << 4) | ((t_u >> 8) & 0xF)) & 0xFF,
        t_u & 0xFF,
    ])


def parse_feedback(data: bytes, p_max: float = 12.5664, v_max: float = 10.0,
                   t_max: float = 28.0) -> dict:
    """反馈帧解码。返回 q/dq/tau 为减速器输出端物理量。"""
    err = (data[0] >> 4) & 0xF
    p_u = (data[1] << 8) | data[2]
    v_u = (data[3] << 4) | (data[4] >> 4)
    t_u = ((data[4] & 0xF) << 8) | data[5]
    return {
        'err': err,
        'q': _scale_from_uint(p_u, -p_max, p_max, 16),
        'dq': _scale_from_uint(v_u, -v_max, v_max, 12),
        'tau': _scale_from_uint(t_u, -t_max, t_max, 12),
        't_mos': int.from_bytes(data[6:7], 'big', signed=True),
        't_rot': int.from_bytes(data[7:8], 'big', signed=True),
    }


ENABLE_FRAME = bytes([0xFF] * 7 + [0xFC])
DISABLE_FRAME = bytes([0xFF] * 7 + [0xFD])
ZERO_FRAME = bytes([0xFF] * 7 + [0xFE])

# 反馈 ERR 码（达妙）
ERR_DISABLED = 0x0
ERR_ENABLED = 0x1
ERR_FAULT_MIN = 0x8
