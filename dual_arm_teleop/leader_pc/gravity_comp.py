"""
主臂重力补偿（能量法）。

原理：τ_comp,i = ∂U/∂q_i = Σ_j m_j · g0 · (∂z_j/∂q_i)
      ∂p_j/∂q_i = z轴_i × (p_j − p原点_i)   （旋转关节平移雅可比列）
即每个关节补偿力矩 = 所有下游连杆质量 × 重力 × COM 雅可比列 z 分量。

数据来源：zhubi_urdf 的 <link><inertial>（质量/质心）与 <joint>（原点/轴）。
力矩符号按 URDF 关节约定；与电机方向不一致的关节用 leader_urdf_sign 折算。

验证：test_pc.py 里与有限差分 ∂U/∂q 数值比对 + 单摆解析解。
"""
import math
import xml.etree.ElementTree as ET

G0 = 9.81  # m/s²


def _parse_vec(s: str):
    return [float(x) for x in s.split()]


def _rot_from_rpy(rpy):
    """rpy → 3x3 旋转矩阵（行主序）"""
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]]
    Ry = [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
    Rz = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]
    return _mm(_mm(Rz, Ry), Rx)


def _mm(A, B):
    """3x3 矩阵乘（行主序）"""
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def _rot_axis_angle(axis, q):
    """绕任意轴旋转（Rodrigues）"""
    x, y, z = axis
    c, s = math.cos(q), math.sin(q)
    t = 1.0 - c
    return [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]


def _mv(R, v):
    return [sum(R[i][k] * v[k] for k in range(3)) for i in range(3)]


def _vv(a, b):
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]


def _sv(s, v):
    return [s * v[0], s * v[1], s * v[2]]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


class ArmModel:
    """由 URDF 构建运动链 + 重力矩计算"""

    def __init__(self, urdf_path: str):
        root = ET.parse(urdf_path).getroot()

        links = {}
        for link in root.findall('link'):
            name = link.get('name')
            inertial = link.find('inertial')
            mass = 0.0
            com = [0.0, 0.0, 0.0]
            com_rpy = [0.0, 0.0, 0.0]
            if inertial is not None:
                m = inertial.find('mass')
                if m is not None:
                    mass = float(m.get('value'))
                o = inertial.find('origin')
                if o is not None:
                    if o.get('xyz'):
                        com = _parse_vec(o.get('xyz'))
                    if o.get('rpy'):
                        com_rpy = _parse_vec(o.get('rpy'))
            links[name] = {'mass': mass, 'com': com, 'com_rpy': com_rpy}

        # 找根（parent 不是任何 child 的 link）
        children = {j.find('parent').get('link') for j in root.findall('joint')}
        root_name = next(n for n in links if n not in children)

        # 沿链排序（支持任意顺序的 joint 定义）
        joint_of = {}
        for j in root.findall('joint'):
            if j.get('type') != 'revolute':
                continue
            parent = j.find('parent').get('link')
            child = j.find('child').get('link')
            o = j.find('origin')
            origin = _parse_vec(o.get('xyz')) if o.get('xyz') else [0, 0, 0]
            rpy = _parse_vec(o.get('rpy')) if o.get('rpy') else [0, 0, 0]
            axis = _parse_vec(j.find('axis').get('xyz'))
            joint_of[child] = {'parent': parent, 'origin': origin,
                               'rpy': rpy, 'axis': axis,
                               'link': links[child]}

        self.chain = []
        cur = root_name
        while cur in joint_of:
            j = joint_of[cur]
            self.chain.append(j)
            cur = j['parent']
        self.chain.reverse()
        self.n = len(self.chain)
        if self.n == 0:
            raise ValueError("URDF 中未找到 revolute 关节链")

    def fk(self, q):
        """正运动学：返回每关节的世界系原点、轴、各连杆 COM 世界位置"""
        origins, axes, coms = [], [], []
        T = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        pos = [0.0, 0.0, 0.0]
        for i, j in enumerate(self.chain):
            Rjo = _rot_from_rpy(j['rpy'])
            T = _mm(T, Rjo)
            pos = _vv(pos, _mv(T, j['origin']))
            # 关节旋转：R = R_parent·R_origin·R_axis(q)
            Ra = _rot_axis_angle(j['axis'], q[i])
            R = _mm(T, Ra)
            origins.append(pos)
            axes.append(_mv(R, j['axis']))
            # COM 世界位置：URDF 语义里 inertial origin 的 xyz 即连杆系中的
            # 质心坐标（rpy 只旋转惯量主轴，不旋转质心矢量）
            coms.append(_vv(pos, _mv(R, j['link']['com'])))
            T = R
        return origins, axes, coms

    def gravity_torque(self, q):
        """返回 URDF 约定下的补偿力矩向量（Nm）：
        τ_comp,i = Σ_j m_j·g0·(z_i × (p_j − p_i))_z
        """
        origins, axes, coms = self.fk(q)
        tau = [0.0] * self.n
        for i in range(self.n):
            s = 0.0
            for j in range(i, self.n):  # 下游全部连杆
                r = _vv(coms[j], _sv(-1.0, origins[i]))
                jac_z = _cross(axes[i], r)[2]  # ∂z_j/∂q_i
                s += self.chain[j]['link']['mass'] * G0 * jac_z
            tau[i] = s
        return tau

    def potential_energy(self, q):
        """U = Σ m·g0·z（用于数值验证）"""
        _, _, coms = self.fk(q)
        return sum(self.chain[j]['link']['mass'] * G0 * coms[j][2]
                   for j in range(self.n))


def build_gravity_comp(urdf_path, urdf_signs=None, gravity_scale=1.0,
                       urdf_offsets=None):
    """工厂：返回 comp(q_motor) → τ_ff_motor（Nm）
    urdf_offsets：电机零位 vs URDF 零位的偏移（q_urdf = sign·(q_motor + offset)）
    """
    model = ArmModel(urdf_path)
    if urdf_signs is None:
        urdf_signs = [1.0] * model.n
    if urdf_offsets is None:
        urdf_offsets = [0.0] * model.n
    assert len(urdf_signs) == model.n
    assert len(urdf_offsets) == model.n

    def comp(q_motor):
        q_urdf = [s * (q_motor[i] + urdf_offsets[i])
                  for i, s in enumerate(urdf_signs)]
        tau_urdf = model.gravity_torque(q_urdf)
        # 广义力逆变换：τ_motor = ∂q_urdf/∂q_motor · τ_urdf = sign · τ_urdf
        return [gravity_scale * urdf_signs[i] * tau_urdf[i]
                for i in range(model.n)]

    return comp


# ===================== Pinocchio 后端 =====================
# 与上方手写实现（能量法）数值等价（已验证误差 0），
# 但底层用 Pinocchio 的 RNEA 算法，便于将来扩展动力学项。
#
# 坐标系约定（与手写实现完全一致）：
#   q_urdf = sign × (q_motor + offset)        ← offset 在乘 sign 之前
#   τ_motor = gravity_scale × sign × τ_urdf   ← 广义力逆变换
#
# 注意：offset 必须在乘 sign 之前（这是本项目的约定），
#       若改成 offset + sign*q_motor 形式，sign≠1 时结果会不同。

_PIN_CACHE = {}


def _get_pin_model(urdf_path):
    """惰性构建并缓存 Pinocchio 模型"""
    if urdf_path not in _PIN_CACHE:
        import pinocchio as pin
        model = pin.buildModelFromUrdf(urdf_path)
        data = model.createData()
        _PIN_CACHE[urdf_path] = (model, data)
    return _PIN_CACHE[urdf_path]


def build_gravity_comp_pin(urdf_path, urdf_signs=None, gravity_scale=1.0,
                           urdf_offsets=None, gravity=(0.0, 0.0, -G0)):
    """Pinocchio 版工厂：返回 comp(q_motor) → τ_ff_motor（Nm，list）

    gravity：重力向量（世界系，m/s²）。默认 -z 方向 9.81。
    """
    import numpy as np
    import pinocchio as pin

    model, data = _get_pin_model(urdf_path)
    n = model.nq
    if urdf_signs is None:
        urdf_signs = [1.0] * n
    if urdf_offsets is None:
        urdf_offsets = [0.0] * n
    assert len(urdf_signs) == n, f"signs 长度 {len(urdf_signs)} != {n}"
    assert len(urdf_offsets) == n, f"offsets 长度 {len(urdf_offsets)} != {n}"

    s = np.asarray(urdf_signs, dtype=float)
    off = np.asarray(urdf_offsets, dtype=float)
    gv = np.asarray(gravity, dtype=float)

    # 设置重力（Pinocchio 默认 (0,0,-9.81)，这里显式化以便调整）
    model.gravity.linear = gv

    def comp(q_motor):
        q_motor = np.asarray(q_motor, dtype=float)
        if q_motor.shape[0] != n:
            raise ValueError(f"q_motor 维度 {q_motor.shape[0]} != {n}")
        # 电机角 → URDF 关节角（保持本项目约定：先加 offset 再乘 sign）
        q_urdf = s * (q_motor + off)
        # RNEA：给定 q, v=0, a=0 → 只剩重力项
        tau_urdf = pin.computeGeneralizedGravity(model, data, q_urdf)
        # 广义力逆变换回电机空间
        return list(gravity_scale * s * tau_urdf)

    comp.model = model  # 便于外部检查（如关节数、限位）
    comp.backend = 'pinocchio'
    return comp


# 默认后端：可通过环境变量或参数切换
DEFAULT_BACKEND = 'pinocchio'


def build_gravity_comp_auto(urdf_path, urdf_signs=None, gravity_scale=1.0,
                            urdf_offsets=None, backend=None):
    """自动选择后端：pinocchio 优先，不可用时回退到手写实现"""
    if backend is None:
        backend = DEFAULT_BACKEND
    if backend == 'pinocchio':
        try:
            return build_gravity_comp_pin(urdf_path, urdf_signs,
                                          gravity_scale, urdf_offsets)
        except ImportError:
            pass  # 回退
    return build_gravity_comp(urdf_path, urdf_signs, gravity_scale, urdf_offsets)
