"""前后 180° 非重叠双相机 + IMU + 轮式里程计高程传递物理仿真器."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple
import numpy as np

GRAVITY = 9.80665  # m/s^2


@dataclass(frozen=True)
class IMUGrade:
    """IMU 传感器噪声等级参数（对应真实器件手册典型指标）."""

    name: str
    label_zh: str
    arw_deg_sqrt_h: float          # 角度随机游走 (deg / sqrt(h))
    gyro_bias_instab_deg_h: float  # 陀螺零偏不稳定性 (deg / h)
    gyro_init_bias_deg_h: float    # 开机初始残余陀螺零偏标准差 (deg / h)
    accel_noise_mg_sqrt_hz: float  # 加计白噪声密度 (mg / sqrt(Hz))
    accel_bias_mg: float           # 加计轴向残余零偏标准差 (mg)


IMU_PRESETS: Dict[str, IMUGrade] = {
    "consumer": IMUGrade(
        name="consumer",
        label_zh="消费级 MEMS (如 BMI088/ICM-42688)",
        arw_deg_sqrt_h=0.15,
        gyro_bias_instab_deg_h=36.0,
        gyro_init_bias_deg_h=80.0,
        accel_noise_mg_sqrt_hz=0.15,
        accel_bias_mg=1.50,
    ),
    "industrial": IMUGrade(
        name="industrial",
        label_zh="高精工业级 MEMS (如 ADIS16470/MTi-630)",
        arw_deg_sqrt_h=0.05,
        gyro_bias_instab_deg_h=6.0,
        gyro_init_bias_deg_h=15.0,
        accel_noise_mg_sqrt_hz=0.05,
        accel_bias_mg=0.25,
    ),
    "tactical": IMUGrade(
        name="tactical",
        label_zh="战术级 MEMS/入门 FOG (如 STIM300/ADIS16505)",
        arw_deg_sqrt_h=0.015,
        gyro_bias_instab_deg_h=1.0,
        gyro_init_bias_deg_h=3.0,
        accel_noise_mg_sqrt_hz=0.02,
        accel_bias_mg=0.06,
    ),
}


@dataclass(frozen=True)
class CameraRigConfig:
    """可拆卸共基板前后 180° 斜下视双相机配置."""

    focal_px: float = 1600.0            # 等效垂直焦距 f_y (px)
    depression_deg: float = 35.0        # 光轴下俯角 alpha (deg)
    mount_height_m: float = 0.55        # 相机距地面高度 H (m)
    subpixel_track_std_px: float = 0.08 # 多自然特征点同向追踪等效像素噪声 (px)
    suspension_bounce_std_m: float = 4e-4  # 帧间车轮/轨面接触微跳动标准差 (0.4 mm)
    sys_pitch_bias_deg: float = 0.012   # 支架残余零位角 + 镜头主点微漂等效系统偏角 (deg)
    degrade_front_span: Tuple[float, float] = (70.0, 95.0)   # 模拟前视逆光/阴影弱纹理区间 (m)
    degrade_rear_span: Tuple[float, float] = (135.0, 155.0)  # 模拟后视局部阴影弱纹理区间 (m)


@dataclass(frozen=True)
class WheelOdoConfig:
    """从动测量轮编码器与推行运动学配置."""

    step_ds_m: float = 0.50             # 关键帧等里程间距 (m)
    nominal_speed_m_s: float = 1.0      # 正常推行速度 (m/s)
    step_noise_std_m: float = 3.5e-4    # 单步编码器随机弧长噪声 (0.35 mm)
    scale_error_rel: float = 8.0e-4     # 轮径比例误差 (+0.08%)
    zupt_interval_m: float = 50.0       # 每隔多少米停顿一次触发 ZUPT (<=0 表示全程不停)
    zupt_hold_sec: float = 1.5          # 每次 ZUPT 静置时长 (s)


@dataclass
class SurveyLineTruth:
    """测段基期纵断面与复测期真实沉降剖面."""

    s_m: np.ndarray              # 里程坐标数组 (N+1,)
    z_base_m: np.ndarray         # 基期 t0 真实高程 (N+1,)
    pitch_base_rad: np.ndarray   # 基期 t0 真实地形俯仰角 (N+1,)
    settlement_m: np.ndarray     # 真实跨期沉降量 z_t1 - z_t0 (N+1,), 向下沉降为负
    z_repeat_m: np.ndarray       # 复测期 t1 真实高程 (N+1,)
    pitch_repeat_rad: np.ndarray # 复测期 t1 真实地形俯仰角 (N+1,)


@dataclass
class TraverseMeasurements:
    """单趟推行（正向 fwd 或 180° 掉头反向 bwd）的多传感器同步观测记录.

    注意：为便于双向对齐平差，所有数组均按路线绝对里程节点 k = 0..N 索引对齐；
    当 direction == -1 (180° 掉头从终点推回起点) 时，时间推进顺序为 k = N -> 0。
    """

    direction: int                   # +1: 正推 (0 -> L), -1: 180° 掉头反推 (L -> 0)
    s_nominal_m: np.ndarray          # 节点名义里程 (N+1,)
    ds_meas_m: np.ndarray            # 区间 k..(k+1) 轮速计测量步长 (N,)
    dt_sec: np.ndarray               # 区间 k..(k+1) 历元时间间隔 (N,)
    dtheta_gyro_rad: np.ndarray      # 区间 k..(k+1) 陀螺预积分角度增量 (N,), 机体系抬头为正
    fx_specific_m_s2: np.ndarray     # 节点 k 加计扣除轮速纵向加速度后的比力观测 (N+1,)
    is_zupt: np.ndarray              # 节点 k 是否处于静止 ZUPT 状态 (N+1,) bool
    dtheta_vis_front_rad: np.ndarray # 区间 k..(k+1) 前视同向追踪俯仰角增量观测 (N,)
    dtheta_vis_rear_rad: np.ndarray  # 区间 k..(k+1) 后视同向追踪俯仰角增量观测 (N,)
    vis_weight_front: np.ndarray     # 前视追踪质量权重/有效内点比例 (N,)
    vis_weight_rear: np.ndarray      # 后视追踪质量权重/有效内点比例 (N,)
    # 噪声先验标准差（供状态估计器构造信息矩阵）
    sigma_kin_m: float
    sigma_gyro_rad: np.ndarray       # (N,)
    sigma_acc_rad: np.ndarray        # (N+1,)
    sigma_vis_rad: np.ndarray        # (N,)
    sigma_bg_rw: np.ndarray          # (N,)
    sigma_ba_rw: np.ndarray          # (N,)
    end_ba_m_s2: float = 0.0         # 该趟结束时刻的真实加速度计零偏（供掉头返程连续衔接）


def generate_survey_truth(
    length_m: float = 200.0,
    step_ds_m: float = 0.5,
) -> SurveyLineTruth:
    """生成具有代表性的 200 m 铁路/公路复合纵断面与跨期不均匀沉降真值."""
    n_steps = int(round(length_m / step_ds_m))
    s = np.linspace(0.0, n_steps * step_ds_m, n_steps + 1)

    # 基期纵断面：1.2% 基础纵坡 + 缓和竖曲线 + 微小施工平顺度起伏
    z_base = (
        0.012 * s
        + 0.18 * np.sin(np.pi * s / length_m)
        + 0.003 * np.sin(2.0 * np.pi * s / 25.0)
    )
    dz_ds_base = np.gradient(z_base, s)
    pitch_base = np.arcsin(np.clip(dz_ds_base, -0.3, 0.3))

    # 复测期沉降真值：
    # 1) 60~120 m 区间软土路基高斯沉降漏斗（峰值 -18.5 mm @ 90 m）
    funnel_1 = -0.0185 * np.exp(-0.5 * ((s - 90.0) / 13.5) ** 2)
    # 2) 145~175 m 区间桥头过渡段不均匀沉降（峰值 -9.2 mm @ 160 m）
    funnel_2 = -0.0092 * np.exp(-0.5 * ((s - 160.0) / 7.5) ** 2)
    settlement = funnel_1 + funnel_2

    z_repeat = z_base + settlement
    dz_ds_repeat = np.gradient(z_repeat, s)
    pitch_repeat = np.arcsin(np.clip(dz_ds_repeat, -0.3, 0.3))

    return SurveyLineTruth(
        s_m=s,
        z_base_m=z_base,
        pitch_base_rad=pitch_base,
        settlement_m=settlement,
        z_repeat_m=z_repeat,
        pitch_repeat_rad=pitch_repeat,
    )


def simulate_traverse(
    s_m: np.ndarray,
    z_true_m: np.ndarray,
    pitch_true_rad: np.ndarray,
    imu_grade: IMUGrade,
    cam_cfg: CameraRigConfig = CameraRigConfig(),
    odo_cfg: WheelOdoConfig = WheelOdoConfig(),
    direction: int = 1,
    rng: Optional[np.random.Generator] = None,
    inject_outliers: bool = True,
    init_ba_m_s2: Optional[float] = None,
) -> TraverseMeasurements:
    """仿真小车沿测段单趟推行（direction=+1 正推 或 direction=-1 180° 掉头反推）的原始观测."""
    if direction not in (1, -1):
        raise ValueError("direction must be +1 (forward) or -1 (180-deg turnaround backward)")
    if rng is None:
        rng = np.random.default_rng()

    n_nodes = len(s_m)
    n_Edges = n_nodes - 1
    true_ds = np.diff(s_m)

    # 1. 轮式里程计测量步长（含轮径比例误差 + 随机脉冲噪声）
    ds_meas = true_ds / (1.0 + odo_cfg.scale_error_rel) + rng.normal(
        0.0, odo_cfg.step_noise_std_m, size=n_Edges
    )
    dt_sec = true_ds / max(odo_cfg.nominal_speed_m_s, 0.1)

    # ZUPT 停顿节点判定
    is_zupt = np.zeros(n_nodes, dtype=bool)
    is_zupt[0] = True
    is_zupt[-1] = True
    if odo_cfg.zupt_interval_m > 0:
        for k in range(1, n_nodes - 1):
            if abs(s_m[k] % odo_cfg.zupt_interval_m) < 1e-6:
                is_zupt[k] = True

    # 2. 按实际时间推进顺序生成 IMU 零偏随机游走（正推 0->N，反推 N->0）
    arw_rad_sqrt_s = np.deg2rad(imu_grade.arw_deg_sqrt_h) / 60.0
    bg_instab_rad_s = np.deg2rad(imu_grade.gyro_bias_instab_deg_h) / 3600.0
    bg_init_std = np.deg2rad(imu_grade.gyro_init_bias_deg_h) / 3600.0
    # 连续时间零偏随机游走强度：约在 100s 相关时间内达到零偏不稳定性量级
    bg_rw_density = bg_instab_rad_s / np.sqrt(100.0)

    acc_noise_m_s2_sqrt_hz = (imu_grade.accel_noise_mg_sqrt_hz * 1e-3) * GRAVITY
    ba_init_std = (imu_grade.accel_bias_mg * 1e-3) * GRAVITY
    ba_rw_density = (0.15 * ba_init_std) / np.sqrt(100.0)

    bg_nodes = np.zeros(n_nodes)
    ba_nodes = np.zeros(n_nodes)
    node_order = range(n_nodes) if direction == 1 else range(n_nodes - 1, -1, -1)
    order_list = list(node_order)

    bg_curr = rng.normal(0.0, bg_init_std)
    ba_curr = (
        float(init_ba_m_s2) + rng.normal(0.0, ba_rw_density * np.sqrt(15.0))
        if init_ba_m_s2 is not None
        else rng.normal(0.0, ba_init_std)
    )
    bg_nodes[order_list[0]] = bg_curr
    ba_nodes[order_list[0]] = ba_curr

    for idx in range(len(order_list) - 1):
        n_from = order_list[idx]
        n_to = order_list[idx + 1]
        edge_k = min(n_from, n_to)
        dt = dt_sec[edge_k] + (odo_cfg.zupt_hold_sec if is_zupt[n_to] else 0.0)
        bg_curr += rng.normal(0.0, bg_rw_density * np.sqrt(dt))
        ba_curr += rng.normal(0.0, ba_rw_density * np.sqrt(dt))
        bg_nodes[n_to] = bg_curr
        ba_nodes[n_to] = ba_curr

    # 共基板残余系统性俯仰安装零位偏差（机体系固有偏角）
    theta_sys_rad = np.deg2rad(cam_cfg.sys_pitch_bias_deg)
    # 车体 IMU 实际感受到的相对于水平面的机体系俯仰角：
    # 正推时车头朝 +s: theta_body = +pitch_true - theta_sys_rad (使得 theta_true = theta_body + theta_sys)
    # 反推时车头朝 -s: theta_body = -pitch_true - theta_sys_rad
    # 在统一路线坐标表达下，模型方程为 dz = ds * sin(theta_route + direction * theta_sys)
    theta_route_with_bias = pitch_true_rad - direction * theta_sys_rad

    # 3. 陀螺预积分观测：区间 k -> k+1
    sigma_gyro = arw_rad_sqrt_s * np.sqrt(dt_sec)
    true_dtheta_body = direction * (theta_route_with_bias[1:] - theta_route_with_bias[:-1])
    bg_mid = 0.5 * (bg_nodes[:-1] + bg_nodes[1:])
    dtheta_gyro = true_dtheta_body + bg_mid * dt_sec + rng.normal(0.0, sigma_gyro)

    # 4. 加速度计比力倾角观测（静止 ZUPT 处 bandwidth 收窄至 ~1 Hz，推行时含车架振动噪声）
    bw_moving_hz = 15.0
    bw_zupt_hz = 1.0
    vib_std_moving = 0.035  # 推行路面微振残余比力噪声 (m/s^2, 约 3.5 mrad 单点抖动)
    sigma_fx = np.where(
        is_zupt,
        acc_noise_m_s2_sqrt_hz * np.sqrt(bw_zupt_hz),
        np.hypot(acc_noise_m_s2_sqrt_hz * np.sqrt(bw_moving_hz), vib_std_moving),
    )
    true_theta_body_nodes = direction * theta_route_with_bias
    fx_specific = (
        GRAVITY * np.sin(true_theta_body_nodes)
        + ba_nodes
        + rng.normal(0.0, sigma_fx)
    )
    if inject_outliers:
        # 模拟 2 处过轨缝/路面接缝冲击引起的瞬时加速度毛刺（检验 Huber 鲁棒核）
        bump_indices = [int(0.28 * n_nodes), int(0.73 * n_nodes)]
        for bi in bump_indices:
            if not is_zupt[bi]:
                fx_specific[bi] += rng.choice([-1.0, 1.0]) * 0.45

    sigma_acc_rad = sigma_fx / GRAVITY

    # 5. 前后 180° 斜下视双相机同向自然特征追踪观测
    alpha = np.deg2rad(cam_cfg.depression_deg)
    sec2_alpha = 1.0 / (np.cos(alpha) ** 2)
    px_to_pitch_gain = 1.0 / (cam_cfg.focal_px * sec2_alpha)
    bounce_to_px_gain = (
        cam_cfg.focal_px * np.sin(alpha) * np.cos(alpha) / cam_cfg.mount_height_m
    )

    s_mid = 0.5 * (s_m[:-1] + s_m[1:])
    front_degraded = (s_mid >= cam_cfg.degrade_front_span[0]) & (
        s_mid <= cam_cfg.degrade_front_span[1]
    )
    rear_degraded = (s_mid >= cam_cfg.degrade_rear_span[0]) & (
        s_mid <= cam_cfg.degrade_rear_span[1]
    )

    vis_w_front = np.where(front_degraded, 0.15, 1.0)
    vis_w_rear = np.where(rear_degraded, 0.15, 1.0)

    std_px_front = np.where(
        front_degraded,
        cam_cfg.subpixel_track_std_px * 3.5,
        cam_cfg.subpixel_track_std_px,
    )
    std_px_rear = np.where(
        rear_degraded,
        cam_cfg.subpixel_track_std_px * 3.5,
        cam_cfg.subpixel_track_std_px,
    )

    # 关键物理特性：同一帧间车体垂向微跳动 delta_H 对前后斜下视相机产生同号像素偏移，
    # 在前后差分融合时天然对消！(见设计文档第二节公式)
    delta_h_bounce = rng.normal(0.0, cam_cfg.suspension_bounce_std_m, size=n_Edges)
    bounce_pitch_bias = bounce_to_px_gain * delta_h_bounce * px_to_pitch_gain

    dtheta_vis_front = (
        true_dtheta_body
        + bounce_pitch_bias
        + rng.normal(0.0, std_px_front * px_to_pitch_gain)
    )
    dtheta_vis_rear = (
        true_dtheta_body
        - bounce_pitch_bias
        + rng.normal(0.0, std_px_rear * px_to_pitch_gain)
    )

    # 融合后的有效视觉角增量标准差
    w_sum = vis_w_front + vis_w_rear
    sigma_vis_rad = (
        np.hypot(vis_w_front * std_px_front, vis_w_rear * std_px_rear)
        / w_sum
        * px_to_pitch_gain
    )

    sigma_bg_rw = bg_rw_density * np.sqrt(dt_sec + odo_cfg.zupt_hold_sec * is_zupt[1:])
    sigma_ba_rw = ba_rw_density * np.sqrt(dt_sec + odo_cfg.zupt_hold_sec * is_zupt[1:])
    sigma_bg_rw = np.maximum(sigma_bg_rw, 1e-8)
    sigma_ba_rw = np.maximum(sigma_ba_rw, 1e-7)

    return TraverseMeasurements(
        direction=direction,
        s_nominal_m=s_m.copy(),
        ds_meas_m=ds_meas,
        dt_sec=dt_sec,
        dtheta_gyro_rad=dtheta_gyro,
        fx_specific_m_s2=fx_specific,
        is_zupt=is_zupt,
        dtheta_vis_front_rad=dtheta_vis_front,
        dtheta_vis_rear_rad=dtheta_vis_rear,
        vis_weight_front=vis_w_front,
        vis_weight_rear=vis_w_rear,
        sigma_kin_m=max(odo_cfg.step_noise_std_m * 0.25, 5e-5),
        sigma_gyro_rad=np.maximum(sigma_gyro, 1e-7),
        sigma_acc_rad=np.maximum(sigma_acc_rad, 1e-6),
        sigma_vis_rad=np.maximum(sigma_vis_rad, 1e-7),
        sigma_bg_rw=sigma_bg_rw,
        sigma_ba_rw=sigma_ba_rw,
        end_ba_m_s2=float(ba_curr),
    )
