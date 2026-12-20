"""前后 180° 视觉 + IMU + 里程计单向递推与事后全局双向稀疏因子图平差求解器."""

from __future__ import annotations

from dataclasses import dataclass
import time
from typing import Dict, List, Optional, Tuple
import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla

from .simulator import GRAVITY, TraverseMeasurements


@dataclass
class AdjustmentResult:
    """状态估计与高程平差输出结构."""

    mode: str
    s_m: np.ndarray
    z_est_m: np.ndarray
    pitch_est_rad: np.ndarray
    est_sys_pitch_deg: float
    est_wheel_scale_rel: float
    iterations: int
    solve_time_ms: float


def _huber_weight(residual: np.ndarray, sigma: np.ndarray, k_huber: float = 1.8) -> np.ndarray:
    """计算标准化残差的 IRLS Huber 鲁棒权重因子 (0..1]."""
    u = np.abs(residual) / np.maximum(sigma, 1e-12)
    w = np.ones_like(u)
    mask = u > k_huber
    w[mask] = k_huber / u[mask]
    return w


def solve_forward_dr(
    fwd: TraverseMeasurements,
    z0_m: float,
) -> AdjustmentResult:
    """对照基线：单向实时因果递推滤波（无事后回溯、无终点控制点、无正反推自检校）.

    在起点 ZUPT 处用加速度计初始化俯仰角并粗略估计初始陀螺零偏，随后沿程单向因果融合
    陀螺仪、前后双相机对称俯仰角增量与加速度计重力倾角，并积分高程。
    """
    t0 = time.perf_counter()
    n_nodes = len(fwd.s_nominal_m)
    z_est = np.zeros(n_nodes)
    theta_est = np.zeros(n_nodes)

    z_est[0] = z0_m
    # 起点静止加计初始化俯仰角（包含未标出的系统偏角与加计零偏影响）
    theta_curr = float(np.arcsin(np.clip(fwd.fx_specific_m_s2[0] / GRAVITY, -0.5, 0.5)))
    theta_est[0] = theta_curr
    bg_est = 0.0

    w_vis_sum = fwd.vis_weight_front + fwd.vis_weight_rear
    dtheta_vis = (
        fwd.vis_weight_front * fwd.dtheta_vis_front_rad
        + fwd.vis_weight_rear * fwd.dtheta_vis_rear_rad
    ) / w_vis_sum

    for k in range(n_nodes - 1):
        dt = fwd.dt_sec[k]
        dtheta_g = fwd.dtheta_gyro_rad[k] - bg_est * dt
        dtheta_v = dtheta_vis[k]

        # 帧间旋转增量按方差倒数加权融合陀螺与前后双目视觉
        var_g = fwd.sigma_gyro_rad[k] ** 2
        var_v = fwd.sigma_vis_rad[k] ** 2
        dtheta_pred = (dtheta_g / var_g + dtheta_v / var_v) / (1.0 / var_g + 1.0 / var_v)

        # 用前后视觉慢慢跟踪陀螺零偏
        bg_innov = (fwd.dtheta_gyro_rad[k] / dt) - (dtheta_v / dt)
        bg_est = 0.985 * bg_est + 0.015 * bg_innov

        theta_pred = theta_curr + dtheta_pred

        # 加速度计互补重力修正（ZUPT 节点加大权重，运动节点小权重并防毛刺）
        theta_acc = float(
            np.arcsin(np.clip(fwd.fx_specific_m_s2[k + 1] / GRAVITY, -0.5, 0.5))
        )
        innov_acc = theta_acc - theta_pred
        if abs(innov_acc) < 3.0 * fwd.sigma_acc_rad[k + 1]:
            alpha_acc = 0.25 if fwd.is_zupt[k + 1] else 0.008
            theta_next = theta_pred + alpha_acc * innov_acc
        else:
            theta_next = theta_pred

        z_est[k + 1] = z_est[k] + fwd.ds_meas_m[k] * np.sin(0.5 * (theta_curr + theta_next))
        theta_est[k + 1] = theta_next
        theta_curr = theta_next

    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    return AdjustmentResult(
        mode="forward_dr",
        s_m=fwd.s_nominal_m.copy(),
        z_est_m=z_est,
        pitch_est_rad=theta_est,
        est_sys_pitch_deg=0.0,
        est_wheel_scale_rel=0.0,
        iterations=1,
        solve_time_ms=elapsed_ms,
    )


class _ResidualBuilder:
    """稀疏雅可比三元组与加权残差组装助手."""

    def __init__(self) -> None:
        self.rows: List[np.ndarray] = []
        self.cols: List[np.ndarray] = []
        self.vals: List[np.ndarray] = []
        self.res_chunks: List[np.ndarray] = []
        self.row_offset: int = 0

    def add_block(
        self,
        residual: np.ndarray,
        sqrt_weight: np.ndarray,
        terms: List[Tuple[np.ndarray, np.ndarray]],
    ) -> None:
        m = len(residual)
        r_idx = np.arange(self.row_offset, self.row_offset + m, dtype=np.int32)
        self.res_chunks.append(sqrt_weight * residual)
        for col_idx, jac_val in terms:
            self.rows.append(r_idx)
            self.cols.append(np.asarray(col_idx, dtype=np.int32))
            self.vals.append(sqrt_weight * jac_val)
        self.row_offset += m

    def finalize(self, n_vars: int) -> Tuple[sp.csc_matrix, np.ndarray]:
        r_all = np.concatenate(self.res_chunks)
        row_all = np.concatenate(self.rows)
        col_all = np.concatenate(self.cols)
        val_all = np.concatenate(self.vals)
        jac = sp.coo_matrix((val_all, (row_all, col_all)), shape=(self.row_offset, n_vars)).tocsc()
        return jac, r_all


def evaluate_factor_graph(
    state: np.ndarray,
    fwd: TraverseMeasurements,
    benchmarks: Dict[int, Tuple[float, float]],
    bwd: Optional[TraverseMeasurements] = None,
    total_length_truth_m: Optional[float] = None,
    estimate_sys_pitch: bool = True,
    estimate_wheel_scale: bool = False,
    sigma_roundtrip_m: float = 4.0e-4,
    use_huber: bool = True,
) -> Tuple[sp.csc_matrix, np.ndarray]:
    """计算全局双向因子图的白化雅可比矩阵 W^{1/2} J 与白化残差向量 W^{1/2} r.

    状态布局：
      - 正程轨迹 (4 * N_nodes):
          z_fwd[0..N], theta_fwd[0..N], bg_fwd[0..N], ba_fwd[0..N]
      - 返程轨迹 (可选, 4 * N_nodes):
          z_bwd[0..N], theta_bwd[0..N], bg_bwd[0..N], ba_bwd[0..N]
      - 全局自标定量 (末尾 2 维):
          idx_theta_sys: 残余系统性俯仰安装零位偏角 theta_sys (rad)
          idx_kappa_w:   轮径比例尺度修正系数 delta_kappa_w
    """
    n_nodes = len(fwd.s_nominal_m)
    n_edges = n_nodes - 1
    has_bwd = bwd is not None
    n_traj_blocks = 2 if has_bwd else 1
    base_globals = 4 * n_nodes * n_traj_blocks
    idx_theta_sys = base_globals
    idx_kappa_w = base_globals + 1
    n_vars = base_globals + 2

    theta_sys = state[idx_theta_sys] if estimate_sys_pitch else 0.0
    kappa_w = state[idx_kappa_w] if estimate_wheel_scale else 0.0

    builder = _ResidualBuilder()
    k_edge = np.arange(n_edges, dtype=np.int32)
    k_node = np.arange(n_nodes, dtype=np.int32)

    runs: List[Tuple[int, TraverseMeasurements]] = [(0, fwd)]
    if has_bwd and bwd is not None:
        runs.append((4 * n_nodes, bwd))

    for offset, run in runs:
        d = float(run.direction)
        idx_z = offset + k_node
        idx_th = offset + n_nodes + k_node
        idx_bg = offset + 2 * n_nodes + k_node
        idx_ba = offset + 3 * n_nodes + k_node

        z = state[idx_z]
        th = state[idx_th]
        bg = state[idx_bg]
        ba = state[idx_ba]

        # 1) 轮速-俯仰高程运动学积分因子
        th_arg = 0.5 * (th[:-1] + th[1:]) + d * theta_sys
        sin_th = np.sin(th_arg)
        cos_th = np.cos(th_arg)
        scaled_ds = (1.0 + kappa_w) * run.ds_meas_m
        r_kin = (z[1:] - z[:-1]) - scaled_ds * sin_th
        w_kin = np.full(n_edges, 1.0 / run.sigma_kin_m)
        kin_terms: List[Tuple[np.ndarray, np.ndarray]] = [
            (idx_z[:-1], np.full(n_edges, -1.0)),
            (idx_z[1:], np.full(n_edges, 1.0)),
            (idx_th[:-1], -0.5 * scaled_ds * cos_th),
            (idx_th[1:], -0.5 * scaled_ds * cos_th),
        ]
        if estimate_sys_pitch:
            kin_terms.append((np.full(n_edges, idx_theta_sys), -d * scaled_ds * cos_th))
        if estimate_wheel_scale:
            kin_terms.append((np.full(n_edges, idx_kappa_w), -run.ds_meas_m * sin_th))
        builder.add_block(r_kin, w_kin, kin_terms)

        # 2) IMU 陀螺预积分因子
        dt = run.dt_sec
        r_gyro = (th[1:] - th[:-1]) - d * (run.dtheta_gyro_rad - 0.5 * (bg[:-1] + bg[1:]) * dt)
        w_gyro = 1.0 / run.sigma_gyro_rad
        builder.add_block(
            r_gyro,
            w_gyro,
            [
                (idx_th[:-1], np.full(n_edges, -1.0)),
                (idx_th[1:], np.full(n_edges, 1.0)),
                (idx_bg[:-1], 0.5 * d * dt),
                (idx_bg[1:], 0.5 * d * dt),
            ],
        )

        # 3) IMU 加速度计重力铅垂倾角因子 (使用比力线性等价形式确保全域光滑导数)
        # 物理关系：fx_meas - ba = g * sin(d * th_route_with_bias)
        # 其中 th_route_with_bias = th (状态 th 定义为未补偿 theta_sys 的机体系对应路线俯仰角，
        # 而在运动学因子中通过 th + d * theta_sys 恢复真实路线坡角！这样加计零偏与支架零位物理解耦清晰)
        sin_dth = np.sin(d * th)
        cos_dth = np.cos(d * th)
        r_acc = ( GRAVITY * sin_dth + ba - run.fx_specific_m_s2 ) / GRAVITY
        hw_acc = _huber_weight(r_acc, run.sigma_acc_rad) if use_huber else np.ones(n_nodes)
        w_acc = np.sqrt(hw_acc) / run.sigma_acc_rad
        builder.add_block(
            r_acc,
            w_acc,
            [
                (idx_th, d * cos_dth),
                (idx_ba, np.full(n_nodes, 1.0 / GRAVITY)),
            ],
        )

        # 4) 前后 180° 视觉同向追踪对称俯仰角增量因子
        w_v_sum = run.vis_weight_front + run.vis_weight_rear
        dtheta_vis = (
            run.vis_weight_front * run.dtheta_vis_front_rad
            + run.vis_weight_rear * run.dtheta_vis_rear_rad
        ) / w_v_sum
        r_vis = (th[1:] - th[:-1]) - d * dtheta_vis
        hw_vis = _huber_weight(r_vis, run.sigma_vis_rad) if use_huber else np.ones(n_edges)
        w_vis = np.sqrt(hw_vis) / run.sigma_vis_rad
        builder.add_block(
            r_vis,
            w_vis,
            [
                (idx_th[:-1], np.full(n_edges, -1.0)),
                (idx_th[1:], np.full(n_edges, 1.0)),
            ],
        )

        # 5) 陀螺与加计零偏随机游走平滑因子 + 弱零均值先验防秩亏
        r_bg_rw = bg[1:] - bg[:-1]
        builder.add_block(
            r_bg_rw,
            1.0 / run.sigma_bg_rw,
            [
                (idx_bg[:-1], np.full(n_edges, -1.0)),
                (idx_bg[1:], np.full(n_edges, 1.0)),
            ],
        )
        r_ba_rw = ba[1:] - ba[:-1]
        builder.add_block(
            r_ba_rw,
            1.0 / run.sigma_ba_rw,
            [
                (idx_ba[:-1], np.full(n_edges, -1.0)),
                (idx_ba[1:], np.full(n_edges, 1.0)),
            ],
        )
        # 初始陀螺零偏出厂量级先验；加计常值零偏已统一归并入全局机体系零位角 theta_sys，
        # 因此 ba 仅建模采样期间的慢变随机游走漂移 (锚定首历元漂移起点为 0，彻底消除与 theta_sys 的共线性)
        sigma_bg0 = np.deg2rad(120.0) / 3600.0
        start_idx = 0 if run.direction == 1 else (n_nodes - 1)
        builder.add_block(
            np.array([bg[start_idx]]),
            np.array([1.0 / sigma_bg0]),
            [(np.array([idx_bg[start_idx]]), np.array([1.0]))],
        )
        if offset == 0:
            builder.add_block(
                np.array([ba[0]]),
                np.array([1.0 / 1e-6]),
                [(np.array([idx_ba[0]]), np.array([1.0]))],
            )

    if has_bwd and bwd is not None:
        # 终点原地掉头 (约 15s) 前后，同一物理加速度计的零偏连续衔接
        idx_ba_fwd_end = 3 * n_nodes + (n_nodes - 1)
        idx_ba_bwd_start = 4 * n_nodes + 3 * n_nodes + (n_nodes - 1)
        sigma_turn_ba = 5.0e-5 * GRAVITY
        builder.add_block(
            np.array([state[idx_ba_bwd_start] - state[idx_ba_fwd_end]]),
            np.array([1.0 / sigma_turn_ba]),
            [
                (np.array([idx_ba_bwd_start]), np.array([1.0])),
                (np.array([idx_ba_fwd_end]), np.array([-1.0])),
            ],
        )

    # 6) 稀疏外部水准控制点（Benchmark / CPIII）附合因子
    if benchmarks:
        bm_nodes = np.array(sorted(benchmarks.keys()), dtype=np.int32)
        bm_vals = np.array([benchmarks[i][0] for i in bm_nodes], dtype=np.float64)
        bm_stds = np.array([benchmarks[i][1] for i in bm_nodes], dtype=np.float64)
        builder.add_block(
            state[bm_nodes] - bm_vals,
            1.0 / bm_stds,
            [(bm_nodes, np.ones(len(bm_nodes)))],
        )
        if has_bwd:
            bwd_bm_nodes = 4 * n_nodes + bm_nodes
            builder.add_block(
                state[bwd_bm_nodes] - bm_vals,
                1.0 / bm_stds,
                [(bwd_bm_nodes, np.ones(len(bm_nodes)))],
            )

    # 7) 180° 掉头正反推同里程断面高程一致性自检校因子
    if has_bwd:
        idx_z_fwd = k_node
        idx_z_bwd = 4 * n_nodes + k_node
        r_rt = state[idx_z_fwd] - state[idx_z_bwd]
        builder.add_block(
            r_rt,
            np.full(n_nodes, 1.0 / sigma_roundtrip_m),
            [
                (idx_z_fwd, np.ones(n_nodes)),
                (idx_z_bwd, -np.ones(n_nodes)),
            ],
        )

    # 全局标量正则化（对未激活估计的全局标量施加单位锁死约束以保持矩阵满秩）
    if estimate_sys_pitch:
        sigma_sys_prior = np.deg2rad(0.5)  # 0.5 deg 宽松先验
        builder.add_block(
            np.array([state[idx_theta_sys]]),
            np.array([1.0 / sigma_sys_prior]),
            [(np.array([idx_theta_sys]), np.array([1.0]))],
        )
    else:
        builder.add_block(
            np.array([state[idx_theta_sys]]),
            np.array([1.0]),
            [(np.array([idx_theta_sys]), np.array([1.0]))],
        )

    if estimate_wheel_scale and total_length_truth_m is not None:
        meas_total = float(np.sum(fwd.ds_meas_m))
        r_len = (1.0 + state[idx_kappa_w]) * meas_total - total_length_truth_m
        builder.add_block(
            np.array([r_len]),
            np.array([1.0 / 0.005]),
            [(np.array([idx_kappa_w]), np.array([meas_total]))],
        )
    else:
        builder.add_block(
            np.array([state[idx_kappa_w]]),
            np.array([1.0]),
            [(np.array([idx_kappa_w]), np.array([1.0]))],
        )

    return builder.finalize(n_vars)


def solve_factor_graph(
    fwd: TraverseMeasurements,
    benchmarks: Dict[int, Tuple[float, float]],
    bwd: Optional[TraverseMeasurements] = None,
    mode_name: str = "anchored_bifg",
    estimate_sys_pitch: Optional[bool] = None,
    estimate_wheel_scale: bool = False,
    total_length_truth_m: Optional[float] = None,
    max_iters: int = 12,
    tol: float = 1e-9,
    use_huber: bool = True,
) -> AdjustmentResult:
    """使用稀疏阻尼高斯-牛顿法求解全局双向因子图高程平差.

    参数:
      fwd: 正向推行多传感器同步观测
      benchmarks: 已知水准控制点字典 {节点索引 k: (已知高程 m, 水准点标准差 m)}
      bwd: 可选的 180° 掉头反向推行观测；提供后自动激活正反推同里程一致性自检校因子
      estimate_sys_pitch: 是否联合反演支架残余系统性俯仰角 theta_sys。
                          若为 None，在有 >=2 个水准点或提供 bwd 往返观测时自动开启。
    """
    t0 = time.perf_counter()
    n_nodes = len(fwd.s_nominal_m)
    has_bwd = bwd is not None

    if estimate_sys_pitch is None:
        estimate_sys_pitch = has_bwd or (len(benchmarks) >= 2)

    n_traj_blocks = 2 if has_bwd else 1
    n_vars = 4 * n_nodes * n_traj_blocks + 2
    state = np.zeros(n_vars, dtype=np.float64)

    # 用单向快速积分提供良好的非线性初值
    z0_init = benchmarks[min(benchmarks.keys())][0] if benchmarks else 0.0
    dr_init = solve_forward_dr(fwd, z0_m=z0_init)
    state[0:n_nodes] = dr_init.z_est_m
    state[n_nodes : 2 * n_nodes] = dr_init.pitch_est_rad

    if has_bwd:
        state[4 * n_nodes : 5 * n_nodes] = dr_init.z_est_m
        state[5 * n_nodes : 6 * n_nodes] = dr_init.pitch_est_rad

    damping = 1e-6
    iters_done = 0
    for it in range(1, max_iters + 1):
        iters_done = it
        jac, res = evaluate_factor_graph(
            state=state,
            fwd=fwd,
            benchmarks=benchmarks,
            bwd=bwd,
            total_length_truth_m=total_length_truth_m,
            estimate_sys_pitch=estimate_sys_pitch,
            estimate_wheel_scale=estimate_wheel_scale,
            use_huber=use_huber,
        )
        jt = jac.T
        lhs = (jt @ jac) + damping * sp.eye(n_vars, format="csc")
        rhs = -(jt @ res)
        dx = spla.spsolve(lhs, rhs)
        state += dx
        if float(np.max(np.abs(dx))) < tol:
            break

    idx_theta_sys = 4 * n_nodes * n_traj_blocks
    idx_kappa_w = idx_theta_sys + 1
    theta_sys_est = float(state[idx_theta_sys]) if estimate_sys_pitch else 0.0
    kappa_w_est = float(state[idx_kappa_w]) if estimate_wheel_scale else 0.0

    if has_bwd:
        z_final = 0.5 * (state[0:n_nodes] + state[4 * n_nodes : 5 * n_nodes])
        pitch_final = 0.5 * (
            (state[n_nodes : 2 * n_nodes] + theta_sys_est)
            + (state[5 * n_nodes : 6 * n_nodes] - theta_sys_est)
        )
    else:
        z_final = state[0:n_nodes].copy()
        pitch_final = state[n_nodes : 2 * n_nodes] + theta_sys_est

    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    return AdjustmentResult(
        mode=mode_name,
        s_m=fwd.s_nominal_m.copy(),
        z_est_m=z_final,
        pitch_est_rad=pitch_final,
        est_sys_pitch_deg=float(np.rad2deg(theta_sys_est)),
        est_wheel_scale_rel=kappa_w_est,
        iterations=iters_done,
        solve_time_ms=elapsed_ms,
    )
