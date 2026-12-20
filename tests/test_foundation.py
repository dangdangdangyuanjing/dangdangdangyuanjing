"""通用高程传递与双向稀疏因子图平差底座单元测试."""

from __future__ import annotations

import numpy as np

from prototype.estimator import evaluate_factor_graph, solve_factor_graph, solve_forward_dr
from prototype.simulator import (
    CameraRigConfig,
    IMU_PRESETS,
    WheelOdoConfig,
    generate_survey_truth,
    simulate_traverse,
)


def test_analytical_jacobian_matches_finite_difference() -> None:
    """严格校验稀疏解析雅可比矩阵与中心差分数值导数完全一致 (use_huber=False 光滑区)."""
    truth = generate_survey_truth(length_m=10.0, step_ds_m=1.0)  # 11 个节点，全状态 90 维
    rng = np.random.default_rng(42)
    cam_cfg = CameraRigConfig(sys_pitch_bias_deg=0.02)
    odo_cfg = WheelOdoConfig(step_ds_m=1.0)

    fwd = simulate_traverse(
        truth.s_m, truth.z_repeat_m, truth.pitch_repeat_rad, IMU_PRESETS["industrial"], cam_cfg, odo_cfg, +1, rng
    )
    bwd = simulate_traverse(
        truth.s_m,
        truth.z_repeat_m,
        truth.pitch_repeat_rad,
        IMU_PRESETS["industrial"],
        cam_cfg,
        odo_cfg,
        -1,
        rng,
        init_ba_m_s2=fwd.end_ba_m_s2,
    )
    bms = {0: (float(truth.z_repeat_m[0]), 3e-4), 10: (float(truth.z_repeat_m[-1]), 3e-4)}

    n_nodes = len(truth.s_m)
    n_vars = 8 * n_nodes + 2
    x0 = rng.normal(0.0, 0.01, size=n_vars)

    jac_analytic, _ = evaluate_factor_graph(
        state=x0,
        fwd=fwd,
        benchmarks=bms,
        bwd=bwd,
        total_length_truth_m=10.0,
        estimate_sys_pitch=True,
        estimate_wheel_scale=True,
        use_huber=False,
    )
    j_dense = jac_analytic.toarray()

    eps = 1e-6
    j_num = np.zeros_like(j_dense)
    for j in range(n_vars):
        xp = x0.copy()
        xm = x0.copy()
        xp[j] += eps
        xm[j] -= eps
        _, rp = evaluate_factor_graph(
            xp, fwd, bms, bwd=bwd, total_length_truth_m=10.0,
            estimate_sys_pitch=True, estimate_wheel_scale=True, use_huber=False,
        )
        _, rm = evaluate_factor_graph(
            xm, fwd, bms, bwd=bwd, total_length_truth_m=10.0,
            estimate_sys_pitch=True, estimate_wheel_scale=True, use_huber=False,
        )
        j_num[:, j] = (rp - rm) / (2.0 * eps)

    max_diff = float(np.max(np.abs(j_dense - j_num)))
    assert max_diff < 1e-5, f"Analytical Jacobian mismatch: max_diff={max_diff}"


def test_roundtrip_self_calibration_without_end_benchmark() -> None:
    """验证仅起点 1 个水准点时，180° 掉头正反推能自动识别并剥离 0.025° 系统偏角 (消除 ~87mm 漂移)."""
    truth = generate_survey_truth(length_m=200.0, step_ds_m=0.5)
    rng = np.random.default_rng(101)
    cam_cfg = CameraRigConfig(sys_pitch_bias_deg=0.025)  # 200m 单向会导致 ~87mm 系统性斜坡
    odo_cfg = WheelOdoConfig(step_ds_m=0.5, scale_error_rel=0.0)

    fwd = simulate_traverse(
        truth.s_m, truth.z_repeat_m, truth.pitch_repeat_rad, IMU_PRESETS["tactical"], cam_cfg, odo_cfg, +1, rng
    )
    bwd = simulate_traverse(
        truth.s_m,
        truth.z_repeat_m,
        truth.pitch_repeat_rad,
        IMU_PRESETS["tactical"],
        cam_cfg,
        odo_cfg,
        -1,
        rng,
        init_ba_m_s2=fwd.end_ba_m_s2,
    )

    # 仅给起点 s=0 一个水准点，终点 s=200m 完全无已知高程控制！
    bm_start_only = {0: (float(truth.z_repeat_m[0]), 2e-4)}

    dr_res = solve_forward_dr(fwd, z0_m=float(truth.z_repeat_m[0]))
    rt_res = solve_factor_graph(
        fwd, bm_start_only, bwd=bwd, mode_name="roundtrip_start_only", estimate_sys_pitch=True
    )

    dr_end_err_mm = abs(dr_res.z_est_m[-1] - truth.z_repeat_m[-1]) * 1000.0
    rt_rmse_mm = float(np.sqrt(np.mean(((rt_res.z_est_m - truth.z_repeat_m) * 1000.0) ** 2)))

    assert dr_end_err_mm > 50.0, f"Expected large single-pass systematic drift, got {dr_end_err_mm:.2f} mm"
    assert rt_rmse_mm < 3.0, f"180-deg round-trip self-calibration RMSE too high: {rt_rmse_mm:.2f} mm"


def test_cross_epoch_settlement_recovery_with_industrial_imu() -> None:
    """验证高精工业级 IMU 在 200m 测段往返 + 首尾基准点附合下精确恢复 -18.5mm 沉降漏斗."""
    truth = generate_survey_truth(length_m=200.0, step_ds_m=0.5)
    rng = np.random.default_rng(2026)
    cam_cfg = CameraRigConfig()
    odo_cfg = WheelOdoConfig(step_ds_m=0.5)
    imu = IMU_PRESETS["industrial"]

    fwd0 = simulate_traverse(truth.s_m, truth.z_base_m, truth.pitch_base_rad, imu, cam_cfg, odo_cfg, +1, rng)
    bwd0 = simulate_traverse(
        truth.s_m, truth.z_base_m, truth.pitch_base_rad, imu, cam_cfg, odo_cfg, -1, rng, init_ba_m_s2=fwd0.end_ba_m_s2
    )
    fwd1 = simulate_traverse(truth.s_m, truth.z_repeat_m, truth.pitch_repeat_rad, imu, cam_cfg, odo_cfg, +1, rng)
    bwd1 = simulate_traverse(
        truth.s_m, truth.z_repeat_m, truth.pitch_repeat_rad, imu, cam_cfg, odo_cfg, -1, rng, init_ba_m_s2=fwd1.end_ba_m_s2
    )

    last = len(truth.s_m) - 1
    bm0 = {0: (float(truth.z_base_m[0]), 3e-4), last: (float(truth.z_base_m[last]), 3e-4)}
    bm1 = {0: (float(truth.z_repeat_m[0]), 3e-4), last: (float(truth.z_repeat_m[last]), 3e-4)}

    res0 = solve_factor_graph(
        fwd0, bm0, bwd=bwd0, estimate_sys_pitch=True, estimate_wheel_scale=True, total_length_truth_m=200.0
    )
    res1 = solve_factor_graph(
        fwd1, bm1, bwd=bwd1, estimate_sys_pitch=True, estimate_wheel_scale=True, total_length_truth_m=200.0
    )

    est_settlement_mm = (res1.z_est_m - res0.z_est_m) * 1000.0
    true_settlement_mm = truth.settlement_m * 1000.0
    rmse_mm = float(np.sqrt(np.mean((est_settlement_mm - true_settlement_mm) ** 2)))
    assert rmse_mm < 2.0, f"Cross-epoch settlement RMSE exceeded 2.0 mm: {rmse_mm:.2f} mm"
