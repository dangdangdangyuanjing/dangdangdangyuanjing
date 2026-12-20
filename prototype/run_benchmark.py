"""200 m 测段蒙特卡洛高程传递与跨期沉降平差精度评测脚本."""

from __future__ import annotations

import json
from pathlib import Path
import sys
from typing import Dict, List, Tuple
import numpy as np

if __package__ is None or __package__ == "":
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from prototype.estimator import solve_factor_graph, solve_forward_dr
from prototype.simulator import (
    CameraRigConfig,
    IMU_PRESETS,
    WheelOdoConfig,
    generate_survey_truth,
    simulate_traverse,
)


def make_benchmarks(
    s_m: np.ndarray,
    z_true_m: np.ndarray,
    spacing_m: float,
    rng: np.random.Generator,
    bm_std_m: float = 3.0e-4,
    include_end: bool = True,
) -> Dict[int, Tuple[float, float]]:
    """按指定间距生成带二等精密水准测量微噪声 (0.3 mm) 的已知基准点字典."""
    bms: Dict[int, Tuple[float, float]] = {}
    bms[0] = (float(z_true_m[0] + rng.normal(0.0, bm_std_m)), bm_std_m)
    if spacing_m > 0:
        for k in range(1, len(s_m) - 1):
            if abs(s_m[k] % spacing_m) < 1e-6:
                bms[k] = (float(z_true_m[k] + rng.normal(0.0, bm_std_m)), bm_std_m)
    if include_end:
        last = len(s_m) - 1
        bms[last] = (float(z_true_m[last] + rng.normal(0.0, bm_std_m)), bm_std_m)
    return bms


def run_monte_carlo(
    n_trials: int = 30,
    length_m: float = 200.0,
    step_ds_m: float = 0.5,
    seed: int = 20261220,
) -> Dict:
    """对三档 IMU × 五种解算策略执行蒙特卡洛统计评测."""
    truth = generate_survey_truth(length_m=length_m, step_ds_m=step_ds_m)
    cam_cfg = CameraRigConfig()
    odo_cfg = WheelOdoConfig(step_ds_m=step_ds_m)

    modes = [
        ("forward_dr", "M1 单向实时递推 (仅起点已知)"),
        ("roundtrip_start_only", "M2 仅起点已知 + 180°掉头往返自检校"),
        ("anchored_200m", "M3 单程正推 + 首尾200m水准点附合"),
        ("roundtrip_200m", "M4 180°掉头往返 + 首尾200m水准点附合"),
        ("roundtrip_60m_cpiii", "M5 180°掉头往返 + 60m间距CPIII附合"),
    ]

    summary: Dict[str, Dict] = {}
    sample_curves: Dict[str, Dict] = {
        "s_m": np.round(truth.s_m, 2).tolist(),
        "true_settlement_mm": np.round(truth.settlement_m * 1000.0, 3).tolist(),
        "grades": {},
    }

    for grade_key, imu_grade in IMU_PRESETS.items():
        rng = np.random.default_rng(seed)
        metrics = {
            m_key: {"elev_rmse_mm": [], "elev_max_mm": [], "settle_rmse_mm": [], "time_ms": []}
            for m_key, _ in modes
        }

        for trial in range(n_trials):
            # --- 基期 t0 往返观测 ---
            fwd_t0 = simulate_traverse(
                truth.s_m, truth.z_base_m, truth.pitch_base_rad, imu_grade, cam_cfg, odo_cfg, +1, rng
            )
            bwd_t0 = simulate_traverse(
                truth.s_m,
                truth.z_base_m,
                truth.pitch_base_rad,
                imu_grade,
                cam_cfg,
                odo_cfg,
                -1,
                rng,
                init_ba_m_s2=fwd_t0.end_ba_m_s2,
            )

            # --- 复测期 t1 往返观测 ---
            fwd_t1 = simulate_traverse(
                truth.s_m, truth.z_repeat_m, truth.pitch_repeat_rad, imu_grade, cam_cfg, odo_cfg, +1, rng
            )
            bwd_t1 = simulate_traverse(
                truth.s_m,
                truth.z_repeat_m,
                truth.pitch_repeat_rad,
                imu_grade,
                cam_cfg,
                odo_cfg,
                -1,
                rng,
                init_ba_m_s2=fwd_t1.end_ba_m_s2,
            )

            # 基准点配置（基期与复测期使用同一批稳定水准控制桩）
            bm_start_t0 = make_benchmarks(truth.s_m, truth.z_base_m, 0.0, rng, include_end=False)
            bm_start_t1 = make_benchmarks(truth.s_m, truth.z_repeat_m, 0.0, rng, include_end=False)

            bm_200_t0 = make_benchmarks(truth.s_m, truth.z_base_m, 0.0, rng, include_end=True)
            bm_200_t1 = make_benchmarks(truth.s_m, truth.z_repeat_m, 0.0, rng, include_end=True)

            bm_60_t0 = make_benchmarks(truth.s_m, truth.z_base_m, 60.0, rng, include_end=True)
            bm_60_t1 = make_benchmarks(truth.s_m, truth.z_repeat_m, 60.0, rng, include_end=True)

            solvers_t0 = {
                "forward_dr": solve_forward_dr(fwd_t0, z0_m=bm_start_t0[0][0]),
                "roundtrip_start_only": solve_factor_graph(
                    fwd_t0, bm_start_t0, bwd=bwd_t0, mode_name="roundtrip_start_only", estimate_sys_pitch=True
                ),
                "anchored_200m": solve_factor_graph(
                    fwd_t0,
                    bm_200_t0,
                    bwd=None,
                    mode_name="anchored_200m",
                    estimate_sys_pitch=True,
                    estimate_wheel_scale=True,
                    total_length_truth_m=length_m,
                ),
                "roundtrip_200m": solve_factor_graph(
                    fwd_t0,
                    bm_200_t0,
                    bwd=bwd_t0,
                    mode_name="roundtrip_200m",
                    estimate_sys_pitch=True,
                    estimate_wheel_scale=True,
                    total_length_truth_m=length_m,
                ),
                "roundtrip_60m_cpiii": solve_factor_graph(
                    fwd_t0,
                    bm_60_t0,
                    bwd=bwd_t0,
                    mode_name="roundtrip_60m_cpiii",
                    estimate_sys_pitch=True,
                    estimate_wheel_scale=True,
                    total_length_truth_m=length_m,
                ),
            }

            solvers_t1 = {
                "forward_dr": solve_forward_dr(fwd_t1, z0_m=bm_start_t1[0][0]),
                "roundtrip_start_only": solve_factor_graph(
                    fwd_t1, bm_start_t1, bwd=bwd_t1, mode_name="roundtrip_start_only", estimate_sys_pitch=True
                ),
                "anchored_200m": solve_factor_graph(
                    fwd_t1,
                    bm_200_t1,
                    bwd=None,
                    mode_name="anchored_200m",
                    estimate_sys_pitch=True,
                    estimate_wheel_scale=True,
                    total_length_truth_m=length_m,
                ),
                "roundtrip_200m": solve_factor_graph(
                    fwd_t1,
                    bm_200_t1,
                    bwd=bwd_t1,
                    mode_name="roundtrip_200m",
                    estimate_sys_pitch=True,
                    estimate_wheel_scale=True,
                    total_length_truth_m=length_m,
                ),
                "roundtrip_60m_cpiii": solve_factor_graph(
                    fwd_t1,
                    bm_60_t1,
                    bwd=bwd_t1,
                    mode_name="roundtrip_60m_cpiii",
                    estimate_sys_pitch=True,
                    estimate_wheel_scale=True,
                    total_length_truth_m=length_m,
                ),
            }

            for m_key, _ in modes:
                res0 = solvers_t0[m_key]
                res1 = solvers_t1[m_key]
                err_elev_mm = (res1.z_est_m - truth.z_repeat_m) * 1000.0
                est_settle_m = res1.z_est_m - res0.z_est_m
                err_settle_mm = (est_settle_m - truth.settlement_m) * 1000.0

                metrics[m_key]["elev_rmse_mm"].append(float(np.sqrt(np.mean(err_elev_mm ** 2))))
                metrics[m_key]["elev_max_mm"].append(float(np.max(np.abs(err_elev_mm))))
                metrics[m_key]["settle_rmse_mm"].append(float(np.sqrt(np.mean(err_settle_mm ** 2))))
                metrics[m_key]["time_ms"].append(float(res1.solve_time_ms))

                if trial == 0:
                    sample_curves["grades"].setdefault(grade_key, {})[m_key] = {
                        "elev_err_mm": np.round(err_elev_mm, 3).tolist(),
                        "est_settlement_mm": np.round(est_settle_m * 1000.0, 3).tolist(),
                    }

        grade_summary = {"label_zh": imu_grade.label_zh, "modes": {}}
        for m_key, m_label in modes:
            grade_summary["modes"][m_key] = {
                "label_zh": m_label,
                "elev_rmse_mm": round(float(np.mean(metrics[m_key]["elev_rmse_mm"])), 2),
                "elev_max_mm": round(float(np.mean(metrics[m_key]["elev_max_mm"])), 2),
                "settle_rmse_mm": round(float(np.mean(metrics[m_key]["settle_rmse_mm"])), 2),
                "solve_time_ms": round(float(np.mean(metrics[m_key]["time_ms"])), 2),
            }
        summary[grade_key] = grade_summary

    return {
        "config": {
            "length_m": length_m,
            "step_ds_m": step_ds_m,
            "n_trials": n_trials,
            "sys_pitch_bias_deg": cam_cfg.sys_pitch_bias_deg,
            "wheel_scale_err_pct": odo_cfg.scale_error_rel * 100.0,
        },
        "summary": summary,
        "sample_curves": sample_curves,
    }


def print_markdown_report(report: Dict) -> None:
    cfg = report["config"]
    print(
        f"\n### 200 m 测段蒙特卡洛高程传递与跨期沉降评测 ({cfg['n_trials']} 次随机试验均值)\n"
        f"- 步长 `{cfg['step_ds_m']} m`，未标出系统性俯仰残差 `{cfg['sys_pitch_bias_deg']}°`，"
        f"轮径误差 `+{cfg['wheel_scale_err_pct']:.2f}%`，含前/后单侧阴影视觉退化区与过缝冲击外点\n"
    )
    print("| IMU 选型等级 | 解算与平差策略 | 单期高程 RMSE (mm) | 单期最大误差 (mm) | 跨期沉降 RMSE (mm) | 求解耗时 (ms) |")
    print("| :--- | :--- | :---: | :---: | :---: | :---: |")
    for _, g_data in report["summary"].items():
        g_name = g_data["label_zh"].split(" ")[0] + " " + g_data["label_zh"].split(" ")[1]
        for _, m_data in g_data["modes"].items():
            print(
                f"| {g_name} | {m_data['label_zh']} | "
                f"**{m_data['elev_rmse_mm']:.2f}** | {m_data['elev_max_mm']:.2f} | "
                f"**{m_data['settle_rmse_mm']:.2f}** | {m_data['solve_time_ms']:.1f} |"
            )


if __name__ == "__main__":
    results = run_monte_carlo(n_trials=30)
    out_path = Path(__file__).resolve().parent / "benchmark_results.json"
    out_path.write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
    print_markdown_report(results)
    print(f"\nSaved JSON benchmark data to: {out_path}")
