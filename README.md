# 动联小车无靶标（自然特征）沉降测量技术资料库

本仓库用于归档动联小车去人工靶标化（基于自然特征识别定位 + 前后 180° 视觉/IMU/轮式里程计多源紧耦合）的技术调研、通用数学设计、仿真平差代码原型与辅助工具。

## 一、 核心技术文档索引

1. **[铁路与公路通用底座：前后 180° 视觉 + IMU + 里程计高程传递与全局双向平差设计](docs/viwo_elevation_adjustment_foundation.md)**
   - 局部水准世界系、共基板传感器系与等里程关键帧状态空间定义
   - 前后 180° 非重叠斜下视视觉对称约束机理（俯仰变化与车体微跳动正交解耦推导）
   - 事后全局双向稀疏因子图（7 类残差方程 + Huber 鲁棒核 + 180° 掉头正反推自检校消斜坡机理）
   - 200 m 测段 30 轮蒙特卡洛仿真结果与三档 IMU 硬件选型定标结论
2. **[无靶标动联小车（前后视觉 + IMU + 里程计）沉降测量技术调研与开源系统笔记](docs/targetless_settlement_trolley_guide.md)**
   - 铁路（轨道板缝/螺栓群/钢轨轮廓）与公路（车道线边界/伸缩缝/路面网格差分）自然特征评估
   - 可拆卸支架离线标定与硬件实施避坑 SOP
   - 主流开源系统原型清单（`MINS`、`OpenVINS`、`PL-VIWO`、`VIW-Fusion`、`OpenMVIS`、`iKalibr`、`OpenCorr` 等）与代表性文献

## 二、 通用高程传递仿真与双向因子图平差代码原型 (`prototype/`)

- [`prototype/simulator.py`](prototype/simulator.py)：前后 180° 双相机 + 三档真实指标 IMU（消费级 / 高精工业级 / 战术级）+ 从动轮编码器物理仿真器，内置复合沉降剖面、单侧阴影视觉退化区与过缝冲击毛刺模拟。
- [`prototype/estimator.py`](prototype/estimator.py)：基于 `scipy.sparse` 的稀疏阻尼高斯-牛顿全局双向因子图求解器（单次 200 m 往返全局平差耗时 ~120 ms）。
- [`prototype/run_benchmark.py`](prototype/run_benchmark.py)：200 m 测段 30 轮蒙特卡洛统计精度评测脚本（输出 [`prototype/benchmark_results.json`](prototype/benchmark_results.json)）。
- [`tests/test_foundation.py`](tests/test_foundation.py)：解析雅可比矩阵中心差分校验、单基准点 180° 掉头自检校测试与跨期沉降漏斗恢复单元测试。

```bash
# 运行单元测试与 200m 蒙特卡洛精度评测
python3 -m pytest -v tests/test_foundation.py
python3 prototype/run_benchmark.py
```

## 三、 辅助工具 (`tools/`)

- **[Antigravity 网页版中文汉化套件（Chrome/Edge 扩展 + 油猴脚本）](tools/antigravity-web-cn/README.md)**
