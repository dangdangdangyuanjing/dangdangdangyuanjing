# 无靶标动联小车（前后视觉 + IMU + 里程计）沉降测量技术调研与开源系统笔记

本技术资料针对**动联小车人工标志点摆放繁琐**的工程痛点，围绕**“去人工靶标（Targetless / Target-free）自然特征高精度识别定位”**以及**“前后 180° 非重叠视觉 + 可拆卸共基板 IMU + 轮式里程计”**的系统升级方案，完整汇总了铁路/公路自然特征评估、主流算法方法体系、标定实施 SOP、代表性学术论文与可直接学习的开源系统原型。

---

## 目录

1. [总体技术链路与核心矛盾拆解](#一-总体技术链路与核心矛盾拆解)
2. [铁路与公路场景自然特征可行性评估](#二-铁路与公路场景自然特征可行性评估)
3. [四大主流核心方法体系](#三-四大主流核心方法体系)
4. [可拆卸支架标定与硬件实施避坑 SOP](#四-可拆卸支架标定与硬件实施避坑-sop)
5. [主流开源系统原型清单（附学习优先级）](#五-主流开源系统原型清单附学习优先级)
6. [代表性学术文献汇总](#六-代表性学术文献汇总)
7. [团队从 0 到 1 验证与上手路线](#七-团队从-0-到-1-验证与上手路线)

---

## 一、 总体技术链路与核心矛盾拆解

### 1. 为什么去靶标后不能沿用纯前后视觉“单点硬交接”？
人工对称靶标同时承担了**绝对尺度提供、前后姿态锁死、180° 反向观测中心一致**三项功能。换成自然特征后，纯前后视觉面临三大硬壁垒：
- **180° 反向视角的自然特征失配与几何偏移**：自然三维构件（如六角螺栓、扣件、路缘石、粗糙路面）前视看正面、后视看背面，存在**自遮挡、阴影反转、反光差异和三维厚度中心偏移**，强行跨前后相机做 2D 特征点交接会引入毫米级系统偏差甚至失配。
- **俯仰角（Pitch）漂移直接放大高程误差**：沉降测量关心铅垂方向高程变化，跨距 $L$ 上的微小俯仰角误差 $\delta\theta$ 会产生 $\delta Z \approx L \cdot \delta\theta$ 的高程漂移（10 m 跨距下 $0.01^\circ$ 俯仰误差即达 $1.75\text{ mm}$）。
- **单目尺度不可观与弱纹理退化**：无已知尺寸靶标时尺度漂移，且隧道、新铺沥青路面、逆光阴影下纯视觉易断链。

### 2. 重构后的多源紧耦合技术架构
将姿态基准、尺度恢复与跨期里程对齐解耦给**前后视觉 + IMU + 轮式里程计（Multi-Camera VIWO）**：

```mermaid
flowchart TD
    subgraph S1["1. 离线精密标定 (可拆卸刚性支架)"]
        A1["前相机 + 后相机 + IMU 三位一体共基板锁死"] --> A2["拆下支架手持三维 6-DoF 充分激励采集"]
        A2 --> A3["因子图 / 连续时间联合标定 (OpenMVIS / multical / iKalibr)"]
    end

    subgraph S2["2. 在线连续轨迹与高程传递 (Multi-Cam VIWO)"]
        B1["前后相机各自同向追踪自然特征 (点 + 结构线)"] --> B4["紧耦合状态估计器 (MSCKF 滤波 或 滑动窗口因子图)"]
        B2["高精度 IMU (提供铅垂重力基准 + 抑制俯仰漂移)"] --> B4
        B3["轮式编码器 (锁死绝对尺度 + 在线轮径/外参微调)"] --> B4
    end

    subgraph S3["3. 事后全局平差与跨期沉降解算"]
        C1["双向全局平滑 + 稀疏基准点附合平差 (CPIII / 起终水准点)"] --> C3["跨期同里程高程差分输出沉降曲线"]
        C2["自然地标里程锚定 (铁路螺栓群/板缝 或 公路虚线端点/伸缩缝)"] --> C3
    end

    S1 --> S2
    S2 --> S3
```

> [!IMPORTANT]
> **工程精密测绘 vs 自动驾驶 SLAM**：沉降测量不需要毫秒级实时控制闭环，采集完一个测段（如 200 m ~ 1 km）后，在后端进行**离线双向全局优化（正向 + 反向 RTS 平滑 / 全图 Bundle Adjustment）**并附合起终点已知水准基准点，可将单向实时滤波的高程漂移再压低 **3~5 倍**。

---

## 二、 铁路与公路场景自然特征可行性评估

### 1. 铁路沿线自然特征评估
铁路是高度标准化的工业结构场景，非常适合无靶标化，但需注意“轨面高程”与“下部基础沉降”的物理区分：

| 自然特征 | 适用场景 | 几何优势 | 工程风险与应对策略 |
| :--- | :--- | :--- | :--- |
| **无砟轨道板接缝、承轨台棱边、预埋套筒** | **路基/桥梁/轨道板沉降**（首选） | 混凝土刚性体，直接反映下部基础真实沉降 | 纹理偏弱时配合低角度主动补光或点-线联合提取 |
| **扣件/道岔六角螺栓、T型螺栓** | 轨检小车近景、道岔区、固定里程桩 | 约 0.6 m 一组规律分布，有明确的**正六边形/圆形几何先验**可拟合中心 | 单颗螺栓可能松动、拧动或生锈油污；**必须采用多螺栓群组联合平差 + $2\sigma$/RANSAC 剔除异常个体**，优先结合高度图或近红外补光 |
| **钢轨轮廓（轨头下颚、轨底边、焊缝）** | 轨面平顺性、连续线特征姿态约束 | 国标截面尺寸统一，垂向与横向连续性极佳 | 钢轨下有弹性垫板且工务维修会调垫片，钢轨高程不完全等价于路基沉降；纵向存在孔径滑移，需配合扣件锁死里程 |
| **接触网立柱法兰、挡砟墙/防撞墙伸缩缝、管片手孔** | 中远景姿态约束、长距离基准 | 尺度大、抗道砟与杂草遮挡 | 适合辅助抑制小车俯仰/航向漂移及作为区间复测锚点 |

### 2. 公路场景“车道线”及沿线特征评估
- **车道线能不能直接测沉降？**
  - **结论**：车道线非常适合做**“跨期里程锚定与横向车道对齐”**，但**不适合直接作为毫米级沉降高程测点**。
  - **原因**：实线在前进方向几何退化（无纵向角点）；虚线虽有四个端角点，但热熔喷涂边缘粗糙且受轮胎磨损、脏污、重划影响，角点跨期重复定位误差通常在**数毫米至厘米级**（文献中基于道路标线的 Road-SLAM / MMS 配准精度普遍在几厘米至十余厘米）。
- **公路无靶标沉降的正确特征组合**：
  1. **平面与里程对齐层**：车道虚线端点、路面箭头角点、横向停止线（把第 $t_2$ 期与第 $t_1$ 期精确对齐到同一断面里程 $s$）。
  2. **离散刚性高程点（毫米级监测）**：桥梁伸缩缝钢边梁、混凝土路缘石（马路牙子）接缝、雨水箅子/检查井金属框边缘、防撞护栏立柱底座螺栓。
  3. **连续路面面沉降（5~10 mm 级路基/桥头跳车监测）**：不追单点，利用稠密三维重建（双目或线激光）生成路面点云 $\rightarrow$ 规则网格插值 $\rightarrow$ **高斯核卷积平滑**（滤除沥青粗集料颗粒粗糙度噪声）$\rightarrow$ 多期高程网格面差分。

---

## 三、 四大主流核心方法体系

### 1. 多传感器紧耦合状态估计（Multi-Camera VIWO）
- **核心分工**：
  - **前后相机不再强求跨相机匹配同一自然点**，而是前视在前向连续帧间同向追踪、后视在后向连续帧间同向追踪，通过刚体标定外参在后端联合约束小车 6-DoF 位姿（前视放射发散与后视向内汇聚对俯仰角形成对称强约束）。
  - **IMU** 提供全局铅垂重力方向基准，桥接短时视觉退化并压制长距离俯仰漂移。
  - **轮式里程计** 解决地面车辆匀速直线运动时的 VIO 尺度不可观问题，并提供极窄的帧间像素预测窗口，防止扣件/虚线等重复纹理误匹配。
- **主流实现流派**：
  - **滤波派（MSCKF / 流形插值）**：代表为 `MINS`、`OpenVINS`、`PL-VIWO`，计算轻量、天然支持多异步无重叠相机与在线自标定。
  - **因子图优化派（GTSAM / Ceres）**：代表为 `VIW-Fusion`、`Ground-Fusion`，便于在事后把全线关键帧、地面局部平面约束、非完整运动学约束（NHC）、零速修正（ZUPT）及稀疏水准控制点（CPIII）统一放进全局因子图做双向平差。

### 2. 自然特征亚像素定位方法
1. **灰度相关亚像素配准（2D-DIC / IC-GN）**：利用 ZNCC 初值 + 反向组合高斯-牛顿（IC-GN）与双三次 B 样条插值，在同向帧间或主动照明表面可达 **0.01 ~ 0.05 像素**定位精度。
2. **深度学习 ROI + 刚体几何先验亚像素拟合**：轻量检测/分割框出螺栓或接缝 $\rightarrow$ Steger / Zernike 矩提取亚像素边缘 $\rightarrow$ RANSAC + 加权最小二乘拟合正六边形/圆/正交直线交点 $\rightarrow$ 多目标群组 $2\sigma$ 平差剔除异常点（实测螺栓中心精度可达 **0.06 ~ 0.35 mm**）。
3. **跨光照深度特征匹配 + 特征度量精化（Featuremetric Refinement）**：跨天/跨季复测时，用 `SuperPoint + LightGlue` 获取抗光照粗匹配，再用 `Pixel-Perfect SfM` 在深度特征图上做多视图特征度量优化，拉回亚像素级重定位精度。

---

## 四、 可拆卸支架标定与硬件实施避坑 SOP

针对**“支架可整体拆下标定，再装回小车”**的工程条件，务必执行以下规范：

### 1. 硬件与机械四条红线
1. **三位一体共基板**：**前相机 + 后相机 + IMU** 必须刚性锁死在同一个可拆卸金属支架上（切勿把 IMU 留在小车底盘上）。这样支架装回小车即便有微小角度偏差，也不会改变相机光轴与 IMU 铅垂重力基准的标定关系。
2. **支架与车体重复定位**：支架底座与车架之间采用**精密定位销（一圆销 + 一菱形销）**或运动学定位槽，保证拆装后相对轮式里程计的外参重复性。
3. **镜头物理锁死并点胶**：调好工作距离焦距与光圈后，**必须锁紧镜头螺钉并用紫外胶/螺纹胶封死**（镜片微动导致主点 $c_y$ 偏移 0.5 像素就会引发系统性高程斜坡漂移）。
4. **微秒级硬同步与传感器选型门槛**：
   - 必须使用 **MCU / FPGA 硬触发**同步全局快门（Global Shutter）前后相机、IMU 与编码器时间戳（同步误差 $< 50\,\mu\text{s}$），严禁依赖系统软件时间戳。
   - **IMU 门槛**：避免使用消费级低端 MEMS（如 MPU6050），建议选用**战术级/高精工业级 MEMS IMU**（陀螺零偏稳定性 $\le 1\text{--}3^\circ/\text{h}$，加计零偏亚 mg 级）或光纤陀螺（FOG）。
   - **主动补光**：斜下视拍轨枕/路面建议配 **850 nm 近红外补光灯 + 窄带滤光片**，大幅消除户外树影、晴阴天光照干扰与快门拖影。

### 2. 拆下支架离线标定标准流程（SOP）
1. **环境设置**：室内充足照明，相机固定曝光时间压低至 **$2\text{--}4\text{ ms}$** 消除运动模糊；前后放置 AprilGrid / AprilTag 标定板（用 `multical` 或 `OpenMVIS`），或在丰富纹理室内用无靶标 `iKalibr`。
2. **采集动作（60~90 秒）**：平放静置 3~5 秒 $\rightarrow$ 手持支架围绕 **Roll、Pitch、Yaw 三轴旋转**及**三维平移**做平滑充分的“8 字”复合激励 $\rightarrow$ 放回静置 3 秒。
3. **质量验收硬指标**：
   - 重投影误差 **$< 0.2\text{ pixel}$**；
   - 独立重复标定两次，相机-IMU 旋转外参一致性 **$< 0.03^\circ$**、平移一致性 **$< 1\text{--}2\text{ mm}$**。
4. **铁路直轨装车后的“180° 掉头正反推检校法”**：
   - 针对铁路小车无法走“8 字”转弯的特点，在 20~30 m 稳定轨段**正推一次、原地抬车掉头 180° 反推回起点一次**，系统性俯仰残差会正负对称张口，既可直接取均值抵消系统误差，也能精确反算出残余俯仰零位补偿角。

---

## 五、 主流开源系统原型清单（附学习优先级）

### A. 多传感器融合定位主框架（相机 + IMU + 轮式里程计）

| 开源项目 | 仓库链接 | 核心特性与借鉴价值 | 优先级 |
| :--- | :--- | :--- | :--- |
| **MINS** | https://github.com/rpng/mins | 特拉华大学 RPNG（OpenVINS 团队，*JFR 2025*）出品。**原生支持任意数量非重叠相机 + IMU + 轮式编码器**（及 LiDAR/GNSS），支持全传感器**在线时空外参与轮径标定**，且**内置多传感器仿真器**，买硬件前即可仿真评估前后视觉高程精度。 | ⭐⭐⭐⭐⭐（首选原型） |
| **OpenVINS** | https://github.com/rpng/open_vins | 滤波派多相机 VIO 工业级标杆，文档与数学推导极其详尽（含 *MIMC-VINS* 非重叠多相机在线标定），是读懂 MINS 的最佳基础。 | ⭐⭐⭐⭐⭐ |
| **PL-VIWO** | https://github.com/Happy-ZZX/PL-VIWO | 2025 开源的**点特征 + 结构线特征紧耦合 VIWO 系统**，带运动一致性外点剔除，极适合借鉴钢轨边缘与公路车道线的线特征状态更新写法。 | ⭐⭐⭐⭐⭐ |
| **VIW-Fusion** | https://github.com/TouchDeeper/VIW-Fusion | 基于 `VINS-Fusion`（Ceres 非线性图优化）扩展的视觉-IMU-轮速计系统，含轮速辅助初始化、平面约束及相机-IMU-轮速在线外参/轮径标定。 | ⭐⭐⭐⭐ |
| **Ground-Fusion / Ground-Fusion++** | https://github.com/SJTU-ViSYS/Ground-Fusion 及 https://github.com/sjtuyinjie/Ground-Fusion2 | 上海交大开源地面小车抗退化多源融合系统（ICRA 2024 / IROS 2025），配套车轮打滑/视觉退化数据集 `M3DGR` 及轮式 SLAM 汇总索引 [awesome-wheel-slam](https://github.com/sjtuyinjie/awesome-wheel-slam)。 | ⭐⭐⭐⭐ |

### B. 前后非重叠相机 + IMU + 里程计标定开源库

| 开源项目 | 仓库链接 | 适用阶段与核心亮点 |
| :--- | :--- | :--- |
| **OpenMVIS** | https://github.com/openmvis/openmvis | **支架离线标定首选**。GTSAM 因子图多相机-多 IMU 标定工具箱，`pip install pymvis` 即可安装，自带 `roundtrip` 闭环标定自检与报告输出。 |
| **multical** | https://github.com/zhixy/multical | 基于 `Kalibr` 扩展，支持前后各放一块不同 ID 的 AprilTag 板（无需测两板相对位姿），一次三维激励同时标出 180° 反向前后相机与 IMU 时空外参。 |
| **iKalibr** | https://github.com/Unsigned-Long/iKalibr | *IEEE T-RO 2025*，**完全无标定板（Targetless）**的连续时间 B 样条多传感器时空标定框架，支持无重叠多相机 + IMU 一次性联标。 |
| **CamOdoCal** | https://github.com/hengli/camodocal | ETH 经典库，**支架装回小车后**无需标定板，推车走一段结合轮式里程计自动完成无重叠多相机与车体手眼标定。 |

### C. 自然特征亚像素配准与跨期重定位开源库

| 开源项目 | 仓库链接 | 适用任务 |
| :--- | :--- | :--- |
| **OpenCorr** | https://github.com/vincentjzy/OpenCorr | C++ 开源 2D/3D 数字图像相关（DIC）库，内置成熟的 **IC-GN 亚像素配准、双三次 B 样条插值、SIFT 引导初值**，可直接移植做局部自然纹理 0.01 像素级追踪。 |
| **hloc + LightGlue** | https://github.com/cvg/Hierarchical-Localization 及 https://github.com/cvg/LightGlue | 跨昼夜、跨季节、抗阴影变化的自然特征重定位工业级标准管线，适合多期沉降复测之间的里程锚定与场景匹配。 |
| **pixel-perfect-sfm** | https://github.com/cvg/pixel-perfect-sfm | *ICCV 最佳学生论文*，在深度特征粗匹配之上通过多视图特征度量对齐（Featuremetric BA）将自然特征点与位姿精化至**亚像素级**。 |

---

## 六、 代表性学术文献汇总

### 1. 无靶标视觉位移/变形测量基础与综述
1. **自然靶标（螺栓/螺母）vs 人工靶标实测对比**：Feng, D., Feng, M. Q., Ozer, E., & Fukuda, Y. (2015). *A Vision-Based Sensor for Noncontact Structural Displacement Measurement*. **Sensors**, 15(7), 16557–16575. https://www.mdpi.com/1424-8220/15/7/16557
2. **离轴 2D-DIC（IC-GN 算法）铁路桥无靶标挠度测量**：Pan, B., Tian, L., & Song, X. (2016). *Real-time, non-contact and targetless measurement of vertical deflection of bridges using off-axis digital image correlation*. **NDT & E International**, 79, 73–80.
3. **野外环境误差机理综述**：Zhuang, Y., et al. (2022). *A Review of Computer Vision-Based Structural Deformation Monitoring in Field Environments*. **Sensors**, 22(10), 3789. https://www.mdpi.com/1424-8220/22/10/3789
4. **移动相机与无靶标视觉测量最新综述（2026）**：*Vision-Based Displacement Measurement for Structural Health Monitoring...* **Buildings**, 16(13), 2659, 2026. https://www.mdpi.com/2075-5309/16/13/2659
5. **自然边缘参考 + 分层 NCC 弱纹理追踪（2026）**：*A Target-Free Vision-Based Method for Measuring Girder Rigid-Body Displacement Under Long-Distance Imaging Conditions*. **Infrastructures**, 11(5), 161, 2026. https://www.mdpi.com/2412-3811/11/5/161

### 2. 铁路螺栓/扣件高精度无靶标定位与多源融合
6. **轨检小车六角螺栓几何先验拟合 + 多螺栓 $2\sigma$ 群组平差（2026）**：*Point Cloud-Based Measurement of Switch Rail-to-Sleeper Relative Longitudinal Displacement...* **Machines**, 14(9), 992, 2026. https://www.mdpi.com/2075-1702/14/9/992
7. **铁科院团队：跨视场扣件螺栓亚毫米中心拟合与配对有效性评估（2026）**：Gou, Y., Wang, L., Hou, Z., & Wang, F. (2026). *Cross-View Measurement of Adjacent Fastener Bolt Spacing in Railway Turnouts Using Dual DLP Sensors Without Overlapping Fields of View*. **Sensors**, 26(12), 3943. https://www.mdpi.com/1424-8220/26/12/3943
8. **LiDAR + 相机融合的铁路桥无靶标三维位移测量**：Lee, S., Kim, H., & Sim, S.-H. (2022). *Nontarget-based displacement measurement using LiDAR and camera*. **Automation in Construction**.
9. **DIC 测量钢轨与无砟轨道板垂向变形**：Gallou, M., et al. (2018). *The application of track deflection measurements made by the video gauge*. **Proceedings of the ICE - Transport**, 173(4), 245–257.

### 3. 公路标线定位精度边界与多期路面沉降检测
10. **多期移动扫描规则网格 + 高斯卷积平滑检测 5~15 mm 城市道路沉降**：*Subsidence Detection for Urban Roads Using Mobile Laser Scanner Data*. **Remote Sensing**, 14(9), 2240, 2022. https://www.mdpi.com/2072-4292/14/9/2240
11. **道路标线 SLAM 与移动测绘控制点配准**：Jeong, J., Cho, Y., & Kim, A. (2017). *Road-SLAM: Road marking based SLAM with lane-level accuracy*. **IEEE IV 2017**.
12. **多传感器与轮速在线标定紧耦合理论**：
    - Lee, W., et al. (2020). *Visual-Inertial-Wheel Odometry with Online Calibration*. **IROS 2020**.
    - Lee, W., Geneva, P., Chen, C., & Huang, G. (2025). *MINS: Efficient and Robust Multisensor-aided Inertial Navigation System*. **Journal of Field Robotics**, 42(7), 3252–3284.

---

## 七、 团队从 0 到 1 验证与上手路线

1. **阶段一（纯软件仿真摸底，1 周）**：跑通 `rpng/MINS` 自带的多传感器仿真器，按小车实际前后相机安装俯仰角、基线和拟选型 IMU 噪声指标建模，仿真评估 100~300 m 直道推行的高程闭合差，用数据敲定 IMU 与编码器选型等级。
2. **阶段二（可拆卸支架离线标定验证，1~2 周）**：将前相机、后相机、IMU 刚性共板锁死（镜头点胶锁紧）并接入硬同步触发板，使用 `OpenMVIS` 或 `multical` 完成手持 6-DoF 标定，验证两次独立标定旋转外参重复性 $< 0.03^\circ$。
3. **阶段三（100~200 m 实测段水准真值对标，2~3 周）**：融合前后视觉 + IMU + 轮式里程计（结合 `PL-VIWO` 点线特征与离线双向因子图平滑 + 起终点稀疏控制点附合），在铁路/公路试验段做正反推往返测试，与二等水准仪真值逐点比对。
4. **阶段四（跨期自然地标里程锚定闭环）**：在铁路接入扣件螺栓群/板缝识别锚定里程，在公路接入车道虚线端点/伸缩缝锚定里程与路面网格平滑差分，形成完整的“少靶标/无靶标”动联沉降作业流程。
