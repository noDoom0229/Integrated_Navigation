# LiDAR–IMU 融合在自动驾驶鲁棒定位中的作用与实现

## 1. 引言

自动驾驶需要连续、准确的位姿。Cadena 等将 SLAM 定义为估计机器人状态并构建环境模型[1]。单一传感器难以同时满足高频、连续和长期稳定定位的要求：GNSS 在隧道和城市峡谷中存在多路径问题；低成本 IMU 受噪声和偏置影响，难以用于长期定位；LiDAR 在缺少结构的环境中可能失效[2]。本文讨论 LiDAR–IMU 融合，主案例为 LIO-SAM，对照为 FAST-LIO2。

## 2. 技术原理

### 2.1 测量特点

SLAM 估计位置、姿态、速度和传感器偏置。IMU虽然可给出短时位姿变化，但会随时间漂移[3]。LIO-SAM 将 IMU 的角速度和加速度建模为含偏置、噪声和重力的测量[4]。LiDAR 距离等于往返时间乘以光速再除以 2。位姿由点云经扫描匹配得到。由此发现二者可以互补：IMU 用于预测和去畸变，LiDAR 的几何约束用于限制惯性漂移[5]。

### 2.2 融合原理

融合先用运动信息预测当前状态，再用外部观测校正预测结果。卡尔曼滤波把 IMU 等传感器的递推结果作为先验，把 GPS、相机或 LiDAR 的测量用于更新，后验作为定位输出。EKF 按预测和更新两步递推当前状态；在线性化点较准确且不一致性得到处理时，它仍可达到较高精度。因子图把不同测量写成因子，并联合估计多个状态，回环约束可用来恢复轨迹一致性。紧耦合把 IMU 测量和 LiDAR 约束放进同一个状态估计问题，使两类信息共同修正状态。

### 2.3 LIO-SAM

状态包括姿态、位置、速度和偏置。因子为 IMU 预积分、激光里程计、GPS 和回环。预积分用于点云去畸变，并为激光里程计提供初值。新关键帧与固定数量的子关键帧匹配，激光里程计结果用于估计 IMU 偏置。

### 2.4 FAST-LIO2

FAST-LIO2 使用 iterated Kalman filter 做紧耦合估计[6]。IMU 测量到达时进行前向传播，激光点按各自采样时刻反向传播以补偿运动畸变；随后原始点直接与地图匹配，并假定落在邻近地图点构成的局部平面上。

## 3. 分析与讨论

两条路线的核心区别在于状态维护方式：LIO-SAM 通过因子图联合优化多个状态，FAST-LIO2 则利用迭代卡尔曼滤波递推更新当前状态。二者对比时，LIO-SAM 的回环模块被关闭，滑动窗口优化等功能保持开启。

回环约束决定轨迹的长期一致性。Campus 中 GPS 间歇可用且后半段无信号，LIO-GPS 无法闭环，LIO-SAM 加入回环因子后消除了漂移。Park 中缺少可靠高程时，LIO-GPS 出现高度漂移，回环因子可消除该漂移。Amsterdam 存在特征稀疏、地面缺失、阳光误检和 GPS 中断等问题，LOAM、LIOM 和 LIO-odom 未能给出有效结果，LIO-GPS 也无法闭环；表 II 中 LIO-GPS 与 LIO-SAM 的端到端平移误差分别为 1.21 m 和 0.17 m。

融合仍受几何退化、IMU 积分漂移、外参标定和时间同步等因素限制。FAST-LIO2 在几何结构不足时无法独立工作，长距离运行也会产生漂移。

## 4. 结论

IMU 与 LiDAR 需要融合，因为 IMU 误差会累积，而 LiDAR 依赖场景结构。因子图可以组合多种约束，iterated Kalman filter 用于更新当前状态。但融合仍无法消除全部定位误差。

## 参考文献

[1] C. Cadena et al., “Past, present, and future of simultaneous localization and mapping: Toward the robust-perception age,” *IEEE Trans. Robot.*, vol. 32, no. 6, pp. 1309–1332, Dec. 2016.

[2] J. Zhu, H. Li, and T. Zhang, “Camera, LiDAR, and IMU based multi-sensor fusion SLAM: A survey,” *Tsinghua Sci. Technol.*, vol. 29, no. 2, pp. 415–429, Apr. 2024.

[3] Z. Fan, L. Zhang, X. Wang, Y. Shen, and F. Deng, “LiDAR, IMU, and camera fusion for simultaneous localization and mapping: A systematic review,” *Artif. Intell. Rev.*, vol. 58, Art. no. 174, Mar. 2025.

[4] T. Shan, B. Englot, D. Meyers, W. Wang, C. Ratti, and D. Rus, “LIO-SAM: Tightly-coupled lidar inertial odometry via smoothing and mapping,” in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, 2020, pp. 5135–5142.

[5] E. Muhammed and A. Shaker, “LiDAR-based SLAM: A review of algorithmic modules and LiDAR-inertial integration architectures,” *Sensors*, vol. 26, no. 19, Art. no. 6141, Sep. 2026.

[6] W. Xu, Y. Cai, D. He, J. Lin, and F. Zhang, “FAST-LIO2: Fast direct LiDAR-inertial odometry,” *IEEE Trans. Robot.*, vol. 38, no. 4, pp. 2053–2073, Aug. 2022.
