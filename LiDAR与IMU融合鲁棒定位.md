# LiDAR–IMU 融合在自动驾驶鲁棒定位中的作用与实现

## 1. 引言

自动驾驶需要连续、准确的位姿。Cadena 等将 SLAM 定义为同时估计机器人状态并构建环境模型[1]。单一传感器难以独自完成这一估计：GNSS 在隧道和城市峡谷中可能不可用或不准确，低成本 IMU 因噪声和偏置而难以支撑长期定位，LiDAR 在缺少结构时也可能失效[2]。因此，本文讨论 LiDAR 与 IMU 的融合，并以 LIO-SAM 为主案例、FAST-LIO2 为对照。

## 2. 技术原理

### 2.1 测量特点

SLAM 估计的是位置、姿态、速度和传感器偏置[2]。IMU 能在短时间内给出较准确的位姿变化，但其测量含有偏置和噪声，积分后会随时间漂移[3]；LIO-SAM 则把角速度和加速度写成包含偏置、噪声和重力的测量模型[4]。LiDAR 由往返时间乘光速再除以 2 得到距离，点云须经扫描匹配后才形成位姿[3]。二者可以互补：IMU 提供预测和去畸变所需的运动信息，LiDAR 的几何约束则用来限制惯性漂移[5]。

### 2.2 融合原理

融合先用运动信息预测当前状态，再用外部观测校正预测结果。卡尔曼滤波把 IMU 等传感器的递推结果作为先验，把 GPS、相机或 LiDAR 的测量用于更新，后验作为定位输出[2]。EKF 按预测和更新两步递推当前状态；在线性化点较准确且不一致性得到处理时，它仍可达到较高精度[1][3]。因子图把不同测量写成因子，并联合估计多个状态，回环约束可用来恢复轨迹一致性[1]。紧耦合把 IMU 测量和 LiDAR 约束放进同一个状态估计问题，使两类信息共同修正状态[5]。

### 2.3 LIO-SAM

LIO-SAM 在因子图上估计姿态、位置、速度和偏置，并用 IMU 预积分、激光里程计、GPS 和回环四类因子组织约束[4]。IMU 预积分既用于点云去畸变，也为激光里程计提供初值；新关键帧与固定数量的子关键帧匹配后，激光里程计结果又用于估计 IMU 偏置[4]。当 GPS 是唯一绝对传感器时，其高程误差可接近 100 m，回环因而对高度漂移的纠正尤为重要[4]。

### 2.4 FAST-LIO2

FAST-LIO2 使用 iterated Kalman filter 做紧耦合估计[6]。IMU 测量到达时进行前向传播，激光点按各自采样时刻反向传播以补偿运动畸变；随后原始点直接与地图匹配，并假定落在邻近地图点构成的局部平面上，地图由 ikd-Tree 增量维护[6]。

## 3. 分析与讨论

两条路线的差别主要在状态维护方式：LIO-SAM 在因子图上联合优化多个状态[4]，FAST-LIO2 用 iterated Kalman filter 递推更新当前状态[6]。FAST-LIO2 与 LIO-SAM 比较时，关闭了 LIO-SAM 的回环模块，滑动窗口优化等其他功能保持开启[6]。

Shan 等的实验表明，回到起点后的一致性还依赖回环[4]。Campus 中 GPS 很少可用，且后半段没有信号，LIO-GPS 无法闭环，LIO-SAM 靠回环消除了漂移。Park 中，作者只在开阔区域使用 GPS；缺少可靠绝对高程时，LIO-GPS 因高度漂移无法闭环。Amsterdam 同时出现桥下特征稀疏、地面缺失、约 20% 时间的阳光误检和 GPS 中断，LOAM、LIOM 和 LIO-odom 未能给出有意义结果，LIO-GPS 也无法闭环。表 II 给出该序列回到起点时的端到端平移误差：LIO-GPS 为 1.21 m，LIO-SAM 为 0.17 m。

融合仍受环境和系统条件限制。LiDAR 在缺少结构或几何退化时可能失效[2][3]，IMU 单独积分会产生无界误差[2]；多传感器融合还需要空间标定和时间标定，滤波方法对时间同步较为敏感[3]。FAST-LIO2 在视场缺少几何结构时不能单独工作，作为里程计也可能在长距离上漂移[6]。

## 4. 结论

IMU 与 LiDAR 需要融合，因为前者的积分误差会累积，后者又依赖场景结构。因子图便于把多种约束放进同一优化问题，iterated Kalman filter 便于递推更新当前状态。即便完成融合，退化、标定、同步和长期漂移仍使定位误差无法被完全消除。

## 参考文献

[1] C. Cadena et al., “Past, present, and future of simultaneous localization and mapping: Toward the robust-perception age,” *IEEE Trans. Robot.*, vol. 32, no. 6, pp. 1309–1332, Dec. 2016.

[2] J. Zhu, H. Li, and T. Zhang, “Camera, LiDAR, and IMU based multi-sensor fusion SLAM: A survey,” *Tsinghua Sci. Technol.*, vol. 29, no. 2, pp. 415–429, Apr. 2024.

[3] Z. Fan, L. Zhang, X. Wang, Y. Shen, and F. Deng, “LiDAR, IMU, and camera fusion for simultaneous localization and mapping: A systematic review,” *Artif. Intell. Rev.*, vol. 58, Art. no. 174, Mar. 2025.

[4] T. Shan, B. Englot, D. Meyers, W. Wang, C. Ratti, and D. Rus, “LIO-SAM: Tightly-coupled lidar inertial odometry via smoothing and mapping,” in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, 2020, pp. 5135–5142.

[5] E. Muhammed and A. Shaker, “LiDAR-based SLAM: A review of algorithmic modules and LiDAR-inertial integration architectures,” *Sensors*, vol. 26, no. 19, Art. no. 6141, Sep. 2026.

[6] W. Xu, Y. Cai, D. He, J. Lin, and F. Zhang, “FAST-LIO2: Fast direct LiDAR-inertial odometry,” *IEEE Trans. Robot.*, vol. 38, no. 4, pp. 2053–2073, Aug. 2022.
