# LiDAR–IMU 融合在自动驾驶鲁棒定位中的作用与实现

## 1. 引言

自动驾驶需要连续、准确的位姿。Cadena 等将 SLAM 表述为同时估计状态并构建环境模型[1]。单一传感器难以同时做到高频、连续和长期稳定：GNSS 在隧道和城市峡谷中并不总是可用；IMU 积分会漂移；LiDAR 在缺乏结构的环境中会失效，且点云本身不是地图中的位姿[2]。本文讨论 LiDAR–IMU 融合，主案例为 LIO-SAM，对照为 FAST-LIO2。

## 2. 技术原理

### 2.1 LiDAR 和 IMU 的测量特点

定位估计的是状态，包括位姿、速度和 IMU 偏置[2]。IMU 输出角速度和比力；静止时加速度计仍含重力分量。积分可得短时运动变化，但偏置和噪声会累积[3][4]。LiDAR 主动测距，距离为往返时间乘光速再除以 2；点云需配准后才能形成位姿[3]。长走廊、开阔场地会削弱几何约束[3]。IMU 更新快，可做预测和去畸变，但没有全局位置参考；LiDAR 可抑制漂移，但受退化、畸变和回波影响[5]。

### 2.2 多传感器融合的基本原理

运动信息用于预测，外部观测用于校正。预测后不确定性增大，可靠观测后减小；LiDAR 长时间失效时，不确定性会继续增加[2]。EKF 保留当前状态和协方差，适合高频递推[1][3]。因子图保存多个状态并联合优化，便于接入 GPS 和回环[1][4]。松耦合中，IMU 多用于预处理，激光校正不直接修正偏置；紧耦合把 IMU 测量和激光观测放进同一个估计问题[5]。

### 2.3 LIO-SAM 的融合实现

LIO-SAM 的状态含姿态、位置、速度和偏置。四类因子为 IMU 预积分、激光里程计、GPS 和回环[4]。IMU 预积分用于去畸变和配准初值；引言确认了这一用途，方法正文未写全逐点实现[4]。关键帧与固定数量的子关键帧做局部匹配，激光结果帮助估计偏置[4]。GPS 和回环改善长期一致性。回环因子一节指出，GPS 高程误差可接近 100 m[4]。

### 2.4 FAST-LIO2 的技术路线

FAST-LIO2 用迭代卡尔曼滤波：IMU 前向传播做预测，反向传播按逐点时刻补偿畸变，原始点直接配到地图，残差为点到局部平面的距离，地图由 ikd-Tree 增量维护[6]。速度提升主要来自去掉特征提取和 ikd-Tree；精度主要来自原始点配准和更大局部地图。地图过大时，错误匹配可能抵消收益[6]。

## 3. 分析与讨论

### 3.1 两种融合路线的比较

LIO-SAM 用因子图联合优化多状态，FAST-LIO2 递推更新当前状态[4][6]。FAST-LIO2 与 LIO-SAM 比较时关闭了回环模块[6]。

### 3.2 实际环境中的定位挑战

以下为 Shan 等的实验结果[4]。Campus：GPS 很少可用且多数时候不准确，过滤后只在少数开阔区域可用，后半段没有 GPS。LIO-GPS 在失去后续绝对校正后无法闭环，LIO-SAM 靠回环消除漂移。Park：作者只在开阔区域使用 GPS；缺少可靠绝对高程时，LIO-GPS 出现高度漂移，回环用于消除该漂移。Amsterdam：桥下特征少，地面缺失，直射阳光约占采集时间的 20% 并造成误检，GPS 间歇中断。LOAM、LIOM 和 LIO-odom 未能给出有意义结果；LIO-GPS 因高度漂移无法闭环。表 II 中，Amsterdam 上 LIO-GPS 为 1.21 m，LIO-SAM 为 0.17 m。

### 3.3 现有方法的局限性

退化环境会削弱激光约束[3][6]。IMU 偏置和积分误差仍在[2]。外参标定和时间同步误差会进入融合[3]。算力限制地图规模；里程计长距离仍可能漂移[3][4][6]。

## 4. 结论

IMU 高频但会漂移，LiDAR 有几何约束但依赖环境，因此需要融合。因子图便于联合多源约束，迭代卡尔曼滤波适合高频更新当前状态。退化、偏置、标定、同步、算力和长期漂移使融合仍无法完全消除定位误差。

## 参考文献

[1] C. Cadena et al., “Past, present, and future of simultaneous localization and mapping: Toward the robust-perception age,” *IEEE Trans. Robot.*, vol. 32, no. 6, pp. 1309–1332, 2016.

[2] J. Zhu, H. Li, and T. Zhang, “Camera, LiDAR, and IMU based multi-sensor fusion SLAM: A survey,” *Tsinghua Sci. Technol.*, vol. 29, no. 2, pp. 415–429, 2024.

[3] Z. Fan et al., “LiDAR, IMU, and camera fusion for simultaneous localization and mapping: A systematic review,” *Artif. Intell. Rev.*, vol. 58, Art. no. 174, 2025.

[4] T. Shan et al., “LIO-SAM: Tightly-coupled lidar inertial odometry via smoothing and mapping,” in *Proc. IEEE/RSJ IROS*, 2020, pp. 5135–5142.

[5] E. Muhammed and A. Shaker, “LiDAR-based SLAM: A review of algorithmic modules and LiDAR-inertial integration architectures,” *Sensors*, vol. 26, no. 19, Art. no. 6141, 2026.

[6] W. Xu et al., “FAST-LIO2: Fast direct LiDAR-inertial odometry,” *IEEE Trans. Robot.*, vol. 38, no. 4, pp. 2053–2073, 2022.
