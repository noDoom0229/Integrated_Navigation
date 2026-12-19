# LiDAR–IMU 融合在自动驾驶鲁棒定位中的作用与实现

## 1. 引言

自动驾驶需要连续、准确的位姿[1]。单一传感器做不到这一点：GNSS 在隧道和城市峡谷中并不总是可用；IMU 积分会漂移；LiDAR 点云本身不是地图中的位姿，缺乏结构时也会失效[2]。本文讨论二者融合，主案例为 LIO-SAM，对照为 FAST-LIO2。

## 2. 技术原理

### 2.1 测量特点

定位估计状态，包括位姿、速度和 IMU 偏置[2]。IMU 输出角速度和比力，静止时仍含重力分量；积分可得短时运动，但偏置和噪声会累积[3][4]。LiDAR 距离为往返时间乘光速再除以 2，点云需配准后才是位姿[3]。IMU 可做短时预测和去畸变，LiDAR 可抑制漂移[5]。

### 2.2 融合原理

运动信息用于预测，外部观测用于校正；LiDAR 长时间失效时，不确定性会继续增加[2]。EKF 递推当前状态，适合高频估计[1][3]。因子图联合优化多个状态，便于接入 GPS 和回环[1][4]。紧耦合把 IMU 测量和激光观测放进同一个估计问题[5]。

### 2.3 LIO-SAM

状态含姿态、位置、速度和偏置。因子为 IMU 预积分、激光里程计、GPS 和回环[4]。IMU 用于去畸变和配准初值；引言确认了这一用途，方法正文未写全逐点实现[4]。关键帧与局部子关键帧匹配，激光结果帮助估计偏置[4]。回环因子一节指出，GPS 高程误差可接近 100 m[4]。

### 2.4 FAST-LIO2

IMU 前向传播做预测，反向传播按逐点时刻去畸变；原始点直接配到地图，残差为点到局部平面的距离；状态由迭代卡尔曼滤波更新，地图由 ikd-Tree 维护[6]。

## 3. 分析与讨论

LIO-SAM 用因子图优化多状态，FAST-LIO2 递推更新当前状态[4][6]。后者比较前者时关闭了回环[6]。

以下为 Shan 等的实验[4]。Campus 中 GPS 很少可用，后半段没有 GPS；LIO-GPS 无法闭环，回环消除了漂移。Park 只在开阔区域使用 GPS，LIO-GPS 因高度漂移无法闭环。Amsterdam 存在桥下特征少、地面缺失、约 20% 时间的阳光误检和 GPS 中断；LOAM、LIOM、LIO-odom 失败，LIO-GPS 也无法闭环。表 II 中该序列 LIO-GPS 为 1.21 m，LIO-SAM 为 0.17 m。

融合仍受退化、IMU 漂移、外参标定、时间同步、算力和长期漂移限制[2][3][6]。

## 4. 结论

IMU 与 LiDAR 需要融合，因为前者会漂移，后者依赖环境结构。因子图便于联合多源约束，迭代卡尔曼滤波适合高频更新。上述限制使融合仍无法完全消除定位误差。

## 参考文献

[1] C. Cadena et al., “Past, present, and future of simultaneous localization and mapping: Toward the robust-perception age,” *IEEE Trans. Robot.*, vol. 32, no. 6, pp. 1309–1332, 2016.

[2] J. Zhu, H. Li, and T. Zhang, “Camera, LiDAR, and IMU based multi-sensor fusion SLAM: A survey,” *Tsinghua Sci. Technol.*, vol. 29, no. 2, pp. 415–429, 2024.

[3] Z. Fan et al., “LiDAR, IMU, and camera fusion for simultaneous localization and mapping: A systematic review,” *Artif. Intell. Rev.*, vol. 58, Art. no. 174, 2025.

[4] T. Shan et al., “LIO-SAM: Tightly-coupled lidar inertial odometry via smoothing and mapping,” in *Proc. IEEE/RSJ IROS*, 2020, pp. 5135–5142.

[5] E. Muhammed and A. Shaker, “LiDAR-based SLAM: A review of algorithmic modules and LiDAR-inertial integration architectures,” *Sensors*, vol. 26, no. 19, Art. no. 6141, 2026.

[6] W. Xu et al., “FAST-LIO2: Fast direct LiDAR-inertial odometry,” *IEEE Trans. Robot.*, vol. 38, no. 4, pp. 2053–2073, 2022.
