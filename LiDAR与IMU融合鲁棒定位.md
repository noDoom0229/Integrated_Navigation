# LiDAR–IMU 融合在自动驾驶鲁棒定位中的作用与实现

## 1. 引言

自动驾驶需要连续、准确的位姿。Cadena 等将 SLAM 表述为同时估计机器人状态并构建环境模型[1]。单一传感器难以满足这一需求：GNSS 在隧道和城市峡谷中并不总是可用或准确；低成本 IMU 受噪声和偏置影响，难以支撑长时间可靠定位；LiDAR 在缺乏结构的环境中会失效[2]。本文讨论 LiDAR 与 IMU 融合，主案例为 LIO-SAM，对照为 FAST-LIO2。

## 2. 技术原理

### 2.1 测量特点

SLAM 估计状态，例如位置、姿态、速度和传感器偏置[2]。IMU 可在短时间内给出较准确的位姿变换，但存在长期漂移[3]。LIO-SAM 将 IMU 测量写为角速度和加速度，并计入偏置、噪声和重力[4]。LiDAR 距离可由往返时间乘光速再除以 2 得到。LiDAR 依靠测距和点云确定位姿，扫描匹配用于配准[3]。IMU 可用于运动预测和点云去畸变，LiDAR 的几何约束可限制惯性漂移[5]。

### 2.2 融合原理

卡尔曼滤波中，先验值通常由 IMU 等传感器递推得到，测量值来自 GPS、相机和 LiDAR，后验值作为融合后的定位输出[2]。EKF 包含运动预测和观测更新[3]。线性化点较准确并处理不一致性后，基于 EKF 的系统也可以达到很高的估计性能[1]。因子图把测量写成因子并联合估计；回环可使轨迹恢复一致性[1]。紧耦合把 IMU 测量和激光约束放进同一个状态估计问题[5]。

### 2.3 LIO-SAM

状态含姿态、位置、速度和偏置。因子为 IMU 预积分、激光里程计、GPS 和回环[4]。IMU 预积分用于点云去畸变和激光里程计初值；这一用途写在摘要和引言中，方法正文未展开逐点实现[4]。新关键帧与固定数量的子关键帧配准，激光里程计结果用于估计 IMU 偏置[4]。回环因子一节指出，GPS 高程误差可接近 100 m[4]。

### 2.4 FAST-LIO2

FAST-LIO2 使用 iterated Kalman filter[6]。IMU 测量到达时做前向传播；反向传播按激光点采样时刻补偿运动畸变[6]。原始点直接配到地图，测量模型假定点落在邻近地图点构成的局部平面上[6]。地图由 ikd-Tree 维护[6]。

## 3. 分析与讨论

LIO-SAM 在因子图上联合优化多个状态[4]；FAST-LIO2 用 iterated Kalman filter 递推更新当前状态[6]。FAST-LIO2 与 LIO-SAM 比较时，关闭了 LIO-SAM 的回环模块，滑动窗口优化等其他功能保持开启[6]。

以下为 Shan 等的实验[4]。Campus 中 GPS 很少可用，后半段没有 GPS；LIO-GPS 无法闭环，LIO-SAM 靠回环消除漂移。Park 中，作者只在开阔区域使用 GPS；缺少可靠绝对高程时，LIO-GPS 因高度漂移无法闭环。Amsterdam 存在桥下特征少、地面缺失、约 20% 时间的阳光误检和 GPS 中断；LOAM、LIOM、LIO-odom 未能给出有意义结果，LIO-GPS 也无法闭环。表 II 的指标是回到起点时的端到端平移误差：该序列 LIO-GPS 为 1.21 m，LIO-SAM 为 0.17 m。

LiDAR 在缺乏结构的环境中会失效[2]，退化几何也会使激光定位失败[3]。IMU 单独积分会产生无界误差[2]。多传感器融合需要空间标定和时间标定，滤波方法对时间同步敏感[3]。FAST-LIO2 在视场中缺少几何结构时无法单独工作，作为里程计也可能在长距离上漂移[6]。

## 4. 结论

IMU 与 LiDAR 需要融合，因为前者的积分误差会累积，后者依赖环境结构。因子图便于联合多种约束，iterated Kalman filter 用于递推更新当前状态。上述限制使融合仍无法完全消除定位误差。

## 参考文献

[1] C. Cadena et al., “Past, present, and future of simultaneous localization and mapping: Toward the robust-perception age,” *IEEE Trans. Robot.*, vol. 32, no. 6, pp. 1309–1332, 2016.

[2] J. Zhu, H. Li, and T. Zhang, “Camera, LiDAR, and IMU based multi-sensor fusion SLAM: A survey,” *Tsinghua Sci. Technol.*, vol. 29, no. 2, pp. 415–429, 2024.

[3] Z. Fan et al., “LiDAR, IMU, and camera fusion for simultaneous localization and mapping: A systematic review,” *Artif. Intell. Rev.*, vol. 58, Art. no. 174, 2025.

[4] T. Shan et al., “LIO-SAM: Tightly-coupled lidar inertial odometry via smoothing and mapping,” in *Proc. IEEE/RSJ IROS*, 2020, pp. 5135–5142.

[5] E. Muhammed and A. Shaker, “LiDAR-based SLAM: A review of algorithmic modules and LiDAR-inertial integration architectures,” *Sensors*, vol. 26, no. 19, Art. no. 6141, 2026.

[6] W. Xu et al., “FAST-LIO2: Fast direct LiDAR-inertial odometry,” *IEEE Trans. Robot.*, vol. 38, no. 4, pp. 2053–2073, 2022.
