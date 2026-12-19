# LiDAR–IMU 融合在自动驾驶鲁棒定位中的作用与实现

## 1. 引言

自动驾驶需要连续、准确的位姿，才能完成跟踪、避障和规划。Cadena 等将 SLAM 表述为同时估计机器人状态并构建环境模型[1]。

单一传感器难以同时做到高频、连续和长期稳定。Zhu 等指出，GNSS 在隧道和城市峡谷中并不总是可用；IMU 含噪声和偏置，难以长时间定位；LiDAR 在缺乏结构的环境中会失效[2]。IMU 积分会漂移。LiDAR 点云是雷达坐标系中的测距结果，配准之前不是车辆在地图中的位姿。

本文选择 LiDAR–IMU 融合：IMU 负责短时预测和去畸变，LiDAR 提供几何约束。主案例是 LIO-SAM，对照是 FAST-LIO2。下文实验均为原论文作者的结果。

## 2. 技术原理

### 2.1 LiDAR 和 IMU 的测量特点

定位估计的是状态。使用 IMU 后，状态通常包括位姿、速度和偏置[2]。传感器输出的是带偏置和噪声的测量。

IMU 输出角速度和比力。静止时，加速度计仍会读到与重力有关的分量。Fan 等指出，IMU 短时位姿变化较准，长期误差需要其他传感器校正[3]。测量可写成真实量加偏置和噪声[4]。积分能得到短时姿态、速度和位置变化，但误差会累积。

LiDAR 主动测距，距离等于往返时间乘光速再除以 2。点云坐标是反射点在雷达坐标系中的位置，需配准后才能形成位姿[3]。长走廊、开阔场地会使几何约束变弱[3]。扫描期间平台运动会造成点云畸变[4]。没有先验地图时，激光配准主要提供相对约束。

二者互补：IMU 更新快，可做预测、去畸变和配准初值，但没有全局位置参考；LiDAR 可抑制漂移，但受退化、畸变和回波质量影响。Muhammed 和 Shaker 指出，高频 IMU 用于去畸变、配准初始化和短时传播，LiDAR 观测限制惯性漂移[5]。

### 2.2 多传感器融合的基本原理

运动信息用于预测，外部观测用于校正。预测后不确定性通常增大，可靠观测后通常减小[2]。LiDAR 长时间失效时，即使 IMU 仍在工作，不确定性也会继续增加。

EKF 通常只保留当前状态和协方差，在当前点附近局部线性化，适合高频递推[1][3]。因子图保存多个状态，把测量写成因子并联合优化；高斯噪声下，最大后验估计等价于非线性最小二乘[1][4]。二者都能融合 LiDAR 和 IMU，差别在状态维护和优化范围。

松耦合中，IMU 多用于预测、去畸变或配准初值，激光校正不直接修正 IMU 状态和偏置[5]。紧耦合把 IMU 测量和激光观测放进同一个估计问题，激光约束可帮助估计偏置[5]。只把 IMU 当预处理、不让它进入优化，属于松耦合[4]。

### 2.3 LIO-SAM 的融合实现

LIO-SAM 的状态包含姿态、位置、速度和 IMU 偏置。四类因子是 IMU 预积分、激光里程计、GPS 和回环[4]。

IMU 预积分给出相邻状态间的相对运动。IMU 运动估计用于去畸变和配准初值；引言确认了这一用途，方法正文没有把逐点实现写全[4]。新扫描提取边缘和平面特征后，关键帧与固定数量的子关键帧做局部匹配，得到激光里程计因子[4]。IMU 与激光因子共同进入因子图，偏置与激光约束联合优化[4]。

仅用 IMU 和激光时，系统仍会漂移。GPS 提供绝对位置，回环消除回到旧区域后的累积误差。作者在回环因子一节指出，GPS 高程误差可接近 100 m[4]。GPS 和回环改善长期一致性，但不能替代局部 LiDAR–IMU 融合。

### 2.4 FAST-LIO2 的技术路线

FAST-LIO2 使用紧耦合迭代卡尔曼滤波[6]。IMU 前向传播做预测；反向传播按逐点时刻补偿畸变。系统把原始点直接配到地图，残差是点到局部平面的距离。随后迭代更新当前状态。地图由 ikd-Tree 增量维护[6]。

速度提升主要来自去掉特征提取和 ikd-Tree；精度主要来自原始点配准和更大的局部地图。地图过大时，错误匹配可能抵消收益[6]。主系统是里程计，长距离可能漂移；完全退化时无法单独工作[6]。

## 3. 分析与讨论

### 3.1 两种融合路线的比较

| 比较维度 | LIO-SAM | FAST-LIO2 |
| --- | --- | --- |
| 核心方法 | 因子图优化 | 迭代卡尔曼滤波 |
| 状态估计 | 多状态联合优化 | 递推更新当前状态 |
| 地图处理 | 关键帧及局部地图 | ikd-Tree 增量地图 |
| 主要特点 | 多种约束易于集成 | 计算效率较高 |

FAST-LIO2 比较 LIO-SAM 时关闭了回环模块[6]。引用这组对比时必须带上该条件。

### 3.2 实际环境中的定位挑战

以下为 Shan 等的实验结果[4]。LIO-GPS 使用 IMU 预积分、激光里程计和 GPS 因子；LIO-SAM 再加入回环。

Campus：建筑和树木使 GPS 很少可用，且多数时候不准确。过滤后只在少数开阔区域可用，后半段没有 GPS。GPS 可用时 LIO-GPS 可纠偏；失去后续绝对校正后，回到起点无法闭环。回环因子消除了这种漂移。表 II 端到端平移误差：LIO-GPS 6.87 m，LIO-SAM 0.12 m。

Park：作者只在开阔区域使用 GPS，以模拟困难建图。缺少可靠绝对高程时，LIO-GPS 出现高度漂移，回到起点无法闭环。回环用于消除这种漂移。表 II：LIO-GPS 2.93 m，LIO-SAM 0.04 m。

Amsterdam：桥下特征少，类似长而无特征走廊；地面缺失使平面特征减少；直射阳光约占采集时间的 20%，并造成误检；桥梁和建筑使 GPS 间歇中断。LOAM、LIOM 和 LIO-odom 未能给出有意义结果。LIO-GPS 因高度漂移无法闭环。表 II 中，LIO-GPS 为 1.21 m，LIO-SAM 为 0.17 m；前三种方法记为失败。表格数字与上述叙述分开看。

### 3.3 现有方法的局限性

环境几何退化会削弱激光约束。Fan 等指出，长隧道和开阔场地容易使 LiDAR 失效[3]。FAST-LIO2 在完全退化时无法单独工作[6]。

IMU 偏置和积分误差仍在。外部观测中断时，位置会继续偏离[2]。

外参标定误差会进入去畸变和残差；时间不同步会使测量错位。Fan 等将空间标定和时间标定视为融合前提[3]。

算力限制地图规模和更新频率。滤波较省计算，但 EKF 受线性化影响；优化能接入更多约束，负担更高[3]。里程计在长距离上仍可能漂移[4][6]。

## 4. 结论

LiDAR 和 IMU 需要融合，因为 IMU 高频但会漂移，LiDAR 有几何约束但依赖环境结构，点云本身也不是位姿。

因子图保存多个状态，便于联合优化 IMU、激光、GPS 和回环。迭代卡尔曼滤波递推更新当前状态，适合高频局部估计。

融合仍无法完全消除误差。退化、偏置、标定、同步、算力和长期漂移都会留下残余误差。GPS 和回环能改善一致性，局部定位仍依赖 LiDAR–IMU 融合。

## 参考文献

[1] C. Cadena, L. Carlone, H. Carrillo, Y. Latif, D. Scaramuzza, J. Neira, I. Reid, and J. J. Leonard, “Past, present, and future of simultaneous localization and mapping: Toward the robust-perception age,” *IEEE Trans. Robot.*, vol. 32, no. 6, pp. 1309–1332, Dec. 2016.

[2] J. Zhu, H. Li, and T. Zhang, “Camera, LiDAR, and IMU based multi-sensor fusion SLAM: A survey,” *Tsinghua Sci. Technol.*, vol. 29, no. 2, pp. 415–429, Apr. 2024.

[3] Z. Fan, L. Zhang, X. Wang, Y. Shen, and F. Deng, “LiDAR, IMU, and camera fusion for simultaneous localization and mapping: A systematic review,” *Artif. Intell. Rev.*, vol. 58, Art. no. 174, 2025.

[4] T. Shan, B. Englot, D. Meyers, W. Wang, C. Ratti, and D. Rus, “LIO-SAM: Tightly-coupled lidar inertial odometry via smoothing and mapping,” in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, 2020, pp. 5135–5142.

[5] E. Muhammed and A. Shaker, “LiDAR-based SLAM: A review of algorithmic modules and LiDAR-inertial integration architectures,” *Sensors*, vol. 26, no. 19, Art. no. 6141, 2026.

[6] W. Xu, Y. Cai, D. He, J. Lin, and F. Zhang, “FAST-LIO2: Fast direct LiDAR-inertial odometry,” *IEEE Trans. Robot.*, vol. 38, no. 4, pp. 2053–2073, Aug. 2022.
