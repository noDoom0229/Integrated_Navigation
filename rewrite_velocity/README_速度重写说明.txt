本次重写说明
============

目的：
不再使用原 GNSSUpdate.m 里的速度更新代码，改为按课程讲义 Part 7 自己实现 GNSS 速度观测更新。

需要改的文件（只改作业工作副本 KF-GINS-Matlab-HW，不要改原始 KF-GINS-Matlab-main）：
1. 新增 GNSSVelUpdate.m
2. 修改 GNSSUpdate.m：删掉原来的速度更新部分，只保留位置更新
3. 修改 kf_gins.m：位置更新之后，如果打开速度开关，再调用 GNSSVelUpdate

运行顺序：
位置更新 -> 速度更新 -> 误差反馈

注意：
1. 调用 GNSSVelUpdate 之前，GNSS 数据必须已经重排成：
   时间, 纬经高, 位置STD, 速度, 速度STD
2. 杆臂为 0 时，姿态、陀螺零偏、比例因子相关项会自动变成 0，但代码仍按讲义保留这些项
3. 结果继续输出到 result_posvel，不要覆盖 result_pos
