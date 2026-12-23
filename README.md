# 轨道参数估计

用迭代最小二乘，由距离观测估计历元 `t0 = 0` 的轨道状态和力学参数 `b`。

## 目录

- `code/orbit_determination.py`：Python 源程序
- `output/OD_Result.Dat`：估计结果
- `Obs.Dat`：本仓库中的观测数据副本

程序默认读取：

```text
E:\computer_practice\orbit_determination\3\第三次作业Obs.Dat
```

若该路径不存在，则读取仓库根目录下的 `Obs.Dat`。也可以在命令行指定观测文件。

## 模型

二维运动方程：

```text
dy1/dt = y3
dy2/dt = y4
dy3/dt = b*sin(t) - y1 / (y1^2 + y2^2)^(3/2)
dy4/dt = b*cos(t) - y2 / (y1^2 + y2^2)^(3/2)
```

观测方程：

```text
r(t) = sqrt(y1(t)^2 + y2(t)^2)
```

初值：

```text
e = 0.1
y(t0) = [1-e, 0, 0, sqrt((1+e)/(1-e))]
b0 = 1.005e-6
```

轨道和变分方程用 RK4 积分。每次迭代组成法方程，收敛条件为

```text
|r^(j+1)(t0) - r^(j)(t0)| <= 1e-6
```

## 运行

需要 Python 3 和 NumPy。

```bash
python code/orbit_determination.py
```

指定观测文件和结果文件：

```bash
python code/orbit_determination.py "E:\computer_practice\orbit_determination\3\第三次作业Obs.Dat" output/OD_Result.Dat
```

结果写入 `output/OD_Result.Dat`。

## 数值说明

原点距离观测几乎不能确定轨道的惯性定向。法方程有一个近零特征值，直接求逆会得到虚假的轨道旋转并导致迭代发散。程序对法方程做特征分解，丢掉该不可观测模态，再改正其余参数。
