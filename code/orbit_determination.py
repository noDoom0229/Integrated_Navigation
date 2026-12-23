#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""二维卫星轨道参数的迭代最小二乘估计。

待估参数为历元 t0=0 的状态 [y1, y2, y3, y4] 和力学参数 b。
观测值为卫星到坐标原点的距离。运动方程和变分方程用 RK4 积分，
再组成法方程并迭代改正初值。

默认观测文件：
E:\\computer_practice\\orbit_determination\\3\\第三次作业Obs.Dat
结果写入仓库的 output/OD_Result.Dat。
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

NPAR = 5
NSTATE = 4
NY = NSTATE + NSTATE * NPAR
MAX_ITER = 20
RK4_HMAX = 0.001
CONV_TOL = 1.0e-6
EIG_REL_TOL = 1.0e-12

DEFAULT_OBS = Path(r"E:\computer_practice\orbit_determination\3\第三次作业Obs.Dat")

REPO_ROOT = Path(__file__).resolve().parent.parent
OUTPUT_DIR = REPO_ROOT / "output"
LOCAL_OBS = REPO_ROOT / "Obs.Dat"


def rhs(t: float, y: list[float], b: float, dy: list[float]) -> None:
    """运动方程，以及变分方程 dA/dt = F A + df/dp。"""
    y1, y2, y3, y4 = y[0], y[1], y[2], y[3]
    r2 = y1 * y1 + y2 * y2
    r = math.sqrt(r2)
    r3 = r2 * r
    r5 = r3 * r2

    dy[0] = y3
    dy[1] = y4
    dy[2] = b * math.sin(t) - y1 / r3
    dy[3] = b * math.cos(t) - y2 / r3

    f20 = -1.0 / r3 + 3.0 * y1 * y1 / r5
    f21 = 3.0 * y1 * y2 / r5
    f30 = 3.0 * y2 * y1 / r5
    f31 = -1.0 / r3 + 3.0 * y2 * y2 / r5

    # A 按行存放：y[4 + i*NPAR + j] = dy_i / dp_j
    for j in range(NPAR):
        c0 = y[4 + 0 * NPAR + j]
        c1 = y[4 + 1 * NPAR + j]
        c2 = y[4 + 2 * NPAR + j]
        c3 = y[4 + 3 * NPAR + j]
        dy[4 + 0 * NPAR + j] = c2
        dy[4 + 1 * NPAR + j] = c3
        dy[4 + 2 * NPAR + j] = f20 * c0 + f21 * c1
        dy[4 + 3 * NPAR + j] = f30 * c0 + f31 * c1

    # 力学参数 b 的非齐次项：df/db = [0, 0, sin t, cos t]
    dy[4 + 2 * NPAR + 4] += math.sin(t)
    dy[4 + 3 * NPAR + 4] += math.cos(t)


def rhs_state(t: float, y: list[float], b: float, dy: list[float]) -> None:
    y1, y2 = y[0], y[1]
    r2 = y1 * y1 + y2 * y2
    r = math.sqrt(r2)
    r3 = r2 * r
    dy[0] = y[2]
    dy[1] = y[3]
    dy[2] = b * math.sin(t) - y1 / r3
    dy[3] = b * math.cos(t) - y2 / r3


def rk4_step(t: float, y: list[float], h: float, b: float, n: int, deriv) -> None:
    k1 = [0.0] * n
    k2 = [0.0] * n
    k3 = [0.0] * n
    k4 = [0.0] * n
    yt = [0.0] * n

    deriv(t, y, b, k1)
    for i in range(n):
        yt[i] = y[i] + 0.5 * h * k1[i]
    deriv(t + 0.5 * h, yt, b, k2)
    for i in range(n):
        yt[i] = y[i] + 0.5 * h * k2[i]
    deriv(t + 0.5 * h, yt, b, k3)
    for i in range(n):
        yt[i] = y[i] + h * k3[i]
    deriv(t + h, yt, b, k4)
    for i in range(n):
        y[i] += (h / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i])


def integrate_to(t: float, y: list[float], t_target: float, hmax: float, b: float,
                 n: int, deriv) -> float:
    while t < t_target - 1.0e-15:
        h = hmax if t + hmax <= t_target else t_target - t
        rk4_step(t, y, h, b, n, deriv)
        t += h
    return t_target


def init_augmented(x: np.ndarray) -> list[float]:
    y = [0.0] * NY
    for i in range(NSTATE):
        y[i] = float(x[i])
        y[NSTATE + i * NPAR + i] = 1.0  # Phi(t0)=I，对 b 的敏感初值为 0
    return y


def accumulate_normals(obs: np.ndarray, x: np.ndarray, hmax: float):
    """从 t0 积分到全部观测时刻，累加法方程 N dx = u。"""
    y = init_augmented(x)
    t = 0.0
    normal = np.zeros((NPAR, NPAR))
    rhs_vec = np.zeros(NPAR)
    sse = 0.0
    bias = 0.0
    max_abs = 0.0
    nobs = obs.shape[0]

    for iobs in range(nobs):
        t_obs = float(obs[iobs, 0])
        r_obs = float(obs[iobs, 1])
        t = integrate_to(t, y, t_obs, hmax, float(x[4]), NY, rhs)

        rc = math.sqrt(y[0] * y[0] + y[1] * y[1])
        residual = r_obs - rc
        h0 = y[0] / rc
        h1 = y[1] / rc

        design = np.empty(NPAR)
        for j in range(NPAR):
            design[j] = h0 * y[4 + 0 * NPAR + j] + h1 * y[4 + 1 * NPAR + j]

        rhs_vec += design * residual
        normal += np.outer(design, design)

        sse += residual * residual
        bias += residual
        if abs(residual) > max_abs:
            max_abs = abs(residual)

    stats = {
        "rms": math.sqrt(sse / nobs),
        "max_abs": max_abs,
        "bias": bias / nobs,
        "sse": sse,
    }
    return normal, rhs_vec, stats


def residual_stats(obs: np.ndarray, x: np.ndarray, hmax: float) -> dict[str, float]:
    y = [float(x[0]), float(x[1]), float(x[2]), float(x[3])]
    t = 0.0
    sse = 0.0
    bias = 0.0
    max_abs = 0.0
    nobs = obs.shape[0]
    b = float(x[4])

    for iobs in range(nobs):
        t = integrate_to(t, y, float(obs[iobs, 0]), hmax, b, NSTATE, rhs_state)
        rc = math.sqrt(y[0] * y[0] + y[1] * y[1])
        residual = float(obs[iobs, 1]) - rc
        sse += residual * residual
        bias += residual
        if abs(residual) > max_abs:
            max_abs = abs(residual)

    return {
        "rms": math.sqrt(sse / nobs),
        "max_abs": max_abs,
        "bias": bias / nobs,
        "sse": sse,
    }


def solve_pseudoinverse(normal: np.ndarray, rhs_vec: np.ndarray):
    """对称法方程的伪逆。丢掉相对阈值以下的近零特征值。"""
    evals, evecs = np.linalg.eigh(normal)
    emax = float(np.max(np.abs(evals)))
    tol = EIG_REL_TOL * emax

    dx = np.zeros(NPAR)
    cov_unit = np.zeros(NPAR)
    rank = 0
    dropped = None
    for k in range(NPAR):
        if evals[k] <= tol:
            dropped = float(evals[k])
            continue
        coef = float(evecs[:, k] @ rhs_vec) / float(evals[k])
        dx += coef * evecs[:, k]
        cov_unit += (evecs[:, k] ** 2) / float(evals[k])
        rank += 1
    return dx, evals, rank, dropped, cov_unit


def epoch_range(x: np.ndarray) -> float:
    return math.sqrt(float(x[0]) ** 2 + float(x[1]) ** 2)


def resolve_obs_path(argv: list[str]) -> Path:
    if len(argv) > 1:
        return Path(argv[1])
    if DEFAULT_OBS.is_file():
        return DEFAULT_OBS
    if LOCAL_OBS.is_file():
        return LOCAL_OBS
    raise FileNotFoundError(
        f"找不到观测文件。已查找: {DEFAULT_OBS} 和 {LOCAL_OBS}"
    )


def load_obs(path: Path) -> np.ndarray:
    data = np.loadtxt(path)
    if data.ndim != 2 or data.shape[1] < 2:
        raise ValueError(f"观测文件格式错误: {path}")
    return data[:, :2]


def main(argv: list[str]) -> int:
    obs_path = resolve_obs_path(argv)
    out_path = Path(argv[2]) if len(argv) > 2 else OUTPUT_DIR / "OD_Result.Dat"
    hmax = float(argv[3]) if len(argv) > 3 else RK4_HMAX

    obs = load_obs(obs_path)
    nobs = obs.shape[0]

    e0 = 0.1
    x = np.array([
        1.0 - e0,
        0.0,
        0.0,
        math.sqrt((1.0 + e0) / (1.0 - e0)),
        1.005e-6,
    ])
    x_prior = x.copy()

    out_path.parent.mkdir(parents=True, exist_ok=True)

    lines: list[str] = []
    lines.append("卫星轨道参数最小二乘估计结果")
    lines.append(f"观测文件: {obs_path}")
    lines.append(f"观测个数: {nobs}")
    lines.append(f"观测时段: {obs[0, 0]:.4f}  ->  {obs[-1, 0]:.4f}")
    lines.append("历元 t0: 0")
    lines.append(f"积分方法: RK4, 最大步长 {hmax:.6g}")
    lines.append(f"收敛条件: |r^(j+1)(t0) - r^(j)(t0)| <= {CONV_TOL:.1e}")
    lines.append("")
    lines.append("初始近似值")
    lines.append(f"  y1(t0) = {x[0]:.16e}")
    lines.append(f"  y2(t0) = {x[1]:.16e}")
    lines.append(f"  y3(t0) = {x[2]:.16e}")
    lines.append(f"  y4(t0) = {x[3]:.16e}")
    lines.append(f"  b      = {x[4]:.16e}")
    lines.append(f"  r(t0)  = {epoch_range(x):.16e}")
    lines.append("")
    lines.append("迭代过程")
    lines.append(
        f"{'iter':>4} {'rms_prior':>16} {'max_prior':>16} {'r(t0)':>16} "
        f"{'dy1':>14} {'dy2':>14} {'dy3':>14} {'dy4':>14} {'db':>14} {'rank':>6}"
    )

    print(f"观测文件: {obs_path}")
    print(f"读取 {nobs} 个观测值，RK4 步长上限 {hmax:.6g}")

    r_prev = epoch_range(x)
    iterations = 0
    converged = False
    rank_final = 0
    dropped_final = None
    evals_final = None
    cov_unit = np.zeros(NPAR)

    for iteration in range(1, MAX_ITER + 1):
        normal, rhs_vec, prior = accumulate_normals(obs, x, hmax)
        dx, evals, rank, dropped, cov_unit = solve_pseudoinverse(normal, rhs_vec)
        x = x + dx
        r_now = epoch_range(x)
        dr = abs(r_now - r_prev)

        lines.append(
            f"{iteration:4d} {prior['rms']:16.8e} {prior['max_abs']:16.8e} "
            f"{r_now:16.10e} {dx[0]:14.6e} {dx[1]:14.6e} {dx[2]:14.6e} "
            f"{dx[3]:14.6e} {dx[4]:14.6e} {rank:6d}"
        )
        print(
            f"iter {iteration}: rms={prior['rms']:.6e}  "
            f"r(t0)={r_now:.10f}  |dr|={dr:.3e}  rank={rank}"
        )
        print(
            "        dx = ["
            + ", ".join(f"{v: .6e}" for v in dx)
            + "]"
        )

        iterations = iteration
        rank_final = rank
        dropped_final = dropped
        evals_final = evals

        if dr <= CONV_TOL:
            converged = True
            break
        r_prev = r_now

    post = residual_stats(obs, x, hmax)
    normal, rhs_vec, _ = accumulate_normals(obs, x, hmax)
    _, evals_final, rank_final, dropped_final, cov_unit = solve_pseudoinverse(
        normal, rhs_vec
    )

    sigma0 = post["rms"]
    names = ["y1(t0)", "y2(t0)", "y3(t0)", "y4(t0)", "b"]

    lines.append("")
    lines.append(f"收敛状态: {'已满足收敛条件' if converged else '达到最大迭代次数'}")
    lines.append(f"迭代次数: {iterations}")
    lines.append("")
    lines.append("估计结果")
    for i, name in enumerate(names):
        sigma = sigma0 * math.sqrt(cov_unit[i]) if cov_unit[i] > 0.0 else 0.0
        lines.append(
            f"  {name:<7} = {x[i]: .16e}    sigma = {sigma:.6e}    "
            f"改正量 = {x[i] - x_prior[i]: .6e}"
        )
    lines.append(f"  r(t0)   = {epoch_range(x): .16e}")
    lines.append("")
    lines.append("拟合残差（估计轨道）")
    lines.append(f"  RMS     = {post['rms']:.8e}")
    lines.append(f"  max|v|  = {post['max_abs']:.8e}")
    lines.append(f"  bias    = {post['bias']:.8e}")
    lines.append(f"  单位权中误差 sigma0 = {sigma0:.8e}")
    lines.append("")
    lines.append("法方程特征值")
    for i, value in enumerate(evals_final, start=1):
        lines.append(f"  lambda_{i} = {value:.8e}")
    lines.append(f"  保留模态数 = {rank_final}")
    if dropped_final is None:
        lines.append("  丢弃的近零特征值 = 无")
    else:
        lines.append(f"  丢弃的近零特征值 = {dropped_final:.8e}")
    lines.append("")
    lines.append("说明")
    lines.append("  距离观测 r=sqrt(y1^2+y2^2) 几乎不能确定轨道在惯性系中的定向。")
    lines.append("  近零特征值对应 (y2, y3) 的整体旋转。直接求法方程的逆会把噪声")
    lines.append("  放大成虚假旋转，迭代发散。伪逆把该不可观测组合保持在初值附近，")
    lines.append("  其余可观测参数由观测确定。上面 y2、y3 的 sigma 是在该约束下的条件精度。")

    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    print(f"结果已写入 {out_path}")
    print(
        "估计值: "
        f"y1={x[0]:.12e} y2={x[1]:.12e} y3={x[2]:.12e} "
        f"y4={x[3]:.12e} b={x[4]:.12e}"
    )
    print(f"残差 RMS={post['rms']:.6e}  max={post['max_abs']:.6e}")
    return 0 if converged else 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
