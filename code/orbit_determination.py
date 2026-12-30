#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""二维卫星轨道参数的迭代最小二乘估计。

待估参数为历元 t0=0 的状态 [y1, y2, y3, y4] 和力学参数 b。
观测值为卫星到坐标原点的距离。运动方程和变分方程用 RK4 积分，
再组成法方程并迭代改正初值。

默认观测文件：
E:\\computer_practice\\orbit_determination\\3\\第三次作业\\Obs.Dat
估计结果写入 output/OD_Result.Dat。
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

DEFAULT_OBS = Path(r"E:\computer_practice\orbit_determination\3\第三次作业\Obs.Dat")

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
    max_time = float(obs[0, 0])
    r_min = math.inf
    r_max = -math.inf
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
            max_time = float(obs[iobs, 0])
        if rc < r_min:
            r_min = rc
        if rc > r_max:
            r_max = rc

    return {
        "rms": math.sqrt(sse / nobs),
        "max_abs": max_abs,
        "max_time": max_time,
        "bias": bias / nobs,
        "sse": sse,
        "r_min": r_min,
        "r_max": r_max,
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


def format_result(
    obs_name: str,
    obs: np.ndarray,
    hmax: float,
    x0: np.ndarray,
    state_rows: list[tuple[int, np.ndarray, float, float]],
    dx_rows: list[tuple[int, np.ndarray]],
    x: np.ndarray,
    sigma: np.ndarray,
    sigma0: float,
    post: dict[str, float],
) -> str:
    nobs = obs.shape[0]
    dt = float(obs[1, 0] - obs[0, 0]) if nobs > 1 else 0.0
    obs_min = float(np.min(obs[:, 1]))
    obs_max = float(np.max(obs[:, 1]))
    dof = nobs - NPAR
    bar = "=" * 96
    dash = "-" * 96

    lines = [
        bar,
        " 卫星轨道参数估计结果",
        bar,
        f" 观测文件      : {obs_name}",
        f" 观测值个数    : {nobs}",
        (
            f" 观测时间区间  : [{obs[0, 0]:.4f}, {obs[-1, 0]:.4f}] s ，"
            f"采样间隔 {dt:.4f} s"
        ),
        " 待估参数      : y1(t0), y2(t0), y3(t0), y4(t0), b   (t0 = 0)",
        f" 积分方法      : 定步长 RK4，步长 h = {hmax:.4f} s",
        " 收敛判据      : |r(j+1,t0) - r(j,t0)| <= 1e-06",
        "",
        " 初值（e = 0.1）：",
        (
            f"   y1 = {x0[0]:+.10f}   y2 = {x0[1]:+.10f}   "
            f"y3 = {x0[2]:+.10f}"
        ),
        f"   y4 = {x0[3]:+.10f}   b  =  {x0[4]:.6e}",
        "",
        dash,
        " 一、迭代过程",
        dash,
        "iter          y1(t0)          y2(t0)          y3(t0)          y4(t0)               b    |dr(t0)|      RMS(v)",
    ]
    for iteration, state, dr, rms in state_rows:
        dr_text = "nan" if math.isnan(dr) else f"{dr:.3e}"
        lines.append(
            f"{iteration:4d}{state[0]:16.9f}{state[1]:16.9f}{state[2]:16.9f}"
            f"{state[3]:16.9f}{state[4]:16.7e}{dr_text:>12}{rms:12.3e}"
        )
    lines.extend([
        "",
        " 各次迭代解出的改正数 dx：",
        "iter            dy1            dy2            dy3            dy4               db",
    ])
    for iteration, dx in dx_rows:
        lines.append(
            f"{iteration:4d}{dx[0]:15.4e}{dx[1]:15.4e}{dx[2]:15.4e}"
            f"{dx[3]:15.4e}{dx[4]:17.4e}"
        )
    lines.extend([
        "",
        dash,
        " 二、估计结果（历元 t0 = 0）",
        dash,
        "        参数                     估值            中误差           ",
        f"    y1(t0)       {x[0]:.10e}      {sigma[0]:.3e}     ",
        f"    y2(t0)       {x[1]:.10e}      {sigma[1]:.3e}      ",
        f"    y3(t0)       {x[2]:.10e}      {sigma[2]:.3e}     ",
        f"    y4(t0)       {x[3]:.10e}      {sigma[3]:.3e}      ",
        f"         b       {x[4]:.10e}      {sigma[4]:.3e}     ",
        "",
        f" 单位权中误差 sigma0 = {sigma0:.4e}  (n-5 = {dof})",
        f" 残差 RMS         = {post['rms']:.4e}",
        f" 残差均值(偏差)   = {post['bias']:.4e}",
        (
            f" 残差绝对值最大   = {post['max_abs']:.4e}  "
            f"(t = {post['max_time']:.2f} s)"
        ),
        f" 观测距离范围     = [{obs_min:.6f}, {obs_max:.6f}]",
        (
            f" 轨道半径范围     = [{post['r_min']:.6f}, {post['r_max']:.6f}]"
            "  (计算值)"
        ),
        "",
    ])
    return "\n".join(lines)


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
    x0 = x.copy()

    print(f"观测文件: {obs_path}")
    print(f"读取 {nobs} 个观测值，RK4 步长上限 {hmax:.6g}")

    initial = residual_stats(obs, x, hmax)
    state_rows: list[tuple[int, np.ndarray, float, float]] = [
        (0, x.copy(), math.nan, initial["rms"])
    ]
    dx_rows: list[tuple[int, np.ndarray]] = []

    r_prev = epoch_range(x)
    converged = False

    for iteration in range(MAX_ITER):
        normal, rhs_vec, _prior = accumulate_normals(obs, x, hmax)
        dx, _evals, rank, _dropped, _cov = solve_pseudoinverse(normal, rhs_vec)
        dx_rows.append((iteration, dx.copy()))
        x = x + dx
        r_now = epoch_range(x)
        dr = abs(r_now - r_prev)
        updated = residual_stats(obs, x, hmax)
        state_rows.append((iteration + 1, x.copy(), dr, updated["rms"]))
        print(
            f"iter {iteration}: rms={updated['rms']:.6e}  "
            f"r(t0)={r_now:.10f}  |dr|={dr:.3e}  rank={rank}"
        )
        if dr <= CONV_TOL:
            converged = True
            break
        r_prev = r_now

    post = residual_stats(obs, x, hmax)
    normal, _rhs_vec, _ = accumulate_normals(obs, x, hmax)
    sigma0 = math.sqrt(post["sse"] / (nobs - NPAR))
    try:
        covariance = (sigma0 ** 2) * np.linalg.inv(normal)
        sigma = np.sqrt(np.clip(np.diag(covariance), 0.0, None))
    except np.linalg.LinAlgError:
        sigma = np.full(NPAR, math.nan)

    report = format_result(
        obs_path.name,
        obs,
        hmax,
        x0,
        state_rows,
        dx_rows,
        x,
        sigma,
        sigma0,
        post,
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(report, encoding="utf-8")
    print()
    print(report, end="")
    print(f"结果已写入 {out_path}")
    return 0 if converged else 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
