/*
 * 二维卫星轨道参数的迭代最小二乘估计
 *
 * 待估参数（历元 t0 = 0）：
 *   x = [y1, y2, y3, y4, b]
 * 观测值为卫星到坐标原点的距离 r = sqrt(y1^2 + y2^2)。
 * 轨道运动方程与变分方程用经典 RK4 同步积分，
 * 再按误差方程组成法方程并迭代改正初值。
 *
 * 距离观测只依赖到原点的半径。摄动加速度 b*(sin t, cos t)
 * 对轨道惯性定向的约束极弱，法方程接近秩亏。
 * 程序用对称矩阵的特征分解求 Moore-Penrose 伪逆：
 * 保留可观测模态，丢掉低于阈值的近零特征值，
 * 避免把观测噪声放大成虚假的轨道旋转。
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#define NPAR 5
#define NSTATE 4
#define NY (NSTATE + NSTATE * NPAR) /* 状态 4 维 + 敏感矩阵 4x5 */
#define MAX_ITER 20
#define RK4_HMAX 0.001
#define CONV_TOL 1.0e-6
#define EIG_REL_TOL 1.0e-12

typedef struct {
    double t;
    double r;
} Obs;

typedef struct {
    double rms;
    double max_abs;
    double bias;
    double sse;
} ResidualStats;

static void die(const char *msg) {
    fprintf(stderr, "%s\n", msg);
    exit(1);
}

/* 运动方程右函数，以及变分方程 dA/dt = F A + df/dp */
static void rhs(double t, const double y[NY], double b, double dy[NY]) {
    const double y1 = y[0];
    const double y2 = y[1];
    const double y3 = y[2];
    const double y4 = y[3];
    const double r2 = y1 * y1 + y2 * y2;
    const double r = sqrt(r2);
    const double r3 = r2 * r;
    const double r5 = r3 * r2;

    dy[0] = y3;
    dy[1] = y4;
    dy[2] = b * sin(t) - y1 / r3;
    dy[3] = b * cos(t) - y2 / r3;

    /* F = df/dy，4x4 */
    double F[NSTATE][NSTATE];
    memset(F, 0, sizeof(F));
    F[0][2] = 1.0;
    F[1][3] = 1.0;
    F[2][0] = -1.0 / r3 + 3.0 * y1 * y1 / r5;
    F[2][1] = 3.0 * y1 * y2 / r5;
    F[3][0] = 3.0 * y2 * y1 / r5;
    F[3][1] = -1.0 / r3 + 3.0 * y2 * y2 / r5;

    /* A 按行存放：y[4 + i*NPAR + j] = dy_i / dp_j */
    for (int j = 0; j < NPAR; ++j) {
        double col[NSTATE];
        for (int i = 0; i < NSTATE; ++i) {
            col[i] = y[NSTATE + i * NPAR + j];
        }
        for (int i = 0; i < NSTATE; ++i) {
            double s = 0.0;
            for (int k = 0; k < NSTATE; ++k) {
                s += F[i][k] * col[k];
            }
            dy[NSTATE + i * NPAR + j] = s;
        }
    }

    /* 力学参数 b 的非齐次项：df/db = [0, 0, sin t, cos t] */
    dy[NSTATE + 2 * NPAR + 4] += sin(t);
    dy[NSTATE + 3 * NPAR + 4] += cos(t);
}

static void rk4_step(double t, double y[NY], double h, double b) {
    double k1[NY], k2[NY], k3[NY], k4[NY], yt[NY];

    rhs(t, y, b, k1);
    for (int i = 0; i < NY; ++i) yt[i] = y[i] + 0.5 * h * k1[i];
    rhs(t + 0.5 * h, yt, b, k2);
    for (int i = 0; i < NY; ++i) yt[i] = y[i] + 0.5 * h * k2[i];
    rhs(t + 0.5 * h, yt, b, k3);
    for (int i = 0; i < NY; ++i) yt[i] = y[i] + h * k3[i];
    rhs(t + h, yt, b, k4);
    for (int i = 0; i < NY; ++i) {
        y[i] += (h / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
}

static void integrate_to(double *t, double y[NY], double t_target, double hmax, double b) {
    while (*t < t_target - 1.0e-15) {
        double h = hmax;
        if (*t + h > t_target) h = t_target - *t;
        rk4_step(*t, y, h, b);
        *t += h;
    }
    *t = t_target;
}

static void init_augmented(double y[NY], const double x[NPAR]) {
    memset(y, 0, sizeof(double) * NY);
    for (int i = 0; i < NSTATE; ++i) {
        y[i] = x[i];
        y[NSTATE + i * NPAR + i] = 1.0; /* Phi(t0) = I，对 b 的敏感初值为 0 */
    }
}

/*
 * 从 t0 积分到全部观测时刻，累加法方程
 *   N dx = u,  N = sum B^T B,  u = sum B^T l
 * 其中 B = H A，l = r_obs - r_comp。
 */
static ResidualStats accumulate_normals(const Obs *obs, int nobs, const double x[NPAR],
                                        double hmax, double N[NPAR][NPAR], double u[NPAR]) {
    double y[NY];
    double t = 0.0;
    ResidualStats st = {0.0, 0.0, 0.0, 0.0};

    init_augmented(y, x);
    memset(N, 0, sizeof(double) * NPAR * NPAR);
    memset(u, 0, sizeof(double) * NPAR);

    for (int iobs = 0; iobs < nobs; ++iobs) {
        integrate_to(&t, y, obs[iobs].t, hmax, x[4]);

        const double rc = sqrt(y[0] * y[0] + y[1] * y[1]);
        const double l = obs[iobs].r - rc;
        const double H0 = y[0] / rc;
        const double H1 = y[1] / rc;

        double B[NPAR];
        for (int j = 0; j < NPAR; ++j) {
            B[j] = H0 * y[NSTATE + 0 * NPAR + j] + H1 * y[NSTATE + 1 * NPAR + j];
        }
        for (int a = 0; a < NPAR; ++a) {
            u[a] += B[a] * l;
            for (int c = 0; c < NPAR; ++c) {
                N[a][c] += B[a] * B[c];
            }
        }

        st.sse += l * l;
        st.bias += l;
        if (fabs(l) > st.max_abs) st.max_abs = fabs(l);
    }

    st.rms = sqrt(st.sse / (double)nobs);
    st.bias /= (double)nobs;
    return st;
}

/* 仅积分状态，用于估计后的残差统计和 r(t0) 以外的检查 */
static ResidualStats residual_stats(const Obs *obs, int nobs, const double x[NPAR], double hmax) {
    double y[NY];
    double t = 0.0;
    ResidualStats st = {0.0, 0.0, 0.0, 0.0};
    init_augmented(y, x);
    for (int iobs = 0; iobs < nobs; ++iobs) {
        integrate_to(&t, y, obs[iobs].t, hmax, x[4]);
        const double rc = sqrt(y[0] * y[0] + y[1] * y[1]);
        const double l = obs[iobs].r - rc;
        st.sse += l * l;
        st.bias += l;
        if (fabs(l) > st.max_abs) st.max_abs = fabs(l);
    }
    st.rms = sqrt(st.sse / (double)nobs);
    st.bias /= (double)nobs;
    return st;
}

/* Jacobi 方法：对称 5x5 矩阵的特征分解，V 的列是特征向量 */
static void jacobi_eigen(const double Ain[NPAR][NPAR], double eval[NPAR], double V[NPAR][NPAR]) {
    double A[NPAR][NPAR];
    memcpy(A, Ain, sizeof(A));
    for (int i = 0; i < NPAR; ++i) {
        for (int j = 0; j < NPAR; ++j) V[i][j] = (i == j) ? 1.0 : 0.0;
    }

    for (int iter = 0; iter < 100; ++iter) {
        int p = 0, q = 1;
        double max_off = 0.0;
        for (int i = 0; i < NPAR; ++i) {
            for (int j = i + 1; j < NPAR; ++j) {
                if (fabs(A[i][j]) > max_off) {
                    max_off = fabs(A[i][j]);
                    p = i;
                    q = j;
                }
            }
        }
        if (max_off < 1.0e-18) break;

        const double app = A[p][p];
        const double aqq = A[q][q];
        const double apq = A[p][q];
        const double tau = (aqq - app) / (2.0 * apq);
        const double tt = (tau >= 0.0 ? 1.0 : -1.0) / (fabs(tau) + sqrt(1.0 + tau * tau));
        const double c = 1.0 / sqrt(1.0 + tt * tt);
        const double s = tt * c;

        for (int k = 0; k < NPAR; ++k) {
            if (k != p && k != q) {
                const double aik = A[k][p];
                const double akq = A[k][q];
                A[k][p] = A[p][k] = c * aik - s * akq;
                A[k][q] = A[q][k] = s * aik + c * akq;
            }
            const double vip = V[k][p];
            const double viq = V[k][q];
            V[k][p] = c * vip - s * viq;
            V[k][q] = s * vip + c * viq;
        }
        A[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
        A[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
        A[p][q] = A[q][p] = 0.0;
    }

    for (int i = 0; i < NPAR; ++i) eval[i] = A[i][i];
}

/*
 * 用法方程的伪逆求解 dx。
 * 返回保留的模态个数；dropped 记录被丢弃的特征值。
 */
static int solve_pseudoinverse(const double N[NPAR][NPAR], const double u[NPAR], double dx[NPAR],
                               double eval[NPAR], double V[NPAR][NPAR], double *dropped_eval,
                               double cov_diag_unit[NPAR]) {
    jacobi_eigen(N, eval, V);

    double emax = fabs(eval[0]);
    for (int i = 1; i < NPAR; ++i) {
        if (fabs(eval[i]) > emax) emax = fabs(eval[i]);
    }
    const double tol = EIG_REL_TOL * emax;

    memset(dx, 0, sizeof(double) * NPAR);
    memset(cov_diag_unit, 0, sizeof(double) * NPAR);
    *dropped_eval = 0.0;
    int rank = 0;

    for (int k = 0; k < NPAR; ++k) {
        if (eval[k] <= tol) {
            *dropped_eval = eval[k];
            continue;
        }
        double proj = 0.0;
        for (int i = 0; i < NPAR; ++i) proj += V[i][k] * u[i];
        const double coef = proj / eval[k];
        for (int i = 0; i < NPAR; ++i) {
            dx[i] += coef * V[i][k];
            cov_diag_unit[i] += V[i][k] * V[i][k] / eval[k];
        }
        rank++;
    }
    return rank;
}

static Obs *load_obs(const char *path, int *nobs_out) {
    FILE *fp = fopen(path, "r");
    if (!fp) {
        perror(path);
        exit(1);
    }
    int cap = 1024;
    int n = 0;
    Obs *obs = (Obs *)malloc((size_t)cap * sizeof(Obs));
    if (!obs) die("内存分配失败");

    while (fscanf(fp, "%lf %lf", &obs[n].t, &obs[n].r) == 2) {
        n++;
        if (n >= cap) {
            cap *= 2;
            Obs *tmp = (Obs *)realloc(obs, (size_t)cap * sizeof(Obs));
            if (!tmp) die("内存分配失败");
            obs = tmp;
        }
    }
    fclose(fp);
    if (n == 0) die("观测文件为空");
    *nobs_out = n;
    return obs;
}

static double epoch_range(const double x[NPAR]) {
    return sqrt(x[0] * x[0] + x[1] * x[1]);
}

int main(int argc, char **argv) {
    const char *obs_path = (argc > 1) ? argv[1] : "Obs.Dat";
    const char *out_path = (argc > 2) ? argv[2] : "OD_Result.Dat";
    const double hmax = (argc > 3) ? atof(argv[3]) : RK4_HMAX;

    int nobs = 0;
    Obs *obs = load_obs(obs_path, &nobs);

    const double e0 = 0.1;
    double x[NPAR];
    x[0] = 1.0 - e0;
    x[1] = 0.0;
    x[2] = 0.0;
    x[3] = sqrt((1.0 + e0) / (1.0 - e0));
    x[4] = 1.005e-6;

    const double x_prior[NPAR] = {x[0], x[1], x[2], x[3], x[4]};

    FILE *out = fopen(out_path, "w");
    if (!out) {
        perror(out_path);
        return 1;
    }

    fprintf(out, "卫星轨道参数最小二乘估计结果\n");
    fprintf(out, "观测文件: %s\n", obs_path);
    fprintf(out, "观测个数: %d\n", nobs);
    fprintf(out, "观测时段: %.4f  ->  %.4f\n", obs[0].t, obs[nobs - 1].t);
    fprintf(out, "历元 t0: 0\n");
    fprintf(out, "积分方法: RK4, 最大步长 %.6g\n", hmax);
    fprintf(out, "收敛条件: |r^(j+1)(t0) - r^(j)(t0)| <= %.1e\n", CONV_TOL);
    fprintf(out, "\n初始近似值\n");
    fprintf(out, "  y1(t0) = %.16e\n", x[0]);
    fprintf(out, "  y2(t0) = %.16e\n", x[1]);
    fprintf(out, "  y3(t0) = %.16e\n", x[2]);
    fprintf(out, "  y4(t0) = %.16e\n", x[3]);
    fprintf(out, "  b      = %.16e\n", x[4]);
    fprintf(out, "  r(t0)  = %.16e\n", epoch_range(x));

    fprintf(out, "\n迭代过程\n");
    fprintf(out, "%4s %16s %16s %16s %14s %14s %14s %14s %14s %6s\n",
            "iter", "rms_prior", "max_prior", "r(t0)", "dy1", "dy2", "dy3", "dy4", "db", "rank");

    double r_prev = epoch_range(x);
    int rank_final = 0;
    double dropped_final = 0.0;
    double eval_final[NPAR];
    double cov_unit[NPAR];
    int iterations = 0;
    int converged = 0;

    printf("读取 %d 个观测值，RK4 步长上限 %.6g\n", nobs, hmax);

    for (int iter = 1; iter <= MAX_ITER; ++iter) {
        double N[NPAR][NPAR], u[NPAR], dx[NPAR], V[NPAR][NPAR], eval[NPAR];
        double dropped = 0.0;
        ResidualStats prior = accumulate_normals(obs, nobs, x, hmax, N, u);
        int rank = solve_pseudoinverse(N, u, dx, eval, V, &dropped, cov_unit);

        for (int k = 0; k < NPAR; ++k) x[k] += dx[k];
        const double r_now = epoch_range(x);
        const double dr = fabs(r_now - r_prev);

        fprintf(out, "%4d %16.8e %16.8e %16.10e %14.6e %14.6e %14.6e %14.6e %14.6e %6d\n",
                iter, prior.rms, prior.max_abs, r_now,
                dx[0], dx[1], dx[2], dx[3], dx[4], rank);
        printf("iter %d: rms=%.6e  r(t0)=%.10f  |dr|=%.3e  rank=%d\n",
               iter, prior.rms, r_now, dr, rank);
        printf("        dx = [% .6e, % .6e, % .6e, % .6e, % .6e]\n",
               dx[0], dx[1], dx[2], dx[3], dx[4]);

        iterations = iter;
        rank_final = rank;
        dropped_final = dropped;
        memcpy(eval_final, eval, sizeof(eval_final));

        if (dr <= CONV_TOL) {
            converged = 1;
            break;
        }
        r_prev = r_now;
    }

    ResidualStats post = residual_stats(obs, nobs, x, hmax);
    /* 用收敛后的法方程再算一次单位权协因数，供精度评定 */
    {
        double N[NPAR][NPAR], u[NPAR], dx_check[NPAR], V[NPAR][NPAR], eval[NPAR];
        double dropped = 0.0;
        accumulate_normals(obs, nobs, x, hmax, N, u);
        rank_final = solve_pseudoinverse(N, u, dx_check, eval, V, &dropped, cov_unit);
        dropped_final = dropped;
        memcpy(eval_final, eval, sizeof(eval_final));
    }

    const double sigma0 = post.rms; /* 等权观测，单位权中误差取残差 RMS */
    const char *names[NPAR] = {"y1(t0)", "y2(t0)", "y3(t0)", "y4(t0)", "b"};

    fprintf(out, "\n收敛状态: %s\n", converged ? "已满足收敛条件" : "达到最大迭代次数");
    fprintf(out, "迭代次数: %d\n", iterations);

    fprintf(out, "\n估计结果\n");
    for (int i = 0; i < NPAR; ++i) {
        const double sigma = sigma0 * sqrt(cov_unit[i] > 0.0 ? cov_unit[i] : 0.0);
        fprintf(out, "  %-7s = % .16e    sigma = %.6e    改正量 = % .6e\n",
                names[i], x[i], sigma, x[i] - x_prior[i]);
    }
    fprintf(out, "  r(t0)   = % .16e\n", epoch_range(x));

    fprintf(out, "\n拟合残差（估计轨道）\n");
    fprintf(out, "  RMS     = %.8e\n", post.rms);
    fprintf(out, "  max|v|  = %.8e\n", post.max_abs);
    fprintf(out, "  bias    = %.8e\n", post.bias);
    fprintf(out, "  单位权中误差 sigma0 = %.8e\n", sigma0);

    fprintf(out, "\n法方程特征值\n");
    for (int i = 0; i < NPAR; ++i) {
        fprintf(out, "  lambda_%d = %.8e\n", i + 1, eval_final[i]);
    }
    fprintf(out, "  保留模态数 = %d\n", rank_final);
    fprintf(out, "  丢弃的近零特征值 = %.8e\n", dropped_final);
    fprintf(out, "\n说明\n");
    fprintf(out, "  距离观测 r=sqrt(y1^2+y2^2) 几乎不能确定轨道在惯性系中的定向。\n");
    fprintf(out, "  近零特征值对应 (y2, y3) 的整体旋转。直接求法方程的逆会把噪声\n");
    fprintf(out, "  放大成虚假旋转，迭代发散。伪逆把该不可观测组合保持在初值附近，\n");
    fprintf(out, "  其余可观测参数由观测确定。上面 y2、y3 的 sigma 是在该约束下的条件精度。\n");

    fclose(out);
    free(obs);

    printf("结果已写入 %s\n", out_path);
    printf("估计值: y1=%.12e y2=%.12e y3=%.12e y4=%.12e b=%.12e\n",
           x[0], x[1], x[2], x[3], x[4]);
    printf("残差 RMS=%.6e  max=%.6e\n", post.rms, post.max_abs);
    return converged ? 0 : 2;
}
