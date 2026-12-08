// fast_kernels.cpp —— 规划/感知热核的 C ABI 实现（不依赖 Python/PyBind）。
//
// 目前实现：7-DOF DLS-IK（与 atom_skill.kinematics.ik_arm 同一套公式/seed 顺序）。
// 通过 ctypes 调用，Python 侧只传常量数组，避免 Python 版本/ABI 绑定。
//
// 编译（Windows 本地）：
//   <zig> c++ -O3 -shared -fPIC fast_kernels.cpp -o fast_kernels.dll
// 编译（PC2 Linux）：
//   <zig> c++ -O3 -shared -fPIC fast_kernels.cpp -o fast_kernels.so
//
// 数值目标：与 fast/kinematics_fast.py 的 ik_arm 差 < 1e-9 rad（见 cpp/README.md）。

#include <cmath>
#include <cstring>
#include <cstdint>

#if defined(_WIN32)
#define EXPORT __declspec(dllexport)
#else
#define EXPORT __attribute__((visibility("default")))
#endif

namespace {

constexpr double kTorsoZ = 0.1833;
constexpr double kPi = 3.141592653589793238462643383279502884;

inline double clampd(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

// ---------- 3x3 row-major ----------
inline void mul33(const double A[9], const double B[9], double C[9]) {
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            C[r * 3 + c] = A[r * 3 + 0] * B[0 * 3 + c] +
                           A[r * 3 + 1] * B[1 * 3 + c] +
                           A[r * 3 + 2] * B[2 * 3 + c];
        }
    }
}

inline void matvec3(const double A[9], const double x[3], double y[3]) {
    y[0] = A[0] * x[0] + A[1] * x[1] + A[2] * x[2];
    y[1] = A[3] * x[0] + A[4] * x[1] + A[5] * x[2];
    y[2] = A[6] * x[0] + A[7] * x[1] + A[8] * x[2];
}

inline void rot_axis(int axis, double q, double R[9]) {
    const double c = std::cos(q), s = std::sin(q);
    if (axis == 0) {            // x
        R[0] = 1; R[1] = 0;  R[2] = 0;
        R[3] = 0; R[4] = c;  R[5] = -s;
        R[6] = 0; R[7] = s;  R[8] = c;
    } else if (axis == 1) {     // y
        R[0] = c;  R[1] = 0; R[2] = s;
        R[3] = 0;  R[4] = 1; R[5] = 0;
        R[6] = -s; R[7] = 0; R[8] = c;
    } else {                    // z
        R[0] = c;  R[1] = -s; R[2] = 0;
        R[3] = s;  R[4] = c;  R[5] = 0;
        R[6] = 0;  R[7] = 0;  R[8] = 1;
    }
}

inline void rot_rpy_deg(double rx, double ry, double rz, double R[9]) {
    double Rx[9], Ry[9], Rz[9], T[9];
    rot_axis(0, rx * kPi / 180.0, Rx);
    rot_axis(1, ry * kPi / 180.0, Ry);
    rot_axis(2, rz * kPi / 180.0, Rz);
    mul33(Rz, Ry, T);
    mul33(T, Rx, R);
}

// ---------- 线性求解：Cholesky（JJt 对称正定）----------
bool chol_solve(int n, const double* A, const double* b, double* x) {
    double L[36] = {0};
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j <= i; ++j) {
            double sum = A[i * n + j];
            for (int k = 0; k < j; ++k) sum -= L[i * n + k] * L[j * n + k];
            if (i == j) {
                if (sum <= 1e-18) return false;
                L[i * n + j] = std::sqrt(sum);
            } else {
                L[i * n + j] = sum / L[j * n + j];
            }
        }
    }
    double y[6];
    for (int i = 0; i < n; ++i) {
        double sum = b[i];
        for (int k = 0; k < i; ++k) sum -= L[i * n + k] * y[k];
        y[i] = sum / L[i * n + i];
    }
    for (int i = n - 1; i >= 0; --i) {
        double sum = y[i];
        for (int k = i + 1; k < n; ++k) sum -= L[k * n + i] * x[k];
        x[i] = sum / L[i * n + i];
    }
    return true;
}

// ---------- 旋转误差 log(Rt @ Rc^T) ----------
void jacobi_eigen_sym(const double A[9], double V[9], double d[3]) {
    double a[9];
    std::memcpy(a, A, sizeof(a));
    for (int i = 0; i < 9; ++i) V[i] = (i == 0 || i == 4 || i == 8) ? 1.0 : 0.0;
    for (int iter = 0; iter < 50; ++iter) {
        int p = 0, q = 1;
        double mx = std::fabs(a[1]);
        if (std::fabs(a[2]) > mx) { mx = std::fabs(a[2]); p = 0; q = 2; }
        if (std::fabs(a[5]) > mx) { mx = std::fabs(a[5]); p = 1; q = 2; }
        if (mx < 1e-12) break;
        double app = a[p * 3 + p], aqq = a[q * 3 + q], apq = a[p * 3 + q];
        double theta = 0.5 * std::atan2(2.0 * apq, aqq - app);
        double c = std::cos(theta), s = std::sin(theta);
        for (int k = 0; k < 3; ++k) {
            double akp = a[k * 3 + p], akq = a[k * 3 + q];
            a[k * 3 + p] = c * akp - s * akq;
            a[k * 3 + q] = s * akp + c * akq;
        }
        for (int k = 0; k < 3; ++k) {
            double apk = a[p * 3 + k], aqk = a[q * 3 + k];
            a[p * 3 + k] = c * apk - s * aqk;
            a[q * 3 + k] = s * apk + c * aqk;
        }
        for (int k = 0; k < 3; ++k) {
            double vkp = V[k * 3 + p], vkq = V[k * 3 + q];
            V[k * 3 + p] = c * vkp - s * vkq;
            V[k * 3 + q] = s * vkp + c * vkq;
        }
    }
    d[0] = a[0];
    d[1] = a[4];
    d[2] = a[8];
}

void rot_error_vec(const double Rc[9], const double Rt[9], double e[3]) {
    // R_err = Rt @ Rc^T
    double Rerr[9];
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            Rerr[r * 3 + c] = Rt[r * 3 + 0] * Rc[c * 3 + 0] +
                              Rt[r * 3 + 1] * Rc[c * 3 + 1] +
                              Rt[r * 3 + 2] * Rc[c * 3 + 2];
        }
    }
    double tr = Rerr[0] + Rerr[4] + Rerr[8];
    double angle = std::acos(clampd((tr - 1.0) * 0.5, -1.0, 1.0));
    if (angle < 1e-9) {
        e[0] = 0.5 * (Rerr[7] - Rerr[5]);
        e[1] = 0.5 * (Rerr[2] - Rerr[6]);
        e[2] = 0.5 * (Rerr[3] - Rerr[1]);
        return;
    }
    if (std::fabs(kPi - angle) < 1e-5) {
        double V[9], d[3];
        jacobi_eigen_sym(Rerr, V, d);
        int best = 0;
        if (d[1] > d[best]) best = 1;
        if (d[2] > d[best]) best = 2;
        e[0] = V[0 * 3 + best] * angle;
        e[1] = V[1 * 3 + best] * angle;
        e[2] = V[2 * 3 + best] * angle;
        return;
    }
    double s = 2.0 * std::sin(angle);
    e[0] = angle * (Rerr[7] - Rerr[5]) / s;
    e[1] = angle * (Rerr[2] - Rerr[6]) / s;
    e[2] = angle * (Rerr[3] - Rerr[1]) / s;
}

// ---------- FK + 6x7 Jacobian ----------
void fk_jac(const double q[7], double waist,
            const double xyz[7][3], const int axis[7],
            const double tcp_t[3], const double tcp_R[9], int use_tcp,
            double J[42], double R_ee[9], double p_ee[3]) {
    double R[9] = {std::cos(waist), -std::sin(waist), 0,
                   std::sin(waist),  std::cos(waist), 0,
                   0, 0, 1};
    double p[3] = {0, 0, kTorsoZ};
    double origins[7][3];
    double axes[7][3];
    for (int i = 0; i < 7; ++i) {
        double Rj[9], T[9], dp[3];
        rot_axis(axis[i], q[i], Rj);
        dp[0] = R[0] * xyz[i][0] + R[1] * xyz[i][1] + R[2] * xyz[i][2];
        dp[1] = R[3] * xyz[i][0] + R[4] * xyz[i][1] + R[5] * xyz[i][2];
        dp[2] = R[6] * xyz[i][0] + R[7] * xyz[i][1] + R[8] * xyz[i][2];
        p[0] += dp[0]; p[1] += dp[1]; p[2] += dp[2];
        mul33(R, Rj, T);
        std::memcpy(R, T, sizeof(R));
        origins[i][0] = p[0]; origins[i][1] = p[1]; origins[i][2] = p[2];
        axes[i][0] = R[0 * 3 + axis[i]];
        axes[i][1] = R[1 * 3 + axis[i]];
        axes[i][2] = R[2 * 3 + axis[i]];
    }
    double pe[3] = {p[0], p[1], p[2]};
    double Re[9];
    std::memcpy(Re, R, sizeof(R));
    if (use_tcp) {
        double dp[3];
        matvec3(R, tcp_t, dp);
        pe[0] += dp[0]; pe[1] += dp[1]; pe[2] += dp[2];
        double T[9];
        mul33(R, tcp_R, T);
        std::memcpy(Re, T, sizeof(T));
    }
    for (int i = 0; i < 7; ++i) {
        double zx = axes[i][0], zy = axes[i][1], zz = axes[i][2];
        double rx = pe[0] - origins[i][0];
        double ry = pe[1] - origins[i][1];
        double rz = pe[2] - origins[i][2];
        J[0 * 7 + i] = zy * rz - zz * ry;
        J[1 * 7 + i] = zz * rx - zx * rz;
        J[2 * 7 + i] = zx * ry - zy * rx;
        J[3 * 7 + i] = zx;
        J[4 * 7 + i] = zy;
        J[5 * 7 + i] = zz;
    }
    std::memcpy(R_ee, Re, sizeof(Re));
    p_ee[0] = pe[0]; p_ee[1] = pe[1]; p_ee[2] = pe[2];
}

}  // namespace

// ---------------------------------------------------------------------------
// 对外：C ABI
// ---------------------------------------------------------------------------
extern "C" {

// 调试/验证用：旋转误差
EXPORT void atom_rot_err(const double Rc[9], const double Rt[9], double e[3])
{
    rot_error_vec(Rc, Rt, e);
}

// 调试/验证用：q_deg -> R_ee, p_ee, J
EXPORT void atom_fk(const double q_deg[7], double waist_deg,
                    const double xyz[7][3], const int axis[7],
                    const double tcp_t[3], const double tcp_R[9], int use_tcp,
                    double R_ee[9], double p_ee[3], double J[42])
{
    double q[7];
    for (int i = 0; i < 7; ++i) q[i] = q_deg[i] * kPi / 180.0;
    fk_jac(q, waist_deg * kPi / 180.0, xyz, axis, tcp_t, tcp_R, use_tcp, J, R_ee, p_ee);
}

// 返回 1=success，0=失败；q_out 为 deg。
EXPORT int atom_ik_solve(
    const double target_pose6[6],    // [x_mm,y_mm,z_mm,rx_deg,ry_deg,rz_deg]
    const double seeds_deg[4][7],    // 已按 Python 原逻辑排好（含 q_seed/q_pref/两组备选）
    int n_seeds,
    const double q_lo_deg[7], const double q_hi_deg[7],
    const double q_pref_deg[7],
    const double xyz[7][3], const int axis[7],
    const double tcp_t[3], const double tcp_R[9],
    double waist_deg,
    int use_tcp,
    int position_only,
    double pos_tol_mm, double rot_tol_deg,
    int max_iters,
    double damping, double nullspace_weight,
    double q_out[7], double* pos_err_mm, double* rot_err_deg, int* iterations)
{
    // 目标位姿
    double Rt[9], pt[3];
    rot_rpy_deg(target_pose6[3], target_pose6[4], target_pose6[5], Rt);
    pt[0] = target_pose6[0] / 1000.0;
    pt[1] = target_pose6[1] / 1000.0;
    pt[2] = target_pose6[2] / 1000.0;

    double q_lo[7], q_hi[7], q_pref[7];
    for (int i = 0; i < 7; ++i) {
        q_lo[i] = q_lo_deg[i] * kPi / 180.0;
        q_hi[i] = q_hi_deg[i] * kPi / 180.0;
        q_pref[i] = q_pref_deg[i] * kPi / 180.0;
    }

    double best_q[7] = {0};
    double best_score = 1e300, best_pos = 1e300, best_rot = 1e300;
    int best_iters = 0;
    double w_rot = position_only ? 0.0 : 0.5;

    for (int si = 0; si < n_seeds; ++si) {
        double q[7];
        for (int i = 0; i < 7; ++i) {
            q[i] = clampd(seeds_deg[si][i] * kPi / 180.0, q_lo[i], q_hi[i]);
        }
        double q_ref0[7];
        for (int i = 0; i < 7; ++i) q_ref0[i] = q[i];   // 旧版：seed0 的零空间参考是初始 seed 副本
        const double* q_ref = (si == 0) ? q_ref0 : q_pref;
        int iters_done = 0;
        double pos_err = 1e9, rot_err = 1e9;

        for (int it = 1; it <= max_iters; ++it) {
            iters_done = it;
            double J[42], Rc[9], pc[3];
            fk_jac(q, waist_deg * kPi / 180.0, xyz, axis, tcp_t, tcp_R, use_tcp, J, Rc, pc);
            double ep[3] = {pt[0] - pc[0], pt[1] - pc[1], pt[2] - pc[2]};
            pos_err = std::sqrt(ep[0] * ep[0] + ep[1] * ep[1] + ep[2] * ep[2]) * 1000.0;
            double er[3] = {0, 0, 0};
            if (position_only) {
                if (pos_err <= pos_tol_mm) {
                    for (int i = 0; i < 7; ++i) q_out[i] = q[i] * 180.0 / kPi;
                    *pos_err_mm = pos_err; *rot_err_deg = 0.0; *iterations = it;
                    return 1;
                }
            } else {
                rot_error_vec(Rc, Rt, er);
                rot_err = std::sqrt(er[0] * er[0] + er[1] * er[1] + er[2] * er[2]) * 180.0 / kPi;
                if (pos_err <= pos_tol_mm && rot_err <= rot_tol_deg) {
                    for (int i = 0; i < 7; ++i) q_out[i] = q[i] * 180.0 / kPi;
                    *pos_err_mm = pos_err; *rot_err_deg = rot_err; *iterations = it;
                    return 1;
                }
            }

            if (position_only) {
                // Je = J[:3,:], ee = ep
                double A[9] = {0};
                for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) {
                    double s = 0;
                    for (int k = 0; k < 7; ++k) s += J[r * 7 + k] * J[c * 7 + k];
                    A[r * 3 + c] = s + (r == c ? damping * damping : 0.0);
                }
                double x[3];
                if (!chol_solve(3, A, ep, x)) {
                    // 退化：跳过这一步
                    continue;
                }
                double dq_task[7], dq_null[7], dq[7];
                for (int i = 0; i < 7; ++i) {
                    dq_task[i] = J[0 * 7 + i] * x[0] + J[1 * 7 + i] * x[1] + J[2 * 7 + i] * x[2];
                    dq_null[i] = nullspace_weight * (q_ref[i] - q[i]);
                }
                // w = Je @ dq_null; x2 = solve(A, w); dq = dq_task + dq_null - Je^T x2
                double w[3] = {0};
                for (int r = 0; r < 3; ++r) {
                    double s = 0;
                    for (int k = 0; k < 7; ++k) s += J[r * 7 + k] * dq_null[k];
                    w[r] = s;
                }
                double x2[3];
                chol_solve(3, A, w, x2);
                for (int i = 0; i < 7; ++i) {
                    dq[i] = dq_task[i] + dq_null[i] -
                            (J[0 * 7 + i] * x2[0] + J[1 * 7 + i] * x2[1] + J[2 * 7 + i] * x2[2]);
                }
                double mx = 0;
                for (int i = 0; i < 7; ++i) mx = std::fmax(mx, std::fabs(dq[i]));
                if (mx > 0.25) for (int i = 0; i < 7; ++i) dq[i] *= 0.25 / mx;
                for (int i = 0; i < 7; ++i) q[i] = clampd(q[i] + dq[i], q_lo[i], q_hi[i]);
            } else {
                // ee = [ep; w_rot*er], Je = J with rows 3..5 *= w_rot
                double ee[6] = {ep[0], ep[1], ep[2], er[0] * w_rot, er[1] * w_rot, er[2] * w_rot};
                double A[36] = {0};
                for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c) {
                    double s = 0;
                    for (int k = 0; k < 7; ++k) {
                        double a = J[r * 7 + k] * (r >= 3 ? w_rot : 1.0);
                        double b = J[c * 7 + k] * (c >= 3 ? w_rot : 1.0);
                        s += a * b;
                    }
                    A[r * 6 + c] = s;
                }
                double lam = 0.01 + 0.1 * std::sqrt(ee[0] * ee[0] + ee[1] * ee[1] + ee[2] * ee[2] +
                                                    ee[3] * ee[3] + ee[4] * ee[4] + ee[5] * ee[5]);
                lam = std::fmax(0.005, std::fmin(damping, lam));
                for (int r = 0; r < 6; ++r) A[r * 6 + r] += lam * lam;
                double x[6];
                if (!chol_solve(6, A, ee, x)) continue;
                double dq_task[7], dq_null[7], dq[7];
                for (int i = 0; i < 7; ++i) {
                    double s = 0;
                    for (int r = 0; r < 6; ++r) s += J[r * 7 + i] * (r >= 3 ? w_rot : 1.0) * x[r];
                    dq_task[i] = s;
                    dq_null[i] = nullspace_weight * (q_ref[i] - q[i]);
                }
                double w[6] = {0};
                for (int r = 0; r < 6; ++r) {
                    double s = 0;
                    for (int k = 0; k < 7; ++k) s += J[r * 7 + k] * (r >= 3 ? w_rot : 1.0) * dq_null[k];
                    w[r] = s;
                }
                double x2[6];
                chol_solve(6, A, w, x2);
                for (int i = 0; i < 7; ++i) {
                    double s = 0;
                    for (int r = 0; r < 6; ++r) s += J[r * 7 + i] * (r >= 3 ? w_rot : 1.0) * x2[r];
                    dq[i] = dq_task[i] + dq_null[i] - s;
                }
                double mx = 0;
                for (int i = 0; i < 7; ++i) mx = std::fmax(mx, std::fabs(dq[i]));
                if (mx > 0.25) for (int i = 0; i < 7; ++i) dq[i] *= 0.25 / mx;
                for (int i = 0; i < 7; ++i) q[i] = clampd(q[i] + dq[i], q_lo[i], q_hi[i]);
            }
        }

        double score = pos_err + (position_only ? 0.0 : rot_err);
        if (score < best_score) {
            best_score = score;
            best_pos = pos_err;
            best_rot = position_only ? 0.0 : rot_err;
            best_iters = iters_done;
            for (int i = 0; i < 7; ++i) best_q[i] = q[i];
        }
    }

    for (int i = 0; i < 7; ++i) q_out[i] = best_q[i] * 180.0 / kPi;
    *pos_err_mm = best_pos;
    *rot_err_deg = best_rot;
    *iterations = best_iters;
    return 0;
}

}  // extern "C"
