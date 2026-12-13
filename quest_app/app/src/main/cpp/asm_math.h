// Pure math of the assembly guide: vectors, rotations, the pivot solve and the rigid fit.
// No GL, no Android, no OpenXR: tests/test_assembly_math.py compiles it on the Mac against numpy.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace asmm {

struct Q {
    float x = 0, y = 0, z = 0, w = 1;
};
// ---------------------------------------------------------------- small math
struct V3 {
    float x = 0, y = 0, z = 0;
};
V3 v3(float x, float y, float z) { V3 v; v.x = x; v.y = y; v.z = z; return v; }
V3 operator+(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
V3 operator-(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
V3 operator*(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 cross(V3 a, V3 b) { return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
float norm(V3 a) { return sqrtf(dot(a, a)); }
V3 unit(V3 a) { float n = norm(a); return n > 1e-9f ? a * (1.f / n) : v3(0, 0, 0); }

struct M3 {  // row-major
    float m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
};
V3 mul(const M3& R, V3 v) {
    return v3(R.m[0] * v.x + R.m[1] * v.y + R.m[2] * v.z, R.m[3] * v.x + R.m[4] * v.y + R.m[5] * v.z,
              R.m[6] * v.x + R.m[7] * v.y + R.m[8] * v.z);
}
V3 mulT(const M3& R, V3 v) {
    return v3(R.m[0] * v.x + R.m[3] * v.y + R.m[6] * v.z, R.m[1] * v.x + R.m[4] * v.y + R.m[7] * v.z,
              R.m[2] * v.x + R.m[5] * v.y + R.m[8] * v.z);
}
M3 mmul(const M3& A, const M3& B) {
    M3 C;
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) {
            float s = 0;
            for (int k = 0; k < 3; k++) s += A.m[r * 3 + k] * B.m[k * 3 + c];
            C.m[r * 3 + c] = s;
        }
    return C;
}
M3 transpose(const M3& A) {
    M3 T;
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) T.m[r * 3 + c] = A.m[c * 3 + r];
    return T;
}
M3 from_quat(const Q& q) {
    const float x = q.x, y = q.y, z = q.z, w = q.w;
    M3 R;
    R.m[0] = 1 - 2 * (y * y + z * z); R.m[1] = 2 * (x * y - z * w);     R.m[2] = 2 * (x * z + y * w);
    R.m[3] = 2 * (x * y + z * w);     R.m[4] = 1 - 2 * (x * x + z * z); R.m[5] = 2 * (y * z - x * w);
    R.m[6] = 2 * (x * z - y * w);     R.m[7] = 2 * (y * z + x * w);     R.m[8] = 1 - 2 * (x * x + y * y);
    return R;
}
Q to_quat(const M3& R) {
    const float* m = R.m;
    Q q;
    float tr = m[0] + m[4] + m[8];
    if (tr > 0) {
        float s = sqrtf(tr + 1) * 2;
        q.w = 0.25f * s; q.x = (m[7] - m[5]) / s; q.y = (m[2] - m[6]) / s; q.z = (m[3] - m[1]) / s;
    } else if (m[0] > m[4] && m[0] > m[8]) {
        float s = sqrtf(1 + m[0] - m[4] - m[8]) * 2;
        q.w = (m[7] - m[5]) / s; q.x = 0.25f * s; q.y = (m[1] + m[3]) / s; q.z = (m[2] + m[6]) / s;
    } else if (m[4] > m[8]) {
        float s = sqrtf(1 + m[4] - m[0] - m[8]) * 2;
        q.w = (m[2] - m[6]) / s; q.x = (m[1] + m[3]) / s; q.y = 0.25f * s; q.z = (m[5] + m[7]) / s;
    } else {
        float s = sqrtf(1 + m[8] - m[0] - m[4]) * 2;
        q.w = (m[3] - m[1]) / s; q.x = (m[2] + m[6]) / s; q.y = (m[5] + m[7]) / s; q.z = 0.25f * s;
    }
    return q;
}
float angle_between(const M3& A, const M3& B) {  // rad
    M3 D = mmul(transpose(A), B);
    float c = (D.m[0] + D.m[4] + D.m[8] - 1) * 0.5f;
    return acosf(std::max(-1.f, std::min(1.f, c)));
}
// cell axes (x forward, y left, z up) to stage axes (y up) with zero yaw: the operator frame's
// XR_TO_OP transposed (foldcell/teleop/quest.py): cell x -> stage -z, y -> -x, z -> +y
M3 cell_axes() {
    M3 R;
    const float m[9] = {0, -1, 0, 0, 0, 1, -1, 0, 0};
    memcpy(R.m, m, sizeof m);
    return R;
}
M3 rot_y(float a) {
    M3 R;
    const float c = cosf(a), s = sinf(a);
    const float m[9] = {c, 0, s, 0, 1, 0, -s, 0, c};
    memcpy(R.m, m, sizeof m);
    return R;
}

// column-major 4x4 from a rotation and translation
void mat4(float* o, const M3& R, V3 t) {
    o[0] = R.m[0]; o[1] = R.m[3]; o[2] = R.m[6]; o[3] = 0;
    o[4] = R.m[1]; o[5] = R.m[4]; o[6] = R.m[7]; o[7] = 0;
    o[8] = R.m[2]; o[9] = R.m[5]; o[10] = R.m[8]; o[11] = 0;
    o[12] = t.x; o[13] = t.y; o[14] = t.z; o[15] = 1;
}
void mat4_mul(float* o, const float* a, const float* b) {
    float r[16];
    for (int c = 0; c < 4; c++)
        for (int rr = 0; rr < 4; rr++) {
            float v = 0;
            for (int k = 0; k < 4; k++) v += a[k * 4 + rr] * b[c * 4 + k];
            r[c * 4 + rr] = v;
        }
    memcpy(o, r, sizeof r);
}

// Solve A x = b (n x n, row-major), partial pivoting. False if singular.
bool solve(std::vector<double> A, std::vector<double> b, int n, std::vector<double>& x) {
    for (int c = 0; c < n; c++) {
        int p = c;
        for (int r = c + 1; r < n; r++)
            if (fabs(A[r * n + c]) > fabs(A[p * n + c])) p = r;
        if (fabs(A[p * n + c]) < 1e-12) return false;
        if (p != c) {
            for (int k = 0; k < n; k++) std::swap(A[c * n + k], A[p * n + k]);
            std::swap(b[c], b[p]);
        }
        for (int r = c + 1; r < n; r++) {
            double f = A[r * n + c] / A[c * n + c];
            for (int k = c; k < n; k++) A[r * n + k] -= f * A[c * n + k];
            b[r] -= f * b[c];
        }
    }
    x.assign(n, 0);
    for (int r = n - 1; r >= 0; r--) {
        double s = b[r];
        for (int k = r + 1; k < n; k++) s -= A[r * n + k] * x[k];
        x[r] = s / A[r * n + r];
    }
    return true;
}

// Largest eigenvector of a symmetric 4x4 (Jacobi).
void eig4_max(double N[4][4], double v[4]) {
    double V[4][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
    for (int sweep = 0; sweep < 50; sweep++) {
        double off = 0;
        for (int p = 0; p < 4; p++)
            for (int q = p + 1; q < 4; q++) off += N[p][q] * N[p][q];
        if (off < 1e-20) break;
        for (int p = 0; p < 4; p++)
            for (int q = p + 1; q < 4; q++) {
                if (fabs(N[p][q]) < 1e-30) continue;
                double th = (N[q][q] - N[p][p]) / (2 * N[p][q]);
                double t = (th >= 0 ? 1 : -1) / (fabs(th) + sqrt(th * th + 1));
                double c = 1 / sqrt(t * t + 1), s = t * c;
                for (int k = 0; k < 4; k++) {
                    double a = N[k][p], b = N[k][q];
                    N[k][p] = c * a - s * b;
                    N[k][q] = s * a + c * b;
                }
                for (int k = 0; k < 4; k++) {
                    double a = N[p][k], b = N[q][k];
                    N[p][k] = c * a - s * b;
                    N[q][k] = s * a + c * b;
                }
                for (int k = 0; k < 4; k++) {
                    double a = V[k][p], b = V[k][q];
                    V[k][p] = c * a - s * b;
                    V[k][q] = s * a + c * b;
                }
            }
    }
    int best = 0;
    for (int i = 1; i < 4; i++)
        if (N[i][i] > N[best][best]) best = i;
    for (int k = 0; k < 4; k++) v[k] = V[k][best];
}

struct Pose {
    V3 p;
    Q q;
};

struct Pivot {
    bool ok = false;
    V3 P, o;  // stage point, grip-frame offset
    float rms_mm = 0, spread_deg = 0;
    int n = 0;
};

Pivot solve_pivot(const std::vector<Pose>& smp) {
    Pivot pv;
    pv.n = (int)smp.size();
    if (smp.size() < 20) return pv;
    std::vector<M3> Rs;
    for (auto& s : smp) Rs.push_back(from_quat(s.q));
    for (auto& R : Rs) pv.spread_deg = std::max(pv.spread_deg, angle_between(Rs[0], R) * 57.2958f);
    std::vector<double> A(36, 0), b(6, 0), x;
    for (size_t i = 0; i < smp.size(); i++) {
        double Ai[3][6];
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) Ai[r][c] = Rs[i].m[r * 3 + c];
            for (int c = 0; c < 3; c++) Ai[r][3 + c] = r == c ? -1 : 0;
        }
        const double p[3] = {smp[i].p.x, smp[i].p.y, smp[i].p.z};
        for (int r = 0; r < 6; r++) {
            for (int c = 0; c < 6; c++)
                for (int k = 0; k < 3; k++) A[r * 6 + c] += Ai[k][r] * Ai[k][c];
            for (int k = 0; k < 3; k++) b[r] += Ai[k][r] * -p[k];
        }
    }
    if (!solve(A, b, 6, x)) return pv;
    pv.o = v3((float)x[0], (float)x[1], (float)x[2]);
    pv.P = v3((float)x[3], (float)x[4], (float)x[5]);
    double ss = 0;
    for (size_t i = 0; i < smp.size(); i++) {
        V3 p = smp[i].p;
        V3 d = mul(Rs[i], pv.o) + p - pv.P;
        ss += dot(d, d);
    }
    pv.rms_mm = (float)sqrt(ss / smp.size()) * 1000;
    pv.ok = pv.spread_deg >= 15 && norm(pv.o) < 0.25f && pv.rms_mm < 5;
    return pv;
}

// With a known tip offset, a short capture (little tilt) is the mean of the tip positions.
float fit(const std::vector<V3>& c, const std::vector<V3>& w, M3& R, V3& T, std::vector<float>& resid) {
    const size_t n = c.size();
    V3 cc, cw;
    for (size_t i = 0; i < n; i++) cc = cc + c[i], cw = cw + w[i];
    cc = cc * (1.f / n);
    cw = cw * (1.f / n);
    if (n == 2) {
        M3 A = cell_axes();
        V3 a = mul(A, c[1] - c[0]), b = w[1] - w[0];
        float ya = atan2f(-a.z, a.x), yb = atan2f(-b.z, b.x);  // heading in the stage's horizontal plane
        R = mmul(rot_y(yb - ya), A);
    } else {
        double Sm[3][3] = {{0}};
        for (size_t i = 0; i < n; i++) {
            V3 a = c[i] - cc, b = w[i] - cw;
            const float av[3] = {a.x, a.y, a.z}, bv[3] = {b.x, b.y, b.z};
            for (int r = 0; r < 3; r++)
                for (int k = 0; k < 3; k++) Sm[r][k] += av[r] * bv[k];
        }
        double N[4][4] = {
            {Sm[0][0] + Sm[1][1] + Sm[2][2], Sm[1][2] - Sm[2][1], Sm[2][0] - Sm[0][2], Sm[0][1] - Sm[1][0]},
            {Sm[1][2] - Sm[2][1], Sm[0][0] - Sm[1][1] - Sm[2][2], Sm[0][1] + Sm[1][0], Sm[2][0] + Sm[0][2]},
            {Sm[2][0] - Sm[0][2], Sm[0][1] + Sm[1][0], -Sm[0][0] + Sm[1][1] - Sm[2][2], Sm[1][2] + Sm[2][1]},
            {Sm[0][1] - Sm[1][0], Sm[2][0] + Sm[0][2], Sm[1][2] + Sm[2][1], -Sm[0][0] - Sm[1][1] + Sm[2][2]}};
        double q[4];
        eig4_max(N, q);
        Q qq;
        qq.w = (float)q[0]; qq.x = (float)q[1]; qq.y = (float)q[2]; qq.z = (float)q[3];
        R = from_quat(qq);
    }
    T = cw - mul(R, cc);
    double ss = 0;
    resid.clear();
    for (size_t i = 0; i < n; i++) {
        V3 d = mul(R, c[i]) + T - w[i];
        resid.push_back(norm(d) * 1000);
        ss += dot(d, d);
    }
    return (float)sqrt(ss / n);
}

}  // namespace asmm
