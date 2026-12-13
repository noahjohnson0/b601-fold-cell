// Host driver for quest_app/app/src/main/cpp/asm_math.h (tests/test_assembly_math.py).
// stdin: "pivot N" + N lines "px py pz qx qy qz qw", or "fit N" + N lines "cx cy cz wx wy wz",
// or "axes"; one result line per command on stdout.
#include <cstdio>
#include <cstring>

#include "asm_math.h"

using namespace asmm;

int main() {
    char cmd[16];
    int n = 0;
    while (scanf("%15s", cmd) == 1) {
        if (!strcmp(cmd, "axes")) {
            M3 A = cell_axes();
            for (float v : A.m) printf("%.7f ", v);
            printf("\n");
            continue;
        }
        if (scanf("%d", &n) != 1) return 1;
        if (!strcmp(cmd, "pivot")) {
            std::vector<Pose> s(n);
            for (auto& p : s)
                if (scanf("%f %f %f %f %f %f %f", &p.p.x, &p.p.y, &p.p.z, &p.q.x, &p.q.y, &p.q.z, &p.q.w) != 7) return 1;
            Pivot v = solve_pivot(s);
            printf("%d %.7f %.7f %.7f %.7f %.7f %.7f %.5f %.4f\n", v.ok ? 1 : 0, v.P.x, v.P.y, v.P.z, v.o.x, v.o.y, v.o.z,
                   v.rms_mm, v.spread_deg);
        } else if (!strcmp(cmd, "fit")) {
            std::vector<V3> c(n), w(n);
            for (int i = 0; i < n; i++)
                if (scanf("%f %f %f %f %f %f", &c[i].x, &c[i].y, &c[i].z, &w[i].x, &w[i].y, &w[i].z) != 6) return 1;
            M3 R;
            V3 T;
            std::vector<float> res;
            float rms = fit(c, w, R, T, res);
            for (float v : R.m) printf("%.7f ", v);
            printf("%.7f %.7f %.7f %.7f\n", T.x, T.y, T.z, rms);
        }
        fflush(stdout);
    }
    return 0;
}
