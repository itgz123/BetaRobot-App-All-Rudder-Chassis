/**
 * @file test_chassis_qp_alloc.c
 * @brief appdrvlib_chassis_qp_alloc 主机端自检（4 舵轮）
 *
 * 检查：
 *   1) QP 有解时 Jᵀx = W，约束不激活时退化为最小范数解；
 *   2) QP 无解时回退解满足 Jᵀx = s·W（s = wrench_scale），且每轮摩擦圆
 *      （内接八边形顶点/边）与驱动行力上限都不越界；
 *   3) 摩擦圆相位：0°/90° 方向能拿到 100% μN；某轮 N=0 时该轮不出力；
 *   4) 驱动行力上限会先于摩擦圆起作用的场景。
 *
 * 编译见同目录 test_chassis_qp_alloc.sh（gcc，-std=c2x，DAQP 单精度）。
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "lib_chassis.h"
#include "appdrvlib_chassis_qp_alloc.h"

#define TEST_RADIUS 0.05025f
#define TEST_MU 0.7f
#define TEST_FMAX 125.5f
#define TEST_PI 3.14159265358979323846f

static LibChassisInstance_s s_inst;

static void test_build_inst(void)
{
    LibChassisConfig_s cfg = {0};
    const float hl = 0.1535f;
    const float hw = 0.1535f;
    const float px[4] = {hl, -hl, -hl, hl};
    const float py[4] = {hw, hw, -hw, -hw};

    cfg.num = 4;
    for (uint8_t i = 0u; i < 4u; i++)
    {
        cfg.wheel[i].x = px[i];
        cfg.wheel[i].y = py[i];
        cfg.wheel[i].mount_angle = 0.0f;
        cfg.wheel[i].roller_angle = TEST_PI * 0.5f;
        cfg.wheel[i].radius = TEST_RADIUS;
        cfg.wheel[i].kind = LIB_CHASSIS_WHEEL_RUDDER;
    }
    if (LibChassisInit(&s_inst, &cfg) != 0)
    {
        printf("FAIL: LibChassisInit\n");
    }
}

/* 重建 J 并验证等式/约束；返回失败数 */
static int test_check(const char *name, const float steer_deg[4], const float n[4],
                      float wx, float wy, float wz, int expect_feasible, float expect_scale)
{
    LibChassisState_s st = {0};
    for (uint8_t i = 0u; i < 4u; i++)
    {
        st.steer_angle[i] = steer_deg[i] * TEST_PI / 180.0f;
    }

    AppDrvLibChassisQpAllocOutput_s out;
    vector3_t w = {.x = wx, .y = wy, .z = wz};
    int fails = 0;

    if (AppDrvLibChassisQpAllocSolve(&st, n, w, &out) != 0)
    {
        printf("FAIL %-22s solve returned error\n", name);
        return 1;
    }
    if ((expect_feasible >= 0) && ((int)out.qp_feasible != expect_feasible))
    {
        printf("FAIL %-22s qp_feasible=%u expect=%d\n", name, (unsigned)out.qp_feasible, expect_feasible);
        fails++;
    }
    if ((expect_scale >= 0.0f) && (fabsf(out.wrench_scale - expect_scale) > 2e-3f))
    {
        printf("FAIL %-22s wrench_scale=%.4f expect=%.4f\n", name, out.wrench_scale, expect_scale);
        fails++;
    }

    /* Jᵀx 应等于 scale·W */
    LibChassisState_s st2 = st;
    if (LibChassisBuildRows(&s_inst, &st2) != 0)
    {
        printf("FAIL %-22s LibChassisBuildRows\n", name);
        return fails + 1;
    }
    float xr[8] = {0};
    for (uint8_t i = 0u; i < 4u; i++)
    {
        xr[i] = out.torque.wheel_torque[i] / TEST_RADIUS;
        xr[4u + i] = out.torque.lateral_force[i];
    }
    float wr[3] = {0.0f, 0.0f, 0.0f};
    for (uint8_t r = 0u; r < s_inst.row_num; r++)
    {
        const vector3_t *jr = &s_inst.jacobian[r];
        const uint8_t wheel = s_inst.row_wheel[r];
        const float f = (s_inst.row_lateral[r] != 0u) ? xr[4u + wheel] : xr[wheel];
        wr[0] += jr->x * f;
        wr[1] += jr->y * f;
        wr[2] += jr->z * f;
    }
    const float want[3] = {wx * out.wrench_scale, wy * out.wrench_scale, wz * out.wrench_scale};
    for (uint8_t c = 0u; c < 3u; c++)
    {
        const float scale = fmaxf(1.0f, fabsf(want[c]));
        if (fabsf(wr[c] - want[c]) > 2e-3f * scale)
        {
            printf("FAIL %-22s W[%u] out=%.4f want=%.4f\n", name, (unsigned)c, wr[c], want[c]);
            fails++;
        }
    }

    /* 每轮约束：驱动上限 + 摩擦圆（八边形）+ 圆本身 */
    const float apothem = cosf(TEST_PI / 8.0f);
    for (uint8_t i = 0u; i < 4u; i++)
    {
        const float d = xr[i];
        const float l = xr[4u + i];
        const float fn = (n[i] > 0.0f) ? n[i] : 0.0f;
        const float mu_n = TEST_MU * fn;

        if (fabsf(d) > TEST_FMAX + 1e-3f)
        {
            printf("FAIL %-22s wheel %u |d|=%.3f > Fmax\n", name, (unsigned)i, fabsf(d));
            fails++;
        }
        for (uint8_t k = 0u; k < 8u; k++)
        {
            const float theta = ((float)k + 0.5f) * (2.0f * TEST_PI / 8.0f);
            const float val = cosf(theta) * d + sinf(theta) * l;
            if (val > mu_n * apothem + 2e-3f)
            {
                printf("FAIL %-22s wheel %u face %u val=%.3f > %.3f\n",
                       name, (unsigned)i, (unsigned)k, val, mu_n * apothem);
                fails++;
            }
        }
        if (hypotf(d, l) > mu_n + 2e-3f)
        {
            printf("FAIL %-22s wheel %u |f|=%.3f > muN=%.3f\n",
                   name, (unsigned)i, hypotf(d, l), mu_n);
            fails++;
        }
    }

    if (fails == 0)
    {
        printf("PASS %-22s feas=%u scale=%.4f Wout=(%.2f, %.2f, %.2f)\n",
               name, (unsigned)out.qp_feasible, out.wrench_scale, wr[0], wr[1], wr[2]);
    }
    return fails;
}

int main(void)
{
    test_build_inst();

    const AppDrvLibChassisQpAllocConfig_s cfg = {
        .mu = TEST_MU,
        .wheel_force_max_n = TEST_FMAX,
    };
    if (AppDrvLibChassisQpAllocInit(&s_inst, &cfg) != 0)
    {
        printf("FAIL: QP init\n");
        return 1;
    }

    const float n_nom[4] = {34.3f, 34.3f, 34.3f, 34.3f};
    const float n_high[4] = {200.0f, 200.0f, 200.0f, 200.0f};
    const float n_two[4] = {34.3f, 34.3f, 0.0f, 0.0f};
    const float a0[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    const float a45[4] = {45.0f, 45.0f, 45.0f, 45.0f};

    int fails = 0;
    fails += test_check("Fx=10 (feasible)", a0, n_nom, 10.0f, 0.0f, 0.0f, 1, 1.0f);
    fails += test_check("Mz=5 (feasible)", a0, n_nom, 0.0f, 0.0f, 5.0f, 1, 1.0f);
    fails += test_check("Fy=50 @45deg", a45, n_nom, 0.0f, 50.0f, 0.0f, 1, 1.0f);
    fails += test_check("Fx=200 (friction)", a0, n_nom, 200.0f, 0.0f, 0.0f, 0, 0.4802f);
    fails += test_check("Mz=100 (friction)", a0, n_nom, 0.0f, 0.0f, 100.0f, 0, 0.2084f);
    fails += test_check("Fx=700 (Fmax)", a0, n_high, 700.0f, 0.0f, 0.0f, 0, 0.7171f);
    fails += test_check("two wheels N=0", a0, n_two, 20.0f, 0.0f, 0.0f, 1, 1.0f);

    if (fails != 0)
    {
        printf("QP allocator host test: %d FAIL\n", fails);
        return 1;
    }
    printf("QP allocator host test: ALL PASS\n");
    return 0;
}
