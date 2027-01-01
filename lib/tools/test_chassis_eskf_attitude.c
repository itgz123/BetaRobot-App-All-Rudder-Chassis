/**
 * @file test_chassis_eskf_attitude.c
 * @brief 静置初始倾角误差收敛测试（验证重力方向 H 与 F_vθ 符号）
 *
 * 真值水平静止，初始 q 故意给 roll=+0.05rad、pitch=-0.03rad 的误差。
 * 只开重力方向量测（轮速/正解均无效，不走加速度门控），3s 后 roll/pitch
 * 必须明显收敛；若 H=[h]× 或注入右乘符号写反，误差会发散。
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "chassis_eskf_config.h"

#define TILT_DT 0.002f
#define TILT_G 9.80665f
#define TILT_STEPS 1500 /* 3s */

int main(void)
{
    LIB_CHASSIS_ESKF_INSTANCE_DEF(tilt_eskf, 4, 4);
    LibChassisConfig_s geometry = {.num = 4};
    for (int i = 0; i < 4; ++i)
    {
        geometry.wheel[i] = (LibChassisWheel_s){.kind = LIB_CHASSIS_WHEEL_RUDDER, .radius = 0.05025f,
            .x = i == 0 || i == 3 ? 0.1535f : -0.1535f, .y = i < 2 ? 0.1535f : -0.1535f, .roller_angle = M_PI_2};
    }
    LibChassisEskfConfig_s cfg = ChassisEskfConfig(&geometry);
    cfg.gravity_mps2 = TILT_G;
    if (LibChassisEskfInit(&tilt_eskf, &cfg) != 0)
    {
        fprintf(stderr, "init failed\n");
        return 1;
    }

    const euler_t init_err = {.roll = 0.05f, .pitch = -0.03f, .yaw = 0.0f};
    const quaternion_t q_seed = Lib_Math_EulerToQuat(init_err);
    const float init_norm = sqrtf(init_err.roll * init_err.roll + init_err.pitch * init_err.pitch);

    float final_roll = 0.0f, final_pitch = 0.0f;
    int seed_once = 1;
    for (int k = 0; k < TILT_STEPS; k++)
    {
        const LibImuPreproc_Output_s imu = {.acc = {0, 0, TILT_G}, .valid = 1u, .fresh = 1u,
            .tilt_meas_ok = 1u, .r_inflate = 1.0f, .dt = TILT_DT};
        const LibChassisState_s state = {0};
        const uint8_t valid[4] = {0};
        LibChassisEskfInput_s in = {.imu = &imu, .chassis_state = &state, .wheel_valid = valid};
        in.has_q_seed = (uint8_t)seed_once;
        in.q_seed = q_seed;
        seed_once = 0;

        LibChassisEskfUpdate(&tilt_eskf, &in, TILT_DT);
        const LibChassisEskfData_s d = LibChassisEskfGetData(&tilt_eskf);
        if ((k % 250) == 0 || k == TILT_STEPS - 1)
        {
            printf("t=%.2fs roll=%+.5f pitch=%+.5f norm=%.5f valid=%u upd=%u gate=%u\n", (float)k * TILT_DT, d.euler.roll, d.euler.pitch,
                   sqrtf(d.euler.roll * d.euler.roll + d.euler.pitch * d.euler.pitch), (unsigned)d.valid, (unsigned)d.update_ok, (unsigned)d.acc_gate_on);
        }
        final_roll = d.euler.roll;
        final_pitch = d.euler.pitch;
    }

    const float final_norm = sqrtf(final_roll * final_roll + final_pitch * final_pitch);
    printf("initial tilt norm=%.5f rad, final=%.5f rad (ratio %.3f)\n", init_norm, final_norm, final_norm / init_norm);

    int fail = 0;
    if (!isfinite(final_roll) || !isfinite(final_pitch))
        fail = 1;
    if (final_norm > 0.8f * init_norm)
    {
        printf("FAIL: tilt did not converge\n");
        fail = 1;
    }
    if (fabsf(final_roll) > 0.04f || fabsf(final_pitch) > 0.04f)
    {
        printf("FAIL: final tilt too large\n");
        fail = 1;
    }
    if (fail == 0)
        printf("PASS\n");
    return fail;
}
