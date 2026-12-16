/**
 * @file test_chassis_eskf.c
 * @brief appdrvlib_chassis_eskf PC 端仿真（全舵 4 轮 + 6 轴 IMU + 单轮打滑）
 *
 * 目的：用真值轨迹驱动真实 C 模块，验证
 *   - 10 维 ESKF 的符号/线性化（姿态、速度、w、置信度）；
 *   - 单轮打滑时置信度下降、轮速约束降权，ESKF 速度比标准正解（方案 B）更接近真值；
 *   - 准静态支持力与动态支持力 = 静态 × 置信度。
 *
 * 输出：64 通道 VOFA 布局 CSV + 真值 CSV；stdout 打印分段 RMS 指标。
 * 编译见同目录 test_chassis_eskf.sh（gcc，-DLIB_ESKF_STANDALONE 跳过 app_cfg）。
 *
 * 真值模型（平面、无俯仰横滚，yaw 由 w 积分）：
 *   0~1s 静止；1~3s 前向加速到 2m/s；3~8s 2m/s 巡航；
 *   3.8~4.0s w 斜坡到 1rad/s，5.8~6.0s 回 0（中间转弯）；
 *   6.5~7.5s 左前轮注入 0.6m/s 打滑；8~9s 减速到 0；9~10s 静止。
 * 方案 B 姿态在仿真里用真值（真机上由 BMI088KalmanEskf 提供）；
 * 方案 B 的 w 用陀螺 z，vx/vy/w 用 LibChassisForward。
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "appdrvlib_chassis_eskf.h"
#include "lib_chassis.h"

#define SIM_DT 0.002f
#define SIM_T 10.0f
#define SIM_STEPS ((int)(SIM_T / SIM_DT) + 1)

#define SIM_G 9.80665f
#define SIM_HALF_LEN 0.1535f
#define SIM_HALF_WIDTH 0.1535f
#define SIM_WHEEL_R 0.05025f

/*============================ 确定性噪声 ============================*/
static uint32_t s_rng = 0x12345678u;
static float RandU(void)
{
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return (float)(s_rng >> 8) * (1.0f / 16777216.0f);
}
static float RandN(void)
{
    float u1 = RandU();
    if (u1 < 1.0e-7f)
        u1 = 1.0e-7f;
    const float u2 = RandU();
    return sqrtf(-2.0f * logf(u1)) * cosf(6.28318530717958647692f * u2);
}

/*============================ 真值轨迹 ============================*/
typedef struct
{
    float vx;
    float vy;
    float w;
    float ax;
} TruthTwist_s;

static void TruthGet(float t, TruthTwist_s *tr)
{
    tr->vy = 0.0f;
    tr->w = 0.0f;

    if (t < 1.0f)
    {
        tr->vx = 0.0f;
        tr->ax = 0.0f;
    }
    else if (t < 3.0f)
    {
        tr->vx = t - 1.0f;
        tr->ax = 1.0f;
    }
    else if (t < 8.0f)
    {
        tr->vx = 2.0f;
        tr->ax = 0.0f;
    }
    else if (t < 9.0f)
    {
        tr->vx = 2.0f - 2.0f * (t - 8.0f);
        tr->ax = -2.0f;
    }
    else
    {
        tr->vx = 0.0f;
        tr->ax = 0.0f;
    }

    if (t < 3.8f)
        tr->w = 0.0f;
    else if (t < 4.0f)
        tr->w = (t - 3.8f) / 0.2f;
    else if (t < 5.8f)
        tr->w = 1.0f;
    else if (t < 6.0f)
        tr->w = (6.0f - t) / 0.2f;
    else
        tr->w = 0.0f;
}

static float TruthSlipLF(float t)
{
    return (t >= 6.5f && t < 7.5f) ? 0.6f : 0.0f;
}

/*============================ 指标统计 ============================*/
#define SEG_NUM 5
typedef struct
{
    int n;
    double se_avx, se_avy, se_aw;
    double se_bvx, se_bvy, se_bw;
    double se_aroll, se_apitch, se_ayaw;
    double sum_conf_lf;
    float min_conf_lf;
} SegStat_s;

static SegStat_s s_stat[SEG_NUM];

static void StatInit(void)
{
    memset(s_stat, 0, sizeof(s_stat));
    for (int i = 0; i < SEG_NUM; i++)
        s_stat[i].min_conf_lf = 1.0f;
}

static void StatAddTruth(int seg,
                         float avx, float avy, float aw,
                         float bvx, float bvy, float bw,
                         float aroll, float apitch, float ayaw,
                         float truth_vx, float truth_vy, float truth_w,
                         float conf_lf)
{
    if (seg < 0 || seg >= SEG_NUM)
        return;
    SegStat_s *s = &s_stat[seg];
    s->n++;
    s->se_avx += (double)((avx - truth_vx) * (avx - truth_vx));
    s->se_avy += (double)((avy - truth_vy) * (avy - truth_vy));
    s->se_aw += (double)((aw - truth_w) * (aw - truth_w));
    s->se_bvx += (double)((bvx - truth_vx) * (bvx - truth_vx));
    s->se_bvy += (double)((bvy - truth_vy) * (bvy - truth_vy));
    s->se_bw += (double)((bw - truth_w) * (bw - truth_w));
    s->se_aroll += (double)(aroll * aroll);
    s->se_apitch += (double)(apitch * apitch);
    s->se_ayaw += (double)(ayaw * ayaw);
    s->sum_conf_lf += (double)conf_lf;
    if (conf_lf < s->min_conf_lf)
        s->min_conf_lf = conf_lf;
}

static double Rms(double se, int n)
{
    return (n > 0) ? sqrt(se / (double)n) : 0.0;
}

/*============================ 输出 CSV ============================*/
static void WriteVofaHeader(FILE *f)
{
    fprintf(f, "I0");
    for (int i = 1; i <= 64; i++)
        fprintf(f, ",I%d", i);
    fprintf(f, "\n");
}

static void WriteVofaRow(FILE *f, uint64_t t_us, const float *ch)
{
    fprintf(f, "%llu", (unsigned long long)t_us);
    for (int i = 1; i <= 64; i++)
        fprintf(f, ",%.7f", ch[i]);
    fprintf(f, "\n");
}

/*============================ 主流程 ============================*/
int main(int argc, char **argv)
{
    const char *vofa_path = (argc > 1) ? argv[1] : "sim_vofa.csv";
    const char *truth_path = (argc > 2) ? argv[2] : "sim_truth.csv";
    /* 可选：轮速尺度（模拟已知的轮径/陀螺尺度差，例如 0.934 = 正解 w 比 IMU w 低 6.6%） */
    float wheel_scale = 1.0f;
    if (argc > 3)
    {
        wheel_scale = (float)atof(argv[3]);
        if (!(wheel_scale > 0.5f) || !(wheel_scale < 1.5f))
            wheel_scale = 1.0f;
    }

    FILE *fv = fopen(vofa_path, "w");
    FILE *ft = fopen(truth_path, "w");
    if (fv == NULL || ft == NULL)
    {
        fprintf(stderr, "无法打开输出文件: %s / %s\n", vofa_path, truth_path);
        return 1;
    }
    WriteVofaHeader(fv);
    fprintf(ft, "t_us,vx,vy,w,yaw,roll,pitch,slip_lf_mps\n");

    /* 全舵内核：与 LibChassisAllRudderInit 相同的 4 舵轮矩形四角配置，
     * 这里直接填 LibChassisConfig_s，避免把 all_rudder 封装的 app_cfg 依赖带进 host 测试。 */
    LibChassisInstance_s kin;
    LibChassisConfig_s kin_cfg;
    memset(&kin_cfg, 0, sizeof(kin_cfg));
    kin_cfg.num = 4u;
    const float px[4] = {SIM_HALF_LEN, -SIM_HALF_LEN, -SIM_HALF_LEN, SIM_HALF_LEN};
    const float py[4] = {SIM_HALF_WIDTH, SIM_HALF_WIDTH, -SIM_HALF_WIDTH, -SIM_HALF_WIDTH};
    for (uint8_t i = 0u; i < 4u; i++)
    {
        kin_cfg.wheel[i].x = px[i];
        kin_cfg.wheel[i].y = py[i];
        kin_cfg.wheel[i].mount_angle = 0.0f;
        kin_cfg.wheel[i].roller_angle = M_PI_2;
        kin_cfg.wheel[i].radius = SIM_WHEEL_R;
        kin_cfg.wheel[i].kind = LIB_CHASSIS_WHEEL_RUDDER;
    }
    if (LibChassisInit(&kin, &kin_cfg) != 0)
    {
        fprintf(stderr, "LibChassisInit failed\n");
        return 1;
    }
    LibChassisState_s state = {0};

    /* 观测器 */
    APP_DRVLIB_CHASSIS_ESKF_INSTANCE_DEF(sim_eskf);
    AppDrvLibChassisEskfConfig_s cfg;
    AppDrvLibChassisEskfDefaultConfig(&cfg);
    cfg.half_len_m = SIM_HALF_LEN;
    cfg.half_width_m = SIM_HALF_WIDTH;
    cfg.wheel_radius_m = SIM_WHEEL_R;
    cfg.gravity_mps2 = SIM_G;
    if (AppDrvLibChassisEskfInit(&sim_eskf, &cfg) != 0)
    {
        fprintf(stderr, "AppDrvLibChassisEskfInit failed\n");
        return 1;
    }

    StatInit();

    float yaw = 0.0f;
    float max_vx_err_a_slip = 0.0f;
    float max_vx_err_b_slip = 0.0f;

    for (int k = 0; k < SIM_STEPS; k++)
    {
        const float t = (float)k * SIM_DT;
        TruthTwist_s tr;
        TruthGet(t, &tr);
        const float slip_lf = TruthSlipLF(t);

        const quaternion_t q_truth = Lib_Math_EulerToQuat((euler_t){.roll = 0.0f, .pitch = 0.0f, .yaw = yaw});

        /* IMU：机体系比力 = 车体原点加速度 + Rᵀg；平地/无俯仰横滚时 = (ax, w·vx, g) */
        float gyro[3] = {0.006f * RandN(), 0.006f * RandN(), tr.w + 0.006f * RandN()};
        float acc[3] = {tr.ax + 0.05f * RandN(), tr.w * tr.vx + 0.05f * RandN(), SIM_G + 0.05f * RandN()};
        const float acc_n = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
        const uint8_t tilt_ok = (uint8_t)(fabsf(acc_n - SIM_G) < 1.5f);

        /* 舵轮：先按真值 twist 求无打滑目标，再加测量噪声与 LF 打滑 */
        const vector3_t twist = {.x = tr.vx, .y = tr.vy, .z = tr.w};
        LibChassisRef_s ref;
        memset(&ref, 0, sizeof(ref));
        LibChassisInverse(&kin, twist, &ref);

        float steer_noisy[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM] = {0};
        float wheel_noisy[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM] = {0};
        for (uint8_t i = 0u; i < APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM; i++)
        {
            steer_noisy[i] = ref.steer_target[i] + 0.0005f * RandN();
            wheel_noisy[i] = ref.wheel_speed[i] * wheel_scale + 0.01f * RandN();
            if (i == 0u)
                wheel_noisy[i] += slip_lf / SIM_WHEEL_R;
            state.steer_angle[i] = steer_noisy[i];
            state.wheel_speed[i] = wheel_noisy[i];
        }

        vector3_t fwd = {0};
        const int fwd_ok = (LibChassisForward(&kin, &state, &fwd) == 0) ? 1 : 0;

        AppDrvLibChassisEskfInput_s in;
        memset(&in, 0, sizeof(in));
        for (uint8_t i = 0u; i < 3u; i++)
        {
            in.gyro[i] = gyro[i];
            in.acc[i] = acc[i];
        }
        in.imu_valid = 1u;
        in.tilt_meas_ok = tilt_ok;
        in.r_inflate = 1.0f;
        for (uint8_t i = 0u; i < APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM; i++)
        {
            in.steer_angle[i] = steer_noisy[i];
            in.wheel_speed[i] = wheel_noisy[i];
            in.wheel_valid[i] = 1u;
        }
        in.fwd_vx = fwd.x;
        in.fwd_vy = fwd.y;
        in.fwd_w = fwd.z;
        in.fwd_valid = (uint8_t)fwd_ok;
        /* 模拟 4 个称重传感器实测静态支持力：动态值 = 此值 × ESKF conf */
        in.fn_static_valid = 1u;
        for (uint8_t i = 0u; i < 4u; i++)
            in.fn_static[i] = 34.0f;
        in.has_q_seed = 1u;
        in.q_seed = q_truth;

        AppDrvLibChassisEskfUpdate(&sim_eskf, &in, SIM_DT);
        const AppDrvLibChassisEskfData_s obs = AppDrvLibChassisEskfGetData(&sim_eskf);

        /* ---- 64 通道 VOFA 帧（与 app_chassis.c 的 ChassisVofaEstimateSend 对应） ---- */
        float ch[65];
        memset(ch, 0, sizeof(ch));
        ch[1] = obs.euler.roll;
        ch[2] = obs.euler.pitch;
        ch[3] = obs.euler.yaw;
        ch[4] = obs.w;
        ch[5] = obs.vx;
        ch[6] = obs.vy;
        for (int i = 0; i < 4; i++)
            ch[7 + i] = obs.conf[i];
        /* 方案 B 姿态：仿真里用真值（真机为 BMI088KalmanEskf） */
        ch[11] = 0.0f;
        ch[12] = 0.0f;
        ch[13] = yaw;
        ch[14] = gyro[2];
        ch[15] = fwd.x;
        ch[16] = fwd.y;
        ch[17] = fwd.z;
        ch[18] = gyro[2];
        uint32_t flags = 0u;
        if (obs.valid)
            flags |= 1u << 0;
        if (obs.seeded)
            flags |= 1u << 1;
        if (in.imu_valid)
            flags |= 1u << 2;
        if (obs.fwd_valid)
            flags |= 1u << 3;
        if (obs.acc_gate_on)
            flags |= 1u << 4;
        if (obs.tilt_meas_ok)
            flags |= 1u << 5;
        if (obs.support_valid)
            flags |= 1u << 6;
        if (obs.update_ok)
            flags |= 1u << 7;
        for (int i = 0; i < 4; i++)
            if (obs.wheel_valid[i])
                flags |= 1u << (8u + i);
        ch[19] = (float)flags;
        ch[20] = SIM_DT * 1000.0f;
        ch[21] = obs.acc_filt[0];
        ch[22] = obs.acc_filt[1];
        ch[23] = obs.acc_filt[2];
        for (int i = 0; i < 4; i++)
        {
            ch[24 + i] = obs.residual_long[i];
            ch[28 + i] = obs.residual_lat[i];
            ch[32 + i] = state.wheel_speed[i] * SIM_WHEEL_R;
            ch[36 + i] = state.steer_angle[i];
            ch[40 + i] = obs.fn_static[i];
            ch[44 + i] = obs.fn_dynamic[i];
            ch[48 + i] = obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_C_LF + i];
        }
        ch[52] = obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_THETA_X];
        ch[53] = obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_THETA_Y];
        ch[54] = obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_THETA_Z];
        ch[55] = obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_VX];
        ch[56] = obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_VY];
        ch[57] = obs.p_diag[APP_DRVLIB_CHASSIS_ESKF_IDX_W];
        ch[58] = gyro[0];
        ch[59] = gyro[1];
        ch[60] = gyro[2];
        ch[61] = acc[0];
        ch[62] = acc[1];
        ch[63] = acc[2];
        ch[64] = in.r_inflate;

        const uint64_t t_us = (uint64_t)(t * 1.0e6f + 0.5f);
        WriteVofaRow(fv, t_us, ch);
        fprintf(ft, "%llu,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f\n", (unsigned long long)t_us, tr.vx, tr.vy, tr.w, yaw, 0.0f, 0.0f, slip_lf);

        /* ---- 指标：0=全部(t>=1) / 1=slip前 / 2=slip中 / 3=slip后 / 4=转弯 ---- */
        if (t >= 1.0f)
        {
            StatAddTruth(0, obs.vx, obs.vy, obs.w, fwd.x, fwd.y, gyro[2], obs.euler.roll, obs.euler.pitch, obs.euler.yaw - yaw, tr.vx, tr.vy, tr.w, obs.conf[0]);
            if (t >= 6.0f && t < 6.5f)
                StatAddTruth(1, obs.vx, obs.vy, obs.w, fwd.x, fwd.y, gyro[2], obs.euler.roll, obs.euler.pitch, obs.euler.yaw - yaw, tr.vx, tr.vy, tr.w, obs.conf[0]);
            if (t >= 6.6f && t < 7.4f)
            {
                StatAddTruth(2, obs.vx, obs.vy, obs.w, fwd.x, fwd.y, gyro[2], obs.euler.roll, obs.euler.pitch, obs.euler.yaw - yaw, tr.vx, tr.vy, tr.w, obs.conf[0]);
                const float ea = fabsf(obs.vx - tr.vx);
                const float eb = fabsf(fwd.x - tr.vx);
                if (ea > max_vx_err_a_slip)
                    max_vx_err_a_slip = ea;
                if (eb > max_vx_err_b_slip)
                    max_vx_err_b_slip = eb;
            }
            if (t >= 7.6f && t < 8.0f)
                StatAddTruth(3, obs.vx, obs.vy, obs.w, fwd.x, fwd.y, gyro[2], obs.euler.roll, obs.euler.pitch, obs.euler.yaw - yaw, tr.vx, tr.vy, tr.w, obs.conf[0]);
            if (t >= 4.2f && t < 5.8f)
                StatAddTruth(4, obs.vx, obs.vy, obs.w, fwd.x, fwd.y, gyro[2], obs.euler.roll, obs.euler.pitch, obs.euler.yaw - yaw, tr.vx, tr.vy, tr.w, obs.conf[0]);
        }

        yaw += tr.w * SIM_DT;
    }

    fclose(fv);
    fclose(ft);

    static const char *seg_name[SEG_NUM] = {"ALL(t>=1s)", "PRE 6.0-6.5", "SLIP 6.6-7.4", "POST 7.6-8.0", "TURN 4.2-5.8"};
    printf("=== 10D chassis ESKF simulation ===\n");
    printf("Vofa  : %s\nTruth : %s\n", vofa_path, truth_path);
    printf("seg             n     RMS(A-truth) vx/vy/w        RMS(B-truth) vx/vy/w         conf_LF min/mean\n");
    for (int s = 0; s < SEG_NUM; s++)
    {
        const SegStat_s *st = &s_stat[s];
        printf("%-13s %5d   %.4f %.4f %.4f      %.4f %.4f %.4f       %.3f / %.3f\n", seg_name[s], st->n, Rms(st->se_avx, st->n), Rms(st->se_avy, st->n), Rms(st->se_aw, st->n),
               Rms(st->se_bvx, st->n), Rms(st->se_bvy, st->n), Rms(st->se_bw, st->n), st->min_conf_lf, (st->n > 0) ? (float)(st->sum_conf_lf / st->n) : 0.0f);
    }
    printf("slip max |vx err|: A=%.4f m/s, B=%.4f m/s\n", max_vx_err_a_slip, max_vx_err_b_slip);
    printf("roll/pitch/yaw RMS in turn: %.4f / %.4f / %.4f rad\n", Rms(s_stat[4].se_aroll, s_stat[4].n), Rms(s_stat[4].se_apitch, s_stat[4].n), Rms(s_stat[4].se_ayaw, s_stat[4].n));

    /* 简单自检：打滑置信度必须降；ESKF 打滑中 vx 最大误差应小于标准正解 */
    int fail = 0;
    if (s_stat[2].min_conf_lf > 0.5f)
    {
        printf("FAIL: slip conf_LF did not drop (min=%.3f)\n", s_stat[2].min_conf_lf);
        fail = 1;
    }
    /* 轮速尺度 !=1 时，正解 vx 本身带固定比例偏差，打滑段 A/B 误差比较会受
     * "打滑误差恰好抵消尺度误差"影响；这个场景只验证置信度/姿态。 */
    if (fabsf(wheel_scale - 1.0f) < 1.0e-3f)
    {
        if (max_vx_err_a_slip > max_vx_err_b_slip)
        {
            printf("FAIL: ESKF slip vx error > forward-kinematics vx error\n");
            fail = 1;
        }
    }
    else
    {
        printf("note: wheel_scale=%.3f；跳过 A/B vx 误差大小比较（只验置信度/姿态）\n", wheel_scale);
    }
    if (s_stat[0].se_aroll / (s_stat[0].n ? s_stat[0].n : 1) > 0.01 * 0.01)
    {
        printf("FAIL: roll RMS too large\n");
        fail = 1;
    }

    /* 适配层无效轮：conf 必须置 0、Fn_dynamic 必须为 0，且其余 3 舵轮仍能正解 */
    {
        AppDrvLibChassisEskfInput_s iv;
        memset(&iv, 0, sizeof(iv));
        iv.imu_valid = 1u;
        iv.tilt_meas_ok = 1u;
        iv.r_inflate = 1.0f;
        iv.acc[2] = SIM_G;
        iv.fn_static_valid = 1u;
        for (int i = 0; i < 4; i++)
        {
            iv.wheel_valid[i] = (uint8_t)(i == 0 ? 0u : 1u);
            iv.fn_static[i] = 34.0f;
        }
        for (int k = 0; k < 5; k++)
            AppDrvLibChassisEskfUpdate(&sim_eskf, &iv, SIM_DT);
        const AppDrvLibChassisEskfData_s od = AppDrvLibChassisEskfGetData(&sim_eskf);
        if ((od.wheel_valid[0] != 0u) || (od.conf[0] != 0.0f) || (od.fn_static[0] < 33.9f) ||
            (od.fn_dynamic[0] != 0.0f) || (od.fwd_est_valid == 0u))
        {
            printf("FAIL: invalid LF adapter: wv0=%u conf0=%.3f fn_static0=%.3f fn_dyn0=%.3f fwd_est_valid=%u\n",
                   od.wheel_valid[0], od.conf[0], od.fn_static[0], od.fn_dynamic[0], od.fwd_est_valid);
            fail = 1;
        }
    }

    if (fail == 0)
        printf("PASS\n");
    return fail;
}
