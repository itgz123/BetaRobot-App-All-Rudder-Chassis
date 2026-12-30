/**
 * @file appdrvlib_chassis_eskf.c
 * @brief all_rudder 4 舵轮 IMU + 6 状态姿态 ESKF + 6+n 底盘 ESKF 封装
 *
 * 整条链都在本文件：
 *   drv_bmi088 → lib_imu_preproc（lib_imu_eskf 内）→
 *   IMU 6 状态姿态 ESKF（独立观测） + 6+n 底盘 ESKF（融合观测）。
 * app_chassis 只调用 Init / UpdateWithImu / GetData。
 * 所有配置参数来自 app_parameter.h 和 robot_def.h。
 * 本文件不包含/依赖 WFC 或法向力计算模型。
 */

#include "appdrvlib_chassis_eskf.h"

#include <math.h>
#include <string.h>

#ifndef APP_DRVLIB_CHASSIS_ESKF_HOST_TEST
#include "app_parameter.h"
#include "robot_def.h"
#include "drv_bmi088.h"
#include "lib_imu_eskf.h"
#include "drv_daemon.h"
#if APP_IMU_VOFA_ENABLE
#include "drv_vofa.h"
#endif
#endif

/* 固件默认参数全部来自 app_parameter.h / robot_def.h；主机测试用同名 fallback，
 * 测试文件自己再覆盖几何/噪声，不依赖 app 板级头。 */
#ifndef APP_DRVLIB_CHASSIS_ESKF_HOST_TEST
#define APP_DRVLIB_CFG_HALF_LEN_M (CHASSIS_HALF_LEN)
#define APP_DRVLIB_CFG_HALF_WIDTH_M (CHASSIS_HALF_WIDTH)
#define APP_DRVLIB_CFG_WHEEL_RADIUS_M (CHASSIS_WHEEL_RADIUS)
#define APP_DRVLIB_CFG_GRAVITY_MPS2 (APP_CHASSIS_GRAVITY)
#define APP_DRVLIB_CFG_Q_ATT (APP_CHASSIS_ESKF_Q_ATT)
#define APP_DRVLIB_CFG_Q_V (APP_CHASSIS_ESKF_Q_V)
#define APP_DRVLIB_CFG_Q_W (APP_CHASSIS_ESKF_Q_W)
#define APP_DRVLIB_CFG_Q_C (APP_CHASSIS_ESKF_Q_C)
#define APP_DRVLIB_CFG_R_ACC (APP_CHASSIS_ESKF_R_ACC)
#define APP_DRVLIB_CFG_R_WHEEL_DRIVE (APP_CHASSIS_ESKF_R_WHEEL_DRIVE)
#define APP_DRVLIB_CFG_R_WHEEL_LATERAL (APP_CHASSIS_ESKF_R_WHEEL_LATERAL)
#define APP_DRVLIB_CFG_R_GYRO_W (APP_CHASSIS_ESKF_R_GYRO_W)
#define APP_DRVLIB_CFG_R_CONF (APP_CHASSIS_ESKF_R_CONF)
#define APP_DRVLIB_CFG_P0_ATT (APP_CHASSIS_ESKF_P0_ATT)
#define APP_DRVLIB_CFG_P0_V (APP_CHASSIS_ESKF_P0_V)
#define APP_DRVLIB_CFG_P0_W (APP_CHASSIS_ESKF_P0_W)
#define APP_DRVLIB_CFG_P0_C (APP_CHASSIS_ESKF_P0_C)
#define APP_DRVLIB_CFG_SLIP_LO (APP_CHASSIS_ESKF_SLIP_RES_LO_MPS)
#define APP_DRVLIB_CFG_SLIP_HI (APP_CHASSIS_ESKF_SLIP_RES_HI_MPS)
#define APP_DRVLIB_CFG_SLIP_MIN (APP_CHASSIS_ESKF_SLIP_MIN_SPEED_MPS)
#define APP_DRVLIB_CFG_CONF_FLOOR (APP_CHASSIS_ESKF_CONF_FLOOR)
#define APP_DRVLIB_CFG_CONF_TAU (APP_CHASSIS_ESKF_CONF_TAU_RECOVERY_S)
#define APP_DRVLIB_CFG_ACC_SCALE (APP_CHASSIS_ESKF_ACC_SCALE)
#define APP_DRVLIB_CFG_ACC_LPF (APP_CHASSIS_ESKF_ACC_LPF_RC_S)
#define APP_DRVLIB_CFG_ACC_GATE_ON (APP_CHASSIS_ESKF_ACC_GATE_ON_MPS2)
#define APP_DRVLIB_CFG_ACC_GATE_OFF (APP_CHASSIS_ESKF_ACC_GATE_OFF_MPS2)
#else
#define APP_DRVLIB_CFG_HALF_LEN_M 0.1535f
#define APP_DRVLIB_CFG_HALF_WIDTH_M 0.1535f
#define APP_DRVLIB_CFG_WHEEL_RADIUS_M 0.05025f
#define APP_DRVLIB_CFG_GRAVITY_MPS2 9.80665f
#define APP_DRVLIB_CFG_Q_ATT 1.0e-5f
#define APP_DRVLIB_CFG_Q_V 2.5e-3f
#define APP_DRVLIB_CFG_Q_W 1.0e-3f
#define APP_DRVLIB_CFG_Q_C 2.0e-3f
#define APP_DRVLIB_CFG_R_ACC 4.0e-2f
#define APP_DRVLIB_CFG_R_WHEEL_DRIVE 2.5e-3f
#define APP_DRVLIB_CFG_R_WHEEL_LATERAL 6.4e-3f
#define APP_DRVLIB_CFG_R_GYRO_W 4.0e-5f
#define APP_DRVLIB_CFG_R_CONF 1.0e-3f
#define APP_DRVLIB_CFG_P0_ATT 1.0e-2f
#define APP_DRVLIB_CFG_P0_V 1.0e-2f
#define APP_DRVLIB_CFG_P0_W 1.0e-2f
#define APP_DRVLIB_CFG_P0_C 1.0e-2f
#define APP_DRVLIB_CFG_SLIP_LO 0.10f
#define APP_DRVLIB_CFG_SLIP_HI 0.30f
#define APP_DRVLIB_CFG_SLIP_MIN 0.15f
#define APP_DRVLIB_CFG_CONF_FLOOR 0.05f
#define APP_DRVLIB_CFG_CONF_TAU 0.5f
#define APP_DRVLIB_CFG_ACC_SCALE 1.0f
#define APP_DRVLIB_CFG_ACC_LPF 0.05f
#define APP_DRVLIB_CFG_ACC_GATE_ON 0.8f
#define APP_DRVLIB_CFG_ACC_GATE_OFF 0.3f
#endif

/*============================ 配置 ============================*/
void AppDrvLibChassisEskfDefaultConfig(AppDrvLibChassisEskfConfig_s *cfg)
{
    if (cfg == NULL)
        return;
    memset(cfg, 0, sizeof(*cfg));

    cfg->half_len_m = APP_DRVLIB_CFG_HALF_LEN_M;
    cfg->half_width_m = APP_DRVLIB_CFG_HALF_WIDTH_M;
    cfg->wheel_radius_m = APP_DRVLIB_CFG_WHEEL_RADIUS_M;
    cfg->gravity_mps2 = APP_DRVLIB_CFG_GRAVITY_MPS2;

    cfg->q_att = APP_DRVLIB_CFG_Q_ATT;
    cfg->q_v = APP_DRVLIB_CFG_Q_V;
    cfg->q_w = APP_DRVLIB_CFG_Q_W;
    cfg->q_c = APP_DRVLIB_CFG_Q_C;
    cfg->r_acc = APP_DRVLIB_CFG_R_ACC;
    cfg->r_wheel_drive = APP_DRVLIB_CFG_R_WHEEL_DRIVE;
    cfg->r_wheel_lateral = APP_DRVLIB_CFG_R_WHEEL_LATERAL;
    cfg->r_gyro_w = APP_DRVLIB_CFG_R_GYRO_W;
    cfg->r_conf = APP_DRVLIB_CFG_R_CONF;

    cfg->p0_att = APP_DRVLIB_CFG_P0_ATT;
    cfg->p0_v = APP_DRVLIB_CFG_P0_V;
    cfg->p0_w = APP_DRVLIB_CFG_P0_W;
    cfg->p0_c = APP_DRVLIB_CFG_P0_C;

    cfg->slip_res_lo_mps = APP_DRVLIB_CFG_SLIP_LO;
    cfg->slip_res_hi_mps = APP_DRVLIB_CFG_SLIP_HI;
    cfg->slip_min_speed_mps = APP_DRVLIB_CFG_SLIP_MIN;
    cfg->conf_floor = APP_DRVLIB_CFG_CONF_FLOOR;
    cfg->conf_tau_recovery_s = APP_DRVLIB_CFG_CONF_TAU;

    cfg->acc_scale = APP_DRVLIB_CFG_ACC_SCALE;
    cfg->acc_lpf_rc_s = APP_DRVLIB_CFG_ACC_LPF;
    cfg->acc_gate_on_mps2 = APP_DRVLIB_CFG_ACC_GATE_ON;
    cfg->acc_gate_off_mps2 = APP_DRVLIB_CFG_ACC_GATE_OFF;
}

static void AppChassisEskfSanitizeConfig(AppDrvLibChassisEskfConfig_s *cfg)
{
    AppDrvLibChassisEskfConfig_s def;
    AppDrvLibChassisEskfDefaultConfig(&def);

    if (!(cfg->half_len_m > 0.0f))
        cfg->half_len_m = def.half_len_m;
    if (!(cfg->half_width_m > 0.0f))
        cfg->half_width_m = def.half_width_m;
    if (!(cfg->wheel_radius_m > 0.0f))
        cfg->wheel_radius_m = def.wheel_radius_m;
    if (!(cfg->gravity_mps2 > 0.0f))
        cfg->gravity_mps2 = def.gravity_mps2;

    if (!(cfg->q_att > 0.0f))
        cfg->q_att = def.q_att;
    if (!(cfg->q_v > 0.0f))
        cfg->q_v = def.q_v;
    if (!(cfg->q_w > 0.0f))
        cfg->q_w = def.q_w;
    if (!(cfg->q_c > 0.0f))
        cfg->q_c = def.q_c;
    if (!(cfg->r_acc > 0.0f))
        cfg->r_acc = def.r_acc;
    if (!(cfg->r_wheel_drive > 0.0f))
        cfg->r_wheel_drive = def.r_wheel_drive;
    if (!(cfg->r_wheel_lateral > 0.0f))
        cfg->r_wheel_lateral = def.r_wheel_lateral;
    if (!(cfg->r_gyro_w > 0.0f))
        cfg->r_gyro_w = def.r_gyro_w;
    if (!(cfg->r_conf > 0.0f))
        cfg->r_conf = def.r_conf;

    if (!(cfg->p0_att > 0.0f))
        cfg->p0_att = def.p0_att;
    if (!(cfg->p0_v > 0.0f))
        cfg->p0_v = def.p0_v;
    if (!(cfg->p0_w > 0.0f))
        cfg->p0_w = def.p0_w;
    if (!(cfg->p0_c > 0.0f))
        cfg->p0_c = def.p0_c;

    if (!(cfg->slip_min_speed_mps >= 0.0f))
        cfg->slip_min_speed_mps = def.slip_min_speed_mps;
    if (!(cfg->slip_res_lo_mps >= 0.0f))
        cfg->slip_res_lo_mps = def.slip_res_lo_mps;
    if (!(cfg->slip_res_hi_mps > cfg->slip_res_lo_mps + 1.0e-4f))
        cfg->slip_res_hi_mps = cfg->slip_res_lo_mps + 0.2f;
    if (!(cfg->conf_floor > 1.0e-3f))
        cfg->conf_floor = def.conf_floor;
    if (cfg->conf_floor > 1.0f)
        cfg->conf_floor = 1.0f;
    if (!(cfg->conf_tau_recovery_s > 1.0e-4f))
        cfg->conf_tau_recovery_s = def.conf_tau_recovery_s;

    if (!(cfg->acc_scale > 0.0f))
        cfg->acc_scale = def.acc_scale;
    if (!(cfg->acc_lpf_rc_s >= 0.0f))
        cfg->acc_lpf_rc_s = def.acc_lpf_rc_s;
    if (!(cfg->acc_gate_on_mps2 > 0.0f))
        cfg->acc_gate_on_mps2 = def.acc_gate_on_mps2;
    if (!(cfg->acc_gate_off_mps2 >= 0.0f))
        cfg->acc_gate_off_mps2 = def.acc_gate_off_mps2;
    if (cfg->acc_gate_off_mps2 >= cfg->acc_gate_on_mps2)
        cfg->acc_gate_off_mps2 = 0.5f * cfg->acc_gate_on_mps2;
}

/* 4 舵轮（LF/LB/RB/RF，矩形四角）→ lib_chassis 配置 */
static void AppChassisEskfBuildChassisConfig(const AppDrvLibChassisEskfConfig_s *cfg, LibChassisConfig_s *cc)
{
    memset(cc, 0, sizeof(*cc));
    cc->num = APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM;

    const float px[4] = {cfg->half_len_m, -cfg->half_len_m, -cfg->half_len_m, cfg->half_len_m};
    const float py[4] = {cfg->half_width_m, cfg->half_width_m, -cfg->half_width_m, -cfg->half_width_m};
    for (uint8_t i = 0; i < APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM; i++)
    {
        cc->wheel[i].x = px[i];
        cc->wheel[i].y = py[i];
        cc->wheel[i].mount_angle = 0.0f;
        cc->wheel[i].roller_angle = M_PI_2;
        cc->wheel[i].radius = cfg->wheel_radius_m;
        cc->wheel[i].kind = LIB_CHASSIS_WHEEL_RUDDER;
    }
}

/*==================== 调试观察变量（文件 static，Live Watch 可看） ====================
 * 这些不是对外接口，只是每拍刷新的中间快照，方便定位 IMU/输入/融合链路问题：
 *   s_dbg_imu             BMI088 6 状态 IMU ESKF 的完整输出（q/euler/gyro/acc/bias/valid/...）
 *   s_dbg_preproc         实际喂给 6+n 融合 ESKF 的 LibImuPreproc_Output_s
 *   s_dbg_chassis_state   4 轮输入（舵角 + 轮侧角速度）
 *   s_dbg_wheel_valid     4 轮有效位
 *   s_dbg_lib_in          6+n 融合 ESKF 的完整输入结构（imu/chassis_state/wheel_valid/fn 指针）
 *   s_dbg_lib_out         6+n 融合 ESKF 的原始输出（conf/残差/P/门控/支持力/...）
 *   s_dbg_app_in          高层输入：app 的轮子/正解/Fn + 内部 IMU 覆盖
 * 控制源选择结果仍在 g_chassis_eskf.data.control_* / AppDrvLibChassisEskfData_s 中。 */
static LibImuPreproc_Output_s s_dbg_preproc;
static LibChassisState_s s_dbg_chassis_state;
static uint8_t s_dbg_wheel_valid[APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM];
static LibChassisEskfInput_s s_dbg_lib_in;
static LibChassisEskfData_s s_dbg_lib_out;

/*============================ IMU 链（BMI088 + preproc + 6 状态 ESKF） ============================*/
#ifndef APP_DRVLIB_CHASSIS_ESKF_HOST_TEST

/* BMI088 通信实例：本文件内 Register/Config + 更新；app_chassis 不再碰驱动。 */
BMI088_INSTANCE_DEF(s_bmi088_imu);
/* 6 状态 IMU 姿态 ESKF：独立观测源（pitch/roll/yaw + gyro z），供“独立观测”控制使用。 */
LIB_IMU_ESKF_INSTANCE_DEF(s_bmi088_eskf);

/* PC 端标定结果（写死进固件；换 IMU/拆装/改安装后重新标定并重烧）。
 * 全部参数来自 robot_def.h 的 CHASSIS_IMU_* 宏。 */
static const LibImuCalib_s s_bmi088_calib = {
    .gyro =
        {
            .bias = {CHASSIS_IMU_GYRO_BIAS_X, CHASSIS_IMU_GYRO_BIAS_Y, CHASSIS_IMU_GYRO_BIAS_Z},
            .bias_tempco = {CHASSIS_IMU_GYRO_BIAS_TEMPCO_X, CHASSIS_IMU_GYRO_BIAS_TEMPCO_Y, CHASSIS_IMU_GYRO_BIAS_TEMPCO_Z},
        },
    .temp_ref = CHASSIS_IMU_TEMP_REF_C,
};

/* IMU 链调试快照（仅固件路径；通用链路调试变量在文件上方）。 */
static LibImuEskfData_s s_dbg_imu;
static AppDrvLibChassisEskfInput_s s_dbg_app_in;

#if APP_IMU_VOFA_ENABLE
/* 保留原 19 通道布局，帧由 app 统一发送。 */
static void AppChassisEskfImuVofa(const LibImuEskfData_s *d)
{
    const uint8_t b = APP_IMU_VOFA_BASE_CH != 0u ? APP_IMU_VOFA_BASE_CH : 1u;
    VofaSetChannel(b, d->euler.roll);
    VofaSetChannel((uint8_t)(b + 1u), d->euler.pitch);
    VofaSetChannel((uint8_t)(b + 2u), d->euler.yaw);
    /* PC 标定脚本要求角速度、加速度和零偏都使用传感器坐标系。 */
    for (uint8_t i = 0; i < 3u; i++)
    {
        VofaSetChannel((uint8_t)(b + 3u + i), d->gyro_sensor[i]);
        VofaSetChannel((uint8_t)(b + 6u + i), d->acc_sensor[i]);
        VofaSetChannel((uint8_t)(b + 12u + i), d->bias[i]);
    }
    VofaSetChannel((uint8_t)(b + 9u), d->dt * 1000.0f);
    VofaSetChannel((uint8_t)(b + 10u), d->yaw_rate);
    VofaSetChannel((uint8_t)(b + 11u), d->temperature);
    VofaSetChannel((uint8_t)(b + 15u), d->quat.w);
    VofaSetChannel((uint8_t)(b + 16u), d->quat.x);
    VofaSetChannel((uint8_t)(b + 17u), d->quat.y);
    VofaSetChannel((uint8_t)(b + 18u), d->quat.z);
}
#endif

static int8_t AppChassisEskfImuInit(void)
{
    int8_t ret = BMI088Register(&s_bmi088_imu);
    if (ret != 0)
        return ret;

    const BMI088_Config_s bmi088_cfg = {
        .spi_e = CHASSIS_IMU_SPI,
        .cs_acc_e = CHASSIS_IMU_CS_ACCEL,
        .cs_gyro_e = CHASSIS_IMU_CS_GYRO,
        .int_acc_e = CHASSIS_IMU_INT_ACCEL,
        .int_gyro_e = CHASSIS_IMU_INT_GYRO,
        .daemon_reload = APP_IMU_DAEMON_RELOAD_MS,
        .daemon_fault = DAEMON_FAULT_NONE,
        .acc_range = APP_IMU_ACC_RANGE,
        .acc_bwp = APP_IMU_ACC_BWP,
        .acc_odr = APP_IMU_ACC_ODR,
        .gyro_range = APP_IMU_GYRO_RANGE,
        .gyro_conf = APP_IMU_GYRO_CONF,
        .work_mode = APP_IMU_WORK_MODE,
        .spi_mode = APP_IMU_SPI_MODE,
        .spi_timeout_ms = APP_IMU_SPI_TIMEOUT_MS,
    };
    ret = BMI088Config(&s_bmi088_imu, &bmi088_cfg);
    if (ret != 0)
        return ret;

    const LibImuEskfConfig_s eskf_cfg = {
        .preproc =
            {
                .calib = &s_bmi088_calib,
                .mount =
                    {
                        .pos = {.x = CHASSIS_IMU_POS_X, .y = CHASSIS_IMU_POS_Y, .z = CHASSIS_IMU_POS_Z},
                        .x_axis = {CHASSIS_IMU_X_AXIS_X, CHASSIS_IMU_X_AXIS_Y, CHASSIS_IMU_X_AXIS_Z},
                        .y_axis = {CHASSIS_IMU_Y_AXIS_X, CHASSIS_IMU_Y_AXIS_Y, CHASSIS_IMU_Y_AXIS_Z},
                        .z_axis = {CHASSIS_IMU_Z_AXIS_X, CHASSIS_IMU_Z_AXIS_Y, CHASSIS_IMU_Z_AXIS_Z},
                    },
                .temp_lpf_alpha = APP_IMU_TEMP_LPF_ALPHA,
                .dt_max = APP_IMU_DT_MAX_S,
                .gyro_gate = APP_IMU_GYRO_GATE,
            },
        .q_att = APP_IMU_Q_ATT,
        .q_bg = APP_IMU_Q_BG,
        .r_acc = APP_IMU_R_ACC,
        .p0_att = APP_IMU_P0_ATT,
        .p0_bg = APP_IMU_P0_BG,
        .bias_est_disable = APP_IMU_BIAS_EST_DISABLE,
    };
    return LibImuEskfInit(&s_bmi088_eskf, &eskf_cfg);
}

#endif /* !APP_DRVLIB_CHASSIS_ESKF_HOST_TEST */

/*============================ 公开接口 ============================*/
int8_t AppDrvLibChassisEskfInit(AppDrvLibChassisEskfInstance_s *inst, const AppDrvLibChassisEskfConfig_s *cfg)
{
    if ((inst == NULL) || (inst->lib.eskf == NULL))
        return -1;

#ifndef APP_DRVLIB_CHASSIS_ESKF_HOST_TEST
    /* 整条 IMU 链也由本 appdrvlib 初始化；app_chassis 不再直接 Register/Config。 */
    if (AppChassisEskfImuInit() != 0)
        return -1;
#endif
    if (cfg != NULL)
        inst->cfg = *cfg;
    else
        AppDrvLibChassisEskfDefaultConfig(&inst->cfg);
    AppChassisEskfSanitizeConfig(&inst->cfg);

    LibChassisConfig_s cc;
    AppChassisEskfBuildChassisConfig(&inst->cfg, &cc);

    LibChassisEskfConfig_s lcfg;
    LibChassisEskfDefaultConfig(&lcfg);
    lcfg.chassis = cc;
    lcfg.gravity_mps2 = inst->cfg.gravity_mps2;
    lcfg.q_att = inst->cfg.q_att;
    lcfg.q_v = inst->cfg.q_v;
    lcfg.q_w = inst->cfg.q_w;
    lcfg.q_c = inst->cfg.q_c;
    lcfg.r_acc = inst->cfg.r_acc;
    lcfg.r_wheel_drive = inst->cfg.r_wheel_drive;
    lcfg.r_wheel_lateral = inst->cfg.r_wheel_lateral;
    lcfg.r_gyro_w = inst->cfg.r_gyro_w;
    lcfg.r_conf = inst->cfg.r_conf;
    lcfg.p0_att = inst->cfg.p0_att;
    lcfg.p0_v = inst->cfg.p0_v;
    lcfg.p0_w = inst->cfg.p0_w;
    lcfg.p0_c = inst->cfg.p0_c;
    lcfg.slip_res_lo_mps = inst->cfg.slip_res_lo_mps;
    lcfg.slip_res_hi_mps = inst->cfg.slip_res_hi_mps;
    lcfg.slip_min_speed_mps = inst->cfg.slip_min_speed_mps;
    lcfg.conf_floor = inst->cfg.conf_floor;
    lcfg.conf_tau_recovery_s = inst->cfg.conf_tau_recovery_s;
    lcfg.acc_scale = inst->cfg.acc_scale;
    lcfg.acc_lpf_rc_s = inst->cfg.acc_lpf_rc_s;
    lcfg.acc_gate_on_mps2 = inst->cfg.acc_gate_on_mps2;
    lcfg.acc_gate_off_mps2 = inst->cfg.acc_gate_off_mps2;

    if (LibChassisEskfInit(&inst->lib, &lcfg) != 0)
        return -1;

    memset(&inst->in, 0, sizeof(inst->in));
    memset(&inst->data, 0, sizeof(inst->data));
    inst->data.seeded = 0u;
    return 0;
}

void AppDrvLibChassisEskfReset(AppDrvLibChassisEskfInstance_s *inst)
{
    if ((inst == NULL) || (inst->lib.eskf == NULL))
        return;
    LibChassisEskfReset(&inst->lib);
    memset(&inst->in, 0, sizeof(inst->in));
    memset(&inst->data, 0, sizeof(inst->data));
    inst->data.seeded = 0u;
}

void AppDrvLibChassisEskfUpdate(AppDrvLibChassisEskfInstance_s *inst, const AppDrvLibChassisEskfInput_s *in, float dt_s)
{
    if ((inst == NULL) || (in == NULL) || (inst->lib.eskf == NULL))
        return;

    inst->in = *in;

    LibImuPreproc_Output_s *const imu = &s_dbg_preproc;
    memset(imu, 0, sizeof(*imu));
    imu->gyro[0] = in->gyro[0];
    imu->gyro[1] = in->gyro[1];
    imu->gyro[2] = in->gyro[2];
    imu->acc[0] = in->acc[0];
    imu->acc[1] = in->acc[1];
    imu->acc[2] = in->acc[2];
    imu->valid = in->imu_valid;
    imu->fresh = in->imu_valid;
    imu->tilt_meas_ok = in->tilt_meas_ok;
    imu->r_inflate = in->r_inflate;
    imu->dt = dt_s;

    LibChassisState_s *const state = &s_dbg_chassis_state;
    memset(state, 0, sizeof(*state));
    uint8_t *const valid = s_dbg_wheel_valid;
    for (uint8_t i = 0; i < APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM; i++)
    {
        state->steer_angle[i] = in->steer_angle[i];
        state->wheel_speed[i] = in->wheel_speed[i];
        valid[i] = in->wheel_valid[i];
    }

    s_dbg_lib_in = (LibChassisEskfInput_s){
        .imu = imu,
        .chassis_state = state,
        .wheel_valid = valid,
        .fn_static = in->fn_static,
        .fn_static_valid = in->fn_static_valid,
        .has_q_seed = in->has_q_seed,
        .q_seed = in->q_seed,
    };

    LibChassisEskfUpdate(&inst->lib, &s_dbg_lib_in, dt_s);
    s_dbg_lib_out = LibChassisEskfGetData(&inst->lib);
    const LibChassisEskfData_s *const ld = &s_dbg_lib_out;

    AppDrvLibChassisEskfData_s *d = &inst->data;
    /* 先清空本拍输出，再按通用库结果填；fn_static/fn_dynamic 来自通用库 */
    memset(d, 0, sizeof(*d));

    d->quat = ld->quat;
    d->euler = ld->euler;
    d->vx = ld->vx;
    d->vy = ld->vy;
    d->w = ld->w;
    for (uint8_t i = 0; i < APP_DRVLIB_CHASSIS_ESKF_WHEEL_NUM; i++)
    {
        d->conf[i] = ld->conf[i];
        d->residual_long[i] = ld->residual_long[i];
        d->residual_lat[i] = ld->residual_lat[i];
        d->slip_mag[i] = ld->slip_mag[i];
        d->z_conf[i] = ld->z_conf[i];
        d->wheel_valid[i] = ld->wheel_valid[i];
        d->fn_static[i] = ld->fn_static[i];
        d->fn_dynamic[i] = ld->fn_dynamic[i];
    }
    d->support_valid = ld->support_valid;
    d->acc_filt[0] = ld->acc_filt[0];
    d->acc_filt[1] = ld->acc_filt[1];
    d->acc_filt[2] = ld->acc_filt[2];
    for (uint8_t i = 0; i < APP_DRVLIB_CHASSIS_ESKF_STATE_NUM; i++)
        d->p_diag[i] = ld->p_diag[i];

    d->r_inflate = ld->r_inflate;
    d->dt_s = ld->dt_s;
    d->fwd_est_vx = ld->fwd_vx;
    d->fwd_est_vy = ld->fwd_vy;
    d->fwd_est_w = ld->fwd_w;
    d->fwd_est_valid = ld->fwd_valid;

    d->valid = ld->valid;
    d->seeded = ld->seeded;
    d->update_ok = ld->update_ok;
    d->acc_gate_on = ld->acc_gate_on;
    d->tilt_meas_ok = ld->tilt_meas_ok;
    d->fwd_valid = in->fwd_valid; /* 独立 B4 正解 + 四轮反馈新鲜（观测器门控） */
}

/* app_chassis 用的入口：先更新内部 BMI088→preproc→6 状态 IMU ESKF，再把内部 IMU
 * 和轮子/正解/Fn_static 一起送给 6+n 底盘 ESKF；最后按宏选择控制反馈源。 */
void AppDrvLibChassisEskfUpdateWithImu(AppDrvLibChassisEskfInstance_s *inst, const AppDrvLibChassisEskfInput_s *in, float dt_s)
{
    if ((inst == NULL) || (in == NULL) || (inst->lib.eskf == NULL))
        return;

#ifdef APP_DRVLIB_CHASSIS_ESKF_HOST_TEST
    AppDrvLibChassisEskfUpdate(inst, in, dt_s);
#else
    const BMI088_Data_t sample = BMI088Read(&s_bmi088_imu, BMI088_READ_LATEST);
    LibImuEskfUpdate(&s_bmi088_eskf, sample.gyro, sample.acc, BMI088GetTemperature(&s_bmi088_imu), sample.time_stamp_g);
    s_dbg_imu = LibImuEskfGetData(&s_bmi088_eskf);
#if APP_IMU_VOFA_ENABLE
    AppChassisEskfImuVofa(&s_dbg_imu);
#endif

    s_dbg_app_in = *in;
    s_dbg_app_in.imu_valid = s_dbg_imu.valid;
    s_dbg_app_in.tilt_meas_ok = s_dbg_imu.tilt_meas_ok;
    s_dbg_app_in.r_inflate = s_dbg_imu.r_inflate;
    for (uint8_t i = 0; i < 3u; i++)
    {
        s_dbg_app_in.gyro[i] = s_dbg_imu.gyro[i];
        s_dbg_app_in.acc[i] = s_dbg_imu.acc[i];
    }
    s_dbg_app_in.has_q_seed = s_dbg_imu.valid;
    s_dbg_app_in.q_seed = s_dbg_imu.quat;

    AppDrvLibChassisEskfUpdate(inst, &s_dbg_app_in, dt_s);
    AppDrvLibChassisEskfData_s *d = &inst->data;

    /* 独立观测的输出/IMU 快照 */
    d->imu_quat = s_dbg_imu.quat;
    d->imu_euler = s_dbg_imu.euler;
    d->imu_yaw_rate_body = (s_dbg_imu.valid != 0u) ? (s_dbg_imu.gyro[2] - s_dbg_imu.bg[2]) : 0.0f;
    d->imu_yaw_rate = (s_dbg_imu.valid != 0u) ? s_dbg_imu.yaw_rate : 0.0f;
    d->imu_r_inflate = s_dbg_imu.r_inflate;
    d->imu_dt = s_dbg_imu.dt;
    d->imu_acc_stamp_us = sample.time_stamp_a;
    d->imu_gyro_stamp_us = sample.time_stamp_g;
    d->imu_temperature = s_dbg_imu.temperature;
    d->imu_valid = s_dbg_imu.valid;
    d->imu_seeded = s_dbg_imu.seeded;
    d->imu_tilt_meas_ok = s_dbg_imu.tilt_meas_ok;
    for (uint8_t i = 0; i < 3u; i++)
    {
        d->imu_gyro[i] = s_dbg_imu.gyro[i];
        d->imu_acc[i] = s_dbg_imu.acc[i];
        d->imu_gyro_sensor[i] = s_dbg_imu.gyro_sensor[i];
        d->imu_acc_sensor[i] = s_dbg_imu.acc_sensor[i];
        d->imu_bg[i] = s_dbg_imu.bg[i];
    }

    /* 独立轮速正解（B4） */
    d->fwd_vx = s_dbg_app_in.fwd_vx;
    d->fwd_vy = s_dbg_app_in.fwd_vy;
    d->fwd_w = s_dbg_app_in.fwd_w;

    /* 控制反馈源选择：由 app_parameter.h 的 APP_CHASSIS_CONTROL_OBS_SOURCE 决定。 */
#if APP_CHASSIS_CONTROL_OBS_SOURCE == APP_CHASSIS_CONTROL_OBS_FUSED
    d->control_source = APP_CHASSIS_CONTROL_OBS_FUSED;
    d->control_att_valid = (uint8_t)((d->valid != 0u) ? 1u : 0u);
    d->control_vel_valid = d->control_att_valid;
    if (d->control_att_valid != 0u)
    {
        d->control_pitch = -d->euler.pitch;
        d->control_roll = d->euler.roll;
        d->control_w = d->w;
        d->control_vx = d->vx;
        d->control_vy = d->vy;
    }
    else
    {
        d->control_pitch = 0.0f;
        d->control_roll = 0.0f;
        d->control_w = 0.0f;
        d->control_vx = 0.0f;
        d->control_vy = 0.0f;
    }
#else
    d->control_source = APP_CHASSIS_CONTROL_OBS_INDEPENDENT;
    d->control_att_valid = (uint8_t)((s_dbg_imu.valid != 0u) ? 1u : 0u);
    d->control_vel_valid = (uint8_t)((s_dbg_app_in.fwd_ctrl_valid != 0u) ? 1u : 0u);
    if (d->control_att_valid != 0u)
    {
        d->control_pitch = -s_dbg_imu.euler.pitch;
        d->control_roll = s_dbg_imu.euler.roll;
        d->control_w = s_dbg_imu.gyro[2] - s_dbg_imu.bg[2];
    }
    else
    {
        d->control_pitch = 0.0f;
        d->control_roll = 0.0f;
        d->control_w = 0.0f;
    }
    if (d->control_vel_valid != 0u)
    {
        d->control_vx = s_dbg_app_in.fwd_vx;
        d->control_vy = s_dbg_app_in.fwd_vy;
    }
    else
    {
        d->control_vx = 0.0f;
        d->control_vy = 0.0f;
    }
#endif
#endif /* APP_DRVLIB_CHASSIS_ESKF_HOST_TEST */
}

AppDrvLibChassisEskfData_s AppDrvLibChassisEskfGetData(const AppDrvLibChassisEskfInstance_s *inst)
{
    AppDrvLibChassisEskfData_s d;
    memset(&d, 0, sizeof(d));
    if (inst != NULL)
        d = inst->data;
    return d;
}

#ifndef APP_DRVLIB_CHASSIS_ESKF_HOST_TEST
uint8_t AppDrvLibChassisEskfIsImuOnline(const AppDrvLibChassisEskfInstance_s *inst)
{
    (void)inst;
    return DaemonIsOnline(s_bmi088_imu.daemon);
}
#else
uint8_t AppDrvLibChassisEskfIsImuOnline(const AppDrvLibChassisEskfInstance_s *inst)
{
    (void)inst;
    return 1u;
}
#endif
