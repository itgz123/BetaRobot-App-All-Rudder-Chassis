/* 本车 BMI088 安装、标定及独立姿态。 */
#include "chassis_imu.h"
#include "app_parameter.h"
#include "robot_def.h"
#include "drv_bmi088.h"
#include "lib_imu_eskf.h"
#include "drv_daemon.h"
#if APP_IMU_VOFA_ENABLE
#include "drv_vofa.h"
#endif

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

#if APP_IMU_VOFA_ENABLE
/* 保留原 19 通道布局，帧由 app 统一发送。 */
static void ChassisImuVofa(const LibImuEskfData_s *d)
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

int8_t ChassisImuInit(void)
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

const LibImuEskfData_s *ChassisImuUpdate(void)
{
    const BMI088_Data_t sample = BMI088Read(&s_bmi088_imu, BMI088_READ_LATEST);
    LibImuEskfUpdate(&s_bmi088_eskf, sample.gyro, sample.acc, BMI088GetTemperature(&s_bmi088_imu), sample.time_stamp_g);
#if APP_IMU_VOFA_ENABLE
    ChassisImuVofa(&s_bmi088_eskf.data);
#endif
    return &s_bmi088_eskf.data;
}

uint8_t ChassisImuOnline(void)
{
    return DaemonIsOnline(s_bmi088_imu.daemon);
}
