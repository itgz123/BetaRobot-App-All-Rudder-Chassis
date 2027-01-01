#ifndef CHASSIS_ESKF_CONFIG_H
#define CHASSIS_ESKF_CONFIG_H

#include "app_parameter.h"
#include "lib_chassis_eskf.h"

/* 固件和主机仿真共用滤波参数，几何来自运动学实例。 */
static inline LibChassisEskfConfig_s ChassisEskfConfig(const LibChassisConfig_s *geometry)
{
    LibChassisEskfConfig_s cfg;
    LibChassisEskfDefaultConfig(&cfg);
    cfg.chassis = *geometry;
    cfg.gravity_mps2 = APP_CHASSIS_GRAVITY;
    cfg.q_att = APP_CHASSIS_ESKF_Q_ATT;
    cfg.q_v = APP_CHASSIS_ESKF_Q_V;
    cfg.q_w = APP_CHASSIS_ESKF_Q_W;
    cfg.q_c = APP_CHASSIS_ESKF_Q_C;
    cfg.r_acc = APP_CHASSIS_ESKF_R_ACC;
    cfg.r_wheel_drive = APP_CHASSIS_ESKF_R_WHEEL_DRIVE;
    cfg.r_wheel_lateral = APP_CHASSIS_ESKF_R_WHEEL_LATERAL;
    cfg.r_gyro_w = APP_CHASSIS_ESKF_R_GYRO_W;
    cfg.r_conf = APP_CHASSIS_ESKF_R_CONF;
    cfg.p0_att = APP_CHASSIS_ESKF_P0_ATT;
    cfg.p0_v = APP_CHASSIS_ESKF_P0_V;
    cfg.p0_w = APP_CHASSIS_ESKF_P0_W;
    cfg.p0_c = APP_CHASSIS_ESKF_P0_C;
    cfg.slip_res_lo_mps = APP_CHASSIS_ESKF_SLIP_RES_LO_MPS;
    cfg.slip_res_hi_mps = APP_CHASSIS_ESKF_SLIP_RES_HI_MPS;
    cfg.slip_min_speed_mps = APP_CHASSIS_ESKF_SLIP_MIN_SPEED_MPS;
    cfg.conf_floor = APP_CHASSIS_ESKF_CONF_FLOOR;
    cfg.conf_tau_recovery_s = APP_CHASSIS_ESKF_CONF_TAU_RECOVERY_S;
    cfg.acc_scale = APP_CHASSIS_ESKF_ACC_SCALE;
    cfg.acc_lpf_rc_s = APP_CHASSIS_ESKF_ACC_LPF_RC_S;
    cfg.acc_gate_on_mps2 = APP_CHASSIS_ESKF_ACC_GATE_ON_MPS2;
    cfg.acc_gate_off_mps2 = APP_CHASSIS_ESKF_ACC_GATE_OFF_MPS2;
    return cfg;
}

#endif
