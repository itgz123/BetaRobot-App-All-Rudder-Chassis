/**
 * @file lib_rls_chassis.c
 * @brief 整车三轴 RLS 封装实现，模型见 lib_rls_chassis.h
 */

#ifndef LIB_RLS_STANDALONE
#include "app_cfg.h"
#endif

#include "lib_rls_chassis.h"

#ifdef LIB_RLS_USED

#include <math.h>
#include <stddef.h>

LIB_RLS_INSTANCE_DEF(s_chassis_x_rls, 3);
LIB_RLS_INSTANCE_DEF(s_chassis_y_rls, 3);
LIB_RLS_INSTANCE_DEF(s_chassis_z_rls, 3);

static struct
{
    LibRlsChassisConfig_s cfg;
    uint8_t initialized;
} s_chassis;

static uint8_t Chassis_IsFinite(float v)
{
    return (uint8_t)(isfinite(v) != 0);
}

static float Chassis_Sign(float v)
{
    if (v > 0.0f)
    {
        return 1.0f;
    }
    if (v < 0.0f)
    {
        return -1.0f;
    }
    return 0.0f;
}

static LibRls_Config_s Chassis_RlsConfig(const LibRlsChassisConfig_s *cfg, const float *theta_init)
{
    const LibRls_Config_s rls_cfg = {
        .lambda = cfg->lambda,
        .p_init = cfg->p_init,
        .p_min = cfg->p_min,
        .p_max = cfg->p_max,
        .param_min = cfg->param_min,
        .param_max = cfg->param_max,
        .innovation_limit = cfg->innovation_limit,
        .fail_policy = LIB_RLS_FAIL_FREEZE,
        .theta_init = theta_init,
    };
    return rls_cfg;
}

static void Chassis_FillParams(LibRlsChassisOutput_s *out)
{
    out->mass_x_kg = s_chassis_x_rls.theta[0] * LIB_RLS_CHASSIS_MASS_SCALE_KG;
    out->fc_x_n = s_chassis_x_rls.theta[1] * LIB_RLS_CHASSIS_FC_SCALE_N;
    out->b_x_ns_per_m = s_chassis_x_rls.theta[2] * LIB_RLS_CHASSIS_B_SCALE_NS_PER_M;

    out->mass_y_kg = s_chassis_y_rls.theta[0] * LIB_RLS_CHASSIS_MASS_SCALE_KG;
    out->fc_y_n = s_chassis_y_rls.theta[1] * LIB_RLS_CHASSIS_FC_SCALE_N;
    out->b_y_ns_per_m = s_chassis_y_rls.theta[2] * LIB_RLS_CHASSIS_B_SCALE_NS_PER_M;

    out->jz_kgm2 = s_chassis_z_rls.theta[0] * LIB_RLS_CHASSIS_J_SCALE_KGM2;
    out->fc_z_nm = s_chassis_z_rls.theta[1] * LIB_RLS_CHASSIS_FC_Z_SCALE_NM;
    out->b_z_nms_per_rad = s_chassis_z_rls.theta[2] * LIB_RLS_CHASSIS_B_Z_SCALE_NMS_PER_RAD;
}

void LibRlsChassisDefaultConfig(LibRlsChassisConfig_s *cfg)
{
    if (cfg == NULL)
    {
        return;
    }
    cfg->mass_init_kg = 14.0f;
    cfg->fc_x_init_n = 0.0f;
    cfg->b_x_init_ns_per_m = 0.0f;
    cfg->fc_y_init_n = 0.0f;
    cfg->b_y_init_ns_per_m = 0.0f;
    cfg->jz_init_kgm2 = 0.0f;
    cfg->fc_z_init_nm = 0.0f;
    cfg->b_z_init_nms_per_rad = 0.0f;
    cfg->gravity_mps2 = 9.81f;
    cfg->lambda = 0.999f;
    cfg->p_init = 100.0f;
    cfg->p_min = 1.0e-9f;
    cfg->p_max = 1.0e6f;
    cfg->param_min = 0.0f;
    cfg->param_max = 10.0f;
    cfg->innovation_limit = 0.0f;
    cfg->update_enable = 0u;
}

int8_t LibRlsChassisInit(const LibRlsChassisConfig_s *cfg)
{
    if (cfg == NULL)
    {
        return -1;
    }
    if (Chassis_IsFinite(cfg->mass_init_kg) == 0u || Chassis_IsFinite(cfg->fc_x_init_n) == 0u ||
        Chassis_IsFinite(cfg->b_x_init_ns_per_m) == 0u || Chassis_IsFinite(cfg->fc_y_init_n) == 0u ||
        Chassis_IsFinite(cfg->b_y_init_ns_per_m) == 0u || Chassis_IsFinite(cfg->jz_init_kgm2) == 0u ||
        Chassis_IsFinite(cfg->fc_z_init_nm) == 0u || Chassis_IsFinite(cfg->b_z_init_nms_per_rad) == 0u ||
        Chassis_IsFinite(cfg->gravity_mps2) == 0u || cfg->gravity_mps2 <= 0.0f)
    {
        return -1;
    }

    const float theta_x[3] = {
        cfg->mass_init_kg / LIB_RLS_CHASSIS_MASS_SCALE_KG,
        cfg->fc_x_init_n / LIB_RLS_CHASSIS_FC_SCALE_N,
        cfg->b_x_init_ns_per_m / LIB_RLS_CHASSIS_B_SCALE_NS_PER_M,
    };
    const float theta_y[3] = {
        cfg->mass_init_kg / LIB_RLS_CHASSIS_MASS_SCALE_KG,
        cfg->fc_y_init_n / LIB_RLS_CHASSIS_FC_SCALE_N,
        cfg->b_y_init_ns_per_m / LIB_RLS_CHASSIS_B_SCALE_NS_PER_M,
    };
    const float theta_z[3] = {
        cfg->jz_init_kgm2 / LIB_RLS_CHASSIS_J_SCALE_KGM2,
        cfg->fc_z_init_nm / LIB_RLS_CHASSIS_FC_Z_SCALE_NM,
        cfg->b_z_init_nms_per_rad / LIB_RLS_CHASSIS_B_Z_SCALE_NMS_PER_RAD,
    };
    const LibRls_Config_s rls_x = Chassis_RlsConfig(cfg, theta_x);
    const LibRls_Config_s rls_y = Chassis_RlsConfig(cfg, theta_y);
    const LibRls_Config_s rls_z = Chassis_RlsConfig(cfg, theta_z);

    s_chassis.initialized = 0u;
    if (LibRlsInit(&s_chassis_x_rls, &rls_x) != LIB_RLS_OK ||
        LibRlsInit(&s_chassis_y_rls, &rls_y) != LIB_RLS_OK ||
        LibRlsInit(&s_chassis_z_rls, &rls_z) != LIB_RLS_OK)
    {
        return -1;
    }
    s_chassis.cfg = *cfg;
    s_chassis.initialized = 1u;
    return 0;
}

void LibRlsChassisReset(void)
{
    if (s_chassis.initialized != 0u)
    {
        (void)LibRlsReset(&s_chassis_x_rls);
        (void)LibRlsReset(&s_chassis_y_rls);
        (void)LibRlsReset(&s_chassis_z_rls);
    }
}

void LibRlsChassisUpdate(const LibRlsChassisInput_s *in, LibRlsChassisOutput_s *out)
{
    float phi_x[3];
    float phi_y[3];
    float phi_z[3];
    uint8_t input_ok = 1u;

    if (out == NULL)
    {
        return;
    }
    *out = (LibRlsChassisOutput_s){0};
    out->status[0] = LIB_RLS_ERR_ARG;
    out->status[1] = LIB_RLS_ERR_ARG;
    out->status[2] = LIB_RLS_ERR_ARG;
    if (s_chassis.initialized == 0u)
    {
        return;
    }

    Chassis_FillParams(out);
    out->status[0] = s_chassis_x_rls.status;
    out->status[1] = s_chassis_y_rls.status;
    out->status[2] = s_chassis_z_rls.status;
    out->update_count[0] = s_chassis_x_rls.update_count;
    out->update_count[1] = s_chassis_y_rls.update_count;
    out->update_count[2] = s_chassis_z_rls.update_count;
    out->frozen[0] = s_chassis_x_rls.frozen;
    out->frozen[1] = s_chassis_y_rls.frozen;
    out->frozen[2] = s_chassis_z_rls.frozen;
    if (in == NULL)
    {
        return;
    }

    if (Chassis_IsFinite(in->fx_n) == 0u || Chassis_IsFinite(in->fy_n) == 0u || Chassis_IsFinite(in->mz_nm) == 0u ||
        Chassis_IsFinite(in->ax_mps2) == 0u || Chassis_IsFinite(in->ay_mps2) == 0u ||
        Chassis_IsFinite(in->alpha_radps2) == 0u || Chassis_IsFinite(in->vx_mps) == 0u ||
        Chassis_IsFinite(in->vy_mps) == 0u || Chassis_IsFinite(in->w_radps) == 0u ||
        Chassis_IsFinite(in->pitch_rad) == 0u || Chassis_IsFinite(in->roll_rad) == 0u)
    {
        input_ok = 0u;
    }
    if (input_ok == 0u)
    {
        return;
    }

    const float sin_pitch = sinf(in->pitch_rad);
    const float sin_roll = sinf(in->roll_rad);

    phi_x[0] = LIB_RLS_CHASSIS_MASS_SCALE_KG * (in->ax_mps2 + s_chassis.cfg.gravity_mps2 * sin_pitch);
    phi_x[1] = LIB_RLS_CHASSIS_FC_SCALE_N * Chassis_Sign(in->vx_mps);
    phi_x[2] = LIB_RLS_CHASSIS_B_SCALE_NS_PER_M * in->vx_mps;

    phi_y[0] = LIB_RLS_CHASSIS_MASS_SCALE_KG * (in->ay_mps2 + s_chassis.cfg.gravity_mps2 * sin_roll);
    phi_y[1] = LIB_RLS_CHASSIS_FC_SCALE_N * Chassis_Sign(in->vy_mps);
    phi_y[2] = LIB_RLS_CHASSIS_B_SCALE_NS_PER_M * in->vy_mps;

    phi_z[0] = LIB_RLS_CHASSIS_J_SCALE_KGM2 * in->alpha_radps2;
    phi_z[1] = LIB_RLS_CHASSIS_FC_Z_SCALE_NM * Chassis_Sign(in->w_radps);
    phi_z[2] = LIB_RLS_CHASSIS_B_Z_SCALE_NMS_PER_RAD * in->w_radps;

    out->valid = 1u;
    out->updated_mask = 0u;

    if ((s_chassis.cfg.update_enable != 0u) && (in->valid != 0u))
    {
        if (s_chassis_x_rls.frozen == 0u)
        {
            const LibRls_Status_e st = LibRlsUpdate(&s_chassis_x_rls, phi_x, in->fx_n);
            out->status[0] = st;
            if (st == LIB_RLS_OK)
            {
                out->updated_mask = (uint8_t)(out->updated_mask | 0x01u);
                out->innovation[0] = s_chassis_x_rls.last_innovation;
            }
        }
        if (s_chassis_y_rls.frozen == 0u)
        {
            const LibRls_Status_e st = LibRlsUpdate(&s_chassis_y_rls, phi_y, in->fy_n);
            out->status[1] = st;
            if (st == LIB_RLS_OK)
            {
                out->updated_mask = (uint8_t)(out->updated_mask | 0x02u);
                out->innovation[1] = s_chassis_y_rls.last_innovation;
            }
        }
        if (s_chassis_z_rls.frozen == 0u)
        {
            const LibRls_Status_e st = LibRlsUpdate(&s_chassis_z_rls, phi_z, in->mz_nm);
            out->status[2] = st;
            if (st == LIB_RLS_OK)
            {
                out->updated_mask = (uint8_t)(out->updated_mask | 0x04u);
                out->innovation[2] = s_chassis_z_rls.last_innovation;
            }
        }
    }

    Chassis_FillParams(out);
    out->predicted_fx_n = phi_x[0] * s_chassis_x_rls.theta[0] +
                          phi_x[1] * s_chassis_x_rls.theta[1] +
                          phi_x[2] * s_chassis_x_rls.theta[2];
    out->predicted_fy_n = phi_y[0] * s_chassis_y_rls.theta[0] +
                          phi_y[1] * s_chassis_y_rls.theta[1] +
                          phi_y[2] * s_chassis_y_rls.theta[2];
    out->predicted_mz_nm = phi_z[0] * s_chassis_z_rls.theta[0] +
                           phi_z[1] * s_chassis_z_rls.theta[1] +
                           phi_z[2] * s_chassis_z_rls.theta[2];
    out->update_count[0] = s_chassis_x_rls.update_count;
    out->update_count[1] = s_chassis_y_rls.update_count;
    out->update_count[2] = s_chassis_z_rls.update_count;
    out->frozen[0] = s_chassis_x_rls.frozen;
    out->frozen[1] = s_chassis_y_rls.frozen;
    out->frozen[2] = s_chassis_z_rls.frozen;
}

#endif /* LIB_RLS_USED */
