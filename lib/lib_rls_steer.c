/**
 * @file lib_rls_steer.c
 * @brief 舵向/轮组 RLS 封装实现，模型见 lib_rls_steer.h
 */

#ifndef LIB_RLS_STANDALONE
#include "app_cfg.h"
#endif

#include "lib_rls_steer.h"

#ifdef LIB_RLS_USED

#include <math.h>
#include <stddef.h>

LIB_RLS_INSTANCE_DEF(s_steer_rls0, 3);
LIB_RLS_INSTANCE_DEF(s_steer_rls1, 3);
LIB_RLS_INSTANCE_DEF(s_steer_rls2, 3);
LIB_RLS_INSTANCE_DEF(s_steer_rls3, 3);

static LibRls_Instance_s *const s_steer_rls[LIB_RLS_STEER_MOTOR_NUM] = {
    &s_steer_rls0,
    &s_steer_rls1,
    &s_steer_rls2,
    &s_steer_rls3,
};

static struct
{
    LibRlsSteerConfig_s cfg;
    uint8_t initialized;
} s_steer;

static uint8_t Steer_IsFinite(float v)
{
    return (uint8_t)(isfinite(v) != 0);
}

static float Steer_Sign(float v)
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

static void Steer_FillOne(uint8_t motor, LibRlsSteerOutput_s *out)
{
    LibRls_Instance_s *const inst = s_steer_rls[motor];
    out->j_kgm2[motor] = inst->theta[0] * LIB_RLS_STEER_J_SCALE_KGM2;
    out->b_nms_per_rad[motor] = inst->theta[1] * LIB_RLS_STEER_B_SCALE_NMS_PER_RAD;
    out->fc_nm[motor] = inst->theta[2] * LIB_RLS_STEER_FC_SCALE_NM;
}

void LibRlsSteerDefaultConfig(LibRlsSteerConfig_s *cfg)
{
    if (cfg == NULL)
    {
        return;
    }
    cfg->kt_nm_per_a = 0.741f;
    cfg->bias_torque_nm = 0.0f;
    cfg->j_init_kgm2 = 0.0f;
    cfg->b_init_nms_per_rad = 0.0f;
    cfg->fc_init_nm = 0.0f;
    cfg->lambda = 0.999f;
    cfg->p_init = 100.0f;
    cfg->p_min = 1.0e-9f;
    cfg->p_max = 1.0e6f;
    cfg->param_min = 0.0f;
    cfg->param_max = 10.0f;
    cfg->innovation_limit_nm = 0.0f;
    cfg->update_enable = 0u;
}

int8_t LibRlsSteerInit(const LibRlsSteerConfig_s *cfg)
{
    float theta_init[3];
    uint8_t i;

    if (cfg == NULL)
    {
        return -1;
    }
    if (Steer_IsFinite(cfg->kt_nm_per_a) == 0u || Steer_IsFinite(cfg->bias_torque_nm) == 0u ||
        Steer_IsFinite(cfg->j_init_kgm2) == 0u || Steer_IsFinite(cfg->b_init_nms_per_rad) == 0u ||
        Steer_IsFinite(cfg->fc_init_nm) == 0u)
    {
        return -1;
    }

    theta_init[0] = cfg->j_init_kgm2 / LIB_RLS_STEER_J_SCALE_KGM2;
    theta_init[1] = cfg->b_init_nms_per_rad / LIB_RLS_STEER_B_SCALE_NMS_PER_RAD;
    theta_init[2] = cfg->fc_init_nm / LIB_RLS_STEER_FC_SCALE_NM;

    const LibRls_Config_s rls_cfg = {
        .lambda = cfg->lambda,
        .p_init = cfg->p_init,
        .p_min = cfg->p_min,
        .p_max = cfg->p_max,
        .param_min = cfg->param_min,
        .param_max = cfg->param_max,
        .innovation_limit = cfg->innovation_limit_nm,
        .fail_policy = LIB_RLS_FAIL_FREEZE,
        .theta_init = theta_init,
    };

    s_steer.initialized = 0u;
    for (i = 0u; i < (uint8_t)LIB_RLS_STEER_MOTOR_NUM; i++)
    {
        if (LibRlsInit(s_steer_rls[i], &rls_cfg) != LIB_RLS_OK)
        {
            return -1;
        }
    }
    s_steer.cfg = *cfg;
    s_steer.initialized = 1u;
    return 0;
}

void LibRlsSteerReset(void)
{
    uint8_t i;

    if (s_steer.initialized == 0u)
    {
        return;
    }
    for (i = 0u; i < (uint8_t)LIB_RLS_STEER_MOTOR_NUM; i++)
    {
        (void)LibRlsReset(s_steer_rls[i]);
    }
}

void LibRlsSteerUpdate(const LibRlsSteerInput_s *in, LibRlsSteerOutput_s *out)
{
    uint8_t i;

    if (out == NULL)
    {
        return;
    }
    *out = (LibRlsSteerOutput_s){0};
    for (i = 0u; i < (uint8_t)LIB_RLS_STEER_MOTOR_NUM; i++)
    {
        out->status[i] = LIB_RLS_ERR_ARG;
    }
    if (s_steer.initialized == 0u)
    {
        return;
    }

    for (i = 0u; i < (uint8_t)LIB_RLS_STEER_MOTOR_NUM; i++)
    {
        LibRls_Instance_s *const inst = s_steer_rls[i];
        Steer_FillOne(i, out);
        out->status[i] = inst->status;
        out->update_count[i] = inst->update_count;
        out->frozen[i] = inst->frozen;
    }
    if (in == NULL)
    {
        return;
    }

    for (i = 0u; i < (uint8_t)LIB_RLS_STEER_MOTOR_NUM; i++)
    {
        LibRls_Instance_s *const inst = s_steer_rls[i];
        const uint8_t bit = (uint8_t)(1u << i);
        const float current = in->current_a[i];
        const float omega = in->speed_radps[i];
        const float alpha = in->alpha_radps2[i];

        if ((in->valid_mask & bit) == 0u)
        {
            continue;
        }
        if (Steer_IsFinite(current) == 0u || Steer_IsFinite(omega) == 0u || Steer_IsFinite(alpha) == 0u)
        {
            continue;
        }

        const float sign = Steer_Sign(omega);
        float phi[3];
        phi[0] = LIB_RLS_STEER_J_SCALE_KGM2 * alpha;
        phi[1] = LIB_RLS_STEER_B_SCALE_NMS_PER_RAD * omega;
        phi[2] = LIB_RLS_STEER_FC_SCALE_NM * sign;
        const float y = s_steer.cfg.kt_nm_per_a * current - s_steer.cfg.bias_torque_nm;

        out->valid_mask = (uint8_t)(out->valid_mask | bit);
        if ((s_steer.cfg.update_enable != 0u) && (inst->frozen == 0u))
        {
            const LibRls_Status_e st = LibRlsUpdate(inst, phi, y);
            out->status[i] = st;
            if (st == LIB_RLS_OK)
            {
                out->updated_mask = (uint8_t)(out->updated_mask | bit);
                out->innovation_nm[i] = inst->last_innovation;
            }
        }

        Steer_FillOne(i, out);
        out->predicted_torque_nm[i] = phi[0] * inst->theta[0] +
                                       phi[1] * inst->theta[1] +
                                       phi[2] * inst->theta[2] + s_steer.cfg.bias_torque_nm;
        out->update_count[i] = inst->update_count;
        out->frozen[i] = inst->frozen;
    }
}

#endif /* LIB_RLS_USED */
