/**
 * @file lib_rls_power.c
 * @brief 功率 RLS 封装实现，模型见 lib_rls_power.h
 */

#ifndef LIB_RLS_STANDALONE
#include "app_cfg.h"
#endif

#include "lib_rls_power.h"

#ifdef LIB_RLS_USED

#include <math.h>
#include <stddef.h>

/* 归一化参数空间：θ = [Kt_w/s0, Kt_s/s1, k1/s2, k2/s3] */
LIB_RLS_INSTANCE_DEF(s_power_rls, 4);

static struct
{
    LibRlsPowerConfig_s cfg;
    uint8_t initialized;
} s_power;

static uint8_t Power_IsFinite(float v)
{
    return (uint8_t)(isfinite(v) != 0);
}

static float Power_GetKtWheel(void)
{
    return s_power_rls.theta[0] * LIB_RLS_POWER_KT_WHEEL_SCALE;
}

static float Power_GetKtSteer(void)
{
    return s_power_rls.theta[1] * LIB_RLS_POWER_KT_STEER_SCALE;
}

static float Power_GetK1(void)
{
    return s_power_rls.theta[2] * LIB_RLS_POWER_K1_SCALE;
}

static float Power_GetK2(void)
{
    return s_power_rls.theta[3] * LIB_RLS_POWER_K2_SCALE;
}

static void Power_FillParams(LibRlsPowerOutput_s *out)
{
    out->kt_wheel_nm_per_a = Power_GetKtWheel();
    out->kt_steer_nm_per_a = Power_GetKtSteer();
    out->k1_w_per_radps = Power_GetK1();
    out->k2_w_per_a2 = Power_GetK2();
    out->k3_idle_w = s_power.cfg.k3_idle_w;
}

void LibRlsPowerDefaultConfig(LibRlsPowerConfig_s *cfg)
{
    if (cfg == NULL)
    {
        return;
    }
    cfg->kt_wheel_init_nm_per_a = LIB_RLS_POWER_KT_WHEEL_SCALE;
    cfg->kt_steer_init_nm_per_a = LIB_RLS_POWER_KT_STEER_SCALE;
    cfg->k1_init_w_per_radps = 0.0f;
    cfg->k2_init_w_per_a2 = 0.0f;
    cfg->k3_idle_w = 0.0f;
    cfg->lambda = 0.999f;
    cfg->p_init = 100.0f;
    cfg->p_min = 1.0e-9f;
    cfg->p_max = 1.0e6f;
    cfg->param_min = 0.0f;
    cfg->param_max = 10.0f;
    cfg->innovation_limit_w = 0.0f;
    cfg->update_enable = 0u;
}

int8_t LibRlsPowerInit(const LibRlsPowerConfig_s *cfg)
{
    if (cfg == NULL)
    {
        return -1;
    }
    if (Power_IsFinite(cfg->kt_wheel_init_nm_per_a) == 0u || Power_IsFinite(cfg->kt_steer_init_nm_per_a) == 0u ||
        Power_IsFinite(cfg->k1_init_w_per_radps) == 0u || Power_IsFinite(cfg->k2_init_w_per_a2) == 0u ||
        Power_IsFinite(cfg->k3_idle_w) == 0u)
    {
        return -1;
    }

    const float theta_init[4] = {
        cfg->kt_wheel_init_nm_per_a / LIB_RLS_POWER_KT_WHEEL_SCALE,
        cfg->kt_steer_init_nm_per_a / LIB_RLS_POWER_KT_STEER_SCALE,
        cfg->k1_init_w_per_radps / LIB_RLS_POWER_K1_SCALE,
        cfg->k2_init_w_per_a2 / LIB_RLS_POWER_K2_SCALE,
    };
    const LibRls_Config_s rls_cfg = {
        .lambda = cfg->lambda,
        .p_init = cfg->p_init,
        .p_min = cfg->p_min,
        .p_max = cfg->p_max,
        .param_min = cfg->param_min,
        .param_max = cfg->param_max,
        .innovation_limit = cfg->innovation_limit_w,
        .fail_policy = LIB_RLS_FAIL_FREEZE,
        .theta_init = theta_init,
    };

    s_power.initialized = 0u;
    if (LibRlsInit(&s_power_rls, &rls_cfg) != LIB_RLS_OK)
    {
        return -1;
    }
    s_power.cfg = *cfg;
    s_power.initialized = 1u;
    return 0;
}

void LibRlsPowerReset(void)
{
    if (s_power.initialized != 0u)
    {
        (void)LibRlsReset(&s_power_rls);
    }
}

void LibRlsPowerUpdate(const LibRlsPowerInput_s *in, LibRlsPowerOutput_s *out)
{
    float sum_wheel_iw = 0.0f;
    float sum_steer_iw = 0.0f;
    float sum_abs_omega = 0.0f;
    float sum_i2 = 0.0f;
    float phi[4];
    float y;
    uint8_t i;
    uint8_t input_ok = 1u;

    if (out == NULL)
    {
        return;
    }
    *out = (LibRlsPowerOutput_s){0};
    out->status = LIB_RLS_ERR_ARG;
    if (s_power.initialized == 0u)
    {
        return;
    }

    Power_FillParams(out);
    out->status = s_power_rls.status;
    if (in == NULL)
    {
        return;
    }

    if (Power_IsFinite(in->power_meas_w) == 0u)
    {
        input_ok = 0u;
    }
    for (i = 0u; i < (uint8_t)LIB_RLS_POWER_MOTOR_NUM; i++)
    {
        if (Power_IsFinite(in->current_a[i]) == 0u || Power_IsFinite(in->speed_radps[i]) == 0u)
        {
            input_ok = 0u;
        }
    }
    if (input_ok == 0u)
    {
        return;
    }

    for (i = 0u; i < (uint8_t)LIB_RLS_POWER_WHEEL_NUM; i++)
    {
        sum_wheel_iw += in->current_a[i] * in->speed_radps[i];
    }
    for (i = (uint8_t)LIB_RLS_POWER_WHEEL_NUM; i < (uint8_t)LIB_RLS_POWER_MOTOR_NUM; i++)
    {
        sum_steer_iw += in->current_a[i] * in->speed_radps[i];
    }
    for (i = 0u; i < (uint8_t)LIB_RLS_POWER_MOTOR_NUM; i++)
    {
        sum_abs_omega += fabsf(in->speed_radps[i]);
        sum_i2 += in->current_a[i] * in->current_a[i];
    }

    phi[0] = LIB_RLS_POWER_KT_WHEEL_SCALE * sum_wheel_iw;
    phi[1] = LIB_RLS_POWER_KT_STEER_SCALE * sum_steer_iw;
    phi[2] = LIB_RLS_POWER_K1_SCALE * sum_abs_omega;
    phi[3] = LIB_RLS_POWER_K2_SCALE * sum_i2;
    y = in->power_meas_w - s_power.cfg.k3_idle_w;

    out->valid = 1u;
    out->updated = 0u;
    out->status = s_power_rls.status;

    if ((s_power.cfg.update_enable != 0u) && (in->valid != 0u) && (s_power_rls.frozen == 0u))
    {
        const LibRls_Status_e status = LibRlsUpdate(&s_power_rls, phi, y);
        out->status = status;
        out->updated = (uint8_t)((status == LIB_RLS_OK) ? 1u : 0u);
        out->innovation_w = s_power_rls.last_innovation;
    }

    Power_FillParams(out);
    out->mechanical_wheel_w = out->kt_wheel_nm_per_a * sum_wheel_iw;
    out->mechanical_steer_w = out->kt_steer_nm_per_a * sum_steer_iw;
    out->speed_loss_w = out->k1_w_per_radps * sum_abs_omega;
    out->copper_loss_w = out->k2_w_per_a2 * sum_i2;
    out->predicted_power_w = out->mechanical_wheel_w + out->mechanical_steer_w +
                             out->speed_loss_w + out->copper_loss_w + out->k3_idle_w;
    out->update_count = s_power_rls.update_count;
    out->frozen = s_power_rls.frozen;
}

#endif /* LIB_RLS_USED */
