#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include "../../app_rls_parameter.h"
#ifdef BENCH_EXPERIMENTAL
#include "lib_active_set.h"
#include "lib_addm.h"
#endif
#include "../../BetaRobot/lib/lib_chassis_torque_alloc/lib_chassis_torque_alloc.c"

enum { CASES = 10000, REPEATS = 7, WARMUP = 200 };
enum { DENSE, STRUCTURED, PRUNED, SPARSE, IPM_COUNT };
#ifdef BENCH_EXPERIMENTAL
enum { ACTIVE_SET = IPM_COUNT, ADMM, SOLVERS };
static LibActiveSetWorkspace_s active_ws;
static LibAddmWorkspace_s addm_ws;
#else
enum { SOLVERS = IPM_COUNT };
#endif
static uint32_t seed = 0x12345678u;
static const float radius = 0.05025f;

static float Sample(float low, float high)
{
    seed ^= seed << 13u;
    seed ^= seed >> 17u;
    seed ^= seed << 5u;
    return low + (high - low) * ((float)(seed >> 8u) / 16777216.0f);
}

static LibChassisTorqueAllocInput_s MakeInput(int aggressive)
{
    LibChassisTorqueAllocInput_s input = {.power_enable = 1u, .power_limit_w = 70.0f};
    const float angle = Sample(-3.141593f, 3.141593f);
    const float force = Sample(0.0f, aggressive ? 502.0f : 100.0f);
    const float moment = aggressive ? 109.0f : 15.0f;
    input.wrench_fx_n = force * cosf(angle);
    input.wrench_fy_n = force * sinf(angle);
    input.wrench_mz_nm = Sample(-moment, moment);
    const float transfer = aggressive ? 0.8f : 0.25f;
    const float front = Sample(-transfer, transfer);
    const float left = Sample(-transfer, transfer);
    const float gear = 268.0f / 17.0f;
    const float drive = gear * APP_RLS_POWER_KT_INIT_NM_PER_A;
    float total_load = 0.0f;
    for (int wheel = 0; wheel < 4; ++wheel)
    {
        const float load = 1.0f + ((wheel == 0 || wheel == 3) ? front : -front) + (wheel < 2 ? left : -left);
        input.normal_force_n[wheel] = fmaxf(load, 0.0f);
        total_load += input.normal_force_n[wheel];
        input.steer_angle_rad[wheel] = Sample(-3.141593f, 3.141593f);
        const float speed = Sample(-100.0f, 100.0f);
        input.omega_radps[wheel] = speed;
        input.k1_w[wheel] = 0.25f * APP_RLS_POWER_K3_INIT_W;
        input.k3_w_per_nm2[wheel] = APP_RLS_POWER_K2_INIT_W_PER_A2 / (drive * drive);
        input.k4_w_per_radps[wheel] = copysignf(gear * APP_RLS_POWER_K1_INIT_W_PER_RADPS, speed);
        input.k_mech_w_per_n[wheel] = radius * speed;
    }
    for (int wheel = 0; wheel < 4; ++wheel)
    {
        input.normal_force_n[wheel] *= 14.0f * 9.81f / total_load;
    }
    return input;
}

#ifdef BENCH_EXPERIMENTAL
static int SolveCone(LtaWorkspace_s *ws, const float *initial, float *solution, LibActiveSetResult_s *active, LibAddmResult_s *addm)
{
    LibSocpAffine_s equalities[LTA_MAX_EQ] = {0}, bounds[LTA_MAX_INEQ] = {0};
    LibSocpAffine_s friction[4][2] = {0}, power[5] = {0};
    LibSocpCone_s cones[5] = {0};
    LibSocpProblem_s problem = {.n = LTA_VAR_NUM, .meq = ws->eq_num,
                                .eq = equalities, .ineq = bounds, .cones = cones};
    for (int col = 0; col < LTA_VAR_KXY; ++col)
    {
        problem.diagonal[col] = ws->cfg.joint_force_weight;
    }
    problem.diagonal[LTA_VAR_KXY] = 1.0f;
    problem.diagonal[LTA_VAR_KZ] = ws->cfg.joint_yaw_weight;
    const float zero[LTA_VAR_NUM] = {0};
    LtaIpmGrad(ws, zero, problem.linear);
    for (int row = 0; row < ws->eq_num; ++row)
    {
        memcpy(equalities[row].coeff, ws->eq_a[row], sizeof(ws->eq_a[row]));
        equalities[row].offset = -ws->eq_b[row];
    }
    for (int row = 0; row < ws->ineq_num; ++row)
    {
        if (ws->ineq_type[row] == LTA_INEQ_LINEAR)
        {
            LibSocpAffine_s *bound = &bounds[problem.mineq++];
            bound->coeff[ws->ineq_var[row]] = ws->ineq_a[row];
            bound->offset = ws->ineq_b[row];
        }
        else if (ws->ineq_type[row] == LTA_INEQ_FRICTION)
        {
            const int wheel = ws->ineq_wheel[row];
            const float scale = sqrtf(ws->ineq_a[row]);
            friction[wheel][0].coeff[wheel] = scale;
            friction[wheel][1].coeff[4 + wheel] = scale;
            cones[problem.ncones++] = (LibSocpCone_s){.dim = 2, .rows = friction[wheel], .axis.offset = 1.0f};
        }
        else
        {
            for (int wheel = 0; wheel < 4; ++wheel)
            {
                power[wheel].coeff[wheel] = 2.0f * sqrtf(ws->power_c * ws->power_p[wheel]);
                power[4].coeff[wheel] = -ws->power_d * ws->power_q[wheel];
            }
            LibSocpCone_s *cone = &cones[problem.ncones++];
            cone->dim = 5;
            cone->rows = power;
            cone->axis = power[4];
            cone->axis.offset = 2.0f;
        }
    }
    if (addm != NULL)
    {
        LibAddmConfig_s admm_config;
        LibAddmDefaultConfig(&admm_config);
        admm_config.tol = ws->cfg.tol;
        return LibAddmSolve(&addm_ws, &admm_config, &problem, initial, solution, addm);
    }
    LibActiveSetConfig_s config;
    LibActiveSetDefaultConfig(&config);
    config.tol = ws->cfg.tol;
    return LibActiveSetSolve(&active_ws, &config, &problem, solution, active);
}
#endif

static float Violation(LtaWorkspace_s *ws, const float *solution)
{
    float equalities[LTA_MAX_EQ], inequalities[LTA_MAX_INEQ], jacobian[LTA_MAX_INEQ][LIB_IPM_MAX_VAR];
    LtaIpmEq(ws, solution, equalities, jacobian);
    LtaIpmIneq(ws, solution, inequalities, jacobian);
    float worst = 0.0f;
    for (int row = 0; row < ws->eq_num; ++row)
    {
        if (!isfinite(equalities[row])) return INFINITY;
        worst = fmaxf(worst, fabsf(equalities[row]));
    }
    for (int row = 0; row < ws->ineq_num; ++row)
    {
        if (!isfinite(inequalities[row])) return INFINITY;
        worst = fmaxf(worst, inequalities[row]);
    }
    return worst;
}

static float Objective(LtaWorkspace_s *ws, const float *solution)
{
    float midpoint[LTA_VAR_NUM], gradient[LTA_VAR_NUM];
    for (int col = 0; col < LTA_VAR_NUM; ++col) midpoint[col] = 0.5f * solution[col];
    LtaIpmGrad(ws, midpoint, gradient);
    float value = 0.0f;
    for (int col = 0; col < LTA_VAR_NUM; ++col) value += gradient[col] * solution[col];
    return value;
}

static uint64_t NowNs(void)
{
    struct timespec stamp;
    if (clock_gettime(CLOCK_MONOTONIC_RAW, &stamp) != 0) abort();
    return (uint64_t)stamp.tv_sec * 1000000000u + (uint64_t)stamp.tv_nsec;
}

static void Benchmark(LtaWorkspace_s *ws, int group, int index, int count)
{
    const LibChassisTorqueAllocInput_s input = MakeInput(group != 0);
    LibChassisTorqueAllocOutput_s output = {0};
    float initial[LTA_VAR_NUM] = {0};
    LtaPrepareModel(ws, &input);
    if (LtaTryMinNormFastPath(ws, &input, &output, initial)) return;
    if (!LtaBuildEqualities(ws, 1u, &input) || !LtaSetEqualityRhs(ws, 1u, 0.0f, 0.0f)) abort();
    uint8_t row_counts[SOLVERS];
    uint64_t elapsed[SOLVERS][REPEATS];
    int status[SOLVERS];
    uint16_t iterations[SOLVERS];
    unsigned cuts = 0u, drops = 0u;
#ifdef BENCH_EXPERIMENTAL
    LibActiveSetResult_s active_result = {0};
    LibAddmResult_s addm_result = {0};
#endif
    float solutions[SOLVERS][LTA_VAR_NUM] = {0};
    for (int repeat = 0; repeat < REPEATS; ++repeat)
    {
        for (int turn = 0; turn < count; ++turn)
        {
            const int solver = (index + WARMUP + repeat + turn) % count;
            ws->cfg.use_structured_ipm = (uint8_t)(solver >= STRUCTURED && solver <= SPARSE);
            ws->cfg.prune_redundant_torque_bounds = (uint8_t)(solver == PRUNED || solver == SPARSE);
            ws->cfg.use_sparse_residuals = (uint8_t)(solver == SPARSE);
            LtaBuildInequalities(ws, 0u);
            row_counts[solver] = ws->ineq_num;
            const uint64_t start = NowNs();
            if (solver < IPM_COUNT)
            {
                memcpy(ws->x, initial, sizeof(initial));
                iterations[solver] = 0;
                status[solver] = LtaStageSolve(ws, 1u, &iterations[solver]);
            }
#ifdef BENCH_EXPERIMENTAL
            else if (solver == ACTIVE_SET)
            {
                status[solver] = SolveCone(ws, initial, solutions[solver], &active_result, NULL);
            }
            else
            {
                status[solver] = SolveCone(ws, initial, solutions[solver], NULL, &addm_result);
            }
#endif
            elapsed[solver][repeat] = NowNs() - start;
            if (solver < IPM_COUNT) memcpy(solutions[solver], ws->x, sizeof(initial));
        }
    }
    if (index < 0) return;
    ws->cfg.prune_redundant_torque_bounds = 0u;
    LtaBuildInequalities(ws, 0u);
#ifdef BENCH_EXPERIMENTAL
    iterations[ACTIVE_SET] = active_result.iterations;
    iterations[ADMM] = addm_result.iterations;
    cuts = active_result.cuts;
    drops = active_result.drops;
#endif
    printf("%d,%d,%u,%u,%u,%u,%u", group, index, (unsigned)output.min_norm_violation_mask,
           cuts, drops, (unsigned)row_counts[STRUCTURED], (unsigned)row_counts[PRUNED]);
    for (int solver = 0; solver < count; ++solver)
    {
        const float *solution = solutions[solver];
        printf(",%d,%u", status[solver], (unsigned)iterations[solver]);
        if (status[solver] == 0)
        {
            LibChassisTorqueAllocOutput_s checked = {0};
            LtaFillOutput(ws, &input, &checked, solution);
            float excess_n = 0.0f;
            float excess_nm = 0.0f;
            for (int wheel = 0; wheel < 4; ++wheel)
            {
                const float force = hypotf(checked.radial_force_n[wheel], checked.lateral_force_n[wheel]);
                excess_n = fmaxf(excess_n, force - ws->fric_radius_n[wheel]);
                excess_nm = fmaxf(excess_nm, fabsf(checked.wheel_torque_nm[wheel]) - ws->cfg.torque_max_nm[wheel]);
            }
            printf(",%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g", Violation(ws, solution), Objective(ws, solution),
                   checked.k_xy, checked.k_z, excess_n, fmaxf(0.0f, checked.power_w - input.power_limit_w), excess_nm);
        }
        else printf(",nan,nan,nan,nan,nan,nan,nan");
        for (int repeat = 0; repeat < REPEATS; ++repeat) printf(",%llu", (unsigned long long)elapsed[solver][repeat]);
    }
    putchar('\n');
}

int main(int argc, char **argv)
{
    LibChassisTorqueAllocInstance_s instance;
    LibChassisTorqueAllocInstance_s *ws = &instance;
    LibChassisTorqueAllocConfig_s config;
    LibChassisTorqueAllocDefaultConfig(&config);
    if (argc >= 2) config.tol = strtof(argv[1], NULL);
    const int ipm_only = argc == 3 && strcmp(argv[2], "--ipm-only") == 0;
    const int count = ipm_only ? IPM_COUNT : SOLVERS;
    config.max_iter = 16u;
    config.joint_yaw_weight = 0.5f;
    for (int wheel = 0; wheel < 4; ++wheel)
    {
        config.x_m[wheel] = (wheel == 0 || wheel == 3) ? 0.1535f : -0.1535f;
        config.y_m[wheel] = wheel < 2 ? 0.1535f : -0.1535f;
        config.radius_m[wheel] = radius;
        config.torque_max_nm[wheel] = 125.5f * radius;
    }
    printf("%d,%d,%.9g,%d\n", CASES, REPEATS, config.tol, count);
    const int groups = ipm_only ? 3 : 2;
    uint32_t aggressive_seed = 0u;
    for (int group = 0; group < groups; ++group)
    {
        if (group == 1) aggressive_seed = seed;
        if (group == 2)
        {
            seed = aggressive_seed;
            config.torque_max_nm[0] = 12.0f * radius;
            config.torque_max_nm[1] = 24.0f * radius;
        }
        if (LibChassisTorqueAllocInit(ws, &config) != 0) return 1;
        for (int index = -WARMUP; index < CASES; ++index) Benchmark(ws, group, index, count);
    }
    return 0;
}
