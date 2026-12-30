#include "app_parameter.h"
#if APP_CHASSIS_WHEEL_ID_ENABLE
#include "wheel_id.h"
#include "robot_def.h"
#include "drv_vofa.h"
#include <math.h>

/* 四轮共享参考，各自做速度 PI。不使用单圈角解绕，高速丢一拍也不会误判转向。 */
typedef enum { WAIT, SETTLE, RAMP, HOLD, SINE, REST, DONE, FAULT } Phase;
typedef enum { OK, LINK, IMU, FEEDBACK, TEMPERATURE, CURRENT, SPEED, TIMING, TRACKING } Fault;
static const float levels[] = {2, 5, 10, 16, 22, 28, 32, 35, 42, 45, 48, 50, 0};
static const float low_accel[] = {40, 65, 90};
static struct
{
    Phase phase;
    Fault fault;
    unsigned wheel, pass, level, freq, saturated;
    uint64_t start, last, feedback[4];
    float ref, from, target, duration, integral[4];
} id;
static uint32_t sequence;

void WheelIdInit(void)
{
    id = (typeof(id)){0};
    sequence = 0;
}

static bool Abort(Fault fault, unsigned wheel)
{
    id.phase = FAULT;
    id.fault = fault;
    id.wheel = wheel;
    id.ref = 0;
    return false;
}

static void StartRamp(uint64_t now)
{
    id.phase = RAMP;
    id.start = now;
    id.from = id.ref;
    id.target = (id.pass & 1u ? -1.0f : 1.0f) * levels[id.level];
    const float a = fmaxf(fabsf(id.from), fabsf(id.target)) > 22 ? 18.0f : low_accel[id.pass / 2];
    /* 三次平滑插值最大斜率 1.5。短段至少 0.22 s，减小 jerk。 */
    id.duration = fmaxf(0.22f, 1.5f * fabsf(id.target - id.from) / a);
}

static void Advance(uint64_t now)
{
    const float t = (float)(now - id.start) * 1e-6f;
    switch (id.phase)
    {
    case SETTLE:
        if (now - id.start >= APP_CHASSIS_WHEEL_ID_SETTLE_US)
        {
            id.phase = SINE;
            id.start = now;
            id.freq = 2;
        }
        break;
    case SINE:
        /* 正反各 3 s，偏置正弦在换段时速度、加速度均回零。 */
        id.ref = (t < 3 ? 4.0f : -4.0f) * (1 - cosf(6.2831853f * (float)id.freq * t));
        if (t >= 6)
        {
            id.ref = 0;
            id.start = now;
            if (++id.freq > 4)
                StartRamp(now);
        }
        break;
    case RAMP:
    {
        const float u = fminf(t / id.duration, 1.0f);
        id.ref = id.from + (id.target - id.from) * u * u * (3 - 2 * u);
        if (u >= 1)
        {
            id.ref = id.target;
            id.phase = id.target == 0 ? REST : HOLD;
            id.start = now;
        }
        break;
    }
    case HOLD:
        if (t >= 1.6f)
        {
            ++id.level;
            StartRamp(now);
        }
        break;
    case REST:
        if (t >= 0.8f)
        {
            id.level = 0;
            if (++id.pass == 2 * sizeof(low_accel) / sizeof(low_accel[0]))
                id.phase = DONE;
            else
                StartRamp(now);
        }
        break;
    default:
        break;
    }
}

bool WheelIdStep(const WheelSample *s, uint64_t now, float torque[4])
{
    for (unsigned i = 0; i < 4; ++i)
        torque[i] = 0;
    id.saturated = 0;
    if (s->stop)
        id = (typeof(id)){0};
    if (s->stop || id.phase == FAULT || id.phase == DONE)
        return false;
    if (!s->enabled)
        return id.phase == WAIT ? false : Abort(LINK, 0);
    if (id.phase == WAIT)
    {
        id.phase = SETTLE;
        id.start = now;
    }
    if (!s->imu_valid)
        return Abort(IMU, 0);
    if (id.last && (now <= id.last || now - id.last > APP_CHASSIS_WHEEL_ID_MAX_GAP_US))
        return Abort(TIMING, 0);
    const float dt = fminf((float)(now - id.last) * 1e-6f, APP_CHASSIS_WHEEL_ID_DT_MAX_S);
    id.last = now;
    const Phase prior = id.phase;
    Advance(now);
    /* 先检查全部反馈再计算指令，任一轮故障均在本拍全组清零。 */
    for (unsigned i = 0; i < 4; ++i)
    {
        const uint64_t stamp = s->feedback_us[i];
        if (s->error[i] || !stamp || stamp > now || now - stamp > APP_CHASSIS_WHEEL_ID_FB_TIMEOUT_US ||
            !isfinite(s->speed[i]) || !isfinite(s->current[i]) || !isfinite(s->temperature[i]))
            return Abort(FEEDBACK, i + 1);
        if (id.feedback[i] && (stamp < id.feedback[i] || stamp - id.feedback[i] > APP_CHASSIS_WHEEL_ID_MAX_GAP_US))
            return Abort(TIMING, i + 1);
        id.feedback[i] = stamp;
        if (s->temperature[i] >= APP_CHASSIS_WHEEL_ID_TEMP_TRIP_C)
            return Abort(TEMPERATURE, i + 1);
        if (fabsf(s->current[i]) > APP_CHASSIS_WHEEL_ID_CURRENT_TRIP_A)
            return Abort(CURRENT, i + 1);
        if (fabsf(s->speed[i]) > APP_CHASSIS_WHEEL_ID_SPEED_MAX ||
            ((prior == SETTLE || prior == REST) && prior != id.phase && fabsf(s->speed[i]) > APP_CHASSIS_WHEEL_ID_START_SPEED_MAX))
            return Abort(SPEED, i + 1);
        if (fabsf(s->speed[i] - id.ref) > 8.0f)
            return Abort(TRACKING, i + 1);
    }
    if (id.phase == SETTLE || id.phase == REST || id.phase == DONE)
    {
        for (unsigned i = 0; i < 4; ++i)
            id.integral[i] = 0;
        return false;
    }
    const float limit = APP_CHASSIS_WHEEL_ID_CURRENT_LIMIT_A * APP_WHEEL_TORQUE_CONSTANT * APP_WHEEL_GEAR_RATIO;
    for (unsigned i = 0; i < 4; ++i)
    {
        const float e = id.ref - s->speed[i];
        const float integral = id.integral[i] + APP_CHASSIS_WHEEL_ID_VEL_KI * e * dt;
        const float u = APP_CHASSIS_WHEEL_ID_VEL_KP * e + integral;
        if (fabsf(u) > limit)
            id.saturated |= 1u << i;
        if (fabsf(u) <= limit || u * e < 0)
            id.integral[i] = fmaxf(-limit, fminf(integral, limit));
        torque[i] = fmaxf(-limit, fminf(u, limit));
    }
    return true;
}

void WheelIdSend(const WheelSample *s, uint64_t now, const float torque[4])
{
    for (unsigned i = 0; i < 4; ++i)
    {
        const uint8_t ch = (uint8_t)(1 + 6 * i);
        const uint64_t stamp = s->feedback_us[i];
        VofaSetChannel(ch, isfinite(s->speed[i]) ? s->speed[i] : 0);
        VofaSetChannel(ch + 1, isfinite(s->current[i]) ? s->current[i] : 0);
        VofaSetChannel(ch + 2, torque[i]);
        VofaSetChannel(ch + 3, stamp && now >= stamp ? (float)(now - stamp) : -1);
        VofaSetChannel(ch + 4, isfinite(s->temperature[i]) ? s->temperature[i] : 0);
        VofaSetChannel(ch + 5, isfinite(s->position[i]) ? s->position[i] : 0);
    }
    VofaSetChannel(25, id.ref);
    VofaSetChannel(26, id.phase);
    VofaSetChannel(27, id.fault);
    VofaSetChannel(28, (float)id.wheel);
    VofaSetChannel(29, (float)id.saturated);
    VofaSetChannel(30, (float)(now & 0xffffffu));
    VofaSetChannel(31, (float)(sequence++ & 0xffffffu));
    VofaSetChannel(32, id.phase == SINE ? (float)id.freq : id.target);
    VofaSetChannel(33, (float)id.pass);
    VofaSetChannel(34, 0x574d02u);
    VofaSend();
}
#endif
