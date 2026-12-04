/**
 * @file params.c
 * @brief 既定値（すべて「仮」）。ステップ③aではゲインを小さめの安全側に置いてある。
 *
 * 試験台・実機で決める値ばかり。数値を変えるときはここだけ直す。SDK非依存。
 */
#include <math.h>
#include <stddef.h>
#include <string.h>
#include "params.h"
#include "mixer.h"
#include "imu_mount.h"

static params_t s_params;

/** NaN・負・非有限を弾く小道具。 */
static bool ok_nonneg(float v) { return isfinite(v) && v >= 0.0f; }

static void set_gains(pid_gains_t *g, float kp, float ki, float kd, float i_limit, float out_limit, float d_lpf)
{
    g->kp = kp; g->ki = ki; g->kd = kd;
    g->i_limit = i_limit; g->out_limit = out_limit; g->d_lpf_hz = d_lpf;
}

void params_set_defaults(params_t *p)
{
    memset(p, 0, sizeof(*p));
    p->version = 1;

    /* ---- 2段PID（仮・小さめ）----
     * 外側 [(rad/s)/rad]: roll/pitch 4 → 10°(0.17rad)のずれで 0.7rad/s を要求。上限 3rad/s(約170°/s)。
     * 内側 [g/(rad/s)]: 1rad/s のずれで 0.8g の差。上限 6g（最大約39gの15%）、I項の上限はその約17%。 */
    for (int i = 0; i < 2; i++) {
        set_gains(&p->pid.angle[i], 4.0f, 0.0f, 0.0f, 0.0f, 3.0f, 0.0f);
        set_gains(&p->pid.rate[i],  0.8f, 1.0f, 0.0f, 1.0f, 6.0f, 50.0f);
    }
    set_gains(&p->pid.angle[2], 2.0f, 0.0f, 0.0f, 0.0f, 1.5f, 0.0f);
    set_gains(&p->pid.rate[2],  0.5f, 0.5f, 0.0f, 0.5f, 3.0f, 50.0f);
    p->pid.i_enable_thrust_g = 9.0f;   /* 2026-11-13 決定（シミュ）: 浮く推力 約12.5g の7割強。3gでは床で積分が張りつき離陸直後に約15°傾いた。これ以下では積分しない */

    /* ---- 姿勢推定（仮）---- */
    p->attitude.tau_s              = 2.0f;    /* 2026-11-13 初期値（シミュ: 横流れ中のずれ 0.5sで11°→2sで3.9°）。残りは実機で確認 */
    p->attitude.still_gyro_std_rps = 0.02f;   /* 仮: 約1.1dps。ODR 7.68kHz の8組平均の雑音（約0.06dps）より十分大きい */
    p->attitude.still_gyro_abs_max_rps = 0.1f; /* 仮・提案: 約5.7dps。センサーのゼロ点ずれ(数dps以下)より大きく取る */
    p->attitude.still_accel_tol_g  = 0.05f;
    p->attitude.still_hold_ms      = 1000;
    p->attitude.still_window_s     = 0.25f;
    p->attitude.bias_tau_s         = 1.0f;

    /* ---- 機体 ---- */
    /* 確定（設計メモ、2026-11-08 オーナー）。機体の軸: x前・y左・z上（右手系）。
     * 配置: 右前M2・左前M4・右後ろM1・左後ろM3。上から見て M1とM4（対角）が時計回り、M2とM3が反時計回り。
     * 列 = {roll, pitch, yaw}。+1 は「そのモーターの推力を上げると、その軸まわりに正のトルク」。
     * roll>0 は左側を上げる、pitch>0 は後ろ側を上げる（機首下げ）、yaw>0（上から見て反時計回り）は時計回りのモーターを上げる。 */
    static const int8_t sign[FC_NUM_MOTORS][3] = {
        { -1, +1, +1 },   /* M1 右後ろ CW  */
        { -1, -1, -1 },   /* M2 右前   CCW */
        { +1, +1, -1 },   /* M3 左後ろ CCW */
        { +1, -1, +1 },   /* M4 左前   CW  */
    };
    memcpy(p->airframe.mixer_sign, sign, sizeof(sign));
    p->airframe.thrust_k_g_per_vduty   = 9.4f;   /* HW実測 */
    p->airframe.voltage_min_calc_v     = 3.0f;   /* 提案 */
    p->airframe.throttle_full_thrust_g = 28.0f;  /* 仮: 3.5Vで満タン約33g より下に余裕を残す */
    /* 2026-11-22 オーナー決定: 安定化電源での検証中はデューティ上限0.6（電源の電流制限6A以下とあわせて）。電池で飛ぶ段階で見直す */
    p->airframe.duty_max               = 0.6f;

    /* ---- 電池 ---- */
    p->battery.adc_divider_ratio = 2.0f;   /* R9・R10とも100kΩ。HW設計書4.3と発注版基板で確認済み */
    p->battery.lpf_tau_s         = 1.0f;   /* 仮 */
    p->battery.adc_vref_v        = 3.3f;
    p->battery.v_max             = 4.35f;  /* LiHV（満充電4.35V）。2026-11-22 オーナー決定。v_low・v_min は電池を付けるときに決める */
    p->battery.v_min             = 3.5f;   /* 推力の直線性を実測した下限 */
    p->battery.v_low             = 3.6f;   /* 仮 */
    p->battery.low_hold_ms       = 500;    /* 仮 */

    /* ---- 安全系（③bで使う。すべて仮・提案）----
     * wdt_timeout_ms: 100ms（仮）。1周期は約1ms、IMU途絶時の時間基準は5ms。USB printf の詰まりを許す余裕も見て100。
     * 実機で周期の最悪値を測って詰める。 */
    p->safety.tilt_estop_rad     = 60.0f * 0.017453293f;
    p->safety.comm_timeout_ms    = 500;
    p->safety.imu_timeout_us     = 5000;
    p->safety.wdt_timeout_ms     = 100;
    p->safety.arm_level_tol_rad  = 10.0f * 0.017453293f;
    p->safety.arm_throttle_tol   = 0.05f;
    /* 提案: スロットル0付近では、アーム中でも回さない（地上で傾いていると姿勢制御だけでモーターが回るのを防ぐ） */
    p->safety.idle_throttle      = 0.05f;
    p->guard.tilt_takeover_rad   = 30.0f * 0.017453293f;
    p->guard.rate_takeover_rps   = 8.0f;
    p->guard.policy_sat_ratio    = 0.95f;
    p->guard.policy_sat_cycles   = 50;
    p->guard.policy_budget_us    = 600;
    p->descent.thrust_ratio      = 0.9f;
    p->descent.max_time_ms       = 3000;
    p->descent.shock_g           = 3.0f;
    p->descent.quiet_rate_rps    = 0.3f;
    p->descent.quiet_accel_tol_g = 0.1f;
    p->descent.quiet_hold_ms     = 500;

    /* 方策の正規化: 恒等（学習側と決めるまで）、IMU取り付け: 軸そのまま */
    for (int i = 0; i < FC_CONTROLLER_INPUT_DIM; i++) { p->policy_norm.in_scale[i] = 1.0f; }
    for (int i = 0; i < FC_CONTROLLER_OUTPUT_DIM; i++) { p->policy_norm.out_scale[i] = 1.0f; }
    /* 確定（設計メモ、2026-11-08 オーナー）。IMU基板: x右・y前・z上 → 機体: x前・y左・z上。
     * 機体x = +基板y、機体y = -基板x、機体z = +基板z */
    p->imu_mount.axis_map[0] = 2; p->imu_mount.axis_map[1] = -1; p->imu_mount.axis_map[2] = 3;

    /* ジャイロのローパス: 2次 80Hz（HW設計書・開発計画書。2026-11-22 オーナー決定） */
    p->gyro_filter.cutoff_hz = 80.0f;

    /* ログの間引き（2026-11-30 オーナー承認）: 既定は毎周期。帯域が足りなければ増やす */
    p->comm.log_every_n = 1;
}

static bool gains_ok(const pid_gains_t *g)
{
    return ok_nonneg(g->kp) && ok_nonneg(g->ki) && ok_nonneg(g->kd) &&
           ok_nonneg(g->i_limit) && ok_nonneg(g->out_limit) && ok_nonneg(g->d_lpf_hz);
}

bool params_validate(const params_t *p)
{
    for (int i = 0; i < 3; i++) {
        if (!gains_ok(&p->pid.angle[i]) || !gains_ok(&p->pid.rate[i])) return false;
        /* I項の上限が出力上限を超えると意味がない */
        if (p->pid.angle[i].i_limit > p->pid.angle[i].out_limit) return false;
        if (p->pid.rate[i].i_limit > p->pid.rate[i].out_limit) return false;
    }
    if (!ok_nonneg(p->pid.i_enable_thrust_g)) return false;
    const attitude_params_t *a = &p->attitude;
    if (!(isfinite(a->tau_s) && a->tau_s > 0.0f) || !ok_nonneg(a->still_gyro_std_rps) ||
        !ok_nonneg(a->still_accel_tol_g) || !ok_nonneg(a->still_gyro_abs_max_rps) || !(a->still_window_s > 0.0f) || !(a->bias_tau_s > 0.0f)) return false;
    const airframe_params_t *af = &p->airframe;
    if (!mixer_sign_table_valid(af->mixer_sign)) return false;
    if (!(isfinite(af->thrust_k_g_per_vduty) && af->thrust_k_g_per_vduty > 0.0f)) return false;
    if (!(isfinite(af->voltage_min_calc_v) && af->voltage_min_calc_v > 0.0f)) return false;
    if (!ok_nonneg(af->throttle_full_thrust_g)) return false;
    if (!(isfinite(af->duty_max) && af->duty_max > 0.0f && af->duty_max <= 1.0f)) return false;
    if (!imu_mount_valid(&p->imu_mount)) return false;
    if (!(isfinite(p->gyro_filter.cutoff_hz) && p->gyro_filter.cutoff_hz >= 0.0f && p->gyro_filter.cutoff_hz <= 1000.0f)) return false;
    const battery_params_t *b = &p->battery;
    if (!(b->adc_divider_ratio > 0.0f) || !(b->lpf_tau_s > 0.0f) || !(b->v_min < b->v_max) ||
        !(b->v_low >= b->v_min) || !(b->v_low <= b->v_max)) return false;
    /* 安全系（③bで使う）。明らかな矛盾・NaN・0以下を弾く */
    const safety_params_t *sf = &p->safety;
    if (!(isfinite(sf->tilt_estop_rad) && sf->tilt_estop_rad > 0.0f && sf->tilt_estop_rad <= 3.14159265f)) return false;
    if (!(sf->comm_timeout_ms > 0) || !(sf->imu_timeout_us > 0)) return false;
    /* WDTは INT1 待ち(5ms)より十分長くしないと、IMU途絶の時間基準(5ms)の間にリセットされる */
    if (!(sf->wdt_timeout_ms >= 20)) return false;
    if (!(isfinite(sf->arm_level_tol_rad) && sf->arm_level_tol_rad > 0.0f) || !ok_nonneg(sf->arm_throttle_tol)) return false;
    if (!(isfinite(sf->idle_throttle) && sf->idle_throttle >= 0.0f && sf->idle_throttle < 1.0f)) return false;
    const guard_params_t *gd = &p->guard;
    if (!(isfinite(gd->tilt_takeover_rad) && gd->tilt_takeover_rad > 0.0f && gd->tilt_takeover_rad < sf->tilt_estop_rad)) return false;
    if (!(isfinite(gd->rate_takeover_rps) && gd->rate_takeover_rps > 0.0f)) return false;
    if (!(isfinite(gd->policy_sat_ratio) && gd->policy_sat_ratio > 0.0f && gd->policy_sat_ratio <= 1.0f)) return false;
    if (!(gd->policy_sat_cycles > 0) || !(gd->policy_budget_us > 0)) return false;
    const descent_params_t *ds = &p->descent;
    if (!(isfinite(ds->thrust_ratio) && ds->thrust_ratio > 0.0f && ds->thrust_ratio <= 1.0f)) return false;
    if (!(ds->max_time_ms > 0) || !ok_nonneg(ds->shock_g) || !ok_nonneg(ds->quiet_rate_rps) ||
        !ok_nonneg(ds->quiet_accel_tol_g)) return false;
    /* ADC基準が0以下だと電池電圧の換算が壊れる（TCPから変えられるようになったので検査する） */
    if (!(isfinite(b->adc_vref_v) && b->adc_vref_v > 0.0f)) return false;
    if (!(p->comm.log_every_n >= 1u && p->comm.log_every_n <= PARAM_LOG_EVERY_N_MAX)) return false;
    return true;
}

/* ---------------------------------------------------------------- ID指定の読み書き
 * IDの表は params.h の param_id_t と docs/step4_comm.md。PIDは式で、ほかは表で場所（params_t 内のバイト位置）を引く。
 * 整数の項目も float で受け渡す。 */

typedef enum { PT_F32 = 0, PT_U32, PT_U16 } ptype_t;

typedef struct { uint16_t id; uint8_t type; uint16_t offset; } pslot_t;

#define SF(id, field) { (id), PT_F32, (uint16_t)offsetof(params_t, field) }
#define SU(id, field) { (id), PT_U32, (uint16_t)offsetof(params_t, field) }
#define SH(id, field) { (id), PT_U16, (uint16_t)offsetof(params_t, field) }

static const pslot_t k_slots[] = {
    SF(PARAM_ID_PID_I_ENABLE_THRUST_G, pid.i_enable_thrust_g),
    SF(PARAM_ID_ATT_TAU_S, attitude.tau_s),
    SF(PARAM_ID_ATT_STILL_GYRO_STD_RPS, attitude.still_gyro_std_rps),
    SF(PARAM_ID_ATT_STILL_GYRO_ABS_MAX_RPS, attitude.still_gyro_abs_max_rps),
    SF(PARAM_ID_ATT_STILL_ACCEL_TOL_G, attitude.still_accel_tol_g),
    SU(PARAM_ID_ATT_STILL_HOLD_MS, attitude.still_hold_ms),
    SF(PARAM_ID_ATT_STILL_WINDOW_S, attitude.still_window_s),
    SF(PARAM_ID_ATT_BIAS_TAU_S, attitude.bias_tau_s),
    SF(PARAM_ID_AF_THRUST_K_G_PER_VDUTY, airframe.thrust_k_g_per_vduty),
    SF(PARAM_ID_AF_VOLTAGE_MIN_CALC_V, airframe.voltage_min_calc_v),
    SF(PARAM_ID_AF_THROTTLE_FULL_THRUST_G, airframe.throttle_full_thrust_g),
    SF(PARAM_ID_AF_DUTY_MAX, airframe.duty_max),
    SF(PARAM_ID_TILT_TAKEOVER_RAD, guard.tilt_takeover_rad),
    SF(PARAM_ID_TILT_ESTOP_RAD, safety.tilt_estop_rad),
    SU(PARAM_ID_COMM_TIMEOUT_MS, safety.comm_timeout_ms),
    SU(PARAM_ID_SAFETY_IMU_TIMEOUT_US, safety.imu_timeout_us),
    SU(PARAM_ID_SAFETY_WDT_TIMEOUT_MS, safety.wdt_timeout_ms),
    SF(PARAM_ID_SAFETY_ARM_LEVEL_TOL_RAD, safety.arm_level_tol_rad),
    SF(PARAM_ID_SAFETY_ARM_THROTTLE_TOL, safety.arm_throttle_tol),
    SF(PARAM_ID_SAFETY_IDLE_THROTTLE, safety.idle_throttle),
    SF(PARAM_ID_GUARD_RATE_TAKEOVER_RPS, guard.rate_takeover_rps),
    SF(PARAM_ID_GUARD_POLICY_SAT_RATIO, guard.policy_sat_ratio),
    SH(PARAM_ID_GUARD_POLICY_SAT_CYCLES, guard.policy_sat_cycles),
    SU(PARAM_ID_GUARD_POLICY_BUDGET_US, guard.policy_budget_us),
    SF(PARAM_ID_BATT_V_LOW, battery.v_low),
    SF(PARAM_ID_BATT_ADC_DIVIDER_RATIO, battery.adc_divider_ratio),
    SF(PARAM_ID_BATT_LPF_TAU_S, battery.lpf_tau_s),
    SF(PARAM_ID_BATT_ADC_VREF_V, battery.adc_vref_v),
    SF(PARAM_ID_BATT_V_MAX, battery.v_max),
    SF(PARAM_ID_BATT_V_MIN, battery.v_min),
    SU(PARAM_ID_BATT_LOW_HOLD_MS, battery.low_hold_ms),
    SF(PARAM_ID_DESCENT_THRUST_RATIO, descent.thrust_ratio),
    SU(PARAM_ID_DESCENT_MAX_TIME_MS, descent.max_time_ms),
    SF(PARAM_ID_DESCENT_SHOCK_G, descent.shock_g),
    SF(PARAM_ID_DESCENT_QUIET_RATE_RPS, descent.quiet_rate_rps),
    SF(PARAM_ID_DESCENT_QUIET_ACCEL_TOL_G, descent.quiet_accel_tol_g),
    SU(PARAM_ID_DESCENT_QUIET_HOLD_MS, descent.quiet_hold_ms),
    SF(PARAM_ID_GYRO_FILTER_CUTOFF_HZ, gyro_filter.cutoff_hz),
    SU(PARAM_ID_LOG_EVERY_N, comm.log_every_n),
};

/** pid_gains_t の6項目の位置（kp, ki, kd, i_limit, out_limit, d_lpf_hz の順） */
static const size_t k_gain_off[6] = {
    offsetof(pid_gains_t, kp), offsetof(pid_gains_t, ki), offsetof(pid_gains_t, kd),
    offsetof(pid_gains_t, i_limit), offsetof(pid_gains_t, out_limit), offsetof(pid_gains_t, d_lpf_hz),
};

/** IDから場所と型を引く。未知IDは false。 */
static bool find_slot(uint16_t id, size_t *off, ptype_t *type)
{
    if ((id >= PARAM_ID_PID_ANGLE_KP_ROLL && id < PARAM_ID_PID_ANGLE_KP_ROLL + 18) ||
        (id >= PARAM_ID_PID_RATE_KP_ROLL && id < PARAM_ID_PID_RATE_KP_ROLL + 18)) {
        const bool rate = (id >= PARAM_ID_PID_RATE_KP_ROLL);
        const unsigned k = (unsigned)(id - (rate ? PARAM_ID_PID_RATE_KP_ROLL : PARAM_ID_PID_ANGLE_KP_ROLL));
        const size_t base = rate ? offsetof(params_t, pid.rate) : offsetof(params_t, pid.angle);
        *off = base + (size_t)(k / 6u) * sizeof(pid_gains_t) + k_gain_off[k % 6u];
        *type = PT_F32;
        return true;
    }
    for (size_t i = 0; i < sizeof(k_slots) / sizeof(k_slots[0]); i++) {
        if (k_slots[i].id == id) { *off = k_slots[i].offset; *type = (ptype_t)k_slots[i].type; return true; }
    }
    return false;
}

bool params_get_by_id(const params_t *p, uint16_t id, float *out)
{
    size_t off; ptype_t t;
    if (!find_slot(id, &off, &t)) return false;
    const unsigned char *src = (const unsigned char *)p + off;
    switch (t) {
    case PT_F32: { float v; memcpy(&v, src, sizeof(v)); *out = v; break; }
    case PT_U32: { uint32_t v; memcpy(&v, src, sizeof(v)); *out = (float)v; break; }
    case PT_U16: { uint16_t v; memcpy(&v, src, sizeof(v)); *out = (float)v; break; }
    }
    return true;
}

bool params_set_by_id(params_t *p, uint16_t id, float value)
{
    if (!isfinite(value)) return false;
    size_t off; ptype_t t;
    if (!find_slot(id, &off, &t)) return false;
    params_t tmp = *p;
    unsigned char *dst = (unsigned char *)&tmp + off;
    switch (t) {
    case PT_F32:
        memcpy(dst, &value, sizeof(value));
        break;
    case PT_U32: {
        /* 整数の項目: 整数で、0以上、uint32 に収まる値だけ（4294967296 = 2^32 は含まない） */
        if (!(value >= 0.0f && value < 4294967296.0f && value == floorf(value))) return false;
        uint32_t v = (uint32_t)value;
        memcpy(dst, &v, sizeof(v));
        break;
    }
    case PT_U16: {
        if (!(value >= 0.0f && value <= 65535.0f && value == floorf(value))) return false;
        uint16_t v = (uint16_t)value;
        memcpy(dst, &v, sizeof(v));
        break;
    }
    }
    if (!params_validate(&tmp)) return false;
    *p = tmp;
    return true;
}

const params_t *params_get(void) { return &s_params; }
params_t *params_get_mutable(void) { return &s_params; }
