/**
 * @file params.h
 * @brief 機体固有の値（ゲイン、配置、推力特性、電圧範囲、しきい値）を1か所にまとめる。SDK非依存。
 *
 * 設計メモ1章。所有者はコア0だけ。コア1は直接読み書きしない（競合を避ける）。
 * 変更は飛行指示待機のときだけ、コマンドキュー経由(cmd_msg.h)でコア0が行う（設計メモ4,6章）。
 * 既定値は params.c に書く。数値は全て「仮」で、試験台・飛行試験で決める。
 * 永続化(フラッシュ保存)はメモに無く未決（architecture.md）。
 */
#ifndef PARAMS_H
#define PARAMS_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** PIDの1軸ぶんのゲイン。単位は軸ごとに異なる（controller_pid.h 参照）。 */
typedef struct {
    float kp, ki, kd;
    float i_limit;   /**< I項の出力への寄与の上限（絶対値）。初期値は out_limit の1〜2割（rev22） */
    float out_limit; /**< 出力の上限 */
    float d_lpf_hz;  /**< 微分のローパス */
} pid_gains_t;

/**
 * 2段PID（rev22）。添字0,1,2 = roll,pitch,yaw。
 * 外側 angle: 角度の誤差[rad] → 目標角速度[rad/s]。内側 rate: 角速度の誤差[rad/s] → 指令[g]。
 * 調整は内側から。内側を外側よりはっきり速くする。
 */
typedef struct {
    pid_gains_t angle[3];
    pid_gains_t rate[3];
    float i_enable_thrust_g; /**< 目標推力がこれを超えている間だけ積分をためる [g]（rev22）。仮 */
} pid_params_t;

/**
 * 相補フィルタ・ジャイロのバイアス推定・静止判定（rev22）。すべて仮。
 * 静止判定 = 「ジャイロの平均からのばらつき <= still_gyro_std_rps」かつ
 *            「| |加速度| - 1g | <= still_accel_tol_g」が still_hold_ms 続く。
 */
typedef struct {
    float    tau_s;              /**< 相補フィルタの時定数τ [s]。実機で調整。仮 */
    float    still_gyro_std_rps; /**< 静止とみなすジャイロのばらつき（標準偏差） [rad/s] */
    float    still_gyro_abs_max_rps; /**< 提案: 窓平均の大きさがこれ以上なら静止にしない [rad/s]。一定の速さで回り続けても「ばらつき」は0になるため、その誤判定を防ぐ */
    float    still_accel_tol_g;  /**< 静止とみなす |加速度| の1gからのずれ [g] */
    uint32_t still_hold_ms;      /**< 静止がこの時間続いたら「静止と確定」 */
    float    still_window_s;     /**< 平均・ばらつきを見る窓の時定数 [s] */
    float    bias_tau_s;         /**< バイアス平均の時定数 [s]（確定中だけ更新） */
} attitude_params_t;

/**
 * 機体の配置（ミキサー用）と推力特性。単位はすべて g（1モーターあたりの推力）。
 * 各モーターの推力 = 全体推力 + sign[roll]*ロール指令 + sign[pitch]*ピッチ指令 + sign[yaw]*ヨー指令。
 */
typedef struct {
    /**
     * 行 = M1..M4、列 = roll,pitch,yaw の符号(+1/-1)。符号は確定（2026-11-08 オーナー、設計メモ）。
     * モーターの位置・回転方向は params.c の mixer_sign の定義のところに書いてある。
     */
    int8_t  mixer_sign[FC_NUM_MOTORS][3];
    float   thrust_k_g_per_vduty;   /**< 推力[g] ≒ K × デューティ × 電圧[V]。HW実測 9.4（3.5〜4.2Vで直線。4.2〜4.35Vは外挿。提案: 電池を付けたら確認） */
    float   voltage_min_calc_v;     /**< 換算に使う電圧の下限 [V]。ADC未接続・異常値で割り算が暴れないように（提案） */
    float   throttle_full_thrust_g; /**< スロットル1.0のときの1モーター推力 [g]（スロットル→推力の換算。提案） */
    /**
     * 1モーターのデューティ上限（0..1]。安定化電源での検証中は0.6（2026-11-22 オーナー決定。電源の電流制限6A以下とあわせて）。
     * 電池で飛ぶ段階で見直す。ミキサーの最大推力もこれで決まる（thrust_model_max_g = K × V × duty_max）。
     */
    float   duty_max;
} airframe_params_t;

/** 電池。電圧範囲を含む。 */
typedef struct {
    float adc_divider_ratio; /**< 分圧比（電池電圧 = ADC電圧 × この値）。2.0（R9・R10とも100kΩ。HW設計書4.3と発注版基板で確認済み） */
    float lpf_tau_s;         /**< 電圧のローパス時定数 [s]（ゆっくり。モーター負荷で電圧が揺れるため） */
    float adc_vref_v;        /**< ADC基準 [V] */
    float v_max;             /**< 満充電付近 [V]（電圧範囲の上端）。LiHVなので4.35V */
    float v_min;             /**< 使用下限 [V]（電圧範囲の下端） */
    float v_low;             /**< 電池低下とみなす電圧 [V]（非常時降下のきっかけ。値は未決） */
    uint32_t low_hold_ms;    /**< v_low 未満がこの時間続いたら低下確定 */
} battery_params_t;

/** 安全系のしきい値。 */
typedef struct {
    float    tilt_estop_rad;       /**< 非常停止の傾き（仮60°） */
    uint32_t comm_timeout_ms;      /**< 通信途絶とみなす時間（未決、提案） */
    uint32_t imu_timeout_us;       /**< INT1が来ない時間（約5000） */
    uint32_t wdt_timeout_ms;       /**< ウォッチドッグ（未決、提案） */
    float    arm_level_tol_rad;    /**< アーム時の「水平」許容 */
    float    arm_throttle_tol;     /**< アーム時の「スロットル0」許容 */
    float    idle_throttle;        /**< 提案: 飛行中でもスロットルがこれ以下ならモーターを止める（0..1） */
} safety_params_t;

/** PIDの見張り役のしきい値（設計メモ5章）。 */
typedef struct {
    float    tilt_takeover_rad;    /**< 傾きがやや大きい（仮30°） */
    float    rate_takeover_rps;    /**< 角速度が大きすぎる */
    float    policy_sat_ratio;     /**< 出力が上限の何割以上を「張りつき」とみなすか */
    uint16_t policy_sat_cycles;    /**< 張りつきが何周期続いたら異常か */
    uint32_t policy_budget_us;     /**< 方策の計算時間の上限（周期は約1.064msなので、それより小さく） */
} guard_params_t;

/** 非常時降下と着地検出（数値は飛行試験で決める）。 */
typedef struct {
    float    thrust_ratio;         /**< 直前ホバリング推力に掛ける比（1より少し小さい） */
    uint32_t max_time_ms;          /**< 降下の上限時間 */
    float    shock_g;              /**< 衝撃ピークとみなす加速度 [g] */
    float    quiet_rate_rps;       /**< 静かな状態: 角速度の上限 */
    float    quiet_accel_tol_g;    /**< 静かな状態: |加速度|-1g の許容 */
    uint32_t quiet_hold_ms;        /**< 静かな状態が続く時間 */
} descent_params_t;

/** 方策の入出力の正規化（学習側と一致させる。メモ未記載、提案）。 */
typedef struct {
    float in_offset[FC_CONTROLLER_INPUT_DIM];
    float in_scale[FC_CONTROLLER_INPUT_DIM];
    float out_offset[FC_CONTROLLER_OUTPUT_DIM];
    float out_scale[FC_CONTROLLER_OUTPUT_DIM];
} policy_norm_params_t;

/**
 * ジャイロのローパス（角速度ループの入力用）。
 * 遮断周波数 [Hz]。0で無し。HW設計書・開発計画書の「2次 80Hz」。角速度ループの入力だけに使い、姿勢推定には生の値を使う。
 * 2026-11-22 オーナー決定。
 */
typedef struct {
    float cutoff_hz;
} gyro_filter_params_t;

/** IMUの取り付け（基板座標→機体座標）。提案。 */
typedef struct {
    int8_t axis_map[3];   /**< 機体のx,y,zに使う基板の軸 (±1..±3, 符号が向き) */
} imu_mount_params_t;

/**
 * 通信（コア1）まわり。ログの間引き。
 * 間引きはコア0の control_loop が行う（周期番号 % log_every_n == 0 の周期だけ ipc_log_push）。
 */
typedef struct {
    uint32_t log_every_n;   /**< 何周期に1件ログを積むか（1..100、既定1＝毎周期）。seq は積んだ／捨てた記録にだけ進む */
} comm_params_t;

/** 全パラメータ。 */
typedef struct {
    uint32_t             version;
    pid_params_t         pid;
    attitude_params_t    attitude;
    airframe_params_t    airframe;
    battery_params_t     battery;
    safety_params_t      safety;
    guard_params_t       guard;
    descent_params_t     descent;
    policy_norm_params_t policy_norm;
    imu_mount_params_t   imu_mount;
    gyro_filter_params_t gyro_filter;
    comm_params_t        comm;
} params_t;

/** 範囲チェックで使う log_every_n の上限。 */
#define PARAM_LOG_EVERY_N_MAX 100u

/**
 * SET_PARAM / GET_PARAM で指定するID。一覧表は docs/step4_comm.md（Mac側の操縦アプリが見る）。
 * 整数の項目（ms・us・周期数）も float で受け渡し、整数でない値・範囲外は拒否する。
 * 含めないもの: version、policy_norm（方策の入出力の正規化）、imu_mount、airframe.mixer_sign（符号表。確定済みで実行中に変えない）。
 *
 * PID: 外側 angle は 1 + 軸×6 + 項目、内側 rate は 20 + 軸×6 + 項目。
 *   軸 = roll 0 / pitch 1 / yaw 2。項目 = kp 0 / ki 1 / kd 2 / i_limit 3 / out_limit 4 / d_lpf_hz 5。
 *   （例: 1 = angle roll kp、13 = angle yaw kp、20 = rate roll kp、32 = rate yaw kp、37 = rate yaw d_lpf_hz）
 */
typedef enum {
    PARAM_ID_PID_ANGLE_KP_ROLL = 1,     /* 1..18: 外側 angle（上の式） */
    PARAM_ID_PID_RATE_KP_ROLL  = 20,    /* 20..37: 内側 rate（上の式） */
    PARAM_ID_PID_I_ENABLE_THRUST_G = 38,

    PARAM_ID_ATT_TAU_S              = 40,
    PARAM_ID_ATT_STILL_GYRO_STD_RPS = 41,
    PARAM_ID_ATT_STILL_GYRO_ABS_MAX_RPS = 42,
    PARAM_ID_ATT_STILL_ACCEL_TOL_G  = 43,
    PARAM_ID_ATT_STILL_HOLD_MS      = 44,
    PARAM_ID_ATT_STILL_WINDOW_S     = 45,
    PARAM_ID_ATT_BIAS_TAU_S         = 46,

    PARAM_ID_AF_THRUST_K_G_PER_VDUTY   = 50,
    PARAM_ID_AF_VOLTAGE_MIN_CALC_V     = 51,
    PARAM_ID_AF_THROTTLE_FULL_THRUST_G = 52,
    PARAM_ID_AF_DUTY_MAX               = 53,

    PARAM_ID_TILT_TAKEOVER_RAD = 100,   /* guard */
    PARAM_ID_TILT_ESTOP_RAD    = 101,   /* safety */
    PARAM_ID_COMM_TIMEOUT_MS   = 102,   /* safety */
    PARAM_ID_SAFETY_IMU_TIMEOUT_US   = 103,
    PARAM_ID_SAFETY_WDT_TIMEOUT_MS   = 104,
    PARAM_ID_SAFETY_ARM_LEVEL_TOL_RAD = 105,
    PARAM_ID_SAFETY_ARM_THROTTLE_TOL = 106,
    PARAM_ID_SAFETY_IDLE_THROTTLE    = 107,

    PARAM_ID_GUARD_RATE_TAKEOVER_RPS = 110,
    PARAM_ID_GUARD_POLICY_SAT_RATIO  = 111,
    PARAM_ID_GUARD_POLICY_SAT_CYCLES = 112,
    PARAM_ID_GUARD_POLICY_BUDGET_US  = 113,

    PARAM_ID_BATT_V_LOW        = 120,
    PARAM_ID_BATT_ADC_DIVIDER_RATIO = 121,
    PARAM_ID_BATT_LPF_TAU_S    = 122,
    PARAM_ID_BATT_ADC_VREF_V   = 123,
    PARAM_ID_BATT_V_MAX        = 124,
    PARAM_ID_BATT_V_MIN        = 125,
    PARAM_ID_BATT_LOW_HOLD_MS  = 126,

    PARAM_ID_DESCENT_THRUST_RATIO   = 130,
    PARAM_ID_DESCENT_MAX_TIME_MS    = 131,
    PARAM_ID_DESCENT_SHOCK_G        = 132,
    PARAM_ID_DESCENT_QUIET_RATE_RPS = 133,
    PARAM_ID_DESCENT_QUIET_ACCEL_TOL_G = 134,
    PARAM_ID_DESCENT_QUIET_HOLD_MS  = 135,

    PARAM_ID_GYRO_FILTER_CUTOFF_HZ = 140,

    PARAM_ID_LOG_EVERY_N = 150
} param_id_t;

/** 既定値（仮）を入れる。コア0、起動時に1回。 */
void params_set_defaults(params_t *p);

/** 値の範囲チェック（負のゲイン、NaN、順序の矛盾など）。コア0、起動時とパラメータ変更時。 */
bool params_validate(const params_t *p);

/**
 * ID指定で1つ変更。未知ID・非有限・整数項目に整数でない値・範囲外は false（値は元のまま）。
 * 変更後の写しを params_validate して、通ったときだけ反映する。
 * コア0、飛行指示待機でのコマンド処理時のみ。
 */
bool params_set_by_id(params_t *p, uint16_t id, float value);

/**
 * ID指定で今の値を読む。未知IDは false（*out は変えない）。整数項目は float に直して返す（2^24 を超える値は丸まる）。
 * コア0、コマンド処理（GET_PARAM / SET_PARAM の返信）で。
 */
bool params_get_by_id(const params_t *p, uint16_t id, float *out);

/** 唯一のパラメータ実体への読み取りポインタ。コア0、随時。 */
const params_t *params_get(void);

/** 変更用ポインタ。コア0の起動処理とコマンド処理だけが使う。 */
params_t *params_get_mutable(void);

#ifdef __cplusplus
}
#endif

#endif /* PARAMS_H */
