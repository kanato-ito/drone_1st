/**
 * @file drone_fw.c
 * @brief 本体ファーム: コア0 = 制御ループ、コア1 = 通信（Wi-Fi・USB）。
 *
 * 起動の順（architecture.md 6章）:
 *   stdio_init_all（USB）→ params_set_defaults → params_validate（失敗なら止まる）→ ipc_init → コア1を起動（スタックを自前で指定）→ control_loop_init → control_loop_run
 * WDT は control_loop_init の最後で始まり、餌やりはコア0だけ（control_loop_run_once の中）。
 * USB の初期化はコア0で行う（SDK 2.3.1 の stdio_usb_init は既定のタイマー（default alarm pool）を持つコア＝コア0 でしか初期化しない）。
 *   USB の割り込みと TinyUSB の処理（tud_task、約1msごと）はコア0で走るが、loop_bench・control_bench と同じ条件。
 *   printf を使うのはコア1だけ（コア0は printf しない。表示はコア1が1秒に1回）。
 *
 * モーター: CMake の FC_PWM_ENABLE（既定 OFF）が ON のときだけPWMを出す。OFF では control_loop_init の後に
 *   motor_output_enabled = false にして、飛行中の状態でもピンには0のまま。ON のときはプロペラ・電流制限に注意（docs/step4_comm.md）。
 * Wi-Fi の SSID・パスワードは comm_core1_pico.c だけが持つ（firmware/wifi_secrets.cmake）。
 */
#include "pico/stdlib.h"
#include "pico/multicore.h"

#include "comm_core1.h"
#include "control_loop.h"
#include "motor_pwm.h"
#include "params.h"

static control_loop_t L;   /* 大きいので static */

/* コア1のスタック。SDK 既定の専用領域（スクラッチ、4KB）では lwIP と printf に心もとないので、通常のRAMに8KB取る。
 * （スタックガードのため32バイト境界） */
#define CORE1_STACK_BYTES 0x2000u
static uint32_t s_core1_stack[CORE1_STACK_BYTES / sizeof(uint32_t)] __attribute__((aligned(32)));

int main(void)
{
    stdio_init_all();                     /* USB。コア1が起動してすぐ printf するので、コア1より先に */

    params_t *prm = params_get_mutable();
    params_set_defaults(prm);
    if (!params_validate(prm)) {
        /* 既定値が不正（コードの誤り）。モーターを0にして止まる。WDT はまだ始まっていないので再起動しない */
        motor_pwm_init();
        motor_pwm_stop();
        for (;;) tight_loop_contents();
    }

    ipc_init();                           /* キューと旗を空に。コア1を起動する前に */
    multicore_launch_core1_with_stack(comm_core1_entry, s_core1_stack, CORE1_STACK_BYTES);

    control_loop_init(&L, prm);           /* IMU・PWM(0)・電池ADC・状態機械。最後にWDT開始 */
#ifndef FC_PWM_ENABLE
    L.motor_output_enabled = false;       /* 既定: PWMを出さない（デューティは計算するだけ） */
#endif

    control_loop_run(&L);                 /* 戻らない */
    return 0;
}
