# 初代C ファームウェア（Pico 2 W / Pico SDK）
# ターゲット:
#   imu_fifo_test ... ステップ②のブレッドボード試験アプリ（今回）
#   drone_fw      ... 本体（ステップ④。firmware/wifi_secrets.cmake があるときだけ作る。末尾を参照）
cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2_w CACHE STRING "Board type")

# SDK の取り込み（project() より前に置く）
include(pico_sdk_import.cmake)

project(drone_fw C CXX ASM)

pico_sdk_init()

# ---- ソース一覧（SDKに触らない。ホストPCのCMakeからも使う）----
include(${CMAKE_CURRENT_LIST_DIR}/cmake/fc_sources.cmake)

# ---- ライブラリ fc_core: 純粋C11の本体（SDK不要。ホストPCでもそのままビルドできる）----
add_library(fc_core STATIC ${FC_CORE_SOURCES})
target_include_directories(fc_core PUBLIC ${FC_INCLUDE_DIR})
target_compile_options(fc_core PRIVATE -Wall -Wextra
    $<$<COMPILE_LANGUAGE:CXX>:${FC_CPP_COMPILE_OPTIONS}>)
if(FC_CPP_MODULES)
    message(STATUS "fc_core: C++版のモジュール = ${FC_CPP_MODULES}")
else()
    message(STATUS "fc_core: C++版のモジュール = (なし。全部C)")
endif()

# ---- ライブラリ fc_port_pico: Pico SDK に触る部分（差し替え境界。docs/hw_boundary.md）----
add_library(fc_port_pico STATIC ${FC_PORT_PICO_SOURCES})
target_link_libraries(fc_port_pico PUBLIC
    fc_core
    pico_stdlib
    hardware_spi
    hardware_gpio
    hardware_sync
    hardware_pwm
    hardware_adc
    hardware_clocks
    hardware_watchdog
)
target_compile_options(fc_port_pico PRIVATE -Wall -Wextra)

# ---- 試験アプリ imu_fifo_test ----
add_executable(imu_fifo_test apps/imu_fifo_test.c)
target_compile_options(imu_fifo_test PRIVATE -Wall -Wextra)
target_link_libraries(imu_fifo_test PRIVATE fc_core fc_port_pico)

pico_set_program_name(imu_fifo_test "imu_fifo_test")
pico_set_program_version(imu_fifo_test "0.1")

# 出力は USB のみ（UART は使わない）
pico_enable_stdio_usb(imu_fifo_test 1)
pico_enable_stdio_uart(imu_fifo_test 0)

pico_add_extra_outputs(imu_fifo_test)

# ---- 試験アプリ control_bench（ステップ③a）----
# 安全のため、モーターへのPWM出力は既定で無効（デューティを計算して表示するだけ、ピンには0を出す）。
# 有効にするには -DFC_BENCH_PWM_ENABLE=ON。その場合は必ずプロペラを外すこと（docs/step3a_control_chain.md）。
option(FC_BENCH_PWM_ENABLE "control_bench でモーターPWMを実際に出す（プロペラを外すこと）" OFF)

add_executable(control_bench apps/control_bench.c)
target_compile_options(control_bench PRIVATE -Wall -Wextra)
target_link_libraries(control_bench PRIVATE fc_core fc_port_pico)
if(FC_BENCH_PWM_ENABLE)
    message(WARNING "FC_BENCH_PWM_ENABLE=ON: control_bench がモーターPWMを出します。プロペラを外してください")
    target_compile_definitions(control_bench PRIVATE FC_BENCH_PWM_ENABLE=1)
endif()

pico_set_program_name(control_bench "control_bench")
pico_set_program_version(control_bench "0.1")
pico_enable_stdio_usb(control_bench 1)
pico_enable_stdio_uart(control_bench 0)
pico_add_extra_outputs(control_bench)

# ---- 試験アプリ loop_bench（ステップ③b）----
# 状態機械つきの制御ループをブレッドボードで回す。PWM出力は control_bench と同じく既定で無効
# （上の FC_BENCH_PWM_ENABLE=ON のときだけ有効。必ずプロペラを外す。デューティ上限 0.30）。
# mailbox / ipc_flags は src/ の本物（fc_core）。ベンチではコア0がPC役でメールボックスに書く（書く人は1人）。
add_executable(loop_bench apps/loop_bench.c)
target_compile_options(loop_bench PRIVATE -Wall -Wextra)
target_link_libraries(loop_bench PRIVATE fc_core fc_port_pico)
if(FC_BENCH_PWM_ENABLE)
    target_compile_definitions(loop_bench PRIVATE FC_BENCH_PWM_ENABLE=1)
endif()

pico_set_program_name(loop_bench "loop_bench")
pico_set_program_version(loop_bench "0.1")
pico_enable_stdio_usb(loop_bench 1)
pico_enable_stdio_uart(loop_bench 0)
pico_add_extra_outputs(loop_bench)

# ---- 試験アプリ motor_test（モーター単体試験）----
# プロペラを外し、安定化電源(4.0V・電流制限つき)から給電して、モーターを1個ずつ低いデューティで回す
# （docs/motor_test.md）。同時に回るのは1個だけ。デューティ上限は FC_MOTOR_TEST_DUTY_MAX（既定0.30）。
# 例: cmake -DFC_MOTOR_TEST_DUTY_MAX=0.20 ...   （0より大きく1.0以下。0.30超は警告）
set(FC_MOTOR_TEST_DUTY_MAX "0.30" CACHE STRING "motor_test のデューティ上限（0 < x <= 1.0）")
if(NOT FC_MOTOR_TEST_DUTY_MAX MATCHES "^([0-9]+\\.?[0-9]*|\\.[0-9]+)$")
    message(FATAL_ERROR "FC_MOTOR_TEST_DUTY_MAX='${FC_MOTOR_TEST_DUTY_MAX}' は数値ではない（例: 0.30）")
endif()
if(FC_MOTOR_TEST_DUTY_MAX LESS_EQUAL 0 OR FC_MOTOR_TEST_DUTY_MAX GREATER 1.0)
    message(FATAL_ERROR "FC_MOTOR_TEST_DUTY_MAX=${FC_MOTOR_TEST_DUTY_MAX} は 0 より大きく 1.0 以下にする")
endif()
if(FC_MOTOR_TEST_DUTY_MAX GREATER 0.30)
    message(WARNING "FC_MOTOR_TEST_DUTY_MAX=${FC_MOTOR_TEST_DUTY_MAX}: 0.30 より大きい。必ずプロペラを外し、電流制限を確認すること")
endif()

add_executable(motor_test apps/motor_test.c)
target_compile_options(motor_test PRIVATE -Wall -Wextra)
# PICO_STDIO_USB_STDOUT_TIMEOUT_US: 端末が読んでいないとき printf が待つ上限（SDK既定は500ms）。
# ウォッチドッグ200msより短くしないと、表示の詰まりで再起動してしまう。
target_compile_definitions(motor_test PRIVATE
    MOTOR_TEST_DUTY_MAX=${FC_MOTOR_TEST_DUTY_MAX}
    PICO_STDIO_USB_STDOUT_TIMEOUT_US=20000)
target_link_libraries(motor_test PRIVATE fc_core fc_port_pico hardware_watchdog)

pico_set_program_name(motor_test "motor_test")
pico_set_program_version(motor_test "0.1")
# GP0 は SDK 既定のUART送信ピン（= M1）。UARTは必ず無効、出力はUSBのみ
pico_enable_stdio_usb(motor_test 1)
pico_enable_stdio_uart(motor_test 0)
pico_add_extra_outputs(motor_test)

# ---- 本体 drone_fw（ステップ④: コア0=制御ループ、コア1=Wi-Fi通信）----
# Wi-Fi の SSID・パスワードは firmware/wifi_secrets.cmake（リポジトリに入れない。見本は wifi_secrets.cmake.example）から読み、
# コア1の通信 comm_core1_pico.c にだけ compile definition で渡す。ファイルが無いときは drone_fw だけ作らない
# （ほかの試験アプリは今までどおりビルドできる）。
# モーターのPWM: FC_PWM_ENABLE（既定 OFF）。OFF ではピンに0を出すだけ。ON のときはプロペラを外し、電流制限をかけること（docs/step4_comm.md）。
option(FC_PWM_ENABLE "drone_fw でモーターPWMを実際に出す（プロペラ・電流制限に注意）" OFF)

set(FC_WIFI_SECRETS_FILE ${CMAKE_CURRENT_LIST_DIR}/wifi_secrets.cmake)
set(_fc_drone_fw_ok FALSE)
if(NOT EXISTS ${FC_WIFI_SECRETS_FILE})
    message(WARNING "drone_fw をビルドしない: firmware/wifi_secrets.cmake が無い。"
        " firmware/wifi_secrets.cmake.example をコピーして wifi_secrets.cmake を作り、SSID とパスワードを書く（リポジトリには入れない）")
else()
    set(WIFI_SSID "")
    set(WIFI_PASSWORD "")
    include(${FC_WIFI_SECRETS_FILE})
    if("${WIFI_SSID}" STREQUAL "" OR "${WIFI_PASSWORD}" STREQUAL "")
        message(WARNING "drone_fw をビルドしない: wifi_secrets.cmake に WIFI_SSID / WIFI_PASSWORD の両方を書く")
    elseif("${WIFI_SSID}${WIFI_PASSWORD}" MATCHES "[\"\\\\;$`#]")
        message(WARNING "drone_fw をビルドしない: SSID・パスワードに使えない文字がある（\" \\ ; $ ` #）。"
            "コンパイラへの定義として渡すため。ルーター側でこれらを含まない名前・パスワードにする")
    else()
        set(_fc_drone_fw_ok TRUE)
    endif()
endif()

if(_fc_drone_fw_ok)
    # コア1の通信（SDK の cyw43 / lwIP に触る）。ほかのアプリには混ぜない
    add_library(fc_comm_pico STATIC ${FC_COMM_PICO_SOURCES})
    target_include_directories(fc_comm_pico PRIVATE ${CMAKE_CURRENT_LIST_DIR}/lwip)
    target_compile_options(fc_comm_pico PRIVATE -Wall -Wextra)
    target_compile_definitions(fc_comm_pico PRIVATE
        WIFI_SSID=\"${WIFI_SSID}\"
        WIFI_PASSWORD=\"${WIFI_PASSWORD}\")
    target_link_libraries(fc_comm_pico PUBLIC
        fc_core
        pico_stdlib
        pico_cyw43_arch_lwip_poll   # コア1のループで cyw43_arch_poll() を回す（割り込み使用の background 版にしない）
        hardware_sync
    )

    add_executable(drone_fw apps/drone_fw.c)
    target_compile_options(drone_fw PRIVATE -Wall -Wextra)
    # lwipopts.h の場所。コア1のスタックは drone_fw.c で自前に8KB取る（SDK 既定のスクラッチ領域は4KBまで）。
    # PICO_STDIO_USB_STDOUT_TIMEOUT_US: 端末が読んでいないときの printf の待ち上限（SDK既定500ms）を短くする（コア1の通信を止めないため）
    target_include_directories(drone_fw PRIVATE ${CMAKE_CURRENT_LIST_DIR}/lwip)
    target_compile_definitions(drone_fw PRIVATE
        PICO_STDIO_USB_STDOUT_TIMEOUT_US=20000)
    target_link_libraries(drone_fw PRIVATE fc_core fc_port_pico fc_comm_pico pico_multicore)
    # 制御（コア0）で毎周期動くコードをRAMに置く（決定 2026-12-05。docs/step4_comm.md）。コア1の Wi-Fi の処理とフラッシュのキャッシュを取り合わないため。
    # SDK のリンカスクリプトのうち、フラッシュに置くものを決める2ファイルだけを差し替える（SDK 2.3.1 で確認）
    pico_add_linker_script_override_path(drone_fw ${CMAKE_CURRENT_LIST_DIR}/linker/hot_ram GLOB_FILES)
    if(FC_PWM_ENABLE)
        message(WARNING "FC_PWM_ENABLE=ON: drone_fw がモーターPWMを出します。プロペラを外し、電源の電流制限をかけてから（docs/step4_comm.md）")
        target_compile_definitions(drone_fw PRIVATE FC_PWM_ENABLE=1)
    endif()

    pico_set_program_name(drone_fw "drone_fw")
    pico_set_program_version(drone_fw "0.1")
    pico_enable_stdio_usb(drone_fw 1)    # コア0が stdio_init_all で初期化（SDKの制約）、printf はコア1。USB に1秒に1回の状態表示
    pico_enable_stdio_uart(drone_fw 0)   # GP0 はM1。UARTは使わない
    pico_add_extra_outputs(drone_fw)
endif()
