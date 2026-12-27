# 操縦アプリの画面（Ghostty の中で動くコンソールアプリ）。説明は README.md。
cmake_minimum_required(VERSION 3.24)
project(drone_console LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# メモリの間違い（ASan）と未定義の動き（UBSan）を見つけるビルド。FTXUI にも付ける
option(SANITIZE "ASan と UBSan を付ける" OFF)
if(SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -g)
    add_link_options(-fsanitize=address,undefined)
endif()

# 使うライブラリ。版と中身（ハッシュ）を固定する。
# FTXUI：文字の画面を作る。nlohmann/json：通信係との JSON を読み書きする
include(FetchContent)
set(FTXUI_BUILD_EXAMPLES OFF)
set(FTXUI_BUILD_DOCS OFF)
set(FTXUI_BUILD_TESTS OFF)
set(FTXUI_ENABLE_INSTALL OFF)
FetchContent_Declare(ftxui
    URL https://github.com/ArthurSonzogni/FTXUI/archive/refs/tags/v7.0.3.tar.gz
    URL_HASH SHA256=e7c62ffe19009759821b4f0f8df7f2a6fb83784c3a9f1477d81f56d3ee723c88
    SYSTEM)
FetchContent_Declare(json
    URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
    URL_HASH SHA256=42f6e95cad6ec532fd372391373363b62a14af6d771056dbfc86160e6dfff7aa
    SYSTEM)
FetchContent_MakeAvailable(ftxui json)

# main 以外の部品。アプリ・試験・道具で共有する
add_library(console STATIC
    src/app.cpp
    src/big_text.cpp
    src/boot_painter.cpp
    src/boot_screen.cpp
    src/boot_timeline.cpp
    src/details.cpp
    src/drawing.cpp
    src/fade.cpp
    src/files.cpp
    src/flight_panel.cpp
    src/flight_view.cpp
    src/helper_process.cpp
    src/image_sender.cpp
    src/instruments.cpp
    src/kitty.cpp
    src/layout.cpp
    src/link_client.cpp
    src/link_json.cpp
    src/options.cpp
    src/pad_input.cpp
    src/param_cursor.cpp
    src/param_edits.cpp
    src/param_page.cpp
    src/param_screen.cpp
    src/param_set.cpp
    src/param_table.cpp
    src/preflight.cpp
    src/screen.cpp
    src/settings_page.cpp
    src/settings_screen.cpp
    src/shared_memory.cpp
    src/udp_socket.cpp)
target_include_directories(console PUBLIC src)
target_compile_options(console PUBLIC -Wall -Wextra -Wpedantic)
target_link_libraries(console PUBLIC
    ftxui::component ftxui::dom ftxui::screen nlohmann_json::nlohmann_json
    "-framework CoreFoundation" "-framework CoreGraphics" "-framework CoreText")

add_executable(drone_console src/main.cpp)
target_link_libraries(drone_console PRIVATE console)

# 見た目を確かめる道具：計器の絵を PNG に、文字の画面を文字だけで書き出す
add_executable(snapshot tools/snapshot.cpp)
target_link_libraries(snapshot PRIVATE console "-framework ImageIO")
add_executable(screen_text tools/screen_text.cpp)
target_link_libraries(screen_text PRIVATE console)

enable_testing()
add_executable(console_tests
    tests/main.cpp
    tests/test_boot.cpp
    tests/test_link.cpp
    tests/test_pad.cpp
    tests/test_params.cpp
    tests/test_screen.cpp
    tests/test_terminal.cpp
    tests/test_view.cpp)
target_link_libraries(console_tests PRIVATE console)
target_compile_definitions(console_tests PRIVATE SAMPLES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/samples")
add_test(NAME console_tests COMMAND console_tests)
