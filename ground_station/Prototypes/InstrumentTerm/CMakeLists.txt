# 試作：計器の絵をターミナルの中で動かすアプリの C++ 版。
# Swift 版（../AttitudeTerm）と、読みやすさ・見た目・負荷を比べるためのもの。
cmake_minimum_required(VERSION 3.24)
project(InstrumentTerm LANGUAGES CXX)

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

# 文字の画面を作るライブラリ。版と中身（ハッシュ）を固定する
include(FetchContent)
set(FTXUI_BUILD_EXAMPLES OFF)
set(FTXUI_BUILD_DOCS OFF)
set(FTXUI_BUILD_TESTS OFF)
set(FTXUI_ENABLE_INSTALL OFF)
FetchContent_Declare(ftxui
    URL https://github.com/ArthurSonzogni/FTXUI/archive/refs/tags/v7.0.3.tar.gz
    URL_HASH SHA256=e7c62ffe19009759821b4f0f8df7f2a6fb83784c3a9f1477d81f56d3ee723c88
    SYSTEM)
FetchContent_MakeAvailable(ftxui)

# main 以外の部品。アプリ・試験・絵の書き出しで共有する
add_library(instrument STATIC
    src/big_text.cpp
    src/fake_flight.cpp
    src/image_sender.cpp
    src/instruments.cpp
    src/kitty.cpp
    src/options.cpp
    src/screen.cpp
    src/shared_memory.cpp
    src/stats.cpp)
target_include_directories(instrument PUBLIC src)
target_compile_options(instrument PUBLIC -Wall -Wextra -Wpedantic)
target_link_libraries(instrument PUBLIC
    ftxui::component ftxui::dom ftxui::screen
    "-framework CoreFoundation" "-framework CoreGraphics" "-framework CoreText")

add_executable(InstrumentTerm src/main.cpp)
target_link_libraries(InstrumentTerm PRIVATE instrument)

# 計器の絵を PNG に書き出す道具（見た目を比べる用）
add_executable(snapshot tools/snapshot.cpp)
target_link_libraries(snapshot PRIVATE instrument "-framework ImageIO")

# 文字の画面を、色なしの文字だけで書き出す道具（並びを見る用）
add_executable(screen_text tools/screen_text.cpp)
target_link_libraries(screen_text PRIVATE instrument)

enable_testing()
add_executable(instrument_tests tests/tests.cpp)
target_link_libraries(instrument_tests PRIVATE instrument)
add_test(NAME instrument_tests COMMAND instrument_tests)
