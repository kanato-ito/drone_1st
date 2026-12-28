#pragma once

#include <string>

#include "link_client.hpp"

/// 試験の結果を1つ出す。assert ではなく自前にして、Release でも動くようにする。
void check(bool ok, const std::string& what);

/// 見本（tests/samples/名前.json）の中身
std::string sample(const std::string& name);

/// 見本を読んで、たった今届いた状態にする。
LinkState state_from(const std::string& status_name);

void test_boot();
void test_link();
void test_view();
void test_pad();
void test_params();
void test_screen();
void test_terminal();
