#pragma once

#include <array>
#include <optional>
#include <vector>

#include "link_client.hpp"

/// コントローラーでできる画面の操作。
/// submit（A）は、変更の確認を出す・確認中なら送る。cancel（X）は、確認をやめる。保存・上書き・読み込みは入れない。
enum class PadAction { next_page, up, down, left, right, decrease, increase, submit, cancel };

/// ある瞬間のコントローラー
struct PadState {
    ScreenButtons buttons;
    std::uint32_t connection = 0;  ///< 何回目の接続か。変わったら、別のコントローラーかもしれない
};

/// 今のコントローラー。つながっていないか、通信係の知らせが古ければ無い。
std::optional<PadState> pad_state(const LinkState& link);

/// コントローラーのボタンを、画面の操作に直す。端末にも時計にも触らない（今の時刻は引数で渡す）。
///
/// - 押した瞬間に1回。十字キーとトリガーは、押し続けるとくり返す。
/// - つながった直後や、知らせが途切れたあとは、一度離すまで押したことにしない。
class PadInput {
public:
    /// 1コマに1回呼ぶ。
    std::vector<PadAction> update(const std::optional<PadState>& pad, double now_ms);

private:
    static constexpr std::size_t kButtons = 9;  ///< PadAction の数。番号は PadAction と同じ

    struct Button {
        bool down = false;
        bool ignored = false;  ///< 離されるまで、押していないとみなす
        double next_ms = 0;    ///< 次にくり返す時刻
    };

    void read(const ScreenButtons& now);
    void ignore_conflicts(const std::array<Button, kButtons>& before);
    Button& at(PadAction action) { return buttons_[static_cast<std::size_t>(action)]; }

    std::array<Button, kButtons> buttons_{};
    std::optional<std::uint32_t> connection_;  ///< 前のコマの接続。途切れていれば無い
};
