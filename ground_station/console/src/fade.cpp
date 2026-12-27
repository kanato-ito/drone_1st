#include "fade.hpp"

#include <algorithm>
#include <cmath>
#include <ftxui/dom/node.hpp>
#include <ftxui/screen/screen.hpp>

#include "theme.hpp"

namespace {

using ftxui::Color;

class Fade : public ftxui::Node {
public:
    Fade(ftxui::Element child, double opacity) : Node({std::move(child)}), opacity_(opacity) {}

    void ComputeRequirement() override {
        Node::ComputeRequirement();
        requirement_ = children_[0]->requirement();
    }

    void SetBox(ftxui::Box box) override {
        Node::SetBox(box);
        children_[0]->SetBox(box);
    }

    /// ふつうに描いてから、描いたマスの色を直す。
    void Render(ftxui::Screen& screen) override {
        Node::Render(screen);
        const ftxui::Box area = ftxui::Box::Intersection(box_, screen.stencil);
        for (int y = area.y_min; y <= area.y_max; ++y) {
            for (int x = area.x_min; x <= area.x_max; ++x) {
                auto& cell = screen.PixelAt(x, y);
                if (opacity_ <= 0) {
                    cell = {};
                    continue;
                }
                cell.foreground_color = mix(cell.foreground_color);
                if (cell.background_color != Color(Color::Default)) cell.background_color = mix(cell.background_color);
            }
        }
    }

private:
    Color mix(const Color& color) const {
        // Interpolate は明るさをそろえて混ぜる（値の 2.2 乗）。絵の透け方に合わせるため、割合も 2.2 乗して渡す
        return Color::Interpolate(static_cast<float>(std::pow(opacity_, 2.2)), theme::kBackground, color);
    }

    double opacity_;
};

}  // namespace

ftxui::Decorator faded(double opacity) {
    return [opacity](ftxui::Element element) -> ftxui::Element {
        if (opacity >= 1) return element;
        return std::make_shared<Fade>(std::move(element), std::max(opacity, 0.0));
    };
}
