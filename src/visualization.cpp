#include "visualization.hpp"
#include "queries.hpp"
#include <matplot/matplot.h>
#include <memory>
#include <stdexcept>

namespace geometry::visualization {
namespace {

// clang-format off
constexpr unsigned int figure_size   = 900;
constexpr float line_width           = 2.0f;
constexpr float label_font_size      = 14.0f;
constexpr auto line_color            = "yellow";
constexpr auto triangle_color        = "blue";
constexpr auto rectangle_color       = "green";
constexpr auto regular_polygon_color = "magenta";
constexpr auto circle_color          = "red";
constexpr auto label_color           = "black";
constexpr auto outline_color         = "cyan";
// clang-format on

auto DrawConfig() {
    auto figure = std::make_shared<matplot::figure_type>(true);
    figure->backend(matplot::create_backend<matplot::backend::gnuplot>());
    figure->backend()->run_command("unset warnings");
    figure->size(figure_size, figure_size);
    figure->current_axes()->hold(true);
    figure->current_axes()->axis(matplot::equal);
    figure->current_axes()->grid(true);
    return figure;
}

void Display(const matplot::figure_handle &figure, const std::string &filename) {
    if (filename.empty()) {
        figure->show();
    } else if (!figure->save(filename)) {
        throw std::runtime_error("Cannot save " + filename);
    }
}

void Plot(const matplot::axes_handle &axes, const auto &figure, const char *color) {
    const auto lines = figure.Lines();
    axes->plot(lines.x, lines.y)->line_width(line_width).color(color);
}

void Label(const matplot::axes_handle &axes, Point2D center, size_t index) {
    auto label = axes->text(center.x, center.y, std::to_string(index));
    label->font_size(label_font_size);
    label->color(label_color);
}

}  // namespace

void Draw(std::span<const Shape> shapes, const std::string &filename) {
    const auto figure = DrawConfig();
    const auto axes = figure->current_axes();
    const auto plot_shape =
        queries::Multilambda{[&](const Line &line) { Plot(axes, line, line_color); },
                             [&](const Triangle &triangle) { Plot(axes, triangle, triangle_color); },
                             [&](const Rectangle &rectangle) { Plot(axes, rectangle, rectangle_color); },
                             [&](const RegularPolygon &polygon) { Plot(axes, polygon, regular_polygon_color); },
                             [&](const Circle &circle) { Plot(axes, circle, circle_color); },
                             [&](const Polygon &polygon) { Plot(axes, polygon, outline_color); }};
    std::ranges::for_each(shapes | std::views::enumerate, [&](const auto &entry) {
        const auto &[index, shape] = entry;
        std::visit(plot_shape, shape);
        Label(axes, std::visit([](const auto &value) { return value.Center(); }, shape), index);
    });
    Display(figure, filename);
}

void Draw(std::span<const triangulation::DelaunayTriangle> triangles, const std::string &filename) {
    const auto figure = DrawConfig();
    const auto axes = figure->current_axes();
    std::ranges::for_each(triangles | std::views::enumerate, [&](const auto &entry) {
        const auto &[index, triangle] = entry;
        const Triangle shape{triangle.a, triangle.b, triangle.c};
        Plot(axes, shape, outline_color);
        Label(axes, shape.Center(), index);
    });
    Display(figure, filename);
}

}  // namespace geometry::visualization
