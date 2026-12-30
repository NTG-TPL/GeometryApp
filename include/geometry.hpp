#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <compare>
#include <format>
#include <limits>
#include <numbers>
#include <ranges>
#include <span>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace geometry {

inline constexpr int display_precision = 2;
inline constexpr int min_polygon_vertices = 3;
inline constexpr double relative_tolerance = 8 * std::numeric_limits<double>::epsilon();

struct Fixed {
    double value;
};

struct Point2D {
    double x, y;

    constexpr Point2D() noexcept : x(0), y(0) {}
    constexpr Point2D(double x, double y) noexcept : x(x), y(y) {}

    // Comparison
    [[nodiscard]] constexpr auto operator<=>(const Point2D &) const noexcept = default;

    // Binary math operators
    [[nodiscard]] constexpr Point2D operator+(const Point2D &other) const noexcept {
        return {x + other.x, y + other.y};
    }
    [[nodiscard]] constexpr Point2D operator-(const Point2D &other) const noexcept {
        return {x - other.x, y - other.y};
    }
    [[nodiscard]] constexpr Point2D operator*(double value) const noexcept { return {x * value, y * value}; }
    [[nodiscard]] constexpr Point2D operator/(double value) const noexcept { return {x / value, y / value}; }

    // Binary geometry operations
    [[nodiscard]] constexpr double Dot(const Point2D &other) const noexcept { return x * other.x + y * other.y; }
    [[nodiscard]] constexpr double Cross(const Point2D &other) const noexcept { return x * other.y - y * other.x; }
    [[nodiscard]] constexpr double Length() const noexcept { return std::hypot(x, y); }
    [[nodiscard]] constexpr double DistanceTo(const Point2D &other) const noexcept { return (*this - other).Length(); }

    [[nodiscard]] constexpr Point2D Normalize() const noexcept {
        const double len = Length();
        return len > 0 ? Point2D{x / len, y / len} : Point2D{0, 0};
    }
};

template <size_t N>
struct Lines2D {
    std::array<double, N> x;
    std::array<double, N> y;
};

struct Lines2DDyn {
    std::vector<double> x;
    std::vector<double> y;

    constexpr void Reserve(size_t n) {
        x.reserve(n);
        y.reserve(n);
    }
    constexpr void PushBack(Point2D p) { PushBack(p.x, p.y); }
    constexpr void PushBack(double px, double py) {
        x.push_back(px);
        try {
            y.push_back(py);
        } catch (...) {
            x.pop_back();
            throw;
        }
    }
    constexpr void Close() {
        if (!x.empty()) {
            PushBack(Front());
        }
    }

    [[nodiscard]] constexpr Point2D Front() const noexcept { return {x.front(), y.front()}; }
};

struct BoundingBox {
    double min_x, min_y, max_x, max_y;

    constexpr BoundingBox() noexcept : min_x(0), min_y(0), max_x(0), max_y(0) {}
    constexpr BoundingBox(double min_x, double min_y, double max_x, double max_y) noexcept
        : min_x(min_x), min_y(min_y), max_x(max_x), max_y(max_y) {}

    [[nodiscard]] constexpr bool Overlaps(const BoundingBox &other) const noexcept {
        return !(max_x < other.min_x || min_x > other.max_x || max_y < other.min_y || min_y > other.max_y);
    }

    [[nodiscard]] constexpr double Width() const noexcept { return max_x - min_x; }
    [[nodiscard]] constexpr double Height() const noexcept { return max_y - min_y; }
    [[nodiscard]] constexpr Point2D Center() const noexcept { return {(min_x + max_x) / 2, (min_y + max_y) / 2}; }
};

struct Line {
    static constexpr size_t vertex_count = 2;

    Point2D start, end;

    constexpr Line(Point2D start, Point2D end) noexcept : start(start), end(end) {}

    [[nodiscard]] constexpr bool Contains(Point2D point) const noexcept {
        if (start == end) {
            return point == start;
        }
        const auto offset = point - start;
        const auto direction = end - start;
        const auto scale = std::abs(offset.x * direction.y) + std::abs(offset.y * direction.x);
        return std::abs(offset.Cross(direction)) <= relative_tolerance * scale && offset.Dot(point - end) <= 0;
    }

    [[nodiscard]] constexpr double Length() const noexcept { return start.DistanceTo(end); }
    [[nodiscard]] constexpr Point2D Direction() const noexcept { return (end - start).Normalize(); }
    [[nodiscard]] constexpr BoundingBox BoundBox() const noexcept {
        return {std::min(start.x, end.x), std::min(start.y, end.y), std::max(start.x, end.x), std::max(start.y, end.y)};
    }
    [[nodiscard]] constexpr double Height() const noexcept { return std::max(start.y, end.y); }
    [[nodiscard]] constexpr Point2D Center() const noexcept { return (start + end) / 2.0; }

    [[nodiscard]] constexpr std::array<Point2D, vertex_count> Vertices() const noexcept {
        return {Point2D{start.x, start.y}, {end.x, end.y}};
    }
    [[nodiscard]] constexpr Lines2D<vertex_count> Lines() const noexcept {
        return {{start.x, end.x}, {start.y, end.y}};
    }
};

struct Triangle {
    static constexpr size_t vertex_count = 3;

    Point2D a, b, c;

    constexpr Triangle(Point2D a, Point2D b, Point2D c) noexcept : a(a), b(b), c(c) {}

    [[nodiscard]] constexpr double Area() const noexcept { return std::abs((b - a).Cross(c - a)) / 2.0; }
    [[nodiscard]] constexpr BoundingBox BoundBox() const noexcept {
        return {std::min({a.x, b.x, c.x}), std::min({a.y, b.y, c.y}), std::max({a.x, b.x, c.x}),
                std::max({a.y, b.y, c.y})};
    }
    [[nodiscard]] constexpr std::array<Point2D, vertex_count> Vertices() const noexcept { return {a, b, c}; }
    [[nodiscard]] constexpr double Height() const noexcept { return std::max({a.y, b.y, c.y}); }
    [[nodiscard]] constexpr Point2D Center() const noexcept { return (a + b + c) / vertex_count; }

    [[nodiscard]] constexpr Lines2D<vertex_count + 1> Lines() const noexcept {
        return {{a.x, b.x, c.x, a.x}, {a.y, b.y, c.y, a.y}};
    }
};

struct Rectangle {
    static constexpr size_t vertex_count = 4;

    Point2D bottom_left;
    double width, height;

    constexpr Rectangle(Point2D bottom_left, double width, double height) noexcept
        : bottom_left(bottom_left), width(width), height(height) {}

    [[nodiscard]] constexpr Point2D TopRight() const noexcept {
        return {bottom_left.x + width, bottom_left.y + height};
    }
    [[nodiscard]] constexpr BoundingBox BoundBox() const noexcept {
        return {bottom_left.x, bottom_left.y, bottom_left.x + width, bottom_left.y + height};
    }
    [[nodiscard]] constexpr std::array<Point2D, vertex_count> Vertices() const noexcept {
        return {bottom_left,
                {bottom_left.x + width, bottom_left.y},
                {bottom_left.x + width, bottom_left.y + height},
                {bottom_left.x, bottom_left.y + height}};
    }
    [[nodiscard]] constexpr double Height() const noexcept { return bottom_left.y + height; }
    [[nodiscard]] constexpr Point2D Center() const noexcept { return bottom_left + (Point2D{width, height} / 2.0); }

    [[nodiscard]] constexpr Lines2D<vertex_count + 1> Lines() const noexcept {
        return {{bottom_left.x, bottom_left.x, bottom_left.x + width, bottom_left.x + width, bottom_left.x},
                {bottom_left.y, bottom_left.y + height, bottom_left.y + height, bottom_left.y, bottom_left.y}};
    }
};

namespace detail {

[[nodiscard]] constexpr long double Orientation(Point2D a, Point2D b, Point2D c) noexcept {
    const long double x = static_cast<long double>(b.x) - a.x;
    const long double y = static_cast<long double>(b.y) - a.y;
    return x * (static_cast<long double>(c.y) - a.y) - y * (static_cast<long double>(c.x) - a.x);
}

constexpr auto RadialPoints(Point2D center, double radius, size_t count) {
    return std::views::iota(size_t{0}, count) | std::views::transform([=](size_t i) {
               const double angle = 2 * std::numbers::pi * i / count;
               return Point2D{center.x + radius * std::cos(angle), center.y + radius * std::sin(angle)};
           });
}

constexpr Lines2DDyn ClosedLines(auto &&points) {
    Lines2DDyn lines;
    lines.Reserve(std::ranges::size(points) + 1);
    std::ranges::for_each(points, [&](Point2D point) { lines.PushBack(point); });
    lines.Close();
    return lines;
}

constexpr auto Edges(std::span<const Point2D> vertices) {
    const auto count = vertices.size() == Line::vertex_count ? size_t{1} : vertices.size();
    return std::views::iota(size_t{0}, count) | std::views::transform([vertices](size_t i) {
               return Line{vertices[i], vertices[(i + 1) % vertices.size()]};
           });
}

}  // namespace detail

struct RegularPolygon {
    Point2D center_p;
    double radius;
    int sides;

    constexpr RegularPolygon(Point2D center, double radius, int sides) noexcept
        : center_p(center), radius(radius), sides(sides) {}

private:
    [[nodiscard]] constexpr auto Points() const {
        return detail::RadialPoints(center_p, radius, sides < min_polygon_vertices ? 0 : sides);
    }

public:
    [[nodiscard]] constexpr std::vector<Point2D> Vertices() const { return Points() | std::ranges::to<std::vector>(); }

    [[nodiscard]] constexpr BoundingBox BoundBox() const noexcept {
        if (sides < min_polygon_vertices) {
            return {};
        }
        const auto vertices = Points();
        const auto n = static_cast<size_t>(sides);
        const auto west = std::min(vertices[n / 2].x, vertices[(n + 1) / 2].x);
        const auto north = std::max(vertices[n / 4].y, vertices[(n + 3) / 4].y);
        const auto south = std::min(vertices[3 * n / 4].y, vertices[((3 * n + 3) / 4) % n].y);
        return {west, south, center_p.x + radius, north};
    }

    [[nodiscard]] constexpr double Height() const noexcept { return BoundBox().max_y; }
    [[nodiscard]] constexpr Point2D Center() const noexcept { return center_p; }
    [[nodiscard]] constexpr Lines2DDyn Lines() const { return detail::ClosedLines(Points()); }
};

struct Circle {
    static constexpr size_t default_vertex_count = 30;
    static constexpr size_t default_segment_count = 100;

    Point2D center_p;
    double radius;

    constexpr Circle(Point2D center, double radius) noexcept : center_p(center), radius(radius) {}

    [[nodiscard]] constexpr BoundingBox BoundBox() const noexcept {
        return {center_p.x - radius, center_p.y - radius, center_p.x + radius, center_p.y + radius};
    }
    [[nodiscard]] constexpr double Height() const noexcept { return center_p.y + radius; }
    [[nodiscard]] constexpr Point2D Center() const noexcept { return center_p; }

    [[nodiscard]] constexpr std::vector<Point2D> Vertices(size_t N = default_vertex_count) const {
        return detail::RadialPoints(center_p, radius, N) | std::ranges::to<std::vector>();
    }
    [[nodiscard]] constexpr Lines2DDyn Lines(size_t N = default_segment_count) const {
        return detail::ClosedLines(detail::RadialPoints(center_p, radius, N));
    }
};

class Polygon {
public:
    explicit constexpr Polygon(std::vector<Point2D> points) noexcept : points_(std::move(points)) {
        CalculateBoundBox();
    }

    [[nodiscard]] constexpr BoundingBox BoundBox() const noexcept {
        return points_.empty() ? BoundingBox{} : bounding_box_;
    }
    [[nodiscard]] constexpr double Height() const noexcept { return BoundBox().max_y; }
    [[nodiscard]] constexpr Point2D Center() const noexcept { return BoundBox().Center(); }
    [[nodiscard]] constexpr std::span<const Point2D> Vertices() const noexcept { return points_; }
    [[nodiscard]] constexpr Lines2DDyn Lines() const { return detail::ClosedLines(points_); }

private:
    constexpr void CalculateBoundBox() noexcept {
        if (points_.empty()) {
            return;
        }
        const auto [left, right] = std::ranges::minmax_element(points_, {}, &Point2D::x);
        const auto [bottom, top] = std::ranges::minmax_element(points_, {}, &Point2D::y);
        bounding_box_ = {left->x, bottom->y, right->x, top->y};
    }

    std::vector<Point2D> points_;
    BoundingBox bounding_box_;
};

using Shape = std::variant<Line, Triangle, Rectangle, RegularPolygon, Circle, Polygon>;
}  // namespace geometry

template <>
struct std::formatter<geometry::Fixed> {
    [[nodiscard]] constexpr auto parse(std::format_parse_context &ctx) const noexcept { return ctx.begin(); }

    template <typename FormatContext>
    [[nodiscard]] auto format(geometry::Fixed number, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "{:.{}f}", number.value, geometry::display_precision);
    }
};

template <>
struct std::formatter<geometry::Point2D> {
    [[nodiscard]] constexpr auto parse(std::format_parse_context &ctx) const noexcept { return ctx.begin(); }

    template <typename FormatContext>
    [[nodiscard]] auto format(const geometry::Point2D &p, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "({}, {})", geometry::Fixed{p.x}, geometry::Fixed{p.y});
    }
};
template <>
struct std::formatter<std::vector<geometry::Point2D>> {
    bool use_new_line = false;

    [[nodiscard]] constexpr auto parse(std::format_parse_context &ctx) {
        constexpr std::string_view spec = "new_line";
        const auto it = ctx.begin();
        const std::string_view options{it, ctx.end()};
        use_new_line = options.starts_with(spec);
        const auto end = use_new_line ? it + spec.size() : it;
        if (end != ctx.end() && *end != '}') {
            throw std::format_error("Expected an empty format specifier or new_line");
        }
        return end;
    }

    template <typename FormatContext>
    [[nodiscard]] auto format(const std::vector<geometry::Point2D> &points, FormatContext &ctx) const {
        auto out = ctx.out();
        std::string_view separator = use_new_line ? "\n\t" : "";
        std::ranges::for_each(points, [&](const auto &point) {
            out = std::format_to(out, "{}{}", separator, point);
            separator = use_new_line ? "\n\t" : ", ";
        });
        return out;
    }
};

template <>
struct std::formatter<geometry::Line> {
    [[nodiscard]] constexpr auto parse(std::format_parse_context &ctx) const noexcept { return ctx.begin(); }

    template <typename FormatContext>
    [[nodiscard]] auto format(const geometry::Line &l, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "Line({}, {})", l.start, l.end);
    }
};

template <>
struct std::formatter<geometry::Circle> {
    [[nodiscard]] constexpr auto parse(std::format_parse_context &ctx) const noexcept { return ctx.begin(); }

    template <typename FormatContext>
    [[nodiscard]] auto format(const geometry::Circle &c, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "Circle(center={}, r={})", c.center_p, geometry::Fixed{c.radius});
    }
};

template <>
struct std::formatter<geometry::Rectangle> {
    [[nodiscard]] constexpr auto parse(std::format_parse_context &ctx) const noexcept { return ctx.begin(); }

    template <typename FormatContext>
    [[nodiscard]] auto format(const geometry::Rectangle &r, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "Rectangle(bottom_left={}, w={}, h={})", r.bottom_left,
                              geometry::Fixed{r.width}, geometry::Fixed{r.height});
    }
};

template <>
struct std::formatter<geometry::RegularPolygon> {
    [[nodiscard]] constexpr auto parse(std::format_parse_context &ctx) const noexcept { return ctx.begin(); }

    template <typename FormatContext>
    [[nodiscard]] auto format(const geometry::RegularPolygon &p, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "RegularPolygon(center={}, r={}, sides={})", p.center_p,
                              geometry::Fixed{p.radius}, p.sides);
    }
};
template <>
struct std::formatter<geometry::Triangle> {
    [[nodiscard]] constexpr auto parse(std::format_parse_context &ctx) const noexcept { return ctx.begin(); }

    template <typename FormatContext>
    [[nodiscard]] auto format(const geometry::Triangle &t, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "Triangle({}, {}, {})", t.a, t.b, t.c);
    }
};
template <>
struct std::formatter<geometry::Polygon> {
    [[nodiscard]] constexpr auto parse(std::format_parse_context &ctx) const noexcept { return ctx.begin(); }

    template <typename FormatContext>
    [[nodiscard]] auto format(const geometry::Polygon &poly, FormatContext &ctx) const {
        auto out = ctx.out();
        out = std::format_to(out, "Polygon[{} points]: [", poly.Vertices().size());

        std::ranges::for_each(poly.Vertices(), [&](const auto &p) { out = std::format_to(out, "{} ", p); });

        return std::format_to(out, "]");
    }
};
