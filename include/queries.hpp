#pragma once
#include "geometry.hpp"
#include "intersections.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <ranges>
#include <span>
#include <variant>

namespace geometry::queries {

template <class... Ts>
struct Multilambda : Ts... {
    using Ts::operator()...;
};

namespace detail {

using Vertices = std::span<const Point2D>;

inline double SegmentDistance(Point2D point, const Line &line) noexcept {
    const auto direction = line.end - line.start;
    const auto length_squared = direction.Dot(direction);
    if (length_squared == 0) {
        return point.DistanceTo(line.start);
    }
    const auto t = std::clamp((point - line.start).Dot(direction) / length_squared, 0.0, 1.0);
    return point.DistanceTo(line.start + direction * t);
}

inline bool Contains(Vertices vertices, Point2D point) {
    const auto edges = geometry::detail::Edges(vertices);
    if (std::ranges::any_of(edges, [&](const Line &edge) { return edge.Contains(point); })) {
        return true;
    }
    if (vertices.size() < min_polygon_vertices) {
        return false;
    }
    const auto crossings = std::ranges::count_if(edges, [&](const Line &edge) {
        const auto &[a, b] = edge;
        return (a.y > point.y) != (b.y > point.y) && point.x < a.x + (b.x - a.x) * (point.y - a.y) / (b.y - a.y);
    });
    return crossings % 2 != 0;
}

inline double BoundaryDistance(Vertices vertices, Point2D point) {
    if (vertices.empty()) {
        return std::numeric_limits<double>::infinity();
    }
    return std::ranges::min(geometry::detail::Edges(vertices) |
                            std::views::transform([&](const Line &edge) { return SegmentDistance(point, edge); }));
}

inline std::optional<double> Distance(Vertices first, Vertices second) {
    if (first.empty() || second.empty()) {
        return std::nullopt;
    }
    if (Contains(first, second.front()) || Contains(second, first.front())) {
        return 0;
    }
    const auto pairs = std::views::cartesian_product(geometry::detail::Edges(first), geometry::detail::Edges(second));
    if (std::ranges::any_of(pairs, [](const auto &pair) {
            const auto &[a, b] = pair;
            return intersections::IntersectionVisitor{}(a, b).has_value();
        })) {
        return 0;
    }
    const auto nearest = [](Vertices points, Vertices outline) {
        return std::ranges::min(points |
                                std::views::transform([&](Point2D point) { return BoundaryDistance(outline, point); }));
    };
    return std::min(nearest(first, second), nearest(second, first));
}

}  // namespace detail

struct PointInShapeVisitor {
    Point2D point;

    [[nodiscard]] bool operator()(const Circle &circle) const noexcept {
        return point.DistanceTo(circle.center_p) <= circle.radius;
    }

    [[nodiscard]] bool operator()(const auto &shape) const { return detail::Contains(shape.Vertices(), point); }
};

struct PointToShapeDistanceVisitor {
    Point2D point;

    [[nodiscard]] double operator()(const Circle &circle) const noexcept {
        return std::max(0.0, point.DistanceTo(circle.center_p) - circle.radius);
    }

    [[nodiscard]] double operator()(const Line &line) const noexcept { return detail::SegmentDistance(point, line); }

    [[nodiscard]] double operator()(const auto &shape) const {
        const auto vertices = shape.Vertices();
        return detail::Contains(vertices, point) ? 0.0 : detail::BoundaryDistance(vertices, point);
    }
};

struct DistanceVisitor {
    Point2D point;

    constexpr explicit DistanceVisitor(const Point2D &p) noexcept : point(p) {}

    [[nodiscard]] double operator()(const Line &line) const noexcept { return detail::SegmentDistance(point, line); }

    [[nodiscard]] double operator()(const Circle &circle) const noexcept {
        return PointToShapeDistanceVisitor{point}(circle);
    }

    [[nodiscard]] double operator()(const Polygon &polygon) const noexcept {
        const auto vertices = polygon.Vertices();
        if (vertices.empty()) {
            return std::numeric_limits<double>::max();
        }
        return std::ranges::min(vertices | std::views::transform([this](Point2D p) { return point.DistanceTo(p); }));
    }

    [[nodiscard]] double operator()(const auto &shape) const {
        const auto vertices = shape.Vertices();
        return vertices.empty() ? std::numeric_limits<double>::max() : detail::BoundaryDistance(vertices, point);
    }
};

struct ShapeToShapeDistanceVisitor {
    [[nodiscard]] std::optional<double> operator()(const Circle &first, const Circle &second) const noexcept {
        return std::max(0.0, first.center_p.DistanceTo(second.center_p) - first.radius - second.radius);
    }

    [[nodiscard]] std::optional<double> operator()(const Circle &circle, const auto &other) const {
        const auto distance = PointToShapeDistanceVisitor{circle.center_p}(other);
        if (!std::isfinite(distance)) {
            return std::nullopt;
        }
        return std::max(0.0, distance - circle.radius);
    }

    [[nodiscard]] std::optional<double> operator()(const auto &other, const Circle &circle) const {
        return (*this)(circle, other);
    }

    [[nodiscard]] std::optional<double> operator()(const auto &first, const auto &second) const {
        return detail::Distance(first.Vertices(), second.Vertices());
    }
};

[[nodiscard]] inline double DistanceToPoint(const Shape &shape, const Point2D &point) {
    return std::visit(PointToShapeDistanceVisitor{point}, shape);
}

[[nodiscard]] constexpr BoundingBox GetBoundBox(const Shape &shape) {
    return std::visit([](const auto &figure) { return figure.BoundBox(); }, shape);
}

[[nodiscard]] constexpr double GetHeight(const Shape &shape) {
    return std::visit([](const auto &figure) { return figure.Height(); }, shape);
}

[[nodiscard]] constexpr bool IsEmpty(const Shape &shape) noexcept {
    if (const auto *polygon = std::get_if<Polygon>(&shape)) {
        return polygon->Vertices().empty();
    }
    const auto *regular = std::get_if<RegularPolygon>(&shape);
    return regular && regular->sides < min_polygon_vertices;
}

[[nodiscard]] constexpr bool BoundingBoxesOverlap(const Shape &shape1, const Shape &shape2) {
    return !IsEmpty(shape1) && !IsEmpty(shape2) && GetBoundBox(shape1).Overlaps(GetBoundBox(shape2));
}

[[nodiscard]] inline std::optional<double> DistanceBetweenShapes(const Shape &shape1, const Shape &shape2) {
    return std::visit(ShapeToShapeDistanceVisitor{}, shape1, shape2);
}

}  // namespace geometry::queries
