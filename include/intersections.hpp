#pragma once
#include "geometry.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <ranges>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <variant>

namespace geometry::intersections {

enum class IntersectionMode { Basic, Extended };

class IntersectionVisitor {
public:
    constexpr explicit IntersectionVisitor(IntersectionMode mode = IntersectionMode::Basic) noexcept : mode(mode) {}

    [[nodiscard]] constexpr std::optional<Point2D> operator()(const Line &first, const Line &second) const noexcept {
        const auto t = IntersectionParameter(first, second);
        const auto u = IntersectionParameter(second, first);

        if (!t || !u) {
            return FindCommonEndpoint(first, second);
        }
        if (!OnSegment(*t) || !OnSegment(*u)) {
            return std::nullopt;
        }

        const auto position = std::clamp(*t, 0.0L, 1.0L);
        return Point2D{static_cast<double>(std::lerp(first.start.x, first.end.x, position)),
                       static_cast<double>(std::lerp(first.start.y, first.end.y, position))};
    }

    [[nodiscard]] constexpr std::optional<Point2D> operator()(const Line &line, const Circle &circle) const noexcept {
        const double length = line.Length();
        const double start_distance = line.start.DistanceTo(circle.center_p);
        if (Near(start_distance, circle.radius)) {
            return line.start;
        }
        if (length == 0) {
            return std::nullopt;
        }

        const double end_distance = line.end.DistanceTo(circle.center_p);
        const bool from_start = start_distance <= end_distance;
        const auto origin = from_start ? line.start : line.end;
        const auto offset = circle.center_p - origin;
        const auto direction = (line.end - line.start) / length;
        const double projection = offset.Dot(direction);
        const double distance = std::abs(offset.Cross(direction));
        if (distance > circle.radius + Tolerance(circle.radius)) {
            return std::nullopt;
        }

        const double half_chord = HalfChord(circle.radius, distance);
        const std::array roots{projection - half_chord, projection + half_chord};
        const double lower = from_start ? 0.0 : -length;
        const double upper = from_start ? length : 0.0;
        const auto root = std::ranges::find_if(roots, [=](double t) { return lower <= t && t <= upper; });
        if (root != roots.end()) {
            return origin + direction * (*root);
        }
        return Near(end_distance, circle.radius) ? std::optional{line.end} : std::nullopt;
    }

    [[nodiscard]] constexpr std::optional<Point2D> operator()(const Circle &circle, const Line &line) const noexcept {
        return (*this)(line, circle);
    }

    [[nodiscard]] constexpr std::optional<Point2D> operator()(const Circle &first,
                                                              const Circle &second) const noexcept {
        const auto delta = second.center_p - first.center_p;
        const double distance = delta.Length();
        const double sum = first.radius + second.radius;
        const double difference = first.radius - second.radius;
        if (distance == 0) {
            return std::nullopt;
        }

        const auto direction = delta / distance;
        if (Near(distance, sum)) {
            return first.center_p + direction * first.radius;
        }
        if (Near(distance, std::abs(difference))) {
            return first.center_p + direction * std::copysign(first.radius, difference);
        }
        if (distance < std::abs(difference) || distance > sum) {
            return std::nullopt;
        }
        const double along = (distance + (difference / distance) * sum) / 2;
        const auto midpoint = first.center_p + direction * along;
        return midpoint + Point2D{-direction.y, direction.x} * HalfChord(first.radius, std::abs(along));
    }

    template <typename T, typename U>
    [[nodiscard]] constexpr std::optional<Point2D> operator()(const T &first, const U &second) const {
        if (mode == IntersectionMode::Basic) {
            throw std::logic_error("Unsupported shape combination for intersection");
        }
        if constexpr (std::is_same_v<T, Circle> || std::is_same_v<T, Line>) {
            return IntersectEdges(second.Vertices(), first);
        } else if constexpr (std::is_same_v<U, Circle> || std::is_same_v<U, Line>) {
            return IntersectEdges(first.Vertices(), second);
        } else {
            const auto vertices = second.Vertices();
            return FirstIntersection(first.Vertices(),
                                     [&](const Line &edge) { return IntersectEdges(vertices, edge); });
        }
    }

private:
    IntersectionMode mode;

    static constexpr std::optional<Point2D> FirstIntersection(std::span<const Point2D> vertices, auto intersect) {
        std::optional<Point2D> hit;
        std::ranges::any_of(detail::Edges(vertices), [&](const Line &edge) {
            hit = intersect(edge);
            return hit.has_value();
        });
        return hit;
    }

    constexpr std::optional<Point2D> IntersectEdges(std::span<const Point2D> vertices, const auto &shape) const {
        return FirstIntersection(vertices, [&](const Line &edge) { return (*this)(edge, shape); });
    }

    static constexpr std::optional<Point2D> FindCommonEndpoint(const Line &first, const Line &second) noexcept {
        const std::array endpoints{first.start, first.end, second.start, second.end};
        const auto common = std::ranges::find_if(
            endpoints, [&](const Point2D &point) { return first.Contains(point) && second.Contains(point); });
        return common == endpoints.end() ? std::nullopt : std::optional{*common};
    }

    static constexpr std::optional<long double> IntersectionParameter(const Line &segment, const Line &line) noexcept {
        const auto start = detail::Orientation(line.start, line.end, segment.start);
        const auto end = detail::Orientation(line.start, line.end, segment.end);
        if (start == end) {
            return std::nullopt;
        }
        return start / (start - end);
    }

    static constexpr bool OnSegment(long double t) noexcept {
        return t >= -relative_tolerance && t <= 1.0L + relative_tolerance;
    }

    static constexpr bool Near(double a, double b) noexcept { return std::abs(a - b) <= Tolerance(std::max(a, b)); }

    static constexpr double Tolerance(double scale) noexcept { return relative_tolerance * scale; }

    static constexpr double HalfChord(double radius, double distance) noexcept {
        return std::sqrt(std::max(0.0, (radius - distance) * (radius + distance)));
    }
};

[[nodiscard]] constexpr std::optional<Point2D> GetIntersectPoint(const Shape &shape1, const Shape &shape2,
                                                                 IntersectionMode mode = IntersectionMode::Basic) {
    return std::visit(IntersectionVisitor{mode}, shape1, shape2);
}

}  // namespace geometry::intersections
