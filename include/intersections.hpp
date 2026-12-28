#pragma once
#include "geometry.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <variant>

namespace geometry::intersections {

class IntersectionVisitor {
public:
    [[nodiscard]] constexpr std::optional<Point2D> operator()(const Line &first, const Line &second) const noexcept {
        const auto a = first.end - first.start;
        const auto b = second.end - second.start;
        const auto delta = second.start - first.start;
        const double determinant = a.Cross(b);

        if (determinant == 0) {
            return FindCommonEndpoint(first, second);
        }

        const double t = delta.Cross(b) / determinant;
        const double u = delta.Cross(a) / determinant;
        if (!InRange(t, 0.0, 1.0) || !InRange(u, 0.0, 1.0)) {
            return std::nullopt;
        }
        return first.start + a * std::clamp(t, 0.0, 1.0);
    }

    [[nodiscard]] constexpr std::optional<Point2D> operator()(const Line &line, const Circle &circle) const noexcept {
        const auto offset = circle.center_p - line.start;
        const double length = line.Length();
        if (length == 0) {
            return offset.Length() == circle.radius ? std::optional{line.start} : std::nullopt;
        }

        const auto direction = (line.end - line.start) / length;
        const double projection = offset.Dot(direction);
        const double distance = std::abs(offset.Cross(direction));
        if (distance > circle.radius + Tolerance(circle.radius)) {
            return std::nullopt;
        }

        const double half_chord = HalfChord(circle.radius, distance);
        const std::array roots{projection - half_chord, projection + half_chord};
        const auto root = std::ranges::find_if(roots, [length](double t) { return InRange(t, 0.0, length); });
        if (root == roots.end()) {
            return std::nullopt;
        }
        return line.start + direction * std::clamp(*root, 0.0, length);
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
        if (distance == 0 || !InRange(distance, std::abs(difference), sum)) {
            return std::nullopt;
        }

        const auto direction = delta / distance;
        const double along = (distance + difference * sum / distance) / 2;
        const auto midpoint = first.center_p + direction * along;
        return midpoint + Point2D{-direction.y, direction.x} * HalfChord(first.radius, std::abs(along));
    }

    template <typename T, typename U>
    [[nodiscard]] std::optional<Point2D> operator()(const T &, const U &) const {
        throw std::logic_error("Unsupported shape combination for intersection");
    }

private:
    static constexpr double tolerance_factor = 8.0;

    static constexpr std::optional<Point2D> FindCommonEndpoint(const Line &first, const Line &second) noexcept {
        const std::array endpoints{first.start, first.end, second.start, second.end};
        const auto common = std::ranges::find_if(
            endpoints, [&](const Point2D &point) { return Contains(first, point) && Contains(second, point); });
        return common == endpoints.end() ? std::nullopt : std::optional{*common};
    }

    static constexpr bool Contains(const Line &line, const Point2D &point) noexcept {
        const auto from_start = point - line.start;
        return from_start.Cross(line.end - line.start) == 0 && from_start.Dot(point - line.end) <= 0;
    }

    static constexpr bool InRange(double value, double min, double max) noexcept {
        const double tolerance = Tolerance(max);
        return value >= min - tolerance && value <= max + tolerance;
    }

    static constexpr double Tolerance(double scale) noexcept {
        return tolerance_factor * std::numeric_limits<double>::epsilon() * scale;
    }

    static constexpr double HalfChord(double radius, double distance) noexcept {
        return std::sqrt(std::max(0.0, (radius - distance) * (radius + distance)));
    }
};

[[nodiscard]] constexpr std::optional<Point2D> GetIntersectPoint(const Shape &shape1, const Shape &shape2) {
    return std::visit(IntersectionVisitor{}, shape1, shape2);
}

}  // namespace geometry::intersections
