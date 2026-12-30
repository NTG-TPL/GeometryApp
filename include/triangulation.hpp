#pragma once
#include "geometry.hpp"
#include <algorithm>
#include <array>
#include <expected>
#include <format>
#include <map>
#include <new>
#include <ranges>
#include <set>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <vector>

namespace geometry::triangulation {
namespace detail {

using geometry::detail::Orientation;

}  // namespace detail

struct DelaunayTriangle {
    Point2D a, b, c;

    constexpr DelaunayTriangle(Point2D a, Point2D b, Point2D c) noexcept : a(a), b(b), c(c) {}

    [[nodiscard]] constexpr bool ContainsPoint(const Point2D &p) const noexcept {
        const auto squared = [p](Point2D vertex) {
            const long double x = static_cast<long double>(vertex.x) - p.x;
            const long double y = static_cast<long double>(vertex.y) - p.y;
            return x * x + y * y;
        };
        const auto determinant = squared(a) * detail::Orientation(p, b, c) +
                                 squared(b) * detail::Orientation(p, c, a) +
                                 squared(c) * detail::Orientation(p, a, b);
        return detail::Orientation(a, b, c) > 0 ? determinant >= 0 : determinant <= 0;
    }

    [[nodiscard]] constexpr Point2D Circumcenter() const noexcept {
        const auto ab = b - a;
        const auto ac = c - a;
        const double determinant = 2 * ab.Cross(ac);
        if (determinant == 0) {
            return (a + b + c) / Triangle::vertex_count;
        }
        const double ab_squared = ab.Dot(ab);
        const double ac_squared = ac.Dot(ac);
        return a + Point2D{ab_squared * ac.y - ac_squared * ab.y, ac_squared * ab.x - ab_squared * ac.x} / determinant;
    }

    [[nodiscard]] constexpr double Circumradius() const noexcept { return Circumcenter().DistanceTo(a); }

    [[nodiscard]] constexpr bool SharesEdge(const DelaunayTriangle &other) const noexcept {
        constexpr double coordinate_tolerance = 1e-10;
        const auto others = other.Vertices();
        return std::ranges::count_if(Vertices(), [&](Point2D point) {
                   return std::ranges::any_of(others, [&](Point2D candidate) {
                       return std::abs(point.x - candidate.x) < coordinate_tolerance &&
                              std::abs(point.y - candidate.y) < coordinate_tolerance;
                   });
               }) == Line::vertex_count;
    }

    [[nodiscard]] constexpr std::array<Point2D, Triangle::vertex_count> Vertices() const noexcept { return {a, b, c}; }
};

struct Edge {
    Point2D p1, p2;

    constexpr Edge(Point2D p1, Point2D p2) noexcept : p1(p1), p2(p2) {
        if (p1.x > p2.x || (p1.x == p2.x && p1.y > p2.y)) {
            std::swap(this->p1, this->p2);
        }
    }

    [[nodiscard]] constexpr bool operator<(const Edge &other) const noexcept {
        return std::tie(p1.x, p1.y, p2.x, p2.y) < std::tie(other.p1.x, other.p1.y, other.p2.x, other.p2.y);
    }

    [[nodiscard]] constexpr bool operator==(const Edge &) const noexcept = default;
};

namespace detail {

inline void Toggle(std::set<Edge> &boundary, const Edge &edge) {
    if (!boundary.erase(edge)) {
        boundary.insert(edge);
    }
}

inline void InsertPoint(std::vector<DelaunayTriangle> &triangles, Point2D point) {
    std::map<Edge, Point2D> hull;
    std::set<Edge> boundary;
    std::erase_if(triangles, [&](const DelaunayTriangle &triangle) {
        const bool remove = triangle.ContainsPoint(point);
        const auto visit = [&](Edge edge, Point2D opposite) {
            if (!hull.erase(edge)) {
                hull.emplace(edge, opposite);
            }
            if (remove) {
                Toggle(boundary, edge);
            }
        };
        visit({triangle.a, triangle.b}, triangle.c);
        visit({triangle.b, triangle.c}, triangle.a);
        visit({triangle.c, triangle.a}, triangle.b);
        return remove;
    });

    std::ranges::for_each(hull, [&](const auto &entry) {
        const auto &[edge, opposite] = entry;
        const auto side = Orientation(edge.p1, edge.p2, point);
        if (side != 0 && (side > 0) != (Orientation(edge.p1, edge.p2, opposite) > 0)) {
            Toggle(boundary, edge);
        }
    });
    std::ranges::for_each(boundary, [&](const Edge &edge) {
        if (Orientation(edge.p1, edge.p2, point) != 0) {
            triangles.emplace_back(edge.p1, edge.p2, point);
        }
    });
}

}  // namespace detail

[[nodiscard]] inline std::expected<std::vector<DelaunayTriangle>, std::string_view>
DelaunayTriangulation(std::span<const Point2D> points) noexcept try {
    if (points.size() < Triangle::vertex_count) {
        return std::unexpected("At least three points are required for triangulation.");
    }
    if (!std::ranges::all_of(points, [](Point2D p) { return std::isfinite(p.x) && std::isfinite(p.y); })) {
        return std::unexpected("Coordinates must be finite.");
    }

    std::vector<Point2D> vertices(points.begin(), points.end());
    std::ranges::sort(vertices);
    vertices.erase(std::ranges::unique(vertices).begin(), vertices.end());
    if (vertices.size() < Triangle::vertex_count) {
        return std::unexpected("At least three distinct points are required for triangulation.");
    }
    constexpr size_t third_vertex_index = Triangle::vertex_count - 1;
    const auto third = std::ranges::find_if(vertices | std::views::drop(third_vertex_index), [&](Point2D point) {
        return detail::Orientation(vertices[0], vertices[1], point) != 0;
    });
    if (third == vertices.end()) {
        return std::unexpected("The points are collinear.");
    }
    std::ranges::iter_swap(vertices.begin() + third_vertex_index, third);
    std::vector<DelaunayTriangle> triangles{{vertices[0], vertices[1], vertices[third_vertex_index]}};
    std::ranges::for_each(vertices | std::views::drop(Triangle::vertex_count),
                          [&](Point2D point) { detail::InsertPoint(triangles, point); });
    return triangles;
} catch (const std::bad_alloc &) {
    return std::unexpected("Not enough memory for triangulation.");
} catch (const std::length_error &) {
    return std::unexpected("Triangulation is too large.");
}

}  // namespace geometry::triangulation

template <>
struct std::formatter<geometry::triangulation::DelaunayTriangle> {
    [[nodiscard]] constexpr auto parse(std::format_parse_context &ctx) const noexcept { return ctx.begin(); }

    template <typename FormatContext>
    [[nodiscard]] auto format(const geometry::triangulation::DelaunayTriangle &t, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "DelaunayTriangle({}, {}, {})", t.a, t.b, t.c);
    }
};
