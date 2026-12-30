#pragma once
#include "geometry.hpp"
#include <expected>
#include <span>
#include <string_view>
#include <vector>

namespace geometry::convex_hull {

[[nodiscard]] constexpr long double CrossProduct(Point2D p1, Point2D middle, Point2D p2) noexcept {
    return detail::Orientation(middle, p1, p2);
}

class StackForGrahamScan {
public:
    constexpr void Push(const Point2D &p) { s.push_back(p); }
    constexpr void Pop() noexcept { s.pop_back(); }

    [[nodiscard]] constexpr size_t Size() const noexcept { return s.size(); }
    [[nodiscard]] constexpr Point2D Top() const noexcept { return s.back(); }
    [[nodiscard]] constexpr Point2D NextToTop() const noexcept { return *std::prev(s.end(), 2); }

    void AddVertex(const Point2D &point);
    [[nodiscard]] constexpr std::vector<Point2D> Extract() && noexcept { return std::move(s); }

private:
    std::vector<Point2D> s;
};

[[nodiscard]] std::expected<std::vector<Point2D>, std::string_view> GrahamScan(std::span<Point2D> points) noexcept;

}  // namespace geometry::convex_hull
