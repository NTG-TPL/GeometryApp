#include "convex_hull.hpp"
#include <algorithm>
#include <cmath>
#include <new>
#include <ranges>
#include <stdexcept>
#include <utility>

namespace geometry::convex_hull {

void StackForGrahamScan::AddVertex(const Point2D &point) {
    auto turns = s | std::views::reverse | std::views::pairwise;
    const auto left_turn = std::ranges::find_if(turns, [&](const auto &edge) {
        const auto &[top, previous] = edge;
        return CrossProduct(previous, top, point) < 0;
    });
    s.resize(Size() - std::ranges::distance(turns.begin(), left_turn));
    Push(point);
}

std::expected<std::vector<Point2D>, std::string_view> GrahamScan(std::span<Point2D> points) noexcept try {
    if (points.size() < min_polygon_vertices) {
        return std::unexpected("At least three points are required for convex hull.");
    }
    if (!std::ranges::all_of(points, [](Point2D p) { return std::isfinite(p.x) && std::isfinite(p.y); })) {
        return std::unexpected("Coordinates must be finite.");
    }

    const auto lowest = std::ranges::min_element(points, {}, [](Point2D p) { return std::pair{p.y, p.x}; });
    std::ranges::iter_swap(points.begin(), lowest);
    const auto pivot = points.front();
    std::ranges::sort(points.subspan(1), [pivot](Point2D a, Point2D b) {
        const auto cross = CrossProduct(a, pivot, b);
        return cross == 0 ? pivot.DistanceTo(a) < pivot.DistanceTo(b) : cross > 0;
    });

    StackForGrahamScan hull;
    std::ranges::for_each(points | std::views::chunk_by(std::ranges::equal_to{}),
                          [&](auto group) { hull.AddVertex(group.front()); });
    if (hull.Size() < min_polygon_vertices) {
        return std::unexpected("The points do not form a polygon.");
    }
    return std::move(hull).Extract();
} catch (const std::bad_alloc &) {
    return std::unexpected("Not enough memory for convex hull.");
} catch (const std::length_error &) {
    return std::unexpected("Convex hull is too large.");
}

}  // namespace geometry::convex_hull
