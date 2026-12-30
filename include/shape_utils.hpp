#pragma once
#include "geometry.hpp"
#include "queries.hpp"
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace geometry::utils {

[[nodiscard]] std::vector<Shape> ParseShapes(std::string_view input);

template <typename Callback>
void ForEachCollision(std::span<const Shape> shapes, Callback callback) {
    std::ranges::for_each(shapes | std::views::enumerate, [&](const auto &entry) {
        const auto &[index, first] = entry;
        const auto overlaps = [&](const Shape &second) { return queries::BoundingBoxesOverlap(first, second); };
        std::ranges::for_each(shapes.subspan(index + 1) | std::views::filter(overlaps),
                              [&](const Shape &second) { callback(first, second); });
    });
}

[[nodiscard]] std::vector<std::pair<Shape, Shape>> FindAllCollisions(std::span<const Shape> shapes);

[[nodiscard]] std::optional<size_t> FindHighestShape(std::span<const Shape> shapes);

}  // namespace geometry::utils