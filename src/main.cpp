#include "convex_hull.hpp"
#include "geometry.hpp"
#include "intersections.hpp"
#include "queries.hpp"
#include "shape_utils.hpp"
#include "triangulation.hpp"
#include "visualization.hpp"

#include <algorithm>
#include <cstdlib>
#include <print>
#include <ranges>
#include <string>
#include <string_view>

using namespace geometry;

namespace rng = std::ranges;
namespace views = std::ranges::views;

namespace {

std::string Describe(const Shape &shape) {
    return std::visit([](const auto &figure) { return std::format("{}", figure); }, shape);
}

bool SupportsIntersection(const Shape &shape) {
    return std::holds_alternative<Line>(shape) || std::holds_alternative<Circle>(shape);
}

void PrintAllIntersections(const Shape &shape, std::span<const Shape> others) {
    std::println("\n=== Intersections ===");
    if (!SupportsIntersection(shape)) {
        return;
    }
    const auto first = Describe(shape);
    rng::for_each(others | views::filter(SupportsIntersection), [&](const Shape &other) {
        const auto second = Describe(other);
        auto message =
            intersections::GetIntersectPoint(shape, other)
                .transform([&](Point2D point) {
                    return std::format("Intersection at {} between {} and {}", point, first, second);
                })
                .or_else([&] { return std::optional{std::format("{} and {} do not intersect", first, second)}; });
        std::println("{}", *message);
    });
}

void PrintDistancesFromPointToShapes(Point2D point, std::span<const Shape> shapes) {
    std::println("\n=== Distance from Point Test ===");
    constexpr size_t distance_sample_count = 5;
    rng::for_each(shapes | views::take(distance_sample_count), [&](const Shape &shape) {
        std::println("Distance from {} to {}: {}", point, Describe(shape),
                     Fixed{queries::DistanceToPoint(shape, point)});
    });
}

void PerformShapeAnalysis(std::span<const Shape> shapes) {
    std::println("\n=== Shape Analysis ===");
    utils::ForEachCollision(shapes, [](const Shape &first, const Shape &second) {
        std::println("Bounding boxes overlap for {} and {}", Describe(first), Describe(second));
    });
    if (const auto highest = utils::FindHighestShape(shapes)) {
        std::println("Highest shape #{}: {}", *highest, Describe(shapes[*highest]));
    }

    if (shapes.size() >= 2) {
        if (const auto distance = queries::DistanceBetweenShapes(shapes[0], shapes[1])) {
            std::println("Distance between shapes #0 and #1: {}", Fixed{*distance});
        }
    }
}

void PerformExtraShapeAnalysis(std::span<const Shape> shapes) {
    std::println("\n=== Shape Extra Analysis ===");
    if (shapes.empty()) {
        return;
    }
    static constexpr double height_threshold = 50.0;
    constexpr size_t max_high_shapes = 3;
    auto above =
        shapes | views::filter([](const Shape &shape) { return queries::GetHeight(shape) > height_threshold; });
    rng::for_each(above | views::take(max_high_shapes),
                  [](const Shape &shape) { std::println("Shape above {}: {}", height_threshold, Describe(shape)); });
    const auto [lowest, highest] = rng::minmax_element(shapes, {}, queries::GetHeight);
    std::println("Minimum height: {} for {}", Fixed{queries::GetHeight(*lowest)}, Describe(*lowest));
    std::println("Maximum height: {} for {}", Fixed{queries::GetHeight(*highest)}, Describe(*highest));
}

}  // namespace

int main() {
    constexpr Point2D reference_point{10.0, 10.0};
    constexpr std::string_view sample_shapes =
        "circle 15 18 10; line 0 10 32 17; polygon 45 14 12 5; triangle 40 30 55 42 65 25; "
        "polygon 0 0 1 2; badshape; circle 0 0 -1; circle 25 36 7; rectangle 8 40 12 8; "
        "line 15 55 35 65; circle 55 60 8; triangle 5 60 15 72 22 58";
    auto shapes = utils::ParseShapes(sample_shapes);
    std::println("Parsed {} shapes", shapes.size());
    if (shapes.empty()) {
        return EXIT_FAILURE;
    }
    rng::for_each(shapes | views::enumerate, [](const auto &entry) {
        const auto &[index, shape] = entry;
        std::println("Shape #{} has height {}", index, Fixed{queries::GetHeight(shape)});
    });

    PrintAllIntersections(shapes.front(), std::span{shapes}.subspan(1));
    PrintDistancesFromPointToShapes(reference_point, shapes);
    PerformShapeAnalysis(shapes);
    PerformExtraShapeAnalysis(shapes);
    constexpr std::string_view shapes_filename = "shapes.svg";
    constexpr std::string_view convex_hull_filename = "convex_hull.svg";
    constexpr std::string_view triangulation_filename = "triangulation.svg";
    const bool interactive = std::getenv("DISPLAY") || std::getenv("WAYLAND_DISPLAY");
    const auto output_file = [interactive](std::string_view filename) {
        return interactive ? std::string{} : std::string{filename};
    };
    visualization::Draw(shapes, output_file(shapes_filename));

    std::vector<Point2D> points;
    rng::for_each(shapes, [&](const Shape &shape) {
        std::visit([&](const auto &figure) { points.append_range(figure.Vertices()); }, shape);
    });
    auto hull = convex_hull::GrahamScan(points);
    if (!hull) {
        std::println(stderr, "{}", hull.error());
        return EXIT_FAILURE;
    }
    std::println("Convex hull:{:new_line}", *hull);
    shapes.emplace_back(Polygon{std::move(*hull)});
    visualization::Draw(shapes, output_file(convex_hull_filename));

    constexpr Point2D sample[] = {{0, 0}, {10, 0}, {5, 8}, {15, 5}, {2, 12}};
    const auto triangles = triangulation::DelaunayTriangulation(sample);
    if (!triangles) {
        std::println(stderr, "{}", triangles.error());
        return EXIT_FAILURE;
    }
    rng::for_each(*triangles, [](const auto &triangle) { std::println("{}", triangle); });
    visualization::Draw(*triangles, output_file(triangulation_filename));
}
