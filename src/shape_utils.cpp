#include "shape_utils.hpp"
#include "queries.hpp"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <functional>
#include <limits>
#include <ranges>

namespace geometry::utils {
namespace {

constexpr size_t point_coordinates = 2;
constexpr size_t circle_parameters = 3;
constexpr size_t line_parameters = point_coordinates * Line::vertex_count;
constexpr size_t triangle_parameters = point_coordinates * Triangle::vertex_count;
constexpr size_t rectangle_parameters = 4;
constexpr size_t polygon_parameters = 4;
constexpr size_t max_parameters =
    std::max({circle_parameters, line_parameters, triangle_parameters, rectangle_parameters, polygon_parameters});

using Parameters = std::span<const double>;
using Maker = std::optional<Shape> (*)(Parameters);

std::optional<Parameters> RequireSize(Parameters values, size_t size) {
    return values.size() == size ? std::optional{values} : std::nullopt;
}

std::optional<double> RequirePositive(double value) { return value > 0 ? std::optional{value} : std::nullopt; }

std::optional<int> RequireIntegerAtLeast(double value, int minimum) {
    if (value >= minimum && value <= std::numeric_limits<int>::max() && std::trunc(value) == value) {
        return static_cast<int>(value);
    }
    return std::nullopt;
}

std::optional<Shape> MakeCircle(Parameters values) {
    return RequireSize(values, circle_parameters).and_then([](Parameters v) {
        return RequirePositive(v[2]).transform([v](double radius) -> Shape { return Circle{{v[0], v[1]}, radius}; });
    });
}

std::optional<Shape> MakeLine(Parameters values) {
    return RequireSize(values, line_parameters).transform([](Parameters v) -> Shape {
        return Line{{v[0], v[1]}, {v[2], v[3]}};
    });
}

std::optional<Shape> MakeTriangle(Parameters values) {
    return RequireSize(values, triangle_parameters).transform([](Parameters v) -> Shape {
        return Triangle{{v[0], v[1]}, {v[2], v[3]}, {v[4], v[5]}};
    });
}

std::optional<Shape> MakeRectangle(Parameters values) {
    return RequireSize(values, rectangle_parameters)
        .and_then([](Parameters v) { return RequirePositive(v[2]); })
        .and_then([values](double) { return RequirePositive(values[3]); })
        .transform([values](double height) -> Shape { return Rectangle{{values[0], values[1]}, values[2], height}; });
}

std::optional<Shape> MakePolygon(Parameters values) {
    return RequireSize(values, polygon_parameters)
        .and_then([](Parameters v) { return RequirePositive(v[2]); })
        .and_then([values](double) { return RequireIntegerAtLeast(values[3], min_polygon_vertices); })
        .transform([values](int sides) -> Shape { return RegularPolygon{{values[0], values[1]}, values[2], sides}; });
}

std::optional<Maker> GetMaker(std::string_view type) {
    static constexpr std::pair<std::string_view, Maker> makers[] = {{"circle", MakeCircle},
                                                                    {"line", MakeLine},
                                                                    {"triangle", MakeTriangle},
                                                                    {"rectangle", MakeRectangle},
                                                                    {"polygon", MakePolygon}};
    const auto it = std::ranges::find(makers, type, &std::pair<std::string_view, Maker>::first);
    return it == std::end(makers) ? std::nullopt : std::optional{it->second};
}

std::optional<double> ParseDouble(std::string_view token) {
    double value{};
    const auto [end, error] = std::from_chars(token.data(), token.data() + token.size(), value);
    if (error != std::errc{} || end != token.data() + token.size() || !std::isfinite(value)) {
        return std::nullopt;
    }
    return value;
}

constexpr bool IsSpace(char c) {
    constexpr std::string_view whitespace = " \t\r\n\f\v";
    return whitespace.contains(c);
}

std::optional<std::vector<double>> ParseDoubles(std::string_view input) {
    auto words = input |
                 std::views::chunk_by([](char a, char b) { return IsSpace(a) == IsSpace(b); }) |
                 std::views::filter([](auto word) { return !IsSpace(word.front()); });
    auto numbers = words |
                   std::views::take(max_parameters + 1) |
                   std::views::transform([](auto word) { return ParseDouble(std::string_view{word}); });
    using Values = std::optional<std::vector<double>>;
    return std::ranges::fold_left(numbers, Values{std::in_place}, [](Values values, auto number) -> Values {
        if (!values || !number || values->size() == max_parameters) {
            return std::nullopt;
        }
        values->push_back(*number);
        return values;
    });
}

std::optional<Shape> ParseSingleShape(std::string_view token) {
    const auto start = std::ranges::find_if_not(token, IsSpace);
    const auto end = std::ranges::find_if(start, token.end(), IsSpace);
    return GetMaker(std::string_view{start, end}).and_then([&](Maker maker) {
        return ParseDoubles(std::string_view{end, token.end()}).and_then(maker);
    });
}

}  // namespace

std::vector<Shape> ParseShapes(std::string_view input) {
    constexpr char shape_separator = ';';
    std::vector<Shape> shapes;
    std::ranges::for_each(input | std::views::split(shape_separator), [&](auto part) {
        if (auto shape = ParseSingleShape(std::string_view{part})) {
            shapes.push_back(std::move(*shape));
        }
    });
    return shapes;
}

std::vector<std::pair<Shape, Shape>> FindAllCollisions(std::span<const Shape> shapes) {
    std::vector<std::pair<Shape, Shape>> collisions;
    ForEachCollision(shapes, [&](const Shape &first, const Shape &second) { collisions.emplace_back(first, second); });
    return collisions;
}

std::optional<size_t> FindHighestShape(std::span<const Shape> shapes) {
    auto valid = shapes | std::views::filter(std::not_fn(queries::IsEmpty));
    const auto highest = std::ranges::max_element(valid, {}, queries::GetHeight).base();
    if (highest == shapes.end()) {
        return std::nullopt;
    }
    return static_cast<size_t>(highest - shapes.begin());
}

}  // namespace geometry::utils
