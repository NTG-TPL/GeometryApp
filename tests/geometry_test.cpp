#include "geometry.hpp"
#include <gtest/gtest.h>

namespace geometry {

static_assert([] {
    Lines2DDyn lines;
    lines.Reserve(2);
    lines.PushBack(Point2D{1, 2});
    lines.PushBack(3, 4);
    return lines.Front() == Point2D{1, 2} && lines.x.back() == 3 && lines.y.back() == 4;
}());

TEST(GeometryTest, PointOperations) {
    constexpr Point2D a{1, 2}, b{3, 4};
    static_assert(a + b == Point2D{4, 6});
    static_assert(b - a == Point2D{2, 2});
    static_assert(a * 2 == Point2D{2, 4});
    static_assert(b / 2 == Point2D{1.5, 2});
    constexpr Point2D point{3, 4};
    static_assert(point.Dot(point) == 25);
    static_assert(point.Cross({1, 0}) == -4);
    static_assert(noexcept(point.Normalize()));
    EXPECT_DOUBLE_EQ(point.Length(), 5);
    EXPECT_EQ(point.Normalize(), (Point2D{0.6, 0.8}));
    EXPECT_EQ(Point2D{}.Normalize(), Point2D{});
}

TEST(GeometryTest, LengthAcrossScales) {
    std::ranges::for_each(std::array{1e-200, 1e200}, [](double scale) {
        const Point2D point{scale, 0};
        EXPECT_DOUBLE_EQ(point.Length(), scale);
        EXPECT_DOUBLE_EQ(point.DistanceTo({}), scale);
        EXPECT_EQ(point.Normalize(), (Point2D{1, 0}));
    });
}

TEST(GeometryTest, LineOperations) {
    constexpr Line line{{0, 0}, {0, 4}};
    static_assert(line.Center() == Point2D{0, 2});
    EXPECT_EQ(line.Direction(), (Point2D{0, 1}));
    constexpr Point2D a{1, 2}, b{3, 4};
    constexpr Line diagonal{a, b};
    EXPECT_TRUE(diagonal.Contains({2, 3}));
    EXPECT_FALSE(diagonal.Contains({3, 3}));
    EXPECT_FALSE(diagonal.Contains({4, 5}));
    EXPECT_DOUBLE_EQ(diagonal.Length(), std::sqrt(8.0));
    EXPECT_EQ(diagonal.Vertices(), (std::array{a, b}));
    EXPECT_EQ(diagonal.Lines().x, (std::array{1.0, 3.0}));
    EXPECT_EQ(diagonal.Lines().y, (std::array{2.0, 4.0}));
}

TEST(GeometryTest, BoundingBoxOperations) {
    constexpr auto box = Line{{3, 4}, {1, 2}}.BoundBox();
    EXPECT_EQ(box.Width(), 2);
    EXPECT_EQ(box.Height(), 2);
    EXPECT_EQ(box.Center(), (Point2D{2, 3}));
}

TEST(GeometryTest, TriangleOperations) {
    constexpr Triangle triangle{{0, 0}, {3, 0}, {0, 6}};
    EXPECT_DOUBLE_EQ(triangle.Area(), 9);
    EXPECT_EQ(triangle.Center(), (Point2D{1, 2}));
    EXPECT_EQ(triangle.Vertices().back(), triangle.c);
    const auto lines = triangle.Lines();
    EXPECT_EQ(lines.x.front(), lines.x.back());
    EXPECT_EQ(lines.y.front(), lines.y.back());
    EXPECT_EQ(triangle.BoundBox().Center(), (Point2D{1.5, 3}));
    EXPECT_EQ(triangle.BoundBox().Width(), 3);
    EXPECT_EQ(triangle.Height(), 6);
}

TEST(GeometryTest, RectangleOperations) {
    constexpr Rectangle rect{{-1, 1}, 4, 6};
    EXPECT_EQ(rect.Center(), (Point2D{1, 4}));
    EXPECT_EQ(rect.TopRight(), (Point2D{3, 7}));
    EXPECT_EQ(rect.Vertices()[2], rect.TopRight());
    const auto lines = rect.Lines();
    EXPECT_EQ(lines.x.front(), lines.x.back());
    EXPECT_EQ(lines.y.front(), lines.y.back());
    EXPECT_EQ(rect.BoundBox().Center(), (Point2D{1, 4}));
    EXPECT_EQ(rect.BoundBox().Width(), 4);
    EXPECT_EQ(rect.Height(), 7);
}

TEST(GeometryTest, CircleOperations) {
    const Circle circle{{1, 2}, 3};
    const auto vertices = circle.Vertices(4);
    ASSERT_EQ(vertices.size(), 4u);
    EXPECT_EQ(vertices.front(), (Point2D{4, 2}));
    EXPECT_DOUBLE_EQ(vertices[1].y, 5);
    EXPECT_EQ(circle.BoundBox().min_y, -1);
    EXPECT_EQ(circle.BoundBox().max_x, 4);
}

TEST(GeometryTest, DynamicContoursCloseAtFirstPoint) {
    const RegularPolygon square{{0, 0}, 2, 4};
    const Circle circle{{1, 1}, 3};
    const Polygon polygon{{{1, 1}, {2, 2}, {3, 1}}};
    EXPECT_EQ(square.Vertices().size(), 4);
    EXPECT_EQ(polygon.Center(), (Point2D{2, 1.5}));
    const std::array contours{square.Lines(), circle.Lines(8), polygon.Lines()};
    std::ranges::for_each(contours, [](const auto &lines) {
        ASSERT_FALSE(lines.x.empty());
        ASSERT_EQ(lines.x.size(), lines.y.size());
        EXPECT_EQ(lines.Front(), (Point2D{lines.x.back(), lines.y.back()}));
    });
}

TEST(GeometryTest, EmptyContours) {
    const Polygon polygon{{}};
    EXPECT_TRUE(polygon.Lines().x.empty());
    EXPECT_EQ(polygon.BoundBox().Width(), 0);
    const Circle circle{{0, 0}, 1};
    EXPECT_TRUE(circle.Lines(0).x.empty());
    Lines2DDyn empty;
    empty.Close();
    EXPECT_TRUE(empty.x.empty() && empty.y.empty());
}

TEST(GeometryTest, FormatPoints) {
    const std::vector<Point2D> points{{1, -2}, {0.5, 3}};
    EXPECT_EQ(std::format("{}", points), "(1.00, -2.00), (0.50, 3.00)");
    EXPECT_EQ(std::format("points:{:new_line}!", points), "points:\n\t(1.00, -2.00)\n\t(0.50, 3.00)!");
    EXPECT_EQ(std::format("{:new_line}", std::vector<Point2D>{}), "");
    EXPECT_EQ(std::format("{}", std::vector<Point2D>{}), "");
    EXPECT_THROW((void)std::vformat("{:new_lines}", std::make_format_args(points)), std::format_error);
}

TEST(GeometryTest, LexicographicOrder) {
    std::array points{Point2D{1, 0}, Point2D{0, 3}, Point2D{0, -1}, Point2D{1, 0}};
    std::ranges::sort(points);
    EXPECT_EQ(points, (std::array{Point2D{0, -1}, Point2D{0, 3}, Point2D{1, 0}, Point2D{1, 0}}));
}

TEST(GeometryTest, RegularPolygonBoundsMatchVertices) {
    constexpr int max_test_sides = 31;
    constexpr double bounds_tolerance = 1e-12;
    std::ranges::for_each(std::views::iota(min_polygon_vertices, max_test_sides + 1), [](int sides) {
        const RegularPolygon polygon{{-2, 4}, 10, sides};
        const auto vertices = polygon.Vertices();
        const auto bounds = polygon.BoundBox();
        const auto [left, right] = std::ranges::minmax_element(vertices, {}, &Point2D::x);
        const auto [bottom, top] = std::ranges::minmax_element(vertices, {}, &Point2D::y);
        EXPECT_NEAR(bounds.min_x, left->x, bounds_tolerance);
        EXPECT_NEAR(bounds.max_x, right->x, bounds_tolerance);
        EXPECT_NEAR(bounds.min_y, bottom->y, bounds_tolerance);
        EXPECT_NEAR(bounds.max_y, top->y, bounds_tolerance);
        EXPECT_NEAR(polygon.Height(), top->y, bounds_tolerance);
    });
}

TEST(GeometryTest, ShapeFormatters) {
    EXPECT_EQ(std::format("{}", Line{{0, 1}, {2, 3}}), "Line((0.00, 1.00), (2.00, 3.00))");
    EXPECT_EQ(std::format("{}", Circle{{1, 2}, 3}), "Circle(center=(1.00, 2.00), r=3.00)");
    EXPECT_EQ(std::format("{}", Rectangle{{1, 2}, 3, 4}), "Rectangle(bottom_left=(1.00, 2.00), w=3.00, h=4.00)");
    EXPECT_EQ(std::format("{}", RegularPolygon{{1, 2}, 3, 5}), "RegularPolygon(center=(1.00, 2.00), r=3.00, sides=5)");
    EXPECT_EQ(std::format("{}", Triangle{{0, 0}, {1, 0}, {0, 1}}),
              "Triangle((0.00, 0.00), (1.00, 0.00), (0.00, 1.00))");
    EXPECT_EQ(std::format("{}", Polygon{{{0, 0}, {1, 0}, {0, 1}}}),
              "Polygon[3 points]: [(0.00, 0.00) (1.00, 0.00) (0.00, 1.00) ]");
}

TEST(GeometryTest, MovedPolygonBoundsFollowVertices) {
    Polygon source{{{1, 1}, {5, 1}, {1, 7}}};
    const Polygon target = std::move(source);
    EXPECT_EQ(target.Vertices().size(), 3u);
    EXPECT_EQ(target.Height(), 7);
    EXPECT_EQ(target.Center(), (Point2D{3, 4}));
    ASSERT_TRUE(source.Vertices().empty());
    EXPECT_EQ(source.BoundBox().Width(), 0);
    EXPECT_EQ(source.Height(), 0);
    EXPECT_EQ(source.Center(), Point2D{});
}

}  // namespace geometry
