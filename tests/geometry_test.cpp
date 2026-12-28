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
    constexpr Point2D point{3, 4};
    static_assert(point.Dot(point) == 25);
    static_assert(point.Cross({1, 0}) == -4);
    static_assert(noexcept(point.Normalize()));
    EXPECT_DOUBLE_EQ(point.Length(), 5);
    EXPECT_EQ(point.Normalize(), (Point2D{0.6, 0.8}));
    EXPECT_EQ(Point2D{}.Normalize(), Point2D{});
}

TEST(GeometryTest, LineTriangleAndRectangle) {
    constexpr Line line{{0, 0}, {0, 4}};
    static_assert(line.Center() == Point2D{0, 2});
    EXPECT_EQ(line.Direction(), (Point2D{0, 1}));
    constexpr Triangle triangle{{0, 0}, {3, 0}, {0, 6}};
    EXPECT_DOUBLE_EQ(triangle.Area(), 9);
    EXPECT_EQ(triangle.Center(), (Point2D{1, 2}));
    constexpr Rectangle rect{{-1, 1}, 4, 6};
    EXPECT_EQ(rect.Center(), (Point2D{1, 4}));
    EXPECT_EQ(rect.TopRight(), (Point2D{3, 7}));
}

TEST(GeometryTest, DynamicContoursCloseAtFirstPoint) {
    const RegularPolygon square{{0, 0}, 2, 4};
    const Circle circle{{1, 1}, 3};
    const Polygon polygon{{{1, 1}, {2, 2}, {3, 1}}};
    EXPECT_EQ(square.Vertices().size(), 4);
    EXPECT_EQ(circle.Vertices(8).size(), 8);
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
}

TEST(GeometryTest, FormatPoints) {
    const std::vector<Point2D> points{{1, -2}, {0.5, 3}};
    EXPECT_EQ(std::format("{}", points), "(1.00, -2.00), (0.50, 3.00)");
    EXPECT_EQ(std::format("points:{:new_line}!", points), "points:\n\t(1.00, -2.00)\n\t(0.50, 3.00)!");
    EXPECT_EQ(std::format("{:new_line}", std::vector<Point2D>{}), "");
    EXPECT_EQ(std::format("{}", std::vector<Point2D>{}), "");
    EXPECT_THROW((void)std::vformat("{:new_lines}", std::make_format_args(points)), std::format_error);
}

}  // namespace geometry
