#include "triangulation.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace geometry::triangulation {

static_assert(noexcept(DelaunayTriangulation({})));

TEST(TriangulationTest, SquareWithDuplicateAndInteriorPoint) {
    constexpr double radius_tolerance = 1e-10;
    constexpr Point2D points[] = {{0, 0}, {4, 0}, {4, 4}, {0, 4}, {2, 2}, {0, 0}};
    const auto result = DelaunayTriangulation(points);
    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(result->size(), 4);
    double area = 0;
    std::ranges::for_each(*result, [&](const DelaunayTriangle &triangle) {
        const auto &[a, b, c] = triangle;
        area += Triangle{a, b, c}.Area();
        EXPECT_TRUE(std::ranges::all_of(points, [&](Point2D point) {
            return point.DistanceTo(triangle.Circumcenter()) >= triangle.Circumradius() - radius_tolerance;
        }));
    });
    EXPECT_DOUBLE_EQ(area, 16);
}

TEST(TriangulationTest, ThreePointsAcrossScales) {
    std::ranges::for_each(std::array{1.0, 1e-7}, [](double scale) {
        SCOPED_TRACE(scale);
        const Point2D points[] = {{0, 0}, {3 * scale, 0}, {0, 4 * scale}};
        const auto result = DelaunayTriangulation(points);
        ASSERT_TRUE(result);
        ASSERT_EQ(result->size(), 1u);
        EXPECT_DOUBLE_EQ(result->front().Circumradius(), 2.5 * scale);
    });
}

TEST(TriangulationTest, InvalidInputReturnsError) {
    constexpr Point2D line[] = {{1, 1}, {2, 2}, {3, 3}};
    constexpr Point2D invalid[] = {{1, 0}, {0, 1}, {0, std::numeric_limits<double>::infinity()}};
    EXPECT_FALSE(DelaunayTriangulation({}));
    EXPECT_FALSE(DelaunayTriangulation(line));
    EXPECT_FALSE(DelaunayTriangulation(invalid));
}

TEST(TriangulationTest, ThinTrianglesAreNotDiscarded) {
    std::ranges::for_each(std::array{0.001, 1e-8, 1e-14}, [](double height) {
        const Point2D points[] = {{0, 0}, {1, 0}, {0.5, height}};
        const auto triangles = DelaunayTriangulation(points);
        ASSERT_TRUE(triangles);
        ASSERT_EQ(triangles->size(), 1u);
        EXPECT_TRUE(triangles->front().ContainsPoint({0.5, 0}));
    });
}

TEST(TriangulationTest, CollinearPrefixAndSharedEdges) {
    constexpr Point2D points[] = {{0, 0}, {0, 1}, {0, 2}, {2, 0}, {2, 2}};
    const auto triangles = DelaunayTriangulation(points);
    ASSERT_TRUE(triangles);
    ASSERT_EQ(triangles->size(), 3u);
    EXPECT_TRUE(std::ranges::all_of(*triangles, [&](const auto &triangle) {
        return std::ranges::any_of(*triangles, [&](const auto &other) { return triangle.SharesEdge(other); });
    }));
}

TEST(TriangulationTest, CocircularPointsCoverEntirePolygon) {
    const Point2D points[] = {{5, 0}, {3, 4}, {-3, 4}, {-5, 0}, {-3, -4}, {3, -4}};
    const auto triangles = DelaunayTriangulation(points);
    ASSERT_TRUE(triangles);
    ASSERT_EQ(triangles->size(), std::size(points) - 2);
    double area = 0;
    std::ranges::for_each(*triangles, [&](const auto &t) {
        EXPECT_DOUBLE_EQ(t.Circumradius(), 5);
        area += Triangle{t.a, t.b, t.c}.Area();
    });
    EXPECT_DOUBLE_EQ(area, 64);
}

TEST(TriangulationTest, VerticesPreserveOrder) {
    constexpr DelaunayTriangle triangle{{0, 0}, {3, 0}, {0, 4}};
    static_assert(noexcept(triangle.Vertices()));
    static_assert(triangle.Circumcenter() == Point2D{1.5, 2});
    EXPECT_EQ(triangle.Vertices(), (std::array{triangle.a, triangle.b, triangle.c}));
}

TEST(TriangulationTest, FormatTriangle) {
    constexpr DelaunayTriangle triangle{{0, 0}, {3, 0}, {0, 4}};
    EXPECT_EQ(std::format("{}", triangle), "DelaunayTriangle((0.00, 0.00), (3.00, 0.00), (0.00, 4.00))");
}

}  // namespace geometry::triangulation
