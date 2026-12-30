#include "convex_hull.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace geometry::convex_hull {

static_assert(noexcept(GrahamScan({})));

TEST(ConvexHullTest, UnsortedPointsWithDuplicatesAndCollinearEdges) {
    std::vector<Point2D> points{{1, 1}, {2, 0}, {0, 0}, {0, 2}, {2, 2}, {0, 0}, {1, 0}, {2, 2}};
    const auto hull = GrahamScan(points);
    ASSERT_TRUE(hull.has_value());
    EXPECT_EQ(*hull, (std::vector<Point2D>{{0, 0}, {2, 0}, {2, 2}, {0, 2}}));
}

TEST(ConvexHullTest, InvalidInputReturnsError) {
    std::array points{Point2D{0, 0}, Point2D{1, 1}, Point2D{2, 2}};
    EXPECT_FALSE(GrahamScan({}));
    EXPECT_FALSE(GrahamScan(std::span{points}.first(2)));
    EXPECT_FALSE(GrahamScan(points));
    points[0].x = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(GrahamScan(points));
}

TEST(ConvexHullTest, ExtremeScalesAndRepeatedPoints) {
    std::ranges::for_each(std::array{1e-200, 1e200}, [](double scale) {
        std::vector<Point2D> points(100, Point2D{});
        points.emplace_back(0, scale);
        points.emplace_back(scale, 0);
        const auto hull = GrahamScan(points);
        ASSERT_TRUE(hull);
        EXPECT_EQ(*hull, (std::vector<Point2D>{{0, 0}, {scale, 0}, {0, scale}}));
    });
}

}  // namespace geometry::convex_hull
