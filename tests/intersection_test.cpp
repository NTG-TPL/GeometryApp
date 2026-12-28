#include "intersections.hpp"
#include <cmath>
#include <gtest/gtest.h>

namespace geometry::intersections {

TEST(IntersectionsTest, Segments) {
    const Line horizontal{{0, 0}, {4, 0}};
    EXPECT_EQ(GetIntersectPoint(horizontal, Line{{2, 0}, {6, 0}}), horizontal.end);
    EXPECT_EQ(GetIntersectPoint(horizontal, Line{{2, -1}, {2, 1}}), (Point2D{2, 0}));
    EXPECT_EQ(GetIntersectPoint(horizontal, Line{{4, 0}, {5, 0}}), (Point2D{4, 0}));
    EXPECT_EQ(GetIntersectPoint(horizontal, Line{{2, 0}, {2, 0}}), (Point2D{2, 0}));
    EXPECT_FALSE(GetIntersectPoint(horizontal, Line{{5, -1}, {5, 1}}));
    EXPECT_FALSE(GetIntersectPoint(horizontal, Line{{0, 1}, {4, 1}}));
    EXPECT_FALSE(GetIntersectPoint(horizontal, Line{{5, 0}, {6, 0}}));
}

TEST(IntersectionsTest, SegmentEndpointTolerance) {
    const Line segment{{0, 0}, {1, 0}};
    const double near_end = std::nextafter(1.0, 2.0);
    const double near_start = 1.0 - near_end;
    EXPECT_EQ(GetIntersectPoint(segment, Line{{near_end, -1}, {near_end, 1}}), segment.end);
    EXPECT_EQ(GetIntersectPoint(segment, Line{{near_start, -1}, {near_start, 1}}), segment.start);
    EXPECT_FALSE(GetIntersectPoint(segment, Line{{1.000001, -1}, {1.000001, 1}}));
}

TEST(IntersectionsTest, SegmentCircleInBothOrders) {
    const Circle circle{{0, 0}, 2};
    const Line line{{-3, 0}, {3, 0}};
    EXPECT_EQ(GetIntersectPoint(line, circle), (Point2D{-2, 0}));
    EXPECT_EQ(GetIntersectPoint(circle, line), GetIntersectPoint(line, circle));
    EXPECT_EQ(GetIntersectPoint(Line{{0, 0}, {3, 0}}, circle), (Point2D{2, 0}));
    EXPECT_EQ(GetIntersectPoint(Line{{-1, 2}, {1, 2}}, circle), (Point2D{0, 2}));
    EXPECT_EQ(GetIntersectPoint(Line{{2, 0}, {2, 0}}, circle), (Point2D{2, 0}));
    EXPECT_FALSE(GetIntersectPoint(Line{{-1, 0}, {1, 0}}, circle));
    EXPECT_FALSE(GetIntersectPoint(Line{{0, 3}, {3, 3}}, circle));
}

TEST(IntersectionsTest, Circles) {
    const Circle circle{{0, 0}, 5};
    EXPECT_EQ(GetIntersectPoint(circle, Circle{{6, 0}, 5}), (Point2D{3, 4}));
    EXPECT_EQ(GetIntersectPoint(circle, Circle{{7, 0}, 2}), (Point2D{5, 0}));
    EXPECT_EQ(GetIntersectPoint(circle, Circle{{3, 0}, 2}), (Point2D{5, 0}));
    EXPECT_FALSE(GetIntersectPoint(circle, circle));
    EXPECT_FALSE(GetIntersectPoint(circle, Circle{{1, 0}, 1}));
    EXPECT_FALSE(GetIntersectPoint(circle, Circle{{7, 0}, 1}));
}

TEST(IntersectionsTest, UnsupportedPairsThrow) {
    const std::array<Shape, 6> shapes{Line{{0, 0}, {1, 1}},         Circle{{0, 0}, 1},
                                      Rectangle{{0, 0}, 1, 1},      Triangle{{0, 0}, {1, 0}, {0, 1}},
                                      RegularPolygon{{0, 0}, 1, 3}, Polygon{{{0, 0}, {1, 0}, {0, 1}}}};
    const auto pairs = std::views::cartesian_product(shapes | std::views::drop(2), shapes);
    std::ranges::for_each(pairs, [](const auto &pair) {
        const auto &[first, second] = pair;
        EXPECT_THROW((void)GetIntersectPoint(first, second), std::logic_error);
        EXPECT_THROW((void)GetIntersectPoint(second, first), std::logic_error);
    });
}

}  // namespace geometry::intersections
