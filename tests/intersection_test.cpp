#include "intersections.hpp"
#include <cmath>
#include <gtest/gtest.h>
#include <variant>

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
    constexpr Point2D expected{-2, 0};
    EXPECT_EQ(GetIntersectPoint(line, circle), expected);
    EXPECT_EQ(GetIntersectPoint(circle, line), expected);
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
    const std::array<Shape, std::variant_size_v<Shape>> shapes{
        Line{{0, 0}, {1, 1}},         Circle{{0, 0}, 1},
        Rectangle{{0, 0}, 1, 1},      Triangle{{0, 0}, {1, 0}, {0, 1}},
        RegularPolygon{{0, 0}, 1, 3}, Polygon{{{0, 0}, {1, 0}, {0, 1}}}};
    const auto supported = [](const Shape &shape) {
        return std::holds_alternative<Line>(shape) || std::holds_alternative<Circle>(shape);
    };
    std::ranges::for_each(std::views::cartesian_product(shapes, shapes), [&](const auto &pair) {
        const auto &[first, second] = pair;
        if (supported(first) && supported(second)) {
            return;
        }
        EXPECT_THROW((void)GetIntersectPoint(first, second), std::logic_error)
            << first.index() << ", " << second.index();
    });
}

TEST(IntersectionsTest, NearlyConcentricCircles) {
    constexpr double center_offset = 1e-16;
    constexpr double radius_tolerance = 1e-14;
    const Circle unit{{0, 0}, 1};
    const Circle outer{{center_offset, 0}, 1.000000000000001};
    EXPECT_FALSE(GetIntersectPoint(unit, outer));
    EXPECT_FALSE(GetIntersectPoint(outer, unit));
    const Circle shifted{{center_offset, 0}, 1};
    const auto hit = GetIntersectPoint(unit, shifted);
    ASSERT_TRUE(hit);
    EXPECT_NEAR(hit->DistanceTo(unit.Center()), 1, radius_tolerance);
    EXPECT_NEAR(hit->DistanceTo(shifted.Center()), 1, radius_tolerance);
}

TEST(IntersectionsTest, ExtendedModeCoversEveryShapePair) {
    const std::array<Shape, std::variant_size_v<Shape>> shapes{
        Line{{0, 0}, {1, 0}},          Circle{{1, 0}, 1},
        Rectangle{{0, 0}, 2, 1},       Triangle{{0, 0}, {2, 0}, {0, 2}},
        RegularPolygon{{-1, 0}, 1, 4}, Polygon{{{0, 0}, {0, -1}, {-1, -1}}}};
    auto others = shapes;
    others[1] = Circle{{0, 1}, 1};
    std::ranges::for_each(std::views::cartesian_product(shapes, others), [](const auto &pair) {
        const auto &[first, second] = pair;
        EXPECT_TRUE(GetIntersectPoint(first, second, IntersectionMode::Extended))
            << first.index() << ", " << second.index();
    });
}

TEST(IntersectionsTest, ExtendedModeTestsBoundariesIncludingClosingEdge) {
    const Shape square = Polygon{{{0, 0}, {4, 0}, {4, 4}, {0, 4}}};
    const auto mode = IntersectionMode::Extended;
    EXPECT_EQ(GetIntersectPoint(square, Line{{-1, 2}, {1, 2}}, mode), (Point2D{0, 2}));
    EXPECT_EQ(GetIntersectPoint(Circle{{-1, 2}, 1}, square, mode), (Point2D{0, 2}));
    EXPECT_FALSE(GetIntersectPoint(square, Circle{{2, 2}, 1}, mode));
    EXPECT_FALSE(GetIntersectPoint(square, Rectangle{{5, 5}, 1, 1}, mode));
    EXPECT_FALSE(GetIntersectPoint(square, Polygon{{}}, mode));
}

TEST(IntersectionsTest, DecimalTangencies) {
    const auto check = [](Circle first, Circle second, Point2D expected) {
        constexpr double coordinate_tolerance = 1e-14;
        const auto hit = GetIntersectPoint(first, second);
        ASSERT_TRUE(hit);
        EXPECT_NEAR(hit->x, expected.x, coordinate_tolerance);
        EXPECT_NEAR(hit->y, expected.y, coordinate_tolerance);
    };
    const Circle outer{{0, 0}, 0.4};
    const Circle inner{{0.3, 0}, 0.1};
    check(outer, inner, {0.4, 0});
    check(inner, outer, {0.4, 0});
    check({{0, 0}, 0.1}, {{0.3, 0}, 0.2}, {0.1, 0});
    EXPECT_FALSE(GetIntersectPoint(outer, Circle{{0.299999, 0}, 0.1}));
}

TEST(IntersectionsTest, LongSegmentsRespectBothEndpoints) {
    const Point2D origin{};
    const Point2D far{1e16, 0};
    const Circle behind{{-10, 0}, 1};
    EXPECT_FALSE(GetIntersectPoint(Line{origin, far}, behind));
    EXPECT_FALSE(GetIntersectPoint(Line{far, origin}, behind));
    EXPECT_EQ(GetIntersectPoint(Line{origin, far}, Circle{{10, 0}, 1}), (Point2D{9, 0}));
    EXPECT_EQ(GetIntersectPoint(Line{far, origin}, Circle{{10, 0}, 1}), (Point2D{11, 0}));
}

TEST(IntersectionsTest, NearlyCollinearSegmentsShareEndpoint) {
    constexpr Point2D shared{0.5, 1.5};
    constexpr Line first{{0, 0}, shared};
    constexpr Line second{{0.4, 1.2}, shared};
    EXPECT_EQ(GetIntersectPoint(first, second), shared);
    EXPECT_EQ(GetIntersectPoint(second, first), shared);
    EXPECT_EQ(GetIntersectPoint(first, Line{shared, second.start}), shared);
}

TEST(IntersectionsTest, NearlyCollinearSegmentsCrossOrMiss) {
    constexpr Line diagonal{{0, 0}, {1, 1}};
    constexpr double offset = 0x1p-48;
    constexpr Line crossing{{0, offset}, {1, 1 - offset}};
    constexpr Line separate{{0, offset}, {1, 1 + 2 * offset}};
    EXPECT_EQ(GetIntersectPoint(diagonal, crossing), (Point2D{0.5, 0.5}));
    EXPECT_FALSE(GetIntersectPoint(diagonal, separate));
    EXPECT_FALSE(GetIntersectPoint(separate, diagonal));
}

TEST(IntersectionsTest, SegmentIntersectionAcrossScales) {
    std::ranges::for_each(std::array{1e-200, 1e200}, [](double scale) {
        SCOPED_TRACE(scale);
        const Line horizontal{{0, 0}, {scale, 0}};
        const Line vertical{{scale / 2, -scale}, {scale / 2, scale}};
        const Point2D expected{scale / 2, 0};
        EXPECT_EQ(GetIntersectPoint(horizontal, vertical), expected);
        EXPECT_EQ(GetIntersectPoint(vertical, horizontal), expected);
    });
}

TEST(IntersectionsTest, AlmostParallelSegments) {
    const Line a{{0, 0}, {2, 2e-12}};
    const Line b{{0, 2e-12}, {2, 0}};
    EXPECT_EQ(GetIntersectPoint(a, b), (Point2D{1, 1e-12}));
}

}  // namespace geometry::intersections
