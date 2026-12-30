#include "queries.hpp"
#include <gtest/gtest.h>
#include <variant>

namespace geometry::queries {

TEST(QueriesTest, PointDistances) {
    EXPECT_DOUBLE_EQ(DistanceToPoint(Line{{0, 0}, {2, 0}}, {1, 3}), 3);
    EXPECT_DOUBLE_EQ(DistanceToPoint(Line{{0, 0}, {0, 0}}, {3, 4}), 5);
    EXPECT_DOUBLE_EQ(DistanceToPoint(Circle{{0, 0}, 2}, {1, 0}), 0);
    EXPECT_DOUBLE_EQ(DistanceToPoint(Rectangle{{0, 0}, 2, 2}, {1, 5}), 3);
    EXPECT_DOUBLE_EQ(DistanceToPoint(Triangle{{0, 0}, {2, 0}, {0, 2}}, {1, -2}), 2);
}

TEST(QueriesTest, BoundingBoxesIncludeTouchingEdges) {
    const Shape shape = Rectangle{{-2, 1}, 3, 4};
    const auto box = GetBoundBox(shape);
    EXPECT_EQ(box.Width(), 3);
    EXPECT_EQ(box.Height(), 4);
    EXPECT_EQ(GetHeight(shape), 5);
    EXPECT_TRUE(BoundingBoxesOverlap(shape, Circle{{2, 2}, 1}));
    EXPECT_FALSE(BoundingBoxesOverlap(shape, Circle{{3, 2}, 1}));
}

TEST(QueriesTest, ShapeDistances) {
    const Line line{{-2, 0}, {2, 0}};
    const Circle circle{{0, 0}, 2};
    EXPECT_EQ(DistanceBetweenShapes(line, Line{{0, -1}, {0, 1}}), 0.0);
    EXPECT_EQ(DistanceBetweenShapes(line, Line{{-1, 3}, {1, 3}}), 3.0);
    EXPECT_EQ(DistanceBetweenShapes(circle, Circle{{3, 4}, 1}), 2.0);
}

TEST(QueriesTest, PolygonDistanceIncludesClosingEdgeAndInterior) {
    const Shape square = Polygon{{{0, 100}, {10, 100}, {10, 110}, {0, 110}}};
    EXPECT_DOUBLE_EQ(DistanceToPoint(square, {5, 100}), 0);
    EXPECT_DOUBLE_EQ(DistanceToPoint(square, {5, 99}), 1);
    EXPECT_DOUBLE_EQ(DistanceToPoint(square, {-3, 105}), 3);
    EXPECT_DOUBLE_EQ(DistanceToPoint(square, {5, 105}), 0);
}

TEST(QueriesTest, PointInShapeIncludesBoundary) {
    const std::array<Shape, std::variant_size_v<Shape>> shapes{
        Line{{-1, 0}, {1, 0}},        Circle{{0, 0}, 1},
        Rectangle{{0, 0}, 1, 1},      Triangle{{0, 0}, {1, 0}, {0, 1}},
        RegularPolygon{{0, 0}, 1, 5}, Polygon{{{0, 0}, {1, 0}, {0, 1}}}};
    std::ranges::for_each(shapes, [](const Shape &shape) {
        EXPECT_TRUE(std::visit(PointInShapeVisitor{{0, 0}}, shape));
        EXPECT_FALSE(std::visit(PointInShapeVisitor{{50, 50}}, shape));
    });
    const Line point{{0, 0}, {0, 0}};
    EXPECT_FALSE((PointInShapeVisitor{{50, 50}}(point)));
    EXPECT_TRUE((PointInShapeVisitor{{0, 0}}(point)));
    const Polygon concave{{{0, 0}, {4, 0}, {4, 4}, {2, 2}, {0, 4}}};
    EXPECT_FALSE((PointInShapeVisitor{{2, 3}}(concave)));
    EXPECT_TRUE((PointInShapeVisitor{{1, 3}}(concave)));
}

TEST(QueriesTest, AllOrderedPairsHaveSymmetricDistances) {
    const auto group = [](double x) {
        return std::array<Shape, std::variant_size_v<Shape>>{
            Line{{x - 1, 0}, {x + 1, 0}}, Circle{{x, 0}, 1},
            Rectangle{{x - 1, -1}, 2, 2}, Triangle{{x - 1, 0}, {x + 1, 0}, {x, 1}},
            RegularPolygon{{x, 0}, 1, 4}, Polygon{{{x - 1, 0}, {x + 1, 0}, {x, -1}}}};
    };
    const auto left = group(0);
    const auto right = group(5);
    std::ranges::for_each(std::views::cartesian_product(left, right), [](const auto &pair) {
        const auto &[a, b] = pair;
        EXPECT_EQ(DistanceBetweenShapes(a, b), 3.0);
        EXPECT_EQ(DistanceBetweenShapes(b, a), 3.0);
    });
    std::ranges::for_each(std::views::cartesian_product(left, left), [](const auto &pair) {
        EXPECT_EQ(DistanceBetweenShapes(std::get<0>(pair), std::get<1>(pair)), 0.0);
    });
}

TEST(QueriesTest, ContainmentCrossingsAndEmptyPolygon) {
    const Shape box = Rectangle{{0, 0}, 10, 10};
    EXPECT_EQ(DistanceBetweenShapes(box, Triangle{{1, 1}, {2, 1}, {1, 2}}), 0);
    EXPECT_EQ(DistanceBetweenShapes(box, Line{{-1, 3}, {12, 3}}), 0);
    EXPECT_EQ(DistanceBetweenShapes(box, Circle{{4, 4}, 1}), 0);
    EXPECT_EQ(DistanceBetweenShapes(box, Circle{{14, 5}, 1}), 3);
    EXPECT_FALSE(DistanceBetweenShapes(box, Polygon{{}}));
    EXPECT_FALSE(DistanceBetweenShapes(Polygon{{}}, Circle{{0, 0}, 1}));
}

TEST(QueriesTest, DistanceVisitorPreservesTemplateSemantics) {
    constexpr double distance_tolerance = 1e-14;
    constexpr DistanceVisitor visitor{{1, 1}};
    const Shape rectangle = Rectangle{{0, 0}, 4, 4};
    const Shape polygon = Polygon{{{0, 0}, {4, 0}, {4, 4}, {0, 4}}};
    EXPECT_DOUBLE_EQ(std::visit(visitor, rectangle), 1);
    EXPECT_DOUBLE_EQ(std::visit(visitor, polygon), std::sqrt(2.0));
    EXPECT_DOUBLE_EQ(DistanceToPoint(rectangle, visitor.point), 0);
    EXPECT_DOUBLE_EQ(DistanceToPoint(polygon, visitor.point), 0);
    EXPECT_DOUBLE_EQ(visitor(Triangle{{0, 0}, {6, 0}, {0, 6}}), 1);
    EXPECT_NEAR(visitor(RegularPolygon{{1, 1}, 2, 4}), std::sqrt(2.0), distance_tolerance);
    EXPECT_DOUBLE_EQ(visitor(Line{{0, 0}, {2, 0}}), 1);
    EXPECT_DOUBLE_EQ(visitor(Circle{{1, 1}, 2}), 0);
    EXPECT_EQ(visitor(Polygon{{}}), std::numeric_limits<double>::max());
}

}  // namespace geometry::queries
