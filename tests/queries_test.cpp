#include "queries.hpp"
#include <gtest/gtest.h>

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
    EXPECT_EQ(DistanceBetweenShapes(circle, circle), 0.0);
    EXPECT_FALSE(DistanceBetweenShapes(line, circle));
}

}  // namespace geometry::queries
