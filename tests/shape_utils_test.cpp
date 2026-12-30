#include "shape_utils.hpp"
#include <gtest/gtest.h>

namespace geometry::utils {

TEST(ShapeUtilsTest, ParseEverySupportedType) {
    const auto shapes = ParseShapes(" \tcircle 1 2 3; line 0 0 4 5;triangle 1 2 3 4 5 6; rectangle -2 1 5 6;"
                                    "polygon 1\n2 3 5.0; ;");
    ASSERT_EQ(shapes.size(), 5);
    EXPECT_EQ(std::get<Circle>(shapes[0]).radius, 3);
    EXPECT_EQ(std::get<Line>(shapes[1]).end, (Point2D{4, 5}));
    EXPECT_EQ(std::get<Triangle>(shapes[2]).c, (Point2D{5, 6}));
    EXPECT_EQ(std::get<Rectangle>(shapes[3]).TopRight(), (Point2D{3, 7}));
    EXPECT_EQ(std::get<RegularPolygon>(shapes[4]).sides, 5);
}

TEST(ShapeUtilsTest, InvalidRecordsAreSkippedIndependently) {
    const auto shapes = ParseShapes("circle 1 2 0; circle 0 0 -1; line 1 2 3; line 1 2 3 4 5; circle 1 2 nan;"
                                    "triangle 1 2 3 4 5 6 7; polygon 1 2 1 2; rectangle 1 2 -1 4; rectangle 1 2 3 0;"
                                    "polygon 1 2 0 4; polygon 1 2 3 3.5; polygon 1 2 3 1e99; circle inf 2 4;"
                                    "unknown; circle 2 3 4a; circle 1 2 2; circle");
    ASSERT_EQ(shapes.size(), 1);
    EXPECT_EQ(std::get<Circle>(shapes.front()).center_p, (Point2D{1, 2}));
}

TEST(ShapeUtilsTest, EmptyInput) {
    EXPECT_TRUE(ParseShapes(" ; ; ").empty());
    EXPECT_TRUE(FindAllCollisions({}).empty());
    EXPECT_FALSE(FindHighestShape({}));
}

TEST(ShapeUtilsTest, BoundingBoxesIncludeContactsAndCountEachPairOnce) {
    const auto shapes = ParseShapes("circle 0 0 1; circle 2 2 1; rectangle 1 1 2 2; line 5 5 6 6");
    const auto collisions = FindAllCollisions(shapes);
    ASSERT_EQ(collisions.size(), 3);
    EXPECT_TRUE(std::holds_alternative<Circle>(collisions.front().second));
    EXPECT_TRUE(std::holds_alternative<Rectangle>(collisions.back().second));
    EXPECT_TRUE(FindAllCollisions(std::span{shapes}.first(1)).empty());
}

TEST(ShapeUtilsTest, FirstMaximumWinsEvenWithNegativeHeights) {
    const auto shapes = ParseShapes("line 0 -3 1 -5; circle 0 -2 1; rectangle 1 -4 1 3");
    EXPECT_EQ(FindHighestShape(shapes), 1u);
}

TEST(ShapeUtilsTest, HighestShapeUsesTopCoordinate) {
    const std::array<Shape, 2> shapes{Polygon{{{0, 100}, {10, 100}, {10, 110}, {0, 110}}}, Circle{{0, 0}, 20}};
    EXPECT_EQ(FindHighestShape(shapes), 0u);
    EXPECT_EQ(std::get<Polygon>(shapes.front()).Height(), 110);
}

TEST(ShapeUtilsTest, TightBoundsAndCollisionReferences) {
    const std::array<Shape, 3> shapes{RegularPolygon{{0, 0}, 10, 3}, Circle{{-9, 0}, 0.1}, Line{{0, 0}, {2, 0}}};
    size_t count = 0;
    ForEachCollision(shapes, [&](const Shape &first, const Shape &second) {
        EXPECT_EQ(&first, &shapes[0]);
        EXPECT_EQ(&second, &shapes[2]);
        ++count;
    });
    EXPECT_EQ(count, 1u);
}

TEST(ShapeUtilsTest, EmptyPolygonsDoNotParticipateInAnalysis) {
    const std::array<Shape, 3> shapes{Polygon{{}}, RegularPolygon{{0, 0}, 1, 2}, Circle{{0, -1}, 1}};
    EXPECT_FALSE(queries::BoundingBoxesOverlap(shapes[0], shapes[2]));
    EXPECT_FALSE(queries::BoundingBoxesOverlap(shapes[2], shapes[1]));
    EXPECT_TRUE(FindAllCollisions(shapes).empty());
    EXPECT_EQ(FindHighestShape(shapes), 2u);
    EXPECT_FALSE(FindHighestShape(std::span{shapes}.first(2)));
}

}  // namespace geometry::utils
