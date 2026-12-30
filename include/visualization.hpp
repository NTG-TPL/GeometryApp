#pragma once
#include "geometry.hpp"
#include "triangulation.hpp"
#include <span>
#include <string>

namespace geometry::visualization {

void Draw(std::span<const Shape> shapes, const std::string &filename = {});

void Draw(std::span<const triangulation::DelaunayTriangle> triangles, const std::string &filename = {});

}  // namespace geometry::visualization
