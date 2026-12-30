#include "visualization.hpp"
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>

namespace geometry::visualization {

TEST(VisualizationTest, SaveShapesAndTriangulationAsSvg) {
    const auto path = std::filesystem::path{testing::TempDir()} / "geometry_app_test.svg";
    const auto verify = [&](const auto &figures) {
        Draw(figures, path.string());
        std::ifstream file(path);
        const std::string svg{std::istreambuf_iterator<char>{file}, {}};
        EXPECT_NE(svg.find("<svg"), std::string::npos);
        EXPECT_NE(svg.find("gnuplot_plot_"), std::string::npos);
        EXPECT_NE(svg.find("</svg>"), std::string::npos);
        std::filesystem::remove(path);
    };
    const std::array<Shape, 2> shapes{Line{{0, 0}, {1, 1}}, Circle{{1, 2}, 1}};
    verify(shapes);
    const std::array triangles{triangulation::DelaunayTriangle{{0, 0}, {1, 1}, {3, 0}}};
    verify(triangles);
}

}  // namespace geometry::visualization
