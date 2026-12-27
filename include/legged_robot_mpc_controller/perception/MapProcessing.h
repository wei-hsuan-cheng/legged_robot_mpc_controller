#pragma once

#include <limits>
#include <string>

#include <grid_map_core/grid_map_core.hpp>

namespace legged_robot_mpc_controller::perception {

/// The elevation map made planning-ready, in the order of RSL's GridMapPreprocessing (convex_plane_decomposition):
/// holes filled by the minimum along their contour
/// (grid_map_filters_rsl's inpainting::minValues), then a median filter. Only holes the sensor saw around are filled:
///   - occlusion shadows: unknown runs along the map's x between two known cells, up to
///     shadowMaxLength long, filled with the lowest of the far cell and the known cells within shadowFloorWindow
///     before the run: a shadow lies below the line of sight past its occluder, and the occluder stands on that
///     ground (a raised block's floor). The far cell alone (RSL's contour minimum along
///     a row) would bridge a gap seen from afar between two blocks, its far side being the next block's face. This
///     holds where the sensor looks down past the occluder (sensorHeight at least shadowMinClearance above the cell
///     before the run); from below it or barely above it, as up a staircase, the run is the occluder's own tread,
///     seen at grazing angles or not at all, and takes the lower of its two end cells (RSL's rule), as does a run up
///     to sparseMaxGap long, a gap between rays (a shadow behind a step that low ends on its floor). A run whose far
///     cell is over dropHeight below the cell before it and the known cells within shadowFloorWindow before that is
///     the shadow past a drop (a platform's far edge, a crest), filled up to dropShadowMaxLength long: it may hide a
///     cliff or a slope, and its fill, the lower ground, keeps the drop a drop;
///   - other holes enclosed by known cells, up to holeMaxCells: the minimum of their contour, as RSL.
/// What the sensor has not seen past (beyond its range, behind the map's edges) stays unknown (NaN, known 0). With a
/// count layer, a cell that fewer than minCount scans measured is unknown first: a point that the range noise moved
/// past an edge into its shadow is never contradicted (no ray passes below it), but it is seldom repeated. Such
/// points lie within the range noise of the edge, while rays that graze a surface (a tread seen from a robot pitched
/// up the stairs) hit it sparsely all along: along x, cells measured fewer times with gaps up to sparseMaxGap that
/// span more than strayBand keep their heights (an unmeasured cell among them the lower of its measured neighbors)
/// before the shadows are filled.
struct ProcessingSettings {
  double shadowMaxLength = 1.2;    // [m]
  double shadowFloorWindow = 1.0;  // [m]
  double shadowMinClearance = 0.2;  // [m]
  double dropHeight = 0.1;           // [m]
  double dropShadowMaxLength = 3.0;  // [m]
  int holeMaxCells = 25;
  int medianKernel = 3;              // 1 (off), 3 or 5 cells
  std::string countLayer = "count";  // the scans that measured each cell (ElevationMapper); not in the map: unused
  double minCount = 5.0;
  double strayBand = 0.1;     // [m]
  double sparseMaxGap = 0.2;  // [m]
};

/// Reads `input`, writes `output` (filled and median filtered) and `known` (1 measured or filled, 0 unknown). The
/// map must be at its default start index (GridMap::convertToDefaultStartIndex). sensorHeight: the sensor's height
/// in the map's frame [m]; without it (NaN) every shadow takes the floor before it.
void processElevation(grid_map::GridMap& map, const std::string& input, const std::string& output,
                      const std::string& known, const ProcessingSettings& settings = {},
                      double sensorHeight = std::numeric_limits<double>::quiet_NaN());

/// The NaN-aware median of the k x k window around each known cell (unknown cells stay unknown).
grid_map::Matrix medianFilter(const grid_map::Matrix& in, int kernel);

}  // namespace legged_robot_mpc_controller::perception
