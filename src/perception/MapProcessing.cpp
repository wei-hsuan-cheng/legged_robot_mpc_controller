#include "legged_robot_mpc_controller/perception/MapProcessing.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace legged_robot_mpc_controller::perception {

grid_map::Matrix medianFilter(const grid_map::Matrix& in, int kernel) {
  if (kernel <= 1) return in;
  const int half = kernel / 2;
  grid_map::Matrix out = in;
  std::vector<float> window;
  window.reserve(static_cast<std::size_t>(kernel * kernel));
  for (int j = 0; j < in.cols(); ++j) {
    for (int i = 0; i < in.rows(); ++i) {
      if (!std::isfinite(in(i, j))) continue;
      window.clear();
      for (int dj = -half; dj <= half; ++dj) {
        for (int di = -half; di <= half; ++di) {
          const int a = i + di, b = j + dj;
          if (a < 0 || b < 0 || a >= in.rows() || b >= in.cols() || !std::isfinite(in(a, b))) continue;
          window.push_back(in(a, b));
        }
      }
      auto middle = window.begin() + static_cast<long>(window.size() / 2);
      std::nth_element(window.begin(), middle, window.end());
      out(i, j) = *middle;
    }
  }
  return out;
}

void processElevation(grid_map::GridMap& map, const std::string& input, const std::string& output,
                      const std::string& known, const ProcessingSettings& settings, double sensorHeight) {
  if (!map.isDefaultStartIndex()) throw std::invalid_argument("processElevation: the map at its default start index");
  const grid_map::Matrix& measured = map.get(input);
  grid_map::Matrix raw = measured;
  const bool counted = !settings.countLayer.empty() && map.exists(settings.countLayer);
  if (counted) {
    const grid_map::Matrix& count = map.get(settings.countLayer);
    raw = (count.array() >= static_cast<float>(settings.minCount))
              .select(raw.array(), std::numeric_limits<float>::quiet_NaN())
              .matrix();
  }
  grid_map::Matrix filled = raw;
  const int rows = static_cast<int>(raw.rows()), cols = static_cast<int>(raw.cols());
  const double r = map.getResolution();
  const int maxShadow = static_cast<int>(std::floor(settings.shadowMaxLength / r + 1e-9));
  const int maxDropShadow = static_cast<int>(std::floor(settings.dropShadowMaxLength / r + 1e-9));
  const int floorWindow = std::max(1, static_cast<int>(std::floor(settings.shadowFloorWindow / r + 1e-9)));
  const int strayBand = static_cast<int>(std::floor(settings.strayBand / r + 1e-9));
  const int sparseGap = static_cast<int>(std::floor(settings.sparseMaxGap / r + 1e-9));
  // At the default start index, row 0 is the map's +x edge: k = rows - 1 - i runs along +x.
  std::vector<float> line(static_cast<std::size_t>(rows)), sparse(static_cast<std::size_t>(rows));
  for (int j = 0; j < cols; ++j) {
    for (int k = 0; k < rows; ++k) line[k] = raw(rows - 1 - k, j);
    if (counted) {
      // sparsely measured surfaces: runs of cells below the count, gaps up to sparseGap, longer than the stray band
      for (int k = 0; k < rows; ++k) {
        sparse[k] = std::isfinite(line[k]) ? std::numeric_limits<float>::quiet_NaN() : measured(rows - 1 - k, j);
      }
      for (int a = 0; a < rows;) {
        if (!std::isfinite(sparse[a])) {
          ++a;
          continue;
        }
        int b = a;  // the segment's last measured cell
        for (int c = a + 1; c < rows && c - b <= sparseGap + 1 && !std::isfinite(line[c]); ++c) {
          if (std::isfinite(sparse[c])) b = c;
        }
        if (b - a + 1 > strayBand) {
          for (int c = a, last = a; c <= b; ++c) {
            if (std::isfinite(sparse[c])) {
              last = c;
              line[c] = sparse[c];
            } else {
              int next = c + 1;
              while (!std::isfinite(sparse[next])) ++next;
              line[c] = std::min(sparse[last], sparse[next]);
            }
            filled(rows - 1 - c, j) = line[c];
          }
        }
        a = b + 1;
      }
    }
    for (int k = 1; k < rows;) {
      if (std::isfinite(line[k]) || !std::isfinite(line[k - 1])) {
        ++k;
        continue;
      }
      int end = k;
      while (end < rows && !std::isfinite(line[end])) ++end;
      if (end < rows) {
        float ground = line[k - 1];  // what the occluder stands on
        for (int b = std::max(0, k - floorWindow); b < k; ++b) {
          if (std::isfinite(line[b])) ground = std::min(ground, line[b]);
        }
        const bool drop = line[end] < ground - settings.dropHeight;  // past a drop, below all the ground before it
        if (end - k <= (drop ? std::max(maxShadow, maxDropShadow) : maxShadow)) {
          float fill = std::min(line[end], line[k - 1]);
          // a run up to the sparse gap is between rays, not a shadow
          if (end - k > sparseGap &&
              (std::isnan(sensorHeight) || sensorHeight - line[k - 1] >= settings.shadowMinClearance)) {
            fill = std::min(fill, ground);
          }
          for (int a = k; a < end; ++a) filled(rows - 1 - a, j) = fill;
        }
      }
      k = end;
    }
  }
  // Other enclosed holes: the minimum along their contour (4-neighborhood components off the map's border).
  if (settings.holeMaxCells > 0) {
    std::vector<int> label(static_cast<std::size_t>(rows * cols), 0);
    std::vector<int> stack, members;
    int next = 0;
    for (int j0 = 0; j0 < cols; ++j0) {
      for (int i0 = 0; i0 < rows; ++i0) {
        if (std::isfinite(filled(i0, j0)) || label[i0 + j0 * rows]) continue;
        ++next;
        members.clear();
        stack.assign(1, i0 + j0 * rows);
        label[i0 + j0 * rows] = next;
        bool border = false;
        float contour = std::numeric_limits<float>::infinity();
        while (!stack.empty()) {
          const int c = stack.back();
          stack.pop_back();
          members.push_back(c);
          const int i = c % rows, j = c / rows;
          if (i == 0 || j == 0 || i == rows - 1 || j == cols - 1) border = true;
          const int ni[4] = {i - 1, i + 1, i, i};
          const int nj[4] = {j, j, j - 1, j + 1};
          for (int q = 0; q < 4; ++q) {
            if (ni[q] < 0 || nj[q] < 0 || ni[q] >= rows || nj[q] >= cols) continue;
            const float v = filled(ni[q], nj[q]);
            const int nc = ni[q] + nj[q] * rows;
            if (std::isfinite(v)) {
              contour = std::min(contour, v);
            } else if (!label[nc]) {
              label[nc] = next;
              stack.push_back(nc);
            }
          }
        }
        if (!border && std::isfinite(contour) && static_cast<int>(members.size()) <= settings.holeMaxCells) {
          for (const int c : members) filled(c % rows, c / rows) = contour;
        }
      }
    }
  }
  grid_map::Matrix knownLayer(rows, cols);
  for (int j = 0; j < cols; ++j) {
    for (int i = 0; i < rows; ++i) knownLayer(i, j) = std::isfinite(filled(i, j)) ? 1.0f : 0.0f;
  }
  map.add(output, medianFilter(filled, settings.medianKernel));
  map.add(known, knownLayer);
}

}  // namespace legged_robot_mpc_controller::perception
