#pragma once

#include <optional>
#include <cmath>
#include <unordered_map>
#include <Eigen/Core>

namespace ocs2::humanoid {

// Immutable, odometry-frame height map. Constructed off the solver thread.
struct PerceivedTerrain {
  struct Surface {
    double height;
    Eigen::Vector3d normal;
  };
  //! A cell as mapped: its height and plane label (0: known but in no plane).
  struct Cell {
    double height;
    int label;
  };
  double stamp{0.0}, resolution{0.02};
  Eigen::Vector2d origin{Eigen::Vector2d::Zero()};  // center of cell (0,0); indices run toward -x/-y
  Eigen::MatrixXf elevation, known, labels;
  std::unordered_map<int, Eigen::Vector3d> normals;

  void fitRegionNormals();
  std::optional<Surface> sample(const Eigen::Vector2d& xy) const;
  std::optional<Cell> cell(const Eigen::Vector2d& xy) const;
  std::optional<double> maximumAlong(const Eigen::Vector2d& from, const Eigen::Vector2d& to) const;
  /** The ground a tire of this radius centered above xy rests on, rolling along direction: the highest mapped point
   * within the radius, each lowered by how far the tire's circle rises above its bottom there. Near a step the tire
   * sits on the upper corner, up to a few centimeters above the cell under its center. */
  std::optional<double> tireContactHeight(const Eigen::Vector2d& xy, const Eigen::Vector2d& direction,
                                          double radius) const;
  bool fresh(double time, double timeout) const {
    return std::isfinite(stamp) && time >= stamp - 0.02 && time - stamp <= timeout;
  }
};

// Perception sets only the swing references: each swing lands at the sensed height of its predicted touchdown and
// clears the sensed terrain along its path; a touchdown whose tire would rest on a step's corner moves along the path
// to flat ground (a foothold for the foot cost). Contact planes, costs and commands stay proprioceptive.
struct TerrainPerceptionSettings {
  bool enabled{false};
  double timeout{0.5};          // largest map age [s]
  double maxStepHeight{0.12};   // a landing further from the lift-off height keeps the proprioceptive reference [m]
  double clearance{0.03};       // the swing apex clears the highest sensed point of its path by this [m]
  double minSwingHeight{0.06};  // the gait template's swingHeight is replaced by the need, within these [m]
  double maxSwingHeight{0.16};
  double footholdShift{0.0};      // largest move of a touchdown off a corner; 0: touchdowns stay where predicted [m]
  double footholdMargin{0.02};    // flat ground the moved tire needs before and after its touchdown point [m]
  double footholdWeight{100.0};   // xy weight of a moved touchdown in the foot cost (ocs2.costs.taskSpaceFootCost)
  double cornerTolerance{0.005};  // a tire rests on a corner when its contact is this far above the ground below
                                  // its center [m]
  double consistency{0.0};        // a stance tire's map ground this far from its proprioceptive ground: the map slid
                                  // with the odometry (a tire spinning against a riser); 0: not checked [m]
  double consistencyTime{0.1};    // for this long [s]
  double consistencyHold{1.5};    // then new swings keep the proprioceptive references for this long [s]
};

}  // namespace ocs2::humanoid
