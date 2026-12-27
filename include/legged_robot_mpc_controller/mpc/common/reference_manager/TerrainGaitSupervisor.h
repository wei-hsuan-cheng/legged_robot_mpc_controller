#pragma once

#include <array>
#include <limits>
#include <memory>
#include <string>

#include <Eigen/Core>

#include "legged_robot_mpc_controller/mpc/common/reference_manager/PerceivedTerrain.h"

namespace ocs2::humanoid {

/**
 * Chooses between rolling (the gait ladder, wheel drive at any forward speed) and stepping for a wheel-legged robot.
 *
 * Terrain: along each tire's track the sensed map is scanned for height discontinuities: the height jump between two
 * map cells a baseline apart. On one fitted plane only the part of the jump its slope does not explain counts, so a
 * ramp of any slope is no edge, while a step the segmentation merged into one plane (its tolerance is a centimeter
 * or two) still is. A jump of edgeHeight ahead of either tire (within lookAhead plus the command speed
 * times lookAheadTime, so the new gait is spliced in before the tire gets there) asks for stepping; once no jump of
 * releaseEdgeHeight is left from lookBehind behind the tires to the same distance ahead, rolling resumes. A map
 * that disagrees with proprioception under the stance tires (it slid with the odometry) asks for stepping as unknown
 * terrain does, since its edges are not where it shows them.
 *
 * Balance (off unless `balance`): the tires cannot roll sideways, so a base that slides sideways or rolls (a push, a
 * tire slipping off a ledge) asks for stepping too, until its low-passed lateral speed and roll have stayed small for
 * releaseTime. In Pineapple's push tests the whole-body MPC rejected sideways pushes better in wheel drive.
 *
 * Stepping lasts at least minDwellTime, and a terrain request holds it until minDwellTime after the request was last
 * made, so map noise around the thresholds cannot switch gaits in the middle of a rough patch. A terrain request
 * outlives a missing or stale map by mapHoldTime (a dropped map must not send the robot rolling onto the edge it is
 * stepping over); beyond that, and for new requests, only the balance part acts without a fresh map.
 */
struct TerrainGaitSettings {
  bool enabled{false};
  std::string steppingGait{"trot"};
  double edgeHeight{0.025};         // [m]
  double releaseEdgeHeight{0.02};   // [m]
  double edgeBaseline{0.04};        // a jump is measured between cells this far apart along the track [m]
  double maxGap{0.12};              // unknown stretches up to this are bridged; longer ones count as an edge [m]
  double lookAhead{0.2};            // [m]
  double lookAheadTime{1.0};        // [s]
  double lookBehind{0.1};           // [m]
  double trackHalfWidth{0.03};      // each track is scanned at the tire's center and this far to either side [m]
  double minDwellTime{1.0};         // [s]
  bool balance{false};
  double lateralVelocity{0.15};     // base lateral speed that asks for stepping [m/s]
  double roll{0.12};                // base roll that asks for stepping [rad]
  double releaseLateralVelocity{0.08};  // low-passed (filterTime) values below which stepping may end [m/s]
  double releaseRoll{0.05};             // [rad]
  double releaseTime{1.0};              // [s]
  double filterTime{0.5};               // [s]
  double mapHoldTime{1.0};              // [s]
};

class TerrainGaitSupervisor {
 public:
  enum class Reason { None, Edge, Unknown, Misaligned, Balance, Dwell };

  struct Input {
    double time{0.0};
    std::array<Eigen::Vector2d, 2> tires{Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()};  // contact points
    double yaw{0.0};
    Eigen::Vector3d command{Eigen::Vector3d::Zero()};  // vx, vy in the base frame [m/s], yaw rate [rad/s]
    double roll{0.0};
    double lateralVelocity{0.0};  // base frame [m/s]
    std::shared_ptr<const PerceivedTerrain> terrain;
    double mapTimeout{0.5};
    bool mapTrusted{true};  // false: the map disagrees with proprioception under the stance tires
  };

  //! The largest height jump along one track, and where it starts (distance along the track from the tire).
  struct Edge {
    double height{0.0};
    double distance{0.0};
    bool unknown{false};          // an unknown stretch longer than maxGap ...
    double unknownDistance{0.0};  // ... starting here
  };

  struct Decision {
    bool stepping{false};
    Reason reason{Reason::None};
    Edge edge;           // the larger of the two tracks' (terrain decisions)
    int track{-1};       // 0 left, 1 right
    bool mapFresh{false};
  };

  explicit TerrainGaitSupervisor(TerrainGaitSettings settings) : settings_(std::move(settings)) {}

  Decision update(const Input& input);
  const TerrainGaitSettings& settings() const { return settings_; }
  bool stepping() const { return stepping_; }

  /** Largest jump along from + s * direction (+ lateral offsets), s in [start, end]. */
  static Edge scanTrack(const PerceivedTerrain& terrain, const Eigen::Vector2d& from, const Eigen::Vector2d& direction,
                        double start, double end, const TerrainGaitSettings& settings);

  static const char* name(Reason reason);

 private:
  TerrainGaitSettings settings_;
  bool stepping_{false};
  double since_{-1e30};          // time of the last change or, stepping, of the last terrain request
  double calmSince_{-1e30};      // balance: time since the filtered state is calm
  double releasedAt_{-1e30};     // the last return to rolling: its first steps still sway
  bool balanceHold_{false};
  double filteredLateral_{0.0}, filteredRoll_{0.0};
  double lastTime_{std::numeric_limits<double>::quiet_NaN()};
  Decision lastTerrain_;          // the last terrain verdict from a fresh map
  double lastFreshTime_{-1e30};
};

}  // namespace ocs2::humanoid
