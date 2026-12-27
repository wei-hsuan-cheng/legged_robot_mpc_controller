#include "legged_robot_mpc_controller/mpc/common/reference_manager/TerrainGaitSupervisor.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace ocs2::humanoid {

const char* TerrainGaitSupervisor::name(Reason reason) {
  switch (reason) {
    case Reason::Edge: return "edge";
    case Reason::Unknown: return "unknown";
    case Reason::Misaligned: return "misaligned";
    case Reason::Balance: return "balance";
    case Reason::Dwell: return "dwell";
    default: return "clear";
  }
}

TerrainGaitSupervisor::Edge TerrainGaitSupervisor::scanTrack(const PerceivedTerrain& terrain,
                                                             const Eigen::Vector2d& from,
                                                             const Eigen::Vector2d& direction, double start, double end,
                                                             const TerrainGaitSettings& settings) {
  Edge edge;
  edge.unknownDistance = end;
  const double step = terrain.resolution;
  if (!(step > 0.0) || !(end > start) || !from.allFinite() || !direction.allFinite()) return edge;
  const Eigen::Vector2d lateral(-direction.y(), direction.x());
  struct Sample {
    double s, h;
    int label;
  };
  std::vector<Sample> known;
  for (const double offset : {-settings.trackHalfWidth, 0.0, settings.trackHalfWidth}) {
    known.clear();
    for (double s = start; s <= end + 1e-9; s += step) {
      if (const auto cell = terrain.cell(from + s * direction + offset * lateral)) known.push_back({s, cell->height,
                                                                                                  cell->label});
    }
    // unknown stretches: before the first known cell, between two, after the last
    double previous = start - step;
    for (const Sample& k : known) {
      if (k.s - previous > settings.maxGap) {
        edge.unknown = true;
        edge.unknownDistance = std::min(edge.unknownDistance, previous + step);
      }
      previous = k.s;
    }
    if (end - previous > settings.maxGap) {
      edge.unknown = true;
      edge.unknownDistance = std::min(edge.unknownDistance, previous + step);
    }
    // jumps between known cells a baseline apart; on one fitted plane, only the part its slope does not explain
    size_t j = 0;
    for (size_t i = 0; i < known.size(); ++i) {
      j = std::max(j, i + 1);
      while (j < known.size() && known[j].s < known[i].s + settings.edgeBaseline - 1e-9) ++j;
      if (j >= known.size()) break;
      if (known[j].s - known[i].s > settings.maxGap) continue;
      double rise = 0.0;
      if (known[i].label > 0 && known[i].label == known[j].label) {
        const auto plane = terrain.normals.find(known[i].label);
        if (plane != terrain.normals.end()) {
          const Eigen::Vector2d d = (known[j].s - known[i].s) * direction;
          rise = -(plane->second.x() * d.x() + plane->second.y() * d.y()) / plane->second.z();
        }
      }
      const double jump = std::abs(known[j].h - known[i].h - rise);
      if (jump > edge.height) {
        edge.height = jump;
        edge.distance = known[i].s;
      }
    }
  }
  return edge;
}

TerrainGaitSupervisor::Decision TerrainGaitSupervisor::update(const Input& in) {
  const auto& s = settings_;
  Decision decision;
  const double dt = std::isfinite(lastTime_) ? std::clamp(in.time - lastTime_, 0.0, 0.1) : 0.0;
  lastTime_ = in.time;
  const double alpha = dt / (s.filterTime + dt + 1e-12);
  filteredLateral_ += alpha * (in.lateralVelocity - filteredLateral_);
  filteredRoll_ += alpha * (in.roll - filteredRoll_);

  // terrain
  bool terrainWants = false;
  decision.mapFresh = in.terrain && in.terrain->fresh(in.time, in.mapTimeout);
  if (decision.mapFresh && !in.mapTrusted) {
    decision.reason = Reason::Misaligned;
    terrainWants = true;
    lastTerrain_ = decision;
    lastFreshTime_ = in.time;
  } else if (decision.mapFresh) {
    const Eigen::Vector2d heading(std::cos(in.yaw), std::sin(in.yaw));
    const Eigen::Vector2d velocity = in.command.x() * heading + in.command.y() * Eigen::Vector2d(-heading.y(),
                                                                                                 heading.x());
    const double speed = velocity.norm();
    const bool moving = speed > 0.05;
    const Eigen::Vector2d direction = moving ? Eigen::Vector2d(velocity / speed) : heading;
    const double end = moving ? s.lookAhead + speed * s.lookAheadTime : s.lookBehind;
    const double threshold = stepping_ ? s.releaseEdgeHeight : s.edgeHeight;
    for (int track = 0; track < 2; ++track) {
      const Edge edge = scanTrack(*in.terrain, in.tires[track], direction, -s.lookBehind, end, s);
      if (edge.height >= threshold && edge.height > decision.edge.height) {
        decision.edge = edge;
        decision.track = track;
        decision.reason = Reason::Edge;
        terrainWants = true;
      } else if (edge.unknown && !terrainWants) {
        decision.edge = edge;
        decision.track = track;
        decision.reason = Reason::Unknown;
        terrainWants = true;
      }
    }
    lastTerrain_ = decision;
    lastFreshTime_ = in.time;
  } else if (stepping_ && lastTerrain_.reason != Reason::None && in.time - lastFreshTime_ <= s.mapHoldTime) {
    decision.reason = lastTerrain_.reason;
    decision.edge = lastTerrain_.edge;
    decision.track = lastTerrain_.track;
    terrainWants = true;
  }

  // balance: a sideways slide or roll in the rolling gait; held until the low-passed state is calm
  const bool settled = in.time - releasedAt_ > s.minDwellTime;
  if (s.balance && !stepping_ && settled &&
      (std::abs(in.lateralVelocity) > s.lateralVelocity || std::abs(in.roll) > s.roll)) {
    balanceHold_ = true;
    calmSince_ = in.time;
  }
  if (balanceHold_) {
    if (std::abs(filteredLateral_) > s.releaseLateralVelocity || std::abs(filteredRoll_) > s.releaseRoll) {
      calmSince_ = in.time;
    } else if (in.time - calmSince_ >= s.releaseTime) {
      balanceHold_ = false;
    }
  }
  if (balanceHold_ && !terrainWants) decision.reason = Reason::Balance;

  const bool wants = terrainWants || balanceHold_;
  if (stepping_ && terrainWants) since_ = in.time;  // a rough patch holds the steps until minDwellTime past its end
  if (wants != stepping_) {
    if (stepping_ && in.time - since_ < s.minDwellTime) {
      decision.reason = Reason::Dwell;
    } else {
      stepping_ = wants;
      since_ = in.time;
      if (!stepping_) releasedAt_ = in.time;
    }
  }
  decision.stepping = stepping_;
  return decision;
}

}  // namespace ocs2::humanoid
