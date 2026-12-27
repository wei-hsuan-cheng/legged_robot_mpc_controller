#include "legged_robot_mpc_controller/mpc/common/reference_manager/TerrainStepPlanner.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>

namespace ocs2::humanoid {

double TerrainStepPlanner::riserReach(double rise, double radius) {
  if (!(rise > 0.0) || !(radius > 0.0)) return 0.0;
  const double h = std::min(rise, radius);
  return std::sqrt(radius * radius - (radius - h) * (radius - h));
}

std::vector<TerrainStepPlanner::Edge> TerrainStepPlanner::edgesAlong(const PerceivedTerrain& terrain,
                                                                      const Eigen::Vector2d& from,
                                                                      const Eigen::Vector2d& direction, double start,
                                                                      double end, const TerrainStepSettings& settings) {
  std::vector<Edge> edges;
  const double step = terrain.resolution;
  if (!(step > 0.0) || !(end > start) || !from.allFinite() || !direction.allFinite()) return edges;
  const Eigen::Vector2d lateral(-direction.y(), direction.x());
  // the track's profile: under a tire, the highest of its center line and its sides
  struct Sample {
    double s, h;
    int label;
  };
  std::vector<Sample> profile;
  for (double s = start; s <= end + 1e-9; s += step) {
    double highest = -std::numeric_limits<double>::infinity();
    int label = -1;
    for (const double offset : {-settings.trackHalfWidth, 0.0, settings.trackHalfWidth}) {
      if (const auto cell = terrain.cell(from + s * direction + offset * lateral)) {
        highest = std::max(highest, cell->height);
        if (offset == 0.0) label = cell->label;
      }
    }
    if (std::isfinite(highest)) profile.push_back({s, highest, label});
  }
  // jumps between samples a baseline apart; on one fitted plane, only the part its slope does not explain
  const size_t n = profile.size();
  std::vector<double> jump(n, 0.0);
  std::vector<size_t> pair(n, n);
  size_t j = 0;
  for (size_t i = 0; i < n; ++i) {
    j = std::max(j, i + 1);
    while (j < n && profile[j].s < profile[i].s + settings.edgeBaseline - 1e-9) ++j;
    if (j >= n) break;
    if (profile[j].s - profile[i].s > settings.maxGap) continue;
    double rise = 0.0;
    if (profile[i].label > 0 && profile[i].label == profile[j].label) {
      const auto plane = terrain.normals.find(profile[i].label);
      if (plane != terrain.normals.end()) {
        const Eigen::Vector2d d = (profile[j].s - profile[i].s) * direction;
        rise = -(plane->second.x() * d.x() + plane->second.y() * d.y()) / plane->second.z();
      }
    }
    jump[i] = profile[j].h - profile[i].h - rise;
    pair[i] = j;
  }
  // a run of pairs over the threshold with one sign is one riser: at its largest jump between neighboring samples
  for (size_t i = 0; i < n;) {
    if (pair[i] >= n || std::abs(jump[i]) < settings.edgeHeight) {
      ++i;
      continue;
    }
    const double sign = jump[i] > 0.0 ? 1.0 : -1.0;
    size_t last = i, largest = i;
    while (last + 1 < n && pair[last + 1] < n && sign * jump[last + 1] >= settings.edgeHeight) {
      ++last;
      if (sign * jump[last] > sign * jump[largest]) largest = last;
    }
    double best = -1.0, at = 0.5 * (profile[largest].s + profile[pair[largest]].s);
    for (size_t k = i; k < pair[last]; ++k) {
      if (profile[k + 1].s - profile[k].s > 1.5 * step) continue;
      const double d = sign * (profile[k + 1].h - profile[k].h);
      if (d > best) {
        best = d;
        at = 0.5 * (profile[k].s + profile[k + 1].s);
      }
    }
    edges.push_back({at, jump[largest]});
    i = last + 1;
  }
  return edges;
}

bool TerrainStepPlanner::crowded(const Input& in) const {
  const auto& s = settings_;
  if (!in.terrain || !(in.speed >= s.minSpeed) || !(in.radius > 0.0) || !in.direction.allFinite()) return false;
  const double reach = in.speed * s.horizon + in.radius + s.liftOffMargin;
  for (const auto& tire : in.tires) {
    const auto edges = edgesAlong(*in.terrain, tire, in.direction, 0.0, reach + s.minEdgeSpacing, s);
    for (size_t k = 0; k + 1 < edges.size() && edges[k].distance <= reach; ++k) {
      if (edges[k + 1].distance - edges[k].distance < s.minEdgeSpacing) return true;
    }
  }
  return false;
}

namespace {

double smoothstep(double a) {
  a = std::clamp(a, 0.0, 1.0);
  return a * a * (3.0 - 2.0 * a);
}

// A tire track's profile every `step` from s0: the height the contact point must keep to clear the map under the
// circle (the highest of the center line and the track's sides) and whether a tire rests flat there.
struct Profile {
  double s0{0.0}, step{0.01};
  std::vector<double> contact;  // NaN: unknown
  std::vector<char> flat;
  long index(double s) const { return std::lround((s - s0) / step); }
  bool inside(long i) const { return i >= 0 && i < static_cast<long>(contact.size()); }
  double at(double s) const {
    const long i = index(s);
    return inside(i) ? contact[static_cast<size_t>(i)] : std::numeric_limits<double>::quiet_NaN();
  }
  bool flatAround(double s, double margin) const {
    for (long i = index(s - margin); i <= index(s + margin); ++i) {
      if (!inside(i) || !flat[static_cast<size_t>(i)] || !std::isfinite(contact[static_cast<size_t>(i)])) return false;
    }
    return true;
  }
};

Profile buildProfile(const PerceivedTerrain& terrain, const Eigen::Vector2d& from, const Eigen::Vector2d& u,
                     double start, double end, double radius, const TerrainStepSettings& settings) {
  Profile profile;
  profile.s0 = start;
  profile.step = std::min(0.01, terrain.resolution);
  const Eigen::Vector2d lateral(-u.y(), u.x());
  const auto n = static_cast<size_t>(std::max(0.0, (end - start) / profile.step)) + 1;
  profile.contact.assign(n, std::numeric_limits<double>::quiet_NaN());
  profile.flat.assign(n, 0);
  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector2d p = from + (start + static_cast<double>(i) * profile.step) * u;
    double highest = -std::numeric_limits<double>::infinity();
    for (const double offset : {-settings.trackHalfWidth, 0.0, settings.trackHalfWidth}) {
      if (const auto c = terrain.tireContactHeight(p + offset * lateral, u, radius)) highest = std::max(highest, *c);
    }
    if (!std::isfinite(highest)) continue;
    profile.contact[i] = highest;
    const auto below = terrain.cell(p);
    profile.flat[i] = below && highest - below->height <= settings.cornerTolerance;
  }
  return profile;
}

}  // namespace

double TerrainStepPlanner::swingHeight(double phase, double liftOffHeight, double landingHeight, double apexHeight) {
  // SplineCpg: cubic Hermite segments to and from the apex at mid-swing, zero velocity at the apex
  if (phase < 0.5) {
    const double t = std::clamp(phase / 0.5, 0.0, 1.0);
    return (2 * t * t * t - 3 * t * t + 1) * liftOffHeight + (-2 * t * t * t + 3 * t * t) * apexHeight;
  }
  const double t = std::clamp((phase - 0.5) / 0.5, 0.0, 1.0);
  return (2 * t * t * t - 3 * t * t + 1) * apexHeight + (-2 * t * t * t + 3 * t * t) * landingHeight;
}

double TerrainStepPlanner::baseLift(const std::vector<Step>& steps, double t, double since) {
  double lift = 0.0;
  for (const Step& step : steps) {
    // A landed step's rise is in its tire's ground; one in the air keeps its whole lift, even after its window (a
    // window ending at mid-swing dropped the base reference by half the rise until the touchdown).
    if (step.touchDown <= since) continue;
    const double duration = std::max(step.liftEnd - step.liftStart, 1e-3);
    lift += 0.5 * (step.landingHeight - step.liftOffHeight) * smoothstep((t - step.liftStart) / duration);
  }
  return lift;
}

double TerrainStepPlanner::release(const Step& step, const std::vector<Step>& steps) {
  double end = std::max(step.touchDown, step.holdUntil);
  for (const Step& other : steps) {
    if (other.foot != step.foot && step.pinsOther && std::abs(other.waitFrom - step.liftOff) < 2e-3) {
      end = std::max(end, other.holdUntil);
    }
  }
  return end;
}

TerrainStepPlanner::Plan TerrainStepPlanner::plan(const Input& in) const {
  const auto& s = settings_;
  Plan result;
  if (!in.terrain || !(in.speed >= s.minSpeed) || !(in.radius > 0.0) || !in.direction.allFinite()) return result;
  const double v = in.speed;
  const double r = in.radius;
  const Eigen::Vector2d& u = in.direction;
  const double now = in.time;

  // Each track's profile and edges, from a little behind the tire to past the horizon.
  const double end = v * s.horizon + r + s.liftOffMargin + 0.8;
  std::array<Profile, 2> profiles;
  std::array<std::vector<Edge>, 2> edges;
  for (int f = 0; f < 2; ++f) {
    profiles[f] = buildProfile(*in.terrain, in.tires[f], u, -0.2, end, r, s);
    edges[f] = edgesAlong(*in.terrain, in.tires[f], u, 0.0, end, s);
  }
  const auto along = [&](int f, const Eigen::Vector2d& p) { return (p - in.tires[f]).dot(u); };

  // All steps known so far (latched, then planned), and each tire's state at a time from them.
  std::vector<Step> all = in.latched;
  std::array<double, 2> groundNow{};
  for (int f = 0; f < 2; ++f) {
    groundNow[f] = profiles[f].at(0.0);
    for (const Step& step : in.latched) {
      if (step.foot == f && step.liftOff <= now && step.touchDown > now) groundNow[f] = step.liftOffHeight;
    }
    if (!std::isfinite(groundNow[f])) return result;
  }
  const double meanGround = 0.5 * (groundNow[0] + groundNow[1]);
  const double baseHeight = in.height > 0.1 ? in.height : s.nominalHeight;
  struct TireState {
    double s, ground;
    bool swinging;
  };
  // A tire rolls at the base's pace, except while it swings, stands for its own step of a pair (from the other tire's
  // lift-off), stands because the other tire's pair step pinned it and its own is not planned yet, or stands at its
  // landing until it is released.
  const auto tireAt = [&](int f, double t, const std::vector<Step>& steps) {
    const Step* last = nullptr;
    for (const Step& step : steps) {
      if (step.foot != f) continue;
      if (step.liftOff <= t && t < step.touchDown) return TireState{along(f, step.from), step.liftOffHeight, true};
      if (step.waitFrom <= t && t < step.liftOff) return TireState{along(f, step.from), step.liftOffHeight, false};
      if (step.touchDown <= t && (!last || step.touchDown > last->touchDown)) last = &step;
    }
    for (const Step& pin : steps) {
      if (pin.foot == f || !pin.pinsOther || pin.liftOff > t) continue;
      if (last && last->touchDown >= pin.liftOff) continue;
      const bool own = std::any_of(steps.begin(), steps.end(), [&](const Step& step) {
        return step.foot == f && step.liftOff >= pin.liftOff - 1e-6;
      });
      if (!own) {
        const double at = along(f, pin.otherPoint);
        const double ground = profiles[f].at(at);
        return TireState{at, std::isfinite(ground) ? ground : groundNow[f], false};
      }
    }
    double at = v * (t - now);
    if (last) at = along(f, last->to) + v * std::max(0.0, t - release(*last, steps));
    const double ground = profiles[f].at(at);
    return TireState{at, std::isfinite(ground) ? ground : groundNow[f], false};
  };
  // The base stays between the tires, a swinging tire counted along its path: it is caught over a pair's landings
  // rather than carried on at the command's pace while the tires stand. Its lean ahead of or behind their midpoint now
  // fades (leanTime).
  const double baseOffset = (in.base - 0.5 * (in.tires[0] + in.tires[1])).dot(u);
  const auto baseAt = [&](double t, const std::vector<Step>& steps) {
    double sum = 0.0;
    for (int g = 0; g < 2; ++g) {
      double at = tireAt(g, t, steps).s;
      for (const Step& step : steps) {
        if (step.foot != g || t < step.liftOff || t >= step.touchDown) continue;
        const double phase = (t - step.liftOff) / std::max(step.touchDown - step.liftOff, 1e-6);
        const double a = smoothstep((phase - step.xyStart) / std::max(step.xyEnd - step.xyStart, 1e-3));
        at = along(g, step.from) + a * (along(g, step.to) - along(g, step.from));
      }
      sum += in.tires[g].dot(u) + at;
    }
    return 0.5 * sum + baseOffset * std::exp(-std::max(0.0, t - now) / std::max(s.leanTime, 1e-3));  // along u
  };
  const auto hipAt = [&](int f, double t, const std::vector<Step>& steps) {
    const double hipS = baseAt(t, steps) - in.tires[f].dot(u) + s.hipForward;
    const double hipZ = meanGround + baseHeight + s.hipHeight + baseLift(steps, t, now);
    return Eigen::Vector2d(hipS, hipZ);
  };
  // the legs' reach: which leg (swinging or standing) and which bound failed, for the blocked log
  std::array<int, 4> failedLeg{};  // swing short, swing long, stance short, stance long
  const auto legOk = [&](const Eigen::Vector2d& hip, double tireS, double contactZ, bool swinging) {
    const double length = std::hypot(tireS - hip.x(), contactZ + r - hip.y());
    if (length < s.minLegLength) ++failedLeg[swinging ? 0 : 2];
    if (length > s.maxLegLength) ++failedLeg[swinging ? 1 : 3];
    return length >= s.minLegLength && length <= s.maxLegLength;
  };
  const auto liftDistance = [&](const Edge& e) {
    return e.rise > 0.0 ? e.distance - riserReach(e.rise, r) - s.liftOffMargin : e.distance - s.liftOffMargin;
  };

  // A tire's next edge after where it rolls now (or after its last step's landing) and the latest lift-off for it.
  struct Need {
    bool valid{false};
    double latest{0.0};
    Edge edge;
    double upper{std::numeric_limits<double>::infinity()};  // the landing stays short of the next edge's lift-off
  };
  const auto needOf = [&](int f) {
    Need need;
    double anchorTime = now, anchorS = 0.0, last = -std::numeric_limits<double>::infinity();
    for (const Step& step : all) {
      if (step.foot == f && step.touchDown >= last) {
        last = step.touchDown;
        anchorTime = std::max(now, release(step, all));
        anchorS = along(f, step.to);
      }
    }
    for (size_t k = 0; k < edges[f].size(); ++k) {
      if (edges[f][k].distance <= anchorS + 1e-3) continue;
      need.valid = true;
      need.edge = edges[f][k];
      need.latest = anchorTime + (liftDistance(edges[f][k]) - anchorS) / v;
      if (k + 1 < edges[f].size()) need.upper = liftDistance(edges[f][k + 1]) - v * s.minStanceTime;
      break;
    }
    return need;
  };

  struct Shape {
    double xyStart, xyEnd;
  };
  // along the track: through most of the swing, up first, forward first, or only after the apex (up, then over: the
  // tire stays behind the hip while it is high, so a high step does not fold the swing leg)
  const std::array<Shape, 4> shapes{{{0.1, 0.75}, {0.3, 0.9}, {0.0, 0.6}, {0.5, 1.0}}};
  int failedReach = 0, failedClearance = 0, failedSpeed = 0, failedLanding = 0;

  for (int count = 0; count < s.maxSteps; ++count) {
    std::array<Need, 2> needs{needOf(0), needOf(1)};
    if (!needs[0].valid && !needs[1].valid) break;
    const int f = !needs[1].valid || (needs[0].valid && needs[0].latest <= needs[1].latest) ? 0 : 1;
    const int o = 1 - f;
    const Need& need = needs[f];
    if (need.latest > now + s.horizon) break;
    // earliest: lead time, after the other tire's last touchdown and this tire's own last stance
    double earliest = now + s.minLeadTime;
    for (const Step& step : all) {
      earliest = std::max(earliest, step.touchDown + (step.foot == f ? s.minStanceTime : s.doubleSupportTime));
    }
    // The second step of a pair: the other tire's last step pinned this one, which has not stepped since. It lifts as
    // soon as the double support allows and lands beside the first, where the base is caught.
    // (or landed already: it has left the schedule)
    std::optional<Step> pairFirst;
    if (in.landed[o] && in.landed[o]->pinsOther) pairFirst = in.landed[o];
    for (const Step& step : all) {
      if (step.foot == o && step.pinsOther && (!pairFirst || step.liftOff > pairFirst->liftOff)) pairFirst = step;
    }
    if (pairFirst && in.landed[f] && in.landed[f]->liftOff >= pairFirst->liftOff - 1e-6) pairFirst.reset();
    for (const Step& step : all) {
      if (pairFirst && step.foot == f && step.liftOff >= pairFirst->liftOff - 1e-6) pairFirst.reset();
    }
    double liftOff = pairFirst ? earliest : std::max(earliest, need.latest);
    const double tau = std::sqrt(std::max(baseHeight, 0.1) / 9.81);
    if (pairFirst) {  // and once the base's capture point has passed the first landing
      const double pace = std::max(in.commandSpeed, s.minSpeed);
      const bool landed = now >= pairFirst->touchDown;
      const double first = landed ? in.tires[o].dot(u) : pairFirst->to.dot(u);
      const double ahead = landed ? 0.0 : pairFirst->touchDown - now;
      const double capture = in.base.dot(u) + in.baseSpeed * (ahead + tau);
      liftOff = std::max(liftOff, now + ahead + std::max(0.0, first + s.captureMargin - capture) / pace);
    }
    // The last plan's step at this edge keeps its lift-off and swing time while they are feasible and within
    // timingTolerance of the fresh choice: a mode schedule that moved at every plan (the lift-off follows the measured
    // speed) kept one SQP iteration per solve from converging. Otherwise the fresh timing.
    const Step* previous = nullptr;
    for (const Step& step : in.previous) {
      const double at = (step.edgePoint - in.tires[f]).dot(u);
      if (step.foot == f && std::abs(at - need.edge.distance) < 0.03) previous = &step;
    }
    const double freshLiftOff = liftOff;
    const bool keep = previous && std::abs(previous->liftOff - freshLiftOff) <= s.timingTolerance &&
                      previous->liftOff >= earliest - 1e-6;
    struct Best {
      bool found{false};
      double cost{std::numeric_limits<double>::infinity()};
      Step step;
    };
    Best best;
    for (int attempt = keep ? 0 : 1; attempt < 2 && !best.found; ++attempt) {
      liftOff = attempt == 0 ? previous->liftOff : freshLiftOff;
      const double onlyT = attempt == 0 ? previous->touchDown - previous->liftOff : -1.0;  // the previous swing time
      // The first step of a pair: the other tire would reach its own edge before it could step after this one, so it
      // stands (where it is, or at its own lift-off point) and the base vaults over it during this swing.
      const bool pins =
          !pairFirst && needs[o].valid && needs[o].latest < liftOff + s.maxSwingTime + s.doubleSupportTime;
      double pivot = 0.0;  // the standing tire, along the other track
      if (pins) pivot = std::min(tireAt(o, liftOff, all).s, liftDistance(needs[o].edge));
      const Eigen::Vector2d otherPoint = in.tires[o] + pivot * u;
      // where the landing should be: for a pair's first step, under the base at touchdown (the base at its pace: the
      // shortest step it vaults over, so the tire left below stands no farther behind than that); for its second, under
      // the base too but not short of the first, so the tires leapfrog; under the hip when the other tire rolls on
      const auto target = [&](double td) {
        const double base = in.base.dot(u) + v * (td - now) - in.tires[f].dot(u);
        if (pairFirst) return std::max(along(f, pairFirst->to), base);  // past the first: the tires leapfrog
        if (pins) return base;
        return hipAt(f, td, all).x();
      };

      Best relaxed;
      const auto optimize = [&](double liftOff, double deadline) {
        Best best;
        const TireState lift = tireAt(f, liftOff, all);
        const double se = need.edge.distance;
        // a late tire has stalled against the riser rather than rolled into it
        const double stall = need.edge.rise > 0.0 ? se - riserReach(need.edge.rise, r) - 0.005 : se;
        const double sl = std::min(lift.s, stall);
        const double gl = sl < lift.s ? profiles[f].at(sl) : lift.ground;
        const double first = se + (need.edge.rise > 0.0 ? 0.0 : riserReach(-need.edge.rise, r)) + s.landingMargin;
        bool anyLanding = false;
        for (double sd = std::max(first, sl + 0.02); sd <= first + 0.3 + 1e-9; sd += 0.02) {
          if (sd > need.upper && sd > first + 1e-9) break;
          if (!profiles[f].flatAround(sd, s.landingMargin)) continue;
          anyLanding = true;
          const double gd = profiles[f].at(sd);
          for (double T = s.minSwingTime; T <= s.maxSwingTime + 1e-9; T += 0.05) {
            if (onlyT > 0.0 && std::abs(T - onlyT) > 1e-3) continue;
            const double td = liftOff + T;
            if (td > deadline + 1e-9) break;
            for (const Shape& shape : shapes) {
              // the lowest apex that clears the profile along the path: the swing with its apex lowered by the
              // clearance stays above the ground, so the margin grows with the apex's share b of the height
              const auto pathS = [&](double phase) {
                return sl + (sd - sl) * smoothstep((phase - shape.xyStart) / (shape.xyEnd - shape.xyStart));
              };
              double zm = std::max(gl, gd) + s.clearance;
              bool clear = true;
              for (double phase = 0.02; phase < 0.99 && clear; phase += 0.02) {
                const double need_z = profiles[f].at(pathS(phase));
                if (!std::isfinite(need_z)) continue;  // unknown ground is no obstacle we know of
                const double t = phase < 0.5 ? phase / 0.5 : (phase - 0.5) / 0.5;
                const double h00 = 2 * t * t * t - 3 * t * t + 1, h01 = -2 * t * t * t + 3 * t * t;
                const double a = phase < 0.5 ? h00 * gl : h01 * gd;
                const double b = phase < 0.5 ? h01 : h00;
                if (b > 1e-3) {
                  zm = std::max(zm, (need_z - a) / b + s.clearance);
                } else if (a < need_z - s.cornerTolerance) {
                  clear = false;
                }
              }
              if (!clear) {
                ++failedClearance;
                continue;
              }
              // peak tire speeds: a cubic's is 1.5 times its mean, smoothstep's too
              const double vz = 1.5 * std::max(zm - gl, zm - gd) / (0.5 * T);
              const double vs = 1.5 * std::abs(sd - sl) / ((shape.xyEnd - shape.xyStart) * T);
              if (vz > s.maxFootSpeed || vs > s.maxFootSpeed + v) {
                ++failedSpeed;
                continue;
              }
              Step step;
              step.foot = f;
              step.liftOff = liftOff;
              step.touchDown = td;
              step.from = in.tires[f] + sl * u;
              step.to = in.tires[f] + sd * u;
              step.edge = need.edge;
              step.edgePoint = in.tires[f] + se * u;
              step.liftOffHeight = gl;
              step.landingHeight = gd;
              step.apex = zm - std::max(gl, gd);
              step.xyStart = shape.xyStart;
              step.xyEnd = shape.xyEnd;
              step.waitFrom = pairFirst ? pairFirst->liftOff : 1e30;
              step.holdUntil = td + s.stanceHoldTime;
              step.pinsOther = pins;
              step.otherPoint = otherPoint;
              const double landingTarget = target(td);
              const double stepCost = s.swingTimeCost * T + s.apexCost * step.apex +
                                      s.landingCost * (sd - landingTarget) * (sd - landingTarget);
              // the base's move: before the swing's apex, over the swing, or after its apex into the double support
              // a pair's first step may also leave its rise to the second tire's swing: the base stays low while the
              // tire left below still stands
              const double next = td + s.doubleSupportTime;
              const std::array<std::array<double, 2>, 4> windows{{{liftOff - s.preLiftTime, liftOff + 0.5 * T},
                                                                  {liftOff, td},
                                                                  {liftOff + 0.5 * T, next},
                                                                  {td, next + s.maxSwingTime}}};
              const size_t windowCount = std::abs(gd - gl) < 1e-3 ? 1 : (pins ? 4 : 3);
              for (size_t w = 0; w < windowCount; ++w) {
                step.liftStart = std::max(windows[w][0], now);
                step.liftEnd = std::max(windows[w][1], step.liftStart + 0.05);
                const double baseSpeed = 0.75 * std::abs(gd - gl) / (step.liftEnd - step.liftStart);
                const double cost = stepCost + s.liftSpeedCost * baseSpeed * baseSpeed;
                if (cost >= best.cost) continue;
                // both legs within reach along the swing and the base's move, the base at its planned height
                std::vector<Step> withStep = all;
                withStep.push_back(step);
                // and, for a pair's first step, when the standing tire lifts after it
                std::array<double, 8> times{};
                for (int k = 0; k < 5; ++k) times[k] = liftOff + 0.25 * k * T;
                times[5] = step.liftStart;
                times[6] = step.liftEnd;
                times[7] = pins ? next : td;
                bool reach = true;
                for (const double t : times) {
                  for (int g = 0; g < 2 && reach; ++g) {
                    if (g == f && t >= liftOff && t <= td) {
                      const double phase = (t - liftOff) / T;
                      reach = legOk(hipAt(f, t, withStep), pathS(phase), swingHeight(phase, gl, gd, zm), true);
                      continue;
                    }
                    const TireState tire = tireAt(g, t, withStep);
                    if (!tire.swinging) reach = legOk(hipAt(g, t, withStep), tire.s, tire.ground, false);
                  }
                  if (!reach) break;
                }
                if (!reach) {
                  ++failedReach;
                  // a pair's second tire stands behind the edge and must step: the cheapest step out of reach is kept
                  if (pairFirst && cost < relaxed.cost) {
                    relaxed.found = true;
                    relaxed.cost = cost;
                    relaxed.step = step;
                  }
                  continue;
                }
                best.found = true;
                best.cost = cost;
                best.step = step;
              }
            }
          }
        }
        if (!anyLanding) ++failedLanding;
        return best;
      };

      // As late as the edge allows (the pair's second step: as soon as the double support allows).
      best = optimize(liftOff, std::numeric_limits<double>::infinity());
      if (!best.found && relaxed.found && attempt == 1) {
        best = relaxed;
        result.relaxed = true;
      }
    }
    if (!best.found) {
      result.blocked = true;
      result.blockedDistance = (liftDistance(need.edge) - tireAt(f, now, all).s);
      char detail[256];
      std::snprintf(detail, sizeof(detail),
                    " (swing short %d long %d, stance short %d long %d); %s tire at %.3f, edge %.3f m at %.3f, "
                    "base %+.3f from the tires, height %.3f, speed %.2f",
                    failedLeg[0], failedLeg[1], failedLeg[2], failedLeg[3], f == 0 ? "left" : "right",
                    tireAt(f, now, all).s, need.edge.rise, need.edge.distance, baseOffset, baseHeight, v);
      result.reason = "no feasible step: landing " + std::to_string(failedLanding) + ", clearance " +
                      std::to_string(failedClearance) + ", speed " + std::to_string(failedSpeed) + ", reach " +
                      std::to_string(failedReach) + detail;
      break;
    }
    Step chosen = best.step;
    chosen.late = !pairFirst && chosen.liftOff > need.latest + 1e-6;
    all.push_back(chosen);
    result.steps.push_back(chosen);
  }
  std::sort(result.steps.begin(), result.steps.end(),
            [](const Step& a, const Step& b) { return a.liftOff < b.liftOff; });

  // Each tire's treads: before each of its steps up to the stop before that step's edge, after it from landingMargin
  // past that edge, the last one up to the stop before the next edge on the track. A swing of another gait (no edge)
  // crosses terrain the planner did not look at: that tire gets none.
  const double unbounded = 1e3;
  for (int f = 0; f < 2; ++f) {
    std::vector<const Step*> own;
    bool foreign = false;
    for (const Step& step : all) {
      if (step.foot != f) continue;
      own.push_back(&step);
      foreign = foreign || step.edge.rise == 0.0;
    }
    if (foreign) continue;
    std::sort(own.begin(), own.end(), [](const Step* a, const Step* b) { return a->liftOff < b->liftOff; });
    const double origin = in.tires[f].dot(u);
    const auto stopBefore = [&](double e, double rise) { return e - (rise > 0.0 ? riserReach(rise, r) : 0.0) -
                                                                s.regionMargin; };
    double start = now - 1.0, lo = -unbounded, crossed = -unbounded;
    // the tread it stands on since its last step (one along the direction of travel), from where it landed if short
    if (in.landed[f] && (in.landed[f]->to - in.landed[f]->from).dot(u) > 0.0) {
      const Step& step = *in.landed[f];
      const double e = step.edgePoint.dot(u);
      lo = std::min(e + (step.edge.rise > 0.0 ? 0.0 : riserReach(-step.edge.rise, r)) + s.landingMargin,
                    step.to.dot(u) - s.regionMargin);
      crossed = e;
    }
    // Standing still while the other tire is about to step or in the air: from liftOffHoldTime before its lift-off
    // to its touchdown (for its pair step, on to this tire's own lift-off), this tire's tread is standMargin to either
    // side of where it was when that began (in.history; on one tire, rolling it turns the base), or of its stand point
    // if it lags it. For liftOffHoldTime before its own lift-off it rolls on to its lift-off point but not back.
    struct Stand {
      double start, end, lo, hi;
    };
    std::vector<Stand> stands;
    // along the track, where this tire was at t (from in.history), or will be: where it is now plus its planned
    // rolling, or its planned landing if it lands before t (a landed tire stands where it landed, short or long of
    // the plan)
    const auto at = [&](double t) {
      if (t >= now) {
        const bool lands = std::any_of(own.begin(), own.end(), [&](const Step* step) {
          return step->touchDown > now && step->touchDown <= t;
        });
        return origin + tireAt(f, t, all).s - (lands ? 0.0 : tireAt(f, now, all).s);
      }
      Eigen::Vector2d p = in.tires[f];
      for (const auto& [time, tires] : in.history) {
        if (time > t) break;
        p = tires[f];
      }
      return p.dot(u);
    };
    const auto stand = [&](double start, double end, double point) {
      const double where = at(start);
      stands.push_back({start, end, std::min(point, where) - s.standMargin, std::max(point, where) + s.standMargin});
    };
    for (const Step& step : all) {
      const double from = step.liftOff - s.liftOffHoldTime;
      if (step.foot == f) {
        stands.push_back({from, step.liftOff,
                          std::min(step.from.dot(u) - v * s.liftOffHoldTime, at(from)) - s.standMargin, unbounded});
        continue;
      }
      double end = step.touchDown;
      if (step.pinsOther) {
        end = 1e30;
        for (const Step* own_step : own) {
          if (own_step->liftOff > step.liftOff) end = std::min(end, own_step->liftOff);
        }
      }
      stand(from, end, step.pinsOther ? step.otherPoint.dot(u) : at(from));
    }
    if (in.landed[1 - f] && in.landed[1 - f]->pinsOther) {  // the other tire's pair step landed: this one stands
      double end = 1e30;
      for (const Step* own_step : own) end = std::min(end, own_step->liftOff);
      stand(in.landed[1 - f]->liftOff, end, in.landed[1 - f]->otherPoint.dot(u));
    }
    // a tread [t0, t1] with [lo, hi], cut where the stands begin and end, each piece narrowed by the stands over it
    const auto emit = [&](double t0, double t1, double low, double high) {
      std::vector<double> cuts{t0, t1};
      for (const Stand& stand : stands) {
        for (const double t : {stand.start, stand.end}) {
          if (t > t0 && t < t1) cuts.push_back(t);
        }
      }
      std::sort(cuts.begin(), cuts.end());
      for (size_t k = 0; k + 1 < cuts.size(); ++k) {
        if (cuts[k + 1] <= cuts[k] + 1e-9) continue;
        double pieceLo = low, pieceHi = high;
        for (const Stand& stand : stands) {
          if (stand.start <= cuts[k] + 1e-9 && stand.end >= cuts[k + 1] - 1e-9) {
            pieceLo = std::max(pieceLo, stand.lo);
            pieceHi = std::min(pieceHi, stand.hi);
          }
        }
        if (pieceLo < pieceHi && (pieceLo > -unbounded || pieceHi < unbounded)) {
          result.regions[f].push_back({cuts[k], cuts[k + 1], pieceLo, pieceHi});
        }
      }
    };
    for (const Step* step : own) {
      const double e = step->edgePoint.dot(u);
      if (step->liftOff > start) emit(start, step->liftOff, lo, stopBefore(e, step->edge.rise));
      lo = e + (step->edge.rise > 0.0 ? 0.0 : riserReach(-step->edge.rise, r)) + s.landingMargin;
      start = step->touchDown;
      crossed = e;
    }
    double hi = unbounded;
    for (const Edge& edge : edges[f]) {
      if (origin + edge.distance <= crossed + s.edgeBaseline) continue;  // the edge last stepped over, mapped again
      hi = stopBefore(origin + edge.distance, edge.rise);
      break;
    }
    emit(start, now + unbounded, lo, hi);
  }
  return result;
}

}  // namespace ocs2::humanoid
