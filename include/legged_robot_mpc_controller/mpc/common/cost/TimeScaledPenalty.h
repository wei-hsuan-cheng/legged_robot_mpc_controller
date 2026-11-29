#pragma once

#include <functional>
#include <memory>
#include <ocs2_core/penalties/penalties/PenaltyBase.h>

namespace ocs2::humanoid {

/** Scale an existing OCS2 penalty and both derivatives by the same positive, time-only factor. */
class TimeScaledPenalty final : public PenaltyBase {
 public:
  TimeScaledPenalty(std::unique_ptr<PenaltyBase> penalty, std::function<scalar_t(scalar_t)> scale)
      : penalty_(std::move(penalty)), scale_(std::move(scale)) {}
  TimeScaledPenalty(const TimeScaledPenalty& other) : penalty_(other.penalty_->clone()), scale_(other.scale_) {}
  TimeScaledPenalty* clone() const override { return new TimeScaledPenalty(*this); }
  std::string name() const override { return "TimeScaled" + penalty_->name(); }
  scalar_t getValue(scalar_t t, scalar_t h) const override { return scale_(t)*penalty_->getValue(t, h); }
  scalar_t getDerivative(scalar_t t, scalar_t h) const override { return scale_(t)*penalty_->getDerivative(t, h); }
  scalar_t getSecondDerivative(scalar_t t, scalar_t h) const override { return scale_(t)*penalty_->getSecondDerivative(t, h); }
  void setParameters(const vector_t& p) override { penalty_->setParameters(p); }
  void getParameters(vector_t& p) const override { penalty_->getParameters(p); }
 private:
  std::unique_ptr<PenaltyBase> penalty_;
  std::function<scalar_t(scalar_t)> scale_;
};

}  // namespace ocs2::humanoid
