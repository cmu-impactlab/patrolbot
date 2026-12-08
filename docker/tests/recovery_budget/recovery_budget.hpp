#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>

namespace patrolbot::offline
{

// A caller must bind action IDs and odometry origin from trusted ownership and
// acquisition evidence. The offline fixture supplies them synthetically.
class RecoveryBudget
{
public:
  using GoalId = std::array<std::uint8_t, 16>;
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;

  struct Progress
  {
    GoalId navigation;
    GoalId follow_path;
    std::uint64_t origin;
    Time acquired;
    double x;
    double y;
  };

  explicit RecoveryBudget(Clock::duration allowance)
  : allowance_(allowance) {}

  void select_navigation(const GoalId & navigation)
  {
    if (navigation != navigation_) {
      navigation_ = navigation;
      deadline_.reset();
      stop_following();
    }
  }

  void progress_failed(const GoalId & navigation, Time now)
  {
    if (navigation == GoalId{} || navigation != navigation_) {
      return;
    }

    stop_following();
    if (!deadline_) {
      deadline_ = now + allowance_;
    }
  }

  bool expired(Time now) const
  {
    return deadline_ && now >= *deadline_;
  }

  void start_following(
    const GoalId & navigation, const GoalId & child, std::uint64_t origin, Time now,
    bool uninterrupted_replan = false)
  {
    if (navigation != navigation_ || navigation == GoalId{} || child == GoalId{} ||
      origin == 0 || (child == child_ && origin == origin_))
    {
      return;
    }

    if (!uninterrupted_replan || child_ == GoalId{} || origin != origin_) {
      clear_progress();
    }
    child_ = child;
    origin_ = origin;
    from_ = now;
  }

  void stop_following()
  {
    child_ = {};
    origin_ = 0;
    clear_progress();
  }

  bool observe_progress(const Progress & sample, Time now)
  {
    using namespace std::chrono_literals;
    if (!deadline_ || expired(now) || child_ == GoalId{} ||
      sample.navigation != navigation_ || sample.follow_path != child_ ||
      sample.origin != origin_ || sample.acquired < from_ || sample.acquired > now ||
      now - sample.acquired > 500ms || !std::isfinite(sample.x) || !std::isfinite(sample.y))
    {
      return false;
    }
    if (last_sample_ && sample.acquired <= *last_sample_) {
      return false;
    }
    if (!last_sample_ || sample.acquired - *last_sample_ > 500ms) {
      baseline_ = sample;
    }
    last_sample_ = sample.acquired;
    const auto displacement = std::hypot(sample.x - baseline_->x, sample.y - baseline_->y);
    if (!std::isfinite(displacement) || displacement < 0.25) {
      return false;
    }

    deadline_.reset();
    clear_progress();
    return true;
  }

private:
  void clear_progress()
  {
    baseline_.reset();
    last_sample_.reset();
  }

  Clock::duration allowance_;
  GoalId navigation_{};
  GoalId child_{};
  std::uint64_t origin_{0};
  Time from_{};
  std::optional<Time> deadline_;
  std::optional<Progress> baseline_;
  std::optional<Time> last_sample_;
};

}  // namespace patrolbot::offline
