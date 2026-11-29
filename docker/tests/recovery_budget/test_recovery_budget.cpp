#include "recovery_budget.hpp"

#include <cassert>
#include <limits>

using namespace std::chrono_literals;
using patrolbot::offline::RecoveryBudget;

namespace
{
constexpr RecoveryBudget::GoalId navigation{1};
constexpr RecoveryBudget::GoalId next_navigation{2};
constexpr RecoveryBudget::GoalId first_path{3};
constexpr RecoveryBudget::GoalId second_path{4};
constexpr RecoveryBudget::Time zero{};

void frozen_navigation_expires_without_extending_on_retry()
{
  RecoveryBudget policy(60s);
  policy.select_navigation(navigation);
  assert(!policy.expired(zero + 1h));
  policy.progress_failed(next_navigation, zero);
  assert(!policy.expired(zero + 60s));
  policy.progress_failed(navigation, zero + 10s);
  policy.progress_failed(navigation, zero + 30s);
  assert(!policy.expired(zero + 69s));
  assert(policy.expired(zero + 70s));

  policy.select_navigation(navigation);
  assert(policy.expired(zero + 71s));
  policy.select_navigation(next_navigation);
  policy.progress_failed(navigation, zero + 72s);
  assert(!policy.expired(zero + 1h));
}

void measured_progress_renews_only_during_continuous_follow_path()
{
  RecoveryBudget policy(60s);
  policy.select_navigation(navigation);
  policy.progress_failed(navigation, zero);
  policy.start_following(navigation, first_path, 1, zero + 4s);
  assert(!policy.observe_progress({navigation, first_path, 1, zero + 4100ms, 0, 0}, zero + 4100ms));
  assert(!policy.observe_progress({navigation, first_path, 1, zero + 4500ms, .08, 0}, zero + 4500ms));
  assert(!policy.observe_progress({navigation, first_path, 1, zero + 4900ms, .16, 0}, zero + 4900ms));
  policy.start_following(navigation, second_path, 1, zero + 5100ms, true);
  assert(!policy.observe_progress({navigation, first_path, 1, zero + 5200ms, 1, 0}, zero + 5200ms));
  assert(policy.observe_progress({navigation, second_path, 1, zero + 5300ms, .25, 0}, zero + 5300ms));
  assert(!policy.expired(zero + 1h));

  policy.progress_failed(navigation, zero + 5min);
  assert(!policy.expired(zero + 359s));
  assert(policy.expired(zero + 6min));
}

void recovery_motion_and_unqualified_measurements_cannot_renew()
{
  RecoveryBudget policy(60s);
  policy.select_navigation(navigation);
  policy.progress_failed(navigation, zero);
  policy.start_following(navigation, first_path, 1, zero + 4s);
  assert(!policy.observe_progress({navigation, first_path, 1, zero + 4100ms, 0, 0}, zero + 4100ms));
  policy.stop_following();
  assert(!policy.observe_progress({navigation, first_path, 1, zero + 4300ms, .5, 0}, zero + 4300ms));

  policy.start_following(navigation, second_path, 2, zero + 5s);
  assert(!policy.observe_progress({navigation, second_path, 2, zero + 5100ms, 1, 0}, zero + 5100ms));
  assert(!policy.observe_progress({navigation, second_path, 1, zero + 5200ms, 2, 0}, zero + 5200ms));
  assert(!policy.observe_progress({next_navigation, second_path, 2, zero + 5200ms, 2, 0}, zero + 5200ms));
  assert(!policy.observe_progress({navigation, second_path, 2, zero + 5200ms, 2, 0}, zero + 5800ms));
  assert(!policy.observe_progress({navigation, second_path, 2, zero + 5300ms, 2, 0}, zero + 5200ms));
  assert(!policy.observe_progress({navigation, second_path, 2, zero + 5100ms, 2, 0}, zero + 5200ms));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  assert(!policy.observe_progress({navigation, second_path, 2, zero + 5300ms, nan, 0}, zero + 5300ms));
  assert(!policy.observe_progress({navigation, second_path, 2, zero + 5800ms, 2, 0}, zero + 5800ms));
  // An authoritative origin change invalidates the baseline even if the
  // same FollowPath is still active and the caller reports a replan.
  policy.start_following(navigation, second_path, 3, zero + 5900ms, true);
  assert(!policy.observe_progress({navigation, second_path, 2, zero + 6s, 3, 0}, zero + 6s));
  assert(!policy.observe_progress({navigation, second_path, 3, zero + 6s, 10, 0}, zero + 6s));
  assert(!policy.observe_progress({navigation, second_path, 3, zero + 60s, 12, 0}, zero + 60s));
  assert(policy.expired(zero + 60s));
}
}  // namespace

int main()
{
  frozen_navigation_expires_without_extending_on_retry();
  measured_progress_renews_only_during_continuous_follow_path();
  recovery_motion_and_unqualified_measurements_cannot_renew();
}
