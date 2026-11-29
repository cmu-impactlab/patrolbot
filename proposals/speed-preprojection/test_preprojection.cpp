#undef NDEBUG  // Keep assert-based checks active in Release builds too.
#include "preprojection.hpp"

#include <cassert>
#include <future>
#include <iostream>
#include <limits>
#include <thread>

using namespace patrolbot::ceiling;
using Token = CeilingAdmission::Token;

void equal(Caps actual, Caps expected)
{
  assert(std::abs(actual.linear - expected.linear) < 1e-12);
  assert(std::abs(actual.angular - expected.angular) < 1e-12);
}

struct Fixture
{
  CeilingAdmission admission;
  std::array<Token, 6> ingress;
  explicit Fixture(bool enabled = true) : admission(enabled)
  {
    assert(admission.activate());
    for (std::size_t i = 0; i < ingress.size(); ++i) {
      ingress[i] = admission.attach(static_cast<Owner>(i));
      assert(ingress[i]);
    }
  }
  Token enter(Owner owner, Token parent = {})
  {return admission.enter(ingress[static_cast<std::size_t>(owner)], parent);}
  Token select(Caps caps)
  {
    auto session = admission.connect();
    auto ticket = admission.prepare(session, caps,
      CeilingAdmission::Clock::now() + std::chrono::seconds(10));
    assert(ticket && admission.commit(ticket));
    return session;
  }
};

bool cycle(Fixture & f, Token goal, Caps command, Caps expected, bool blocked = false)
{
  int stage = 0;
  bool result = offline_cycle(f.admission, goal,
    [&](Caps) {assert(stage++ == 0); return command;},
    [&](Caps projected) {assert(stage++ == 1); equal(projected, expected); return blocked;},
    [&](Caps published) {assert(stage++ == 2); equal(published, expected);});
  if (result) {assert(stage == 3);}
  return result;
}

void rejected(Fixture & f, Token goal)
{
  assert(!offline_cycle(f.admission, goal,
    [](Caps) -> Caps {assert(false); return {};},
    [](Caps) {assert(false); return false;}, [](Caps) {assert(false);}));
}

int main()
{
  Fixture disabled(false);
  rejected(disabled, disabled.enter(Owner::FollowPath));
  Fixture f;
  auto session = f.select({0.12, 0.40});
  auto parent = f.enter(Owner::Bt);
  assert(!f.enter(Owner::FollowPath));
  auto goal = f.enter(Owner::FollowPath, parent);
  assert(goal);
  assert(cycle(f, goal, {0.24, -0.60}, {0.12, -0.30}));
  assert(cycle(f, goal, {0, -0.70}, {0, -0.40}));
  assert(cycle(f, goal, {0.08, 0.20}, {0.08, 0.20}));
  assert(offline_cycle(f.admission, goal,
    [](Caps snapshot) {equal(snapshot, {0.12, 0.40}); return Caps{0.24, 0.60};},
    [](Caps projected) {equal(projected, {0.12, 0.30}); return false;},
    [](Caps published) {equal(published, {0.12, 0.30});}));
  assert(!cycle(f, goal, {0.24, 0}, {0.12, 0}, true));
  assert(f.admission.retire(session));
  // Socket retirement resets FUTURE goals, never raises an admitted goal.
  assert(cycle(f, goal, {0.24, 0}, {0.12, 0}));
  rejected(f, {});
  rejected(f, session);
  rejected(f, parent);
  Fixture foreign;
  rejected(f, foreign.enter(Owner::FollowPath));
  for (auto owner : {Owner::Manual, Owner::Recovery, Owner::Undock, Owner::Configuration}) {
    auto other = f.enter(owner);
    rejected(f, other);
    rejected(f, goal);
    assert(f.admission.leave(other));
  }
  auto competing = f.enter(Owner::FollowPath, parent);
  rejected(f, goal);
  assert(f.admission.leave(competing));
  for (auto bad : {Caps{-0.1, 0}, Caps{0.260001, 0}, Caps{0, 0.700001},
      Caps{std::numeric_limits<double>::quiet_NaN(), 0},
      Caps{0, std::numeric_limits<double>::infinity()}})
  {
    assert(!offline_cycle(f.admission, goal, [=](Caps) {return bad;},
      [](Caps) {assert(false); return false;}, [](Caps) {assert(false);}));
  }
  assert(f.admission.leave(goal));
  rejected(f, goal);
  assert(f.admission.leave(parent));
  auto next = f.enter(Owner::FollowPath);
  assert(cycle(f, next, {0.26, 0.70}, {0.22, 0.70 * 0.22 / 0.26}));
  f.admission.deactivate();
  rejected(f, next);

  // Every missing registration fails closed, even with an otherwise live goal.
  for (std::size_t i = 0; i < 6; ++i) {
    Fixture missing;
    auto live = missing.enter(Owner::FollowPath);
    assert(missing.admission.detach(missing.ingress[i]));
    rejected(missing, live);
  }
  // Final compute/projection/publish complete under one lifecycle mutex.
  Fixture racing;
  auto live = racing.enter(Owner::FollowPath);
  std::promise<void> in_projection, invalidation_started, release;
  auto released = release.get_future();
  std::thread compute([&] {
      assert(offline_cycle(racing.admission, live, [](Caps) {return Caps{0.26, 0};},
        [&](Caps projected) {
          equal(projected, {0.22, 0});
          in_projection.set_value();
          released.wait();
          return false;
        }, [](Caps published) {equal(published, {0.22, 0});}));
    });
  in_projection.get_future().wait();
  std::thread invalidate([&] {
      invalidation_started.set_value();
      racing.admission.deactivate();
    });
  invalidation_started.get_future().wait();
  release.set_value();
  compute.join();
  invalidate.join();
  rejected(racing, live);

  // A bounded synthetic acceleration/deceleration ramp remains a reduction.
  // This is input-ramp preservation, not a smoother or physical ramp model.
  for (Caps cap : {Caps{0.12, 0.40}, Caps{0.22, 0.70}, Caps{0.26, 0.70},
      Caps{0, 0}, Caps{0, 0.40}, Caps{0.12, 0}})
  {
    Fixture profile;
    profile.select(cap);
    auto g = profile.enter(Owner::FollowPath);
    double previous = 0;
    for (int tick = 0; tick <= 52; ++tick) {
      double x = (tick <= 26 ? tick : 52 - tick) / 100.0;
      Caps expected{std::min(x, cap.linear), 0};
      assert(cycle(profile, g, {x, 0}, expected));
      assert(std::abs(expected.linear - previous) <= 0.010000000001);
      previous = expected.linear;
    }
    assert(cycle(profile, g, {0, -0.70}, {0, -cap.angular}));
    assert(cycle(profile, g, {0, 0.70}, {0, cap.angular}));
  }
  std::cout << "PASS portable OFFLINE seam: ownership, final cap before projection, "
    "collision refusal, lifecycle serialization, profiles/zero/ramp, reverse/other owners\n";
}
