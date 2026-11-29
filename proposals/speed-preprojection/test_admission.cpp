#undef NDEBUG  // Keep the regression assertions active in Release builds.

#include <cassert>
#include <future>
#include <limits>
#include <thread>

#include "ceiling_admission.hpp"

using patrolbot::ceiling::Caps;
using patrolbot::ceiling::CeilingAdmission;
using patrolbot::ceiling::Owner;
using Token = CeilingAdmission::Token;
using Clock = CeilingAdmission::Clock;
constexpr auto no_deadline = Clock::time_point::max();

constexpr std::size_t count = static_cast<std::size_t>(Owner::Count);
constexpr std::size_t bt = static_cast<std::size_t>(Owner::Bt);
constexpr std::size_t follow = static_cast<std::size_t>(Owner::FollowPath);
using Ingresses = std::array<Token, count>;

Ingresses attach_all(CeilingAdmission & consumer)
{
  Ingresses ingresses;
  for (std::size_t i = 0; i < count; ++i) {
    ingresses[i] = consumer.attach(static_cast<Owner>(i));
    assert(ingresses[i]);
  }
  return ingresses;
}

void equal(Caps actual, Caps expected)
{
  assert(actual.linear == expected.linear && actual.angular == expected.angular);
}

Clock::time_point clock_time{};

Clock::time_point fake_now()
{
  return clock_time;
}

void test_deadline()
{
  CeilingAdmission consumer(true, {0.26, 0.70}, {0.22, 0.70}, &fake_now);
  assert(consumer.activate());
  auto ingress = attach_all(consumer);
  auto session = consumer.connect();
  assert(!consumer.prepare(session, {0.12, 0.40}, clock_time));
  const auto interval = std::chrono::milliseconds(100);
  assert(consumer.commit(consumer.prepare(session, {0.12, 0.40}, clock_time + interval)));
  auto deadline = clock_time + interval;
  auto ticket = consumer.prepare(session, {0.08, 0.30}, deadline);
  assert(ticket);
  clock_time = deadline;
  assert(!consumer.commit(ticket));  // The adapter has yet to observe its timeout.
  assert(!consumer.prepare(session, {0.12, 0.40}, clock_time + interval));
  auto goal = consumer.enter(ingress[follow]);
  equal(*consumer.goal_caps(goal), {0.22, 0.70});
  assert(consumer.leave(goal));

  session = consumer.connect();
  assert(consumer.commit(consumer.prepare(session, {0.08, 0.30}, no_deadline)));
  deadline = clock_time + interval;
  ticket = consumer.prepare(session, {0.12, 0.40}, deadline);
  assert(ticket);
  clock_time = deadline;
  goal = consumer.enter(ingress[follow]);  // Admission can see expiry before commit.
  equal(*consumer.goal_caps(goal), {0.22, 0.70});
  assert(!consumer.commit(ticket));
  assert(consumer.leave(goal));
}

int main()
{
  test_deadline();
  // Shipped/default construction cannot admit writes even with all owners.
  CeilingAdmission disabled;
  assert(disabled.activate());
  const auto disabled_ingresses = attach_all(disabled);
  assert(!disabled.connect());
  assert(disabled.enter(disabled_ingresses[follow]));

  // Every missing ingress independently fails closed; lifecycle alone is not proof.
  for (std::size_t missing = 0; missing < count; ++missing) {
    CeilingAdmission incomplete(true);
    assert(!incomplete.connect());
    assert(incomplete.activate());
    for (std::size_t i = 0; i < count; ++i) {
      if (i != missing) {assert(incomplete.attach(static_cast<Owner>(i)));}
    }
    assert(!incomplete.connect());
  }

  CeilingAdmission consumer(true);
  assert(consumer.activate());
  auto ingress = attach_all(consumer);
  assert(!consumer.attach(Owner::Bt));
  assert(!consumer.attach(Owner::Count));
  auto session = consumer.connect();
  assert(session);
  assert(!consumer.prepare({}, {0.12, 0.40}, no_deadline));
  for (Caps bad : {Caps{-0.01, 0.4}, Caps{0.27, 0.4}, Caps{0.2, 0.71},
      Caps{std::numeric_limits<double>::quiet_NaN(), 0.4},
      Caps{0.2, std::numeric_limits<double>::infinity()}})
  {
    assert(!consumer.prepare(session, bad, no_deadline));
  }

  // Accepted-but-uninstalled work at ANY owner closes writer admission.
  for (auto endpoint : ingress) {
    auto accepted = consumer.enter(endpoint);
    assert(accepted);
    assert(!consumer.prepare(session, {0.12, 0.40}, no_deadline));
    assert(!consumer.leave(session));
    assert(consumer.leave(accepted));
    assert(!consumer.leave(accepted));
  }

  // A prepared write must not obstruct an existing command path. Every
  // owner takes precedence over a write that has not yet committed.
  for (auto endpoint : ingress) {
    auto preempted = consumer.prepare(session, {0.12, 0.40}, no_deadline);
    assert(preempted);
    auto owner = consumer.enter(endpoint);
    assert(owner && consumer.leave(owner));
    assert(!consumer.commit(preempted));
  }
  auto ticket = consumer.prepare(session, {0.12, 0.40}, no_deadline);
  assert(ticket);
  assert(!consumer.prepare(session, {0.1, 0.3}, no_deadline));
  assert(!consumer.commit(session));
  auto receipt = consumer.commit(ticket);
  assert(receipt && receipt->session == session);
  equal(receipt->caps, {0.12, 0.40});
  assert(!consumer.commit(ticket));
  auto goal = consumer.enter(ingress[follow]);
  equal(*consumer.goal_caps(goal), receipt->caps);
  assert(!consumer.goal_caps(session));
  assert(consumer.retire(session));
  equal(*consumer.goal_caps(goal), {0.12, 0.40});
  assert(consumer.leave(goal));
  goal = consumer.enter(ingress[follow]);
  equal(*consumer.goal_caps(goal), {0.22, 0.70});
  assert(consumer.leave(goal));

  // Retirement between BT acceptance and child handoff never raises its cap.
  session = consumer.connect();
  assert(consumer.commit(consumer.prepare(session, {0.05, 0.20}, no_deadline)));
  auto parent = consumer.enter(ingress[bt]);
  assert(parent);
  assert(consumer.retire(session));
  assert(!consumer.enter(ingress[follow]));  // Unknown producer/parent fails closed.
  assert(!consumer.enter(ingress[follow], session));
  goal = consumer.enter(ingress[follow], parent);
  assert(goal);
  equal(*consumer.goal_caps(goal), {0.05, 0.20});
  assert(!consumer.goal_caps(parent));
  assert(consumer.leave(parent));
  assert(consumer.leave(goal));

  // Deterministic delayed dispatch: retire at consumer BEFORE the worker commits.
  session = consumer.connect();
  ticket = consumer.prepare(session, {0.0, 0.0}, no_deadline);
  std::promise<void> dispatch;
  auto released = dispatch.get_future();
  auto delayed = std::async(std::launch::async, [&consumer, ticket, &released] {
      released.wait();
      return consumer.commit(ticket);
    });
  assert(consumer.retire(session));
  auto replacement = consumer.connect();
  assert(replacement && replacement != session);
  auto replacement_ticket = consumer.prepare(replacement, {0.08, 0.30}, no_deadline);
  dispatch.set_value();
  assert(!delayed.get());
  assert(!consumer.retire(session)); // Old disconnect cannot retire replacement.
  assert(consumer.commit(replacement_ticket));
  goal = consumer.enter(ingress[follow]);
  equal(*consumer.goal_caps(goal), {0.08, 0.30});
  assert(consumer.leave(goal));

  // Commit-before-disconnect (including a lost receipt) resets next-goal state.
  ticket = consumer.prepare(replacement, {0.0, 0.0}, no_deadline);
  assert(consumer.commit(ticket));
  goal = consumer.enter(ingress[follow]);
  equal(*consumer.goal_caps(goal), {0.0, 0.0});
  assert(consumer.retire(replacement));
  equal(*consumer.goal_caps(goal), {0.0, 0.0});
  assert(consumer.leave(goal));

  // Socket replacement itself retires a pending write, without an old callback.
  session = consumer.connect();
  ticket = consumer.prepare(session, {0.12, 0.40}, no_deadline);
  replacement = consumer.connect();
  assert(replacement && replacement != session);
  assert(!consumer.commit(ticket));
  assert(!consumer.retire(session));
  assert(consumer.commit(consumer.prepare(replacement, {0.12, 0.40}, no_deadline)));

  // Lifecycle loss rejects delayed writes and old output leases; real drain
  // is mandatory before reactivation, even though no receipts will be sent.
  session = consumer.connect();
  ticket = consumer.prepare(session, {0.12, 0.40}, no_deadline);
  consumer.deactivate();
  assert(!consumer.commit(ticket));
  assert(!consumer.connect());
  assert(consumer.activate());
  ingress = attach_all(consumer);
  assert(!consumer.prepare(session, {0.12, 0.40}, no_deadline));
  goal = consumer.enter(ingress[follow]);
  consumer.deactivate();
  assert(!consumer.goal_caps(goal));
  assert(!consumer.activate());
  assert(consumer.leave(goal));
  assert(consumer.activate());
  ingress = attach_all(consumer);

  // Loss of a participating owner retires even an already dispatched write.
  for (std::size_t i = 0; i < count; ++i) {
    session = consumer.connect();
    ticket = consumer.prepare(session, {0.12, 0.40}, no_deadline);
    assert(consumer.detach(ingress[i]));
    assert(!consumer.commit(ticket));
    assert(!consumer.connect());
    assert(!consumer.enter(ingress[i]));
    ingress[i] = consumer.attach(static_cast<Owner>(i));
    assert(ingress[i]);
    assert(!consumer.prepare(session, {0.12, 0.40}, no_deadline));
  }

  // An orphaned accepted owner cannot be hidden by re-registering its ingress.
  parent = consumer.enter(ingress[bt]);
  assert(consumer.detach(ingress[bt]));
  ingress[bt] = consumer.attach(Owner::Bt);
  assert(!consumer.enter(ingress[follow]));
  session = consumer.connect();
  assert(!consumer.prepare(session, {0.12, 0.40}, no_deadline));
  assert(consumer.leave(parent));

  // Deterministically exercise both sides of the admission/write linearization.
  std::promise<void> admit;
  auto admitted = admit.get_future();
  auto writer = std::async(std::launch::async, [&consumer, session, &admitted] {
      admitted.wait();
      return consumer.prepare(session, {0.12, 0.40}, no_deadline);
    });
  goal = consumer.enter(ingress[follow]);
  admit.set_value();
  assert(!writer.get());
  assert(consumer.leave(goal));
  ticket = consumer.prepare(session, {0.12, 0.40}, no_deadline);
  auto entrant = std::async(std::launch::async, [&consumer, &ingress] {
      return consumer.enter(ingress[follow]);
    });
  goal = entrant.get();
  assert(goal);
  equal(*consumer.goal_caps(goal), {0.22, 0.70});
  assert(!consumer.commit(ticket));
  assert(consumer.retire(session));
  assert(consumer.leave(goal));

  // Consumer-instance identity and narrower commissioned bounds are authoritative.
  CeilingAdmission other(true, {0.10, 0.30}, {0.08, 0.20});
  assert(other.activate());
  auto other_ingress = attach_all(other);
  auto other_session = other.connect();
  assert(!other.prepare(session, {0.05, 0.10}, no_deadline));
  assert(!other.enter(ingress[follow]));
  assert(!other.commit(ticket));
  assert(!other.prepare(other_session, {0.12, 0.20}, no_deadline));
  assert(other.commit(other.prepare(other_session, {0.0, 0.0}, no_deadline)));
  equal(*other.goal_caps(other.enter(other_ingress[follow])), {0.0, 0.0});
  bool invalid = false;
  try {CeilingAdmission bad(true, {0.27, 0.70});} catch (const std::invalid_argument &) {
    invalid = true;
  }
  assert(invalid);
}
