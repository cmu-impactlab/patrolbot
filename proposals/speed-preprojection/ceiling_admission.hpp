// OFFLINE proposal copy: no ROS endpoint, transport, or motion producer.
#ifndef PATROLBOT_NAVIGATION_CEILING_ADMISSION_HPP_
#define PATROLBOT_NAVIGATION_CEILING_ADMISSION_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>

namespace patrolbot::ceiling
{
struct Caps
{
  double linear;
  double angular;
};

inline bool within(Caps value, Caps bound)
{
  return std::isfinite(value.linear) && std::isfinite(value.angular) &&
         value.linear >= 0 && value.angular >= 0 &&
         value.linear <= bound.linear && value.angular <= bound.angular;
}

// Each ingress must reserve BEFORE accepting work, including accepted goals
// whose handles are not installed yet. These are owners, never topic samples.
enum class Owner {Bt, FollowPath, Manual, Recovery, Undock, Configuration, Count};

class CeilingAdmission
{
  struct Identity {};

public:
  // Opaque, process-local capabilities. A retained stale token prevents address
  // reuse; tokens from another consumer or lifecycle cannot become current.
  using Token = std::shared_ptr<const Identity>;
  using Clock = std::chrono::steady_clock;
  using ReadClock = Clock::time_point (*)();
  struct Receipt
  {
    Token session;
    Caps caps;
  };

  explicit CeilingAdmission(
    bool enabled = false, Caps commissioned = {0.26, 0.70}, Caps startup = {0.22, 0.70},
    ReadClock now = &Clock::now)
  : enabled_(enabled), commissioned_(commissioned), startup_(startup), now_(now), selected_(startup)
  {
    if (!now_ || !within(commissioned, {0.26, 0.70}) || !within(startup, commissioned)) {
      throw std::invalid_argument("invalid ceiling clock or bounds");
    }
  }

  bool activate()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (active_ || !leases_.empty()) {return false;}
    active_ = true;
    return true;
  }

  // Call before lifecycle drain/cleanup. Late commits fail at this consumer;
  // active snapshots become unreadable. Old leases still require real drain.
  void deactivate()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    active_ = false;
    retire_locked();
    ingresses_.fill(nullptr);
  }

  // Only a trusted ingress that actually calls enter()/leave() may attach.
  // Attaching based on idle/status observations violates this API's contract.
  Token attach(Owner owner)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    auto index = static_cast<std::size_t>(owner);
    if (!active_ || index >= ingresses_.size() || ingresses_[index]) {return {};}
    return ingresses_[index] = fresh();
  }

  bool detach(Token ingress)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    auto found = std::find(ingresses_.begin(), ingresses_.end(), ingress);
    if (!ingress || found == ingresses_.end()) {return false;}
    found->reset();
    retire_locked();
    return true;
  }

  // BT and its child FollowPath may overlap. Every owner blocks WRITES, rather
  // than changing existing arbitration between motion/configuration owners.
  Token enter(Token ingress, Token parent = {})
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!active_ || !registered(ingress) || orphaned()) {return {};}
    expire_pending_locked(now_());
    auto caps = selected_;
    const auto bt = ingresses_[static_cast<std::size_t>(Owner::Bt)];
    const auto follow = ingresses_[static_cast<std::size_t>(Owner::FollowPath)];
    if (parent) {
      auto found = leases_.find(parent);
      if (ingress != follow || found == leases_.end() || !bt ||
        found->second.ingress != bt) {return {};}
      caps = found->second.caps;
    } else if (ingress == follow && std::any_of(
        leases_.begin(), leases_.end(), [&](const auto & entry) {
          return bt && entry.second.ingress == bt;
        }))
    {
      // A child must inherit the accepted BT goal, even across retirement.
      // Missing genuine parent identity is unavailable, never inferred.
      return {};
    }
    auto lease = fresh();
    leases_.emplace(lease, Lease{ingress, caps});
    // A prepared ceiling write is optional. An existing command path must
    // not wait for a remote receipt or disconnect to acquire its lease.
    pending_.reset();
    return lease;
  }

  bool leave(Token lease)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    return leases_.erase(lease) == 1;
  }

  // Only the native controller's admitted goal token can read its snapshot.
  // The caller must use this before collision projection, under its compute
  // and lifecycle lock; this method does not publish or authorize any motion.
  std::optional<Caps> goal_caps(Token lease) const
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    auto found = leases_.find(lease);
    if (!active_ || orphaned() || found == leases_.end() || !registered(found->second.ingress) ||
      found->second.ingress != ingresses_[static_cast<std::size_t>(Owner::FollowPath)])
    {
      return std::nullopt;
    }
    return found->second.caps;
  }

  // OFFLINE seam: retain the admission/lifecycle lock through final compute,
  // projection and synthetic publication. Callbacks must not reenter this object
  // or enqueue deferred publication. Session retirement preserves admitted caps.
  template<typename Cycle>
  bool with_goal_caps(Token lease, Cycle && cycle) const
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto found = leases_.find(lease);
    if (!available() || orphaned() || found == leases_.end() ||
      found->second.ingress != ingresses_[static_cast<std::size_t>(Owner::FollowPath)])
    {
      return false;
    }
    // This synthetic consumer refuses ambiguous/competing motion ownership.
    for (const auto & entry : leases_) {
      if (entry.first != lease &&
        entry.second.ingress != ingresses_[static_cast<std::size_t>(Owner::Bt)])
      {
        return false;
      }
    }
    return cycle(found->second.caps);
  }

  // Called by a future authenticated local adapter, never by a public service.
  // Session replacement atomically retires a dispatched but uncommitted write.
  Token connect()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!available()) {return {};}
    retire_locked();
    return session_ = fresh();
  }

  // Retirement does not wait for a canceled RPC, action drain, or idle. If a
  // commit won the mutex first, reset next-goal state without raising a goal's
  // captured caps. A later commit cannot resurrect the retired selection.
  bool retire(Token session)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!session || session != session_) {return false;}
    retire_locked();
    return true;
  }

  // Stage one write while idle. Commit can win only if no owner entered and
  // the session is still current and within a trusted local deadline.
  Token prepare(Token session, Caps request, Clock::time_point deadline)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto now = now_();
    expire_pending_locked(now);
    if (!available() || !session || session != session_ || pending_ ||
      !leases_.empty() || now >= deadline || !within(request, commissioned_))
    {
      return {};
    }
    auto ticket = fresh();
    pending_ = Pending{ticket, session, request, deadline};
    return ticket;
  }

  // This IS the consumer field mutation and atomic readback, not a callback
  // dispatch followed by an unchecked/deferred external parameter write.
  std::optional<Receipt> commit(Token ticket)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    expire_pending_locked(now_());
    if (!available() || !ticket || !pending_ || ticket != pending_->ticket ||
      pending_->session != session_ || !leases_.empty())
    {
      return std::nullopt;
    }
    selected_ = pending_->caps;
    pending_.reset();
    return Receipt{session_, selected_};
  }

private:
  struct Lease {Token ingress; Caps caps;};
  struct Pending {Token ticket; Token session; Caps caps; Clock::time_point deadline;};
  static Token fresh() {return std::make_shared<const Identity>();}

  bool registered(const Token & ingress) const
  {
    return ingress && std::find(ingresses_.begin(), ingresses_.end(), ingress) != ingresses_.end();
  }

  bool available() const
  {
    return enabled_ && active_ && std::all_of(
      ingresses_.begin(), ingresses_.end(), [](const auto & ingress) {return bool(ingress);});
  }

  bool orphaned() const
  {
    return std::any_of(leases_.begin(), leases_.end(), [&](const auto & entry) {
        return !registered(entry.second.ingress);
      });
  }

  void expire_pending_locked(Clock::time_point now)
  {
    if (pending_ && now >= pending_->deadline) {
      retire_locked();
    }
  }

  void retire_locked()
  {
    session_.reset();
    pending_.reset();
    selected_ = startup_;
  }

  mutable std::mutex mutex_;
  const bool enabled_;
  const Caps commissioned_;
  const Caps startup_;
  const ReadClock now_;
  Caps selected_;
  bool active_ = false;
  std::array<Token, static_cast<std::size_t>(Owner::Count)> ingresses_{};
  std::map<Token, Lease, std::owner_less<Token>> leases_;
  Token session_;
  std::optional<Pending> pending_;
};
}  // namespace patrolbot::ceiling
#endif  // PATROLBOT_NAVIGATION_CEILING_ADMISSION_HPP_
