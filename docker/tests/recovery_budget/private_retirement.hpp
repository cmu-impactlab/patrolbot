#pragma once

#include "recovery_budget.hpp"

#include <algorithm>
#include <stdexcept>
#include <fcntl.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <unistd.h>

namespace patrolbot::offline
{
// Possession of an inherited, unnamed socketpair endpoint is the capability.
class PrivateRetirement
{
public:
  explicit PrivateRetirement(int inherited)
  {
    sockaddr_storage address{};
    socklen_t length = sizeof(address);
    int type = 0;
    socklen_t type_length = sizeof(type);
    if (getsockname(inherited, reinterpret_cast<sockaddr *>(&address), &length) != 0 ||
      address.ss_family != AF_UNIX || length != sizeof(sa_family_t) ||
      getsockopt(inherited, SOL_SOCKET, SO_TYPE, &type, &type_length) != 0 ||
      type != SOCK_SEQPACKET)
    {
      throw std::runtime_error("Retirement requires an inherited unnamed Unix seqpacket socket");
    }
    fd_ = fcntl(inherited, F_DUPFD_CLOEXEC, 0);
    if (fd_ < 0) {
      throw std::runtime_error("Cannot retain retirement capability");
    }
  }

  ~PrivateRetirement() { close(fd_); }
  PrivateRetirement(const PrivateRetirement &) = delete;
  PrivateRetirement & operator=(const PrivateRetirement &) = delete;

  bool confirm(const RecoveryBudget::GoalId & parent)
  {
    if (parent == RecoveryBudget::GoalId{}) {
      return false;
    }
    if (parent != parent_) {
      if (getrandom(request_.data() + 17, 16, 0) != 16) {
        return false;
      }
      parent_ = parent;
      sent_ = confirmed_ = false;
      request_[0] = 'R';
      std::copy(parent.begin(), parent.end(), request_.begin() + 1);
    }
    if (!sent_) {
      sent_ = send(fd_, request_.data(), request_.size(), MSG_DONTWAIT | MSG_NOSIGNAL) ==
        static_cast<ssize_t>(request_.size());
      return false;
    }
    // One packet per tick bounds work even if a broken peer floods replies.
    std::array<std::uint8_t, 34> reply{};
    const auto size = recv(fd_, reply.data(), reply.size(), MSG_DONTWAIT | MSG_TRUNC);
    if (size == static_cast<ssize_t>(request_.size()) && reply[0] == 'A' &&
      std::equal(request_.begin() + 1, request_.end(), reply.begin() + 1))
    {
      confirmed_ = true;
    }
    return confirmed_;
  }

private:
  int fd_{-1};
  RecoveryBudget::GoalId parent_{};
  std::array<std::uint8_t, 33> request_{};
  bool sent_{false};
  bool confirmed_{false};
};
}  // namespace patrolbot::offline
