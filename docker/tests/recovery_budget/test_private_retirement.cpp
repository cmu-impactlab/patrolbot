#include "private_retirement.hpp"

#include <cassert>

using patrolbot::offline::PrivateRetirement;
using patrolbot::offline::RecoveryBudget;

int main()
{
  int sockets[2];
  assert(socketpair(AF_UNIX, SOCK_SEQPACKET, 0, sockets) == 0);
  PrivateRetirement caller(sockets[0]);
  const RecoveryBudget::GoalId first{1}, next{2};
  std::array<std::uint8_t, 33> old{}, current{};
  auto receive = [&](auto & packet) {
      assert(recv(sockets[1], packet.data(), packet.size(), MSG_DONTWAIT) == 33);
      assert(packet[0] == 'R');
      packet[0] = 'A';
    };
  auto reply = [&](const auto & packet) {
      assert(send(sockets[1], packet.data(), packet.size(), MSG_NOSIGNAL) == 33);
    };
  assert(!caller.confirm({}));
  assert(!caller.confirm(first));
  receive(old);
  assert(std::equal(first.begin(), first.end(), old.begin() + 1));
  assert(!caller.confirm(first));  // Lost acknowledgment cannot complete retirement.
  auto wrong = old;
  wrong[1] = 9;
  reply(wrong);
  assert(!caller.confirm(first));  // Wrong parent, correct token.
  wrong = old;
  wrong[17] ^= 1;
  reply(wrong);
  assert(!caller.confirm(first));  // Same parent, stale/wrong request token.
  assert(!caller.confirm(next));
  receive(current);
  assert(std::equal(next.begin(), next.end(), current.begin() + 1));
  reply(old);
  assert(!caller.confirm(next));  // Late acknowledgment for the old parent.
  reply(current);
  assert(caller.confirm(next));
  assert(caller.confirm(next));
  assert(!caller.confirm(first));  // Even a previously confirmed parent needs a fresh request.
  receive(current);
  reply(old);
  assert(!caller.confirm(first));  // Old reply for the same UUID cannot authorize a new request.
  auto malformed = current;
  malformed[0] = 'R';
  reply(malformed);
  assert(!caller.confirm(first));
  assert(send(sockets[1], current.data(), 32, MSG_NOSIGNAL) == 32);
  assert(!caller.confirm(first));
  std::array<std::uint8_t, 34> oversized{};
  std::copy(current.begin(), current.end(), oversized.begin());
  assert(send(sockets[1], oversized.data(), oversized.size(), MSG_NOSIGNAL) == 34);
  assert(!caller.confirm(first));
  close(sockets[1]);
  assert(!caller.confirm(first));  // Disconnected owner cannot authorize success.
  close(sockets[0]);
}
