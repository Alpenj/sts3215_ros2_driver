#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

#include "sts_servo_sdk/state_machine.hpp"

using namespace sts;
using S = DriverState;
using E = DriverEvent;
using A = TorqueAction;

namespace {

const std::vector<E> kAllEvents{E::Start, E::Stop, E::CommFailure, E::HeartbeatTimeout, E::EStop, E::Reset};

DriverStateMachine machine_in(S s) {
  DriverStateMachine m;
  switch (s) {
    case S::Idle: break;
    case S::Active: m.handle(E::Start); break;
    case S::Fault: m.handle(E::Start); m.handle(E::HeartbeatTimeout); break;
    case S::EStop: m.handle(E::EStop); break;
  }
  EXPECT_EQ(m.state(), s);
  return m;
}

struct Row {
  S from;
  E event;
  S to;
  A action;
};

}  // namespace

TEST(StateMachine, AcceptedTransitions) {
  const std::vector<Row> table{
      {S::Idle, E::Start, S::Active, A::Enable},
      {S::Idle, E::CommFailure, S::Fault, A::HoldPosition},
      {S::Active, E::Stop, S::Idle, A::Disable},
      {S::Active, E::HeartbeatTimeout, S::Fault, A::HoldPosition},
      {S::Active, E::CommFailure, S::Fault, A::HoldPosition},
      {S::Fault, E::Reset, S::Idle, A::Disable},
      {S::EStop, E::Reset, S::Idle, A::None},
      {S::Idle, E::EStop, S::EStop, A::Disable},
      {S::Active, E::EStop, S::EStop, A::Disable},
      {S::Fault, E::EStop, S::EStop, A::Disable},
  };
  for (const auto& row : table) {
    auto m = machine_in(row.from);
    const auto r = m.handle(row.event);
    SCOPED_TRACE(std::string(to_string(row.from)) + " + " + to_string(row.event));
    EXPECT_TRUE(r.accepted);
    EXPECT_EQ(r.from, row.from);
    EXPECT_EQ(r.to, row.to);
    EXPECT_EQ(r.action, row.action);
    EXPECT_EQ(m.state(), row.to);
  }
}

TEST(StateMachine, EveryOtherEventIsIgnoredWithoutSideEffects) {
  const std::vector<std::pair<S, E>> accepted{
      {S::Idle, E::Start}, {S::Idle, E::CommFailure}, {S::Idle, E::EStop},
      {S::Active, E::Stop}, {S::Active, E::HeartbeatTimeout}, {S::Active, E::CommFailure}, {S::Active, E::EStop},
      {S::Fault, E::Reset}, {S::Fault, E::EStop},
      {S::EStop, E::Reset},
  };
  for (S s : {S::Idle, S::Active, S::Fault, S::EStop}) {
    for (E e : kAllEvents) {
      if (std::find(accepted.begin(), accepted.end(), std::make_pair(s, e)) != accepted.end()) continue;
      auto m = machine_in(s);
      const auto r = m.handle(e);
      SCOPED_TRACE(std::string(to_string(s)) + " + " + to_string(e));
      EXPECT_FALSE(r.accepted);
      EXPECT_EQ(r.action, A::None);
      EXPECT_EQ(m.state(), s);
    }
  }
}

TEST(StateMachine, CommandsOnlyInActive) {
  EXPECT_FALSE(machine_in(S::Idle).accepts_commands());
  EXPECT_TRUE(machine_in(S::Active).accepts_commands());
  EXPECT_FALSE(machine_in(S::Fault).accepts_commands());
  EXPECT_FALSE(machine_in(S::EStop).accepts_commands());
}

TEST(StateMachine, FaultCannotRestartWithoutReset) {
  auto m = machine_in(S::Fault);
  EXPECT_FALSE(m.handle(E::Start).accepted);
  EXPECT_TRUE(m.handle(E::Reset).accepted);
  EXPECT_TRUE(m.handle(E::Start).accepted);
  EXPECT_EQ(m.state(), S::Active);
}
