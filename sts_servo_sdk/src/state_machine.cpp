#include "sts_servo_sdk/state_machine.hpp"

namespace sts {

TransitionResult DriverStateMachine::handle(DriverEvent event) {
  using S = DriverState;
  using E = DriverEvent;
  using A = TorqueAction;
  TransitionResult r;
  r.from = state_;
  r.to = state_;

  auto go = [&](S to, A action) {
    r.accepted = true;
    r.to = to;
    r.action = action;
  };

  if (event == E::EStop) {
    if (state_ != S::EStop) go(S::EStop, A::Disable);
  } else {
    switch (state_) {
      case S::Idle:
        if (event == E::Start) go(S::Active, A::Enable);
        else if (event == E::CommFailure) go(S::Fault, A::HoldPosition);
        break;
      case S::Active:
        if (event == E::Stop) go(S::Idle, A::Disable);
        else if (event == E::HeartbeatTimeout || event == E::CommFailure) go(S::Fault, A::HoldPosition);
        break;
      case S::Fault:
        if (event == E::Reset) go(S::Idle, A::Disable);
        break;
      case S::EStop:
        if (event == E::Reset) go(S::Idle, A::None);
        break;
    }
  }
  state_ = r.to;
  return r;
}

const char* to_string(DriverState s) {
  switch (s) {
    case DriverState::Idle: return "IDLE";
    case DriverState::Active: return "ACTIVE";
    case DriverState::Fault: return "FAULT";
    case DriverState::EStop: return "ESTOP";
  }
  return "?";
}

const char* to_string(DriverEvent e) {
  switch (e) {
    case DriverEvent::Start: return "start";
    case DriverEvent::Stop: return "stop";
    case DriverEvent::CommFailure: return "comm_failure";
    case DriverEvent::HeartbeatTimeout: return "heartbeat_timeout";
    case DriverEvent::EStop: return "estop";
    case DriverEvent::Reset: return "reset";
  }
  return "?";
}

}  // namespace sts
