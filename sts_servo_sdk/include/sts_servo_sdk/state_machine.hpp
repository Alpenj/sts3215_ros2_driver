#pragma once

#include <string>

namespace sts {

enum class DriverState { Idle, Active, Fault, EStop };
enum class DriverEvent { Start, Stop, CommFailure, HeartbeatTimeout, EStop, Reset };

// What the driver must do to the servos after a transition.
enum class TorqueAction { None, Enable, HoldPosition, Disable };

struct TransitionResult {
  bool accepted = false;        // false: event ignored in this state
  DriverState from = DriverState::Idle;
  DriverState to = DriverState::Idle;
  TorqueAction action = TorqueAction::None;
};

// Pure transition logic, no I/O, so it can be tested exhaustively.
//
//   Idle   --Start-->            Active  (Enable)
//   Active --Stop-->             Idle    (Disable)
//   Active --HeartbeatTimeout--> Fault   (HoldPosition)  arm keeps its pose instead of dropping
//   *      --CommFailure-->      Fault   (HoldPosition)  from Idle/Active
//   Fault  --Reset-->            Idle    (Disable)
//   *      --EStop-->            EStop   (Disable)
//   EStop  --Reset-->            Idle    (None)
class DriverStateMachine {
 public:
  TransitionResult handle(DriverEvent event);
  DriverState state() const { return state_; }
  // Commands are forwarded to the servos only in Active.
  bool accepts_commands() const { return state_ == DriverState::Active; }

 private:
  DriverState state_ = DriverState::Idle;
};

const char* to_string(DriverState s);
const char* to_string(DriverEvent e);

}  // namespace sts
