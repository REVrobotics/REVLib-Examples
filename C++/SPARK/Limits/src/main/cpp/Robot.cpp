// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "Robot.h"

#include <wpi/telemetry/Telemetry.hpp>

#include <rev/config/SparkMaxConfig.h>

Robot::Robot() {
  /*
   * Create a new SPARK MAX configuration object. This will store the
   * configuration parameters for the SPARK MAX that we will set below.
   */
  SparkMaxConfig motorConfig;

  // Set the idle mode to brake to stop immediately when reaching a limit
  motorConfig.SetIdleMode(SparkMaxConfig::IdleMode::kBrake);

  // Enable limit switches to stop the motor when they are closed
  motorConfig.limitSwitch
      .ForwardLimitSwitchType(LimitSwitchConfig::Type::kNormallyOpen)
      .ForwardLimitSwitchTriggerBehavior(LimitSwitchConfig::Behavior::kStopMovingMotor)
      .ReverseLimitSwitchType(LimitSwitchConfig::Type::kNormallyOpen)
      .ReverseLimitSwitchTriggerBehavior(LimitSwitchConfig::Behavior::kStopMovingMotor);

  // Set the soft limits to stop the motor at -50 and 50 rotations
  motorConfig.softLimit.ForwardSoftLimit(50)
      .ForwardSoftLimitEnabled(true)
      .ReverseSoftLimit(-50)
      .ReverseSoftLimitEnabled(true);

  /*
   * Apply the configuration to the SPARK MAX.
   *
   * kResetSafeParameters is used to get the SPARK MAX to a known state. This
   * is useful in case the SPARK MAX is replaced.
   *
   * kPersistParameters is used to ensure the configuration is not lost when
   * the SPARK MAX loses power. This is useful for power cycles that may occur
   * mid-operation.
   */
  m_motor.Configure(motorConfig, rev::ResetMode::kResetSafeParameters,
                    rev::PersistMode::kNoPersistParameters);

  // Reset the position to 0 to start within the range of the soft limits
  m_encoder.SetPosition(0);
}

void Robot::RobotPeriodic() {
  // Display data from SPARK onto the dashboard
  wpi::telemetry::Log("Forward Limit Reached", m_forwardLimitSwitch.Get().Get());
  wpi::telemetry::Log("Reverse Limit Reached", m_reverseLimitSwitch.Get().Get());
  wpi::telemetry::Log("Applied Output", m_motor.GetAppliedOutput().Get());
  wpi::telemetry::Log("Position", m_encoder.GetPosition().Get());
}

void Robot::AutonomousStart() {}
void Robot::AutonomousPeriodic() {}

void Robot::TeleopStart() {}
void Robot::TeleopPeriodic() {
  // Set the motor setpoint based on the direction from the dashboard
  if (m_runForward.Get()) {
    m_motor.SetThrottle(0.2);
  } else {
    m_motor.SetThrottle(-0.2);
  }
}

void Robot::DisabledStart() {}
void Robot::DisabledPeriodic() {}

void Robot::UtilityStart() {}
void Robot::UtilityPeriodic() {}

void Robot::SimulationStart() {}
void Robot::SimulationPeriodic() {}

#ifndef RUNNING_WPILIB_TESTS
int main() { return wpi::StartRobot<Robot>(); }
#endif
