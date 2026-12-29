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

  /*
   * The encoder needs no configuration for this example. REVLib 2027 has no
   * conversion factors: positions are always in motor rotations and velocities
   * are always in motor RPM. Convert to mechanism units in robot code.
   */

  /*
   * Configure the closed loop controller. We want to make sure we set the
   * feedback sensor as the primary encoder.
   */
  motorConfig.closedLoop
      .SetFeedbackSensor(FeedbackSensor::kPrimaryEncoder)
      // Set PID values for position control. We don't need to pass a closed
      // loop slot, as it will default to slot 0.
      .P(0.1)
      .I(0)
      .D(0)
      .OutputRange(-1, 1)
      // Set PID values for velocity control in slot 1
      .P(0.0001, ClosedLoopSlot::kSlot1)
      .I(0, ClosedLoopSlot::kSlot1)
      .D(0, ClosedLoopSlot::kSlot1)
      .OutputRange(-1, 1, ClosedLoopSlot::kSlot1)
      .feedForward
        // kV is now in Volts, so we multiply by the nominal voltage (12V)
        .kV(12.0 / 5676, ClosedLoopSlot::kSlot1);

  motorConfig.closedLoop
      .maxMotion
      // Set MAXMotion parameters for position control. We don't need to pass
      // a closed loop slot, as it will default to slot 0.
      .CruiseVelocity(1000)
      .MaxAcceleration(1000)
      .AllowedProfileError(1)
      // Set MAXMotion parameters for velocity control in slot 1
      .MaxAcceleration(500, ClosedLoopSlot::kSlot1)
      .CruiseVelocity(6000, ClosedLoopSlot::kSlot1)
      .AllowedProfileError(1, ClosedLoopSlot::kSlot1);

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
                    rev::PersistMode::kPersistParameters);
}

void Robot::RobotPeriodic() {
  // Display encoder position and velocity
  wpi::telemetry::Log("Actual Position", m_encoder.GetPosition().Get());
  wpi::telemetry::Log("Actual Velocity", m_encoder.GetVelocity().Get());

  if (m_resetEncoder.Get()) {
    m_resetEncoder.Set(false);
    // Reset the encoder position to 0
    m_encoder.SetPosition(0);
  }
}

void Robot::AutonomousStart() {}
void Robot::AutonomousPeriodic() {}

void Robot::TeleopStart() {}
void Robot::TeleopPeriodic() {
  if (m_velocityMode.Get()) {
    /*
     * Get the target velocity from the dashboard and set it as the setpoint
     * for the closed loop controller with MAXMotionVelocityControl as the
     * control type.
     */
    m_closedLoopController.SetSetpoint(
        m_targetVelocity.Get(), SparkMax::ControlType::kMAXMotionVelocityControl,
        ClosedLoopSlot::kSlot1);
  } else {
    /*
     * Get the target position from the dashboard and set it as the setpoint
     * for the closed loop controller with MAXMotionPositionControl as the
     * control type.
     */
    m_closedLoopController.SetSetpoint(
        m_targetPosition.Get(), SparkMax::ControlType::kMAXMotionPositionControl,
        ClosedLoopSlot::kSlot0);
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
