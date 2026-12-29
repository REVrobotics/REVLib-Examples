// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <wpi/framework/TimedRobot.hpp>
#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/tunables/Tunables.hpp>

#include <rev/SparkMax.h>

using namespace rev::spark;

class Robot : public wpi::TimedRobot {
private:
  // Values that can be changed from the dashboard while the robot is running
  wpi::tunables::Tunable<bool> m_runForward =
      wpi::tunables::Add<bool>("Direction", true);

  /*
   * Initialize the SPARK MAX and get its limit switch and encoder objects for
   * later use.
   */
  SparkMax m_motor{wpi::CANPort::CAN_S0, 1, SparkMax::MotorType::kBrushless};
  SparkLimitSwitch m_forwardLimitSwitch = m_motor.GetForwardLimitSwitch();
  SparkLimitSwitch m_reverseLimitSwitch = m_motor.GetReverseLimitSwitch();
  SparkRelativeEncoder m_encoder = m_motor.GetEncoder();

public:
  Robot();
  void RobotPeriodic() override;

  void AutonomousStart() override;
  void AutonomousPeriodic() override;

  void TeleopStart() override;
  void TeleopPeriodic() override;

  void DisabledStart() override;
  void DisabledPeriodic() override;

  void UtilityStart() override;
  void UtilityPeriodic() override;

  void SimulationStart() override;
  void SimulationPeriodic() override;
};
