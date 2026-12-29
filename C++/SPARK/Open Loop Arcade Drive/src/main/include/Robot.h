// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <wpi/framework/TimedRobot.hpp>
#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/driverstation/XboxController.hpp>

#include <rev/SparkMax.h>

using namespace rev::spark;

class Robot : public wpi::TimedRobot {
private:
  // Initialize the SPARKs
  SparkMax m_leftLeader{wpi::CANPort::CAN_S0, 1, SparkMax::MotorType::kBrushless};
  SparkMax m_leftFollower{wpi::CANPort::CAN_S0, 2, SparkMax::MotorType::kBrushless};
  SparkMax m_rightLeader{wpi::CANPort::CAN_S0, 3, SparkMax::MotorType::kBrushless};
  SparkMax m_rightFollower{wpi::CANPort::CAN_S0, 4, SparkMax::MotorType::kBrushless};

  // Initialize joystick
  wpi::XboxController joystick{0};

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
