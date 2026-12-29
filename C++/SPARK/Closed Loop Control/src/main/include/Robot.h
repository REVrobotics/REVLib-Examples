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
  wpi::tunables::Tunable<double> m_targetPosition =
      wpi::tunables::Add<double>("Target Position", 0.0);
  wpi::tunables::Tunable<double> m_targetVelocity =
      wpi::tunables::Add<double>("Target Velocity", 0.0);
  wpi::tunables::Tunable<bool> m_velocityMode =
      wpi::tunables::Add<bool>("Control Mode", false);
  wpi::tunables::Tunable<bool> m_resetEncoder =
      wpi::tunables::Add<bool>("Reset Encoder", false);

  /*
   * Initialize the SPARK MAX and get its encoder and closed loop
   * controller objects for later use.
   */
  SparkMax m_motor{wpi::CANPort::CAN_S0, 1, SparkMax::MotorType::kBrushless};
  SparkClosedLoopController m_closedLoopController =
      m_motor.GetClosedLoopController();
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
