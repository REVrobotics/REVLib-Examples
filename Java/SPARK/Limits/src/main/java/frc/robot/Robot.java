// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLimitSwitch;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.LimitSwitchConfig.Behavior;
import com.revrobotics.spark.config.LimitSwitchConfig.Type;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import org.wpilib.framework.TimedRobot;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

public class Robot extends TimedRobot {
  // Values that can be changed from the dashboard while the robot is running
  private final TunableBoolean runForward = Tunables.addBoolean("Direction", true);

  private SparkMax motor;
  private SparkMaxConfig motorConfig;
  private SparkLimitSwitch forwardLimitSwitch;
  private SparkLimitSwitch reverseLimitSwitch;
  private RelativeEncoder encoder;

  public Robot() {
    /*
     * Initialize the SPARK MAX and get its limit switch and encoder objects for
     * later use.
     */
    motor = new SparkMax(CANPort.CAN_S0, 1, MotorType.kBrushless);
    forwardLimitSwitch = motor.getForwardLimitSwitch();
    reverseLimitSwitch = motor.getReverseLimitSwitch();
    encoder = motor.getEncoder();

    /*
     * Create a new SPARK MAX configuration object. This will store the
     * configuration parameters for the SPARK MAX that we will set below.
     */
    motorConfig = new SparkMaxConfig();

    // Set the idle mode to brake to stop immediately when reaching a limit
    motorConfig.idleMode(IdleMode.kBrake);

    // Enable limit switches to stop the motor when they are closed
    motorConfig.limitSwitch
        .forwardLimitSwitchType(Type.kNormallyOpen)
        .forwardLimitSwitchTriggerBehavior(Behavior.kStopMovingMotor)
        .reverseLimitSwitchType(Type.kNormallyOpen)
        .reverseLimitSwitchTriggerBehavior(Behavior.kStopMovingMotor);

    // Set the soft limits to stop the motor at -50 and 50 rotations
    motorConfig.softLimit
        .forwardSoftLimit(50)
        .forwardSoftLimitEnabled(true)
        .reverseSoftLimit(-50)
        .reverseSoftLimitEnabled(true);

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
    motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    // Reset the position to 0 to start within the range of the soft limits
    encoder.setPosition(0);
  }

  @Override
  public void robotPeriodic() {
    // Display data from SPARK onto the dashboard
    Telemetry.log("Forward Limit Reached", forwardLimitSwitch.isPressed().get());
    Telemetry.log("Reverse Limit Reached", reverseLimitSwitch.isPressed().get());
    Telemetry.log("Applied Output", motor.getAppliedOutput().get());
    Telemetry.log("Position", encoder.getPosition().get());
  }

  @Override
  public void autonomousStart() {
  }

  @Override
  public void autonomousPeriodic() {
  }

  @Override
  public void teleopStart() {
  }

  @Override
  public void teleopPeriodic() {
    // Set the motor setpoint based on the direction from the dashboard
    if (runForward.get()) {
      motor.setThrottle(0.2);
    } else {
      motor.setThrottle(-0.2);
    }
  }

  @Override
  public void disabledStart() {
  }

  @Override
  public void disabledPeriodic() {
  }

  @Override
  public void utilityStart() {
  }

  @Override
  public void utilityPeriodic() {
  }

  @Override
  public void simulationStart() {
  }

  @Override
  public void simulationPeriodic() {
  }
}
