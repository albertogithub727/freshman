// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.StrictFollower;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import static frc.robot.Constants.DriveConstants.*;

public class CANDriveSubsystem extends SubsystemBase {
  private final TalonFX leftLeader;
  private final TalonFX leftFollower;
  private final TalonFX rightLeader;
  private final TalonFX rightFollower;

  private final DutyCycleOut leftOutput = new DutyCycleOut(0);
  private final DutyCycleOut rightOutput = new DutyCycleOut(0);

  public CANDriveSubsystem() {
    // create TalonFX motors for Kraken X60s
    leftLeader = new TalonFX(LEFT_LEADER_ID);
    leftFollower = new TalonFX(LEFT_FOLLOWER_ID);
    rightLeader = new TalonFX(RIGHT_LEADER_ID);
    rightFollower = new TalonFX(RIGHT_FOLLOWER_ID);

    // Configure motors
    TalonFXConfiguration config = new TalonFXConfiguration();

    // Voltage compensation (voltage output) and current limiting
    config.Voltage.PeakForwardVoltage = 12;
    config.Voltage.PeakReverseVoltage = -12;
    config.CurrentLimits.SupplyCurrentLimit = DRIVE_MOTOR_CURRENT_LIMIT;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;

    // Set neutral mode to brake
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

    // Apply config to right side (not inverted)
    config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    rightLeader.getConfigurator().apply(config);
    rightFollower.getConfigurator().apply(config);

    // Apply config to left side (inverted so positive values drive forward)
    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    leftLeader.getConfigurator().apply(config);
    leftFollower.getConfigurator().apply(config);

    // Set followers to follow their respective leaders
    leftFollower.setControl(new StrictFollower(LEFT_LEADER_ID));
    rightFollower.setControl(new StrictFollower(RIGHT_LEADER_ID));
  }

  @Override
  public void periodic() {
  }

  public void driveArcade(double xSpeed, double zRotation) {
    // Clamp inputs
    xSpeed = MathUtil.clamp(xSpeed, -1.0, 1.0);
    zRotation = MathUtil.clamp(zRotation, -1.0, 1.0);

    // Calculate left and right speeds (arcade drive mixing)
    double leftSpeed = xSpeed + zRotation;
    double rightSpeed = xSpeed - zRotation;

    // Normalize if either exceeds 1.0
    double maxMagnitude = Math.max(Math.abs(leftSpeed), Math.abs(rightSpeed));
    if (maxMagnitude > 1.0) {
      leftSpeed /= maxMagnitude;
      rightSpeed /= maxMagnitude;
    }

    // Apply outputs to motors
    leftLeader.setControl(leftOutput.withOutput(leftSpeed));
    rightLeader.setControl(rightOutput.withOutput(rightSpeed));
  }

}
