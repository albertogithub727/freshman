// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static frc.robot.Constants.FuelConstants.*;

public class CANFuelSubsystem extends SubsystemBase {
  private final TalonFX LeftIntakeLauncher;
  private final TalonFX RightIntakeLauncher;
  private final TalonFX Indexer;

  /** Creates a new CANFuelSubsystem. */
  public CANFuelSubsystem() {
    // Create TalonFX motors for each of the motors on the launcher mechanism
    LeftIntakeLauncher = new TalonFX(LEFT_INTAKE_LAUNCHER_MOTOR_ID);
    RightIntakeLauncher = new TalonFX(RIGHT_INTAKE_LAUNCHER_MOTOR_ID);
    Indexer = new TalonFX(INDEXER_MOTOR_ID);

    // Create and apply the configuration for the indexer motor
    TalonFXConfiguration indexerConfig = new TalonFXConfiguration();
    indexerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    indexerConfig.CurrentLimits.SupplyCurrentLimit = INDEXER_MOTOR_CURRENT_LIMIT;
    Indexer.getConfigurator().apply(indexerConfig);

    // Create and apply the configuration for the launcher rollers
    TalonFXConfiguration launcherConfig = new TalonFXConfiguration();
    launcherConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    launcherConfig.CurrentLimits.SupplyCurrentLimit = LAUNCHER_MOTOR_CURRENT_LIMIT;
    launcherConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    // Right intake launcher is not inverted
    launcherConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    RightIntakeLauncher.getConfigurator().apply(launcherConfig);

    // Left intake launcher is inverted so that positive values are used for both
    // intaking and launching
    launcherConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    LeftIntakeLauncher.getConfigurator().apply(launcherConfig);

    // Put default values for various fuel operations onto the dashboard.
    // All commands using this subsystem pull values from the dashboard to allow
    // you to tune the values easily, and then replace the values in Constants.java
    // with your new values. For more information, see the Software Guide.
    SmartDashboard.putNumber("Intaking feeder roller value", INDEXER_INTAKING_PERCENT);
    SmartDashboard.putNumber("Intaking intake roller value", INTAKE_INTAKING_PERCENT);
    SmartDashboard.putNumber("Launching feeder roller value", INDEXER_LAUNCHING_PERCENT);
    SmartDashboard.putNumber("Launching launcher roller value", LAUNCHING_LAUNCHER_PERCENT);
  }

  // A method to set the power of the intake/launcher rollers
  public void setIntakeLauncherRoller(double power) {
    LeftIntakeLauncher.set(power);
    RightIntakeLauncher.set(power); // positive for shooting
  }

   public void setIntakeLauncherRoller2(double power) {
    LeftIntakeLauncher.set(1);
    RightIntakeLauncher.set(1); // positive for shooting
  }

  // A method to set the power of the indexer roller
  public void setFeederRoller(double power) {
    Indexer.set(power); // positive for shooting
  }
public void setFeederRoller2(double power) {
    Indexer.set(.25); // positive for shooting
  }
  // A method to stop the rollers
  public void stop() {
    Indexer.set(0);
    LeftIntakeLauncher.set(0);
    RightIntakeLauncher.set(0);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}