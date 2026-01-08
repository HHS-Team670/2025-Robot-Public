package frc.team670.robot.constants;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;

public class ClawConstants {
  public static final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

  public static final int kMotorID = 30;
  public static final double kEjectingSpeedPercent = -1; // -0.7;
  public static final double kIdleSpeedPercent = 0.03;
  public static final double kIdleSpeedPercentAuto = 0.3;
  public static final double kRollingSpeedPercent = 0.7; // 0.3;
  public static final double kEjectTime = 1.5;
  public static final double kEjectTimeAuto = 0.55;

  public static final double kCurrentMax = 60;

  static {
    motorConfig.CurrentLimits.StatorCurrentLimit = kCurrentMax;
    motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    motorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
  }
}
