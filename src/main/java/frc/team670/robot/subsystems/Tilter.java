package frc.team670.robot.subsystems;

import static frc.team670.robot.constants.TilterConstants.kAllowedErrorRotations;
import static frc.team670.robot.constants.TilterConstants.kTilterMotorID;
import static frc.team670.robot.constants.TilterConstants.motorConfig;

import com.ctre.phoenix6.hardware.TalonFX;
import frc.team670.libs.health.Health;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.KrakenSubsytem;
import frc.team670.libs.utils.MustangMath;
import frc.team670.libs.utils.TalonFXUtils;
import frc.team670.robot.constants.RobotPosition;
import frc.team670.robot.constants.TilterConstants;

public class Tilter extends KrakenSubsytem {

  private static Tilter mInstance = null;

  public static synchronized Tilter getInstance() {
    mInstance = mInstance == null ? new Tilter() : mInstance;
    return mInstance;
  }

  private Tilter() {
    final TalonFX mMotor = TalonFXUtils.construct(kTilterMotorID, motorConfig);

    mMotor.setPosition(0);
    registerMotors(mMotor);
    setPositionOffset(() -> RobotPosition.getCurrentRobotPos().getTilterOffset());
  }

  public void setTargetPosition(RobotPosition pos) {
    setRawSetpoint(
        MustangMath.getRotationsFromDegrees(pos.getTilterAngle(), TilterConstants.kGearRatio));
  }

  public double getSubsystemPositionInDegrees() {
    return MustangMath.getDegreesFromRotations(getMotorPosition(), TilterConstants.kGearRatio);
  }

  public boolean hasReachedTargetPosition() {
    return (MustangMath.doublesEqual(
        getMotorPosition(), getTotalSetpoint(), kAllowedErrorRotations));
  }

  public void debugSubsystem() {
    MustangNotifier.log("Degrees", getSubsystemPositionInDegrees());
  }

  @Override
  protected void manageMotorMovement() {
    final double currentArmAngle = Arm.getInstance().getSubsystemPositionInDegrees();
    if (currentArmAngle < -55
        && MustangMath.getDegreesFromRotations(getTotalSetpoint(), TilterConstants.kGearRatio)
            < 0) {
      TalonFXUtils.holdMotor(getMotor());
      return;
    }
    if (currentArmAngle > 205
        && MustangMath.getDegreesFromRotations(getTotalSetpoint(), TilterConstants.kGearRatio)
            > -10) {
      TalonFXUtils.holdMotor(getMotor());
      return;
    }

    setMotorTargetToSetpoint();
  }

  @Override
  public Health checkHealth() {
    if (getMotor() == null || !getMotor().isAlive()) {
      return Health.RED;
    }
    return Health.GREEN;
  }

  @Override
  protected void subsystemPeriodic() {}
}
