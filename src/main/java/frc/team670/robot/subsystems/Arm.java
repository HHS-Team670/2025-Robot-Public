package frc.team670.robot.subsystems;

import static frc.team670.robot.constants.ArmConstants.kAllowedErrorRotations;
import static frc.team670.robot.constants.ArmConstants.kG;
import static frc.team670.robot.constants.ArmConstants.kMotorID;
import static frc.team670.robot.constants.ArmConstants.motorConfig;
import static frc.team670.robot.constants.ArmConstants.zeroRotationalValue;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.util.Units;
import frc.team670.libs.health.Health;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.KrakenSubsytem;
import frc.team670.libs.utils.MustangMath;
import frc.team670.libs.utils.TalonFXUtils;
import frc.team670.robot.constants.ArmConstants;
import frc.team670.robot.constants.RobotPosition;

public class Arm extends KrakenSubsytem {

  private static Arm mInstance = null;

  public static synchronized Arm getInstance() {
    mInstance = mInstance == null ? new Arm() : mInstance;
    return mInstance;
  }

  private Arm() {
    final TalonFX mMotor = TalonFXUtils.construct(kMotorID, motorConfig);
    mMotor.setPosition(zeroRotationalValue);
    TalonFXUtils.holdMotor(mMotor);
    registerMotors(mMotor);
    setPositionOffset(RobotPosition::getCurrentArmOffset);
    setTargetPosition(RobotPosition.STOW);
  }

  public void setTargetPosition(RobotPosition pos) {
    setRawSetpoint(
        (MustangMath.getRotationsFromDegrees(pos.getArmAngle(), ArmConstants.kGearRatio)));
  }

  public boolean hasReachedTargetPosition() {
    return (MustangMath.doublesEqual(
        getMotorPosition(), getTotalSetpoint(0), kAllowedErrorRotations));
  }

  public double getSubsystemPositionInDegrees() {
    return MustangMath.getDegreesFromRotations(getMotorPosition(), ArmConstants.kGearRatio);
  }

  @Override
  protected void manageMotorMovement() {
    final double feedForward =
        kG
            * Math.cos(
                Units.degreesToRadians(
                    MustangMath.getDegreesFromRotations(
                        getMotorPosition(), ArmConstants.kGearRatio)));
    setMotorTargetToSetpointWithFeedForward(feedForward);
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

  @Override
  public void debugSubsystem() {
    MustangNotifier.log("Degrees", getSubsystemPositionInDegrees());
  }
}
