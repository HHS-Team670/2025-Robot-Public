package frc.team670.robot.subsystems;

import static frc.team670.robot.constants.ElevatorConstants.ELEVATOR_ALLOWED_ERROR_IN_METERS;
import static frc.team670.robot.constants.ElevatorConstants.followerMotorConfiguration;
import static frc.team670.robot.constants.ElevatorConstants.followerMotorID;
import static frc.team670.robot.constants.ElevatorConstants.kCircumferenceSprocket;
import static frc.team670.robot.constants.ElevatorConstants.kGearRatio;
import static frc.team670.robot.constants.ElevatorConstants.kInvertFollower;
import static frc.team670.robot.constants.ElevatorConstants.leadMotorConfiguration;
import static frc.team670.robot.constants.ElevatorConstants.leadMotorID;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.DigitalInput;
import frc.team670.libs.health.Health;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.KrakenSubsytem;
import frc.team670.libs.utils.MustangMath;
import frc.team670.libs.utils.TalonFXUtils;
import frc.team670.robot.constants.RobotPosition;

public class Elevator extends KrakenSubsytem {

  private final DigitalInput bottomLimitSwitch;
  private final DigitalInput topLimitSwitch;

  private final TalonFX leadMotor;
  private final TalonFX followerMotor;

  private boolean hasBeenZeroed = true;
  public static boolean hasOverridedLimitSwitches = true;

  private static Elevator mInstance = null;

  public static synchronized Elevator getInstance() {
    mInstance = mInstance == null ? new Elevator() : mInstance;
    return mInstance;
  }

  private Elevator() {
    leadMotor = TalonFXUtils.construct(leadMotorID, leadMotorConfiguration);
    followerMotor = TalonFXUtils.construct(followerMotorID, followerMotorConfiguration);
    zeroElevator();
    registerMotors(leadMotor, followerMotor);
    useDefaultLogs(true);
    setPositionOffset(RobotPosition::getCurrentElevatorOffset);
    followerMotor.setControl(new Follower(leadMotorID, kInvertFollower));

    bottomLimitSwitch = new DigitalInput(9);
    topLimitSwitch = new DigitalInput(8);
  }

  public void setTargetHeight(RobotPosition robotPos) {
    double rotations =
        MustangMath.getRotationsFromMeters(
            robotPos.getElevatorHeight(), kGearRatio, kCircumferenceSprocket);
    this.setRawSetpoint(rotations);
  }

  public boolean isBottomLimitSwitchTripped() {
    return hasOverridedLimitSwitches ? false : bottomLimitSwitch.get();
  }

  public boolean isTopLimitSwitchTripped() {
    return hasOverridedLimitSwitches ? false : topLimitSwitch.get();
  }

  private void zeroElevator() {
    leadMotor.setPosition(0);
  }

  public boolean hasReachedTargetPosition() {
    double height =
        MustangMath.getMetersFromRotations(
            leadMotor.getRotorPosition().getValueAsDouble(), kGearRatio, kCircumferenceSprocket);
    return (MustangMath.doublesEqual(
        height,
        RobotPosition.getCurrentRobotPos().getElevatorHeight(),
        ELEVATOR_ALLOWED_ERROR_IN_METERS));
  }

  public void addOffsetMeters(double meters) {
    double rotations =
        MustangMath.getRotationsFromMeters(meters, kGearRatio, kCircumferenceSprocket);
    this.addSubsystemOffset(rotations);
  }

  public void stop() {
    setMotorSpeed(0);
  }

  @Override
  public void debugSubsystem() {
    double height =
        (leadMotor.getRotorPosition().getValueAsDouble() / kGearRatio) * (kCircumferenceSprocket);
    MustangNotifier.log("CurrentHeightInMeters", height);
    MustangNotifier.log(
        "MetersSetpoint",
        MustangMath.getMetersFromRotations(getRawSetpoint(), kGearRatio, kCircumferenceSprocket));
    MustangNotifier.log("TopLimitSwitch", isTopLimitSwitchTripped());
    MustangNotifier.log("BottomLimitSwitch", isBottomLimitSwitchTripped());
  }

  @Override
  protected void manageMotorMovement() {
    if (isBottomLimitSwitchTripped() && !hasBeenZeroed) {
      this.setSubsystemOffset(0);
      zeroElevator();
      stop();
      hasBeenZeroed = true;

    } else if (!hasBeenZeroed) {
      addOffsetMeters(-0.05);
      return;
    }

    if (isTopLimitSwitchTripped()) {
      stop();
      return;
    }

    setMotorTargetToSetpoint();
  }

  @Override
  public Health checkHealth() {
    return Health.GREEN;
  }

  @Override
  protected void subsystemPeriodic() {}
}
