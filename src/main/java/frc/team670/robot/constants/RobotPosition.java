package frc.team670.robot.constants;

import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.utils.MustangMath;
import frc.team670.robot.subsystems.Arm;
import frc.team670.robot.subsystems.Elevator;
import frc.team670.robot.subsystems.Tilter;

public enum RobotPosition {
  STOW(0, -87, 0),

  L1(0.198, 212.683, -37.842),

  L2(0.5, -86.047396, 77.7),

  L3(0, 39, -87.5),

  L4(1.71, 34.9777584, -95),

  ALGAE23(0.637, -44.51, 81.13),

  ALGAE34(0, 28.199, 22),

  PROCESSOR(0.186, 202.113, 91.123),

  BARGE(1.775, 110, 84.211),

  SCOREBARGE(1.775, 30, 84.211),

  STATION(0.75782, 220.236, -78.26269),

  CLIMB(0, -43, 0);

  double armPos;
  double elevatorPos;
  double tilterPos;
  double armOffset;
  double elevatorOffset;
  double tilterOffset;

  private static RobotPosition currentRobotPos = STOW;

  private RobotPosition(double elevatorHeight, double armAngle, double tilterAngle) {

    this.armPos = armAngle;
    this.elevatorPos = elevatorHeight;
    this.tilterPos = tilterAngle;
    this.armOffset = 0;
    this.elevatorOffset = 0;
    this.tilterOffset = 0;
    MustangNotifier.log("OI/PositionOffsets/" + this.name() + "/tilterOffset", tilterOffset);
    MustangNotifier.log("OI/PositionOffsets/" + this.name() + "/elevatorOffset", elevatorOffset);
    MustangNotifier.log("OI/PositionOffsets/" + this.name() + "/armOffset", armOffset);
  }

  public static RobotPosition getCurrentRobotPos() {
    return currentRobotPos;
  }

  public static double getCurrentArmAngle() {
    return currentRobotPos.getArmAngle();
  }

  public static double getCurrentTilterAngle() {
    return currentRobotPos.getTilterAngle();
  }

  public static double getCurrentElevatorHeight() {
    return currentRobotPos.getElevatorHeight();
  }

  public static double getCurrentArmOffset() {
    return currentRobotPos.getArmOffset();
  }

  public static double getCurrentTilterOffset() {
    return currentRobotPos.getTilterOffset();
  }

  public static double getCurrentElevatorOffset() {
    return currentRobotPos.getElevatorOffset();
  }

  public static void setCurrentRobotPos(RobotPosition pos) {
    currentRobotPos = pos;
  }

  public static boolean isCurrently(RobotPosition pos) {
    return currentRobotPos == pos;
  }

  public double getArmAngle() {
    return armPos;
  }

  public double getElevatorHeight() {
    return elevatorPos;
  }

  public double getTilterAngle() {
    return tilterPos;
  }

  public double getArmOffset() {
    return armOffset;
  }

  public double getTilterOffset() {
    return tilterOffset;
  }

  public double getElevatorOffset() {
    return elevatorOffset;
  }

  // offset adds
  public void addArmOffset(double offset) {
    this.armOffset += MustangMath.getRotationsFromDegrees(offset, ArmConstants.kGearRatio);
    MustangNotifier.log(
        "OI/PositionOffsets/" + this.name() + "/armOffsetDeg",
        MustangMath.getDegreesFromRotations(armOffset, ArmConstants.kGearRatio));
  }

  public void addTilterOffset(double offset) {

    this.tilterOffset += MustangMath.getDegreesFromRotations(offset, TilterConstants.kGearRatio);
    MustangNotifier.log(
        "OI/PositionOffsets/" + this.name() + "/tilterOffsetDeg",
        MustangMath.getDegreesFromRotations(tilterOffset, TilterConstants.kGearRatio));
  }

  public void addElevatorOffset(double offset) {
    this.elevatorOffset +=
        MustangMath.getRotationsFromMeters(
            offset, ElevatorConstants.kGearRatio, ElevatorConstants.kCircumferenceSprocket);
    MustangNotifier.log(
        "OI/PositionOffsets/" + this.name() + "/elevatorOffsetDeg",
        MustangMath.getMetersFromRotations(
            elevatorOffset,
            ElevatorConstants.kGearRatio,
            ElevatorConstants.kCircumferenceSprocket));
  }

  public static boolean reachedSetpoint() {
    return Arm.getInstance().hasReachedTargetPosition()
        && Tilter.getInstance().hasReachedTargetPosition()
        && Elevator.getInstance().hasReachedTargetPosition();
  }
}
