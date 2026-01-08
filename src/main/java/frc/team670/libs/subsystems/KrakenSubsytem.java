package frc.team670.libs.subsystems;

import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.team670.libs.health.HealthChecker;
import frc.team670.libs.logging.MustangNotifier;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

public abstract class KrakenSubsytem implements HealthySubsytem, Subsystem, DebugSubsytem {

  private List<TalonFX> motors = new ArrayList<>();
  private List<Double> setpoints = new ArrayList<>();
  private List<Double> subsystemOffsets = new ArrayList<>();
  private List<Supplier<Double>> positionOffsets = new ArrayList<>();

  private boolean defaultLogs = true;

  protected void useDefaultLogs(boolean use) {
    defaultLogs = use;
  }

  public List<TalonFX> getMotors() {
    return motors;
  }

  public TalonFX getMotor() {
    return getMotor(0);
  }

  public TalonFX getMotor(int index) {
    TalonFX motor = motors.get(index);
    if (motor == null) {
      MustangNotifier.error(
          "Motor at index "
              + index
              + " is not registered. for subsytem: "
              + getName()
              + ". Motor array size = "
              + motors.size());
      throw new IndexOutOfBoundsException();
    }
    return motor;
  }

  protected abstract void manageMotorMovement();

  protected void registerMotors(TalonFX... motor) {
    for (TalonFX m : motor) {
      motors.add(m);
      setpoints.add(0.0);
      subsystemOffsets.add(0.0);
      positionOffsets.add(() -> 0.0);
    }
  }

  public void moveAllMotorsToSetpoints() {
    int numberOfMotors = motors.size();
    for (int i = 0; i < numberOfMotors; i++) {
      setMotorTargetToSetpoint(i);
    }
  }

  public double getMotorPosition() {
    return getMotorPosition(0);
  }

  public double getMotorPosition(int index) {
    TalonFX motor = getMotor(index);
    return motor.getPosition().getValueAsDouble();
  }

  public double getRawSetpoint() {
    return getRawSetpoint(0);
  }

  public double getRawSetpoint(int index) {
    return setpoints.get(index);
  }

  public void setRawSetpoint(double rawSetpoint) {
    setRawSetpoint(0, rawSetpoint);
  }

  public void setRawSetpoint(int index, double rawSetpoint) {
    setpoints.set(index, rawSetpoint);
  }

  public double getSubsystemOffset() {
    return getSubsystemOffset(0);
  }

  public double getSubsystemOffset(int index) {
    return subsystemOffsets.get(index);
  }

  public void setSubsystemOffset(double subsystemOffset) {
    setSubsystemOffset(0, subsystemOffset);
  }

  public void setSubsystemOffset(int index, double subsystemOffset) {
    subsystemOffsets.set(index, subsystemOffset);
  }

  public void addSubsystemOffset(double offsetIncrement) {
    addSubsystemOffset(0, offsetIncrement);
  }

  public void addSubsystemOffset(int index, double offsetIncrement) {
    subsystemOffsets.set(index, subsystemOffsets.get(index) + offsetIncrement);
  }

  protected double getPositionOffset() {
    return getPositionOffset(0);
  }

  public double getPositionOffset(int index) {
    return positionOffsets.get(index).get();
  }

  protected void setPositionOffset(Supplier<Double> positionOffset) {
    setPositionOffset(0, positionOffset);
  }

  public void setPositionOffset(int index, Supplier<Double> positionOffset) {
    positionOffsets.set(index, positionOffset);
  }

  protected double getTotalSetpoint() {
    return getTotalSetpoint(0);
  }

  protected double getTotalSetpoint(int index) {
    return setpoints.get(index) + getSubsystemOffset(index) + getPositionOffset(index);
  }

  /*
   * DO NOT OVERRIDE!!!!! Use subsystemPeriodic instead
   */
  @Override
  public final void periodic() {
    HealthChecker.reportHealth(this, checkHealth());
    manageMotorMovement();
    subsystemPeriodic();
    MustangNotifier.setContext(this);

    if (defaultLogs) {
      logDefaults();
    }

    debugSubsystem();
    MustangNotifier.clearContext();
  }

  protected abstract void subsystemPeriodic();

  @Override
  public void debugSubsystem() {}

  private void logDefaults() {
    for (int i = 0; i < setpoints.size(); i++) {
      String indexLog = (i == 0) ? "" : ("" + i);
      MustangNotifier.log("rawSetpointRotation" + indexLog, getRawSetpoint(i));
      MustangNotifier.log("currentRotations" + indexLog, getMotorPosition(i));
      MustangNotifier.log("totalSetpointRotations" + indexLog, getTotalSetpoint(i));
      MustangNotifier.log("subsystemOffsetRotations" + indexLog, getSubsystemOffset(i));
      MustangNotifier.log("current" + indexLog, getMotor(i).getStatorCurrent().getValueAsDouble());
    }
  }

  public void setMotorSpeed(double speed) {
    setMotorSpeed(0, speed);
  }

  public void setMotorSpeed(int index, double speed) {
    getMotor(index).set(speed);
  }

  protected void setMotorTargetRotations(double rotations) {
    setMotorTargetRotations(0, rotations);
  }

  protected void setMotorTargetRotations(int index, double rotations) {
    getMotor(index).setControl(new MotionMagicVoltage(0).withPosition(rotations));
  }

  protected void setMotorTargetToSetpoint() {
    setMotorTargetToSetpoint(0);
  }

  protected void setMotorTargetToSetpoint(int index) {
    getMotor(index).setControl(new MotionMagicVoltage(0).withPosition(getTotalSetpoint(index)));
  }

  protected void setMotorTargetToSetpointWithFeedForward(double feedForward) {
    setMotorTargetToSetpointWithFeedForward(0, feedForward);
  }

  protected void setMotorTargetToSetpointWithFeedForward(int index, double feedForward) {
    getMotor(index)
        .setControl(
            new MotionMagicVoltage(0)
                .withPosition(getTotalSetpoint(index))
                .withFeedForward(feedForward));
  }
}
