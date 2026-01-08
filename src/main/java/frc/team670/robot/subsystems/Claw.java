package frc.team670.robot.subsystems;

import static frc.team670.robot.constants.ClawConstants.kCurrentMax;
import static frc.team670.robot.constants.ClawConstants.kEjectTime;
import static frc.team670.robot.constants.ClawConstants.kEjectingSpeedPercent;
import static frc.team670.robot.constants.ClawConstants.kIdleSpeedPercent;
import static frc.team670.robot.constants.ClawConstants.kIdleSpeedPercentAuto;
import static frc.team670.robot.constants.ClawConstants.kMotorID;
import static frc.team670.robot.constants.ClawConstants.kRollingSpeedPercent;
import static frc.team670.robot.constants.ClawConstants.motorConfig;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import frc.team670.libs.health.Health;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.KrakenSubsytem;
import frc.team670.libs.utils.Color;
import frc.team670.libs.utils.TalonFXUtils;

public class Claw extends KrakenSubsytem {
  private final LED led = LED.getInstance();

  public enum Status {
    // THESE ARE PERCENTAGES OF MAX SPEED
    EJECTING(kEjectingSpeedPercent, LED.EJECTING_CORAL),
    INTAKING(kRollingSpeedPercent, LED.INTAKING_CORAL),
    IDLE(kIdleSpeedPercent, null),
    IDLEAUTO(kIdleSpeedPercentAuto, null),
    OFF(0, null);

    private final double speed;
    private final Color color;

    private Status(double speed, Color color) {
      this.speed = speed;
      this.color = color;
    }

    public double getSpeed() {
      return speed;
    }

    public Color getColor() {
      return color;
    }
  }

  private boolean hasCoral = false;

  private final Timer mTimer = new Timer();

  private Claw.Status status = Status.IDLE;

  private final Debouncer encoderDebouncer = new Debouncer(0.3);
  private final Debouncer encoderDebouncerAuto = new Debouncer(0.3);

  private static Claw mInstance = null;

  public static synchronized Claw getInstance() {
    mInstance = mInstance == null ? new Claw() : mInstance;
    return mInstance;
  }

  private Claw() {
    final TalonFX mMotor = TalonFXUtils.construct(kMotorID, motorConfig);

    registerMotors(mMotor);
  }

  public boolean hasCoral() {
    calculateHasCoral();
    return hasCoral;
  }

  public void setClawMode(Claw.Status status) {
    this.status = status;

    if (status.equals(Status.INTAKING)) {
      mTimer.stop();
      mTimer.reset();
      hasCoral = false;
    } else if (status.equals(Status.EJECTING)) {
      mTimer.start();
      hasCoral = false;
    }

    setMotorSpeed(status.speed);
  }

  /** Checking for hardware breaks with the mMotor */
  @Override
  public Health checkHealth() {
    if (getMotor() == null || !getMotor().isAlive()) {
      return Health.RED;
    }
    return Health.GREEN;
  }

  private void calculateHasCoral() {
    final Debouncer debouncer =
        DriverStation.isAutonomousEnabled() ? encoderDebouncerAuto : encoderDebouncer;
    if (debouncer.calculate(
        Math.abs(getMotor().getStatorCurrent().getValueAsDouble())
            > kCurrentMax * (status.getSpeed() - 0.12))) {
      hasCoral = true;
    } else {
      hasCoral = false;
    }
  }

  @Override
  protected void subsystemPeriodic() {}

  @Override
  public void debugSubsystem() {
    MustangNotifier.log("CurrentSpeed", status.speed);
    MustangNotifier.log("HasCoral", hasCoral);
    MustangNotifier.log("Status", status.toString());
    MustangNotifier.log("Current", getMotor().getStatorCurrent().getValueAsDouble());
  }

  @Override
  protected void manageMotorMovement() {
    if (DriverStation.isTeleopEnabled() || DriverStation.isAutonomousEnabled()) {
      led.setColor(status.color);
    }

    if (status.equals(Status.INTAKING)) {
      calculateHasCoral();
      if (hasCoral) {
        setClawMode(Claw.Status.IDLE);
      }
    } else if (status.equals(Status.EJECTING) && mTimer.hasElapsed(kEjectTime)) {

      mTimer.stop();
      mTimer.reset();
      setClawMode(Status.OFF);
      hasCoral = false;
    }
  }
}
