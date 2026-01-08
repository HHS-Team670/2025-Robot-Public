package frc.team670.robot.subsystems;

import static frc.team670.robot.constants.AlgaeManipulatorConstants.kCurrentMax;
import static frc.team670.robot.constants.AlgaeManipulatorConstants.kEjectTime;
import static frc.team670.robot.constants.AlgaeManipulatorConstants.kEjectingSpeed;
import static frc.team670.robot.constants.AlgaeManipulatorConstants.kIdleSpeed;
import static frc.team670.robot.constants.AlgaeManipulatorConstants.kMotorID;
import static frc.team670.robot.constants.AlgaeManipulatorConstants.kRollingSpeed;
import static frc.team670.robot.constants.AlgaeManipulatorConstants.motorConfig;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import frc.team670.libs.health.Health;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.KrakenSubsytem;
import frc.team670.libs.utils.Color;
import frc.team670.libs.utils.TalonFXUtils;

public class AlgaeManipulator extends KrakenSubsytem {
  private final LED mLED = LED.getInstance();

  private final Timer mTimer = new Timer();

  private AlgaeManipulator.Mode mode;

  private final Debouncer encoderDebouncer = new Debouncer(0.5);

  private static AlgaeManipulator mInstance = null;

  public static synchronized AlgaeManipulator getInstance() {
    mInstance = mInstance == null ? new AlgaeManipulator() : mInstance;
    return mInstance;
  }

  private AlgaeManipulator() {
    mode = Mode.IDLE;
    TalonFX mMotor = TalonFXUtils.construct(kMotorID, motorConfig);

    registerMotors(mMotor);
  }

  public void setAlgaeManipulatorMode(AlgaeManipulator.Mode mode) {
    this.mode = mode;
    setMotorSpeed(mode.speed);
    if (mode == AlgaeManipulator.Mode.EJECTING) {
      mTimer.start();
    }
  }

  @Override
  protected void subsystemPeriodic() {}

  @Override
  public void debugSubsystem() {
    if (DriverStation.isTeleopEnabled()) {
      mLED.setColor(mode.color);
    }

    final boolean overMaxCurrent = getMotor().getStatorCurrent().getValueAsDouble() > kCurrentMax;

    if (mode.equals(AlgaeManipulator.Mode.INTAKING) && encoderDebouncer.calculate(overMaxCurrent)) {
      setAlgaeManipulatorMode(AlgaeManipulator.Mode.IDLE);
    } else if (mode.equals(AlgaeManipulator.Mode.EJECTING) && mTimer.hasElapsed(kEjectTime)) {
      mTimer.stop();
      mTimer.reset();
      setAlgaeManipulatorMode(Mode.OFF);
    }
    MustangNotifier.log("Mode", mode);
  }

  @Override
  protected void manageMotorMovement() {}

  @Override
  public Health checkHealth() {
    if (getMotor() == null || !getMotor().isAlive()) {
      return Health.RED;
    }
    return Health.GREEN;
  }

  public enum Mode {
    EJECTING(kEjectingSpeed, LED.EJECTING_ALGAE),
    INTAKING(kRollingSpeed, LED.INTAKING_ALGAE),
    IDLE(kIdleSpeed, null),
    OFF(0, null);

    private final double speed;
    private final Color color;

    private Mode(double speed, Color color) {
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
}
