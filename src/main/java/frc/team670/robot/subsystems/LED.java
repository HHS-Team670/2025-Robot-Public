package frc.team670.robot.subsystems;

import static frc.team670.robot.constants.LEDConstants.mLed;
import static frc.team670.robot.constants.LEDConstants.mLedBuffer;

import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.team670.libs.health.Health;
import frc.team670.libs.health.HealthChecker;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.DebugSubsytem;
import frc.team670.libs.subsystems.HealthySubsytem;
import frc.team670.libs.utils.Color;

public class LED implements Subsystem, DebugSubsytem, HealthySubsytem {

  public static final Color INTAKING_CORAL = Color.SEXY_PURPLE;
  public static final Color INTAKING_ALGAE = Color.GREEN;
  public static final Color HAS_CORAL = Color.YELLOW;
  public static final Color HAS_ALGAE = Color.RED;
  public static final Color EJECTING_CORAL = Color.WHITE;
  public static final Color EJECTING_ALGAE = Color.LOVLEY_PINK;
  public static final Color COOPERTITION = Color.SPOOKY_ORANGE;
  public static final Color CORAL_SIDE_REQUIRED = Color.BLUE;
  public static final Color CORAL_LEVEL_REQUIRED = Color.RED;
  public static final Color CLIMB = Color.BLUE;

  // all hues at maximum saturation and half brightness
  private final LEDPattern mRainbow = LEDPattern.rainbow(255, 128);

  private Color status;

  private boolean setToReadyColor = false;

  private static LED mInstance = null;

  public static synchronized LED getInstance() {
    mInstance = mInstance == null ? new LED() : mInstance;
    return mInstance;
  }

  private LED() {
    mLed.start();
    setColor(Color.RED);
  }

  public void setRainbow() {
    mRainbow.applyTo(mLedBuffer);
    update();
  }

  public void setColor(Color status) {
    if (status == null) {
      return;
    }
    this.status = status;
    status.applyTo(mLedBuffer);
    update();
  }

  private void update() {
    mLed.setData(mLedBuffer);
  }

  /** Changes the LED strip such that all LEDs are off */
  public void off() {
    setColor(Color.OFF);
  }

  @Override
  public void periodic() {
    if (!setToReadyColor) {
      setColor(Color.GREEN);
      setToReadyColor = true;
    }

    HealthChecker.reportHealth(this, checkHealth());

    MustangNotifier.setContext(this);
    debugSubsystem();
    MustangNotifier.clearContext();
  }

  @Override
  public Health checkHealth() {
    return Health.GREEN;
  }

  @Override
  public void debugSubsystem() {
    MustangNotifier.log("color", status.getRGB());
  }
}
