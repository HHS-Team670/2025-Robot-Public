package frc.team670.robot.constants;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;

public class LEDConstants {
  public static final int kPort = 0;
  public static final int kStartIndex = 0;
  public static final int kEndindex = 108;
  public static final int mDefaultBlinkDuration = 20;
  public static final int length = LEDConstants.kEndindex - LEDConstants.kStartIndex;
  public static final AddressableLED mLed = new AddressableLED(LEDConstants.kPort);
  public static final AddressableLEDBuffer mLedBuffer = new AddressableLEDBuffer(length);

  static {
    mLed.setLength(length);
    // Set the data
  }
}
