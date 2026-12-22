package frc.robot.config;

import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.RainbowAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.controls.StrobeAnimation;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StripTypeValue;

import edu.wpi.first.wpilibj.util.Color;

import java.util.function.Function;

/**
 * LED configs for the robot
 *
 * @author Nuwan Dewasurendra
 */
public final class LEDConfig {

  public static final int CANDLE_ID = 1;
  public static final String CANDLE_BUS = RobotConfig.CAN.CANIVORE_BUS_NAME;
  public static final StripTypeValue STRIP_TYPE = StripTypeValue.GRB;
  public static final double BRIGHTNESS = 0.5;
  public static final int LAST_INDEX = 399;

  public record Range(int start, int end) {
    public static final Range ALL = new Range(0, LAST_INDEX);
    public static final Range CANDLE = new Range(0, 7);
    // TODO: replace LAST_INDEX with actual strip end index, so 8 + ledCount - 1
    public static final Range STRIP = new Range(8, LAST_INDEX);

    public Range {
      if (start < 0 || end > LAST_INDEX || start > end) {
        throw new IllegalArgumentException(
            "halps");
      }
    }

    public int length() {return end - start + 1;}
  }

  public enum State {
    OFF(false, r -> solidColor(r, Color.kBlack)),
    RED(false, r -> solidColor(r, Color.kRed)),
    GREEN(false, r -> solidColor(r, Color.kLime)),
    BLUE(false, r -> solidColor(r, Color.kBlue)),
    YELLOW(false, r -> solidColor(r, Color.kYellow)),
    
    // Animations
    RAINBOW(true, r -> new RainbowAnimation(r.start(), r.end()).withSlot(0)),
    STROBE_RED(true, r -> new StrobeAnimation(r.start(), r.end())
        .withColor(new RGBWColor(Color.kRed))
        .withSlot(0)),
    STROBE_GREEN(true, r -> new StrobeAnimation(r.start(), r.end())
        .withColor(new RGBWColor(Color.kGreen))
        .withSlot(0));

    private final boolean animation;
    private final Function<Range, ControlRequest> requestFactory;

    State(boolean animation, Function<Range, ControlRequest> requestFactory) {
      this.animation = animation;
      this.requestFactory = requestFactory;
    }

    public boolean isAnimation() {
      return animation;
    }

    public ControlRequest request(Range range) {
      return requestFactory.apply(range);
    }
  }

  public static SolidColor solidColor(Range range, Color color) {
    return new SolidColor(range.start(), range.end()).withColor(new RGBWColor(color));
  }
}
