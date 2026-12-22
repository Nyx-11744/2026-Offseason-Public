package frc.robot.subsystems.leds.sim;

import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.SolidColor;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.RobotController;

import frc.robot.config.LEDConfig;
import frc.robot.subsystems.leds.LEDDataAutoLogged;
import frc.robot.subsystems.leds.real.LEDReal;

/**
 * Implementation of LEDIO for simulation. The candle object works in sim too, so this reuses LEDReal and
 * adds a fake battery. CANdleSimState can't read colors back, so every color sent to the candle is also
 * copied onto a sim only addressable led strip, which the sim gui shows under Addressable LEDs
 */
public class LEDSim extends LEDReal {

  // nothing is plugged in here, it only exists so the sim gui has a strip to draw
  private static final int VIEW_PWM_PORT = 9;

  // same indices as the candle, 0-7 are its own leds and 8-399 are the strip
  private final AddressableLED view = new AddressableLED(VIEW_PWM_PORT);
  private final AddressableLEDBuffer viewBuffer = new AddressableLEDBuffer(LEDConfig.LAST_INDEX + 1);

  public LEDSim(LEDDataAutoLogged data) {
    super(data);

    view.setLength(viewBuffer.getLength());
    view.start();
  }

  @Override
  public void updateData() {
    // without a supply voltage the sim candle reads 0v and looks disconnected
    candle.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());

    super.updateData();

    view.setData(viewBuffer);
  }

  @Override
  public void setControl(ControlRequest request) {
    super.setControl(request);

    // paint only the range the candle was told to, leds outside it keep their old color like the real candle
    // colors are before BRIGHTNESS is applied, the same as tuner x's self test shows
    if (request instanceof SolidColor solid) {
      int start = Math.max(0, solid.LEDStartIndex);
      int end = Math.min(LEDConfig.LAST_INDEX, solid.LEDEndIndex);

      for (int i = start; i <= end; i++) {
        viewBuffer.setRGB(i, solid.Color.Red, solid.Color.Green, solid.Color.Blue);
      }
    }
  }
}
