package frc.robot.subsystems.leds;

import com.ctre.phoenix6.controls.ControlRequest;

import org.littletonrobotics.junction.AutoLog;

/**
 * IO for the LED subsystem
 */
public interface LEDIO {

  @AutoLog
  public static class LEDData {
    public boolean connected = false;
    public double supplyVoltage = 0.0;
    public double deviceTempCelsius = 0.0;
    public double fiveVRailVoltage = 0.0;
    public double outputCurrent = 0.0;
    public int faultField = 0;
    public int stickyFaultField = 0;

    // status of the config sent at startup, "OK" means the candle took it
    public String configStatus = "";
  }

  public void updateData();

  public void setControl(ControlRequest request);

  public void clearAnimations();
}
