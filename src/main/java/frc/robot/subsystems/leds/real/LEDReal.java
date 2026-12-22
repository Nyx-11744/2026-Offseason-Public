package frc.robot.subsystems.leds.real;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Celsius;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.hardware.CANdle;

import frc.robot.config.LEDConfig;
import frc.robot.subsystems.leds.LEDDataAutoLogged;
import frc.robot.subsystems.leds.LEDIO;

/**
 * Implementation of LEDIO for a CTRE CANdle.
 */
public class LEDReal implements LEDIO {

  private LEDDataAutoLogged data;

  // protected so LEDSim can reach getSimState() on it
  protected final CANdle candle = new CANdle(LEDConfig.CANDLE_ID, new CANBus(LEDConfig.CANDLE_BUS));

  public LEDReal(LEDDataAutoLogged data) {
    this.data = data;

    // strip type + brightness, applied once at startup
    CANdleConfiguration config = new CANdleConfiguration();
    config.LED.StripType = LEDConfig.STRIP_TYPE;
    config.LED.BrightnessScalar = LEDConfig.BRIGHTNESS;

    // keep the status, a failed apply leaves the candle on its factory defaults
    data.configStatus = candle.getConfigurator().apply(config).toString();
  }

  @Override
  public void updateData() {
    data.connected = candle.isConnected();
    data.supplyVoltage = candle.getSupplyVoltage().getValue().in(Volts);
    data.deviceTempCelsius = candle.getDeviceTemp().getValue().in(Celsius);
    data.fiveVRailVoltage = candle.getFiveVRailVoltage().getValue().in(Volts);
    data.outputCurrent = candle.getOutputCurrent().getValue().in(Amps);
    data.faultField = candle.getFaultField().getValue();
    data.stickyFaultField = candle.getStickyFaultField().getValue();
  }

  @Override
  public void setControl(ControlRequest request) {
    candle.setControl(request);
  }

  @Override
  public void clearAnimations() {
    candle.clearAllAnimations();
  }
}
