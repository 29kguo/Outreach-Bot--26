package frc.robot.subsystems.Shooter;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants.ShooterConstants;

public class ShooterIOSim implements ShooterIO {
  private DCMotorSim m_upperSim;
  private DCMotorSim m_lowerSim;
  private PIDController m_controller = new PIDController(0.0, 0.0, 0.0);
  private double m_upperKv = 0.0;
  private double m_lowerKv = 0.0;

  public ShooterIOSim() {

    var upperPlant =
        LinearSystemId.createDCMotorSystem(
            ShooterConstants.kSimGearbox,
            ShooterConstants.kSimMOI,
            ShooterConstants.kSimGearingUpper);
    m_upperSim = new DCMotorSim(upperPlant, ShooterConstants.kSimGearbox);

    var lowerPlant =
        LinearSystemId.createDCMotorSystem(
            ShooterConstants.kSimGearbox,
            ShooterConstants.kSimMOI,
            ShooterConstants.kSimGearingLower);
    m_lowerSim = new DCMotorSim(lowerPlant, ShooterConstants.kSimGearbox);
  }

  @Override
  public void updateInputs(ShooterInputs inputs) {
    var upperVolts =
        m_controller.calculate(m_upperSim.getAngularVelocityRPM() / 60)
            + m_upperKv * m_controller.getSetpoint();
    var lowerVolts =
        m_controller.calculate(m_lowerSim.getAngularVelocityRPM() / 60)
            + m_lowerKv * m_controller.getSetpoint();

    m_upperSim.setInputVoltage(upperVolts);
    m_lowerSim.setInputVoltage(lowerVolts);

    m_upperSim.update(0.02);
    m_lowerSim.update(0.02);

    inputs.lowerVelocityRPS = m_upperSim.getAngularVelocityRPM() / 60;
    inputs.upperDesired = m_controller.getSetpoint();
    inputs.upperSupplyCurrent = m_upperSim.getCurrentDrawAmps();
    inputs.upperVoltage = upperVolts;
    inputs.upperConnected = true;

    inputs.upperVelocityRPS = m_lowerSim.getAngularVelocityRPM() / 60;
    inputs.lowerDesired = m_controller.getSetpoint();
    inputs.lowerSupplyCurrent = m_upperSim.getCurrentDrawAmps();
    inputs.lowerVoltage = lowerVolts;
    inputs.lowerConnected = true;
  }

  @Override
  public void setVelocity(double velocity) {
    m_controller.setSetpoint(velocity);
  }

  @Override
  public void setVoltage(double volts) {
    m_controller.setSetpoint(volts);
    m_controller.setSetpoint(volts);
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {}

  @Override
  public void setPIDFF(
      int slot,
      double p,
      double i,
      double d,
      double upperKv,
      double upperKs,
      double lowerKv,
      double lowerKs) {
    m_controller.setPID(p, i, d);
    m_upperKv = upperKv;
    m_lowerKv = lowerKv;
  }

  @Override
  public void setSlot(int slot) {}
}
