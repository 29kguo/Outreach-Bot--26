package frc.robot.subsystems.Shooter;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants.ShooterConstants;

public class ShooterIOSim implements ShooterIO {
  private DCMotorSim m_upperSim;
  private DCMotorSim m_lowerSim;
  private PIDController m_controller = new PIDController(0.0, 0.0, 0.0);
  private double m_kv = 0.0;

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
            ShooterConstants.kGearRatioLower);
    m_lowerSim = new DCMotorSim(lowerPlant, ShooterConstants.kSimGearbox);
  }

  @Override
  public void updateInputs(ShooterInputs inputs) {
    var upperVolts =
        m_controller.calculate(m_upperSim.getAngularVelocityRPM() / 60)
            + m_kv * m_controller.getSetpoint();
    var lowerVolts =
        m_controller.calculate(m_lowerSim.getAngularVelocityRPM() / 60)
            + m_kv * m_controller.getSetpoint();

    m_upperSim.setInputVoltage(upperVolts);
    m_lowerSim.setInputVoltage(lowerVolts);

    m_upperSim.update(0.02);
    m_lowerSim.update(0.02);

    inputs.rightVelocityRPS = m_upperSim.getAngularVelocityRPM() / 60;
    inputs.rightDesired = m_controller.getSetpoint();
    inputs.rightSupplyCurrent = m_upperSim.getCurrentDrawAmps();
    inputs.rightVoltage = upperVolts;
    inputs.rightConnected = true;

    inputs.leftVelocityRPS = m_lowerSim.getAngularVelocityRPM() / 60;
    inputs.leftDesired = m_controller.getSetpoint();
    inputs.leftSupplyCurrent = m_upperSim.getCurrentDrawAmps();
    inputs.leftVoltage = lowerVolts;
    inputs.leftConnected = true;
  }

  @Override
  public void setVelocity(double velocity) {
    m_controller.setSetpoint(velocity);
    ;
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {}

  @Override
  public void setPIDFF(int slot, double p, double i, double d, double kv, double ks) {
    m_controller.setPID(p, i, d);
    m_kv = kv;
  }

  @Override
  public void setSlot(int slot) {}
}
