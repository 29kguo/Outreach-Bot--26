package frc.robot.subsystems.Shooter;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants.ShooterConstants;

public class ShooterIOSim implements ShooterIO {
  private DCMotorSim m_simUpper;
  private DCMotorSim m_simLower;
  private PIDController m_controller = new PIDController(0.0, 0.0, 0.0);
  private double m_kv = 0.0;

  public ShooterIOSim() {

    var plantUpper =
        LinearSystemId.createDCMotorSystem(
            ShooterConstants.kSimGearbox,
            ShooterConstants.kSimMOI,
            ShooterConstants.kSimGearingUpper);
    m_simUpper = new DCMotorSim(plantUpper, ShooterConstants.kSimGearbox);

    var plantLower =
        LinearSystemId.createDCMotorSystem(
            ShooterConstants.kSimGearbox,
            ShooterConstants.kSimMOI,
            ShooterConstants.kGearRatioLower);
    m_simLower = new DCMotorSim(plantLower, ShooterConstants.kSimGearbox);
  }

  @Override
  public void updateInputs(ShooterInputs inputs) {
    var voltsUpper =
        m_controller.calculate(m_simUpper.getAngularVelocityRPM() / 60)
            + m_kv * m_controller.getSetpoint();
    var voltsLower =
        m_controller.calculate(m_simLower.getAngularVelocityRPM() / 60)
            + m_kv * m_controller.getSetpoint();

    m_simUpper.setInputVoltage(voltsUpper);
    m_simLower.setInputVoltage(voltsLower);

    m_simUpper.update(0.02);
    m_simLower.update(0.02);

    inputs.rightVelocityRPS = m_simUpper.getAngularVelocityRPM() / 60;
    inputs.rightDesired = m_controller.getSetpoint();
    inputs.rightSupplyCurrent = m_simUpper.getCurrentDrawAmps();
    inputs.rightVoltage = voltsUpper;
    inputs.rightConnected = true;

    inputs.rightVelocityRPS = m_simLower.getAngularVelocityRPM() / 60;
    inputs.rightDesired = m_controller.getSetpoint();
    inputs.rightSupplyCurrent = m_simUpper.getCurrentDrawAmps();
    inputs.rightVoltage = voltsLower;
    inputs.rightConnected = true;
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
