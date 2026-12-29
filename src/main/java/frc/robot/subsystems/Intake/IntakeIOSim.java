package frc.robot.subsystems.Intake;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants.IntakeConstants;

public class IntakeIOSim implements IntakeIO {
  private DCMotorSim m_sim;
  private PIDController m_controller = new PIDController(0.0, 0.0, 0.0);
  private double m_kv = 0.0;

  public IntakeIOSim() {

    var plant =
        LinearSystemId.createDCMotorSystem(
            IntakeConstants.kSimGearbox, IntakeConstants.kSimMOI, IntakeConstants.kSimGearing);

    m_sim = new DCMotorSim(plant, IntakeConstants.kSimGearbox);
  }

  @Override
  public void updateInputs(IntakeInputs inputs) {
    var volts =
        m_controller.calculate(m_sim.getAngularVelocityRPM() / 60)
            + m_kv * m_controller.getSetpoint();
    m_sim.setInputVoltage(volts);
    m_sim.update(0.02);

    inputs.velocityRPS = m_sim.getAngularVelocityRPM() / 60;
    inputs.desired = m_controller.getSetpoint();
    inputs.supplyCurrent = m_sim.getCurrentDrawAmps();
    inputs.voltage = volts;
    inputs.connected = true;
  }

  @Override
  public void setVelocity(double velocity) {
    m_controller.setSetpoint(velocity);
  }

  @Override
  public void setVoltage(double volts) {
    m_controller.setSetpoint(volts);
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
