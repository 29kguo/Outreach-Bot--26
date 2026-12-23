package frc.robot.subsystems.Intake;

import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants.IntakeConstants;

public class IntakeIOSim implements IntakeIO {
  private DCMotorSim m_sim;
  private double m_voltage = 0.0;

  public IntakeIOSim() {

    var plant =
        LinearSystemId.createDCMotorSystem(
            IntakeConstants.kSimGearbox, IntakeConstants.kSimMOI, IntakeConstants.kSimGearing);
    m_sim = new DCMotorSim(plant, IntakeConstants.kSimGearbox);
  }

  @Override
  public void updateInputs(IntakeInputs inputs) {
    m_sim.setInputVoltage(m_voltage);
    m_sim.update(0.02);

    inputs.voltage = m_sim.getInputVoltage();
    inputs.current = m_sim.getCurrentDrawAmps();
    inputs.output = m_sim.getOutput(0);
  }

  @Override
  public void setVelocity(double voltage) {
    m_voltage = voltage;
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {}

  @Override
  public void setPIDFF(int slot, double p, double i, double d, double kv) {
    // no PID for sim
  }
}
