package frc.robot.subsystems.Intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {
  @AutoLog
  public static class IntakeInputs {
    public double velocityRPS;

    public double desired;

    public double supplyCurrent;

    public double statorCurrent;

    public double voltage;

    public boolean connected;
  }

  public void updateInputs(IntakeInputs inputs);

  public void setVelocity(double velocity);

  public void setVoltage(double volts);

  public void setCurrentLimits(double supplyLimit);

  public void setPIDFF(int slot, double p, double i, double d, double kv, double ks);

  public void setSlot(int slot);
}
