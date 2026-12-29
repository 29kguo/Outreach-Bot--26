package frc.robot.subsystems.Shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
  @AutoLog
  public static class ShooterInputs {
    public double leftVelocityRPS;
    public double rightVelocityRPS;

    public double leftDesired;
    public double rightDesired;

    public double leftSupplyCurrent;
    public double rightSupplyCurrent;

    public double leftStatorCurrent;
    public double rightStatorCurrent;

    public double leftVoltage;
    public double rightVoltage;

    public boolean leftConnected;
    public boolean rightConnected;
  }

  public void updateInputs(ShooterInputs inputs);

  public void setVelocity(double velocity);

  public void setCurrentLimits(double supplyLimit);

  public void setPIDFF(int slot, double p, double i, double d, double kv, double ks);

  public void setSlot(int slot);
}
