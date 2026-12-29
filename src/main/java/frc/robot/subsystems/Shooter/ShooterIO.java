package frc.robot.subsystems.Shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
  @AutoLog
  public static class ShooterInputs {
    public double upperVelocityRPS;
    public double lowerVelocityRPS;

    public double lowerDesired;
    public double upperDesired;

    public double lowerSupplyCurrent;
    public double upperSupplyCurrent;

    public double lowerStatorCurrent;
    public double upperStatorCurrent;

    public double lowerVoltage;
    public double upperVoltage;

    public boolean lowerConnected;
    public boolean upperConnected;
  }

  public void updateInputs(ShooterInputs inputs);

  public void setVelocity(double velocity);

  public void setVoltage(double volts);

  public void setCurrentLimits(double supplyLimit);

  public void setPIDFF(
      int slot,
      double p,
      double i,
      double d,
      double upperKv,
      double upperKs,
      double lowerKv,
      double lowerKs);

  public void setSlot(int slot);
}
