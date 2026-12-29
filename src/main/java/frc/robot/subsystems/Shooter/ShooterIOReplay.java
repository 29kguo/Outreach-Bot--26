package frc.robot.subsystems.Shooter;

public class ShooterIOReplay implements ShooterIO {
  @Override
  public void updateInputs(ShooterInputs inputs) {}

  @Override
  public void setVelocity(double velocity) {}

  @Override
  public void setVoltage(double volts) {}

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
      double lowerKs) {}

  @Override
  public void setSlot(int slot) {}
}
