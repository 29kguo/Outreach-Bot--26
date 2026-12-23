package frc.robot.subsystems.Shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
  @AutoLog
  public static class ShooterInputs {
    public double motor1voltage;
    public double motor1current;
    public double motor1output;
    public double motor1velocity;

    public double motor2voltage;
    public double motor2current;
    public double motor2output;
    public double motor2velocity;
  }

  public void updateInputs(ShooterInputs inputs);

  public void setVelocity(double velocity);

  public void setCurrentLimits(double supplyLimit);

  public void setPIDFF(double kP, double kI, double kD, double kS);
}
