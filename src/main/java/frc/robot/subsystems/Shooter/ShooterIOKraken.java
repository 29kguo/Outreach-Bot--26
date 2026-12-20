package frc.robot.subsystems.Shooter;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

public class ShooterIOKraken implements ShooterIO {
  private TalonFX m_feeder1motor;
  private TalonFX m_feeder2motor;

  public ShooterIOKraken(int Port1, int Port2, MotorAlignmentValue alignment) {
    m_feeder1motor = new TalonFX(Port1);
    m_feeder2motor = new TalonFX(Port2);

    m_feeder2motor.setControl(new Follower(Port2, alignment));
  }

  @Override
  public void updateInputs(ShooterInputs inputs) {
    inputs.voltage = m_feeder1motor.getSupplyVoltage().getValueAsDouble();
    inputs.current = m_feeder1motor.getSupplyCurrent().getValueAsDouble();
    inputs.output = m_feeder1motor.getMotorVoltage().getValueAsDouble();

    inputs.voltage = m_feeder2motor.getSupplyVoltage().getValueAsDouble();
    inputs.current = m_feeder2motor.getSupplyCurrent().getValueAsDouble();
    inputs.output = m_feeder2motor.getMotorVoltage().getValueAsDouble();
  }

  @Override
  public void setVoltage(double volt) {
    m_feeder1motor.setVoltage(volt);
    m_feeder2motor.setVoltage(volt);
  }

  @Override
  public void setCurrentLimits(double supplyLimit) {
    // m_feeder1motor
    //   .getConfigurator()
    //   .apply(m_shooterConfig.Cuu)
  }

  @Override
  public void setPIDFF(double kP, double kI, double kD, double kS) {
    //     var config = new SlotConfigs().withKP(p).withKI(i).withKD(d);
    // config.SlotNumber = 0;

    // m_voltageOutput.withFeedForward(ks);

    // m_motor.getConfigurator().apply(config, 0.0);
  }
}
