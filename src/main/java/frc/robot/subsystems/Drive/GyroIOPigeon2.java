package frc.robot.subsystems.Drive;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants.Ports;

public class GyroIOPigeon2 implements GyroIO {
  private final Pigeon2 m_pigeon = new Pigeon2(Ports.kPigeon, Ports.kDriveCanivoreName);
  private final StatusSignal<Angle> m_yaw = m_pigeon.getYaw();
  private final StatusSignal<AngularVelocity> m_yawVelocity = m_pigeon.getAngularVelocityZWorld();

  public GyroIOPigeon2() {
    m_pigeon.setYaw(Degrees.of(0.0));
    BaseStatusSignal.setUpdateFrequencyForAll(100.0, m_yaw, m_yawVelocity);
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.connected = BaseStatusSignal.refreshAll(m_yaw, m_yawVelocity).isOK();
    // Pigeon 2 yaw is counterclockwise-positive, which matches WPILib.
    inputs.yawPosition = Rotation2d.fromDegrees(m_yaw.getValue().in(Degrees));
    inputs.yawVelocityRadPerSec = m_yawVelocity.getValue().in(RadiansPerSecond);
  }

  @Override
  public void setYaw(Rotation2d yaw) {
    m_pigeon.setYaw(Degrees.of(yaw.getDegrees()));
  }
}
