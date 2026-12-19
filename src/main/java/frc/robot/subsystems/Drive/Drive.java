package frc.robot.subsystems.Drive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.lib.littletonUtils.AllianceRotateUtil;
import frc.lib.littletonUtils.EqualsUtil;
import frc.lib.littletonUtils.LoggedTunableNumber;
import frc.lib.littletonUtils.PoseEstimator;
import frc.lib.littletonUtils.PoseEstimator.TimestampedVisionUpdate;
import frc.robot.Constants;
import frc.robot.Constants.CurrentLimitConstants;
import frc.robot.Constants.DriveConstants;

public class Drive extends SubsystemBase {
  private final GyroIO m_gyroIO;
  private final GyroIO.GyroIOInputs m_gyroInputs = new GyroIO.GyroIOInputs();
  private final Module[] m_modules = new Module[4]; // FL, FR, BL, BR

  private final Alert m_gyroDisconnectedAlert = new Alert("Gyro Disconnected", AlertType.kError);

  // Tracks position from wheels + gyro. No cameras, so it drifts over time.
  private final SwerveDriveOdometry m_odometry;
  private final Field2d m_field = new Field2d();

  // For AdvantageScope / Elastic: what the wheels are doing vs. what we asked for.
  private final StructArrayPublisher<SwerveModuleState> m_measuredPub =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("Swerve/Measured", SwerveModuleState.struct)
          .publish();
  private final StructArrayPublisher<SwerveModuleState> m_desiredPub =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("Swerve/Desired", SwerveModuleState.struct)
          .publish();

  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    m_gyroIO = gyroIO;
    m_modules[0] = new Module(flModuleIO, 0);
    m_modules[1] = new Module(frModuleIO, 1);
    m_modules[2] = new Module(blModuleIO, 2);
    m_modules[3] = new Module(brModuleIO, 3);

    m_gyroIO.updateInputs(m_gyroInputs);
    for (Module module : m_modules) {
      module.updateInputs();
    }
    m_odometry =
        new SwerveDriveOdometry(
            DriveConstants.kDriveKinematics, getRotation(), getModulePositions());
    SmartDashboard.putData("Field", m_field);
  }

  @Override
  public void periodic() {
    // 1. Read all hardware.
    m_gyroIO.updateInputs(m_gyroInputs);
    for (Module module : m_modules) {
      module.updateInputs();
    }
    for (Module module : m_modules) {
      module.periodic();
    }
    m_gyroDisconnectedAlert.set(!m_gyroInputs.connected);

    // 2. Update odometry.
    m_odometry.update(getRotation(), getModulePositions());
    m_field.setRobotPose(m_odometry.getPoseMeters());

    // 3. Publish debugging info.
    m_measuredPub.set(getModuleStates());
    SmartDashboard.putNumber("Swerve/HeadingDeg", getRotation().getDegrees());
    for (Module module : m_modules) {
      // Raw absolute angles: use these to find the CANcoder offsets.
      SmartDashboard.putNumber(
          "Swerve/Module" + module.getIndex() + " encoder rot", module.getEncoderRotations());
    }
  }

  /** Runs the drive at the desired ROBOT-relative speeds (+x forward, +y left, +omega CCW). */
  public void runVelocity(ChassisSpeeds speeds) {
    // Corrects for the robot rotating while it translates during one 20 ms loop.
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);

    SwerveModuleState[] setpointStates =
        DriveConstants.kDriveKinematics.toSwerveModuleStates(discreteSpeeds);
    // If any wheel would exceed max speed, scale all of them down together.
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, DriveConstants.kMaxLinearSpeed);

    for (int i = 0; i < 4; i++) {
      m_modules[i].runSetpoint(setpointStates[i]);
    }
    m_desiredPub.set(setpointStates);
  }

  /** Runs the drive at FIELD-relative speeds (+x away from the driver, +y driver's left). */
  public void runFieldRelative(ChassisSpeeds fieldSpeeds) {
    runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(fieldSpeeds, getRotation()));
  }

  public void stop() {
    for (Module module : m_modules) {
      module.stop();
    }
  }

  /** Call with the robot facing directly AWAY from the driver. */
  public void zeroHeading() {
    m_gyroIO.setYaw(new Rotation2d());
    m_odometry.resetPosition(new Rotation2d(), getModulePositions(), new Pose2d());
  }

  public void resetPose(Pose2d pose) {
    m_odometry.resetPosition(getRotation(), getModulePositions(), pose);
  }

  public Rotation2d getRotation() {
    return m_gyroInputs.yawPosition;
  }

  public Pose2d getPose() {
    return m_odometry.getPoseMeters();
  }

  public ChassisSpeeds getChassisSpeeds() {
    return DriveConstants.kDriveKinematics.toChassisSpeeds(getModuleStates());
  }

  private SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = m_modules[i].getState();
    }
    return states;
  }

  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      positions[i] = m_modules[i].getPosition();
    }
    return positions;
  }
}
