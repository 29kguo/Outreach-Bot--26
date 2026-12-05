// package frc.robot.subsystems.Drive;

// import static edu.wpi.first.units.Units.Degrees;
// import static edu.wpi.first.units.Units.Meters;
// import static edu.wpi.first.units.Units.Radians;
// import static edu.wpi.first.units.Units.Volts;

// import edu.wpi.first.hal.HALUtil;
// import edu.wpi.first.math.MathUtil;
// import edu.wpi.first.math.VecBuilder;
// import edu.wpi.first.math.controller.PIDController;
// import edu.wpi.first.math.geometry.Rotation2d;
// import edu.wpi.first.math.geometry.Transform2d;
// import edu.wpi.first.math.geometry.Translation2d;
// import edu.wpi.first.math.geometry.Twist2d;
// import edu.wpi.first.math.kinematics.ChassisSpeeds;
// import edu.wpi.first.math.kinematics.SwerveModulePosition;
// import edu.wpi.first.math.kinematics.SwerveModuleState;
// import edu.wpi.first.math.util.Units;
// import edu.wpi.first.units.measure.Angle;
// import edu.wpi.first.units.measure.Distance;
// import edu.wpi.first.wpilibj.Alert;
// import edu.wpi.first.wpilibj.Alert.AlertType;
// import edu.wpi.first.wpilibj.DriverStation;
// import edu.wpi.first.wpilibj.Filesystem;
// import edu.wpi.first.wpilibj.RobotBase;
// import edu.wpi.first.wpilibj.Timer;
// import edu.wpi.first.wpilibj2.command.Command;
// import edu.wpi.first.wpilibj2.command.SubsystemBase;
// import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
// import frc.lib.littletonUtils.AllianceRotateUtil;
// import frc.lib.littletonUtils.EqualsUtil;
// import frc.lib.littletonUtils.LoggedTunableNumber;
// import frc.lib.littletonUtils.PoseEstimator;
// import frc.lib.littletonUtils.PoseEstimator.TimestampedVisionUpdate;
// import frc.robot.Constants;
// import frc.robot.Constants.CurrentLimitConstants;
// import frc.robot.Constants.DriveConstants;
// import frc.robot.RobotState;
// import frc.robot.RobotState.RobotAction;
// import frc.robot.util.AlertManager;
// import frc.robot.util.MeshedDrivingController;
// import frc.robot.util.SubsystemProfiles;
// import java.util.HashMap;
// import java.util.List;
// import java.util.Map;
// import java.util.concurrent.locks.Lock;
// import java.util.concurrent.locks.ReentrantLock;
// import org.littletonrobotics.junction.AutoLogOutput;
// import org.littletonrobotics.junction.Logger;

// public class Drive extends SubsystemBase {

//   private final Module[] m_modules = new Module[4]; // FL, FR, BL, BR

//   public enum DriveProfiles {
//     kDefault,
//     kMeshedUserControls,
//     kStop,
//     kSafe,
//   }

//   private SubsystemProfiles<DriveProfiles> m_profiles;

//   private ChassisSpeeds m_desiredChassisSpeeds = new ChassisSpeeds();

//   private Rotation2d m_desiredHeading = new Rotation2d();

//   private PIDController m_driveController =
//       new PIDController(
//           DriveConstants.kDriveToPointP.get(), DriveConstants.kDriveToPointI.get(), 0.0);

//   private PIDController m_autoDriveController =
//       new PIDController(
//           DriveConstants.kDriveToPointAutoP.get(),
//           DriveConstants.kDriveToPointAutoI.get(),
//           DriveConstants.kDriveToPointAutoD.get());

//   private PIDController m_headingController =
//       new PIDController(
//           DriveConstants.kDriveToPointHeadingP.get(),
//           DriveConstants.kDriveToPointHeadingI.get(),
//           DriveConstants.kDriveToPointHeadingD.get());

//   private ChassisSpeeds m_userChassisSpeeds;

//   public Drive(
//       ModuleIO flModuleIO,
//       ModuleIO frModuleIO,
//       ModuleIO blModuleIO,
//       ModuleIO brModuleIO) {
//     m_modules[0] = new Module(flModuleIO, 0);
//     m_modules[1] = new Module(frModuleIO, 1);
//     m_modules[2] = new Module(blModuleIO, 2);
//     m_modules[3] = new Module(brModuleIO, 3);

//     // Start threads (no-op for each if no signals have been created)
//     PhoenixOdometryThread.getInstance().start();

//     Map<DriveProfiles, Runnable> periodicHash = new HashMap<>();
//     periodicHash.put(DriveProfiles.kDefault, this::defaultPeriodic);
//     periodicHash.put(DriveProfiles.kStop, this::stopPeriodic);

//     m_profiles = new SubsystemProfiles<>(periodicHash, DriveProfiles.kDefault);

//     m_driveController.setTolerance(Units.inchesToMeters(0.5));

//     AlertManager.registerAlert();

//     Logger.recordOutput("Hello", "My name is Katherine"); // DO NOT TOUCH OR CODE WILL BREAK
//   }

//   @Override
//   public void periodic() {
//     double start = HALUtil.getFPGATime();

//     LoggedTunableNumber.ifChanged(
//         hashCode(),
//         () -> {
//           m_driveController.setP(DriveConstants.kDriveToPointP.get());
//           m_driveController.setI(DriveConstants.kDriveToPointI.get());
//           m_driveController.setD(DriveConstants.kDriveToPointD.get());
//         },
//         DriveConstants.kDriveToPointP,
//         DriveConstants.kDriveToPointI,
//         DriveConstants.kDriveToPointD);

//     m_profiles.getPeriodicFunctionTimed().run();

//     double modulePeriodicStart = HALUtil.getFPGATime();
//     for (var module : m_modules) {
//       module.periodic();
//     }
//     Logger.recordOutput(
//         "PeriodicTime/ModulePeriodic", (HALUtil.getFPGATime() - modulePeriodicStart) / 1000.0);

//     // Stop moving when disabled
//     if (DriverStation.isDisabled()) {
//       for (var module : m_modules) {
//         module.stop();
//       }
//     }
//     // Log empty setpoint states when disabled
//     // if (DriverStation.isDisabled()) {
//     // Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
//     // Logger.recordOutput("SwerveStates/SetpointsOptimized", new
//     // SwerveModuleState[] {});
//     // }

//     Logger.recordOutput("States/DriveProfile", m_profiles.getCurrentProfile());

//     RobotState.getInstance()
//         .getGenerator()
//         .setDriveData()
//             getChassisSpeeds(),

//     Logger.recordOutput("PeriodicTime/Drive", (HALUtil.getFPGATime() - start) / 1000.0);
//   }

//   public void defaultPeriodic() {
//     runVelocity(m_desiredChassisSpeeds);

//     Logger.recordOutput("Drive/DesiredHeading", m_desiredHeading.getDegrees());
//     Logger.recordOutput("Drive/DesiredSpeeds", m_desiredChassisSpeeds);
//     Logger.recordOutput("Drive/MeasuredSpeeds", getChassisSpeeds());
//   }

//   public void characterizationPeriodic() {
//     Logger.recordOutput("Drive/DesiredHeading", m_desiredHeading.getDegrees());
//     Logger.recordOutput("Drive/DesiredSpeeds", m_desiredChassisSpeeds);
//     Logger.recordOutput("Drive/MeasuredSpeeds", getChassisSpeeds());
//     }

//   public void stopPeriodic() {
//     runVelocity(new ChassisSpeeds());
//   }

//   /**
//    * Runs the drive at the desired velocity.
//    *
//    * @param speeds Speeds in meters/sec
//    */
//   @SuppressWarnings("unused")
//   public void runVelocity(ChassisSpeeds speeds) {
//     // Calculate module setpoints
//     ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);

//     // "Universal negative sign" (should not be required but i'll leave it as an
//     // option)
//     if (RobotBase.isReal() && DriveConstants.kRealReversed) {
//       if (DriverStation.isTeleopEnabled()) {
//         discreteSpeeds.vxMetersPerSecond = -discreteSpeeds.vxMetersPerSecond;
//         discreteSpeeds.vyMetersPerSecond = -discreteSpeeds.vyMetersPerSecond;
//       }
//       discreteSpeeds.omegaRadiansPerSecond = -discreteSpeeds.omegaRadiansPerSecond;
//     } else if (RobotBase.isSimulation() && DriveConstants.kSimReversed) {
//       discreteSpeeds.vxMetersPerSecond = -discreteSpeeds.vxMetersPerSecond;
//       discreteSpeeds.vyMetersPerSecond = -discreteSpeeds.vyMetersPerSecond;
//       discreteSpeeds.omegaRadiansPerSecond = -discreteSpeeds.omegaRadiansPerSecond;
//     }

//     SwerveModuleState[] setpointStates =
//         DriveConstants.kDriveKinematics.toSwerveModuleStates(discreteSpeeds);

//     for (int i = 0; i < 4; i++) {
//       m_modules[i].runSetpoint(setpointStates[i]);
//     }

//     // Log setpoint states
//     Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
//   }

//   public void setDesiredChassisSpeeds(ChassisSpeeds speeds) {
//     Logger.recordOutput("Drive/speed", speeds);
//     m_desiredChassisSpeeds = speeds;
//     m_userChassisSpeeds = speeds;
//   }

//   public ChassisSpeeds getDesiredChassisSpeeds() {
//     return m_desiredChassisSpeeds;
//   }

//   public ChassisSpeeds getChassisSpeeds() {
//     return DriveConstants.kDriveKinematics.toChassisSpeeds(getModuleStates());
//   }

//   public void setDesiredHeading(Rotation2d heading) {
//     m_desiredHeading = heading;
//   }

//   public void setCoast() {
//     for (int i = 0; i < m_modules.length; i++) {
//       m_modules[i].setBrakeMode(false);
//     }
//   }

//   public void setBrake() {
//     for (int i = 0; i < m_modules.length; i++) {
//       m_modules[i].setBrakeMode(true);
//     }
//   }

//   public void setDriveCoast() {
//     for (int i = 0; i < m_modules.length; i++) {
//       m_modules[i].setDriveBrakeMode(false);
//     }
//   }

//   public void setDriveBrake() {
//     for (int i = 0; i < m_modules.length; i++) {
//       m_modules[i].setDriveBrakeMode(true);
//     }
//   }

//   /**
//    * Stops the drive and turns the modules to an X arrangement to resist movement. The modules
// will
//    * return to their normal orientations when the profile changes away from kStop and a new
//    * ChassisSpeeds is requested.
//    */
//   public void stopWithX() {
//     Rotation2d[] headings = new Rotation2d[4];
//     for (int i = 0; i < 4; i++) {
//       headings[i] = DriveConstants.kModuleTranslations[i].getAngle();
//     }
//     DriveConstants.kDriveKinematics.resetHeadings(headings);
//     stop();
//   }

//   /** Returns the module states (turn angles and drive velocities) for all of the modules. */
//   @AutoLogOutput(key = "SwerveStates/Measured")
//   private SwerveModuleState[] getModuleStates() {
//     SwerveModuleState[] states = new SwerveModuleState[4];
//     for (int i = 0; i < 4; i++) {
//       states[i] = m_modules[i].getState();
//     }
//     return states;
//   }

//   /** Returns the module positions (turn angles and drive positions) for all of the modules. */
//   @SuppressWarnings("unused")
//   private SwerveModulePosition[] getModulePositions() {
//     SwerveModulePosition[] states = new SwerveModulePosition[4];
//     for (int i = 0; i < 4; i++) {
//       states[i] = m_modules[i].getPosition();
//     }
//     return states;
//   }

//   public boolean headingWithinTolerance() {
//     return Math.abs(m_headingController.getError()) < Units.degreesToRadians(5);
//   }

//   // Last supply current limit set on the modules (NaN until something sets one)
//   private double m_supplyCurrentLimit = Double.NaN;

//   public void setModuleCurrentLimits(double supplyLimit) {
//     m_supplyCurrentLimit = supplyLimit;
//     for (var module : m_modules) {
//       module.setCurrentLimits(supplyLimit);
//     }
//   }

//   public double getSupplyCurrentLimit() {
//     return m_supplyCurrentLimit;
//   }

//   public DriveProfiles getCurrentProfile() {
//     return m_profiles.getCurrentProfile();
//   }

//   /** Returns the average velocity of the modules in radians/sec. */
//   public double getFFCharacterizationVelocity() {
//     double output = 0.0;
//     for (int i = 0; i < 4; i++) {
//       output += m_modules[i].getDriveVelocity() / 4.0;
//     }
//     return output;
//   }

//   /** Returns the position of each module in radians. */
//   public double[] getWheelRadiusCharacterizationPositions() {
//     double[] values = new double[4];
//     for (int i = 0; i < 4; i++) {
//       values[i] = m_modules[i].getWheelRadiusCharacterizationPosition();
//     }
//     return values;
//   }

//   public double getMaxWheelSpeed() {
//     double maxVelo = 0.0;
//     for (var module : m_modules) {
//       maxVelo = Math.max(maxVelo, Math.abs(module.getDriveVelocity()));
//     }
//     return maxVelo;
//   }
// }
