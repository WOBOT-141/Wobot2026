package frc.robot.subsystems;

import org.littletonrobotics.junction.AutoLogOutput;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.XYVector;
import frc.robot.Constants.DriveConstants;

public class Drivetrain extends SubsystemBase {

  private SwerveModule[] _wheels;
  private SwerveDriveKinematics m_kinematics;
  private IGyro m_gyro;
  private boolean m_isTipping = false;
  private boolean m_climbing = false;
  private double m_tipMagnitude;
  private double m_tipDirection_deg;
  private double m_tipThreshold = 10;
  private ChassisSpeeds speeds;
  SwerveModuleState[] setpointStates;

  @AutoLogOutput
  SwerveModuleState[] swerveStatesArray;

  StructArrayPublisher<SwerveModuleState> arrayPublisher = NetworkTableInstance.getDefault()
      .getStructArrayTopic("swerveModuleState", SwerveModuleState.struct).publish();

  public Drivetrain(SwerveModule[] wheels, SwerveDriveKinematics kinematics, IGyro gyro) {
    m_kinematics = kinematics;
    _wheels = wheels;
    m_gyro = gyro;
  }

  public void setClimbing(boolean climb) {
    m_climbing = climb;
  }

  public void driveWithGyro(double translationAngle_deg, double translationSpeed_perc, double rotationalSpeed_perc,
      boolean fromSticks) {
    double m_translationAngle_deg = translationAngle_deg - m_gyro.getRealGyroAngle();
    if (m_isTipping && !m_climbing) {
      m_translationAngle_deg = m_tipDirection_deg;
      translationSpeed_perc = m_tipMagnitude / (m_tipThreshold * 2);
      rotationalSpeed_perc = 0;
    }

    if (failedNaNcheck(m_translationAngle_deg, translationSpeed_perc, rotationalSpeed_perc))
      return;
      
    double normalizingFactor = 1;

    if (m_translationAngle_deg == 0 && translationSpeed_perc == 0 && rotationalSpeed_perc == 0) {
      for (int i = 0; i < _wheels.length; ++i) {
        _wheels[i].cancelMovement();
      }
      return;
    }

    // Calculate each wheel's angle and speed
    for (int i = 0; i < _wheels.length; ++i) {
      double wheelX = _wheels[i].get_xPos();
      double wheelY = _wheels[i].get_yPos();

      XYVector translationVector = getTranslationVector(translationSpeed_perc, m_translationAngle_deg);
      double rotationAngle = getRotationAngle(wheelY, wheelY, m_translationAngle_deg, rotationalSpeed_perc);
      XYVector rotationVector = getRotationVector(rotationAngle, rotationalSpeed_perc, wheelX, wheelY);
      XYVector resultXY = new XYVector(translationVector.X + rotationVector.X, translationVector.Y + rotationVector.Y);

      double resultSpeed_perc = Math.sqrt(Math.pow(resultXY.Y, 2) + Math.pow(resultXY.X, 2));

      // normalizing the vectors
      if (resultSpeed_perc > normalizingFactor) {
        normalizingFactor = resultSpeed_perc;
      }

      double omegaRadiansPerSec = Math.PI * rotationalSpeed_perc; //Idk how to calculate this -- Basically how fast you want the robot to rotate

      speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
          resultXY.X / normalizingFactor,
          resultXY.Y / normalizingFactor,
          omegaRadiansPerSec,
          m_gyro.getRotationAs2d()
      );

      setpointStates = m_kinematics.toSwerveModuleStates(speeds);
      SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, DriveConstants.maxSpeedMetersPerSec);
    }
  }

  public boolean failedNaNcheck(double translationAngle_deg, double translationSpeed_perc,
      double rotationalSpeed_perc) {

    if (Double.isNaN(translationAngle_deg) || Double.isNaN(translationSpeed_perc)
        || Double.isNaN(rotationalSpeed_perc)) {
      System.out.println("ERROR: A Drivetrain commanded value is NaN!!!");
      System.out.printf("translationSpeed:%.3f  translationAngle:%.3f  rotationalSpeed:%.3f\n", translationSpeed_perc,
          translationAngle_deg, rotationalSpeed_perc);

      for (SwerveModule swerveModule : _wheels) {
        swerveModule.cancelMovement();
      }
      return true;
    }
    return false;
  }

  public XYVector getRotationVector(double rotationAngle_deg, double rotationalSpeed_perc, double deltaX,
      double deltaY) {
    double rotationalspeedY = Math.sin(Math.toRadians(rotationAngle_deg)) * Math.abs(rotationalSpeed_perc);
    double rotationalspeedX = Math.cos(Math.toRadians(rotationAngle_deg)) * Math.abs(rotationalSpeed_perc);
    if (deltaX == 0 && deltaY == 0) {
      rotationalspeedX = 0;
      rotationalspeedY = 0;
    }
    return new XYVector(rotationalspeedX, rotationalspeedY);
  }

  public XYVector getTranslationVector(double translationSpeed_perc, double translationAngle_deg) {
    double linDeltaY = Math.sin(Math.toRadians(translationAngle_deg)) * translationSpeed_perc;
    double linDeltaX = Math.cos(Math.toRadians(translationAngle_deg)) * translationSpeed_perc;
    return new XYVector(linDeltaX, linDeltaY);
  }

  public double getRotationAngle(double deltaX, double deltaY, double translationAngle_deg,
      double rotationalSpeed_perc) {
    // alpha is the angle of the vector to the wheel location
    // with respect forward and in degrees
    double alpha = 0;
    double RotationAngle_deg = 0.0;

    if (deltaY == 0 && deltaX > 0) {
      // If the wheel is aligned with the center of rotation on the Y axis and
      // positive on the X axis alpha = 90
      alpha = 90;
    } else if (deltaY == 0 && deltaX < 0) {
      // If the wheel is aligned with the center of rotation on the Y axis and
      // negative on the X axis alpha = -90
      alpha = -90;
    } else if (deltaY == 0 && deltaX == 0) {
      // If the wheel is aligned with the center of rotation on both axis the alpha
      // should be the translation angle
      alpha = translationAngle_deg;
    } else {
      // Otherwise use atan2 of delta X and delta Y to find angle -- Uses this for
      // current drivetrain
      alpha = Math.toDegrees(Math.atan2(deltaY, deltaX));
    }

    if (rotationalSpeed_perc > 0) {
      // If rotating clockwise subtract 90 to alpha to get angle
      RotationAngle_deg = alpha - 90;
    } else if (rotationalSpeed_perc < 0) {
      // If rotating counter clockwise add 90 from alpha to get angle
      RotationAngle_deg = alpha + 90;
    }

    return RotationAngle_deg;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    arrayPublisher.set(setpointStates); //Debugging
  }

  public void stopMotors() {
    driveWithGyro(0, 0, 0, false);
  }

  public void lockWheels() {
    for (int i = 0; i < _wheels.length; i++) {
      _wheels[i].goToLockPosition();
    }
  }
}
