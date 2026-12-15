package frc.robot.subsystems.shooterSystem;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import org.wpilib.math.util.MathUtil;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants.MotorConstants;
import frc.robot.Constants.Translations;
import frc.robot.util.LoggingUtils;

public class Spindexer extends SubsystemBase {
  private final SparkFlex m_SpindexerMotor;
  private final RelativeEncoder m_Encoder;
  private final SparkFlexConfig m_config = new SparkFlexConfig();

  @SuppressWarnings("deprecation")
  public Spindexer() {
    m_SpindexerMotor = new SparkFlex(CANPort.CAN_S0, MotorConstants.kSpindexerMotorCanID, MotorType.kBrushless); // TODO: Not sure what to put for CANPort

    updateMotorSettings();
    m_SpindexerMotor.configure(m_config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
    m_Encoder = m_SpindexerMotor.getEncoder();

    // Initialize SmartDashboard values
    Translations.subsystemSpindexerTable.log("Speed", 0);
    Translations.subsystemSpindexerTable.log("Velocity (RPM)", 0);
  }

  private void updateMotorSettings() {
    m_config
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(MotorConstants.kSpindexerCurrentLimit)
        .openLoopRampRate(0.167)
        .closedLoopRampRate(0.167);
    m_config.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder);
  }

  public void setSpeed(double speed) {
    double requestedSpeed = speed;
    speed = Math.clamp(speed, -MotorConstants.kSpindexerMotorMaximumSpeed, MotorConstants.kSpindexerMotorMaximumSpeed);

    if (Math.abs(requestedSpeed) > Math.abs(speed)) {
      String warning = String.format("Spindexer speed clamped: requested %.2f, limited to %.2f",
                                     requestedSpeed, speed);
      DriverStationErrors.reportWarning(warning, false);
    }

    m_SpindexerMotor.setThrottle(speed);
    Translations.subsystemSpindexerTable.log("Speed", speed);
  }

  public void stopSpindexerMotor() {
    m_SpindexerMotor.stopMotor();
    Translations.subsystemSpindexerTable.log("Speed", 0);
  }

  public double getRPM() {
    return m_Encoder.getVelocity().get();
  }

  public double getCurrent() {
    return m_SpindexerMotor.getOutputCurrent().get();
  }

  @Override
  public void periodic() {
    Translations.subsystemSpindexerTable.log("Velocity (RPM)", getRPM());
    double current = getCurrent();
    Translations.subsystemSpindexerTable.log("Current", current);

    LoggingUtils.logSpark("Spindexer", m_SpindexerMotor, m_Encoder, current);
  }
}
