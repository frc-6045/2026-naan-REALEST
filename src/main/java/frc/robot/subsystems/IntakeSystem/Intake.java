package frc.robot.subsystems.IntakeSystem;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.SparkFlexConfig;

import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import org.wpilib.math.util.MathUtil;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants.MotorConstants;
import frc.robot.util.LoggingUtils;
import org.littletonrobotics.junction.Logger;

public class Intake extends SubsystemBase {
  private final SparkFlex m_IntakeMotorLeft;
  private final SparkFlex m_IntakeMotorRight;
  private final RelativeEncoder m_LeftEncoder;
  private final RelativeEncoder m_RightEncoder;
  private final SparkFlexConfig m_config = new SparkFlexConfig();
  private final TelemetryTable m_telemetry = Telemetry.getTable("Intake");
  private double m_TargetSpeed = 0.0;

  @SuppressWarnings("deprecation")
  public Intake() {
    m_IntakeMotorLeft = new SparkFlex(CANPort.CAN_S0, MotorConstants.kIntakeMotorLeftCanID, MotorType.kBrushless); // TODO: not sure what to put for CANPort
    m_IntakeMotorRight = new SparkFlex(CANPort.CAN_S0, MotorConstants.kIntakeMotorRightCanID, MotorType.kBrushless);
    m_LeftEncoder = m_IntakeMotorLeft.getEncoder();
    m_RightEncoder = m_IntakeMotorRight.getEncoder();

    updateMotorSettings();
    m_IntakeMotorLeft.configure(m_config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
    m_IntakeMotorRight.configure(m_config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

    // Initialize SmartDashboard values
    m_telemetry.log("Subsystem: Intake/Speed", 0);
  }

  private void updateMotorSettings() {
    m_config
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(MotorConstants.kIntakeCurrentLimit)
        .inverted(true)
        .openLoopRampRate(0.167)
        .closedLoopRampRate(0.167);
    m_config.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder);
  }

  public void setSpeed(double speed) {
    double requestedSpeed = speed;
    speed = Math.clamp(speed, -MotorConstants.kIntakeMotorMaximumSpeed, MotorConstants.kIntakeMotorMaximumSpeed);

    // Alert if speed was clamped (configuration issue)
    if (Math.abs(requestedSpeed) > Math.abs(speed)) {
      String warning = String.format("Intake speed clamped: requested %.2f, limited to %.2f",
                                     requestedSpeed, speed);
      DriverStationErrors.reportWarning(warning, false);
    }

    m_TargetSpeed = speed;
  }

  public void stopIntakeMotor() {
    m_TargetSpeed = 0.0;
  }

  public double getCurrent() {
    return m_IntakeMotorLeft.getOutputCurrent().get();
  }

  @Override
  public void periodic() {
    m_IntakeMotorLeft.setThrottle(m_TargetSpeed);
    m_IntakeMotorRight.setThrottle(-m_TargetSpeed);
    m_telemetry.log("Speed", m_TargetSpeed);
    m_telemetry.log("Left Actual Speed", m_LeftEncoder.getVelocity());
    m_telemetry.log("Right Actual Speed", m_RightEncoder.getVelocity());
    m_telemetry.log("Velocity", m_TargetSpeed);

    Logger.recordOutput("Intake/TargetSpeed", m_TargetSpeed);
    LoggingUtils.logSpark("Intake/Left", m_IntakeMotorLeft, m_LeftEncoder);
    LoggingUtils.logSpark("Intake/Right", m_IntakeMotorRight, m_RightEncoder);
  }
}
