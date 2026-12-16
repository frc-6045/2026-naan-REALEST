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

public class Feeder extends SubsystemBase {
  private final SparkFlex m_FeederMotor;
  private final SparkFlex m_IntakeBlackRollerMotor;
  private final RelativeEncoder m_FeederEncoder;
  private final RelativeEncoder m_BlackRollerEncoder;
  private final SparkFlexConfig m_config = new SparkFlexConfig();
  private final TelemetryTable m_telemetry = Telemetry.getTable("Feeder");

  @SuppressWarnings("deprecation")
  public Feeder() {
    m_FeederMotor = new SparkFlex(CANPort.CAN_S0, MotorConstants.kFeederMotorCanID, MotorType.kBrushless); // TODO: Not sure what to put for CANPort
    m_IntakeBlackRollerMotor = new SparkFlex(CANPort.CAN_S0, MotorConstants.kIntakeBlackRollerMotorCanID, MotorType.kBrushless);
    m_FeederEncoder = m_FeederMotor.getEncoder();
    m_BlackRollerEncoder = m_IntakeBlackRollerMotor.getEncoder();

    updateMotorSettings(m_FeederMotor, true);
    updateMotorSettings(m_IntakeBlackRollerMotor, false);
    

    // Initialize SmartDashboard values
    m_telemetry.log("Speed", 0);
    m_telemetry.log("Current", 0);
  }

  private void updateMotorSettings(SparkFlex motor, boolean inverted) {
    m_config
        .inverted(inverted)
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(MotorConstants.kFeederCurrentLimit)
        .openLoopRampRate(0.167)
        .closedLoopRampRate(0.167);
    m_config.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder);
    
        motor.configure(m_config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
  }

  public void setSpeed(double speed) {
    double requestedSpeed = speed;
    speed = Math.clamp(speed, -MotorConstants.kFeederMotorMaximumSpeed, MotorConstants.kFeederMotorMaximumSpeed);

    if (Math.abs(requestedSpeed) > Math.abs(speed)) {
      String warning = String.format("Feeder speed clamped: requested %.2f, limited to %.2f",
                                     requestedSpeed, speed);
      DriverStationErrors.reportWarning(warning, false);
    }

    m_FeederMotor.setThrottle(-speed);
    m_IntakeBlackRollerMotor.setThrottle(speed);
    m_telemetry.log("Speed", -speed);
  }

  /**
   * Selectively run the feeder motor and/or the intake black roller at the given speed.
   * @param speed target duty-cycle (clamped to kFeederMotorMaximumSpeed)
   * @param runFeeder set true to run the feeder motor
   * @param runBlackRoller set true to run the intake black roller
   */
  public void setSpeed(double speed, boolean runFeeder, boolean runBlackRoller) {
    double requestedSpeed = speed;
    speed = Math.clamp(speed, -MotorConstants.kFeederMotorMaximumSpeed, MotorConstants.kFeederMotorMaximumSpeed);

    if (Math.abs(requestedSpeed) > Math.abs(speed)) {
      String warning = String.format("Feeder speed clamped: requested %.2f, limited to %.2f",
                                     requestedSpeed, speed);
      DriverStationErrors.reportWarning(warning, false);
    }

    if (runFeeder) m_FeederMotor.setThrottle(-speed);;
    if (runBlackRoller) m_IntakeBlackRollerMotor.setThrottle(speed);
    m_telemetry.log("Speed", -speed);
  }

  public void stopFeederMotor() {
    m_FeederMotor.stopMotor();
    m_IntakeBlackRollerMotor.stopMotor();
    m_telemetry.log("Speed", 0);
  }

  public double getCurrent() {
    return m_FeederMotor.getOutputCurrent().get();
  }

  @Override
  public void periodic() {
    double feederCurrent = m_FeederMotor.getOutputCurrent().get();
    double blackRollerCurrent = m_IntakeBlackRollerMotor.getOutputCurrent().get();
    m_telemetry.log("Current", feederCurrent);

    LoggingUtils.logSpark("Feeder/FeederMotor", m_FeederMotor, m_FeederEncoder, feederCurrent);
    LoggingUtils.logSpark("Feeder/BlackRoller", m_IntakeBlackRollerMotor, m_BlackRollerEncoder, blackRollerCurrent);
  }
}
