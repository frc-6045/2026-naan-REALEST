package frc.robot.subsystems.IntakeSystem;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants.MotorConstants;

import org.littletonrobotics.junction.Logger;

public class IntakePivot extends SubsystemBase {
  private final SparkFlex m_IntakeDeployMotor;
  private final AbsoluteEncoder m_AbsoluteEncoder;
  private final PIDController m_PID;
  private final ArmFeedforward m_Feedforward;
  private final SparkFlexConfig m_config = new SparkFlexConfig();
  private final SlewRateLimiter m_RampLimiter = new SlewRateLimiter(MotorConstants.kIntakeRampRate);
  private final TelemetryTable m_telemetry = Telemetry.getTable("Intake Pivot");
  private double m_TargetSpeed = 0.0;

  @SuppressWarnings("deprecation")
  public IntakePivot() {
    m_IntakeDeployMotor = new SparkFlex(CANPort.CAN_S0, MotorConstants.kIntakeDeployMotorCanID, MotorType.kBrushless); // TODO: Not sure what to put for CANPort
    m_AbsoluteEncoder = m_IntakeDeployMotor.getAbsoluteEncoder();
    m_PID = new PIDController(2,0,0);
    m_PID.enableContinuousInput(0, 1);
    m_PID.setTolerance(.067);
    m_Feedforward = new ArmFeedforward(
        MotorConstants.kIntakePivotKS,
        MotorConstants.kIntakePivotKG,
        MotorConstants.kIntakePivotKV);

    updateMotorSettings();
    m_IntakeDeployMotor.configure(m_config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

    // Initialize SmartDashboard values
    m_telemetry.log("Speed", 0);
  }

  private void updateMotorSettings() {
    m_config
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(MotorConstants.kIntakePivotCurrentLimit)
        .openLoopRampRate(0.167)
        .closedLoopRampRate(0.167);
    m_config.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder);
  }

  public void setSpeed(double speed) {
    double requestedSpeed = speed;
    speed = Math.clamp(speed, -MotorConstants.kIntakePivotMotorMaximumSpeed, MotorConstants.kIntakePivotMotorMaximumSpeed);

    // This message is kinda annoying
    // // Alert if speed was clamped (configuration issue)
    // if (Math.abs(requestedSpeed) > Math.abs(speed)) {
    //   String warning = String.format("Intake pivot speed clamped: requested %.2f, limited to %.2f",
    //                                  requestedSpeed, speed);
    //   DriverStationErrors.reportWarning(warning, false);
    // }

    // Apply limit enforcement based on current position
    speed = applyLimits(speed);

    m_TargetSpeed = speed;
  }

public double applyLimits(double speed) {
  return speed;
}

  public void goToSetpoint(double setpoint) {
    double encoderPosition = getAbsoluteEncoderReading();
    double pidOutput = m_PID.calculate(encoderPosition, setpoint);
    double armAngleRad = encoderToRadians(encoderPosition);
    double ffVolts = m_Feedforward.calculate(armAngleRad, 0);
    double ffDutyCycle = ffVolts / RobotController.getBatteryVoltage();
    setSpeed(pidOutput + ffDutyCycle);
  }

  /** Convert absolute encoder reading (0-1) to arm angle in radians for feed forward. */
  private double encoderToRadians(double encoderReading) {
    return (encoderReading * 2.0 * Math.PI) + MotorConstants.kIntakePivotEncoderOffsetRad;
  }

  public void stopMotor() {
    m_TargetSpeed = 0.0;
  }

  public double getCurrent() {
    return m_IntakeDeployMotor.getOutputCurrent().get();
  }

  public double getAbsoluteEncoderReading() {
    return m_AbsoluteEncoder.getPosition().get();
  }

  public boolean atSetpoint() {
    return m_PID.atSetpoint();
  }

  @Override
  public void periodic() {
    double limitedSpeed = m_RampLimiter.calculate(m_TargetSpeed);
    m_IntakeDeployMotor.setThrottle(limitedSpeed);

    double position = getAbsoluteEncoderReading();
    m_telemetry.log("Speed", limitedSpeed);
    m_telemetry.log("Position", position);

    Logger.recordOutput("IntakePivot/TargetSpeed", m_TargetSpeed);
    Logger.recordOutput("IntakePivot/RampedSpeed", limitedSpeed);
    Logger.recordOutput("IntakePivot/Position", position);
    Logger.recordOutput("IntakePivot/PositionRadians", encoderToRadians(position));
    Logger.recordOutput("IntakePivot/PIDSetpoint", m_PID.getSetpoint());
    Logger.recordOutput("IntakePivot/PIDError", m_PID.getError());
    Logger.recordOutput("IntakePivot/AtSetpoint", m_PID.atSetpoint());
    Logger.recordOutput("IntakePivot/AppliedOutput", m_IntakeDeployMotor.getAppliedOutput().get());
    Logger.recordOutput("IntakePivot/BusVoltage", m_IntakeDeployMotor.getBusVoltage().get());
    Logger.recordOutput("IntakePivot/OutputCurrent", m_IntakeDeployMotor.getOutputCurrent().get());
    Logger.recordOutput("IntakePivot/MotorTemperature", m_IntakeDeployMotor.getMotorTemperature().get());
  }
}
