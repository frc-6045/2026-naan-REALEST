package frc.robot.subsystems.shooterSystem;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkLowLevel.ControlType;

import org.wpilib.math.util.MathUtil;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Timer;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants.MotorConstants;
import frc.robot.Constants.Translations;
import frc.robot.util.LoggingUtils;

@SuppressWarnings({"deprecation","removal"})
public class Flywheel extends SubsystemBase {
  private final SparkFlex m_FlywheelMotor1;
  private final SparkFlex m_FlywheelMotor2;
  private final RelativeEncoder m_Encoder1;
  private final RelativeEncoder m_Encoder2;
  private final SparkClosedLoopController m_FlywheelPIDController1;
  private final SparkClosedLoopController m_FlywheelPIDController2;
  private final SparkFlexConfig m_config = new SparkFlexConfig();

  // Spin-up timing
  private double m_spinUpStartTime = 0;
  private boolean m_isSpinningUp = false;

  // Average RPM tracking after reaching target
  private boolean m_trackingAvgRPM = false;
  private double m_rpmSum = 0;
  private int m_rpmSampleCount = 0;
  private boolean m_wasAbove100RPM = false;

  public Flywheel() {
    m_FlywheelMotor1 = new SparkFlex(CANPort.CAN_S0, MotorConstants.kShooterMotor1CanID, MotorType.kBrushless); // TODO: not sure what to put for CANPort
    m_FlywheelMotor2 = new SparkFlex(CANPort.CAN_S0, MotorConstants.kShooterMotor2CanID, MotorType.kBrushless);

    updateMotorSettings();

    m_config.inverted(false);
    m_FlywheelMotor1.configure(m_config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

    m_config.inverted(true);
    m_FlywheelMotor2.configure(m_config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

    // Get PID controllers for velocity control
    m_FlywheelPIDController1 = m_FlywheelMotor1.getClosedLoopController();
    m_FlywheelPIDController2 = m_FlywheelMotor2.getClosedLoopController();
    m_Encoder1 = m_FlywheelMotor1.getEncoder();
    m_Encoder2 = m_FlywheelMotor2.getEncoder();

    // Initialize SmartDashboard values
    Translations.subsystemFlywheelTable.log("Target RPM Input", MotorConstants.kShooterTargetRPM);
    Translations.subsystemFlywheelTable.log("Target RPM", 0);
    Translations.subsystemFlywheelTable.log("Speed", 0);
    Translations.subsystemFlywheelTable.log("Velocity (RPM)", 0);
    Translations.subsystemFlywheelTable.log("Motor 1 Velocity", 0);
    Translations.subsystemFlywheelTable.log("Motor 2 Velocity", 0);
    Translations.subsystemFlywheelTable.log("Motor 1 Current", 0);
    Translations.subsystemFlywheelTable.log("Motor 2 Current", 0);

    // PID Tuning inputs
    Translations.tuneFlywheelTable.log("P", MotorConstants.kShooterP);
    Translations.tuneFlywheelTable.log("I", MotorConstants.kShooterI);
    Translations.tuneFlywheelTable.log("D", MotorConstants.kShooterD);
    Translations.tuneFlywheelTable.log("FF", MotorConstants.kShooterFF);
    Translations.tuneFlywheelTable.log("IZone", MotorConstants.kShooterIZone);
    Translations.tuneFlywheelTable.log("Apply", false);
    Translations.subsystemFlywheelTable.log("Spin-Up Time (sec)", 0);
    Translations.subsystemFlywheelTable.log("Avg RPM (at target)", 0);
  }

  /**
   * Gets the target RPM from SmartDashboard input.
   * This allows real-time tuning via Elastic dashboard.
   * @return The target RPM set in SmartDashboard
   */
  public double getTargetRPMFromDashboard() {
    return Translations.subsystemFlywheelTargetRPMOutput.get();
  }

  private void updateMotorSettings() {
    m_config
        .idleMode(IdleMode.kCoast)
        .openLoopRampRate(0.167)
        // Closed-loop ramp at 0 — let the velocity PID + feedforward drive the wheel up
        // as fast as the motor allows. The 0.167s ramp added ~150ms to spin-up time.
        .closedLoopRampRate(0.0)
        .smartCurrentLimit(MotorConstants.kShooterCurrentLimit);
    m_config.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .p(MotorConstants.kShooterP)
        .i(MotorConstants.kShooterI)
        .d(MotorConstants.kShooterD)
        .iZone(MotorConstants.kShooterIZone);
    m_config.closedLoop.feedForward
        .kV(MotorConstants.kShooterFF);
    // Tighter velocity-feedback filter (default is 64-sample average over 100ms — way too
    // laggy for a flywheel). Brings closed-loop response in line with TopRoller.
    m_config.encoder
        .quadratureAverageDepth(2) // TODO: Hopefully replacing uvw with quadrature is okay... I remember these values didn't seem to change much function anyway though
        .quadratureMeasurementPeriod(10);
  }

  public void setSpeed(double speed) {
    double requestedSpeed = speed;
    speed = Math.clamp(speed, -MotorConstants.kShooterMotorMaximumSpeed, MotorConstants.kShooterMotorMaximumSpeed);

    if (Math.abs(requestedSpeed) > Math.abs(speed)) {
      String warning = String.format("Flywheel speed clamped: requested %.2f, limited to %.2f",
                                     requestedSpeed, speed);
      DriverStationErrors.reportWarning(warning, false);
    }

    m_FlywheelMotor1.setThrottle(speed);
    m_FlywheelMotor2.setThrottle(speed);
    Translations.subsystemFlywheelTable.log("Speed", speed);
  }

  public void stopFlywheelMotor() {
    m_FlywheelMotor1.stopMotor();
    m_FlywheelMotor2.stopMotor();
    Translations.subsystemFlywheelTable.log("Speed", 0);
  }

  public void setTargetRPM(double targetRPM) {
    m_FlywheelPIDController1.setSetpoint(targetRPM, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
    m_FlywheelPIDController2.setSetpoint(targetRPM, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
    Translations.subsystemFlywheelTable.log("Target RPM", targetRPM);
  }

  public double getRPM() {
    return (m_Encoder1.getVelocity().get() + m_Encoder2.getVelocity().get()) / 2.0; // TODO: Figure out REV signals
  }

  public boolean isAtTargetSpeed(double targetRPM) {
    double currentVelocity = getRPM();
    return Math.abs(currentVelocity - targetRPM) < MotorConstants.kShooterRPMTolerance;
  }

  public double getAvgCurrent() {
    return (m_FlywheelMotor1.getOutputCurrent().get()+m_FlywheelMotor2.getOutputCurrent().get())/2;
  }

  /**
   * Applies PID gains from SmartDashboard to both flywheel motors.
   * Call this when the "TuneFlywheel/Apply" button is pressed.
   */
  public void applyPIDFromDashboard() {
    double p = Translations.GetTunableDouble("TuneFlywheel/P", MotorConstants.kShooterP).get();
    double i = Translations.GetTunableDouble("TuneFlywheel/I", MotorConstants.kShooterI).get();
    double d = Translations.GetTunableDouble("TuneFlywheel/D", MotorConstants.kShooterD).get();
    double ff = Translations.GetTunableDouble("TuneFlywheel/FF", MotorConstants.kShooterFF).get();
    double iZone = Translations.GetTunableDouble("TuneFlywheel/IZone", MotorConstants.kShooterIZone).get();

    SparkFlexConfig pidConfig = new SparkFlexConfig();
    pidConfig.closedLoop
        .p(p)
        .i(i)
        .d(d)
        .iZone(iZone);
    pidConfig.closedLoop.feedForward
        .kV(ff);

    m_FlywheelMotor1.configure(pidConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    m_FlywheelMotor2.configure(pidConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

    DriverStationErrors.reportWarning(
        String.format("Flywheel PID updated: P=%.6f I=%.6f D=%.6f FF=%.6f IZone=%.1f", p, i, d, ff, iZone),
        false);
  }

  @Override
  public void periodic() {
    double currentRPM = getRPM();
    double targetRPM = Translations.GetTunableDouble("Subsystem: Flywheel/Target RPM", 0.0).get();
    double error = targetRPM - currentRPM;

    // Detect spin-up start: actual RPM crosses above 100
    if (currentRPM > 100 && !m_wasAbove100RPM) {
      m_spinUpStartTime = Timer.getTimestamp();
      m_isSpinningUp = true;
      m_trackingAvgRPM = false;
      m_rpmSum = 0;
      m_rpmSampleCount = 0;
      // Reset displays for new cycle
      Translations.subsystemFlywheelTable.log("Spin-Up Time (sec)", 0);
      Translations.subsystemFlywheelTable.log("Avg RPM (at target)", 0);
    }

    // Detect spin-down: actual RPM drops below 100 (trigger released)
    if (currentRPM < 100 && m_wasAbove100RPM) {
      m_isSpinningUp = false;
      m_trackingAvgRPM = false;
      Translations.subsystemFlywheelTable.log("Spin-Up Time (sec)", 0);
      Translations.subsystemFlywheelTable.log("Avg RPM (at target)", 0);
    }

    m_wasAbove100RPM = currentRPM > 100;

    // Spin-up timing: check if we just reached target speed
    if (m_isSpinningUp && isAtTargetSpeed(targetRPM) && targetRPM > 100) {
      double spinUpTime = Timer.getTimestamp() - m_spinUpStartTime;
      m_isSpinningUp = false;
      m_trackingAvgRPM = true;
      m_rpmSum = 0;
      m_rpmSampleCount = 0;
      Translations.subsystemFlywheelTable.log("Spin-Up Time (sec)", spinUpTime);
      DriverStationErrors.reportWarning(
          String.format("Flywheel spin-up complete: %.3f sec to reach %.0f RPM", spinUpTime, targetRPM),
          false);
    }

    // Track average RPM after reaching target (only while spinning)
    if (m_trackingAvgRPM && currentRPM > 100) {
      m_rpmSum += currentRPM;
      m_rpmSampleCount++;
      double avgRPM = m_rpmSum / m_rpmSampleCount;
      Translations.subsystemFlywheelTable.log("Avg RPM (at target)", avgRPM);
    }

    // Telemetry for graphing
    Translations.subsystemFlywheelTable.log("Velocity (RPM)", currentRPM);
    Translations.subsystemFlywheelTable.log("Motor 1 Velocity", m_Encoder1.getVelocity());
    Translations.subsystemFlywheelTable.log("Motor 2 Velocity", m_Encoder2.getVelocity());
    Translations.subsystemFlywheelTable.log("Error (RPM)", error);

    double current1 = m_FlywheelMotor1.getOutputCurrent().get();
    double current2 = m_FlywheelMotor2.getOutputCurrent().get();
    Translations.subsystemFlywheelTable.log("Motor 1 Current", current1);
    Translations.subsystemFlywheelTable.log("Motor 2 Current", current2);

    // Check if user pressed the Apply button // TODO: Convert to tunable
    if (Translations.GetTunableBoolean("TuneFlywheel/Apply", false).get()) {
      applyPIDFromDashboard();
      Translations.tuneFlywheelApply.get();
    }

    LoggingUtils.logSpark("Flywheel/Motor1", m_FlywheelMotor1, m_Encoder1, current1);
    LoggingUtils.logSpark("Flywheel/Motor2", m_FlywheelMotor2, m_Encoder2, current2);
  }
}
