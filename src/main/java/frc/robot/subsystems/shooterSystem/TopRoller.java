package frc.robot.subsystems.shooterSystem;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkLowLevel.ControlType;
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
import org.wpilib.system.Timer;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants.MotorConstants;
import frc.robot.Constants.Translations;
import frc.robot.util.LoggingUtils;

@SuppressWarnings({"deprecation","removal"})
public class TopRoller extends SubsystemBase {
  private final SparkFlex m_Motor;
  private final SparkFlexConfig m_rollerConfig = new SparkFlexConfig();
  private final SparkClosedLoopController m_PIDController;
  private final RelativeEncoder m_Encoder;

  // Spin-up timing
  private double m_spinUpStartTime = 0;
  private boolean m_isSpinningUp = false;

  // Average RPM tracking after reaching target
  private boolean m_trackingAvgRPM = false;
  private double m_rpmSum = 0;
  private int m_rpmSampleCount = 0;
  private boolean m_wasAbove100RPM = false;

  public TopRoller() {
    m_Motor = new SparkFlex(CANPort.CAN_S0, MotorConstants.kTopRollerMotorCanID, MotorType.kBrushless); // TODO: Not sure what to put for CANPort

    updateTopRollerMotorSettings();
    m_Motor.configure(m_rollerConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

    // Get encoder and PID controller references
    m_Encoder = m_Motor.getEncoder();
    m_PIDController = m_Motor.getClosedLoopController();

    // Initialize SmartDashboard values
    Translations.subsystemRollerTable.log("Target RPM Input", MotorConstants.kRollerTargetRPM);
    Translations.subsystemRollerTable.log("Target RPM", 0);
    Translations.subsystemRollerTable.log("Speed", 0);
    Translations.subsystemRollerTable.log("Velocity (RPM)", 0);
    Translations.subsystemRollerTable.log("Current", 0);

    // PID Tuning inputs
    Translations.tuneTopRollerTable.log("P", MotorConstants.kRollerP);
    Translations.tuneTopRollerTable.log("I", MotorConstants.kRollerI);
    Translations.tuneTopRollerTable.log("D", MotorConstants.kRollerD);
    Translations.tuneTopRollerTable.log("FF", MotorConstants.kRollerFF);
    Translations.tuneTopRollerTable.log("IZone", MotorConstants.kRollerIZone);
    Translations.tuneTopRollerTable.log("Apply", false);
    Translations.subsystemRollerTable.log("Spin-Up Time (sec)", 0);
    Translations.subsystemRollerTable.log("Avg RPM (at target)", 0);
  }

  /**
   * Gets the target RPM from SmartDashboard input.
   * This allows real-time tuning via Elastic dashboard.
   * @return The target RPM set in SmartDashboard
   */
  public double getTargetRPMFromDashboard() {
    return Translations.GetTunableDouble("Target RPM Input", MotorConstants.kRollerTargetRPM).get();
  }

  private void updateTopRollerMotorSettings() {
    m_rollerConfig
        .idleMode(IdleMode.kCoast)
        .inverted(true)
        .smartCurrentLimit(MotorConstants.kTopRollerCurrentLimit);
    m_rollerConfig.encoder
        // TODO: Removed these because 1 is probably the default value anyway. Maybe countsPerRevolution would be a replacement
        // .velocityConversionFactor(1.0)  // 1:1, no gearing - raw motor RPM
        // .positionConversionFactor(1.0)
        .quadratureAverageDepth(2) // TODO: Hopefully replacing uvw with quadrature is okay
        .quadratureMeasurementPeriod(10);
    m_rollerConfig.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .p(MotorConstants.kRollerP)
        .i(MotorConstants.kRollerI)
        .d(MotorConstants.kRollerD)
        .iZone(MotorConstants.kRollerIZone);
    m_rollerConfig.closedLoop.feedForward
        .kV(MotorConstants.kRollerFF);
  }

  /**
   * Set the top roller motor speed with clamping and soft limit warnings.
   * @param speed Desired speed (-1.0 to 1.0)
   */
  public void setTopRollerSpeed(double speed) {
    double requestedSpeed = speed;
    speed = Math.clamp(speed, -MotorConstants.kTopRollerMotorMaximumSpeed, MotorConstants.kTopRollerMotorMaximumSpeed);

    if (Math.abs(requestedSpeed) > Math.abs(speed)) {
      String warning = String.format("Roller speed clamped: requested %.2f, limited to %.2f",
                                     requestedSpeed, speed);
      DriverStationErrors.reportWarning(warning, false);
    }

    m_Motor.setThrottle(speed);
    Translations.subsystemRollerTable.log("Speed", speed);
  }

  /** Stop the top roller motor and report zero speed to dashboard. */
  public void stopRollerMotor() {
    m_Motor.stopMotor();
    Translations.subsystemRollerTable.log("Speed", 0);
  }

  public void setRPM(double targetRPM) {
    m_PIDController.setSetpoint(targetRPM, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
    Translations.subsystemRollerTable.log("Target RPM", targetRPM);
  }

  public double getRPM() {
    return m_Encoder.getVelocity().get();
  }

  public boolean isAtTargetSpeed(double targetRPM) {
    double currentVelocity = getRPM();
    return Math.abs(currentVelocity - targetRPM) < MotorConstants.kRollerRPMTolerance;
  }

  public double getCurrent() {
    return m_Motor.getOutputCurrent().get();
  }

  /**
   * Applies PID gains from SmartDashboard to the top roller motor.
   * Call this when the "TuneTopRoller/Apply" button is pressed.
   */
  public void applyPIDFromDashboard() {
    double p = Translations.GetTunableDouble("TuneTopRoller/P", MotorConstants.kRollerP).get();
    double i = Translations.GetTunableDouble("TuneTopRoller/I", MotorConstants.kRollerI).get();
    double d = Translations.GetTunableDouble("TuneTopRoller/D", MotorConstants.kRollerD).get();
    double ff = Translations.GetTunableDouble("TuneTopRoller/FF", MotorConstants.kRollerFF).get();
    double iZone = Translations.GetTunableDouble("TuneTopRoller/IZone", MotorConstants.kRollerIZone).get();

    SparkFlexConfig pidConfig = new SparkFlexConfig();
    pidConfig.closedLoop
        .p(p)
        .i(i)
        .d(d)
        .iZone(iZone);
    pidConfig.closedLoop.feedForward
        .kV(ff);

    m_Motor.configure(pidConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

    DriverStationErrors.reportWarning(
        String.format("TopRoller PID updated: P=%.6f I=%.6f D=%.6f FF=%.6f IZone=%.1f", p, i, d, ff, iZone),
        false);
  }

  @Override
  public void periodic() {
    double currentRPM = getRPM();
    double targetRPM = Translations.GetTunableInt("Subsystem: Roller/Target RPM", 0).get();
    double error = targetRPM - currentRPM;

    // Detect spin-up start: actual RPM crosses above 100
    if (currentRPM > 100 && !m_wasAbove100RPM) {
      m_spinUpStartTime = Timer.getTimestamp();
      m_isSpinningUp = true;
      m_trackingAvgRPM = false;
      m_rpmSum = 0;
      m_rpmSampleCount = 0;
      // Reset displays for new cycle
      Translations.subsystemRollerTable.log("Spin-Up Time (sec)", 0);
      Translations.subsystemRollerTable.log("Avg RPM (at target)", 0);
    }

    // Detect spin-down: actual RPM drops below 100 (trigger released)
    if (currentRPM < 100 && m_wasAbove100RPM) {
      m_isSpinningUp = false;
      m_trackingAvgRPM = false;
      Translations.subsystemRollerTable.log("Spin-Up Time (sec)", 0);
      Translations.subsystemRollerTable.log("Avg RPM (at target)", 0);
    }

    m_wasAbove100RPM = currentRPM > 100;

    // Spin-up timing: check if we just reached target speed
    if (m_isSpinningUp && isAtTargetSpeed(targetRPM) && targetRPM > 100) {
      double spinUpTime = Timer.getTimestamp() - m_spinUpStartTime;
      m_isSpinningUp = false;
      m_trackingAvgRPM = true;
      m_rpmSum = 0;
      m_rpmSampleCount = 0;
      Translations.subsystemRollerTable.log("Spin-Up Time (sec)", spinUpTime);
      DriverStationErrors.reportWarning(
          String.format("TopRoller spin-up complete: %.3f sec to reach %.0f RPM", spinUpTime, targetRPM),
          false);
    }

    // Track average RPM after reaching target (only while spinning)
    if (m_trackingAvgRPM && currentRPM > 100) {
      m_rpmSum += currentRPM;
      m_rpmSampleCount++;
      double avgRPM = m_rpmSum / m_rpmSampleCount;
      Translations.subsystemRollerTable.log("Avg RPM (at target)", avgRPM);
    }

    // Telemetry for graphing
    Translations.subsystemRollerTable.log("Velocity (RPM)", currentRPM);
    Translations.subsystemRollerTable.log("Error (RPM)", error);

    double current = m_Motor.getOutputCurrent().get();
    Translations.subsystemRollerTable.log("Current", current);

    // Check if user pressed the Apply button
    if (Translations.GetTunableBoolean("TuneTopRoller/Apply", false).get()) {
      applyPIDFromDashboard();
      Translations.tuneTopRollerTable.log("Apply", false);
    }

    LoggingUtils.logSpark("TopRoller", m_Motor, m_Encoder, current);
  }
}
