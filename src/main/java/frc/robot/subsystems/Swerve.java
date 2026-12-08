// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.io.File;
import java.util.Arrays;
import java.util.function.DoubleSupplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Units;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Filesystem;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants.LimelightConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.VisionPoseConstants;
import frc.robot.util.LimelightHelpers;
import org.littletonrobotics.junction.Logger;
import yams.commands2.swerve.SwerveDrive; 
import swervelib.math.SwerveMath; // TODO: Figure out what to rename this to
import yams.commands2.swerve.SwerveInputStream;
import yams.core.telemetry.SwerveDriveTelemetry;
import yams.core.telemetry.enums.TelemetryVerbosity;
import frc.robot.Constants.Translations;

public class Swerve extends SubsystemBase {
    private final SwerveDrive m_swerveDrive;

    // Vision pose correction telemetry (one entry per camera)
    private boolean[] m_lastVisionAccepted = new boolean[LimelightConstants.kAllCameras.length];
    private String[] m_lastVisionRejectReason = new String[LimelightConstants.kAllCameras.length];

    // Latches true on the first accepted MegaTag2 update and stays true.
    // Commands gate shot-firing on this so pose-based aim can't fire off stale odometry.
    private boolean m_hasEverAcceptedVision = false;

    // True while the modules are pointed in the X-pattern via setLockAngles(). Lets us
    // dedupe per-cycle setLockAngles() calls (callers used to write all 4 module angles
    // every loop while feeding/locked, which is ~200 module writes/sec for nothing).
    private boolean m_inLockAngles = false;

    public Swerve() {
        // YAGSL's HIGH telemetry mirrors a parallel copy of swerve state into NT every loop.
        // We already publish what AdvantageScope's swerve widgets need via the explicit
        // Logger.recordOutput calls in periodic() (Pose, ModuleStates, ModulePositions,
        // RobotVelocity, FieldVelocity), so the YAGSL telemetry was duplicate. LOW keeps
        // the basic chassis-level telemetry without per-loop module spam.
        //
        // Caveat: YAGSL only writes the per-module encoder keys on SmartDashboard
        // (swerve/modules/<name>/Raw Absolute Encoder, Raw Angle Encoder, Raw Drive
        // Encoder, ...) when verbosity is exactly HIGH. INFO does NOT publish them. The
        // topics still get created at construction, so at any lower level the dashboard
        // shows a full set of 0s rather than missing keys. periodic() below calls each
        // module's updateTelemetry() itself so those keys stay live without re-enabling
        // the rest of HIGH's duplicated chassis telemetry.
        SwerveDriveTelemetry.verbosity = TelemetryVerbosity.LOW;

        try {
            m_swerveDrive = new SwerveParser(new File(Filesystem.getDeployDirectory(), "swerve"))
                    .createSwerveDrive(SwerveConstants.kMaxSpeedMetersPerSecond);
        } catch (Exception e) {
            throw new RuntimeException("Failed to create swerve drive", e);
        }

        // Configure the SwerveDrive
        m_swerveDrive.setHeadingCorrection(false);
        m_swerveDrive.setCosineCompensator(false);
        m_swerveDrive.setAngularVelocityCompensation(true, true, 0.1);
        m_swerveDrive.setModuleEncoderAutoSynchronize(true, 1);

        // Initialize all cameras: set pipeline and optional tag filtering
        int[] validIDs = null;
        if (VisionPoseConstants.kFilterTrenchTags) {
            int[] allIDs = new int[28]; // 2026 field has tags 1-28
            for (int i = 0; i < 28; i++) allIDs[i] = i + 1;

            // Remove trench tag IDs
            validIDs = java.util.Arrays.stream(allIDs)
                    .filter(id -> {
                        for (int trenchID : VisionPoseConstants.kTrenchAprilTagIDs) {
                            if (id == trenchID) return false;
                        }
                        return true;
                    })
                    .toArray();
        }

        for (LimelightConstants.CameraConfig cam : LimelightConstants.kAllCameras) {
            LimelightHelpers.setPipelineIndex(cam.name, LimelightConstants.kAprilTagPipeline);
            if (validIDs != null) {
                LimelightHelpers.SetFiducialIDFiltersOverride(cam.name, validIDs);
            }
        }

        // Initialize telemetry arrays
        for (int i = 0; i < m_lastVisionRejectReason.length; i++) {
            m_lastVisionRejectReason[i] = "No data yet";
        }

        // Setup PathPlanner
        setupPathPlanner();
    }

    /**
     * Setup PathPlanner AutoBuilder for autonomous path following.
     */
    public void setupPathPlanner() {
        try {
            RobotConfig config = RobotConfig.fromGUISettings();

            AutoBuilder.configure(
                this::getPose,
                this::resetOdometry,
                this::getRobotVelocity,
                (speedsRobotRelative, moduleFeedForwards) -> {
                    m_inLockAngles = false;
                    m_swerveDrive.drive(
                        speedsRobotRelative,
                        m_swerveDrive.kinematics.toSwerveModuleStates(speedsRobotRelative),
                        moduleFeedForwards.linearForces()
                    );
                },
                new PPHolonomicDriveController(
                    new PIDConstants(5.0, 0.0, 0.0), // Translation PID
                    new PIDConstants(5.0, 0.0, 0.0)  // Rotation PID
                ),
                config,
                () -> {
                    // Flip path for red alliance
                    var alliance = MatchState.getAlliance();
                    return alliance.isPresent() && alliance.get() == Alliance.RED;
                },
                this
            );
        } catch (Exception e) {
            DriverStationErrors.reportError("Failed to load PathPlanner config: " + e.getMessage(), e.getStackTrace());
        }

        // Warmup pathfinding command
        CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
    }

    /**
     * Creates a command for field-oriented driving using joystick inputs.
     * Uses input scaling for better control at low speeds.
     *
     * @param translationX Supplier for forward velocity (-1 to 1)
     * @param translationY Supplier for left velocity (-1 to 1)
     * @param angularRotationX Supplier for rotation velocity (-1 to 1)
     * @return A command that drives the robot
     */
    public Command driveCommand(DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier angularRotationX) {
        return run(() -> {
            m_swerveDrive.drive(
                SwerveMath.scaleTranslation(new Translation2d(
                    translationX.getAsDouble() * m_swerveDrive.getMaximumChassisVelocity(),
                    translationY.getAsDouble() * m_swerveDrive.getMaximumChassisVelocity()), 0.9),
                Math.pow(angularRotationX.getAsDouble(), 3) * m_swerveDrive.getMaximumChassisAngularVelocity(),
                true,
                false
            );
        });
    }

    /**
     * Command to drive to a pose using PathPlanner pathfinding.
     *
     * @param pose Target pose to drive to
     * @return Command that pathfinds to the pose
     */
    public Command driveToPose(Pose2d pose) {
        PathConstraints constraints = new PathConstraints(
            m_swerveDrive.getMaximumChassisVelocity(), 4.0,
            m_swerveDrive.getMaximumChassisAngularVelocity(), Units.degreesToRadians(720)
        );
        return AutoBuilder.pathfindToPose(
            pose,
            constraints,
            org.wpilib.units.Units.MetersPerSecond.of(0)
        );
    }

    /**
     * Command to center all swerve modules to 0 degrees.
     *
     * @return Command that centers all modules
     */
    public Command centerModulesCommand() {
        return run(() -> Arrays.asList(m_swerveDrive.getModules())
            .forEach(it -> it.setAngle(0.0)));
    }

    /**
     * Drive the robot using Translation2d and rotation.
     *
     * @param translation Translation2d representing x and y velocities
     * @param rotation Angular velocity in radians per second
     * @param fieldRelative Whether to drive field-relative
     */
    public void drive(Translation2d translation, double rotation, boolean fieldRelative) {
        m_inLockAngles = false;
        m_swerveDrive.drive(translation, rotation, fieldRelative, false);
    }

    /**
     * Set the chassis speeds directly.
     *
     * @param chassisSpeeds Desired chassis speeds
     */
    public void setChassisVelocities(ChassisVelocities chassisSpeeds) {
        m_inLockAngles = false;
        m_swerveDrive.setChassisVelocities(chassisSpeeds);
    }

    /**
     * Gets the current pose of the robot from odometry.
     *
     * @return The current Pose2d of the robot
     */
    public Pose2d getPose() {
        return m_swerveDrive.getPose();
    }

    /**
     * Resets the odometry to a given pose.
     *
     * @param pose The pose to reset to
     */
    public void resetOdometry(Pose2d pose) {
        m_swerveDrive.resetOdometry(pose);
    }

    /**
     * Zero the gyro and align odometry heading to 0 degrees.
     * Keeps pose estimator and IMU synchronized.
     */
    public void zeroGyroWithOdometry() {
        m_swerveDrive.zeroGyro();

        Pose2d currentPose = m_swerveDrive.getPose();
        m_swerveDrive.resetOdometry(
            new Pose2d(currentPose.getTranslation(), new Rotation2d())
        );
    }

    /**
     * Gets the current robot velocity as ChassisVelocities.
     *
     * @return The current robot-relative ChassisVelocities
     */
    public ChassisVelocities getRobotVelocity() {
        return m_swerveDrive.getRobotVelocity();
    }

    /**
     * Gets the field-relative velocity of the robot.
     *
     * @return The field-relative ChassisVelocities
     */
    public ChassisVelocities getFieldVelocity() {
        return m_swerveDrive.getFieldVelocity();
    }

    /**
     * Gets the current heading of the robot.
     *
     * @return The heading as a Rotation2d
     */
    public Rotation2d getHeading() {
        return m_swerveDrive.getYaw();
    }

    /**
     * Gets the pitch of the robot (tilt forward/backward).
     *
     * @return The pitch as a Rotation2d
     */
    public Rotation2d getPitch() {
        return m_swerveDrive.getPitch();
    }

    public Rotation2d getRoll() {
        return m_swerveDrive.getRoll();
    }

    /**
     * Zeroes the gyro heading.
     */
    public void zeroGyro() {
        m_swerveDrive.zeroGyro();
    }

    /**
     * Checks if the robot is on the red alliance.
     *
     * @return true if red alliance, false otherwise
     */
    private boolean isRedAlliance() {
        var alliance = MatchState.getAlliance();
        return alliance.isPresent() && alliance.get() == Alliance.RED;
    }

    /**
     * Zeros the gyro and resets odometry to face the correct direction based on alliance.
     * Red alliance faces 180 degrees, blue alliance faces 0 degrees.
     */
    public void zeroGyroWithAlliance() {
        zeroGyro();
        if (isRedAlliance()) {
            resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.fromDegrees(180)));
        } else {
            resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.fromDegrees(0)));
        }
    }

    /**
     * Resets robot heading using MegaTag1 vision (independent heading, unlike MegaTag2).
     * Heading-only: preserves the current X/Y from the pose estimator (which has been
     * accumulating MegaTag2-fused position) so a momentary bad MegaTag1 frame can't
     * teleport us across the field. Falls back to alliance-based heading if no valid
     * vision data is available.
     */
    public void resetHeadingFromVision() {
        LimelightHelpers.PoseEstimate best = null;
        String bestCamName = null;

        for (LimelightConstants.CameraConfig cam : LimelightConstants.kAllCameras) {
            LimelightHelpers.PoseEstimate mt1 =
                LimelightHelpers.getBotPoseEstimate_wpiBlue(cam.name);

            if (mt1 == null || mt1.tagCount == 0) {
                continue;
            }

            if (mt1.avgTagDist > VisionPoseConstants.kMaxTagDistanceMeters) {
                continue;
            }

            double x = mt1.pose.getX();
            double y = mt1.pose.getY();
            if (x < -1.0 || x > 17.5 || y < -1.0 || y > 9.2) {
                continue;
            }

            // Prefer the estimate with more tags, or closer tags as a tiebreaker
            if (best == null
                    || mt1.tagCount > best.tagCount
                    || (mt1.tagCount == best.tagCount && mt1.avgTagDist < best.avgTagDist)) {
                best = mt1;
                bestCamName = cam.name;
            }
        }

        if (best != null) {
            Pose2d current = m_swerveDrive.getPose();
            m_swerveDrive.resetOdometry(
                new Pose2d(current.getTranslation(), best.pose.getRotation()));
            SmartDashboard.putString("Vision/HeadingReset",
                "Heading-only from " + bestCamName + " = "
                    + String.format("%.1f", best.pose.getRotation().getDegrees()) + "°");
        } else {
            zeroGyroWithAlliance();
            SmartDashboard.putString("Vision/HeadingReset", "Fell back to alliance reset (no tags visible)");
        }
    }

    /**
     * Full pose reset (X, Y, and heading) from MegaTag1 vision.
     * Use only when you intentionally want to overwrite position too — e.g. seeding
     * autonomous start pose. Day-to-day heading correction should use
     * {@link #resetHeadingFromVision()} instead.
     */
    public void setPoseFromVision() {
        LimelightHelpers.PoseEstimate best = null;

        for (LimelightConstants.CameraConfig cam : LimelightConstants.kAllCameras) {
            LimelightHelpers.PoseEstimate mt1 =
                LimelightHelpers.getBotPoseEstimate_wpiBlue(cam.name);

            if (mt1 == null || mt1.tagCount == 0) continue;
            if (mt1.avgTagDist > VisionPoseConstants.kMaxTagDistanceMeters) continue;

            double x = mt1.pose.getX();
            double y = mt1.pose.getY();
            if (x < -1.0 || x > 17.5 || y < -1.0 || y > 9.2) continue;

            if (best == null
                    || mt1.tagCount > best.tagCount
                    || (mt1.tagCount == best.tagCount && mt1.avgTagDist < best.avgTagDist)) {
                best = mt1;
            }
        }

        if (best != null) {
            resetOdometry(best.pose);
        }
    }

    /**
     * Locks the swerve modules in an X pattern to prevent movement.
     */
    public void lock() {
        m_inLockAngles = false;
        m_swerveDrive.lockPose();
    }

    /**
     * Points the swerve modules into an X pattern without actively driving them.
     * Relies on brake mode to resist movement, reducing current draw compared to lock().
     *
     * Self-dedupes: subsequent calls in the same lock state are no-ops. Any drive() call
     * resets the lock flag so a follow-up setLockAngles() will write again.
     */
    public void setLockAngles() {
        if (m_inLockAngles) {
            return;
        }
        var modules = m_swerveDrive.getModules();
        modules[0].setAngle(45.0);
        modules[1].setAngle(-45.0);
        modules[2].setAngle(-45.0);
        modules[3].setAngle(45.0);
        m_inLockAngles = true;
    }

    /**
     * Sets the motor idle mode (brake or coast).
     *
     * @param brake true for brake mode, false for coast mode
     */
    public void setMotorBrake(boolean brake) {
        m_swerveDrive.setMotorIdleMode(brake);
    }

    /**
     * Gets the swerve drive kinematics.
     *
     * @return The SwerveDriveKinematics object
     */
    public SwerveDriveKinematics getKinematics() {
        return m_swerveDrive.kinematics;
    }

    /**
     * Gets the underlying SwerveDrive object for advanced operations.
     *
     * @return The SwerveDrive instance
     */
    public SwerveDrive getSwerveDrive() {
        return m_swerveDrive;
    }

    /**
     * Feeds Limelight MegaTag2 vision pose estimates into the YAGSL pose estimator.
     * Runs every cycle for each camera to correct odometry drift.
     */
    private void updateVisionPose() {
        double headingDeg = getPose().getRotation().getDegrees();
        double angularVelDegPerSec = Math.toDegrees(getRobotVelocity().omega);

        for (int i = 0; i < LimelightConstants.kAllCameras.length; i++) {
            updateVisionPoseForCamera(LimelightConstants.kAllCameras[i], headingDeg, angularVelDegPerSec, i);
        }
    }

    /**
     * Process a single camera's MegaTag2 pose estimate and feed it into the pose estimator.
     */
    private void updateVisionPoseForCamera(LimelightConstants.CameraConfig cam,
            double headingDeg, double angularVelDegPerSec, int index) {
        // Feed pose estimator heading to Limelight for MegaTag2
        LimelightHelpers.SetRobotOrientation(cam.name,
            headingDeg, 0, 0, 0, 0, 0);

        // Get MegaTag2 pose estimate (uses gyro-constrained solver)
        LimelightHelpers.PoseEstimate mt2 =
            LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(cam.name);

        // Null check
        if (mt2 == null) {
            m_lastVisionAccepted[index] = false;
            m_lastVisionRejectReason[index] = "Null estimate";
            return;
        }

        // Must see at least one tag
        if (mt2.tagCount == 0) {
            m_lastVisionAccepted[index] = false;
            m_lastVisionRejectReason[index] = "No tags visible";
            return;
        }

        // Reject if spinning too fast (MegaTag2 degrades with high angular velocity)
        if (Math.abs(angularVelDegPerSec) > VisionPoseConstants.kMaxAngularVelocityDegPerSec) {
            m_lastVisionAccepted[index] = false;
            m_lastVisionRejectReason[index] = "Spinning too fast (" + (int) angularVelDegPerSec + " deg/s)";
            return;
        }

        // Reject if tags are too far away
        if (mt2.avgTagDist > VisionPoseConstants.kMaxTagDistanceMeters) {
            m_lastVisionAccepted[index] = false;
            m_lastVisionRejectReason[index] = "Tags too far (" + String.format("%.1f", mt2.avgTagDist) + " m)";
            return;
        }

        // Reject poses outside field bounds (16.54m x 8.21m with margin)
        double x = mt2.pose.getX();
        double y = mt2.pose.getY();
        if (x < -1.0 || x > 17.5 || y < -1.0 || y > 9.2) {
            m_lastVisionAccepted[index] = false;
            m_lastVisionRejectReason[index] = "Pose off field";
            return;
        }

        // Calculate distance-scaled standard deviations (closer = more trust)
        double xyStdDev = VisionPoseConstants.kBaseStdDevXY
            + (mt2.avgTagDist * VisionPoseConstants.kStdDevScalePerMeter);

        // Multi-tag bonus: 2+ tags visible halves the standard deviation
        if (mt2.tagCount >= 2) {
            xyStdDev /= VisionPoseConstants.kMultiTagDivisor;
        }

        Matrix<N3, N1> stdDevs = VecBuilder.fill(
            xyStdDev,
            xyStdDev,
            VisionPoseConstants.kBaseStdDevTheta
        );

        // Feed into YAGSL pose estimator
        m_swerveDrive.addVisionMeasurement(mt2.pose, mt2.timestampSeconds, stdDevs);

        m_lastVisionAccepted[index] = true;
        m_hasEverAcceptedVision = true;
        m_lastVisionRejectReason[index] = "Accepted (" + mt2.tagCount + " tags, "
            + String.format("%.1f", mt2.avgTagDist) + " m, stdDev=" + String.format("%.2f", xyStdDev) + ")";
    }

    /**
     * True once at least one MegaTag2 update has been accepted since boot.
     * Pose-based aim commands gate firing on this so they don't aim at hallucinated odometry.
     */
    public boolean hasEverAcceptedVision() {
        return m_hasEverAcceptedVision;
    }

    /**
     * Heading-only reseed from MegaTag1 (gyro-independent). Preserves current X/Y from the
     * estimator and only corrects the rotation. Safe to call mid-match: picks the best-quality
     * estimate across all cameras, no-ops if no usable vision is available.
     *
     * Mitigates gyro drift that accumulates over a match since MegaTag2 fusion trusts gyro
     * for heading ({@link VisionPoseConstants#kBaseStdDevTheta}).
     */
    public void seedHeadingFromVision() {
        LimelightHelpers.PoseEstimate best = null;

        for (LimelightConstants.CameraConfig cam : LimelightConstants.kAllCameras) {
            LimelightHelpers.PoseEstimate mt1 =
                LimelightHelpers.getBotPoseEstimate_wpiBlue(cam.name);

            if (mt1 == null || mt1.tagCount == 0) continue;
            if (mt1.avgTagDist > VisionPoseConstants.kMaxTagDistanceMeters) continue;

            double x = mt1.pose.getX();
            double y = mt1.pose.getY();
            if (x < -1.0 || x > 17.5 || y < -1.0 || y > 9.2) continue;

            if (best == null
                    || mt1.tagCount > best.tagCount
                    || (mt1.tagCount == best.tagCount && mt1.avgTagDist < best.avgTagDist)) {
                best = mt1;
            }
        }

        if (best == null) {
            return;
        }

        Pose2d current = m_swerveDrive.getPose();
        m_swerveDrive.resetOdometry(new Pose2d(current.getTranslation(), best.pose.getRotation()));
    }

    @Override
    public void periodic() {
        // Vision pose correction from all cameras
        updateVisionPose();

        // Per-camera telemetry
        for (int i = 0; i < LimelightConstants.kAllCameras.length; i++) {
            String prefix = "Vision/" + LimelightConstants.kAllCameras[i].name + "/";
            Translations.telemetryTable.log(prefix + "Accepted", m_lastVisionAccepted[i]);
            Translations.telemetryTable.log(prefix + "Status", m_lastVisionRejectReason[i]);
            Logger.recordOutput(prefix + "Accepted", m_lastVisionAccepted[i]);
            Logger.recordOutput(prefix + "Status", m_lastVisionRejectReason[i]);
        }

        // Per-module encoder readouts for the dashboard. YAGSL only does this itself at
        // TelemetryVerbosity.HIGH (see the constructor), and we run at LOW. Skipped in sim:
        // the non-HIGH branch of updateTelemetry() reads the real motor/encoder objects,
        // which YAGSL's own sim path deliberately avoids.
        var modules = m_swerveDrive.getModules();
        double[] rawAbsoluteEncoderDegrees = new double[modules.length];
        if (!SwerveDriveTelemetry.isSimulation) {
            for (int i = 0; i < modules.length; i++) {
                modules[i].updateTelemetry();
                rawAbsoluteEncoderDegrees[i] = modules[i].getRawAbsolutePosition();
            }
        }

        // AdvantageKit structured outputs (typed — viewable as a 2D pose / swerve widget
        // in AdvantageScope, unlike the SmartDashboard scalars).
        // Raw (pre-offset) absolute encoder angles are logged too so an encoder that reads
        // wrong on the dashboard can be diagnosed from a match log, not just live.
        Logger.recordOutput("Swerve/RawAbsoluteEncoderDegrees", rawAbsoluteEncoderDegrees);
        Logger.recordOutput("Swerve/Pose", getPose());
        Logger.recordOutput("Swerve/Heading", getHeading().getDegrees());
        Logger.recordOutput("Swerve/Pitch", getPitch().getDegrees());
        Logger.recordOutput("Swerve/RobotVelocity", getRobotVelocity());
        Logger.recordOutput("Swerve/FieldVelocity", getFieldVelocity());
        Logger.recordOutput("Swerve/ModuleStates", m_swerveDrive.getStates());
        Logger.recordOutput("Swerve/ModulePositions", m_swerveDrive.getModulePositions());
        Logger.recordOutput("Swerve/MaxChassisVelocity", m_swerveDrive.getMaximumChassisVelocity());
        Logger.recordOutput("Swerve/MaxAngularVelocity", m_swerveDrive.getMaximumChassisAngularVelocity());
        Logger.recordOutput("Swerve/HasEverAcceptedVision", m_hasEverAcceptedVision);
    }
}
