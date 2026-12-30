/*
 * Copyright (C) 2026 Windham Windup
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
 * even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program. If
 * not, see <https://www.gnu.org/licenses/>.
 */

package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.*;

import frc.lib.io.gyro.GyroIO;
import frc.lib.io.gyro.GyroIOInputsAutoLogged;
import frc.lib.posestimator.SwerveOdometry.OdometryObservation;
import frc.lib.swerve.Module;
import frc.lib.swerve.PhoenixOdometryThread;
import frc.lib.util.LoggedTunableBoolean;
import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.PowerProfiler;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.GlobalPoseEstimator;
import frc.robot.generated.TunerConstants;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

public class Drive implements Mechanism, AutoCloseable {
    public final GlobalPoseEstimator globalPoseEstimator = GlobalPoseEstimator.getInstance();

    public static final double DRIVE_BASE_RADIUS = Math.max(
            Math.max(
                    Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
                    Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
            Math.max(
                    Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
                    Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

    public static final List<Translation2d> MODULE_TRANSLATIONS = List.of(
            new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
            new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
            new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
            new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY));

    private static final double loop_period_seconds = Constants.LOOP_PERIOD.in(Seconds);

    // Held while reading anything the odometry thread fills. Unused in sim and replay, which have
    // no thread.
    private final Lock odometryLock;

    private final GyroIO gyroIO;
    private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();

    private final Module[] modules = new Module[4]; // FL, FR, BL, BR

    private final Alert gyroDisconnectedAlert =
            new Alert("drivetrain_gyro_disconnect", "Disconnected gyro, using kinematics as fallback.", Level.HIGH);

    private SwerveDriveKinematics kinematics =
            new SwerveDriveKinematics(MODULE_TRANSLATIONS.toArray(Translation2d[]::new));

    /*
     * Wheel skid detection for odometry. Each odometry sample gets a mask of wheels to ignore: a wheel
     * whose translational speed is an outlier compared to the others is probably slipping.
     */
    private static final LoggedTunableBoolean ENABLE_SKID_DETECTION =
            new LoggedTunableBoolean("Drive/Enable Skid Detection", false);
    private static final LoggedTunableNumber SKID_OUTLIER_SCALE =
            new LoggedTunableNumber("Drive/SkidOutlierScale", 1.35);
    /** Below this median speed, encoder noise would cause false positives, so nothing is flagged. */
    private static final LoggedTunableNumber SKID_MIN_TRANSLATION_MPS =
            new LoggedTunableNumber("Drive/SkidMinTranslationMPS", 0.15);

    @AutoLogOutput(key = "Drive/Skid/BadWheelsLatest")
    private boolean[] skidBadWheelsLatest = new boolean[4];

    @AutoLogOutput(key = "Drive/Skid/TransMagLatest")
    private double[] skidTranslationalSpeedsLatest = new double[4];

    private boolean brownedOut = false;

    /**
     * Constructs a new Drive subsystem.
     *
     * @param gyroIO IO interface for the gyro
     * @param odometryThread the thread filling the modules' and gyro's odometry queues, if there
     *     is one. It is started here, so everything must already be registered with it
     * @param flModule the front left module
     * @param frModule the front right module
     * @param blModule the back left module
     * @param brModule the back right module
     */
    public Drive(
            GyroIO gyroIO,
            Optional<PhoenixOdometryThread> odometryThread,
            Module flModule,
            Module frModule,
            Module blModule,
            Module brModule) {
        this.gyroIO = gyroIO;
        this.odometryLock =
                odometryThread.map(PhoenixOdometryThread::getOdometryLock).orElseGet(ReentrantLock::new);

        modules[0] = flModule;
        modules[1] = frModule;
        modules[2] = blModule;
        modules[3] = brModule;

        // Start odometry thread
        odometryThread.ifPresent(Thread::start);

        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    @SuppressWarnings("LockNotBeforeTry")
    public void periodic() {
        Logger.recordOutput(
                "Drive" + "/Current Command",
                getRunningCommands().stream().map(Command::name).toArray(String[]::new));

        odometryLock.lock(); // Prevents odometry updates while reading data
        gyroIO.updateInputs(gyroInputs);
        Logger.processInputs("Drive/Gyro", gyroInputs);
        for (var module : modules) {
            module.periodic();
        }
        odometryLock.unlock();

        // Stop moving when disabled
        if (RobotState.isDisabled()) {
            for (var module : modules) {
                module.stop();
            }
        }

        // Log empty setpoint states when disabled
        if (RobotState.isDisabled()) {
            Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleVelocity[] {});
            Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleVelocity[] {});
        }

        // Update gyro alert
        gyroDisconnectedAlert.set(!gyroInputs.connected && Constants.CURRENT_MODE != Mode.SIM);

        double[] sampleTimestamps = modules[0].getOdometryTimestamps();
        int sampleCount = sampleTimestamps.length;

        for (int sampleIndex = 0; sampleIndex < sampleCount; sampleIndex++) {
            SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
            for (int i = 0; i < 4; i++) {
                modulePositions[i] = modules[i].getOdometryPositions()[sampleIndex];
            }

            Optional<Rotation2d> gyroAngle = Optional.empty();
            if (gyroInputs.connected) {
                gyroAngle = Optional.of(gyroInputs.yawPosition);
            }

            skidBadWheelsLatest = ENABLE_SKID_DETECTION.get()
                    ? computeSkidMask(sampleIndex, sampleTimestamps, modulePositions)
                    : new boolean[4];
            globalPoseEstimator.addOdometryObservation(new OdometryObservation(
                    Seconds.of(sampleTimestamps[sampleIndex]), modulePositions, gyroAngle, skidBadWheelsLatest));
        }

        // Update RobotState velocity
        globalPoseEstimator.setRobotRelativeVelocity(getChassisVelocities());

        Logger.recordOutput(
                "Drive/Speed", new Translation2d(getChassisVelocities().vx, getChassisVelocities().vy).getNorm() * -1);
    }

    /**
     * Runs the drive at the desired velocity.
     *
     * @param speeds Speeds in meters/sec
     */
    public void runVelocity(ChassisVelocities speeds) {
        // Calculate module setpoints
        ChassisVelocities discreteSpeeds = speeds.discretize(loop_period_seconds);
        SwerveModuleVelocity[] setpointStates = kinematics.toSwerveModuleVelocities(discreteSpeeds);
        setpointStates =
                SwerveDriveKinematics.desaturateWheelVelocities(setpointStates, TunerConstants.kSpeedAt12Volts);

        // Log unoptimized setpoints and setpoint speeds
        Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
        Logger.recordOutput("SwerveChassisVelocities/Setpoints", discreteSpeeds);

        // Send setpoints to modules
        for (int i = 0; i < 4; i++) {
            setpointStates[i] = modules[i].runSetpoint(setpointStates[i]);
        }

        // Log optimized setpoints returned by each module
        Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
    }

    /**
     * Runs the drive in a straight line with the specified drive output.
     *
     * @param output Drive output voltage (-12 to 12)
     */
    public void runCharacterization(double output) {
        for (int i = 0; i < 4; i++) {
            modules[i].runCharacterization(output);
        }
    }

    /**
     * Lowers or restores every drive motor's supply current limits for brownout protection.
     *
     * @param brownedOut true to use the lower limits
     */
    public void setBrownedOut(boolean brownedOut) {
        if (this.brownedOut == brownedOut) {
            return;
        }
        this.brownedOut = brownedOut;
        for (Module module : modules) {
            if (brownedOut) {
                module.setDriveSupplyCurrentLimits(
                        DriveConstants.BROWNOUT_SUPPLY_CURRENT_LIMIT,
                        DriveConstants.BROWNOUT_SUPPLY_CURRENT_LOWER_LIMIT);
            } else {
                module.setDriveSupplyCurrentLimits(
                        DriveConstants.SUPPLY_CURRENT_LIMIT, DriveConstants.SUPPLY_CURRENT_LOWER_LIMIT);
            }
        }
    }

    /** Toggles brownout protection. See {@link #setBrownedOut}. */
    public void toggleBrownedOut() {
        setBrownedOut(!brownedOut);
    }

    /** Stops the drive. */
    public void stop() {
        runVelocity(new ChassisVelocities());
    }

    /**
     * Stops the drive and turns the modules to an X arrangement to resist movement. The modules
     * will return to their normal orientations the next time a nonzero velocity is requested.
     */
    public void stopWithX() {
        Rotation2d[] headings = new Rotation2d[4];
        for (int i = 0; i < 4; i++) {
            // SAFETY: We define MODULE_TRANSLATIONS to be nonzero
            headings[i] = MODULE_TRANSLATIONS.get(i).getAngle().get();
        }
        kinematics.resetHeadings(headings);
        stop();
    }

    /** Returns the module states (turn angles and drive velocities) for all of the modules. */
    @AutoLogOutput(key = "SwerveStates/Measured")
    private SwerveModuleVelocity[] getModuleStates() {
        SwerveModuleVelocity[] states = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; i++) {
            states[i] = modules[i].getState();
        }
        return states;
    }

    /**
     * Returns the module positions (turn angles and drive positions) for all of the modules.
     *
     * @return Array of module positions for all four modules
     */
    protected SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] states = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            states[i] = modules[i].getPosition();
        }
        return states;
    }

    /**
     * Returns the measured chassis speeds of the robot.
     *
     * @return Current chassis speeds in meters per second and radians per second
     */
    @AutoLogOutput(key = "SwerveChassisVelocities/Measured")
    public ChassisVelocities getChassisVelocities() {
        return kinematics.toChassisVelocities(getModuleStates());
    }

    /**
     * Returns the position of each module in radians.
     *
     * @return Array of drive positions in radians for all four modules
     */
    public double[] getWheelRadiusCharacterizationPositions() {
        double[] values = new double[4];
        for (int i = 0; i < 4; i++) {
            values[i] = modules[i].getWheelRadiusCharacterizationPosition();
        }
        return values;
    }

    /**
     * Returns the average velocity of the modules in rotations/sec (Phoenix native units).
     *
     * @return Average drive velocity in rotations per second
     */
    public double getFFCharacterizationVelocity() {
        double output = 0.0;
        for (int i = 0; i < 4; i++) {
            output += modules[i].getFFCharacterizationVelocity() / 4.0;
        }
        return output;
    }

    /**
     * Returns the maximum linear speed in meters per sec.
     *
     * @return Maximum linear speed in meters per second
     */
    public double getMaxLinearSpeedMetersPerSec() {
        return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    }

    /**
     * Returns the maximum angular speed in radians per sec.
     *
     * @return Maximum angular speed in radians per second
     */
    public double getMaxAngularSpeedRadPerSec() {
        return getMaxLinearSpeedMetersPerSec() / DRIVE_BASE_RADIUS;
    }

    /**
     * Returns the acceleration of the gyro in the X direction.
     *
     * @return Acceleration in the X direction
     */
    public LinearAcceleration getAccelerationX() {
        return gyroInputs.xAcceleration;
    }

    /**
     * Returns the acceleration of the gyro in the Y direction.
     *
     * @return Acceleration in the Y
     */
    public LinearAcceleration getAccelerationY() {
        return gyroInputs.yAcceleration;
    }

    /**
     * Returns whether the drivetrain is operating at a significant angle.
     *
     * <p>This checks the current pitch and roll reported by the gyro against the configured maximum
     * allowed angle ({@link DriveConstants#ANGLED_TOLERANCE}). It is used to detect when the robot
     * is on an incline or traversing a bump so that vision-based pose updates can be temporarily
     * ignored while the drivetrain is not level.
     *
     * @return {@code true} if the absolute pitch or roll exceeds the allowed threshold, indicating
     *     the drivetrain is sufficiently angled; {@code false} otherwise.
     */
    public boolean isAngled() {
        if (RobotBase.isSimulation()) {
            return false;
        }

        double pitch = MathUtil.inputModulus(gyroInputs.pitchPosition.getDegrees(), -180.0, 180.0);
        double roll = MathUtil.inputModulus(gyroInputs.rollPosition.getDegrees(), -180.0, 180.0);
        double tolerance = DriveConstants.ANGLED_TOLERANCE.in(Degrees);

        return Math.abs(pitch) > tolerance || Math.abs(roll) > tolerance;
    }

    /**
     * Flags the wheels that look like they are skidding in one odometry sample.
     *
     * <p>Estimates each wheel's velocity, subtracts the part caused by the robot's rotation, and
     * compares the remaining translational speeds against their median.
     *
     * @param sampleIndex index into the odometry samples of this cycle
     * @param sampleTimestamps timestamps of the odometry samples, in seconds
     * @param positionsNow module positions at {@code sampleIndex}
     * @return for each wheel, true to ignore it for this odometry update
     */
    private boolean[] computeSkidMask(int sampleIndex, double[] sampleTimestamps, SwerveModulePosition[] positionsNow) {
        SwerveModuleVelocity[] measured;
        if (sampleIndex <= 0) {
            // No earlier sample this cycle to take a difference from
            measured = getModuleStates();
        } else {
            double dt = sampleTimestamps[sampleIndex] - sampleTimestamps[sampleIndex - 1];
            if (dt <= 1e-6) {
                skidTranslationalSpeedsLatest = new double[4];
                return new boolean[4];
            }
            measured = new SwerveModuleVelocity[4];
            for (int i = 0; i < 4; i++) {
                double delta = positionsNow[i].distance - modules[i].getOdometryPositions()[sampleIndex - 1].distance;
                measured[i] = new SwerveModuleVelocity(delta / dt, positionsNow[i].angle);
            }
        }

        double omega = kinematics.toChassisVelocities(measured).omega;
        double[] speeds = new double[4];
        for (int i = 0; i < 4; i++) {
            Translation2d location = MODULE_TRANSLATIONS.get(i);
            double vx = measured[i].velocity * measured[i].angle.getCos() + omega * location.getY();
            double vy = measured[i].velocity * measured[i].angle.getSin() - omega * location.getX();
            speeds[i] = Math.hypot(vx, vy);
        }
        skidTranslationalSpeedsLatest = speeds;
        return findSkiddingWheels(speeds, SKID_MIN_TRANSLATION_MPS.get(), SKID_OUTLIER_SCALE.get());
    }

    /** Flags the speeds that are more than {@code outlierScale} times above or below the median. */
    static boolean[] findSkiddingWheels(double[] speeds, double minSpeed, double outlierScale) {
        double[] sorted = speeds.clone();
        Arrays.sort(sorted);
        double median = 0.5 * (sorted[1] + sorted[2]);

        boolean[] skidding = new boolean[speeds.length];
        if (median < minSpeed) {
            return skidding;
        }
        for (int i = 0; i < speeds.length; i++) {
            skidding[i] = speeds[i] < median / outlierScale || speeds[i] > median * outlierScale;
        }
        return skidding;
    }

    public Rotation2d getRawGyroAngle() {
        return gyroInputs.yawPosition;
    }

    /**
     * Registers the module's drive and turn current and voltage to the power profiler.
     *
     * @param powerProfiler The power profiler to register the module's current and voltage to
     */
    public void registerModules(PowerProfiler powerProfiler) {
        for (int i = 0; i < modules.length; i++) {
            // FL, FR, BL, BR
            String moduleName = modules[i].getName();
            modules[i].registerModules("DriveBase/" + moduleName, powerProfiler);
        }
    }

    @Override
    public void close() {
        for (Module module : modules) {
            module.close();
        }
    }
}
