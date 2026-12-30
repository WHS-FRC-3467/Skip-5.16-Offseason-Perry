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

package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Watts;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import frc.lib.actuators.flywheel.FlywheelActuator;
import frc.lib.actuators.rotary.RotaryActuator;
import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.util.AlwaysTunableNumber;
import frc.lib.util.LoggedTrigger;
import frc.lib.util.LoggedTunableBoolean;
import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.PowerProfiler;
import frc.robot.GlobalPoseEstimator;
import frc.robot.Targeting;
import frc.robot.util.ShotTracker;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Power;

public class ShooterSuperstructure implements Mechanism, AutoCloseable {
    /** Distance from hub in meters -> flywheel speed in rotations per second */
    private static final InterpolatingDoubleTreeMap hubFlywheelMap = new InterpolatingDoubleTreeMap();

    static {
        hubFlywheelMap.put(1.8, 26.0);
        hubFlywheelMap.put(2.1, 27.0);
        hubFlywheelMap.put(2.5, 28.0);
        hubFlywheelMap.put(3.15, 31.5);
        hubFlywheelMap.put(3.55, 32.0);
        hubFlywheelMap.put(4.0, 33.5);
        hubFlywheelMap.put(4.5, 33.5);
        hubFlywheelMap.put(5.0, 35.5);
    }

    /** Distance from feed pose in meters -> flywheel speed in rotations per second */
    private static final InterpolatingDoubleTreeMap feedFlywheelMap = new InterpolatingDoubleTreeMap();

    static {
        feedFlywheelMap.put(3.35, 25.0);
        feedFlywheelMap.put(4.5, 32.0);
        feedFlywheelMap.put(5.5, 35.0);
        feedFlywheelMap.put(8.0, 37.0);
    }

    /** Distance from hub in meters -> hood angle in degrees */
    private static final InterpolatingDoubleTreeMap hubHoodMap = new InterpolatingDoubleTreeMap();

    static {
        hubHoodMap.put(1.8, 0.0);
        hubHoodMap.put(2.1, 4.5);
        hubHoodMap.put(2.51, 7.0);
        hubHoodMap.put(3.15, 8.67);
        hubHoodMap.put(3.55, 10.0);
        hubHoodMap.put(4.0, 13.0);
        hubHoodMap.put(4.5, 16.0);
        hubHoodMap.put(5.0, 21.0);
    }

    /** Distance from feed pose in meters -> hood angle in degrees */
    private static final InterpolatingDoubleTreeMap feedHoodMap = new InterpolatingDoubleTreeMap();

    static {
        feedHoodMap.put(4.5, 24.0);
        feedHoodMap.put(5.0, 24.0);
        feedHoodMap.put(5.5, 27.0);
        feedHoodMap.put(7.0, 27.0);
        feedHoodMap.put(8.0, 27.0);
        feedHoodMap.put(9.0, 27.0);
        feedHoodMap.put(10.0, 27.0);
    }

    /** How close to its goal speed the flywheel must be to shoot. */
    private static final AngularVelocity NEAR_GOAL_TOLERANCE = RotationsPerSecond.of(2.0);

    private final GlobalPoseEstimator poseEstimator = GlobalPoseEstimator.getInstance();
    private final Targeting targeting = Targeting.getInstance();

    private final RotaryActuator<TalonFXConfiguration> hoodIO;
    private final FlywheelActuator<TalonFXConfiguration> flywheelIO;

    private final LoggedTunableBoolean tuningMode = new LoggedTunableBoolean(getName() + "/Tuning/Enable", false);
    private final LoggedTunableNumber tuningFlywheelSpeedRPS =
            new LoggedTunableNumber(getName() + "/Tuning/FlywheelSpeedRPS", 0.0);
    private final LoggedTunableNumber tuningHoodAngleDegrees =
            new LoggedTunableNumber(getName() + "/Tuning/HoodAngleDegrees", 0.0);

    // Added to every flywheel speed, on top of the trim the operator sets during a match
    private final AlwaysTunableNumber flywheelTrimDefaultRPS =
            new AlwaysTunableNumber(getName() + "/FlywheelTrimDefaultRPS", -0.5);
    // How much one trim button press adds or subtracts
    private final LoggedTunableNumber flywheelTrimStepRPS =
            new LoggedTunableNumber(getName() + "/FlywheelTrimStepRPS", 0.5);
    private AngularVelocity flywheelTrim = RotationsPerSecond.zero();

    private boolean brownedOut = false;

    private final Debouncer nearGoalDebouncer = new Debouncer(0.1, Debouncer.DebounceType.RISING);

    /** Whether the flywheel has been near its goal speed for 0.1 s. */
    public final LoggedTrigger isNearGoal =
            new LoggedTrigger(getName() + "/isNearGoal", () -> nearGoalDebouncer.calculate(isFlywheelNearGoal()));

    /** Whether the flywheel is up to speed and the robot is pointed at what it should shoot at. */
    public final LoggedTrigger readyToShootAtCurrentTarget = new LoggedTrigger(
            "RobotState/ReadyToShootAtCurrentTarget",
            () -> isNearGoal.getAsBoolean()
                    && (targeting.shouldFeed.getAsBoolean()
                            ? targeting.facingFeedTarget.getAsBoolean()
                            : targeting.facingTarget.getAsBoolean()));

    /** Whether the robot is steadily stopped and lined up, with the flywheel up to speed. */
    public final LoggedTrigger staticShotState = new LoggedTrigger(
            getName() + "/StaticShotState",
            () -> targeting.atStaticShootingPosition.getAsBoolean() && isNearGoal.getAsBoolean());

    private final ShotTracker shotTracker;

    /** Whether the hopper looks empty. See {@link ShotTracker#hopperEmpty}. */
    public final LoggedTrigger hopperEmpty;

    /**
     * Constructs a new ShooterSuperstructure subsystem with the specified hood and flywheel
     * actuators.
     *
     * @param hoodIO the hood actuator for adjusting shot angle
     * @param flywheelIO the flywheel actuator for spinning up shots
     */
    public ShooterSuperstructure(
            RotaryActuator<TalonFXConfiguration> hoodIO, FlywheelActuator<TalonFXConfiguration> flywheelIO) {
        this.hoodIO = hoodIO;
        this.flywheelIO = flywheelIO;
        shotTracker = new ShotTracker(this);
        hopperEmpty = shotTracker.hopperEmpty;
        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    public void periodic() {
        if (tuningMode.get()) {
            if (tuningMode.hasChanged(hashCode())
                    || tuningFlywheelSpeedRPS.hasChanged(hashCode())
                    || tuningHoodAngleDegrees.hasChanged(hashCode())) {
                setFlywheelVelocity(RotationsPerSecond.of(tuningFlywheelSpeedRPS.get()));
                setHoodPosition(Degrees.of(tuningHoodAngleDegrees.get()));
            }
            Logger.recordOutput(
                    getName() + "/Tuning/DistanceToTargetMeters",
                    targeting.getDistanceToTarget().in(Meters));
        }

        Logger.recordOutput(
                getName() + "/Current Command",
                getRunningCommands().stream().map(Command::name).toArray(String[]::new));
        flywheelIO.periodic();
        hoodIO.periodic();
        shotTracker.periodic();

        Logger.recordOutput(
                getName() + "/TotalDrawWatts", getFlywheelPowerDraw().in(Watts));
        Logger.recordOutput(getName() + "/FlywheelTrimRPS", getFlywheelTrim().in(RotationsPerSecond));
        Logger.recordOutput(
                getName() + "/DesiredFlywheelLinearVelocityMPS",
                getDesiredFlywheelLinearVelocity().in(MetersPerSecond));
    }

    private AngularVelocity getFlywheelTrim() {
        return RotationsPerSecond.of(flywheelTrimDefaultRPS.get()).plus(flywheelTrim);
    }

    private void setFlywheelVelocity(AngularVelocity velocity) {
        flywheelIO.runVelocity(
                velocity.plus(getFlywheelTrim()),
                brownedOut ? FlywheelConstants.BROWNOUT_MAX_ACCELERATION : FlywheelConstants.MAX_ACCELERATION,
                PIDSlot.SLOT_0);
    }

    private void setHoodPosition(Angle angle) {
        hoodIO.runUnprofiledPosition(angle, PIDSlot.SLOT_0);
    }

    private boolean isFlywheelNearGoal() {
        return flywheelIO.getVelocity().isNear(flywheelIO.getVelocityGoal(), NEAR_GOAL_TOLERANCE);
    }

    /**
     * Gets the current angle of the hood.
     *
     * @return the hood's current position angle
     */
    public Angle getHoodAngle() {
        return hoodIO.getPosition();
    }

    public LinearVelocity getLinearVelocity() {
        return flywheelIO.getLinearVelocity();
    }

    /** Returns the distance to look up in the shot maps, which is ahead of the robot when feeding. */
    private double getShotDistanceMeters() {
        Pose2d pose = targeting.shouldFeed.getAsBoolean()
                ? poseEstimator.getFuturePose(targeting.feedLookaheadSeconds.get())
                : poseEstimator.getEstimatedPose();
        return targeting.getDistanceToTarget(pose.getTranslation()).in(Meters);
    }

    private AngularVelocity getDesiredFlywheelVelocity() {
        var map = targeting.shouldFeed.getAsBoolean() ? feedFlywheelMap : hubFlywheelMap;
        return RotationsPerSecond.of(map.get(getShotDistanceMeters()));
    }

    /** Returns the flywheel surface speed a shot from here would use. */
    public LinearVelocity getDesiredFlywheelLinearVelocity() {
        return MetersPerSecond.of(
                getDesiredFlywheelVelocity().in(RadiansPerSecond) * FlywheelConstants.FLYWHEEL_RADIUS.in(Meters));
    }

    private Angle getDesiredHoodAngle() {
        var map = targeting.shouldFeed.getAsBoolean() ? feedHoodMap : hubHoodMap;
        return Degrees.of(map.get(getShotDistanceMeters()));
    }

    /**
     * Return the current power draw of the flywheel actuator based on applied voltage and supply
     * current.
     */
    public Power getFlywheelPowerDraw() {
        return flywheelIO.getAppliedVoltage().times(flywheelIO.getSupplyCurrent());
    }

    /**
     * Slows how fast the flywheel spins up, for brownout protection.
     *
     * @param brownedOut true to use the slower acceleration
     */
    public void setBrownedOut(boolean brownedOut) {
        this.brownedOut = brownedOut;
    }

    /** Toggles brownout protection. See {@link #setBrownedOut}. */
    public void toggleBrownedOut() {
        setBrownedOut(!brownedOut);
    }

    /** Register the Shooter subsystem with the power profiler. */
    public void registerMechanisms(PowerProfiler powerProfiler) {
        powerProfiler.registerMechanism(getName() + "/Flywheel", flywheelIO);
        powerProfiler.registerMechanism(getName() + "/Hood", hoodIO);
    }

    /**
     * Creates a command to set the hood to a specific angle.
     *
     * @param angle the target angle for the hood
     * @return command that sets the hood angle
     */
    public Command setHoodAngle(Angle angle) {
        return this.run(c -> setHoodPosition(angle)).named("Set Hood Angle");
    }

    /**
     * Creates a command to set the flywheel velocity.
     *
     * @param velocity the target angular velocity for the flywheel
     * @return command that sets the flywheel speed
     */
    public Command setFlywheelSpeed(AngularVelocity velocity) {
        return this.run(c -> setFlywheelVelocity(velocity)).named("Set Flywheel Velocity");
    }

    public Command coastFlywheels() {
        return this.run(c -> flywheelIO.runCoast()).named("Coast Flywheels");
    }

    /** Lowers the hood and lets the flywheel coast. */
    public Command stopAndStow() {
        return this.run(c -> {
                    setHoodPosition(Rotations.zero());
                    flywheelIO.runCoast();
                })
                .named("Stop and Stow Shooter");
    }

    private Command setShooterCommand(
            Supplier<AngularVelocity> flywheelVelocity, Supplier<Angle> hoodAngle, String name) {
        return this.runRepeatedly(() -> {
                    setFlywheelVelocity(flywheelVelocity.get());
                    setHoodPosition(hoodAngle.get());
                })
                .named(name);
    }

    /**
     * Holds the shooter ready for a shot from a known distance, without using the robot's position.
     *
     * @param distance distance to the target
     * @param isFeeding true to feed, false to shoot at the hub
     */
    public Command setShooterToFixedDistance(Distance distance, boolean isFeeding) {
        double meters = distance.in(Meters);
        AngularVelocity velocity = RotationsPerSecond.of((isFeeding ? feedFlywheelMap : hubFlywheelMap).get(meters));
        Angle hoodAngle = Degrees.of((isFeeding ? feedHoodMap : hubHoodMap).get(meters));
        return setShooterCommand(
                () -> velocity,
                () -> hoodAngle,
                isFeeding ? "Set Shooter to Fixed Feed Distance" : "Set Shooter to Fixed Hub Distance");
    }

    /** Keeps the shooter ready for a shot at the current target from wherever the robot is. */
    public Command setShooterContinuous() {
        return setShooterCommand(this::getDesiredFlywheelVelocity, this::getDesiredHoodAngle, "Spin-Up Shooter");
    }

    /** Like {@link #setShooterContinuous()}, but leaves the hood alone. */
    public Command spinUpFlywheel() {
        return this.runRepeatedly(() -> setFlywheelVelocity(getDesiredFlywheelVelocity()))
                .named("Spin-Up Flywheel");
    }

    /** Drives the hood into its lower stop, and zeroes it there when the command is canceled. */
    public Command homeHood() {
        return this.run(c -> {
                    hoodIO.runDutyCycle(-0.1, true);
                    c.park();
                })
                .whenCanceled(() -> {
                    hoodIO.setEncoderPosition(Rotations.zero());
                    hoodIO.runBrake();
                })
                .named("Home Hood");
    }

    /** Raises the flywheel trim one step. Requires no mechanism, so it works while shooting. */
    public Command trimFlywheelSpeedUp() {
        return Command.noRequirements(
                        c -> flywheelTrim = flywheelTrim.plus(RotationsPerSecond.of(flywheelTrimStepRPS.get())))
                .named("Trim Flywheel Up");
    }

    /** Lowers the flywheel trim one step. Requires no mechanism, so it works while shooting. */
    public Command trimFlywheelSpeedDown() {
        return Command.noRequirements(
                        c -> flywheelTrim = flywheelTrim.minus(RotationsPerSecond.of(flywheelTrimStepRPS.get())))
                .named("Trim Flywheel Down");
    }

    /** Closes all underlying actuators and releases resources. */
    @Override
    public void close() {
        flywheelIO.close();
        hoodIO.close();
    }
}
