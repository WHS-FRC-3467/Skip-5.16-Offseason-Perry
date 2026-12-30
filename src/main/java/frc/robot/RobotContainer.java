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

package frc.robot;

import static org.wpilib.units.Units.Seconds;

import frc.lib.util.CommandXboxControllerExtended;
import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.PowerProfiler;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.FeedCommands;
import frc.robot.commands.autos.AutoUtil;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.indexer.IndexerConstants;
import frc.robot.subsystems.intake.IntakeLinearConstants;
import frc.robot.subsystems.intake.IntakeSuperstructure;
import frc.robot.subsystems.intake.IntakeSuperstructureConstants;
import frc.robot.subsystems.shooter.ShooterSuperstructure;
import frc.robot.subsystems.shooter.ShooterSuperstructureConstants;
import frc.robot.subsystems.tower.Tower;
import frc.robot.subsystems.tower.TowerConstants;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.util.RobotSim;
import java.util.function.DoubleSupplier;
import lombok.Getter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.RobotController;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Distance;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
    private static final LoggedTunableNumber TOWER_TIMEOUT = new LoggedTunableNumber("Tower/Timeout", 0.5);

    /** Shots outrank everything else, so other buttons cannot take a mechanism away mid-shot. */
    private static final int SHOT_PRIORITY = Command.DEFAULT_PRIORITY + 1;

    private static final double DEFAULT_DRIVE_SCALE = 0.85;
    private static final double FIXED_SHOT_DRIVE_SCALE = 0.7;
    private static final double FEED_DRIVE_SCALE = 0.6;
    private static final double HUB_SHOT_DRIVE_SCALE = 0.4;

    private final GlobalPoseEstimator poseEstimator = GlobalPoseEstimator.getInstance();
    private final Targeting targeting = Targeting.getInstance();
    private final PowerProfiler powerProfiler = PowerProfiler.getInstance();

    // Subsystems
    public final Drive drive;
    final Indexer indexer;
    final IntakeSuperstructure intake;
    final ShooterSuperstructure shooter;
    final Tower tower;

    // Controllers
    private final CommandXboxControllerExtended controller = new CommandXboxControllerExtended(0);
    private final CommandXboxControllerExtended operatorController = new CommandXboxControllerExtended(1);

    /** The button of the shot that is running, or null. */
    private Trigger activeShot = null;

    @Getter
    @AutoLogOutput
    private boolean brownoutEnabled = false;

    @Getter
    private final AutoHandler autoHandler;

    /** The container for the robot. Contains subsystems, IO devices, and commands. */
    public RobotContainer() {
        drive = DriveConstants.get();
        indexer = IndexerConstants.get();
        intake = IntakeSuperstructureConstants.get();
        shooter = ShooterSuperstructureConstants.get();
        tower = TowerConstants.get();
        VisionConstants.create();

        configureDriverBindings();
        configureOperatorBindings();
        configureRumble();
        configureDashboard();

        // Register mechanisms and generic power channels with the power profiler for logging
        registerMechanismsAndGenerics();

        if (RobotBase.isSimulation()) {
            RobotSim.getInstance().addMechanismData(shooter, indexer, intake);
        }

        autoHandler = new AutoHandler(new AutoUtil.AutoCtx(drive, indexer, intake, shooter, tower));
    }

    private void configureDriverBindings() {
        // Operator right bumper: full speed while held
        Trigger fullSpeed = operatorController.rightBumper();
        DoubleSupplier defaultScale = () -> fullSpeed.getAsBoolean() ? 1.0 : DEFAULT_DRIVE_SCALE;
        drive.setDefaultCommand(DriveCommands.joystickDrive(
                drive,
                () -> -controller.getLeftY() * defaultScale.getAsDouble(),
                () -> -controller.getLeftX() * defaultScale.getAsDouble(),
                () -> -controller.getRightX()));

        // Right trigger: shoot at the hub or feed, depending on where the robot is
        bindShot(controller.rightTrigger(), aimedShot());
        // X: trench shot, without vision
        bindShot(controller.x(), fixedHubShot(FieldConstants.TRENCH_SHOT_DISTANCE, "Trench Shot"));
        // Y: feed from the midline, without vision
        bindShot(controller.y(), midlineFeed());
        // A: shot with the back of the robot against the tower, without vision
        bindShot(controller.a(), fixedHubShot(FieldConstants.Tower.TOWER_SHOT_DISTANCE, "Tower Shot"));

        // Left bumper or either stick: retract intake
        controller.leftBumper().onTrue(intake.retractIntake());
        controller.leftStick().onTrue(intake.retractIntake());
        controller.rightStick().onTrue(intake.retractIntake());

        // Right bumper: aim without shooting
        controller
                .rightTrigger()
                .negate()
                .and(controller.rightBumper())
                .whileTrue(DriveCommands.joystickDriveFacingTarget(
                        drive, () -> -controller.getLeftY(), () -> -controller.getLeftX()));

        // Left trigger: intake, then pull fuel back from the shooter when released
        controller
                .leftTrigger()
                .onTrue(intake.intake())
                .onFalse(Command.requiring(intake, tower, indexer)
                        .executing(c -> {
                            c.await(intake.stopRoller());
                            c.await(FeedCommands.eject(tower, indexer).withTimeout(Seconds.of(TOWER_TIMEOUT.get())));
                        })
                        .named("Stop Intaking"));

        // D-pad down: unjam
        controller.dpadDown().whileTrue(unjam());

        // Menu and view: reset heading
        controller
                .menu()
                .and(controller.view())
                .onTrue(Command.noRequirements(c -> poseEstimator.resetPose(
                                new Pose2d(poseEstimator.getEstimatedPose().getTranslation(), Rotation2d.ZERO)))
                        .named("Reset Heading"));
    }

    private void configureOperatorBindings() {
        // A: home hood and intake
        operatorController.a().whileTrue(homeIntakeAndShooter());
        // B: unjam
        operatorController.b().whileTrue(unjam());
        // X: retract intake
        operatorController.x().onTrue(intake.retractIntake());
        // Y: spin up early
        operatorController.y().whileTrue(shooter.spinUpFlywheel());
        // D-pad up and down: trim shot power
        operatorController.dpadUp().onTrue(shooter.trimFlywheelSpeedUp());
        operatorController.dpadDown().onTrue(shooter.trimFlywheelSpeedDown());
        // D-pad left: toggle brownout mitigation
        operatorController
                .dpadLeft()
                .onTrue(Command.noRequirements(c -> {
                            brownoutEnabled = !brownoutEnabled;
                            drive.toggleBrownedOut();
                            indexer.toggleBrownedOut();
                            shooter.toggleBrownedOut();
                        })
                        .named("Toggle Brownout Mitigation"));

        // Coast once nobody is asking for the flywheel
        controller.rightTrigger().negate().and(operatorController.y().negate()).onTrue(shooter.coastFlywheels());
    }

    private void configureRumble() {
        // Sticks that are not centered while disabled would move the robot as soon as it is enabled
        controller.joysticksZeroed.negate().and(RobotState::isDisabled).whileTrue(controller.rumble(1.0));
        new Trigger(RobotController::isBrownedOut)
                .debounce(Seconds.of(0.5), DebounceType.FALLING)
                .whileTrue(controller.rumble(1.0));
    }

    private void configureDashboard() {
        Tunables.publish("Home Intake and Shooter", homeIntakeAndShooter());

        Tunables.publish(IndexerConstants.NAME + "/Shoot", indexer.shoot());
        Tunables.publish(IndexerConstants.NAME + "/Expel", indexer.eject());
        Tunables.publish(IndexerConstants.NAME + "/Stop", indexer.stopCommand());

        Tunables.publish(IntakeLinearConstants.NAME + "/Intake", intake.intake());
        Tunables.publish(IntakeLinearConstants.NAME + "/Retract", intake.retractIntake());
        Tunables.publish(IntakeLinearConstants.NAME + "/Coast", intake.linearCoast());

        Tunables.publish(TowerConstants.NAME + "/Stop", tower.stopCommand());
        Tunables.publish(TowerConstants.NAME + "/Shoot", tower.shoot());
        Tunables.publish(TowerConstants.NAME + "/Eject", tower.eject());

        Tunables.publish(shooter.getName() + "/Stop", shooter.coastFlywheels());
        Tunables.publish(shooter.getName() + "/Shoot", shooter.setShooterContinuous());
        Tunables.publish(shooter.getName() + "/SpinUp", shooter.spinUpFlywheel());

        Tunables.publish(
                "Reset Brownout Mitigation",
                Command.noRequirements(c -> {
                            brownoutEnabled = false;
                            drive.setBrownedOut(false);
                            indexer.setBrownedOut(false);
                            shooter.setBrownedOut(false);
                        })
                        .named("Reset Brownout Mitigation"));
    }

    // -------- SHOTS --------

    /**
     * Runs a shot while a button is held, and stops the shooter, tower, and indexer when it is
     * released. If another shot is already running, the button does nothing until pressed again.
     */
    private void bindShot(Trigger button, Command shot) {
        boolean[] wasPressed = {false};
        new Trigger(() -> {
                    boolean pressed = button.getAsBoolean();
                    if (pressed && !wasPressed[0] && activeShot == null) {
                        activeShot = button;
                    } else if (!pressed && activeShot == button) {
                        activeShot = null;
                    }
                    wasPressed[0] = pressed;
                    return activeShot == button;
                })
                .whileTrue(shot)
                .onFalse(stopShooting());
    }

    private Command aimedShot() {
        return Command.requiring(drive, shooter, tower, indexer)
                .executing(c -> {
                    // Built per shot, because hub shots and feeds drive differently
                    c.fork(
                            targeting.shouldFeed.getAsBoolean()
                                    ? DriveCommands.joystickDriveFacingFutureTarget(
                                            drive,
                                            () -> -controller.getLeftY() * FEED_DRIVE_SCALE,
                                            () -> -controller.getLeftX() * FEED_DRIVE_SCALE,
                                            targeting.feedLookaheadSeconds)
                                    : DriveCommands.joystickDriveFacingTarget(
                                            drive,
                                            () -> -controller.getLeftY() * HUB_SHOT_DRIVE_SCALE,
                                            () -> -controller.getLeftX() * HUB_SHOT_DRIVE_SCALE),
                            shooter.setShooterContinuous());
                    FeedCommands.feedWhenReady(
                            c, tower, indexer, Seconds.of(TOWER_TIMEOUT.get()), shooter.readyToShootAtCurrentTarget);
                    c.park();
                })
                .withPriority(SHOT_PRIORITY)
                .named("Shoot at Target");
    }

    private Command fixedHubShot(Distance distance, String name) {
        return Command.requiring(drive, shooter, tower, indexer)
                .executing(c -> {
                    c.fork(
                            DriveCommands.joystickDrive(
                                    drive,
                                    () -> -controller.getLeftY() * FIXED_SHOT_DRIVE_SCALE,
                                    () -> -controller.getLeftX() * FIXED_SHOT_DRIVE_SCALE,
                                    () -> -controller.getRightX() * FIXED_SHOT_DRIVE_SCALE),
                            shooter.setShooterToFixedDistance(distance, false));
                    FeedCommands.ejectThenFeedWhenReady(c, tower, indexer, shooter.isNearGoal);
                    c.park();
                })
                .withPriority(SHOT_PRIORITY)
                .named(name);
    }

    private Command midlineFeed() {
        return Command.requiring(shooter, tower, indexer)
                .executing(c -> {
                    c.fork(shooter.setShooterToFixedDistance(FieldConstants.FIELD_CENTER.getMeasureX(), true));
                    FeedCommands.ejectThenFeedWhenReady(c, tower, indexer, shooter.isNearGoal);
                    c.park();
                })
                .withPriority(SHOT_PRIORITY)
                .named("Midline Feed");
    }

    /** Has a shot's priority because it is scheduled just before the released shot is canceled. */
    private Command stopShooting() {
        return Command.requiring(shooter, tower, indexer)
                .executing(c -> c.awaitAll(shooter.stopAndStow(), indexer.stopCommand(), tower.stopCommand()))
                .withPriority(SHOT_PRIORITY)
                .named("Stop Shooting");
    }

    private Command unjam() {
        return Command.parallel(intake.ejectRoller(), indexer.eject(), tower.eject())
                .named("Unjam");
    }

    private Command homeIntakeAndShooter() {
        return Command.parallel(intake.homeLinear(), shooter.homeHood()).named("Home Intake and Shooter");
    }

    /** Register all of the subsystems' mechanisms and generic power channels. */
    private void registerMechanismsAndGenerics() {
        powerProfiler.setLoopPeriod(Constants.LOOP_PERIOD);
        drive.registerModules(powerProfiler);
        shooter.registerMechanisms(powerProfiler);
        intake.registerMechanisms(powerProfiler);
        indexer.registerMechanisms(powerProfiler);
        tower.registerMechanisms(powerProfiler);
    }
}
