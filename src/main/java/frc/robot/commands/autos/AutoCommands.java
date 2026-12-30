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

package frc.robot.commands.autos;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;

import frc.lib.choreo.ChoreoTrajectory;
import frc.lib.util.AlwaysTunableNumber;
import frc.robot.FieldConstants;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.FeedCommands;
import frc.robot.commands.ResilientTrajectoryFollower;
import frc.robot.commands.autos.AutoUtil.AutoCtx;
import java.util.function.Consumer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

/** The steps autos are made of. Each one is called from inside an auto's command body. */
public final class AutoCommands {
    private static final AlwaysTunableNumber START_DELAY = new AlwaysTunableNumber("Auto/StartDelay", 0.0);
    private static final AlwaysTunableNumber BUMP_DELAY = new AlwaysTunableNumber("Auto/BumpDelay", 0.0);

    /** Where the neutral zone autos shoot from; "NeutralShoot" in the Choreo project. */
    private static final Translation2d NEUTRAL_SHOOT = new Translation2d(3.12514, 7.3089199);

    private static final Distance NEUTRAL_SHOOT_DISTANCE =
            Meters.of(NEUTRAL_SHOOT.getDistance(FieldConstants.Hub.INNER_CENTER_POINT.toTranslation2d()));

    /** A shot always lasts this long before an empty hopper can end it early. */
    private static final Time MIN_SHOT_TIME = Seconds.of(2.0);

    private AutoCommands() {}

    /** Puts the delays on the dashboard now, instead of when the first auto is selected. */
    public static void publishDelays() {
        START_DELAY.get();
        BUMP_DELAY.get();
    }

    /**
     * Builds an auto's command. It requires the drive the whole time, so disabling the robot always
     * ends it, and it stops the drive when canceled.
     *
     * @param ctx the auto context
     * @param name the command's name
     * @param body the steps to run
     */
    public static Command auto(AutoCtx ctx, String name, Consumer<Coroutine> body) {
        return Command.requiring(ctx.drive())
                .executing(body)
                .whenCanceled(ctx.drive()::stop)
                .named(name);
    }

    /** Waits for the start delay set on the dashboard. */
    public static void startDelay(Coroutine coroutine) {
        coroutine.wait(Seconds.of(Math.max(0.0, START_DELAY.get())));
    }

    /** Waits for the bump delay set on the dashboard. */
    public static void bumpDelay(Coroutine coroutine) {
        coroutine.wait(Seconds.of(Math.max(0.0, BUMP_DELAY.get())));
    }

    /**
     * Follows a trajectory. The commands its event markers start keep running after it ends, until
     * something else needs their mechanism or the auto ends.
     */
    public static void follow(Coroutine coroutine, AutoCtx ctx, ChoreoTrajectory trajectory) {
        ResilientTrajectoryFollower.follow(coroutine, ctx.drive(), trajectory, event -> {
            switch (event) {
                case "ExtendIntake" -> coroutine.fork(ctx.intake().intake());
                case "RetractIntake" -> coroutine.fork(ctx.intake().retractIntake());
                case "Spinup" -> coroutine.fork(ctx.shooter().setShooterToFixedDistance(NEUTRAL_SHOOT_DISTANCE, false));
                default ->
                    DriverStationErrors.reportWarning(
                            "No command for event \"" + event + "\" in " + trajectory.name(), false);
            }
        });
    }

    /**
     * Aims and shoots until the hopper is empty or time is up, then stops the flywheel and lowers the
     * hood. The intake retracts partway through to push the last fuel in.
     */
    public static void shoot(Coroutine coroutine, AutoCtx ctx, Time timeout) {
        coroutine.await(Command.requiring(ctx.drive(), ctx.shooter(), ctx.tower(), ctx.indexer(), ctx.intake())
                .executing(c -> {
                    c.fork(
                            DriveCommands.staticAimTowardsTarget(ctx.drive()),
                            ctx.shooter().setShooterContinuous(),
                            Command.noRequirements(feed -> {
                                        FeedCommands.feedWhenReady(
                                                feed,
                                                ctx.tower(),
                                                ctx.indexer(),
                                                Seconds.of(0.5),
                                                ctx.shooter().readyToShootAtCurrentTarget);
                                        feed.wait(Seconds.of(0.2));
                                        feed.await(ctx.intake().retractIntake());
                                        feed.park();
                                    })
                                    .named("Auto Feed"));

                    Time minimum = timeout.lt(MIN_SHOT_TIME) ? timeout : MIN_SHOT_TIME;
                    c.wait(minimum);
                    c.waitUntil(ctx.shooter().hopperEmpty, timeout.minus(minimum));
                })
                .named("Auto Shoot"));
        coroutine.await(ctx.shooter().setFlywheelSpeed(RotationsPerSecond.zero()));
        coroutine.await(ctx.shooter().setHoodAngle(Rotations.zero()));
    }
}
