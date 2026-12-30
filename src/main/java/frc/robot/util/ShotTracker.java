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

package frc.robot.util;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Watts;

import frc.lib.util.LoggedTrigger;
import frc.lib.util.LoggedTunableNumber;
import frc.robot.subsystems.shooter.FlywheelConstants;
import frc.robot.subsystems.shooter.ShooterSuperstructure;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.LinearVelocity;

/** Guesses from the flywheel's speed and power how much fuel was shot and when the hopper is empty. */
public class ShotTracker {
    /** Average pieces of fuel per detected shot. */
    private static final double FUEL_PER_SHOT = 2.6;

    /** Flywheel surface speed drop that suggests fuel went through. Tuned from auto replay logs. */
    private static final LoggedTunableNumber SHOT_DETECTION_THRESHOLD_MPS =
            new LoggedTunableNumber("ShotTracker/ShotDetectionThresholdMPS", 1.0);

    /** Power draw needed for a speed drop to count as a real shot. */
    private static final LoggedTunableNumber POWER_DETECTION_THRESHOLD_WATTS =
            new LoggedTunableNumber("ShotTracker/PowerDetectionThresholdWatts", 95);

    private final ShooterSuperstructure shooter;

    /**
     * True while the flywheel is slowed down as if by a shot. Only detected in a static shot, to
     * avoid false positives while moving or spinning up.
     */
    private final LoggedTrigger ballTrigger = new LoggedTrigger("ShotTracker/BallTrigger", this::detectFlywheelDrop);

    private final LoggedTrigger hopperEmptyInput;
    private final Debouncer hopperEmptyDebouncer = new Debouncer(1.2, Debouncer.DebounceType.RISING);

    /** True once the robot has been in a static shot for a while with no real shots detected. */
    public final LoggedTrigger hopperEmpty;

    /** Whether the most recent possible shot drew enough power to be real. */
    private boolean powerSink = false;

    private boolean previousBallTrigger = false;
    private double totalFuelCount = 0;

    public ShotTracker(ShooterSuperstructure shooter) {
        this.shooter = shooter;
        hopperEmptyInput = new LoggedTrigger(
                "ShotTracker/hopperEmptyInput", () -> shooter.staticShotState.getAsBoolean() && !powerSink);
        hopperEmpty = new LoggedTrigger(
                "ShotTracker/hopperEmpty", () -> hopperEmptyDebouncer.calculate(hopperEmptyInput.getAsBoolean()));
    }

    /** Counts newly detected shots. Call once per loop. */
    public void periodic() {
        boolean ballDetected = ballTrigger.getAsBoolean();
        if (ballDetected && !previousBallTrigger) {
            powerSink = shooter.getFlywheelPowerDraw().in(Watts) > POWER_DETECTION_THRESHOLD_WATTS.get();
            if (!hopperEmpty.getAsBoolean()) {
                totalFuelCount += FUEL_PER_SHOT;
            }
        }
        previousBallTrigger = ballDetected;

        Logger.recordOutput("ShotTracker/powerSink", powerSink);
        Logger.recordOutput("ShotTracker/TotalFuelCount", totalFuelCount);
    }

    private boolean detectFlywheelDrop() {
        LinearVelocity desired = shooter.getDesiredFlywheelLinearVelocity();
        LinearVelocity current = shooter.getLinearVelocity();
        double minimumMPS =
                FlywheelConstants.TOLERANCE.in(RadiansPerSecond) * FlywheelConstants.FLYWHEEL_RADIUS.in(Meters);

        return desired.minus(current).in(MetersPerSecond) >= SHOT_DETECTION_THRESHOLD_MPS.get()
                && current.in(MetersPerSecond) > minimumMPS
                && shooter.staticShotState.getAsBoolean();
    }
}
