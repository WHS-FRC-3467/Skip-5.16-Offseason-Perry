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

package frc.lib.choreo;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * One point of a {@link ChoreoTrajectory}, field-relative.
 *
 * @param t time since the start of the trajectory, in seconds
 * @param x X position in meters
 * @param y Y position in meters
 * @param heading heading in radians
 * @param vx X velocity in meters per second
 * @param vy Y velocity in meters per second
 * @param omega angular velocity in radians per second
 */
public record SwerveSample(double t, double x, double y, double heading, double vx, double vy, double omega) {
    /** Returns where the robot should be at this sample. */
    public Pose2d pose() {
        return new Pose2d(x, y, new Rotation2d(heading));
    }

    /** Interpolates between this sample and a later one. */
    SwerveSample interpolate(SwerveSample end, double time) {
        double span = end.t - t;
        if (span <= 0.0) {
            return end;
        }
        double f = (time - t) / span;
        // Shortest way around, so a trajectory crossing +/-180 degrees does not spin the target
        double headingDelta = Math.IEEEremainder(end.heading - heading, 2.0 * Math.PI);
        return new SwerveSample(
                time,
                lerp(x, end.x, f),
                lerp(y, end.y, f),
                heading + headingDelta * f,
                lerp(vx, end.vx, f),
                lerp(vy, end.vy, f),
                lerp(omega, end.omega, f));
    }

    /** Mirrors across the field's long axis, to the other side of the same alliance. */
    SwerveSample mirrored(double fieldWidth) {
        return new SwerveSample(t, x, fieldWidth - y, -heading, vx, -vy, -omega);
    }

    /** Rotates half a turn around the field center, to the other alliance. */
    SwerveSample flipped(double fieldLength, double fieldWidth) {
        return new SwerveSample(t, fieldLength - x, fieldWidth - y, heading + Math.PI, -vx, -vy, omega);
    }

    private static double lerp(double start, double end, double f) {
        return start + (end - start) * f;
    }
}
