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

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;

import frc.lib.util.FieldUtil;
import frc.lib.util.LoggedTrigger;
import frc.lib.util.LoggedTunableNumber;
import lombok.AccessLevel;
import lombok.AllArgsConstructor;
import lombok.Getter;
import lombok.NoArgsConstructor;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Distance;

/**
 * Decides what the robot should be shooting at from where it is on the field, and whether it is
 * lined up. The pose itself comes from {@link GlobalPoseEstimator}.
 */
@NoArgsConstructor(access = AccessLevel.PRIVATE)
public class Targeting {
    private static final LoggedTunableNumber SHOOT_TOLERANCE_DEGREES =
            new LoggedTunableNumber("RobotState/ShootToleranceDegrees", 4.0);
    private static final LoggedTunableNumber FEED_TOLERANCE_DEGREES =
            new LoggedTunableNumber("RobotState/FeedToleranceDegrees", 6.0);

    /** Below this speed the robot counts as standing still for a static shot. */
    private static final double STATIC_SHOT_MAX_SPEED_MPS = 0.1;

    @Getter(lazy = true)
    private static final Targeting instance = new Targeting();

    private final GlobalPoseEstimator poseEstimator = GlobalPoseEstimator.getInstance();

    /** How far ahead to aim when feeding on the move. */
    public final LoggedTunableNumber feedLookaheadSeconds =
            new LoggedTunableNumber("RobotState/FeedLookaheadSeconds", 1.0);

    /** Whether the current target is a feed target rather than the hub. */
    public final LoggedTrigger shouldFeed = new LoggedTrigger("RobotState/ShouldFeed", () -> getTarget() != Target.HUB);

    /** Whether the robot is pointed at the current target. */
    public final LoggedTrigger facingTarget =
            new LoggedTrigger("Drive/FacingTarget", () -> isFacing(getAngleToTarget(), SHOOT_TOLERANCE_DEGREES.get()));

    /** Whether the robot is pointed at where the feed target will be after the lookahead time. */
    public final LoggedTrigger facingFeedTarget = new LoggedTrigger(
            "Drive/FacingFeedTarget",
            () -> isFacing(
                    getAngleToTarget(poseEstimator
                            .getFuturePose(feedLookaheadSeconds.get())
                            .getTranslation()),
                    FEED_TOLERANCE_DEGREES.get()));

    /** Whether the robot is standing still and facing the target right now. */
    public final LoggedTrigger withinStaticShootingTolerance = new LoggedTrigger(
            "RobotState/WithinStaticShootingTolerance",
            () -> poseEstimator.getLinearVelocity().in(MetersPerSecond) < STATIC_SHOT_MAX_SPEED_MPS
                    && facingTarget.getAsBoolean());

    private final Debouncer staticShootingDebouncer = new Debouncer(0.20, Debouncer.DebounceType.RISING);

    /** {@link #withinStaticShootingTolerance}, held for at least 0.20 s. */
    public final LoggedTrigger atStaticShootingPosition = new LoggedTrigger(
            "RobotState/AtStaticShootingPosition",
            () -> staticShootingDebouncer.calculate(withinStaticShootingTolerance.getAsBoolean()));

    private boolean isFacing(Rotation2d angle, double toleranceDegrees) {
        return Math.abs(angle.minus(poseEstimator.getEstimatedPose().getRotation())
                        .getDegrees())
                < toleranceDegrees;
    }

    // -------- ZONES --------

    /** Zones used for strategy decisions, from the active alliance's perspective. */
    public enum FieldRegion {
        ALLIANCE_ZONE,
        NEUTRAL_ZONE,
        OPPONENT_ALLIANCE_ZONE,
        LEFT_BUMP_TRENCH,
        RIGHT_BUMP_TRENCH
    }

    /**
     * Returns the region the robot is in. {@link FieldRegion#ALLIANCE_ZONE} is always our side of
     * the field. The bump/trench lanes take precedence over the X-based zones.
     */
    @AutoLogOutput(key = "RobotState/FieldRegion")
    public FieldRegion getFieldRegion() {
        Pose2d pose = FieldUtil.apply(poseEstimator.getEstimatedPose());
        double x = pose.getX();
        double y = pose.getY();

        double halfRobotLength = Constants.FULL_ROBOT_LENGTH.in(Meters) / 2.0;
        double trenchMinX = FieldConstants.LeftBump.NEAR_LEFT_CORNER.getX() - halfRobotLength;
        double trenchMaxX = FieldConstants.LeftBump.FAR_LEFT_CORNER.getX() + halfRobotLength;
        if (x >= trenchMinX && x <= trenchMaxX) {
            // Right lane occupies the low-Y side of the field.
            if (y >= FieldConstants.LinesHorizontal.RIGHT_TRENCH_OPEN_END
                    && y <= FieldConstants.LinesHorizontal.RIGHT_BUMP_START) {
                return FieldRegion.RIGHT_BUMP_TRENCH;
            }
            // Left lane occupies the high-Y side of the field.
            if (y >= FieldConstants.LinesHorizontal.LEFT_BUMP_END
                    && y <= FieldConstants.LinesHorizontal.LEFT_TRENCH_OPEN_START) {
                return FieldRegion.LEFT_BUMP_TRENCH;
            }
        }

        if (x < FieldConstants.LinesVertical.NEUTRAL_ZONE_NEAR) {
            return FieldRegion.ALLIANCE_ZONE;
        } else if (x <= FieldConstants.LinesVertical.NEUTRAL_ZONE_FAR) {
            return FieldRegion.NEUTRAL_ZONE;
        } else {
            return FieldRegion.OPPONENT_ALLIANCE_ZONE;
        }
    }

    /**
     * Returns whether a shot straight down the X axis from this Y position would hit the hub, so a
     * feed has to be aimed around it.
     */
    private boolean shouldAimFeed(Translation2d robotTranslation) {
        double y = FieldUtil.apply(robotTranslation).getY();
        double halfRobotWidth = Constants.FULL_ROBOT_WIDTH.in(Meters) / 2.0;
        return y >= FieldConstants.Hub.NEAR_RIGHT_CORNER.getY() - halfRobotWidth
                && y <= FieldConstants.Hub.NEAR_LEFT_CORNER.getY() + halfRobotWidth;
    }

    // -------- TARGETS --------

    @AllArgsConstructor
    @SuppressWarnings("ImmutableEnumChecker")
    public enum Target {
        HUB(new Translation3d(
                FieldConstants.Hub.TOP_CENTER_POINT.getX(),
                FieldConstants.Hub.TOP_CENTER_POINT.getY(),
                FieldConstants.Hub.HEIGHT)),
        /** Center of the left (high-Y) half of the alliance zone. */
        FEED_LEFT(new Translation3d(
                FieldConstants.LinesVertical.NEUTRAL_ZONE_NEAR / 2.0,
                (FieldConstants.FIELD_CENTER.getY() + FieldConstants.FIELD_WIDTH) / 2.0,
                0)),
        /** Center of the right (low-Y) half of the alliance zone. */
        FEED_RIGHT(new Translation3d(
                FieldConstants.LinesVertical.NEUTRAL_ZONE_NEAR / 2.0, FieldConstants.FIELD_CENTER.getY() / 2.0, 0));

        private final Translation3d blueTranslation;

        /** Returns the target's position for the current alliance. */
        public Translation3d getAllianceTranslation() {
            return FieldUtil.apply(blueTranslation);
        }
    }

    /** Returns the hub anywhere on our side, including the near bump/trench lanes, else a feed target. */
    @AutoLogOutput(key = "Robot/CurrentTarget")
    public Target getTarget() {
        return switch (getFieldRegion()) {
            case ALLIANCE_ZONE, LEFT_BUMP_TRENCH, RIGHT_BUMP_TRENCH -> Target.HUB;
            case NEUTRAL_ZONE, OPPONENT_ALLIANCE_ZONE ->
                FieldUtil.apply(poseEstimator.getEstimatedPose()).getY() >= FieldConstants.FIELD_CENTER.getY()
                        ? Target.FEED_LEFT
                        : Target.FEED_RIGHT;
        };
    }

    /** Returns the 2D distance from the robot to the current target. */
    public Distance getDistanceToTarget() {
        return getDistanceToTarget(poseEstimator.getEstimatedPose().getTranslation());
    }

    /** Returns the 2D distance from a position to the current target. */
    public Distance getDistanceToTarget(Translation2d robotTranslation) {
        return Meters.of(robotTranslation.getDistance(
                getTarget().getAllianceTranslation().toTranslation2d()));
    }

    /** Returns the field-relative direction from the robot to the current target. */
    @AutoLogOutput(key = "RobotState/AngleToTarget")
    public Rotation2d getAngleToTarget() {
        return directionToTarget(poseEstimator.getEstimatedPose().getTranslation());
    }

    /**
     * Returns the direction to shoot from a position. When feeding, this is straight back toward our
     * alliance wall unless the hub is in the way.
     */
    public Rotation2d getAngleToTarget(Translation2d robotTranslation) {
        if (getTarget() != Target.HUB && !shouldAimFeed(robotTranslation)) {
            return FieldUtil.apply(Rotation2d.k180deg);
        }
        return directionToTarget(robotTranslation);
    }

    private Rotation2d directionToTarget(Translation2d robotTranslation) {
        return getTarget()
                .getAllianceTranslation()
                .toTranslation2d()
                .minus(robotTranslation)
                .getAngle()
                .orElseGet(() -> poseEstimator.getEstimatedPose().getRotation());
    }
}
