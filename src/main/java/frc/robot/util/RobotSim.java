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

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;

import frc.lib.util.LoggedTunableNumber;
import frc.robot.Constants;
import frc.robot.GlobalPoseEstimator;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.IntakeSuperstructure;
import frc.robot.subsystems.shooter.ShooterSuperstructure;
import lombok.AccessLevel;
import lombok.Getter;
import lombok.NoArgsConstructor;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Distance;

/** Simulated fuel and the 3D mechanism poses for AdvantageScope. */
@NoArgsConstructor(access = AccessLevel.PRIVATE)
public class RobotSim {
    @Getter(lazy = true)
    private static final RobotSim instance = new RobotSim();

    /** A fudge factor to account for mechanical losses on the real robot */
    private static final LoggedTunableNumber BALL_VELOCITY_FUDGE =
            new LoggedTunableNumber("Sim/BallVelocityFudge", 0.68);

    private static final int STARTING_HOPPER_FUEL = 8;

    private final GlobalPoseEstimator poseEstimator = GlobalPoseEstimator.getInstance();

    @Getter
    private final FuelSim fuelSim = new FuelSim();

    private MechanismPosePublisher posePublisher = null;

    /**
     * Connects the mechanisms to the sim.
     *
     * @param shooter launches fuel when it is up to speed and the indexer is feeding
     * @param indexer feeds the shooter
     * @param intake picks fuel up while it is running and extended
     */
    public void addMechanismData(ShooterSuperstructure shooter, Indexer indexer, IntakeSuperstructure intake) {
        posePublisher = new MechanismPosePublisher(intake, shooter);

        new Trigger(() -> shooter.isNearGoal.getAsBoolean()
                        && indexer.getVelocity().in(RotationsPerSecond) > 3.0
                        && fuelSim.getHeldFuel() > 0)
                .whileTrue(Command.noRequirements(c -> {
                            while (true) {
                                c.wait(Seconds.of(0.1));
                                launchFuel(shooter, Inches.of(3.6));
                                launchFuel(shooter, Inches.of(-3.6));
                            }
                        })
                        .named("Launch Sim Fuel"));

        fuelSim.enableAirResistance();
        fuelSim.spawnStartingFuel();
        fuelSim.setHopperFuel(STARTING_HOPPER_FUEL);
        fuelSim.registerRobot(
                Constants.FULL_ROBOT_WIDTH.in(Meters),
                Constants.FULL_ROBOT_LENGTH.in(Meters),
                Constants.BUMPER_HEIGHT.in(Meters),
                poseEstimator::getEstimatedPose,
                poseEstimator::getFieldRelativeVelocity);
        fuelSim.registerIntake(
                Constants.FULL_ROBOT_LENGTH
                        .div(2)
                        .plus(Inches.of(12))
                        .unaryMinus()
                        .in(Meters),
                Constants.FULL_ROBOT_LENGTH.div(2).in(Meters),
                -Constants.FULL_ROBOT_WIDTH.div(2).in(Meters),
                Constants.FULL_ROBOT_WIDTH.div(2).in(Meters),
                intake::isIntaking);
        fuelSim.start();

        Tunables.publish(
                "Reset Fuel",
                Command.noRequirements(c -> {
                            fuelSim.clearFuel();
                            fuelSim.spawnStartingFuel();
                            fuelSim.setHopperFuel(STARTING_HOPPER_FUEL);
                        })
                        .named("Reset Fuel"));
    }

    private void launchFuel(ShooterSuperstructure shooter, Distance sideOffset) {
        if (fuelSim.getHeldFuel() == 0) {
            return;
        }
        fuelSim.spawnFuel(
                new Pose3d(poseEstimator.getEstimatedPose())
                        .plus(new Transform3d(Inches.of(10), sideOffset, Inches.of(21), Rotation3d.ZERO))
                        .getTranslation(),
                fuelSim.launchVel(
                        shooter.getLinearVelocity().times(BALL_VELOCITY_FUDGE.get()),
                        Degrees.of(75.0).minus(shooter.getHoodAngle())));
        fuelSim.fillHopperBy(-1);
    }

    /** Updates everything that only matters in sim. Call once per loop. */
    public void updateSim() {
        fuelSim.updateSim();
        if (posePublisher != null) {
            posePublisher.update();
        }
    }
}
