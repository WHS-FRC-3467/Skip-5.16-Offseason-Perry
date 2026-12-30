/*
 * Copyright (C) 2025 Windham Windup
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

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;
import frc.lib.util.BatteryModel;
import frc.lib.util.PowerProfiler;
import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants;
import frc.robot.util.Elastic;
import frc.robot.util.HubState;
import frc.robot.util.RobotSim;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunables;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends LoggedRobot {
    // Tabs of the Elastic dashboard
    private static final int TELEOP_TAB = 0;
    private static final int AUTO_TAB = 1;

    private final PowerProfiler powerProfiler = PowerProfiler.getInstance();
    private final RobotContainer robotContainer;
    private final Field2d fieldMap = new Field2d();

    public Robot() {
        super(Constants.LOOP_PERIOD.in(Seconds));

        // Record metadata
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        switch (BuildConstants.DIRTY) {
            case 0 -> Logger.recordMetadata("GitDirty", "All changes committed");
            case 1 -> Logger.recordMetadata("GitDirty", "Uncommitted changes");
            default -> Logger.recordMetadata("GitDirty", "Unknown");
        }

        // Set up data receivers & replay source
        switch (Constants.CURRENT_MODE) {
            case REAL -> {
                // Running on a real robot, log to a USB stick ("/U/logs")
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
                Ports.pdh
                        .canPort()
                        .ifPresent(port -> Logger.enablePowerDistributionLogging(
                                new PowerDistribution(port, Ports.pdh.id(), ModuleType.REV)));
            }

            case SIM -> {
                // Running a physics simulator, log to NT
                Logger.addDataReceiver(new NT4Publisher());
            }

            case REPLAY -> {
                // Replaying a log, set up replay source
                setUseTiming(false); // Run as fast as possible
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
            }
        }

        // Start AdvantageKit logger
        Logger.start();

        // Check for valid swerve config
        var modules = new SwerveModuleConstants[] {
            TunerConstants.FrontLeft, TunerConstants.FrontRight, TunerConstants.BackLeft, TunerConstants.BackRight
        };
        for (var constants : modules) {
            if (constants.DriveMotorType != DriveMotorArrangement.TalonFX_Integrated_KrakenX60
                    || (constants.SteerMotorType != SteerMotorArrangement.TalonFX_Integrated_KrakenX60
                            && constants.SteerMotorType != SteerMotorArrangement.TalonFX_Integrated_KrakenX44)) {
                throw new RuntimeException("You are using an unsupported swerve configuration");
            }
        }

        // Instantiate our RobotContainer. This will perform all our button bindings,
        // and put our autonomous chooser on the dashboard.
        robotContainer = new RobotContainer();

        DriverStationBackend.silenceJoystickConnectionAlert(!RobotBase.isReal());
        Logger.recordOutput("Robot Serial", String.valueOf(System.getenv("serialnum")));
        Tunables.publish("Robot Pose Field Map", fieldMap);
        // Load these now, so the first use does not slow down enabling
        Elastic.selectTab(AUTO_TAB);
        FieldConstants.initialize();
    }

    /** This function is called periodically during all modes. */
    @Override
    public void robotPeriodic() {
        // Optionally switch the thread to high priority to improve loop
        // timing (see the template project documentation for details)
        // Threads.setCurrentThreadPriority(true, 99);

        // Runs the Scheduler. This is responsible for polling buttons, adding
        // newly-scheduled commands, running already-scheduled commands, removing
        // finished or interrupted commands, and running subsystem periodic() methods.
        // This must be called from the robot's periodic block in order for anything in
        // the Command-based framework to work.
        Scheduler.getDefault().run();

        // Simulate the loaded battery voltage after all subsystems have contributed their current
        // draws
        if (Constants.CURRENT_MODE == Mode.SIM) {
            BatteryModel.setSimulatedBatteryLoadedVoltage();
        }

        // Update the robot's power profiler
        powerProfiler.periodicAfterScheduler();

        Logger.recordOutput(
                "ActiveCommands",
                Scheduler.getDefault().getRunningCommands().stream()
                        .map(Command::name)
                        .toArray(String[]::new));
        fieldMap.setRobotPose(GlobalPoseEstimator.getInstance().getEstimatedPose());

        // Return to non-RT thread priority (do not modify the first argument)
        // Threads.setCurrentThreadPriority(false, 10);
    }

    /** This function is called once when the robot is disabled. */
    @Override
    public void disabledStart() {
        if (RobotState.isFMSAttached()) {
            Elastic.selectTab(AUTO_TAB);
        }
    }

    /** This function is called periodically when disabled. */
    @Override
    public void disabledPeriodic() {
        robotContainer.getAutoHandler().prepare();
    }

    /**
     * This autonomous runs the autonomous command selected by your {@link RobotContainer} class.
     */
    @Override
    public void autonomousStart() {
        robotContainer.getAutoHandler().startAuto();
    }

    /** This function is called periodically during autonomous. */
    @Override
    public void autonomousPeriodic() {}

    /** This function is called once when teleop is enabled. */
    @Override
    public void teleopStart() {
        robotContainer.getAutoHandler().cancelAuto();
        GlobalPoseEstimator.getInstance().setTeleop();
        if (RobotBase.isReal()) {
            Elastic.selectTab(TELEOP_TAB);
        }
        Scheduler.getDefault().schedule(robotContainer.shooter.stopAndStow());
    }

    /** This function is called periodically during operator control. */
    @Override
    public void teleopPeriodic() {
        HubState.getInstance().periodic();
        Telemetry.log("Manual Brownout Protection Enabled", robotContainer.isBrownoutEnabled());
    }

    /** This function is called once when test mode is enabled. */
    @Override
    public void utilityStart() {
        Scheduler.getDefault().cancelAll();
    }

    /** This function is called periodically during test mode. */
    @Override
    public void utilityPeriodic() {}

    /** This function is called once when the robot is first started up. */
    @Override
    public void simulationStart() {}

    /** This function is called periodically whilst in simulation. */
    @Override
    public void simulationPeriodic() {
        RobotSim.getInstance().updateSim();
    }
}
