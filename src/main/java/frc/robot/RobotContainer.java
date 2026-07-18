// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static frc.robot.subsystems.vision.VisionConstants.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.DriveMode;
import frc.robot.subsystems.drive.Telemetry;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
    private final Vision vision;
    private final Intake intake;

    public static final double AXIS_DEADBAND = 0.02;
    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    // swerve
    private final SwerveRequest.FieldCentric drive =
            new SwerveRequest.FieldCentric()
                    .withDeadband(MaxSpeed * DriveConstants.DRIVE_DEADBAND_MULT)
                    .withRotationalDeadband(MaxAngularRate * DriveConstants.DRIVE_DEADBAND_MULT)
                    .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
                    .withSteerRequestType(SteerRequestType.MotionMagicExpo);

    private final Telemetry logger = new Telemetry(MaxSpeed);
    private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    private final SwerveRequest.SwerveDriveBrake brakeRequest =
            new SwerveRequest.SwerveDriveBrake();

    private DriveMode driveMode = DriveMode.NORMAL;

    // controllers
    private final CommandJoystick leftJoystick = new CommandJoystick(0);
    private final CommandJoystick rightJoystick = new CommandJoystick(1);
    private final CommandXboxController operatorController = new CommandXboxController(2);
    private final CommandXboxController buttonBoard = new CommandXboxController(3);

    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer() {
        switch (Constants.currentMode) {
            case REAL:
                // Real robot, instantiate hardware IO implementations
                vision =
                        new Vision(
                                drivetrain::addVisionMeasurement,
                                new VisionIOPhotonVision(camera0Name, robotToCamera0),
                                new VisionIOPhotonVision(camera1Name, robotToCamera1));
                intake = new Intake(new IntakeIOTalonFX());
                break;

            case SIM:
                // Sim robot, instantiate physics sim IO implementations
                vision =
                        new Vision(
                                drivetrain::addVisionMeasurement,
                                new VisionIOPhotonVisionSim(
                                        camera0Name,
                                        robotToCamera0,
                                        () -> drivetrain.getState().Pose),
                                new VisionIOPhotonVisionSim(
                                        camera1Name,
                                        robotToCamera1,
                                        () -> drivetrain.getState().Pose));
                intake = new Intake(new IntakeIOSim());
                break;

            default:
                // Replayed robot, disable IO implementations
                // (Use same number of dummy implementations as the real robot)
                vision =
                        new Vision(
                                drivetrain::addVisionMeasurement,
                                new VisionIO() {},
                                new VisionIO() {});
                intake = new Intake(new IntakeIO() {});
                break;
        }

        if (Robot.isSimulation()) {
            DriverStation.silenceJoystickConnectionWarning(true);
        }
        configureDrivetrain();
        configureButtonBindings();
    }

    private void configureDrivetrain() {
        drivetrain.setDefaultCommand(
                drivetrain.applyRequest(
                        () -> {
                            var driveMult =
                                    driveMode == DriveMode.SLOW
                                            ? DriveConstants.SLOW_MODE_MULT
                                            : 1.0;
                            double xSpeed = -leftJoystick.getY() * MaxSpeed * driveMult;
                            double ySpeed = -leftJoystick.getX() * MaxSpeed * driveMult;
                            double rotSpeed = -rightJoystick.getX() * MaxAngularRate * driveMult;

                            return drive.withDeadband(
                                            MaxSpeed
                                                    * DriveConstants.DRIVE_DEADBAND_MULT
                                                    * driveMult)
                                    .withRotationalDeadband(
                                            MaxAngularRate
                                                    * DriveConstants.DRIVE_DEADBAND_MULT
                                                    * driveMult)
                                    .withVelocityX(xSpeed)
                                    .withVelocityY(ySpeed)
                                    .withRotationalRate(rotSpeed);
                        }));

        rightJoystick
                .button(2)
                .onTrue(Commands.runOnce(() -> driveMode = DriveMode.SLOW))
                .onFalse(Commands.runOnce(() -> driveMode = DriveMode.NORMAL));

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    private void configureButtonBindings() {
        rightJoystick.trigger().onTrue(intake.requestIntake());
        leftJoystick.trigger().onTrue(intake.requestDeploy());
        leftJoystick.button(3).onTrue(intake.requestOuttake());
        leftJoystick.button(2).onTrue(intake.requestStow());
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return Commands.none();
    }
}
