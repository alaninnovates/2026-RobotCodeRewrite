package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Intake extends SubsystemBase {
    public enum IntakeState {
        STOWED,
        DEPLOY,
        INTAKING,
        OUTTAKING,
    }

    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

    private IntakeState intakeState = IntakeState.STOWED;

    @AutoLogOutput(unit = "rot")
    private double pivotTargetRot;

    @AutoLogOutput(unit = "V")
    private double rollerTargetVolts;

    public Intake(IntakeIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);

        switch (intakeState) {
            case STOWED:
                pivotTargetRot = IntakeConstants.Pivot.STOW_ANGLE;
                rollerTargetVolts = 0.0;
                break;

            case DEPLOY:
                pivotTargetRot = IntakeConstants.Pivot.DEPLOY_ANGLE;
                rollerTargetVolts = 0.0;
                break;

            case INTAKING:
                pivotTargetRot = IntakeConstants.Pivot.DEPLOY_ANGLE;
                rollerTargetVolts = IntakeConstants.Rollers.VOLTS;
                break;

            case OUTTAKING:
                pivotTargetRot = IntakeConstants.Pivot.EJECT_ANGLE;
                rollerTargetVolts = IntakeConstants.Rollers.EJECT_VOLTS;
                break;
        }

        io.setPivotPosition(pivotTargetRot);
        io.setRollerVoltage(rollerTargetVolts);

        Logger.processInputs("Intake", inputs);
    }

    public Command requestStow() {
        return runOnce(() -> intakeState = IntakeState.STOWED);
    }

    public Command requestDeploy() {
        return runOnce(() -> intakeState = IntakeState.DEPLOY);
    }

    public Command requestIntake() {
        return runOnce(() -> intakeState = IntakeState.INTAKING);
    }

    public Command requestOuttake() {
        return runOnce(() -> intakeState = IntakeState.OUTTAKING);
    }

    public IntakeState getState() {
        return intakeState;
    }
}
