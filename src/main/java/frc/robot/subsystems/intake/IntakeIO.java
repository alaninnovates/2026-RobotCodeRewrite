package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {
    @AutoLog
    public static class IntakeIOInputs {
        public double rollerAppliedVolts = 0.0;
        public double rollerVelocityRotPerSec = 0.0;
        public double rollerCurrentAmps = 0.0;
        public double rollerTempCelcius = 0.0;

        public double pivotAppliedVolts = 0.0;
        public double pivotPositionRot = 0.0;
        public double pivotCurrentAmps = 0.0;
    }

    public default void updateInputs(IntakeIOInputs inputs) {
    }

    public default void setRollerVoltage(double volts) {
    }

    public default void setPivotPosition(double positionRot) {
    }
}
