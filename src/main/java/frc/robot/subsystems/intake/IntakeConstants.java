package frc.robot.subsystems.intake;

public final class IntakeConstants {
    public static final class Rollers {
        public static final int MOTOR_ID = 34;

        public static final double VOLTS = 6.0;
        public static final double EJECT_VOLTS = -5.0;
        public static final int CURRENT_LIMIT = 40;
    }

    public static final class Pivot {
        public static final int MOTOR_ID = 36;

        public static final double GEAR_RATIO = 45;

        public static final double MIN_ANGLE = -0.5;
        public static final double MAX_ANGLE = 0;
        public static final double STOW_ANGLE = MIN_ANGLE;

        public static final double MAX_VOLTS = 4.0;

        public static final double EJECT_ANGLE = 0;
    }
}
