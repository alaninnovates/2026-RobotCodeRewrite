package frc.robot.subsystems.intake;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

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

        // fake constants
        public static final double DEPLOY_ANGLE = 0;
        public static final double STOW_ANGLE = -0.25;

        public static final double MAX_VOLTS = 4.0;

        public static final double EJECT_ANGLE = 0;

        // fake constants
        public static final Slot0Configs SLOT_0_CONFIGS =
                new Slot0Configs()
                        .withKP(100.0)
                        .withKV(5.8)
                        .withKG(0.7)
                        .withGravityArmPositionOffset(-0.0263671875)
                        .withGravityType(GravityTypeValue.Arm_Cosine);

        public static final MotionMagicConfigs MOTION_MAGIC_CONFIGS =
                new MotionMagicConfigs()
                        .withMotionMagicCruiseVelocity(2)
                        .withMotionMagicAcceleration(4);

        public static final TalonFXConfiguration MOTOR_CONFIG =
                new TalonFXConfiguration()
                        .withMotorOutput(
                                new MotorOutputConfigs()
                                        .withInverted(InvertedValue.CounterClockwise_Positive)
                                        .withNeutralMode(NeutralModeValue.Brake))
                        .withVoltage(
                                new VoltageConfigs()
                                        .withPeakForwardVoltage(MAX_VOLTS)
                                        .withPeakReverseVoltage(-MAX_VOLTS))
                        .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(GEAR_RATIO))
                        .withSlot0(SLOT_0_CONFIGS)
                        .withMotionMagic(MOTION_MAGIC_CONFIGS);
    }
}
