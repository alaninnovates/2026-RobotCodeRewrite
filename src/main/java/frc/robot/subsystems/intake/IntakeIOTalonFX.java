package frc.robot.subsystems.intake;

import static frc.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.*;

public class IntakeIOTalonFX implements IntakeIO {
    private final TalonFX rollerMotor = new TalonFX(IntakeConstants.Rollers.MOTOR_ID);
    private final TalonFX pivotMotor = new TalonFX(IntakeConstants.Pivot.MOTOR_ID);

    private final StatusSignal<Voltage> rollerAppliedVolts = rollerMotor.getMotorVoltage();
    private final StatusSignal<AngularVelocity> rollerVelocityRotPerSec = rollerMotor.getVelocity();
    private final StatusSignal<Current> rollerCurrentAmps = rollerMotor.getSupplyCurrent();
    private final StatusSignal<Temperature> rollerTempCelsius = rollerMotor.getDeviceTemp();

    private final StatusSignal<Voltage> pivotAppliedVolts = pivotMotor.getMotorVoltage();
    private final StatusSignal<Angle> pivotPositionRot = pivotMotor.getPosition();
    private final StatusSignal<Current> pivotCurrentAmps = pivotMotor.getSupplyCurrent();

    private final VoltageOut voltageRequest = new VoltageOut(0.0);
    private final MotionMagicVoltage pivotMotionMagicRequest = new MotionMagicVoltage(0.0);

    public IntakeIOTalonFX() {
        var rollerConfig = new TalonFXConfiguration();
        rollerConfig.CurrentLimits.StatorCurrentLimit = IntakeConstants.Rollers.CURRENT_LIMIT;
        rollerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        tryUntilOk(5, () -> rollerMotor.getConfigurator().apply(rollerConfig, 0.25));

        var pivotConfig = new TalonFXConfiguration();
        pivotConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        pivotConfig.Voltage.PeakForwardVoltage = IntakeConstants.Pivot.MAX_VOLTS;
        pivotConfig.Voltage.PeakReverseVoltage = -IntakeConstants.Pivot.MAX_VOLTS;
        pivotConfig.Feedback.SensorToMechanismRatio = IntakeConstants.Pivot.GEAR_RATIO;
        tryUntilOk(5, () -> pivotMotor.getConfigurator().apply(pivotConfig, 0.25));

        BaseStatusSignal.setUpdateFrequencyForAll(
                50.0,
                rollerAppliedVolts,
                rollerVelocityRotPerSec,
                rollerCurrentAmps,
                rollerTempCelsius,
                pivotAppliedVolts,
                pivotPositionRot,
                pivotCurrentAmps);
        ParentDevice.optimizeBusUtilizationForAll(rollerMotor, pivotMotor);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                rollerAppliedVolts,
                rollerVelocityRotPerSec,
                rollerCurrentAmps,
                rollerTempCelsius,
                pivotAppliedVolts,
                pivotPositionRot,
                pivotCurrentAmps);
        inputs.rollerAppliedVolts = rollerAppliedVolts.getValueAsDouble();
        inputs.rollerVelocityRotPerSec = rollerVelocityRotPerSec.getValueAsDouble();
        inputs.rollerCurrentAmps = rollerCurrentAmps.getValueAsDouble();
        inputs.rollerTempCelcius = rollerTempCelsius.getValueAsDouble();

        inputs.pivotAppliedVolts = pivotAppliedVolts.getValueAsDouble();
        inputs.pivotPositionRot = pivotPositionRot.getValueAsDouble();
        inputs.pivotCurrentAmps = pivotCurrentAmps.getValueAsDouble();
    }

    @Override
    public void setRollerVoltage(double volts) {
        rollerMotor.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public void setPivotPosition(double positionRot) {
        pivotMotor.setControl(pivotMotionMagicRequest.withPosition(positionRot));
    }
}
