package frc.robot.subsystems.intake;

import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.util.PhoenixUtil;
import org.littletonrobotics.junction.AutoLogOutput;

public class IntakeIOSim extends IntakeIOTalonFX {
    private static final double MOI = 0.001;

    private TalonFXSimState rollerSimState;
    private TalonFXSimState pivotSimState;

    private final DCMotorSim rollerMotorSim =
            new DCMotorSim(
                    LinearSystemId.createDCMotorSystem(DCMotor.getKrakenX60Foc(1), MOI, 1),
                    DCMotor.getKrakenX60Foc(1));

    private final DCMotorSim pivotMotorSim =
            new DCMotorSim(
                    LinearSystemId.createDCMotorSystem(
                            DCMotor.getKrakenX60Foc(1), MOI, IntakeConstants.Pivot.GEAR_RATIO),
                    DCMotor.getKrakenX60Foc(1));

    public IntakeIOSim() {
        super();

        rollerSimState = rollerMotor.getSimState();
        pivotSimState = pivotMotor.getSimState();
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        PhoenixUtil.updateTalonSimState(rollerMotorSim, rollerSimState, 1);
        PhoenixUtil.updateTalonSimState(
                pivotMotorSim, pivotSimState, IntakeConstants.Pivot.GEAR_RATIO);

        super.updateInputs(inputs);
    }

    @AutoLogOutput
    public Pose3d getComponentPose() {
        return new Pose3d();
    }
}
