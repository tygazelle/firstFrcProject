package frc.trigon.robot.subsystems.arm;

import com.ctre.phoenix6.controls.VoltageOut;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.trigon.lib.hardware.phoenix6.cancoder.CANcoderEncoder;
import frc.trigon.lib.hardware.phoenix6.cancoder.CANcoderSignal;
import frc.trigon.lib.hardware.phoenix6.talonfx.TalonFXMotor;
import frc.trigon.robot.subsystems.MotorSubsystem;

public class Arm extends MotorSubsystem {
    private final PIDController pidController = ArmConstants.PID;
    private final CANcoderEncoder encoder = ArmConstants.ENCODER;
    private final TalonFXMotor motor = ArmConstants.MOTOR;
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(ArmConstants.FOC_ENABLED);

    @Override
    public void stop() {
        motor.stopMotor();
    }

    void setTargetAngle(Rotation2d targetAngle) {
        motor.setControl(voltageRequest.withOutput(getPidArmCaculationRotations(targetAngle)));;
    }

    private double getEncoderArmPostionRotations(){
        return encoder.getSignal(CANcoderSignal.POSITION);
    }

    private double getPidArmCaculationRotations(Rotation2d targetAngle){
        return pidController.calculate(getEncoderArmPostionRotations(),targetAngle.getRadians());
    }
}
