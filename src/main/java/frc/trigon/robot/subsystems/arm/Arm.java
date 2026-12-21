package frc.trigon.robot.subsystems.arm;

import com.ctre.phoenix6.controls.VoltageOut;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import frc.trigon.lib.hardware.phoenix6.cancoder.CANcoderEncoder;
import frc.trigon.lib.hardware.phoenix6.cancoder.CANcoderSignal;
import frc.trigon.lib.hardware.phoenix6.talonfx.TalonFXMotor;
import frc.trigon.lib.hardware.phoenix6.talonfx.TalonFXSignal;
import frc.trigon.robot.subsystems.MotorSubsystem;

public class Arm extends MotorSubsystem {
    private TrapezoidProfile armMotorProfile = null;
    private double lastArmMotorProfileGenerationTime;
    private final PIDController pidController = ArmConstants.ARM_MOTOR_PID;
    private final CANcoderEncoder encoder = ArmConstants.ARM_MOTOR_ENCODER;
    private final TalonFXMotor motor = ArmConstants.ARM_MOTOR;
    private final ArmFeedforward feedforward = ArmConstants.ARM_MOTOR_FEED_FORWARD;
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(ArmConstants.FOC_ENABLED);
    TrapezoidProfile.State
            trapezoidProfileGoalState = null,
            trapezoidProfileIntialState = null;

    @Override
    public void stop() {
        motor.stopMotor();
    }

    void generateArmMotorProfile(Rotation2d targetAngle) {
        armMotorProfile = new TrapezoidProfile(
                ArmConstants.ANGLE_CONSTRAINS
//                the text bellow is how it was done in an older version of wiblip
//                because of this I have made a variable above which is set below to the values that would in past be given here
//                new TrapezoidProfile.State(targetAngle.getDegrees(), 0),
//                new TrapezoidProfile.State(getArmMotorPostionDegrees(), getAngleMotorVolcoity())
        );
        trapezoidProfileGoalState = new TrapezoidProfile.State(targetAngle.getDegrees(), 0);
        trapezoidProfileIntialState = new TrapezoidProfile.State(getArmMotorPostionDegrees(), getAngleMotorVolcoity());

        lastArmMotorProfileGenerationTime = Timer.getFPGATimestamp();
    }

    private double armMotorProfileGenrationTime() {
        return Timer.getTimestamp() - lastArmMotorProfileGenerationTime;
    }

    void setTargetAngleFromProfile() {
        if (armMotorProfile == null) {
            motor.stopMotor();
            return;
        }

        TrapezoidProfile.State targetState = armMotorProfile.calculate(armMotorProfileGenrationTime(), trapezoidProfileGoalState, trapezoidProfileIntialState);
        double pidOutput = ArmConstants.ARM_MOTOR_PID.calculate(
                getArmMotorPostionDegrees(),
                targetState.position
        );
        double feedforward = ArmConstants.ARM_MOTOR_FEED_FORWARD.calculate(Units.degreesToRadians(targetState.position),
                Units.degreesToRadians(targetState.velocity)
        );
        motor.setControl(voltageRequest.withOutput( pidOutput + feedforward));
    }

    private double getArmMotorPostionDegrees() {
        double motorAngle = motor.getSignal(TalonFXSignal.POSITION);
        return motorAngle*360;
    }

    private double getAngleMotorVolcoity(){
        double AngleMotorVolcoity = motor.getSignal(TalonFXSignal.VELOCITY);
        return AngleMotorVolcoity*360;
    }

    void setTargetAngle(Rotation2d targetAngle) {
        motor.setControl(voltageRequest.withOutput(getPidArmCaculationRotations(targetAngle)));
    }

    private double getEncoderArmPostionRotations(){
        return encoder.getSignal(CANcoderSignal.POSITION);
    }

    private double getPidArmCaculationRotations(Rotation2d targetAngle){
        return pidController.calculate(getEncoderArmPostionRotations(),targetAngle.getRadians());
    }
}
