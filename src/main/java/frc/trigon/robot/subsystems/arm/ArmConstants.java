package frc.trigon.robot.subsystems.arm;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import frc.trigon.lib.hardware.phoenix6.cancoder.CANcoderEncoder;
import frc.trigon.lib.hardware.phoenix6.cancoder.CANcoderSignal;
import frc.trigon.lib.hardware.phoenix6.talonfx.TalonFXMotor;
import frc.trigon.lib.hardware.phoenix6.talonfx.TalonFXSignal;

public class ArmConstants {
    private static final int
            MOTOR_ID = 9,
            ENCODER_ID = 9;
    private static final String
            MOTOR_NAME = "ArmMotor",
            ENCODER_NAME = "ArmEncoder";
    static final TalonFXMotor ARM_MOTOR = new TalonFXMotor(MOTOR_ID, MOTOR_NAME);
    static final CANcoderEncoder ARM_MOTOR_ENCODER = new CANcoderEncoder(ENCODER_ID, ENCODER_NAME);

    private static final InvertedValue INVERTED_VALUE = InvertedValue.Clockwise_Positive;
    private static final NeutralModeValue NEUTRAL_MODE_VALUE = NeutralModeValue.Coast;
    private static final double GEAR_RATIO = 1.0;
    private static final double
            ARM_MOTOR_PID_KP = 1.5,
            ARM_MOTOR_PID_KI = 0.000001,
            ARM_MOTOR_PID_KD = 5,
            ARM_MOTOR_FF_KS = 0.5,
            ARM_MOTOR_FF_KV = 0.7,
            ARM_MOTOR_FF_KA = 0.3,
            ARM_MOTOR_FF_KG = 0.9;
    static final PIDController ARM_MOTOR_PID = new PIDController(ARM_MOTOR_PID_KP, ARM_MOTOR_PID_KI, ARM_MOTOR_PID_KD);
    static final ArmFeedforward ARM_MOTOR_FEED_FORWARD = new ArmFeedforward(ARM_MOTOR_FF_KS, ARM_MOTOR_FF_KG, ARM_MOTOR_FF_KV, ARM_MOTOR_FF_KA);
    private static final double
            MAX_ANGLE_VELOCITY = 1.0,
            MAX_ANGLE_ACCELERATION = 1.0;
    static final TrapezoidProfile.Constraints ANGLE_CONSTRAINS = new TrapezoidProfile.Constraints(
            MAX_ANGLE_VELOCITY,
            MAX_ANGLE_ACCELERATION
    );
    static final boolean FOC_ENABLED = true;

    static {
        configureMotor();
        configureEncoder();
    }

    public static void configureMotor(){
        final TalonFXConfiguration config = new TalonFXConfiguration();

        config.Audio.BeepOnBoot = false;
        config.Audio.BeepOnConfig = false;

        config.MotorOutput.Inverted = INVERTED_VALUE;
        config.MotorOutput.NeutralMode = NEUTRAL_MODE_VALUE;
        config.Feedback.SensorToMechanismRatio = GEAR_RATIO;

        ARM_MOTOR.applyConfiguration(config);
        ARM_MOTOR.registerSignal(TalonFXSignal.MOTOR_VOLTAGE, 100);
        ARM_MOTOR.registerSignal(TalonFXSignal.STATOR_CURRENT, 100);
    }

    public static void configureEncoder(){
        final CANcoderConfiguration config = new CANcoderConfiguration();

        config.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
        config.MagnetSensor.MagnetOffset = 0.44675;
        config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;

        ARM_MOTOR_ENCODER.applyConfiguration(config);
        ARM_MOTOR_ENCODER.setSimulationInputsFromTalonFX(ARM_MOTOR);
        ARM_MOTOR_ENCODER.registerSignal(CANcoderSignal.POSITION, 100);
    }

    public enum ArmState {
        OPEN(Rotation2d.fromDegrees(120)),
        CLOSE(Rotation2d.fromDegrees(0)),
        HALF_OPEN(Rotation2d.fromDegrees(60));

        final Rotation2d targetAngle;

        ArmState(Rotation2d targetAngle) {
            this.targetAngle = targetAngle;
        }
    }
}
