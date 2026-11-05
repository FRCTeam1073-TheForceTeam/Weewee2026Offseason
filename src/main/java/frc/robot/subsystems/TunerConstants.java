package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;

public class TunerConstants {
    public static final String kCANBus = "Canivore";
    public static final int kPigeonId = 5;

    public static final SwerveDrivetrainConstants DrivetrainConstants =
        new SwerveDrivetrainConstants()
            .withCANBusName(kCANBus)
            .withPigeon2Id(kPigeonId)
            .withPigeon2Configs(new Pigeon2Configuration());

    // Physical constants from legacy SwerveModuleConfig
    private static final double kDriveGearRatio = 6.03;
    private static final double kSteerGearRatio = 287.0 / 11.0;
    private static final double kWheelRadiusMeters = 0.1016 / 2.0; // diameter 0.1016 m -> radius
    private static final double kSteerCurrentLimit = 25;
    /** Supply current, which is what the drive breaker sees. */
    private static final double kDriveCurrentLimit = 40;
    /**
     * Stator current, which is what makes torque. This is passed to withSlipCurrent and becomes
     * the drive StatorCurrentLimit, so it should be the current at which the wheels actually
     * break traction - not the supply limit. CTRE defaults this to 120.
     */
    private static final double kDriveSlipCurrent = 80;
    private static final double kSteerVoltageLimit = 12.0;
    private static final double kDriveVoltageLimit = 12.0;

    // PID gains from legacy SwerveModuleConfig
    // Steer feedback is a RemoteCANcoder, so this loop runs in MODULE rotations: CTRE sets
    // RotorToSensorRatio to the steer ratio and SensorToMechanismRatio to 1.0. The legacy gains
    // were scaled for rotor rotations, which made them ~26x too small - kP of 10 produced only
    // 2.5 V on a 90 degree error. These are CTRE's generated defaults for this configuration,
    // with kV carrying the same gear-ratio factor CTRE applies to MotionMagicExpo_kV.
    private static final com.ctre.phoenix6.configs.Slot0Configs steerGains =
        new com.ctre.phoenix6.configs.Slot0Configs()
            .withKP(60.0).withKI(0.0).withKD(0.5)
            .withKV(0.12 * kSteerGearRatio).withKS(0.1)
            // Without this, kS is applied in the direction of MEASURED velocity. At rest the
            // velocity sign is just noise, so kS chatters +/- 0.1 V every loop and the modules
            // grind. Following the closed-loop error sign instead is stable at rest.
            .withStaticFeedforwardSign(
                com.ctre.phoenix6.signals.StaticFeedforwardSignValue.UseClosedLoopSign);

    private static final com.ctre.phoenix6.configs.Slot0Configs driveGains =
        new com.ctre.phoenix6.configs.Slot0Configs()
            .withKP(0.3).withKI(0.0).withKD(0.0).withKV(0.12).withKA(0.01).withKS(0.0);

    // Preserve legacy voltage/current limit behavior
    private static final TalonFXConfiguration steerInitialConfigs = new TalonFXConfiguration();
    static {
        steerInitialConfigs.CurrentLimits.SupplyCurrentLimit = kSteerCurrentLimit;
        steerInitialConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;
        steerInitialConfigs.Voltage.PeakForwardVoltage = kSteerVoltageLimit;
        steerInitialConfigs.Voltage.PeakReverseVoltage = -kSteerVoltageLimit;
    }

    private static final TalonFXConfiguration driveInitialConfigs = new TalonFXConfiguration();
    static {
        driveInitialConfigs.CurrentLimits.SupplyCurrentLimit = kDriveCurrentLimit;
        driveInitialConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;
        driveInitialConfigs.Voltage.PeakForwardVoltage = kDriveVoltageLimit;
        driveInitialConfigs.Voltage.PeakReverseVoltage = -kDriveVoltageLimit;
    }

    private static final SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        ConstantCreator = new SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
            .withDriveMotorGearRatio(kDriveGearRatio)
            .withSteerMotorGearRatio(kSteerGearRatio)
            .withWheelRadius(kWheelRadiusMeters)
            .withSteerMotorGains(steerGains)
            .withDriveMotorGains(driveGains)
            .withSteerMotorClosedLoopOutput(SwerveModuleConstants.ClosedLoopOutputType.Voltage)
            .withDriveMotorClosedLoopOutput(SwerveModuleConstants.ClosedLoopOutputType.Voltage)
            .withFeedbackSource(SwerveModuleConstants.SteerFeedbackType.RemoteCANcoder)
            .withCouplingGearRatio(0)
            .withSlipCurrent(kDriveSlipCurrent)
            .withSteerMotorInitialConfigs(steerInitialConfigs)
            .withDriveMotorInitialConfigs(driveInitialConfigs);

    // CANcoder offsets from magnet-offsets.md
    // Module numbering: 0=FL, 1=FR, 2=BL, 3=BR
    //TODO: set the encoder magnet offsets
    public static final SwerveModuleConstants<?, ?, ?> FrontLeft = ConstantCreator.createModuleConstants(
        9, 5, 1, -0.25927734375, 0.289, 0.289, false, false, false);

    public static final SwerveModuleConstants<?, ?, ?> FrontRight = ConstantCreator.createModuleConstants(
        10, 6, 2, -0.188232421875, 0.289, -0.289, false, false, false);

    public static final SwerveModuleConstants<?, ?, ?> BackLeft = ConstantCreator.createModuleConstants(
        11, 7, 3, -0.081298828125, -0.289, 0.289, false, false, false);

    public static final SwerveModuleConstants<?, ?, ?> BackRight = ConstantCreator.createModuleConstants(
        12,8, 4, -0.157470703125, -0.289, -0.289, false, false, false);

    public static final double kMaxLinearSpeedMps = 4.75;
}
