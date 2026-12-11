package frc.robot.subsystems.swerve;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveModule;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.swerve.CommandSwerveDrivetrain;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Celsius;
import static edu.wpi.first.units.Units.Degree;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import org.littletonrobotics.junction.Logger;

public final class SwerveTelemetry {
    private static final String ROOT = "Swerve";

    private static final String[] MODULE_NAMES = {"FrontLeft", "FrontRight", "BackLeft", "BackRight"};

    private final CommandSwerveDrivetrain drivetrain;

    public SwerveTelemetry(CommandSwerveDrivetrain drivetrain) {
        this.drivetrain = drivetrain;
    }

    public void log() {
        SwerveDriveState state = drivetrain.getStateCopy();

        logDrivetrain(state);
        logModules(state);
        logPigeon();
        
        Logger.recordOutput(ROOT + "/Odometry/IsValid", drivetrain.isOdometryValid());
    }

    private void logDrivetrain(SwerveDriveState state) {
        Logger.recordOutput(ROOT + "/Pose", state.Pose);

        ChassisSpeeds fieldSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(state.Speeds, state.Pose.getRotation());

        Logger.recordOutput(ROOT + "/Chassis/FieldRelative/VxMetersPerSecond", fieldSpeeds.vxMetersPerSecond);

        Logger.recordOutput(ROOT + "/Chassis/FieldRelative/VyMetersPerSecond", fieldSpeeds.vyMetersPerSecond);

        Logger.recordOutput(ROOT + "/Odometry/TimestampSeconds", state.Timestamp);

        Logger.recordOutput(ROOT + "/Odometry/PeriodSeconds", state.OdometryPeriod);

        Logger.recordOutput(ROOT + "/Odometry/SuccessfulDaqs", state.SuccessfulDaqs);

        Logger.recordOutput(ROOT + "/Odometry/FailedDaqs", state.FailedDaqs);
    }

    private void logModules(SwerveDriveState state) {
        SwerveModule<TalonFX, TalonFX, CANcoder>[] modules = drivetrain.getModules();

        double totalDriveSupplyCurrent = 0.0;
        double totalDriveStatorCurrent = 0.0;
        double totalSteerSupplyCurrent = 0.0;
        double totalSteerStatorCurrent = 0.0;

        int moduleCount = 4;

        for (int i = 0; i < moduleCount; i++) {
            String root = ROOT + "/Modules/" + MODULE_NAMES[i];

            SwerveModule<TalonFX, TalonFX, CANcoder> module = modules[i];

            TalonFX drive = module.getDriveMotor();
            TalonFX steer = module.getSteerMotor();
            CANcoder encoder = module.getEncoder();

            if (i < state.ModuleStates.length) {
                Logger.recordOutput(root + "/Measured/SpeedMetersPerSecond", state.ModuleStates[i].speedMetersPerSecond);

                Logger.recordOutput(root + "/Measured/Angle", state.ModuleStates[i].angle);

                Logger.recordOutput(root + "/Measured/AngleUnits", Degrees.of(state.ModuleStates[i].angle.getDegrees()));
            }

            if (i < state.ModuleTargets.length) {
                Logger.recordOutput(root + "/Target/Speed",MetersPerSecond.of(state.ModuleTargets[i].speedMetersPerSecond));

                Logger.recordOutput(root + "/Target/Angle", state.ModuleTargets[i].angle);

                Logger.recordOutput(root + "/Target/AngleUnits", Degrees.of(state.ModuleTargets[i].angle.getDegrees()));
            }

            if (i < state.ModulePositions.length) {
                Logger.recordOutput(root + "/Position/DistanceTraveled", Meters.of(state.ModulePositions[i].distanceMeters));

                Logger.recordOutput(
                    root + "/Position/Angle",
                    state.ModulePositions[i].angle
                );
            }

            logTalon(root + "/DriveMotor", drive);
            logTalon(root + "/SteerMotor", steer);

            Logger.recordOutput(root + "/Encoder/AbsolutePosition", Rotations.of(value(encoder.getAbsolutePosition(false))));
            
            Logger.recordOutput(root + "/Encoder/PositionRotations", Rotations.of(value(encoder.getPosition(false))));

            Logger.recordOutput(root + "/Encoder/VelocityRotationsPerSecond", RotationsPerSecond.of(value(encoder.getVelocity(false))));

            Logger.recordOutput(root + "/Encoder/SupplyVoltage", Volts.of(value(encoder.getSupplyVoltage(false))));

            Logger.recordOutput(root + "/Encoder/BadMagnet", encoder.getFault_BadMagnet(false).getValue());

            totalDriveSupplyCurrent += value(drive.getSupplyCurrent(false));
            totalDriveStatorCurrent += value(drive.getStatorCurrent(false));
            totalSteerSupplyCurrent += value(steer.getSupplyCurrent(false));
            totalSteerStatorCurrent += value(steer.getStatorCurrent(false));
        }

        double maxRequestedWheelSpeed = 0.0;

        for (var target : state.ModuleTargets) {
            maxRequestedWheelSpeed = Math.max(maxRequestedWheelSpeed, Math.abs(target.speedMetersPerSecond));
        }

        double maxAchievableWheelSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);

        double scaleFactor = maxRequestedWheelSpeed > maxAchievableWheelSpeed? maxAchievableWheelSpeed / maxRequestedWheelSpeed: 1.0;

        Logger.recordOutput(ROOT + "/Saturation/IsSaturated", scaleFactor < 1.0);

        Logger.recordOutput(ROOT + "/Saturation/MaximumRequestedWheelSpeed", MetersPerSecond.of(maxRequestedWheelSpeed));

        Logger.recordOutput(ROOT + "/Saturation/MaximumAchievableWheelSpeed", MetersPerSecond.of(maxAchievableWheelSpeed));

        Logger.recordOutput(ROOT + "/Saturation/ScaleFactor", scaleFactor);

        Logger.recordOutput(ROOT + "/Saturation/MaxControlPercent", scaleFactor * 100.0);

        Logger.recordOutput(ROOT + "/Power/DriveSupplyCurrentTotalAmps", Amps.of(totalDriveSupplyCurrent));
        Logger.recordOutput(ROOT + "/Power/DriveStatorCurrentTotalAmps", Amps.of(totalDriveStatorCurrent));

        Logger.recordOutput(ROOT + "/Power/SteerSupplyCurrentTotalAmps", Amps.of(totalSteerSupplyCurrent));
        Logger.recordOutput(ROOT + "/Power/SteerStatorCurrentTotalAmps", Amps.of(totalSteerStatorCurrent));

        Logger.recordOutput(ROOT + "/Power/SwerveSupplyCurrentTotalAmps", Amps.of(totalDriveSupplyCurrent + totalSteerSupplyCurrent));
    }

    private void logTalon(String root, TalonFX motor) {
        Logger.recordOutput(root + "/PositionRotations", Rotations.of(value(motor.getPosition(false))));

        Logger.recordOutput(root + "/VelocityRotationsPerSecond", RotationsPerSecond.of(value(motor.getVelocity(false))));

        Logger.recordOutput(root + "/MotorVoltageVolts", Volts.of(value(motor.getMotorVoltage(false))));

        Logger.recordOutput(root + "/SupplyVoltageVolts", Volts.of(value(motor.getSupplyVoltage(false))));

        Logger.recordOutput(root + "/SupplyCurrentAmps", Amps.of(value(motor.getSupplyCurrent(false))));

        Logger.recordOutput(root + "/StatorCurrentAmps", Amps.of(value(motor.getStatorCurrent(false))));

        Logger.recordOutput(root + "/DeviceTemperatureCelsius", Celsius.of(value(motor.getDeviceTemp(false))));
    }

    private void logPigeon() {
        Pigeon2 pigeon = drivetrain.getPigeon2();

        Logger.recordOutput(ROOT + "/Gyro/Yaw",Degrees.of(value(pigeon.getYaw(false))));

        Logger.recordOutput(ROOT + "/Gyro/Pitch", Degrees.of(value(pigeon.getPitch(false))));

        Logger.recordOutput(ROOT + "/Gyro/Roll", Degrees.of(value(pigeon.getRoll(false))));

        Logger.recordOutput(ROOT + "/Gyro/AngularVelocityX", DegreesPerSecond.of(value(pigeon.getAngularVelocityXWorld(false))));

        Logger.recordOutput(ROOT + "/Gyro/AngularVelocityY", DegreesPerSecond.of(value(pigeon.getAngularVelocityYWorld(false))));

        Logger.recordOutput(ROOT + "/Gyro/AngularVelocityZ", DegreesPerSecond.of(value(pigeon.getAngularVelocityZWorld(false))));
        Logger.recordOutput(ROOT + "/Gyro/AccelerationXG", Units.Gs.of(value(pigeon.getAccelerationX(false))));

        Logger.recordOutput(ROOT + "/Gyro/AccelerationYG", Units.Gs.of(value(pigeon.getAccelerationY(false))));

        Logger.recordOutput(ROOT + "/Gyro/AccelerationZG", Units.Gs.of(value(pigeon.getAccelerationZ(false))));

        Logger.recordOutput(ROOT + "/Gyro/TemperatureCelsius", Celsius.of(value(pigeon.getTemperature(false))));

        Logger.recordOutput(ROOT + "/Gyro/Uptime", Seconds.of(value(pigeon.getUpTime(false))));
    }

    private static double value(StatusSignal<?> signal) {
        return signal.getValueAsDouble();
    }
    private static double value(StatusSignal<?> signal, double defaultValue) {
        try {
            return signal.getValueAsDouble();
        } catch (Exception e) {
            return defaultValue;
        }
    }
    private static double value(StatusSignal<?> signal, boolean abs) {
        double val = signal.getValueAsDouble();
        return abs ? Math.abs(val) : val;
    }
}