package first;

import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.bus.CANPort;

import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

public class CANHelpers {

    public enum MotorKind {
        NEO30AMP(30), NEO50AMP(50), NEO80AMP(80), NEO550(20), VORTEX(80);
        final int limit;

        MotorKind(int l) {
            limit = l;
        }
    }

    private static void applySettings(SparkBaseConfig cfg, MotorKind kind, IdleMode mode, double voltage) {
        cfg.idleMode(mode);
        cfg.smartCurrentLimit(kind.limit);
        if (voltage > 0) cfg.voltageCompensation(voltage);
    }

    private static void finishConfigure(SparkMax m, SparkMaxConfig cfg) {
        boolean p = DriverStationBackend.isFMSAttached();
        m.configure(cfg, ResetMode.kResetSafeParameters, p ? PersistMode.kPersistParameters : PersistMode.kNoPersistParameters);
    }

    public static class CANSparkMaxController extends SparkMax {
        public CANSparkMaxController(int id, MotorKind kind, SparkMaxConfig cfg, IdleMode mode, double voltage) {
            super(CANPort.CAN_D0,id, MotorType.kBrushless);
            clearFaults();
            applySettings(cfg, kind, mode, voltage);
            finishConfigure(this, cfg);
        }

        public CANSparkMaxController(int id, MotorKind kind, IdleMode mode) {
            this(id, kind, new SparkMaxConfig(), mode, 0);
        }

        public CANSparkMaxController(int id, MotorKind kind, IdleMode mode, double voltage) {
            this(id, kind, new SparkMaxConfig(), mode, voltage);
        }


        public CANSparkMaxController(int id, MotorKind kind, SparkMaxConfig cfg,
                                     IdleMode mode, double p, double i, double d,
                                     double maxVel, double maxAccel, double err) {
            super(CANPort.CAN_D0,id, MotorType.kBrushless);
            clearFaults();
            applySettings(cfg, kind, mode, 0);
            cfg.closedLoop
                    .p(p).i(i).d(d)
                    .maxMotion
                    .cruiseVelocity(maxVel)
                    .maxAcceleration(maxAccel)
                    .allowedProfileError(err);
            finishConfigure(this, cfg);
        }

        public CANSparkMaxController(int id, MotorKind kind, SparkMaxConfig cfg,
                                     IdleMode mode, double p, double i, double d) {
            super(CANPort.CAN_D0,id, MotorType.kBrushless);
            clearFaults();
            applySettings(cfg, kind, mode, 0);
            cfg.closedLoop
                    .p(p).i(i).d(d);
                    
            finishConfigure(this, cfg);
        }

        public CANSparkMaxController(int id, MotorKind kind, SparkMaxConfig cfg,
                                     IdleMode mode, double p, double i, double d,
                                     double maxVel, double maxAccel, double err, double voltage) {
            super(CANPort.CAN_D0,id, MotorType.kBrushless);
            clearFaults();
            applySettings(cfg, kind, mode, voltage);
            cfg.closedLoop
                    .p(p).i(i).d(d)
                    .maxMotion
                    .cruiseVelocity(maxVel)
                    .maxAcceleration(maxAccel)
                    .allowedProfileError(err);
            finishConfigure(this, cfg);
        }

        public CANSparkMaxController(int id, MotorKind kind, SparkMaxConfig cfg, IdleMode mode){
            super(CANPort.CAN_D0,id, MotorType.kBrushless);
            clearFaults();
            applySettings(cfg, kind, mode, 0);
            finishConfigure(this, cfg);
        }

        // USE THIS CONSTRUCTOR FOR ABSALUTE ENCODER
        public CANSparkMaxController(int id, MotorKind kind, SparkMaxConfig cfg, IdleMode mode, double p, double i, double d, double maxVel, double maxAccel, double err, boolean invertion) {
            super(CANPort.CAN_D0,id, MotorType.kBrushless);
            clearFaults();
            applySettings(cfg, kind, mode, 0);
            cfg.closedLoop
                    .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
                    .p(p).i(i).d(d)
                    .maxMotion
                    .cruiseVelocity(maxVel)
                    .maxAcceleration(maxAccel)
                    .allowedProfileError(err);

            cfg.absoluteEncoder
                    .setSparkMaxDataPortConfig()
                    .inverted(invertion);
            finishConfigure(this, cfg);
        }

    }
}
