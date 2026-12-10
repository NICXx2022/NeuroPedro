package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.HashMap;
import java.util.Map;

public class DriveConfig {
    // valori verificate pe robot)
    public static final String FRONT_LEFT_CONFIG_NAME = "frontLeft";
    public static final String FRONT_RIGHT_CONFIG_NAME = "frontRight";
    public static final String BACK_LEFT_CONFIG_NAME   = "backLeft";
    public static final String BACK_RIGHT_CONFIG_NAME  = "backRight";
    public static final DcMotorSimple.Direction FRONT_LEFT_DIR  = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction FRONT_RIGHT_DIR   = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction BACK_LEFT_DIR = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction BACK_RIGHT_DIR = DcMotorSimple.Direction.REVERSE;
    public static final double  STRAFE_MULTIPLIER = 1.3;
    // Field-centric: ce unghi al terenului inseamna "stick stanga in sus"
    public static final double  FIELD_CENTRIC_ZERO_DEG = 0.0;
    // 0 => in fata = directia din fata de la initializare robot
    // 0 = spre dreapta (+X), 90 = spre sus (+Y), 180 = spre stupuri (-X), -90 = spre jos (-Y)
    public static double MAX_FIELD_SMOOTHING = 0.5; // TODO: LOWER
    public static boolean USE_FIELD_SMOOTHING = true;
    public static double SMOOTHING_TRESHOLD = 24.0; // INCHES
    public enum DRIVE_MODE {
        FIELD_CENTRIC,
        ROBOT_CENTRIC
    }
    public static final DRIVE_MODE DEFAULT_DRIVE_MODE = DRIVE_MODE.FIELD_CENTRIC;
    public enum DRIVE_SPEED_LEVEL {
        NORMAL,
        SLOW_MODE

    }
    public static class DriveSpeedLevel {
        protected final DRIVE_SPEED_LEVEL level;
        protected final double power;
        protected final String name;
        private DriveSpeedLevel(DRIVE_SPEED_LEVEL type, double power, String name) {
            this.level = type;
            this.power = power;
            this.name = name;
        }
        public DRIVE_SPEED_LEVEL level() {
            return level;
        }
        public double power() {
            return power;
        }
        public String name() {
            return name;
        }
    };
    public static final Map<DRIVE_SPEED_LEVEL, DriveSpeedLevel> DRIVE_SPEED_LEVELS = new HashMap<>();
    static {
        DRIVE_SPEED_LEVELS.put(DRIVE_SPEED_LEVEL.NORMAL,
                new DriveSpeedLevel(DRIVE_SPEED_LEVEL.NORMAL, 1.0, "NORMAL_MODE"));
        DRIVE_SPEED_LEVELS.put(DRIVE_SPEED_LEVEL.SLOW_MODE,
                new DriveSpeedLevel(DRIVE_SPEED_LEVEL.SLOW_MODE, 0.4, "SLOW_MODE"));
    }
    public static final DriveSpeedLevel DEFAULT_SPEED_LEVEL = DRIVE_SPEED_LEVELS.get(DRIVE_SPEED_LEVEL.NORMAL);
}
