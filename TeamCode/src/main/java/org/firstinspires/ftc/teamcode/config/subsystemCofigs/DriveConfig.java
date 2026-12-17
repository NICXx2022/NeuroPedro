package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.HashMap;
import java.util.Map;
import com.acmerobotics.dashboard.config.Config;

@Config
public class DriveConfig {
    public static class Names {
        public String FRONT_LEFT_CONFIG_NAME = "frontLeft";
        public String FRONT_RIGHT_CONFIG_NAME = "frontRight";
        public String BACK_LEFT_CONFIG_NAME = "backLeft";
        public String BACK_RIGHT_CONFIG_NAME = "backRight";
    }

    public static class Directions {
        public DcMotorSimple.Direction FRONT_LEFT = DcMotorSimple.Direction.FORWARD;
        public DcMotorSimple.Direction FRONT_RIGHT = DcMotorSimple.Direction.REVERSE;
        public DcMotorSimple.Direction BACK_LEFT = DcMotorSimple.Direction.FORWARD;
        public DcMotorSimple.Direction BACK_RIGHT = DcMotorSimple.Direction.REVERSE;
    }

    public static class GeneralTuning {
        public double STRAFE_MULTIPLIER = 1.3;
    }

    public static class Smoothing {
        public double MAX_POWER = 0.5; // TODO: LOWER
        public boolean ACTIVE = false;
        public double TRESHOLD = 24.0; // INCHES
    }

    public static class Mode {
        public enum MODE {
            FIELD_CENTRIC,
            ROBOT_CENTRIC
        }

        public MODE DEFAULT = Mode.MODE.FIELD_CENTRIC;
        public double FIELD_CENTRIC_ZERO_DEG = 0.0;
    }

    public static class Speed {
        public enum LEVEL {
            NORMAL,
            SLOW_MODE
        }
        public static class SpeedLevel {
            private double power;
            private String name;

            private SpeedLevel(double power, String name) {
                this.power = power;
                this.name = name;
            }

            public double power() {
                return power;
            }

            public String name() {
                return name;
            }
        }
        public Map<LEVEL, SpeedLevel> LEVELS = new HashMap<>();
        public LEVEL DEFAULT = LEVEL.NORMAL;
    }
    public static Smoothing SMOOTHING = new Smoothing();
    public static Names NAMES = new Names();
    public static Directions DIRECTIONS = new Directions();
    public static GeneralTuning GENERAL_TUNING = new GeneralTuning();
    public static Mode MODE = new Mode();
    public static Speed SPEED = new Speed();

    static {
        SPEED.LEVELS.put(Speed.LEVEL.NORMAL, new Speed.SpeedLevel(1.0, "NORMAL_MODE"));
        SPEED.LEVELS.put(Speed.LEVEL.SLOW_MODE, new Speed.SpeedLevel(0.4, "SLOW_MODE"));
    }
}

