package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.utility.GamepadEx;

import java.util.HashMap;
import java.util.Map;

public class ControllerConfig {
    public static final double TRIGGER_THRESHOLD = 0.1;
    public enum ACTION {
        INTAKE,
        EJECT,
        TRANSFER,
        SWITCH_FLOWER_RAMP,
        SWITCH_DRIVE_MODE,
        SWITCH_SPEED_MODE,
        SWITCH_SHOOTING_TARGET,
        RESET_FIELD_CENTRIC_ZERO_HEADING,
        SHOOT,
        DRIVE_FORWARD,
        DRIVE_STRAFE,
        DRIVE_TURN,
    }
    public static final Map<ACTION, GamepadEx.CONTROLLER_BUTTON> ACTION_BINDINGS = new HashMap<>();
    static {
        ACTION_BINDINGS.put(ACTION.DRIVE_FORWARD,
                            GamepadEx.CONTROLLER_BUTTON.LEFT_STICK_Y);
        ACTION_BINDINGS.put(ACTION.DRIVE_STRAFE,
                            GamepadEx.CONTROLLER_BUTTON.LEFT_STICK_X);
        ACTION_BINDINGS.put(ACTION.DRIVE_TURN,
                            GamepadEx.CONTROLLER_BUTTON.RIGHT_STICK_X);

        ACTION_BINDINGS.put(ACTION.INTAKE,
                            GamepadEx.CONTROLLER_BUTTON.LEFT_TRIGGER);
        ACTION_BINDINGS.put(ACTION.EJECT,
                            GamepadEx.CONTROLLER_BUTTON.CROSS);
        ACTION_BINDINGS.put(ACTION.TRANSFER,
                            GamepadEx.CONTROLLER_BUTTON.RIGHT_TRIGGER);
        ACTION_BINDINGS.put(ACTION.SWITCH_FLOWER_RAMP,
                            GamepadEx.CONTROLLER_BUTTON.TRIANGLE);
        ACTION_BINDINGS.put(ACTION.SWITCH_DRIVE_MODE,
                            GamepadEx.CONTROLLER_BUTTON.SHARE);
        ACTION_BINDINGS.put(ACTION.SWITCH_SPEED_MODE,
                            GamepadEx.CONTROLLER_BUTTON.LEFT_BUMPER);
        ACTION_BINDINGS.put(ACTION.SWITCH_SHOOTING_TARGET,
                            GamepadEx.CONTROLLER_BUTTON.CIRCLE);
        ACTION_BINDINGS.put(ACTION.RESET_FIELD_CENTRIC_ZERO_HEADING,
                            GamepadEx.CONTROLLER_BUTTON.OPTIONS);
        ACTION_BINDINGS.put(ACTION.SHOOT,
                            GamepadEx.CONTROLLER_BUTTON.RIGHT_BUMPER);
    }

}
