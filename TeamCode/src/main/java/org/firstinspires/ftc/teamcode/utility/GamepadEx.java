package org.firstinspires.ftc.teamcode.utility;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.config.ControllerConfig;

/**
 * Wrapper around the FTC {@link Gamepad}.
 *
 * Edge detection uses the SDK's built-in xWasPressed() / xWasReleased() methods.
 * Those report "since the LAST CALL of that method", so call each one at most
 * once per loop per button, otherwise the second call returns false.
 */
public class GamepadEx {
    public final double triggerTreshold;
    private final Gamepad g;
    public enum CONTROLLER_BUTTON {
        CROSS,
        CIRCLE,
        SQUARE,
        TRIANGLE,
        LEFT_STICK_X,
        LEFT_STICK_Y,
        RIGHT_STICK_X,
        RIGHT_STICK_Y,
        LEFT_TRIGGER,
        RIGHT_TRIGGER,
        LEFT_BUMPER,
        RIGHT_BUMPER,
        DPAD_UP,
        DPAD_DOWN,
        DPAD_LEFT,
        DPAD_RIGHT,
        SHARE,
        OPTIONS,
        LEFT_STICK_BUTTON,
        RIGHT_STICK_BUTTON,
        PS,
        TOUCHPAD
    }
    public GamepadEx(Gamepad gamepad) {
        this.g = gamepad;
        this.triggerTreshold = ControllerConfig.TRIGGER_THRESHOLD;
        g.setTriggerThreshold((float) triggerTreshold);
    }

    /** Access to the raw gamepad, for anything not wrapped here. */
    public Gamepad getGamepad() {
        return g;
    }

    /** Forget any remembered presses/releases (e.g. at the start of TeleOp). */
    public void resetEdgeDetection() {
        g.resetEdgeDetection();
    }

    // ------------------------------------------------------------------
    // Enum access
    // ------------------------------------------------------------------

    /** Live state of a button (triggers count as pressed above TRIGGER_THRESHOLD). */
    public boolean isPressed(CONTROLLER_BUTTON button) {
        switch (button) {
            case CROSS:              return g.cross;
            case CIRCLE:             return g.circle;
            case SQUARE:             return g.square;
            case TRIANGLE:           return g.triangle;
            case LEFT_BUMPER:        return g.left_bumper;
            case RIGHT_BUMPER:       return g.right_bumper;
            case LEFT_STICK_BUTTON:  return g.left_stick_button;
            case RIGHT_STICK_BUTTON: return g.right_stick_button;
            case DPAD_UP:            return g.dpad_up;
            case DPAD_DOWN:          return g.dpad_down;
            case DPAD_LEFT:          return g.dpad_left;
            case DPAD_RIGHT:         return g.dpad_right;
            case LEFT_TRIGGER:       return g.left_trigger_pressed;
            case RIGHT_TRIGGER:      return g.right_trigger_pressed;
            case OPTIONS:            return g.options;
            case SHARE:              return g.share;
            case PS:                 return g.ps;
            case TOUCHPAD:           return g.touchpad;
            default:                 return false;
        }
    }

    /** Pressed since the last call for this button. */
    public boolean wasPressed(CONTROLLER_BUTTON button) {
        switch (button) {
            case CROSS:              return g.crossWasPressed();
            case CIRCLE:             return g.circleWasPressed();
            case SQUARE:             return g.squareWasPressed();
            case TRIANGLE:           return g.triangleWasPressed();
            case LEFT_BUMPER:        return g.leftBumperWasPressed();
            case RIGHT_BUMPER:       return g.rightBumperWasPressed();
            case LEFT_STICK_BUTTON:  return g.leftStickButtonWasPressed();
            case RIGHT_STICK_BUTTON: return g.rightStickButtonWasPressed();
            case DPAD_UP:            return g.dpadUpWasPressed();
            case DPAD_DOWN:          return g.dpadDownWasPressed();
            case DPAD_LEFT:          return g.dpadLeftWasPressed();
            case DPAD_RIGHT:         return g.dpadRightWasPressed();
            case LEFT_TRIGGER:       return g.leftTriggerWasPressed();
            case RIGHT_TRIGGER:      return g.rightTriggerWasPressed();
            case OPTIONS:            return g.optionsWasPressed();
            case SHARE:              return g.shareWasPressed();
            case PS:                 return g.psWasPressed();
            case TOUCHPAD:           return g.touchpadWasPressed();
            default:                 return false;
        }
    }

    /** Released since the last call for this button. */
    public boolean wasReleased(CONTROLLER_BUTTON button) {
        switch (button) {
            case CROSS:              return g.crossWasReleased();
            case CIRCLE:             return g.circleWasReleased();
            case SQUARE:             return g.squareWasReleased();
            case TRIANGLE:           return g.triangleWasReleased();
            case LEFT_BUMPER:        return g.leftBumperWasReleased();
            case RIGHT_BUMPER:       return g.rightBumperWasReleased();
            case LEFT_STICK_BUTTON:  return g.leftStickButtonWasReleased();
            case RIGHT_STICK_BUTTON: return g.rightStickButtonWasReleased();
            case DPAD_UP:            return g.dpadUpWasReleased();
            case DPAD_DOWN:          return g.dpadDownWasReleased();
            case DPAD_LEFT:          return g.dpadLeftWasReleased();
            case DPAD_RIGHT:         return g.dpadRightWasReleased();
            case LEFT_TRIGGER:       return g.leftTriggerWasReleased();
            case RIGHT_TRIGGER:      return g.rightTriggerWasReleased();
            case OPTIONS:            return g.optionsWasReleased();
            case SHARE:              return g.shareWasReleased();
            case PS:                 return g.psWasReleased();
            case TOUCHPAD:           return g.touchpadWasReleased();
            default:                 return false;
        }
    }

    public double getAnalogVal(CONTROLLER_BUTTON button)
    {
        switch (button) {
            case LEFT_TRIGGER: return g.left_trigger;
            case RIGHT_TRIGGER: return g.right_trigger;
            case LEFT_STICK_X: return g.left_stick_x;
            case RIGHT_STICK_X: return g.right_stick_x;
            case LEFT_STICK_Y: return g.left_stick_y;
            case RIGHT_STICK_Y: return g.right_stick_y;
            default: return isPressed(button) ? 1.0 : 0.0;
        }
    }
    // ------------------------------------------------------------------
    // Buttons (PlayStation names)
    // ------------------------------------------------------------------

    public boolean cross()               { return g.cross; }
    public boolean circle()              { return g.circle; }
    public boolean square()              { return g.square; }
    public boolean triangle()            { return g.triangle; }
    public boolean leftBumper()          { return g.left_bumper; }
    public boolean rightBumper()         { return g.right_bumper; }
    public boolean leftStickButton()     { return g.left_stick_button; }
    public boolean rightStickButton()    { return g.right_stick_button; }
    public boolean dpadUp()              { return g.dpad_up; }
    public boolean dpadDown()            { return g.dpad_down; }
    public boolean dpadLeft()            { return g.dpad_left; }
    public boolean dpadRight()           { return g.dpad_right; }
    public boolean options()             { return g.options; }
    public boolean share()               { return g.share; }
    public boolean ps()                  { return g.ps; }
    public boolean touchpad()            { return g.touchpad; }
    public boolean leftTriggerPressed()  { return g.left_trigger_pressed; }
    public boolean rightTriggerPressed() { return g.right_trigger_pressed; }

    // Xbox / Logitech aliases, same as the original Gamepad
    public boolean a()     { return g.a; }
    public boolean b()     { return g.b; }
    public boolean x()     { return g.x; }
    public boolean y()     { return g.y; }
    public boolean start() { return g.start; }
    public boolean back()  { return g.back; }
    public boolean guide() { return g.guide; }

    // ------------------------------------------------------------------
    // _WasPressed() (SDK built-in)
    // ------------------------------------------------------------------

    public boolean crossWasPressed()            { return g.crossWasPressed(); }
    public boolean circleWasPressed()           { return g.circleWasPressed(); }
    public boolean squareWasPressed()           { return g.squareWasPressed(); }
    public boolean triangleWasPressed()         { return g.triangleWasPressed(); }
    public boolean leftBumperWasPressed()       { return g.leftBumperWasPressed(); }
    public boolean rightBumperWasPressed()      { return g.rightBumperWasPressed(); }
    public boolean leftStickButtonWasPressed()  { return g.leftStickButtonWasPressed(); }
    public boolean rightStickButtonWasPressed() { return g.rightStickButtonWasPressed(); }
    public boolean dpadUpWasPressed()           { return g.dpadUpWasPressed(); }
    public boolean dpadDownWasPressed()         { return g.dpadDownWasPressed(); }
    public boolean dpadLeftWasPressed()         { return g.dpadLeftWasPressed(); }
    public boolean dpadRightWasPressed()        { return g.dpadRightWasPressed(); }
    public boolean leftTriggerWasPressed()      { return g.leftTriggerWasPressed(); }
    public boolean rightTriggerWasPressed()     { return g.rightTriggerWasPressed(); }
    public boolean optionsWasPressed()          { return g.optionsWasPressed(); }
    public boolean shareWasPressed()            { return g.shareWasPressed(); }
    public boolean psWasPressed()               { return g.psWasPressed(); }
    public boolean touchpadWasPressed()         { return g.touchpadWasPressed(); }

    // ------------------------------------------------------------------
    // Analog (sticks can't be "pressed", only read)
    // ------------------------------------------------------------------

    public float leftStickX()   { return g.left_stick_x; }
    public float leftStickY()   { return g.left_stick_y; }
    public float rightStickX()  { return g.right_stick_x; }
    public float rightStickY()  { return g.right_stick_y; }
    public float leftTrigger()  { return g.left_trigger; }
    public float rightTrigger() { return g.right_trigger; }

    // ------------------------------------------------------------------
    // Touchpad fingers (PS4/PS5)
    // ------------------------------------------------------------------

    public boolean touchpadFinger1() { return g.touchpad_finger_1; }
    public boolean touchpadFinger2() { return g.touchpad_finger_2; }
    public float touchpadFinger1X()  { return g.touchpad_finger_1_x; }
    public float touchpadFinger1Y()  { return g.touchpad_finger_1_y; }
    public float touchpadFinger2X()  { return g.touchpad_finger_2_x; }
    public float touchpadFinger2Y()  { return g.touchpad_finger_2_y; }

    // ------------------------------------------------------------------
    // Rumble & LED
    // ------------------------------------------------------------------

    public void rumble(int durationMs)                            { g.rumble(durationMs); }
    public void rumble(double left, double right, int durationMs) { g.rumble(left, right, durationMs); }
    public void rumbleBlips(int count)                            { g.rumbleBlips(count); }
    public void runRumbleEffect(Gamepad.RumbleEffect effect)      { g.runRumbleEffect(effect); }
    public void stopRumble()                                      { g.stopRumble(); }
    public boolean isRumbling()                                   { return g.isRumbling(); }

    public void setLedColor(double r, double gr, double b, int durationMs) { g.setLedColor(r, gr, b, durationMs); }
    public void runLedEffect(Gamepad.LedEffect effect)                     { g.runLedEffect(effect); }
}
