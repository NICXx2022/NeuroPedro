package org.firstinspires.ftc.teamcode.control;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;

/**
 * Intrari in conventia stick-urilor: forward + = inainte, right + = dreapta, turnCw + = sens orar.
 * Pedro (DrivePowers) vrea strafe + = STANGA si turn + = TRIGONOMETRIC - conversia se face doar aici.
 */
public class DriveController {
    private final Follower follower;
    private final PinpointLocalizerEx localizer;
    private final Telemetry telemetry;

    private DriveConfig.DRIVE_MODE driveMode = DriveConfig.DEFAULT_DRIVE_MODE;
    private DriveConfig.DriveSpeedLevel speedLevel = DriveConfig.DEFAULT_SPEED_LEVEL;
    private DrivePowers currentPowers = new DrivePowers(0.0, 0.0, 0.0);
    private double fieldZeroRad = Math.toRadians(DriveConfig.FIELD_CENTRIC_ZERO_DEG);
    private boolean fieldCentricActive = false;

    public DriveController(PinpointLocalizerEx localizer, Follower follower, Telemetry telemetry) {
        this.localizer = localizer;
        this.follower = follower;
        this.telemetry = telemetry;
    }

    public boolean isFieldCentric() { return driveMode == DriveConfig.DRIVE_MODE.FIELD_CENTRIC; }
    public boolean isInSlowMode()   { return speedLevel.level() == DriveConfig.DRIVE_SPEED_LEVEL.SLOW_MODE; }

    public void switchDriveMode() {
        driveMode = isFieldCentric() ? DriveConfig.DRIVE_MODE.ROBOT_CENTRIC : DriveConfig.DRIVE_MODE.FIELD_CENTRIC;
    }

    public void resetFieldCentricZeroHeading() {
        if (localizer.isAvailable()) fieldZeroRad = localizer.headingRad();
    }

    public void switchSpeedLevel() {
        speedLevel = DriveConfig.DRIVE_SPEED_LEVELS.get(isInSlowMode()
                ? DriveConfig.DRIVE_SPEED_LEVEL.NORMAL
                : DriveConfig.DRIVE_SPEED_LEVEL.SLOW_MODE);
    }

    /** TeleOp normal: totul scalat cu Slow Mode. */
    public void update(double forward, double right, double turnCw) {
        double s = speedLevel.power();
        drive(forward * s, right * s, turnCw * s, isFieldCentric());
    }

    /** TeleOp cu auto-aim: doar translatia e scalata. */
    public void updateWithAim(double forward, double right, double aimTurnCw) {
        double s = speedLevel.power();
        drive(forward * s, right * s, aimTurnCw, isFieldCentric());
    }

    /** Autonomie: robot-centric, fara Slow Mode. */
    public void driveRobotCentric(double forward, double right, double turnCw) {
        drive(forward, right, turnCw, false);
    }

    public void stop() { driveRobotCentric(0.0, 0.0, 0.0); }

    private void drive(double forward, double right, double turnCw, boolean wantFieldCentric) {
        double x = forward;   // Pedro: + = inainte
        double y = -right;    // Pedro: + = stanga

        fieldCentricActive = wantFieldCentric && localizer.isAvailable();
        if (fieldCentricActive) {
            double a = fieldZeroRad - localizer.headingRad();
            double cos = Math.cos(a), sin = Math.sin(a);
            double rx = x * cos - y * sin;
            double ry = x * sin + y * cos;
            x = rx;
            y = ry;
        }

        currentPowers = new DrivePowers(x, y * DriveConfig.STRAFE_MULTIPLIER, -turnCw);
        follower.manual(currentPowers);
    }

    public void addTelemetry() {
        String mode;
        if (!isFieldCentric())       mode = "ROBOT-CENTRIC";
        else if (fieldCentricActive) mode = "FIELD-CENTRIC";
        else                         mode = "FIELD-CENTRIC (fara Pinpoint -> robot-centric)";
        telemetry.addData("Drive (SHARE)", mode);
        telemetry.addData("Viteza (L1)", "%s (%.0f%%)", speedLevel.name(), speedLevel.power() * 100);
        telemetry.addData("CMD fwd strafe turn", "%.2f %.2f %.2f",
                currentPowers.forward(), currentPowers.strafe(), currentPowers.turn());
    }
}