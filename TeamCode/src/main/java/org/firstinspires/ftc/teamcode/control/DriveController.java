package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.MAX_FIELD_SMOOTHING;
import static org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.SMOOTHING_TRESHOLD;
import static org.firstinspires.ftc.teamcode.utility.MathUtil.clamp;
import static org.firstinspires.ftc.teamcode.utility.MathUtil.min;
import static org.firstinspires.ftc.teamcode.utility.MathUtil.rotateVec;
import static java.lang.Math.cos;
import static java.lang.Math.sin;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Vector2D;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TransferConfig;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.utility.MathUtil;

import java.lang.reflect.Field;

public class DriveController {
    Follower follower;
    PinpointLocalizerEx localizer;
    Telemetry telemetry;
    private DriveConfig.DRIVE_MODE driveMode;    // implicit Field-Centric defined in config
    private DriveConfig.DriveSpeedLevel speedLevel;       // L1 toggle: true = 40% viteza
    private DrivePowers currentPowers;
    private boolean fieldSmoothing;
    private double fieldZeroDeg; // by default, the starting position of the robot dictates field centric orientatiom
    public DriveController(PinpointLocalizerEx localizer, Follower follower, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.follower = follower;
        this.localizer = localizer;

        this.driveMode = DriveConfig.DEFAULT_DRIVE_MODE;
        if (isFieldCentric() && !localizer.isAvailable())
            switchDriveMode();

        this.speedLevel = DriveConfig.DEFAULT_SPEED_LEVEL;

        this.currentPowers = new DrivePowers(0.0, 0.0, 0.0);

        this.fieldZeroDeg = DriveConfig.FIELD_CENTRIC_ZERO_DEG;

        this.fieldSmoothing = DriveConfig.USE_FIELD_SMOOTHING;
    }
    public boolean isFieldCentric() {
        return driveMode == DriveConfig.DRIVE_MODE.FIELD_CENTRIC;
    }
    public boolean isInSlowMode() {
        return this.speedLevel.level() == DriveConfig.DRIVE_SPEED_LEVEL.SLOW_MODE;
    }
    public boolean hasSmoothing() {
        return this.fieldSmoothing && localizer.isAvailable();
    }
    private DrivePowers smoothPowers(DrivePowers pows, Telemetry telemetry) {
        double distLeft = localizer.distFromEdge(FieldConfig.EDGES.LEFT);
        double distRight = localizer.distFromEdge(FieldConfig.EDGES.RIGHT);
        double distFront = localizer.distFromEdge(FieldConfig.EDGES.FRONT);
        double distBack = localizer.distFromEdge(FieldConfig.EDGES.BACK);

        telemetry.addData("leftDist", distLeft);
        telemetry.addData("rightDist", distRight);
        telemetry.addData("frontDist", distFront);
        telemetry.addData("backDist", distBack);

        double[] dists = {distLeft, distRight, distFront, distBack};
        double minDist = MathUtil.min(dists);
        telemetry.addData("minDist", minDist);
        double smoothing = MathUtil.clamp((SMOOTHING_TRESHOLD - Math.abs(minDist)) / SMOOTHING_TRESHOLD, 0.0, 1.0);
        double scale = 1.0 - (MAX_FIELD_SMOOTHING * smoothing);

        telemetry.addData("final smoothing", smoothing);
        return new DrivePowers(pows.forward() * scale, pows.strafe() * scale, pows.turn() * scale);
    }

    public void switchDriveMode() {
        if (driveMode == DriveConfig.DRIVE_MODE.FIELD_CENTRIC)
            driveMode = DriveConfig.DRIVE_MODE.ROBOT_CENTRIC;
        else if (localizer.isAvailable())
            driveMode = DriveConfig.DRIVE_MODE.FIELD_CENTRIC;
    }
    public void resetFieldCentricZeroHeading() {
        if (localizer.isAvailable())
            fieldZeroDeg = localizer.pose().heading();
    }
    public void switchSpeedLevel() {
        switch (this.speedLevel.level())
        {
            case NORMAL:
                this.speedLevel = DriveConfig.DRIVE_SPEED_LEVELS.get(DriveConfig.DRIVE_SPEED_LEVEL.SLOW_MODE);
                break;
            case SLOW_MODE:
                this.speedLevel = DriveConfig.DRIVE_SPEED_LEVELS.get(DriveConfig.DRIVE_SPEED_LEVEL.NORMAL);
                break;
            default:
                this.speedLevel = DriveConfig.DRIVE_SPEED_LEVELS.get(DriveConfig.DRIVE_SPEED_LEVEL.NORMAL);

        }
    }

    public void update(/* controller inputs */double inputForward, double inputStrafe, double inputTurn, Telemetry telemetry)
    {
        DrivePowers inputPowers = new DrivePowers(inputForward, inputStrafe, inputTurn);

        DrivePowers scaledPowers = new DrivePowers(
                inputPowers.forward() * speedLevel.power(),
                inputPowers.strafe() * speedLevel.power(),
                inputPowers.turn() * speedLevel.power()
        );
        // inainte = stick in sus
        // dreapta = stick in dreapta

        DrivePowers modePowers;
        if (isFieldCentric())
            modePowers = ManualDrive.fieldCentric(scaledPowers, localizer.pose().heading(), fieldZeroDeg);
        else
            modePowers = scaledPowers;

        DrivePowers finalPowers;
        if (hasSmoothing())
            finalPowers = smoothPowers(modePowers, telemetry);
        else
            finalPowers = modePowers;

        // finally, compensate for mechanum weaker strafe
        currentPowers = new DrivePowers(finalPowers.forward(), finalPowers.strafe() * DriveConfig.STRAFE_MULTIPLIER, finalPowers.turn());

        follower.manual(currentPowers);
    }
    public void addTelemetry()
    {
        telemetry.addData("Field smoothing", fieldSmoothing ? "ON" : "OFF");

        telemetry.addData("Drive (SHARE)", isFieldCentric() ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");

        telemetry.addData("Viteza (L1)", "%s (%.2f%%)", speedLevel.name(), speedLevel.power() * 100);

        telemetry.addData("CMD fwd strafe turn", "%.2f %.2f %.2f", currentPowers.forward(), currentPowers.strafe(), currentPowers.turn());
    }
}
