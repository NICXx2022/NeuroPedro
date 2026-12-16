package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.GENERAL_TUNING;
import static org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.SMOOTHING;
import static org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.SPEED;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.FieldConfig;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.Speed;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.Mode;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.Smoothing;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.GeneralTuning;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig;

import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.utility.MathUtil;

public class DriveController {
    Follower follower;
    PinpointLocalizerEx localizer;
    Telemetry telemetry;
    private Mode.MODE driveMode;    // implicit Field-Centric defined in config
    private Speed.LEVEL speedLevel;       // L1 toggle: true = 40% viteza
    private DrivePowers currentPowers;
    private double fieldZeroDeg; // by default, the starting position of the robot dictates field centric orientatiom
    public DriveController(PinpointLocalizerEx localizer, Follower follower, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.follower = follower;
        this.localizer = localizer;

        this.driveMode = DriveConfig.MODE.DEFAULT;
        if (isFieldCentric() && !localizer.isAvailable())
            switchDriveMode();

        this.speedLevel = SPEED.DEFAULT;

        this.currentPowers = new DrivePowers(0.0, 0.0, 0.0);

        this.fieldZeroDeg = DriveConfig.MODE.FIELD_CENTRIC_ZERO_DEG;
    }
    public boolean isFieldCentric() {
        return driveMode == DriveConfig.Mode.MODE.FIELD_CENTRIC && localizer.isAvailable();
    }
    public boolean isRobotCentric() {
        return !isFieldCentric();
    }
    public boolean isInSlowMode() {
        return this.speedLevel == Speed.LEVEL.SLOW_MODE;
    }
    public boolean isInNormalMode() {
        return this.speedLevel == Speed.LEVEL.NORMAL;
    }
    public boolean hasSmoothing() {
        return SMOOTHING.ACTIVE && localizer.isAvailable();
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
        double smoothing = MathUtil.clamp((SMOOTHING.TRESHOLD - Math.abs(minDist)) / SMOOTHING.TRESHOLD, 0.0, 1.0);
        double scale = 1.0 - (SMOOTHING.MAX_POWER * smoothing);

        telemetry.addData("final smoothing", smoothing);
        return new DrivePowers(pows.forward() * scale, pows.strafe() * scale, pows.turn() * scale);
    }

    public void switchDriveMode() {
        if (driveMode == Mode.MODE.FIELD_CENTRIC)
            driveMode = Mode.MODE.ROBOT_CENTRIC;
        else if (localizer.isAvailable())
            driveMode = Mode.MODE.FIELD_CENTRIC;
    }
    public void resetFieldCentricZeroHeading() {
        if (localizer.isAvailable())
            fieldZeroDeg = localizer.pose().heading();
    }
    public void switchSpeedLevel() {
        switch (this.speedLevel)
        {
            case NORMAL:
                this.speedLevel = Speed.LEVEL.SLOW_MODE;
                break;
            case SLOW_MODE:
                this.speedLevel = Speed.LEVEL.NORMAL;
                break;
            default:
                this.speedLevel = Speed.LEVEL.NORMAL;

        }
    }

    public void update(/* controller inputs */double inputForward, double inputStrafe, double inputTurn, Telemetry telemetry)
    {
        DrivePowers inputPowers = new DrivePowers(inputForward, inputStrafe, inputTurn);

        double powScale = SPEED.LEVELS.get(speedLevel).power();
        DrivePowers scaledPowers = new DrivePowers(
                inputPowers.forward() * powScale,
                inputPowers.strafe() * powScale,
                inputPowers.turn() * powScale
        );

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
        currentPowers = new DrivePowers(finalPowers.forward(), finalPowers.strafe() * GENERAL_TUNING.STRAFE_MULTIPLIER, finalPowers.turn());

        follower.manual(currentPowers);
    }
    public void addTelemetry()
    {
        telemetry.addData("Field smoothing", hasSmoothing() ? "ON" : "OFF");

        telemetry.addData("Drive (SHARE)", isFieldCentric() ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");

        telemetry.addData("CMD fwd strafe turn", "%.2f %.2f %.2f", currentPowers.forward(), currentPowers.strafe(), currentPowers.turn());
    }
}
