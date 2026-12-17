package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.GENERAL_TUNING;
import static org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.SMOOTHING;
import static org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.SPEED;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.R;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.FieldConfig;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.Speed;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.Mode;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.Smoothing;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.GeneralTuning;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig;

import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.utility.GeneralUtils;
import org.firstinspires.ftc.teamcode.utility.MathUtil;

public class DriveController {
    Follower follower;
    PinpointLocalizerEx localizer;
    private Mode.MODE driveMode;    // implicit Field-Centric defined in config
    private Speed.LEVEL speedLevel;       // L1 toggle: true = 40% viteza
    private DrivePowers currentPowers;
    private double fieldZeroDeg; // by default, the starting position of the robot dictates field centric orientatiom
    public DriveController(PinpointLocalizerEx localizer, Follower follower) {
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

    public void update(/* controller inputs */double inputForward, double inputStrafe, double inputTurn)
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

        DrivePowers finalPowers = modePowers;

        // finally, compensate for mechanum weaker strafe
        currentPowers = new DrivePowers(finalPowers.forward(), finalPowers.strafe() * GENERAL_TUNING.STRAFE_MULTIPLIER, finalPowers.turn());

        follower.manual(currentPowers);
    }
    public void addTelemetry()
    {
        Robot.debug.addLine(GeneralUtils.makeHeader("DRIVE"));

        Robot.debug.addData("Drive (SHARE)", isFieldCentric() ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        Robot.debug.addData("CMD fwd strafe turn", "%.2f %.2f %.2f", currentPowers.forward(), currentPowers.strafe(), currentPowers.turn());
    }
}
