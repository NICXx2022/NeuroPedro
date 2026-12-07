package org.firstinspires.ftc.teamcode.control;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;

public class DriveController {
    Follower follower;
    PinpointLocalizerEx localizer;
    Telemetry telemetry;
    private DriveConfig.DRIVE_MODE driveMode;    // implicit Field-Centric defined in config
    private DriveConfig.DriveSpeedLevel speedLevel;       // L1 toggle: true = 40% viteza
    private DrivePowers currentPowers;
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
    }
    public boolean isFieldCentric() {
        return driveMode == DriveConfig.DRIVE_MODE.FIELD_CENTRIC;
    }
    public boolean isInSlowMode() {
        return this.speedLevel.level() == DriveConfig.DRIVE_SPEED_LEVEL.SLOW_MODE;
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

    public void update(/* controller inputs */double inputForward, double inputStrafe, double inputTurn)
    {
        DrivePowers inputPowers = new DrivePowers(inputForward, inputStrafe, inputTurn);

        DrivePowers scaledPowers = new DrivePowers(
                inputPowers.forward() * speedLevel.power(),
                inputPowers.strafe() * speedLevel.power(),
                inputPowers.turn() * speedLevel.power()
        );
        // inainte = stick in sus
        // dreapta = stick in dreapta

        if (isFieldCentric())
            currentPowers = ManualDrive.fieldCentric(scaledPowers, localizer.pose().heading(), fieldZeroDeg);
        else
            currentPowers = scaledPowers;

        // finally, compensate for mechanum weaker strafe
        currentPowers = new DrivePowers(currentPowers.forward(), currentPowers.strafe() * DriveConfig.STRAFE_MULTIPLIER, currentPowers.turn());

        follower.manual(currentPowers);
    }
    public void addTelemetry()
    {
        telemetry.addData("Drive (SHARE)", isFieldCentric() ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");

        telemetry.addData("Viteza (L1)", "%s (%.2f%%)", speedLevel.name(), speedLevel.power() * 100);

        telemetry.addData("CMD fwd strafe turn", "%.2f %.2f %.2f", currentPowers.forward(), currentPowers.strafe(), currentPowers.turn());
    }
}
