package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.DriveController;
import org.firstinspires.ftc.teamcode.control.ShotController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/** Aduna toate sistemele robotului. update() se apeleaza o data pe bucla (TeleOp si Autonomie). */
public class Robot {
    public final PinpointLocalizerEx localizer;
    public final Follower follower;
    public final Intake intake;
    public final Transfer transfer;
    public final Flywheel flywheel;
    public final FlowerRamp ramp;
    public final Stopper stopper;
    public final ShotController shot;
    public final DriveController driver;

    private boolean assistRequested = false;
    private boolean gateOpenRequested = false;

    public Robot(HardwareMap hw, Telemetry telemetry) {
        for (LynxModule hub : hw.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        localizer = new PinpointLocalizerEx(hw, Constants.localizerConfig);
        follower  = new Follower(localizer,
                new Mecanum(hw, Constants.drivetrainConfig),
                new Foresight(Constants.foresightConfig));

        intake   = new Intake(hw);
        transfer = new Transfer(hw);
        flywheel = new Flywheel(hw);
        ramp     = new FlowerRamp(hw);
        stopper  = new Stopper(hw);
        shot     = new ShotController(localizer, flywheel, transfer, ramp);
        driver   = new DriveController(localizer, follower, telemetry);
    }

    /** Pozitia pe teren: INCH si GRADE (convertit aici in radiani pt Pedro). */
    public void setPose(double xIn, double yIn, double headingDeg) {
        follower.setPose(new Pose(xIn, yIn, Math.toRadians(headingDeg)));
    }

    public void setAssistRequested(boolean on)   { assistRequested = on; }
    public void setGateOpenRequested(boolean on) { gateOpenRequested = on; }

    public void update() {
        follower.update();                   // localizer + Pedro, PRIMUL
        shot.update();
        transfer.setAssist(assistRequested);
        stopper.setOpen(shot.isActive() || gateOpenRequested);
        stopper.update();
        transfer.update();
        flywheel.update();
        ramp.update();
    }
}