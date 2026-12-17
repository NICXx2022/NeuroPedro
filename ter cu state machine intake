package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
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
    public PinpointLocalizerEx localizer;
    public Follower follower;
    public Intake intake;
    public Transfer transfer;
    public FlowerRamp ramp;
    public Stopper stopper;
    public DriveController driver;
    public ShotController shotController;
    public static MultipleTelemetry debug;
    private boolean assistRequested = false;   // transfer spre tureta cat e tinut R2
    private boolean gateOpenRequested = false; // gate deschis din TeleOp (patrat / cerc)

    public Robot(HardwareMap hw, Telemetry telemetry) {
        debug = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hw);
        localizer = (PinpointLocalizerEx) follower.localizer;
        shotController = new ShotController(hw, localizer);

        intake     = new Intake(hw);
        transfer   = new Transfer(hw);
        ramp       = new FlowerRamp(hw);
        stopper    = new Stopper(hw);

        driver     = new DriveController(localizer, follower);
    }

    /** Apeleaza din TeleOp inainte de update(). true = transferul duce bilele spre tureta. */
    public void setAssistRequested(boolean on) { assistRequested = on; }

    /** Apeleaza din TeleOp inainte de update(). true = deschide gate-ul (stopper). */
    public void setGateOpenRequested(boolean on) { gateOpenRequested = on; }

    public void update() {
        follower.update();
        debug.update();
        //shotController.update();
    }
}