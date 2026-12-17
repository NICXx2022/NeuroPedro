package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.DriveController;
import org.firstinspires.ftc.teamcode.control.IntakeController;
import org.firstinspires.ftc.teamcode.control.ShotController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.subsystems.Storage;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/** Aduna toate sistemele robotului. update() se apeleaza o data pe bucla (TeleOp si Autonomie). */
public class Robot {
    public PinpointLocalizerEx localizer;
    public Follower follower;
    public DriveController driver;
    public ShotController shotController;
    public FlowerRamp ramp;
    public static MultipleTelemetry debug;

    // intake + gate + transfer + senzori: comandate DOAR prin intakeCtl (state machine-ul)
    public Intake intake;
    public Stopper stopper;    // gate-ul de dupa intake
    public Transfer transfer;
    public Storage storage;
    public IntakeController intakeCtl;

    private boolean assistRequested = false;   // transfer spre tureta cat e tinut R2
    private boolean gateOpenRequested = false; // gate deschis din TeleOp (patrat / cerc)

    public Robot(HardwareMap hw, Telemetry telemetry) {
        for (LynxModule hub : hw.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        debug = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hw);
        localizer = (PinpointLocalizerEx) follower.localizer;
        shotController = new ShotController(hw, localizer);

        ramp      = new FlowerRamp(hw);
        intake    = new Intake(hw);
        stopper   = new Stopper(hw);
        transfer  = new Transfer(hw);
        storage   = new Storage(hw);
        intakeCtl = new IntakeController(intake, transfer, stopper, storage);

        driver    = new DriveController(localizer, follower);
    }

    /** Apeleaza din TeleOp inainte de update(). true = transferul duce bilele spre tureta. */
    public void setAssistRequested(boolean on) { assistRequested = on; }

    /** Apeleaza din TeleOp inainte de update(). true = deschide gate-ul (stopper). */
    public void setGateOpenRequested(boolean on) { gateOpenRequested = on; }

    public void update() {
        follower.update();                          // Pinpoint + Pedro, PRIMUL
        if (storage != null)   storage.read();      // senzorii, inainte de state machine
        if (intakeCtl != null) intakeCtl.update();  // singurul care comanda intake-ul, gate-ul si transferul
        if (ramp != null)      ramp.update();       // rampa se misca lin doar daca e actualizata
        shotController.update();                    // tureta + flywheel
        debug.update();
    }
}