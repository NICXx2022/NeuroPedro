package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.DriveController;
import org.firstinspires.ftc.teamcode.control.IntakeController;
import org.firstinspires.ftc.teamcode.control.TurretOrientationController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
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
    public TurretOrientationController turret;

    // intake + gate + transfer + senzori: comandate DOAR prin intakeCtl (state machine-ul)
    public Intake intake;
    public Stopper stopper;   // gate-ul de dupa intake
    public Transfer transfer;
    public Storage storage;
    public IntakeController intakeCtl;

    // inca neconectate
    public Flywheel flywheel;
    public FlowerRamp ramp;

    private boolean assistRequested = false;
    private boolean gateOpenRequested = false;

    public Robot(HardwareMap hw, Telemetry telemetry) {
        for (LynxModule hub : hw.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        follower = Constants.create(hw);
        localizer = (PinpointLocalizerEx) follower.localizer;
        turret = new TurretOrientationController(hw, localizer);
        driver = new DriveController(localizer, follower, telemetry);

        intake    = new Intake(hw);
        stopper   = new Stopper(hw);
        transfer  = new Transfer(hw);
        storage   = new Storage(hw);
        intakeCtl = new IntakeController(intake, transfer, stopper, storage);

        // flywheel = new Flywheel(hw);   // flywheel-ul nu e conectat inca (atentie: "flywheel" e si numele rotii dreapta-fata!)
        // ramp     = new FlowerRamp(hw);
    }

    public void setAssistRequested(boolean on)   { assistRequested = on; }
    public void setGateOpenRequested(boolean on) { gateOpenRequested = on; }

    public void update() {
        follower.update();                          // Pinpoint + Pedro, PRIMUL
        if (storage != null)   storage.read();      // senzorii, inainte de state machine
        if (intakeCtl != null) intakeCtl.update();  // singurul care comanda intake-ul, gate-ul si transferul
        turret.update();
        if (flywheel != null) flywheel.update();
        if (ramp != null)     ramp.update();
    }
}