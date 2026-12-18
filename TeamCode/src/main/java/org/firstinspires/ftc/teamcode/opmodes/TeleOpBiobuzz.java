package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.AutoRunner;
import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.ControllerConfig;
import org.firstinspires.ftc.teamcode.config.ControllerConfig.ACTION;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig;
import org.firstinspires.ftc.teamcode.utility.GamepadEx;

/**
 * TeleOp BIOBUZZ. Butoanele vin din ControllerConfig.ACTION_BINDINGS.
 *   Stick-uri        = drive (fata / strafe / rotire)
 *   L2 tinut         = intake (se opreste singur la 4; gate-ul de la intake se inchide)
 *   R2 tinut         = transfer spre tureta (trage, daca gate-ul turetei e deschis)
 *   X tinut          = scoate tot (intake + transfer invers)
 *   Patrat           = tinteste cosul de JOS si deschide gate-ul turetei (din nou = opreste, gate inchis)
 *   Cerc             = tinteste cosul de SUS si deschide gate-ul turetei (din nou = opreste, gate inchis)
 *   Triunghi         = rampa de la floare: coboara / ridica
 *   L1               = viteza normala / 40%
 *   SHARE            = field-centric / robot-centric
 *   OPTIONS          = directia in care e intors robotul acum devine "inainte"
 *   INIT: D-pad st / dr = ROSU / ALBASTRU
 */
@TeleOp(name = "TeleOp BIOBUZZ", group = "TeleOp")
public class TeleOpBiobuzz extends LinearOpMode {
    private enum Target { NONE, LOW, HIGH }

    private Robot robot;
    private GamepadEx pad;

    private boolean pressed(ACTION a)    { return pad.isPressed(ControllerConfig.ACTION_BINDINGS.get(a)); }
    private boolean wasPressed(ACTION a) { return pad.wasPressed(ControllerConfig.ACTION_BINDINGS.get(a)); }
    private double analog(ACTION a)      { return pad.getAnalogVal(ControllerConfig.ACTION_BINDINGS.get(a)); }

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, telemetry);
        pad = new GamepadEx(gamepad1);

        boolean blue = false;
        Pose fromAuto = PoseStorage.take();   // pozitia de la finalul autonomiei (null daca n-a rulat)
        Pose startPose = null;
        boolean poseApplied = false;
        boolean changed = true;

        // ================================================================ INIT
        while (opModeInInit()) {
            if (gamepad1.dpadLeftWasPressed())  { blue = false; changed = true; }
            if (gamepad1.dpadRightWasPressed()) { blue = true;  changed = true; }
            if (changed) {
                if (fromAuto != null) {
                    startPose = fromAuto;
                } else {
                    startPose = new AutoRunner(robot, blue).pose(AutoConfig.START_BOTTOM);
                    poseApplied = false;
                }
                changed = false;
            }

            robot.localizer.update();
            // pozitia se pune doar dupa ce Pinpoint-ul e READY, altfel se pierde
            if (!poseApplied && robot.localizer.isAvailable()) {
                robot.localizer.setPose(startPose);
                poseApplied = true;
            }

            telemetry.addData("Alianta (D-pad st/dr)", blue ? "ALBASTRU" : "ROSU");
            telemetry.addData("Pozitie de start", fromAuto != null ? "de la AUTONOMIE"
                    : "presupusa: START_BOTTOM (pune robotul acolo!)");
            telemetry.addData("Pinpoint", robot.localizer.status());
            telemetry.addData("Pozitie aplicata", poseApplied ? "DA" : "astept READY...");
            telemetry.addData("Tureta", "%.1f°", robot.shotController.turretAngle());
            telemetry.update();
        }
        if (isStopRequested()) return;

        // daca s-a dat PLAY inainte ca Pinpoint-ul sa fie gata
        ElapsedTime wait = new ElapsedTime();
        while (opModeIsActive() && !poseApplied && wait.seconds() < 1.0) {
            robot.localizer.update();
            if (robot.localizer.isAvailable()) {
                robot.localizer.setPose(startPose);
                poseApplied = true;
            }
        }

        // DriveController trece pe robot-centric daca Pinpoint-ul nu era gata cand s-a construit: il readucem
        if (DriveConfig.MODE.DEFAULT == DriveConfig.Mode.MODE.FIELD_CENTRIC
                && robot.localizer.isAvailable() && robot.driver.isRobotCentric()) {
            robot.driver.switchDriveMode();
        }

        robot.intakeCtl.setAlliance(blue);
        // cele doua celule ale hive-ului nostru; "jos" / "sus" dupa Y pe teren (merge la ambele aliante)
        AutoRunner mirror = new AutoRunner(robot, blue);
        Vector2D a = mirror.hive(FieldConfig.CLOSE_HIVE_POS);
        Vector2D b = mirror.hive(FieldConfig.FAR_HIVE_POS);
        Vector2D lowHive  = a.y() <= b.y() ? a : b;   // patrat
        Vector2D highHive = a.y() <= b.y() ? b : a;   // cerc

        Target target = Target.NONE;
        robot.shooterGate.close();
        pad.resetEdgeDetection();
        boolean wasFull = false;
        ElapsedTime loop = new ElapsedTime();

        // ================================================================ MECI
        while (opModeIsActive()) {
            double ms = loop.milliseconds();
            loop.reset();

            // ---------------- drive
            if (wasPressed(ACTION.SWITCH_DRIVE_MODE)) {
                robot.driver.switchDriveMode();
                gamepad1.rumbleBlips(robot.driver.isFieldCentric() ? 2 : 1);
            }
            if (wasPressed(ACTION.RESET_FIELD_CENTRIC_ZERO_HEADING)) {
                robot.driver.resetFieldCentricZeroHeading();
                gamepad1.rumbleBlips(1);
            }
            if (wasPressed(ACTION.SWITCH_SPEED_MODE)) {
                robot.driver.switchSpeedLevel();
                gamepad1.rumbleBlips(robot.driver.isInSlowMode() ? 1 : 2);
            }
            // conventia Pedro: inainte +, strafe + = stanga, rotire + = trigonometric
            robot.driver.update(-analog(ACTION.DRIVE_FORWARD), -analog(ACTION.DRIVE_STRAFE), -analog(ACTION.DRIVE_TURN));

            // ---------------- tinta: patrat = jos, cerc = sus, aceeasi tasta din nou = opreste
            Target before = target;
            if (wasPressed(ACTION.TARGET_LOW_HIVE))  target = (target == Target.LOW)  ? Target.NONE : Target.LOW;
            if (wasPressed(ACTION.TARGET_HIGH_HIVE)) target = (target == Target.HIGH) ? Target.NONE : Target.HIGH;
            if (target != before) {
                if (target == Target.LOW)  { robot.shotController.setTarget(lowHive);  gamepad1.rumbleBlips(1); }
                if (target == Target.HIGH) { robot.shotController.setTarget(highHive); gamepad1.rumbleBlips(2); }
                if (target == Target.NONE) gamepad1.rumble(150);
            }
            // gate-ul turetei: deschis DOAR cat se tinteste un cos
            robot.shooterGate.set(target != Target.NONE);

            // ---------------- rampa de la floare
            if (wasPressed(ACTION.SWITCH_FLOWER_RAMP) && robot.ramp != null) robot.ramp.toggle();

            // ---------------- intake (L2) / transfer (R2) / scoate tot (X): prin state machine
            boolean eject = pressed(ACTION.EJECT);
            robot.intakeCtl.requestEject(eject);
            robot.intakeCtl.requestIntake(pressed(ACTION.INTAKE) && !eject);
            robot.intakeCtl.setFeeding(pressed(ACTION.TRANSFER) && !eject);

            // vibreaza cand s-a umplut (4/4)
            boolean full = robot.intakeCtl.isFull();
            if (full && !wasFull) gamepad1.rumbleBlips(3);
            wasFull = full;

            // ---------------- telemetrie (se trimite in robot.update(), prin Robot.debug)
            telemetry.addData("Alianta", blue ? "ALBASTRU" : "ROSU");
            telemetry.addData("Tinta (patrat/cerc)", target == Target.NONE ? "niciuna - gate tureta INCHIS"
                    : target == Target.LOW ? "cos JOS - gate tureta deschis" : "cos SUS - gate tureta deschis");
            telemetry.addData("Drive (SHARE)", robot.driver.isFieldCentric() ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
            telemetry.addData("Viteza (L1)", robot.driver.isInSlowMode() ? "SLOW 40%" : "NORMAL");
            robot.intakeCtl.addTelemetry(telemetry);
            robot.shotController.addTelemetry(telemetry);
            Pose p = robot.localizer.pose();
            telemetry.addData("Pozitie", "X %.1f  Y %.1f  H %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Bucla", "%.0f ms", ms);

            robot.update();   // senzori, state machine, tureta, flywheel, Pedro + trimite telemetria
        }
    }
}