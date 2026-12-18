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
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig;
import org.firstinspires.ftc.teamcode.utility.GamepadEx;

/**
 * TeleOp BIOBUZZ. Butoanele vin din ControllerConfig.ACTION_BINDINGS.
 *   INIT: D-pad st / dr = ROSU / ALBASTRU,  D-pad sus / jos = de unde porneste robotul
 *   Stick-uri        = drive (fata / strafe / rotire)
 *   L2 tinut         = intake (se opreste singur la 4; gate-ul de la intake se inchide)
 *   R2 tinut         = TRAGE: asteapta flywheel-ul la viteza -> deschide gate-ul turetei -> porneste transferul.
 *                      Lasi R2 = transfer oprit + gate inchis.
 *   X tinut          = scoate tot (intake + transfer invers)
 *   Patrat           = tureta urmareste cosul de JOS
 *   Cerc             = tureta urmareste cosul de SUS   (tracking-ul e mereu pornit)
 *   Triunghi         = rampa de la floare: coboara / ridica
 *   L1               = viteza normala / 40%
 *   SHARE            = field-centric / robot-centric
 *   OPTIONS          = directia in care e intors robotul acum devine "inainte"
 */
@TeleOp(name = "TeleOp BIOBUZZ", group = "TeleOp")
public class TeleOpBiobuzz extends LinearOpMode {
    private static final double SPINUP_TIMEOUT_SECONDS = 1.5;   // R2: daca flywheel-ul nu e la viteza dupa atat, trage oricum
    private static final double GATE_OPEN_SECONDS      = 0.15;  // R2: cat asteapta sa se deschida gate-ul inainte de transfer

    private enum Target { LOW, HIGH }
    private enum Shot { IDLE, SPINUP, OPENING, FIRING }
    private enum Start { AUTO, BOTTOM, TOP, CORNER }

    private Robot robot;
    private GamepadEx pad;

    private boolean pressed(ACTION a)    { return pad.isPressed(ControllerConfig.ACTION_BINDINGS.get(a)); }
    private boolean wasPressed(ACTION a) { return pad.wasPressed(ControllerConfig.ACTION_BINDINGS.get(a)); }
    private double analog(ACTION a)      { return pad.getAnalogVal(ControllerConfig.ACTION_BINDINGS.get(a)); }

    /** Pozitia de start aleasa (coordonatele sunt pt ROSU si se oglindesc pt ALBASTRU). */
    private Pose startPoseFor(Start s, boolean blue, Pose fromAuto) {
        AutoRunner m = new AutoRunner(robot, blue);
        switch (s) {
            case AUTO:   return fromAuto;
            case TOP:    return m.pose(AutoConfig.START_TOP);
            case CORNER: return m.pose(new double[] { RobotConfig.ROBOT_LEN / 2.0, RobotConfig.ROBOT_WIDTH / 2.0, 0.0 });
            default:     return m.pose(AutoConfig.START_BOTTOM);
        }
    }

    private static String startLabel(Start s) {
        switch (s) {
            case AUTO:   return "de la AUTONOMIE";
            case TOP:    return "SUS (START_TOP)";
            case CORNER: return "COLT (intake spre peretele din fata)";
            default:     return "JOS (START_BOTTOM)";
        }
    }

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, telemetry);
        pad = new GamepadEx(gamepad1);

        boolean blue = false;
        Pose fromAuto = PoseStorage.take();          // pozitia de la finalul autonomiei (null daca n-a rulat)
        Start[] starts = Start.values();
        int minSel = fromAuto != null ? 0 : 1;        // AUTO apare doar daca a rulat autonomia
        int startSel = minSel;
        Pose startPose = null;
        boolean poseApplied = false;
        boolean changed = true;

        // ================================================================ INIT
        while (opModeInInit()) {
            if (gamepad1.dpadLeftWasPressed())  { blue = false; changed = true; }
            if (gamepad1.dpadRightWasPressed()) { blue = true;  changed = true; }
            if (gamepad1.dpadUpWasPressed())    { startSel = startSel <= minSel ? starts.length - 1 : startSel - 1; changed = true; }
            if (gamepad1.dpadDownWasPressed())  { startSel = startSel >= starts.length - 1 ? minSel : startSel + 1; changed = true; }
            if (changed) {
                startPose = startPoseFor(starts[startSel], blue, fromAuto);
                poseApplied = false;
                changed = false;
            }

            robot.localizer.update();
            // pozitia se pune doar dupa ce Pinpoint-ul e READY, altfel se pierde
            if (!poseApplied && robot.localizer.isAvailable()) {
                robot.localizer.setPose(startPose);
                poseApplied = true;
            }

            telemetry.addData("Alianta (D-pad st/dr)", blue ? "ALBASTRU" : "ROSU");
            telemetry.addData("Start (D-pad sus/jos)", startLabel(starts[startSel]));
            telemetry.addData("Pune robotul la", "X %.1f  Y %.1f  H %.0f°",
                    startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
            telemetry.addData("Pinpoint", robot.localizer.status());
            telemetry.addData("Pozitie aplicata", poseApplied ? "DA" : "astept READY... (nu misca robotul)");
            telemetry.addData("Tureta", "%.1f°  (trebuie ~0)", robot.shotController.turretAngle());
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
        Vector2D a = mirror.hive(FieldConfig.CLOSE_HIVE_POS);   // celula care e sus la START
        Vector2D b = mirror.hive(FieldConfig.FAR_HIVE_POS);
        Vector2D lowHive  = a.y() <= b.y() ? a : b;   // patrat
        Vector2D highHive = a.y() <= b.y() ? b : a;   // cerc

        // tracking constant: la start, celula care e sus la inceputul meciului
        Target target = (a == lowHive) ? Target.LOW : Target.HIGH;
        robot.shotController.setTarget(target == Target.LOW ? lowHive : highHive);

        Shot shot = Shot.IDLE;
        boolean forced = false;
        ElapsedTime shotTimer = new ElapsedTime();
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

            // ---------------- tinta (tracking mereu pornit): patrat = jos, cerc = sus
            if (wasPressed(ACTION.TARGET_LOW_HIVE) && target != Target.LOW) {
                target = Target.LOW;
                robot.shotController.setTarget(lowHive);
                gamepad1.rumbleBlips(1);
            }
            if (wasPressed(ACTION.TARGET_HIGH_HIVE) && target != Target.HIGH) {
                target = Target.HIGH;
                robot.shotController.setTarget(highHive);
                gamepad1.rumbleBlips(2);
            }

            // ---------------- rampa de la floare
            if (wasPressed(ACTION.SWITCH_FLOWER_RAMP) && robot.ramp != null) robot.ramp.toggle();

            // ---------------- tragere (R2 tinut): flywheel la viteza -> gate deschis -> transfer
            boolean eject = pressed(ACTION.EJECT);
            boolean r2 = pressed(ACTION.TRANSFER) && !eject;
            if (!r2) {
                shot = Shot.IDLE;
            } else if (shot == Shot.IDLE) {
                shot = Shot.SPINUP;
                shotTimer.reset();
            }
            switch (shot) {
                case SPINUP: {
                    boolean ready = robot.shotController.flywheelReady();
                    if (ready || shotTimer.seconds() > SPINUP_TIMEOUT_SECONDS) {
                        forced = !ready;
                        shot = Shot.OPENING;
                        shotTimer.reset();
                    }
                    break;
                }
                case OPENING:
                    if (shotTimer.seconds() >= GATE_OPEN_SECONDS) shot = Shot.FIRING;
                    break;
                default:
                    break;
            }
            robot.shooterGate.set(shot == Shot.OPENING || shot == Shot.FIRING);

            // ---------------- intake (L2) / transfer (prin R2) / scoate tot (X): prin state machine
            robot.intakeCtl.requestEject(eject);
            robot.intakeCtl.requestIntake(pressed(ACTION.INTAKE) && !eject);
            robot.intakeCtl.setFeeding(shot == Shot.FIRING);

            // vibreaza cand s-a umplut (4/4)
            boolean full = robot.intakeCtl.isFull();
            if (full && !wasFull) gamepad1.rumbleBlips(3);
            wasFull = full;

            // ---------------- telemetrie (se trimite in robot.update(), prin Robot.debug)
            telemetry.addData("Alianta", blue ? "ALBASTRU" : "ROSU");
            telemetry.addData("Tinta (patrat/cerc)", target == Target.LOW ? "cos JOS" : "cos SUS");
            telemetry.addData("Tragere (R2)", shot == Shot.IDLE ? "-"
                    : shot == Shot.SPINUP ? "astept flywheel-ul..."
                    : shot == Shot.OPENING ? "deschid gate-ul..."
                    : (forced ? "TRAGE (FORTAT: flywheel-ul nu era la viteza)" : "TRAGE"));
            telemetry.addData("Gate tureta", robot.shooterGate.isOpen() ? "DESCHIS" : "inchis");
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