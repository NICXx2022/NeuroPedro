package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.AutoRunner;
import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.utility.ErrorReporter;

/**
 * Autonomie BIOBUZZ. Meniu in INIT:
 *   D-pad sus / jos   = scenariul
 *   D-pad st / dr     = ROSU / ALBASTRU
 *   L1 / R1           = timpul t pt scenariul 2 (-0.5 / +0.5 s)
 * Celule (pt ROSU): close = celula de jos (sus la start, are 3 nectar), far = celula de sus (sus dupa primul tip).
 */
@Autonomous(name = "Auto BIOBUZZ", group = "Auto")
public class AutoBiobuzz extends LinearOpMode {

    private enum Scenario {
        S1_SIMPLE("1  - JOS: trage jos, floare stanga, parcare (1 tip)", false),
        S2_WAIT  ("2  - SUS: asteapta t, trage sus, floare sus, trage sus, parcare", true),
        S3_BOTTOM("3A - JOS: trage, floare stanga, trage sus, floare sus, trage sus, parcare (2 tip-uri)", false),
        S3_TOP   ("3B - SUS: trage jos, floare sus, trage sus, floare stanga, trage sus, parcare (2 tip-uri)", true);

        final String label;
        final boolean startTop;
        Scenario(String label, boolean startTop) { this.label = label; this.startTop = startTop; }
    }

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, telemetry);
        ErrorReporter errors = new ErrorReporter(telemetry, gamepad1);

        Scenario[] all = Scenario.values();
        int sel = 0;
        boolean blue = false;
        double waitT = AutoConfig.DEFAULT_WAIT_SECONDS;
        boolean changed = true;
        Pose startPose = null;
        boolean poseApplied = false;

        while (opModeInInit()) {
            if (gamepad1.dpadUpWasPressed())    { sel = (sel + all.length - 1) % all.length; changed = true; }
            if (gamepad1.dpadDownWasPressed())  { sel = (sel + 1) % all.length;              changed = true; }
            if (gamepad1.dpadLeftWasPressed())  { blue = false; changed = true; }
            if (gamepad1.dpadRightWasPressed()) { blue = true;  changed = true; }
            if (gamepad1.leftBumperWasPressed())  waitT = Math.max(0.0,  waitT - 0.5);
            if (gamepad1.rightBumperWasPressed()) waitT = Math.min(20.0, waitT + 0.5);

            Scenario s = all[sel];
            if (changed) {
                startPose = new AutoRunner(robot, blue).pose(s.startTop ? AutoConfig.START_TOP : AutoConfig.START_BOTTOM);
                poseApplied = false;
                changed = false;
            }

            errors.run("Pinpoint", () -> robot.localizer.update());
            // pozitia de start se pune doar dupa ce Pinpoint-ul a terminat calibrarea (READY), altfel se pierde
            if (!poseApplied && robot.localizer.isAvailable()) {
                robot.localizer.setPose(startPose);
                poseApplied = true;
            }

            errors.showOnTelemetry();
            telemetry.addData("Scenariu (D-pad sus/jos)", s.label);
            telemetry.addData("Alianta (D-pad st/dr)", blue ? "ALBASTRU" : "ROSU");
            if (s == Scenario.S2_WAIT) telemetry.addData("Timp t (L1/R1)", "%.1f s", waitT);
            telemetry.addData("Start", s.startTop ? "SUS" : "JOS");
            telemetry.addData("Pozitie aplicata", poseApplied ? "DA" : "astept READY...");
            addPose(telemetry, robot);
            telemetry.addData("Tureta", "%.1f°  (trebuie ~0 la start)", robot.shotController.turretAngle());
            telemetry.update();
        }
        if (isStopRequested()) return;

        // daca s-a dat PLAY inainte ca Pinpoint-ul sa termine calibrarea
        ElapsedTime wait = new ElapsedTime();
        while (opModeIsActive() && !poseApplied && wait.seconds() < 1.0) {
            robot.localizer.update();
            if (robot.localizer.isAvailable()) {
                robot.localizer.setPose(startPose);
                poseApplied = true;
            }
        }

        AutoRunner auto = build(robot, all[sel], blue, waitT);
        auto.start();

        while (opModeIsActive()) {
            errors.run("Auto", auto::update);

            // telemetria se adauga INAINTE de robot.update(): Robot.update() o trimite (debug.update())
            errors.showOnTelemetry();
            if (!poseApplied) telemetry.addLine("!!! POZITIA DE START NU S-A APLICAT (Pinpoint nu era READY) !!!");
            auto.addTelemetry(telemetry);
            robot.shotController.addTelemetry(telemetry);
            addPose(telemetry, robot);

            errors.run("Robot", robot::update);
            if (robot.localizer.isAvailable()) PoseStorage.save(robot.localizer.pose());
        }
    }

    private static void addPose(Telemetry t, Robot robot) {
        Pose p = robot.localizer.pose();
        t.addData("Pinpoint", robot.localizer.status());
        t.addData("Pozitie", "X %.1f  Y %.1f  H %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    private static AutoRunner build(Robot robot, Scenario s, boolean blue, double waitT) {
        AutoRunner a = new AutoRunner(robot, blue);
        Vector2D close = FieldConfig.CLOSE_HIVE_POS;   // celula de jos: sus la START
        Vector2D far   = FieldConfig.FAR_HIVE_POS;     // celula de sus: sus dupa PRIMUL tip

        switch (s) {
            case S1_SIMPLE:
                a.driveTo(AutoConfig.SHOOT_BOTTOM).shoot(close)                                  // preload -> tip 1
                        .collect(AutoConfig.FLOWER_LEFT_APPROACH, AutoConfig.FLOWER_LEFT_COLLECT)
                        .park(AutoConfig.PARK);
                break;

            case S2_WAIT:
                // presupune ca partenerul a facut deja primul tip pana la t -> celula de sus e sus
                a.waitUntil(waitT)
                        .driveTo(AutoConfig.SHOOT_TOP).shoot(far)
                        .collect(AutoConfig.FLOWER_TOP_APPROACH, AutoConfig.FLOWER_TOP_COLLECT)
                        .driveTo(AutoConfig.SHOOT_TOP).shoot(far)
                        .park(AutoConfig.PARK);
                break;

            case S3_BOTTOM:
                a.driveTo(AutoConfig.SHOOT_BOTTOM).shoot(close)                                    // merge in fata, trage -> tip 1
                        .collect(AutoConfig.FLOWER_LEFT_APPROACH, AutoConfig.FLOWER_LEFT_COLLECT)    // ia din floarea stanga
                        .driveTo(AutoConfig.SHOOT_MID)                                             // back off din floare
                        .driveTo(AutoConfig.SHOOT_2).shoot(far)                                    // shot position 2, trage
                        .collect(AutoConfig.FLOWER_TOP_APPROACH, AutoConfig.FLOWER_TOP_COLLECT)      // ia din floarea de sus
                        .driveTo(AutoConfig.SHOOT_HIGH).shoot(far)                                 // iese din floare, trage -> tip 2
                        .park(AutoConfig.PARK);                                                    // parcheaza
                break;

            case S3_TOP:
                a.driveTo(AutoConfig.SHOOT_TOP).shoot(close)                                     // preload in celula de jos -> tip 1
                        .collect(AutoConfig.FLOWER_TOP_APPROACH, AutoConfig.FLOWER_TOP_COLLECT)
                        .driveTo(AutoConfig.SHOOT_HIGH).shoot(far)
                        .collect(AutoConfig.FLOWER_LEFT_APPROACH, AutoConfig.FLOWER_LEFT_COLLECT)
                        .driveTo(AutoConfig.SHOOT_LEFT).shoot(far)                               // -> tip 2
                        .park(AutoConfig.PARK);
                break;
        }
        return a;
    }
}