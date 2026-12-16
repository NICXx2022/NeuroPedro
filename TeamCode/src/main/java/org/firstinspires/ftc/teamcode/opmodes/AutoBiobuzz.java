package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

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
 */
@Autonomous(name = "Auto BIOBUZZ", group = "Auto")
public class AutoBiobuzz extends LinearOpMode {

    private enum Scenario {
        S1_SIMPLE("1  - JOS: trage, floare stanga, parcare", false),
        S2_WAIT  ("2  - SUS: asteapta t, trage, floare sus, trage, parcare", true),
        S3_BOTTOM("3A - JOS: trage, floare stanga, trage, floare sus, trage, parcare", false),
        S3_TOP   ("3B - SUS: trage, floare sus, trage, floare stanga, trage, parcare", true);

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

        while (opModeInInit()) {
            if (gamepad1.dpadUpWasPressed())    { sel = (sel + all.length - 1) % all.length; changed = true; }
            if (gamepad1.dpadDownWasPressed())  { sel = (sel + 1) % all.length;              changed = true; }
            if (gamepad1.dpadLeftWasPressed())  { blue = false; changed = true; }
            if (gamepad1.dpadRightWasPressed()) { blue = true;  changed = true; }
            if (gamepad1.leftBumperWasPressed())  waitT = Math.max(0.0,  waitT - 0.5);
            if (gamepad1.rightBumperWasPressed()) waitT = Math.min(20.0, waitT + 0.5);

            Scenario s = all[sel];
            if (changed) {
                AutoRunner tmp = new AutoRunner(robot, blue);
                robot.localizer.setStartPose(tmp.pose(s.startTop ? AutoConfig.START_TOP : AutoConfig.START_BOTTOM));
                changed = false;
            }

            errors.run("Pinpoint", () -> robot.localizer.update());
            robot.turret.readEncoder();

            errors.showOnTelemetry();
            telemetry.addData("Scenariu (D-pad sus/jos)", s.label);
            telemetry.addData("Alianta (D-pad st/dr)", blue ? "ALBASTRU" : "ROSU");
            if (s == Scenario.S2_WAIT) telemetry.addData("Timp t (L1/R1)", "%.1f s", waitT);
            telemetry.addData("Start", s.startTop ? "SUS" : "JOS");
            telemetry.addData("Pinpoint", robot.localizer.status());
            telemetry.addData("Pozitie aplicata", robot.localizer.startPoseApplied() ? "DA" : "astept READY...");
            robot.localizer.addTelemetry(telemetry);
            telemetry.addData("Tureta", "%.1f°  (trebuie ~0 la start)", robot.turret.angle());
            telemetry.update();
        }
        if (isStopRequested()) return;

        // daca s-a dat PLAY inainte ca Pinpoint-ul sa termine calibrarea
        ElapsedTime wait = new ElapsedTime();
        while (opModeIsActive() && !robot.localizer.startPoseApplied() && wait.seconds() < 1.0) {
            robot.localizer.update();
        }

        AutoRunner auto = build(robot, all[sel], blue, waitT);
        auto.start();

        while (opModeIsActive()) {
            errors.run("Robot", robot::update);
            errors.run("Auto", auto::update);
            if (robot.localizer.isAvailable()) PoseStorage.save(robot.localizer.pose());

            errors.showOnTelemetry();
            auto.addTelemetry(telemetry);
            robot.turret.addTelemetry(telemetry);
            robot.localizer.addTelemetry(telemetry);
            telemetry.update();
        }
    }

    private static AutoRunner build(Robot robot, Scenario s, boolean blue, double waitT) {
        AutoRunner a = new AutoRunner(robot, blue);
        Vector2D close = FieldConfig.CLOSE_HIVE_POS;
        Vector2D far   = FieldConfig.FAR_HIVE_POS;

        switch (s) {
            case S1_SIMPLE:
                a.driveTo(AutoConfig.SHOOT_BOTTOM).shoot(close)
                        .collect(AutoConfig.FLOWER_LEFT_APPROACH, AutoConfig.FLOWER_LEFT_COLLECT)
                        .park(AutoConfig.PARK);
                break;

            case S2_WAIT:
                a.waitUntil(waitT)
                        .driveTo(AutoConfig.SHOOT_TOP).shoot(far)
                        .collect(AutoConfig.FLOWER_TOP_APPROACH, AutoConfig.FLOWER_TOP_COLLECT)
                        .driveTo(AutoConfig.SHOOT_TOP).shoot(far)
                        .park(AutoConfig.PARK);
                break;

            case S3_BOTTOM:
                a.driveTo(AutoConfig.SHOOT_BOTTOM).shoot(close)
                        .collect(AutoConfig.FLOWER_LEFT_APPROACH, AutoConfig.FLOWER_LEFT_COLLECT)
                        .driveTo(AutoConfig.SHOOT_LEFT).shoot(close)
                        .collect(AutoConfig.FLOWER_TOP_APPROACH, AutoConfig.FLOWER_TOP_COLLECT)
                        .driveTo(AutoConfig.SHOOT_TOP).shoot(far)
                        .park(AutoConfig.PARK);
                break;

            case S3_TOP:
                a.driveTo(AutoConfig.SHOOT_TOP).shoot(far)
                        .collect(AutoConfig.FLOWER_TOP_APPROACH, AutoConfig.FLOWER_TOP_COLLECT)
                        .driveTo(AutoConfig.SHOOT_TOP).shoot(far)
                        .collect(AutoConfig.FLOWER_LEFT_APPROACH, AutoConfig.FLOWER_LEFT_COLLECT)
                        .driveTo(AutoConfig.SHOOT_LEFT).shoot(close)
                        .park(AutoConfig.PARK);
                break;
        }
        return a;
    }
}