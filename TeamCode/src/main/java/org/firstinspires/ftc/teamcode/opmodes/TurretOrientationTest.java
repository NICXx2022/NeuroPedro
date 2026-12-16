package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.FieldConfig;

/**
 * Test tureta pe cosurile ALBASTRE.
 * Start: robotul lipit de coltul stanga-jos, cu fata spre peretele din dreapta; tureta la 0 cand pui bateria.
 *
 *   Stick-uri       = drive (SHARE = field/robot-centric, OPTIONS = reset "inainte")
 *   PATRAT / CERC   = urmareste cosul albastru de jos / de sus
 *   D-pad st / dr   = manual +45 / -45 grade      TRIUNGHI = manual 0
 *   L1 / R1         = X-ul cosului curent -2 / +2 in
 *   D-pad sus / jos = Y-ul cosului curent +2 / -2 in
 *   R2 tinut        = simuleaza tragerea (fara unwind)
 *   X               = zero encoder (DOAR cu tureta fizic la 0!)
 */
@TeleOp(name = "turret orientation test")
public class TurretOrientationTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, telemetry);
        Gamepad g = gamepad1;

        double[][] hives = {
                { FieldConfig.BLUE_LOW_HIVE_POS.x(),  FieldConfig.BLUE_LOW_HIVE_POS.y() },    // PATRAT = jos
                { FieldConfig.BLUE_HIGH_HIVE_POS.x(), FieldConfig.BLUE_HIGH_HIVE_POS.y() },   // CERC   = sus
        };
        int hive = 0;
        boolean tracking = false;
        double manualDeg = 0.0;

        while (opModeInInit()) {
            robot.localizer.update();
            robot.turret.readEncoder();
            robot.localizer.addTelemetry(telemetry);
            telemetry.addData("Start asteptat", "X %.1f  Y %.1f  H 0°  (colt stanga-jos, fata spre dreapta)",
                    FieldConfig.START_POSE.getX(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH),
                    FieldConfig.START_POSE.getY(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH));
            telemetry.addData("Tureta", "ticks %d   unghi %.1f°  (trebuie ~0)", robot.turret.ticks(), robot.turret.angle());
            telemetry.addLine("NU misca robotul pana apare READY.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        g.resetEdgeDetection();

        while (opModeIsActive()) {
            if (g.squareWasPressed())      { hive = 0; tracking = true; }
            if (g.circleWasPressed())      { hive = 1; tracking = true; }
            if (g.dpadLeftWasPressed())    { tracking = false; manualDeg += 45.0; }
            if (g.dpadRightWasPressed())   { tracking = false; manualDeg -= 45.0; }
            if (g.triangleWasPressed())    { tracking = false; manualDeg = 0.0; }
            if (g.leftBumperWasPressed())  hives[hive][0] -= 2.0;
            if (g.rightBumperWasPressed()) hives[hive][0] += 2.0;
            if (g.dpadUpWasPressed())      hives[hive][1] += 2.0;
            if (g.dpadDownWasPressed())    hives[hive][1] -= 2.0;
            if (g.crossWasPressed())       robot.turret.resetEncoder();
            if (g.shareWasPressed())       robot.driver.switchDriveMode();
            if (g.optionsWasPressed())     robot.driver.resetFieldCentricZeroHeading();

            robot.turret.setTracking(tracking);
            robot.turret.setManualAngle(manualDeg);
            robot.turret.setTargetPos(Vector2D.cartesian(hives[hive][0], hives[hive][1]));
            robot.turret.setHoldForShot(g.right_trigger > 0.5);

            robot.update();
            // conventia Pedro: strafe + = stanga, turn + = trigonometric
            robot.driver.update(-g.left_stick_y, -g.left_stick_x, -g.right_stick_x, telemetry);

            robot.turret.addTelemetry(telemetry);
            robot.localizer.addTelemetry(telemetry);
            robot.driver.addTelemetry();
            telemetry.addData("Cos curent", "#%d (%s)  X %.1f  Y %.1f  (copiaza in FieldConfig)",
                    hive + 1, hive == 0 ? "jos" : "sus", hives[hive][0], hives[hive][1]);
            telemetry.update();
        }
    }
}