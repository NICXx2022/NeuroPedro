package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.utility.ErrorReporter;

/**
 - TeleOp BIOBUZZ. Controler: gamepad1.
 *
 -   Stick stanga    = deplasare   | Stick dreapta (stanga/dreapta) = rotatie
 -   SHARE           apasa       = switch Field-Centric / Robot-Centric
 -   OPTIONS         apasa       = seteaza directia curenta a robotului ca "inainte" pt Field-Centric
 -   (patrat)        apasa       = tinta 1 (stup jos), auto-aim blocat (apasa din nou = oprit)
 -   (cerc)          apasa       = tinta 2 (stup sus), auto-aim blocat (apasa din nou = oprit)
 -   (triunghi)      apasa       = rampa floare: coboara / ridica
 -   (X)             tine        = EVACUARE intake
 -   R1              apasa       = TRAGE (secventa automata; apasa din nou = anuleaza)
 -   R2              tine        = TRANSFER asistenta spre tureta
 -   L1              apasa       = toggle viteza drive 40% (Slow Mode) / 100%
 -   L2              tine        = INTAKE
 -   D-pad Sus/Jos   apasa       = +/- 100 ticks/s viteza flywheel
 -   D-pad Dr/St     apasa       = +/- 25 ticks/s viteza flywheel (reglaj fin)
 */
@TeleOp(name = "TeleOp BIOBUZZ", group = "TeleOp")
public class TeleOpBiobuzz extends LinearOpMode {

    private Robot robot;
    private ErrorReporter errors;
    private int target = 0;                 // 0 = tinta 1 (patrat), 1 = tinta 2 (cerc)
    private boolean aimLatched = false;
    private boolean poseFromAuto = false;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, telemetry);
        errors = new ErrorReporter(telemetry, gamepad1);
        final Gamepad g1 = gamepad1;

        double[] start = PoseStorage.take();
        poseFromAuto = start != null;
        if (!poseFromAuto) {
            start = new double[]{ RobotConfig.START_X_IN, RobotConfig.START_Y_IN, RobotConfig.START_HEADING_DEG };
        }
        robot.setPose(start[0], start[1], start[2]);
        robot.shot.setTarget(RobotConfig.TARGET_X[target], RobotConfig.TARGET_Y[target]);

        while (opModeInInit()) {
            errors.run("Pinpoint", () -> robot.localizer.update());
            addInitTelemetry();
        }
        if (isStopRequested()) return;

        // din nou: in init Pinpoint-ul poate fi inca in calibrare cand s-a setat prima data
        robot.setPose(start[0], start[1], start[2]);
        g1.resetEdgeDetection();

        while (opModeIsActive()) {

            // ---------- switch Field-Centric / Robot-Centric (SHARE) ----------
            if (g1.shareWasPressed()) {
                robot.driver.switchDriveMode();
                g1.rumbleBlips(robot.driver.isFieldCentric() ? 2 : 1);
            }
            // ---------- reset directie "inainte" pt Field-Centric (OPTIONS) ----------
            if (g1.optionsWasPressed() && robot.localizer.isAvailable()) {
                robot.driver.resetFieldCentricZeroHeading();
                g1.rumbleBlips(1);
            }
            // ---------- toggle Slow Mode 40% (L1) ----------
            if (g1.leftBumperWasPressed()) {
                robot.driver.switchSpeedLevel();
                g1.rumbleBlips(robot.driver.isInSlowMode() ? 1 : 2);
            }

            // ---------- EVACUARE (X) / INTAKE (L2) / TRANSFER spre tureta (R2) ----------
            if (g1.cross) {
                robot.shot.cancel();
                robot.intake.eject();
            } else if (g1.left_trigger >= 0.05) {
                robot.intake.in();
            } else {
                robot.intake.turnOff();
            }
            robot.setAssistRequested(g1.right_trigger >= 0.05 && !g1.cross);

            // ---------- rampa (triunghi) ----------
            if (g1.triangleWasPressed()) robot.ramp.toggle();

            // ---------- reglaj viteza flywheel (D-pad) ----------
            if (g1.dpadUpWasPressed())    robot.shot.adjustVelocityOffset(100.0);
            if (g1.dpadDownWasPressed())  robot.shot.adjustVelocityOffset(-100.0);
            if (g1.dpadRightWasPressed()) robot.shot.adjustVelocityOffset(25.0);
            if (g1.dpadLeftWasPressed())  robot.shot.adjustVelocityOffset(-25.0);

            // ---------- tinta (patrat = 1, cerc = 2, toggle) ----------
            int pick = -1;
            if (g1.squareWasPressed()) pick = 0;
            if (g1.circleWasPressed()) pick = 1;
            if (pick >= 0) {
                if (aimLatched && target == pick) {
                    aimLatched = false;
                } else {
                    target = pick;
                    aimLatched = true;
                    robot.shot.setTarget(RobotConfig.TARGET_X[target], RobotConfig.TARGET_Y[target]);
                }
                g1.rumbleBlips(aimLatched ? target + 1 : 1);
            }
            robot.shot.setTracking(aimLatched);
            robot.shot.setPreSpin(aimLatched);

            // ---------- tragere (R1) ----------
            if (g1.rightBumperWasPressed()) {
                if (robot.shot.isActive()) robot.shot.cancel();
                else robot.shot.request();
            }

            robot.setGateOpenRequested(aimLatched);
            errors.run("Robot", robot::update);

            // ---------- DRIVE ----------
            errors.run("Drive", () -> {
                if (robot.shot.controllingTurn())
                    robot.driver.updateWithAim(-g1.left_stick_y, g1.left_stick_x, robot.shot.turnPower());
                else
                    robot.driver.update(-g1.left_stick_y, g1.left_stick_x, g1.right_stick_x);
            });

            addActiveTelemetry();
        }
    }

    private void addInitTelemetry() {
        errors.showOnTelemetry();
        telemetry.addData("Pinpoint", robot.localizer.status());
        telemetry.addData("Pozitie start", poseFromAuto ? "din autonomie" : "implicita (parcarea albastra)");
        if (robot.localizer.isAvailable()) {
            telemetry.addData("Pozitie", "X:%.1f in  Y:%.1f in  H:%.1f°",
                    robot.localizer.x(), robot.localizer.y(), robot.localizer.headingDeg());
        }
        telemetry.update();
    }

    private void addActiveTelemetry() {
        errors.showOnTelemetry();
        if (!robot.localizer.isAvailable()) {
            telemetry.addLine("! Pinpoint lipsa - Robot-Centric, fara auto-aim");
        }
        if (!RobotConfig.SHOT_TABLE_CALIBRATED) {
            telemetry.addLine("! ShotTable NEMASURAT - valori de umplutura");
        }

        robot.driver.addTelemetry();

        telemetry.addData("--- TRAGERE (R1) ---", "");
        telemetry.addData("Stare", robot.shot.state());
        telemetry.addData("Tinta", "#%d   distanta %.1f in   eroare unghi %.1f°",
                target + 1, robot.shot.distance(), robot.shot.aimError());
        telemetry.addData("Gata?", "aim:%s  flywheel:%s",
                robot.shot.isAimed() ? "DA" : "nu",
                robot.shot.flywheelReady() ? "DA" : "nu");
        telemetry.addData("Ultimul rezultat", robot.shot.lastResult());
        telemetry.addData("Tinta blocata", aimLatched ? "DA" : "nu");
        telemetry.addData("--- SISTEME ---", "");
        telemetry.addData("Intake", robot.intake.state());
        telemetry.addData("Transfer", robot.transfer.state());
        telemetry.addData("Gate", robot.stopper.state());
        telemetry.addData("Rampa (Triunghi)", "%s (%.2f)", robot.ramp.state(), robot.ramp.position());
        telemetry.addData("Flywheel", "%s   cerut %.0f (offset %+.0f) -> tinta %.0f   real %.0f ticks/s",
                robot.flywheel.state(), robot.shot.targetVelocity(), robot.shot.velocityOffset(),
                robot.flywheel.targetVelocity(), robot.flywheel.velocity());

        if (robot.localizer.isAvailable()) {
            telemetry.addData("Pozitie", "X:%.1f in  Y:%.1f in  H:%.1f°",
                    robot.localizer.x(), robot.localizer.y(), robot.localizer.headingDeg());
        }
        telemetry.update();
    }
}