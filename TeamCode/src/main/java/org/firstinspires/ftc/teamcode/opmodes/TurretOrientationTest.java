package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.config.ControllerConfig.ACTION_BINDINGS;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.control.DriveController;
import org.firstinspires.ftc.teamcode.control.TurretOrientationController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;

@TeleOp(name="turret orientation test")
public class TurretOrientationTest extends LinearOpMode {
    private TurretOrientationController orientation;
    private Robot robot;

    @Override
    public void runOpMode() {
        orientation = new TurretOrientationController(hardwareMap);
        robot = new Robot(hardwareMap, telemetry);

        double targetX = 0.0, targetY = 0.0;
        double targetAngle = 100.0;
        waitForStart();
        while (opModeIsActive()) {
            robot.driver.update(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, telemetry);
            if (gamepad1.shareWasPressed()) { robot.driver.switchDriveMode(); }
            if (gamepad1.optionsWasPressed()) { robot.driver.resetFieldCentricZeroHeading(); }

            orientation.update(telemetry);
            targetAngle = Math.toDegrees(Math.atan2(targetX - robot.localizer.pose().x(), targetY - robot.localizer.pose().y()));
            orientation.setTargetAngle(targetAngle - Math.toDegrees(robot.localizer.pose().heading()), telemetry);

            if (gamepad1.dpadUpWasPressed()) targetY += 10;
            if (gamepad1.dpadDownWasPressed()) targetY -= 10;
            if (gamepad1.dpadLeftWasPressed()) targetX -= 10;
            if (gamepad1.dpadRightWasPressed()) targetX += 10;
            if (gamepad1.leftBumperWasPressed()) targetAngle -= 10;
            if (gamepad1.rightBumperWasPressed()) targetAngle += 10;
            if (gamepad1.crossWasPressed()) orientation.resetEncoder();
            robot.update();
            addTelemetry();
        }
    }

    public void addTelemetry() {
        robot.driver.addTelemetry();
        robot.localizer.addTelemetry(telemetry);
        telemetry.addData("is facing zero", orientation.facingZero());
        telemetry.addData("orientation angle", orientation.angle(telemetry));
        telemetry.addData("angle error", orientation.error());
        telemetry.addData("is ready", orientation.isReady());
        telemetry.addData("target X", orientation.targetPos().x());
        telemetry.addData("target Y", orientation.targetPos().y());
        telemetry.update();
    }

}
