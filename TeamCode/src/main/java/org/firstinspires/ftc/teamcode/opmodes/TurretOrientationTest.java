package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.config.ControllerConfig.ACTION_BINDINGS;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector2D;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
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
    boolean angleOverride = true;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, telemetry);
        orientation = new TurretOrientationController(hardwareMap, robot.localizer);

        double targetX = 0.0, targetY = 0.0;
        double targetAngle = 100.0;
        waitForStart();
        while (opModeIsActive()) {
            if (robot.localizer.status() != GoBildaPinpointDriver.DeviceStatus.READY)
            {
                continue;
            }
            if (gamepad1.crossWasPressed()) { orientation.resetEncoder(); }

            robot.driver.update(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, telemetry);
            if (gamepad1.shareWasPressed()) { robot.driver.switchDriveMode(); }
            if (gamepad1.optionsWasPressed()) { robot.driver.resetFieldCentricZeroHeading(); }

            orientation.setTargetPos(Vector2D.cartesian(targetX, targetY));
            if (angleOverride)
                orientation.update(telemetry, targetAngle + 1e-5);
            else
                orientation.update(telemetry, 0.0);

            if (gamepad1.dpadUpWasPressed()) targetY += 10;
            if (gamepad1.dpadDownWasPressed()) targetY -= 10;
            if (gamepad1.dpadLeftWasPressed()) targetX -= 10;
            if (gamepad1.dpadRightWasPressed()) targetX += 10;
            if (gamepad1.leftBumperWasPressed()) targetAngle -= 10;
            if (gamepad1.rightBumperWasPressed()) targetAngle += 10;
            if (gamepad1.crossWasPressed()) orientation.resetEncoder();
            if (gamepad1.circleWasPressed()) angleOverride = !angleOverride;
            if (gamepad1.left_trigger >= 0.2) robot.intake.in();
            else robot.intake.turnOff();
            if (gamepad1.cross) robot.intake.eject();
            if (gamepad1.right_trigger >= 0.2) robot.transfer.feed();
            else robot.transfer.idle();
            if (gamepad1.circle) robot.transfer.eject();
            robot.update();
            addTelemetry();
        }
    }

    public void addTelemetry() {
        robot.driver.addTelemetry();
        robot.localizer.addTelemetry(telemetry);
        telemetry.addData("angle override", this.angleOverride);
        telemetry.addData("is facing zero", orientation.facingZero());
        telemetry.addData("orientation angle", orientation.angle(telemetry));
        telemetry.addData("angle error", orientation.error());
        telemetry.addData("is ready", orientation.isReady());
        telemetry.addData("target X", orientation.targetPos().x());
        telemetry.addData("target Y", orientation.targetPos().y());
        telemetry.update();
    }

}
