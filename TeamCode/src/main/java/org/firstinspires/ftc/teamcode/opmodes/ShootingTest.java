package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.DebugConfig;

@TeleOp(name="ShootingTest")
public class ShootingTest extends LinearOpMode {
    Robot robot;

    @Override
    public void runOpMode()
    {
        robot = new Robot(hardwareMap, telemetry);

        waitForStart();
        double targetX = 0.0, targetY = 0.0;
        while (opModeIsActive())
        {
            robot.shotController.setTarget(Vector2D.cartesian(targetX, targetY));
            robot.driver.update(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
            robot.update();
            if (DebugConfig.DEBUG) {
                Robot.debug.addLine("Pos ");
                Robot.debug.addData("X", targetX);
                Robot.debug.addData("Y", targetY);
            }
        }
    }
}
