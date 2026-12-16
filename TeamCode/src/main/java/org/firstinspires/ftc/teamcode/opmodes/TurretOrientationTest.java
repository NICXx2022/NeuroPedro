package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.config.ControllerConfig.ACTION_BINDINGS;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector2D;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;


import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.control.DriveController;
import org.firstinspires.ftc.teamcode.control.FlywheelSpeedController;
import org.firstinspires.ftc.teamcode.control.TurretOrientationController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;

@TeleOp(name="turret orientation test")
public class TurretOrientationTest extends LinearOpMode {
    private TurretOrientationController orientation;
    private FlywheelSpeedController flSpdCtrl;
    private Robot robot;
    boolean angleOverride = true;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, telemetry);
        orientation = new TurretOrientationController(hardwareMap, robot.localizer);
        flSpdCtrl = new FlywheelSpeedController(hardwareMap, robot.localizer);
        Servo ramp = hardwareMap.get(Servo.class, "sorter ramp");
        ramp.setPosition(0.1);
        Vector2D[] pos = {Vector2D.cartesian(60.0, 52.0), Vector2D.cartesian(60.0, 100.0)};
        boolean t = false;
        waitForStart();
        while (opModeIsActive()) {
            robot.driver.update(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
            if (gamepad1.shareWasPressed()) { robot.driver.switchDriveMode(); }
            if (gamepad1.optionsWasPressed()) { robot.driver.resetFieldCentricZeroHeading(); }

            orientation.update();
            flSpdCtrl.update();
            flSpdCtrl.setTargetPos(t ? pos[0] : pos[1]);
            orientation.setTargetPos(t ? pos[0] : pos[1]);

            if (gamepad1.leftBumperWasPressed()) t = !t;
            if (gamepad1.crossWasPressed()) orientation.resetEncoder();
            if (gamepad1.circleWasPressed()) angleOverride = !angleOverride;
            if (gamepad1.left_trigger >= 0.2) robot.intake.in();
            else robot.intake.turnOff();
            if (gamepad1.cross) robot.intake.eject();
            if (gamepad1.right_trigger >= 0.2) robot.transfer.feed();
            else robot.transfer.idle();
            if (gamepad1.circle) robot.transfer.eject();
            robot.update();
        }
    }
}
