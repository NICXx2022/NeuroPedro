package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;

@TeleOp(name="FlywheelTest")
public class FlywheelTest extends OpMode {
    Flywheel flywheel;
    Follower follower;
    double speed;

    public void init() {
        flywheel = new Flywheel(hardwareMap);
        follower = Constants.create(hardwareMap);
        speed = 0;
    }

    public void loop() {
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        if (gamepad1.dpadUpWasPressed()) speed += 100.0;
        if (gamepad1.dpadDownWasPressed()) speed -= 100;
        flywheel.spinUp(speed);
        flywheel.update();
        telemetry.addData("wanted speed", speed);
        telemetry.addData("actual speed", flywheel.velocity());
        follower.update();
    }
}
