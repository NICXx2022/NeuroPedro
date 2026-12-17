package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig;

@TeleOp(name = "Mecanum + Pinpoint")
public class LocalizerVanillaTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor fl = hardwareMap.get(DcMotor.class, DriveConfig.NAMES.FRONT_LEFT_CONFIG_NAME);
        DcMotor fr = hardwareMap.get(DcMotor.class, DriveConfig.NAMES.FRONT_RIGHT_CONFIG_NAME);
        DcMotor bl = hardwareMap.get(DcMotor.class, DriveConfig.NAMES.BACK_LEFT_CONFIG_NAME);
        DcMotor br = hardwareMap.get(DcMotor.class, DriveConfig.NAMES.BACK_RIGHT_CONFIG_NAME);

        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setDirection(DcMotorSimple.Direction.REVERSE);

        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(-5.20, -3.24, DistanceUnit.INCH); // measure yours
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);

        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        pinpoint.resetPosAndIMU();
        waitForStart();

        while (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            pinpoint.update();
            telemetry.addData("Status", pinpoint.getDeviceStatus());
            telemetry.update();
        }

        while (opModeIsActive()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();

            double y  = -gamepad1.left_stick_y;
            double x  =  gamepad1.left_stick_x;
            double rx =  gamepad1.right_stick_x;
            double d  = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);

            fl.setPower((y + x + rx) / d);
            bl.setPower((y - x + rx) / d);
            fr.setPower((y - x - rx) / d);
            br.setPower((y + x - rx) / d);

            telemetry.addData("X (in)", "%.2f", pose.getX(DistanceUnit.INCH));
            telemetry.addData("Y (in)", "%.2f", pose.getY(DistanceUnit.INCH));
            telemetry.addData("Heading (deg)", "%.1f", pose.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Status", pinpoint.getDeviceStatus());
            telemetry.update();
        }
    }
}
