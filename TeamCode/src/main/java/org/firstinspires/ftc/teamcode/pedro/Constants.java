package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
            c.frontLeftName.set(DriveConfig.NAMES.FRONT_LEFT_CONFIG_NAME);
            c.frontRightName.set(DriveConfig.NAMES.FRONT_RIGHT_CONFIG_NAME);
            c.backLeftName.set(DriveConfig.NAMES.BACK_LEFT_CONFIG_NAME);
            c.backRightName.set(DriveConfig.NAMES.BACK_RIGHT_CONFIG_NAME);

            c.frontLeftDirection.set(DriveConfig.DIRECTIONS.FRONT_LEFT);
            c.frontRightDirection.set(DriveConfig.DIRECTIONS.FRONT_RIGHT);
            c.backLeftDirection.set(DriveConfig.DIRECTIONS.BACK_LEFT);
            c.backRightDirection.set(DriveConfig.DIRECTIONS.BACK_RIGHT);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(RobotConfig.PINPOINT);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-5.207717); // x -1.99263IN y -5.207717IN
        c.yPodOffset.set(-3.24); // y 5.385512IN x -2.115769IN
        // 17.1 6.5
        //2,4  0.0
        //3,2 -2.4
        //2,4 -0.5
        // 2.1 0.2
        //2.5 0.2
        //1.8 0.1
        /*
            c.xPodOffset.set(-1.481783108448419);
            c.yPodOffset.set(-3.4170409074918497);

            c.xPodOffset.set(-3.042674928199588);
            c.yPodOffset.set(-3.2974390345295586);



    c.xPodOffset.set(-3.060254975566714);
    c.yPodOffset.set(-4.566483985720658);

        c.xPodOffset.set(-1.2423361380269209);
    c.yPodOffset.set(0.2754729939258005); // ochiometric

        c.xPodOffset.set(-23.97181713674951);
    c.yPodOffset.set(13.209312619186763);

    -31.8 15.1 1.0122 0,4806
         */
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3786718850430682);
                Controller secondaryTranslationalForward = Controller.proportional(0.13990914322429396);
                Controller primaryTranslationalLateral = Controller.proportional(0.5593979366924842);
                Controller secondaryTranslationalLateral = Controller.proportional(0.20668259021971447);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01173986834932158));
                c.brake.set(Controller.proportionalFeedforward(0.009978888096923343));

                c.headingFeedback.set(Controller.proportional(7.040819866909708));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07761527438780919, 0.007815922072055902));

                c.linearBrakeCoefficients.set(Matrix.diag(0.143981922478445, 0.09760553667807803));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001925113805464412, 0.0016071153190233222));

                c.maxAchievableForwardVelocity.set(66.47286922046223);
                c.maxAchievableStrafeVelocity.set(2.0085635675652336);
                c.naturalForwardDeceleration.set(32.0037129449906);
                c.naturalStrafeDeceleration.set(67.74955762476617);
            }
    );
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizerEx(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}