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
            c.frontLeftName.set(DriveConfig.FRONT_LEFT_CONFIG_NAME);
            c.frontRightName.set(DriveConfig.FRONT_RIGHT_CONFIG_NAME);
            c.backLeftName.set(DriveConfig.BACK_LEFT_CONFIG_NAME);
            c.backRightName.set(DriveConfig.BACK_RIGHT_CONFIG_NAME);

            c.frontLeftDirection.set(DriveConfig.FRONT_LEFT_DIR);
            c.frontRightDirection.set(DriveConfig.FRONT_RIGHT_DIR);
            c.backLeftDirection.set(DriveConfig.BACK_LEFT_DIR);
            c.backRightDirection.set(DriveConfig.BACK_RIGHT_DIR);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(RobotConfig.PINPOINT);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-5.207717); // x -1.99263IN y -5.207717IN
        c.yPodOffset.set(-2.115769); // y 5.385512IN x -2.115769IN
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller forwardPrimary   = Controller.proportional(0.3);
        Controller forwardSecondary = Controller.proportional(0.1);
        Controller lateralPrimary   = Controller.proportional(0.3);
        Controller lateralSecondary = Controller.proportional(0.1);

        c.forwardTranslational.set(Controller.piecewise(forwardSecondary).put(2.5, forwardPrimary));
        c.strafeTranslational.set(Controller.piecewise(lateralSecondary).put(2.5, lateralPrimary));

        c.coast.set(Controller.proportionalFeedforward(0.010978350889324107));
        c.brake.set(Controller.proportionalFeedforward(0.008731598255925491));
        c.headingFeedback.set(Controller.proportional(5.258721785960744));

        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05642143125655298, 0.0063829525363003695));
        c.linearBrakeCoefficients.set(Matrix.diag(0.10605894992901523, 0.08719146175596092));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014663966976606565, 0.0013837064502458813));

        c.maxAchievableForwardVelocity.set(72.72923108818539);   // in/s
        c.maxAchievableStrafeVelocity.set(52.34323936525474);    // in/s
        c.naturalForwardDeceleration.set(85.01144677379789);     // in/s²
        c.naturalStrafeDeceleration.set(104.49787535782846);     // in/s²
    });
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizerEx(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}