package org.firstinspires.ftc.teamcode.control;

import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TransferConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.subsystems.TurretOrientation;

import org.firstinspires.ftc.teamcode.utility.PIDFSController;
import org.opencv.core.Mat;

public class TurretOrientationController {
    private final TurretOrientation orientation;
    private PinpointLocalizerEx localizer;

    private Vector2D targetPos;
    private double targetAngle; // DEG
    private TurretOrientationConfig.TURRET_ORIENTATION_STATE state;
    private final PIDFSController pdController;
    private double range;

    public TurretOrientationController(HardwareMap hw) {
        this.orientation = new TurretOrientation(hw);
        this.pdController = new PIDFSController(TurretOrientationConfig.PD_COEFFICIENTS)
                .setTolerance(TurretOrientationConfig.TURRET_ORIENTATION_TOLERANCE)
                .setStaticDeadband(TurretOrientationConfig.TURRET_ORIENTATION_DEADBAND);
        this.state = TurretOrientationConfig.DEFAULT_TURRET_ORIENTATION_STATE;

        this.targetAngle = 0.0;
        range = TurretOrientationConfig.RANGE_OF_MOTION;
    }
    public void resetEncoder() { orientation.resetEncoder(); }
    public void setTargetPos(Vector2D targetPos) { this.targetPos = targetPos; }
    public void setTargetAngle(double targetAngle) {
        this.targetAngle = AngleUnit.normalizeDegrees(targetAngle);
    }
    public Vector2D targetPos() { return targetPos; }
    public double targetAngleFromPos() {
        return Math.toDegrees(Math.atan2(targetPos.y(), targetPos.x()));
    }
    public boolean facingZero() { return orientation.facingZero(); }
    public double angle() { return orientation.currentAngle(); }
    public double error() { return pdController.getError(); }
    public boolean isReady() { return pdController.atTarget(); }

    public void update(Telemetry telemetry) {
        double pow = pdController.calculate(targetAngle, orientation.currentAngle());
        orientation.updateMotorPow(pow);
        telemetry.addData("Orientation power", pow);
        telemetry.addData("orientation pidfs contributions", "kP: %e kI %e kD %e kF %e kS %e",
                pdController.getP(), pdController.getI(), pdController.getD(), pdController.getF(), pdController.getS());
        telemetry.addData("static friction constant", pdController.getKS());
    }
}










    /*
    private double calcAngleDiff()
    {
        double robotHeading = localizer.pose().heading();

    }
    public void setTargetAngle(double targetAngle) {
        AngleUnit.normalizeDegrees(targetAngle);
        this.targetAngle = targetAngle;
    }
    private void setState(TurretOrientationConfig.TURRET_ORIENTATION_STATE state) {
        this.state = state;
    }
    private void setCalibrationDirection(boolean right) {
        this.calibrationDirectionRight = right;
    }

    public void update(double driveTurnPow) {
        switch (state) {
            case INITIALIZING:
                CALIBRATION_RESULT res = orientation.calibrationLoop(calibrationDirectionRight);
                if (res == CALIBRATION_RESULT.OK)
                    setState(TurretOrientationConfig.TURRET_ORIENTATION_STATE.ADJUSTING);
                break;
            case ADJUSTING:
            case READY:
                setTargetAngle(targetAngle);
                if (pdController.atTarget())
                    setState(TurretOrientationConfig.TURRET_ORIENTATION_STATE.READY);
                else
                    setState(TurretOrientationConfig.TURRET_ORIENTATION_STATE.ADJUSTING);
        }
    }

}
*/