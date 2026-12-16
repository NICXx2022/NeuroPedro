package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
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

    public TurretOrientationController(HardwareMap hw, PinpointLocalizerEx localizer) {
        this.localizer = localizer;
        this.orientation = new TurretOrientation(hw);
        this.pdController = new PIDFSController(TurretOrientationConfig.PD_COEFFICIENTS)
                .setTolerance(TurretOrientationConfig.TURRET_ORIENTATION_TOLERANCE)
                .setStaticDeadband(TurretOrientationConfig.TURRET_ORIENTATION_DEADBAND)
                .setOutputLimits(-TurretOrientationConfig.MAX_ORIENTATION_POWER, TurretOrientationConfig.MAX_ORIENTATION_POWER);
        this.state = TurretOrientationConfig.DEFAULT_TURRET_ORIENTATION_STATE;

        this.targetAngle = 0.0;
        this.targetPos = Vector2D.cartesian(0.0, 0.0);
    }
    public void resetEncoder() { orientation.resetEncoder(); }
    public void setTargetPos(Vector2D targetPos) { this.targetPos = targetPos; }
    public void setTargetAngle(double targetAngle, Telemetry telemetry) {
        double normalAngle =  AngleUnit.normalizeDegrees(targetAngle);
        double overlap = (TurretOrientationConfig.RANGE_OF_MOTION - 360.0) / 2.0;
        double minAngle = -180.0;
        double maxAngle = 180.0;

        if (normalAngle > maxAngle - overlap) {
            if (orientation.currentAngle(telemetry) <= 0.0) {
                this.targetAngle = normalAngle - 360.0;
            } else {
                this.targetAngle = normalAngle;
            }
        } else if (normalAngle <= minAngle + overlap) {
            if (orientation.currentAngle(telemetry) >= 0.0) {
                this.targetAngle = normalAngle + 360.0;
            } else {
                this.targetAngle = normalAngle;
            }
        } else {
            this.targetAngle = normalAngle;
        }

        telemetry.addData("target angle", this.targetAngle);
    }
    public Vector2D targetPos() { return targetPos; }
    public double targetAngleFromPos() {
        return AngleUnit.normalizeDegrees(Math.toDegrees(Math.atan2(targetPos.y() - localizer.pose().y(), targetPos.x() - localizer.pose().x()) - localizer.pose().heading()));
    }
    public boolean facingZero() { return orientation.facingZero(); }
    public double angle(Telemetry telemetry) { return orientation.currentAngle(telemetry); }
    public double error() { return pdController.getError(); }
    public boolean isReady() { return pdController.atTarget(); }

    public void update(Telemetry telemetry, double targetAngleOverride) {
        if (targetAngleOverride != 0.0)
            setTargetAngle(targetAngleOverride, telemetry);
        else {
            double targetAngle = targetAngleFromPos();
            setTargetAngle(targetAngle, telemetry);
        }
        double pow = pdController.calculate(targetAngle, orientation.currentAngle(telemetry));
        orientation.updateMotorPow(pow);

        telemetry.addData("pos to angle calculation", "X: %.2f, Y: %.2f, global target angle %.2f, with normal heading: %.2f resulting angle: %.2f",
                -(targetPos.x() - localizer.pose().x()),
                targetPos.y() - localizer.pose().y(),
                Math.toDegrees(Math.atan2(-(targetPos.x() - localizer.pose().x()), targetPos.y() - localizer.pose().y()) - localizer.pose().heading()),
                Math.toDegrees(localizer.pose().heading()),
                targetAngle
        );
        telemetry.addData("Orientation power", pow);
        telemetry.addData("orientation pidfs contributions", "kP: %e kI %e kD %e kF %e kS %e",
                pdController.getP(), pdController.getI(), pdController.getD(), pdController.getF(), pdController.getS());
        telemetry.addData("static friction constant", pdController.getKS());
    }
}