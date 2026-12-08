package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.subsystems.TurretOrientation;
import org.firstinspires.ftc.teamcode.subsystems.TurretOrientation.CALIBRATION_RESULT;

import org.firstinspires.ftc.teamcode.utility.PIDFController;

public class TurretOrientationController {
    private TurretOrientation orientation;
    private PinpointLocalizerEx localizer;

    private double targetAngle; // DEG
    private boolean calibrationDirectionRight;
    private TurretOrientationConfig.TURRET_ORIENTATION_STATE state;
    private final PIDFController pdController;
    TurretOrientationController(HardwareMap hw) {
        this.orientation = new TurretOrientation(hw);
        this.pdController = new PIDFController(TurretOrientationConfig.PD_COEFFICIENTS);
        this.state = TurretOrientationConfig.DEFAULT_TURRET_ORIENTATION_STATE;

        this.calibrationDirectionRight = true;
        this.targetAngle = 0.0;
    }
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
    private void switchCalibrationDirection()
    {
        calibrationDirectionRight = !calibrationDirectionRight;
    }
    public void update(double driveTurnPow) {
        switch (state) {
            case INITIALIZING:
                CALIBRATION_RESULT res = orientation.calibrationLoop(calibrationDirectionRight);
                if (res == CALIBRATION_RESULT.WRONG_DIR)
                    switchCalibrationDirection();
                else if (res == CALIBRATION_RESULT.OK)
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
