package org.firstinspires.ftc.teamcode.control;

import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.R;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.DebugConfig;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.utility.GeneralUtils;

public class FlywheelSpeedController {
    private Flywheel flywheel;
    private PinpointLocalizerEx localizer;
    private Vector2D targetPos;
    public FlywheelSpeedController(HardwareMap hw, PinpointLocalizerEx localizer) {
        this.flywheel = new Flywheel(hw);
        this.localizer = localizer;
        targetPos = Vector2D.cartesian(0.0, 0.0);
    }
    public void setTargetPos(Vector2D targetPos) {
        this.targetPos = targetPos;
        if (DebugConfig.DEBUG) {
            Robot.debug.addLine(GeneralUtils.makeHeader("SPEED_CONTROLLER"));
            Robot.debug.addLine("target_pos");
            Robot.debug.addData("x", targetPos.x());
            Robot.debug.addData("y", targetPos.y());
        }
    }
    public boolean ready() {
        return flywheel.isReady();
    }
    public void update() {
        double dist = localizer.distFromPoint(targetPos);
        double velocity = ShotTable.lookup(dist).velocity;
        flywheel.spinUp(velocity);
        flywheel.update();
        if (DebugConfig.DEBUG) {
            Robot.debug.addLine(GeneralUtils.makeHeader("SPEED_CONTROLLER"));
            Robot.debug.addData("dist", dist);
            Robot.debug.addData("velocity", velocity);
        }
    }
}
