package org.firstinspires.ftc.teamcode.control;

import com.pedropathing.math.Vector2D;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;

public class FlywheelSpeedControler {
    private Flywheel flywheel;
    private PinpointLocalizerEx localizer;
    private Vector2D targetPos;
    private double targetVelocity;
    public void setTargetPos(Vector2D targetPos) {
        this.targetPos = targetPos;
    }
    public boolean ready() {
        return flywheel.isReady();
    }
    public void update(Telemetry telemetry) {
        double dist = localizer.distFromPoint(targetPos);
        double velocity = ShotTable.lookup(dist).velocity;
        flywheel.spinUp(velocity);
        telemetry.addData("dist", dist);
        telemetry.addData("velocity", velocity);
    }
}
