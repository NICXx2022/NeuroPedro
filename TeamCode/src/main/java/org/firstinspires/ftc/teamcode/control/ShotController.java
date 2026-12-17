package org.firstinspires.ftc.teamcode.control;

import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.DebugConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.utility.GeneralUtils;

public class ShotController {
    private TurretOrientationController orientation;
    private FlywheelSpeedController speedController;
    private Vector2D targetPos;
    public ShotController(HardwareMap hw, PinpointLocalizerEx localizer) {
        orientation = new TurretOrientationController(hw, localizer);
        speedController = new FlywheelSpeedController(hw, localizer);
        targetPos = Vector2D.cartesian(0.0, 0.0);
    }

    public void setTarget(Vector2D targetPos) {
        if (DebugConfig.DEBUG) {
            Robot.debug.addLine(GeneralUtils.makeHeader("SHOT_CONTROLLER"));
            Robot.debug.addLine("terget pos");
            Robot.debug.addData("x", targetPos.x());
            Robot.debug.addData("y", targetPos.y());
        }
        this.targetPos = targetPos;
        orientation.setTargetPos(targetPos);
        speedController.setTargetPos(targetPos);
    }
    public void update() {
        this.orientation.update();
        this.speedController.update();
    }

    // ---------------- pentru autonomie (doar trimit mai departe la tureta / flywheel)
    public void setTracking(boolean on)    { orientation.setTracking(on); }
    /** true = fara unwind cat se trage. */
    public void setHoldForShot(boolean on) { orientation.setHoldForShot(on); }
    public boolean isAimed()               { return orientation.isAimed(); }
    public boolean flywheelReady()         { return speedController.ready(); }
    /** Tureta tinteste stabil SI flywheel-ul e la viteza. */
    public boolean readyToShoot()          { return isAimed() && flywheelReady(); }
    /** Doar citeste encoderul turetei (pt INIT, fara sa o miste). */
    public void readEncoder()              { orientation.readEncoder(); }
    public double turretAngle()            { return orientation.angle(); }
    public void addTelemetry(Telemetry t)  { orientation.addTelemetry(t); }
}