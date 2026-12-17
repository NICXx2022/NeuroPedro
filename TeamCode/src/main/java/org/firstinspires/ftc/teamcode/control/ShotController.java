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
    // cat timp trebuie sa stea tureta pe tinta ca sa zicem ca e gata (filtreaza trecerile rapide prin tinta)
    private static final double AIM_STABLE_SECONDS = 0.1;

    private TurretOrientationController orientation;
    private FlywheelSpeedController speedController;
    private Vector2D targetPos;
    private final ElapsedTime onTargetTimer = new ElapsedTime();
    private boolean onTarget = false;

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

        boolean now = orientation.isReady();
        if (now && !onTarget) onTargetTimer.reset();
        onTarget = now;
    }

    // ---------------- pentru autonomie (doar citesc starea turetei / flywheel-ului)
    /** Tureta e pe tinta de cel putin AIM_STABLE_SECONDS. */
    public boolean isAimed()       { return onTarget && onTargetTimer.seconds() >= AIM_STABLE_SECONDS; }
    public boolean flywheelReady() { return speedController.ready(); }
    /** Tureta tinteste stabil SI flywheel-ul e la viteza. */
    public boolean readyToShoot()  { return isAimed() && flywheelReady(); }
    public double turretAngle()    { return orientation.angle(); }
    public Vector2D target()       { return targetPos; }

    public void addTelemetry(Telemetry t) {
        t.addData("Tureta", "unghi %.1f°  eroare %.1f°  tintit: %s",
                orientation.angle(), orientation.error(), isAimed() ? "DA" : "nu");
        t.addData("Flywheel", flywheelReady() ? "la viteza" : "accelereaza");
        t.addData("Tinta", "X %.1f  Y %.1f", targetPos.x(), targetPos.y());
    }
}