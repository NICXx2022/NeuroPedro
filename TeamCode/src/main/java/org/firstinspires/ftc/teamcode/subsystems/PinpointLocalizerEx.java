package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.utility.MathUtil;

public class PinpointLocalizerEx extends PinpointLocalizer {
    private final GoBildaPinpointDriver driver;
    private Pose pendingPose;   // se aplica la primul update() in care Pinpoint-ul e READY

    public PinpointLocalizerEx(HardwareMap hardwareMap, PinpointConfig config) {
        super(hardwareMap, config);
        driver = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
        driver.resetPosAndIMU();   // calibreaza IMU-ul: robotul trebuie sa stea NEMISCAT in INIT
        Pose2D s = FieldConfig.START_POSE;
        pendingPose = new Pose(s.getX(DistanceUnit.INCH), s.getY(DistanceUnit.INCH),
                s.getHeading(AngleUnit.RADIANS));
    }

    /** Alta pozitie de start (ex. cea de la finalul autonomiei). Se aplica imediat ce e READY. */
    public void setStartPose(Pose pose) { pendingPose = pose; }
    public boolean startPoseApplied()   { return pendingPose == null; }

    @Override
    public void update() {
        super.update();
        if (pendingPose != null && driver.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            setPose(pendingPose);
            pendingPose = null;
        }
    }

    /** Starea de la ultimul update() (nu mai citeste Pinpoint-ul inca o data). */
    public GoBildaPinpointDriver.DeviceStatus status() { return driver.getDeviceStatus(); }
    public boolean isAvailable() { return status() == GoBildaPinpointDriver.DeviceStatus.READY; }

    public double distFromEdge(FieldConfig.EDGES edge) {
        switch (edge) {
            case LEFT:  return Math.abs(super.pose().x());
            case RIGHT: return FieldConfig.WALL_EDGE_LEN - RobotConfig.ROBOT_LEN - Math.abs(super.pose().x());
            case FRONT: return Math.abs(super.pose().y());
            case BACK:  return FieldConfig.WALL_EDGE_LEN - RobotConfig.ROBOT_LEN - Math.abs(super.pose().y());
            default:    return 0.0;
        }
    }
    public FieldConfig.EDGES closestEdge() {
        double distLeft  = distFromEdge(FieldConfig.EDGES.LEFT);
        double distRight = distFromEdge(FieldConfig.EDGES.RIGHT);
        double distBack  = distFromEdge(FieldConfig.EDGES.BACK);
        double distFront = distFromEdge(FieldConfig.EDGES.FRONT);
        double minWalls = MathUtil.min(new double[]{distLeft, distRight, distFront, distBack});
        if (minWalls == distLeft)  return FieldConfig.EDGES.LEFT;
        if (minWalls == distRight) return FieldConfig.EDGES.RIGHT;
        if (minWalls == distFront) return FieldConfig.EDGES.FRONT;
        return FieldConfig.EDGES.BACK;
    }
    public double distFromPoint(Vector2D point) {
        return Math.hypot(super.pose().x() - point.x(), super.pose().y() - point.y());
    }
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Pinpoint status", status());
        telemetry.addData("Pose", "X:%.1f in  Y:%.1f in  H:%.1f°",
                super.pose().x(), super.pose().y(), Math.toDegrees(super.pose().heading()));
    }
}