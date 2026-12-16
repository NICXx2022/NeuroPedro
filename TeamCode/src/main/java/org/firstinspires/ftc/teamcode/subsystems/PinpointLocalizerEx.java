package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.DebugConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.utility.GeneralUtils;
import org.firstinspires.ftc.teamcode.utility.MathUtil;

public class PinpointLocalizerEx extends PinpointLocalizer {
    private GoBildaPinpointDriver driver;
    public PinpointLocalizerEx(HardwareMap hardwareMap, PinpointConfig config) {
        super(hardwareMap, config);
        driver = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
        driver.resetPosAndIMU();
        driver.setPosition(FieldConfig.START_POSE);
    }
    public GoBildaPinpointDriver.DeviceStatus status() {
        driver.update();
        return driver.getDeviceStatus();
    }
    public boolean isAvailable() {
        return this.status() == GoBildaPinpointDriver.DeviceStatus.READY;
    }
    public double distFromEdge(FieldConfig.EDGES edge) {
        switch (edge) {
            case LEFT: return Math.abs(super.pose().x());
            case RIGHT: return FieldConfig.WALL_EDGE_LEN - RobotConfig.ROBOT_LEN - Math.abs(super.pose().x());
            case FRONT: return Math.abs(super.pose().y());
            case BACK: return FieldConfig.WALL_EDGE_LEN - RobotConfig.ROBOT_LEN - Math.abs(super.pose().y());
            default: return 0.0;
        }
    }
    @Override
    public Pose pose() {
        if (DebugConfig.DEBUG) {
            Robot.debug.addLine(GeneralUtils.makeHeader("LOCALIZER"));
            Robot.debug.addLine("Pose ");
            Robot.debug.addData("X", super.pose().x());
            Robot.debug.addData("Y", super.pose().y());
            Robot.debug.addData("heading", Math.toDegrees(super.pose().heading()));
        }
        return super.pose();
    }
    public FieldConfig.EDGES closestEdge() {
        double distLeft = distFromEdge(FieldConfig.EDGES.LEFT);
        double distRight = distFromEdge(FieldConfig.EDGES.RIGHT);
        double distBack = distFromEdge(FieldConfig.EDGES.BACK);
        double distFront = distFromEdge(FieldConfig.EDGES.FRONT);

        double[] walls = {distLeft, distRight, distFront, distBack};
        double minWalls = MathUtil.min(walls);

        if (minWalls == distLeft) return FieldConfig.EDGES.LEFT;
        if (minWalls == distRight) return FieldConfig.EDGES.RIGHT;
        if (minWalls == distFront) return FieldConfig.EDGES.FRONT;
        if (minWalls == distBack) return FieldConfig.EDGES.BACK;
        return FieldConfig.EDGES.BACK;
    }
    public double distFromPoint(Vector2D point) {
        return Math.sqrt(Math.pow(super.pose().x() - point.x(), 2.0) + Math.pow(super.pose().y() - point.y(), 2.0));
    }
}
