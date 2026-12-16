package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.MAX_FIELD_SMOOTHING;
import static org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig.SMOOTHING_TRESHOLD;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.DriveConfig;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.utility.MathUtil;

public class DriveController {
    Follower follower;
    PinpointLocalizerEx localizer;
    Telemetry telemetry;
    private DriveConfig.DRIVE_MODE driveMode;          // modul ales (implicit din config)
    private DriveConfig.DriveSpeedLevel speedLevel;    // L1 toggle: NORMAL / SLOW
    private DrivePowers currentPowers;
    private boolean fieldSmoothing;
    private double fieldZeroDeg; // directia "inainte" pt field-centric; implicit cea de la pornire

    public DriveController(PinpointLocalizerEx localizer, Follower follower, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.follower = follower;
        this.localizer = localizer;

        // Modul ales ramane cel din config. Field-centric se aplica doar cat Pinpoint-ul e READY (vezi update),
        // deci nu mai trecem pe robot-centric aici (la constructie Pinpoint-ul nu e niciodata gata).
        this.driveMode = DriveConfig.DEFAULT_DRIVE_MODE;
        this.speedLevel = DriveConfig.DEFAULT_SPEED_LEVEL;
        this.currentPowers = new DrivePowers(0.0, 0.0, 0.0);
        this.fieldZeroDeg = DriveConfig.FIELD_CENTRIC_ZERO_DEG;
        this.fieldSmoothing = DriveConfig.USE_FIELD_SMOOTHING;
    }

    public boolean isFieldCentric() {
        return driveMode == DriveConfig.DRIVE_MODE.FIELD_CENTRIC;
    }
    /** Field-centric ales SI Pinpoint-ul gata => chiar se conduce field-centric. */
    public boolean usingFieldCentric() {
        return isFieldCentric() && localizer.isAvailable();
    }
    public boolean isInSlowMode() {
        return this.speedLevel.level() == DriveConfig.DRIVE_SPEED_LEVEL.SLOW_MODE;
    }
    public boolean hasSmoothing() {
        return this.fieldSmoothing && localizer.isAvailable();
    }

    private DrivePowers smoothPowers(DrivePowers pows, Telemetry telemetry) {
        double distLeft  = localizer.distFromEdge(FieldConfig.EDGES.LEFT);
        double distRight = localizer.distFromEdge(FieldConfig.EDGES.RIGHT);
        double distFront = localizer.distFromEdge(FieldConfig.EDGES.FRONT);
        double distBack  = localizer.distFromEdge(FieldConfig.EDGES.BACK);

        double[] dists = {distLeft, distRight, distFront, distBack};
        double minDist = MathUtil.min(dists);
        double smoothing = MathUtil.clamp((SMOOTHING_TRESHOLD - Math.abs(minDist)) / SMOOTHING_TRESHOLD, 0.0, 1.0);
        double scale = 1.0 - (MAX_FIELD_SMOOTHING * smoothing);

        telemetry.addData("Smoothing", "dist min %.1f in  ->  x%.2f", minDist, scale);
        return new DrivePowers(pows.forward() * scale, pows.strafe() * scale, pows.turn() * scale);
    }

    public void switchDriveMode() {
        if (driveMode == DriveConfig.DRIVE_MODE.FIELD_CENTRIC)
            driveMode = DriveConfig.DRIVE_MODE.ROBOT_CENTRIC;
        else
            driveMode = DriveConfig.DRIVE_MODE.FIELD_CENTRIC;
    }

    public void resetFieldCentricZeroHeading() {
        if (localizer.isAvailable())
            fieldZeroDeg = localizer.pose().heading();
    }

    public void switchSpeedLevel() {
        switch (this.speedLevel.level()) {
            case NORMAL:
                this.speedLevel = DriveConfig.DRIVE_SPEED_LEVELS.get(DriveConfig.DRIVE_SPEED_LEVEL.SLOW_MODE);
                break;
            case SLOW_MODE:
            default:
                this.speedLevel = DriveConfig.DRIVE_SPEED_LEVELS.get(DriveConfig.DRIVE_SPEED_LEVEL.NORMAL);
                break;
        }
    }

    /** Intrari: forward + = inainte, strafe + = STANGA, turn + = trigonometric (conventia Pedro). */
    public void update(double inputForward, double inputStrafe, double inputTurn, Telemetry telemetry) {
        DrivePowers scaledPowers = new DrivePowers(
                inputForward * speedLevel.power(),
                inputStrafe  * speedLevel.power(),
                inputTurn    * speedLevel.power());

        DrivePowers modePowers;
        if (usingFieldCentric())   // field-centric doar cu Pinpoint-ul READY
            modePowers = ManualDrive.fieldCentric(scaledPowers, localizer.pose().heading(), fieldZeroDeg);
        else
            modePowers = scaledPowers;

        DrivePowers finalPowers = hasSmoothing() ? smoothPowers(modePowers, telemetry) : modePowers;

        // compensare pentru strafe-ul mai slab al mecanum-ului
        currentPowers = new DrivePowers(finalPowers.forward(),
                finalPowers.strafe() * DriveConfig.STRAFE_MULTIPLIER, finalPowers.turn());

        follower.manual(currentPowers);
    }

    public void addTelemetry() {
        telemetry.addData("Field smoothing", fieldSmoothing ? "ON" : "OFF");
        telemetry.addData("Drive (SHARE)", !isFieldCentric() ? "ROBOT-CENTRIC"
                : usingFieldCentric() ? "FIELD-CENTRIC" : "FIELD-CENTRIC (astept Pinpoint -> robot-centric)");
        telemetry.addData("Viteza (L1)", "%s (%.0f%%)", speedLevel.name(), speedLevel.power() * 100);
        telemetry.addData("CMD fwd strafe turn", "%.2f %.2f %.2f",
                currentPowers.forward(), currentPowers.strafe(), currentPowers.turn());
    }
}