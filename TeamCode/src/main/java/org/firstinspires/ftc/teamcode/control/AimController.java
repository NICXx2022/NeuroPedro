package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.PinpointLocalizerEx;
import org.firstinspires.ftc.teamcode.utility.MathUtil;

/**
 * Orientarea spre stup: distanta, eroarea de unghi (filtrata) si puterea de rotire.
 * Toate unghiurile in GRADE. Nu stie nimic de flywheel sau de secventa de tragere
 */
public class AimController {
    private final PinpointLocalizerEx localizer;

    private double targetX = 0.0, targetY = 0.0;
    private boolean targetConfigured = false;

    private boolean canAim = false;   // Pinpoint ok + tinta setata + nu prea aproape
    private boolean aimed = true;
    private double distance = RobotConfig.DEFAULT_SHOT_DISTANCE_IN;
    private double aimError = 0.0;

    // filtru + histerezis + derivativ pt rotatie
    private double filteredErr = 0.0;
    private double aimRate = 0.0;     // cat s-a schimbat eroarea filtrata intr o bucla
    private boolean filterInit = false;
    private boolean turnActive = false;

    public AimController(PinpointLocalizerEx localizer) {
        this.localizer = localizer;
    }

    public void setTarget(double x, double y) {
        targetX = x;
        targetY = y;
        targetConfigured = !(x == 0.0 && y == 0.0);
    }

    public boolean targetConfigured() { return targetConfigured; }

    // Heading-ul (grade)
    public double aimHeadingFrom(double x, double y) {
        return MathUtil.wrapDeg(Math.toDegrees(Math.atan2(targetY - y, targetX - x))
                - RobotConfig.SHOOTER_ANGLE_OFFSET_DEG);
    }


    public void update() {
        boolean hasPose = localizer.isAvailable() && targetConfigured;

        if (hasPose) {
            double x = localizer.x(), y = localizer.y();
            distance = Math.hypot(targetX - x, targetY - y);
            aimError = MathUtil.wrapDeg(aimHeadingFrom(x, y) - localizer.headingDeg());

            // filtru exponential, cu wrap la +-180
            if (!filterInit) {
                filteredErr = aimError;
                aimRate = 0.0;
                filterInit = true;
            } else {
                double prev = filteredErr;
                filteredErr = MathUtil.wrapDeg(filteredErr + 0.5 * MathUtil.wrapDeg(aimError - filteredErr));
                aimRate = MathUtil.wrapDeg(filteredErr - prev);
            }
        } else {
            distance = RobotConfig.DEFAULT_SHOT_DISTANCE_IN;
            aimError = 0.0;
            filterInit = false;
            aimRate = 0.0;
        }

        canAim = hasPose && distance >= RobotConfig.MIN_AIM_DISTANCE_IN;
        aimed = !canAim || Math.abs(aimError) < RobotConfig.AIM_TOLERANCE_DEG;
    }

    /**
     * Puterea de rotire sens orar+
     * cand nu -> apeleaza resetTurn().
     */
    public double turnPower() {
        double err = filteredErr;
        double absErr = Math.abs(err);
        double tol = RobotConfig.AIM_TOLERANCE_DEG;

        // se opreste sub tolerance
        if (turnActive && absErr < tol) turnActive = false;
        else if (!turnActive && absErr > 2 * tol) turnActive = true;
        if (!turnActive) return 0.0;

        // eroare + = tinta e in sens trigo => rotire trigo => turnCw negativ
        double turn = -(err * RobotConfig.KP_AIM + aimRate * RobotConfig.KD_AIM);

        // putere minima doar la erori mari, ca sa nu tremure aproape de tinta
        if (absErr > 3 * tol && Math.abs(turn) < RobotConfig.MIN_AIM_POWER) {
            turn = Math.signum(turn) * RobotConfig.MIN_AIM_POWER;
        }
        return MathUtil.clamp(turn, -RobotConfig.MAX_AIM_POWER, RobotConfig.MAX_AIM_POWER);
    }

    public void resetTurn() { turnActive = false; }

    public boolean canAim()   { return canAim; }
    public boolean isAimed()  { return aimed; }
    public double distance()  { return distance; }
    public double aimError()  { return aimError; }
}