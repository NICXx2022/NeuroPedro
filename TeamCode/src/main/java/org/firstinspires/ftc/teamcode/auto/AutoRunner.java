package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.utility.MathUtil;

import java.util.ArrayList;
import java.util.List;

/**
 * Ruleaza o lista de pasi, unul dupa altul. Coordonatele se dau pentru ROSU; daca blue == true
 * se oglindesc fata de centrul terenului. Dupa PARK_BY_SECONDS sare direct la parcare.
 * Tureta + flywheel: prin robot.shotController (urmaresc mereu tinta; viteza flywheel-ului vine din distanta).
 * Intake, gate, transfer: DOAR prin robot.intakeCtl (state machine-ul cu senzori).
 */
public class AutoRunner {
    public interface Step {
        String name();
        void start();
        /** @return true cand pasul s-a terminat. */
        boolean update();
        default boolean isPark() { return false; }
    }

    private final Robot robot;
    private final boolean blue;
    private final List<Step> steps = new ArrayList<>();
    private int index = -1;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private boolean parkForced = false;
    private String lastShot = "-";

    public AutoRunner(Robot robot, boolean blue) {
        this.robot = robot;
        this.blue = blue;
    }

    // ================================================================ coordonate

    /** Unghi in grade adus in (-180, 180]. */
    private static double wrapDeg(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }

    public Pose pose(double[] red) {
        double x = red[0], y = red[1], h = red[2];
        if (blue) {
            double L = FieldConfig.WALL_EDGE_LEN;
            x = L - x;
            y = L - y;
            h += 180.0;
        }
        return new Pose(x, y, Math.toRadians(wrapDeg(h)));
    }

    public Vector2D hive(Vector2D red) {
        if (!blue) return red;
        double L = FieldConfig.WALL_EDGE_LEN;
        return Vector2D.cartesian(L - red.x(), L - red.y());
    }

    // ================================================================ constructie

    public AutoRunner driveTo(double[] p)                        { steps.add(new DriveTo(pose(p), false)); return this; }
    public AutoRunner park(double[] p)                           { steps.add(new DriveTo(pose(p), true));  return this; }
    public AutoRunner shoot(Vector2D redHive)                    { steps.add(new Shoot(hive(redHive)));    return this; }
    public AutoRunner collect(double[] approach, double[] in)    { steps.add(new Collect(pose(approach), pose(in))); return this; }
    public AutoRunner waitUntil(double seconds)                  { steps.add(new WaitUntil(seconds));      return this; }

    // ================================================================ rulare

    public void start() {
        autoTimer.reset();
        // state machine-ul trebuie sa stie ce nectar e advers
        if (robot.intakeCtl != null) robot.intakeCtl.setAlliance(blue);
        // tureta + flywheel tintesc de la inceput primul cos la care se trage
        aimAtNextShot(-1);
        next();
    }

    public void update() {
        if (index >= steps.size()) return;

        // plasa de siguranta: daca se termina timpul, direct la parcare
        if (!parkForced && autoTimer.seconds() > AutoConfig.PARK_BY_SECONDS && !steps.get(index).isPark()) {
            for (int i = index; i < steps.size(); i++) {
                if (steps.get(i).isPark()) {
                    parkForced = true;
                    stopMechanisms();
                    index = i - 1;
                    next();
                    return;
                }
            }
        }

        if (steps.get(index).update()) next();
    }

    public boolean done() { return index >= steps.size(); }

    private void next() {
        index++;
        stepTimer.reset();
        if (index < steps.size()) steps.get(index).start();
        else finish();
    }

    private void finish() {
        stopMechanisms();
        robot.follower.hold(robot.localizer.pose());
    }

    public void addTelemetry(Telemetry t) {
        String name = index < steps.size() ? steps.get(index).name() : "GATA";
        t.addData("Pas", "%d/%d  %s  (%.1f s)", Math.min(index + 1, steps.size()), steps.size(), name, stepTimer.seconds());
        t.addData("Timp", "%.1f s%s", autoTimer.seconds(), parkForced ? "   PARCARE FORTATA" : "");
        t.addData("Ultima tragere", lastShot);
        t.addData("Gata de tras", "tureta %s  flywheel %s",
                robot.shotController.isAimed() ? "DA" : "nu", robot.shotController.flywheelReady() ? "DA" : "nu");
        if (robot.intakeCtl != null) robot.intakeCtl.addTelemetry(t);
    }

    // ================================================================ ajutoare

    /** Tureta + flywheel spre cosul primei trageri de dupa pasul 'after' (ca sa fie gata cand ajunge acolo). */
    private void aimAtNextShot(int after) {
        for (int i = after + 1; i < steps.size(); i++) {
            if (steps.get(i) instanceof Shoot) {
                robot.shotController.setTarget(((Shoot) steps.get(i)).hive);
                return;
            }
        }
    }

    /** Linie dreapta de la pozitia curenta; heading-ul termina rotirea la 80% din drum. */
    private void followLine(Pose to) {
        Pose from = robot.localizer.pose();
        final double h0 = from.heading();
        final double dh = Math.toRadians(wrapDeg(Math.toDegrees(to.heading() - h0)));
        Path path = line(new Pose(from.x(), from.y(), h0), new Pose(to.x(), to.y(), h0 + dh))
                .heading((curve, s) -> h0 + dh * Math.min(1.0, s / 0.8));
        robot.follower.follow(path);
    }

    /** Inaintare lenta spre un punct, pastrand heading-ul (Pedro: strafe + = stanga, turn + = trigonometric). */
    private void driveToward(Pose target, double power) {
        Pose p = robot.localizer.pose();
        double h = p.heading();
        double dx = target.x() - p.x(), dy = target.y() - p.y();
        double fwd  =  dx * Math.cos(h) + dy * Math.sin(h);
        double left = -dx * Math.sin(h) + dy * Math.cos(h);
        double n = Math.max(Math.hypot(fwd, left), 1e-6);
        double errDeg = wrapDeg(Math.toDegrees(target.heading() - h));
        double turn = MathUtil.clamp(errDeg * 0.02, -0.3, 0.3);
        robot.follower.manual(new DrivePowers(power * fwd / n, power * left / n, turn));
    }

    private void stopDrive() { robot.follower.manual(new DrivePowers(0.0, 0.0, 0.0)); }

    /** Tragere: transferul, intake-ul si gate-ul le comanda state machine-ul. */
    private void feed(boolean on) {
        if (robot.intakeCtl != null) {
            robot.intakeCtl.setFeeding(on);
            robot.intakeCtl.requestIntake(on);
        }
    }

    private void stopMechanisms() {
        feed(false);
        if (robot.shooterGate != null) robot.shooterGate.close();
        if (robot.ramp != null) robot.ramp.stow();
    }

    // ================================================================ pasi

    private class DriveTo implements Step {
        final Pose target;
        final boolean park;
        DriveTo(Pose target, boolean park) { this.target = target; this.park = park; }

        public String name()     { return park ? "PARCARE" : String.format("MERGE la (%.0f, %.0f)", target.x(), target.y()); }
        public boolean isPark()  { return park; }
        public void start() {
            if (park) stopMechanisms();
            followLine(target);
        }
        public boolean update() {
            double s = stepTimer.seconds();
            boolean end = s > 0.1 && (robot.follower.atParametricEnd() || s > AutoConfig.MOVE_TIMEOUT_SECONDS);
            if (end) robot.follower.hold(target);   // tine pozitia (ex. daca e impins in timpul tragerii)
            return end;
        }
    }

    private class Shoot implements Step {
        final Vector2D hive;
        boolean feeding = false;
        final ElapsedTime feedTimer = new ElapsedTime();
        Shoot(Vector2D hive) { this.hive = hive; }

        public String name() { return feeding ? "TRAGE (alimentare)" : "TRAGE (asteapta aim / flywheel)"; }
        public void start() {
            feeding = false;
            robot.shotController.setTarget(hive);   // tureta + viteza flywheel-ului pt cosul asta
            if (robot.shooterGate != null) robot.shooterGate.open();
        }
        public boolean update() {
            if (!feeding) {
                boolean ready = robot.shotController.readyToShoot();
                boolean timeout = stepTimer.seconds() > AutoConfig.SHOT_PREPARE_TIMEOUT;
                if (ready || timeout) {
                    feeding = true;
                    feedTimer.reset();
                    lastShot = ready ? "tras" : "tras FORTAT (aim/flywheel nu erau gata)";
                    feed(true);
                }
                return false;
            }
            if (feedTimer.seconds() >= AutoConfig.SHOT_FEED_SECONDS) {
                feed(false);
                if (robot.shooterGate != null) robot.shooterGate.close();
                aimAtNextShot(index);   // tureta pleaca deja spre urmatoarea tinta
                return true;
            }
            return false;
        }
    }

    private class Collect implements Step {
        final Pose approach, in;
        int phase = 0;
        final ElapsedTime phaseTimer = new ElapsedTime();
        Collect(Pose approach, Pose in) { this.approach = approach; this.in = in; }

        public String name() {
            return phase == 0 ? "FLOARE: apropiere" : phase == 1 ? "FLOARE: intra" : "FLOARE: colecteaza";
        }
        public void start() {
            phase = 0;
            if (robot.ramp != null)      robot.ramp.deploy();
            if (robot.intakeCtl != null) robot.intakeCtl.requestIntake(true);   // se opreste singur la FULL (4)
            followLine(approach);
        }
        public boolean update() {
            if (phase == 0) {
                double s = stepTimer.seconds();
                if (s > 0.1 && (robot.follower.atParametricEnd() || s > AutoConfig.MOVE_TIMEOUT_SECONDS)) {
                    phase = 1;
                    phaseTimer.reset();
                }
                return false;
            }
            if (phase == 1) {
                Pose p = robot.localizer.pose();
                boolean reached = Math.hypot(in.x() - p.x(), in.y() - p.y()) <= 1.5
                        || phaseTimer.seconds() > AutoConfig.COLLECT_TIMEOUT_SECONDS;
                if (!reached) {
                    driveToward(in, AutoConfig.COLLECT_POWER);
                } else {
                    stopDrive();
                    phase = 2;
                    phaseTimer.reset();
                }
                return false;
            }
            stopDrive();
            if (phaseTimer.seconds() >= AutoConfig.COLLECT_EXTRA_SECONDS) {
                if (robot.ramp != null) robot.ramp.stow();
                return true;   // cererea de intake ramane pana la tragere; state machine-ul il opreste la FULL
            }
            return false;
        }
    }

    private class WaitUntil implements Step {
        final double t;
        WaitUntil(double t) { this.t = t; }
        public String name()    { return String.format("ASTEAPTA pana la %.1f s", t); }
        public void start()     { robot.follower.hold(robot.localizer.pose()); }
        public boolean update() { return autoTimer.seconds() >= t; }
    }
}