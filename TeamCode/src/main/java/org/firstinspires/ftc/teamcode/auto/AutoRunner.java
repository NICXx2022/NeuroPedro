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
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.StorageConfig;
import org.firstinspires.ftc.teamcode.utility.MathUtil;

import java.util.ArrayList;
import java.util.List;

/**
 * Ruleaza o lista de pasi, unul dupa altul. Coordonatele se dau pentru ROSU; daca blue == true
 * se oglindesc fata de centrul terenului. Dupa PARK_BY_SECONDS sare direct la parcare.
 * Tureta + flywheel: prin robot.shotController (urmaresc mereu tinta; viteza flywheel-ului vine din distanta).
 * Intake, gate de la intake, transfer: DOAR prin robot.intakeCtl. Gate-ul turetei: doar cat se trage.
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
        if (robot.intakeCtl != null) robot.intakeCtl.setAlliance(blue);
        if (robot.shooterGate != null) robot.shooterGate.close();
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

    private int ballsInside() { return robot.storage != null ? robot.storage.insideCount() : -1; }

    /** Linie dreapta de la pozitia curenta; heading-ul termina rotirea la 80% din drum. */
    private void followLine(Pose to) {
        Pose from = robot.localizer.pose();
        final double h0 = from.heading();
        final double dh = Math.toRadians(wrapDeg(Math.toDegrees(to.heading() - h0)));
        Path path = line(new Pose(from.x(), from.y(), h0), new Pose(to.x(), to.y(), h0 + dh))
                .heading((curve, s) -> h0 + dh * Math.min(1.0, s / 0.8));
        robot.follower.follow(path);
    }

    /**
     * Impinge in floare cu heading-ul oscilant stanga-dreapta (wiggle).
     * towardTarget = true: merge spre punctul 'target'; false: doar impinge inainte cu 'power'.
     * Pedro: strafe + = stanga, turn + = trigonometric.
     */
    private void pushWithWiggle(Pose target, double power, boolean towardTarget, double t) {
        Pose p = robot.localizer.pose();
        double h = p.heading();
        double fwd, left;
        if (towardTarget) {
            double dx = target.x() - p.x(), dy = target.y() - p.y();
            double f =  dx * Math.cos(h) + dy * Math.sin(h);
            double l = -dx * Math.sin(h) + dy * Math.cos(h);
            double n = Math.max(Math.hypot(f, l), 1e-6);
            fwd  = power * f / n;
            left = power * l / n;
        } else {
            fwd  = power;
            left = 0.0;
        }
        double w = Math.sin(2.0 * Math.PI * AutoConfig.WIGGLE_HZ * t);
        double wantedDeg = Math.toDegrees(target.heading()) + AutoConfig.WIGGLE_DEG * w;
        double errDeg = wrapDeg(wantedDeg - Math.toDegrees(h));
        double turn = MathUtil.clamp(errDeg * AutoConfig.WIGGLE_KP, -AutoConfig.WIGGLE_MAX_TURN, AutoConfig.WIGGLE_MAX_TURN);
        left += AutoConfig.WIGGLE_STRAFE_POWER * w;
        robot.follower.manual(new DrivePowers(fwd, left, turn));
    }

    private void stopDrive() { robot.follower.manual(new DrivePowers(0.0, 0.0, 0.0)); }

    /** Tragere: transferul (si intake-ul, ca sa impinga) prin state machine. */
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

    /** Merge in linie dreapta. Gata cand: Pedro zice ca a terminat, SAU e la DRIVE_DONE_TOLERANCE_IN de tinta, SAU timeout. */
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
            Pose p = robot.localizer.pose();
            boolean close = Math.hypot(target.x() - p.x(), target.y() - p.y()) <= AutoConfig.DRIVE_DONE_TOLERANCE_IN;
            boolean end = s > 0.1 && (robot.follower.atParametricEnd() || close || s > AutoConfig.MOVE_TIMEOUT_SECONDS);
            if (end) robot.follower.hold(target);   // tine pozitia (ex. daca e impins in timpul tragerii)
            return end;
        }
    }

    /** Asteapta tureta (+ flywheel daca e cerut) -> deschide gate-ul turetei -> alimenteaza pana robotul e gol. */
    private class Shoot implements Step {
        final Vector2D hive;
        int phase = 0;                    // 0 = asteapta, 1 = deschide gate-ul, 2 = alimenteaza
        final ElapsedTime phaseTimer = new ElapsedTime();
        final ElapsedTime emptyTimer = new ElapsedTime();
        boolean wasEmpty = false;
        Shoot(Vector2D hive) { this.hive = hive; }

        public String name() {
            return phase == 0 ? "TRAGE (asteapta tintirea)" : phase == 1 ? "TRAGE (deschide gate)" : "TRAGE (alimentare)";
        }
        public void start() {
            phase = 0;
            phaseTimer.reset();
            robot.shotController.setTarget(hive);   // tureta + viteza flywheel-ului pt cosul asta
        }
        public boolean update() {
            if (phase == 0) {
                boolean aimed = robot.shotController.isAimed();
                boolean flyOk = !AutoConfig.REQUIRE_FLYWHEEL_READY || robot.shotController.flywheelReady();
                boolean ready = aimed && flyOk;
                boolean timeout = phaseTimer.seconds() > AutoConfig.SHOT_PREPARE_TIMEOUT;
                if (ready || timeout) {
                    lastShot = ready ? "tras" : "tras FORTAT (tureta/flywheel nu erau gata)";
                    if (robot.shooterGate != null) robot.shooterGate.open();
                    phase = 1;
                    phaseTimer.reset();
                }
                return false;
            }
            if (phase == 1) {
                if (phaseTimer.seconds() >= AutoConfig.SHOT_GATE_OPEN_SECONDS) {
                    feed(true);
                    phase = 2;
                    phaseTimer.reset();
                    wasEmpty = false;
                }
                return false;
            }
            // phase 2: alimenteaza pana senzorii arata robotul gol (+ putina marja), sau pana la limita
            boolean empty = ballsInside() == 0;
            if (empty && !wasEmpty) emptyTimer.reset();
            wasEmpty = empty;
            boolean done = (empty && emptyTimer.seconds() >= AutoConfig.SHOT_EMPTY_EXTRA_SECONDS)
                    || phaseTimer.seconds() >= AutoConfig.SHOT_FEED_SECONDS;
            if (done) {
                feed(false);
                if (robot.shooterGate != null) robot.shooterGate.close();
                aimAtNextShot(index);   // tureta pleaca deja spre urmatoarea tinta
                return true;
            }
            return false;
        }
    }

    /**
     * Apropiere -> intra incet in floare cu wiggle -> mai impinge putin cu wiggle.
     * Se termina cand: are 4 bile, SAU nu mai intra nimic de COLLECT_IDLE_SECONDS (dupa macar o bila), SAU timeout.
     */
    private class Collect implements Step {
        final Pose approach, in;
        int phase = 0;
        int lastCount = 0;
        boolean gotOne = false;
        final ElapsedTime phaseTimer = new ElapsedTime();
        final ElapsedTime sinceNewBall = new ElapsedTime();
        Collect(Pose approach, Pose in) { this.approach = approach; this.in = in; }

        public String name() {
            return phase == 0 ? "FLOARE: apropiere" : phase == 1 ? "FLOARE: intra (wiggle)" : "FLOARE: colecteaza (wiggle)";
        }
        public void start() {
            phase = 0;
            lastCount = Math.max(0, ballsInside());
            gotOne = false;
            sinceNewBall.reset();
            if (robot.ramp != null)      robot.ramp.deploy();
            if (robot.intakeCtl != null) robot.intakeCtl.requestIntake(true);   // se opreste singur la 4
            followLine(approach);
        }
        private boolean finish() {
            stopDrive();
            if (robot.ramp != null) robot.ramp.stow();
            return true;   // cererea de intake ramane pana la tragere; state machine-ul il opreste la 4
        }
        public boolean update() {
            int count = ballsInside();
            if (count > lastCount) { gotOne = true; sinceNewBall.reset(); }
            lastCount = Math.max(lastCount, count);
            boolean full  = count >= StorageConfig.MAX_CONTROLLED;
            boolean empty = gotOne && sinceNewBall.seconds() >= AutoConfig.COLLECT_IDLE_SECONDS;   // floarea s-a golit

            if (phase == 0) {
                double s = stepTimer.seconds();
                Pose p = robot.localizer.pose();
                boolean close = Math.hypot(approach.x() - p.x(), approach.y() - p.y()) <= AutoConfig.DRIVE_DONE_TOLERANCE_IN;
                if (s > 0.1 && (robot.follower.atParametricEnd() || close || s > AutoConfig.MOVE_TIMEOUT_SECONDS)) {
                    phase = 1;
                    phaseTimer.reset();
                }
                return false;
            }
            if (full || empty) return finish();

            if (phase == 1) {
                Pose p = robot.localizer.pose();
                boolean reached = Math.hypot(in.x() - p.x(), in.y() - p.y()) <= 1.5
                        || phaseTimer.seconds() > AutoConfig.COLLECT_TIMEOUT_SECONDS;
                if (!reached) {
                    pushWithWiggle(in, AutoConfig.COLLECT_POWER, true, phaseTimer.seconds());
                    return false;
                }
                phase = 2;
                phaseTimer.reset();
            }
            // phase 2: sta in floare, impinge usor si da wiggle
            if (phaseTimer.seconds() >= AutoConfig.COLLECT_EXTRA_SECONDS) return finish();
            pushWithWiggle(in, AutoConfig.COLLECT_PUSH_POWER, false, phaseTimer.seconds());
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