package org.firstinspires.ftc.teamcode.utility;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Catches and records errors without stopping the OpMode.
 *
 * - First occurrence of an error: written to the robot log (with stack trace),
 *   shown as a Driver Station warning, and the driver's gamepad rumbles.
 * - Repeats of the same error are only counted, so the log isn't spammed every loop.
 * - showOnTelemetry() prints all errors at the top of telemetry every loop.
 */
public class ErrorReporter {
    private static final String TAG = "TeamCode";

    private static class Entry {
        final String source;
        final String message;
        final double firstSeen;
        int count = 1;

        Entry(String source, String message, double firstSeen) {
            this.source = source;
            this.message = message;
            this.firstSeen = firstSeen;
        }
    }

    private final Map<String, Entry> errors = new LinkedHashMap<>();
    private final ElapsedTime timer = new ElapsedTime();
    private final Telemetry telemetry;
    private final Gamepad alertGamepad; // may be null

    public ErrorReporter(Telemetry telemetry, Gamepad alertGamepad) {
        this.telemetry = telemetry;
        this.alertGamepad = alertGamepad;
    }

    /**
     * Runs the action; if it throws, the error is reported and false is returned.
     * Catches Exception only, never Error (OutOfMemoryError etc. should still crash).
     */
    public boolean run(String source, Runnable action) {
        try {
            action.run();
            return true;
        } catch (Exception e) {
            report(source, e);
            return false;
        }
    }

    public void report(String source, Exception e) {
        String message = e.getClass().getSimpleName()
                + (e.getMessage() != null ? ": " + e.getMessage() : "");
        if (record(source, message)) {
            RobotLog.ee(TAG, e, "[%s] %s", source, message);
        }
    }

    /** For problems that aren't exceptions (missing hardware, sensor out of range...). */
    public void report(String source, String message) {
        if (record(source, message)) {
            RobotLog.ee(TAG, "[%s] %s", source, message);
        }
    }

    /** @return true if this is the first time this exact error was seen. */
    private boolean record(String source, String message) {
        String key = source + "|" + message;
        Entry existing = errors.get(key);
        if (existing != null) {
            existing.count++;
            return false;
        }
        errors.put(key, new Entry(source, message, timer.seconds()));
        RobotLog.addGlobalWarningMessage("[%s] %s", source, message);
        if (alertGamepad != null) {
            try {
                alertGamepad.rumbleBlips(3);
            } catch (Exception ignored) {
                // never let error reporting itself cause an error
            }
        }
        return true;
    }

    /** Call every loop, before telemetry.update(), so errors stay at the top. */
    public void showOnTelemetry() {
        if (errors.isEmpty()) return;
        telemetry.addLine("!!! " + errors.size() + " ERROR(S) !!!");
        for (Entry e : errors.values()) {
            telemetry.addLine(String.format(Locale.ROOT,
                       "[%s] %s  (x%d, t=%.1fs)",
                    e.source, e.message, e.count, e.firstSeen));
        }
        telemetry.addLine("--------------------");
    }

    public boolean hasErrors() {
        return !errors.isEmpty();
    }

    public void clear() {
        errors.clear();
        RobotLog.clearGlobalWarningMsg();
    }
}
