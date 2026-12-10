package org.firstinspires.ftc.teamcode.utility;

import static androidx.core.math.MathUtils.clamp;

/**
 * General PIDFS controller (PIDF + static friction).
 *
 * output = kP * error + kI * integral(error) + kD * d(error)/dt + kF * target + kS * sign
 *
 * - Derivative is taken on the measurement, so changing the target doesn't cause a spike.
 * - Optional low-pass filter on the derivative (useful for noisy velocity readings).
 * - Anti-windup: integral is clamped and stops growing while the output is saturated.
 * - kS: constant push to overcome friction.
 *     FrictionSign.ERROR  -> sign of the error  (position control: turret, lift, arm)
 *     FrictionSign.TARGET -> sign of the target (velocity control: flywheel)
 *   Within the static deadband (position mode) kS is off, to avoid chattering around the target.
 *   Optional smoothing ramps kS in with tanh instead of a hard jump.
 *
 * Call calculate() once per loop.
 */
public class PIDFSController {

    public enum FrictionSign { ERROR, TARGET }

    private PIDFSCoefficients coeffs;

    private double minOutput = -1, maxOutput = 1;
    private double maxIntegral = Double.POSITIVE_INFINITY; // limit on kI * integral
    private double derivativeFilter = 0;                   // 0 = no filtering, 0.9 = heavy
    private double tolerance = 0;

    private FrictionSign frictionSign = FrictionSign.ERROR;
    private double staticDeadband = 0;    // |error| below this -> no kS (ERROR mode)
    private double staticSmoothing = 0;   // 0 = hard signum, >0 = tanh(error / smoothing)

    private double integral, derivative, error;
    private double lastMeasurement;
    private long lastTimeNanos;
    private boolean firstRun = true;

    // last terms, for telemetry / tuning
    private double pTerm, iTerm, dTerm, fTerm, sTerm;

    // ---------------------------------------------------------------- construction

    public PIDFSController(double kP, double kI, double kD, double kF, double kS) {
        setCoefficients(kP, kI, kD, kF, kS);
    }
    public PIDFSController(double kP, double kI, double kD, double kF) {
        this(kP, kI, kD, kF, 0);
    }
    public PIDFSController(PIDFSCoefficients coefficients) {
        setCoefficients(coefficients);
    }

    public void setCoefficients(double kP, double kI, double kD, double kF, double kS) {
        coeffs = new PIDFSCoefficients(kP, kI, kD, kF, kS);
    }
    public void setCoefficients(double kP, double kI, double kD, double kF) {
        coeffs = new PIDFSCoefficients(kP, kI, kD, kF, 0.0);
    }
    public void setCoefficients(PIDFSCoefficients coefficients) {
        coeffs = coefficients;
    }
    // ---------------------------------------------------------------- options

    public PIDFSController setOutputLimits(double min, double max) {
        minOutput = min;
        maxOutput = max;
        return this;
    }
    /** Max contribution of the integral term to the output (same units as the output). */
    public PIDFSController setMaxIntegral(double maxIntegralOutput) {
        maxIntegral = Math.abs(maxIntegralOutput);
        return this;
    }
    /** 0..1, how much of the previous derivative to keep. Try 0.5-0.8 for velocity. */
    public PIDFSController setDerivativeFilter(double alpha) {
        derivativeFilter = Math.max(0, Math.min(alpha, 0.99));
        return this;
    }
    public PIDFSController setTolerance(double tolerance) {
        this.tolerance = Math.abs(tolerance);
        return this;
    }
    /** ERROR for position control (default), TARGET for velocity control. */
    public PIDFSController setFrictionSign(FrictionSign sign) {
        frictionSign = sign;
        return this;
    }
    /** ERROR mode: no kS while |error| is below this. Usually about your tolerance. */
    public PIDFSController setStaticDeadband(double deadband) {
        staticDeadband = Math.abs(deadband);
        return this;
    }
    /** ERROR mode: ramp kS in as tanh(error / smoothing) instead of a hard jump. 0 = off. */
    public PIDFSController setStaticSmoothing(double smoothing) {
        staticSmoothing = Math.abs(smoothing);
        return this;
    }

    // ---------------------------------------------------------------- main

    public double calculate(double target, double measurement) {
        long now = System.nanoTime();
        // first call (or after reset): no valid previous time -> dt = 0
        double dt = firstRun ? 0 : (now - lastTimeNanos) / 1e9;
        lastTimeNanos = now;

        error = target - measurement;

        if (!firstRun && dt > 0) {
            double rawDerivative = -(measurement - lastMeasurement) / dt;
            derivative = derivativeFilter * derivative + (1 - derivativeFilter) * rawDerivative;
        }
        lastMeasurement = measurement;
        firstRun = false;

        pTerm = coeffs.kP() * error;
        dTerm = coeffs.kD() * derivative;
        fTerm = coeffs.kF() * target;
        sTerm = calculateStaticTerm(target);

        double newIntegral = integral + error * dt;
        double newITerm = clamp(coeffs.kI() * newIntegral, -maxIntegral, maxIntegral);
        double unclamped = pTerm + newITerm + dTerm + fTerm + sTerm;
        double output = clamp(unclamped, minOutput, maxOutput);

        // anti-windup: only accept the new integral if it isn't pushing further into saturation
        boolean saturated = output != unclamped;
        if (!saturated || Math.signum(error) != Math.signum(unclamped)) {
            integral = (coeffs.kI() != 0) ? newITerm / coeffs.kI() : 0;
            iTerm = newITerm;
        }

        return clamp(pTerm + iTerm + dTerm + fTerm + sTerm, minOutput, maxOutput);
    }

    private double calculateStaticTerm(double target) {
        if (coeffs.kS() == 0) return 0;

        if (frictionSign == FrictionSign.TARGET) {
            // velocity control: friction opposes the direction we want to spin
            return coeffs.kS() * Math.signum(target);
        }

        // position control: push toward the target, but not inside the deadband
        if (Math.abs(error) <= staticDeadband) return 0;
        if (staticSmoothing > 0) return coeffs.kS() * Math.tanh(error / staticSmoothing);
        return coeffs.kS() * Math.signum(error);
    }

    // ---------------------------------------------------------------- state

    public boolean atTarget() {
        return !firstRun && Math.abs(error) <= tolerance;
    }
    /** Clears integral and derivative history. Call when (re)enabling the controller. */
    public void reset() {
        integral = 0;
        derivative = 0;
        error = 0;
        pTerm = iTerm = dTerm = fTerm = sTerm = 0;
        firstRun = true;
    }
    public double getError() { return error; }
    public double getP()     { return pTerm; }
    public double getI()     { return iTerm; }
    public double getD()     { return dTerm; }
    public double getF()     { return fTerm; }
    public double getS()     { return sTerm; }
    public double getKS()    { return coeffs.kS(); }
}
