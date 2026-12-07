package org.firstinspires.ftc.teamcode.utility;

import static androidx.core.math.MathUtils.clamp;

/**
 * General PIDF controller.
 *
 * output = kP * error + kI * integral(error) + kD * d(error)/dt + kF * target
 *
 * - Derivative is taken on the measurement, so changing the target doesn't cause a spike.
 * - Optional low-pass filter on the derivative (useful for noisy velocity readings).
 * - Anti-windup: integral is clamped and stops growing while the output is saturated.
 *
 * Call calculate() once per loop.
 */
public class PIDFController {
    private PIDFCoefficients coeffs;

    private double minOutput = -1, maxOutput = 1;
    private double maxIntegral = Double.POSITIVE_INFINITY; // limit on kI * integral
    private double derivativeFilter = 0;                   // 0 = no filtering, 0.9 = heavy
    private double tolerance = 0;

    private double integral, derivative, error;
    private double lastMeasurement;
    private long lastTimeNanos;
    private boolean firstRun = true;

    // last terms, for telemetry / tuning
    private double pTerm, iTerm, dTerm, fTerm;

    public PIDFController(double kP, double kI, double kD, double kF) {
        setCoefficients(kP, kI, kD, kF);
    }
    public PIDFController(PIDFCoefficients coefficients) {
        setCoefficients(coefficients);
    }
    public void setCoefficients(double kP, double kI, double kD, double kF) {
        coeffs = new PIDFCoefficients(kP, kI, kD, kF);
    }
    public void setCoefficients(PIDFCoefficients coefficients) {
        coeffs = coefficients;
    }
    public PIDFController setOutputLimits(double min, double max) {
        minOutput = min;
        maxOutput = max;
        return this;
    }
    /** Max contribution of the integral term to the output (same units as the output). */
    public PIDFController setMaxIntegral(double maxIntegralOutput) {
        maxIntegral = Math.abs(maxIntegralOutput);
        return this;
    }
    /** 0..1, how much of the previous derivative to keep. Try 0.5-0.8 for velocity. */
    public PIDFController setDerivativeFilter(double alpha) {
        derivativeFilter = Math.max(0, Math.min(alpha, 0.99));
        return this;
    }
    public PIDFController setTolerance(double tolerance) {
        this.tolerance = Math.abs(tolerance);
        return this;
    }
    public double calculate(double target, double measurement) {
        long now = System.nanoTime();
        double dt = (now - lastTimeNanos) / 1e9;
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

        double newIntegral = integral + error * dt;
        double newITerm = clamp(coeffs.kI() * newIntegral, -maxIntegral, maxIntegral);
        double unclamped = pTerm + newITerm + dTerm + fTerm;
        double output = clamp(unclamped, minOutput, maxOutput);

        // anti-windup: only accept the new integral if it isn't pushing further into saturation
        boolean saturated = output != unclamped;
        if (!saturated || Math.signum(error) != Math.signum(unclamped)) {
            integral = (coeffs.kI() != 0) ? newITerm / coeffs.kI() : 0;
            iTerm = newITerm;
        }

        return clamp(pTerm + iTerm + dTerm + fTerm, minOutput, maxOutput);
    }
    public boolean atTarget() {
        return !firstRun && Math.abs(error) <= tolerance;
    }
    /** Clears integral and derivative history. Call when (re)enabling the controller. */
    public void reset() {
        integral = 0;
        derivative = 0;
        error = 0;
        pTerm = iTerm = dTerm = fTerm = 0;
        firstRun = true;
    }
    public double getError() { return error; }
    public double getP()     { return pTerm; }
    public double getI()     { return iTerm; }
    public double getD()     { return dTerm; }
    public double getF()     { return fTerm; }
}
