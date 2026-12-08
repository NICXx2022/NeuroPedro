package org.firstinspires.ftc.teamcode.utility;

import static org.firstinspires.ftc.teamcode.utility.MathUtil.clamp;

/**
 * General PIDF controller.
 * output = kP * error + kI * integral(error) + kD * d(error)/dt + kF * target
 * Call calculate() once per loop.
 */
public class PIDFController {
    private PIDFCoefficients coeffs;

    private double minOutput = -1, maxOutput = 1;
    private double maxIntegral = Double.POSITIVE_INFINITY;
    private double derivativeFilter = 0;
    private double tolerance = 0;

    private double integral, derivative, error;
    private double lastMeasurement;
    private long lastTimeNanos;
    private boolean firstRun = true;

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
    public PIDFController setMaxIntegral(double maxIntegralOutput) {
        maxIntegral = Math.abs(maxIntegralOutput);
        return this;
    }
    public PIDFController setDerivativeFilter(double alpha) {
        derivativeFilter = clamp(alpha, 0, 0.99);
        return this;
    }
    public PIDFController setTolerance(double tolerance) {
        this.tolerance = Math.abs(tolerance);
        return this;
    }

    public double calculate(double target, double measurement) {
        long now = System.nanoTime();
        double dt = firstRun ? 0.0 : (now - lastTimeNanos) / 1e9;   // prima rulare: fara dt valid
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