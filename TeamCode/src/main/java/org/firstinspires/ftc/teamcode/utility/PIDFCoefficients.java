package org.firstinspires.ftc.teamcode.utility;

public class PIDFCoefficients {
    private double kP, kI, kD, kF;
    public PIDFCoefficients(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
    }
    public double kP() { return kP; }
    public double kI() { return kI; }
    public double kD() { return kD; }
    public double kF() { return kF; }
}
