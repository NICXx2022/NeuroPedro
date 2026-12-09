package org.firstinspires.ftc.teamcode.utility;

public class PIDFSCoefficients {
    private double kP, kI, kD, kF, kS;
    public PIDFSCoefficients(double kP, double kI, double kD, double kF, double kS) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        this.kS = kS;
    }
    public double kP() { return kP; }
    public double kI() { return kI; }
    public double kD() { return kD; }
    public double kF() { return kF; }
    public double kS() { return kS; }
}
