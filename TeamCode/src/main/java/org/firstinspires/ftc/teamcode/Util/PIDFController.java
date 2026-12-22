
package org.firstinspires.ftc.teamcode.Util;

import com.qualcomm.robotcore.util.Range;

public class PIDFController {

    private double kP;
    private double kF;

    public PIDFController(double kP, double kF) {
        this.kP = kP;
        this.kF = kF;
    }

    public double calculate(double currentRPM, double targetRPM) {
        double error = targetRPM - currentRPM;

        double p = kP * error;
        double f = kF * targetRPM;

        return Range.clip(p + f, 0, 1);
    }

    public void setCoefficients(double kP, double kF) {
        this.kP = kP;
        this.kF = kF;
    }
}
