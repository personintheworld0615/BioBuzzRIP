
package org.firstinspires.ftc.teamcode.Util;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class PIDFController {

    private double kP;
    private double kI;
    private double kF;

    private double integral = 0;

    private double maxIntegral = 0.20;

    private final ElapsedTime timer = new ElapsedTime();

    private double lastTarget = 0;

    public PIDFController(
            double kP,
            double kI,
            double kF
    ) {
        this.kP = kP;
        this.kI = kI;
        this.kF = kF;

        timer.reset();
    }

    public double calculate(double currentRPM, double targetRPM) {

        double dt = timer.seconds();
        timer.reset();

        if (dt <= 0 || dt > 0.1) {
            dt = 0.02;
        }

        // Reset integral when target changes significantly
        if (Math.abs(targetRPM - lastTarget) > 100) {
            integral = 0;
        }

        lastTarget = targetRPM;

        // Calculate error
        double error = targetRPM - currentRPM;

        // Feedforward + proportional
        double p = kP * error;
        double f = kF * targetRPM;

        // Candidate integral
        double candidateIntegral =
                integral + kI * error * dt;

        candidateIntegral = Range.clip(
                candidateIntegral,
                -maxIntegral,
                maxIntegral
        );

        // Check whether integration pushes output further
        // into saturation
        double candidateOutput =
                p + f + candidateIntegral;

        if (!((candidateOutput > 1 && error > 0) ||
                (candidateOutput < 0 && error < 0))) {

            integral = candidateIntegral;
        }

        // Final output
        double output = p + f + integral;

        return Range.clip(output, 0, 1);
    }

    public void setCoefficients(
            double kP,
            double kI,
            double kF
    ) {
        this.kP = kP;
        this.kI = kI;
        this.kF = kF;
    }

    public void setMaxIntegral(double maxIntegral) {
        this.maxIntegral = Math.abs(maxIntegral);
    }

    public void reset() {
        integral = 0;
        lastTarget = 0;
        timer.reset();
    }

    public double calculateUnclipped(double currentRPM, double targetRPM) {

        double dt = timer.seconds();
        timer.reset();

        if (dt <= 0 || dt > 0.1) {
            dt = 0.02;
        }

        if (Math.abs(targetRPM - lastTarget) > 100) {
            integral = 0;
        }

        lastTarget = targetRPM;

        double error = targetRPM - currentRPM;

        double p = kP * error;
        double f = kF * targetRPM;

        double candidateIntegral =
                integral + kI * error * dt;

        candidateIntegral = Range.clip(
                candidateIntegral,
                -maxIntegral,
                maxIntegral
        );

        double candidateOutput =
                p + f + candidateIntegral;

        if (!((candidateOutput > 1 && error > 0) ||
                (candidateOutput < 0 && error < 0))) {

            integral = candidateIntegral;
        }

        return p + f + integral;
    }


    public double getIntegral() {
        return integral;
    }
}
