// Zidan Harb - 11/30/2026

package org.firstinspires.ftc.teamcode.information.math;

public class VelocityCalculator {
    private static final double G = 9.81;
    private static final double ANGLE = Math.toRadians(82.001);
    private static final double WHEEL_DIAMETER = 0.072;
    private static final double MOTOR_MAX_RPM = 6000.0;

    public double calculateVelocity(double distance, double deltaHeight) {
        double cos = Math.cos(ANGLE);
        double tan = Math.tan(ANGLE);

        double denominator = 2 * cos * cos * (distance * tan - deltaHeight);

        if (denominator <= 0) return 0;

        return Math.sqrt(
                (G * distance * distance) / denominator
        );
    }

    public double calculateWheelRPM(double ballVelocity) {
        return (ballVelocity / (Math.PI * WHEEL_DIAMETER)) * 60;
    }

    public double calculateTPS(double wheelRPM, double ticksPerRevolution) {
        return (wheelRPM * ticksPerRevolution) / 60.0;
    }
}

/*
example use:

ShotCalculator calculator = new ShotCalculator();

double requiredVelocity = calculator.calculateVelocityInches(
    distanceToHive,
    targetHeight - shooterExitHeight
);

everything in inches

 */
