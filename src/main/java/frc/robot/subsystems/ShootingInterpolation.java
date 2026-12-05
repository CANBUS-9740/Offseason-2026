package frc.robot.subsystems;

import org.apache.commons.math3.analysis.UnivariateFunction;
import org.apache.commons.math3.analysis.interpolation.LinearInterpolator;

public class ShootingInterpolation {

    public static class FiringSolution {
        public final double angleDegrees;
        public final double speedRpm;

        public FiringSolution(double angleDegrees, double speedRpm) {
            this.angleDegrees = angleDegrees;
            this.speedRpm = speedRpm;
        }
    }

    private final UnivariateFunction angleFunction;
    private final UnivariateFunction speedFunction;

    public ShootingInterpolation() {
        double[] distances = new double[]{ 2.1, 2.4, 2.7, 3, 3.3, 3.6, 3.9, 4.2,4.5,4.8,5.1 };
        double[] angles = new double[]{ 0, 5, 10, 15, 20, 2, 5, 7,7 ,9,12};
        double[] speeds = new double[]{ 1500, 1500, 1500, 1500, 1500, 2000, 2000, 2000,2000,2000,2000 };

        LinearInterpolator interpolator = new LinearInterpolator();
        angleFunction = interpolator.interpolate(distances, angles);
        speedFunction = interpolator.interpolate(distances, speeds);
    }

    public FiringSolution getFiringSolution(double distance) {
        double angle = angleFunction.value(distance);
        double speed = speedFunction.value(distance);


        return new FiringSolution(angle, speed);
    }
}
