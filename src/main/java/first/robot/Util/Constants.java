package first.robot.Util;

import static org.wpilib.units.Units.RadiansPerSecond;

import static org.wpilib.units.Units.MetersPerSecond;

import static org.wpilib.units.Units.RotationsPerSecond;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Units;

import first.robot.generated.TunerConstants;

public class Constants {
   
    public static class VisionConstants {
        // CAD cambrea 1: back left corner, looks back and right
        public static final Rotation3d backLeftRotation = camRotation(-17.3, -30.0, -148.0);
        public static final Translation3d backLeftPosition = camPosition(-11.53, 10.05, 8.69, backLeftRotation);
        // CAD cambrea 2: back right corner, looks back and left
        public static final Rotation3d sideRightRotation = camRotation(-2.1, -25.0, 148.0);
        public static final Translation3d sideRightPosition = camPosition(-11.44 + 1.375, -9.09 -7.375, 16.22, sideRightRotation);
        // CAD cambrea 4: left side, looks left
        // public static final Rotation3d sideLeftRotation = camRotation(-8.9, -30.0, 65.0);
        // public static final Translation3d sideLeftPosition = camPosition(-0.80, 13.01, 9.13, sideLeftRotation);
        // // CAD cambrea 3: right side, looks right
        // public static final Rotation3d sideRightRotation = camRotation(-11.1, -25.0, -65.0);
        // public static final Translation3d sideRightPosition = camPosition(-11.43, -12.73, 16.18, sideRightRotation);

        /** CAD angles are in degrees; Rotation3d wants radians. */
        private static Rotation3d camRotation(double rollDeg, double pitchDeg, double yawDeg) {
            return new Rotation3d(Units.degreesToRadians(rollDeg), Units.degreesToRadians(pitchDeg), Units.degreesToRadians(yawDeg));
        }
        
        /**
         * The CAD numbers (inches) are the camera part's origin, 0.98 in behind the lens front.
         * Move half of that along the lens axis, close to where the lens takes its picture from.
         */
        private static Translation3d camPosition(double xIn, double yIn, double zIn, Rotation3d rotation) {
            Translation3d alongLens = new Translation3d(Units.inchesToMeters(0.49), 0, 0).rotateBy(rotation);
            return new Translation3d(Units.inchesToMeters(xIn), Units.inchesToMeters(yIn), Units.inchesToMeters(zIn)).plus(alongLens);
        }


        public static final Vector<N3> k_visionBaseSDev = VecBuilder.fill(15, 15, 15);
        public static final Vector<N3> k_multiTagSDev = VecBuilder.fill(.5, .5, .5);

        public static final int[] ignoreTagList = {};

    }

    public static class DrivetrainConstants {

        public static final double k_alignP = 0.6;
        public static final double k_alignI = 0;
        public static final double k_alignD = 0.02;

        public static final double k_rotateP = 0.47;
        public static final double k_rotateI = 0.0;
        public static final double k_rotateD = 0;

        /** Blue alliance sees forward as 0 degrees (toward red alliance wall) */
        public static final Rotation2d BLUE_ALLIANCE_FORWARD_DIRECTION = Rotation2d.ZERO;
        /** Red alliance sees forward as 180 degrees (toward blue alliance wall) */
        public static final Rotation2d RED_ALLIANCE_FORWARD_DIRECTION = Rotation2d.k180deg;

        public static final double MaxSpeed = 1.0 * 3.0;//TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
        public static final double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity
    }
    
}
