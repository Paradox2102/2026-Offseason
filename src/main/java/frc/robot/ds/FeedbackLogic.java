package frc.robot.ds;

/**
 * What the driver's gamepad should feel and show, from the robot's state. No hardware here, so it
 * can be tested with a fake clock ({@link DriverFeedback} applies it to the gamepad).
 *
 * <ul>
 *   <li>A short light rumble when the robot first gets its field position (vision or auto start).
 *   <li>A short light rumble when the shot becomes ready while the driver holds the shoot trigger.
 *   <li>A strong 0.5 s rumble when the trench alert comes on (the robot does not fit).
 *   <li>Light: red = no field position, yellow = position but no shot ready, green = shot ready.
 * </ul>
 * Nothing while disabled.
 */
public class FeedbackLogic {
    public static final double kShortPulse = 0.2;
    public static final double kLight = 0.5;
    public static final double kStrongPulse = 0.5;
    public static final double kStrong = 1.0;

    public enum Light {
        OFF(0, 0, 0), RED(255, 0, 0), YELLOW(255, 160, 0), GREEN(0, 255, 0);

        public final int r;
        public final int g;
        public final int b;

        Light(int r, int g, int b) {
            this.r = r;
            this.g = g;
            this.b = b;
        }
    }

    /** The robot state the feedback reads. */
    public record Inputs(boolean enabled, boolean hasFieldPose, boolean shootHeld, boolean shotReady,
                         boolean trenchAlert) {}

    /** What to send to the gamepad. */
    public record Outputs(double rumble, Light light) {}

    private boolean m_lastPose = false;
    private boolean m_lastReady = false;
    private boolean m_lastTrench = false;
    private boolean m_first = true;
    private double m_lightUntil = Double.NEGATIVE_INFINITY;
    private double m_strongUntil = Double.NEGATIVE_INFINITY;

    public Outputs update(double now, Inputs in) {
        boolean readyToShoot = in.shootHeld() && in.shotReady();
        if (!m_first) {
            if (in.hasFieldPose() && !m_lastPose) {
                m_lightUntil = now + kShortPulse;
            }
            if (readyToShoot && !m_lastReady) {
                m_lightUntil = now + kShortPulse;
            }
            if (in.trenchAlert() && !m_lastTrench) {
                m_strongUntil = now + kStrongPulse;
            }
        }
        m_first = false;
        m_lastPose = in.hasFieldPose();
        m_lastReady = readyToShoot;
        m_lastTrench = in.trenchAlert();

        if (!in.enabled()) {
            return new Outputs(0, Light.OFF);
        }
        double rumble = now < m_strongUntil ? kStrong : now < m_lightUntil ? kLight : 0;
        Light light = !in.hasFieldPose() ? Light.RED : in.shotReady() ? Light.GREEN : Light.YELLOW;
        return new Outputs(rumble, light);
    }
}
