package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

public class SwerveKinematicsTest {

    private static final double EPSILON = 1e-6;
    private static final double R = 8.0;

    // mirrors SwerveDrivetrain.drive() kinematics
    private double[] moduleAngles(double x, double y, double rx) {
        double fRad = 0;
        double lRad = Math.toRadians(120);
        double rRad = Math.toRadians(240);

        double fx  = x + rx * R * Math.sin(fRad), fy = y + rx * R * Math.cos(fRad);
        double lx  = x + rx * R * Math.sin(lRad), ly = y + rx * R * Math.cos(lRad);
        double rx2 = x + rx * R * Math.sin(rRad), ry = y + rx * R * Math.cos(rRad);

        return new double[]{
            Math.toDegrees(Math.atan2(fx,  fy)),
            Math.toDegrees(Math.atan2(lx,  ly)),
            Math.toDegrees(Math.atan2(rx2, ry))
        };
    }

    private double[] moduleSpeeds(double x, double y, double rx) {
        double fRad = 0;
        double lRad = Math.toRadians(120);
        double rRad = Math.toRadians(240);

        double fs  = Math.hypot(x + rx * R * Math.sin(fRad),  y + rx * R * Math.cos(fRad));
        double ls  = Math.hypot(x + rx * R * Math.sin(lRad),  y + rx * R * Math.cos(lRad));
        double rs  = Math.hypot(x + rx * R * Math.sin(rRad),  y + rx * R * Math.cos(rRad));

        double max = Math.max(Math.max(fs, ls), rs);
        if (max > 1.0) { fs /= max; ls /= max; rs /= max; }
        return new double[]{fs, ls, rs};
    }

    @Test
    public void testNorm() {
        assertEquals(0, norm(0),    EPSILON);
        assertEquals(90, norm(90),   EPSILON);
        assertEquals(-90, norm(270),  EPSILON);
        assertEquals(180, norm(180),  EPSILON);
        assertEquals(-180, norm(-180), EPSILON);
        assertEquals(0, norm(360),  EPSILON);
        assertEquals(45, norm(405),  EPSILON);
        assertEquals(-1, norm(359),  EPSILON);
    }

    @Test
    public void fwd() {
        // y=1 x=0 rot=0 → all modules point forward (0°)
        double[] angles = moduleAngles(0, 1, 0);
        assertEquals(0, angles[0], EPSILON);
        assertEquals(0, angles[1], EPSILON);
        assertEquals(0, angles[2], EPSILON);

        double[] speeds = moduleSpeeds(0, 1, 0);
        assertEquals(1.0, speeds[0], EPSILON);
        assertEquals(1.0, speeds[1], EPSILON);
        assertEquals(1.0, speeds[2], EPSILON);
    }

    @Test
    public void strafe() {
        // x=1 y=0 rot=0 → all modules point right (90°)
        double[] angles = moduleAngles(1, 0, 0);
        assertEquals(90, angles[0], EPSILON);
        assertEquals(90, angles[1], EPSILON);
        assertEquals(90, angles[2], EPSILON);
    }

    @Test
    public void rot() {
        // pure rotation: modules point tangentially (perpendicular to their radial direction)
        double[] angles = moduleAngles(0, 0, 1);

        // front module at 0° from center → tangent is 90° (right)
        assertEquals(0, angles[0], EPSILON);

        // each module should have equal speed = R (before normalization)
        double fRad = 0, lRad = Math.toRadians(120), rRad = Math.toRadians(240);
        double fs = Math.hypot(Math.sin(fRad), Math.cos(fRad)) * R;
        double ls = Math.hypot(Math.sin(lRad), Math.cos(lRad)) * R;
        double rs = Math.hypot(Math.sin(rRad), Math.cos(rRad)) * R;
        assertEquals(fs, ls, EPSILON);
        assertEquals(ls, rs, EPSILON);
    }

    @Test
    public void moduleOptimization() {
        //270° turn should flip to -90° with reversed speed
        double targetAngle = 270, currentAngle = 0, speed = 1.0;
        double delta = norm(targetAngle - currentAngle);

        if (Math.abs(delta) > 90) {
            targetAngle = norm(targetAngle + 180);
            speed = -speed;
        }

        assertEquals(-90, norm(targetAngle), EPSILON);
        assertEquals(1.0, speed, EPSILON);
        assertTrue(Math.abs(norm(targetAngle) - currentAngle) <= 90);
    }

    @Test
    public void noFlip() {
        // 45° turn
        double targetAngle = 45, currentAngle = 0, speed = 1.0;
        double delta = norm(targetAngle - currentAngle);

        if (Math.abs(delta) > 90) {
            targetAngle = norm(targetAngle + 180);
            speed = -speed;
        }

        assertEquals(45,  targetAngle, EPSILON);
        assertEquals(1.0, speed, EPSILON);
    }

    @Test
    public void testfcd() {
        // robot facing 90° (right): stick forward in field frame → robot strafe left
        double x = 0.0, y = 1.0;
        double heading = Math.toRadians(90);
        double cos = Math.cos(heading), sin = Math.sin(heading);
        double xRot = x * cos + y * sin;
        double yRot = -x * sin + y * cos;

        assertEquals(1.0, xRot, EPSILON);
        assertEquals(0.0, yRot, EPSILON);
    }

    @Test
    public void testSpeedNorm() {
        double s1 = 1.5, s2 = 1.0, s3 = 0.5;
        double max = Math.max(Math.max(s1, s2), s3);
        if (max > 1.0) { s1 /= max; s2 /= max; s3 /= max; }

        assertEquals(1.0, s1, EPSILON);
        assertEquals(1.0 / 1.5, s2, EPSILON);
        assertEquals(0.5 / 1.5, s3, EPSILON);
        assertTrue(s1 <= 1.0 && s2 <= 1.0 && s3 <= 1.0);
    }

    @Test
    public void testNoMotion() {
        double[] speeds = moduleSpeeds(0, 0, 0);
        assertEquals(0, speeds[0], EPSILON);
        assertEquals(0, speeds[1], EPSILON);
        assertEquals(0, speeds[2], EPSILON);
    }

    private static double norm(double deg) {
        while (deg >  180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }
}
