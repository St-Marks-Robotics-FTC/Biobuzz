package org.firstinspires.ftc.teamcode.subsys.visionTools;

/**
 * Corrects a raw Limelight MegaTag1 botpose for the tilting HIVE. Pure math (no FTC SDK) so it can be
 * checked against limelight/vision_model.py:physics_fix on logged VisionTuner CSVs.
 *
 * <p>The camera rides on the HIVE, which rotates about a hinge line (Pedro y = pivotY, height pivotZ in the
 * Limelight frame, parallel to Pedro x). The Limelight assumes the camera is on a flat floor, so:
 * <ol>
 *   <li>the tilt is read from the up-vector of the reported orientation (independent of robot yaw),</li>
 *   <li>the position and the orientation are rotated by that tilt about the hinge (un-tilting),</li>
 *   <li>the position is pivoted about the seen tags so that the vision heading equals the heading the robot
 *       had when the picture was taken (the x error is -avgDist * heading error, corr -0.93 in the log),</li>
 *   <li>the camera offset and a constant field bias are subtracted.</li>
 * </ol>
 */
public final class VisionFix {
    private VisionFix() {}

    /** Calibration constants. All angles in radians, all lengths in inches. */
    public static final class Config {
        final double pivotY;          // Pedro y of the hinge line
        final double pivotZ;          // Limelight z of the hinge axis
        final double tiltOffsetRad;   // added to the measured tilt
        final double headingOffsetRad; // added to the un-tilted vision yaw
        final double lockK;           // 0 = trust vision yaw; 1 = fully trust the supplied robot heading
        final double cameraForward;   // camera offset from robot center, robot frame
        final double cameraLeft;
        final double biasX;           // constant field-frame error subtracted at the end
        final double biasY;

        public Config(double pivotY, double pivotZ, double tiltOffsetRad, double headingOffsetRad, double lockK,
                      double cameraForward, double cameraLeft, double biasX, double biasY) {
            this.pivotY = pivotY;
            this.pivotZ = pivotZ;
            this.tiltOffsetRad = tiltOffsetRad;
            this.headingOffsetRad = headingOffsetRad;
            this.lockK = lockK;
            this.cameraForward = cameraForward;
            this.cameraLeft = cameraLeft;
            this.biasX = biasX;
            this.biasY = biasY;
        }
    }

    public static final class Result {
        public final double x;        // Pedro inches, robot center
        public final double y;
        public final double heading;  // radians in (-pi, pi]; un-tilted vision yaw, same convention as raw yaw - pi/2
        public final double tilt;     // radians; positive = SCORING_UP side
        public final double zCheck;   // camera z after un-tilting; should be a constant, so its scatter flags bad frames

        Result(double x, double y, double heading, double tilt, double zCheck) {
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.tilt = tilt;
            this.zCheck = zCheck;
        }
    }

    static double tiltFromOrientation(double yaw, double pitch, double roll) {
        double upX = Math.cos(yaw) * Math.sin(pitch) * Math.cos(roll) + Math.sin(yaw) * Math.sin(roll);
        double upZ = Math.cos(pitch) * Math.cos(roll);
        return -Math.atan2(upX, upZ);
    }

    public static Result fix(Config c, double rawX, double rawY, double rawZ, double yaw, double pitch, double roll,
                             double avgTagDistance, double headingAtCapture) {
        double tilt = tiltFromOrientation(yaw, pitch, roll);
        double phi = tilt + c.tiltOffsetRad;
        double cosPhi = Math.cos(phi);
        double sinPhi = Math.sin(phi);

        double relY = rawY - c.pivotY;
        double relZ = rawZ - c.pivotZ;
        double y = c.pivotY + relY * cosPhi - relZ * sinPhi;
        double zCheck = relY * sinPhi + relZ * cosPhi;

        // first column of R, then rotated about the hinge by phi: its heading is the un-tilted robot yaw
        double r00 = Math.cos(yaw) * Math.cos(pitch);
        double r10 = Math.sin(yaw) * Math.cos(pitch);
        double r20 = -Math.sin(pitch);
        double visionHeading = normalize(Math.atan2(r10, cosPhi * r00 + sinPhi * r20) - Math.PI / 2 + c.headingOffsetRad);

        double x = rawX;
        double lockDistance = avgTagDistance * c.lockK;
        x += lockDistance * (Math.cos(visionHeading) - Math.cos(headingAtCapture));
        y += lockDistance * (Math.sin(visionHeading) - Math.sin(headingAtCapture));

        double cos = Math.cos(headingAtCapture);
        double sin = Math.sin(headingAtCapture);
        x -= c.cameraForward * cos - c.cameraLeft * sin + c.biasX;
        y -= c.cameraForward * sin + c.cameraLeft * cos + c.biasY;
        return new Result(x, y, visionHeading, tilt, zCheck);
    }

    static double normalize(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }
}
