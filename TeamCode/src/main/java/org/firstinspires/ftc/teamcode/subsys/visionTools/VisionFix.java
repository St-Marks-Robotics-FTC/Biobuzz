package org.firstinspires.ftc.teamcode.subsys.visionTools;


public final class VisionFix {
    private VisionFix() {}

    /** Calibration constants. All angles in radians, all lengths in inches. */
    public static final class Config {
        final double pivotY;          // Pedro y of the hinge line
        final double pivotZ;          // Limelight z of the hinge axis
        final double tiltOffsetRad;   // added to the measured tilt
        final double headingOffsetRad; // added to the un-tilted vision yaw
        final double lockK;           // 0 = trust vision yaw; 1 = fully trust the supplied robot heading
        final double lockMaxRad;      // the lock is skipped when the supplied heading is farther than this from the vision yaw (bad odometry heading)
        final double cameraForward;   // camera offset from robot center, robot frame
        final double cameraLeft;
        final double biasX;           // constant field-frame error subtracted at the end
        final double biasY;

        public Config(double pivotY, double pivotZ, double tiltOffsetRad, double headingOffsetRad, double lockK,
                      double lockMaxRad, double cameraForward, double cameraLeft, double biasX, double biasY) {
            this.pivotY = pivotY;
            this.pivotZ = pivotZ;
            this.tiltOffsetRad = tiltOffsetRad;
            this.headingOffsetRad = headingOffsetRad;
            this.lockK = lockK;
            this.lockMaxRad = lockMaxRad;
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

        // The lock pivots the pose about the tags to the supplied heading. That only helps when the supplied heading
        // is nearly right; a badly wrong odometry heading (bad start pose) would swing the pose by tens of inches,
        // so then trust the vision yaw instead.
        boolean lockHeadingAgrees = Math.abs(normalize(visionHeading - headingAtCapture)) <= c.lockMaxRad;
        double heading = lockHeadingAgrees ? headingAtCapture : visionHeading;

        double x = rawX;
        double lockDistance = lockHeadingAgrees ? avgTagDistance * c.lockK : 0;
        x += lockDistance * (Math.cos(visionHeading) - Math.cos(headingAtCapture));
        y += lockDistance * (Math.sin(visionHeading) - Math.sin(headingAtCapture));

        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        x -= c.cameraForward * cos - c.cameraLeft * sin + c.biasX;
        y -= c.cameraForward * sin + c.cameraLeft * cos + c.biasY;
        return new Result(x, y, visionHeading, tilt, zCheck);
    }

    static double normalize(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }
}
