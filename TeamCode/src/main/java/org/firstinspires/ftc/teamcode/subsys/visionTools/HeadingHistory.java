package org.firstinspires.ftc.teamcode.subsys.visionTools;

import org.firstinspires.ftc.teamcode.subsys.VisionFix;

import java.util.ArrayDeque;


public final class HeadingHistory {
    private static final class Sample {
        final long timeMs;
        final double heading;

        Sample(long timeMs, double heading) {
            this.timeMs = timeMs;
            this.heading = heading;
        }
    }

    private final long retentionMs;
    private final ArrayDeque<Sample> samples = new ArrayDeque<>(); // oldest -> newest

    public HeadingHistory(long retentionMs) {
        if (retentionMs <= 0) throw new IllegalArgumentException("retentionMs must be positive: " + retentionMs);
        this.retentionMs = retentionMs;
    }

    public void record(long timeMs, double heading) {
        Sample newest = samples.peekLast();
        if (newest != null) {
            if (timeMs < newest.timeMs) {
                throw new IllegalArgumentException("time went backwards: " + timeMs + " < " + newest.timeMs);
            }
            if (timeMs == newest.timeMs) samples.removeLast();
        }
        samples.addLast(new Sample(timeMs, heading));

        // Drop samples that are outside the window, but keep the newest of them: interpolating at the window
        // edge still needs a left neighbour.
        while (samples.size() > 1 && secondOldest().timeMs <= timeMs - retentionMs) {
            samples.removeFirst();
        }
    }

    private Sample secondOldest() {
        java.util.Iterator<Sample> it = samples.iterator();
        it.next();
        return it.next();
    }

    /** Heading (radians) at {@code timeMs}. Pre: at least one sample recorded. */
    public double at(long timeMs) {
        if (samples.isEmpty()) throw new IllegalStateException("no heading recorded yet");
        Sample before = null;
        for (Sample after : samples) {
            if (after.timeMs >= timeMs) {
                if (before == null) return after.heading; // older than everything we kept
                double w = (double) (timeMs - before.timeMs) / (after.timeMs - before.timeMs);
                return VisionFix.normalize(before.heading + w * VisionFix.normalize(after.heading - before.heading));
            }
            before = after;
        }
        return before.heading; // newer than everything we have
    }
}
