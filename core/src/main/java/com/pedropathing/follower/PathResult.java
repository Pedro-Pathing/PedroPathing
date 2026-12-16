// SPDX-License-Identifier: BSD-3-Clause
package com.pedropathing.follower;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

/** Immutable snapshot for a single follow() command, including any final settling. */
public final class PathResult {
    public enum EndReason {
        SUCCESS, TIMEOUT, STUCK, CANCELLED, PATH_END, UNVERIFIED
    }

    private final EndReason reason;
    private final Pose target;
    private final Pose actual;
    private final double seconds;

    PathResult(EndReason reason, Pose target, Pose actual, double seconds) {
        this.reason = reason;
        this.target = target;
        this.actual = actual;
        this.seconds = seconds;
    }

    public EndReason endReason() { return reason; }
    public boolean success() { return reason == EndReason.SUCCESS; }
    public Pose target() { return target; }
    public Pose actual() { return actual; }
    /** Position error in the localizer's distance units. */
    public double positionError() { return target.distance(actual); }
    /** Shortest absolute angular error in radians. */
    public double headingError() { return Math.abs(Angle.normalizeSigned(target.heading() - actual.heading())); }
    /** Elapsed monotonic time in seconds. */
    public double executionTime() { return seconds; }
}
