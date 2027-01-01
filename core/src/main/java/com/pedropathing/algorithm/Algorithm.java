/*
 * Copyright (c) 2026 Pedro Pathing
 * SPDX-License-Identifier: BSD-3-Clause
 */
package com.pedropathing.algorithm;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.PathTracker;
import java.util.Map;

public interface Algorithm {
    DrivePowers calculatePath(Drivetrain drivetrain, PathTracker pathTracker, MotionState state, double deltaTime);

    DrivePowers calculateHold(
            Drivetrain drivetrain, Pose target, MotionState state, boolean useScaling, double deltaTime);

    double completion();

    Pose closestPose();

    Vector2D closestTangent();

    Vector2D closestNormal();

    double curvature();

    double remainingDistance();

    default double parametricCompletion() {
        return completion();
    }

    boolean atParametricEnd();

    void reset();

    boolean isBusy();

    /** True only when the last settling phase ended because its time limit expired. */
    default boolean timedOut() {
        return false;
    }

    /** Custom algorithms can opt into verified endpoint diagnostics. */
    default boolean settled() {
        return false;
    }

    Map<String, Object> debug();
}
