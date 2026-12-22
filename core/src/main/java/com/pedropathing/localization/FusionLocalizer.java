/*
 * Copyright (c) 2026 Pedro Pathing
 * SPDX-License-Identifier: BSD-3-Clause
 */
package com.pedropathing.localization;

import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Vector;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;
import java.util.ArrayList;
import java.util.List;
import java.util.NavigableMap;
import java.util.TreeMap;

public class FusionLocalizer implements Localizer {
    private static class Measurement {
        final Pose pose;
        final Matrix R;

        Measurement(Pose pose, Matrix R) {
            this.pose = pose;
            this.R = R;
        }
    }

    private static class KalmanState {
        Pose pose;
        Velocity velocity;
        Pose relativeTransform;
        Matrix covariance;
        Pose remainderTransform;
        Long upperKey;
        List<Measurement> measurements = new ArrayList<>();

        public KalmanState(Pose pose, Velocity velocity, Pose relativeTransform, Matrix covariance) {
            this.pose = pose;
            this.velocity = velocity;
            this.relativeTransform = relativeTransform;
            this.covariance = covariance;
        }
    }

    public static double EPSILON = 1e-6; // floor for covariance matrices
    private final Localizer deadReckoning;
    private Pose currentRawPose;
    private MotionState motionState;
    private Pose currentRelativeTransform;
    private Matrix P; // State Covariance
    private final Matrix Q; // Process Noise Covariance
    private final Matrix R; // Measurement Noise Covariance
    private long lastUpdateTime = -1;
    private final NavigableMap<Long, KalmanState> history = new TreeMap<>();
    private final int bufferSize;

    public FusionLocalizer(
            Localizer deadReckoning,
            Pose initialCovariance,
            Pose processVariance,
            Pose measurementVariance,
            int bufferSize) {
        this.deadReckoning = deadReckoning;
        motionState = MotionState.zero();
        currentRawPose = Pose.zero();

        // Standard Deviations for Kalman Filter
        this.P = Matrix.diag(
                Math.max(initialCovariance.x(), EPSILON),
                Math.max(initialCovariance.y(), EPSILON),
                Math.max(initialCovariance.heading(), EPSILON));
        this.Q = Matrix.diag(
                Math.max(processVariance.x(), EPSILON),
                Math.max(processVariance.y(), EPSILON),
                Math.max(processVariance.heading(), EPSILON));
        this.R = Matrix.diag(
                Math.max(measurementVariance.x(), EPSILON),
                Math.max(measurementVariance.y(), EPSILON),
                Math.max(measurementVariance.heading(), EPSILON));
        if (bufferSize < 2) throw new IllegalArgumentException("bufferSize must be at least 2");
        this.bufferSize = bufferSize;
        history.put(System.nanoTime(), new KalmanState(Pose.zero(), Velocity.zero(), currentRawPose, P));
    }

    @Override
    public MotionState state() {
        return motionState;
    }

    @Override
    public void update() {
        // Updates odometry
        deadReckoning.update();
        long now = System.nanoTime();
        double dt = lastUpdateTime < 0 ? 0 : (now - lastUpdateTime) / 1e9;
        lastUpdateTime = now;

        // Updates twist, note that the dead reckoning localizer returns world-frame twist
        Velocity currentVelocity = deadReckoning.velocity();

        // Update the pose estimate based on dead reckoning pose transformation
        Pose rawPose = deadReckoning.pose();
        if (currentRawPose == null) currentRawPose = rawPose;
        currentRelativeTransform = currentRawPose.invert().compose(rawPose);

        // Update Kalman states
        Pose currentPosition = motionState.pose().compose(currentRelativeTransform);
        P = updateCovariance(P, motionState.pose(), currentPosition, currentVelocity, dt);
        currentRawPose = rawPose;
        motionState = MotionState.ofVelocity(currentPosition, currentVelocity);

        history.put(now, new KalmanState(currentPosition, currentVelocity, currentRelativeTransform, P));
        while (history.size() > bufferSize && history.size() > 1) history.pollFirstEntry();
    }

    @Override
    public void reset() {
        deadReckoning.reset();
        currentRawPose = null;
    }

    /**
     * Propagates the covariance of the additive world-frame error e = (δx, δy, δθ) across one odometry step.
     * <p>
     * The mean moves by a body-frame transform u = (t, Δθ): p' = p + R(θ)t, θ' = θ + Δθ. Differentiating with
     * respect to (p, θ) gives
     * <pre>
     *         [ 1  0  -(y' - y) ]
     *     F = [ 0  1    x' - x  ]
     *         [ 0  0      1     ]
     * </pre>
     * since ∂(R(θ)t)/∂θ is the world displacement p' - p rotated by +90°. This is exact for any step size and
     * depends only on the endpoints, so F(a→c) = F(b→c) F(a→b) and splitting a step at a measurement is consistent.
     * <p>
     * P' = F P Fᵀ + R(θ) diag(|twist| Δt ∘ q) R(θ)ᵀ, i.e. process variance grows linearly with distance travelled.
     *
     * @param from the pose estimate at the start of the step
     * @param to the pose estimate at the end of the step
     * @param dt the time step Δt in seconds
     */
    private Matrix updateCovariance(Matrix P, Pose from, Pose to, Velocity velocity, double dt) {
        Matrix F = new Matrix(new double[][] {
                {1, 0, -(to.y() - from.y())},
                {0, 1, to.x() - from.x()},
                {0, 0, 1}
        });

        Twist twist = velocity.toTwist(from.heading());
        Vector dist = twist.toVector().abs().times(dt);
        Vector Q_diag = new Vector(Q.getDiagonal());
        Matrix bodyQ = Matrix.diag(dist.hadamard(Q_diag));
        Matrix rotation = Matrix.rotationTransform(from.heading());
        Matrix worldQ = rotation.times(bodyQ).times(rotation.transpose());

        return F.times(P).times(F.transpose()).plus(worldQ).clampDiagonals(EPSILON);
    }

    /**
     * Adds a vision measurement using the default measurement variance
     * @param measuredPose the measured position by the camera, enter NaN to a specific axis if the camera couldn't measure that axis
     * @param timestamp the timestamp of the measurement
     */
    public void addMeasurement(Pose measuredPose, long timestamp) {
        addMeasurement(measuredPose, timestamp, null);
    }

    /**
     * Adds a vision measurement with a custom variance for this specific measurement
     * @param measuredPose the measured position by the camera, enter NaN to a specific axis if the camera couldn't measure that axis
     * @param timestamp the timestamp of the measurement
     * @param measurementVariance the variance for this specific measurement (x, y, heading), or null to use the default
     */
    public void addMeasurement(Pose measuredPose, long timestamp, Pose measurementVariance) {
        boolean measX = !Double.isNaN(measuredPose.x());
        boolean measY = !Double.isNaN(measuredPose.y());
        boolean measH = !Double.isNaN(measuredPose.heading());
        if (!measX && !measY && !measH) return;

        Matrix measurementR = measurementVariance == null
                ? R
                : Matrix.diag(
                        measX ? measurementVariance.x() : 1,
                        measY ? measurementVariance.y() : 1,
                        measH ? measurementVariance.heading() : 1)
                .clampDiagonals(EPSILON);

        // Reject if timestamp is outside our poseHistory time window
        if (history.isEmpty() || timestamp < history.firstKey() || timestamp > history.lastKey()) return;

        KalmanState past = interpolate(timestamp);
        if (past.upperKey != null) {
            history.get(past.upperKey).relativeTransform = past.remainderTransform;
            history.put(timestamp, past);
        }
        Measurement measurement = new Measurement(measuredPose, measurementR);
        correct(past, measurement);
        past.measurements.add(measurement);

        long prevTime = timestamp;
        KalmanState prev = past;
        for (NavigableMap.Entry<Long, KalmanState> entry :
                history.tailMap(timestamp, false).entrySet()) {
            KalmanState state = entry.getValue();
            state.pose = prev.pose.compose(state.relativeTransform);
            state.covariance = updateCovariance(
                    prev.covariance, prev.pose, state.pose, state.velocity, (entry.getKey() - prevTime) / 1e9);
            for (Measurement m : state.measurements) correct(state, m);
            prevTime = entry.getKey();
            prev = state;
        }

        motionState = MotionState.ofVelocity(prev.pose, motionState.velocity());
        P = prev.covariance;
    }

    /**
     * Kalman correction of a state by a measurement taken at the same time. NaN axes are ignored.
     */
    private static void correct(KalmanState state, Measurement measurement) {
        Pose prior = state.pose;
        Pose z = measurement.pose;
        Matrix Pm = state.covariance;

        boolean measX = !Double.isNaN(z.x());
        boolean measY = !Double.isNaN(z.y());
        boolean measH = !Double.isNaN(z.heading());

        // Measurement residual y = z - x
        Vector innovation = new Vector(
                measX ? z.x() - prior.x() : 0,
                measY ? z.y() - prior.y() : 0,
                measH ? Angle.normalizeSigned(z.heading() - prior.heading()) : 0);

        // Measurement mask M
        Matrix M = Matrix.diag(measX ? 1 : 0, measY ? 1 : 0, measH ? 1 : 0);
        Matrix I = Matrix.identity(3);

        // Innovation covariance over the measured axes only: S = M(P + R)M + (I - M)
        Matrix S = M.times(Pm.plus(measurement.R)).times(M).plus(I.minus(M));

        // Gain K = P * M * S^(-1)
        Matrix K = Pm.times(M).times(S.invert());

        Vector Ky = K.times(innovation);
        state.pose = new Pose(prior.x() + Ky.get(0), prior.y() + Ky.get(1), prior.heading() + Ky.get(2));

        // Joseph-form covariance update
        Matrix IK = I.minus(K);
        state.covariance = IK.times(Pm)
                .times(IK.transpose())
                .plus(K.times(measurement.R).times(K.transpose()))
                .clampDiagonals(EPSILON);
    }

    private KalmanState interpolate(long timestamp) {
        Long lowerKey = history.floorKey(timestamp);
        Long upperKey = history.ceilingKey(timestamp);

        if (lowerKey == null || upperKey == null) return null;
        if (lowerKey.equals(upperKey)) return history.get(lowerKey);

        KalmanState lower = history.get(lowerKey);
        KalmanState upper = history.get(upperKey);

        double ratio = (double) (timestamp - lowerKey) / (upperKey - lowerKey);

        Velocity lowerVel = lower.velocity;
        Velocity upperVel = upper.velocity;
        Velocity interpolVel = lowerVel.plus(upperVel.minus(lowerVel).scale(ratio));

        Pose toMeasurement = interpolateTransform(Pose.zero(), upper.relativeTransform, ratio);
        Pose remainder = toMeasurement.invert().compose(upper.relativeTransform);

        Pose interpolPose = lower.pose.compose(toMeasurement);
        Matrix interpolCov = updateCovariance(
                lower.covariance, lower.pose, interpolPose, interpolVel, (timestamp - lowerKey) / 1e9);

        KalmanState result = new KalmanState(interpolPose, interpolVel, toMeasurement, interpolCov);
        result.remainderTransform = remainder;
        result.upperKey = upperKey;
        return result;
    }

    public static Pose interpolateTransform(Pose a, Pose b, double ratio) {
        // Linear interpolation in twist space
        Twist delta = Twist.riemannianLog(a, b).times(ratio);
        return a.compose(Pose.zero().exp(delta));
    }

    public void setStartPose(Pose setStart) {
        deadReckoning.setPose(setStart);
        history.clear();
        history.put(System.nanoTime(), new KalmanState(setStart, Velocity.zero(), setStart, P));
        motionState = MotionState.ofVelocity(setStart, motionState.velocity());
        currentRawPose = setStart;
    }

    /**
     * Teleports the estimate and discards filter history. Use at init or startup to hard set a robot's location or to hard reset to a known location during a match.
     */
    @Override
    public void setPose(Pose setPose) {
        motionState = MotionState.ofVelocity(setPose, motionState.velocity());
        deadReckoning.setPose(setPose);
        currentRawPose = setPose;

        history.clear();
        history.put(System.nanoTime(), new KalmanState(setPose, motionState.velocity(), Pose.zero(), P));
    }

    /**
     * Applies a small non-timestamped correction while preserving filter history. For vision, use timestamped addMeasurement.
     */
    public void correctPose(Pose correctedPose) {
        Pose shift = correctedPose.compose(motionState.pose().invert());
        for (KalmanState state : history.values()) {
            state.pose = shift.compose(state.pose);
        }

        motionState = MotionState.ofVelocity(correctedPose, motionState.velocity());
        deadReckoning.setPose(correctedPose);
        currentRawPose = correctedPose;
    }
}