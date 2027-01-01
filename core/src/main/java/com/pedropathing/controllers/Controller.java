/*
 * Copyright (c) 2026 Pedro Pathing
 * SPDX-License-Identifier: BSD-3-Clause
 */
package com.pedropathing.controllers;

import java.util.function.Supplier;

@FunctionalInterface
public interface Controller {
    double calculate(double target, double error);

    Controller zero = (t, e) -> 0;

    default double calculate(double target, double error, double velocity) {
        return calculate(target, error);
    }

    default double calculate(double error) {
        return calculate(0, error);
    }

    default Controller withDeadZone(Supplier<Double> deadZone) {
        return (target, error) -> Math.abs(error) > deadZone.get() ? this.calculate(target, error) : 0;
    }

    default Controller withDeadZone(double deadZone) {
        return withDeadZone(() -> deadZone);
    }

    default void reset() {}

    /**
     * Returns a PID controller with the given gains.
     */
    static PIDController pid(double kP, double kI, double kD) {
        return new PIDController(kP, kI, kD);
    }

    /**
     * Returns a velocity controller gains kP, kV, and kS.
     */
    static VelocityController pvs(double kP, double kV, double kS) {
        return new VelocityController(kP, kV, kS);
    }

    /**
     * Returns a piecewise controller with a baseline controller
     */
    static PiecewiseController piecewise(Controller baseline) {
        return new PiecewiseController(baseline);
    }

    /**
     * Returns a Controller that combines multiple controllers into one by summing their outputs.
     */
    static Controller sum(Controller... controllers) {
        return new Controller() {
            @Override
            public double calculate(double target, double error) {
                double output = 0;

                for (Controller controller : controllers) {
                    output += controller.calculate(target, error);
                }

                return output;
            }

            @Override
            public double calculate(double target, double error, double velocity) {
                double output = 0;

                for (Controller controller : controllers) {
                    output += controller.calculate(target, error, velocity);
                }

                return output;
            }

            @Override
            public void reset() {
                for (Controller controller : controllers) {
                    controller.reset();
                }
            }
        };
    }

    /**
     * Returns a Controller that provides a constant output in the direction of the error.
     */
    static Controller staticFeedforward(Supplier<Double> kS) {
        return (target, error) -> kS.get() * Math.signum(error);
    }

    /**
     * Returns a Controller that provides a constant output in the direction of the error.
     */
    static Controller staticFeedforward(double kS) {
        return staticFeedforward(() -> kS);
    }

    static Controller staticFeedforward(Supplier<Double> kS, Supplier<Double> deadZone) {
        return (target, error) -> Math.abs(error) > deadZone.get() ? kS.get() * Math.signum(error) : 0;
    }

    static Controller staticFeedforward(double kS, double deadZone) {
        return (target, error) -> Math.abs(error) > deadZone ? kS * Math.signum(error) : 0;
    }

    /**
     * Returns a Controller that provides a constant output in the direction of the target.
     */
    static Controller staticTargetFeedforward(Supplier<Double> kS) {
        return (target, error) -> kS.get() * Math.signum(target);
    }

    /**
     * Returns a Controller that provides a constant output in the direction of the target.
     */
    static Controller staticTargetFeedforward(double kS) {
        return staticTargetFeedforward(() -> kS);
    }

    /**
     * Provide a constant output proportional to the target.
     */
    static Controller proportionalFeedforward(Supplier<Double> kV) {
        return (target, error) -> kV.get() * target;
    }

    /**
     * Provide a constant output proportional to the target.
     */
    static Controller proportionalFeedforward(double kV) {
        return proportionalFeedforward(() -> kV);
    }

    /**
     * Provide a constant output proportional to the error.
     */
    static Controller proportional(Supplier<Double> kP) {
        return (target, error) -> kP.get() * error;
    }

    /**
     * Provide a constant output proportional to the error.
     */
    static Controller proportional(double kP) {
        return proportional(() -> kP);
    }


    /**
     * A controller that keeps track of time between updates.
     * This is useful for controllers that need to know the time between updates.
     */
    class TimedController implements Controller {
        private long previousTime;
        protected double dt;

        @Override
        public double calculate(double target, double error) {
            long now = System.nanoTime();

            if (previousTime == 0) {
                previousTime = now;
                dt = 0;
                return 0;
            }

            dt = (now - previousTime) * 1e-9;
            previousTime = now;

            return 0;
        }

        @Override
        public void reset() {
            previousTime = 0;
            dt = 0;
        }
    }

    /**
     * Returns a Controller that provides an integral output based on the error over time.
     */
    static Controller integral(Supplier<Double> kI) {
        return new TimedController() {
            double integral = 0;

            @Override
            public double calculate(double target, double error) {
                super.calculate(target, error);
                integral += error * dt;
                return kI.get() * integral;
            }

            @Override
            public void reset() {
                super.reset();
                integral = 0;
            }
        };
    }

    /**
     * Returns a Controller that provides an integral output based on the error over time.
     */
    static Controller integral(
            Supplier<Double> kI, Supplier<Double> iZone, Supplier<Double> decay, Supplier<Double> maxI) {
        return new TimedController() {
            double integral = 0;

            @Override
            public double calculate(double target, double error) {
                super.calculate(target, error);

                if (Math.abs(error) < iZone.get()) {
                    integral *= decay.get();
                    integral += error * dt;
                    double cap = maxI.get();
                    integral = Math.max(-cap, Math.min(cap, integral));
                }
                return kI.get() * integral;
            }

            @Override
            public void reset() {
                super.reset();
                integral = 0;
            }
        };
    }

    /**
     * Returns a Controller that provides a derivative output based on the error over time.
     */
    static Controller derivative(Supplier<Double> kD) {
        return new TimedController() {
            private double previousError;

            @Override
            public double calculate(double target, double error) {
                super.calculate(target, error);

                if (dt <= 1e-4) {
                    previousError = error;
                    return 0;
                }

                double output = kD.get() * (error - previousError) / dt;
                previousError = error;

                return output;
            }

            @Override
            public double calculate(double target, double error, double velocity) {
                return -kD.get() * velocity;
            }

            @Override
            public void reset() {
                super.reset();
                previousError = 0;
            }
        };
    }

    /**
     * Returns a Controller that is the sum of this controller and another controller.
     */
    default Controller plus(Controller other) {
        return new Controller() {
            @Override
            public double calculate(double target, double error) {
                return Controller.this.calculate(target, error) + other.calculate(target, error);
            }

            @Override
            public double calculate(double target, double error, double velocity) {
                return Controller.this.calculate(target, error, velocity)
                        + other.calculate(target, error, velocity);
            }

            @Override
            public void reset() {
                Controller.this.reset();
                other.reset();
            }
        };
    }

    /**
     * Returns a Controller that is the difference of this controller and another controller.
     */
    default Controller minus(Controller other) {
        return new Controller() {
            @Override
            public double calculate(double target, double error) {
                return Controller.this.calculate(target, error) - other.calculate(target, error);
            }

            @Override
            public double calculate(double target, double error, double velocity) {
                return Controller.this.calculate(target, error, velocity)
                        - other.calculate(target, error, velocity);
            }

            @Override
            public void reset() {
                Controller.this.reset();
                other.reset();
            }
        };
    }

    /**
     * Returns a Controller that is the product of this controller and a scalar.
     */
    default Controller times(double scalar) {
        return new Controller() {
            @Override
            public double calculate(double target, double error) {
                return Controller.this.calculate(target, error) * scalar;
            }

            @Override
            public double calculate(double target, double error, double velocity) {
                return Controller.this.calculate(target, error, velocity) * scalar;
            }

            @Override
            public void reset() {
                Controller.this.reset();
            }
        };
    }
}
