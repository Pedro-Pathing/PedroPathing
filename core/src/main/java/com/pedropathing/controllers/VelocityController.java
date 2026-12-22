package com.pedropathing.controllers;

public final class VelocityController implements Controller {
    public double kP, kV, kS;

    private final Controller controller;

    /**
     * A controller used for controlling velocity, such as flywheels.
     *
     * @param kP proportional gain
     * @param kV velocity feedforward gain
     * @param kS minimum output to overcome static friction
     */
    public VelocityController(double kP, double kV, double kS) {
        this.kP = kP;
        this.kV = kV;
        this.kS = kS;

        controller = Controller.sum(
                Controller.proportional(() -> this.kP),
                Controller.proportionalFeedforward(() -> this.kV),
                Controller.staticTargetFeedforward(() -> this.kS)
        );
    }

    @Override
    public double calculate(double target, double error) {
        return controller.calculate(target, error);
    }

    @Override
    public double calculate(double target, double error, double velocity) {
        return controller.calculate(target, error, velocity);
    }

    @Override
    public void reset() {
        controller.reset();
    }
}