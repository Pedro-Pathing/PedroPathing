/*
 * Copyright (c) 2026 Pedro Pathing
 * SPDX-License-Identifier: BSD-3-Clause
 */
package com.pedropathing.controllers;

public class PIDController implements Controller {
    public double kP, kI, kD;

    private final Controller controller;

    public PIDController(double kP, double kI, double kD) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;

        controller = Controller.sum(
                Controller.proportional(() -> this.kP),
                Controller.integral(() -> this.kI),
                Controller.derivative(() -> this.kD)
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
