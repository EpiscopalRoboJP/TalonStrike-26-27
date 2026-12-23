package org.firstinspires.ftc.teamcode;

/**
 * TeleOp continuous paddle policy. D-pad jog always overrides automatic feed.
 * Automatic forward latches only after initial flywheel readiness while in
 * shooting mode and stays latched until shooting mode exits.
 */
final class PaddleController {
    static final class Output {
        final double power;
        final boolean latched;
        final String mode;

        Output(double power, boolean latched, String mode) {
            this.power = power;
            this.latched = latched;
            this.mode = mode;
        }
    }

    private boolean latched;

    void reset() {
        latched = false;
    }

    Output update(boolean shootingMode, boolean flywheelReady, boolean dpadUp, boolean dpadDown) {
        if (!shootingMode) {
            latched = false;
        }
        if (dpadUp && dpadDown) {
            return new Output(0.0, latched, "both directions: stop");
        }
        if (dpadUp) {
            return new Output(BiobuzzMechanisms.PADDLE_POWER, latched, "manual forward");
        }
        if (dpadDown) {
            return new Output(-BiobuzzMechanisms.PADDLE_POWER, latched, "manual reverse");
        }
        if (!shootingMode) {
            return new Output(0.0, false, "off");
        }
        if (!latched && flywheelReady) {
            latched = true;
        }
        if (latched) {
            return new Output(BiobuzzMechanisms.PADDLE_POWER, true, "auto forward");
        }
        return new Output(0.0, false, "waiting for flywheel ready");
    }
}
