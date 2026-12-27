package org.firstinspires.ftc.teamcode.Code_on_19oe12;

/**
 * PID автодоворота без зависимостей от FTC SDK. Ошибка и угловая скорость
 * в радианах и рад/с; выход — нормированная команда поворота шасси.
 * Положительная ошибка означает необходимый поворот против часовой стрелки.
 */
public final class AutoTurnController {
    public static final class Settings {
        public final int polarity;
        public final double kp, ki, kd, maxPower, maxError, angleTolerance,
                speedTolerance, settleSeconds, timeoutSeconds, maxLoopSeconds;
        public Settings(int polarity, double kp, double ki, double kd, double maxPower,
                        double maxError, double angleTolerance, double speedTolerance,
                        double settleSeconds, double timeoutSeconds, double maxLoopSeconds) {
            this.polarity = polarity;
            this.kp = kp;
            this.ki = ki;
            this.kd = kd;
            this.maxPower = maxPower;
            this.maxError = maxError;
            this.angleTolerance = angleTolerance;
            this.speedTolerance = speedTolerance;
            this.settleSeconds = settleSeconds;
            this.timeoutSeconds = timeoutSeconds;
            this.maxLoopSeconds = maxLoopSeconds;
        }

        boolean valid() {
            return (polarity == 1 || polarity == -1)
                    && Double.isFinite(kp) && kp > 0
                    && Double.isFinite(ki) && ki >= 0 && Double.isFinite(kd) && kd >= 0
                    && Double.isFinite(maxPower) && maxPower > 0 && maxPower <= 1
                    && Double.isFinite(maxError) && maxError > 0 && maxError < Math.PI
                    && Double.isFinite(angleTolerance) && angleTolerance > 0
                    && angleTolerance < maxError
                    && Double.isFinite(speedTolerance) && speedTolerance > 0
                    && Double.isFinite(settleSeconds) && settleSeconds > 0
                    && Double.isFinite(timeoutSeconds) && timeoutSeconds > settleSeconds
                    && Double.isFinite(maxLoopSeconds) && maxLoopSeconds > 0
                    && maxLoopSeconds < timeoutSeconds;
        }
    }

    public enum Status {
        WAITING, RELEASE_REQUIRED, DISABLED, MANUAL_OVERRIDE, MODE_CHANGED,
        TARGET_UNAVAILABLE, TARGET_CHANGED, TOO_FAR, LOOP_TIMEOUT, ATTEMPT_TIMEOUT,
        TURNING, SETTLING, ALIGNED
    }

    public static final class Output {
        public final Status status;
        public final boolean active;
        public final double turn;
        Output(Status status, boolean active, double turn) {
            this.status = status;
            this.active = active;
            this.turn = turn;
        }
        public boolean aligned() { return status == Status.ALIGNED && active; }
    }

    private final Settings settings;
    private boolean armed, active;
    private int targetId;
    private double integral, startTime, lastTime, stableSince = Double.NaN;
    private Status blockedReason = Status.RELEASE_REQUIRED;

    public AutoTurnController(Settings settings) { this.settings = settings; }

    public static boolean manualOverride(double x, double y, double rotation) {
        return !Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(rotation)
                || Math.hypot(x, y) > 0.12 || Math.abs(rotation) > 0.12;
    }

    // Гистерезис аналогового курка: включение >= 0.65, отпускание <= 0.15.
    // Сначала необходимо отпустить курок, в том числе после START/отмены.
    public Output update(double trigger, boolean manual, boolean modeChanged,
                         boolean targetValid, int newTargetId,
                         double rawError, double headingRate, double nowSeconds) {
        if (!Double.isFinite(trigger)) return cancel(Status.RELEASE_REQUIRED);
        if (trigger <= 0.15) {
            clearAttempt();
            armed = true;
            blockedReason = Status.WAITING;
            return new Output(settings.valid() ? Status.WAITING : Status.DISABLED, false, 0);
        }
        if (!settings.valid()) return cancel(Status.DISABLED);
        if (modeChanged) return cancel(Status.MODE_CHANGED);
        if (manual) return cancel(Status.MANUAL_OVERRIDE);
        if (!armed && !active) return new Output(blockedReason, false, 0);
        if (!active && trigger < 0.65) return new Output(Status.WAITING, false, 0);
        if (!targetValid || newTargetId == 0 || !Double.isFinite(rawError)
                || !Double.isFinite(headingRate) || !Double.isFinite(nowSeconds))
            return cancel(Status.TARGET_UNAVAILABLE);

        double error = Math.atan2(Math.sin(rawError), Math.cos(rawError));
        if (active && newTargetId != targetId) return cancel(Status.TARGET_CHANGED);
        if (Math.abs(error) > settings.maxError) return cancel(Status.TOO_FAR);

        double dt = 0;
        if (!active) {
            active = true;
            armed = false;
            targetId = newTargetId;
            startTime = lastTime = nowSeconds;
        } else {
            dt = nowSeconds - lastTime;
            if (dt <= 0 || dt > settings.maxLoopSeconds) return cancel(Status.LOOP_TIMEOUT);
            if (nowSeconds - startTime >= settings.timeoutSeconds) return cancel(Status.ATTEMPT_TIMEOUT);
            lastTime = nowSeconds;
        }

        // D по измеренной угловой скорости, а не разности исправленных поз:
        // скачок коррекции AprilTag не превращается в дифференциальный удар.
        if (Math.abs(error) <= settings.angleTolerance
                && Math.abs(headingRate) <= settings.speedTolerance) {
            integral = 0;
            if (Double.isNaN(stableSince)) stableSince = nowSeconds;
            Status state = nowSeconds - stableSince >= settings.settleSeconds
                    ? Status.ALIGNED : Status.SETTLING;
            return new Output(state, true, 0);
        }

        stableSince = Double.NaN;
        double pd = settings.kp * error - settings.kd * headingRate;
        if (settings.ki > 0 && dt > 0) {
            // Ограничиваем вклад I и предотвращаем его накопление при насыщении.
            double candidate = clamp(integral + settings.ki * error * dt,
                    -settings.maxPower, settings.maxPower);
            double total = pd + candidate;
            if (Math.abs(total) <= settings.maxPower
                    || (total > settings.maxPower && error < 0)
                    || (total < -settings.maxPower && error > 0)) integral = candidate;
        } else if (settings.ki == 0) integral = 0;
        double power = pd + integral;
        if (!Double.isFinite(power)) return cancel(Status.TARGET_UNAVAILABLE);
        return new Output(Status.TURNING, true,
                settings.polarity * clamp(power, -settings.maxPower, settings.maxPower));
    }

    private Output cancel(Status reason) {
        clearAttempt();
        armed = false;
        blockedReason = reason;
        return new Output(reason, false, 0);
    }

    private void clearAttempt() {
        active = false;
        targetId = 0;
        integral = 0;
        startTime = lastTime = 0;
        stableSince = Double.NaN;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
