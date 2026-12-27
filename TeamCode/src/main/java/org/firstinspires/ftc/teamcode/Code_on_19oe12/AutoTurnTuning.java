package org.firstinspires.ftc.teamcode.Code_on_19oe12;

import com.acmerobotics.dashboard.config.Config;

/** Начальные программные ограничения, НЕ результаты физических измерений.
 *  Dashboard: изменить в INIT, параметры фиксируются при START. */
@Config
public final class AutoTurnTuning {
    // 0 запрещает движение; +1 если положительный right_stick_x увеличивает
    // heading Pinpoint, -1 если уменьшает. Проверить на физическом роботе.
    public static int POLARITY = 0;
    public static double KP = 0.35;
    public static double KI = 0.0;
    public static double KD = 0.02;
    public static double MAX_POWER = 0.20;
    public static double MAX_ERROR_DEG = 45.0;
    public static double ANGLE_TOLERANCE_DEG = 3.0;
    public static double SPEED_TOLERANCE_DEG_PER_SEC = 8.0;
    public static double SETTLE_SECONDS = 0.30;
    public static double TIMEOUT_SECONDS = 5.0;
    public static double MAX_LOOP_SECONDS = 0.25;

    private AutoTurnTuning() { }

    static AutoTurnController.Settings snapshot() {
        return new AutoTurnController.Settings(POLARITY, KP, KI, KD, MAX_POWER,
                Math.toRadians(MAX_ERROR_DEG), Math.toRadians(ANGLE_TOLERANCE_DEG),
                Math.toRadians(SPEED_TOLERANCE_DEG_PER_SEC),
                SETTLE_SECONDS, TIMEOUT_SECONDS, MAX_LOOP_SECONDS);
    }
}
