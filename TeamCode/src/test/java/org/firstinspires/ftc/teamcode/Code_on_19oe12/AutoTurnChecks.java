package org.firstinspires.ftc.teamcode.Code_on_19oe12;

import static org.firstinspires.ftc.teamcode.Code_on_19oe12.AutoTurnController.Status.*;

/** Выполняется через main(), не использует SDK или реальные моторы. */
public final class AutoTurnChecks {
    private static int checks;

    private static void require(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static void near(double actual, double expected) {
        require(Math.abs(actual - expected) < 1e-9, actual + " != " + expected);
    }

    private static AutoTurnController.Settings settings(int polarity, double kp, double ki, double kd) {
        return new AutoTurnController.Settings(polarity, kp, ki, kd, .2,
                Math.toRadians(45), Math.toRadians(3), Math.toRadians(8),
                .3, 5, .25);
    }

    private static AutoTurnController.Output next(AutoTurnController c, double trigger, double error,
                                                   double rate, double t) {
        return c.update(trigger, false, false, true, 1, error, rate, t);
    }

    private static AutoTurnController armed() {
        AutoTurnController c = new AutoTurnController(settings(1, .5, .1, .02));
        next(c, 0, .4, 0, 0);
        return c;
    }

    private static void blocked(AutoTurnController.Output out, AutoTurnController.Status expected) {
        require(!out.active && out.status == expected, "expected " + expected + ", got " + out.status);
        near(out.turn, 0);
    }

    public static void main(String[] args) {
        AutoTurnController c = new AutoTurnController(settings(1, .5, .1, .02));
        blocked(next(c, 1, .4, 0, 0), RELEASE_REQUIRED);
        blocked(next(c, 0, .4, 0, .01), WAITING);
        blocked(next(c, .5, .4, 0, .02), WAITING);
        AutoTurnController.Output out = next(c, .7, .4, 0, .03);
        require(out.active && out.status == TURNING, "engage");
        near(out.turn, .2);
        near(next(c, .4, -.4, 0, .05).turn, -.2);
        // Отпускание и новый фронт.
        blocked(next(c, .1, .4, 0, .06), WAITING);
        require(next(c, .9, .4, 0, .07).active, "rearm");

        // Направление и wrap, насыщение, D по скорости.
        c = armed();
        near(next(c, 1, 2 * Math.PI + .2, 1, .01).turn, .08);
        c = armed();
        near(next(c, 1, -2 * Math.PI - .2, 0, .01).turn, -.1);
        c = new AutoTurnController(settings(-1, .5, 0, 0));
        next(c, 0, 0, 0, 0);
        near(next(c, 1, .4, 0, .01).turn, -.2);
        c = new AutoTurnController(settings(0, .5, 0, 0));
        blocked(next(c, 0, 0, 0, 0), DISABLED);
        blocked(next(c, 1, .4, 0, .01), DISABLED);

        c = armed();
        blocked(next(c, 1, 1, 0, .01), TOO_FAR);
        blocked(next(c, 1, .2, 0, .02), TOO_FAR);
        c = armed();
        next(c, 1, .2, 0, .01);
        blocked(c.update(1, true, false, true, 1, .2, 0, .02), MANUAL_OVERRIDE);
        blocked(next(c, 1, .2, 0, .03), MANUAL_OVERRIDE);
        next(c, 0, .2, 0, .04);
        require(next(c, 1, .2, 0, .05).active, "manual cancel rearm");
        blocked(c.update(1, false, true, true, 1, .2, 0, .06), MODE_CHANGED);

        c = armed();
        next(c, 1, .2, 0, .01);
        blocked(c.update(1, false, false, false, 0, Double.NaN, 0, .02), TARGET_UNAVAILABLE);
        blocked(next(c, 1, .2, 0, .03), TARGET_UNAVAILABLE);
        c = armed();
        next(c, 1, .2, 0, .01);
        blocked(c.update(1, false, false, true, 2, .2, 0, .02), TARGET_CHANGED);
        c = armed();
        blocked(next(c, 1, .2, Double.NaN, .01), TARGET_UNAVAILABLE);
        c = armed();
        next(c, 1, .2, 0, .01);
        blocked(next(c, 1, .2, 0, .3), LOOP_TIMEOUT);
        c = armed();
        next(c, 1, .2, 0, .01);
        blocked(next(c, 1, .2, 0, .01), LOOP_TIMEOUT);

        // Угол мал, но угловая скорость ещё высока — не объявлять стабилизацию.
        c = armed();
        require(next(c, 1, .01, .5, .01).status == TURNING, "not settled while moving");
        require(next(c, 1, .01, 0, .02).status == SETTLING, "start settling");
        require(next(c, 1, .01, 0, .20).status == SETTLING, "not yet stable");
        require(next(c, 1, .01, 0, .33).aligned(), "aligned after dwell");
        require(next(c, 1, .10, 0, .34).status == TURNING, "drift — correct again");
        require(next(c, 1, .01, 0, .35).status == SETTLING, "dwell restarts");
        blocked(next(c, 0, 0, 0, .36), WAITING);

        c = armed();
        for (int i = 0; i < 50; i++) {
            out = next(c, 1, .3, 0, .1 * i + .01);
            require(out.active && Math.abs(out.turn) <= .2, "active capped");
        }
        blocked(next(c, 1, .3, 0, 5.02), ATTEMPT_TIMEOUT);
        blocked(next(c, 1, .3, 0, 5.03), ATTEMPT_TIMEOUT);

        // Антинасыщение: насыщенный P не должен накопить I.
        c = new AutoTurnController(settings(1, 1.0, 5.0, 0));
        next(c, 0, 0, 0, 0);
        for (int i = 0; i < 10; i++) near(next(c, 1, .4, 0, .01 + i * .1).turn, .2);
        near(next(c, 1, .01, 0, 1.01).turn, 0); // сброс I в зоне допуска
        require(AutoTurnController.manualOverride(0, 0, .13), "rotation override");
        require(AutoTurnController.manualOverride(.09, .09, 0), "diagonal override");
        require(!AutoTurnController.manualOverride(.01, -.01, .01), "stick noise");
        require(AutoTurnController.manualOverride(Double.NaN, 0, 0), "bad stick");
        System.out.println("Passed " + checks + " auto-turn checks");
    }
}
