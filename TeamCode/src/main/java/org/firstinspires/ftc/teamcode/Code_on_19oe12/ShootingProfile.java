package org.firstinspires.ftc.teamcode.Code_on_19oe12;

/**
 * Калибровка спортивного запуска: расстояние от начала системы робота до
 * опорной точки верхней ячейки (дюймы), RPM выходного вала мотор-редуктора,
 * логическое положение сервы [0, 1]. Угол в градусах пока не измерен.
 */
public final class ShootingProfile {
    // Заполнить парными экспериментальными измерениями, по возрастанию расстояния.
    // Никаких значений-заглушек: пустая таблица запрещает автоуставку.
    private static final double[][] CALIBRATION = {};

    private final double[][] points;

    public ShootingProfile() {
        this(CALIBRATION);
    }

    public ShootingProfile(double[][] calibration) {
        if (calibration == null) throw new IllegalArgumentException("Missing calibration");
        points = new double[calibration.length][3];
        double previous = -1;
        for (int i = 0; i < calibration.length; i++) {
            double[] p = calibration[i];
            if (p == null || p.length != 3 || !Double.isFinite(p[0])
                    || !Double.isFinite(p[1]) || !Double.isFinite(p[2])
                    || p[0] <= 0 || p[0] <= previous || p[1] <= 0
                    || p[2] < 0 || p[2] > 1)
                throw new IllegalArgumentException("Invalid calibration row: " + i);
            points[i] = p.clone();
            previous = p[0];
        }
    }

    public boolean isCalibrated() { return points.length >= 2; }

    public static final class Setpoint {
        public final double rpm, servoPosition;
        private Setpoint(double rpm, double servoPosition) {
            this.rpm = rpm;
            this.servoPosition = servoPosition;
        }
    }

    /** Не экстраполируем: за пределами измеренного диапазона автоуставки нет. */
    public Setpoint calculate(double distance) {
        if (!isCalibrated() || !Double.isFinite(distance)
                || distance < points[0][0] || distance > points[points.length - 1][0])
            return null;
        for (int i = 1; i < points.length; i++) {
            double[] a = points[i - 1], b = points[i];
            if (distance <= b[0]) {
                double t = (distance - a[0]) / (b[0] - a[0]);
                return new Setpoint(a[1] + t * (b[1] - a[1]),
                        a[2] + t * (b[2] - a[2]));
            }
        }
        return null;
    }
}
