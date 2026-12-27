package org.firstinspires.ftc.teamcode.Code_on_19oe12;

/** Геометрическая подсказка; сама по себе не означает готовность к запуску. */
public final class ShootingHint {
    public final double distanceToHive; // горизонтальная дистанция до опорной точки
    public final double fieldBearing;   // абсолютное направление в радианах
    public final double headingError;   // поворот робота: + влево, - вправо
    public final double forward, left;  // координаты цели в осях робота

    ShootingHint(double distanceToHive, double fieldBearing, double headingError,
                 double forward, double left) {
        this.distanceToHive = distanceToHive;
        this.fieldBearing = fieldBearing;
        this.headingError = headingError;
        this.forward = forward;
        this.left = left;
    }
}
