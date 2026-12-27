package org.firstinspires.ftc.teamcode.Code_on_19oe12;

import com.acmerobotics.roadrunner.Pose2d;

/** Расстояние и направление к верхней ячейке выбранного альянса. */
public final class ShootingHintCalculator {
    public ShootingHint calculate(Pose2d pose, FieldState.Alliance alliance, int upperSide) {
        if (pose == null || alliance == null || (upperSide != -1 && upperSide != 1))
            return null;
        double heading = pose.heading.toDouble();
        if (!Double.isFinite(pose.position.x) || !Double.isFinite(pose.position.y)
                || !Double.isFinite(heading)) return null;
        double[] target = FieldState.getUpperReference(alliance, upperSide);
        double dx = target[0] - pose.position.x;
        double dy = target[1] - pose.position.y;
        double distance = Math.hypot(dx, dy);
        if (distance <= 0 || !Double.isFinite(distance)) return null;
        double bearing = Math.atan2(dy, dx);
        double error = Math.atan2(Math.sin(bearing - heading), Math.cos(bearing - heading));
        double c = Math.cos(heading), s = Math.sin(heading);
        return new ShootingHint(distance, bearing, error, c * dx + s * dy, -s * dx + c * dy);
    }
}
