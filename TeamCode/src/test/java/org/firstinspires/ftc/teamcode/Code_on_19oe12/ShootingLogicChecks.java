package org.firstinspires.ftc.teamcode.Code_on_19oe12;

import com.acmerobotics.roadrunner.Pose2d;

/**
 * Независимые проверки математики, без аппаратуры. Запуск main() с FTC/RoadRunner
 * в classpath или из IDE. Числа RPM/сервы ниже исключительно синтетические тестовые.
 */
public final class ShootingLogicChecks {
    private static int checks;

    private static void require(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static void near(double actual, double expected) {
        require(Math.abs(actual - expected) < 1e-7, actual + " != " + expected);
    }

    public static void main(String[] args) {
        ShootingProfile empty = new ShootingProfile();
        require(!empty.isCalibrated() && empty.calculate(30) == null, "empty calibration");
        ShootingProfile profile = new ShootingProfile(new double[][] {
                {20, 100, .2}, {40, 200, .6}
        });
        near(profile.calculate(20).rpm, 100);
        near(profile.calculate(40).servoPosition, .6);
        near(profile.calculate(30).rpm, 150);
        near(profile.calculate(30).servoPosition, .4);
        require(profile.calculate(19) == null && profile.calculate(41) == null
                && profile.calculate(Double.NaN) == null, "no extrapolation");
        for (double[][] invalid : new double[][][] {
                {{20, 100, .2}, {20, 200, .3}}, {{20, -100, .2}},
                {{20, 100, 1.1}}, {{Double.POSITIVE_INFINITY, 100, .2}}
        }) {
            boolean rejected = false;
            try { new ShootingProfile(invalid); }
            catch (IllegalArgumentException e) { rejected = true; }
            require(rejected, "invalid calibration accepted");
        }
        ShootingHintCalculator calculator = new ShootingHintCalculator();
        for (FieldState.Alliance color : FieldState.Alliance.values()) {
            for (int side : new int[] {-1, 1}) {
                double[] target = FieldState.getUpperReference(color, side);
                ShootingHint hint = calculator.calculate(
                        new Pose2d(target[0] - 20, target[1], Math.PI / 2), color, side);
                near(hint.distanceToHive, 20);
                near(hint.headingError, -Math.PI / 2);
                near(hint.forward, 0);
                near(hint.left, -20);
                require(calculator.calculate(new Pose2d(target[0], target[1], 0), color, side)
                        == null, "undefined bearing");
            }
        }
        require(calculator.calculate(new Pose2d(0, 0, 0), null, 1) == null, "no alliance");
        require(calculator.calculate(new Pose2d(0, 0, 0), FieldState.Alliance.RED, 0)
                == null, "no upper side");
        // Проверка преобразования 3D-поз для всех ID и обоих положений:
        // создаём детекцию известной позы, затем восстанавливаем исходную.
        double forward = 8 / 2.54, height = 21 / 2.54, pitch = Math.toRadians(43);
        double[][] robotCamera = {{0, Math.sin(pitch), Math.cos(pitch)},
                {-1, 0, 0}, {0, -Math.cos(pitch), Math.sin(pitch)}};
        AprilTagLocator locator = new AprilTagLocator(null, null, forward, 0, height, 43);
        for (int id = FieldState.MIN_ID; id <= FieldState.MAX_ID; id++) {
            int side = FieldState.sideForTag(id);
            double h = side > 0 ? Math.PI : 0;
            double x = side * 60;
            for (boolean high : new boolean[] {false, true}) {
                FieldState.TagLocation tag = FieldState.getTag(id, high);
                double y = tag.position[1];
                double[][] fieldRobot = {{Math.cos(h), -Math.sin(h), 0},
                        {Math.sin(h), Math.cos(h), 0}, {0, 0, 1}};
                double[][] fieldCamera = AprilTagLocator.multiply(fieldRobot, robotCamera);
                double[] offset = AprilTagLocator.multiply(fieldRobot, new double[]{forward, 0, height});
                double[] delta = {tag.position[0] - x - offset[0],
                        tag.position[1] - y - offset[1], tag.position[2] - offset[2]};
                double[][] cameraField = AprilTagLocator.transpose(fieldCamera);
                double[] translation = AprilTagLocator.multiply(cameraField, delta);
                double[][] rotation = AprilTagLocator.multiply(cameraField, tag.rotation);
                AprilTagLocator.Candidate candidate = locator.estimate(id, translation, rotation);
                require(candidate != null && candidate.high == high && candidate.id == id,
                        "tag " + id + " high=" + high);
                near(candidate.x, x);
                near(candidate.y, y);
                near(AprilTagLocator.wrap(candidate.heading - h), 0);
            }
        }
        System.out.println("Passed " + checks + " checks");
    }
}
