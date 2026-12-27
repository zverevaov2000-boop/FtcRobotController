package org.firstinspires.ftc.teamcode.Code_on_19oe12;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

public final class AprilTagLocator {
    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;
    private AprilTagProcessor processor;
    private VisionPortal portal;

    // Пороговые значения предварительные: проверить на неподвижном роботе.
    static final double MAX_HEIGHT_ERROR = 10.0; // дюймы
    static final double MAX_TILT_ERROR = Math.toRadians(20);
    private static final double MAX_FIELD_COORD = 80.0; // поле 144", небольшой запас
    private static final double AGREEMENT_DISTANCE = 12.0;
    private static final double AGREEMENT_ANGLE = Math.toRadians(20);
    private final double[] cameraPositionRobot;
    private final double[][] cameraRotationRobot;
    private final int[] observedUpperSides = new int[FieldState.Alliance.values().length];
    private final boolean[] conflictingUpperSides = new boolean[observedUpperSides.length];
    private String status = "Камера не запущена";

    /**
     * Робот: X вперёд, Y влево, Z вверх. Положение объектива в дюймах,
     * угол pitch положителен вверх от горизонтали. Камера без yaw/roll.
     */
    public AprilTagLocator(HardwareMap hardwareMap, Telemetry telemetry,
                           double forward, double left, double height, double pitchDegrees) {
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
        cameraPositionRobot = new double[]{forward, left, height};
        double p = Math.toRadians(pitchDegrees), c = Math.cos(p), s = Math.sin(p);
        // Столбцы — нативные оси камеры: right, down, forward.
        cameraRotationRobot = new double[][]{{0, s, c}, {-1, 0, 0}, {0, -c, s}};
    }

    public void initCamera() {
        if (portal != null) return;
        AprilTagLibrary.Builder library = new AprilTagLibrary.Builder();
        for (int id = FieldState.MIN_ID; id <= FieldState.MAX_ID; id++) {
            library.addTag(id, "Tag " + id, FieldState.TAG_SIZE_INCH, DistanceUnit.INCH);
        }
        try {
            processor = new AprilTagProcessor.Builder()
                .setTagLibrary(library.build())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();
            portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(processor)
                .build();
            status = "Ожидание кадра";
        } catch (RuntimeException e) {
            portal = null;
            processor = null;
            status = "Камера недоступна: " + e.getClass().getSimpleName();
        }
    }

    public String getStatus() { return status; }

    /** Сторона верхней ячейки из последнего согласованного кадра, 0 = неизвестна. */
    public int getObservedUpperSide(FieldState.Alliance alliance) {
        return observedUpperSides[alliance.ordinal()];
    }

    public boolean isHiveObservationConflicting(FieldState.Alliance alliance) {
        return conflictingUpperSides[alliance.ordinal()];
    }

    /** Неблокирующая обработка каждого нового кадра не более одного раза. */
    public Pose2d getCorrectionPose() {
        java.util.Arrays.fill(observedUpperSides, 0);
        java.util.Arrays.fill(conflictingUpperSides, false);
        if (portal == null) return null;
        List<AprilTagDetection> detections = processor.getFreshDetections();
        if (detections == null) {
            status = "Нет нового кадра";
            return null;
        }
        List<Candidate> candidates = new ArrayList<>();
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagSingleDetection)) continue;
            AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
            if (!FieldState.hasTag(single.id) || single.ftcPose == null
                    || single.rawPose == null || single.rawPose.R == null) continue;

            // FTC: X вправо, Y вперёд, Z вверх. Нативный AprilTag/OpenCV:
            // X вправо, Y вниз, Z вперёд; R из SDK уже в нативной системе.
            double[] translation = {single.ftcPose.x, -single.ftcPose.z, single.ftcPose.y};
            double[][] rotation = new double[3][3];
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    rotation[i][j] = single.rawPose.R.get(i, j);

            Candidate candidate = estimate(single.id, translation, rotation);
            if (candidate != null) {
                candidates.add(candidate);
                telemetry.addData("AprilTag " + single.id, "%s, dz=%.1f in, tilt=%.1f°",
                        candidate.high ? "верх" : "низ", candidate.heightError,
                        Math.toDegrees(candidate.tiltError));
            }
        }
        if (candidates.isEmpty()) {
            status = "Нет допустимой позы из " + detections.size() + " детекций";
            return null;
        }

        // Выбираем кластер согласованных поз. Противоречивые теги не усредняем.
        List<Candidate> best = new ArrayList<>();
        double bestError = Double.POSITIVE_INFINITY;
        for (Candidate anchor : candidates) {
            List<Candidate> cluster = new ArrayList<>();
            double error = 0;
            for (Candidate other : candidates) {
                if (Math.hypot(anchor.x - other.x, anchor.y - other.y) <= AGREEMENT_DISTANCE
                        && Math.abs(wrap(anchor.heading - other.heading)) <= AGREEMENT_ANGLE) {
                    cluster.add(other);
                    error += other.score;
                }
            }
            if (cluster.size() > best.size() || (cluster.size() == best.size() && error < bestError)) {
                best = cluster;
                bestError = error;
            }
        }
        if (candidates.size() > 1 && best.size() * 2 <= candidates.size()) {
            status = "Противоречивые позы тегов";
            return null;
        }
        double x = 0, y = 0, sin = 0, cos = 0;

        for (Candidate p : best) {
            int alliance = FieldState.allianceForTag(p.id).ordinal();
            int side = FieldState.sideForTag(p.id) * (p.high ? 1 : -1);
            if (observedUpperSides[alliance] != 0 && observedUpperSides[alliance] != side)
                conflictingUpperSides[alliance] = true;
            observedUpperSides[alliance] = side;
            x += p.x;
            y += p.y;
            sin += Math.sin(p.heading);
            cos += Math.cos(p.heading);
        }
        for (int i = 0; i < conflictingUpperSides.length; i++)
            if (conflictingUpperSides[i]) observedUpperSides[i] = 0;
        status = "Принято тегов: " + best.size() + "/" + candidates.size();
        return new Pose2d(x / best.size(), y / best.size(), Math.atan2(sin, cos));
    }

    Candidate estimate(int id, double[] translation, double[][] rotation) {
        if (!FieldState.hasTag(id) || !finite(translation) || translation[2] <= 0
                || !isRotation(rotation)) return null;
        Candidate low = solve(id, FieldState.getTag(id, false), translation, rotation);
        Candidate high = solve(id, FieldState.getTag(id, true), translation, rotation);
        // При правильном наблюдении только одна из двух поз согласуется с горизонтальным роботом.
        if (low != null && high != null) return null;
        return low != null ? low : high;
    }

    /**
     * T_field_robot = T_field_tag * inverse(T_camera_tag) * inverse(T_robot_camera).
     * Вектор translation задан от центра объектива до тега в нативных осях камеры.
     */
    private Candidate solve(int id, FieldState.TagLocation tag, double[] translation, double[][] rotation) {
        double[][] fieldCamera = multiply(tag.rotation, transpose(rotation));
        double[][] fieldRobot = multiply(fieldCamera, transpose(cameraRotationRobot));
        double[] cameraOffset = multiply(fieldCamera, translation);
        double[] robotOffset = multiply(fieldRobot, cameraPositionRobot);
        double[] robot = new double[3];
        for (int i = 0; i < 3; i++) robot[i] = tag.position[i] - cameraOffset[i] - robotOffset[i];

        double tilt = Math.acos(Math.max(-1, Math.min(1, fieldRobot[2][2])));
        double heading = Math.atan2(fieldRobot[1][0], fieldRobot[0][0]);
        if (!finite(robot) || !Double.isFinite(heading)
                || tilt > MAX_TILT_ERROR || Math.abs(robot[2]) > MAX_HEIGHT_ERROR
                || Math.abs(robot[0]) > MAX_FIELD_COORD || Math.abs(robot[1]) > MAX_FIELD_COORD)
            return null;
        return new Candidate(id, robot[0], robot[1], heading, robot[2], tilt, tag.high);
    }

    static final class Candidate {
        final double x, y, heading, heightError, tiltError, score;
        final boolean high;
        final int id;

        Candidate(int id, double x, double y, double heading, double heightError, double tiltError, boolean high) {
            this.id = id;
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.heightError = heightError;
            this.tiltError = tiltError;
            this.high = high;
            score = Math.abs(heightError) / MAX_HEIGHT_ERROR + tiltError / MAX_TILT_ERROR;
        }
    }

    private static boolean finite(double[] values) {
        for (double v : values) if (!Double.isFinite(v)) return false;
        return true;
    }

    private static boolean isRotation(double[][] r) {
        for (double[] row : r) if (!finite(row)) return false;
        double[][] product = multiply(r, transpose(r));
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                if (Math.abs(product[i][j] - (i == j ? 1 : 0)) > 0.02) return false;
        double det = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
                - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
                + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
        return Math.abs(det - 1) < 0.02;
    }

    static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    static double[][] transpose(double[][] a) {
        double[][] out = new double[3][3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) out[i][j] = a[j][i];
        return out;
    }

    static double[][] multiply(double[][] a, double[][] b) {
        double[][] out = new double[3][3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                for (int k = 0; k < 3; k++) out[i][j] += a[i][k] * b[k][j];
        return out;
    }

    static double[] multiply(double[][] a, double[] b) {
        double[] out = new double[3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) out[i] += a[i][j] * b[j];
        return out;
    }

    public void close() {
        if (portal != null) {
            portal.close();
            portal = null;
        }
    }
}

