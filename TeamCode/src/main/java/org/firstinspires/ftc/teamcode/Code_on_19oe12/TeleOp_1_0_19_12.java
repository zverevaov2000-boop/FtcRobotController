package org.firstinspires.ftc.teamcode.Code_on_19oe12;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.hardware.Servo;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.RoadRunner.PinpointLocalizer;


@TeleOp(name="TeleOp_1_0_19_12", group = "TeleOp")
public class TeleOp_1_0_19_12 extends OpMode {

    // Моторы колёс
    private DcMotor leftBackMotor = null;
    private DcMotor rightFrontMotor = null;
    private DcMotor rightBackMotor = null;
    private DcMotor leftFrontMotor = null;

    // Мотор и серва пушки
    private DcMotorEx motorPushka = null;
    boolean bWasPressed = false;
    private boolean motorPushkaIsOn = false;
    // Скорость выходного вала мотор-редуктора, не колеса пушки.
    private static final double DEFAULT_SHOOTER_RPM = 1150.0;
    private static final double SHOOTER_RPM_STEP = 50.0;
    private static final long SHOOTER_NO_MOTION_TIMEOUT_NS = 2_000_000_000L;
    private double targetRPM = DEFAULT_SHOOTER_RPM;
    private double appliedRPM = 0.0;
    private long shooterLastMotionNs = 0;
    private String shooterFault = null;
    private boolean dpadRightWasPressed = false;
    private boolean dpadLeftWasPressed = false;

    private Servo servoPushka = null;
    private int servoPushkaPosition = 0;
    private boolean rightBumperWasPressed = false;
    private boolean leftBumperWasPressed = false;

    // Мотор и серва туннеля
    private DcMotor motorTunnel = null;
    boolean aWasPressed = false;
    private boolean motorTunnelIsOn = false;

    private CRServo servoTunnel = null;
    boolean yWasPressed = false;
    private boolean servoTunnelIsOn = false;

    private int motortunnelDirection = 1;
    private int servoTunnelDirection = 1;

    // Мотор захвата
    private DcMotor motorZaxvat = null;
    private boolean motorZaxvatIsOn = false;
    private int motorZaxvatDirection = 1;
    private boolean xWasPressed = false;

    // Одометрия
    private MecanumDrive drive;
    private PinpointLocalizer pinpoint;
    private boolean odometryReady;
    private double angularVelocity = Double.NaN;
    private AutoTurnController autoTurn;
    private AutoTurnController.Output turnOutput;

    // AprilTags
        // === APRILTAG ЛОКАЛИЗАЦИЯ ===
    private AprilTagLocator tagLocator;

        // Параметры коррекции
    private static final double CORRECTION_WEIGHT = 0.1;
    private static final int CORRECTION_INTERVAL = 10;
    private int correctionCounter = 0;
    private boolean absolutePoseKnown = false; // полевая привязка, не просто локальная одометрия
    private Pose2d pendingInitialPose;
    private long pendingInitialTimeNanos;
    private static final long INITIAL_CONFIRMATION_WINDOW_NS = 1_000_000_000L;
    private static final double MAX_CORRECTION_DISTANCE = 24.0; // дюймы, предварительно
    private static final double MAX_CORRECTION_ANGLE = Math.toRadians(35); // предварительно

    // Предварительные замеры: см; преобразуем в дюймы Road Runner при передаче.
    private static final double CAM_OFFSET_X = 8.0 / 2.54;
    private static final double CAM_OFFSET_Y = 0.0; // пока считаем камеру по центру
    private static final double CAM_HEIGHT = 21.0 / 2.54;
    private static final double CAM_PITCH = 43.0; // вверх от горизонтали
    private static final double IN_PER_TICK = 0.001987; //калибровка через pintpointtunner
    private ShootingHintCalculator hintCalculator;

    // === АВТОМАТИЧЕСКАЯ СТРЕЛЬБА ===
    private ShootingProfile shootingProfile;
    private boolean autoShootingMode = false;  // false = ручной, true = по позиции
    private boolean backWasPressed = false;    // для переключения режима
    private FieldState.Alliance alliance;
    private final int[] upperSides = new int[FieldState.Alliance.values().length];
    private final long[] upperSeenNs = new long[upperSides.length];
    // Программный таймаут актуальности наблюдения; проверить при реальных переворотах.
    private static final long HIVE_OBSERVATION_TIMEOUT_NS = INITIAL_CONFIRMATION_WINDOW_NS;
    private ShootingHint currentHint;
    private ShootingProfile.Setpoint autoSetpoint;
    private String autoStatus = "Нет автоуставки";

    public void init() {

        // Моторы колёс
        leftBackMotor = hardwareMap.get(DcMotor.class, "leftBack");
        leftFrontMotor = hardwareMap.get(DcMotor.class, "leftFront");
        rightFrontMotor = hardwareMap.get(DcMotor.class, "rightFront");
        rightBackMotor = hardwareMap.get(DcMotor.class, "rightBack");

        leftBackMotor.setDirection(DcMotor.Direction.REVERSE);
        rightBackMotor.setDirection(DcMotor.Direction.FORWARD);
        leftFrontMotor.setDirection(DcMotor.Direction.REVERSE);
        rightFrontMotor.setDirection(DcMotor.Direction.FORWARD);

        //  Мотор и серва пушки
        motorPushka = hardwareMap.get(DcMotorEx.class, "motorPushka");
        motorPushka.setDirection(DcMotor.Direction.REVERSE);
        motorPushka.setPower(0);
        motorPushka.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        servoPushka = hardwareMap.get(Servo.class, "servoPushka");
        servoPushka.setDirection(Servo.Direction.REVERSE);


        // Мотор и серва туннеля
        motorTunnel = hardwareMap.get(DcMotor.class, "motorTunnel");
        motorTunnel.setDirection(DcMotor.Direction.REVERSE);
        motorTunnel.setPower(0);

        servoTunnel = hardwareMap.get(CRServo.class, "servoTunnel");
        servoTunnel.setDirection(CRServo.Direction.REVERSE);
        servoTunnel.setPower(0);

        // Мотор захвата
        motorZaxvat = hardwareMap.get(DcMotor.class, "motorZaxvat");
        motorZaxvat.setDirection(DcMotor.Direction.REVERSE);
        motorZaxvat.setPower(0);

        // AprilTags

        tagLocator = new AprilTagLocator(hardwareMap, telemetry,
                CAM_OFFSET_X, CAM_OFFSET_Y, CAM_HEIGHT, CAM_PITCH);
        tagLocator.initCamera();

        hintCalculator = new ShootingHintCalculator();
        shootingProfile = new ShootingProfile();

        // Не блокируем INIT в ожидании камеры. Pinpoint пока в локальной системе.
        Pose2d initialPose = new Pose2d(0, 0, 0);
        pinpoint = new PinpointLocalizer(hardwareMap, IN_PER_TICK, initialPose);
        drive = new MecanumDrive(hardwareMap, initialPose, pinpoint);
    }

    @Override
    public void init_loop() {
        updateLocalization(true);
        // Выбор альянса до START, ручные клавиши в основном цикле не меняются.
        if (gamepad1.dpad_left && !gamepad1.dpad_right) alliance = FieldState.Alliance.RED;
        if (gamepad1.dpad_right && !gamepad1.dpad_left) alliance = FieldState.Alliance.BLUE;
        telemetry.addData("Альянс (INIT)", alliance == null ? "LEFT красный / RIGHT синий" : alliance);
        telemetry.addData("Локализация", absolutePoseKnown
                ? "Абсолютная привязка" : "Ожидание двух согласованных кадров");
        telemetry.addData("Камера", tagLocator.getStatus());
        telemetry.addData("Автодоворот (INIT)", AutoTurnTuning.snapshot().valid()
                ? "Параметры заданы" : "Заблокирован: проверь POLARITY/параметры");
        reportShooterEncoderTelemetry();
        telemetry.update();
    }

    // Одометрия обновляется ровно один раз на цикл, до чтения камеры.
    private void updateLocalization(boolean initializing) {
        PoseVelocity2d velocity = drive.updatePoseEstimate();
        angularVelocity = velocity != null ? velocity.angVel : Double.NaN;
        odometryReady = pinpoint.driver.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        Pose2d odomPose = drive.localizer.getPose();
        if (!odometryReady || !isFinitePose(odomPose)) {
            absolutePoseKnown = false;
            pendingInitialPose = null;
            java.util.Arrays.fill(upperSides, 0);
            java.util.Arrays.fill(upperSeenNs, 0L);
            // Не переносим запоздалый кадр на новую одометрическую систему.
            tagLocator.getCorrectionPose();
            telemetry.addData("Коррекция", "Pinpoint не готов / некорректная поза");
            return;
        }
        if (!initializing && ++correctionCounter < CORRECTION_INTERVAL) return;
        correctionCounter = 0;
        Pose2d cameraPose = tagLocator.getCorrectionPose();
        if (!isFinitePose(cameraPose)) return;
        if (!absolutePoseKnown) {
            // Два согласованных новых кадра защищают от одиночной ложной привязки.
            // Во время движения переносим предыдущую гипотезу с учётом одометрии:
            // проверяем не сами позы, а поправку field <- odometry.
            Pose2d offset = cameraPose.times(odomPose.inverse());
            long now = System.nanoTime();
            if (pendingInitialPose != null && now - pendingInitialTimeNanos <= INITIAL_CONFIRMATION_WINDOW_NS &&
                    Math.hypot(offset.position.x - pendingInitialPose.position.x,
                            offset.position.y - pendingInitialPose.position.y) <= 8.0 &&
                    Math.abs(AprilTagLocator.wrap(offset.heading.toDouble()
                            - pendingInitialPose.heading.toDouble())) <= Math.toRadians(15)) {
                drive.localizer.setPose(cameraPose);
                absolutePoseKnown = true;
                acceptHiveObservations();
                pendingInitialPose = null;
                telemetry.addData("Коррекция", "Первая абсолютная привязка");
            } else {
                pendingInitialPose = offset;
                pendingInitialTimeNanos = now;
            }
            return;
        }

        // После первой привязки крупные выбросы камеры не сдвигают координаты резко.
        double dx = cameraPose.position.x - odomPose.position.x;
        double dy = cameraPose.position.y - odomPose.position.y;
        double dh = AprilTagLocator.wrap(cameraPose.heading.toDouble() - odomPose.heading.toDouble());
        telemetry.addData("Расхождение камеры", "%.1f in, %.1f°",
                Math.hypot(dx, dy), Math.toDegrees(dh));
        if (Math.hypot(dx, dy) > MAX_CORRECTION_DISTANCE || Math.abs(dh) > MAX_CORRECTION_ANGLE) {
            telemetry.addData("Коррекция", "Выброс отклонён");
            return;
        }
        double weight = initializing ? 1.0 : CORRECTION_WEIGHT;
        drive.localizer.setPose(new Pose2d(odomPose.position.x + weight * dx,
                odomPose.position.y + weight * dy, odomPose.heading.toDouble() + weight * dh));
        acceptHiveObservations();
        telemetry.addData("Коррекция", "Применена");
    }

    private static boolean isFinitePose(Pose2d pose) {
        return pose != null && Double.isFinite(pose.position.x)
                && Double.isFinite(pose.position.y) && Double.isFinite(pose.heading.toDouble());
    }

    private void acceptHiveObservations() {
        long now = System.nanoTime();
        for (FieldState.Alliance color : FieldState.Alliance.values()) {
            int side = tagLocator.getObservedUpperSide(color);
            int i = color.ordinal();
            if (tagLocator.isHiveObservationConflicting(color)) {
                upperSides[i] = 0;
                upperSeenNs[i] = 0;
            } else if (side != 0) {
                if (color == alliance && autoShootingMode && motorPushkaIsOn
                        && upperSides[i] != 0 && upperSides[i] != side)
                    stopShooterWithFault("Улей перевернулся, включи B повторно");
                upperSides[i] = side;
                upperSeenNs[i] = now;
            }
        }
    }

    private void updateShootingSolution() {
        currentHint = null;
        autoSetpoint = null;
        if (!absolutePoseKnown || !odometryReady) {
            autoStatus = "Нет привязки к полю";
            return;
        }
        if (alliance == null) {
            autoStatus = "Альянс не выбран в INIT";
            return;
        }
        int i = alliance.ordinal();
        if (upperSides[i] == 0 || System.nanoTime() - upperSeenNs[i] > HIVE_OBSERVATION_TIMEOUT_NS) {
            autoStatus = "Нет свежего наблюдения верхней ячейки";
            return;
        }
        currentHint = hintCalculator.calculate(drive.localizer.getPose(), alliance, upperSides[i]);
        if (currentHint == null) {
            autoStatus = "Некорректная геометрия";
            return;
        }
        if (!shootingProfile.isCalibrated()) {
            autoStatus = "Нет калибровки RPM/сервы";
            return;
        }
        ShootingProfile.Setpoint candidate = shootingProfile.calculate(currentHint.distanceToHive);
        if (candidate == null) {
            autoStatus = "Вне калиброванного диапазона";
            return;
        }
        if (candidate.rpm > getShooterMaxRPM()) {
            autoStatus = "Авто RPM выше лимита профиля мотора";
            return;
        }
        autoSetpoint = candidate;
        autoStatus = "Уставка рассчитана";
    }

    @Override
    public void start() {
        // Фиксируем проверяемые настройки на весь текущий запуск.
        autoTurn = new AutoTurnController(AutoTurnTuning.snapshot());
        turnOutput = null;
        // Нажатие в INIT не должно запускать механизмы при START.
        bWasPressed = gamepad1.b;
        aWasPressed = gamepad1.a;
        xWasPressed = gamepad1.x;
        yWasPressed = gamepad1.y;
        backWasPressed = gamepad1.back;
        dpadLeftWasPressed = gamepad1.dpad_left;
        dpadRightWasPressed = gamepad1.dpad_right;
        leftBumperWasPressed = gamepad1.left_bumper;
        rightBumperWasPressed = gamepad1.right_bumper;
    }

    private void updateDrive(boolean modeChanged) {
        double y = gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;
        boolean manual = AutoTurnController.manualOverride(x, y, rotate);
        int targetId = currentHint != null && alliance != null
                ? 2 * alliance.ordinal() + (upperSides[alliance.ordinal()] > 0 ? 2 : 1) : 0;
        turnOutput = autoTurn.update(gamepad1.right_trigger, manual, modeChanged,
                currentHint != null && absolutePoseKnown && odometryReady,
                targetId, currentHint != null ? currentHint.headingError : Double.NaN,
                angularVelocity, System.nanoTime() / 1e9);
        if (turnOutput.active) {
            // Автодоворот строго на месте. Подача и мотор пушки не затрагиваются.
            x = y = 0;
            rotate = turnOutput.turn;
        } else if (turnOutput.status != AutoTurnController.Status.WAITING && !manual
                && gamepad1.right_trigger > 0.15) {
            // После отмены удерживаем ноль до отпускания, если оператор
            // не взял шасси под ручное управление. Не переносим дрейф стиков.
            x = y = rotate = 0;
        }
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(rotate))
            x = y = rotate = 0;
        double lb = x + y - rotate;
        double lf = y - x - rotate;
        double rf = x + y + rotate;
        double rb = y - x + rotate;
        double scale = Math.max(1.0, Math.max(Math.max(Math.abs(lb), Math.abs(lf)),
                Math.max(Math.abs(rf), Math.abs(rb))));
        leftBackMotor.setPower(lb / scale);
        leftFrontMotor.setPower(lf / scale);
        rightFrontMotor.setPower(rf / scale);
        rightBackMotor.setPower(rb / scale);
    }

    private String turnStatusText() {
        if (turnOutput == null) return "Не запущен";
        switch (turnOutput.status) {
            case WAITING: return "Удерживай RT";
            case RELEASE_REQUIRED: return "Отпусти RT перед включением";
            case DISABLED: return "Заблокирован: проверь POLARITY/параметры в INIT";
            case MANUAL_OVERRIDE: return "Ручное управление, отпусти RT";
            case MODE_CHANGED: return "Режим сменился, отпусти RT";
            case TARGET_UNAVAILABLE: return "Нет достоверной цели/скорости, отпусти RT";
            case TARGET_CHANGED: return "Ячейка сменилась, отпусти RT";
            case TOO_FAR: return "Слишком большая угловая ошибка, подрули вручную";
            case LOOP_TIMEOUT: return "Задержка цикла, отпусти RT";
            case ATTEMPT_TIMEOUT: return "Истекло время попытки, отпусти RT";
            case TURNING: return "Доворот";
            case SETTLING: return "Стабилизация";
            case ALIGNED: return "Направление стабильно (не готовность пушки)";
            default: return "Неизвестно";
        }
    }

    @Override
    public void loop() {
        updateLocalization(false);

        // Сначала получаем актуальную геометрию и фронт переключения режима.
        updateShootingSolution();
        boolean modeChanged = gamepad1.back && !backWasPressed;
        updateDrive(modeChanged);

        if (modeChanged) {
            autoShootingMode = !autoShootingMode;
            // При переходе между режимами требуется отдельное включение B.
            motorPushkaIsOn = false;
            shooterLastMotionNs = 0;
            shooterFault = null;
        }
        backWasPressed = gamepad1.back;

        if (!modeChanged && gamepad1.b && !bWasPressed) {
            if (autoShootingMode && autoSetpoint == null) {
                stopShooterWithFault(autoStatus);
            } else {
                motorPushkaIsOn = !motorPushkaIsOn;
                shooterFault = null;
                shooterLastMotionNs = 0;
            }
        }
        bWasPressed = gamepad1.b;

        if (autoShootingMode) {
            // При невалидной автоуставке не двигаем серву и не включаем мотор.
            if (autoSetpoint != null) servoPushka.setPosition(autoSetpoint.servoPosition);
        } else {
            double maxRPM = getShooterMaxRPM();
            if (gamepad1.dpad_right && !dpadRightWasPressed && maxRPM > 0 && targetRPM < maxRPM)
                targetRPM = Math.min(maxRPM, targetRPM + SHOOTER_RPM_STEP);
            if (gamepad1.dpad_left && !dpadLeftWasPressed) {
                double fromRPM = maxRPM > 0 ? Math.min(targetRPM, maxRPM) : targetRPM;
                targetRPM = Math.max(0.0, fromRPM - SHOOTER_RPM_STEP);
            }
            if (gamepad1.right_bumper && !rightBumperWasPressed)
                servoPushkaPosition = Math.min(4, servoPushkaPosition + 1);
            if (gamepad1.left_bumper && !leftBumperWasPressed)
                servoPushkaPosition = Math.max(0, servoPushkaPosition - 1);
            servoPushka.setPosition(servoPushkaPosition * 0.25);
        }
        // Фронты кнопок запоминаем в обоих режимах.
        rightBumperWasPressed = gamepad1.right_bumper;
        leftBumperWasPressed = gamepad1.left_bumper;
        dpadRightWasPressed = gamepad1.dpad_right;
        dpadLeftWasPressed = gamepad1.dpad_left;
        updateShooterMotor();

        // Мотор и серва туннеля
        if (gamepad1.dpad_up) {
            motortunnelDirection = -1;
            servoTunnelDirection = -1;
        } else {
            motortunnelDirection = 1;
            servoTunnelDirection = 1;
        }

        if (gamepad1.a && !aWasPressed) {
            motorTunnelIsOn = !motorTunnelIsOn;
        }
        aWasPressed = gamepad1.a;

        if (motorTunnelIsOn) {
            motorTunnel.setPower(1.0 * motortunnelDirection);
        } else {
            motorTunnel.setPower(0.0);
        }


        if (gamepad1.y && !yWasPressed) {
            servoTunnelIsOn = !servoTunnelIsOn;
        }
        yWasPressed = gamepad1.y;

        if (servoTunnelIsOn) {
            servoTunnel.setPower(1.0 * servoTunnelDirection);
        } else {
            servoTunnel.setPower(0.0);
        }

        // Мотор захвата
        // Направление меняется при удержании dpad_up (как у туннеля)
        if (gamepad1.dpad_up) {
            motorZaxvatDirection = -1;
        } else {
            motorZaxvatDirection = 1;
        }

        if (gamepad1.x && !xWasPressed) {
            motorZaxvatIsOn = !motorZaxvatIsOn;
        }
        xWasPressed = gamepad1.x;

        if (motorZaxvatIsOn) {
            motorZaxvat.setPower(1.0 * motorZaxvatDirection);
        } else {
            motorZaxvat.setPower(0.0);
        }

        Pose2d currentPose = drive.localizer.getPose();

        // Вывод данных
        telemetry.addData("Локализация", absolutePoseKnown
                ? "Абсолютная привязка" : "Локальная одометрия (не координаты поля)");
        telemetry.addData("Камера", tagLocator.getStatus());
        telemetry.addData("X (сантиметры)", "%.2f", currentPose.position.x * 2.54);
        telemetry.addData("Y (сантиметры)", "%.2f", currentPose.position.y * 2.54);
        telemetry.addData("Угол (градусы)", "%.1f°", Math.toDegrees(currentPose.heading.toDouble()));
        telemetry.addData("", "");

        telemetry.addData("Альянс", alliance == null ? "Не выбран" : alliance);
        telemetry.addData("Pinpoint", odometryReady ? "READY" : "Не готов");
        telemetry.addData("Авто-расчёт", autoStatus);
        telemetry.addData("Автодоворот (RT)", turnStatusText());
        telemetry.addData("Угловая скорость (град/с)", "%.1f", Math.toDegrees(angularVelocity));
        if (turnOutput != null && turnOutput.active)
            telemetry.addData("Команда поворота", "%.3f", turnOutput.turn);
        if (currentHint != null) {
            telemetry.addData("Верхняя ячейка", upperSides[alliance.ordinal()] > 0 ? "+X" : "-X");
            telemetry.addData("Горизонтальная дистанция до полосы меток", "%.1f in / %.1f cm",
                    currentHint.distanceToHive, currentHint.distanceToHive * 2.54);
            telemetry.addData("Направление цели", "%.1f°", Math.toDegrees(currentHint.fieldBearing));
            telemetry.addData("Повернуть робота (+ влево)", "%.1f°", Math.toDegrees(currentHint.headingError));
        }
        telemetry.addData("Режим пушки", autoShootingMode ? "АВТО" : "РУЧНОЙ");
        if (autoShootingMode) {
            if (autoSetpoint != null) {
                telemetry.addData("Авто RPM", "%.1f", autoSetpoint.rpm);
                telemetry.addData("Авто серва", "%.3f", autoSetpoint.servoPosition);
            }
        } else {
            telemetry.addData("Ручная уставка (RPM)", "%.1f", targetRPM);
            telemetry.addData("Ручная серва", "%.2f", servoPushkaPosition * 0.25);
        }

        reportShooterEncoderTelemetry();
        telemetry.update();
    }
    /**
     * Верхний предел скорости по профилю мотора в Robot Configuration.
     * Профиль должен соответствовать мотору и установленным картриджам редуктора.
     */
    private double getShooterMaxRPM() {
        MotorConfigurationType type = motorPushka.getMotorType();
        double ticksPerRev = type.getTicksPerRev();
        double maxTicksPerSec = type.getAchieveableMaxTicksPerSecond();
        if (!Double.isFinite(ticksPerRev) || ticksPerRev <= 0
                || !Double.isFinite(maxTicksPerSec) || maxTicksPerSec <= 0) {
            return 0.0;
        }
        double rpm = maxTicksPerSec * 60.0 / ticksPerRev;
        return Double.isFinite(rpm) ? rpm : 0.0;
    }

    private void updateShooterMotor() {
        DcMotor.RunMode mode = DcMotor.RunMode.RUN_USING_ENCODER;
        if (motorPushka.getMode() != mode) {
            motorPushka.setPower(0.0);
            motorPushka.setMode(mode);
            shooterLastMotionNs = 0;
        }

        appliedRPM = 0.0;
        if (!motorPushkaIsOn) {
            motorPushka.setPower(0.0);
            shooterLastMotionNs = 0;
            return;
        }

        if (autoShootingMode && autoSetpoint == null) {
            stopShooterWithFault(autoStatus);
            return;
        }

        double maxRPM = getShooterMaxRPM();
        if (maxRPM <= 0 || !Double.isFinite(maxRPM)) {
            stopShooterWithFault("Проверь профиль мотора в Robot Configuration");
            return;
        }

        double requestedRPM = autoShootingMode ? autoSetpoint.rpm : targetRPM;
        if (!Double.isFinite(requestedRPM) || (autoShootingMode && requestedRPM > maxRPM)) {
            stopShooterWithFault("Недопустимая уставка RPM");
            return;
        }
        appliedRPM = Math.min(requestedRPM, maxRPM);
        if (appliedRPM <= 0) {
            stopShooterWithFault("Уставка RPM равна нулю");
            return;
        }

        double ticksPerRev = motorPushka.getMotorType().getTicksPerRev();
        double measuredTicksPerSec = motorPushka.getVelocity();
        if (!Double.isFinite(measuredTicksPerSec)) {
            stopShooterWithFault("Некорректная скорость энкодера");
            return;
        }

        // При отсутствии движения по энкодеру не оставляем PIDF на полной мощности.
        long now = System.nanoTime();
        if (shooterLastMotionNs == 0 || measuredTicksPerSec > 1.0) {
            shooterLastMotionNs = now;
        } else if (now - shooterLastMotionNs >= SHOOTER_NO_MOTION_TIMEOUT_NS) {
            stopShooterWithFault("Нет движения по энкодеру (проверь мотор/энкодер)");
            return;
        }

        // Встроенный регулятор скорости REV Hub: уставка в тиках/сек.
        motorPushka.setVelocity(appliedRPM * ticksPerRev / 60.0);
    }

    private void stopShooterWithFault(String reason) {
        motorPushka.setPower(0.0);
        motorPushkaIsOn = false;
        appliedRPM = 0.0;
        shooterLastMotionNs = 0;
        shooterFault = reason;
    }

    private void reportShooterEncoderTelemetry() {
        MotorConfigurationType motorType = motorPushka.getMotorType();
        double ticksPerRev = motorType.getTicksPerRev();
        double ticksPerSec = motorPushka.getVelocity();

        telemetry.addData("Пушка: конфиг (тики/об)", "%.2f", ticksPerRev);
        telemetry.addData("Пушка: конфиг (макс. RPM)", "%.1f", motorType.getMaxRPM());
        telemetry.addData("Пушка: лимит RPM", "%.1f", getShooterMaxRPM());
        telemetry.addData("Пушка: энкодер (тики)", motorPushka.getCurrentPosition());
        telemetry.addData("Пушка: скорость (тики/с)", "%.1f", ticksPerSec);

        if (Double.isFinite(ticksPerRev) && ticksPerRev > 0 && Double.isFinite(ticksPerSec)) {
            double measuredRPM = ticksPerSec * 60.0 / ticksPerRev;
            telemetry.addData("Пушка: RPM по конфигу", "%.1f", measuredRPM);
            if (motorPushkaIsOn) telemetry.addData("Пушка: ошибка RPM", "%.1f", appliedRPM - measuredRPM);
        } else {
            telemetry.addData("Пушка: RPM по конфигу", "Некорректные данные");
        }
        telemetry.addData("Пушка: состояние", motorPushkaIsOn ? "ВКЛ" : "ВЫКЛ");
        telemetry.addData("Пушка: регулятор", "PIDF REV Hub");
        telemetry.addData("Пушка: активная уставка RPM", "%.1f", appliedRPM);
        if (!autoShootingMode) {
            telemetry.addData("Пушка: уставка RPM", "%.1f", targetRPM);
            if (targetRPM > getShooterMaxRPM()) {
                telemetry.addData("Пушка: предупреждение", "Уставка выше лимита профиля мотора");
            }
        }
        if (shooterFault != null) {
            telemetry.addData("Пушка: ошибка", shooterFault);
        }
    }
    @Override
    public void stop() {
        if (motorPushka != null) {
            motorPushka.setPower(0.0);
        }
        if (leftBackMotor != null) leftBackMotor.setPower(0);
        if (leftFrontMotor != null) leftFrontMotor.setPower(0);
        if (rightBackMotor != null) rightBackMotor.setPower(0);
        if (rightFrontMotor != null) rightFrontMotor.setPower(0);
        if (motorTunnel != null) motorTunnel.setPower(0);
        if (servoTunnel != null) servoTunnel.setPower(0);
        if (motorZaxvat != null) motorZaxvat.setPower(0);
        if (tagLocator != null) {
            tagLocator.close();
        }
    }
}

