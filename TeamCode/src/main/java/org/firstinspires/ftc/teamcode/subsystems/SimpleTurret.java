package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.math.MathUtils;
import org.firstinspires.ftc.teamcode.math.PIDFController;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@Configurable
public class SimpleTurret {

    public enum State { IDLE, SEARCHING, LOCKED, COASTING } // Добавил COASTING (удержание при кратковременной потере)
    private State currentState = State.IDLE;

    private final DcMotorEx motor;
    private final PIDFController controller;

    public static double TICKS_PER_RADIAN = 191.0;
    public static double LIMIT_MIN = Math.toRadians(-90);
    public static double LIMIT_MAX = Math.toRadians(90);

    // PID-ы (твои настройки)
    public static double ODO_P = 0.7;
    public static double ODO_I = 0.0;
    public static double ODO_D = 0.03;

    public static double VIS_P = 0.7;
    public static double VIS_I = 0.0;
    public static double VIS_D = 0.03;

    public static double kS = 0.0;

    // === НОВЫЕ ПЕРЕМЕННЫЕ ДЛЯ ФИКСА ===
    private double headingOffset = 0; // Поправка одометрии относительно камеры
    private ElapsedTime timeSinceLastSeen = new ElapsedTime(); // Таймер потери тега
    private static final double VISION_TIMEOUT = 0.2; // Ждем 0.2 сек перед возвратом в SEARCHING

    private double targetAngle = 0;
    private int targetTagId = -1;
    private double targetX = 0, targetY = 0;

    public SimpleTurret(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, "turret");
        motor.setDirection(DcMotor.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        controller = new PIDFController(ODO_P, ODO_I, ODO_D, 0, kS);
    }

    public void track(int id, double x, double y) {
        this.targetTagId = id;
        this.targetX = x;
        this.targetY = y;
        // Если были в IDLE, начинаем искать. Если уже LOCKED, не сбрасываем состояние.
        if (currentState == State.IDLE) currentState = State.SEARCHING;
    }

    public void idle() {
        this.currentState = State.IDLE;
        this.targetTagId = -1;
        this.targetAngle = 0;
        this.headingOffset = 0; // Сбрасываем офсет при полной остановке
    }

    public void update(Pose robotPose, Vision vision) {
        double currentAngle = getCurrentAngle();
        AprilTagDetection tag = (vision != null) ? vision.getTarget(targetTagId) : null;

        // Обновляем таймер видимости
        if (tag != null) {
            timeSinceLastSeen.reset();
        }

        switch (currentState) {
            case IDLE:
                controller.setPIDF(ODO_P, ODO_I, ODO_D, 0, kS);
                targetAngle = 0;
                break;

            case SEARCHING:
                controller.setPIDF(ODO_P, ODO_I, ODO_D, 0, kS);

                if (robotPose != null) {
                    // Считаем "чистую" одометрию + прибавляем накопленный offset
                    double rawOdoAngle = calculateRawOdometryAngle(robotPose);
                    targetAngle = MathUtils.normalizeAngle(rawOdoAngle + headingOffset);
                }

                // Если увидели тег -> переходим в LOCKED
                if (tag != null) {
                    currentState = State.LOCKED;
                }
                break;

            case LOCKED:
                controller.setPIDF(VIS_P, VIS_I, VIS_D, 0, kS);

                if (tag != null) {
                    // 1. Считаем реальный угол на тег по камере
                    double bearingRad = Math.toRadians(tag.ftcPose.bearing);
                    double visionTargetAngle = currentAngle + bearingRad; // Где реально цель

                    // 2. Ставим это как цель
                    targetAngle = visionTargetAngle;

                    // 3. === МАГИЯ ===
                    // Считаем, где одометрия ДУМАЕТ находится цель прямо сейчас
                    double theoreticalOdoAngle = calculateRawOdometryAngle(robotPose);

                    // Вычисляем ошибку одометрии: Разница между Реальностью (Vision) и Теорией (Odo)
                    // Мы постоянно обновляем этот offset, пока видим тег
                    headingOffset = MathUtils.normalizeAngle(visionTargetAngle - theoreticalOdoAngle);

                } else {
                    // Тег потерян!
                    // Если прошло мало времени -> переходим в режим ожидания (COASTING)
                    // Если прошло много времени -> SEARCHING
                    if (timeSinceLastSeen.seconds() < VISION_TIMEOUT) {
                        currentState = State.COASTING;
                    } else {
                        currentState = State.SEARCHING;
                    }
                }
                break;

            case COASTING:
                // Режим "Плавного перехода". Мы используем ОДОМЕТРИЮ, но с ПОПРАВКОЙ,
                // которую запомнили в последний момент, когда видели тег.
                // Это предотвращает рывок.

                controller.setPIDF(VIS_P, VIS_I, VIS_D, 0, kS); // Оставляем мягкий PID пока что

                if (tag != null) {
                    currentState = State.LOCKED; // Тег вернулся, всё ок
                } else if (timeSinceLastSeen.seconds() > VISION_TIMEOUT) {
                    currentState = State.SEARCHING; // Долго нет тега, переходим в жесткий поиск
                }

                // Продолжаем вестись по одометрии с учетом сохраненного headingOffset
                double rawOdoAngle = calculateRawOdometryAngle(robotPose);
                targetAngle = MathUtils.normalizeAngle(rawOdoAngle + headingOffset);
                break;
        }

        // 2. ИСПОЛНЕНИЕ
        targetAngle = Range.clip(targetAngle, LIMIT_MIN, LIMIT_MAX);
        double error = MathUtils.normalizeAngle(targetAngle - currentAngle);

        double power = controller.calculate(error);

        if (currentAngle >= LIMIT_MAX && power > 0) power = 0;
        if (currentAngle <= LIMIT_MIN && power < 0) power = 0;

        motor.setPower(power);
    }

    // Выделил чистый расчет угла в отдельный метод
    private double calculateRawOdometryAngle(Pose pose) {
        double dx = targetX - pose.getX();
        double dy = targetY - pose.getY();
        double globalAngle = Math.atan2(dy, dx);
        double relativeAngle = globalAngle - pose.getHeading();
        return MathUtils.normalizeAngle(relativeAngle);
    }

    public double getCurrentAngle() {
        return motor.getCurrentPosition() / TICKS_PER_RADIAN;
    }

    public String getState() {
        return currentState.toString();
    }
}