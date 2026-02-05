package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.*;

@TeleOp(name = "🔥 FINAL COMBINED TELEOP", group = "Final")
public class FinalCombinedTeleOp extends OpMode {

    // === СИСТЕМЫ ===
    private Follower follower;
    private SimpleTurret turret;
    private Shooter shooter;
    private Intake intake;
    private Vision vision;
    private Hood hood;
    private Claw claw;

    // Массив моторов чисто для переключения режимов (без списков и лишней логики)
    private DcMotorEx[] motors;
    private boolean isBraking = false; // Чтобы не спамить команду настройки моторов

    // === КООРДИНАТЫ ===
    private static final double TARGET_X = 138;
    private static final double TARGET_Y = 138;
    private static final int TAG_ID = 24;
    private static final Pose START_POSE = new Pose(133.4, 8, 0);

    public enum RobotState { IDLE, INTAKE, OUTTAKE, PREP_SHOOT, SHOOTING }
    private RobotState currentState = RobotState.IDLE;
    public static double STATIC_HOOD_POS = 0.3;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(START_POSE);

        // === ПРОСТО БЕРЕМ МОТОРЫ ===
        // Нам нужно доступ к ним, чтобы менять режим (BRAKE/FLOAT)
        motors = new DcMotorEx[]{
                hardwareMap.get(DcMotorEx.class, "leftFront"),
                hardwareMap.get(DcMotorEx.class, "leftRear"),
                hardwareMap.get(DcMotorEx.class, "rightFront"),
                hardwareMap.get(DcMotorEx.class, "rightRear")
        };

        // Остальные механизмы
        turret = new SimpleTurret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        vision = new Vision(hardwareMap);
        hood = new Hood(hardwareMap);
        claw = new Claw(hardwareMap);
        claw.close();

        telemetry.addLine("READY.");
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
    }

    @Override
    public void loop() {
        follower.update();
        shooter.update();
        Pose pose = follower.getPose();

        // Сброс позы
        if (gamepad1.options) follower.setPose(START_POSE);

        // === ГЛАВНАЯ ЛОГИКА ШАССИ (ТОРМОЗ + SLOW) ===

        if (gamepad1.b) {
            // >>> НАЖАЛИ B: ТОРМОЗИМ В ПОЛ <<<

            // 1. Отправляем 0 на приводы (чтобы Pedro не пытался ехать)
            follower.setTeleOpDrive(0, 0, 0, false);

            // 2. Включаем жесткий тормоз моторов (один раз, при нажатии)
            if (!isBraking) {
                for (DcMotorEx m : motors) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                isBraking = true;
            }

        } else {
            // >>> ОТПУСТИЛИ B: ЕДЕМ <<<

            // 1. Возвращаем режим скольжения (FLOAT), если до этого тормозили
            if (isBraking) {
                for (DcMotorEx m : motors) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                isBraking = false;
            }

            // 2. Слоу мод и управление
            double speedMultiplier = gamepad1.right_bumper ? 0.3 : 1.0;
            double turn = Math.pow((gamepad1.left_trigger - gamepad1.right_trigger), 3);

            follower.setTeleOpDrive(
                    -gamepad1.left_stick_y * speedMultiplier,
                    -gamepad1.left_stick_x * speedMultiplier,
                    turn * speedMultiplier,
                    false
            );
        }

        // === ЛОГИКА МЕХАНИЗМОВ ===
        boolean aim = gamepad2.left_trigger > 0.1;
        boolean fire = gamepad2.right_trigger > 0.1;

        switch (currentState) {
            case IDLE:
                shooter.setTargetRPM(0);
                intake.stop();
                claw.close();

                if (aim) currentState = RobotState.PREP_SHOOT;
                else if (gamepad2.b) currentState = RobotState.INTAKE;
                else if (gamepad2.dpad_down) currentState = RobotState.OUTTAKE;
                break;

            case INTAKE:
                intake.intake();
                claw.close();
                if (!gamepad2.b) currentState = RobotState.IDLE;
                break;

            case OUTTAKE:
                intake.outtake();
                claw.close();
                if (!gamepad2.dpad_down) currentState = RobotState.IDLE;
                break;

            case PREP_SHOOT:
                shooter.setTargetRPM(3700);
                hood.update(shooter.getCurrentRPM(), 0);
                if (!aim) currentState = RobotState.IDLE;
                else if (fire && shooter.isReady()) currentState = RobotState.SHOOTING;
                break;

            case SHOOTING:
                shooter.setTargetRPM(3700);
                hood.setBasePosition(STATIC_HOOD_POS);
                hood.update(shooter.getCurrentRPM(), 3700);
                claw.open();
                intake.intake();
                if (!aim || !fire) currentState = aim ? RobotState.PREP_SHOOT : RobotState.IDLE;
                break;
        }

        // Турель
        if (currentState == RobotState.PREP_SHOOT || currentState == RobotState.SHOOTING) {
            turret.track(TAG_ID, TARGET_X, TARGET_Y);
        } else {
            turret.idle();
        }
        turret.update(pose, vision);

        // Телеметрия
        telemetry.addData("BRAKE MODE", isBraking ? "ON" : "OFF");
        telemetry.addData("State", currentState);
        telemetry.update();
    }
}