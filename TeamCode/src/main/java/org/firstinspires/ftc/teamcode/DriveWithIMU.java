package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "DriveWithIMU", group = "Robot")
public class DriveWithIMU extends LinearOpMode {

    // 使用 DcMotorEx 以支持按角速度 (rad/s) 进行闭环控制
    private DcMotorEx frontRight = null;
    private DcMotorEx backRight = null;
    private DcMotorEx frontLeft = null;
    private DcMotorEx backLeft = null;
    private IMU imu = null;

    // ===== 调参 =====
    // 如果测试模式按 A 后车往后退，把 DRIVE_SIGN 改成 -1.0（正常与 Hajimi.java 同向，默认 1.0）
    private static final double DRIVE_SIGN = 1.0;
    // 如果锁航向时车不是回正而是往更偏的方向打转，把 TURN_SIGN 改成 -1.0
    private static final double TURN_SIGN = 1.0;

    private double kP = 0.08;                                    // IMU 航向 P 控制器比例系数
    private static final double KP_STEP = 0.01;
    private static final double BASE_SPEED_RAD_PER_SEC = 6.0;    // 测试模式（按 A）固定直线角速度 (rad/s)
    private static final double MAX_DRIVE_SPEED_RAD_PER_SEC = 12.0; // 摇杆前后/横移最大角速度 (rad/s)
    private static final double MAX_MANUAL_TURN_RATE = 8.0;      // 右摇杆手动转向最大角速度 (rad/s)
    private static final double MAX_TURN_RATE = 4.0;             // IMU 自动纠偏最大转向角速度 (rad/s)
    private static final double MAX_WHEEL_SPEED_RAD_PER_SEC = 20.0; // 单轮合成后的速度上限 (rad/s)，防止叠加饱和

    // 摇杆与航向锁定参数（方案一：自动锁航向 Auto Heading Hold）
    private static final double STRAFE_SCALE = 1.1;              // 与 Hajimi.java 一致，补偿麦轮横移打滑
    private static final double STICK_DEADZONE = 0.05;           // 摇杆死区，防止摇杆轻微漂移导致反复解锁
    private static final double HEADING_LOCK_DELAY_MS = 150.0;   // 松开右摇杆后等待 150ms 让惯性停稳再锁角，避免“回弹”
    private static final double HEADING_DEADZONE_DEG = 1.0;      // 航向误差死区 (°)，小于此值不修正以防原地抖动

    // 航向保持运行状态
    private double targetHeadingDeg = 0.0;                       // 当前锁定的目标航向角 (°)
    private boolean headingHoldEnabled = true;                   // 是否开启自动锁航向（按 X 可随时切换开关）
    private boolean headingLocked = true;                        // 是否已锁定目标航向（手动转弯和惯性缓冲期间为 false）
    private final ElapsedTime headingLockTimer = new ElapsedTime(); // 用于计时松开右摇杆后的惯性缓冲时间

    // 按键上升沿检测（防连触，与 Hajimi.java 的 lastShotButton 写法一致）
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastYButton = false;
    private boolean lastXButton = false;

    // 供 Telemetry 显示的实时状态
    private double lastHeadingDeg = 0.0;
    private double lastHeadingErrorDeg = 0.0;
    private double lastTurnRate = 0.0;

    public void initialization() {
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backRight  = hardwareMap.get(DcMotorEx.class, "backRight");
        frontLeft  = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backLeft   = hardwareMap.get(DcMotorEx.class, "backLeft");


        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);

        DcMotorEx[] driveMotors = {frontLeft, backLeft, frontRight, backRight};
        for (DcMotorEx motor : driveMotors) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Initialize Control Hub IMU
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters imuParams = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        );
        imu.initialize(imuParams);
        imu.resetYaw();

        targetHeadingDeg = 0.0;
        headingLocked = true;
        headingLockTimer.reset();

        telemetry.addLine("DriveWithIMU Initialization Done");
        telemetry.addLine("Left Stick: Drive/Strafe | Right Stick X: Turn");
        telemetry.addLine("[X]: Toggle Auto Heading Hold | [Y]: Reset Yaw");
        telemetry.addLine("Hold [A]: Test straight | Hold [B]: Test hold heading");
        telemetry.addLine("[D-pad Up/Down]: Adjust kP");
        telemetry.update();
    }

    /**
     * 摇杆死区过滤：绝对值小于 deadzone 时视为 0，防止摇杆轻微漂移干扰锁航向。
     */
    private double applyDeadzone(double value, double deadzone) {
        return Math.abs(value) < deadzone ? 0.0 : value;
    }

    /**
     * 根据目标航向角计算 IMU P 控制的转向修正角速度 (rad/s)。
     * 正值对应逆时针左转（Yaw 增大），负值对应顺时针右转（Yaw 减小），与 Hajimi.java 的 rx 方向一致。
     */
    private double computeHeadingHoldTurnRate(double targetDeg) {
        lastHeadingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        // 归一化误差到 [-180, 180]，防止跨越 ±180° 时绕远路
        lastHeadingErrorDeg = AngleUnit.normalizeDegrees(targetDeg - lastHeadingDeg);

        // 在死区内不做修正，避免静止或接近目标角时电机微抖
        if (Math.abs(lastHeadingErrorDeg) < HEADING_DEADZONE_DEG) {
            lastTurnRate = 0.0;
            return 0.0;
        }

        double rawTurn = lastHeadingErrorDeg * kP;
        lastTurnRate = Range.clip(rawTurn, -MAX_TURN_RATE, MAX_TURN_RATE) * TURN_SIGN;
        return lastTurnRate;
    }

    private void applyMecanumVelocity(double yVel, double xVel, double rxVel) {
        double fl = yVel - xVel + rxVel;
        double bl = yVel + xVel + rxVel;
        double fr = yVel + xVel - rxVel;
        double br = yVel - xVel - rxVel;

        // 若合成后的单轮速度超过上限，则四轮等比例缩放，保证运动方向和比例不失真
        double maxWheel = Math.max(
                Math.max(Math.abs(fl), Math.abs(bl)),
                Math.max(Math.abs(fr), Math.abs(br))
        );
        if (maxWheel > MAX_WHEEL_SPEED_RAD_PER_SEC) {
            double scale = MAX_WHEEL_SPEED_RAD_PER_SEC / maxWheel;
            fl *= scale;
            bl *= scale;
            fr *= scale;
            br *= scale;
        }

        frontLeft.setVelocity(fl, AngleUnit.RADIANS);
        backLeft.setVelocity(bl, AngleUnit.RADIANS);
        frontRight.setVelocity(fr, AngleUnit.RADIANS);
        backRight.setVelocity(br, AngleUnit.RADIANS);
    }

    /**
     * 保持 targetHeadingDeg 航向，并以 baseSpeedRadPerSec 速度前进。
     * 注意：baseSpeedRadPerSec 为正表示前进；由于本车电机配置下负值向前，这里对 yVel 取负号。
     */
    private void driveStraightStep(double targetDeg, double baseSpeedRadPerSec) {
        double turnVel = computeHeadingHoldTurnRate(targetDeg);
        double yVel = -baseSpeedRadPerSec * DRIVE_SIGN;
        applyMecanumVelocity(yVel, 0.0, turnVel);
    }

    private void stopDrive() {
        applyMecanumVelocity(0.0, 0.0, 0.0);
    }

    /**
     * Autonomous Case
     */
    private void driveStraightForSeconds(double targetDeg, double baseSpeedRadPerSec, double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            driveStraightStep(targetDeg, baseSpeedRadPerSec);
        }
        stopDrive();
    }

    /**
     * 处理功能按键（上升沿触发）：微调 kP、重置 Yaw、开关自动锁航向。
     */
    private void handleButtons() {
        boolean dpadUp = gamepad1.dpad_up;
        boolean dpadDown = gamepad1.dpad_down;
        boolean yButton = gamepad1.y;
        boolean xButton = gamepad1.x;

        if (dpadUp && !lastDpadUp) {
            kP += KP_STEP;
        }
        if (dpadDown && !lastDpadDown) {
            kP = Math.max(0.0, kP - KP_STEP);
        }
        if (yButton && !lastYButton) {
            imu.resetYaw();
            // 重置 Yaw 为 0° 后必须同步把 targetHeadingDeg 归 0，否则车会突然猛转回旧角度
            targetHeadingDeg = 0.0;
            headingLocked = true;
        }
        if (xButton && !lastXButton) {
            headingHoldEnabled = !headingHoldEnabled;
            if (headingHoldEnabled) {
                // 重新开启锁航向时，立即锁定当前朝向
                targetHeadingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
                headingLocked = true;
            }
        }

        lastDpadUp = dpadUp;
        lastDpadDown = dpadDown;
        lastYButton = yButton;
        lastXButton = xButton;
    }

    /**
     * 根据当前按键选择控制模式（A/B 快捷测试，或默认摇杆 + 自动锁航向），返回当前模式名供 Telemetry 显示。
     */
    private String updateDriveControlStrategy() {
        if (gamepad1.a) {
            // 测试模式：按住 A 以固定速度沿 targetHeadingDeg 走直线
            driveStraightStep(targetHeadingDeg, BASE_SPEED_RAD_PER_SEC);
            return "TEST_DRIVE_STRAIGHT";
        } else if (gamepad1.b) {
            // 测试模式：按住 B 原地锁航向（用于验证 TURN_SIGN 和调试 kP）
            driveStraightStep(targetHeadingDeg, 0.0);
            return "TEST_HOLD_HEADING";
        } else {
            return driveWithHeadingHold();
        }
    }

    /**
     * 方案一：摇杆操控 + 自动锁航向（Auto Heading Hold）。
     * 摇杆符号完全参考 Hajimi.java：
     * - left_stick_y:  向上推为负值 -> 负速度前进
     * - left_stick_x:  向右推为正值 -> 乘 1.1 补偿麦轮横移
     * - right_stick_x: 取负号 -> 向左推为正(逆时针左转/Yaw增大)，向右推为负(顺时针右转/Yaw减小)
     */
    private String driveWithHeadingHold() {
        double yInput  = applyDeadzone(gamepad1.left_stick_y, STICK_DEADZONE);
        double xInput  = applyDeadzone(gamepad1.left_stick_x, STICK_DEADZONE) * STRAFE_SCALE;
        double rxInput = -applyDeadzone(gamepad1.right_stick_x, STICK_DEADZONE);

        double yVel = yInput * MAX_DRIVE_SPEED_RAD_PER_SEC * DRIVE_SIGN;
        double xVel = xInput * MAX_DRIVE_SPEED_RAD_PER_SEC * DRIVE_SIGN;
        double rxVel;
        String modeStatus;

        // 刷新当前航向供锁定判断与 Telemetry 显示
        lastHeadingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);

        if (!headingHoldEnabled) {
            // 手动纯摇杆模式（已按 X 关闭 IMU 锁航向）
            rxVel = rxInput * MAX_MANUAL_TURN_RATE;
            lastTurnRate = rxVel;
            lastHeadingErrorDeg = 0.0;
            targetHeadingDeg = lastHeadingDeg;
            modeStatus = "MANUAL_NO_IMU";
        } else if (Math.abs(rxInput) > 0.0) {
            // 司机正在拨动右摇杆：暂停 IMU 纠偏，完全按摇杆手动转向
            rxVel = rxInput * MAX_MANUAL_TURN_RATE;
            lastTurnRate = rxVel;
            lastHeadingErrorDeg = 0.0;
            targetHeadingDeg = lastHeadingDeg; // 实时跟随当前朝向
            headingLocked = false;
            headingLockTimer.reset();          // 重置惯性缓冲计时器
            modeStatus = "MANUAL_TURN";
        } else {
            // 司机松开了右摇杆：先等待 HEADING_LOCK_DELAY_MS 让车身转动惯性停稳，再锁定目标角
            if (!headingLocked && headingLockTimer.milliseconds() >= HEADING_LOCK_DELAY_MS) {
                targetHeadingDeg = lastHeadingDeg;
                headingLocked = true;
            }

            if (headingLocked) {
                // 已锁定目标航向：由 IMU P 控制器自动纠偏，抵消跑偏和外力碰撞
                rxVel = computeHeadingHoldTurnRate(targetHeadingDeg);
                modeStatus = (yInput == 0.0 && xInput == 0.0)
                        ? "HOLD_HEADING_IDLE"
                        : "DRIVE_HEADING_LOCKED";
            } else {
                // 惯性缓冲窗口内：暂不施加转向纠偏，防止车头“回弹”
                rxVel = 0.0;
                lastTurnRate = 0.0;
                lastHeadingErrorDeg = 0.0;
                modeStatus = "SETTLING";
            }
        }

        applyMecanumVelocity(yVel, xVel, rxVel);
        return modeStatus;
    }

    private void updateTelemetry(String modeStatus) {
        telemetry.addData("Mode", modeStatus);
        telemetry.addData("Heading Hold [X]", headingHoldEnabled ? "ON" : "OFF");
        telemetry.addData("Locked", headingLocked);
        telemetry.addData("kP", "%.3f", kP);
        telemetry.addData("Target Yaw (deg)", "%.2f", targetHeadingDeg);
        telemetry.addData("Current Yaw (deg)", "%.2f", lastHeadingDeg);
        telemetry.addData("Heading Error (deg)", "%.2f", lastHeadingErrorDeg);
        telemetry.addData("Turn Rate (rad/s)", "%.2f", lastTurnRate);
        telemetry.addLine(" ");
        telemetry.addLine("Wheel Velocity (rad/s):");
        telemetry.addData("frontLeft",  "%.2f", frontLeft.getVelocity(AngleUnit.RADIANS));
        telemetry.addData("backLeft",   "%.2f", backLeft.getVelocity(AngleUnit.RADIANS));
        telemetry.addData("frontRight", "%.2f", frontRight.getVelocity(AngleUnit.RADIANS));
        telemetry.addData("backRight",  "%.2f", backRight.getVelocity(AngleUnit.RADIANS));
        telemetry.update();
    }

    @Override
    public void runOpMode() {
        initialization();
        waitForStart();

        targetHeadingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        headingLocked = true;
        headingLockTimer.reset();

        while (opModeIsActive()) {
            handleButtons();
            String modeStatus = updateDriveControlStrategy();
            updateTelemetry(modeStatus);
        }
    }
}
