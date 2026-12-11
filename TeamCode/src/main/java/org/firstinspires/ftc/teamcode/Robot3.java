package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Robot 3: goBILDA mecanum chassis, one-motor intake, Gecko-wheel flywheel under a fixed top roller,
 * gate servo, turret on two servos, hood lifted by a winch servo. No camera: the driver aims.
 * Numbers marked "sim" come from FTC\BIOBUZZ 2026-27\notes (robot_3_auto.md, robot_3_design.md).
 * They were never run on a real robot: every "tune" line is a first guess.
 */
public class Robot3 {

    // ---- Names in the Driver Hub's robot configuration ----
    public static final String FL = "frontLeft", FR = "frontRight", BL = "backLeft", BR = "backRight";
    public static final String INTAKE = "intake", FLYWHEEL = "flywheel";
    public static final String GATE = "gate", TURRET_A = "turretA", TURRET_B = "turretB";
    public static final String HOOD = "hood";      // configure as "Continuous Rotation Servo"; the servo itself must be set to continuous mode
    public static final String IMU_NAME = "imu";   // the Control Hub's built-in IMU

    // ---- Drive: goBILDA 5203 312 rpm (537.7 counts per wheel turn), 104 mm mecanum ----
    public static final double DRIVE_COUNTS_PER_MM = 537.7 / (Math.PI * 104.0);

    // ---- Flywheel: bare goBILDA 5000 motor, 40T -> 50T belt. shortcut: 28 counts/turn assumed, goBILDA's page doesn't say; check by turning the shaft once by hand ----
    public static final double BARE_COUNTS_PER_REV = 28;
    public static final double FLYWHEEL_RATIO = 50.0 / 40.0;
    public static final double RPM_NEAR = 3520;                // sim (hard Rhino wheels): 1.17 m from the CELL opening. tune first: the Gecko tread is softer
    public static final double RPM_FAR = 3600;                 // sim: 1.33 m
    public static final double RPM_STEP = 25;                  // one press of dpad up / down
    public static final double AT_SPEED_TOLERANCE = 0.02;      // sim: feed only within 2 %
    public static final double FIRE_TIME_S = 3.0;              // sim: 4 balls are away in 1.8-2.6 s

    public static final double INTAKE_POWER = 1.0;

    // ---- Servos: goBILDA Dual Mode 2000-0025-0003, 300 deg in servo mode ----
    public static final double SERVO_RANGE_DEG = 300;
    public static final double GATE_SHUT = 0.5 + 6.0 / SERVO_RANGE_DEG;   // tune: about 6 deg each way from the CAD pose, never past 8
    public static final double GATE_OPEN = 0.5 - 6.0 / SERVO_RANGE_DEG;
    public static final double TURRET_RATIO = 60.0 / 90.0;     // ring degrees per servo degree
    public static final double TURRET_CENTER = 0.89;            // tune: servo position for straight ahead (如果是朝右，请调整这个值，比如 0.25 或 0.75)
    public static final double TURRET_LIMIT_DEG = 95;          // tune: the servos give +-100; keep the wires slack
    public static final double HOOD_POWER = 1.0;

    public final DcMotorEx fl, fr, bl, br, intake, flywheel;
    public final Servo gate, turretA, turretB;
    public final CRServo hood;
    public final IMU imu;

    private double targetRpm = 0, turretDeg = 0;

    public Robot3(HardwareMap hw) {
        fl = hw.get(DcMotorEx.class, FL);
        fr = hw.get(DcMotorEx.class, FR);
        bl = hw.get(DcMotorEx.class, BL);
        br = hw.get(DcMotorEx.class, BR);
        intake = hw.get(DcMotorEx.class, INTAKE);
        flywheel = hw.get(DcMotorEx.class, FLYWHEEL);
        gate = hw.get(Servo.class, GATE);
        turretA = hw.get(Servo.class, TURRET_A);
        turretB = hw.get(Servo.class, TURRET_B);
        hood = hw.get(CRServo.class, HOOD);
        imu = hw.get(IMU.class, IMU_NAME);
        // tune: say how YOUR Control Hub sits on the robot (logo side, USB side), or the autonomous turns wrong
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));

        // tune: flip any of these if a wheel, the intake or the flywheel spins the wrong way
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // let it coast down
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // tune: the hub's default gains are for a geared motor. F = 32767 / top speed in counts per second (6000 rpm * 28 / 60)
        double f = 32767.0 / (6000.0 / 60.0 * BARE_COUNTS_PER_REV);
        flywheel.setVelocityPIDFCoefficients(f * 0.1, f * 0.01, 0, f);

        gate.setPosition(GATE_SHUT);
        setTurretDeg(0);
    }

    /** Robot-centric mecanum. forward, strafe (right +), turn (clockwise +), each -1..1. */
    public void drive(double forward, double strafe, double turn) {
        double f = forward + strafe + turn, b = forward - strafe + turn;
        double r = forward - strafe - turn, rb = forward + strafe - turn;
        double max = Math.max(1, Math.max(Math.max(Math.abs(f), Math.abs(b)), Math.max(Math.abs(r), Math.abs(rb))));
        fl.setPower(f / max);
        bl.setPower(b / max);
        fr.setPower(r / max);
        br.setPower(rb / max);
    }

    public double driveForwardMm() {
        return (fl.getCurrentPosition() + fr.getCurrentPosition() + bl.getCurrentPosition() + br.getCurrentPosition()) / 4.0 / DRIVE_COUNTS_PER_MM;
    }

    /** Degrees, counter-clockwise +, from where imu.resetYaw() was last called. */
    public double headingDeg() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    /** Flywheel speed in rpm at the wheel; 0 switches it off. */
    public void setFlywheelRpm(double rpm) {
        targetRpm = Math.max(0, rpm);
        flywheel.setVelocity(targetRpm * FLYWHEEL_RATIO / 60.0 * BARE_COUNTS_PER_REV);
    }

    public double targetRpm() {
        return targetRpm;
    }

    public double flywheelRpm() {
        return Math.abs(flywheel.getVelocity()) / BARE_COUNTS_PER_REV * 60.0 / FLYWHEEL_RATIO;
    }

    public boolean atSpeed() {
        return targetRpm > 0 && Math.abs(flywheelRpm() - targetRpm) < targetRpm * AT_SPEED_TOLERANCE;
    }

    /** Call every loop while firing: gate open, the intake pushes balls up only while the flywheel is at speed (sim: this spaces the shots). */
    public void fire() {
        gate.setPosition(GATE_OPEN);
        intake.setPower(atSpeed() ? INTAKE_POWER : 0);
    }

    /** Shuts the gate. The caller runs the intake. */
    public void holdFire() {
        gate.setPosition(GATE_SHUT);
    }

    public void setTurretDeg(double deg) {
        // 先根据硬件中心点计算出舵机能到达的最大和最小安全位置（避开 0.0 和 1.0 的极限）
        // 预留 0.02 的安全区，防止磁编码器溢出
        double minSafePos = 0.02;
        double maxSafePos = 0.98;

        // 根据安全位置，反推出炮塔能旋转的最大角度
        double maxPositiveDeg = (maxSafePos - TURRET_CENTER) * SERVO_RANGE_DEG * TURRET_RATIO;
        double maxNegativeDeg = (minSafePos - TURRET_CENTER) * SERVO_RANGE_DEG * TURRET_RATIO;

        // 在预设的 TURRET_LIMIT_DEG 和 硬件安全极限 之间取最严格的限制
        double actualMaxDeg = Math.min(TURRET_LIMIT_DEG, Math.max(0, maxPositiveDeg));
        double actualMinDeg = Math.max(-TURRET_LIMIT_DEG, Math.min(0, maxNegativeDeg));

        // 限制输入的角度，确保绝不会超过安全边界
        turretDeg = Range.clip(deg, actualMinDeg, actualMaxDeg);
        
        double pos = TURRET_CENTER + turretDeg / TURRET_RATIO / SERVO_RANGE_DEG;
        // 最终做一次兜底的修剪，确保位置在 0.02 到 0.98 之间
        pos = Range.clip(pos, minSafePos, maxSafePos);
        
        turretA.setPosition(pos);   // both pinions turn the same way to turn the ring
        turretB.setPosition(pos);
    }

    public double turretDeg() {
        return turretDeg;
    }

    /** +1 winds the cord (hood up), -1 lets it out, 0 stops. tune: swap the sign if it runs the other way. */
    public void setHood(double direction) {
        hood.setPower(direction * HOOD_POWER);
    }

    public void stop() {
        drive(0, 0, 0);
        intake.setPower(0);
        setFlywheelRpm(0);
        setHood(0);
        holdFire();
    }
}
