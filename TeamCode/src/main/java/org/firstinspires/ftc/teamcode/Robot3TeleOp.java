package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * One gamepad (Logitech F310: switch on its back at X, MODE light off or the dpad and left stick swap; press Start + A to join).
 * There is no camera: the driver turns the turret and picks the flywheel speed.
 *   left stick        drive and strafe          right stick X      turn
 *   left trigger      slow drive + fine turret  right stick press  turret straight ahead
 *   dpad left/right   turn the turret           dpad up/down       flywheel speed +- 25 rpm
 *   Y                 flywheel on / off         X                  near / far speed
 *   right bumper      fire (hold)               right trigger      intake in
 *   left bumper       intake out                B / A              hood up / down (hold)
 * Aiming: line the turret up by eye, fire one ball, then nudge. Short = dpad up, over = dpad down.
 */
@TeleOp(name = "Robot 3 TeleOp", group = "Robot 3")
public class Robot3TeleOp extends LinearOpMode {

    static final double TURRET_DEG_PER_S = 90, TURRET_FINE_DEG_PER_S = 30;
    static final double SLOW = 0.4;

    @Override
    public void runOpMode() {
        Robot3 robot = new Robot3(hardwareMap);
        boolean shooterOn = false, far = false;
        double rpm = Robot3.RPM_NEAR;
        boolean lastY = false, lastX = false, lastUp = false, lastDown = false;
        ElapsedTime loop = new ElapsedTime();

        telemetry.addLine("Ready. Y spins the flywheel, right bumper fires.");
        telemetry.update();
        waitForStart();
        loop.reset();

        while (opModeIsActive()) {
            double dt = loop.seconds();
            loop.reset();
            boolean slow = gamepad1.left_trigger > 0.5;
            double scale = slow ? SLOW : 1.0;
            // 反转平移摇杆 (left_stick_x)：加一个负号
            robot.drive(-gamepad1.left_stick_y * scale, -gamepad1.left_stick_x * scale, gamepad1.right_stick_x * scale);

            if (gamepad1.y && !lastY) shooterOn = !shooterOn;
            if (gamepad1.x && !lastX) {
                far = !far;
                rpm = far ? Robot3.RPM_FAR : Robot3.RPM_NEAR;
            }
            if (gamepad1.dpad_up && !lastUp) rpm += Robot3.RPM_STEP;
            if (gamepad1.dpad_down && !lastDown) rpm -= Robot3.RPM_STEP;
            lastY = gamepad1.y;
            lastX = gamepad1.x;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            robot.setFlywheelRpm(shooterOn ? rpm : 0);

            if (shooterOn && gamepad1.right_bumper) {
                robot.fire();
            } else {
                robot.holdFire();
                if (gamepad1.left_bumper) robot.intake.setPower(-Robot3.INTAKE_POWER);
                else if (gamepad1.right_trigger > 0.2) robot.intake.setPower(Robot3.INTAKE_POWER);
                else robot.intake.setPower(0);
            }

            double turretRate = slow ? TURRET_FINE_DEG_PER_S : TURRET_DEG_PER_S;
            if (gamepad1.right_stick_button) robot.setTurretDeg(0);
//            else if (gamepad1.dpad_left) robot.setTurretDeg(robot.turretDeg() + turretRate * dt);
//            else if (gamepad1.dpad_right) robot.setTurretDeg(robot.turretDeg() - turretRate * dt);
            else robot.setTurretDeg(robot.turretDeg()); // 明确：没有按键时维持当前角度

            robot.setHood(gamepad1.b ? 1 : gamepad1.a ? -1 : 0);

            telemetry.addData("Flywheel", shooterOn ? (robot.atSpeed() ? "AT SPEED" : "spinning up") : "off");
            telemetry.addData("Flywheel rpm", "%.0f / %.0f (%s)", robot.flywheelRpm(), rpm, far ? "far" : "near");
            telemetry.addData("Turret deg (left +)", "%.1f", robot.turretDeg());
            telemetry.addData("Flywheel encoder", robot.flywheel.getCurrentPosition());
            telemetry.addLine("Rule G407: control at most 4 balls.");
            telemetry.update();
        }
        robot.stop();
    }
}
