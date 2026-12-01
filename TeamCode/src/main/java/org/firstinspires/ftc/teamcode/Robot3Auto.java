package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Shoot the pre-loaded balls, then drive to the LOADING ZONE (LEAVE + PARK). No camera: the aim is where you put the robot.
 * Place it: back against the audience wall, on the centre line of your alliance's raised CELL, front square to the HIVE,
 * turret straight ahead (sim: turret axis 1.17 m from the CELL opening). In init press X for blue, B for red.
 * shortcut: drives on wheel encoders + the hub's gyro (turn, then drive straight), good to a few cm; move to the Pinpoint pods when they are on the robot.
 * The route is the simulation's (notes\robot_3_auto.md), never driven on a real field: walk it at low power first.
 */
@Autonomous(name = "Robot 3 Auto: shoot + park", group = "Robot 3", preselectTeleOp = "Robot 3 TeleOp")
public class Robot3Auto extends LinearOpMode {

    static final double SPIN_UP_TIMEOUT_S = 3.0;
    // sim route, red: forward off the wall, then to 0.83 m left / 1.03 m ahead of the start, then to 1.10 m left / 2.55 m ahead. Blue is the mirror image.
    static final double OFF_WALL_MM = 150;
    static final double[][] LEGS = {{43.3, 1210}, {10.1, 1544}};   // {heading in deg, left + for red; length in mm}
    static final double DRIVE_POWER = 0.5, TURN_GAIN = 0.02, MIN_TURN = 0.12;

    Robot3 robot;

    @Override
    public void runOpMode() {
        robot = new Robot3(hardwareMap);
        double side = 1;   // +1 red (route goes left), -1 blue
        while (opModeInInit()) {
            if (gamepad1.x) side = -1;
            if (gamepad1.b) side = 1;
            telemetry.addData("Alliance (X blue, B red)", side > 0 ? "RED" : "BLUE");
            telemetry.addLine("Back on the wall, on the CELL's centre line, turret straight.");
            telemetry.update();
        }
        robot.imu.resetYaw();

        robot.setFlywheelRpm(Robot3.RPM_NEAR);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && !robot.atSpeed() && t.seconds() < SPIN_UP_TIMEOUT_S) idle();
        t.reset();
        while (opModeIsActive() && t.seconds() < Robot3.FIRE_TIME_S) {
            robot.fire();
            telemetry.addData("Flywheel rpm", "%.0f / %.0f", robot.flywheelRpm(), robot.targetRpm());
            telemetry.update();
        }
        robot.holdFire();
        robot.intake.setPower(0);
        robot.setFlywheelRpm(0);

        driveMm(OFF_WALL_MM, 0);
        for (double[] leg : LEGS) {
            turnTo(side * leg[0]);
            driveMm(leg[1], side * leg[0]);
        }
        robot.stop();
    }

    static double wrap(double deg) {
        return ((deg + 180) % 360 + 360) % 360 - 180;
    }

    /** Turn on the spot to a heading (counter-clockwise +), within 2 deg or 3 s. */
    void turnTo(double heading) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < 3) {
            double err = wrap(heading - robot.headingDeg());
            if (Math.abs(err) < 2) break;
            double p = Math.signum(err) * Range.clip(Math.abs(err) * TURN_GAIN, MIN_TURN, DRIVE_POWER);
            robot.drive(0, 0, -p);   // drive() takes clockwise +
        }
        robot.drive(0, 0, 0);
    }

    /** Drive straight ahead mm while holding a heading; slows over the last 150 mm; gives up after 6 s. */
    void driveMm(double mm, double heading) {
        double start = robot.driveForwardMm();
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < 6) {
            double left = mm - (robot.driveForwardMm() - start);
            if (left <= 0) break;
            double p = Range.clip(left / 150 * DRIVE_POWER, 0.2, DRIVE_POWER);
            robot.drive(p, 0, -wrap(heading - robot.headingDeg()) * TURN_GAIN);
        }
        robot.drive(0, 0, 0);
    }
}
