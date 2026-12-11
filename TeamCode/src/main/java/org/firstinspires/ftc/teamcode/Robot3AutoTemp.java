package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Robot 3 Auto Temp (25cm)", group = "Robot 3")
public class Robot3AutoTemp extends LinearOpMode {

    @Override
    public void runOpMode() {
        Robot3 robot = new Robot3(hardwareMap);
        
        telemetry.addLine("Ready. Will move forward 25 cm using encoders.");
        telemetry.update();

        waitForStart();
        
        if (opModeIsActive()) {
            // Move forward until the encoder distance reaches 250 mm (25 cm)
            while (opModeIsActive() && robot.driveForwardMm() < 500) {
                robot.drive(0.3, 0, 0); // 0.3 power forward
                telemetry.addData("Target (mm)", 500);
                telemetry.addData("Current (mm)", robot.driveForwardMm());
                telemetry.update();
            }
            
            // Stop the robot once 25 cm is reached
            robot.stop();
        }
    }
}
