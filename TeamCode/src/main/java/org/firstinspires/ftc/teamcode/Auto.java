package org.firstinspires.ftc.teamcode;   // Package name for organizing your code

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.lang.annotation.Target;


@Autonomous(name="Auto", group="StarterBot")  // Registers this as an autonomous program
public class Auto extends OpMode {   // Class extends OpMode (NOT linear)


    private Limelight3A limelight;

    double error = 0;
    double goalX = 0;
    double forward, strafe, rotate;
    double kp = 0.035;
    double kd = 0.002;
    double lastError = 0;
    double curTime = 0;
    double lastTime = 0;
    final double angleTolerance = 0.5; // degrees

    String codeToRun;
    final double FEED_TIME = 1;               // How long the feeder runs to push a ball
    final double TIME_BETWEEN_SHOTS = 1;      // Delay between shots
    final double DRIVE_SPEED = 0.6;             // Drive motor speed
    final double INITIAL_BACK_INCH = 45.0;      // First backward drive distance
    final int POSITION_TOLERANCE_TICKS = 20;    // Allowed error in encoder ticks

    int shotsToFire = 3;                        // How many shots the robot should fire

    private ElapsedTime feederTimer = new ElapsedTime();       // Timer for feeder duration
    private ElapsedTime interShotTimer = new ElapsedTime();    // Timer between shots
    private ElapsedTime delayTimer = new ElapsedTime();

    private DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;  // Drive motors
    private DcMotorEx launcher;                                  // Launcher motor
    private CRServo transfer;                     // Feeders to load balls

    // Launcher states
    private enum LaunchState {
        IDLE,
        SPINUP,
        LAUNCH,
        BETWEEN_SHOTS }
    private LaunchState launchState;

    // Auto states
    private enum AutonomousState {
        MOVE_FORWARD,
        AUTO_AIM,
        TURN,
        LAUNCH,
        WAIT_FOR_LAUNCH,
        NEXT_FORWARD,
        STRAFE_RIGHT_AFTER_LAUNCH,
        PARK,
        BACK_AFTER_PARK,
        FINAL_PARK,
        COMPLETE
    }
    private AutonomousState autoState;

    private boolean driveActive = false;   // True if robot is currently driving a distance
    private int driveLeftTarget = 0;       // Target encoder ticks for left wheels
    private int driveRightTarget = 0;      // Target encoder ticks for right wheels

    // Launcher speed target in RPM
    double TARGET_RPM = 1150;       // Desired launcher velocity
    final double SPEED_TOLERANCE = 0.02;  // ±2% tolerance

    @Override
    public void init() {   // Called once when INIT is pressed

        limelight = hardwareMap.get(Limelight3A.class, "Limelight");

        launchState = LaunchState.IDLE;          // Launcher starts idle

        // Get drive motors from the hardware map
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right");

        // Get launcher and feeders
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        transfer = hardwareMap.get(CRServo.class, "transfer");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        transfer.setDirection(CRServo.Direction.REVERSE);

        // Set motors to brake when power = 0
        frontLeftDrive.setZeroPowerBehavior(BRAKE);
        frontRightDrive.setZeroPowerBehavior(BRAKE);
        backLeftDrive.setZeroPowerBehavior(BRAKE);
        backRightDrive.setZeroPowerBehavior(BRAKE);
        launcher.setZeroPowerBehavior(BRAKE);

        resetDriveEncodersAndRunUsing(); // Reset encoders and use encoder mode for drive motors

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // Launcher uses velocity control
        transfer.setPower(0);
        launcher.setPower(0);    // Launcher stopped

        launcher.setVelocityPIDFCoefficients(40, 0, 0.1, 12.5);

        telemetry.addData("Status", "Initialized Simplified Yellow Jacket version"); // Telemetry feedback
    }

    private void resetDriveEncodersAndRunUsing() {  // Resets and enables encoder mode
        // Resets the drive motor to zero
        frontLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadUpWasPressed()) {

            codeToRun = "Blue Tipped Down";
            autoState = AutonomousState.AUTO_AIM;
            limelight.pipelineSwitch(8);
            telemetry.addLine("Pipeline 8 - Blue Goal");

        } else if (gamepad1.dpadDownWasPressed()) {

            codeToRun = "Blue Tipped Up";
            autoState = AutonomousState.AUTO_AIM;
            limelight.pipelineSwitch(8);
            telemetry.addLine("Pipeline 8 - Blue Goal");

        } else if (gamepad1.dpadLeftWasPressed()) {

            codeToRun = "Red Tipped Down";
            autoState = AutonomousState.AUTO_AIM;
            limelight.pipelineSwitch(9);
            telemetry.addLine("Pipeline 9 - Red Goal");

        } else if (gamepad1.dpadRightWasPressed()) {

            codeToRun = "Red Tipped Up";
            autoState = AutonomousState.AUTO_AIM;
            limelight.pipelineSwitch(9);
            telemetry.addLine("Pipeline 9 - Red Goal");
        }



        telemetry.addData("Code To Run", codeToRun);

    }

    @Override
    public void start() {
        limelight.start();
        resetRuntime();
        lastTime = getRuntime();

        delayTimer.reset();   // start the 14 s delay at START, not INIT
    }

    @Override
    public void loop() {  // Runs repeatedly every 20 ms

        telemetry.addData("Code To Run", codeToRun);

        telemetry.addData("Launcher RPM", launcher.getVelocity());  // Show flywheel RPM
        telemetry.addData("Shots left", shotsToFire);               // Show remaining shots

        if (codeToRun == "Red Tipped Down" || codeToRun == "Blue Tipped Down") {
                switch (autoState) {   // Main autonomous state machine
/*
                case MOVE_FORWARD:
                    if (!driveActive) startDriveStraight(2, DRIVE_SPEED);
                    if (isDriveComplete()) {
                        autoState = AutonomousState.AUTO_AIM;
                        driveActive = false;
                    }
                    break;
*/
                    case AUTO_AIM:

                        //telemetry.addLine("Auto Aim");

                        boolean hasTarget = limelight.getLatestResult().isValid();
                        double tx = 0;

                            //telemetry.addLine("Inside hasTarget");

                            tx = limelight.getLatestResult().getTx();
                            error = tx - goalX;

                            // ===== LOCK-ON MODE =====
                            if (Math.abs(error) < angleTolerance) {

                                //telemetry.addLine("Inside Range");

                                rotate = 0;
                                mecanumDrive(0, 0, rotate);
                                autoState = AutonomousState.LAUNCH;
                            } else {
                                //telemetry.addLine("Outside Range");

                                double pTerm = error * kp;
                                curTime = getRuntime();
                                double deltaTime = curTime - lastTime;
                                double dTerm = ((error - lastError) / deltaTime) * kd;
                                rotate = Range.clip(pTerm + dTerm, -0.6, 0.6);
                                lastError = error;
                                lastTime = curTime;
                                mecanumDrive(0, 0, rotate);
                                autoState = AutonomousState.AUTO_AIM;
                            }
                        break;

                    case TURN:
                        autoState = AutonomousState.WAIT_FOR_LAUNCH; // Wait until shooting is done
                        break;

                    case LAUNCH:
                        telemetry.addLine("Launch");
                        launchState = LaunchState.SPINUP; // Start spinning up launcher
                        interShotTimer.reset();           // Reset timer
                        autoState = AutonomousState.WAIT_FOR_LAUNCH; // Wait until shooting is done
                        break;

                    case WAIT_FOR_LAUNCH:
                        if (processLaunchState()) { // If all shots done
                            launcher.setPower(0);   // Stop launcher
                            transfer.setPower(0);
                            resetDriveEncodersAndRunUsing();
                            driveActive = false;
                            autoState = AutonomousState.NEXT_FORWARD; // Move to next driving step
                        }
                        break;

                    case NEXT_FORWARD:
                        if (!driveActive) startDriveStraight(-15, DRIVE_SPEED);
                        if (isDriveComplete()) {
                            driveActive = false;
                            autoState = AutonomousState.STRAFE_RIGHT_AFTER_LAUNCH;
                        }
                        break;

                    case STRAFE_RIGHT_AFTER_LAUNCH:
                        if (!driveActive) strafeRightInches(-46.5, 0.6);
                        if (isDriveComplete()) {
                            driveActive = false;
                            autoState = AutonomousState.BACK_AFTER_PARK;
                        }
                        break;

                    case BACK_AFTER_PARK:
                        if (!driveActive) startDriveStraight(15, DRIVE_SPEED);
                        if (isDriveComplete()) {
                            driveActive = false;
                            delayTimer.reset();   // start the 5 s wait once
                            autoState = AutonomousState.FINAL_PARK;
                        }
                        break;

                    case FINAL_PARK:
                        if (delayTimer.seconds() >= 5) {
                            if (!driveActive) startDriveStraight(-15, DRIVE_SPEED);
                            if (isDriveComplete()) {
                                driveActive = false;
                                autoState = AutonomousState.COMPLETE;
                            }
                        }
                        break;


                    case COMPLETE:
                        stopAllDrive();
                        launcher.setPower(0);
                        transfer.setPower(0);
                        break;
                }
        }  else if (codeToRun == "Red Tipped Up" || codeToRun == "Blue Tipped Up") {
            switch (autoState) {   // Main autonomous state machine
/*
                case MOVE_FORWARD:
                    if (!driveActive) startDriveStraight(2, DRIVE_SPEED);
                    if (isDriveComplete()) {
                        autoState = AutonomousState.AUTO_AIM;
                        driveActive = false;
                    }
                    break;
*/
                case AUTO_AIM:

                    telemetry.addLine("Auto Aim");

                    boolean hasTarget = limelight.getLatestResult().isValid();
                    double tx = 0;

                    if (hasTarget) {

                        telemetry.addLine("Inside hasTarget");

                        tx = limelight.getLatestResult().getTx();
                        error = tx - goalX;

                        // ===== LOCK-ON MODE =====
                        if (Math.abs(error) < angleTolerance) {

                            telemetry.addLine("Inside Range");

                            rotate = 0;
                            mecanumDrive(0, 0, rotate);
                            autoState = AutonomousState.LAUNCH;
                        } else {
                            telemetry.addLine("Outside Range");

                            double pTerm = error * kp;
                            curTime = getRuntime();
                            double deltaTime = curTime - lastTime;
                            double dTerm = ((error - lastError) / deltaTime) * kd;
                            rotate = Range.clip(pTerm + dTerm, -0.6, 0.6);
                            lastError = error;
                            lastTime = curTime;
                            mecanumDrive(0, 0, rotate);
                            autoState = AutonomousState.AUTO_AIM;
                        }
                    } else {
                        telemetry.addLine("Can't see the tag");
                    }
                    break;

                case TURN:
                    autoState = AutonomousState.WAIT_FOR_LAUNCH; // Wait until shooting is done
                    break;

                case LAUNCH:
                    telemetry.addLine("Launch");
                    launchState = LaunchState.SPINUP; // Start spinning up launcher
                    interShotTimer.reset();           // Reset timer
                    autoState = AutonomousState.WAIT_FOR_LAUNCH; // Wait until shooting is done
                    break;

                case WAIT_FOR_LAUNCH:
                    if (processLaunchState()) { // If all shots done
                        launcher.setPower(0);   // Stop launcher
                        transfer.setPower(0);
                        resetDriveEncodersAndRunUsing();
                        driveActive = false;
                        autoState = AutonomousState.NEXT_FORWARD; // Move to next driving step
                    }
                    break;

                case NEXT_FORWARD:
                    if (!driveActive) startDriveStraight(-10, DRIVE_SPEED);
                    if (isDriveComplete()) {
                        driveActive = false;
                        autoState = AutonomousState.STRAFE_RIGHT_AFTER_LAUNCH;
                    }
                    break;

                case STRAFE_RIGHT_AFTER_LAUNCH:
                    if (!driveActive) strafeRightInches(37, 0.6);
                    if (isDriveComplete()) {
                        driveActive = false;
                        autoState = AutonomousState.PARK;
                    }
                    break;

                case PARK:
                    if (!driveActive) startDriveStraight(-73, DRIVE_SPEED);
                    if (isDriveComplete()) {
                        autoState = AutonomousState.COMPLETE;
                    }
                    break;

                case COMPLETE:
                    stopAllDrive();
                    launcher.setPower(0);
                    transfer.setPower(0);
                    break;
            }
        }
    }

    private boolean processLaunchState() {  // Handles launcher shot sequence
        switch (launchState) {
            case IDLE:
                return false;

            case SPINUP:
                double currentRPM = launcher.getVelocity(); // Get current launcher speed
                double increment = 50;                      // How much speed increases per loop

                // Gradually increase velocity
                if (currentRPM < TARGET_RPM) {
                    launcher.setVelocity(Math.min(currentRPM + increment, TARGET_RPM));
                }

                // If speed is within 5% target range
                if (Math.abs(currentRPM - TARGET_RPM) / TARGET_RPM < SPEED_TOLERANCE) {
                    transfer.setPower(1);
                    feederTimer.reset();
                    launchState = LaunchState.LAUNCH;
                }
                return false;

            case LAUNCH:
                if (feederTimer.seconds() >= FEED_TIME) {
                    transfer.setPower(0);
                    interShotTimer.reset();
                    launchState = LaunchState.BETWEEN_SHOTS;
                }
                return false;

            case BETWEEN_SHOTS:
                if (interShotTimer.seconds() >= TIME_BETWEEN_SHOTS) {
                    shotsToFire--;  // Decrease shot counter

                    if (shotsToFire > 0)
                        launchState = LaunchState.SPINUP; // Spin up again for next shot
                    else
                        launchState = LaunchState.IDLE;   // Done shooting

                    return shotsToFire <= 0;
                }
                return false;
        }
        return false;
    }

    // Driving helpers
    private void startDriveStraight(double distanceInInches, double speed) {
        double distanceMm = DistanceUnit.INCH.toMm(distanceInInches);  // Convert inches → mm
        int deltaTicks = (int)Math.round(distanceMm * 383.7 / (96 * Math.PI)); // Convert mm → encoder ticks

        // Compute target positions
        int flTarget = frontLeftDrive.getCurrentPosition() + deltaTicks;
        int frTarget = frontRightDrive.getCurrentPosition() + deltaTicks;
        int blTarget = backLeftDrive.getCurrentPosition() + deltaTicks;
        int brTarget = backRightDrive.getCurrentPosition() + deltaTicks;

        // Tell motors to drive to target
        frontLeftDrive.setTargetPosition(flTarget);
        frontRightDrive.setTargetPosition(frTarget);
        backLeftDrive.setTargetPosition(blTarget);
        backRightDrive.setTargetPosition(brTarget);

        // Switch motors to RUN_TO_POSITION mode
        frontLeftDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backRightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // Apply power
        frontLeftDrive.setPower(speed);
        frontRightDrive.setPower(speed);
        backLeftDrive.setPower(speed);
        backRightDrive.setPower(speed);

        // Save targets
        driveLeftTarget = flTarget;
        driveRightTarget = frTarget;
        driveActive = true;
    }

    private boolean isDriveComplete() { // True if motors are close to target
        return Math.abs(frontLeftDrive.getCurrentPosition() - driveLeftTarget) < POSITION_TOLERANCE_TICKS &&
                Math.abs(frontRightDrive.getCurrentPosition() - driveRightTarget) < POSITION_TOLERANCE_TICKS;
    }

    private static final double TICKS_PER_REV = 383.6;   // GoBilda 5202/5203 motors
    private static final double WHEEL_DIAMETER_INCHES = 4.0;
    private static final double WHEEL_CIRCUMFERENCE = Math.PI * WHEEL_DIAMETER_INCHES;

    // Adjust if your robot under-strafes or over-strafes
    private static final double STRAFE_CORRECTION = 1.1;


    private void strafeRightInches(double inches, double speed) {
        double ticks = (inches / WHEEL_CIRCUMFERENCE) * TICKS_PER_REV * STRAFE_CORRECTION;
        int targetTicks = (int)Math.round(ticks);

        frontLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeftDrive.setTargetPosition(targetTicks);
        frontRightDrive.setTargetPosition(-targetTicks);
        backLeftDrive.setTargetPosition(-targetTicks);
        backRightDrive.setTargetPosition(targetTicks);

        frontLeftDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backRightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        frontLeftDrive.setPower(speed);
        frontRightDrive.setPower(speed);
        backLeftDrive.setPower(speed);
        backRightDrive.setPower(speed);

        // Save strafe targets so isDriveComplete() checks against this move
        driveLeftTarget = targetTicks;    // front-left target
        driveRightTarget = -targetTicks;  // front-right target
        driveActive = true;   // tell loop() that a movement is active
    }
//


    private void stopAllDrive() { // Stop all drive motors
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate), 1);
        frontLeftDrive.setPower((forward + strafe + rotate) / denominator);
        frontRightDrive.setPower((forward - strafe - rotate) / denominator);
        backLeftDrive.setPower((forward - strafe + rotate) / denominator);
        backRightDrive.setPower((forward + strafe - rotate) / denominator);
    }
}