
package org.firstinspires.ftc.teamcode.Opmodes.Testers;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Util.Constants;
import org.firstinspires.ftc.teamcode.Util.MyTelem;

import java.util.List;

@Config
@Utility(name = "Shooter PIDF Tuner")
public class PIDTester extends LinearOpMode {

    // =========================================================
    // 1. BASE PIDF — ALWAYS ACTIVE
    // =========================================================

    public static double TARGET_RPM = 3200;

    public static double kP = Constants.kP;
    public static double kI = 0.0;
    public static double kF = Constants.kF;

    public static double MAX_INTEGRAL = 0.20;

    // =========================================================
    // 2. INTAKE / TRANSFER kF
    // =========================================================

    // Uses alternate kF whenever intake OR transfer is running.
    public static boolean USE_INTAKE_KF = false;
    public static double kF_INTAKE = 0.00018;

    // =========================================================
    // 3. BANG-BANG
    // =========================================================

    // Only activates after the shooter has reached target RPM once.
    public static boolean USE_BANG_BANG = false;
    public static double BANG_BANG_THRESHOLD = 160.0;

    // =========================================================
    // 4. VOLTAGE COMPENSATION
    // =========================================================

    public static boolean USE_VOLTAGE_COMP = false;
    public static double NOMINAL_VOLTAGE = 12.0;

    // =========================================================
    // 5. READINESS
    // =========================================================

    public static double READY_LOW_TOL = 45.0;
    public static double READY_HIGH_TOL = 25.0;
    public static int REQUIRED_GOOD_LOOPS = 5;

    // =========================================================
    // 6. INTAKE AND TRANSFER
    // =========================================================

    // Set these independently from FTC Dashboard.
    public static double INTAKE_POWER = 0.0;

    public static double TRANSFER_POWER = 0.0;

    // Gamepad RT overrides both motors with this power.
    public static double TRIGGER_FEED_POWER = 1.0;

    // Treat feeder powers above this magnitude as feeding.
    public static double FEED_DETECTION_THRESHOLD = 0.05;

    // =========================================================
    // 7. BLOCKER
    // =========================================================

    public static double BLOCKER_OPEN = 0.15;

    public static double BLOCKER_CLOSED = 0.60;

    // =========================================================
    // 8. DIAGNOSTICS
    // =========================================================

    public static double SPINUP_TIMEOUT_MS = 5000;

    private static final int MAX_RECORDED_SHOTS = 4;

    // =========================================================
    // HARDWARE
    // =========================================================

    private List<LynxModule> allHubs;

    private TestShooter shooter;

    private DcMotorEx intakeMotor;

    private DcMotorEx transferMotor;

    private Servo blocker;

    // =========================================================
    // TIMERS
    // =========================================================

    private final ElapsedTime loopTimer = new ElapsedTime();

    private final ElapsedTime spinupTimer = new ElapsedTime();

    private final ElapsedTime feedTimer = new ElapsedTime();

    private final ElapsedTime recoveryTimer = new ElapsedTime();

    // =========================================================
    // GENERAL STATE
    // =========================================================

    private boolean shooterEnabled = false;

    private double lastTarget = 0;

    private boolean wasFeeding = false;

    // =========================================================
    // SPIN-UP STATISTICS
    // =========================================================

    private double spinupTimeMs = -1;

    private boolean spinupTimedOut = false;

    private double spinupPeakRPM = 0;

    // =========================================================
    // STEADY-STATE STATISTICS
    // =========================================================

    private double steadyRPMSum = 0;

    private double steadyErrorSum = 0;

    private double steadyMinRPM = Double.MAX_VALUE;

    private double steadyMaxRPM = 0;

    private double steadyMaxAbsError = 0;

    private int steadySamples = 0;

    // =========================================================
    // FOUR-SHOT STATISTICS
    // =========================================================

    private int feedEventCount = 0;

    private int activeFeedIndex = -1;

    private int recoveryShotIndex = -1;

    private boolean waitingForRecovery = false;

    private final double[] shotStartRPM = new double[4];

    private final double[] shotMinRPM = new double[4];

    private final double[] shotStartRPM1 = new double[4];

    private final double[] shotStartRPM2 = new double[4];

    private final double[] shotMinRPM1 = new double[4];

    private final double[] shotMinRPM2 = new double[4];

    private final double[] shotDropRPM = new double[4];

    private final double[] shotFeedDurationMs = new double[4];

    private final double[] shotRecoveryMs = new double[4];

    // =========================================================
    // OPMODE
    // =========================================================

    @Override
    public void runOpMode() {

        MyTelem.init(telemetry);

        // Manual bulk caching.
        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(
                    LynxModule.BulkCachingMode.MANUAL
            );
        }

        // Initialize shooter.
        shooter = new TestShooter(hardwareMap);

        // Initialize feeder motors.
        intakeMotor = hardwareMap.get(
                DcMotorEx.class, "intakeMotor"
        );

        transferMotor = hardwareMap.get(
                DcMotorEx.class, "transferMotor"
        );

        transferMotor.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        // Optional blocker.
        try {

            blocker = hardwareMap.get(
                    Servo.class, "blocker"
            );

            blocker.setPosition(BLOCKER_CLOSED);

        } catch (Exception ignored) {

            blocker = null;
        }

        resetMeasurements();

        MyTelem.addData(
                "Status",
                "Ready"
        );

        MyTelem.addData(
                "Controls",
                "A = Shooter ON/OFF | RT = Feed | B = Reset (shooter OFF)"
        );

        MyTelem.addData(
                "Default Mode",
                "PIDF | Intake kF OFF | Bang-Bang OFF | Voltage OFF"
        );

        MyTelem.update();

        waitForStart();

        loopTimer.reset();

        try {

            while (opModeIsActive()) {

                // =============================================
                // CLEAR HUB CACHE
                // =============================================

                for (LynxModule hub : allHubs) {
                    hub.clearBulkCache();
                }

                double dt = loopTimer.seconds();

                loopTimer.reset();

                double loopHz = dt > 0
                        ? 1.0 / dt
                        : 0;

                // =============================================
                // GAMEPAD
                // =============================================

                if (gamepad1.aWasPressed()) {
                    shooterEnabled = !shooterEnabled;
                }

                // =============================================
                // FEEDER POWERS
                // =============================================

                boolean triggerFeed =
                        gamepad1.right_trigger > 0.5;

                double activeIntakePower = triggerFeed
                        ? TRIGGER_FEED_POWER
                        : INTAKE_POWER;

                double activeTransferPower = triggerFeed
                        ? TRIGGER_FEED_POWER
                        : TRANSFER_POWER;

                activeIntakePower = Range.clip(
                        activeIntakePower, -1, 1
                );

                activeTransferPower = Range.clip(
                        activeTransferPower, -1, 1
                );

                boolean feeding =
                        Math.abs(activeIntakePower)
                                > FEED_DETECTION_THRESHOLD
                                || Math.abs(activeTransferPower)
                                > FEED_DETECTION_THRESHOLD;

                // B resets measurements only while shooter is off.
                if (gamepad1.bWasPressed() && !shooterEnabled) {

                    resetMeasurements();

                    shooter.resetController();

                    wasFeeding = feeding;
                }

                // =============================================
                // TARGET
                // =============================================

                double target = shooterEnabled
                        ? Math.max(0, TARGET_RPM)
                        : 0;

                // Target changes start a fresh spin-up trial.
                // Turning OFF preserves the previous measurements.

                if (Math.abs(target - lastTarget) > 0.5) {

                    shooter.resetController();

                    if (target > 0) {

                        resetMeasurements();

                        spinupTimer.reset();
                    } else {

                        shooter.resetReadiness();
                    }

                    lastTarget = target;
                }

                // =============================================
                // SHOOTER CONTROL
                // =============================================

                shooter.update(target, feeding);

                // =============================================
                // FEEDER CONTROL
                // =============================================

                intakeMotor.setPower(activeIntakePower);

                transferMotor.setPower(activeTransferPower);

                if (blocker != null) {

                    blocker.setPosition(
                            feeding
                                    ? BLOCKER_OPEN
                                    : BLOCKER_CLOSED
                    );
                }

                // =============================================
                // READ RPM
                // =============================================

                double rpm1 = shooter.getRPM1();

                double rpm2 = shooter.getRPM2();

                double avgRPM = shooter.getAvgRPM();

                // =============================================
                // FEED EVENT START
                // =============================================

                if (feeding && !wasFeeding && target > 0) {

                    feedEventCount++;

                    activeFeedIndex =
                            feedEventCount <= MAX_RECORDED_SHOTS
                                    ? feedEventCount - 1
                                    : -1;

                    // If another feed starts before recovery,
                    // the previous event did not recover in time.
                    waitingForRecovery = false;

                    recoveryShotIndex = -1;

                    if (activeFeedIndex >= 0) {

                        int i = activeFeedIndex;

                        shotStartRPM[i] = avgRPM;

                        shotMinRPM[i] = avgRPM;

                        shotStartRPM1[i] = rpm1;

                        shotStartRPM2[i] = rpm2;

                        shotMinRPM1[i] = rpm1;

                        shotMinRPM2[i] = rpm2;

                        shotDropRPM[i] = -1;

                        shotFeedDurationMs[i] = -1;

                        shotRecoveryMs[i] = -1;
                    }

                    feedTimer.reset();

                    shooter.resetReadiness();
                }

                // =============================================
                // TRACK RPM WHILE FEEDING
                // =============================================

                if (feeding && target > 0 && activeFeedIndex >= 0) {

                    int i = activeFeedIndex;

                    shotMinRPM[i] = Math.min(
                            shotMinRPM[i], avgRPM
                    );

                    shotMinRPM1[i] = Math.min(
                            shotMinRPM1[i], rpm1
                    );

                    shotMinRPM2[i] = Math.min(
                            shotMinRPM2[i], rpm2
                    );
                }

                // =============================================
                // FEED EVENT END
                // =============================================

                if (!feeding && wasFeeding && target > 0) {

                    if (activeFeedIndex >= 0) {

                        int i = activeFeedIndex;

                        shotFeedDurationMs[i] =
                                feedTimer.milliseconds();

                        shotDropRPM[i] =
                                shotStartRPM[i] - shotMinRPM[i];

                        recoveryShotIndex = i;
                    }

                    recoveryTimer.reset();

                    waitingForRecovery = true;

                    activeFeedIndex = -1;

                    shooter.resetReadiness();
                }

                wasFeeding = feeding && target > 0;

                // =============================================
                // READINESS
                // Called exactly ONCE per loop.
                // =============================================

                boolean ready = shooter.updateReadiness(
                        target, feeding
                );

                // =============================================
                // SPIN-UP MEASUREMENT
                // =============================================

                if (target > 0 && !feeding) {

                    if (spinupTimeMs < 0) {

                        spinupPeakRPM = Math.max(
                                spinupPeakRPM, avgRPM
                        );

                        if (ready) {

                            spinupTimeMs =
                                    spinupTimer.milliseconds();

                            spinupTimedOut =
                                    spinupTimeMs > SPINUP_TIMEOUT_MS;
                        } else if (
                                spinupTimer.milliseconds()
                                        > SPINUP_TIMEOUT_MS
                        ) {

                            spinupTimedOut = true;
                        }
                    }
                }

                // =============================================
                // RECOVERY MEASUREMENT
                // =============================================

                if (waitingForRecovery && ready) {

                    double recoveryMs =
                            recoveryTimer.milliseconds();

                    if (recoveryShotIndex >= 0) {

                        shotRecoveryMs[recoveryShotIndex] =
                                recoveryMs;
                    }

                    waitingForRecovery = false;

                    recoveryShotIndex = -1;
                }

                // =============================================
                // STEADY STATE MEASUREMENT
                // =============================================

                if (target > 0
                        && !feeding
                        && spinupTimeMs >= 0
                        && ready) {

                    steadySamples++;

                    steadyRPMSum += avgRPM;

                    steadyErrorSum += Math.abs(
                            target - avgRPM
                    );

                    steadyMinRPM = Math.min(
                            steadyMinRPM, avgRPM
                    );

                    steadyMaxRPM = Math.max(
                            steadyMaxRPM, avgRPM
                    );

                    steadyMaxAbsError = Math.max(
                            steadyMaxAbsError,
                            Math.abs(target - avgRPM)
                    );
                }

                // =============================================
                // TELEMETRY
                // =============================================

                MyTelem.addData("========== SHOOTER ==========", "");

                MyTelem.addData("Enabled", shooterEnabled);

                MyTelem.addData("Target RPM", target);

                MyTelem.addData("Average RPM", avgRPM);

                MyTelem.addData("Motor 1 RPM", rpm1);

                MyTelem.addData("Motor 2 RPM", rpm2);

                MyTelem.addData(
                        "Motor RPM Difference",
                        Math.abs(rpm1 - rpm2)
                );

                MyTelem.addData("RPM Error", target - avgRPM);

                MyTelem.addData(
                        "Motor Power",
                        shooter.getCurrentPower()
                );

                MyTelem.addData(
                        "Battery Voltage",
                        shooter.getVoltage()
                );

                MyTelem.addData(
                        "Voltage Scale",
                        shooter.getVoltageScale()
                );

                MyTelem.addData("Loop Hz", loopHz);

                MyTelem.addData("Ready", ready);

                MyTelem.addData(
                        "Good Loops",
                        shooter.getGoodLoops()
                );

                // =============================================
                // SPIN-UP
                // =============================================

                MyTelem.addData("========== SPIN-UP ==========", "");

                MyTelem.addData(
                        "Spin-Up Time (ms)",
                        spinupTimeMs >= 0
                                ? Math.round(spinupTimeMs)
                                : spinupTimedOut
                                  ? "TIMEOUT - still measuring"
                                  : "Measuring..."
                );

                MyTelem.addData(
                        "Spin-Up Timed Out",
                        spinupTimedOut
                );

                MyTelem.addData(
                        "Peak RPM Before Ready",
                        spinupPeakRPM
                );

                MyTelem.addData(
                        "Spin-Up Overshoot",
                        Math.max(
                                0,
                                spinupPeakRPM - target
                        )
                );

                // =============================================
                // STEADY STATE
                // =============================================

                MyTelem.addData("========== STEADY STATE ==========", "");

                MyTelem.addData(
                        "Samples",
                        steadySamples
                );

                MyTelem.addData(
                        "Mean RPM",
                        steadySamples > 0
                                ? steadyRPMSum / steadySamples
                                : "N/A"
                );

                MyTelem.addData(
                        "Mean Absolute Error",
                        steadySamples > 0
                                ? steadyErrorSum / steadySamples
                                : "N/A"
                );

                MyTelem.addData(
                        "Minimum RPM",
                        steadySamples > 0
                                ? steadyMinRPM
                                : "N/A"
                );

                MyTelem.addData(
                        "Maximum RPM",
                        steadySamples > 0
                                ? steadyMaxRPM
                                : "N/A"
                );

                MyTelem.addData(
                        "Maximum Absolute Error",
                        steadyMaxAbsError
                );

                // =============================================
                // CONTROLLER DIAGNOSTICS
                // =============================================

                MyTelem.addData("========== PIDF ==========", "");

                MyTelem.addData(
                        "Active kP",
                        shooter.getActiveKP()
                );

                MyTelem.addData(
                        "Active kI",
                        shooter.getActiveKI()
                );

                MyTelem.addData(
                        "Active kF",
                        shooter.getActiveKF()
                );

                MyTelem.addData(
                        "P Contribution",
                        shooter.getPContribution()
                );

                MyTelem.addData(
                        "I Contribution",
                        shooter.getIContribution()
                );

                MyTelem.addData(
                        "F Contribution",
                        shooter.getFContribution()
                );

                MyTelem.addData(
                        "Bang-Bang Active",
                        shooter.isBangBangActive()
                );

                // =============================================
                // FOUR-FEED DIAGNOSTICS
                // =============================================

                MyTelem.addData("========== FEED EVENTS ==========", "");

                MyTelem.addData(
                        "Feed Events",
                        feedEventCount
                );

                MyTelem.addData(
                        "Waiting For Recovery",
                        waitingForRecovery
                );

                for (int i = 0; i < MAX_RECORDED_SHOTS; i++) {

                    String prefix = "Ball " + (i + 1) + " ";

                    MyTelem.addData(
                            prefix + "Start RPM",
                            shotFeedDurationMs[i] >= 0
                                    || activeFeedIndex == i
                                    ? shotStartRPM[i]
                                    : "N/A"
                    );

                    MyTelem.addData(
                            prefix + "Minimum RPM",
                            shotFeedDurationMs[i] >= 0
                                    || activeFeedIndex == i
                                    ? shotMinRPM[i]
                                    : "N/A"
                    );

                    MyTelem.addData(
                            prefix + "RPM Drop",
                            shotDropRPM[i] >= 0
                                    ? shotDropRPM[i]
                                    : "N/A"
                    );

                    MyTelem.addData(
                            prefix + "Feed Duration (ms)",
                            shotFeedDurationMs[i] >= 0
                                    ? Math.round(
                                    shotFeedDurationMs[i]
                            )
                                    : "N/A"
                    );

                    MyTelem.addData(
                            prefix + "Recovery (ms)",
                            shotRecoveryMs[i] >= 0
                                    ? Math.round(
                                    shotRecoveryMs[i]
                            )
                                    : "N/A"
                    );

                    MyTelem.addData(
                            prefix + "Motor 1 Drop",
                            shotFeedDurationMs[i] >= 0
                                    ? shotStartRPM1[i]
                                      - shotMinRPM1[i]
                                    : "N/A"
                    );

                    MyTelem.addData(
                            prefix + "Motor 2 Drop",
                            shotFeedDurationMs[i] >= 0
                                    ? shotStartRPM2[i]
                                      - shotMinRPM2[i]
                                    : "N/A"
                    );
                }

                // =============================================
                // FEEDER
                // =============================================

                MyTelem.addData("========== FEEDER ==========", "");

                MyTelem.addData("Feeding", feeding);

                MyTelem.addData(
                        "Intake Power",
                        activeIntakePower
                );

                MyTelem.addData(
                        "Transfer Power",
                        activeTransferPower
                );

                MyTelem.update();
            }

        } finally {

            // Stop everything when the OpMode ends.
            shooter.stop();

            intakeMotor.setPower(0);

            transferMotor.setPower(0);

            if (blocker != null) {
                blocker.setPosition(BLOCKER_CLOSED);
            }
        }
    }

    // =========================================================
    // RESET MEASUREMENTS
    // =========================================================

    private void resetMeasurements() {

        spinupTimeMs = -1;

        spinupTimedOut = false;

        spinupPeakRPM = 0;

        steadyRPMSum = 0;

        steadyErrorSum = 0;

        steadyMinRPM = Double.MAX_VALUE;

        steadyMaxRPM = 0;

        steadyMaxAbsError = 0;

        steadySamples = 0;

        feedEventCount = 0;

        activeFeedIndex = -1;

        recoveryShotIndex = -1;

        waitingForRecovery = false;

        wasFeeding = false;

        for (int i = 0; i < MAX_RECORDED_SHOTS; i++) {

            shotStartRPM[i] = 0;

            shotMinRPM[i] = 0;

            shotStartRPM1[i] = 0;

            shotStartRPM2[i] = 0;

            shotMinRPM1[i] = 0;

            shotMinRPM2[i] = 0;

            shotDropRPM[i] = -1;

            shotFeedDurationMs[i] = -1;

            shotRecoveryMs[i] = -1;
        }

        spinupTimer.reset();

        feedTimer.reset();

        recoveryTimer.reset();
    }

    // =========================================================
    // SELF-CONTAINED SHOOTER CONTROLLER
    // =========================================================

    private static class TestShooter {

        private final DcMotorEx motor1;
        private final DcMotorEx motor2;
        private final VoltageSensor voltageSensor;

        private final SimplePIDF pidf;

        private double lastVoltage = 12.0;
        private double voltageScale = 1.0;
        private double currentPower = 0.0;

        private double activeKP = 0.0;
        private double activeKI = 0.0;
        private double activeKF = 0.0;

        private double pContribution = 0.0;
        private double iContribution = 0.0;
        private double fContribution = 0.0;

        private int goodLoops = 0;

        private boolean bangBangActive = false;
        private boolean hasReachedTarget = false;
        private boolean wasDisabled = true;

        TestShooter(HardwareMap hm) {

            motor1 = hm.get(DcMotorEx.class, "Shooter1");
            motor2 = hm.get(DcMotorEx.class, "Shooter2");

            VoltageSensor foundSensor = null;

            for (VoltageSensor sensor : hm.voltageSensor) {
                foundSensor = sensor;
                break;
            }

            voltageSensor = foundSensor;

            pidf = new SimplePIDF();

            motor1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            motor2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

            motor1.setDirection(DcMotorSimple.Direction.FORWARD);
            motor2.setDirection(DcMotorSimple.Direction.REVERSE);
        }

        // =====================================================
        // MAIN CONTROLLER
        // =====================================================

        public void update(double targetRPM, boolean feeding) {

            if (targetRPM <= 0) {

                if (!wasDisabled) {
                    resetController();
                }

                wasDisabled = true;
                currentPower = 0.0;

                motor1.setPower(0.0);
                motor2.setPower(0.0);

                return;
            }

            wasDisabled = false;

            // 1. Base PIDF gains, with optional intake/transfer kF.
            activeKP = kP;
            activeKI = kI;
            activeKF = feeding && USE_INTAKE_KF
                    ? kF_INTAKE
                    : kF;

            // 2. Read battery voltage and calculate optional compensation.
            if (voltageSensor != null) {
                lastVoltage = Range.clip(
                        voltageSensor.getVoltage(),
                        9.5,
                        14.5
                );
            } else {
                lastVoltage = NOMINAL_VOLTAGE;
            }

            voltageScale = USE_VOLTAGE_COMP
                    ? Range.clip(
                    NOMINAL_VOLTAGE / lastVoltage,
                    0.80,
                    1.30
            )
                    : 1.0;

            // 3. Calculate RPM error and PIDF telemetry contributions.
            double avgRPM = getAvgRPM();
            double error = targetRPM - avgRPM;

            pContribution = activeKP * error;
            fContribution = activeKF * targetRPM;

            // Latch once the shooter has reached or exceeded target RPM.
            // Bang-bang cannot activate during initial spin-up.
            if (avgRPM >= targetRPM) {
                hasReachedTarget = true;
            }

            // 4. Optional bang-bang recovery.
            boolean shouldBangBang =
                    USE_BANG_BANG
                            && hasReachedTarget
                            && avgRPM < targetRPM - BANG_BANG_THRESHOLD;

            // Clear the PID integral when switching between PIDF and bang-bang.
            if (shouldBangBang != bangBangActive) {
                pidf.reset();
                bangBangActive = shouldBangBang;
            }

            if (bangBangActive) {
                iContribution = 0.0;
                currentPower = 1.0;
            } else {
                double rawPower = pidf.calculate(
                        avgRPM,
                        targetRPM,
                        activeKP,
                        activeKI,
                        activeKF,
                        voltageScale
                );

                iContribution = pidf.getIntegral();

                currentPower = Range.clip(
                        rawPower,
                        0.0,
                        1.0
                );
            }

            // 5. Apply the same power to both shooter motors.
            currentPower = Range.clip(currentPower, 0.0, 1.0);

            motor1.setPower(currentPower);
            motor2.setPower(currentPower);
        }

        // =====================================================
        // READINESS
        // =====================================================

        public boolean updateReadiness(
                double targetRPM,
                boolean feeding
        ) {

            if (targetRPM <= 0 || feeding) {
                resetReadiness();
                return false;
            }

            double rpm1 = getRPM1();
            double rpm2 = getRPM2();

            boolean motor1Ready =
                    rpm1 >= targetRPM - READY_LOW_TOL
                            && rpm1 <= targetRPM + READY_HIGH_TOL;

            boolean motor2Ready =
                    rpm2 >= targetRPM - READY_LOW_TOL
                            && rpm2 <= targetRPM + READY_HIGH_TOL;

            if (motor1Ready && motor2Ready) {
                goodLoops++;
            } else {
                goodLoops = 0;
            }

            return goodLoops >= Math.max(1, REQUIRED_GOOD_LOOPS);
        }

        public void resetReadiness() {
            goodLoops = 0;
        }

        // =====================================================
        // RPM
        // =====================================================

        public double getRPM1() {
            return Math.abs(motor1.getVelocity() * 2.14);
        }

        public double getRPM2() {
            return Math.abs(motor2.getVelocity() * 2.14);
        }

        public double getAvgRPM() {
            return (getRPM1() + getRPM2()) / 2.0;
        }

        // =====================================================
        // RESET AND STOP
        // =====================================================

        public void resetController() {
            pidf.reset();

            bangBangActive = false;
            hasReachedTarget = false;

            resetReadiness();
        }

        public void stop() {
            motor1.setPower(0.0);
            motor2.setPower(0.0);

            currentPower = 0.0;

            resetController();
        }

        // =====================================================
        // TELEMETRY GETTERS
        // =====================================================

        public double getCurrentPower() {
            return currentPower;
        }

        public double getVoltage() {
            return lastVoltage;
        }

        public double getVoltageScale() {
            return voltageScale;
        }

        public int getGoodLoops() {
            return goodLoops;
        }

        public double getActiveKP() {
            return activeKP;
        }

        public double getActiveKI() {
            return activeKI;
        }

        public double getActiveKF() {
            return activeKF;
        }

        public double getPContribution() {
            return pContribution;
        }

        public double getIContribution() {
            return iContribution;
        }

        public double getFContribution() {
            return fContribution;
        }

        public boolean isBangBangActive() {
            return bangBangActive;
        }
    }

    // =========================================================
    // INTERNAL PIDF
    // =========================================================

    private static class SimplePIDF {

        private double integral = 0;

        private double lastTarget = 0;

        private final ElapsedTime timer = new ElapsedTime();

        SimplePIDF() {
            timer.reset();
        }

        public double calculate(
                double currentRPM,
                double targetRPM,
                double kp,
                double ki,
                double kf,
                double voltageScale
        ) {

            double dt = timer.seconds();

            timer.reset();

            if (dt <= 0 || dt > 0.1) {
                dt = 0.02;
            }

            // Clear accumulated integral after a major target change.
            if (Math.abs(targetRPM - lastTarget) > 100) {
                integral = 0;
            }

            lastTarget = targetRPM;

            double error = targetRPM - currentRPM;

            double p = kp * error;

            double f = kf * targetRPM;

            // Candidate integral contribution.
            double candidateIntegral =
                    integral + ki * error * dt;

            candidateIntegral = Range.clip(
                    candidateIntegral,
                    -MAX_INTEGRAL,
                    MAX_INTEGRAL
            );

            // Anti-windup considers the voltage-scaled output.
            double candidateOutput =
                    (p + f + candidateIntegral)
                            * voltageScale;

            if (!(
                    (candidateOutput > 1 && error > 0)
                            || (candidateOutput < 0 && error < 0)
            )) {

                integral = candidateIntegral;
            }

            // Return UNCLIPPED power.
            // Final motor power is clipped after voltage scaling.
            return (
                    p + f + integral
            ) * voltageScale;
        }

        public double getIntegral() {
            return integral;
        }

        public void reset() {

            integral = 0;

            lastTarget = 0;

            timer.reset();
        }
    }
}