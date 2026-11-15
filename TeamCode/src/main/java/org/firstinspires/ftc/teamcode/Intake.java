package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Intake that counts POLLEN and never lets the robot hold more than 4 (rule G407).
 *
 * Counting uses a beam-break sensor across the intake entrance: each time the beam goes from
 * clear to broken, one POLLEN has entered. As soon as the count reaches MAX_PIECES the intake
 * runs backwards for a moment (to push out a 5th piece already touching the rollers) and stops.
 *
 * Wiring: intake roller motor on Expansion Hub motor port 0, configured as "intake".
 *
 * Missing hardware is handled so code runs before everything is built:
 *   no "intake" motor      -> nothing spins
 *   no "intakeBeam" sensor -> nothing is counted automatically, so the intake never stops by
 *                             itself; the operator fixes the count with the dpad. (Our robot has
 *                             no beam-break yet.) SIMULATE_WITHOUT_SENSOR=true fakes counting by time.
 * Telemetry from countSource() says which one is in use.
 *
 * Other sensors work the same way: a distance sensor ("piece present when < X cm") or a color
 * sensor in each slot. Swap the detection lines in update() for whatever the build team mounts.
 */
@Configurable  // public static values below can be live-edited in Panels
public class Intake {

    // ================= TUNING SECTION =================
    public static int MAX_PIECES = 4;                // G407: never CONTROL more than 4
    public static double INTAKE_POWER = 1.0;
    public static double EJECT_POWER = -0.6;         // brief reverse after the 4th piece
    public static double EJECT_SECONDS = 0.15;
    public static double REVERSE_POWER = -1.0;       // operator's "clear a jam"
    public static boolean MOTOR_REVERSED = false;    // TODO: set true if "intake" spins outward
    public static boolean SIMULATE_WITHOUT_SENSOR = false;
    public static double SIM_SECONDS_PER_PIECE = 0.35; // only with SIMULATE_WITHOUT_SENSOR
    // ==================================================

    private enum Mode { OFF, INTAKING, EJECTING, REVERSING }

    private final DcMotor motor;          // null if not configured
    private final DigitalChannel beam;    // null if not configured
    private Mode mode = Mode.OFF;
    private int count = 0;
    private boolean lastBroken = false;
    private final ElapsedTime timer = new ElapsedTime();

    public Intake(HardwareMap hw) {
        motor = hw.tryGet(DcMotor.class, "intake");            // Expansion Hub motor port 0
        beam = hw.tryGet(DigitalChannel.class, "intakeBeam");  // not on the robot yet
        if (motor != null) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setDirection(MOTOR_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        if (beam != null) beam.setMode(DigitalChannel.Mode.INPUT);
    }

    /** Run the roller backwards to clear a jam. Counting is paused; call stop() to end. */
    public void reverse() { mode = Mode.REVERSING; }

    /** Start pulling POLLEN in. Does nothing if already full. */
    public void start() {
        if (isFull()) return;
        mode = Mode.INTAKING;
        timer.reset();
    }

    public void stop() { mode = Mode.OFF; }

    /** Call every loop. */
    public void update() {
        switch (mode) {
            case INTAKING:
                setPower(INTAKE_POWER);
                if (pieceEntered()) count++;
                if (isFull()) {
                    // Full: reverse briefly so we can't end up controlling a 5th piece.
                    mode = Mode.EJECTING;
                    timer.reset();
                }
                break;
            case EJECTING:
                setPower(EJECT_POWER);
                if (timer.seconds() > EJECT_SECONDS) mode = Mode.OFF;
                break;
            case REVERSING:
                setPower(REVERSE_POWER);
                break;
            case OFF:
                setPower(0);
                break;
        }
    }

    /** True once on each new piece. */
    private boolean pieceEntered() {
        if (beam != null) {
            // REV-style beam-break sensors read LOW (false) when the beam is broken.
            boolean broken = !beam.getState();
            boolean entered = broken && !lastBroken;  // count the clear -> broken edge only
            lastBroken = broken;
            return entered;
        }
        // No sensor: count nothing (unless simulating one piece every SIM_SECONDS_PER_PIECE).
        if (SIMULATE_WITHOUT_SENSOR && timer.seconds() > SIM_SECONDS_PER_PIECE) {
            timer.reset();
            return true;
        }
        return false;
    }

    private void setPower(double p) {
        if (motor != null) motor.setPower(p);
    }

    public boolean isFull() { return count >= MAX_PIECES; }
    public boolean isRunning() { return mode != Mode.OFF; }
    public boolean isIntaking() { return mode == Mode.INTAKING; }
    public boolean hasSensor() { return beam != null; }
    public int count() { return count; }
    /** Set after launching (0) or at the start of auto (preloads). */
    public void setCount(int n) { count = n; }
    public String countSource() {
        if (beam != null) return "beam-break";
        return SIMULATE_WITHOUT_SENSOR ? "SIMULATED (no intakeBeam)" : "manual (no intakeBeam)";
    }
}
