package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Every {@link BioBuzzTeleOp} control in one place. To move a control, change its line below: the number is the
 * gamepad (1 = driver, 2 = operator), then the button or stick. {@code Button.NONE} turns a control off.
 * Nothing checks for two controls on the same button, so keep controls that are used at the same time apart.
 *
 * PlayStation names: CROSS = A, CIRCLE = B, SQUARE = X, TRIANGLE = Y, SHARE = BACK, OPTIONS = START.
 * On the Driver Station, START + A / START + B assigns the gamepads, so don't put an init control on START.
 */
public final class TeleOpControls {
    private TeleOpControls() {}

    // ---------------- Init (before the match starts) ----------------
    public static Control SELECT_BLUE = new Control(1, Button.X);
    public static Control SELECT_RED = new Control(1, Button.B);
    /** Start from the auto start pose instead of where the auto left the robot. */
    public static Control IGNORE_AUTO_STATE = new Control(1, Button.BACK);

    // ---------------- Driving ----------------
    /** false = robot-centric: stick up always drives toward the intake (the robot's front). true = field-centric. */
    public static boolean FIELD_CENTRIC = false;
    public static Stick DRIVE_FORWARD = new Stick(1, Axis.LEFT_STICK_Y);  // push up = forward
    public static Stick DRIVE_STRAFE = new Stick(1, Axis.LEFT_STICK_X);   // push right = strafe right
    public static Stick DRIVE_TURN = new Stick(1, Axis.RIGHT_STICK_X);    // push right = turn clockwise
    /** Field-centric only: point the robot away from you, then press to re-zero. */
    public static Control RESET_FIELD_CENTRIC = new Control(1, Button.START);

    // ---------------- Intake and shooting ----------------
    // The flywheel and hood always hold the speed and angle for the distance to the raised CELL: no spin-up button.
    public static Control INTAKE = new Control(1, Button.A);        // press: intake on / off
    public static Control EJECT = new Control(1, Button.B);         // press: eject on / off
    public static Control SHOOT = new Control(1, Button.Y);         // press: shoot everything when ready
    public static Control DROPDOWN_TOGGLE = new Control(1, Button.RIGHT_BUMPER);

    // ---------------- Turret ----------------
    public static Control TURRET_TRACK = new Control(2, Button.A);
    public static Control TURRET_FORWARD = new Control(2, Button.Y);
    public static Control TURRET_TRIM_LEFT = new Control(2, Button.DPAD_LEFT);   // press: 1 degree
    public static Control TURRET_TRIM_RIGHT = new Control(2, Button.DPAD_RIGHT);
    // Which of our CELLs is up, set by hand. It stays set (the camera can't change it back) until the other one or
    // RAISED_CELL_CAMERA is pressed, so press again after every TIP.
    public static Control RAISED_CELL_SCORING = new Control(2, Button.DPAD_UP);     // the far CELL is up
    public static Control RAISED_CELL_AUDIENCE = new Control(2, Button.DPAD_DOWN);  // the audience CELL is up
    public static Control RAISED_CELL_CAMERA = new Control(2, Button.B);            // back to the camera deciding
    /** Robot parked on FieldPoses.RESET_SPOT_RED / _BLUE (red facing 0, blue 180): press to snap the pose there. */
    public static Control RESET_POSE = new Control(2, Button.X);

    // ======================================================================================================
    // Nothing below needs changing to remap a control.
    // ======================================================================================================

    /** A gamepad button. Triggers count as pressed past halfway. */
    public enum Button {
        NONE, A, B, X, Y, DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT, LEFT_BUMPER, RIGHT_BUMPER,
        LEFT_TRIGGER, RIGHT_TRIGGER, LEFT_STICK_BUTTON, RIGHT_STICK_BUTTON, BACK, START, TOUCHPAD;

        boolean isDown(Gamepad g) {
            switch (this) {
                case A: return g.a;
                case B: return g.b;
                case X: return g.x;
                case Y: return g.y;
                case DPAD_UP: return g.dpad_up;
                case DPAD_DOWN: return g.dpad_down;
                case DPAD_LEFT: return g.dpad_left;
                case DPAD_RIGHT: return g.dpad_right;
                case LEFT_BUMPER: return g.left_bumper;
                case RIGHT_BUMPER: return g.right_bumper;
                case LEFT_TRIGGER: return g.left_trigger > 0.5;
                case RIGHT_TRIGGER: return g.right_trigger > 0.5;
                case LEFT_STICK_BUTTON: return g.left_stick_button;
                case RIGHT_STICK_BUTTON: return g.right_stick_button;
                case BACK: return g.back;
                case START: return g.start;
                case TOUCHPAD: return g.touchpad;
                default: return false;
            }
        }
    }

    /** A stick axis, signed so that up and right are positive. */
    public enum Axis {
        NONE, LEFT_STICK_X, LEFT_STICK_Y, RIGHT_STICK_X, RIGHT_STICK_Y;

        double value(Gamepad g) {
            switch (this) {
                case LEFT_STICK_X: return g.left_stick_x;
                case LEFT_STICK_Y: return -g.left_stick_y;   // the SDK reads up as negative
                case RIGHT_STICK_X: return g.right_stick_x;
                case RIGHT_STICK_Y: return -g.right_stick_y;
                default: return 0;
            }
        }
    }

    /** One button on gamepad 1 or 2. */
    public static final class Control {
        final int gamepad;
        final Button button;

        public Control(int gamepad, Button button) {
            this.gamepad = checkGamepad(gamepad);
            this.button = button;
        }
    }

    /** One stick axis on gamepad 1 or 2. */
    public static final class Stick {
        final int gamepad;
        final Axis axis;

        public Stick(int gamepad, Axis axis) {
            this.gamepad = checkGamepad(gamepad);
            this.axis = axis;
        }
    }

    private static int checkGamepad(int gamepad) {
        if (gamepad != 1 && gamepad != 2) throw new IllegalArgumentException("gamepad must be 1 or 2, not " + gamepad);
        return gamepad;
    }

    /**
     * Reads the controls. Call {@link #update} once at the top of every loop; {@link #pressed} is then true in
     * exactly one loop per press.
     */
    public static final class Reader {
        private final Gamepad now1 = new Gamepad(), now2 = new Gamepad();
        private final Gamepad last1 = new Gamepad(), last2 = new Gamepad();

        public void update(Gamepad gamepad1, Gamepad gamepad2) {
            last1.copy(now1);
            last2.copy(now2);
            now1.copy(gamepad1);
            now2.copy(gamepad2);
        }

        /** True while the button is down. */
        public boolean held(Control c) {
            return c.button.isDown(c.gamepad == 1 ? now1 : now2);
        }

        /** True only in the loop where the button goes down. */
        public boolean pressed(Control c) {
            return held(c) && !c.button.isDown(c.gamepad == 1 ? last1 : last2);
        }

        /** -1 to 1, up and right positive. */
        public double value(Stick s) {
            return s.axis.value(s.gamepad == 1 ? now1 : now2);
        }
    }
}
