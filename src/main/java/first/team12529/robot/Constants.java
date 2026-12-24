package first.team12529.robot;

public final class Constants {
    public static final class Hardware {
        // Swerve takes up the CAN network up to value 12, thus, all motors must be assigned ID's of 13 or higher.
        public static final int kIntakeId = 17; // neo sparkmax
        public static final int kArmId = 16; // minicim
        public static final int kShooterLId = 18; // kraken
        public static final int kShooterRId = 19; // kraken
        public static final int kFeederSPXId = 20;
        // public static final int kFeederFXId = 21;
        public static final int kHoodId = 22;
        public static final int kStopperId = 31;
        
        public static final int kElevatorLId = 32;
        public static final int kElevatorRId = 33;

        public static final int kHoodEndstopId = 1; 

        public static final int kElevatorEndstopId = 2; 

        // rev through bore encoder
        public static final int kStopperEncoderAChannel = 4; // blue wire
        public static final int kStopperEncoderBChannel = 5; // yellow(?) wire
        public static final int kStopperSwitchChannel = 6;
        
        public static final int kLedId = 0; // PWM port
        public static final int kLedLength = 72;

        public static final double kMaxKrakenFreeSpeed = 6000;
    }

    public static final class Stopper {
        public static final double kDeadbandFraction = 0.3;
        public static final double kExtendedPosition = -700;
    }
    public static final class Intake {
        public static final double kIntakeForwardSpeed = -0.8;
        public static final double kIntakeReverseSpeed = 0.9;
    }

    public static final class Swerve {
        // Fractional deadband applied to requested velocities (10%)
        // (if the request is below this value, for example, 5% [0.05], the request will be ignored)
        public static final double kDeadbandFraction = 0.1;

        // Maximum angular rate (rotations per second) used to compute rad/s
        public static final double kMaxAngularRps = 0.75; // 3/4 rotation per second
    }

    public static final class Controller {
        public static final int kDriverControllerPort = 0;
        public static final int kOperatorControllerPort = 1;
    }

    public static final class Vision {
        public static final String kCameraAlphaName = "CameraAlpha";
        // public static final String kCameraBetaName = "PLACEHOLDER"; // currently unused
    }
    
    public static class Led {
        // list of all things the leds could display
        public static enum StatusList {
            // robot state
            BLANK,
            DISCONNECT,
            DISABLED,
            ESTOPPED,
            TELEOP,   
            AUTONOMOUS,
            DSCONNECTED,
            DSDISCONNECTED,

            // robot aligned but shooter is not spun up
            ALIGNED,
            // everything is ready to shoot but robot is not feeding
            // READY,
            NOTREADY,
            // robot is shooting
            SHOOTING
        }
    }

    public static class Shooter {
    }

    public static class Hood {}

    public static class Feeder {}

    public static class DS {
        public static enum GameState {
            NONE,
            AUTONOMOUS,
            TRANSITION,
            SHIFT1,
            SHIFT2,
            SHIFT3,
            SHIFT4,
            ENDGAME
        } 
    }

    private Constants() {}
}
