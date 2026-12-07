package first.robot.mechanisms;

import static org.wpilib.units.Units.Percent;

import java.util.Map;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLEDBuffer;
import org.wpilib.hardware.led.AddressableLEDBufferView;
import org.wpilib.hardware.led.LEDPattern;
import org.wpilib.hardware.led.LEDPattern.GradientType;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;
import org.wpilib.units.DimensionlessUnit;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;

import first.robot.Constants;

public class Led implements Mechanism {
    private AddressableLED l_led;

    private AddressableLEDBuffer l_ledBuffer;
    // private AddressableLEDBufferView l_ledLeftBuffer;
    // private AddressableLEDBufferView l_ledRightBuffer;

    private Constants.Led.StatusList Status = Constants.Led.StatusList.DISCONNECT;
    
    private LEDPattern pBlank = LEDPattern.solid(Color.BLACK);

    private LEDPattern pDisconnectMask = LEDPattern.steps(Map.of(0, Color.WHITE, 0.2, Color.BLACK)).scrollAtRelativeVelocity(Percent.per(Second).of(5));
    private LEDPattern pDisconnectBase = LEDPattern.solid(Color.DARK_RED); 
    private LEDPattern pDisconnect = pDisconnectBase.mask(pDisconnectMask).atBrightness(Percent.of(50));
    
    private LEDPattern pDisabledMask = LEDPattern.steps(Map.of(0, Color.WHITE, 0.5, Color.BLACK)).scrollAtRelativeVelocity(Percent.per(Second).of(10));
    private LEDPattern pDisabledBase = LEDPattern.gradient(GradientType.CONTINUOUS, Color.ORANGE_RED, Color.DARK_RED);
    private LEDPattern pDisabled = pDisabledBase.mask(pDisabledMask).atBrightness(Percent.of(50));

    private LEDPattern pEStoppedBase = LEDPattern.gradient(GradientType.CONTINUOUS, Color.RED, Color.ORANGE).atBrightness(Percent.of(100));
    // private LEDPattern pEStopped = pEStoppedBase.breathe(Seconds.of(3)).atBrightness(Percent.of(100));
    private LEDPattern pEStopped = pEStoppedBase.atBrightness(Percent.of(50));

    private LEDPattern pTeleopMask = LEDPattern.steps(Map.of(0, Color.WHITE, 0.4, Color.BLACK)).scrollAtRelativeVelocity(Percent.per(Second).of(10));
    private LEDPattern pTeleopBase = LEDPattern.gradient(GradientType.CONTINUOUS, Color.BLUE, Color.PURPLE).scrollAtRelativeVelocity(Percent.per(Second).of(20));
    private LEDPattern pTeleop = pTeleopBase.mask(pTeleopMask).atBrightness(Percent.of(50));

    private LEDPattern pAutonomousMask = LEDPattern.steps(Map.of(0, Color.WHITE, 0.8, Color.BLACK)).scrollAtRelativeVelocity(Percent.per(Second).of(50));
    private LEDPattern pAutonomousBase = LEDPattern.rainbow(255, 200).scrollAtRelativeVelocity(Percent.per(Second).of(25));
    private LEDPattern pAutonomous = pAutonomousBase.mask(pAutonomousMask).atBrightness(Percent.of(30));

    private LEDPattern pAligned = LEDPattern.solid(Color.AQUAMARINE).atBrightness(Percent.of(100));
    private LEDPattern pNotready = LEDPattern.solid(Color.CRIMSON).atBrightness(Percent.of(100));

    private LEDPattern pDebug = LEDPattern.solid(Color.ORANGE).atBrightness(Percent.of(100)).breathe(Second.of(3));

    private LEDPattern pDSConnected = LEDPattern.solid(Color.AQUAMARINE).atBrightness(Percent.of(50));
    private LEDPattern pDSDisconnected = LEDPattern.solid(Color.CRIMSON).atBrightness(Percent.of(50));

    private LEDPattern pShooting = LEDPattern.solid(Color.LIME).breathe(Second.of(1)).atBrightness(Percent.of(100));

    public Flasher flasher = new Flasher();

    public Led() {
        l_led = new AddressableLED(Constants.Hardware.kLedId);
        l_ledBuffer = new AddressableLEDBuffer(Constants.Hardware.kLedLength);
        // l_ledRightBuffer = l_ledBuffer.createView(0, 35);
        // l_ledLeftBuffer = l_ledBuffer.createView(36, 71).reversed();
        l_led.setLength(l_ledBuffer.getLength());
        l_led.setData(l_ledBuffer);
    }

    public void periodic() {
        flasher.updateFlashing();
        switch (Status) {
            case DISCONNECT:
                pDisconnect.applyTo(this.l_ledBuffer);
                // pDisconnect.applyTo(this.l_ledLeftBuffer);
                // pDisconnect.applyTo(this.l_ledRightBuffer);
                break;
            case DISABLED:
                pDisabled.applyTo(this.l_ledBuffer);
                // pDisabled.applyTo(this.l_ledLeftBuffer);
                // pDisabled.applyTo(this.l_ledRightBuffer);
                break;
            case ESTOPPED:
                pEStopped.applyTo(this.l_ledBuffer);
                // pEStopped.applyTo(this.l_ledRightBuffer);
                // pEStopped.applyTo(this.l_ledLeftBuffer);
                break;
            case BLANK:
                pBlank.applyTo(this.l_ledBuffer);
                break;
            case TELEOP:
                pTeleop.applyTo(this.l_ledBuffer);
                // pTeleop.applyTo(this.l_ledLeftBuffer);
                // pTeleop.applyTo(this.l_ledRightBuffer);
                break;
            case AUTONOMOUS:
                pAutonomous.applyTo(this.l_ledBuffer);
                break;
            case DEBUG:
                pDebug.applyTo(this.l_ledBuffer);
                break;
            case DSCONNECTED:
                pDSConnected.applyTo(this.l_ledBuffer);
                break;
            case DSDISCONNECTED:
                pDSDisconnected.applyTo(this.l_ledBuffer);
                break;
            case ALIGNED:
                pAligned.applyTo(this.l_ledBuffer);
                break;
            case NOTREADY:
                pNotready.applyTo(this.l_ledBuffer);
                break;
            case SHOOTING:
                pShooting.applyTo(this.l_ledBuffer);
                break;
        }
        l_led.setData(l_ledBuffer);
    }

    private void setStatus(Constants.Led.StatusList status) {
        this.Status = status;
    }

    public Command handleDefault() {
        return run(coroutine -> {
            if (RobotState.isEStopped()) {
                if (!flasher.isFlashing) this.setStatus(Constants.Led.StatusList.ESTOPPED);
            } else {
                if (!RobotState.isDSAttached()) {
                    this.setStatus(Constants.Led.StatusList.DISCONNECT);
                } else if (RobotState.isDisabled()) {
                    this.setStatus(Constants.Led.StatusList.DISABLED);
                } else if (RobotState.isAutonomousEnabled()) {
                    this.setStatus(Constants.Led.StatusList.AUTONOMOUS);
                } else if (RobotState.isTeleopEnabled()) {
                    this.setStatus(Constants.Led.StatusList.TELEOP);
                } else if (RobotState.isUtilityEnabled()) {
                    this.setStatus(Constants.Led.StatusList.TELEOP);
                }
            }
        }).named("Led.handleDefault");
    }

    public Command estop() {
        return flasher.startFlashing(Constants.Led.StatusList.ESTOPPED, 5, 0.1);
    }
    
    public class Flasher {
        private Timer flashTimer;
        private boolean isFlashing = false;
        private int flashCount = 0;
        private int totalFlashes = 0;
        private double flashSpeed = 0;
        private Constants.Led.StatusList flashStatus = Constants.Led.StatusList.BLANK;
        private boolean ledOn = false;

        public Flasher() {
            this.flashTimer = new Timer();
            flashTimer.start();
        }
    
        // private static final Flasher instance = new Flasher();
        // public static getInstance() {
        //     return instance;
        // }

        public Command startFlashing(Constants.Led.StatusList desiredStatus, int numFlashes, double speed) {
            return run(coroutine -> {
                isFlashing = true;
                flashCount = 0;
                totalFlashes = numFlashes+1;
                flashSpeed = speed;
                flashStatus = desiredStatus;
                ledOn = false;
                flashTimer.reset();
                flashTimer.start();
            }).named("Led.Flasher.startFlashing");
        }

        public void updateFlashing() {
            if (isFlashing) {
                if (flashTimer.get() >= flashSpeed) {
                    // System.out.println("Timer reset!");
                    flashTimer.reset();
                    ledOn = !ledOn;

                    if (ledOn) {
                        setStatus(flashStatus);
                    } else {
                        setStatus(Constants.Led.StatusList.BLANK);
                        flashCount++;
                    }

                    if (flashCount >= totalFlashes) {
                        isFlashing = false;
                        setStatus(flashStatus);
                        // System.out.println("Flashing completed");
                    }
                }
            }
        }

        public Command stopFlashing() {
            return run(coroutine -> {
                if (isFlashing) {
                    isFlashing = false;
                    flashTimer.stop();
                    flashTimer.reset();
                }
            }).named("Led.Flasher.stopFlashing");
        }

        public Trigger isFlashing() {
            return new Trigger(() -> isFlashing);
        }
    }
    
}