package first.robot.mechanisms;

import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.hardware.rotation.Encoder;
import org.wpilib.math.controller.PIDController;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;

import first.robot.Constants;
import first.robot.util.CANUtil;

public class Stopper implements Mechanism {
    private final CANUtil kCANUtil = CANUtil.getInstance(); 
    private final TalonFX m_stopper;
    private final Encoder s_encoder = new Encoder(Constants.Hardware.kStopperEncoderAChannel, Constants.Hardware.kStopperEncoderBChannel);
    private final DigitalInput s_switch = new DigitalInput(Constants.Hardware.kStopperSwitchChannel);
    private PIDController mechanismPIDController = new PIDController(0.005, 0.001, 0.0);
    private final double kExtendedPosition = Constants.Stopper.kExtendedPosition;

    private double position = 0;
    private boolean switchTriggered = false;

    public Stopper() {
        m_stopper = new TalonFX(Constants.Hardware.kStopperId, new CANBus(CANPort.CAN_S0));
        kCANUtil.registerDevice("Stopper", Constants.Hardware.kStopperId, CANUtil.DeviceType.TalonFX, m_stopper);
        s_encoder.setRateWindow(50);
    }

    public void periodic() {
        this.position = s_encoder.getDistance();
        this.switchTriggered = s_switch.get();
    }

    private void set(double speed) {
        m_stopper.setThrottle(-speed);
    }
    private void stop() {
        m_stopper.stopMotor();
    }
    private void reset() {
        s_encoder.reset();
        mechanismPIDController.reset();
    }

    private void home() {
        if (!switchTriggered) {
            this.set(0.4);
        } else {
            this.stop();
            this.reset();
        }
    }

    private void extend() {
        this.set(mechanismPIDController.calculate(this.position, kExtendedPosition));
    }

    
}
