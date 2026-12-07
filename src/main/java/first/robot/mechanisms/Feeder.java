package first.robot.mechanisms;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;

import first.robot.Constants;
import first.robot.util.CANUtil;

public class Feeder implements Mechanism {
    private final CANUtil kCANUtil = CANUtil.getInstance();
    
    private final TalonFX m_feeder;

    public Feeder() {
        m_feeder = new TalonFX(Constants.Hardware.kFeederSPXId, new CANBus(CANPort.CAN_S0));
        kCANUtil.registerDevice("Feeder", Constants.Hardware.kFeederSPXId, CANUtil.DeviceType.TalonFX, m_feeder);
    }

    public void periodic() {}

    private void run(double speed) {
        m_feeder.setThrottle(speed);
    }
    private void run(Voltage volt) {
        m_feeder.setVoltage(volt);
    }
    private void stop() {
        m_feeder.stopMotor();
    }
    private void feed() {
        m_feeder.setThrottle(Constants.Feeder.kFeedSpeed);
    }

    public Command feedCommand() {
        return run(coroutine -> {
            while (true) {
                feed();
                coroutine.yield();
            }
        }).named("Feeder.feedCommand");
    }

    public Command idle() {
        return run(coroutine -> {
            while (true) {
                stop();
                coroutine.yield();
            }
        }).named("Feeder.idle");
    }
}
