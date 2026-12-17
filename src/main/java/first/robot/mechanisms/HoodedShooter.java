package first.robot.mechanisms;

import static org.wpilib.units.Units.Degrees;

import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.units.measure.Angle;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import first.robot.Constants;
import first.robot.util.CANUtil;

public class HoodedShooter implements Mechanism {
    private final CANUtil kCANUtil = CANUtil.getInstance();
    private TalonFX m_hood = new TalonFX(Constants.Hardware.kHoodId, new CANBus(CANPort.CAN_S0));
    private DigitalInput s_endstop = new DigitalInput(Constants.Hardware.kHoodEndstopId); 

    private PositionVoltage c_position = new PositionVoltage(Degrees.of(45));

    public HoodedShooter() {
        kCANUtil.registerDevice("Hood", Constants.Hardware.kHoodId, CANUtil.DeviceType.TalonFX, m_hood);
        
    }

    public Angle getAngle() {
        return m_hood.getPosition().getValue();
    }
    public boolean getEndstop() {
        return s_endstop.get();
    }
    private StatusCode applyRequest(ControlRequest req) {
        return m_hood.setControl(req);
    }

    public Command gotoAngle(Supplier<Angle> angle) {
        return run(coroutine -> {
            while (true) {
                applyRequest(c_position.withPosition(angle.get()));
                coroutine.yield();
            }
        }).named("HoodedShooter.gotoAngle");
    }

    public Command home() {
        return run(coroutine -> {
            boolean t = false;
        while (!t) {
                while (!getEndstop()) {
                    
                    coroutine.yield();
                }

                if (getEndstop()) {
                    
                    
                    coroutine.yield();
                }
                
                coroutine.yield();
            }
        }).named("HoodedShooter.home");
    }
}
