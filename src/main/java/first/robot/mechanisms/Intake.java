package first.robot.mechanisms;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import java.util.stream.DoubleStream;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.hardware.TalonFX;

import first.robot.Constants;
import first.robot.util.CANUtil;

public class Intake implements Mechanism {
    private CANUtil kCANUtil = CANUtil.getInstance(); 
    private TalonFX m_intake = new TalonFX(Constants.Hardware.kIntakeId, new CANBus(CANPort.CAN_S0));

    public Intake() {
        kCANUtil.registerDevice("Feeder", Constants.Hardware.kIntakeId, CANUtil.DeviceType.TalonFX, m_intake);
    }

    public void periodic() {

    }

    private void run(double percentage) {
        m_intake.setThrottle(percentage);
    }

    private void run(Voltage volt) {
        m_intake.setVoltage(volt);
    }

    public void coast() {
        m_intake.setControl(new CoastOut());
    }

    public Command stop() {
        return run(coroutine -> {
            while (true) {
                coast();
                coroutine.yield();
            }
        }).named("Intake.stop");
    }
    
    public Command runPercentage(DoubleSupplier percentage) {
        return run(coroutine -> {
            while (true) {
                run(percentage.getAsDouble());
                coroutine.yield();
            }
        }).named("Intake.runPercentage");
    }

    public Command runVoltage(Supplier<Voltage> volt) {
        return run(coroutine -> {
            while (true) {
                run(volt.get());
                coroutine.yield();
            }
        }).named("Intake.runVoltage");
    }
}
