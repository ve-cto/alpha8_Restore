// MIT License
//
// Copyright (c) 2026 - FRC 12529 (Lucas Fletcher)
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

package first.robot.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.hardware.TalonFX;

import first.robot.Constants;
import first.robot.util.CANUtil;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Voltage;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;
import org.wpilib.telemetry.Telemetry;

public class Intake implements Mechanism {
    private CANUtil kCANUtil = CANUtil.getInstance(); 
    private CANBus canbus = new CANBus(CANPort.CAN_S0);
    private TalonFX m_intake = new TalonFX(Constants.Hardware.kIntakeId, new CANBus(CANPort.CAN_S0));
    private boolean running = false;

    public Intake() {
        kCANUtil.registerDevice("Feeder", Constants.Hardware.kIntakeId, canbus, CANUtil.DeviceType.TalonFX, m_intake);
    }

    public void periodic() {
        Telemetry.log("Intake/running", running);
        Telemetry.log("Intake/motorVelocity", m_intake.getVelocity().getValue().in(RotationsPerSecond));
        Telemetry.log("Intake/motorPosition", m_intake.getPosition().getValue().in(Rotations));
        Telemetry.log("Intake/motorVoltage", m_intake.getMotorVoltage().getValue().in(Volts));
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
            running = false;
            while (true) {
                coast();
                coroutine.yield();
            }
        }).named("Intake.stop");
    }
    
    public Command runPercentage(DoubleSupplier percentage) {
        return run(coroutine -> {
            running = true;
            while (true) {
                run(percentage.getAsDouble());
                coroutine.yield();
            }
        }).named("Intake.runPercentage");
    }

    public Command runVoltage(Supplier<Voltage> volt) {
        return run(coroutine -> {
            running = true;
            while (true) {
                run(volt.get());
                coroutine.yield();
            }
        }).whenExited(() -> running = false).named("Intake.runVoltage");
    }
}
