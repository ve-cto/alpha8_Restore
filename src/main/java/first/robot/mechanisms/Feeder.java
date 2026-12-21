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

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;

import first.robot.Constants;
import first.robot.util.CANUtil;

public class Feeder implements Mechanism {
    private final CANUtil kCANUtil = CANUtil.getInstance();
    
    private final TalonFX m_feeder;

    private boolean feeding = false;

    public Feeder() {
        m_feeder = new TalonFX(Constants.Hardware.kFeederSPXId, new CANBus(CANPort.CAN_S0));
        kCANUtil.registerDevice("Feeder", Constants.Hardware.kFeederSPXId, new CANBus(CANPort.CAN_S0), CANUtil.DeviceType.TalonFX, m_feeder);
    }

    public void periodic() {
        Telemetry.log("Feeder/feeding", feeding);
        Telemetry.log("Feeder/motorVelocity", m_feeder.getVelocity().getValue().in(RotationsPerSecond));
        Telemetry.log("Feeder/motorPosition", m_feeder.getPosition().getValue().in(Rotations));
        Telemetry.log("Feeder/motorVoltage", m_feeder.getMotorVoltage().getValue().in(Volts));
    }

    private void run(double speed) {
        m_feeder.setThrottle(speed);
    }
    private void run(Voltage volt) {
        m_feeder.setVoltage(volt);
    }
    private void stopMotor() {
        m_feeder.stopMotor();
    }

    public Command feedCommand() {
        return run(coroutine -> {
            feeding = true;
            while (true) {
                run(Constants.Feeder.kFeedVoltage);
                coroutine.yield();
            }
        }).whenExited(() -> feeding = false).named("Feeder.feedCommand");
    }

    public Command stop() {
        return run(coroutine -> {
            feeding = false;
            while (true) {
                stopMotor();
                coroutine.yield();
            }
        }).named("Feeder.stop");
    }
}
