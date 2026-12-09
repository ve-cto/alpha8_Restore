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
