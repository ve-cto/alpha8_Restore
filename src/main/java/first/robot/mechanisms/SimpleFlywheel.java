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

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.TalonFXSimState;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.util.Alert.Level;

import first.robot.util.BetterAlerts;
import first.robot.util.CANUtil;

import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;
import org.wpilib.telemetry.Telemetry;

public class SimpleFlywheel implements Mechanism {
    private CANUtil kCANUtil = CANUtil.getInstance();
    private BetterAlerts bAlerts = BetterAlerts.getInstance(); 

    private record deviceEntry(
        String name,
        TalonFX device,
        double ratio
    ) {}
    private final List<deviceEntry> devices = Collections.synchronizedList(new ArrayList<>());
    
    private record simDeviceEntry(
        FlywheelSim fwsim,
        TalonFXSimState tfxsim,
        double ratio
    ) {}
    private final List<simDeviceEntry> simDevices = Collections.synchronizedList(new ArrayList<>());

    private final VelocityVoltage c_velocityVoltage = new VelocityVoltage(0).withSlot(0);
    private final CoastOut c_coastOut = new CoastOut();

    private AngularVelocity mechanismVelocitySetpoint = RotationsPerSecond.of(0);

    private LinearFilter mechanismVelocityFilter = LinearFilter.movingAverage(5);
    private AngularVelocity mechanismVelocityFilteredValue = RotationsPerSecond.of(0);
    // private int alertMechanismVelocityId = -1; 

    public SimpleFlywheel() {
        // alertMechanismVelocityId = bAlerts.newAlert("", Level.LOW, "SimpleFlywheel");
    }
   
    public void periodic() {
        mechanismVelocityFilteredValue = RotationsPerSecond.of(mechanismVelocityFilter.calculate(getUnfilteredMechanismVelocity().in(RotationsPerSecond)));

        Telemetry.log("SimpleFlywheel/mechanismVelocityFiltered", mechanismVelocityFilteredValue.in(RotationsPerSecond));
        Telemetry.log("SimpleFlywheel/mechanismVelocitySetpoint", mechanismVelocitySetpoint.in(RotationsPerSecond));
        Telemetry.log("SimpleFlywheel/atSetpoint", isAtSetpoint(RotationsPerSecond.of(5)).getAsBoolean());

        synchronized (devices) {
            for (deviceEntry device : devices) {
                String prefix = "SimpleFlywheel/" + device.name;
                Telemetry.log(prefix + "/motorVelocity", device.device.getVelocity().getValue().in(RotationsPerSecond));
                Telemetry.log(prefix + "/motorPosition", device.device.getPosition().getValue().in(Rotations));
                Telemetry.log(prefix + "/motorVoltage", device.device.getMotorVoltage().getValue().in(Volts));
            }
        }
    }
    
    private boolean exists(int id) {
        return id >= 0 && id < devices.size();
    }

    public int addDevice(String name, int deviceId, CANBus bus, InvertedValue invert, double ratio) {
        int id = devices.size();
        TalonFX device = new TalonFX(deviceId, bus);
        MotorOutputConfigs config = new MotorOutputConfigs().withInverted(invert);
        device.getConfigurator().apply(config);
        deviceEntry entry = new deviceEntry(name, device, ratio);
        devices.add(entry);
        if (RobotBase.isSimulation()) {
            simDeviceEntry sEntry = new simDeviceEntry(
                new FlywheelSim(Models.flywheelFromPhysicalConstants(DCMotor.getKrakenX60(1), 0.004, ratio), 
                DCMotor.getKrakenX60(1)), device.getSimState(),
                ratio
            );
            simDevices.add(sEntry);
        }
        kCANUtil.registerDevice(name, deviceId, bus, CANUtil.DeviceType.TalonFX, devices.get(id).device);
        return id;
    }

    public StatusCode setGains(int id, double kP, double kI, double kD, double kS, double kV) {
        return applySlot0Configs(id, new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKV(kV).withKS(kS));
    }
    public void setGains(double kP, double kI, double kD, double kS, double kV) {
        Slot0Configs config = new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKV(kV).withKS(kS);
        for (int i = 0; i < devices.size(); i++) {
            applySlot0Configs(i, config);
        }
    }

    private StatusCode applySlot0Configs(int id, Slot0Configs config) {
        StatusCode status = devices.get(id).device.getConfigurator().apply(config);
        if (!status.isOK()) {
            bAlerts.newAlert(
                String.format("Device '%s' (ID %s, CANBus %s) has reported abnormal StatusCode %s during configuration. Timestamp: %s", devices.get(id).name, devices.get(id).device.getDeviceID(), devices.get(id).device.getNetwork().toString(), status.name(), Timer.getMonotonicTimestamp()), 
                Level.HIGH, 
                "CANAlerts");
        }
        return status;
    }

    private boolean setMechanismVelocityP(AngularVelocity vel) {
        synchronized (devices) {
            for (deviceEntry device : devices) {
                StatusCode status = device.device.setControl(c_velocityVoltage.withVelocity(vel.times(device.ratio)));
                if (status.isError()) {
                    // TODO: handle errors, out of range error
                }
            }
        }
        mechanismVelocitySetpoint = vel;
        return true;
    }
    
    private boolean stopMotors() {
        synchronized (devices) {
            for (deviceEntry device : devices) {
                StatusCode status = device.device.setControl(c_coastOut);
                if (status.isError()) {
                    // TODO: handle errors
                }
            }
        }
        mechanismVelocitySetpoint = RotationsPerSecond.of(0);
        return true;
    }

    public Command setMechanismVelocity(Supplier<AngularVelocity> velocity) {
        return run(coroutine -> {
            while (true) {
                setMechanismVelocityP(velocity.get());
                // bAlerts.setAlertContents(alertMechanismVelocityId, velocity.get().toLongString());
                coroutine.yield();
            }
        }).named("SimpleFlywheel.setMechanismVelocity");
    }

    public Command stop() {
        return run(coroutine -> {
            while (true) {
                stopMotors();
                coroutine.yield();
            }
        }).named("SimpleFlywheel.stop");
    }
    
    public AngularVelocity getMotorVelocity(int id) {
        return devices.get(id).device.getVelocity().getValue();
    }

    public AngularVelocity getUnfilteredMechanismVelocity() {
        if (exists(0)) return devices.get(0).device.getVelocity().getValue().div(devices.get(0).ratio);
        return RotationsPerSecond.of(0);
    }

    public AngularVelocity getMechanismVelocity() {
        return mechanismVelocityFilteredValue;
    }

    public AngularVelocity getMechanismVelocitySetpoint() {
        return mechanismVelocitySetpoint;
    }

    public Trigger isAtSetpoint(AngularVelocity tolerance) {
        return new Trigger(() -> getMechanismVelocity().isNear(getMechanismVelocitySetpoint(), tolerance));
    }

    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

    public void simulationPeriodic() {
        if (!RobotBase.isSimulation()) return;
        synchronized (simDevices) {
            for (simDeviceEntry simDevice : simDevices) {
                simDevice.tfxsim.setSupplyVoltage(RobotController.getBatteryVoltage());
                simDevice.fwsim.setInputVoltage(simDevice.tfxsim.getMotorVoltage());
                simDevice.fwsim.update(0.02);
                simDevice.tfxsim.setRotorVelocity(RadiansPerSecond.of(simDevice.fwsim.getAngularVelocity()));
            }
        }
    }
}
