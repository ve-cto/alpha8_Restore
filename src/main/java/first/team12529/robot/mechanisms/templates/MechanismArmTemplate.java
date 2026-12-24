package first.team12529.robot.mechanisms.templates;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert.Level;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.TalonFXSimState;

import first.team12529.robot.util.BetterAlerts;
import first.team12529.robot.util.CANUtil;

public class MechanismArmTemplate implements Mechanism {
    private final CANUtil kCANUtil = CANUtil.getInstance();
    private final BetterAlerts bAlerts = BetterAlerts.getInstance();
    private final DigitalInput s_homeSwitch;
    private final Debouncer f_homeSwitchDebouncer = new Debouncer(0.015);
    private final Voltage homingVoltage = Volts.of(-1.5);

    private final MotionMagicVoltage c_motionMagicvoltage = new MotionMagicVoltage(0);
    private final CoastOut c_coastOut = new CoastOut();
    private final StaticBrake c_staticBrake = new StaticBrake();

    private final String name;
    private final int numMotors;
    private final double inertia;
    private final double gearing;
    private final Distance armLength;
    private final Angle minAngle;
    private final Angle maxAngle;

    private double mMCruise;
    private double mMAcceleration;
    private double mMJerk;

    private final TunableDouble tunablekP;
    private final TunableDouble tunablekI;
    private final TunableDouble tunablekD;
    private final TunableDouble tunablekG;
    private final TunableDouble tunablekS;
    private final TunableDouble tunablekV;
    private final TunableDouble tunablekA;
    private final TunableBoolean tunableApplyGains;

    private volatile Angle angleSetpoint = Rotations.of(0);

    private record deviceEntry(
        String name,
        TalonFX device,
        TalonFXConfiguration config
    ) {}
    private final List<deviceEntry> devices = Collections.synchronizedList(new ArrayList<>());
    
    private record simDeviceEntry(
        TalonFXSimState tfxsim
    ) {}
    private final List<simDeviceEntry> simDevices = Collections.synchronizedList(new ArrayList<>());
    private final SingleJointedArmSim asim;

    /*
    * in this case, the arm starts and is homed at minAngle, probably where a limit switch is.
    */
    public MechanismArmTemplate(String name, int homeSwitchId, int numMotors, double inertia, double gearing, Distance armLength, Angle minAngle, Angle maxAngle) {
        this.name = name;
        this.numMotors = numMotors;
        this.inertia = inertia;
        this.gearing = gearing;
        this.armLength = armLength;
        this.minAngle = minAngle;
        this.maxAngle = maxAngle;

        this.s_homeSwitch = new DigitalInput(homeSwitchId);
        tunablekP = Tunables.addDouble(name + "/kP", 4.0);
        tunablekI = Tunables.addDouble(name + "/kI", 0.25);
        tunablekD = Tunables.addDouble(name + "/kD", 0.0);
        tunablekG = Tunables.addDouble(name + "/kG", 0.015);
        tunablekS = Tunables.addDouble(name + "/kS", 0.0);
        tunablekV = Tunables.addDouble(name + "/kV", 0.0);
        tunablekA = Tunables.addDouble(name + "/kA", 0.0);
        tunableApplyGains = Tunables.addBoolean(name + "/Apply Gains", false);

        if (RobotBase.isSimulation()) {
            DCMotor gearbox = DCMotor.getKrakenX60(numMotors);
            LinearSystem<N2, N1, N2> plant = Models.singleJointedArmFromPhysicalConstants(
                gearbox,
                inertia,
                gearing
            );
            this.asim = new SingleJointedArmSim(plant, gearbox, gearing, armLength.in(Meters), minAngle.in(Radians), maxAngle.in(Radians), true, minAngle.in(Radians));
        } else {
            this.asim = null;
        }
    }

    /**
     * Publish statistics to NetworkTables. 
     * Required to run periodically as debouncing and averaging logic is included in this loop.
     */
    public void telemetrize() {
        f_homeSwitchDebouncer.calculate(getRawHomeSwitch());
        if (tunableApplyGains.getAsBoolean()) {
            tunableApplyGains.set(false);
            setGains(tunablekP.get(), tunablekI.get(), tunablekD.get(), tunablekG.get(), tunablekS.get(), tunablekV.get(), tunablekA.get());
        }

        Telemetry.log(name + "/isAtSetpoint", _isAtSetpoint(Degrees.of(5)));
        Telemetry.log(name + "/getHomeSwitch", getHomeSwitch());
        // Telemetry.log(name + "/setpoint/distanceMeters", getDistanceSetpoint().in(Meters));
        Telemetry.log(name + "/setpoint/angleRotations", getAngleSetpoint().in(Rotations));
        Telemetry.log(name + "/setpoint/angleDegrees", getAngleSetpoint().in(Degrees));
        Telemetry.log(name + "/MotionMagic/cruiseVelocity", mMCruise);
        Telemetry.log(name + "/MotionMagic/acceleration", mMAcceleration);
        Telemetry.log(name + "/MotionMagic/jerk", mMJerk);
        Telemetry.log(name + "/mechanismAngleDegrees", getMechanismAngle().in(Degrees));

        for (deviceEntry entry : devices) {
            Telemetry.log(name + "/Motors/" + entry.name + "/rotorVelocity", entry.device.getVelocity().getValue().times(gearing).in(RotationsPerSecond));
            Telemetry.log(name + "/Motors/" + entry.name + "/rotorPosition", entry.device.getPosition().getValue().times(gearing).in(Rotations));
            Telemetry.log(name + "/Motors/" + entry.name + "/motorVoltage", entry.device.getMotorVoltage().getValue().in(Volts));
            Telemetry.log(name + "/Motors/" + entry.name + "/motorThrottle", entry.device.getThrottle());
            Telemetry.log(name + "/Motors/" + entry.name + "/isRunning", entry.device.getThrottle() != 0);
            Telemetry.log(name + "/Motors/" + entry.name + "/MotionMagic/isRunning", entry.device.getMotionMagicIsRunning().getValue());
            Telemetry.log(name + "/Motors/" + entry.name + "/MotionMagic/activeTrajectoryPosition", Rotations.of(entry.device.getClosedLoopReference().getValue()));
            Telemetry.log(name + "/Motors/" + entry.name + "/MotionMagic/activeTrajectoryVelocity", RotationsPerSecond.of(entry.device.getClosedLoopReferenceSlope().getValue()));
        }
    }
    
    /**
     * Get whether a device of a given (local) ID exists within this Mechanism.
     * @param id ID to check
     * @return True if device exists
     */
    private boolean exists(int id) {
        return id >= 0 && id < devices.size();
    }

    /**
     * Create a new TalonFX object into this Mechanism with given information.
     * @param name Readable device name 
     * @param deviceId CAN ID of device on local bus
     * @param bus CANBus object that device is present on
     * @param invert InvertedValue of the rotational invert of the device
     * @return
     */
    public int addDevice(String name, int deviceId, CANBus bus, InvertedValue invert) {
        int id = devices.size();
        TalonFX device = new TalonFX(deviceId, bus);
        MotorOutputConfigs mconfig = new MotorOutputConfigs().withInverted(invert);

        FeedbackConfigs fconfig = new FeedbackConfigs().withSensorToMechanismRatio(this.gearing).withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor);
        
        deviceEntry entry = new deviceEntry(name, device, new TalonFXConfiguration().withFeedback(fconfig).withMotorOutput(mconfig));
        
        device.getConfigurator().apply(entry.config);
        
        setGains(tunablekP.get(), tunablekI.get(), tunablekD.get(), tunablekG.get(), tunablekS.get(), tunablekV.get(), tunablekA.get());

        devices.add(entry);
        kCANUtil.registerDevice(name, deviceId, bus, CANUtil.DeviceType.TalonFX, devices.get(id).device);
        if (!RobotBase.isReal()) {
            TalonFXSimState tfxsim = device.getSimState();
            simDeviceEntry sEntry = new simDeviceEntry(tfxsim);
            simDevices.add(sEntry);
        }
        return id;
    }

    /**
     * Configure the PID+ gains of the devices in this mechanism.
     * @implNote All devices in this mechanism are configured with this method.
     * @param kP
     * @param kI
     * @param kD
     * @param kG
     * @param kS
     * @param kV
     * @param kA
     */
    public void setGains(double kP, double kI, double kD, double kG, double kS, double kV, double kA) {
        Slot0Configs gains = new Slot0Configs()
            .withKP(kP)
            .withKI(kI)
            .withKD(kD)
            .withKG(kG)
            .withKS(kS)
            .withKV(kV)
            .withKA(kA)
            .withGravityType(GravityTypeValue.Arm_Cosine);

        applyConfig(config -> config.Slot0 = gains);
    }

    /**
     * Command an angle setpoint of the mechanism relative to the horizontal (where -ive is downwards) using MotionMagic.
     * @param angle Angle setpoint relative to the horizontal.
     */
    private void _goToAngle(Angle angle) {
        overrideSetpoint(angle);
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                entry.device.setControl(c_motionMagicvoltage.withPosition(angle)); // is this changed by SensorToMechanismRatio? can we just do this?
            }
        }
    }

    /**
     * Override the mechanism's angle setpoint with a new value.
     * @param angle New setpoint
     */
    public void overrideSetpoint(Angle angle) {
        this.angleSetpoint = angle;
    }

    /**
     * Return the averaged angle of the mechanism relative to the horizontal.
     * @implNote All motors in this mechanism positions' are averaged and returned in this method. 
     * @return Angle of the mechanism relative to the horizontal.
     */
    public Angle getMechanismAngle() {
        Angle t = Rotations.of(0);
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                t = t.plus(entry.device.getPosition().getValue());
            }
        }
        t = t.div(numMotors);
        
        return t;
    }

    /**
     * Command an angle setpoint of the mechanism relative to the horizontal (where -ive is downwards) using MotionMagic.
     * @param angle Angle setpoint relative to the horizontal.
     * @return Repeating command.
     */
    public Command goToAngle(Supplier<Angle> angle) {
        return run(coroutine -> {
            Supplier<Angle> target = angle;
            if (target.get().lt(minAngle)) {
                target = () -> minAngle;
            }
            if (target.get().gt(maxAngle)) {
                target = () -> maxAngle;
            }

            overrideSetpoint(target.get());

            while (true) {
            // while (!isAtSetpoint(Degrees.of(5)).getAsBoolean()) {
                // Supplier<Angle> target = angle;
                if (target.get().lt(minAngle)) {
                    target = () -> minAngle;
                }
                if (target.get().gt(maxAngle)) {
                    target = () -> maxAngle;
                }

                overrideSetpoint(target.get());
                
                _goToAngle(target.get());
                coroutine.yield();
            }
        }).named(name + ".goToAngle");
    }

    /**
     * Get whether the mechanism's current position is within a tolerance of the mechanism's setpoint.
     * @param tolerance Angle tolerance in both the positive and negative direction.
     * @return Boolean object of whether the mechanism's angle is within tolerance.
     */
    public boolean _isAtSetpoint(Angle tolerance) {
        Angle t = Rotations.of(0);
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                t = t.plus(entry.device.getPosition().getValue());
            }
        }
        t = t.div(numMotors);

        return t.isNear(getAngleSetpoint(), tolerance);
    }

    /**
     * Get whether the mechanism's current position is within a tolerance of the mechanism's setpoint.
     * @param tolerance Angle tolerance in both the positive and negative direction.
     * @return Trigger object of whether the mechanism's angle is within tolerance.
     */
    public Trigger isAtSetpoint(Angle tolerance) {
        return new Trigger(() -> _isAtSetpoint(tolerance));
    }

    /**
     * Get the mechanism's angle setpoint.
     * @return Angle of the mechanism's setpoint relative to the horizontal.
     */
    public Angle getAngleSetpoint() {
        return angleSetpoint;
    }

    /**
     * Command the mechanism to hold its current position using MotionMagic.
     * @return Repeating command.
     */
    public Command hold() {
        return run(coroutine -> {
            Angle holdTarget = getMechanismAngle();
            overrideSetpoint(holdTarget);
            while (true) {
                coroutine.await(goToAngle(() -> holdTarget));
                coroutine.yield();
            }
        }).named(name + ".hold");
    }

    // TODO:
    /**
     * Command the mechanism to home and reset its position.
     * @implNote This command assumes a limit switch is located at the mechanism's minimum angle, defined in this class's constructor.
     * @return Command that ends when either successfully homed, timed out, or with a false home.
     * @implNote If this command is called and the mechanism begins homing, and the limit switch is triggered by some other object that is not connected to the mechanism, homing will terminate and create an Alert.
     */
    public Command home(Time timeout) {
        return run(coroutine -> {
            if (RobotBase.isReal()) {
                Timer timeoutt = Timer.createStarted();
                overrideSetpoint(minAngle);
                while (!(getRawHomeSwitch() || timeoutt.hasElapsed(3))) {
                    synchronized (devices) {
                        for (deviceEntry entry : devices) {
                            entry.device.setVoltage(homingVoltage);
                        }
                    }  
                    coroutine.yield();
                }
                synchronized (devices) {
                        for (deviceEntry entry : devices) {
                            entry.device.setControl(c_staticBrake);
                        }
                    }
                coroutine.wait(Milliseconds.of(100));
                if (getHomeSwitch()) {
                    resetPosition();
                } else {
                    if (timeoutt.hasElapsed(timeout)) {
                        bAlerts.newAlert("MechanismArmTemplate object '" + name + "' attempted homing but could not complete, due to the timeout being elapsed.", Level.HIGH, name + "Alerts");
                        return;
                    }
                    if (!getHomeSwitch()) {
                        bAlerts.newAlert("MechanismArmTemplate object '" + name + "' attempted homing but could not complete, due to the switch being accidentally triggered during homing.", Level.HIGH, name + "Alerts");
                        return;
                    }
                    resetPosition(); // if we get here, then the timeout has NOT elapsed, but the switch IS pressed, therefor gravity or momentum PROBABLY brought the elevator down to the switch.
                    bAlerts.newAlert("MechanismArmTemplate object '" + name + "' attempted homing and succeeded, however with unusual complications. Consult the programmer for more information.", Level.MEDIUM, name + "Alerts");
                    return;
                }
            } else { // simulation
                overrideSetpoint(minAngle);
                resetPosition();
                
            }
        }).named(name + ".home");
    }

    /**
     * Command the mechanism to StaticBrake, naturally counteracting movement.
     * Note that this may not guarantee no movement.
     * @return Repeating command.
     */
    public Command staticBrake() {
        return run(coroutine -> {
            while (true) {
                synchronized (devices) {
                    for (deviceEntry entry : devices) {
                        entry.device.setControl(c_staticBrake);
                    }
            }
        }
        }).named(name + ".staticBrake");
    }

    // TODO: reset setpoint here?
    /**
     * Command the mechanism to CoastOut, removing all power and restrictions to the motors.
     * @return Repeating command.
     */
    public Command coast() {
        return run(coroutine -> {
            while (true) {
                synchronized (devices) {
                    for (deviceEntry entry : devices) {
                        entry.device.setControl(c_coastOut);
                    }
                }
            }
        }).named(name + ".coast");
    }

    /**
     * Reset the mechanism's position to its minimum angle defined in this class's constructor.
     * This is a blocking method as it configures TalonFX objects.
     */
    private void resetPosition() {
        if (RobotBase.isSimulation()) {
            asim.setState(minAngle.in(Radians), 0);
        }
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                entry.device.setPosition(minAngle);
            }
        }
    }

    /**
     * Get whether the mechanism's homing switch is triggered.
     * @return True if the switch is triggered.
     */
    private boolean getRawHomeSwitch() {
        return s_homeSwitch.get();
    }
    /**
     * Get whether the mechanism's homing switch is triggered after debouncing.
     * @return True if the debounced switch is triggered.
     */
    public boolean getHomeSwitch() {
        return f_homeSwitchDebouncer.calculate(getRawHomeSwitch());
    }

    /**
     * Configure the MotionMagic constants of the devices in this mechanism.
     * @param cruise MotionMagic cruise velocity target. (rps)
     * @param acceleration MotionMagic acceleration target. (rps^2)
     * @param jerk MotionMagic jerk target. (rps^3)
     */
    public void setMotionMagic(double cruise, double acceleration, double jerk) {
        this.mMCruise = cruise;
        this.mMAcceleration = acceleration;
        this.mMJerk = jerk;
        applyConfig(config -> {
            config.MotionMagic.MotionMagicAcceleration = acceleration;
            config.MotionMagic.MotionMagicCruiseVelocity = cruise;
            config.MotionMagic.MotionMagicJerk = jerk;
        });
    }

    //TODO: make sure this doesn't override stuff like motor inversion
    /**
     * Apply a TalonFXConfiguration to all devices in this mechanism.
     * @param update 
     */
    public void applyConfig(Consumer<TalonFXConfiguration> update) {
        synchronized (devices) {
            for (deviceEntry entry : devices) {
                update.accept(entry.config);
                entry.device.getConfigurator().apply(entry.config);
            }
        }
    }

    public void simulationPeriodic() {
        if (RobotBase.isReal()) return;

        if (asim == null || simDevices.isEmpty()) {
            return;
        }

        double totalMotorVoltage = 0.0;
        synchronized (simDevices) {
            for (simDeviceEntry sEntry : simDevices) {
                sEntry.tfxsim.setSupplyVoltage(RobotController.getBatteryVoltage());
                totalMotorVoltage += sEntry.tfxsim.getMotorVoltage();
            }
        }

        asim.setInputVoltage(totalMotorVoltage / simDevices.size());
        asim.update(0.020);

        double mechanismRotations = asim.getAngle() / (2.0 * Math.PI);
        double mechanismRotationsPerSecond = asim.getVelocity() / (2.0 * Math.PI);
        double rotorRotations = mechanismRotations * gearing;
        double rotorRotationsPerSecond = mechanismRotationsPerSecond * gearing;

        synchronized (simDevices) {
            for (simDeviceEntry sEntry : simDevices) {
                sEntry.tfxsim.setRawRotorPosition(rotorRotations);
                sEntry.tfxsim.setRotorVelocity(rotorRotationsPerSecond);
            }
        }
    }
}
