package first.team12529.robot.commands;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.math.geometry.Translation2d;

import first.team12529.robot.Robot;
import first.team12529.robot.util.TrajectoryCalculator;

public class ShootAtTarget implements Command {
    private final Robot robot;
    private final Supplier<Translation2d> target;
    private final TrajectoryCalculator trajectoryCalculator = new TrajectoryCalculator();
    private final DoubleSupplier velX;
    private final DoubleSupplier velY;

    private volatile TrajectoryCalculator.ShotSolution solution;

    public ShootAtTarget(Robot robot, Supplier<Translation2d> target, DoubleSupplier velX, DoubleSupplier velY) {
        this.robot = robot;
        this.target = target;
        this.velX = velX;
        this.velY = velY;
    }

    @Override
    public Set<Mechanism> requirements() {
        return Set.of(robot.m_shooter, robot.m_stopper, robot.m_feeder, robot.m_hood, robot.m_intake, robot.m_drivetrain);
    }

    @Override
    public String name() {
        return "ShootAtTarget";
    }
    
    @Override
    public void run(Coroutine coroutine) {
        
        Trigger ready = robot.m_shooter.isAtSetpoint(RotationsPerSecond.of(3))
            .and(robot.m_hood.isAtSetpoint(Degrees.of(5)));
        
        // bind these commands to the ready trigger, note that this trigger and these bindings are destroyed when the command exits so the commands dont activate when this supercommand is not running   
        ready.whileTrue(robot.m_stopper.retract())
            .whileTrue(robot.m_feeder.feed());
        ready.whileFalse(robot.m_stopper.extend())
            .whileFalse(robot.m_feeder.coast());

        solution = trajectoryCalculator.getHoodShooter(robot.m_drivetrain.getStateCopy(), target.get());

        coroutine.fork(
            robot.m_shooter.setMechanismVelocity(() -> solution.shooterSpeed()),
            robot.m_hood.gotoMechanismAngle(() -> solution.hoodAngle()),
            robot.m_drivetrain.pointToTranslation2d(() -> solution.virtualTarget(), velX, velY),
            robot.m_intake.setAllVoltage(() -> Volts.of(8))
        );

        // continously update solution variable, as it is volatile it changes the values presented to the mechanisms as doublesuppliers without having to rerun their set methods
        // and since the stopper and feeder are bound to a trigger, we don't have to manually update them in here either
        while (true) {
            solution = trajectoryCalculator.getHoodShooter(robot.m_drivetrain.getStateCopy(), target.get());
            coroutine.yield();
        }
    }
}
