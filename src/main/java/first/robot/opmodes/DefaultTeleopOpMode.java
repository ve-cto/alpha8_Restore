package first.robot.opmodes;

import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.PeriodicOpMode;

import first.robot.Constants;
import first.robot.Robot;

public class DefaultTeleopOpMode extends PeriodicOpMode {
    private final Robot robot;
    private CommandXboxController primaryJoystick = new CommandXboxController(Constants.Controller.kDriverControllerPort);

    private Trigger t_enabled = new Trigger(() -> RobotState.isEnabled());
    public DefaultTeleopOpMode(Robot robot) {
        this.robot = robot;

        t_enabled
            .onTrue(null)
            .onFalse(null);
    }
}