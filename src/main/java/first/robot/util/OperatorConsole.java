package first.robot.util;

import static org.wpilib.units.Units.Seconds;

import java.util.function.DoubleSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.CommandNiDsPS4Controller;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.util.Alert.Level;

import first.robot.Constants;

public class OperatorConsole implements Mechanism {
    @Override
    public boolean controllableDuringDisabled() {
        return true;
    }
    private BetterAlerts bAlerts = BetterAlerts.getInstance();
    
    public CommandGamepad controller = new CommandGamepad(Constants.Controller.kOperatorControllerPort);
    
    private final int alertConsoleDisconnected = bAlerts.newAlert("Operator console is disconnected from the Driver Station. Team E-Stop button will not function, and mechanism overrides will be disabled.", Level.MEDIUM, "OperatorConsole");
    public OperatorConsole() {
        bAlerts.setAlert(alertConsoleDisconnected, false);
    }

    public void periodic() {
        bAlerts.setAlert(alertConsoleDisconnected, controller.getHID().isConnected() ? false : true);
    }

    public static final OperatorConsole instance = new OperatorConsole();
    public static OperatorConsole getInstance() {
        return instance;
    }

	public Command report(int status) {
		return run(coroutine -> {
            while (true) {
                controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, (double) status / 255.0);
                coroutine.wait(Seconds.of(3));
            }
		}).named("OverridePanel.report");
    }
    
    public Command report(int status, double brightness) {
		return run(coroutine -> {
			while (true) {
                controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, brightness);
				controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, (double) status / 255.0);
				coroutine.wait(Seconds.of(3));
			}
		}).named("OverridePanel.report");
	}

    public Trigger switch1() {
        return controller.faceLeft();
    }
    public Trigger switch2() {
        return controller.faceDown();
    }
    public Trigger switch3() {
        return controller.faceRight();
    }
    public Trigger switch4() {
        return controller.faceUp();
    }
    public Trigger switch5() {
        return controller.leftBumper();
    }
    public Trigger switch6() {
        return controller.rightBumper();
    }
    public Trigger switch7() {
        return controller.leftStick();
    }
    public Trigger switch8() {
        return controller.rightStick();
    }
    public DoubleSupplier axis1() {
        return () -> controller.getLeftTrigger();
    }
    public DoubleSupplier axis2() {
        return () -> controller.getRightTrigger();
    }
}
