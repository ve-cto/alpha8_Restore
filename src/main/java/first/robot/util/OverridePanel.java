package first.robot.util;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID.RumbleType;

import first.robot.Constants;

public class OverridePanel implements Mechanism {
    @Override
    public boolean controllableDuringDisabled() {
        return true;
    }
    private BetterAlerts bAlerts = BetterAlerts.getInstance();
    
    public CommandXboxController controller = new CommandXboxController(Constants.Controller.kOperatorControllerPort);
    
    public OverridePanel() {}

    public static final OverridePanel instance = new OverridePanel();
    public static OverridePanel getInstance() {
        return instance;
    }

	public Command report(int status) {
		return Command.noRequirements(coroutine -> {
			controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, (double) status / 255.0);
		}).named("OverridePanel.report");
    }
    
    public Command report(int status, double brightness) {
		return Command.noRequirements(coroutine -> {
			while (true) {
                controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, brightness);
				controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, (double) status / 255.0);
				coroutine.wait(Seconds.of(3));
				coroutine.yield();
			}
		}).named("OverridePanel.report");
	}
}
