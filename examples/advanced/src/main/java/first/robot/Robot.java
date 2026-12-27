package first.robot;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.framework.TimedRobot;

public class Robot extends TimedRobot {
    private final RobotContainer robotContainer = new RobotContainer();

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
        robotContainer.updateLocalization();
    }

    @Override
    public void autonomousStart() {
        robotContainer.resetPoseForAutonomous();
    }

    @Override
    public void simulationPeriodic() {
        robotContainer.updateSimulation();
    }
}
