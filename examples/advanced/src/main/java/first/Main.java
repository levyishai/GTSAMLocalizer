package first;

import first.robot.Robot;
import org.wpilib.framework.RobotBase;

/**
 * Starts the robot program. Nothing else belongs here.
 */
public final class Main {
    private Main() {
    }

    public static void main(String... args) {
        RobotBase.startRobot(Robot::new);
    }
}
