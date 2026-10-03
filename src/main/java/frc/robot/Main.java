package frc.robot;

import org.wpilib.framework.RobotBase; // keep whatever import VS Code accepted

public final class Main {
  private Main() {}

  public static void main(String... args) {
    RobotBase.startRobot(Robot::new);
  }
}