package frc.robot.subsystems;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.hardware.rotation.Encoder;
import org.wpilib.drivers.motor.PWMSparkMax;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import frc.robot.subsystems.drive.Drive;
import frc.robot.generated.TunerConstants;


import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Simple PWM linear-actuator controller.
 *
 * Features:
 * - Open-loop PWM control via {@link org.wpilib.hardware.servo.Servo} (0.0..1.0).
 * - Optional position feedback via a {@link DoubleSupplier} that returns position in centimeters.
 * - Convenience command factories (one-shot and wait-until-on-target when feedback is present).
 *
 * Notes / assumptions:
 * - If you provide a feedback supplier, it must return the actuator position in the same
 *   units as the min/max meters passed to the constructor (meters by convention here).
 * - If no feedback supplier is provided, commands are open-loop (they issue a PWM setpoint
 *   but cannot detect when the mechanism is on-target).
 */
public class Hood extends SubsystemBase {
  private final PWMSparkMax actuator;
  private final PWMSparkMax actuator2;

  // Last commanded value (-1..1) used to estimate position when feedback is absent
  private double lastCommanded = 0.0;
  private boolean isUppies = false;
  private boolean isDownies = false;
  private boolean isDistanceControl = false;
  private double lowest = -0.72;
  private double highest = 0.5;

  /**
   * Create an open-loop linear actuator controller on the given PWM channel.
   *
   * @param pwmChannel PWM channel for the actuator (port number)
   */

  public Hood() {
    this.actuator = new PWMSparkMax(TunerConstants.Hood1PWMChannel);
    this.actuator2 = new PWMSparkMax(TunerConstants.Hood2PWMChannel);
  }

  public void setPosition(double position) {
    double v = Math.clamp(position, lowest, highest);
    actuator.setThrottle(v);
    actuator2.setThrottle(v);
    lastCommanded = v;
  }

  public void uppies() {
    isUppies = true;
    isDownies = false;
  }

  public void downies() {
    isDownies = true;
    isUppies = false;
  }

  public void neutral() {
    isUppies = false;
    isDownies = false;
  }

  public void distanceControl() {
    isDistanceControl = true;
  }

  public void stopDistanceControl() {
    isDistanceControl = false;
  }
  
  public double getPositionCentimeters() {
    // PWMSparkMax doesn't provide position feedback. Return last commanded value as an
    // estimate (units are motor output, not centimeters) to preserve callers.
    return lastCommanded;
  }

  public void getSettings(Drive drive) {
        ShooterInterpolation interpolation = new ShooterInterpolation();
        double[] settings = interpolation.getSettings(drive);
        double hood = settings[1];
        setPosition(hood);
        Logger.recordOutput("Hood/InterpolatedHood", hood);
    }
  
  public Command autoHood(Drive drive) {
    return Commands.run(() -> getSettings(drive), this);
  }

  public Command setPositionCommand(double position) {
    return Commands.runOnce(() -> setPosition(position), this);
  }

  public Command up() {
    return Commands.run(() -> uppies(), this);
  }

  public Command down() {
    return Commands.run(() -> downies(), this);
  }

  public Command neutralCommand() {
    return Commands.run(() -> neutral(), this);
  }

  public Command goFlat() {
    return Commands.runOnce(() -> setPosition(lowest), this);
  }

  /*public Command activateDistanceControl() {
    return Commands.runOnce(() -> distanceControl());
  } 

  public Command stopDistanceControlCommand() {
    return Commands.runOnce(() -> stopDistanceControl());
  } */

@Override
  public void periodic() {
    //System.out.println(lastCommanded);
    if (isUppies) {
      lastCommanded += 0.005;
      setPosition(lastCommanded);
    } else if (isDownies) {
      lastCommanded -= 0.005;
      setPosition(lastCommanded);
    }

    /* if (isDistanceControl) {
      final Translation2d blueHopper = new Translation2d(4.623, 4.01);
      double distance = Math.hypot((blueHopper.minus(drive.getPose().getTranslation())).getX(), (blueHopper.minus(drive.getPose().getTranslation())).getY());
      //Logger.recordOutput("Hood/DistanceToHopper", distance);
      lastCommanded = distance / 7; 
      setPosition(lastCommanded); // Example scaling factor
    } */

    Logger.recordOutput("Hood/Position", lastCommanded);

  }

}
