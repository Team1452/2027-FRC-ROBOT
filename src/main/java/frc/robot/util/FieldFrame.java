package frc.robot.util;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public final class FieldFrame {
  public static final double L = 16.54; // field length (m), set to your game's value
  public static final double W = 8.07;  // field width (m), set to your game's value

  private static final Rotation2d HALF_TURN = new Rotation2d(Math.PI);

  /** Old corner-origin pose -> new center-origin pose (180° flip). */
  public static Pose2d toNew(Pose2d p) {
    return new Pose2d(
        L / 2.0 - p.getX(),
        W / 2.0 - p.getY(),
        p.getRotation().plus(HALF_TURN));
  }

  /** New center-origin pose -> old corner-origin pose (the transform is its own inverse). */
  public static Pose2d toOld(Pose2d p) {
    return new Pose2d(
        L / 2.0 - p.getX(),
        W / 2.0 - p.getY(),
        p.getRotation().plus(HALF_TURN));
  }

  private FieldFrame() {}
}