package frc.robot.oi;

import edu.wpi.first.wpilibj2.command.button.Trigger;

public interface DriverControls {
  /** Forward/back stick (up is negative). */
  public double getMovement();

  /** Left/right strafe stick (left is negative). */
  public double getForward();

  public double getStrafe();

  public double getTurn();

  /** Rotation stick (left is negative). */
  public double getRotation();

  /** Button that re-zeros which way "forward" is. */
  public Trigger zeroHeading();

  public Trigger intake();

  public Trigger shooter();
}
