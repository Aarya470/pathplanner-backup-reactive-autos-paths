package com.mercury1089.reactivepathing;

import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

/**
 * Pathfind to a pose, like PathPlanner, with two backups so a button never leaves the robot sitting
 * still:
 *
 * <ul>
 *   <li>Closer than {@link #STRAIGHT_DISTANCE}, PathPlanner's pathfinding ends at once without
 *       moving. Instead, drive a short straight path there.
 *   <li>Next to the field walls, PathPlanner's pathfinder sometimes finds no route at all, and
 *       then waits forever. If the robot hasn't started moving after {@link #STUCK_SECONDS}, drive
 *       a straight path there instead. (A straight path doesn't go around anything.)
 * </ul>
 */
class PathfindOrStraightCommand extends Command {
  /** Closer than this, drive straight there, in meters */
  static final double STRAIGHT_DISTANCE = 0.5;

  /** If the robot hasn't moved after this long, the pathfinder is stuck, in seconds */
  static final double STUCK_SECONDS = 1.0;

  /** Moving less than this counts as not moving, in meters */
  static final double NOT_MOVED_DISTANCE = 0.02;

  /** Close enough to count as there, in meters */
  static final double ARRIVED_DISTANCE = 0.02;

  private final Pose2d goal;
  private final PathConstraints constraints;
  private final double endSpeed;
  private Command current;
  private boolean straight;
  private Translation2d startPosition;
  private double startTime;

  PathfindOrStraightCommand(Pose2d goal, PathConstraints constraints, double endSpeed) {
    this.goal = goal;
    this.constraints = constraints;
    this.endSpeed = endSpeed;
    addRequirements(ReactivePathing.driveSubsystems);
  }

  @Override
  public void initialize() {
    startPosition = here();
    startTime = Timer.getFPGATimestamp();
    straight = false;
    if (startPosition.getDistance(goal.getTranslation()) < STRAIGHT_DISTANCE) {
      startStraight();
    } else {
      current = ReactivePathing.plainPathfindToPose(goal, constraints, endSpeed);
      current.initialize();
    }
  }

  @Override
  public void execute() {
    if (current == null) {
      return;
    }
    boolean waitedTooLong = Timer.getFPGATimestamp() - startTime >= STUCK_SECONDS;
    if (!straight && waitedTooLong && here().getDistance(startPosition) < NOT_MOVED_DISTANCE) {
      current.end(true); // the pathfinder found no route
      startStraight();
      if (current == null) {
        return;
      }
    }
    current.execute();
  }

  @Override
  public boolean isFinished() {
    return current == null || current.isFinished();
  }

  @Override
  public void end(boolean interrupted) {
    if (current != null) {
      current.end(interrupted);
      current = null;
    }
  }

  /** Drive a straight path from here to the goal. Nothing to drive if we are already there. */
  private void startStraight() {
    straight = true;
    Translation2d from = here();
    Translation2d to = goal.getTranslation();
    if (from.getDistance(to) < ARRIVED_DISTANCE) {
      current = null;
      return;
    }
    Rotation2d direction = to.minus(from).getAngle();
    PathPlannerPath path =
        new PathPlannerPath(
            PathPlannerPath.waypointsFromPoses(new Pose2d(from, direction), new Pose2d(to, direction)),
            constraints,
            null,
            new GoalEndState(endSpeed, goal.getRotation()));
    path.preventFlipping = true; // already a real field position
    current = ReactivePathing.followPath(path);
    current.initialize();
  }

  private static Translation2d here() {
    return ReactivePathing.robotPose.get().getTranslation();
  }

  /** For tests: true once it is driving a straight path */
  boolean isDrivingStraight() {
    return straight;
  }
}
