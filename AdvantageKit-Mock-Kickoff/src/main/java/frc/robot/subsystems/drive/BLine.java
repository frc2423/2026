package frc.robot.subsystems.drive;

// import java.nio.file.Path;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.NTHelper;
import frc.robot.lib.BLine.*;

public class BLine {

  Drive drive;
  FollowPath.Builder pathBuilder;

  public BLine(Drive drive) {
    this.drive = drive;

    Path.setDefaultGlobalConstraints(
        new Path.DefaultGlobalConstraints(4.5, 12.0, 540, 860, 0.03, 2.0, 0.2)); // 540, 860,
    pathBuilder =
        new FollowPath.Builder(
            drive,
            drive::getPose,
            drive::getChassisSpeeds,
            drive::runVelocity,
            new PIDController(5.0, 0.0, 0.0),
            new PIDController(3.0, 0.0, 0.0),
            new PIDController(2.0, 0.0, 0.0)); // .withDefaultShouldFlip();
    // .withPoseReset(drive::resetOdometry);

    FollowPath.setDoubleLoggingConsumer(
        pair -> {
          // NTHelper.setDouble("somekey", 0);
          NTHelper.setDouble("/bline/double/" + pair.getFirst(), pair.getSecond());
        });

    FollowPath.setBooleanLoggingConsumer(
        pair -> {
          NTHelper.setBoolean("/bline/boolean/" + pair.getFirst(), pair.getSecond());
        });

    FollowPath.setPoseLoggingConsumer(
        pair -> {
          NTHelper.setPose("/bline/pose/" + pair.getFirst(), pair.getSecond());
        });

    FollowPath.setTranslationListLoggingConsumer(
        pair -> {
          Translation2d[] blineTranslations = pair.getSecond();
          Translation2d[] translations = new Translation2d[pair.getSecond().length + 1];
          translations[0] = drive.getPose().getTranslation();
          for (int i = 0; i < blineTranslations.length; i++) {
            translations[i + 1] = blineTranslations[i];
          }
          NTHelper.setTranslationArray("/bline/translationList/" + pair.getFirst(), translations);
        });
  }

  public Command getAutoCommandFromName(String name) {
    switch (name) {
      default:
        break;
    }

    return Commands.none();
  }
  ;

  private Command followCommand1() {

    Path startingGoFoward =
        new Path(
            // new Path.Waypoint(new Translation2d(0, 0), new Rotation2d(0)),
            // new Path.Waypoint(new Translation2d(1.0, 4), new Rotation2d(0)),
            // new Path.Waypoint(new Translation2d(3, 0.5), new Rotation2d(0)),
            new Path.Waypoint(new Translation2d(2, 1), new Rotation2d(Math.PI)));

    // startingGoFoward.setElement(0,
    // new Path.Waypoint(new Translation2d(drive.getPose().getX(),
    // drive.getPose().getY()),
    // new Rotation2d(0)));

    Command followCommand = pathBuilder.build(startingGoFoward);

    return followCommand;
  }

  private Command followCommand2() {
    Path startingGoFoward =
        new Path(new Path.Waypoint(new Translation2d(3, 1), new Rotation2d(Math.PI)));

    Command followCommand2 = pathBuilder.build(startingGoFoward);

    return followCommand2;
  }

  private Command followCommandOdometryTest() {
    Path forwardAndBack =
        new Path(
            new Path.Waypoint(new Translation2d(0.0, 0.0), Rotation2d.fromDegrees(0)),
            new Path.TranslationTarget(new Translation2d(1.0, 0.0)),
            new Path.TranslationTarget(new Translation2d(0.0, 0.0)));

    Command followCommand2 = pathBuilder.build(forwardAndBack);

    return followCommand2;
  }
}
