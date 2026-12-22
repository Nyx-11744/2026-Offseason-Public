package frc.robot.config;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rectangle2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.measure.Distance;
import frc.robot.utils.MiscUtils;

/**
 * Centralised field geometry constants for the 2026 game.
 *
 * <p>All positions are in WPILib field coordinates (blue-alliance origin). Measurements are
 * converted to metres internally.
 *
 * @see <a href= "https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf">2026
 *     Game Manual</a>
 */
public class FieldConfig {

  // ─── Field Dimensions ────────────────────────────────────────────────
  public static final Distance FIELD_LENGTH = Inches.of(651.22);
  public static final Distance FIELD_WIDTH = Inches.of(317.68);

  public static final Translation2d FIELD_CENTER =
      new Translation2d(FIELD_LENGTH.in(Meters) / 2.0, FIELD_WIDTH.in(Meters) / 2.0);

  // ─── Hub (scoring goal) ──────────────────────────────────────────────
  public static class Hub {
    public static final Distance HUB_HEIGHT = Inches.of(72);

    public static final Translation2d BLUE_HUB =
        new Translation2d(Inches.of(182.11).in(Meters), Inches.of(158.84).in(Meters));
    public static final Translation2d RED_HUB =
        new Translation2d(Inches.of(469.11).in(Meters), Inches.of(158.84).in(Meters));

    /** 2 ft × 2 ft exclusion / scoring zone around each hub. */
    public static final Rectangle2d BLUE_HUB_ZONE =
        new Rectangle2d(new Pose2d(BLUE_HUB, new Rotation2d()), Feet.of(2), Feet.of(2));

    public static final Rectangle2d RED_HUB_ZONE =
        new Rectangle2d(new Pose2d(RED_HUB, new Rotation2d()), Feet.of(2), Feet.of(2));
  }

  // ─── Alliance Zones (half of the field) ──────────────────────────────
  public static class AllianceZones {
    /** Blue alliance zone: left half of the field (x = 0 → field center). */
    public static final Rectangle2d BLUE_ZONE =
        new Rectangle2d(
            new Translation2d(0, 0),
            new Translation2d(FIELD_LENGTH.in(Meters) / 2.0, FIELD_WIDTH.in(Meters)));

    /** Red alliance zone: right half of the field (x = field center → field length). */
    public static final Rectangle2d RED_ZONE =
        new Rectangle2d(
            new Translation2d(FIELD_LENGTH.in(Meters) / 2.0, 0),
            new Translation2d(FIELD_LENGTH.in(Meters), FIELD_WIDTH.in(Meters)));
  }

  // ─── Bumps ───────────────────────────────────────────────────────────
  public static class Bumps {
    /** Red bump farther from the red alliance depot. */
    public static final Rectangle2d RED_BUMP_FAR =
        new Rectangle2d(
            new Translation2d(Meters.of(12.525).in(Meters), Meters.of(6.055).in(Meters)),
            new Translation2d(Meters.of(11.390).in(Meters), Meters.of(5.025).in(Meters)));

    /** Red bump closest to the red alliance depot. */
    public static final Rectangle2d RED_BUMP_NEAR =
        new Rectangle2d(
            new Translation2d(Meters.of(12.525).in(Meters), Meters.of(3.0).in(Meters)),
            new Translation2d(Meters.of(11.390).in(Meters), Meters.of(2.030).in(Meters)));

    /** Blue bump closest to the blue alliance depot. */
    public static final Rectangle2d BLUE_BUMP_NEAR =
        new Rectangle2d(
            new Translation2d(Meters.of(5.195).in(Meters), Meters.of(6.055).in(Meters)),
            new Translation2d(Meters.of(3.975).in(Meters), Meters.of(5.025).in(Meters)));

    /** Blue bump farthest from the blue alliance depot. */
    public static final Rectangle2d BLUE_BUMP_FAR =
        new Rectangle2d(
            new Translation2d(Meters.of(5.195).in(Meters), Meters.of(3.0).in(Meters)),
            new Translation2d(Meters.of(3.975).in(Meters), Meters.of(2.030).in(Meters)));

    public static final Rectangle2d[] ALL_BUMPS = {
      RED_BUMP_FAR, RED_BUMP_NEAR, BLUE_BUMP_NEAR, BLUE_BUMP_FAR
    };
  }

  // ─── Trenches ────────────────────────────────────────────────────────
  public static class Trenches {
    public static final Rectangle2d BLUE_TRENCH =
        new Rectangle2d(
            new Translation2d(Inches.of(156.61).in(Meters), Inches.of(49.84).in(Meters)),
            new Translation2d(Inches.of(207.61).in(Meters), Inches.of(267.85).in(Meters)));

    public static final Rectangle2d RED_TRENCH =
        new Rectangle2d(
            new Translation2d(Inches.of(443.61).in(Meters), Inches.of(49.84).in(Meters)),
            new Translation2d(Inches.of(494.61).in(Meters), Inches.of(267.85).in(Meters)));

    public static final Rectangle2d[] ALL_TRENCHES = {BLUE_TRENCH, RED_TRENCH};
  }

  // ─── Score Zones ─────────────────────────────────────────────────────
  public static class ScoreZones {
    public static final Rectangle2d BLUE_SCORE_ZONE =
        new Rectangle2d(
            new Translation2d(0, 0),
            new Translation2d(Inches.of(207.61).in(Meters), Inches.of(267.85).in(Meters)));

    public static final Rectangle2d RED_SCORE_ZONE =
        new Rectangle2d(
            new Translation2d(Inches.of(443.61).in(Meters), Inches.of(49.84).in(Meters)),
            new Translation2d(FIELD_LENGTH.in(Meters), FIELD_WIDTH.in(Meters)));

    public static final Rectangle2d[] ALL_SCORE_ZONES = {BLUE_SCORE_ZONE, RED_SCORE_ZONE};
  }

  // ─── Pass Targets ────────────────────────────────────────────────────
  public static class PassTargets {
    public static final Translation2d BLUE_LOWER =
        new Translation2d(Inches.of(91.05).in(Meters), Inches.of(50).in(Meters));
    public static final Translation2d BLUE_UPPER =
        new Translation2d(Inches.of(91.05).in(Meters), Inches.of(267.69).in(Meters));

    public static final Translation2d RED_LOWER =
        new Translation2d(Inches.of(560.15).in(Meters), Inches.of(50).in(Meters));
    public static final Translation2d RED_UPPER =
        new Translation2d(Inches.of(560.15).in(Meters), Inches.of(267.69).in(Meters));

    public static final Translation2d[] BLUE_TARGETS = {BLUE_LOWER, BLUE_UPPER};
    public static final Translation2d[] RED_TARGETS = {RED_LOWER, RED_UPPER};
  }

  // ─── Utility Methods ─────────────────────────────────────────────────

  /**
   * Check whether a translation falls inside any of the given zones.
   *
   * @param translation the robot's field position
   * @param zones array of Rectangle2d zones to check
   * @return true if the translation is inside at least one zone
   */
  public static boolean isInsideAnyZone(Translation2d translation, Rectangle2d[] zones) {
    for (Rectangle2d zone : zones) {
      if (zone.contains(translation)) {
        return true;
      }
    }
    return false;
  }

  /**
   * Check whether a translation falls inside any of the given zones.
   *
   * @param translation the robot's field position
   * @param zones array of Rectangle2d zones to check
   * @return true if the translation is inside at least one zone
   */
  public static boolean isInsideAnyZone(
      Translation2d translation, Rectangle2d[] zones, Distance margin) {
    for (Rectangle2d zone : zones) {
      Distance d = zone.getMeasureDistance(translation);

      if (d.lte(margin)) {
        return true;
      }
    }
    return false;
  }

  /**
   * @return the alliance hub Translation2d for the current alliance.
   */
  public static Translation2d getAllianceHubTarget() {
    return MiscUtils.isRedAlliance() ? Hub.RED_HUB : Hub.BLUE_HUB;
  }

  /**
   * @return the hub height in metres.
   */
  public static double getHubHeightMeters() {
    return Hub.HUB_HEIGHT.in(Meters);
  }

  /**
   * @return true if the translation is inside the robot's own alliance zone.
   */
  public static boolean isInAllianceZone(Translation2d translation) {
    if (MiscUtils.isRedAlliance()) {
      return AllianceZones.RED_ZONE.contains(translation);
    } else {
      return AllianceZones.BLUE_ZONE.contains(translation);
    }
  }

  /**
   * @return true if the translation is inside the robot's own alliance zone.
   */
  public static boolean isInScoreZone(Translation2d translation) {
    if (MiscUtils.isRedAlliance()) {
      return ScoreZones.RED_SCORE_ZONE.contains(translation);
    } else {
      return ScoreZones.BLUE_SCORE_ZONE.contains(translation);
    }
  }

  /**
   * @return the two pass targets for the current alliance.
   */
  public static Translation2d[] getAlliancePassTargets() {
    return MiscUtils.isRedAlliance() ? PassTargets.RED_TARGETS : PassTargets.BLUE_TARGETS;
  }

  /**
   * @return the pass target that is closer to the given position.
   */
  public static Translation2d getCloserPassTarget(Translation2d robotPosition) {
    Translation2d[] targets = getAlliancePassTargets();
    double d0 = robotPosition.getDistance(targets[0]);
    double d1 = robotPosition.getDistance(targets[1]);
    return d0 <= d1 ? targets[0] : targets[1];
  }
}
