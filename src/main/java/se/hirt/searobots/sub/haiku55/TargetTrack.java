package se.hirt.searobots.sub.haiku55;

import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.Vec3;

/**
 * Our own picture of the enemy submarine, built only from the public sonar fields.
 * <p>
 * A <em>fix</em> is a position we trust: an active return (precise range and depth), or a passive
 * contact whose engine range solution has settled. Bearing-only contacts are remembered separately
 * so the submarine can turn toward them without pretending to know where they are. Velocity comes
 * from the engine's TMA heading and speed when those are available, and is used to predict the
 * target forward between fixes.
 */
final class TargetTrack {

	/** Seconds after which a position fix is too old to attack on. */
	static final double FIX_TIMEOUT_SECONDS = 90.0;

	/** Time constant of the confidence decay between fixes. */
	private static final double QUALITY_DECAY_SECONDS = 120.0;

	/** A silence longer than this starts a new bearing, not a continuation of the old one. */
	private static final double CONTACT_GAP_SECONDS = 5.0;

	private static final double ACTIVE_FIX_QUALITY = 0.9;
	private static final double MIN_PASSIVE_QUALITY = 0.3;
	private static final double MAX_PASSIVE_RANGE_UNCERTAINTY = 0.5;
	private static final double MIN_HEADING_QUALITY = 0.4;

	/**
	 * A contact this close is our own boat or one of our torpedoes (a fresh launch sits in the
	 * tube, right on top of us), not the enemy.
	 */
	private static final double MIN_FIX_RANGE = 300.0;

	/** Largest believable passive jump: a base allowance plus what a submarine can cover. */
	private static final double JUMP_BASE_METRES = 1_200.0;
	private static final double JUMP_RATE_METRES_PER_SECOND = 20.0;

	private boolean hasFix;
	private double fixX;
	private double fixY;
	private double fixTime;
	private double fixQuality;
	private double velX;
	private double velY;
	private double depth = Double.NaN;

	private boolean hasBearing;
	private double bearing;
	private double bearingTime;
	private double bearingStart;

	/** Feeds one submarine contact observed at {@code now} seconds into the match. */
	void observe(Vec3 self, SonarContact contact, double now) {
		if (!hasBearing || now - bearingTime > CONTACT_GAP_SECONDS) {
			bearingStart = now;
		}
		hasBearing = true;
		bearing = contact.bearing();
		bearingTime = now;

		double range = contact.range();
		if (!(range > 0) || !Double.isFinite(range)) {
			return;
		}
		boolean active = contact.isActive();
		boolean usable = active
				|| (contact.solutionQuality() >= MIN_PASSIVE_QUALITY
						&& contact.rangeUncertainty() < MAX_PASSIVE_RANGE_UNCERTAINTY * range
						&& contact.classification() != SonarContact.Classification.UNKNOWN);
		if (!usable) {
			return;
		}

		// Remove the vertical part of the slant range when the engine knows the target's depth.
		double horizontal = range;
		if (Double.isFinite(contact.estimatedDepth())) {
			double dz = self.z() - contact.estimatedDepth();
			horizontal = Math.sqrt(Math.max(0.0, range * range - dz * dz));
		}
		if (horizontal < MIN_FIX_RANGE) {
			return;
		}
		double candidateX = self.x() + horizontal * Math.sin(contact.bearing());
		double candidateY = self.y() + horizontal * Math.cos(contact.bearing());

		// A passive fix that jumps further than a submarine could have moved is a bad solution.
		if (!active && hasFix && now - fixTime < FIX_TIMEOUT_SECONDS) {
			double jump = Math.hypot(candidateX - predictX(now), candidateY - predictY(now));
			if (jump > JUMP_BASE_METRES + JUMP_RATE_METRES_PER_SECOND * (now - fixTime)) {
				return;
			}
		}

		if (Double.isFinite(contact.estimatedDepth())) {
			depth = contact.estimatedDepth();
		}
		hasFix = true;
		fixX = candidateX;
		fixY = candidateY;
		fixTime = now;
		fixQuality = contact.isActive() ? ACTIVE_FIX_QUALITY : contact.solutionQuality();

		if (Double.isFinite(contact.estimatedHeading()) && contact.estimatedSpeed() >= 0
				&& contact.solutionQuality() >= MIN_HEADING_QUALITY) {
			velX = contact.estimatedSpeed() * Math.sin(contact.estimatedHeading());
			velY = contact.estimatedSpeed() * Math.cos(contact.estimatedHeading());
		}
	}

	boolean hasFreshFix(double now) {
		return hasFix && now - fixTime <= FIX_TIMEOUT_SECONDS;
	}

	boolean hasFreshBearing(double now, double seconds) {
		return hasBearing && now - bearingTime <= seconds;
	}

	/** Predicted target x at absolute match time {@code t}, from the last fix. */
	double predictX(double t) {
		return fixX + velX * (t - fixTime);
	}

	/** Predicted target y at absolute match time {@code t}, from the last fix. */
	double predictY(double t) {
		return fixY + velY * (t - fixTime);
	}

	/** Seconds since the last position fix, or infinity when there has never been one. */
	double fixAge(double now) {
		return hasFix ? now - fixTime : Double.POSITIVE_INFINITY;
	}

	/** Confidence in the current fix, 0 to 1, decaying as the fix ages. */
	double quality(double now) {
		return hasFix ? fixQuality * Math.exp(-(now - fixTime) / QUALITY_DECAY_SECONDS) : 0.0;
	}

	/** Depth of the target when a ping has told us, otherwise the fallback. */
	double depthOr(double fallback) {
		return Double.isFinite(depth) ? depth : fallback;
	}

	/** Most recent absolute bearing to the target, radians. */
	double bearing() {
		return bearing;
	}

	/** When the current, unbroken run of bearings to the target began. */
	double bearingSince() {
		return bearingStart;
	}

	double velX() {
		return velX;
	}

	double velY() {
		return velY;
	}

	double speed() {
		return Math.hypot(velX, velY);
	}

	/** Estimated target heading, or NaN when the engine has not resolved one. */
	double headingOrNaN() {
		return speed() > 0.05 ? Geo.wrap(Math.atan2(velX, velY)) : Double.NaN;
	}
}
