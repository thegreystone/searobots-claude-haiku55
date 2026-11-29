package se.hirt.searobots.sub.haiku55;

/**
 * Angle and speed helpers shared by the submarine and the torpedo.
 * <p>
 * Headings and bearings are radians measured clockwise from north (positive Y), as in the SeaRobots
 * API. Depths are negative metres.
 */
final class Geo {

	static final double TWO_PI = 2.0 * Math.PI;

	private Geo() {
	}

	/** Wraps an angle into [0, 2 pi). */
	static double wrap(double radians) {
		double a = radians % TWO_PI;
		return a < 0 ? a + TWO_PI : a;
	}

	/**
	 * Signed smallest turn from {@code from} to {@code to}, in (-pi, pi]. Positive means clockwise
	 * (to starboard).
	 */
	static double signedTurn(double from, double to) {
		double d = wrap(to - from);
		return d > Math.PI ? d - TWO_PI : d;
	}

	/** Absolute bearing from one point to another, in [0, 2 pi). */
	static double bearing(double fromX, double fromY, double toX, double toY) {
		return wrap(Math.atan2(toX - fromX, toY - fromY));
	}

	/**
	 * Throttle that gives roughly the requested water speed. Measured speed on this hull follows
	 * about {@code maxSpeed * sqrt(throttle)}, so the throttle is the square of the speed ratio.
	 */
	static double throttleForSpeed(double metresPerSecond, double maxSpeed) {
		double ratio = Math.clamp(metresPerSecond / maxSpeed, 0.0, 1.0);
		return ratio * ratio;
	}
}
