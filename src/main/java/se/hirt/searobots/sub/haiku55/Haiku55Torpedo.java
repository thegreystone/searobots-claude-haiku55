package se.hirt.searobots.sub.haiku55;

import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoInput;
import se.hirt.searobots.api.TorpedoLaunchContext;
import se.hirt.searobots.api.TorpedoOutput;
import se.hirt.searobots.api.Vec3;

/**
 * Torpedo controller for {@link Haiku55Submarine}.
 * <p>
 * The launching submarine gives it one line of mission data: the target's last position, depth and
 * velocity, as {@code x,y,z,vx,vy}. The torpedo then:
 * <ol>
 * <li>solves a constant-speed intercept against that target, so it leads a moving submarine
 * instead of chasing its tail;</li>
 * <li>pings with its own active sonar whenever it is ready, and takes only the return that agrees
 * with the target estimate (never simply the strongest echo, which is often our own boat);</li>
 * <li>steers with rudder and stern planes, keeping clear of the seabed and of the surface.</li>
 * </ol>
 */
public final class Haiku55Torpedo implements TorpedoController {

	/** Design run speed of the torpedo; used for the intercept while it still has fuel. */
	private static final double RUN_SPEED = 23.0;
	private static final double MAX_INTERCEPT_SECONDS = 120.0;

	private static final double CLEARANCE = 35.0;
	private static final double SURFACE_LIMIT = -12.0;
	private static final double DEEPEST_LIMIT = -500.0;

	private static final double FULL_RUDDER_ERROR = Math.toRadians(25.0);
	private static final double YAW_DAMPING = 4.0;
	private static final double MAX_PITCH = Math.toRadians(35.0);
	private static final double FULL_PITCH_ERROR = Math.toRadians(15.0);
	private static final double PITCH_DAMPING = 2.0;
	private static final double MIN_HORIZONTAL_FOR_PITCH = 60.0;

	/** A return only counts when it lies this close to the target, plus what the target could cover since launch. */
	private static final double GATE_BASE_METRES = 900.0;
	private static final double TARGET_SPEED_LIMIT = 15.0;

	private TerrainMap terrain;
	private double tickHz = 50.0;
	private long launchTick = -1;
	private boolean hasTarget;
	private double targetX;
	private double targetY;
	private double targetZ = -200.0;
	private double targetVx;
	private double targetVy;

	@Override
	public void onLaunch(TorpedoLaunchContext context) {
		terrain = context.terrain();
		tickHz = context.config().tickRateHz();
		parseMission(context.missionData());
	}

	@Override
	public void onTick(TorpedoInput input, TorpedoOutput output) {
		Pose self = input.self();
		Vec3 p = self.position();

		// Full throttle keeps the torpedo fast enough to steer.
		output.setThrottle(1.0);

		if (launchTick < 0) {
			launchTick = input.tick();
		}

		// 1. A return that agrees with where the target should be beats the launch estimate.
		SonarContact ret = returnNearTarget(input, p);
		if (ret != null && ret.range() > 0) {
			targetX = p.x() + ret.range() * Math.sin(ret.bearing());
			targetY = p.y() + ret.range() * Math.cos(ret.bearing());
			if (Double.isFinite(ret.estimatedDepth())) {
				targetZ = ret.estimatedDepth();
			}
			if (Double.isFinite(ret.estimatedHeading()) && ret.estimatedSpeed() >= 0) {
				targetVx = ret.estimatedSpeed() * Math.sin(ret.estimatedHeading());
				targetVy = ret.estimatedSpeed() * Math.cos(ret.estimatedHeading());
			}
			hasTarget = true;
		}

		// 2. Ping whenever the sonar is ready. The torpedo is already loud and the return is the only
		//    thing that corrects a launch solution that drifts with the target's track.
		if (input.activeSonarCooldownTicks() == 0) {
			output.activeSonarPing();
		}

		if (!hasTarget) {
			output.setRudder(0.0);
			output.setSternPlanes(0.0);
			return;
		}

		// 3. Intercept: aim where the target will be when we get there.
		double speed = input.fuelRemaining() > 0 ? RUN_SPEED : Math.max(input.speed(), 1.0);
		double[] aim = intercept(p.x(), p.y(), speed);
		double aimX = aim[0];
		double aimY = aim[1];
		output.publishTarget(aimX, aimY, targetZ);

		// 4. Steer toward the aim point, and hold a depth that clears the seabed.
		double heading = Geo.bearing(p.x(), p.y(), aimX, aimY);
		double yawRate = input.velocity().angular().z();
		double rudder = Math.clamp(Geo.signedTurn(self.heading(), heading) / FULL_RUDDER_ERROR
				- YAW_DAMPING * yawRate, -1.0, 1.0);

		double goalZ = safeDepth(p, heading, targetZ);
		double horizontal = Math.max(Math.hypot(aimX - p.x(), aimY - p.y()), MIN_HORIZONTAL_FOR_PITCH);
		double desiredPitch = Math.clamp(Math.atan2(goalZ - p.z(), horizontal), -MAX_PITCH, MAX_PITCH);
		double pitchRate = input.velocity().angular().y();
		double sternPlanes = Math.clamp((desiredPitch - self.pitch()) / FULL_PITCH_ERROR - PITCH_DAMPING * pitchRate,
				-1.0, 1.0);

		output.setRudder(rudder);
		output.setSternPlanes(sternPlanes);
	}

	/** Reads {@code x,y,z,vx,vy}. Missing fields keep their defaults; a bad field disables aiming. */
	private void parseMission(String data) {
		if (data == null || data.isBlank()) {
			return;
		}
		String[] parts = data.split(",");
		if (parts.length < 2) {
			return;
		}
		try {
			double x = Double.parseDouble(parts[0].trim());
			double y = Double.parseDouble(parts[1].trim());
			double z = parts.length >= 3 ? Double.parseDouble(parts[2].trim()) : targetZ;
			double vx = parts.length >= 4 ? Double.parseDouble(parts[3].trim()) : 0.0;
			double vy = parts.length >= 5 ? Double.parseDouble(parts[4].trim()) : 0.0;
			if (Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(z)) {
				targetX = x;
				targetY = y;
				targetZ = z;
				targetVx = Double.isFinite(vx) ? vx : 0.0;
				targetVy = Double.isFinite(vy) ? vy : 0.0;
				hasTarget = true;
			}
		} catch (NumberFormatException ignored) {
			hasTarget = false;
		}
	}

	/**
	 * Constant-speed intercept of the target, which moves at (targetVx, targetVy). Solves
	 * {@code |D + V t| = s t} for the earliest positive time {@code t}, then returns the target's
	 * position at that time.
	 */
	private double[] intercept(double px, double py, double s) {
		double dx = targetX - px;
		double dy = targetY - py;
		double a = targetVx * targetVx + targetVy * targetVy - s * s;
		double b = 2.0 * (dx * targetVx + dy * targetVy);
		double c = dx * dx + dy * dy;

		double t = 0.0;
		if (Math.abs(a) < 1e-9) {
			if (b < 0) {
				t = -c / b;
			}
		} else {
			double disc = b * b - 4.0 * a * c;
			if (disc >= 0) {
				double sq = Math.sqrt(disc);
				double t1 = (-b - sq) / (2.0 * a);
				double t2 = (-b + sq) / (2.0 * a);
				double lo = Math.min(t1, t2);
				double hi = Math.max(t1, t2);
				t = lo > 0 ? lo : (hi > 0 ? hi : 0.0);
			}
		}
		t = Math.clamp(t, 0.0, MAX_INTERCEPT_SECONDS);
		return new double[] {targetX + targetVx * t, targetY + targetVy * t};
	}

	/** The wanted depth, lifted if needed to clear the seabed under us and ahead. */
	private double safeDepth(Vec3 p, double heading, double wantedZ) {
		if (terrain == null) {
			return Math.min(wantedZ, SURFACE_LIMIT);
		}
		double floorHere = terrain.elevationAt(p.x(), p.y());
		double floorAhead = terrain.elevationAt(p.x() + Math.sin(heading) * 150.0,
				p.y() + Math.cos(heading) * 150.0);
		double floor = Math.max(floorHere, floorAhead);
		return Math.clamp(Math.max(wantedZ, floor + CLEARANCE), DEEPEST_LIMIT, SURFACE_LIMIT);
	}

	/**
	 * The active return that lies closest to the current target estimate, provided it is inside the
	 * gate. The strongest echo is not used: our own boat sits near us just after launch and echoes
	 * loudest, and a torpedo that chases it circles forever.
	 */
	private SonarContact returnNearTarget(TorpedoInput input, Vec3 p) {
		if (!hasTarget) {
			// No mission point to gate on: the strongest non-torpedo echo is all we have.
			SonarContact strongest = null;
			for (SonarContact c : input.activeSonarReturns()) {
				if (c.classification() != SonarContact.Classification.TORPEDO
						&& (strongest == null || c.signalExcess() > strongest.signalExcess())) {
					strongest = c;
				}
			}
			return strongest;
		}
		double elapsedSeconds = (input.tick() - launchTick) / tickHz;
		double gate = GATE_BASE_METRES + TARGET_SPEED_LIMIT * Math.max(0.0, elapsedSeconds);
		SonarContact best = null;
		double bestMiss = gate;
		for (SonarContact c : input.activeSonarReturns()) {
			if (c.classification() == SonarContact.Classification.TORPEDO || !(c.range() > 0)) {
				continue;
			}
			double x = p.x() + c.range() * Math.sin(c.bearing());
			double y = p.y() + c.range() * Math.cos(c.bearing());
			double miss = Math.hypot(x - targetX, y - targetY);
			if (miss <= bestMiss) {
				bestMiss = miss;
				best = c;
			}
		}
		return best;
	}
}
