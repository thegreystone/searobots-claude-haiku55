package se.hirt.searobots.sub.haiku55;

import se.hirt.searobots.api.ContactEstimate;
import se.hirt.searobots.api.ExplosionEvent;
import se.hirt.searobots.api.FiringSolution;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.MatchResult;
import se.hirt.searobots.api.PathPlanner;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.StrategicWaypoint;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.SubmarineState;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoLaunchCommand;
import se.hirt.searobots.api.Vec3;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Haiku 5.5 submarine: a clean-room SeaRobots controller.
 * <p>
 * Each tick it picks one behaviour, in priority order:
 * <ol>
 * <li><b>EVADE</b>: a torpedo is heard, or we have just fired. Run directly away from its bearing
 * at full speed for as long as the threat is fresh.</li>
 * <li><b>ATTACK</b>: a trusted fix on a submarine. Steer at it, launch a salvo when it is inside the
 * firing envelope and roughly ahead; open the range if it is too close. (OPEN is the too-close
 * case.)</li>
 * <li><b>INVESTIGATE</b>: only a bearing to a submarine. Zig-zag across the bearing so the engine can
 * solve range, and ping once for a fix when the bearing has held for a while.</li>
 * <li><b>NAV / PATROL</b>: mandatory objectives first, otherwise a slow listening patrol round the
 * battle area.</li>
 * </ol>
 * Whatever the behaviour, {@link #applySafety} keeps the boat inside the battle area and off the
 * seabed, and {@link #steer} turns the chosen heading, depth and speed into actuator commands.
 */
public final class Haiku55Submarine implements SubmarineController {

	// Depth envelope, metres (negative = below the surface). Rated depth is -400, crush depth -700.
	private static final double CRUISE_DEPTH = -200.0;
	private static final double EVADE_DEPTH = -260.0;
	private static final double DEEPEST_DEPTH = -330.0;
	private static final double SHALLOWEST_DEPTH = -25.0;
	private static final double FLOOR_CLEARANCE = 30.0;
	private static final double EVADE_FLOOR_CLEARANCE = 60.0;
	private static final double LOOKAHEAD_METRES = 500.0;
	private static final double LOOKAHEAD_STEP = 100.0;

	// Speeds, metres per second.
	private static final double SEARCH_SPEED = 5.0;
	private static final double INVESTIGATE_SPEED = 7.0;
	private static final double ATTACK_FAR_SPEED = 9.0;
	private static final double ATTACK_CLOSE_SPEED = 6.0;
	private static final double EVADE_SPEED = 15.0;
	private static final double NAV_SPEED_DEFAULT = 8.0;

	// Patrol and navigation.
	private static final int PATROL_POINTS = 6;
	private static final double PATROL_RADIUS = 3_500.0;
	private static final double WAYPOINT_ARRIVAL = 300.0;
	private static final double ROUTE_TURN_RADIUS = 250.0;
	private static final double ROUTE_DEPTH_RATIO = 0.25;
	private static final double BOUNDARY_MARGIN = 900.0;

	// Evasion hold after the last torpedo return. 60 s beat 150 s on four of five held-out seeds.
	private static final double THREAT_HOLD_SECONDS = 60.0;
	private static final double INVESTIGATE_SECONDS = 60.0;

	// Investigation: zig-zag across the bearing, because passive range needs our own manoeuvre.
	private static final double ZIG_LEG_SECONDS = 90.0;
	private static final double ZIG_OFFSET_DEGREES = 60.0;
	private static final double INVESTIGATE_PING_AFTER_SECONDS = 30.0;
	private static final double PING_GAP_SECONDS = 30.0;

	// Weapons.
	private static final double FIRE_MIN_RANGE = 600.0;
	private static final double FIRE_MAX_RANGE = 4_000.0;
	// The hull turns at only about 1 degree a second, so demanding a tight alignment rarely pays.
	// The torpedo steers onto its own intercept from the tube, so a rough heading is enough.
	private static final double FIRE_ALIGN = Math.toRadians(25.0);
	private static final double FIRE_QUALITY = 0.4;
	private static final long FIRE_GAP_TICKS = 500;
	private static final double FUSE_RADIUS = 12.0;
	private static final double PING_MAX_RANGE = 4_000.0;
	private static final double PING_BELOW_QUALITY = 0.6;
	private static final double SCOOT_SECONDS = 0.0;
	/** Longest time a torpedo can run (fuel is 240 s); a safety cap on the own-torpedo count. */
	private static final double OWN_TORPEDO_MAX_SECONDS = 250.0;
	private static final double OPEN_TURN_DEGREES = 120.0;

	// Control gains (see steer).
	private static final double RUDDER_FULL_ERROR = Math.toRadians(30.0);
	private static final double YAW_DAMPING = 6.0;
	private static final double PITCH_FULL_ERROR = Math.toRadians(10.0);
	private static final double PITCH_DAMPING = 3.0;
	private static final double MAX_PITCH = Math.toRadians(15.0);
	private static final double DEPTH_ERROR_PER_RADIAN = 150.0;
	private static final double NEUTRAL_BALLAST = 0.5;

	/** What one tick wants the boat to do. */
	private record Helm(double heading, double depth, double speed, String status) {
	}

	private MatchConfig config;
	private TerrainMap terrain;
	private PathPlanner planner;
	private double tickHz = 50.0;
	private double maxSpeed = 15.0;

	private TargetTrack track = new TargetTrack();
	private double threatBearing = Double.NaN;
	private double threatUntil = Double.NEGATIVE_INFINITY;
	private long lastFireTick = Long.MIN_VALUE / 2;
	private double lastPingSeconds = Double.NEGATIVE_INFINITY;

	/** Our torpedoes still in the water, counted from launches minus our own detonations. */
	private int ownTorpsAlive;
	private int lastTorpsRemaining = -1;
	private double lastOwnLaunchSeconds = Double.NEGATIVE_INFINITY;

	private final List<StrategicWaypoint> objectives = new ArrayList<>();
	private int objectiveIndex;
	private final List<Vec3> patrolPoints = new ArrayList<>();
	private int patrolIndex;
	private List<Vec3> route = List.of();
	private int routeIndex;
	private Vec3 routeGoal;

	@Override
	public String name() {
		return "Haiku 5.5";
	}

	@Override
	public String shortName() {
		return "H5";
	}

	@Override
	public TorpedoController createTorpedoController() {
		return new Haiku55Torpedo();
	}

	@Override
	public void onMatchStart(MatchContext context) {
		config = context.config();
		terrain = context.terrain();
		tickHz = config.tickRateHz();
		maxSpeed = config.maxSubSpeed();
		planner = new PathPlanner(terrain, -90.0, 250.0, 100.0);

		track = new TargetTrack();
		threatBearing = Double.NaN;
		threatUntil = Double.NEGATIVE_INFINITY;
		lastFireTick = Long.MIN_VALUE / 2;
		lastPingSeconds = Double.NEGATIVE_INFINITY;
		ownTorpsAlive = 0;
		lastTorpsRemaining = -1;
		lastOwnLaunchSeconds = Double.NEGATIVE_INFINITY;

		objectiveIndex = 0;
		patrolIndex = 0;
		route = List.of();
		routeIndex = 0;
		routeGoal = null;

		patrolPoints.clear();
		double radius = Math.min(PATROL_RADIUS, config.battleArea().extent() * 0.5);
		for (int i = 0; i < PATROL_POINTS; i++) {
			double angle = i * (2.0 * Math.PI / PATROL_POINTS);
			patrolPoints.add(new Vec3(radius * Math.sin(angle), radius * Math.cos(angle), CRUISE_DEPTH));
		}
	}

	@Override
	public void setObjectives(List<StrategicWaypoint> mandatoryObjectives) {
		objectives.clear();
		if (mandatoryObjectives != null) {
			objectives.addAll(mandatoryObjectives);
		}
		objectiveIndex = 0;
		route = List.of();
		routeGoal = null;
	}

	@Override
	public void onMatchEnd(MatchResult result) {
		// Per-match state is reset in onMatchStart.
	}

	@Override
	public void onTick(SubmarineInput input, SubmarineOutput output) {
		SubmarineState self = input.self();
		Pose pose = self.pose();
		Vec3 p = pose.position();
		long tick = input.tick();
		double now = tick / tickHz;

		// 1. Listen. A torpedo always takes priority over the submarine picture. The engine does not
		// exclude our own torpedoes from our sonar, so while one is in the water a torpedo contact
		// is most likely that one, and we keep to the post-launch scoot rather than evading it.
		trackOwnTorpedoes(input, now);
		SonarContact torpedo = ownTorpsAlive > 0 ? null : strongestTorpedo(input);
		if (torpedo != null) {
			threatBearing = torpedo.bearing();
			threatUntil = now + THREAT_HOLD_SECONDS;
		}
		SonarContact contact = bestSubmarineContact(input);
		if (contact != null) {
			track.observe(p, contact, now);
		}

		// 2. Choose a behaviour.
		Helm helm;
		if (now < threatUntil) {
			helm = evade();
		} else if (track.hasFreshFix(now)) {
			helm = attack(input, output, self, now);
		} else if (track.hasFreshBearing(now, INVESTIGATE_SECONDS)) {
			helm = investigate(input, output, now);
		} else {
			helm = search(p);
		}

		// 3. Keep the boat safe, then steer it.
		steer(self, applySafety(p, helm), output);
	}

	// ── Behaviours ───────────────────────────────────────────────────

	/**
	 * Run directly away from the threat at full speed. Edge-of-area and seabed safety are applied
	 * afterwards by {@link #applySafety}; a run that picks its own safe heading scored worse in
	 * paired batch comparison.
	 */
	private Helm evade() {
		return new Helm(Geo.wrap(threatBearing + Math.PI), EVADE_DEPTH, EVADE_SPEED, "EVADE");
	}

	/**
	 * Only a bearing so far. Zig-zag across it in legs, so the engine's TMA gets the cross-track
	 * geometry it needs for a range. If the bearing has held a while, ping once for a fix.
	 */
	private Helm investigate(SubmarineInput input, SubmarineOutput output, double now) {
		if (input.activeSonarCooldownTicks() == 0 && now - track.bearingSince() >= INVESTIGATE_PING_AFTER_SECONDS
				&& now - lastPingSeconds >= PING_GAP_SECONDS) {
			output.activeSonarPing();
			lastPingSeconds = now;
		}
		double leg = Math.floor(now / ZIG_LEG_SECONDS);
		double side = (leg % 2 == 0) ? 1.0 : -1.0;
		double heading = Geo.wrap(track.bearing() + side * Math.toRadians(ZIG_OFFSET_DEGREES));
		return new Helm(heading, CRUISE_DEPTH, INVESTIGATE_SPEED, "INVESTIGATE");
	}

	/**
	 * Closes on the target, publishes a contact estimate, pings when the solution is poor, and fires
	 * when everything lines up.
	 */
	private Helm attack(SubmarineInput input, SubmarineOutput output, SubmarineState self, double now) {
		Pose pose = self.pose();
		Vec3 p = pose.position();
		long tick = input.tick();
		double quality = track.quality(now);

		// Pure pursuit: steer at where the target is now. Leading the target here swings the aim
		// behind us when it is closing head-on, and the boat turns too slowly to recover. The torpedo
		// does its own intercept from the velocity we hand it.
		double tx = track.predictX(now);
		double ty = track.predictY(now);
		double dist = Math.hypot(tx - p.x(), ty - p.y());
		double bearing = Geo.bearing(p.x(), p.y(), tx, ty);
		double aimBearing = bearing;
		double targetDepth = track.depthOr(CRUISE_DEPTH);

		// The viewer shows the estimate as a ring that grows while we are without a fresh fix.
		double uncertaintyRadius = 300.0 + 15.0 * track.fixAge(now);
		output.publishContactEstimate(new ContactEstimate(tx, ty, quality, quality, uncertaintyRadius,
				track.headingOrNaN(), track.speed(), "enemy"));

		// Ping only when the solution is poor and we are close enough for the return to matter. Each
		// ping hands the enemy a clean fix on us, so keep them rare.
		if (input.activeSonarCooldownTicks() == 0 && now - lastPingSeconds >= PING_GAP_SECONDS
				&& dist < PING_MAX_RANGE && quality < PING_BELOW_QUALITY) {
			output.activeSonarPing();
			lastPingSeconds = now;
		}

		// We steer onto the lead bearing, so line up on it too: the torpedo leaves along our heading
		// and does its own intercept from there.
		boolean inEnvelope = dist >= FIRE_MIN_RANGE && dist <= FIRE_MAX_RANGE;
		boolean aligned = Math.abs(Geo.signedTurn(pose.heading(), aimBearing)) <= FIRE_ALIGN;
		if (inEnvelope && aligned && quality >= FIRE_QUALITY && self.torpedoesRemaining() > 0
				&& tick - lastFireTick >= FIRE_GAP_TICKS) {
			launchSalvo(output, tick, tx, ty, targetDepth, aimBearing, quality);
		}

		// Too close to shoot safely: open the range. A full reversal takes minutes at this turn rate,
		// so turn 120 degrees off the bearing and let the range grow while we come round.
		if (dist < FIRE_MIN_RANGE) {
			return new Helm(Geo.wrap(bearing + Math.toRadians(OPEN_TURN_DEGREES)), CRUISE_DEPTH,
					ATTACK_FAR_SPEED, "OPEN");
		}
		double speed = dist > FIRE_MAX_RANGE ? ATTACK_FAR_SPEED : ATTACK_CLOSE_SPEED;
		String status = String.format(Locale.ROOT, "ATTACK r%.0f q%.2f e%+.0f", dist, quality,
				Math.toDegrees(Geo.signedTurn(pose.heading(), aimBearing)));
		return new Helm(aimBearing, CRUISE_DEPTH, speed, status);
	}

	/**
	 * Counts our torpedoes in the water: a drop in torpedoes remaining is a launch, and an explosion
	 * flagged as ours is a detonation. A cap on the flight time stops a missed detonation from
	 * silencing the threat picture for ever.
	 */
	private void trackOwnTorpedoes(SubmarineInput input, double now) {
		int remaining = input.self().torpedoesRemaining();
		if (lastTorpsRemaining >= 0 && remaining < lastTorpsRemaining) {
			ownTorpsAlive += lastTorpsRemaining - remaining;
			lastOwnLaunchSeconds = now;
		}
		lastTorpsRemaining = remaining;
		for (ExplosionEvent e : input.explosionEvents()) {
			if (e.ownTorpedo() && ownTorpsAlive > 0) {
				ownTorpsAlive--;
			}
		}
		if (ownTorpsAlive > 0 && now - lastOwnLaunchSeconds > OWN_TORPEDO_MAX_SECONDS) {
			ownTorpsAlive = 0;
		}
	}

	private void launchSalvo(SubmarineOutput output, long tick, double tx, double ty, double targetDepth,
			double bearing, double quality) {
		output.publishFiringSolution(new FiringSolution(tx, ty, track.headingOrNaN(), track.speed(), quality));
		// Mission data for the torpedo: target position, depth, and velocity estimate.
		String mission = String.format(Locale.ROOT, "%.1f,%.1f,%.1f,%.2f,%.2f", tx, ty, targetDepth, track.velX(),
				track.velY());
		output.launchTorpedo(new TorpedoLaunchCommand(bearing, 0.0, FUSE_RADIUS, mission));
		lastFireTick = tick;

		// Firing ends any evasion hold: SCOOT_SECONDS of 0 was measured best (a 60 s or 120 s break-away
		// kept the boat running instead of attacking).
		threatBearing = bearing;
		threatUntil = tick / tickHz + SCOOT_SECONDS;
	}

	/**
	 * Mandatory objectives first, in order. Otherwise a slow patrol round the battle area, which
	 * keeps our own noise low so we hear the enemy first.
	 */
	private Helm search(Vec3 p) {
		while (objectiveIndex < objectives.size()) {
			StrategicWaypoint o = objectives.get(objectiveIndex);
			if (horizontalDistance(p, o.x(), o.y()) > o.arrivalRadius()) {
				break;
			}
			objectiveIndex++;
			route = List.of();
			routeGoal = null;
		}

		if (objectiveIndex < objectives.size()) {
			StrategicWaypoint o = objectives.get(objectiveIndex);
			Vec3 goal = new Vec3(o.x(), o.y(), clampDepth(o.preferredDepth()));
			double speed = o.targetSpeed() > 0 ? o.targetSpeed() : NAV_SPEED_DEFAULT;
			return headingToward(p, goal, speed, "NAV");
		}

		Vec3 goal = patrolPoints.get(patrolIndex);
		if (horizontalDistance(p, goal.x(), goal.y()) < WAYPOINT_ARRIVAL) {
			patrolIndex = (patrolIndex + 1) % patrolPoints.size();
			goal = patrolPoints.get(patrolIndex);
		}
		return headingToward(p, goal, SEARCH_SPEED, "PATROL");
	}

	private Helm headingToward(Vec3 p, Vec3 goal, double speed, String status) {
		Vec3 next = nextRoutePoint(p, goal);
		return new Helm(Geo.bearing(p.x(), p.y(), next.x(), next.y()), goal.z(), speed, status);
	}

	/**
	 * Next point on an A* route to {@code goal}. The route is planned once per goal, so the
	 * planner is not run every tick.
	 */
	private Vec3 nextRoutePoint(Vec3 p, Vec3 goal) {
		if (routeGoal == null || Math.hypot(goal.x() - routeGoal.x(), goal.y() - routeGoal.y()) > 1.0
				|| route.isEmpty()) {
			routeGoal = goal;
			List<Vec3> planned = planner.findPath(p.x(), p.y(), goal.x(), goal.y(), goal.z(), ROUTE_DEPTH_RATIO,
					ROUTE_TURN_RADIUS);
			route = planned.isEmpty() ? List.of(goal) : planned;
			routeIndex = 0;
		}
		while (routeIndex < route.size() - 1 && horizontalDistance(p, route.get(routeIndex).x(),
				route.get(routeIndex).y()) < WAYPOINT_ARRIVAL) {
			routeIndex++;
		}
		return route.get(routeIndex);
	}

	// ── Safety ───────────────────────────────────────────────────────

	/**
	 * Turns the chosen heading back toward the middle near the edge of the battle area, picks a
	 * heading with seabed clearance, and lifts the depth to clear any shoal ahead.
	 */
	private Helm applySafety(Vec3 p, Helm helm) {
		double heading;
		if (config.battleArea().distanceToBoundary(p.x(), p.y()) < BOUNDARY_MARGIN) {
			// Leaving the battle area is a forfeit, so near the edge the centre wins over everything.
			heading = Geo.bearing(p.x(), p.y(), 0.0, 0.0);
		} else {
			heading = clearestHeading(p, helm.heading());
		}
		double floor = shallowestFloorAhead(p, heading);
		double clearance = "EVADE".equals(helm.status()) ? EVADE_FLOOR_CLEARANCE : FLOOR_CLEARANCE;
		double depth = Math.max(helm.depth(), floor + clearance);
		return new Helm(heading, clampDepth(depth), helm.speed(), helm.status());
	}

	/**
	 * The requested heading if it keeps us inside the battle area and above the seabed; otherwise
	 * the nearest heading that does, or the centre of the battle area when none does.
	 */
	private double clearestHeading(Vec3 p, double heading) {
		if (isSafeHeading(p, heading)) {
			return heading;
		}
		double[] offsetsDegrees = {20, -20, 40, -40, 60, -60, 90, -90, 120, -120};
		for (double offset : offsetsDegrees) {
			double candidate = Geo.wrap(heading + Math.toRadians(offset));
			if (isSafeHeading(p, candidate)) {
				return candidate;
			}
		}
		return Geo.bearing(p.x(), p.y(), 0.0, 0.0);
	}

	/** True when a run on this heading for a while stays inside the area and clears the seabed. */
	private boolean isSafeHeading(Vec3 p, double heading) {
		double ahead = LOOKAHEAD_METRES;
		double x = p.x() + Math.sin(heading) * ahead;
		double y = p.y() + Math.cos(heading) * ahead;
		boolean inside = config.battleArea().distanceToBoundary(x, y) > BOUNDARY_MARGIN * 0.5;
		return inside && shallowestFloorAhead(p, heading) + FLOOR_CLEARANCE <= SHALLOWEST_DEPTH;
	}

	/** Highest seabed elevation, under us or ahead along the heading. Negative metres, higher is shallower. */
	private double shallowestFloorAhead(Vec3 p, double heading) {
		double sin = Math.sin(heading);
		double cos = Math.cos(heading);
		double shallowest = terrain.elevationAt(p.x(), p.y());
		for (double d = LOOKAHEAD_STEP; d <= LOOKAHEAD_METRES; d += LOOKAHEAD_STEP) {
			shallowest = Math.max(shallowest, terrain.elevationAt(p.x() + sin * d, p.y() + cos * d));
		}
		return shallowest;
	}

	private double clampDepth(double depth) {
		return Math.clamp(depth, DEEPEST_DEPTH, SHALLOWEST_DEPTH);
	}

	// ── Actuators ────────────────────────────────────────────────────

	/**
	 * Proportional-derivative control. Rudder uses heading error and yaw rate; stern planes track a
	 * pitch angle that is itself set from depth error. Ballast stays neutral and the clutch stays in.
	 */
	private void steer(SubmarineState self, Helm helm, SubmarineOutput output) {
		Pose pose = self.pose();
		double yawRate = self.velocity().angular().z();
		double rudder = Math.clamp(Geo.signedTurn(pose.heading(), helm.heading()) / RUDDER_FULL_ERROR
				- YAW_DAMPING * yawRate, -1.0, 1.0);

		double depthError = helm.depth() - pose.position().z();
		double targetPitch = Math.clamp(depthError / DEPTH_ERROR_PER_RADIAN, -MAX_PITCH, MAX_PITCH);
		double pitchRate = self.velocity().angular().y();
		double sternPlanes = Math.clamp((targetPitch - pose.pitch()) / PITCH_FULL_ERROR - PITCH_DAMPING * pitchRate,
				-1.0, 1.0);

		output.setEngineClutch(true);
		output.setThrottle(Geo.throttleForSpeed(helm.speed(), maxSpeed));
		output.setRudder(rudder);
		output.setSternPlanes(sternPlanes);
		output.setBallast(NEUTRAL_BALLAST);
		output.setStatus(helm.status());
	}

	// ── Sonar helpers ────────────────────────────────────────────────

	/** Strongest torpedo return, passive or active, or null. */
	private static SonarContact strongestTorpedo(SubmarineInput input) {
		SonarContact best = null;
		for (SonarContact c : input.activeSonarReturns()) {
			if (c.classification() == SonarContact.Classification.TORPEDO
					&& (best == null || c.signalExcess() > best.signalExcess())) {
				best = c;
			}
		}
		for (SonarContact c : input.sonarContacts()) {
			if (c.classification() == SonarContact.Classification.TORPEDO
					&& (best == null || c.signalExcess() > best.signalExcess())) {
				best = c;
			}
		}
		return best;
	}

	/**
	 * Best submarine contact. A fresh active return wins because it carries range and depth; passive
	 * contacts are the fallback. Torpedoes and surface ships are ignored.
	 */
	private static SonarContact bestSubmarineContact(SubmarineInput input) {
		SonarContact best = strongestSubmarine(input.activeSonarReturns());
		return best != null ? best : strongestSubmarine(input.sonarContacts());
	}

	private static SonarContact strongestSubmarine(List<SonarContact> contacts) {
		SonarContact best = null;
		for (SonarContact c : contacts) {
			SonarContact.Classification k = c.classification();
			if (k == SonarContact.Classification.TORPEDO || k == SonarContact.Classification.SURFACE_SHIP) {
				continue;
			}
			if (best == null || c.signalExcess() > best.signalExcess()) {
				best = c;
			}
		}
		return best;
	}

	private static double horizontalDistance(Vec3 p, double x, double y) {
		return Math.hypot(x - p.x(), y - p.y());
	}
}
