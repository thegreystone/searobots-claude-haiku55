package se.hirt.searobots.sub.haiku55;

import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.VehicleConfig;
import se.hirt.searobots.engine.ControllerLoader;
import se.hirt.searobots.engine.SimulationListener;
import se.hirt.searobots.engine.SimulationLoop;
import se.hirt.searobots.engine.SimulationLoop.ControllerLimits;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.engine.TorpedoSnapshot;
import se.hirt.searobots.engine.WorldGenerator;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Headless diagnostics for one seeded match: Haiku 5.5 (sub 0) against an opponent alias. Prints
 * ground truth only: time spent in each behaviour, separation over time, every behaviour change of
 * our sub, and the closest approach of every torpedo to the sub it was aimed at.
 * <p>
 * Run from the project directory after {@code mvn test-compile}:
 * {@code java -cp target/test-classes;target/classes;<cp.txt> se.hirt.searobots.sub.haiku55.Haiku55Diagnostics claude 202612 120}
 */
public final class Haiku55Diagnostics {

	private static final double TICK_HZ = 50.0;
	private static final boolean TRACE_OWN = System.getProperty("trace") != null;
	private static final List<String> torpTrace = new ArrayList<>();

	private Haiku55Diagnostics() {
	}

	/** Per-torpedo bookkeeping. */
	private static final class TorpStat {
		final int id;
		final int owner;
		final long launchTick;
		double minDist = Double.MAX_VALUE;
		long minTick = -1;
		double minSpeed;
		double lastFuel;
		boolean detonated;
		boolean alive;

		TorpStat(int id, int owner, long launchTick) {
			this.id = id;
			this.owner = owner;
			this.launchTick = launchTick;
		}
	}

	private static final class Recorder implements SimulationListener {
		final Map<String, Integer>[] statusTicks = newCounters();
		final Map<Integer, TorpStat> torps = new TreeMap<>();
		final List<String> timeline = new ArrayList<>();
		final List<String> samples = new ArrayList<>();
		String lastStatus = "";
		int pings;
		long lastSample = -1;

		@SuppressWarnings("unchecked")
		static Map<String, Integer>[] newCounters() {
			return new Map[] {new TreeMap<String, Integer>(), new TreeMap<String, Integer>()};
		}

		@Override
		public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torpsNow) {
			if (subs.size() < 2) {
				return;
			}
			SubmarineSnapshot me = subs.get(0);
			SubmarineSnapshot en = subs.get(1);
			statusTicks[0].merge(normalise(me.status()), 1, Integer::sum);
			statusTicks[1].merge(normalise(en.status()), 1, Integer::sum);
			if (me.pingRequested()) {
				pings++;
			}
			double sep = dist(me, en);
			if (!me.status().equals(lastStatus) && timeline.size() < 300) {
				timeline.add(String.format(Locale.ROOT, "  t=%7.1fs  %-12s hp=%4d sep=%6.0f spd=%4.1f hdg=%5.0f deg depth=%5.0f",
						tick / TICK_HZ, me.status(), me.hp(), sep, me.speed(), Math.toDegrees(me.pose().heading()),
						me.pose().position().z()));
				lastStatus = me.status();
			}
			if (tick - lastSample >= 3000) {
				samples.add(String.format(Locale.ROOT,
						"  t=%7.1fs  sep=%6.0f  hp(us)=%4d hp(them)=%4d  us=%-11s them=%-11s  spd(us)=%4.1f spd(them)=%4.1f  torps us=%d them=%d",
						tick / TICK_HZ, sep, me.hp(), en.hp(), me.status(), normalise(en.status()), me.speed(), en.speed(),
						me.torpedoesRemaining(), en.torpedoesRemaining()));
				lastSample = tick;
			}
			for (TorpedoSnapshot t : torpsNow) {
				TorpStat s = torps.computeIfAbsent(t.id(), id -> new TorpStat(id, t.ownerId(), tick));
				SubmarineSnapshot target = t.ownerId() == me.id() ? en : me;
				double d = Math.hypot(t.pose().position().x() - target.pose().position().x(),
						t.pose().position().y() - target.pose().position().y());
				if (d < s.minDist) {
					s.minDist = d;
					s.minTick = tick;
					s.minSpeed = t.speed();
				}
				s.lastFuel = t.fuelRemaining();
				s.detonated = t.detonated();
				s.alive = t.alive();
				if (TRACE_OWN && t.ownerId() == me.id() && tick % 100 == 0 && torpTrace.size() < 400) {
					torpTrace.add(String.format(Locale.ROOT,
							"  [torp %d t=%6.1fs] pos=(%6.0f,%6.0f,%5.0f) spd=%4.1f hdg=%5.0f pitch=%4.0f fuel=%5.1f aim=(%6.0f,%6.0f,%5.0f) enemy=(%6.0f,%6.0f,%5.0f) d=%6.0f%s",
							t.id(), tick / TICK_HZ, t.pose().position().x(), t.pose().position().y(),
							t.pose().position().z(), t.speed(), Math.toDegrees(t.pose().heading()),
							Math.toDegrees(t.pose().pitch()), t.fuelRemaining(), t.targetX(), t.targetY(),
							t.targetZ(), target.pose().position().x(), target.pose().position().y(),
							target.pose().position().z(), d, t.detonated() ? " DET" : ""));
				}
			}
		}

		@Override
		public void onMatchEnd() {
		}

		/** Drops per-tick numbers such as "f:101 g:39" so each behaviour counts under one name. */
		static String normalise(String status) {
			String s = status.replaceAll("\\s?[a-zA-Z]{1,2}:[-0-9.]+", "").replaceAll("[0-9.,=%-]+", "").trim();
			return s.isEmpty() ? "(blank)" : s;
		}

		private static double dist(SubmarineSnapshot a, SubmarineSnapshot b) {
			return Math.hypot(a.pose().position().x() - b.pose().position().x(),
					a.pose().position().y() - b.pose().position().y());
		}
	}

	public static void main(String[] args) throws Exception {
		String opponentSpec = args.length > 0 ? args[0] : "claude";
		long seed = args.length > 1 ? Long.parseUnsignedLong(args[1], 16) : 0x202612L;
		int minutes = args.length > 2 ? Integer.parseInt(args[2]) : 120;

		SubmarineController opponent = instantiate(ControllerLoader.resolve(opponentSpec).className());
		var config = MatchConfig.withDefaults(seed).withMatchDurationTicks(minutes * 60 * 50);
		var world = new WorldGenerator().generate(config);

		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		sim.setControllerLimits(ControllerLimits.leagueDefaults());
		sim.setTicksAfterDecision(0);

		var rec = new Recorder();
		boolean spy = System.getProperty("spy") != null;
		SubmarineController ours = spy ? new ContactSpy(new Haiku55Submarine()) : new Haiku55Submarine();
		sim.run(world, List.of(ours, opponent),
				List.of(VehicleConfig.submarine(), VehicleConfig.submarine()), rec);

		System.out.printf(Locale.ROOT, "%n== Haiku 5.5 vs %s  seed=%016x  limit=%d min%n", opponentSpec, seed, minutes);
		System.out.printf(Locale.ROOT, "forfeit(us)=%s  forfeit(them)=%s%n", sim.forfeitReason(0), sim.forfeitReason(1));
		System.out.println("Behaviour ticks (seconds):");
		for (int i = 0; i < 2; i++) {
			StringBuilder sb = new StringBuilder(i == 0 ? "  us   " : "  them ");
			rec.statusTicks[i].forEach((k, v) -> sb.append(String.format(Locale.ROOT, " %s=%.0fs", k, v / TICK_HZ)));
			System.out.println(sb);
		}
		System.out.printf(Locale.ROOT, "  our pings=%d%n", rec.pings);
		System.out.println("Our behaviour changes:");
		rec.timeline.forEach(System.out::println);
		System.out.println("Samples (every 60 s):");
		rec.samples.forEach(System.out::println);
		torpTrace.forEach(System.out::println);
		System.out.println("Torpedoes (closest approach to the sub they were aimed at):");
		for (TorpStat s : rec.torps.values()) {
			System.out.printf(Locale.ROOT,
					"  torp %4d owner=%d launch=%7.1fs minDist=%7.1fm at %7.1fs speed=%5.1f fuelLeft=%6.1f detonated=%s alive=%s%n",
					s.id, s.owner, s.launchTick / TICK_HZ, s.minDist, s.minTick / TICK_HZ, s.minSpeed, s.lastFuel,
					s.detonated, s.alive);
		}
	}

	private static SubmarineController instantiate(String className) throws Exception {
		return (SubmarineController) Class.forName(className).getDeclaredConstructor().newInstance();
	}

	/** Delegates to the real controller and prints the sonar picture it was given, every 30 s. */
	private static final class ContactSpy implements SubmarineController {
		private final SubmarineController inner;
		private long lastPrint = -1500;

		ContactSpy(SubmarineController inner) {
			this.inner = inner;
		}

		@Override
		public String name() {
			return inner.name();
		}

		@Override
		public String shortName() {
			return inner.shortName();
		}

		@Override
		public void onMatchStart(se.hirt.searobots.api.MatchContext context) {
			inner.onMatchStart(context);
		}

		@Override
		public void setObjectives(List<se.hirt.searobots.api.StrategicWaypoint> objectives) {
			inner.setObjectives(objectives);
		}

		@Override
		public void onTick(se.hirt.searobots.api.SubmarineInput input, se.hirt.searobots.api.SubmarineOutput output) {
			if (input.tick() - lastPrint >= 1500) {
				lastPrint = input.tick();
				StringBuilder sb = new StringBuilder(String.format(Locale.ROOT, "  [spy t=%6.1fs]", input.tick() / TICK_HZ));
				for (var c : input.sonarContacts()) {
					sb.append(String.format(Locale.ROOT,
							" P{brg=%5.0f sig=%5.1f rng=%6.0f unc=%6.0f q=%4.2f hdg=%5.0f spd=%4.1f dep=%5.0f %s}",
							Math.toDegrees(c.bearing()), c.signalExcess(), c.range(), c.rangeUncertainty(),
							c.solutionQuality(), Math.toDegrees(c.estimatedHeading()), c.estimatedSpeed(),
							c.estimatedDepth(), c.classification()));
				}
				for (var c : input.activeSonarReturns()) {
					sb.append(String.format(Locale.ROOT, " A{brg=%5.0f rng=%6.0f dep=%5.0f %s}",
							Math.toDegrees(c.bearing()), c.range(), c.estimatedDepth(), c.classification()));
				}
				System.out.println(sb);
			}
			inner.onTick(input, output);
		}

		@Override
		public void onMatchEnd(se.hirt.searobots.api.MatchResult result) {
			inner.onMatchEnd(result);
		}

		@Override
		public se.hirt.searobots.api.TorpedoController createTorpedoController() {
			return inner.createTorpedoController();
		}
	}
}
