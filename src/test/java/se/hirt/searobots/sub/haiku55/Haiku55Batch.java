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
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/**
 * Batch diagnostics: runs many seeded matches of Haiku 5.5 (sub 0) against an opponent and prints
 * one line per game plus an aggregate. A torpedo counts as a hit when it came within 30 m of the
 * sub it was aimed at.
 * <p>
 * Arguments: {@code <opponent> <baseSeedHex> <games> <threads> <minutes>}.
 */
public final class Haiku55Batch {

	private static final double TICK_HZ = 50.0;
	private static final double HIT_METRES = 30.0;

	private Haiku55Batch() {
	}

	/** Result of one game, as seen from the ground truth in the snapshots. */
	private record Game(long seed, String verdict, String reason, double seconds, int hpUs, int hpThem,
			int firedUs, int hitsUs, int firedThem, int hitsThem, double evadeSeconds, double attackSeconds,
			double investigateSeconds, double patrolSeconds, int ourPings, List<double[]> theirTorps) {
	}

	private static final class Tally {
		final Map<Integer, Double> minDist = new HashMap<>();
		final Map<Integer, Double> firstDist = new HashMap<>();
		final Map<Integer, Integer> owner = new HashMap<>();
		final Map<String, Integer> ourTicks = new TreeMap<>();
		long lastTick;
		int lastHpUs = -1;
		int lastHpThem = -1;
		int pings;
	}

	public static void main(String[] args) throws Exception {
		String opponent = args[0];
		long base = Long.parseUnsignedLong(args[1], 16);
		int games = Integer.parseInt(args[2]);
		int threads = Integer.parseInt(args[3]);
		int minutes = Integer.parseInt(args[4]);

		List<Game> results = new ArrayList<>();
		try (ExecutorService pool = Executors.newFixedThreadPool(threads)) {
			List<Future<Game>> futures = new ArrayList<>();
			for (int i = 0; i < games; i++) {
				long seed = base + i;
				futures.add(pool.submit(() -> play(opponent, seed, minutes)));
			}
			for (Future<Game> f : futures) {
				Game g = f.get();
				results.add(g);
				System.out.println(String.format(Locale.ROOT,
						"seed=%016x %-4s %-8s %6.0fs hp(us/them)=%4d/%4d fired(us/them)=%d/%d hits(us/them)=%d/%d "
								+ "evade=%4.0f attack=%4.0f inv=%4.0f patrol=%4.0f pings=%d %s",
						g.seed(), g.verdict(), g.reason(), g.seconds(), g.hpUs(), g.hpThem(), g.firedUs(),
						g.firedThem(), g.hitsUs(), g.hitsThem(), g.evadeSeconds(), g.attackSeconds(),
						g.investigateSeconds(), g.patrolSeconds(), g.ourPings(), ""));
			}
		}
		summarise(results);
	}

	private static void summarise(List<Game> gs) {
		// Enemy torpedoes by the range we first heard them at: how many, and how many came within 30 m.
		int[] count = new int[3];
		int[] hit = new int[3];
		for (Game g : gs) {
			for (double[] t : g.theirTorps()) {
				int b = t[0] < 1500 ? 0 : t[0] < 2500 ? 1 : 2;
				count[b]++;
				hit[b] += t[1] < HIT_METRES ? 1 : 0;
			}
		}
		System.out.println(String.format(Locale.ROOT,
				"THEIR TORPEDOES by first-heard range: <1.5km %d (%d hit)  1.5-2.5km %d (%d hit)  >2.5km %d (%d hit)",
				count[0], hit[0], count[1], hit[1], count[2], hit[2]));
		int wins = 0;
		int losses = 0;
		int draws = 0;
		int fired = 0;
		int hits = 0;
		int firedThem = 0;
		int hitsThem = 0;
		double evade = 0;
		double attack = 0;
		double inv = 0;
		for (Game g : gs) {
			switch (g.verdict()) {
				case "WIN" -> wins++;
				case "LOSS" -> losses++;
				default -> draws++;
			}
			fired += g.firedUs();
			hits += g.hitsUs();
			firedThem += g.firedThem();
			hitsThem += g.hitsThem();
			evade += g.evadeSeconds();
			attack += g.attackSeconds();
			inv += g.investigateSeconds();
		}
		int n = Math.max(1, gs.size());
		System.out.println(String.format(Locale.ROOT,
				"AGGREGATE games=%d  W-L-D=%d-%d-%d (%.1f%% win)  our torpedoes/game=%.2f hits/game=%.2f  "
						+ "their torpedoes/game=%.2f hits/game=%.2f  avg evade=%.0fs attack=%.0fs investigate=%.0fs",
				gs.size(), wins, losses, draws, 100.0 * wins / n, fired / (double) n, hits / (double) n,
				firedThem / (double) n, hitsThem / (double) n, evade / n, attack / n, inv / n));
	}

	private static Game play(String opponentSpec, long seed, int minutes) throws Exception {
		SubmarineController opponent = (SubmarineController) Class.forName(ControllerLoader.resolve(opponentSpec).className())
				.getDeclaredConstructor().newInstance();
		var config = MatchConfig.withDefaults(seed).withMatchDurationTicks(minutes * 60 * 50);
		var world = new WorldGenerator().generate(config);

		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		sim.setControllerLimits(ControllerLimits.leagueDefaults());
		sim.setTicksAfterDecision(0);

		var tally = new Tally();
		SimulationListener listener = new SimulationListener() {
			@Override
			public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
				if (subs.size() < 2) {
					return;
				}
				SubmarineSnapshot me = subs.get(0);
				SubmarineSnapshot en = subs.get(1);
				tally.lastTick = tick;
				tally.lastHpUs = me.hp();
				tally.lastHpThem = en.hp();
				tally.ourTicks.merge(bucket(me.status()), 1, Integer::sum);
				if (me.pingRequested()) {
					tally.pings++;
				}
				for (TorpedoSnapshot t : torps) {
					SubmarineSnapshot target = t.ownerId() == me.id() ? en : me;
					double d = Math.hypot(t.pose().position().x() - target.pose().position().x(),
							t.pose().position().y() - target.pose().position().y());
					tally.minDist.merge(t.id(), d, Math::min);
					tally.firstDist.putIfAbsent(t.id(), d);
					tally.owner.put(t.id(), t.ownerId());
				}
			}

			@Override
			public void onMatchEnd() {
			}
		};

		SubmarineController ours = new Haiku55Submarine();
		sim.run(world, List.of(ours, opponent), List.of(VehicleConfig.submarine(), VehicleConfig.submarine()),
				listener);
		long ticks = tally.lastTick;

		int firedUs = 0;
		int firedThem = 0;
		int hitsUs = 0;
		int hitsThem = 0;
		List<double[]> theirTorps = new ArrayList<>();
		for (Map.Entry<Integer, Double> e : tally.minDist.entrySet()) {
			boolean hit = e.getValue() < HIT_METRES;
			if (tally.owner.get(e.getKey()) == 0) {
				firedUs++;
				hitsUs += hit ? 1 : 0;
			} else {
				firedThem++;
				hitsThem += hit ? 1 : 0;
				theirTorps.add(new double[] {tally.firstDist.getOrDefault(e.getKey(), Double.NaN), e.getValue()});
			}
		}
		boolean usDead = tally.lastHpUs <= 0 || sim.forfeitReason(0).length() > 0;
		boolean themDead = tally.lastHpThem <= 0 || sim.forfeitReason(1).length() > 0;
		String verdict;
		if (usDead && !themDead) {
			verdict = "LOSS";
		} else if (themDead && !usDead) {
			verdict = "WIN";
		} else {
			verdict = "DRAW";
		}
		String reason = !sim.forfeitReason(0).isEmpty() ? "FORF-US" : !sim.forfeitReason(1).isEmpty() ? "FORF-THEM"
				: usDead || themDead ? "KILL" : "TIMEOUT";
		double ev = seconds(tally, "EVADE");
		double at = seconds(tally, "ATTACK");
		double iv = seconds(tally, "INVESTIGATE");
		double pa = seconds(tally, "PATROL");
		return new Game(seed, verdict, reason, ticks / TICK_HZ, tally.lastHpUs, tally.lastHpThem, firedUs, hitsUs,
				firedThem, hitsThem, ev, at, iv, pa, tally.pings, theirTorps);
	}

	private static String bucket(String status) {
		return status == null ? "" : status.split(" ")[0];
	}

	private static double seconds(Tally t, String key) {
		return t.ourTicks.getOrDefault(key, 0) / TICK_HZ;
	}
}
