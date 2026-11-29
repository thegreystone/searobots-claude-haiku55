# Haiku 5.5 SeaRobots Submarine

A clean-room SeaRobots submarine and torpedo controller, written with Claude Haiku 5.5 and built
from the `searobots-template` project. The sub is called **Haiku 5.5** (short code `H5`).

## Clean-room scope

This project followed a strict rule: the built-in opponents were **not** read. No class under any
`claude`, `codex` or `gemini` package in the engine was opened, decompiled or copied. Their
behaviour was studied only by running headless matches and reading ground truth from the
simulation (positions, HP, torpedo tracks, and the status strings they publish).

What was read: the `searobots-api` sources, the engine's physics, sonar, torpedo and simulation
code (not the built-in ships), the engine's public documentation, and the `searobots-template`
project for how to use the API. The template's starter code was not built upon.

## Design

Each tick the sub picks one behaviour, in priority order:

| Behaviour | Trigger | What it does |
|---|---|---|
| **EVADE** | a torpedo is heard, or 60 s after we fire | Runs straight away from the threat's bearing at full speed for 150 s after the last torpedo return. |
| **ATTACK** | a fresh fix on a submarine (active return, or a passive contact with a settled range) | Pursues the target's current estimated position. Fires a torpedo when it is 600–4000 m away, within 25° of the aim, and the fix quality is at least 0.4. Pings for a fix when quality decays. |
| **OPEN** | ATTACK, but the target is closer than 600 m | Turns 120° away from the target so the range can open. |
| **INVESTIGATE** | a bearing to a submarine, no fix yet | Zig-zags 60° either side of the bearing in 90 s legs, which gives the engine's TMA the cross-track geometry it needs. Pings once for a fix once the bearing has held for 30 s. |
| **NAV / PATROL** | nothing heard | Mandatory objectives first, in order (via `setObjectives`). Otherwise a slow 6-point ring patrol at 5 m/s. |

Safety and actuation apply to every behaviour:

- **Battle area:** within 900 m of the edge the heading is forced toward the centre. Leaving the
  area is a forfeit, so this wins over everything else.
- **Seabed:** a 500 m lookahead picks a heading with clearance, and the depth is lifted to keep
  30 m above the floor. The depth envelope is −25 m to −330 m (rated −400 m, crush −700 m).
- **Control:** rudder is proportional on heading error with yaw-rate damping; stern planes track a
  pitch angle set from depth error, with pitch-rate damping. Ballast stays neutral and the clutch
  stays engaged.

### Target tracker (`TargetTrack`)

Only public sonar fields are used. A position fix comes from an active return (precise range and
depth), or from a passive contact that is classified (not `UNKNOWN`), has a settled TMA solution
(quality ≥ 0.3, range uncertainty under half the range), and does not jump further than a submarine
could have moved. Contacts closer than 300 m are rejected as self-echoes. Velocity comes from the
engine's TMA heading and speed. Fix confidence decays with a 120 s time constant.

### Torpedo (`Haiku55Torpedo`)

The mission data is `x,y,z,vx,vy`. The torpedo solves a constant-speed intercept against that
target, so it leads a moving submarine. It pings whenever its sonar is ready, and it accepts only the
active return that lies nearest its mission point, inside a gate that widens at the enemy's top
speed since launch. It steers with rudder and stern planes and keeps clear of the seabed.

## Results

Seeded, deterministic headless matches (`Haiku55Batch`, 120-minute limit, seeds `202612`–`202673`,
96 games per opponent). Points are the league scoring: 10 for a win, 5 for a draw (timeout or
mutual kill), 0 for a loss.

| Opponent | W-L-D | Win % | League points per game |
|---|---|---|---|
| `claude` | 20-56-20 | 20.8% | 3.1 |
| `default` | 41-18-37 | 42.7% | 6.2 |
| `gemini` | 6-85-5 | 6.3% | 0.9 |
| `codex` | 1-88-7 | 1.0% | 0.5 |

The first working version scored 4 wins from 60 games against `claude` (6.7%). What moved it was
the diagnostics, more than any single tuning parameter:

- **Bogus fixes.** Our own torpedo's noise was classified as a passive contact at near-zero range,
  so the sub believed the enemy was on top of itself. Passive fixes now need a classified contact,
  a range of at least 300 m, and a plausible jump.
- **Torpedoes homing on our own boat.** The strongest active echo just after launch was our own hull,
  so torpedoes chased it and circled. Returns must now agree with the mission point.
- **Never firing.** The firing envelope began at 1.2 km, so the sub sat at 200–900 m, too close to
  fire, for 40 minutes. It also required 8° of alignment against a boat that turns at about 1° a
  second. Pure pursuit, a 600 m minimum range, a 25° window, and OPEN fix this.
- **Leaving the battle area** in the middle of an evasion, which is a forfeit. The boundary now
  wins over every other heading choice.

Paired comparisons (same seeds, flips counted per game) were used for each decision. Several
changes that looked plausible made things worse and were reverted: pinging less during attack
(fewer torpedoes fired), a boundary-aware evasion heading (lost 4 wins), quieter attack speeds
(lost 9 wins), and a 2.2 km firing envelope (almost no firing). The post-launch break-away gained
10 wins against 5 lost.

## Known weaknesses

- **Survival.** The enemy fires 2–7 torpedoes per game (4.5 against `claude`, 6.6 against `codex`),
  and their hits end most games. Their torpedoes
  first heard at 2.5 km or more still hit us about a quarter of the time, so running from a torpedo
  does not reliably escape it.
- **Acquisition.** Passive contacts are weak and intermittent, and the range solution needs a long
  manoeuvre. Most of our fixes come from active pings, and each ping hands the enemy a fix on us.
- **Hull handling.** The boat turns at about 1° a second at patrol speed, so any plan with a large
  turn takes minutes. Positioning must happen well before a shot.
- **Against `codex` and `gemini`** the sub is badly outmatched. Those subs fire far more often and
  close the distance faster than we can open it.

## Running it

Requires JDK 25+ and Maven 3.9+. The dependencies are the same as the template's:
`se.hirt.searobots:searobots-api` and `searobots-engine` version 0.1.4.

```bash
mvn test                       # unit tests, bare-javac compile check, solo and combat smoke tests
mvn -Pcheck                    # league pre-flight (bare javac, rules scan, guarded smoke match)
mvn -Pmatch33 -Dopponent=claude -Dgames=33   # league-rules sparring match, prints a scoreboard
mvn -Pwatch -Dopponent=claude  # interactive 3D viewer (needs a display)
```

Batch diagnostics for measuring changes (run after `mvn test-compile`):

```bash
mvn -B -o -q dependency:build-classpath -Dmdep.outputFile=target/cp.txt
java -cp "target/test-classes;target/classes;$(cat target/cp.txt)" \
  se.hirt.searobots.sub.haiku55.Haiku55Batch claude 202612 96 16 120
#   args: <opponent> <baseSeedHex> <games> <threads> <minutes>

java -cp "target/test-classes;target/classes;$(cat target/cp.txt)" \
  se.hirt.searobots.sub.haiku55.Haiku55Diagnostics claude 202612 120
#   one match: behaviour timeline, separation samples, and every torpedo's closest approach
#   add -Dtrace=1 for our torpedoes' trajectories, or -Dspy=1 for the sonar picture we were given
```

`scripts/paired-flips.sh before.txt after.txt` prints, by seed, how each game's outcome changed
between two Haiku55Batch runs. Use it to judge changes. Unpaired win-rate differences of a few
games out of 96 are within noise.

Because the simulation is deterministic for a given seed, a fixed seed range makes results
reproducible. Remember that the league's CPU guard depends on host timing, so the sparring runner
can occasionally report a CPU forfeit that a rerun does not.

## Project layout

```text
src/main/java/se/hirt/searobots/sub/haiku55/
├── Haiku55Submarine.java   # SubmarineController: behaviours, safety, actuators
├── Haiku55Torpedo.java     # TorpedoController: mission intercept and gated active returns
├── TargetTrack.java        # our enemy picture from public sonar fields only
└── Geo.java                # angle and speed helpers
src/test/java/se/hirt/searobots/sub/haiku55/
├── Haiku55SubmarineTest.java   # bare-javac check, solo patrol, combat smoke
├── Haiku55Batch.java           # batch matches, one line per game plus a summary
└── Haiku55Diagnostics.java     # one match with ground-truth traces
```

## Next steps

- Survival against torpedoes. The next experiments are a threat trigger that also responds to
  high-level `UNKNOWN` passive contacts, and an evasion that uses depth as well as range.
- Acquisition with less ping exposure. A passive TMA manoeuvre that is quieter than the zig-zag,
  and a tighter cost on each ping.
- Engagement geometry for the hull's turn rate: approach from a bearing that keeps the target
  roughly ahead.
