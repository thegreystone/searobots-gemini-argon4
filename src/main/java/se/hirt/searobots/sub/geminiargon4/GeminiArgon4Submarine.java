package se.hirt.searobots.sub.geminiargon4;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.EnvironmentSnapshot;
import se.hirt.searobots.api.ExplosionEvent;
import se.hirt.searobots.api.FiringSolution;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.MatchResult;
import se.hirt.searobots.api.NoisePolicy;
import se.hirt.searobots.api.PathPlanner;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.Purpose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.SonarTrack;
import se.hirt.searobots.api.StrategicWaypoint;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.ThermalLayer;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoLaunchCommand;
import se.hirt.searobots.api.Vec2;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.Waypoint;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Clean-room autonomous submarine controller for Gemini Argon 4.
 */
public class GeminiArgon4Submarine implements SubmarineController {

	// ── Operating depth & safety parameters ──────────────────────────
	private static final double DEFAULT_DEEP_CRUISE_Z = -265.0;
	private static final double MIN_SURFACE_DEPTH = -20.0;
	private static final double RATED_DEPTH_MARGIN = 18.0; // Stay above -382m (ratedDepth = -400m)
	private static final double FLOOR_CLEARANCE_NORMAL = 56.0;
	private static final double FLOOR_CLEARANCE_COMBAT = 40.0;
	private static final double BOUNDARY_HARD_MARGIN = 580.0;
	private static final double BOUNDARY_SOFT_MARGIN = 1_200.0;

	// ── Weapons & sonar parameters ───────────────────────────────────
	private static final double TORPEDO_FUSE_PRIMARY = 6.2; // Shot 1: 6.2m fuse deals 921 HP damage
	private static final double TORPEDO_FUSE_FOLLOWUP = 13.5; // Shot 2: 13.5m wide fuse deals 639 HP kill finisher
	private static final double TORPEDO_AVG_SPEED = 22.4;
	private static final double MIN_FIRING_RANGE = 230.0;
	private static final long TUBE_CLEAR_TICKS = 185; // ~3.7s for door + slide out
	private static final long SALVO_SECOND_SHOT_TICKS = 185; // ~3.7s (~83m > 68m min turn radius) between shot 1 and shot 2
	private static final long POST_SALVO_EGRESS_TICKS = 1_850; // 37s shoot-and-scoot egress after firing salvo
	private static final long RECON_PING_INTERVAL_TICKS = 1_100; // 22s when searching blind after initial quiet phase
	private static final long TRACK_PING_INTERVAL_TICKS = 260; // 5.2s when locking target for attack
	private static final double CONTACT_EXPIRE_SECONDS = 55.0;

	private record OwnTorpedoRecord(
			long launchTick,
			double launchX,
			double launchY,
			double targetX,
			double targetY,
			double launchHeading) {
		double expectedTravelDistance(long currentTick) {
			double runSec = Math.max(0.0, (currentTick - launchTick - TUBE_CLEAR_TICKS) / 50.0);
			return TORPEDO_AVG_SPEED * runSec;
		}

		double estimatedX(long currentTick) {
			double dist = expectedTravelDistance(currentTick);
			double brg = ArgonMath.bearingTo(launchX, launchY, targetX, targetY);
			return launchX + Math.sin(brg) * dist;
		}

		double estimatedY(long currentTick) {
			double dist = expectedTravelDistance(currentTick);
			double brg = ArgonMath.bearingTo(launchX, launchY, targetX, targetY);
			return launchY + Math.cos(brg) * dist;
		}
	}

	// ── Match state ──────────────────────────────────────────────────
	private MatchConfig config;
	private TerrainMap terrain;
	private BattleArea battleArea;
	private PathPlanner pathPlanner;
	private SonarTrack targetTrack;

	private final List<StrategicWaypoint> objectives = new ArrayList<>();
	private int objectiveIndex;

	private List<Vec3> route = List.of();
	private int routeIndex;
	private double routeGoalX = Double.NaN;
	private double routeGoalY = Double.NaN;
	private long lastRoutePlanTick = -10_000;
	private int patrolIndex;
	private Vec3 currentPatrolGoal;

	// Target kinematic estimator
	private double estTargetX = Double.NaN;
	private double estTargetY = Double.NaN;
	private double estTargetZ = DEFAULT_DEEP_CRUISE_Z;
	private double estTargetVx = 0.0;
	private double estTargetVy = 0.0;
	private boolean hasVelocityEstimate;
	private long lastActiveFixTick = -10_000;
	private double lastActiveFixX = Double.NaN;
	private double lastActiveFixY = Double.NaN;
	private long lastPassiveContactTick = -10_000;
	private double lastPassiveBearing = Double.NaN;
	private double lastPassiveSe = 0.0;
	private long tmaLegSwitchTick = 0;
	private int tmaLegSign = 1;

	private record ActiveTorpEcho(double x, double y, long tick, boolean closing) {
	}

	// Weapons & salvo state
	private final List<OwnTorpedoRecord> ownTorpedoes = new ArrayList<>();
	private final List<ActiveTorpEcho> prevActiveTorpEchoes = new ArrayList<>();
	private long confirmedEnemyTorpUntilTick = -10_000;
	private long noEnemyTorpConfirmedUntilTick = -10_000;
	private long lastLockedJinkTick = -10_000;
	private long lastTorpedoLaunchTick = -10_000;
	private long salvoCooldownUntilTick = -10_000;
	private long postSalvoEgressUntilTick = -10_000;
	private int salvoShotsFired;
	private int totalSalvos;
	private double lockedLaunchHeading = Double.NaN;
	private double lockedLaunchDepth = DEFAULT_DEEP_CRUISE_Z;
	private double egressHeading = Double.NaN;
	private double egressDepth = DEFAULT_DEEP_CRUISE_Z;

	// Active sonar state
	private long lastPingTick = -10_000;

	// Torpedo evasion state
	private long evadeUntilTick = -1;
	private long threatWaveStartTick = -10_000;
	private double evadeHeading;
	private double evadeDepth = -260.0;
	private double lastThreatBearing = Double.NaN;
	private boolean terminalJinkActive;
	private long lastThreatPingTick = -10_000;
	private double lastKnownThreatRange = Double.NaN;
	private long lastKnownThreatRangeTick = -10_000;
	private double baselineThreatSe = 0.0;
	private int sameBearingPassiveTorpScore;

	@Override
	public String name() {
		return "Gemini Argon 4";
	}

	@Override
	public String shortName() {
		return "A4";
	}

	@Override
	public TorpedoController createTorpedoController() {
		return new GeminiArgon4Torpedo();
	}

	@Override
	public void onMatchStart(MatchContext context) {
		this.config = context.config();
		this.terrain = context.terrain();
		this.battleArea = config.battleArea();
		this.pathPlanner = new PathPlanner(terrain, -85.0, 230.0, 75.0);
		this.targetTrack = new SonarTrack(config.maxSubSpeed());

		this.route = List.of();
		this.routeIndex = 0;
		this.routeGoalX = Double.NaN;
		this.routeGoalY = Double.NaN;
		this.lastRoutePlanTick = -10_000;
		this.patrolIndex = 0;
		this.currentPatrolGoal = null;
		this.objectiveIndex = 0;

		this.estTargetX = Double.NaN;
		this.estTargetY = Double.NaN;
		this.estTargetZ = DEFAULT_DEEP_CRUISE_Z;
		this.estTargetVx = 0.0;
		this.estTargetVy = 0.0;
		this.hasVelocityEstimate = false;
		this.lastActiveFixTick = -10_000;
		this.lastActiveFixX = Double.NaN;
		this.lastActiveFixY = Double.NaN;
		this.lastPassiveContactTick = -10_000;
		this.lastPassiveBearing = Double.NaN;
		this.lastPassiveSe = 0.0;
		this.tmaLegSwitchTick = 0;
		this.tmaLegSign = 1;

		this.ownTorpedoes.clear();
		this.prevActiveTorpEchoes.clear();
		this.confirmedEnemyTorpUntilTick = -10_000;
		this.noEnemyTorpConfirmedUntilTick = -10_000;
		this.lastLockedJinkTick = -10_000;
		this.lastTorpedoLaunchTick = -10_000;
		this.salvoCooldownUntilTick = -10_000;
		this.postSalvoEgressUntilTick = -10_000;
		this.salvoShotsFired = 0;
		this.totalSalvos = 0;
		this.lockedLaunchHeading = Double.NaN;
		this.lockedLaunchDepth = DEFAULT_DEEP_CRUISE_Z;
		this.egressHeading = Double.NaN;
		this.egressDepth = DEFAULT_DEEP_CRUISE_Z;

		this.lastPingTick = -10_000;
		this.evadeUntilTick = -1;
		this.threatWaveStartTick = -10_000;
		this.evadeHeading = 0.0;
		this.evadeDepth = DEFAULT_DEEP_CRUISE_Z;
		this.lastThreatBearing = Double.NaN;
		this.terminalJinkActive = false;
		this.lastThreatPingTick = -10_000;
		this.lastKnownThreatRange = Double.NaN;
		this.lastKnownThreatRangeTick = -10_000;
		this.baselineThreatSe = 0.0;
		this.sameBearingPassiveTorpScore = 0;
	}

	@Override
	public void setObjectives(List<StrategicWaypoint> mandatoryObjectives) {
		objectives.clear();
		if (mandatoryObjectives != null) {
			objectives.addAll(mandatoryObjectives);
		}
		objectiveIndex = 0;
		route = List.of();
		routeGoalX = Double.NaN;
		routeGoalY = Double.NaN;
	}

	@Override
	public void onMatchEnd(MatchResult result) {
	}

	@Override
	public void onTick(SubmarineInput input, SubmarineOutput output) {
		Pose pose = input.self().pose();
		Vec3 pos = pose.position();
		long tick = input.tick();
		double dt = input.deltaTimeSeconds();

		// 1. Clean up expired own-torpedo records and process explosion events
		pruneOwnTorpedoes(tick);
		processExplosions(input, pos, tick);

		// 2. Process sonar contacts: separate genuine enemy torpedo threats from enemy submarine contacts
		SonarContact torpedoThreat = findEnemyTorpedoThreat(input, pos, tick);
		SonarContact activeSub = findBestActiveSubContact(input);
		SonarContact passiveSub = findBestPassiveSubContact(input);

		// 3. Update target kinematic estimator and SonarTrack
		SonarTrack.Estimate track = updateTargetTracking(input, output, pos, tick, dt, activeSub, passiveSub);

		// 4. Determine tactical mode and desired controls
		double desiredHeading;
		double desiredDepth;
		double desiredThrottle;
		boolean clutchEngaged = true;
		double desiredBallast = 0.5;

		boolean torpedoInTube = (tick - lastTorpedoLaunchTick) < TUBE_CLEAR_TICKS;

		if (torpedoThreat != null) {
			updateTorpedoEvasion(input, output, pos, pose, tick, dt, torpedoThreat);
		} else if (tick >= evadeUntilTick) {
			baselineThreatSe = Math.max(0.0, baselineThreatSe - 0.5);
		}

		// Prevent salvoShotsFired == 1 from ever getting stuck if Shot 2 wasn't fired within 11 seconds
		if (salvoShotsFired == 1 && (tick - lastTorpedoLaunchTick) > 550) {
			salvoShotsFired = 0;
			totalSalvos++;
			salvoCooldownUntilTick = tick + 1_100L;
			postSalvoEgressUntilTick = tick + POST_SALVO_EGRESS_TICKS;
			egressHeading = Double.NaN;
		}

		double yawRate = input.self().velocity().angular().z();

		if (torpedoInTube && !Double.isNaN(lockedLaunchHeading)) {
			// Hold steady launch attitude while torpedo slides out of forward muzzle
			output.setStatus("LAUNCH_HOLD");
			desiredHeading = lockedLaunchHeading;
			desiredDepth = lockedLaunchDepth;
			desiredThrottle = (tick < evadeUntilTick || salvoShotsFired == 0) ? 1.0 : 0.75;
			// Load Shot 2 into the next parallel torpedo tube 1.2s after Shot 1 while bow is still locked on target
			if (salvoShotsFired == 1 && (tick - lastTorpedoLaunchTick) >= SALVO_SECOND_SHOT_TICKS) {
				maybeFireTorpedo(input, output, pos, pose, tick, track, true);
			}
		} else if (salvoShotsFired == 1 && input.self().torpedoesRemaining() > 0
				&& !Double.isNaN(estTargetX) && (tick - lastTorpedoLaunchTick) <= 340) {
			// Atomic 2-torpedo salvo completion: immediately fire Shot 2 (12.8m finisher fuse) 0.2s after Shot 1 clears the muzzle
			output.setStatus("ATTACK_SALVO2");
			double[] lead = ArgonMath.computeLeadIntercept(
					pos.x(), pos.y(), TORPEDO_AVG_SPEED,
					estTargetX, estTargetY, estTargetVx, estTargetVy,
					50.0);
			desiredHeading = ArgonMath.bearingTo(pos.x(), pos.y(), lead[0], lead[1]);
			desiredDepth = lockedLaunchDepth;
			desiredThrottle = (tick < evadeUntilTick) ? 1.0 : 0.75;
			maybeFireTorpedo(input, output, pos, pose, tick, track, true);
		} else if (tick < evadeUntilTick) {
			// Check if we can snap off a 2-torpedo counter-fire salvo before turning away from a distant torpedo
			boolean canSnapCounterFire = false;
			double snapBearing = 0.0;
			if (track != null && !Double.isNaN(estTargetX) && input.self().torpedoesRemaining() > 0) {
				double eneDist = Math.hypot(estTargetX - pos.x(), estTargetY - pos.y());
				double waveElapsedSec = Math.max(0.0, (tick - threatWaveStartTick) * dt);
				double kinematicTorpRange = eneDist - 23.0 * waveElapsedSec;
				boolean hasFreshActiveRange = !Double.isNaN(lastKnownThreatRange) && (tick - lastKnownThreatRangeTick) < 450;
				boolean threatFarEnough = hasFreshActiveRange
						? lastKnownThreatRange > 1_150.0
						: (kinematicTorpRange > 1_200.0 && baselineThreatSe < 39.5);
				if (threatFarEnough && (tick >= salvoCooldownUntilTick || salvoShotsFired == 1)) {
					double[] lead = ArgonMath.computeLeadIntercept(
							pos.x(), pos.y(), TORPEDO_AVG_SPEED,
							estTargetX, estTargetY, estTargetVx, estTargetVy,
							50.0);
					double intDist = Math.hypot(lead[0] - pos.x(), lead[1] - pos.y());
					snapBearing = ArgonMath.bearingTo(pos.x(), pos.y(), lead[0], lead[1]);
					double alignErr = Math.abs(ArgonMath.shortestAngleDelta(pose.heading(), snapBearing));
					if (eneDist <= 4_100.0 && intDist <= 3_650.0
							&& track.secondsSinceFix() <= 14.0
							&& track.uncertainty().uncertaintyRadius() <= 520.0
							&& alignErr < Math.toRadians(42.0)
							&& ArgonMath.isCorridorClear(terrain, battleArea, pos.x(), pos.y(), lead[0], lead[1], -32.0, 120.0, 50.0)) {
						canSnapCounterFire = true;
					}
				}
			}

			if (canSnapCounterFire) {
				output.setStatus("COUNTER_FIRE");
				desiredHeading = snapBearing;
				desiredDepth = chooseCombatDepth(input, pos, estTargetZ, true);
				desiredThrottle = 1.0;
				if ((tick - lastActiveFixTick) > 260) {
					maybePing(input, output, tick, 250);
				}
				maybeFireTorpedo(input, output, pos, pose, tick, track, true);
			} else {
				output.setStatus("EVADE_SPRINT");
				desiredHeading = evadeHeading;
				desiredDepth = evadeDepth;
				desiredThrottle = 1.0;
			}
		} else if (tick < postSalvoEgressUntilTick && salvoShotsFired == 0) {
			// Shoot-and-scoot: immediately pull away after firing a salvo to defeat enemy counter-fire
			output.setStatus("SALVO_EGRESS");
			if (Double.isNaN(egressHeading) || (tick % 250 == 0)) {
				double refBrg = !Double.isNaN(estTargetX)
						? ArgonMath.bearingTo(pos.x(), pos.y(), estTargetX, estTargetY)
						: (!Double.isNaN(lastPassiveBearing) ? lastPassiveBearing : pose.heading());
				egressHeading = selectEscapeHeading(pos, pose.heading(), yawRate, refBrg, 158.0);
				egressDepth = chooseCombatDepth(input, pos, estTargetZ, false);
			}
			desiredHeading = egressHeading;
			desiredDepth = egressDepth;
			desiredThrottle = 0.95;
		} else if (!objectives.isEmpty() && objectiveIndex < objectives.size() && track == null && Double.isNaN(lastPassiveBearing)) {
			// Mandatory navigation objective mode (e.g. solo navigation benchmark)
			output.setStatus("NAV_OBJ");
			StrategicWaypoint obj = objectives.get(objectiveIndex);
			Vec3 wp = navigateToGoal(pos, obj.x(), obj.y(), clampOperatingDepth(obj.preferredDepth()), Purpose.PATROL, output, tick);
			desiredHeading = ArgonMath.bearingTo(pos.x(), pos.y(), wp.x(), wp.y());
			desiredDepth = wp.z();
			desiredThrottle = computeThrottleForNoisePolicy(pos.z(), obj.noise());
		} else if (track != null && !Double.isNaN(estTargetX)) {
			// Active combat / stalking / firing mode
			double distToEnemy = Math.hypot(estTargetX - pos.x(), estTargetY - pos.y());
			double activeAgeSec = (tick - lastActiveFixTick) * dt;
			double maxFireDist = computeDynamicMaxFiringRange(pos, input.self().torpedoesRemaining());

			double[] lead = ArgonMath.computeLeadIntercept(
					pos.x(), pos.y(), TORPEDO_AVG_SPEED,
					estTargetX, estTargetY, estTargetVx, estTargetVy,
					50.0);
			double interceptBearing = ArgonMath.bearingTo(pos.x(), pos.y(), lead[0], lead[1]);
			double interceptDist = Math.hypot(lead[0] - pos.x(), lead[1] - pos.y());
			double bowAlignErr = Math.abs(ArgonMath.shortestAngleDelta(pose.heading(), interceptBearing));

			// Only ping when aligned to attack, preparing shot 2, or refreshing an expiring track
			boolean wantsFirePing = (salvoShotsFired == 1 && (tick - lastTorpedoLaunchTick) >= 195)
					|| (tick >= salvoCooldownUntilTick && interceptDist <= maxFireDist + 450.0
							&& bowAlignErr < Math.toRadians(38.0) && activeAgeSec > 4.5)
					|| activeAgeSec > 13.5;
			if (wantsFirePing) {
				maybePing(input, output, tick, TRACK_PING_INTERVAL_TICKS);
			}

			boolean corridorClearForShot = ArgonMath.isCorridorClear(
					terrain, battleArea, pos.x(), pos.y(), lead[0], lead[1], -34.0, 140.0, 50.0);

			boolean readyToFireSalvo = input.self().torpedoesRemaining() > 0
					&& (tick >= salvoCooldownUntilTick || salvoShotsFired == 1 || distToEnemy < 1_150.0)
					&& track.secondsSinceFix() <= 14.0
					&& track.uncertainty().uncertaintyRadius() <= 520.0
					&& distToEnemy <= 4_100.0
					&& interceptDist <= maxFireDist
					&& corridorClearForShot;

			if (readyToFireSalvo) {
				output.setStatus(salvoShotsFired == 1 ? "ATTACK_SALVO2" : "ATTACK_AIM");
				desiredHeading = interceptBearing;
				desiredDepth = chooseCombatDepth(input, pos, estTargetZ, true);
				desiredThrottle = bowAlignErr > Math.toRadians(22.0)
						? 0.42 // Tight turn speed (R_min is near 4.5-6 m/s)
						: computeSilentThrottle(pos.z(), 0.65);
				maybeFireTorpedo(input, output, pos, pose, tick, track, false);
			} else if (distToEnemy < 1_450.0) {
				// Too close while on cooldown: turn away to maintain standoff
				output.setStatus("STANDOFF_OPEN");
				desiredHeading = selectEscapeHeading(pos, pose.heading(), yawRate, interceptBearing, 135.0);
				desiredDepth = chooseCombatDepth(input, pos, estTargetZ, false);
				desiredThrottle = computeSilentThrottle(pos.z(), 0.80);
			} else {
				// Close into our kinematic kill envelope via A* safe deep corridor
				output.setStatus("STALK_CLOSE");
				Vec3 wp = navigateToGoal(pos, lead[0], lead[1], chooseCombatDepth(input, pos, estTargetZ, true),
						Purpose.INTERCEPT, output, tick);
				desiredHeading = ArgonMath.bearingTo(pos.x(), pos.y(), wp.x(), wp.y());
				desiredDepth = wp.z();
				desiredThrottle = computeSilentThrottle(pos.z(), 0.82);
			}
		} else if (!Double.isNaN(lastPassiveBearing) && (tick - lastPassiveContactTick) < 1_500) {
			// Bearing-only passive contact: turn toward contact with gentle TMA weave, ping once bow is aligned
			output.setStatus("TMA_HUNT");
			if (tick >= tmaLegSwitchTick) {
				tmaLegSign = -tmaLegSign;
				tmaLegSwitchTick = tick + 1_100; // 22s legs
			}
			desiredHeading = ArgonMath.normalizeAngle(lastPassiveBearing + tmaLegSign * Math.toRadians(22.0));
			desiredDepth = chooseSearchDepth(input, pos);
			desiredThrottle = computeSilentThrottle(pos.z(), 0.62);

			// Only emit acquisition ping once our bow is roughly turned toward the passive contact
			double alignToPassive = Math.abs(ArgonMath.shortestAngleDelta(pose.heading(), lastPassiveBearing));
			if (alignToPassive < Math.toRadians(35.0) || lastPassiveSe > 35.0) {
				maybePing(input, output, tick, TRACK_PING_INTERVAL_TICKS);
			}
		} else {
			// Deep stealth patrol & delayed reconnaissance
			output.setStatus("PATROL");
			double patrolDepth = chooseSearchDepth(input, pos);
			if (currentPatrolGoal == null || Math.hypot(currentPatrolGoal.x() - pos.x(), currentPatrolGoal.y() - pos.y()) < 350.0) {
				currentPatrolGoal = chooseNextPatrolGoal(pos, patrolDepth);
			}
			Vec3 wp = navigateToGoal(pos, currentPatrolGoal.x(), currentPatrolGoal.y(), patrolDepth, Purpose.PATROL, output, tick);
			desiredHeading = ArgonMath.bearingTo(pos.x(), pos.y(), wp.x(), wp.y());
			desiredDepth = wp.z();

			// Periodic 3-second quiet listening / clutch-disengaged drift every 30 seconds
			long cycleTick = tick % 1_500;
			if (objectives.isEmpty() && cycleTick >= 1_350 && input.self().surgeSpeed() > 4.0) {
				clutchEngaged = false;
				desiredThrottle = 0.0;
			} else {
				desiredThrottle = computeSilentThrottle(pos.z(), 0.65);
			}

			// Wait 24s after spawn so we are moving at patrol speed, then ping periodically if no passive contact
			if (objectives.isEmpty() && tick >= 1_200 && (tick - lastPassiveContactTick) > 750) {
				maybePing(input, output, tick, RECON_PING_INTERVAL_TICKS);
			}
		}

		// 5. Universal 360-degree terrain & boundary safety layer (applies in EVERY state)
		double[] safeNav = applyUniversalSafety(input, pos, pose, desiredHeading, desiredDepth, desiredThrottle, desiredBallast);
		desiredHeading = safeNav[0];
		desiredDepth = safeNav[1];
		desiredThrottle = safeNav[2];
		desiredBallast = safeNav[3];
		if (safeNav[4] > 0.5) {
			clutchEngaged = true;
		}

		// 6. Physics-optimal PD flight control with anti-stall clamping
		steer(input, pose, desiredHeading, desiredDepth, desiredThrottle, clutchEngaged, desiredBallast, output);
	}

	// ── Target tracking & sensor fusion ──────────────────────────────

	private void pruneOwnTorpedoes(long tick) {
		ownTorpedoes.removeIf(t -> (tick - t.launchTick()) > 255 * 50);
	}

	private void processExplosions(SubmarineInput input, Vec3 pos, long tick) {
		for (ExplosionEvent ev : input.explosionEvents()) {
			double ex = pos.x() + Math.sin(ev.bearing()) * ev.rangeMetres();
			double ey = pos.y() + Math.cos(ev.bearing()) * ev.rangeMetres();

			if (ev.ownTorpedo()) {
				OwnTorpedoRecord closest = null;
				double bestDist = Double.POSITIVE_INFINITY;
				for (OwnTorpedoRecord rec : ownTorpedoes) {
					double d = Math.hypot(rec.estimatedX(tick) - ex, rec.estimatedY(tick) - ey);
					if (d < bestDist) {
						bestDist = d;
						closest = rec;
					}
				}
				if (closest != null) {
					ownTorpedoes.remove(closest);
				}

				if (ev.submarineHit()) {
					estTargetX = ex;
					estTargetY = ey;
					lastActiveFixX = ex;
					lastActiveFixY = ey;
					lastActiveFixTick = tick;
					double estHdg = hasVelocityEstimate ? ArgonMath.normalizeAngle(Math.atan2(estTargetVx, estTargetVy)) : Double.NaN;
					double estSpd = hasVelocityEstimate ? Math.hypot(estTargetVx, estTargetVy) : -1.0;
					targetTrack.observePosition(
							new Vec2(ex, ey),
							new SonarTrack.Ellipse(35.0, 35.0, 0.0),
							estHdg,
							estSpd,
							0.95);
				}

				if (ownTorpedoes.isEmpty()) {
					salvoCooldownUntilTick = Math.min(salvoCooldownUntilTick, tick + 100);
					salvoShotsFired = 0;
				}
			}
		}
	}

	private SonarTrack.Estimate updateTargetTracking(
			SubmarineInput input, SubmarineOutput output,
			Vec3 pos, long tick, double dt,
			SonarContact activeSub, SonarContact passiveSub) {

		if (passiveSub != null) {
			lastPassiveBearing = passiveSub.bearing();
			lastPassiveSe = passiveSub.signalExcess();
			lastPassiveContactTick = tick;
		}

		SonarContact trackInput = null;
		if (activeSub != null && activeSub.range() > 0) {
			trackInput = activeSub;
			lastPassiveBearing = activeSub.bearing();
			lastPassiveContactTick = tick;

			if (Double.isFinite(activeSub.estimatedDepth())) {
				estTargetZ = clampOperatingDepth(activeSub.estimatedDepth());
			}
			double dz = estTargetZ - pos.z();
			double horizRange = Math.sqrt(Math.max(0.0, activeSub.range() * activeSub.range() - dz * dz));
			double fx = pos.x() + Math.sin(activeSub.bearing()) * horizRange;
			double fy = pos.y() + Math.cos(activeSub.bearing()) * horizRange;

			if (!Double.isNaN(lastActiveFixX) && tick > lastActiveFixTick) {
				double fixDt = (tick - lastActiveFixTick) * dt;
				if (fixDt >= 1.5 && fixDt <= 30.0) {
					double rawVx = (fx - lastActiveFixX) / fixDt;
					double rawVy = (fy - lastActiveFixY) / fixDt;
					double rawSpd = Math.hypot(rawVx, rawVy);
					double maxSpd = config.maxSubSpeed() + 1.5;
					if (rawSpd > maxSpd) {
						rawVx *= maxSpd / rawSpd;
						rawVy *= maxSpd / rawSpd;
					}
					double alpha = hasVelocityEstimate ? 0.55 : 1.0;
					estTargetVx = estTargetVx * (1.0 - alpha) + rawVx * alpha;
					estTargetVy = estTargetVy * (1.0 - alpha) + rawVy * alpha;
					hasVelocityEstimate = true;
				}
			} else if (!hasVelocityEstimate && Double.isFinite(activeSub.estimatedHeading()) && activeSub.estimatedSpeed() >= 0) {
				estTargetVx = Math.sin(activeSub.estimatedHeading()) * activeSub.estimatedSpeed();
				estTargetVy = Math.cos(activeSub.estimatedHeading()) * activeSub.estimatedSpeed();
				hasVelocityEstimate = true;
			}

			lastActiveFixX = fx;
			lastActiveFixY = fy;
			lastActiveFixTick = tick;
			estTargetX = fx;
			estTargetY = fy;
		} else if (passiveSub != null) {
			boolean hasRecentActiveFix = (tick - lastActiveFixTick) < 1_100;
			if (!hasRecentActiveFix || passiveSub.solutionQuality() >= 0.55) {
				trackInput = passiveSub;
			}
			if (Double.isFinite(passiveSub.estimatedHeading()) && passiveSub.estimatedSpeed() >= 0) {
				double pvx = Math.sin(passiveSub.estimatedHeading()) * passiveSub.estimatedSpeed();
				double pvy = Math.cos(passiveSub.estimatedHeading()) * passiveSub.estimatedSpeed();
				double alpha = hasVelocityEstimate ? 0.15 : 0.85;
				estTargetVx = estTargetVx * (1.0 - alpha) + pvx * alpha;
				estTargetVy = estTargetVy * (1.0 - alpha) + pvy * alpha;
				hasVelocityEstimate = true;
			}
		}

		SonarTrack.Estimate track = targetTrack.update(pos, trackInput, dt).orElse(null);

		if (track != null && hasVelocityEstimate) {
			double vSpd = Math.hypot(estTargetVx, estTargetVy);
			double vHdg = vSpd > 0.3 ? ArgonMath.normalizeAngle(Math.atan2(estTargetVx, estTargetVy)) : Double.NaN;
			if (Double.isNaN(track.estimatedHeading()) && !Double.isNaN(vHdg)) {
				track = targetTrack.observeMotion(vHdg, vSpd).orElse(track);
			}
		}

		if (track != null && track.secondsSinceContact() > CONTACT_EXPIRE_SECONDS) {
			targetTrack.reset();
			track = null;
			estTargetX = Double.NaN;
			estTargetY = Double.NaN;
			hasVelocityEstimate = false;
			lastPassiveBearing = Double.NaN;
		}

		if (track != null) {
			if (activeSub == null) {
				if ((tick - lastActiveFixTick) < 1_100 && !Double.isNaN(estTargetX)) {
					double decay = Math.max(0.0, 1.0 - (tick - lastActiveFixTick) / 1_200.0);
					estTargetX += estTargetVx * dt * decay;
					estTargetY += estTargetVy * dt * decay;
				} else {
					estTargetX = track.x();
					estTargetY = track.y();
				}
			}
			double aliveBelief = Math.max(0.1, 1.0 - track.secondsSinceContact() / CONTACT_EXPIRE_SECONDS);
			output.publishContactEstimate(track.toContactEstimate(aliveBelief, "enemy"));
		}

		return track;
	}

	private SonarContact findEnemyTorpedoThreat(SubmarineInput input, Vec3 pos, long tick) {
		SonarContact best = null;
		double bestUrgency = Double.NEGATIVE_INFINITY;
		boolean activePingArrivedThisTick = (tick == lastPingTick + 1);
		List<ActiveTorpEcho> currentEchoes = activePingArrivedThisTick ? new ArrayList<>() : null;

		// 1. Check active returns on torpedoes first (exact range + bearing + world velocity across pings)
		for (SonarContact c : input.activeSonarReturns()) {
			if (c.classification() == SonarContact.Classification.TORPEDO || c.estimatedSpeed() > 18.8) {
				if (c.range() <= 0 || c.range() > 3_800.0) {
					continue;
				}
				double cx = pos.x() + Math.sin(c.bearing()) * c.range();
				double cy = pos.y() + Math.cos(c.bearing()) * c.range();

				// Reject active return if it is right on top of the tracked enemy submarine (a 15 m/s sub with +2 sigma noise can have estSpd ~ 19 m/s)
				if (!Double.isNaN(estTargetX) && Math.hypot(cx - estTargetX, cy - estTargetY) < 200.0 && c.estimatedSpeed() < 20.2) {
					continue;
				}

				// Check world-frame velocity against previous active ping echoes
				ActiveTorpEcho matchedPrev = findMatchingPrevTorpEcho(cx, cy, tick);
				boolean knownOutgoing = false;
				boolean knownClosing = false;
				if (matchedPrev != null) {
					double dtSec = (tick - matchedPrev.tick()) / 50.0;
					double vx = (cx - matchedPrev.x()) / dtSec;
					double vy = (cy - matchedPrev.y()) / dtSec;
					double toUsX = pos.x() - cx;
					double toUsY = pos.y() - cy;
					double closingSpeed = (toUsX * vx + toUsY * vy) / Math.max(1.0, c.range());
					if (closingSpeed < -3.0) {
						knownOutgoing = true;
					} else if (closingSpeed > 3.5) {
						knownClosing = true;
					}
				}

				if (currentEchoes != null) {
					currentEchoes.add(new ActiveTorpEcho(cx, cy, tick, knownClosing));
				}

				if (knownOutgoing || (!knownClosing && isOwnOutgoingTorpedo(c, pos, tick))) {
					continue;
				}
				// Do not let a single unverified active echo at > 850m trigger evasion when our own torpedoes are active
				if (!knownClosing && !ownTorpedoes.isEmpty() && c.range() > 850.0 && tick >= confirmedEnemyTorpUntilTick) {
					continue;
				}

				double urgency = 180.0 - c.range() * 0.04 + c.signalExcess();
				if (urgency > bestUrgency) {
					bestUrgency = urgency;
					best = c;
				}
			}
		}

		if (currentEchoes != null) {
			prevActiveTorpEchoes.clear();
			prevActiveTorpEchoes.addAll(currentEchoes);
			if (best != null) {
				confirmedEnemyTorpUntilTick = tick + 450; // Confirmed enemy torpedo for next 9s
				noEnemyTorpConfirmedUntilTick = -10_000;
			} else {
				// Our active ping swept the area and found zero enemy torpedoes
				noEnemyTorpConfirmedUntilTick = tick + 320;
			}
		}

		if (best != null) {
			return best;
		}

		// 2. Check passive torpedo contacts using TDMA acoustic IFF
		// Our own torpedoes ONLY emit active pings on (tick % 53) == 18.
		// Any >58 dB active torpedo ping arriving on any other tick with speed > 18 m/s is 100% an enemy torpedo!
		boolean isOwnTorpPingTick = !ownTorpedoes.isEmpty()
				&& (tick % ArgonMath.OWN_TORP_PING_PERIOD) == ArgonMath.OWN_TORP_ECHO_PHASE;

		for (SonarContact c : input.sonarContacts()) {
			if (c.classification() == SonarContact.Classification.TORPEDO || c.estimatedSpeed() > 18.0) {
				boolean isTorpPing = c.signalExcess() > 58.0 && c.estimatedSpeed() > 18.0;
				if (isTorpPing) {
					if (isOwnTorpPingTick && isNearOwnTorpedoCorridor(c.bearing(), pos, tick)) {
						// Our own torpedo pinging on its assigned TDMA slot
						continue;
					}
					// Enemy torpedo active ping confirmed! (At SE > 58 dB, speed error is only 5%, so sub can never have speed > 18)
					confirmedEnemyTorpUntilTick = Math.max(confirmedEnemyTorpUntilTick, tick + 200);
					double urgency = c.signalExcess() + 40.0;
					if (urgency > bestUrgency) {
						bestUrgency = urgency;
						best = c;
					}
					continue;
				}

				// Continuous propulsion noise (non-ping)
				if (isOwnOutgoingTorpedo(c, pos, tick)) {
					continue;
				}
				if (c.signalExcess() < 16.5) {
					continue;
				}
				if (isNearOwnTorpedoCorridor(c.bearing(), pos, tick)
						&& tick >= confirmedEnemyTorpUntilTick
						&& c.signalExcess() < 37.0) {
					continue;
				}
				double urgency = c.signalExcess();
				if (urgency > bestUrgency) {
					bestUrgency = urgency;
					best = c;
				}
			}
		}

		return best;
	}

	private ActiveTorpEcho findMatchingPrevTorpEcho(double cx, double cy, long tick) {
		ActiveTorpEcho best = null;
		double bestDist = Double.POSITIVE_INFINITY;
		for (ActiveTorpEcho prev : prevActiveTorpEchoes) {
			long dTicks = tick - prev.tick();
			if (dTicks < 100 || dTicks > 800) {
				continue;
			}
			double dtSec = dTicks / 50.0;
			double maxTravel = 26.0 * dtSec + 60.0;
			double dist = Math.hypot(cx - prev.x(), cy - prev.y());
			if (dist <= maxTravel && dist < bestDist) {
				bestDist = dist;
				best = prev;
			}
		}
		return best;
	}

	private boolean isNearOwnTorpedoCorridor(double bearing, Vec3 pos, long tick) {
		if (ownTorpedoes.isEmpty()) {
			return false;
		}
		if (!Double.isNaN(estTargetX)) {
			double brgToEnemy = ArgonMath.bearingTo(pos.x(), pos.y(), estTargetX, estTargetY);
			if (Math.abs(ArgonMath.shortestAngleDelta(bearing, brgToEnemy)) < Math.toRadians(48.0)) {
				return true;
			}
		}
		for (OwnTorpedoRecord rec : ownTorpedoes) {
			double tx = rec.estimatedX(tick);
			double ty = rec.estimatedY(tick);
			double brgToTorp = ArgonMath.bearingTo(pos.x(), pos.y(), tx, ty);
			if (Math.abs(ArgonMath.shortestAngleDelta(bearing, brgToTorp)) < Math.toRadians(48.0)) {
				return true;
			}
		}
		return false;
	}

	private boolean isOwnOutgoingTorpedo(SonarContact c, Vec3 pos, long tick) {
		for (OwnTorpedoRecord rec : ownTorpedoes) {
			long ageTicks = tick - rec.launchTick();
			// While in tube or just clearing muzzle (< 13s), ignore passive/active contacts heading away along launch bearing
			if (ageTicks < 650) {
				double angleDiff = Math.abs(ArgonMath.shortestAngleDelta(c.bearing(), rec.launchHeading()));
				if (angleDiff < Math.toRadians(35.0)) {
					if (!c.isActive() || c.range() <= 0 || c.range() < 320.0) {
						return true;
					}
				}
			}
			// For active sonar returns with range > 0, check if the 2D position matches our outgoing torpedo
			if (c.isActive() && c.range() > 0 && ageTicks >= 185) {
				double cx = pos.x() + Math.sin(c.bearing()) * c.range();
				double cy = pos.y() + Math.cos(c.bearing()) * c.range();
				double distFromLaunch = Math.hypot(cx - rec.launchX(), cy - rec.launchY());
				double expectedTravel = rec.expectedTravelDistance(tick);
				if (Math.abs(distFromLaunch - expectedTravel) < Math.max(240.0, expectedTravel * 0.25)) {
					// Also verify it is in the enemy's half-plane relative to our launch point
					double brgFromLaunch = ArgonMath.bearingTo(rec.launchX(), rec.launchY(), cx, cy);
					double targetBrgFromLaunch = ArgonMath.bearingTo(rec.launchX(), rec.launchY(), rec.targetX(), rec.targetY());
					if (Math.abs(ArgonMath.shortestAngleDelta(brgFromLaunch, targetBrgFromLaunch)) < Math.toRadians(38.0)) {
						// If it is > 700m away from us, it's our own torpedo heading toward the enemy
						if (c.range() > 700.0 || ageTicks < 1_000) {
							return true;
						}
					}
				}
			}
		}
		return false;
	}

	private static SonarContact findBestActiveSubContact(SubmarineInput input) {
		SonarContact best = null;
		for (SonarContact c : input.activeSonarReturns()) {
			// A 15 m/s sprinting submarine has N(0, 2.0) speed noise on active sonar, so allow up to 19.2 m/s
			if (c.estimatedSpeed() <= 19.2) {
				if (best == null || c.signalExcess() > best.signalExcess()) {
					best = c;
				}
			}
		}
		return best;
	}

	private static SonarContact findBestPassiveSubContact(SubmarineInput input) {
		SonarContact best = null;
		for (SonarContact c : input.sonarContacts()) {
			if (c.signalExcess() <= 58.0 && c.estimatedSpeed() <= 18.8) {
				if (best == null || c.signalExcess() > best.signalExcess()) {
					best = c;
				}
			}
		}
		return best;
	}

	// ── Weapons & fire control ───────────────────────────────────────

	/**
	 * Computes the maximum kinematic firing distance based on target radial velocity (aspect).
	 * A retreating enemy can outrun a torpedo launched from > 1900m, whereas a closing enemy can be
	 * engaged from 3050m intercept distance.
	 */
	private double computeDynamicMaxFiringRange(Vec3 pos, int ammo) {
		if (ammo <= 2) {
			return 2_350.0;
		}
		if (Double.isNaN(estTargetX) || !hasVelocityEstimate) {
			return 3_250.0;
		}
		double dx = estTargetX - pos.x();
		double dy = estTargetY - pos.y();
		double dist = Math.max(1.0, Math.hypot(dx, dy));
		// Radial velocity: positive = target moving away, negative = target closing
		double vRad = (dx * estTargetVx + dy * estTargetVy) / dist;
		if (vRad <= 2.0) {
			return Math.clamp(3_300.0 - 45.0 * vRad, 3_150.0, 3_550.0);
		}
		// Reduce firing range when target is actively sprinting away from us
		return Math.clamp(3_250.0 - 110.0 * (vRad - 2.0), 2_000.0, 3_250.0);
	}

	private void maybePing(SubmarineInput input, SubmarineOutput output, long tick, long minIntervalTicks) {
		if (input.activeSonarCooldownTicks() == 0 && (tick - lastPingTick) >= minIntervalTicks) {
			output.activeSonarPing();
			lastPingTick = tick;
		}
	}

	private void maybeFireTorpedo(
			SubmarineInput input, SubmarineOutput output,
			Vec3 pos, Pose pose, long tick,
			SonarTrack.Estimate track, boolean snapShot) {
		int ammo = input.self().torpedoesRemaining();
		if (ammo <= 0 || Double.isNaN(estTargetX)) {
			return;
		}
		// If we just emitted an active sonar ping on this tick, wait 1 tick (0.02s) for the fresh echo to arrive
		if (tick == lastPingTick && salvoShotsFired == 0) {
			return;
		}
		if ((tick - lastTorpedoLaunchTick) < SALVO_SECOND_SHOT_TICKS) {
			return;
		}

		boolean completingSalvo = (salvoShotsFired == 1);
		double distToEnemy = Math.hypot(estTargetX - pos.x(), estTargetY - pos.y());
		if (!completingSalvo) {
			if (tick < salvoCooldownUntilTick && distToEnemy > 1_100.0) {
				return;
			}
			if (track == null || track.secondsSinceFix() > 14.0 || track.uncertainty().uncertaintyRadius() > 520.0) {
				return;
			}
		}

		double[] lead = ArgonMath.computeLeadIntercept(
				pos.x(), pos.y(), TORPEDO_AVG_SPEED,
				estTargetX, estTargetY, estTargetVx, estTargetVy,
				50.0);
		double aimX = lead[0];
		double aimY = lead[1];
		double interceptDist = Math.hypot(aimX - pos.x(), aimY - pos.y());

		if (!completingSalvo) {
			double baseMax = computeDynamicMaxFiringRange(pos, ammo);
			double maxRange = snapShot ? Math.max(3_550.0, baseMax) : baseMax;
			if (interceptDist < MIN_FIRING_RANGE || interceptDist > maxRange || distToEnemy > maxRange + 350.0) {
				return;
			}

			// Verify line to intercept doesn't cross an island / un-climbable shoal
			if (!ArgonMath.isCorridorClear(terrain, battleArea, pos.x(), pos.y(), aimX, aimY, -32.0, 120.0, 45.0)) {
				return;
			}
		}

		double launchBearing = ArgonMath.bearingTo(pos.x(), pos.y(), aimX, aimY);
		double headingError = Math.abs(ArgonMath.shortestAngleDelta(pose.heading(), launchBearing));
		double maxAlignError = completingSalvo ? Math.toRadians(35.0)
				: (snapShot ? Math.toRadians(25.0) : (interceptDist < 1_250.0 ? Math.toRadians(24.0) : Math.toRadians(17.0)));
		if (headingError > maxAlignError) {
			return;
		}

		if (!completingSalvo) {
			// Verify the first 450m in front of our bow doesn't immediately slam into a cliff at our depth
			double initialCheckDist = Math.min(450.0, interceptDist * 0.7);
			double frontX = pos.x() + Math.sin(pose.heading()) * initialCheckDist;
			double frontY = pos.y() + Math.cos(pose.heading()) * initialCheckDist;
			double worstInitialFloor = ArgonMath.worstFloorAlongLine(terrain, pos.x(), pos.y(), frontX, frontY, 30.0);
			if (worstInitialFloor > pos.z() + 15.0 && worstInitialFloor > -35.0) {
				return;
			}
		}

		double estHdg = hasVelocityEstimate ? ArgonMath.normalizeAngle(Math.atan2(estTargetVx, estTargetVy))
				: (track != null ? track.estimatedHeading() : Double.NaN);
		double estSpd = hasVelocityEstimate ? Math.hypot(estTargetVx, estTargetVy)
				: (track != null ? Math.max(0.0, track.estimatedSpeed()) : 0.0);
		double solQual = track != null ? track.solutionQuality() : 0.8;
		output.publishFiringSolution(new FiringSolution(aimX, aimY, estHdg, estSpd, solQual));

		double targetZ = clampOperatingDepth(estTargetZ);
		double searchBias = 0.0;
		double fuseRadius = TORPEDO_FUSE_PRIMARY; // Shot 1: 5.0m fuse deals 972 HP
		if (salvoShotsFired == 1) {
			searchBias = (totalSalvos % 2 == 0) ? 1.0 : -1.0;
			fuseRadius = TORPEDO_FUSE_FOLLOWUP; // Shot 2: 12.8m wide fuse deals 663 HP guaranteed finisher
		}

		Vec3 groundVel = input.groundVelocity();
		String mission = String.format(
				Locale.ROOT,
				"%.1f,%.1f,%.1f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f",
				estTargetX, estTargetY, targetZ,
				estTargetVx, estTargetVy,
				pos.x(), pos.y(), pos.z(),
				groundVel.x(), groundVel.y(),
				searchBias);

		output.launchTorpedo(new TorpedoLaunchCommand(launchBearing, 0.0, fuseRadius, mission));
		ownTorpedoes.add(new OwnTorpedoRecord(tick, pos.x(), pos.y(), aimX, aimY, pose.heading()));
		lastTorpedoLaunchTick = tick;
		lockedLaunchHeading = launchBearing;
		lockedLaunchDepth = pos.z();

		salvoShotsFired++;
		// Always complete a 2-torpedo salvo when ammo >= 2 (since 1 torpedo maxes out at 972 HP < 1000 HP)
		if (salvoShotsFired >= 2 || ammo <= 1) {
			salvoShotsFired = 0;
			totalSalvos++;
			long flightTicks = (long) ((interceptDist / TORPEDO_AVG_SPEED) * 50.0 * 0.85);
			salvoCooldownUntilTick = tick + Math.clamp(flightTicks, 900L, 2_400L);
			postSalvoEgressUntilTick = tick + TUBE_CLEAR_TICKS + POST_SALVO_EGRESS_TICKS;
			egressHeading = Double.NaN;
		}
	}

	// ── Torpedo evasion ──────────────────────────────────────────────

	private void updateTorpedoEvasion(
			SubmarineInput input, SubmarineOutput output,
			Vec3 pos, Pose pose, long tick, double dt,
			SonarContact threat) {
		if (tick > evadeUntilTick + 200) {
			threatWaveStartTick = tick;
			baselineThreatSe = threat.signalExcess() > 58.0 ? 18.0 : threat.signalExcess();
		}

		// Ping periodically during evasion so we know the exact range & depth of the incoming torpedo
		if (!threat.isActive() && (tick - lastThreatPingTick) >= 350 && input.activeSonarCooldownTicks() == 0) {
			output.activeSonarPing();
			lastPingTick = tick;
			lastThreatPingTick = tick;
		}

		if (threat.isActive() && threat.range() > 0) {
			lastKnownThreatRange = threat.range();
			lastKnownThreatRangeTick = tick;
		} else if (!Double.isNaN(lastKnownThreatRange) && tick > lastKnownThreatRangeTick) {
			// Conservatively decay estimated range at 8.5 m/s closing speed between pings
			lastKnownThreatRange = Math.max(100.0, lastKnownThreatRange - 8.5 * dt);
		}

		// Track non-ping baseline propulsion SE (ignore single-tick +96 dB active ping spikes > 58 dB!)
		if (!threat.isActive() && threat.signalExcess() <= 58.0) {
			baselineThreatSe = baselineThreatSe * 0.75 + threat.signalExcess() * 0.25;
		}

		double threatBrg = threat.bearing();
		lastThreatBearing = threatBrg;
		terminalJinkActive = false;
		// Maintain full-speed escape sprint for 17s after each torpedo detection to bridge brief ridge/layer occlusion
		evadeUntilTick = Math.max(evadeUntilTick, tick + 850);

		// Full-speed 15.0 m/s outrun sprint away from the torpedo, curving toward the open deep basin
		double yawRate = input.self().velocity().angular().z();
		evadeHeading = selectEscapeHeading(pos, pose.heading(), yawRate, threatBrg, 174.0);
		evadeDepth = chooseEvasionDepth(input, pos, threat);

		double wpX = pos.x() + Math.sin(evadeHeading) * 1_000.0;
		double wpY = pos.y() + Math.cos(evadeHeading) * 1_000.0;
		output.publishStrategicWaypoint(new Waypoint(wpX, wpY, evadeDepth, true), Purpose.EVADE);
	}

	/**
	 * Selects the best long-range escape heading away from {@code threatBrg} (around +-offsetDeg, e.g. 174 deg),
	 * curving smoothly toward the open center of the deep-water basin without ever driving into a map corner,
	 * reversing turn direction mid-U-turn, or turning across the torpedo's bow.
	 */
	private double selectEscapeHeading(
			Vec3 pos, double currentHeading, double currentYawRate,
			double threatBrg, double preferredAwayDeg) {
		double bestHeading = ArgonMath.normalizeAngle(threatBrg + Math.PI);
		double bestScore = Double.NEGATIVE_INFINITY;
		double toThreatDelta = ArgonMath.shortestAngleDelta(currentHeading, threatBrg);

		int[] candidateOffsets = {180, 172, -172, 162, -162, 150, -150, 138, -138, 125, -125, 112, -112, 100, -100};
		for (int offset : candidateOffsets) {
			double cand = ArgonMath.normalizeAngle(threatBrg + Math.toRadians(offset));
			double turnDelta = ArgonMath.shortestAngleDelta(currentHeading, cand);
			double turnPenalty = Math.toDegrees(Math.abs(turnDelta)) * 0.16;
			double awayMatchBonus = -Math.abs(Math.abs(offset) - preferredAwayDeg) * 2.4;

			// Turn-direction hysteresis: once a large escape turn (>55 deg) is underway, commit to the active turn direction
			double turnContinuityBonus = 0.0;
			if (Math.abs(currentYawRate) > 0.004 && Math.abs(turnDelta) > Math.toRadians(55.0)) {
				turnContinuityBonus = (Math.signum(turnDelta) == Math.signum(currentYawRate)) ? 140.0 : -140.0;
			}

			// Penalize turning across the threat's bearing (always break away on the side that opens the angle immediately)
			double crossBowPenalty = 0.0;
			if (Math.abs(toThreatDelta) > Math.toRadians(10.0) && Math.abs(toThreatDelta) < Math.toRadians(165.0)) {
				if (Math.signum(turnDelta) == Math.signum(toThreatDelta) && Math.abs(turnDelta) > Math.abs(toThreatDelta)) {
					crossBowPenalty = 135.0;
				}
			}

			double worstFloor = Double.NEGATIVE_INFINITY;
			double minBoundaryDist = Double.POSITIVE_INFINITY;
			double sinH = Math.sin(cand);
			double cosH = Math.cos(cand);
			for (double d = 120.0; d <= 1_800.0; d += 120.0) {
				double x = pos.x() + sinH * d;
				double y = pos.y() + cosH * d;
				double f = terrain.elevationAt(x, y);
				if (f > worstFloor) {
					worstFloor = f;
				}
				double bDist = battleArea.distanceToBoundary(x, y);
				if (bDist < minBoundaryDist) {
					minBoundaryDist = bDist;
				}
			}

			// Any water deeper than -28m is safely passable at z=-20m; only penalize true islands/reefs (> -27m)
			double terrainScore = worstFloor > -27.0
					? -2_500.0 - worstFloor * 15.0
					: (worstFloor > -45.0 ? -60.0 : Math.min(80.0, -worstFloor * 0.25));
			double boundaryScore = minBoundaryDist < BOUNDARY_HARD_MARGIN
					? -2_200.0 + minBoundaryDist
					: Math.min(500.0, minBoundaryDist * 0.25);

			// Basin-center bias: prefer escaping toward the wide-open center of the map rather than into a corner
			double endX = pos.x() + sinH * 1_650.0;
			double endY = pos.y() + cosH * 1_650.0;
			double centerScore = -Math.hypot(endX, endY) * 0.065;

			double total = terrainScore + boundaryScore + centerScore + awayMatchBonus + turnContinuityBonus - turnPenalty - crossBowPenalty;
			if (total > bestScore) {
				bestScore = total;
				bestHeading = cand;
			}
		}
		return bestHeading;
	}

	private double evaluateHeadingSafetyScore(Vec3 pos, double currentHeading, double candidateHeading, double lookDist) {
		double turnPenalty = Math.toDegrees(Math.abs(ArgonMath.shortestAngleDelta(currentHeading, candidateHeading))) * 0.25;
		double worstFloor = Double.NEGATIVE_INFINITY;
		double minBoundaryDist = Double.POSITIVE_INFINITY;

		double sinH = Math.sin(candidateHeading);
		double cosH = Math.cos(candidateHeading);
		for (double d = 100.0; d <= lookDist; d += 100.0) {
			double x = pos.x() + sinH * d;
			double y = pos.y() + cosH * d;
			double f = terrain.elevationAt(x, y);
			if (f > worstFloor) {
				worstFloor = f;
			}
			double bDist = battleArea.distanceToBoundary(x, y);
			if (bDist < minBoundaryDist) {
				minBoundaryDist = bDist;
			}
		}

		double depthScore = Math.min(240.0, Math.max(-500.0, -worstFloor));
		if (worstFloor > -27.0) {
			depthScore -= 2_200.0;
		} else if (worstFloor > -45.0) {
			depthScore -= 120.0;
		}
		double boundaryScore = minBoundaryDist < BOUNDARY_HARD_MARGIN
				? -1_800.0 + minBoundaryDist
				: Math.min(450.0, minBoundaryDist * 0.25);

		return depthScore + boundaryScore - turnPenalty;
	}

	private double chooseEvasionDepth(SubmarineInput input, Vec3 pos, SonarContact threat) {
		double floor = terrain.elevationAt(pos.x(), pos.y());
		double minZ = Math.max(config.ratedDepth() + RATED_DEPTH_MARGIN, floor + FLOOR_CLEARANCE_COMBAT);
		List<ThermalLayer> layers = input.environment().thermalLayers();
		if (layers != null && !layers.isEmpty()) {
			ThermalLayer main = layers.getFirst();
			double torpZ = Double.isFinite(threat.estimatedDepth()) ? threat.estimatedDepth() : estTargetZ;
			if (torpZ > main.depth() && minZ < main.bottom() - 25.0) {
				return clampOperatingDepth(Math.max(minZ, main.bottom() - 55.0));
			} else if (torpZ <= main.depth() && main.top() + 30.0 < -45.0) {
				return clampOperatingDepth(Math.min(-60.0, main.top() + 35.0));
			}
		}
		// Keep a steady deep sprint depth so we don't bleed horizontal speed on constant climbs/dives
		return clampOperatingDepth(Math.max(minZ, -250.0));
	}

	// ── Depth & speed selection ──────────────────────────────────────

	private double chooseSearchDepth(SubmarineInput input, Vec3 pos) {
		double floor = terrain.elevationAt(pos.x(), pos.y());
		double maxDeep = Math.max(config.ratedDepth() + RATED_DEPTH_MARGIN, floor + FLOOR_CLEARANCE_NORMAL);
		EnvironmentSnapshot env = input.environment();
		if (env != null && env.thermalLayers() != null && !env.thermalLayers().isEmpty()) {
			ThermalLayer deepestLayer = env.thermalLayers().getLast();
			double belowLayer = deepestLayer.bottom() - 45.0;
			if (belowLayer >= maxDeep) {
				return clampOperatingDepth(Math.min(belowLayer, DEFAULT_DEEP_CRUISE_Z));
			}
		}
		return clampOperatingDepth(Math.max(maxDeep, -285.0));
	}

	private double chooseCombatDepth(SubmarineInput input, Vec3 pos, double targetDepth, boolean attacking) {
		double floor = terrain.elevationAt(pos.x(), pos.y());
		double minZ = Math.max(config.ratedDepth() + RATED_DEPTH_MARGIN, floor + FLOOR_CLEARANCE_COMBAT);
		List<ThermalLayer> layers = input.environment().thermalLayers();
		if (layers != null && !layers.isEmpty() && Double.isFinite(targetDepth)) {
			ThermalLayer main = layers.getFirst();
			if (attacking) {
				return clampOperatingDepth(Math.max(minZ, targetDepth));
			} else {
				if (targetDepth > main.depth() && minZ < main.bottom() - 30.0) {
					return clampOperatingDepth(Math.max(minZ, main.bottom() - 50.0));
				} else if (targetDepth <= main.depth() && main.top() + 25.0 < -45.0) {
					return clampOperatingDepth(Math.min(-55.0, main.top() + 30.0));
				}
			}
		}
		return clampOperatingDepth(Math.max(minZ, DEFAULT_DEEP_CRUISE_Z));
	}

	private double computeSilentThrottle(double currentZ, double maxDesiredThrottle) {
		double cavitationSpeed = 5.0 + 0.02 * Math.max(0.0, -currentZ);
		double safeQuietSpeed = Math.max(4.5, cavitationSpeed - 0.5);
		double maxSubSpd = config != null ? config.maxSubSpeed() : 15.0;
		double cavLimitThrottle = (safeQuietSpeed / maxSubSpd) * (safeQuietSpeed / maxSubSpd);
		return Math.clamp(Math.min(maxDesiredThrottle, cavLimitThrottle), 0.18, 1.0);
	}

	private double computeThrottleForNoisePolicy(double currentZ, NoisePolicy policy) {
		if (policy == null) {
			return computeSilentThrottle(currentZ, 0.65);
		}
		return switch (policy) {
			case SILENT -> computeSilentThrottle(currentZ, 0.36);
			case QUIET -> computeSilentThrottle(currentZ, 0.55);
			case NORMAL -> computeSilentThrottle(currentZ, 0.72);
			case SPRINT -> 1.0;
		};
	}

	// ── Navigation & universal terrain/boundary safety ───────────────

	private Vec3 navigateToGoal(
			Vec3 pos, double goalX, double goalY, double goalZ,
			Purpose purpose, SubmarineOutput output, long tick) {
		if (objectiveIndex < objectives.size()) {
			StrategicWaypoint obj = objectives.get(objectiveIndex);
			double radius = obj.arrivalRadius() > 0 ? obj.arrivalRadius() : 250.0;
			if (Math.hypot(obj.x() - pos.x(), obj.y() - pos.y()) < radius) {
				objectiveIndex++;
				route = List.of();
			}
		}

		while (routeIndex < route.size()) {
			Vec3 wp = route.get(routeIndex);
			double arriveDist = (routeIndex == route.size() - 1) ? 220.0 : 280.0;
			if (Math.hypot(wp.x() - pos.x(), wp.y() - pos.y()) < arriveDist) {
				routeIndex++;
			} else {
				break;
			}
		}

		boolean goalChanged = Double.isNaN(routeGoalX) || Math.hypot(goalX - routeGoalX, goalY - routeGoalY) > 450.0;
		boolean needsReplan = routeIndex >= route.size() || (goalChanged && (tick - lastRoutePlanTick) >= 250);

		if (needsReplan) {
			if (ArgonMath.isCorridorClear(terrain, battleArea, pos.x(), pos.y(), goalX, goalY, -88.0, 260.0, 60.0)) {
				route = List.of(new Vec3(goalX, goalY, goalZ));
			} else {
				route = pathPlanner.findPath(pos.x(), pos.y(), goalX, goalY, goalZ, 0.20, 240.0);
				if (route.isEmpty()) {
					route = List.of(new Vec3(goalX, goalY, goalZ));
				}
			}
			routeIndex = 0;
			while (routeIndex < route.size() - 1) {
				Vec3 wp = route.get(routeIndex);
				if (Math.hypot(wp.x() - pos.x(), wp.y() - pos.y()) < 280.0) {
					routeIndex++;
				} else {
					break;
				}
			}
			routeGoalX = goalX;
			routeGoalY = goalY;
			lastRoutePlanTick = tick;
		}

		for (int i = routeIndex; i < route.size(); i++) {
			Vec3 wp = route.get(i);
			output.publishWaypoint(new Waypoint(wp.x(), wp.y(), wp.z(), i == routeIndex));
		}
		Vec3 finalWp = route.getLast();
		output.publishStrategicWaypoint(new Waypoint(finalWp.x(), finalWp.y(), finalWp.z(), true), purpose);

		return route.get(routeIndex);
	}

	private Vec3 chooseNextPatrolGoal(Vec3 pos, double patrolDepth) {
		double radius = Math.max(1_200.0, battleArea.extent() * 0.42);
		int numPoints = 6;
		for (int attempt = 0; attempt < numPoints; attempt++) {
			int idx = (patrolIndex + attempt) % numPoints;
			double angle = idx * (2.0 * Math.PI / numPoints);
			double gx = Math.sin(angle) * radius;
			double gy = Math.cos(angle) * radius;
			if (Math.hypot(gx - pos.x(), gy - pos.y()) < 650.0) {
				patrolIndex = (idx + 1) % numPoints;
				continue;
			}
			if (pathPlanner.isSafe(gx, gy)) {
				patrolIndex = (idx + 1) % numPoints;
				return new Vec3(gx, gy, patrolDepth);
			}
		}
		patrolIndex++;
		return new Vec3(0.0, 0.0, patrolDepth);
	}

	/**
	 * Universal 360-degree terrain & boundary safety filter.
	 * Returns double[]{safeHeading, safeDepth, safeThrottle, safeBallast, forceClutch}.
	 */
	private double[] applyUniversalSafety(
			SubmarineInput input, Vec3 pos, Pose pose,
			double desiredHeading, double desiredDepth, double desiredThrottle, double desiredBallast) {
		double safeHeading = desiredHeading;
		double safeDepth = desiredDepth;
		double safeThrottle = desiredThrottle;
		double safeBallast = desiredBallast;
		double forceClutch = 0.0;

		// 1. Boundary avoidance
		double distToBoundary = battleArea.distanceToBoundary(pos.x(), pos.y());
		double toCenterBrg = ArgonMath.bearingTo(pos.x(), pos.y(), 0.0, 0.0);
		if (distToBoundary < BOUNDARY_HARD_MARGIN) {
			safeHeading = toCenterBrg;
			safeThrottle = Math.max(safeThrottle, 0.75);
			forceClutch = 1.0;
		} else if (distToBoundary < BOUNDARY_SOFT_MARGIN) {
			double outwardAngle = Math.abs(ArgonMath.shortestAngleDelta(safeHeading, toCenterBrg));
			if (outwardAngle > Math.toRadians(68.0)) {
				double blend = 1.0 - (distToBoundary - BOUNDARY_HARD_MARGIN) / (BOUNDARY_SOFT_MARGIN - BOUNDARY_HARD_MARGIN);
				double delta = ArgonMath.shortestAngleDelta(safeHeading, toCenterBrg);
				safeHeading = ArgonMath.normalizeAngle(safeHeading + delta * Math.clamp(blend, 0.0, 1.0));
			}
		}

		// 2. Horizontal terrain / island ray-cast check along safeHeading and actual heading
		double speed = Math.max(input.self().surgeSpeed(), 5.0);
		double lookDist = Math.clamp(speed * 46.0, 360.0, 720.0);
		double minNavigableFloor = -27.0; // Only swerve horizontally for genuine islands/reefs shallower than -27m
		double checkX = pos.x() + Math.sin(safeHeading) * lookDist;
		double checkY = pos.y() + Math.cos(safeHeading) * lookDist;

		if (!ArgonMath.isCorridorClear(terrain, battleArea, pos.x(), pos.y(), checkX, checkY, minNavigableFloor, BOUNDARY_HARD_MARGIN, 40.0)) {
			boolean evading = input.tick() < evadeUntilTick && !Double.isNaN(lastThreatBearing);
			double bestCand = safeHeading;
			double bestScore = Double.NEGATIVE_INFINITY;
			for (int deg = -165; deg <= 180; deg += 15) {
				double cand = ArgonMath.normalizeAngle(safeHeading + Math.toRadians(deg));
				if (evading && Math.abs(ArgonMath.shortestAngleDelta(cand, lastThreatBearing)) < Math.toRadians(80.0)) {
					continue; // Never turn into an incoming torpedo when bypassing an island/boundary
				}
				double score = evaluateHeadingSafetyScore(pos, pose.heading(), cand, lookDist);
				double penaltyFromDesired = Math.abs(deg) * 0.65;
				if (score - penaltyFromDesired > bestScore) {
					bestScore = score - penaltyFromDesired;
					bestCand = cand;
				}
			}
			safeHeading = bestCand;
			forceClutch = 1.0;
		}

		// 3. Proactive multi-axis ridge-crest lookahead depth ceiling calculation (including full turning arc)
		double advisedClearance = 38.0; // 38m center clearance = 33.5m keel clearance (safe with -11 deg max dive pitch)
		double localFloor = terrain.elevationAt(pos.x(), pos.y());
		for (int deg = 0; deg < 360; deg += 45) {
			double rad = Math.toRadians(deg);
			double f = terrain.elevationAt(pos.x() + Math.sin(rad) * 42.0, pos.y() + Math.cos(rad) * 42.0);
			if (f > localFloor) {
				localFloor = f;
			}
		}

		double requiredCeiling = localFloor + advisedClearance;
		double midTurnHeading = ArgonMath.normalizeAngle(
				pose.heading() + 0.5 * ArgonMath.shortestAngleDelta(pose.heading(), safeHeading));
		double[] checkHeadings = {
				pose.heading(),
				ArgonMath.normalizeAngle(pose.heading() + Math.toRadians(18.0)),
				ArgonMath.normalizeAngle(pose.heading() - Math.toRadians(18.0)),
				ArgonMath.normalizeAngle(pose.heading() + Math.toRadians(36.0)),
				ArgonMath.normalizeAngle(pose.heading() - Math.toRadians(36.0)),
				midTurnHeading,
				safeHeading,
				ArgonMath.normalizeAngle(safeHeading + Math.toRadians(18.0)),
				ArgonMath.normalizeAngle(safeHeading - Math.toRadians(18.0))
		};
		for (double h : checkHeadings) {
			double sinH = Math.sin(h);
			double cosH = Math.cos(h);
			for (double d = 30.0; d <= 570.0; d += 45.0) {
				double floor = terrain.elevationAt(pos.x() + sinH * d, pos.y() + cosH * d);
				// Demand full ridge height immediately within 380m so our 2500t hull climbs early
				double neededNow = (floor + advisedClearance) - Math.max(0.0, (d - 380.0) * 0.14);
				if (neededNow > requiredCeiling) {
					requiredCeiling = neededNow;
				}
			}
		}

		safeDepth = clampOperatingDepth(Math.max(safeDepth, requiredCeiling));

		// 4. Emergency terrain pull-up: only blow ballast in a deep point-blank cliff emergency,
		// and vent ballast if approaching the surface with upward velocity so we never get pinned at z = 0m
		double climbNeeded = safeDepth - pos.z();
		double verticalSpeed = input.self().velocity().linear().z();
		double bowFloor180 = ArgonMath.worstFloorAlongLine(
				terrain,
				pos.x(), pos.y(),
				pos.x() + Math.sin(pose.heading()) * 180.0,
				pos.y() + Math.cos(pose.heading()) * 180.0,
				30.0);
		if (pos.z() < -65.0 && bowFloor180 > pos.z() - 18.0 && climbNeeded > 15.0) {
			safeBallast = 1.0; // Emergency deep cliff pull-up only
			forceClutch = 1.0;
		} else if ((pos.z() > -45.0 && verticalSpeed > 1.0 && climbNeeded < 12.0)
				|| (pos.z() > -24.0 && climbNeeded < -2.0)
				|| (pos.z() > -18.0 && safeDepth <= MIN_SURFACE_DEPTH)) {
			safeBallast = 0.15;
		}

		return new double[] {safeHeading, safeDepth, safeThrottle, safeBallast, forceClutch};
	}

	private double clampOperatingDepth(double depth) {
		double maxDeep = config != null ? config.ratedDepth() + RATED_DEPTH_MARGIN : -382.0;
		return Math.clamp(depth, maxDeep, MIN_SURFACE_DEPTH);
	}

	// ── Physics-optimal PD flight control ────────────────────────────

	private static void steer(
			SubmarineInput input, Pose pose,
			double desiredHeading, double desiredDepth,
			double throttle, boolean clutchEngaged, double ballast,
			SubmarineOutput output) {
		double maxDefl = ArgonMath.SUB_MAX_UNSTALLED_DEFLECTION; // 25/45 = 0.5556 (exact stall peak)

		// PD yaw controller with +-180 deg branch-cut hysteresis so U-turns never reverse direction mid-turn
		double headingError = ArgonMath.shortestAngleDelta(pose.heading(), desiredHeading);
		double yawRate = input.self().velocity().angular().z();
		if (Math.abs(headingError) > Math.toRadians(135.0) && Math.abs(yawRate) > 0.003) {
			headingError = Math.copySign(Math.abs(headingError), yawRate);
		}
		double dampedHeadingError = headingError - yawRate * 2.4;
		double rudder = Math.clamp(dampedHeadingError / Math.toRadians(24.0), -maxDefl, maxDefl);

		// Asymmetric cascaded PD depth & pitch controller:
		// - Aggressive +22 deg pitch-up for climbing over ridges
		// - Strong 4.5s vertical-speed damping when diving toward the seafloor OR climbing into the top 50m near the surface
		double depthError = desiredDepth - pose.position().z();
		double verticalSpeed = input.self().velocity().linear().z();
		double vzDamping = (depthError < 0.0 && verticalSpeed < 0.0) ? 4.5
				: ((pose.position().z() > -50.0 && verticalSpeed > 0.0) ? 4.5 : 2.2);
		double dampedDepthError = depthError - verticalSpeed * vzDamping;
		double targetPitch = Math.clamp(dampedDepthError / 75.0, -Math.toRadians(11.0), Math.toRadians(22.0));

		double pitchRate = input.self().velocity().angular().y();
		double pitchError = (targetPitch - pose.pitch()) - pitchRate * 1.8;
		double sternPlanes = Math.clamp(pitchError / Math.toRadians(10.0), -maxDefl, maxDefl);

		output.setEngineClutch(clutchEngaged);
		output.setThrottle(clutchEngaged ? throttle : 0.0);
		output.setRudder(rudder);
		output.setSternPlanes(sternPlanes);
		output.setBallast(ballast);
	}
}
