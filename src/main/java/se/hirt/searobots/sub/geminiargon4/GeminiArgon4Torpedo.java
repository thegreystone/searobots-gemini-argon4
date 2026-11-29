package se.hirt.searobots.sub.geminiargon4;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoInput;
import se.hirt.searobots.api.TorpedoLaunchContext;
import se.hirt.searobots.api.TorpedoOutput;
import se.hirt.searobots.api.Vec3;

/**
 * Clean-room autonomous torpedo controller for Gemini Argon 4.
 * <p>
 * Key capabilities:
 * <ul>
 * <li>Parent-submarine IFF kinematic exclusion zone to prevent friendly fire.</li>
 * <li>3D velocity estimation from consecutive active sonar fixes with dead-reckoning between pings.</li>
 * <li>Quadratic lead-pursuit intercept guidance and lateral island/shoal bypass.</li>
 * <li>Proactive ridge-crest elevation clearance for both physical safety and acoustic line-of-sight.</li>
 * <li>Non-stalling fin deflection control (clamped to the 30-degree stall angle = 0.6667) with
 * dynamic cornering throttle reduction for tight terminal re-attack turns.</li>
 * <li>Closest-Point-of-Approach (CPA) proximity warhead detonation backup.</li>
 * </ul>
 */
public class GeminiArgon4Torpedo implements TorpedoController {

	private static final double TUBE_TRANSIT_SECONDS = 3.5;
	private static final double ACQUISITION_PING_RANGE = 2_400.0;
	private static final double MIN_SURFACE_DEPTH = -10.0;
	private static final double TRANSIT_FLOOR_CLEARANCE = 44.0;
	private static final double TERMINAL_FLOOR_CLEARANCE = 28.0;
	private static final double CPA_DETONATION_MAX_HULL_DIST = 27.0;

	private MatchConfig config;
	private TerrainMap terrain;
	private BattleArea battleArea;

	private double launchX;
	private double launchY;
	private double launchZ;
	private double initTargetX;
	private double initTargetY;
	private double ownVx;
	private double ownVy;
	private double searchBias;

	private double targetX;
	private double targetY;
	private double targetZ = -180.0;
	private double targetVx;
	private double targetVy;
	private double targetVz;
	private boolean hasTarget;

	private long launchTick = -1;
	private long lastFixTick = -10_000;
	private double lastFixX = Double.NaN;
	private double lastFixY = Double.NaN;
	private double lastFixZ = Double.NaN;
	private int activeFixCount;
	private boolean reachedInitialWaypoint;
	private long lastPassiveTick = -10_000;
	private double lastPassiveBearing = Double.NaN;

	@Override
	public void onLaunch(TorpedoLaunchContext context) {
		this.config = context.config();
		this.terrain = context.terrain();
		this.battleArea = config != null ? config.battleArea() : null;

		Vec3 lp = context.launchPosition();
		this.launchX = lp.x();
		this.launchY = lp.y();
		this.launchZ = lp.z();

		String data = context.missionData();
		if (data == null || data.isBlank()) {
			return;
		}
		String[] parts = data.split(",");
		if (parts.length >= 2) {
			try {
				targetX = Double.parseDouble(parts[0].trim());
				targetY = Double.parseDouble(parts[1].trim());
				if (parts.length >= 3) {
					targetZ = Double.parseDouble(parts[2].trim());
				}
				if (parts.length >= 5) {
					double vx = Double.parseDouble(parts[3].trim());
					double vy = Double.parseDouble(parts[4].trim());
					if (Double.isFinite(vx) && Double.isFinite(vy)) {
						targetVx = vx;
						targetVy = vy;
						// Propagate target position across the ~3.5s tube transit time
						targetX += targetVx * TUBE_TRANSIT_SECONDS;
						targetY += targetVy * TUBE_TRANSIT_SECONDS;
					}
				}
				if (parts.length >= 10) {
					double svx = Double.parseDouble(parts[8].trim());
					double svy = Double.parseDouble(parts[9].trim());
					if (Double.isFinite(svx) && Double.isFinite(svy)) {
						ownVx = svx;
						ownVy = svy;
					}
				}
				if (parts.length >= 11) {
					double sb = Double.parseDouble(parts[10].trim());
					if (Double.isFinite(sb)) {
						searchBias = sb;
					}
				}
				hasTarget = Double.isFinite(targetX) && Double.isFinite(targetY) && Double.isFinite(targetZ);
				if (hasTarget) {
					initTargetX = targetX;
					initTargetY = targetY;
				}
			} catch (NumberFormatException ignored) {
				hasTarget = false;
			}
		}
	}

	@Override
	public void onTick(TorpedoInput input, TorpedoOutput output) {
		long tick = input.tick();
		double dt = input.deltaTimeSeconds();
		if (launchTick < 0) {
			launchTick = tick;
		}
		long ticksSinceLaunch = tick - launchTick;
		double elapsedSec = ticksSinceLaunch * dt;

		Pose pose = input.self();
		Vec3 pos = pose.position();

		// Estimate parent submarine's current area for IFF filtering
		double ownDriftTime = Math.min(elapsedSec, 45.0);
		double estOwnX = launchX + ownVx * ownDriftTime;
		double estOwnY = launchY + ownVy * ownDriftTime;
		double distToOwn = Math.hypot(pos.x() - estOwnX, pos.y() - estOwnY);

		// 1. Process active sonar returns (with own-ship IFF rejection)
		SonarContact activeHit = selectBestActiveReturn(input, pos, elapsedSec, estOwnX, estOwnY);
		if (activeHit != null && activeHit.range() > 0) {
			double hitZ = Double.isFinite(activeHit.estimatedDepth()) ? activeHit.estimatedDepth() : targetZ;
			double dz = hitZ - pos.z();
			double horizRange = Math.sqrt(Math.max(0.0, activeHit.range() * activeHit.range() - dz * dz));
			double hitX = pos.x() + Math.sin(activeHit.bearing()) * horizRange;
			double hitY = pos.y() + Math.cos(activeHit.bearing()) * horizRange;

			if (!Double.isNaN(lastFixX) && tick > lastFixTick) {
				double pingDt = (tick - lastFixTick) * dt;
				if (pingDt >= 0.4 && pingDt <= 16.0) {
					double rawVx = (hitX - lastFixX) / pingDt;
					double rawVy = (hitY - lastFixY) / pingDt;
					double rawVz = (hitZ - lastFixZ) / pingDt;
					double rawHorizSpd = Math.hypot(rawVx, rawVy);
					double maxSpd = config != null ? config.maxSubSpeed() + 2.0 : 17.0;
					if (rawHorizSpd > maxSpd) {
						double scale = maxSpd / rawHorizSpd;
						rawVx *= scale;
						rawVy *= scale;
					}
					rawVz = Math.clamp(rawVz, -6.0, 6.0);

					double alpha = activeFixCount <= 1 ? 0.65 : 0.45;
					targetVx = targetVx * (1.0 - alpha) + rawVx * alpha;
					targetVy = targetVy * (1.0 - alpha) + rawVy * alpha;
					targetVz = targetVz * (1.0 - alpha) + rawVz * alpha;
				}
			}

			lastFixX = hitX;
			lastFixY = hitY;
			lastFixZ = hitZ;
			lastFixTick = tick;
			activeFixCount++;

			targetX = hitX;
			targetY = hitY;
			targetZ = hitZ;
			hasTarget = true;
		} else if (hasTarget && tick > lastFixTick) {
			// Dead-reckon target between pings
			long ticksSinceFix = tick - lastFixTick;
			double decay = activeFixCount > 0
					? Math.max(0.0, 1.0 - ticksSinceFix / 650.0)
					: Math.max(0.0, 1.0 - ticksSinceLaunch / 1800.0);
			targetX += targetVx * dt * decay;
			targetY += targetVy * dt * decay;
			targetZ = Math.clamp(targetZ + targetVz * dt * 0.4 * decay, -420.0, MIN_SURFACE_DEPTH);

			// If active sonar hasn't locked recently, check passive sonar contacts (excluding own-ship bearing)
			if (ticksSinceFix > 60) {
				SonarContact passiveHit = selectBestPassiveContact(input, pos, elapsedSec, estOwnX, estOwnY);
				if (passiveHit != null) {
					lastPassiveBearing = passiveHit.bearing();
					lastPassiveTick = tick;
					double curDist = Math.hypot(targetX - pos.x(), targetY - pos.y());
					double distGuess = Math.clamp(Math.max(curDist, reachedInitialWaypoint ? 950.0 : 500.0), 450.0, 1800.0);
					double px = pos.x() + Math.sin(passiveHit.bearing()) * distGuess;
					double py = pos.y() + Math.cos(passiveHit.bearing()) * distGuess;
					double blend = (reachedInitialWaypoint || curDist < 550.0) ? 0.35 : (ticksSinceFix > 250 ? 0.18 : 0.06);
					targetX = targetX * (1.0 - blend) + px * blend;
					targetY = targetY * (1.0 - blend) + py * blend;
				}
			}
		}

		// 2. Only trigger software CPA warhead detonation on final fuel exhaustion (< 2.5s fuel remaining);
		// otherwise rely on the noise-free hardware proximity fuse and multi-pass re-attack capability!
		if (input.fuelRemaining() < 2.5 && hasTarget && activeFixCount > 0 && (tick - lastFixTick) <= 55
				&& ticksSinceLaunch > 260 && distToOwn > 220.0) {
			if (shouldDetonateAtCpa(input, pos, pose, dt)) {
				output.detonate();
				return;
			}
		}

		// 3. Active sonar ping decision (on deterministic TDMA slot so parent sub knows our ping ticks)
		double distToTarget = hasTarget ? Math.hypot(targetX - pos.x(), targetY - pos.y()) : 0.0;
		if (distToTarget < 240.0) {
			reachedInitialWaypoint = true;
		}
		if (input.activeSonarCooldownTicks() == 0
				&& (tick % ArgonMath.OWN_TORP_PING_PERIOD) == ArgonMath.OWN_TORP_PING_PHASE) {
			boolean farEnoughFromOwn = elapsedSec > 3.0 || distToOwn > 90.0;
			if (farEnoughFromOwn && (!hasTarget || distToTarget < ACQUISITION_PING_RANGE || activeFixCount > 0 || reachedInitialWaypoint)) {
				output.activeSonarPing();
			}
		}

		if (!hasTarget) {
			output.setThrottle(1.0);
			output.setRudder(0.0);
			output.setSternPlanes(0.0);
			return;
		}

		// 4. Compute lead intercept point
		double maxLead = activeFixCount >= 2 ? 28.0 : (activeFixCount == 1 ? 18.0 : 22.0);
		double torpSpeed = Math.max(input.speed(), 18.0);
		double[] intercept = ArgonMath.computeLeadIntercept(
				pos.x(), pos.y(), torpSpeed,
				targetX, targetY, targetVx, targetVy,
				maxLead);
		double aimX = intercept[0];
		double aimY = intercept[1];
		double tGo = intercept[2];
		double aimZ = Math.clamp(targetZ + targetVz * Math.min(tGo, 6.0), -420.0, MIN_SURFACE_DEPTH);

		// Apply bracket offset during mid-course transit before active lock
		if (activeFixCount == 0 && Math.abs(searchBias) > 0.01 && distToTarget > 650.0) {
			double brg = ArgonMath.bearingTo(pos.x(), pos.y(), aimX, aimY);
			double perpAngle = brg + (Math.PI / 2.0);
			double offsetMeters = searchBias * Math.min(200.0, distToTarget * 0.12);
			aimX += Math.sin(perpAngle) * offsetMeters;
			aimY += Math.cos(perpAngle) * offsetMeters;
		}

		// If active sonar hasn't locked recently but we hear the fleeing enemy on passive sonar, chase straight at full speed
		String phase = activeFixCount > 0 ? (distToTarget < 600.0 ? "TERMINAL" : "HOMING") : "TRANSIT";
		boolean hasRecentPassive = (tick - lastPassiveTick) <= 160 && !Double.isNaN(lastPassiveBearing);
		if ((tick - lastFixTick) > 120 && hasRecentPassive && (reachedInitialWaypoint || elapsedSec > 32.0)) {
			phase = "PASSIVE";
			double chaseBrg = ArgonMath.normalizeAngle(lastPassiveBearing + searchBias * Math.toRadians(3.5));
			aimX = pos.x() + Math.sin(chaseBrg) * 1_000.0;
			aimY = pos.y() + Math.cos(chaseBrg) * 1_000.0;
			// Gently undulate depth across thermal layer boundary while chasing straight ahead
			aimZ = Math.clamp(targetZ + 55.0 * Math.sin(elapsedSec * 0.22), -320.0, -45.0);
		} else if (reachedInitialWaypoint && (tick - lastFixTick) > 150) {
			// True search mode when neither active nor passive sonar currently hears the target
			phase = "SEARCH";
			double attackBrg = ArgonMath.bearingTo(launchX, launchY, initTargetX, initTargetY);
			double sweepSign = searchBias >= 0 ? 1.0 : -1.0;
			double sweepOffset = sweepSign * Math.toRadians(24.0) * Math.sin(elapsedSec * 0.14);
			double searchAngle = ArgonMath.normalizeAngle(attackBrg + sweepOffset);
			aimX = pos.x() + Math.sin(searchAngle) * 700.0;
			aimY = pos.y() + Math.cos(searchAngle) * 700.0;
			aimZ = -135.0 - 70.0 * Math.sin(elapsedSec * 0.18);
		}

		// Acoustic line-of-sight ridge clearance during transit/passive chase before active lock
		if ((activeFixCount == 0 || (tick - lastFixTick) > 100) && distToTarget > 450.0 && terrain != null) {
			double scanDist = Math.min(Math.max(distToTarget, 900.0), 1_400.0);
			double brgToAim = ArgonMath.bearingTo(pos.x(), pos.y(), aimX, aimY);
			double sx = pos.x() + Math.sin(brgToAim) * scanDist;
			double sy = pos.y() + Math.cos(brgToAim) * scanDist;
			double ridgeCrest = ArgonMath.worstFloorAlongLine(terrain, pos.x(), pos.y(), sx, sy, 50.0);
			if (ridgeCrest > Math.min(pos.z(), aimZ)) {
				// Climb above intermediate ridge crest so active sonar pings aren't occluded by rock
				aimZ = Math.min(Math.max(aimZ, ridgeCrest + 32.0), -18.0);
			}
		}

		// Keep aim point inside battle area
		if (battleArea != null && !battleArea.contains(aimX, aimY)) {
			double shrink = 0.85;
			aimX *= shrink;
			aimY *= shrink;
		}

		output.publishTarget(aimX, aimY, aimZ);
		double estHdg = Math.hypot(targetVx, targetVy) > 0.5 ? ArgonMath.normalizeAngle(Math.atan2(targetVx, targetVy)) : Double.NaN;
		output.publishDiagnostics(targetX, targetY, targetZ, estHdg, Math.hypot(targetVx, targetVy), aimX, aimY, aimZ, phase);

		// 5. Compute desired heading with lateral island / shoal / boundary bypass
		double desiredHeading = ArgonMath.bearingTo(pos.x(), pos.y(), aimX, aimY);
		desiredHeading = applyHorizontalObstacleBypass(pos, desiredHeading, distToTarget);

		// 6. Compute desired depth & pitch with proactive ridge-crest terrain lookahead
		boolean closeTerminal = activeFixCount > 0 && (tick - lastFixTick) <= 60 && distToTarget < 180.0;
		double clearance = closeTerminal ? TERMINAL_FLOOR_CLEARANCE : TRANSIT_FLOOR_CLEARANCE;
		double safeDepth = computeSafeDepth(pos, pose.heading(), desiredHeading, aimZ, distToTarget, clearance);

		// 7. Convert desired heading & depth into non-stalling control surface deflections
		double headingError = ArgonMath.shortestAngleDelta(pose.heading(), desiredHeading);
		double yawRate = input.velocity().angular().z();
		double dampedYawError = headingError - yawRate * 0.35;
		double maxDefl = ArgonMath.TORP_MAX_UNSTALLED_DEFLECTION;
		double rudder = Math.clamp(dampedYawError / Math.toRadians(22.0), -maxDefl, maxDefl);

		double depthError = safeDepth - pos.z();
		double verticalSpeed = input.velocity().linear().z();
		double vzDamping = (depthError < 0.0 && verticalSpeed < 0.0) ? 2.6 : 1.2;
		double dampedDepthError = depthError - verticalSpeed * vzDamping;
		double pitchDist = Math.max(Math.min(distToTarget, 140.0), 48.0);
		double localFloorGap = terrain != null ? (pos.z() - terrain.elevationAt(pos.x(), pos.y())) : 200.0;
		double maxDivePitch = localFloorGap < 80.0 ? Math.toRadians(17.0) : Math.toRadians(27.0);
		double desiredPitch = Math.clamp(Math.atan2(dampedDepthError, pitchDist), -maxDivePitch, Math.toRadians(38.0));
		double pitchRate = input.velocity().angular().y();
		double pitchError = (desiredPitch - pose.pitch()) - pitchRate * 0.45;
		double sternPlanes = Math.clamp(pitchError / Math.toRadians(14.0), -maxDefl, maxDefl);

		// Dynamic cornering throttle: reduce throttle slightly on sharp close-range turns when well clear of terrain
		double throttle = 1.0;
		if (distToTarget < 240.0 && Math.abs(headingError) > Math.toRadians(55.0)
				&& input.speed() > 16.0 && localFloorGap > 65.0) {
			throttle = 0.35;
		}

		output.setThrottle(throttle);
		output.setRudder(rudder);
		output.setSternPlanes(sternPlanes);
	}

	private SonarContact selectBestActiveReturn(
			TorpedoInput input, Vec3 pos, double elapsedSec, double estOwnX, double estOwnY) {
		SonarContact best = null;
		double bestScore = Double.NEGATIVE_INFINITY;

		// Note: In SonarModel, torpedo listeners ONLY receive returns from submarines/ships (never other torpedoes).
		// Do not filter by c.classification() == TORPEDO, as a 15 m/s sprinting submarine with +1.5 sigma speed noise is classified as TORPEDO!
		for (SonarContact c : input.activeSonarReturns()) {
			if (c.range() <= 0) {
				continue;
			}
			double hitZ = Double.isFinite(c.estimatedDepth()) ? c.estimatedDepth() : targetZ;
			double dz = hitZ - pos.z();
			double horizRange = Math.sqrt(Math.max(0.0, c.range() * c.range() - dz * dz));
			double hx = pos.x() + Math.sin(c.bearing()) * horizRange;
			double hy = pos.y() + Math.cos(c.bearing()) * horizRange;

			if (isLikelyOwnSubmarine(hx, hy, elapsedSec, estOwnX, estOwnY)) {
				continue;
			}

			double distToExpected = hasTarget ? Math.hypot(hx - targetX, hy - targetY) : 0.0;
			double score = c.signalExcess() * 2.0 - distToExpected * 0.05;
			if (score > bestScore) {
				bestScore = score;
				best = c;
			}
		}
		return best;
	}

	private SonarContact selectBestPassiveContact(
			TorpedoInput input, Vec3 pos, double elapsedSec, double estOwnX, double estOwnY) {
		double bearingToOwn = ArgonMath.bearingTo(pos.x(), pos.y(), estOwnX, estOwnY);
		double distToOwn = Math.hypot(estOwnX - pos.x(), estOwnY - pos.y());
		SonarContact best = null;
		double bestScore = Double.NEGATIVE_INFINITY;

		// Note: In SonarModel, torpedo listeners ONLY hear submarines/ships (never other torpedoes).
		for (SonarContact c : input.sonarContacts()) {
			double angleFromOwn = Math.abs(ArgonMath.shortestAngleDelta(c.bearing(), bearingToOwn));
			double minSafeAngle = distToOwn < 800.0 ? Math.toRadians(55.0) : Math.toRadians(36.0);
			if (angleFromOwn < minSafeAngle) {
				continue;
			}
			if (hasTarget) {
				double expectedBrg = ArgonMath.bearingTo(pos.x(), pos.y(), targetX, targetY);
				double angleErr = Math.abs(ArgonMath.shortestAngleDelta(c.bearing(), expectedBrg));
				if (angleErr > Math.toRadians(80.0)) {
					continue;
				}
				double score = c.signalExcess() - Math.toDegrees(angleErr) * 0.5;
				if (score > bestScore) {
					bestScore = score;
					best = c;
				}
			} else if (c.signalExcess() > bestScore) {
				bestScore = c.signalExcess();
				best = c;
			}
		}
		return best;
	}

	private boolean isLikelyOwnSubmarine(double hx, double hy, double elapsedSec, double estOwnX, double estOwnY) {
		double distFromEstOwn = Math.hypot(hx - estOwnX, hy - estOwnY);
		double distFromTarget = hasTarget ? Math.hypot(hx - targetX, hy - targetY) : Double.POSITIVE_INFINITY;

		// Never acquire a contact that is closer to our parent submarine's estimated position than to the target
		if (distFromEstOwn < distFromTarget * 0.85) {
			return true;
		}

		// Before locking onto the enemy, reject anything on the launch half-plane behind the midpoint
		if (activeFixCount == 0 && hasTarget) {
			double attackDx = initTargetX - launchX;
			double attackDy = initTargetY - launchY;
			double initDistSq = attackDx * attackDx + attackDy * attackDy;
			if (initDistSq > 10_000.0) {
				double proj = ((hx - launchX) * attackDx + (hy - launchY) * attackDy) / initDistSq;
				if (proj < 0.42) {
					return true;
				}
			}
		}

		double maxSubSpd = config != null ? config.maxSubSpeed() : 15.0;
		double maxReachFromLaunch = maxSubSpd * elapsedSec + 110.0;
		double distFromLaunch = Math.hypot(hx - launchX, hy - launchY);
		if (distFromLaunch > maxReachFromLaunch) {
			return false;
		}
		return distFromEstOwn < (180.0 + 8.5 * elapsedSec) && distFromEstOwn + 120.0 < distFromTarget;
	}

	private boolean shouldDetonateAtCpa(TorpedoInput input, Vec3 pos, Pose pose, double dt) {
		Vec3 bow = ArgonMath.torpedoBow(pos, pose.heading(), pose.pitch());
		double estTargetHdg = Math.hypot(targetVx, targetVy) > 0.5
				? ArgonMath.normalizeAngle(Math.atan2(targetVx, targetVy))
				: pose.heading();
		double hullDist = ArgonMath.distanceToSubHull(
				bow.x(), bow.y(), bow.z(),
				targetX, targetY, targetZ,
				estTargetHdg, 0.0);
		if (hullDist > CPA_DETONATION_MAX_HULL_DIST) {
			return false;
		}

		Vec3 torpVel = input.groundVelocity();
		double relVx = torpVel.x() - targetVx;
		double relVy = torpVel.y() - targetVy;
		double relVz = torpVel.z() - targetVz;

		double toTgtX = targetX - bow.x();
		double toTgtY = targetY - bow.y();
		double toTgtZ = targetZ - bow.z();
		double dot = toTgtX * relVx + toTgtY * relVy + toTgtZ * relVz;
		if (dot > -10.0) {
			// Still closing toward target center or right at apex (let 5.0m hardware fuse trigger if direct hit)
			return false;
		}

		double nextHullDist = ArgonMath.distanceToSubHull(
				bow.x() + relVx * dt, bow.y() + relVy * dt, bow.z() + relVz * dt,
				targetX, targetY, targetZ,
				estTargetHdg, 0.0);
		return nextHullDist > hullDist + 0.05;
	}

	private double applyHorizontalObstacleBypass(Vec3 pos, double desiredHeading, double distToTarget) {
		if (terrain == null) {
			return desiredHeading;
		}
		double lookDist = Math.min(Math.max(distToTarget * 0.85, 240.0), 800.0);
		double minSafeFloor = -36.0;
		double tx = pos.x() + Math.sin(desiredHeading) * lookDist;
		double ty = pos.y() + Math.cos(desiredHeading) * lookDist;
		if (ArgonMath.isCorridorClear(terrain, battleArea, pos.x(), pos.y(), tx, ty, minSafeFloor, 120.0, 35.0)) {
			return desiredHeading;
		}

		int[] offsetsDeg = {12, -12, 24, -24, 36, -36, 50, -50, 65, -65, 80, -80, 100, -100};
		for (int deg : offsetsDeg) {
			double cand = ArgonMath.normalizeAngle(desiredHeading + Math.toRadians(deg));
			double cx = pos.x() + Math.sin(cand) * lookDist;
			double cy = pos.y() + Math.cos(cand) * lookDist;
			if (ArgonMath.isCorridorClear(terrain, battleArea, pos.x(), pos.y(), cx, cy, minSafeFloor, 120.0, 35.0)) {
				return cand;
			}
		}
		return desiredHeading;
	}

	private double computeSafeDepth(
			Vec3 pos, double currentHeading, double desiredHeading,
			double desiredDepth, double distToTarget, double clearance) {
		if (terrain == null) {
			return Math.min(desiredDepth, MIN_SURFACE_DEPTH);
		}
		double localFloor = terrain.elevationAt(pos.x(), pos.y());
		for (int deg = 0; deg < 360; deg += 45) {
			double rad = Math.toRadians(deg);
			double f = terrain.elevationAt(pos.x() + Math.sin(rad) * 35.0, pos.y() + Math.cos(rad) * 35.0);
			if (f > localFloor) {
				localFloor = f;
			}
		}
		double floorCeiling = localFloor + clearance;
		double maxLook = Math.min(Math.max(distToTarget, 260.0), 560.0);
		double midHeading = ArgonMath.normalizeAngle(
				currentHeading + 0.5 * ArgonMath.shortestAngleDelta(currentHeading, desiredHeading));

		double[] headings = {
				currentHeading,
				ArgonMath.normalizeAngle(currentHeading + Math.toRadians(20.0)),
				ArgonMath.normalizeAngle(currentHeading - Math.toRadians(20.0)),
				midHeading,
				desiredHeading,
				ArgonMath.normalizeAngle(desiredHeading + Math.toRadians(15.0)),
				ArgonMath.normalizeAngle(desiredHeading - Math.toRadians(15.0))
		};
		for (double h : headings) {
			double sinH = Math.sin(h);
			double cosH = Math.cos(h);
			for (double d = 30.0; d <= maxLook; d += 35.0) {
				double floor = terrain.elevationAt(pos.x() + sinH * d, pos.y() + cosH * d);
				// Demand full ridge height immediately within 440m so the torpedo climbs well before impact
				double requiredHere = (floor + clearance) - Math.max(0.0, (d - 440.0) * 0.14);
				if (requiredHere > floorCeiling) {
					floorCeiling = requiredHere;
				}
			}
		}
		return Math.min(Math.max(desiredDepth, floorCeiling), MIN_SURFACE_DEPTH);
	}
}
