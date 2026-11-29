package se.hirt.searobots.sub.geminiargon4;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.Vec3;

/**
 * Mathematical, geometric, intercept, and terrain analysis utilities for Gemini Argon 4.
 */
public final class ArgonMath {

	/** Submarine rudder & stern planes stall at 25 deg out of 45 deg max deflection (25/45 = 0.5556). */
	public static final double SUB_MAX_UNSTALLED_DEFLECTION = 25.0 / 45.0;

	/** Torpedo fins stall at 30 deg out of 45 deg max deflection (30/45 = 0.6667). */
	public static final double TORP_MAX_UNSTALLED_DEFLECTION = 30.0 / 45.0;

	/** Prime TDMA ping period (> 50-tick torpedo cooldown) so own-torpedo pings have a deterministic acoustic slot. */
	public static final long OWN_TORP_PING_PERIOD = 53L;

	/** Tick phase (tick % 53) on which GeminiArgon4Torpedo requests an active sonar ping. */
	public static final long OWN_TORP_PING_PHASE = 17L;

	/** Tick phase (tick % 53) on which SonarModel emits the 220 dB ping from GeminiArgon4Torpedo. */
	public static final long OWN_TORP_ECHO_PHASE = 18L;

	// Standard submarine collision ellipsoid parameters
	private static final double SUB_SEMI_LENGTH = 38.0;
	private static final double SUB_SEMI_BEAM = 5.5;
	private static final double SUB_SEMI_HEIGHT = 4.5;
	private static final double SUB_UP_OFFSET = 0.11;

	private ArgonMath() {
	}

	public static double normalizeAngle(double radians) {
		double a = radians % (2.0 * Math.PI);
		return a < 0 ? a + 2.0 * Math.PI : a;
	}

	public static double shortestAngleDelta(double from, double to) {
		double diff = normalizeAngle(to - from);
		return diff > Math.PI ? diff - 2.0 * Math.PI : diff;
	}

	public static double bearingTo(double fromX, double fromY, double toX, double toY) {
		return normalizeAngle(Math.atan2(toX - fromX, toY - fromY));
	}

	/**
	 * Computes a 2D lead intercept point (ix, iy) and time-to-intercept (tGo).
	 * Returns double[]{ix, iy, tGo}.
	 */
	public static double[] computeLeadIntercept(
			double shooterX, double shooterY, double shooterSpeed,
			double targetX, double targetY, double targetVx, double targetVy,
			double maxLeadSeconds) {
		double dx = targetX - shooterX;
		double dy = targetY - shooterY;
		double dist = Math.hypot(dx, dy);
		double effSpeed = Math.max(shooterSpeed, 1.0);

		if (!Double.isFinite(targetVx) || !Double.isFinite(targetVy) || dist < 1.0) {
			return new double[] {targetX, targetY, dist / effSpeed};
		}

		double tv2 = targetVx * targetVx + targetVy * targetVy;
		double a = tv2 - effSpeed * effSpeed;
		double b = 2.0 * (dx * targetVx + dy * targetVy);
		double c = dx * dx + dy * dy;

		double tGo = dist / effSpeed;
		if (Math.abs(a) < 1e-6) {
			if (Math.abs(b) > 1e-6 && -c / b > 0) {
				tGo = -c / b;
			}
		} else {
			double disc = b * b - 4.0 * a * c;
			if (disc >= 0) {
				double sqrtDisc = Math.sqrt(disc);
				double t1 = (-b - sqrtDisc) / (2.0 * a);
				double t2 = (-b + sqrtDisc) / (2.0 * a);
				double best = Double.POSITIVE_INFINITY;
				if (t1 > 0 && t1 < best) {
					best = t1;
				}
				if (t2 > 0 && t2 < best) {
					best = t2;
				}
				if (Double.isFinite(best)) {
					tGo = best;
				}
			}
		}

		double clampedT = Math.clamp(tGo, 0.0, maxLeadSeconds);
		return new double[] {
				targetX + targetVx * clampedT,
				targetY + targetVy * clampedT,
				clampedT
		};
	}

	/**
	 * Returns the shallowest (highest Z) sea floor elevation along the segment from (x0, y0) to (x1, y1).
	 */
	public static double worstFloorAlongLine(
			TerrainMap terrain, double x0, double y0, double x1, double y1, double stepMeters) {
		if (terrain == null) {
			return -500.0;
		}
		double dx = x1 - x0;
		double dy = y1 - y0;
		double dist = Math.hypot(dx, dy);
		int steps = Math.max(1, (int) Math.ceil(dist / Math.max(stepMeters, 10.0)));
		double worst = Double.NEGATIVE_INFINITY;
		for (int i = 0; i <= steps; i++) {
			double t = (double) i / steps;
			double f = terrain.elevationAt(x0 + dx * t, y0 + dy * t);
			if (f > worst) {
				worst = f;
			}
		}
		return worst;
	}

	/**
	 * Checks whether the straight 2D line from (x0, y0) to (x1, y1) stays inside the battle area
	 * and over water at least as deep as {@code maxFloorZ} (e.g. -65.0).
	 */
	public static boolean isCorridorClear(
			TerrainMap terrain, BattleArea area,
			double x0, double y0, double x1, double y1,
			double maxFloorZ, double boundaryMargin, double stepMeters) {
		double dx = x1 - x0;
		double dy = y1 - y0;
		double dist = Math.hypot(dx, dy);
		int steps = Math.max(1, (int) Math.ceil(dist / Math.max(stepMeters, 15.0)));
		for (int i = 1; i <= steps; i++) {
			double t = (double) i / steps;
			double x = x0 + dx * t;
			double y = y0 + dy * t;
			if (area != null && area.distanceToBoundary(x, y) < boundaryMargin) {
				return false;
			}
			if (terrain != null && terrain.elevationAt(x, y) > maxFloorZ) {
				return false;
			}
		}
		return true;
	}

	/**
	 * Computes approximate distance from a world point (px, py, pz) to a submarine hull ellipsoid
	 * centered at (subX, subY, subZ) with given heading and pitch.
	 */
	public static double distanceToSubHull(
			double px, double py, double pz,
			double subX, double subY, double subZ,
			double subHeading, double subPitch) {
		double sinH = Math.sin(subHeading), cosH = Math.cos(subHeading);
		double sinP = Math.sin(subPitch), cosP = Math.cos(subPitch);
		double fwdX = sinH * cosP, fwdY = cosH * cosP, fwdZ = sinP;
		double rightX = cosH, rightY = -sinH;
		double upX = -sinH * sinP, upY = -cosH * sinP, upZ = cosP;

		double cx = subX + upX * SUB_UP_OFFSET;
		double cy = subY + upY * SUB_UP_OFFSET;
		double cz = subZ + upZ * SUB_UP_OFFSET;

		double dx = px - cx, dy = py - cy, dz = pz - cz;
		double localFwd = dx * fwdX + dy * fwdY + dz * fwdZ;
		double localRight = dx * rightX + dy * rightY;
		double localUp = dx * upX + dy * upY + dz * upZ;

		double normFwd = localFwd / SUB_SEMI_LENGTH;
		double normRight = localRight / SUB_SEMI_BEAM;
		double normUp = localUp / SUB_SEMI_HEIGHT;
		double normDist = Math.hypot(Math.hypot(normFwd, normRight), normUp);
		if (normDist <= 1.0) {
			return 0.0;
		}

		double beamRatio = (SUB_SEMI_BEAM * SUB_SEMI_BEAM) / (SUB_SEMI_LENGTH * SUB_SEMI_LENGTH);
		double heightRatio = (SUB_SEMI_HEIGHT * SUB_SEMI_HEIGHT) / (SUB_SEMI_LENGTH * SUB_SEMI_LENGTH);
		double lower = 0.0;
		double upper = normDist - 1.0;
		for (int i = 0; i < 32; i++) {
			double mid = 0.5 * (lower + upper);
			double f = normFwd / (1.0 + mid);
			double r = normRight * (beamRatio / (beamRatio + mid));
			double u = normUp * (heightRatio / (heightRatio + mid));
			if (f * f + r * r + u * u > 1.0) {
				lower = mid;
			} else {
				upper = mid;
			}
		}
		double lambda = 0.5 * (lower + upper);
		double nearFwd = localFwd / (1.0 + lambda);
		double nearRight = localRight * (beamRatio / (beamRatio + lambda));
		double nearUp = localUp * (heightRatio / (heightRatio + lambda));
		return Math.hypot(Math.hypot(localFwd - nearFwd, localRight - nearRight), localUp - nearUp);
	}

	/**
	 * Computes the world position of the torpedo's bow (nose tip, 2.5m ahead of center).
	 */
	public static Vec3 torpedoBow(Vec3 pos, double heading, double pitch) {
		double cosP = Math.cos(pitch);
		double sinP = Math.sin(pitch);
		return new Vec3(
				pos.x() + Math.sin(heading) * cosP * 2.5,
				pos.y() + Math.cos(heading) * cosP * 2.5,
				pos.z() + sinP * 2.5);
	}
}
