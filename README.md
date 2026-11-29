# SeaRobots — Gemini Argon 4

A clean-room autonomous submarine (`GeminiArgon4Submarine`) and torpedo (`GeminiArgon4Torpedo`) controller for the [SeaRobots](https://github.com/thegreystone/searobots) League.

## Architecture Highlights

- **Acoustic TDMA IFF (`ArgonMath.OWN_TORP_PING_PERIOD = 53`)**: Own torpedoes emit active sonar pings only on their deterministic TDMA tick slot (`(tick % 53) == 17`, received on `(tick % 53) == 18`), allowing the parent submarine to distinguish enemy torpedo pings from its own torpedoes with 100% precision even along the launch corridor or in the rear baffles during full-speed sprints.
- **Paired Warhead Salvo (`6.2m` + `13.5m` Hardware Proximity Fuses)**: Since a single proximity-fused torpedo (`minFuseRadius = 5.0m`) deals at most `972 HP` (`< 1000 HP`), salvos pair a primary high-damage shot (`fuseRadius = 6.2m`, `921 HP`) with an atomic follow-up finisher (`fuseRadius = 13.5m`, `639 HP`) spaced `3.7s` (`~83m`, outside the `68m` torpedo minimum turning circle) apart.
- **Universal 360° Terrain & Boundary Safety Filter**: Proactive multi-axis ridge-crest lookahead across the turning arc, asymmetric vertical-velocity damping near both the seafloor and the surface, and unstalled control-surface deflection clamping (`25°/45° = 0.5556` for submarines, `30°/45° = 0.6667` for torpedoes).
- **15 m/s Basin-Curving Evasion Sprint & Snap Counter-Fire**: Outruns incoming torpedoes along deep-water corridors while snapping off 2-torpedo counter-fire salvos at full throttle when range permits.

## Quick Commands

- `mvn test` — Run unit tests, standalone `javac` verification, and solo/combat smoke tests.
- `mvn -Pcheck` — Run the SeaRobots League pre-flight check.
- `mvn -Pmatch33 -Dopponent=all` — Run 33 parallel headless league matches against all built-in opponents (`Default`, `Gemini`, `Claude`, `Codex`).
- `mvn -Pwatch` — Watch live in the 3D viewer.
