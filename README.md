# Foresight

Rust visual perception, motion prediction and navigation assistance, with a game-specific profile for the classic Flash version of N: The Way of the Ninja.

## v0.4.0 — learned drone patrols

F2 cycles patrol visualization: observed + learned, off, learned only. The green line is the synchronized confirmed loop, gray-green is a retained unsynchronized loop, pale blue is the recent unconfirmed observation trace. Orange shows a timed prediction for the next 0.8 seconds along a synchronized loop; otherwise a short linear hint is shown only when no loop has been learned. The label displays estimated period or learning/syncing status.

Each stable drone ID records timestamped observations. Ramer-Douglas-Peucker simplifies the path for display while preserving timed samples for prediction, including back-and-forth paths. A loop is accepted only after two consecutive approximate traversals agree in space and time, including the seam; stationary jitter is rejected. New sustained deviations suspend the current prediction and start a candidate trace. Up to four learned patterns per drone are retained; phase reacquisition compares recent timed samples rather than just nearest position. Pauses, lost tracks, discontinuities and restarts clear unfinished samples and phase, not learned loops. F11 clears all patterns and IDs; learning is in memory only. Current bounds: periods 0.8–40 s, up to 85 s history, approximate tolerance scaled by window size. A long or nonperiodic route remains unconfirmed. Crossing/overlapping sprites can still cause identity errors. These are learned models, not guaranteed game-script trajectories.

## v0.3.0 — persistent N level model

Run `cargo run --release` on Windows, then focus the standalone Flash Player game. F10 attaches manually. Start on a fresh level, ideally at the waiting/restart dialog, and use F11 to calibrate. Three consistent frames lock a level inventory. IDs are persistent within that calibration epoch, **not engine IDs**. Reset when changing levels; automatic level identification is not implemented. Resizing or adjusting scale also resets the level.

| Key | Action |
|---|---|
| F3 | Save a clean capture to foresight-clean-frame.ppm |
| F4 | Switch capture mode |
| F5 / F6 | Adjust scale and reset calibration |
| F7 | Seed ninja association at cursor (not a permanent origin) |
| F8 | Select a recognized non-hazard object near cursor |
| X | Toggle objective bearing |
| F9 | Hide/show |
| F10 | Attach foreground window |
| F11 | Reset level and IDs |
| F12 | Exit |

### Capture isolation

PrintWindow requests the game client directly, without our overlay. If unavailable/blank, Foresight hides its own window, waits for desktop composition, then captures the screen. This fallback may flicker. F4 can switch modes if Flash returns stale imagery. Keep the game client fully on screen. F3 writes the input frame, not the overlay; useful for troubleshooting.

### Model and semantics

- Gold, mine, potential exit switch and door are fixed objects. A stable inventory is calibrated once. Gold is marked collected only after repeated absence near an estimated player. Missing detections do not create new objects. Gold collection and level reset remain heuristic.
- Drone IDs use gated one-to-one matching. Center is the bounding-box midpoint, not the changing color centroid. Motion uses several observations, rejects small jitter and large speed jumps, and is suppressed during centered modal panels, focus loss and uncertain tracks. The 0.25s extrapolation is a fallback until the v0.4 patrol learner confirms a loop.
- A centered bordered panel is a modal-state cue, not OCR; it covers the supplied "ouch... press JUMP to continue" layout and may also match other messages. No distinction between ready/dead is claimed. Running is inferred after the panel disappears for three observations.
- Ninja recognition is a conservative black stick-figure heuristic; if ambiguous, there is no player origin. Door/switch are candidate detections, and activation/open state is unknown.
- Cyan drone body radius 18 reference pixels, red drone clearance 32; mine body 8, clearance 24; gold marker 9. These display values are constant per calibrated scale. None are verified engine hitboxes. Actual hitbox/trigger/collection parameters are explicit optional fields in NinjaSpec, unset until verified for the SWF.
- X shows a target bearing from a recognized ninja, not a walkable or safe route. Switch is the default objective when recognized. Exit activation and physically valid jumps are not yet modeled.

The next accuracy improvement is importing the actual level map (N/NED userlevel text or an SWF-derived level export) and version-specific physics constants, then fitting observed drone patrols and planning time-dependent jump/walk edges with terrain and hazard checks. See [Metanet's collision tutorial](https://www.metanetsoftware.com/2016/n-tutorial-a-collision-detection-and-response) for the tile collision approach. No process memory reads or game input injection.

## Portable library

`cargo test` runs geometry, motion, vision, navigation and level-state tests. The original standalone lab is optional: `cargo run --example lab --features lab`.
