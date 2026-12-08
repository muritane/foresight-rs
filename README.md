# Foresight

Rust visual perception, motion prediction and navigation assistance, with a game-specific profile for the classic Flash version of N: The Way of the Ninja.

## v0.13.0 — compact observed route coverage

Each unit keeps a persistent union of approximately collinear observed segments, independently of the bounded timestamped samples used to validate timing. Consecutive measured positions within a 3-reference-pixel margin extend an existing segment only when they reach beyond its endpoints. Repeated traversal of already covered space does not add another polyline. Disconnected observations are not joined across temporal gaps above 0.28 s. G displays these compact candidate edges alongside confirmed graph routes; F2 shows the compact line endpoints and observed reversal markers. Small per-unit colored rings mark extent endpoints; cyan rings mark first-turn evidence and larger green rings mark repeated turns. The geometry is capped at 256 segments and 256 turn markers per unit. A very complex or noisy path can remain fragmented; no exact geometry is claimed.

Live arrows and the T timeline use a synchronized timed patrol first. Otherwise, a purple provisional estimate projects recent measured speed onto one unambiguous observed line segment. It may reverse at an endpoint only after at least two observed reversals near that endpoint in the corresponding direction. If a route ends without turn evidence, has ambiguous branches, or lacks motion evidence, the forecast becomes unknown rather than extrapolating outside the observed region. Recorded restart prefixes remain replay evidence, not a guarantee of future behavior. Terrain clipping remains active. This is a conservative model; provisional reflections do not yet model turn dwell time or acceleration, and general branch traversal requires a confirmed timed patrol.

Compact routes persist in the existing v6 cache using an optional field. Older caches retain timed patrols and rebuild spatial coverage from saved measured openings when available. No identity-matching changes are made; the coupled body/dot tracker is unchanged. Raw observation history is still bounded and retained separately for periodic validation, not rendered as an accumulating trace.

## v0.12.0 — coupled octagonal body and dot tracking

The previous non-passing corridor assumption was wrong for the reported pass-through behavior. Live association no longer imposes fixed spatial order or simulates inter-drone bounces; the forecast likewise permits overlap (terrain handling remains approximate). A real observed turn is permitted. Measured center displacement sets translation; eye orientation and its rotation provide independent matching evidence, not forced velocity reversal.

The new sprite detector fits the eight-sided dark outline and cyan interior together. A cyan connected component only proposes a center; candidate centers are also reconstructed from nearby isolated dark eyes when a component is clipped. A fit must have support around nearly the whole outline and across the cyan interior. The eye is associated with that fitted center; multiple possible eyes invalidate the fit. In an overlap, a complete foreground sprite remains a valid observation, while the other drone is kept as an unmatched, coasting identity. No synthetic hidden position enters patrol history. The global matcher compares body prediction, coupled orientation and eye location, permits unmatched tracks and withholds near-tied assignments. A completely obscured unit cannot be identified from its pixels; long/ambiguous gaps still limit recovery.

Cyan octagons now show the fitted body (not a collision hitbox), white marks show the paired eye, and gray marks denote estimated hidden states. The HUD shows outline-fit count. A new cache, foresight-patrols-v6.json, isolates this change from previously swapped paths. Prior files are untouched. Tests include rasterized overlapping sprites and a pass-through with one hidden drone. Live capture is still subject to sampling rate and sprite palette/scale accuracy.

## v0.11.0 — orientation-first association and hidden-unit hypotheses

The dark dot is now a tracked visual feature with its own image coordinates and facing state. For horizontal drones, left/right → downward-facing → opposite lateral facing is modeled as a turn; a downward dot does not imply downward translation or change the horizontal corridor. Substantial measured vertical translation can invalidate the corridor. The association cost prioritizes heading/turn state and nearby motion, with no learned patrol or periodic phase used for live identity matching. At restart, the recorded opening anchor is still used.

Isolated horizontal rows use an order-constrained dynamic program over all drones and observations together. It permits missing detections and rejects near-tied matches; it cannot assign a later drone to an earlier position by crossing another assigned drone. Original rank is retained across long occlusions for drones still in their calibrated horizontal band. Other geometry uses the global one-to-one matcher. A shared blob near multiple known drones is excluded from measured position history. If its visible dot has one clearly compatible identity, only that drone's orientation is updated; remaining identities are retained as occluded with independent estimated movement, not fabricated observations. Unresolved dots are not assigned. The dot does not uniquely identify visually identical drones, and oversized/fully merged sprites without a reliable body/dot detection remain unresolved. The assumed downward turn sequence and non-passing corridor model are based on the user's observations, not verified Flash code.

White dot rings/arrows show measured dot position and heading, TURN labels show the intermediate pose, gray arrows/labels show hidden hypotheses, and the HUD counts dot-only updates. Previous cached routes may contain identity swaps: v0.11 uses foresight-patrols-v5.json, preserving older cache files. Post-death learning remains enabled when the world moves.

## v0.10.0 — drone heading and independent post-death learning

The centered death dialog no longer calls stop on drones. Player state and drone-world movement are independent. Drones are tracked while their observed centers continue moving even after death. In a genuinely still world, duplicate time samples are suppressed after a short grace period. A new attempt or lost capture still breaks timing continuity. The opening is checkpointed at death and continues extending during visible post-death movement until a restart or capture interruption. T while waiting is restart preview; Shift+T captures a live timeline including moving drones behind the death dialog.

The detector extracts the isolated dark internal dot inside each cyan drone body (not the outer outline). White arrows display observed facing; the HUD reports heading coverage and live sample count. Even during frozen timeline inspection, a separate LIVE tracker status shows whether background learning is continuing. Slow movement accumulates against a reference instead of requiring a large per-frame displacement. The dot is a direction cue, not a unique identifier. Association combines position, reflected velocity, observed facing, and an order-preserving constraint for nearby, approximately collinear drones with horizontal or vertical motion. On a suspected impossible crossing, assignments are corrected if both alternatives are valid or withheld. This assumes same-corridor units bounce rather than pass through each other; diagonal encounters and long occlusions remain uncertain. Previous pass-through cache entries can contain swapped IDs, so the new cache is foresight-patrols-v4.json; older files remain untouched.

## v0.9.0 — restart-relative learning and opportunity preview

Patrol learning no longer loses all evidence on death. A separate per-drone recording captures measured positions relative to the first nonmodal frame of a restart. On death, the longest compatible opening is retained, including incomplete routes, and stored with the existing level cache. Shorter repeated attempts do not fabricate additional cycles; longer attempts extend the available evidence if the first second agrees. Missing samples remain gaps; focus loss archives the valid measured opening and ends the attempt without stitching later observations to it. The restart clock is an observation estimate, not the Flash simulation clock. Begin with a visible restart dialog and at least one active attempt. Old v3 cache files remain readable (optional new recording field).

Press T while waiting/dead to preview a hypothetical restart, starting at recorded opening positions instead of death positions. R labels are recorded prior-attempt positions reused conditionally; orange is a synchronized model and purple ? is provisional continuation. No unobserved route is declared a closed loop. O toggles the sampled opportunity dot map; P selects the cursor location in inspection mode and displays its estimated occupancy intervals over the next five seconds. Green is model-clear, amber is conditional on replay/provisional motion, red in the probe is blocked and gray is unknown. A missing drone prevents a clear designation. Uses approximate terrain and clearance values; not a guarantee of safe or reachable movement. Player action simulation (walk/jump/wall-jump), switch activation and route optimization are not implemented. Press T again for a new anchor after more evidence.

## v0.8.0 — encounter-aware tracking, shared lanes and provisional timeline

The reported N drones reverse on head-on encounters. The new approximate profile uses a 28-reference-pixel contact spacing, opposite-direction and collinearity tests, and substeps to predict pair reversals. Perpendicular crossings are not treated as head-on collisions. Association favors the reflected position when a meeting is predicted and reduces the old continuation bias. Fixed IDs and missing-observation handling remain. Contact spacing, turning dynamics and dense simultaneous impacts are not verified engine physics.

T now includes provisional future states from recent measured velocities even when no patrol is confirmed. Orange denotes synchronized periodic predictions; purple question-mark markers denote provisional group simulation. Wall response is approximate; unknown tracks are still unknown, and a waiting/dead anchor does not simulate a hypothetical restart. The five-second forecast is frozen at T; leave and reenter T for a new anchor. The HUD explains forecast coverage.

G shows shared graph segments as individual parallel colored lanes per unit, merging reciprocal directions for display only. Solid lanes are confirmed patrols; dashed lanes are candidate observation traces and do not become timed routes. During an occlusion the tracker retains a separate encounter-aware hypothesis without writing it into measured history. Real coordinates are unchanged. Unit labels use leader lines and staggered rows to reduce overlap in live and inspection views. F2 still controls ordinary traces. Previous cache v2 may contain pass-through identity errors, so v0.8 uses foresight-patrols-v3.json without deleting older files. Relearn on a fresh level.

## v0.7.0 — time inspection and shared patrol graph

Press **T** to freeze an inspection anchor from the currently calibrated model. The live game and tracker continue; this does not pause or rewind Flash. The lower timeline shows up to 30 seconds of in-memory recorded model states and five seconds of frozen forecasts. Hold Ctrl and move the cursor along the bottom bar (no click required), or use [ and ] to step by 0.1 seconds. Home returns to the anchor; T exits inspection. Past observations are snapshots, not recorded video; gaps are explicitly unknown. Future positions are generated only from currently visible, phase-synchronized patrols and stop at detected solid cells. Future player movement, collection, exit activation and other interactions are not simulated. Gray marks estimated occlusion; cyan marks observed drone positions; orange marks model forecasts. Recalibration clears the timeline. No timeline data is stored on disk.

Press **G** to toggle the shared patrol graph. The graph indexes confirmed timed patrols on a grid with 12 reference pixel spacing and directed edges, retaining each unit/pattern's ordered traversal and timing independently. Shared edges are purple; ordinary edges are green-blue with small direction ticks. Nodes are spatial indices, not a replacement for continuous positions. Repeated visits and reversals remain in the traversal. Overlapping graph paths do not let units switch paths. Inspection freezes the graph with its anchor. Existing F1 terrain and F2 trace controls are unchanged. The cache format is unchanged.

Future player navigation should use a separate graph of reachable states (position, velocity, contact state, time), with simulated walk/wait/jump/fall/wall-jump edges. Validate each edge against actual collision geometry, moving drone predictions and uncertain hazards. The current patrol graph is not that player navigation graph; movement primitives and opportunity-window planning are not yet implemented.

## v0.6.0 — overlap-aware patrol learning and terrain

The level retains the calibrated number of drone IDs. The HUD separates fixed inventory, raw detected blobs, confidently matched drones, temporarily coasting drones and unknown drones. A pair of overlapping sprites can produce one blob: when two predicted centers are close and only one nearby component is detected, that component is not fed into either history. Short gaps (up to 1.25 s) keep the last association velocity and history. Gray circles show provisional positions, not observed objects. Hungarian matching uses predicted positions and a soft velocity dot-product penalty against premature reversal. Actual reversals remain possible; no drone-drone collision constraint is imposed. Longer gaps suspend phase/history but retain IDs and confirmed routes.

Patrol confirmation now needs three timed traversals, sufficient actual observation coverage, and a best-fit period rather than the first short recurrence. Interpolated gaps are not validation evidence. History is capped at 125 s and 3,200 samples. Previously saved short false loops are not automatically trusted: v0.6 uses a new `foresight-patrols-v2.json` cache, leaving the v0.5 file untouched. Relearn the level once. F11 resets live calibration and restores v0.6 models if matched.

F1 toggles the terrain overlay: green = potential floor surface, purple = other solid/free boundary. The screenshot-specific gray palette is accumulated across clean frames; unknown pixels (sprites, UI, ambiguous colors) are not solid. This is a sampled visual mask, not an exact level mesh; outside the game viewport can resemble free space. Orange forecasts stop before detected solid cells, but terrain is not used as a hard drone identity constraint. Physical player routing still requires an accurate collision map and movement model. No exact turning acceleration or collision radius is inferred.

## v0.5.0 — persistent patrols and simultaneous association

Confirmed timed patrols are automatically saved to `foresight-patrols.json` in the working directory. The cache matches levels using client dimensions, scale, drone count and a one-to-one comparison of static landmark kinds/positions (including gold); it is an approximate visual signature, not a true game level ID. Calibrate on a fresh level with all gold present. Same resolution/scale is required. F11 recalibrates and reloads a uniquely matching cache; it no longer deletes saved patrols. To forget all learned levels, close Foresight and rename/delete the JSON file. Invalid/unreadable caches disable writes rather than overwriting them.

The saved models include stable Foresight IDs, initial anchor positions, simplified geometry, timed samples, period and fit error. Live phase is never saved as truth. After death or restart, Hungarian minimum-cost assignment matches all units at once to observed centers, with optional unmatched rows and global ambiguity rejection. Live motion dominates continuous tracking; when reacquiring, distance to saved path and a weak initial-anchor prior are used. Direction/phase is checked by the existing timed-history learner before periodic prediction. Identical overlapping routes or missing detections may remain unresolved; this is not a joint shared-clock phase solver.

F2 default mode shows the learning trace in bright cyan with vertices and start ID, alongside green synchronized loops, gray retained loops and orange predictions. The most recent interrupted trace remains visible in muted blue-gray during an attempt/restart but is not a confirmed route or stored on disk. Labels show observation duration or learned period; HUD shows matched/total drones and restored models. Unmatched units retain saved patterns but do not produce predictions. Up to 64 cached level signatures; four confirmed patterns per drone. Cache is updated at most once per second and flushed on F12. Cache and debug frame are ignored by Git.

## v0.4.0 — learned drone patrols

F2 cycles patrol visualization: observed + learned, off, learned only. The green line is the synchronized confirmed loop, gray-green is a retained unsynchronized loop, pale blue is the recent unconfirmed observation trace. Orange shows a timed prediction for the next 0.8 seconds along a synchronized loop; otherwise a short linear hint is shown only when no loop has been learned. The label displays estimated period or learning/syncing status.

Each stable drone ID records timestamped observations. Ramer-Douglas-Peucker simplifies the path for display while preserving timed samples for prediction, including back-and-forth paths. A loop is accepted only after two consecutive approximate traversals agree in space and time, including the seam; stationary jitter is rejected. New sustained deviations suspend the current prediction and start a candidate trace. Up to four learned patterns per drone are retained; phase reacquisition compares recent timed samples rather than just nearest position. Pauses, lost tracks, discontinuities and restarts clear unfinished samples and phase, not learned loops. F11 clears live calibration; v0.5 restores saved confirmed patterns on a matching level. Current bounds: periods 0.8–40 s, up to 85 s history, approximate tolerance scaled by window size. A long or nonperiodic route remains unconfirmed. Crossing/overlapping sprites can still cause identity errors. These are learned models, not guaranteed game-script trajectories.

## v0.3.0 — persistent N level model

Run `cargo run --release` on Windows, then focus the standalone Flash Player game. F10 attaches manually. Start on a fresh level, ideally at the waiting/restart dialog, and use F11 to calibrate. Three consistent frames lock a level inventory. IDs are persistent within that calibration epoch, **not engine IDs**. Reset when changing levels; v0.5 uses approximate static-landmark cache matching. Resizing or adjusting scale also resets the level.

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
