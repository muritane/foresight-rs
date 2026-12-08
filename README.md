# Foresight

A modular Rust framework for visual tracking, motion prediction, spatial analysis and navigation overlays. Inspired by the observation-driven prediction in [tank-rust](https://github.com/muritane/tank-rust) and the contextual blue navigation guide in Dead Space.

## v0.1.0 — navigation laboratory

```sh
cargo run --release
cargo test
```

The standalone Macroquad demonstration uses a synthetic scene. Click a reachable destination, move with arrow keys, and press X to show or hide the cyan navigation route. It replans around walls and penalizes an illustrative red hazard region. An orange moving object is detected from synthetic RGB frames and its estimated trajectory is displayed.

## Reusable library

- `vision`: RGB connected-component detection and detector interface for future templates and learned models.
- `motion`: timestamped observations, velocity smoothing, heuristic confidence decay and acceleration-based trajectories with caller-supplied collision checks.
- `geometry`: circle containment and segment intersection, suitable for configured blast or collection radii.
- `navigation`: weighted A* on a four-neighbor occupancy grid, returning no route when blocked.

The library does not depend on the demo renderer. The same prediction algorithms can consume detections from game capture, recorded frames or direct simulation telemetry. Coordinates are scene pixels and time is seconds. The demonstration uses a coarse RGB grid to make tracking uncertainty visible.

## Roadmap

1. Windows window capture and click-through transparent overlay; capture/overlay coordinates must be calibrated for DPI and letterboxing.
2. Configurable game profiles: object classes, color/template detectors, approximate radii and movement models.
3. Multi-object association with persistent IDs, missed detections and uncertainty envelopes.
4. Goal selection from detected objects, weighted route replanning and animated route guidance.
5. Platformer movement graph: walk, jump, wall-jump and fall edges, with trajectory validation for N: The Way of the Ninja.
6. Recorded-frame fixtures and quantitative prediction validation.

This version is a standalone prototype, not a live game overlay. It does not read process memory, inject code or send inputs to other applications. Routes and hazard regions are estimates, not guarantees. The current top-down planner cannot establish physically feasible platformer jumps or predict hidden game state. Hazard costs are soft penalties, not hard safety boundaries.
