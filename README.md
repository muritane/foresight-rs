# Foresight

A modular Rust framework for visual tracking, motion prediction, spatial analysis and navigation overlays. Inspired by [tank-rust](https://github.com/muritane/tank-rust) and the contextual blue guide in Dead Space.

## v0.2.0 — N: The Way of the Ninja (Windows)

1. Launch the original N SWF in Adobe Flash Player (windowed or maximized, not exclusive fullscreen).
2. Open a terminal in this repository and run:

   ```sh
   cargo run --release
   ```

3. Focus the game window. Foresight automatically attaches to titles containing Flash Player, Way of the Ninja or Ruffle. If it does not attach, press F10 while the desired game window is focused.
4. You should see a transparent overlay above the real game: gold rings around gold, cyan rings around cyan drones, red estimated danger rings around mines, and orange short-term velocity arrows on moving drones.

The overlay does not take keyboard focus or inject game input. It hides when the attached game loses focus. It observes visible client-area pixels via Windows GDI desktop capture, not Flash internals. Keep the game client fully on screen. Hardware-accelerated or protected surfaces may not capture correctly; this is a first compatibility prototype for the standalone Flash player.

### Controls

| Key | Action |
|---|---|
| F5 / F6 | Decrease / increase detection size scale |
| F7 | Set manual guide origin at cursor (e.g. ninja's position) |
| F8 | Set target at cursor; snap to nearby detected gold |
| X | Toggle the blue guide |
| F9 | Hide/show overlay |
| F10 | Attach the currently focused window |
| F12 | Exit Foresight |

F7 and F8 produce a **straight bearing guide**, not a physically feasible platformer route. The origin is manual, not a tracked ninja. The first detector profile is tuned to the supplied N screenshot (cyan octagonal drones, gold squares, dark mine centers with red surroundings). Not all N enemy types or skins are recognized. Radii are approximate visual indicators, not verified collision/explosion/collection sizes. The motion arrows extrapolate observed motion by 0.35 seconds; they do not simulate drone turns or obstacle collisions.

### Development

```sh
cargo test
cargo check --all-targets
cargo run --example lab --features lab
```

The previous synthetic laboratory is retained as an optional example; it is no longer the default executable. The portable core remains independent of Win32 and the demo renderer.

- vision: RGB connected-component detection and detector interface.
- ninja: screenshot-derived object classification and gold target selection.
- tracking: nearest-neighbor association, persistent IDs and short observation expiry.
- motion: velocity smoothing, heuristic confidence decay and acceleration-based prediction.
- geometry: circle containment and segment intersection.
- navigation: weighted A* on a four-neighbor grid.
- windows_overlay: Windows capture and click-through rendering.

Next: validate capture and alignment on real installations, add player tracking, learn terrain geometry, and implement a platformer movement graph with jump/fall/wall-jump edges for reachable collectible routes. No process memory reads or game input automation.
