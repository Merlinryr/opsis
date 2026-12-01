# M02: SDK

**State:** In progress
**Goal:** Ship the M01 tracker as the npm SDK `opsis`: a TypeScript API over the Rust/WASM core, usable from any engine, with thin adapters for three.js, Babylon.js and PlayCanvas.

## Relations
- Depends on: [M01](M01_SLAM.md)
- Enables: [M00](M00_WEBAR_LIBRARY.md)

## Flow (as built)
```
 Browser                 opsis (packages/opsis/src/index.ts)     Rust/WASM (crates/wasm Tracker)
 ───────                 ───────────────────────────────────     ───────────────────────────────
 getUserMedia  ──video──▶ start(): camera, video → canvas ──────▶ GPU front end
 devicemotion  ──imu────▶ nearest orientation + accel samples ──▶   (WebGPU | WebGL2,
 orientation   ─────────▶ permissions (iOS prompt in the tap)      private context)
                          frame loop (video frame callback, rAF)      │
                                 ▲                                    ▼
                                 └──── pose, state, scale ◀──── SLAM tracker (CPU)
                                 │
                                 ▼
                 onFrame(frame: pose, fovY/projectionMatrix, hitTest, state, scale)
                                 │
             ┌───────────────────┼────────────────────┐
             ▼                   ▼                    ▼
   opsis/three           opsis/babylon,         plain WebGL/WebGPU/2D
   (+ A-Frame; camera    opsis/playcanvas       (matrices directly)
    only)                (same)
```
- Rust sees pixels, timestamps and sensor numbers only. Camera, permissions, sensors and orientation are TS.
- The SDK runs vision on its own private GPU context. The camera image (by default the tracked frame at camera resolution, in sync with the pose; `background: "video"` for the live `<video>`) sits under a transparent engine canvas with `object-fit: cover`; `fovY`, `projectionMatrix` and `hitTest` match that crop.
- Push (`onFrame`) and pull (`session.frame`) both work, so engines with their own render loop (Babylon, PlayCanvas) need no callback.
- `opsis` owns the frame loop and timing (one source of truth). Adapters only copy the pose and field of view.
- One zero-dependency package with subpath entries (`opsis/three`, `opsis/babylon`) instead of one package per engine: each adapter is ~20 lines, typed structurally (no engine import).
- No worker in v0.1: `devicemotion` fires on the main thread only, and the frame budget already fits.

## Architecture review (2026-11-26)
Verdict: not spaghetti. 3.7k lines, dependencies point one way (`slam` → `geom`, `orb`, `fast`; nothing pure imports web code). The mess is in placement, not coupling:
1. Pure and web code share one flat `src/`, split only by `cfg(target_arch)`.
2. `web.rs` mixes the public `Tracker` with parity-test helpers (`test_frame`, `max_diff`).
3. The SDK's real logic (camera, sensors, orientation, loop) lives in the demo page `camera.html`.
4. `slam.rs` is 880 lines of code plus 425 of tests: tracking, keyframes, epipolar, BA, scale and relocalization in one file.

Decision: a Cargo + pnpm monorepo, the layout used by wgpu, rapier and most wasm SDKs. Two crates, because the pure core must build and test without web deps, and that boundary should be enforced by the compiler, not `cfg`.
```
crates/
  core/      opsis-core: image, fast, orb, readback (unpack), geom, imu, slam/  — host tests, replay
    src/slam/  mod.rs (state + update), ba.rs, epipolar.rs, reloc.rs, scale.rs, tests.rs
    tests/replay.rs
  wasm/      opsis (wasm-bindgen): tracker.rs (Tracker), parity.rs (cargo feature `parity`), gpu.rs, webgl.rs, webgpu.rs
packages/
  opsis/     npm `opsis`: src/index.ts (start, Session, Frame), three.ts, babylon.ts, playcanvas.ts, debug.ts (HUD);
             test/{frame,debug}.test.mjs; README.md (API); wasm/ and dist/ are build output (gitignored)
examples/    vanilla, webgl, webgpu, three, babylon, playcanvas, aframe (.html), style.css,
             camera.html (diagnostic HUD, recording), index.html (links + parity, needs build-web -Parity)
tools/       serve.mjs, phone.ps1, build-web.ps1, replay-seeds.ps1
recordings/  docs/   (unchanged)
```
- Move, don't rewrite: each step must keep replays byte-identical.
- No new abstractions: `Gpu` stays the one backend interface; `Slam` keeps its API.

## Requirements
- [x] R1: Repo follows the layout above; `crates/core` has no wasm or web-sys dependency.
- [x] R2: `opsis` exposes `start(options)` → session with `onFrame`, `onStatus`, `onError`, `frame` (pull), `pause`, `resume`, `recenter`, `stop`; frames carry `pose`, `fovY`, `projectionMatrix`, typed `hitTest`, `state`, `scale`. No Rust type in the public API.
- [x] R3: Camera, permissions (incl. iOS motion prompt), sensors and orientation handling live in `opsis`, not in example pages.
- [x] R4: `opsis/three`, `opsis/babylon` and `opsis/playcanvas` each stay under ~100 lines and only map the frame to the engine camera; A-Frame uses `opsis/three`.
- [ ] R5: Works on both WebGPU and WebGL backends from the same API (_built: `backend: "auto" | "webgpu" | "webgl"`; not yet run through the SDK on WebGL, nor on a phone_).
- [x] R6: Ships as ESM + `.d.ts` with the wasm and no Rust source.

## Verification (built right)
- [x] V1: `cargo test -p opsis-core` passes on the host with replays identical to before the move.
- [x] V2: `cargo tree -p opsis-core` shows no wasm-bindgen, web-sys or wgpu.
- [x] V3: `tools/build-web.ps1` (cargo + wasm-bindgen + tsc) and `pnpm test` pass; `pnpm pack --dry-run` lists no `.rs` file.
- [x] V4: `examples/index.html` (parity, `tools/build-web.ps1 -Parity`) PASS on desktop WebGL2 and WebGPU (2026-11-26, before the SDK; front-end code unchanged since).
- [x] V5: Release wasm gzip ≤ the M00 R5 budget (104.5 KB, parity left out).

## Validation (built the right thing)
- [ ] VA1: Owner builds a fresh Three.js page and a fresh Babylon page from `packages/opsis/README.md` only, on iPhone; the cube stays anchored while walking, as in M01 VA1.

## Remaining (2026-11-27, 10 of 12 met)
- **Owner, on the iPhone (`tools/phone.ps1`):** VA1 (fresh three.js and Babylon pages from the README); R5 with `camera.html?backend=webgl`; `recenter()` and `?background=tracked` in `three.html`; the PlayCanvas and A-Frame pages.
- **Owner, replay:** record a clip with the HUD's Record button on the iPhone and replay it on desktop (`camera.html?replay=`, tab visible); replay `recordings/hnkn/test_hnkn_rig_h264.mp4` in a visible tab.
- **Not verified anywhere yet:** the engine example pages rendering (the desktop pane was hidden, so frames were throttled).
- **Open choices:** publishing (`opsis` name and `@opsis` scope not checked on npm; `license` is `UNLICENSED`); minifying the shipped JS (glue 12.7 KB gzip unminified).

## Log
- 2026-11-26: Created. Flow from the SDK design discussion; architecture review above. Not started.
- 2026-11-26: Library named Opsis. R1 done: Cargo workspace `crates/core` (`opsis-core`, no dependencies) + `crates/wasm` (`opsis`, output `pkg/opsis.js`); `slam.rs` split into `slam/{mod,ba,epipolar,reloc,scale,tests}.rs`; parity helpers out of the tracker (`parity.rs`, `tracker.rs`); `web/` → `examples/`, `scripts/` + `serve.mjs` → `tools/`; env vars `WEBAR_*` → `OPSIS_*`. Self-explanatory comments removed; tuning evidence, shortcuts and conventions kept.
  - Replay paths now resolve from the repo root (cargo runs tests from the crate dir).
  - Checked: 38 host tests pass; all 12 recordings replay identical to before (frame lines and metrics, timing excluded); parity PASS on desktop WebGL2 + WebGPU; wasm 126.4 KB gzip; `camera.html` loads without console errors (not run on a phone).
- 2026-11-27: SDK built (R2–R4, R6). One zero-dependency package `packages/opsis` (subpaths `opsis/three`, `opsis/babylon`) instead of three packages: the adapters are ~20 lines. Camera shown as a `<video>` with `object-fit: cover` under a transparent engine canvas, so no engine needs texture code; `fovY`, `projectionMatrix` (GL or WebGPU depth) and `hitTest` (floor) match that crop. World is Y-up, right-handed (Babylon: right-handed scene).
  - Weight, gzip: wasm 103 KB (parity test now behind the `parity` cargo feature, `build-web.ps1 -Parity`: −22 KB), wasm-bindgen glue 12.7 KB, SDK 4 KB, adapters < 0.5 KB each. Not minified: bundlers do that.
  - Examples: Canvas 2D, WebGL2, WebGPU, three.js, Babylon.js (engines from CDN), tap to place a cube. `camera.html` now runs on the SDK (HUD, recording, `?flags` unchanged; positions print in Y-up).
  - A denied motion permission no longer aborts: frames carry no pose (the old page behaved so).
  - Checked: `pnpm test` (pose is a proper rotation, quaternion = matrix, view = inverse, `hitTest` reprojects to the tap within 1e-5 at 3 aspects, both depth ranges); in the desktop pane with a fake camera and sensor the SDK reaches Normal. Not checked: the engine pages rendering (the pane was hidden, so frames were throttled), and anything on a phone.
- 2026-11-27: From the [8th Wall API comparison](../research/2026-11-27_8THWALL_API_COMPARISON.md), everything but scale modes:
  - `background: "tracked"` draws the tracked frame on a canvas in `mount`, in sync with the pose (fixes the ~10 ms swim of the live video, at `maxSide` resolution). `"video"` stays the default.
  - `session.frame` (latest frame) for apps with their own render loop; the Babylon and PlayCanvas examples use it.
  - `pause()` / `resume()` (also automatic on `visibilitychange`), `recenter()` (new wasm `Tracker.reset`: drops the map), `status` + `onStatus`; a camera track that ends reports an error and stops the session.
  - `hitTest` returns `[{ type: "floor", position, quaternion, distance }]`, nearest first, so feature points or walls can be added without an API break.
  - `opsis/playcanvas` adapter (structural, ~20 lines); A-Frame runs on `opsis/three`. Examples: `playcanvas.html`, `aframe.html`; `three.html` has a Recenter button and `?background=tracked`.
  - Weight: wasm 104.5 KB gzip (+0.05 for `reset`).
  - Checked: `pnpm test` (4 tests, adds hit type and distance, no hit looking up); in the pane with a fake camera: tracked background canvas 640×360, no frames while paused and video paused, frames again after resume, stop empties the mount. Not checked: `recenter` (a static fake scene re-seeds to the same map), the PlayCanvas and A-Frame pages rendering, anything on a phone.
- 2026-11-27: Root `README.md` (goals, quick start, architecture flow, repository map, dev commands, status). Redundant comments removed from the SDK and examples; public API TSDoc kept (units and semantics show in IDEs).
- 2026-11-27: `docs/research` is now gitignored and was removed from the whole git history (force-pushed `main`), so the research links above resolve locally only.
- 2026-11-27: Debug HUD, `opsis/debug` (3.4 KB gzip, separate entry, so apps that do not import it pay nothing). `debug(session, { mount?, corners?, grid?, panel?, window? })` → `{ note, report, toggle, dispose }`.
  - Overlay: corners coloured by pyramid level, floor grid tinted by tracking state, world axes at the origin, all mapped through the same `object-fit: cover` crop and `projectionMatrix` as the app.
  - Panel: state, fps, detect mean / p95 / max over a rolling 120-frame window, copy / GPU / track split (WebGPU wait split too), corners, inliers, map, position, scale, sensor age. Tap to collapse; corner and grid toggles; Copy report puts a JSON benchmark (device, backend, sizes, fps, per-stage ms, state shares) on the clipboard and the console.
  - `session.mount` added so the HUD finds the app's container. `camera.html` rebuilt on the HUD with `background: "tracked"` (its own drawing code removed; recording kept, shown with `hud.note`). Every example takes `?debug`.
  - Examples now stop cleanly when `start()` rejects (they used to call `onFrame` on the error).
  - Checked: `pnpm test` (5, adds the window statistics); in the pane with a fake camera the panel, level-coloured corners and grid render on `camera.html`. Not checked: the axes (origin out of view in that test), Copy report, anything on a phone.
- 2026-11-27: Owner, iPhone: content slid in the engine examples, not in the old `camera.html`. Cause: the examples showed the live `<video>` (default `background: "video"`), which is 1–2 frames newer than the pose (two frames in flight plus detect); the old page drew the tracked frame. Fix: `"tracked"` is now the default and copies the same video frame at camera resolution (1280×720 here) next to the 640 px tracking copy, so image and pose always match without the blur. The extra copy shows in the HUD's `copy` time. Checked in the pane with a fake camera (background canvas 1280×720 holds the tracked pixels). Owner, iPhone: the cube no longer slides.
- 2026-12-01: Video replay for debugging, like 8th Wall's recorded sequences. `record(session)` in `opsis/debug` (and a Record button in the HUD) saves the camera video (`MediaRecorder`, 8 Mbps) with every orientation and motion event, timed from the recorder start. `start({ replay: { video, sensors } })` plays it instead of the camera: the video pauses on each frame until `detect` returns, so every frame is tracked once, in order; the frame time is the video time, and the sensors are looked up at that time. `camera.html?replay=clip.webm` loads `clip.json` next to it.
  - Replay skips no frame as long as frame callbacks keep up with the video; a frame shown before the callback pauses it is reported through `onError` (`presentedFrames` gap), never skipped silently. Lower `session.video.playbackRate` if it happens.
  - Checked in the pane (desktop Chrome, pane in the background): 60 fps synthetic clip, 59 frames tracked, each `f.image` pixel matching the video seeked to `f.time`, no duplicates, in order, 59/59 on 9 runs at playback rates 1, 0.5 and 0.25; `resume()` after the end replays every frame; `record()` gives a webm and the sensor samples; `npm test` 5/5.
  - Seen: with the pane throttled in the background, one run tracked 13 of 59 and reported 41 skipped (the counter undercounts there too). A real hidden tab pauses the session through `visibilitychange`.
  - Not checked: a phone recording (iOS `MediaRecorder` gives mp4), the Record button on iOS (two downloads), the live camera path since the change, and the offset between the recorder start and the first encoded frame (tune `sensorDelay` on replay if the grid swims). `fov` is not in the sensor file.
- 2026-12-01: Sensor files for videos shot without Opsis: `tools/video-sensors.py`. Gyro: rotation-only RANSAC (Kabsch on bearings) between consecutive frames; an untracked pair keeps the previous rotation. Gravity: the vertical vanishing point (LSD segments, RANSAC), fused at gain 0.2 with a 10° gate. Tried and dropped: the essential matrix (flips 180° with little translation) and the floor normal from a homography or a triangulated plane (the baselines were too short; the normals came out wrong). `tools/serve.mjs` now serves `recordings/` (json, mp4, webm), so `camera.html?replay=` can load a clip.
  - Clip `test_hnkn_rig.mp4` (handheld, 1080x1920 HEVC, 24 fps, 289 frames, a bottle on a table, two whip pans): gyro alone drifts ~20° from gravity by the end; fused, median 1.2° from the vanishing point. Replayed through `replay.rs` (same `track()`, CPU front end, fov 69): Normal on frames 6–80, 127–229 and 270–288; lost on 84–126 and 234–267, the two blurred pans (6–81 corners, against 150–190); closure 1.7% of the path, fwd/back gap median 0.028, p95 0.086. fov 60 and 75 were no better.
  - Not checked: the browser replay of this clip in a visible tab (the pane ran hidden: callbacks throttled to ~1/s, 23 frames skipped per callback, all reported). The estimator's own timestamps were one frame early at first (read before decoding); fixed before these runs.
  - `OPSIS_REPLAY` with a relative path failed until the test was rebuilt: `CARGO_MANIFEST_DIR` is baked in at compile time, and the cached binary predated the repo's move. Touch `crates/core/tests/replay.rs` if it happens again.
- 2026-12-01: Package 0.2.1: `tools/video-sensors.py` moved into the package (`packages/opsis/tools/`, listed in `files`), so other repos run it from `node_modules/opsis/tools/`. Needs Python 3 with `opencv-python` and `numpy`.
