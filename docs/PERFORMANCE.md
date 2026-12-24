# Performance of the shipped game

Scope is the Bun production client and WebSocket relay on master. Preserve visual settings, input, 60 Hz simulation, authority, audio choices and match rules. The Unreal port is separate. Use small changes to the resource owner and check the same workload before and after each change.

| Journey | Work and ownership | Budget and check |
| --- | --- | --- |
| Load → home | Bun serves versioned JS (3,137,019 bytes at c9fce9d), including Three and Rapier. The browser builds the arena, lighting and physics world. | Provisional ≤ 3.2 MB raw JS. Check cold and warm starts through a usable menu. |
| First click → fight | AudioManager unlocks on input. Match entry waits on audio initialization. | Provisional ≤ 250 ms locally to render and read back the arena. Include music readiness separately. |
| Menu, lab and fights | GameLoop updates Rapier at 60 Hz with up to five steps per frame. A variable update drives the camera, dust, glow, effects and DOM. WebGL draws two shadows and the scene. | PRD targets 30+ FPS. Provisionally investigate delivered frames over 33.3 ms. CPU work per step should stay below 16.7 ms. Count actual submissions and DOM changes. |
| Repeated matches | Each beast owns its meshes, materials and charge maps. The arena, sprite geometry and effect pools survive exits. | After warm-up, no growth in outstanding buffers, textures or bodies across exits. |
| Online 1v1 | Host runs combat and publishes full states at up to 30 Hz. Relay checks payload and room role. Guest sends fixed-step input and interpolates snapshots. | Preserve 250 ms stale input and 750 ms snapshot timeout. Check delivery, rejection and queue behavior in isolated rooms. |

## Baseline and decisions

Use Windows, Ryzen 7 9800X3D, RTX 3080 (ANGLE D3D11), Chrome 159, Bun 1.5.0, 1280 × 720 at DPR 1. Runs use the production build on loopback with exclusive use of the shared benchmark slot. The browser cache is disabled for cold samples. Three baseline runs at c9fce9d agreed on all work counts. Timings are descriptive. Deterministic steps measure work submitted, not frames presented.

* **Match exit.** Nine bot matches, the first with a held attack, left 1,242 WebGL buffers and 12 textures counted as creates minus deletes, from 149 and 9 at home. Return to home after each exit and read the counts after two more renders. Disposing unique beast resources in the shared teardown left 151 buffers, 9 textures and 10 fixed bodies at every exit. The two warm buffers belong to shared sprite geometry. Keep this change. A short set traversal on exit replaces reliance on eventual garbage collection. These counts do not measure driver memory.
* **Static debris.** Compare against dcded49. One instanced draw per pass replaced 71–74 pebble submissions across all passes. Median total draws fell from 105 to 37 at home (−65%) and 197 to 127 during a held attack (−36%). Home buffers fell from 149 to 63. Maximum displacement across 1,800 transformed vertices was 0.00000126 world units from float rounding. Keep the batch. Coarser culling submits up to 600 triangles per pass. No change to rock colliders or shadow settings.
* **Static shadows.** After 1c4f845, both fixed lights still issued 20 draws per idle frame. Reuse their maps while no caster changes. Home fell from 37 draws to 17 (−54%), with 70 shadow draws unchanged in combat. Exit with live fragments still drew 20, settling to zero after expiry. Forced WebGL context loss and restore redrew 20 once and zero next frame. Keep. Any future moving caster must request refreshes.
* **Match HUD.** An observer on #mb-hud counted 842 child-list mutations over 120 countdown steps, then 630 over 90 steps holding J. Updating the existing text only on change reduced them to 4 and 3 (both over 99% fewer). The mirrored labels, clamping, countdown and held state remain. Keep for the reduction in DOM work. CPU timing alone was inconclusive.
