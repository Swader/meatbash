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
* **First match.** Three interleaved cold pairs of Chonkus versus Stomper, c9fce9d against this client. Click to first arena pixel readback took 461/429/416 ms before and 38/38/39 ms after (median −391 ms, −91%). The browser previously fetched 31,393,521 bytes across 14 files and decoded 468,307,576 bytes of PCM. Now four effect sprites total 227,300 bytes and 3,222,216 decoded bytes (−99.3%). One selected music track streams via a reused media element and the same Web Audio mixer, with browser-managed buffering. Its canplay event arrived 94/102/120 ms after clicking. The previous battle source reached start at 442/412/399 ms. Output was suppressed. Neither event measures audible onset or total browser memory.
* Keep asynchronous sound startup. Replacing the media source cancels obsolete loads. A generation counter ignores stale play errors. The 3 s effect queue expires on teardown or init failure. A stalled stream can now interrupt music during a match. Track selection, analyser and controls remain active. Test manual audio continuity on target browsers before treating it as verified.
* **Launch over a limited link.** At 20 Mbps and 40 ms, 7e5190b delivered all 3,137,499 bytes even to Brotli clients. The same bundle compressed to 950,762 bytes (−70%) with Brotli quality 5, versus 1,062,997 with gzip. Three cold samples to the first animation callback after initialization fell from 1,584/1,554/1,533 to 652/611/614 ms (median −940 ms, −60%). An immediate warm visit took 159 ms with zero JS transfer. Keep the extra 951 KB of release storage and one build-time compression. Only explicit br tokens use the variant. Range requests, missing or older variants and other encodings use the original bundle. Run `bun tools/check-delivery.ts` with the local production server to compare decoded bytes, budgets, ranges and encoding headers. The provisional compressed limit is 1 MB. Confirm cache variation at the live reverse proxy when reachable.
* **Long fights.** At bfe83a6 two consecutive 180-second simulated fights ended with 77 then 85 outstanding buffers. Each newly used shockwave allocated four more buffers for an identical ring. This was bounded by the 12-slot pool. Matching the 288, 400, 600 and 600 byte allocations confirmed three copies in the first fight. Sharing the fixed ring reduced 12 ring buffers to four and held both exits at 69 buffers, 9 textures and 10 fixed bodies. Keep the shared geometry and separate opacity controls. Repeated J and K input, victory, R restart, Escape, lab and home passed. For the native media lifecycle test only, a silent output path and short local effect in place of each track exercised play and rotation without audible output.

## Reproduction

Run `bun install --frozen-lockfile`, `bun run typecheck`, `bun test ./src`, `bun run build`, then serve with `HOST=127.0.0.1 PORT=34910 bun run serve`. Use a fresh local origin and the default Chonkus. Run the following in browser-use from the repo, on a dedicated visible tab at that URL. Keep other builds and GPU tests off the machine. Reload after testing to restore normal audio, random selection and animation.

```python
from pathlib import Path
import time
assert current_tab()['url'].startswith('http://127.0.0.1:34910/')
cdp('Network.enable')
cdp('Network.setCacheDisabled', cacheDisabled=True)
cdp('Emulation.setDeviceMetricsOverride', width=1280, height=720, deviceScaleFactor=1, mobile=False)
hook = cdp('Page.addScriptToEvaluateOnNewDocument', source=Path('tools/performance.js').read_text(encoding='utf-8'))
try:
    cdp('Page.reload', ignoreCache=True)
    time.sleep(0.5)
    for _ in range(100):
        if js('!!window.measureMeatbash && !!window.__physics'):
            break
        time.sleep(0.1)
    result = cdp('Runtime.evaluate', expression='measureMeatbash()', userGesture=True,
                 awaitPromise=True, returnByValue=True)['result']['value']
    print(result)
    assert result['ok']
finally:
    cdp('Page.removeScriptToEvaluateOnNewDocument', identifier=hook['identifier'])
    cdp('Network.setCacheDisabled', cacheDisabled=False)
    cdp('Emulation.clearDeviceMetricsOverride')
    cdp('Page.reload')
```

The probe pins the matchup, counts 60 home steps, 120 countdown steps, 90 steps holding J and nine exits. It uses the existing manual-step hook. The provisional work limits apply only to this fixture. Compare the same probe against c9fce9d with the final assertion omitted for baseline collection. Use at least three cold repetitions and check for errors. For a warm pass, enable caching and revisit the same build URL. Keep timing gates off shared CI.

For real-time profiling, omit the manual hook. Record a 720p Chrome Performance trace from navigation through the countdown and at least six seconds of combat. Use the Frames track to inspect presentation, the main thread for CPU work, and WebGL disjoint timer queries for GPU work where available. Repeat with 20 Mbps downstream, 8 Mbps upstream and 40 ms latency. Inspect both the first arena render and selected track readiness. Keep the shader, resolution, shadows and physics settings identical.

## Integrated results and open questions

The fixed Chonkus–Stomper probe uses a different first opponent from the initial rendering trials. Across the same fixed matchup, total median draws fell from 105 to 17 at home and 198 to 128 in the held attack. Post-exit counts stayed at 65 buffers, 9 textures and 10 bodies. No step or WebGL errors appeared.

In a separate real-time pair at 20 Mbps and 40 ms, click to first arena CPU submission fell from 13,367 to 35 ms. The stream reached canplay at 869 ms. The simulated connection and loopback exclude internet routing and the production proxy.

Two unthrottled runs per build captured about 950 callbacks per eight-second arena sample at 1280 × 720. CPU p95 was 1.8/1.8 ms before and 1.6/1.7 ms after. GPU p95 from EXT_disjoint_timer_query_webgl2 varied from 1.02 to 3.91 ms before and 1.01 to 1.32 ms after. In the throttled pair the direction reversed. No reliable GPU timing gain can be inferred. Animation callback gaps had p99 of 8.5 ms and no gaps over 33.3 ms in those arena samples. Presentation timing, power use and mobile thermal behavior remain unverified.

### Multiplayer

Use `HOST=127.0.0.1 PORT=34911 bun run relay` alongside the local production server. Create a room as Chonkus and join as Stomper. Hold J after countdown. Check guest input and host attack state in both directions. In the local replay, 245 host steps produced 122 snapshots. A 25-segment snapshot was 5,373 bytes. The guest sent 244 inputs over 244 steps and displayed HELD. Spaced replay deliveries varied from 4 to 22 ms. Withholding snapshots for 850 ms returned the guest to HOME. These checks cover roles, jitter and stall handling, not WAN latency.

**Rejected relay change.** Replay a captured snapshot at 30 Hz and J inputs at 60 Hz in 24 isolated room pairs for six seconds. Schedule by absolute tick, count delivery through the receiver, validate roles, order and payload, and sample relay process CPU separately from the generator. Alternating three runs per build delivered all 12,960 messages each time. Keeping the original JSON encoding used 219–375 ms of CPU and 1.49–1.57 ms p99 from scheduled send to delivery. Forwarding validated text used 250–328 ms and 1.28–1.51 ms p99. The small overlapping differences do not justify changing wire handling. Keep existing validation and serialization.

### Priorities

1. Verify the served build ID, Brotli responses and WebSocket upgrade at the production proxy when host access is available. Check streaming on a constrained link and test autoplay policies with a real user gesture.
2. Repeat a sustained fight on a lower-power device with presentation traces. Check damage effects, shadow updates after leaving combat, motion in the lab and long-session memory. Do not lower shadow resolution or change simulation frequency.
3. Profile guest prediction only if device traces show deadline misses. Removing guest stepping changes the state used for jiggle and camera movement. Establish pose equivalence before attempting that change.
