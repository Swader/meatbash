# Meatbash • Bell Street

Local Windows UE 5.9 playtest. The [design notes](DESIGN.md) explain the intended endgame. The [visual targets](REFERENCES.md) cover the seven clips. The [feature checklist](FEATURES.md) separates working systems from unfinished ones. This checkout keeps the original browser game in the parent directory.

## Local playtest storage

On this workstation, build, package and capture scripts run [Retention.mjs](Tools/Retention.mjs). The local `Saved/Retention.json` profile keeps four recent complete numbered Windows builds and three recent recordings per replay, route and target. The launch flags in the Unreal log distinguish routes and camera choices even when the filenames match. Custom tuning captures stay outside rotation. Save games, crash investigations, source snapshots, reference footage, the highlights folder, pinned comparisons and unrecognized files stay in place. Old links in field notes can point to retired recordings. The comparison player skips only recordings listed in the local retirement log.

Run `node Tools/Retention.mjs` from `Unreal` to preview. Add `--apply` to run the cleanup. Without a local profile it does nothing. Before a comparison, add its build folder to `pinnedBuilds`, its evidence folder to `pinnedEvidence` or its video path relative to Evidence to `pinnedTakes`. The profile's `root` must be this checkout's absolute Unreal directory. The lower limits for `builds` and `takes` are three and two. Receipts in `Saved/Retention` record removed files and measured free space.

## Current Windows prototype

[Play Windows 2345](Builds/Continuity2345/Windows/Meatbash.exe) · [Watch the highlights](Evidence/Highlights/meatbash-highlights.mp4) · [Compare recordings](Evidence/Continuity.html)

Press **Escape → 1 · Invasion** to start small. Use **M** in the menu to tune physics. Hold **Space** through a running jump to deploy the membrane. Sidestep with **Left Shift**. Hold **K** just before impact to catch a wrist, then release **K** as your opponent swings toward a vehicle. Hold **F** to lift loose cover. Release **F** to throw it or press **K** to put it down.

In [Windows 2345](Evidence/Windows2345) watch the [landing](Evidence/Windows2345/Controls.mp4) and the [whitewater](Evidence/Windows2345/Surge.mp4) around the timber. The [collapse](Evidence/Windows2345/FailedEscape.mp4) returned the player to the street on foot at 23.75 s. The torn awning still stretched the skin more than a metre at 20.63 s. The [giant](Evidence/Windows2345/MissedShoulder.mp4) struck a fixture and missed the wall. The lamp hides the second [blow](Evidence/Windows2345/Cover.mp4). The next source revision restores the earlier camera.

In [Windows 2337](Evidence/Windows2337), two [breaking waves](Evidence/Windows2337/Surge.mp4) transfer momentum where they meet. Watch the [second blow](Evidence/Windows2337/Cover.mp4) beside the lamp at 9 s. The camera still crops both bodies as they recover. The [giant](Evidence/Windows2337/Titan.mp4) hit the building twice. The masonry is hard to see. [Loose glass](Evidence/Windows2337/Breach.mp4) crossed the skin by up to 4.5 mm. The [collapse](Evidence/Windows2337/FailedEscape.mp4) reached the street but the body stayed compressed. The [playtest notes](Evidence/Fieldwork.md) include all eight reviews and the frame times.

In [Windows 2327](Evidence/Windows2327), falling window frames now catch a shin on the sill and let it pass through the opening. The [cover camera](Evidence/Windows2327/Cover.mp4) pulls back under the awning. The lamp still crosses the second blow. [Compare the shop collapses](Evidence/Continuity.html) to see how the fallen slabs change the escape. The latest run stayed trapped. The [shop throw](Evidence/Windows2327/Breach.mp4) failed three arm clearance checks and the [giant](Evidence/Windows2327/MissedShoulder.mp4) missed the structural hit. [Playtest notes](Evidence/Fieldwork.md) include frame times and the other results.

In [Windows 2314](Evidence/Windows2314), a trailing foot now returns at the leg’s working speed. Lock-on turns depend on the weight and grip under the feet. A new rival can reuse the same skin without inheriting the last rival’s footing. [Start small](Evidence/Windows2314/Opening/Controls.mp4) or [watch a running jump](Evidence/Windows2314/Controls.mp4).

[The new collapse recording](Evidence/Windows2314/FailedEscape.mp4) shows a successful escape at 28 seconds. It failed the skin check because a foreleg stretched against the column at 24.25 s. [The shop](Evidence/Windows2314/Breach.mp4) still has contact errors around loose glass, and [the awning](Evidence/Windows2314/Cover.mp4) hides the rival late in the fight.

All seven core checks and five earlier saves passed. The street averaged 36.53 FPS at 1440 × 810. Floodwater averaged 28.68 FPS and the active collapse averaged 18.76 FPS. See the [test notes](Evidence/Fieldwork.md) for timings and the remaining failures.

### Windows 2310

[Play Windows 2310](Builds/Continuity2310/Windows/Meatbash.exe)

In the [bus fight](Evidence/Windows2310/Counter.mp4), the camera now moves around the bus so you can see Saffron after the throw. The [shop cabinet](Evidence/Windows2310/Breach.mp4) is easier to follow through the rebound. The right hind ankle still jumps across the threshold. In [cover](Evidence/Windows2310/Cover.mp4), the awning forces the camera too close. The [giant](Evidence/Windows2310/MissedShoulder.mp4) missed the shoulder strike and the [escape attempt](Evidence/Windows2310/FailedEscape.mp4) ended under the rubble.

All seven [packaged checks](Evidence/Windows2310) and five older saves passed. At 1440 × 810, the street averaged 36.21 FPS, floodwater 30.56 FPS and collapse 18.11 FPS. The [test notes](Evidence/Fieldwork.md) include frame times and the failed replays.

### Windows 2300

[Play Windows 2300](Builds/Continuity2300/Windows/Meatbash.exe)

A gliding creature’s wing tips keep falling when the forefeet stop the chest. While crawling, the ankle reacts to chipped columns, loose steel and folded canvas. A pane that crosses a planted shin can now take a hit without dragging the foot. The giant camera looks past fire escapes for the lower edge of a collision. [The test notes](Evidence/Fieldwork.md) cover the remaining clipping and camera problems.

All seven [packaged checks](Evidence/Windows2300) and five older saves passed. The first 1440 × 810 runs averaged [36.09 FPS on the street](Evidence/Windows2300/PackageProfile.log), [30.59 FPS in floodwater](Evidence/Windows2300/PackageSurgeProfile.log) and [18.26 FPS during collapse](Evidence/Windows2300/PackageStress.log). Collapse remains slow, with the worst frame taking 80.67 ms.

The [shop recording](Evidence/Windows2300/Breach.mp4) failed skin clearance on seven loose panes. In the [collapse recording](Evidence/Windows2300/FailedEscape.mp4) the player was still trapped at 32 seconds. [Compare the two escape attempts](Evidence/Continuity.html) to see how the debris settled.

### Windows 2280

[Play Windows 2280](Builds/Continuity2280/Windows/Meatbash.exe). The arm carries small objects farther from the chest. A foot can now slide along two moving panes, and a passing shin can knock loose flesh away. The trapped camera looks for a clear shoulder past a detached leg. Spray follows the breaking wave as its mesh changes detail. The [playtest notes](Evidence/Fieldwork.md) include the contact tests and footage.

All seven packaged checks and five earlier save formats passed. The first 1440 × 810 runs averaged [36.70 FPS on the street](Evidence/Windows2280/PackageProfile.log), [30.84 FPS in floodwater](Evidence/Windows2280/PackageSurgeProfile.log) and [17.47 FPS during collapse](Evidence/Windows2280/PackageStress.log). Across four [collapse repeats](Evidence/Windows2280/StressPairs.json) per build, median run speed was 19.09 FPS for 2280 and 18.68 FPS for 2250. The slowest 2280 repeat averaged 17.20 FPS. The [shop](Evidence/Windows2280/Breach.mp4) still has glass crossings and the [shield replay](Evidence/Windows2280/FailedPaw.mp4#t=10.28) still loses the player behind the awning.

### Windows 2250

[Play Windows 2250](Builds/Continuity2250/Windows/Meatbash.exe). The camera follows the striking wrist during a sidestep. Feet now track the edge of moving rubble, and a thrown rival loses speed on impact. The [playtest notes](Evidence/Fieldwork.md) include all seven packaged checks and the failed replays. The lens can still run into a canopy, a limb can stretch under a collapsed floor, and the escape can stall. At 1440 × 810 the street averaged 36.39 FPS, the flood 31.20 FPS and the collapse 20.25 FPS.

### Windows 2187

Press **Escape → 1 · Invasion** to start small. Press **M** in the menu to tune physics. Tap **K** when the dog lunges, then hold and release **J**. Break a cabinet mount with **J**, hold **F** to lift the case, then release **F** to throw or press **K** to put it down. Check the weight beside the player meter. Throwing with an empty hand spends body mass.

The braced legs take the counter load. A running jump limits the heel stroke while the membrane opens. A falling strike accounts for the drop to a shop fixture. Loose goods can leave the open side of a shelf on launch. Broken bars bend from inside the poured concrete. A small prey animal needs space for its whole body before it can enter the street.

**Save format 037.** Keep each build in its own folder. The five test saves from 031, 033, 034, 035 and 036 loaded successfully. The [street](Evidence/Windows2187/PackageProfile.log), [flood](Evidence/Windows2187/PackageSurgeProfile.log) and [collapse](Evidence/Windows2187/PackageStress.log) runs averaged 36.55, 28.92 and 18.13 FPS. Collapse was slower than 2174 in this run. [Contact tests](Evidence/Fieldwork.md) still show clipping under the overhang and through moving canvas at 60 and 120 Hz. The prototype still falls short of the visual target.

### Windows 2174

Press **Escape → 1 · Invasion** to start small. Use **M** in the menu to tune physics. Press **K** to parry the dog's lunge and **J** to strike when the cue appears. A late press still gets you bitten.

The camera follows the edge of a stocked shelf through a tight turn. Intact roof edges remain climbable after another part of the roof breaks. Unsupported punches now dip at the elbow. Both sides of the elbow keep their own muscle shape. Streetlights follow the player across districts, and the flood shows a denser white edge on breaking water.

**Save format 037.** Keep each build in its own folder. The five previous test saves from 031, 033, 034, 035 and 036 loaded successfully. The [street](Evidence/Windows2174/PackageProfile.log), [flood](Evidence/Windows2174/PackageSurgeProfile.log) and [collapse](Evidence/Windows2174/PackageStress.log) runs averaged 36.33, 28.93 and 19.96 FPS respectively. Collapse remains slow. Foam fades too quickly after landing and the opponent's arm still looks thin at full reach.

### Windows 2163

Press **Escape → 1 · Invasion** to start small. Use **M** from the menu to tune physics. Hold **F** to lift loose debris, release **F** to throw or press **K** to put it down.

The camera checks products on the shelves and eases back after crawling out of rubble. The crawl prompt checks that the route is open. The guard hand now tests the edge of the display. Pinned creatures keep more of their volume during windup. Broken glass transmits more light through the face than the edges.

**Save format 037.** This package read test saves from 031, 033, 034, 035 and 036. Keep each build in its own folder. The [collapse test](Evidence/Windows2163/PackageStress.log) averaged 19.11 FPS. The [first flood test](Evidence/Windows2163/SurgePSO.log) had a 361 ms frame. The camera can still jump in a tight aisle.

### Windows 2147

Press **Escape → 1 · Invasion** to start small. Use **M** from the menu for live tuning. Hold **F** to lift loose debris. Release **F** to throw or press **K** to put it down. The controls disappear once you commit to the throw.

The camera slides around a shelf during a tight turn. The arm flexes along the elbow bend as it reaches. Glass edges now carry the fracture pattern from the face. The flood material preserves more of the foam when spray settles back on the water.

**Save format 037.** This package read test saves from 031, 033, 034, 035 and 036. Keep each build in its own folder. The [collapse test](Evidence/Windows2147/PackageStress.log) averaged 19.04 FPS. Slow frames still interrupt play. Objects can still cross the skin, especially a shelf held at an angle.

### Windows 2139

Press **Escape → 1 · Invasion** to start small. Use **M** from the menu for live tuning. On the corner route, the front paw stays clear of the rail. The shoulder holds the runner’s jacket during turns. Shop glass has a satin safety stripe. A braced foreleg carries more of the weight as a missed punch comes back.

**Save format 037.** This package opened test saves from 031, 033, 034, 035 and 036. Keep each build in its own folder.

All seven packaged checks passed. The first run averaged 36.64 FPS on the street, 28.95 during a flood and 18.93 during a collapse. Collapse still runs slowly. The escape route through rubble and the appearance of broken glass need further work. [Results and limits](Evidence/Fieldwork.md) · [Compare recordings](Evidence/Continuity.html).

### Windows 2129

Press **Escape → 1 · Invasion** to start small. Use **M** from the menu to change live tuning. The lock camera has more room beside awnings. The parachute fold pulls less on the shoulder during landing. This build also changes missed punches, grip pressure, the runner’s jacket and foam on breaking water.

**Save format 037.** The package opened earlier 031, 033, 034, 035 and 036 test saves. Keep builds in separate folders.

All seven packaged checks passed. The first run averaged 37.20 FPS on the street, 29.05 during a flood and 18.48 during a collapse with 101 broken spans. The separate shield tests still show skin crossing loose fragments. [Results and limits](Evidence/Fieldwork.md) · [Compare recordings](Evidence/Continuity.html).

### Windows 2119

Press **Escape → 1 · Invasion** to start small. Use **M** from the menu for live tuning. Target lock now shows when a bus hides the rival. The changes also affect quick parries, pushing off moving rubble, recoil, grip under pressure and the foam left behind a breaking wave.

**This build writes save format 037.** It restored 031, 033, 034, 035 and 036 test saves. A falling section now remembers where the building supported it. Keep the packages in separate folders.

All seven packaged checks passed. The first run averaged 37.60 FPS on the street, 29.11 during a flood and 20.05 during a collapse with 63 broken spans. The separate shield test still found six pairs of overlapping surfaces, including a one-frame pinch against the bus. [Test results and limits](Evidence/Fieldwork.md) · [Compare runs](Evidence/Continuity.html).

[Jump and landing](Evidence/Windows2119/Controls.mp4) · [Block and injury](Evidence/Windows2119/Cover.mp4). Astra accepted the movement for play. The camera still loses the fight behind a lamp. Both clips fell short of the realism target.

### Windows 2093

Press **Escape → 1 · Invasion** to start small. Use **M** from the menu for live tuning. The new build changes shoulder loading on a landing, clearance around loose window posts, wing drag, turning on a planted paw, quick parry releases, recovery from a throw, pedestrian arm motion and foam drift.

**This build writes save format 036.** It restored 031, 033, 034 and 035 test saves. A checkpoint now remembers the time left before a rival loses interest. Keep the packages in separate folders.

All seven packaged checks passed. The first run averaged 37.49 FPS on the street, 31.30 during a flood and 15.11 during a collapse. [Test results and limits](Evidence/Fieldwork.md).

[Jump and landing](Evidence/Windows2093/Controls.mp4) · [Shield encounter](Evidence/Windows2093/Cover.mp4) · [Compare runs](Evidence/Continuity.html). Astra rejected both clips. The wing still obscures the landing and the attacker’s arm hides the foreleg injury.

### Previous builds

Press **Escape → 1 · Invasion** to start small. Use **M** from the menu to tune physics and material strengths. The new build changes the camera near overhead obstacles, the timing of knee parries, blood on broken surfaces, landing stance, folding wings and pedestrian steps at curbs. It writes save format 034 and loaded formats 031 and 033. Keep each build in its own folder.

Watch the [corner jump](Evidence/Windows2064/Controls.mp4) and [shield encounter](Evidence/Windows2064/Cover.mp4). All seven packaged checks passed. The shield camera still hides the injury on the far side. Three collapse runs averaged 14.39–14.71 FPS. See the [run results](Evidence/Fieldwork.md).

Windows 2047 candidate changes the roll after hatching, the jump beside a shop post, wing recoil, pedestrian collisions, awning lights and splash motion in flowing water. [Watch the corner jump](Evidence/Windows2047/Controls.mp4). All seven packaged checks passed. The separate [shield replay](Evidence/Windows2047/FailedPaw.mp4) failed the paw deformation check. Collapse performance ranged from 14.58 to 16.95 FPS. Save format remains 034. See the [run results](Evidence/Fieldwork.md) for limitations.

Playtest build 2039 keeps the camera higher through an upward punch, carries the aim cue to contact and transfers the striking arm’s momentum into the window frame. It also changes the compression of the body under rubble, landing and braking, wing seams, the wet edge of floating timber and braking in floodwater. Press Escape and choose **1 · Invasion** to start small. Use **M** from the menu for live tuning.

**Build 2039 writes format 034.** It loaded the test saves from 1823 and 2000. Builds before 2026 cannot read these new saves. Each package saves in its own folder. Older checkpoints have no record of missed animals.

The first packaged run averaged 37.93 FPS on the street and 29.28 in the flood. Collapses can still trap you and cause long frames. See [measurements and remaining defects](Evidence/Fieldwork.md) and [paired clips](Evidence/Continuity.html).

Watch the [corner turn](Evidence/Windows2039/Controls.mp4) or the [previous opening chase](Evidence/Windows2026/Arrival.mp4).

### Earlier playtests

Build 2000 writes format 033. Watch the [runner](Evidence/Windows2000/Arrival.mp4) and [guard](Evidence/Windows2000/Cover.mp4).

Build 1991 also writes format 033.

Build 1964 also writes format 033.

Build 1949 also writes format 033. It recorded 14.34 FPS on its first collapse.

Build 1945 also writes format 033. Its median collapse speed was 14.88 FPS over three runs.

Build 1927 also writes format 033. Its recorded collapse ran at 16.14 FPS.

Build 1915 also writes format 033. Its recorded collapse ran at 17.59 FPS with fewer broken spans.

Build 1896 also writes format 033. It uses the previous contact and camera behaviour.

Build 1844 needed its adjacent folders. Press Escape to select a street or M in that menu for tuning. In **Weather and light**, change **Street wind**, **Wind direction** and **Gust strength** to test a different wind. Set the speed to zero for still air. This package has its own save directory. Build 1844 reads earlier supported saves and writes format 032, which saves the travel of moving crests. For manual framing while feeding, set **Growth → Hunt camera** to zero. To adjust the lighting on shaded faces, open **Weather and light** and change **Daylight exposure blend**. Build 1837 uses the same save format. Build 1823 can read up to format 031. Keep a separate copy of your older saves. Build 1608 can read up to 030. Build 1255 supported older playthroughs. [Performance and test results](Evidence/Fieldwork.md) include frame times measured without recording.

While you charge a free strike, the cyan sight follows your aim. Orange brackets show the first surface the fist can reach. Under rubble, a charged strike only marks the wall where the camera can see a reachable patch. A slab or a raised arm can hide it. When you lock onto a rival outside the view, the amber arrow follows its direction around the edge.

If the arm hits a wall or the load slips, release **F** and move closer before reaching again. Under fallen slabs, the turquoise crawl arrow marks a gap the core can enter now. A tight gap may need a shove. Release **E** to stand when the shoulders are clear.

When the shop display is bolted down, aim at the support and strike with **J**. Use **F** to lift it after it comes loose. Cutting away the brick behind both rails also brings down a projecting sign.

While pinned, hold **E** and move to squeeze through. If the prompt shows two directions, take the first to the bend and the second around it. A **Turn** prompt tells you how far to turn the mouse before pressing the indicated keys. It updates as you turn. If you stall, **Low grip** means the floor gives way or your feet are slipping. **Pushing hard** means your feet still have traction. Try a ram or a strike to move the obstruction. A crawl route can still end under a low ceiling. Keep moving to reach for food ahead. Stop to take a bite on either side. Add **J** to charge a low strike. Release **E** and hold **J** for an overhead lift if the rubble still pins you. If a beam pins one shoulder, the charged arm can reach to that side when the path overhead is clear. Release **J** when the prompt turns green. Keep moving forward through the lift to push against the slab while your feet have purchase. **Overhead load** shows how far the struck surface moved up or down. A heavy pile can still trap you. A second press of Space under a canopy can come after the ascent ends.

[Compare the shield and the shop throw](Evidence/Continuity.html). Choose **5**, charge and release J against the wall, then hold F to lift a piece. Press Tab to face Saffron. Keep F held to brace the slab. The guard follows the opponent even when the camera is off to one side. The free mouse camera stays under your control. Choose **1 · Invasion** for the opening or **5** for the shield exercise.

In **8 · Colossus**, turn toward a wall with the movement keys. The camera moves across the lane to show the near arm. Larger animals take longer to turn and replant their forelegs. A glancing impact can slow a step without forcing two airborne feet straight to the ground. Mouse aim keeps its normal rate. You can still see large foot jumps against clutter and canopies.

In build 1103, watch [the dodge and throw](Evidence/Windows1103/Counter.mp4#t=0.46), [the shopfront breaking](Evidence/Windows1103/Masonry.mp4#t=1.28), [the shield](Evidence/Windows1103/Cover.mp4#t=6.58) or [the shop throw](Evidence/Windows1103/Breach.mp4#t=4.05). These recordings use fixed time steps. With capture off, build 1584 averaged 37.22 FPS on the street, 32.14 in the flood and 16.92 in the collapse. Contact at the edge of a moving canopy can still catch or cut through the gliding skin.

[See the controls in the earlier Windows build](Evidence/Windows523/Controls.mp4). Turn with the mouse. W follows your view. [Climb a wall](Evidence/Windows647/Latch/Controls.mp4) by holding Q on a fixed surface and moving into it. Keep W down as you let go of Q to finish the climb on planted feet. Release both to drop. [Press Space against a loaded wall](Evidence/Windows647/Leap/Controls.mp4#t=3.15) to kick away. Hold Space through a running jump or press it again in the air to glide. Tab cycles targets. X selects automatic framing. Use the [side-by-side replays](Evidence/Continuity.html) to compare the ladder transfer, jumps, street details and earlier water tests.

* **1 · Invasion** starts near ground level. Eat the first prey to grow. The camera and travel speed follow body size. Compare the [opening](Evidence/Living388/Arrival.mp4) with the [pedestrian view](Evidence/Windows483/Arrival.mp4). Change feeding speed and hunt distance under Growth.
* **2 · Bell Street** lets you practice a [counter against Saffron](Evidence/Living401/Counter.mp4#t=0.46). Face the strike. Move left or right and tap Left Shift as the shoulder commits. Press K or right mouse as the wrist passes. This cancels a windup until the blow releases. If you catch it, keep holding to turn and release to throw along the tangent. An early parry, a blocked step or a much heavier foe can spoil the catch.
* **8 · Colossus** starts a [32 tonne walk](Evidence/Living924/Titan.mp4) in a separate save. The camera pulls back above the roofs. Giant foot placement and local damage still need work.

Choose **4 · Market** to test a collapse. While pinned, hold E and steer through a gap. Keep moving and press J to strike low. Release E where you have room to stand. Hit a loose slab off-centre to turn the struck half as it splits. A direct blow can tear a fallen shop ceiling panel. [Watch the hydrant test](Evidence/Windows171b/Flood.mp4#t=0.68) for the flow around the curb and the blood washing off the street.

Earlier build 125 footage covers the street details. [Inspect the market](Evidence/Windows125/BellMarket.png), [watch the new brick failure](Evidence/Living358/Masonry.mp4#t=6.7), [check tree collision and the cab](Evidence/Windows125/Sidewalk.mp4), [watch an editor escape](Evidence/Living252/Collapse.mp4#t=15.4) or read the [performance and visual notes](Evidence/Fieldwork.md).

Press **Escape**, then **M** for the [156 tuning settings](TUNING.md) in build 1323. **Braking crouch** in Movement sets how far the legs compress in a stop or turn. Use Page Up and Page Down to change group, arrow keys to edit and Enter to save and apply. Press L to reload a text file into the draft. The game keeps your settings separate from its defaults until you press B and confirm.

Choose **7 · Brickwork** from the pause menu for a supported wall. Start with the camera pointing at the upper windows. Hold J, jump with Space and release J near the top of the jump. Step sideways to aim at the pier. The intact windows, holes, released masonry and pile carry over on reload. Choose **4 · Market** for the separate demolition exercise. The two north supports there start with concrete removed around the steel. Other streets begin with intact columns.

[Compare the source builds](Evidence/Continuity.html) locally. The clips show [the upward strike](Evidence/Windows280/Masonry.mp4), staggered masonry separation and the camera moving beside a bus. The comparisons include the market before and after the pavement work, a running collision with a tree and two mortar settings under the same impact. Use `pwsh -File Tools/Run.ps1 Masonry` or `pwsh -File Tools/Run.ps1 Sidewalk` to record the corresponding route with the editor.

## Earlier Playtest package

Use the [local comparison player](Evidence/Compare.html) to step through the seven reference moments alongside the corresponding scenes. The [full playtest](Evidence/Playtest.mp4) has eleven chapters with sound. The game advances at a fixed 24 Hz in these recordings. Check [frame times](Evidence/Verification.md) for live performance and [Astra's findings](Evidence/Review.md) for visual limits.

Open [Meatbash.exe](Builds/Playtest/Windows/Meatbash.exe) on Windows. Keep the Engine and Meatbash folders beside it. The packaged game saves to `Builds/Playtest/Windows/Meatbash/Saved/SaveGames/BellStreet.bin`. Press Escape or P to pause. Choose **1** for the invasion, **2** for a duel with Saffron, **3** for the Drydock tank, **4** for a collapse inside the market, **5** for the barricade or **6** for Rooftops with every learned action. These routes save separately. Restarting a street from the menu copies the current slot to the History folder first. For development, run `pwsh -File Tools/Run.ps1` from the Unreal folder. The editor runtime uses its own checkpoint at `Saved/SaveGames/BellStreet.bin`. Allow shader compilation to finish on first launch. Save before closing.

| Action | Key |
| --- | --- |
| Look and aim | Move the mouse or use the arrow keys. You can look around while standing still. Target lock and held objects show aiming brackets. |
| Move | W runs where the camera points. A, S and D turn the creature into the run. Hold an attack or parry to face the sights while moving. |
| Select Boulder, Maw or Strider | 1, 2 or 3. In the campaign, take Saffron’s core first. At a landing site, press the same key again to spend one core lining and shed 22% of your mass, rounded up to whole kilograms. In the other slots, selection is free. |
| Cycle through the rival, the scout when present, and free aim | Tab. The chevron shows the scout’s turn. LAST SEEN marks the corner where you lost sight of it. |
| Toggle side view | C |
| Toggle cinematic camera | X. This lets the camera turn automatically to frame prey, opponents and collapses. Press X again for free look. |
| Charge and release a strike | J or left mouse button |
| Break asphalt | Aim down more than 29° and release a charged strike |
| Parry | K or right mouse button |
| Dodge or roll | Tap Left Shift to dodge. As Boulder, hold Shift and move to roll. Carry momentum into a charged strike or bank off a wall. |
| Jump or vault | Tap Space while moving. Keep W held through takeoff. Strider loads its planted feet before release. |
| Feed or climb facing a wall | Hold E and steer into a wall to start a close climb. Boulder needs a foothold. |
| Crawl through a low opening | Hold E and steer toward the gap under a heavy piece of rubble. Keep moving and press J to strike low. Release E when the shoulders are clear. |
| Extend the tendon | Aim and hold Q. A loaded tendon pulls you toward a fixed hold and draws loose objects toward you. Release to let go. Boulder reaches about 6 m at 8 kg and 15 m at 100 kg. Saffron’s core increases that reach by 85%. |
| Swing | Hold Q on a fixed surface. Before the feet touch, hold Left Ctrl to stop reeling. A and D steer across the arc. Release Ctrl to pull in or Q to coast. |
| Climb | Keep Q down. Once the feet grip, W climbs, S descends, and A or D moves along the face. Stop moving to hang. Press Space to kick off, or release Q to drop. |
| Jump from a wall | Tap Space while gripping the wall. Hold W for height and A or D for direction as the legs bend. The feet can steer only until they release. Release Q and aim across the street. Press Q again to catch the other side, or hold Space to glide. |
| Lift nearby rubble and throw | Hold F and release. A heavy piece takes longer to throw. |
| Put down cover | K while holding F |
| Throw tissue after a missed grip | At 16 kg or more, release F to throw 8 kg. Tap K before or as you release F to cancel. The load indicator shows an empty hand in amber. |
| Advance four hours or toggle rain | T or Y |
| Rematch after defeat | R |
| Guard, spring or spread to slow prey | Hold K, hold and release Left Ctrl, or hold B once learned. |
| Glide or fly | Keep Space down through a jump or press and hold it in the air. Release to fold the membrane. Learning flight adds powered lift while you have energy. |
| Use a moving decoy | Press V once learned. It takes 12 kg from the body, follows movement, jump and dodge inputs for six seconds, and remains edible. A rival can eat it. |
| Break out of rubble | When pinned, charge J and release to lift the rubble. Hold E and move to squeeze through a gap. Press Shift to ram loose material aside. Release E where there is room to stand. |
| Save | F5 |
| Pause or resume | Escape or P |
| Switch streets, restart or save and exit | Pause, then 1–6, N then Enter, or Q |

### Quick routes

- **Break into the market**. Press Escape and then 2. Run to the market and charge a strike at a window. Use F to raise a loose piece. Tap K to lower it as cover or release F to throw it.
- **Flood the yard**. Press Escape and then 3. Face the reservoir and release a full strike. Watch the logs move, then try to cross the current.
- **Collapse the market**. Press Escape and then 4. Strike the post in front of you, turn around and break the next support. Move clear as soon as the floor sags.
- **Block a strike**. Press Escape and then 5. The player starts facing the solid bay beside the roller. [Charge J and release it](Evidence/Living1020screen/Cover.mp4#t=0.5) to free a piece. Hold F, tap Tab to face Saffron and approach. Keep the piece between you and the strike. Release F to throw it.
- **Fly above the city**. Press Escape and then 6. Move forward, tap Space to vault, then hold Space to open the membrane and climb. Turn with the mouse. Let go to descend. Press V to shed a moving decoy.
- **Start the invasion**. Press Escape and then 1 to return to the campaign.

### Campaign

Start at pigeon height. Face the flock, hold J and release it. Hold E near the first meal. The teal core watches the first meal. Chase the rat and lead the cat as it turns across your path. Tap K when the dog lunges. Strike while it recovers. Eat the meat after each encounter to start the next lesson.

A loaded tendon can be cut before the blow lands. A hard landing can bruise the underside and break the road. A charged strike can cut a shop wall. Move through the opening, break the interior columns and get clear. Pick up a loose section and make cover before taking a meal. A wound leaves part of the lost mass on the road. When the rival drops to 20 kg or less, aim at its body and hold Q to pull it close. Keep a clear line between you. Hold E and stay close enough to keep your mouth on the core for 0.8 seconds. If the rival pulls away, the hold restarts on contact. After Saffron, follow the distance and direction at the top left. A loss gives your opponent a graft. Press R to return to the same district. A heavy blow can tear the graft loose and E can recover it. The next rival wakes when you approach its intersection. Guard, spring, decoy and bloom appear in the HUD as you acquire those traits. Drydock is west of Bell Street. Vespers is east. Follow the central avenue across the bridges. Strike the banded water tank just west of the Drydock junction to release its water into the timber yard. Two remaining cores bring the hunt back to Bell Street.

After Saffron, listen for the call you heard during the first meal. The Witness can send a blue scout to steal exposed tissue. Tab cycles targets. A new rival can arrive during the chase. A lock on the scout stays with it until you release it or it escapes. The scout has no core. Destroy it and eat what is left. Anything that escapes adds to the final opponent's mass.

## Pedestrian motion

[The 100STYLE Dataset by Ian Mason](https://www.ianxmason.com/100style/) supplies the rest, walking, jogging and guard samples under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The start from rest, run and sprint use [Stride by jakey](https://patch.gg/jakey/stride) under the MIT license. See [Credits.txt](Credits.txt) for the clips and adaptations. The Windows package includes this notice beside Meatbash.exe.

To rebuild the motion data, put the four named BVH files in one directory. Get `assets/driver.json` from `https://git.patch.gg/jakey/stride.git` at `26beb5d3061a98e4934db0aeba6e97ba8f402299`. Run `blender --background --factory-startup --python-exit-code 1 --python Tools/Gait.py -- <bvh-directory> <path-to-driver.json>` from Unreal. The bake reads the capture in Blender, reconstructs the joints and writes `Content/Anatomy/People.gait`. The game uses those poses for walking, running and raising a guard. It places feet against the live street and transfers limb velocities to Chaos when the person falls.

`Gait09` appends one head pitch per sample of the straight and turning starts. To check a rebuild against an existing `People.gait`, append `--verify-poses` to the Blender command. The bake compares all 72,576 original pose bytes before writing the file and stops on any difference.

Record the player controls with `pwsh -File Tools/Run.ps1 -Mode Controls`. This passes mouse and keyboard events to the player controller. It checks all 288 samples for yaw, pitch, walking jumps, rolling takeoff, gliding, aim, lock and release. Run it again with `-Corner -Evidence Evidence/Corner` to take the turn under the bakery awning. The corner route includes collisions and requires a separate visual check. Use `-Hatch -Evidence Evidence/Hatch` to test the first meal and a running jump from the opening.

For the packaged pedestrian replay use `& ./Tools/VerifyPackage.ps1 -Build ./Builds/Continuity483/Windows -Modes Arrival -Observe 0 -Evidence ./Evidence/StreetTest -LogDirectory ./Evidence/StreetTest`. With default tuning the pedestrian replay checks the runner's 288 poses and tests for a flash at the first road fracture.

Record the opening from the first pedestrian's side with `pwsh -File Tools/Run.ps1 -Mode Arrival -Observe 0`. Use a separate evidence folder with `-Evidence` to keep that recording separate from the player camera. Run `node Tools/CheckGait.mjs Saved/Arrival.log` to check the full 288 samples for missed support, crossed steps, long flight and abrupt transfers at the hip. The test also checks the initial push, knee recovery, forward lean, arm and wrist movement, rotation through the jacket and the turn away from Saffron. It compares horizontal velocity between contacts and checks the sole vertices against the street through a kerb crossing. To exercise the fall and the two-person recovery together, use `-Mode Breach -Observe 1` followed by `node Tools/CheckContact.mjs Saved/Breach.log`. The hand must meet the garment for two samples and then release it. A pass without contact fails. To follow the other runners, use `-Mode Breach -Observe 9` for the shopfront collision or `-Mode Titan -Observe 12` for the shoulder brush. The latter saves `Contact.mp4` after a verified encounter. Use `-Mode Titan` alone for the giant's camera.

To inspect both people in the street collision, record `-Mode Breach -Observe 1`. Run `node Tools/CheckContact.mjs Saved/Breach.log` to check the earlier fall, velocity transfer, limb impact and both corrective steps. This check is separate from the required projectile, cover and shop entry checks in the encoder.

## Rebuild and verify

Use PowerShell 7, Visual Studio 2022 C++ tools, Unreal Engine 5.9, Blender 5.2, Node 24, GitHub CLI and uv. All commands below run from the Unreal folder. Override the engine path with `-Engine` if needed.

- This machine already has the [private model](SourceArt/Brute.glb) and [weighted Blender mesh](SourceArt/Brute.blend). On another machine, copy the GLB to `SourceArt/Brute.glb` first. The same source is available from the [private Tripo job](https://studio.tripo3d.ai/workspace/generate/c628bf76-d9c8-4f7c-86db-273ca1480f2f). The second sculpt is [Ochre](SourceArt/Ochre.glb), from [this private job](https://studio.tripo3d.ai/workspace/generate/2e957c3c-31eb-4de0-b6f4-481df3cef1db). [Maw](SourceArt/Maw.glb) came from [this private job](https://studio.tripo3d.ai/workspace/generate/e4f127cc-9d32-472e-bce9-9112e7366288). Use the existing GLBs with their 2K textures. [Strider](Tools/Strider.py) builds locally in Blender from the game’s muscle, cord and cut surfaces. [Brute.py](Tools/Brute.py) reduces each mantle to at most 49,000 triangles, fits skin weights, and saves an editable Blender scene.
- [FieldJacket.glb](SourceArt/FieldJacket.glb) is the private [2K Tripo export](https://studio.tripo3d.ai/workspace/generate/ab92eed4-f293-4010-97a0-91de6efb5d8e). [Pedestrian.py](Tools/Pedestrian.py) allocates more triangles to faces and fingers. [BindPerson.py](Tools/BindPerson.py) binds the clothing and limbs to the same ten joints used by collision and falls. [Outfit.mjs](Tools/Outfit.mjs) extracts the original albedo, normal and roughness/metallic maps.
- [Commuter.glb](SourceArt/Commuter.glb) is a second [private 2K Tripo export](https://studio.tripo3d.ai/workspace/generate/5a4095dc-c886-4bbe-9c00-6963b7361e49). The jacket needs its own elbow pivot to keep the sleeves out of the rib cage. [StreetOutfits.h](Source/Meatbash/StreetOutfits.h) lists the available people and their facial landmarks.
- Save the private animal GLBs as `SourceArt/Rat.glb`, `SourceArt/Cat.glb` and `SourceArt/Dog.glb`. Use the 2K GLB exports from [Rat](https://studio.tripo3d.ai/workspace/generate/577060cc-4889-4ede-b55b-82f0ac89af94), [Cat](https://studio.tripo3d.ai/workspace/generate/463f7fd0-db39-41f8-b350-2d14f8de666a), [Dog](https://studio.tripo3d.ai/workspace/generate/fe921e83-9214-4f54-8907-2b86583f4547). The script uses each scan's original axes and ground contacts.
- On a fresh checkout, `pwsh -File Tools/Restore.ps1` builds the module and imports the original private assets from Bell Street. It requires read access to that repository. Textures, models, private audio and recordings stay out of public Git history.
- The [scanned materials and prop list](SCANS.md) identifies the external CC0 inputs. The original source Foley includes private Epidemic Sound clips. Keep the project and recordings local until those rights are cleared for your intended use.
- After source changes, run `pwsh -File Tools/Build.ps1`. Run `pwsh -File Tools/Art.ps1 -ImportOnly` after changing the material graph.
- Run `pwsh -File Tools/Run.ps1 Write`, then `pwsh -File Tools/Run.ps1 Read`. These checks start separate engine processes and use a disposable checkpoint at `Saved/Tests/BellStreet.bin`. Read the logs in Saved.
- `pwsh -File Tools/Run.ps1 Menu` exercises the pause keys and loads each route using temporary saves. `pwsh -File Tools/Run.ps1 Trial` drives the campaign with movement, attack, feed and parry inputs. The run must reach nine milestones in order. It reads the positions of actors for steering.
- `pwsh -File Tools/Run.ps1 Film` drives gameplay with a fixed input sequence, captures at 24 simulation steps per second and writes `Evidence/BellStreet.mp4`. Capture uses the offline audio mixer and records the in-game master mix. It cannot establish real-time frame rate. The capture bypasses the player save.
- `pwsh -File Tools/Run.ps1 Wings` starts in Rooftops, detaches a decoy and tests powered ascent.
- `pwsh -File Tools/Run.ps1 Forms` follows Boulder, Maw and Strider on one stretch of road. The recorder checks for a loaded foot on each working rig.
- `pwsh -File Tools/Run.ps1 Breach` records a second route beside the market. `pwsh -File Tools/Run.ps1 Collapse` starts inside and attacks two adjacent pillars. `pwsh -File Tools/Run.ps1 Profile` measures wall-clock frame times in a separate run without recording.
- `pwsh -File Tools/Run.ps1 SurgeProfile` measures the tank release at 24 simulation steps per second without screenshot readback. The editor logs wall, game, render and GPU times over the full route, the 186 frames of flooding and the first 48 frames of the breach. This route needs the source build after Windows 505.
- Record input tests with `pwsh -File Tools/Run.ps1 Controls -Latch` or `-Snack`. Save each route under its own `-Evidence` folder. `Tools/VerifyPackage.ps1 -Modes Controls` accepts the same switches. The climb check measures the animated soles, tension, final roof stance and screen bounds. The meal check looks for full unfolding after a partial feed, all four paws during motion and a stable stop.
- `pwsh -File Tools/Package.ps1` creates the Win64 Development build. `pwsh -File Tools/VerifyPackage.ps1` starts the packaged game three times to verify the checkpoint, restore it, then measure 360 frames after warm-up. To record the combat and demolition routes with the packaged executable, run `& ./Tools/VerifyPackage.ps1 -Modes Film,Breach,Collapse` in PowerShell. These replace the three local clips in Evidence.

- Run `& ./Tools/VerifyPackage.ps1 -Modes Stress` to profile the collapse without saving screenshots. It advances the simulation at a fixed 1/24 second per step and times real frame processing. See `Saved/PackageStress.log`.
- Run `& ./Tools/Opening.ps1 -Packaged` to exercise the nine milestones with fixed time steps at 24, 30, 60, 90 and 120 Hz.
- Use `& ./Tools/VerifyPackage.ps1 -Modes Cover,Raid` to record a block and the Witness theft. Raid starts with Saffron wounded. The clip must show a core transfer, an actual meal and a successful return.
- Use `& ./Tools/VerifyPackage.ps1 -Modes Arrival,Flood,Surge,Finale` to capture the other routes. Arrival starts a new game. Flood attacks a hydrant. Surge ruptures the Drydock tank. Finale stages two surviving cores and drives the feeding input. The clip must include a transfer, 2,847 launches and the next arrival. The last clip cannot verify that a person can finish the whole campaign.

### Repeat the wire and fire escape approaches

On builds with the continuous limb check, add `-LimbSweep` to `CheckApproaches.ps1` for `StriderClimb`, `MawClimb` or `Wings`. For example, run `./Tools/CheckApproaches.ps1 -Route StriderClimb -Yaw @(0) -Pitch @() -LimbSweep -RequireRoof -Evidence ./Evidence/LadderTrace`. The engine option is `-StreetLimbSweep`. Run `node Tools/CheckClearance.mjs <log>` on a complete trace. A crossing deeper than 2.5 mm fails the check. The trace interpolates each visible leg triangle between consecutive poses at intervals of at most 2 mm. It omits simulated bodies and uses the current position of kinematic objects. The game does not need this diagnostic for collision response.

Run `./Tools/CheckApproaches.ps1 -Route Wings -Evidence ./Evidence/FlightGrid` after rebuilding the editor target. Use a fresh directory per run. Pass `-Build` with the packaged Windows folder to test that executable. Keep the 24 Hz step for this flight. The four turns change camera yaw after the powered approach, while the other four flights vary jump impulse by 1% and 2% in each direction. The script checks the resulting angle and jump setting in the game log, final skin contact, swept wing motion, foot support and stride. To replay only the backward pass, add `-Turn 165 -Launch @()`.

For a wall climb, use `./Tools/CheckApproaches.ps1 -Route StriderClimb -Rate 60 -Yaw @(0) -Pitch @(-3) -RequireRoof -Evidence ./Evidence/ClimbGrid`. These runs use the actual game simulation without rendering. Check the recorded picture separately for footing, camera motion and tissue shape.

## Prepare a local playtest

Run the packaged tests and recordings above first. Then run `node Tools/Screening.mjs` to validate and assemble the recordings. Use `node Tools/Report.mjs "Independent review findings"` with the actual verdict. It checks files, capture times, signal levels, logs, contact events and the five opening runs before writing the report. Run `pwsh -File Tools/Archive.ps1 -Archive "Builds/your-playtest.zip"` with an unused path to make a local ZIP and verify every file against the original. The ZIP excludes save slots, traces, raw footage and symbols. Keep it private.

## What this build covers

The city generator lays out 4,896 building sites across three cities. The twelve central storefronts resolve into interiors on approach. Other sites start as closed envelopes. Hitting one replaces it with walls, columns and floors. A light strike can chip a column without releasing the floor. A hard landing can punch through a small patch of roof or break a vent loose. Supports can retain a partial steel frame. Falling spans fracture on impact. Large debris runs in Chaos. Fine debris uses a separate ballistic calculation with one-way collisions. Both keep their transforms on disk. A broken hydrant releases water into a local grid. Buoyancy and drag act on nearby creatures, loose objects, vehicle hulls and ragdolls.

The player can switch among three forms. Most of the weight still rests on a central sphere. Foot plants transfer load to the ground. A lattice deforms the skin at contact before the torso takes the load. A pedestrian can fall without losing tissue. Further hits injure the ragdoll at the point of contact. A heavy wound can detach a foot. Fascia stretches from the wound to the separated mesh until it parts. The simulation tracks 2,847 core identities, their locations and transfers. One physical rival fights at a time. Off-screen encounters advance every 24 seconds of play. The final transformation and the next arrival run when one core remains.

See [FEATURES.md](FEATURES.md) for missing systems and limits. The road can break down to its base layer. Foundations, bridges and many decorative props remain fixed. The game has no complete playthrough or independent visual sign-off.
