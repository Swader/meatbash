# Meatbash • Bell Street

Local Windows UE 5.9 playtest. The [design notes](DESIGN.md) explain the intended endgame. The [visual targets](REFERENCES.md) cover the seven clips. The [feature checklist](FEATURES.md) separates working systems from unfinished ones. This checkout keeps the original browser game in the parent directory.

## Local playtest storage

On this workstation, build, package and capture scripts run [Retention.mjs](Tools/Retention.mjs). The local `Saved/Retention.json` profile keeps four recent complete numbered Windows builds and three recent recordings per replay, route and target. The launch flags in the Unreal log distinguish routes and camera choices even when the filenames match. Custom tuning captures stay outside rotation. Save games, crash investigations, source snapshots, reference footage, the highlights folder, pinned comparisons and unrecognized files stay in place. Old links in field notes can point to retired recordings. The comparison player skips only recordings listed in the local retirement log.

Run `node Tools/Retention.mjs` from `Unreal` to preview. Add `--apply` to run the cleanup. Without a local profile it does nothing. Before a comparison, add its build folder to `pinnedBuilds`, its evidence folder to `pinnedEvidence` or its video path relative to Evidence to `pinnedTakes`. The profile's `root` must be this checkout's absolute Unreal directory. The lower limits for `builds` and `takes` are three and two. Receipts in `Saved/Retention` record removed files and measured free space.

## Current Windows prototype

[Play Windows 2681](Builds/Continuity2681/Windows/Meatbash.exe) · [Watch the 20-second duel](Evidence/Windows2680/Counter/Counter.mp4) · [Windows 2430](Builds/Continuity2430/Windows/Meatbash.exe) · [Compare Windows 2396](Builds/Continuity2396/Windows/Meatbash.exe) · [Windows builds](Builds/) · [Watch the highlights](Evidence/Highlights/meatbash-highlights.mp4) · [Compare recordings](Evidence/Continuity.html)

Open the selected `Continuity` folder in **Builds** and run `Windows/Meatbash.exe`. Keep **Engine** and **Meatbash** beside the executable. Each build has its own save folder. Windows 2396, 2430 and 2455 write save format 037. Windows 2477 writes 038, which adds moving brick joints. Windows 2493 and 2523 write 03a and keep connected groups with more than one load path. Keep separate copies if you switch between builds.

Press **Escape → 1 · Invasion** to start small. Use **M** in the menu to tune physics. Hold **Space** through a running jump to deploy the membrane. Sidestep with **Left Shift**. Hold **K** just before impact to catch a wrist, then release **K** as your opponent swings toward a wall or vehicle. Hold **F** to lift loose cover. Release **F** to throw it or press **K** to put it down.

### Throw Saffron into a brick wall

Start **2 · Bell Street**. Stand on level asphalt with a brick shop behind you. Lock on with **Tab**, step sideways with **Left Shift** as Saffron strikes, then hold **K** to catch the wrist. Let go as the swing lines up with the wall. A foot on the curb can cost you enough traction to miss. Glass can break at a lower impact energy than it takes to wound Saffron.

[Watch the throw](Evidence/Windows2680/Counter/Counter.mp4) or [read its collision log](Evidence/Windows2680/Counter/PackageCounter.log). At 100 kg, Boulder throws 120 kg Saffron at 11.43 m/s. The wall takes a 6.69 kJ hit and sheds 445 kg. Look under the green poster as the dust clears. To record the duel with the normal controls, run `pwsh -File Tools/Run.ps1 -Mode Counter -Orbit` from `Unreal`. Windows 2681 adds a fix for impacts across narrow asphalt strips after the recording.

### Colossus playtest

Open [Windows 2673](Builds/Continuity2673/Windows/Meatbash.exe) and press **Escape → 8 · Colossus** to start at 32 tonnes on a separate street. Drive a shoulder across the corner of a building. Look through the opening as the dust clears. Press **M** in the menu to change the starting mass, impact strength or debris settings. Tap **Left Shift** if rubble pins you.

[Watch the 48-second run](Evidence/Windows2673/Titan.mp4) · [See the 100 kg strike](Evidence/Windows2648/Fines/Masonry.mp4) · [Read the collapse measurements](Evidence/Windows2673/PackageStress.log)

This is a test build. The street averaged 35.25 fps. In the 132-frame collapse, the game thread averaged 44.80 ms against a target of 28 ms. At frame 360, 144 bodies were awake. The fall broke 26 spans in the measured interval, below the target of 29–35. Keep the saves for this build separate.

### Windows 2523 results

[Windows 2523](Builds/Continuity2523/Windows/Meatbash.exe) is a private test. Use **Escape → M → Masonry → Mortar tension** to change how much tension a brick joint can carry. A [charged punch](Evidence/Living2514/ToeFilmMarker.mp4#t=1.2) turns the large connected section of an editor test wall. See [the loads and measurements](DESTRUCTION.md). The [packaged giant](Evidence/Windows2523/Titan.mp4#t=3.4) now hits the upper wall, but the [market escape](Evidence/Windows2523/FailedEscape.mp4#t=17) failed. One foreleg stretches across the rubble while the player tries to stand. The [shop entry](Evidence/Windows2523/Breach.mp4) also failed three collision checks. Keep [Windows 2430](Builds/Continuity2430/Windows/Meatbash.exe) for play.

At 1440 × 810, the [street](Evidence/Windows2523/PackageProfile.log) averaged 35.97 FPS, the [flood](Evidence/Windows2523/PackageSurgeProfile.log) 31.05 and [collapse](Evidence/Windows2523/PackageStress.log) 17.95. All seven package checks and seven earlier saves passed. The filmed gameplay checks are separate.

### Windows 2493 results

[Windows 2493](Builds/Continuity2493/Windows/Meatbash.exe) is the private destruction test. Keep [Windows 2430](Builds/Continuity2430/Windows/Meatbash.exe) for play. The [four-hit shop replay](Evidence/Living2492/JambFilmNick.mp4#t=8.1) shows 1.23 tonnes of brickwork moving together. In [the next take](Evidence/Living2492/FailedOrbit.mp4#t=10.4), the ceiling breaks overhead and the wall separates into groups of five and three pieces. The camera loses the landing. These two recordings are from the editor with input recording enabled. The [Windows collapse test](Evidence/Windows2493/PackageStress.log) averaged 17.28 FPS at 1440 × 810.

### Windows 2477 results

Keep [Windows 2430](Builds/Continuity2430/Windows/Meatbash.exe) for play. [Windows 2477](Builds/Continuity2477/Windows/Meatbash.exe) tests the new brick joints, body clearance and breaking water. When the last support under two connected sections of bare brick gives way, they can fall as one rigid body and split on impact. The joint retains its damage through a save. Window bays and larger groups still separate individually. [Read the destruction trials](DESTRUCTION.md).

In [the market collapse](Evidence/Windows2477/Collapse.mp4) the player reached the street on foot at 20.42 seconds. The flank still flattens under the fallen ceiling. In [the shop](Evidence/Windows2477/Breach.mp4) the player threw the cabinet 4.45 m. The clearance check caught intersections up to 4.5 mm. The [shield fight](Evidence/Windows2477/FailedPaw.mp4) failed the foot deformation check and [the giant](Evidence/Windows2477/FailedStride.mp4) put a sole 7 mm below the street. [Compare the recordings](Evidence/Continuity.html) or [read the results](Evidence/Fieldwork.md).

Seven package checks, six previous saves and 88 tool tests passed before filming. At 1440 × 810 a single street run averaged **35.88 FPS**, the flood **28.52 FPS** and the collapse **20.13 FPS**. The slowest collapse frame took 86.39 ms. Timing comes from unrestricted runs. The recordings use fixed 24 Hz input.

### Movement and combat

Turn with the mouse. **W** follows the view. Hold **Q** against a fixed surface and move into it to climb. Keep **W** down as you let go of **Q** to finish on planted feet. Release both to drop. Press **Space** against a loaded wall to kick away. Press **Space** again in the air and hold to glide. **Tab** cycles targets. **X** toggles automatic framing.

* **1 · Invasion** starts near ground level. Eat the first prey to grow. The camera and travel speed follow body size. Tap **K** when the dog lunges, then hold and release **J**.
* **2 · Bell Street** lets you practice a counter against Saffron. Face the strike. Move left or right and tap **Left Shift** as the shoulder commits. Press **K** or the right mouse button as the wrist passes. You can cancel a windup until the blow releases. Keep holding to turn and release to throw along the tangent. An early parry, a blocked step or a much heavier foe can spoil the catch.
* **5 · Barricade** starts beside a wall. Charge and release **J** against it. Hold **F** to lift a piece, then tap **Tab** to face Saffron. Keep holding **F** to brace the slab. The guard follows the opponent even when the camera is off to one side.
* **8 · Colossus** starts a 32-tonne walk in a separate save. Turn toward a wall with the movement keys. Larger animals need more time to turn and replant their forelegs. The camera pulls back above the roofs. Watch for large foot jumps against clutter and canopies.

While you charge a free strike, the cyan sight follows your aim. Orange brackets show the first surface the fist can reach. Under rubble, a charged strike only marks the wall where the camera can see a reachable patch. A slab or a raised arm can hide it. When you lock onto a rival outside the view, the amber arrow follows its direction around the edge.

Check the weight beside the player meter. If you miss a grip, press **K** before releasing **F** to cancel. An empty throw can cost 8 kg of body mass. Move closer before reaching again.

### Market and rubble

Choose **4 · Market** to test a collapse. The two north supports start with concrete removed around the steel. Other streets begin with intact columns. Strike a loose slab off-centre to turn the struck half as it splits. A direct blow can tear a fallen shop ceiling panel.

When the shop display is bolted down, aim at the support and strike with **J**. Use **F** to lift it after it comes loose. Cutting away the brick behind both rails also brings down a projecting sign.

Hold **E** and move to squeeze through rubble. The turquoise arrow marks a gap the core can enter now. A route can still end under a low ceiling. If the prompt shows two directions, take the first to the bend and the second around it. **Turn** shows how far to turn the mouse before pressing the indicated keys. **Low grip** means the floor gives way or your feet are slipping. **Pushing hard** means you still have traction. Tap **Left Shift** to ram loose material aside. When pinned, aim toward the gap first. The burst uses extra stamina to move the load. Release **E** to stand when the shoulders are clear.

Keep moving to reach for food ahead. Stop to take a bite on either side. Hold **E** and charge **J** to strike low. Release **E** and hold **J** for an overhead lift if rubble still pins you. If a beam pins one shoulder, the charged arm can reach to that side when the path overhead is clear. Release **J** when the prompt turns green. Keep moving forward through the lift to push against the slab. **Overhead load** shows how far the surface moved. A heavy pile can still trap you.

Choose **7 · Brickwork** for a supported wall. Aim at the upper windows. Hold **J**, jump with **Space** and release **J** near the top of the jump. Step sideways to aim at the pier. Windows, holes, released masonry and the pile carry over on reload.

### Tuning and recordings

Press **Escape**, then **M** for [tuning](TUNING.md). Use Page Up and Page Down to change group, arrow keys to edit and Enter to save and apply. Press **L** to load a text file into the draft. Your settings stay separate from the defaults until you press **B** and confirm.

* **Growth** controls feeding speed and hunt distance. Set **Hunt camera** to zero for manual framing while feeding.
* **Movement** includes **Braking crouch**, which controls how far the legs compress in a stop or turn.
* **Weather and light** controls **Street wind**, **Wind direction**, **Gust strength** and **Daylight exposure blend**. Set wind speed to zero for still air.

From `Unreal`, use `pwsh -File Tools/Run.ps1 Masonry` or `pwsh -File Tools/Run.ps1 Sidewalk` to record the corresponding route with the editor. Add `-Orbit` to `Masonry` to test the normal mouse camera and its sight ray. The default uses the directed camera (X). The approach and button timing still come from the replay. A different sight ray can change what the strike hits.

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
