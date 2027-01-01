# Live tuning

Press **Escape**, then **M**. The game pauses. Use **Page Up** and **Page Down** for groups, **Up** and **Down** for rows and **Left** and **Right** to edit a value. Hold a key for larger changes. The footer shows the file key, range and effect. The three columns show the proposed, current and default values.

**Enter** saves and applies the edits. Press **Escape** to resume play. The current street stays loaded. Changes affect future contacts. A broken window stays broken. Existing creatures keep their food mass, wounds and shape.

| Key in Tuning | Action |
| --- | --- |
| Escape | Discard the draft and return to pause |
| Backspace | Restore this row to its default |
| R | Restore all defaults in the draft |
| L | Read files into the draft. Press Enter to apply |
| B, then Enter | Make the draft the default for this installation and clear its overrides |

## Controls

Press **Escape**, **M**, then **Page Down** to reach **Movement**. Adjust **Mouse horizontal** and **Mouse vertical** independently. The defaults are 0.15 and 0.13 degrees per mouse count. At 800 DPI a half turn takes about 3.8 cm. Raise the value for a quicker turn.

**Turn speed** sets how fast the creature turns into a run. You can orbit the camera while standing still. **Jump buffer** remembers a tap for 0.15 seconds so you can jump on landing. Hold Space to spread the membrane during the jump.

## Combat and growth

**Follow-up buffer** in Combat keeps one attack or parry tap during the last part of recovery after you land a hit. It defaults to 67 ms. Set it to zero to disable it, or raise it to 180 ms. A miss, stun, pause or change of grip cancels the queued press. Holding a guard still requires holding the button. Windows 1861 includes this control. Windows 1844 has no input buffer setting.

Use **2 · Bell Street** to practise a catch. Face Saffron, step sideways with A or D and tap Left Shift as the arm commits. Press K or right mouse as the pad passes. Hold to pivot and release to throw along the tangent. A defensive tap can cancel a windup. A released strike has to finish. An early release can miss the car. A mistimed step can still parry a frontal blow, but it cannot catch the wrist.

| Group | Controls | Effect |
| --- | --- | --- |
| Concrete and supports | Slab fracture, Concrete bending strength | Slab fracture controls the first break in a solid band over shop glass. Concrete bending strength controls later impacts on the detached band. Use Glass fracture for the thin window below it. |
| Concrete and supports | Asphalt fracture, Asphalt break cost | The first sets the force threshold. Only motion into the surface contributes to a strike. The second sets joules per kilogram of broken road. Raising the cost makes a smaller hole for the same impact. |
| Concrete and supports | Asphalt course, Base failure | Light blows strip a 14 cm course. At the default 7 J/kg and 800 kg threshold, 5,600 J can punch through the base. The striker must supply that much energy. |
| Physical world | Large debris, Fast debris | After the first physics step, pieces at least 30 cm long or moving at least 180 cm/s keep continuous collision and hit reports. Rotation counts toward edge speed. Smaller, slower pieces still block movement. |
| Physical world | Quiet debris, Quiet frames, Awake debris | The shipped tuning file sets 14 cm/s and 3 quiet frames. The solver also checks elapsed time to avoid freezing an object at the top of its flight. Above the target of 250 awake bodies the quietest pieces sleep first. A hard hit or pickup wakes them. The target allows extra pieces in flight. |
| Movement | Pinned burst work | Tap Left Shift while pinned. At the default 3× setting, a successful lift can spend up to 36 extra stamina on top of the 18 for the step. Set it to 1× to keep the basic ram. |
| Physical world | Flesh restitution | Limits rebound after impact. Living bodies and severed limbs start at 0.035. The sliding film on a compressed body caps this at 0.01. |
| Combat | Leg loss  kg | A wound must remove at least 23 kg at the default setting. The detached piece must also weigh enough to contain the foot and calf at the creature's current size. |
| Combat | Collapse view | Set the eye height across the junction in centimetres. The default is 182 cm. Choose 740 cm for a higher view across the rooftops of parked cars. The camera rises over obstacles. |
| Counter | Parry window, Sidestep window | Default tap lasts 0.14 s. A full-power catch has about 0.20 s for Boulder, 0.23 s for Maw and 0.17 s for Strider. The pad must still be within reach. |
| Counter | Swing speed, Swing effort, Slam injury | Tangential drive, stamina drain and minimum energy lost in a slam. Slippery paving or an unstable foothold weakens the turn. |
| Growth | Hatchling pace, Giant stride | For the same form, the opening body moves at about 16% of adult ground speed. Above adult size, longer strides increase speed as cadence slows. |
| Growth | Feeding, Hunt distance | Base feeding transfers 3.2 kg per second of chewing. Intake increases that rate by 60%. The next animal appears at 2.85 times the base distance where the street is clear. Change this before the next meal ends. |
| Growth | Hunt camera | In cinematic view (X), set the framing strength when facing prey. Zero keeps the landing view through the first bite. Half strength gives about half the first camera swing. |
| Growth | First camera, Giant distance, Miniature focus | Set the first chase distance, pull back at large sizes and narrow the band of focus. Set focus to zero to disable the optical effect. |
| Growth | Colossus start | Choose the starting mass for a fresh **8 · Colossus** street. Restarting archives that street's existing save. The campaign has its own save. |
| Growth | Shoulder impact, Car roof load, Fire escape load | Horizontal collision energy in joules and sustained foot loads in kilonewtons. |
| Vehicles and people | Suspension, Damping ratio | In editor builds from 138, each wheel rests on the local surface. Start at 1.65 Hz and 0.63 damping. Raise the frequency to reduce dive. Raise damping to settle faster after an impact. |
| Vehicles and people | Acceleration, Brakes | From editor build 139, dry acceleration starts at 223 cm/s². Wet grip limits the force the tyres can transmit. |
| Vehicles and people | Ignition crush, Fuel life | Ignition depends on the displacement at the engine. A flooded engine goes out and stays spent. |
| Stormwater | Blood wash rate, Spray mist | Control film erosion and suspended mist. The local current and depth determine which stains wash away. |

## Try a change

Choose street 7, Brickwork. Hold J, jump with Space and release J near the top. A pane shatters separately from the wall. Step sideways to line up with a brick pier.

* On loose rubble, **Brick bond strength** and **Stone bond strength** set the work needed for a local split. Remaining energy follows the fragment under the blow, so a hard hit can open several joints. **Concrete bending strength** also resists further cracks in a solid plate. A loose fragment must have enough mass for two physical pieces. Try the same strike with a fresh pile after changing the value.
* Increase **Brick fracture** to require more cumulative impact work before a hole opens. Increase **Brick bond strength** to remove less material when the wall gives way.
* **Brick facing release** sets how hard a loose section must stop before the facing separates from the backing. **Awning edge load** controls how much force can rest on the outer rail. The same weight close to the wall has less leverage.
* **Brick bending strength**, **Stone bending strength** and **Concrete bending strength** govern detached pieces. A window has less bending resistance while both piers are present. After a crack separates them, each piece resists the next impact according to its remaining width and openings. A lower value makes a piece fracture sooner and sends cracks farther through it on impact. The launch still uses the measured impact speed.
* Increase **Column strength** to protect the load path. **Cover loss** controls how much concrete flakes off the outside. **Signal arm frequency** sets how fast the overhead crossbar swings back after impact. Its initial value is 1.24 Hz. **Streetlight anchor** controls the work needed to shear a lamp post. Higher hits have more leverage. **Bearing slip** sets the drop distance used to estimate the starting speed when a section pivots off its last support. A setting of zero lets gravity start the fall from rest. Street 4 has two weakened columns for testing a rare collapse.
* **Tendon reach** sets the base range at 100 kg. It defaults to `TendonReach = 1520` cm. At 8 kg it reaches about 6.1 m. The range increases with mass up to the base range. Consuming Saffron unlocks **Extended reach** (`TendonGain = 1.85`). The saved Intake trait also restores the upgrade. These settings are in the source build after Windows 505.
* **Cable limit** (`CableLimit = 2.4`, in kN) controls the load that tears down a pair of signal wires. Below this load, you can hang from a wire. Above it the span breaks away. The poles stay up unless they take a direct hit or a building falls on them. A checkpoint keeps the span down.
* **Facade tie** (`FacadeTie`, 0.15 MPa) controls how much force a remaining strip of floor can exert on a brick wall pulling away from it. **Mortar tension** controls the horizontal brick joints. A solid transom below a damaged window can keep the wall standing even after its ties fail.
* **Pane stiffness** (`PaneStiffness = 70` GPa) sets how much edge pressure a loose window can carry before it buckles. Raise it to keep the sheet intact under a heavier load. **Glass fragment strength** governs impacts on released glass. The two settings act independently.
* **Branch failure** (`ForkMoment = 3.2` kNm) controls the bending load at a tree fork. Hit the tip sideways to get leverage. A pull along the grain has less effect. **AC unit load** (`CompressorLoad = 13.5` kN) controls the wall brackets. Both settings are under Glass, wood and fittings in builds after 549.
* **Tendon reel** sets the speed of contraction under light load. The default `ReelSpeed = 1040` is in cm/s. **Tendon pull** (`TetherForce = 3.8`) caps the muscle force in multiples of the weight of the flesh at standard gravity. Increasing physical mass slows the lift. **Wall speed** (`WallSpeed = 365`) is the target in cm/s while pressing forward into a wall. Grip and clearance limit the climb.
* **Tendon shot** (`CastSpeed = 4200`) sets maximum speed in cm/s. A shot across a street starts at that speed. On a wall the folded tissue has to accelerate. **Tendon moving fraction** (`CastFraction = 0.17`) sets how much of the creature's mass moves into a close hold. Increase it to slow the start of the reach. The reel speed limits how much tissue the shoulder can feed out each second.
* **Wall push** (`WallStroke = 0.11`) sets the time in seconds for Boulder to extend after crouching. A longer push keeps the planted heel on the wall for more of the jump. A missed hold costs the remaining thrust. This setting leaves the ground jump unchanged.
* **Braking crouch** in Movement limits how far the legs bend when a planted foot brakes or redirects the body. The default `BrakeBend = 0.48` allows 48% of the crouch stroke. Set it to zero to keep braking with no extra crouch. Landing compression still works.
* At **Weight per unit of flesh** 1.5, a creature with 100 kg of flesh has 150 kg of physical mass. **Movement inertia** slows changes of speed. **Rotational inertia** changes its response to torque.
* **Vehicle yield** sets the impact threshold for a dent. **Dent depth** controls the deformation above that threshold. **Engine failure** sets the amount of crush that disables propulsion.
* In cinematic view (X), **Combat** → **Keep rival in view** controls how far the camera pans toward the other fighter in close combat. Zero leaves the pan to the player. **Space below feet** controls the lower margin of the image. Neither setting changes the direction of a strike.
* **Roll-up door** controls how much work pulls steel slats from the garage guides. Change `ShutterTear` to test a stiffer door. The default is 0.32. The [editor test](Evidence/Living114a/Read.log) strikes a hardened door, softens the fasteners and measures the speed of the released section. Available in editor source after Windows 113b.
* **Shop sign edge load** controls how much force tears a sign away at the ends of its rails. The default is 5,700 N. Hits near the wall have less leverage. **Hanging supports** controls direct attacks against the metal brackets. A detached sign loses its light and can be picked up.
* **AC casing crush** sets the work needed to fold a detached air conditioner between two surfaces. The default is 3,200 J. Use `CoilCrush = 1600` for a weaker casing. `CompressorLoad` controls the wall brackets separately. The motor stays solid.
* **Hanging supports** in Glass, wood and fittings governs direct hits to window rails. The default is 0.36. Two hits that individually fall short can still work a rail loose. The broken rail stays in the city and the other rails keep their own fasteners. This change uses save format 033. Builds through Windows 1848 read up to format 032.
* **Sign tube crush** in Glass, wood and fittings sets how much work breaks the glass on a loose sign squeezed from both sides. The default is 6,400 J. Set `TubeCrush = 3200` to halve it. The rails and steel frame still carry loads. You can adjust cabinet strength separately. Available in editor source after Windows 1215.
* **Awning edge load** controls how much force tears a bracket from the wall. **Soffit edge load** controls the metal panels under the canopy. Each panel can pull free under a load from above or below. **Loose soffit tear** sets the energy needed to tear the released metal sheet. It starts at 540 J. A strike near the end can spin the tray away before it tears. **Canvas seam work** controls how much energy separates loose fabric from both tubes. The latter starts at 66 J in the source build from pass 160. Try 120 J for a stronger seam. These settings apply to different stages of the same impact sequence. The rigid diner canopy keeps its steel shell.
* **Under cover** and **Pan ramp** in Combat control the camera when rubble traps the creature. The defaults are 112 degrees per second and 0.17 seconds to reach full speed. Try increasing the ramp to 0.25 seconds to slow reversals. These two settings require editor build 261 or later.
* **Push release** in Movement sets the speed at which a separating piece stops pushing against compressed flesh. The default `PressRelease = 346` is in cm/s. Try 260 to reduce recoil in tight spaces. The pressure calculation includes the rotation of the stone and the motion of the body. Available from editor build 262.
* **Cabinet crush** in Glass, wood and fittings controls how much work opens a detached cabinet in a collision. The editor default from 261 is 6,400 J. Set `CaseCrush = 9600` for stronger steel. Standing weight alone does not count as an impact. For a direct punch use **Cabinet seams**.
* In **Masonry**, **Mortar tension** (`BedTension`, 0.15 MPa) controls how much unsupported brickwork can overhang the last pier. Try 0 to let the wall tip as soon as its centre of mass passes the edge. Higher values hold more weight on narrow beds. **Brick bending strength** multiplies the setting. The next cut checks the remaining joint width, wall thickness and local gravity. In bare brickwork, the check covers level footings and any single connection carrying an entire overhang, including sloping joints. A side tie that supplies a second load path will keep the single joint from taking the full load. The same setting applies to exposed window sills when part of the floor breaks away. In the [four-piece window trial](DESTRUCTION.md#when-a-corner-of-the-floor-breaks-away), 40 cm of floor holds at 0.15 MPa and gives way at 0.01 MPa. A neighbouring intact bay or a tie to a different floor still counts as a rigid support.
* In **Masonry**, **Mortar fatigue** (`JointFatigue`, 0.72) sets the fraction of a blow that weakens a loose brick section when it survives the hit. **Slab fatigue** (`SlabFatigue`, 0.41) in **Concrete and supports** does the same for stone and concrete. Hit near the same spot to use that damage. It follows the piece when it moves, survives a save and is spent when the piece splits. Each piece tracks its strongest damage site. Set both to zero to disable further buildup.
* In **Glass, wood and fittings**, **Carton collapse** (`CartonCrush`, 5.5 J), **Can buckling** (`CanCrush`, 13 J) and **Bottle collapse** (`BottleCrush`, 19 J) set the work needed to crush loose goods. Lower the values for weaker containers. A folded package keeps its mass and has a smaller collision shape. These five settings are in editor build 350a and later.
* **Joined wall spin** (`BondedTurn`, 0.02 rad/s) and **Joined wall rest steps** (`BondedDelay`, 48 solver steps) apply to brick sections that still move as a unit. Lower the spin threshold or increase the delay if a wall stops partway through a slow turn. Loose bricks keep their own rest settings.
* In **Physical world**, **Shelf goods rest** (`StockRest`, 1 cm/s), **Shelf goods spin** (`StockTurn`, 0.05 rad/s) and **Shelf goods rest steps** (`StockDelay`, 4 solver steps) control how soon loose merchandise can come to rest. A support that is still moving can keep a group awake. Increasing the speed limits can leave slowly rolling cans stationary too soon.
* In **Stormwater**, **Blood absorption** (`BloodAbsorption`, 0.96) changes how much light the water absorbs as the depth and concentration increase. Set it to zero to inspect the wave surface without a red tint. The current still transports the dissolved blood.
* **Shelf shock** in Glass, wood and fittings controls how hard an impact must be to shake products from a detached cabinet. A tilt also lets products slide out. Available from Windows 112.
* **Crushed joint** in Masonry sets how many centimetres of mortar compress along the edges of a detached brick fragment. Windows 358 starts at 0.63 cm. The next editor build uses 0.95 cm in [Defaults.txt](Tuning/Defaults.txt). Thin pieces compress less. Set `JointCrush = 0` to see how tightly fresh pieces can wedge in the opening. It affects new breaks only. Existing debris keeps its shape and mass across reloads. Available since editor 278 and Windows 280.
* **Street wind**, **Wind direction** and **Gust strength** share one wind field in Weather and light. The defaults are `WindSpeed = 210` cm/s, `WindYaw = 0` degrees and `GustScale = 1`. Zero degrees blows along positive Y and 90 degrees blows toward negative X. Set the gust strength to zero for steady wind. Set the speed to zero for still air.
* **Air rush volume** in Weather and light sets the loudness of air over the gliding membrane, a swinging rival or a thrown object. Set `RushGain = 0` to mute these three sounds. The default is 1. Faster motion through the wind makes them louder. Only the motion of the source and listener changes the Doppler shift.
* **Pane crash** in Vehicles and people sets how much glass a vehicle must shed in one dent before you hear a full crash. The default is `GlassCrash = 280` cm². Small cracks can sound first. A later impact can break another pane on the same vehicle.
* **Skin reflection** in Weather and light adjusts reflections on the body, arm and gliding membrane. Start at `SkinSpecular = 0.31`. Try `0.50` for the older, brighter highlight. Press Enter to apply it while the game is running.
* **Masonry dust** in Weather and light sets the density of airborne powder. It leaves the mass, strength and position of fragments unchanged.
* **Tissue pressure** in Movement controls how strongly a squeezed creature pushes back as its skin loses volume. At 1, the core can slip under a beam while the shoulders spread sideways. When the shoulders run out of room, the core resists further compression. At 0, the player can still lift rubble and release squeeze manually.
* **Wheel rut depth** and **Gutter depth** in Stormwater add water along wheel tracks and at the curb. Both fade at intersections. The game samples the same depressions for the splash, asphalt and paint.
* **Stormwater** sets the water line, the slope at puddle edges, the thin film over raised aggregate, and the strength of foot spray. **Wake strength** changes the waves from a footfall in standing water. **Runoff** sets water speed along the gutter in centimetres per second. Storm intensity and accumulated wetness control how much reaches each drain.
* **Manhole cover** sets the mass in kilograms for new and loose lids. **Skin stretch limit** sets the ratio of stretched to resting edge length where tension starts resisting a pull.
* **Wrist recoil** controls how quickly a stopped arm pulls back. **Leg recovery** controls how quickly an airborne heel comes back under the hip after a counter. **Panel fold time** controls how long a body panel takes to settle after a deep hit.
* **Follow-through** gives the camera time to ease back after two monsters separate. **Dust impulse** sets the downward impact needed for a full ground surge. Use **Masonry dust** for opacity.
* Set **Time rate** to zero to hold the light during comparisons. T still advances time by four hours and Y toggles rain.

These are game balance values. The strength scales approximate damage and are not laboratory measurements.

## Tune from a text editor

In Windows, open the Meatbash folder beside the launcher. In the source checkout, use the Unreal folder. Enter in the menu creates `Saved/StreetTuning.txt` with the full control list. Lines with a leading # inherit the default. To override a value, remove the # and change the number. Use a period for decimals. Repeated keys, unknown names and invalid numbers reject the entire edit. Correct the file, press L and check the draft before applying it.

For a separate preset, launch with `-StreetTuning="C:\path\to\MyPreset.txt"`. This selects that file for the session, including writes. A preset can contain only the lines you want to change.

```text
Gravity = 820
MonsterWeight = 1.25
BrickBonds = 0.046
CarYield = 150
```

Baking writes **Tuning/Defaults.txt** and saves the previous file under **Saved/TuningHistory**. To carry settings from a Windows playtest into future packages, copy the baked file to [Unreal/Tuning/Defaults.txt](Tuning/Defaults.txt) in the source checkout. To undo a bake, restore a backup there or in the installation you changed, then reload. Use R and Enter to clear remaining overrides.

## Shop fixtures

Under **Glass, wood and fittings**, **Fixture fasteners** controls the work needed to unbolt a cabinet. **Cabinet seams** sets the strike strength needed to separate its casing after it comes loose. Lighter hits can knock groceries from the shelves. Try `CaseTear = 1.2` for a tougher cabinet. The default is `0.66`. Panels retain the mass of the empty cabinet across a save and reload.

## Replay the same strike

[Soft mortar](Tuning/SoftMortar.txt) and [strong mortar](Tuning/StrongMortar.txt) change only BrickBonds. Run these commands from the Unreal folder to record both in the editor.

```powershell
./Tools/Run.ps1 Masonry -TuningFile ./Tuning/SoftMortar.txt -Evidence "$PWD/Evidence/Soft"
./Tools/Run.ps1 Masonry -TuningFile ./Tuning/StrongMortar.txt -Evidence "$PWD/Evidence/Strong"
```

Windows 76c uses F9 for reload. In that package Unreal also takes a screenshot when F9 is pressed.

The [setting list](Source/Meatbash/StreetTuning.inl) defines the built-in values, bounds, steps and descriptions. The menu and file reader share it. The save, reload and menu tests use a separate tuning directory so they cannot overwrite a player's settings.
