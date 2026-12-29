# Visual review targets

These are the seven clips Bruno supplied. The comparisons use the on-screen action at normal speed and individual frames around contact. A scripted run must exercise the same physics and materials as play. A passing code test cannot establish visual quality.

| Source | What to look for in Meatbash |
| --- | --- |
| [Pablo](https://x.com/AlphaByPablo/status/2132047661528138151?s=20) | Follow a connected front of water down a slope. Watch different objects rise, drift and strike obstructions. Check where the water goes after the release. |
| [Gabe Kauffman](https://x.com/Gabe_Kauffman/status/2132222678937358841?s=20) | A local impact should expose intact beams. The viewer should be able to follow a second failure up the frame while the first fragments are still falling. |
| [Mnilax](https://x.com/Mnilax/status/2133279756657267016?s=20) | Evaluate the silhouette, the implied scale and the density of detail when the camera moves. |
| [Kitonotes](https://x.com/kitonotes/status/2131839292335178038?s=20) | Surfaces and fluids should react where an object breaks. Look for directional sprays, reflected light, changes to wet ground and the effects of heat. |
| [RagerrrYT](https://x.com/RagerrrYT/status/2132565207851335839?s=20) | Cover should become less reliable with each hit. Debris and dust must leave enough visibility to play through the failure. |
| [JL](https://x.com/jl19831113/status/2133521341269549476?s=20) | Compare the contrast of coloured light on rain-soaked surfaces, specular changes on broken glass, and the sharp, uneven edge of the opening. Look for shards accumulating around the breach. |
| [Matt Shumer](https://x.com/mattshumer_/status/2131474253505573013?s=20) | Watch for a sequence of different failures, from small material losses to large structural movement. Fine debris, large blocks and water need to interact with the same surroundings. |

The organism test is separate. Watch the entry point, the propagation of compression, the changing load across the feet, the tear, and the recoil on both sides. A detached part needs to look as if it belonged at the wound. Inspect the skin under direct light, overcast light and reflected street light. Judge the full-size image and the motion.


## Motion review

Use the [local comparison player](Evidence/Compare.html) to step through matched excerpts. It needs the local reference folder and the Windows recordings. I used the [FxTwitter API](https://docs.fxembed.com/api/introduction/) to resolve the seven public videos. The times below come from the MP4s. I inspected consecutive frames around the changes of motion. Source FPS describes the file. The inspection samples are less frequent. The underlying simulation, camera cuts and any editing in these clips are unknown.

| Video and source rate | Visible sequence | Playback check |
| --- | --- | --- |
| [Pablo, 30 fps](https://x.com/AlphaByPablo/status/2132047661528138151?s=20) | Around 21–23 s upper sections topple into the channel. The crest rises behind them. At 26–27 s it overtakes the camera and briefly submerges it. At 27–29 s the water stays high. | Track the front past fixed street furniture, follow loose objects, and check the water left behind. A hydrant tests a small jet. Drydock tests a bulk release. |
| [Gabe, 60 fps](https://x.com/Gabe_Kauffman/status/2132222678937358841?s=20) | At 1.3–4.3 s the hole grows without taking down the entire frame. At 4.3–6.3 s the exposed right bay rotates and folds. Large sections and a spray of smaller particles follow. Much of the other half stands. | Watch the first bay fall before the next loses support. Verify that surviving verticals retain masonry. |
| [Mnilax, 60 fps](https://x.com/Mnilax/status/2133279756657267016?s=20) | The 18-second video is a developer kit presentation. There is no sustained destruction sequence to measure. | Exclude it from the structural timing comparison. |
| [Kitonotes, 60 fps](https://x.com/kitonotes/status/2131839292335178038?s=20) | At 5.9–6.4 s an impact crown falls back into expanding rings. Around 23 s the tank flashes, vents and leans on its frame before rotating away at 24–25 s. | Inspect the material response before the large object moves. Check direction and time to fall. |
| [RagerrrYT, 30 fps](https://x.com/RagerrrYT/status/2132565207851335839?s=20) | The ground blast near 27 s changes the reflected light immediately. At 43–59 s strikes on successive floors remove distinct areas of wall. Uprights remain visible through the opening. | Damage must change what can be seen, entered and used as cover while leaving the adjoining area readable. |
| [JL, 60 fps](https://x.com/jl19831113/status/2133521341269549476?s=20) | Around 8.6–9.1 s the pane first cracks at the point of impact. Larger shards detach from that origin. Between 9.5 and 10.9 s the actor passes through the opening over a bed of fragments. | Inspect the crack origin, the distance and orientation of the settled pieces, specular changes and the actual movement through the hole. |
| [Matt, variable rate averaging 52.24 fps](https://x.com/mattshumer_/status/2131474253505573013?s=20) | At 1–4 s road chunks throw a car off its line and fall back around the crater. At 6.7–8.4 s the building tips and the rooftop tank travels with it before dust reaches the car. At 49–53 s a second tower sinks behind a front of dust that advances across a street already covered in debris. | Track the car and road elevation. Separate the moving load from the later dust. Watch for objects that vanish, float or pass through the ground. |

The clips set a visual target. No source frames, meshes or video textures are in the game.
