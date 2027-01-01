#pragma once
#include "CoreMinimal.h"
#include "Fonts/SlateFontInfo.h"

struct FStreetTuning;

// Display setup for the packaged game: native borderless window, 3D render
// scale from the Display tuning group, and HUD text rasterised at its
// drawn size instead of a small glyph stretched across a wide screen.
namespace StreetScreen
{
    // Called once when the street starts. Leaves windows requested on
    // the command line (tests, captures) alone.
    void Start();
    // Applies the Display tuning group to the renderer.
    void Apply(const FStreetTuning& Tune);
    // HUD font sized for the given canvas scale (1 = 1440 x 810 layout).
    FSlateFontInfo Font(float Scale);
}
