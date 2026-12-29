#pragma once

#include "CoreMinimal.h"

// Landmarks are measured after binding, in fractions of standing height.
// A zero lip height identifies older colour-only pedestrians.
struct FStreetOutfit
{
    static constexpr double FoldRise=81.,FoldBias=39.; // radians per standing height
    const TCHAR* Name;
    double Lip=0., Centre=0., Brow=0., Hem=0.;
    bool Detailed() const { return Lip>0.; }
};

inline constexpr FStreetOutfit StreetOutfits[]={
    {TEXT("walker")},{TEXT("porter")},{TEXT("clerk")},
    {TEXT("fieldjacket"),.864,.003,.921,.465},
    {TEXT("commuter"),.840,-.002,.887}
};

inline const FStreetOutfit* StreetOutfit(const FString& Name)
{
    for(const auto& Outfit:StreetOutfits) if(Name==Outfit.Name) return &Outfit;
    return nullptr;
}

