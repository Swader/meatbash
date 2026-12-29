#pragma once
#include "CoreMinimal.h"

struct FPart;
struct FStreetTuning
{
#define STREET_SETTING(Group,Key,Initial,Low,High,Step,Label,Hint) float Key=float(Initial);
#include "StreetTuning.inl"
#undef STREET_SETTING

    double BendScale(const FPart& Piece) const;
    double BreakingSpeed(const FPart& Piece) const;
    float Threshold(const FPart& Piece) const;
    float ChipThreshold(const FPart& Piece) const;
    bool Load(const FString& Path,FString& Reason);
    bool Store(const FString& Path,const FStreetTuning* Base,FString& Reason) const;
};

struct FTuningMenu
{
    FStreetTuning Draft,Defaults;
    FString Path,DefaultPath,Message;
    int32 Row=0;
    bool Visible=false,Confirm=false,Error=false;
    bool Read();
};
