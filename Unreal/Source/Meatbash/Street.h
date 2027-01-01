#pragma once
#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/HUD.h"
#include "Components/SceneComponent.h"
#include "StreetLens.h"
#include "Street.generated.h"

struct FStreet;

// All the street's visible components share this transform. Tick it
// after Chaos writes back the bodies and before the camera manager.
UCLASS()
class UStreetOrigin : public USceneComponent
{
    GENERATED_BODY()
public:
    UStreetOrigin();
    virtual void TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* Tick) override;
};

// Mesh uploads for the crowd and rain can run on the game thread
// while Chaos integrates the rigid bodies on its own workers.
UCLASS()
class UStreetSurfaces : public UActorComponent
{
    GENERATED_BODY()
public:
    UStreetSurfaces();
    virtual void TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* Tick) override;
};

UCLASS()
class AStreetMode : public AGameModeBase
{
    GENERATED_BODY()
public:
    AStreetMode();
};

UCLASS()
class AStreetPawn : public APawn
{
    GENERATED_BODY()
public:
    AStreetPawn();
    // Chaos asks the owner for the initial velocity of every body.
    // The street owns the fixed origin. Its creatures and vehicles
    // have independent velocities and no pawn movement component.
    // Reading the origin directly avoids searching the entire city.
    virtual FVector GetVelocity() const override
    {
        return RootComponent?RootComponent->GetComponentVelocity():FVector::ZeroVector;
    }
    virtual void BeginPlay() override;
    virtual void SetupPlayerInputComponent(UInputComponent* Input) override;
    void MenuKey(FKey Key);
    void LoseFocus();
    virtual void Tick(float Dt) override;
    virtual void CalcCamera(float Dt,FMinimalViewInfo& Out) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;


    TSharedPtr<FStreet> Street;
    UPROPERTY()
    TArray<TObjectPtr<UObject>> Assets;
};

UCLASS()
class AStreetHUD : public AHUD
{
    GENERATED_BODY()
public:
    virtual void DrawHUD() override;
    void DrawPause(const FStreet& S);
    void DrawTuning(const FStreet& S);
    // Text rasterised at its drawn size. Scale 1 is the 1440 x 810 layout.
    void Print(const FString& Line,FLinearColor Color,float X,float Y,float Scale);
    void Measure(const FString& Line,float& Width,float& Height,float Scale) const;
private:
    StreetLens::FCrawlGuide CrawlGuide;
    StreetLens::FGripPreview GripPreview;
};
