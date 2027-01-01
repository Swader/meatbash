#pragma once
#include "CoreMinimal.h"

class UTexture2D;
class UPrimitiveComponent;
class UMaterialInterface;
class UMaterialInstanceDynamic;
class UStaticMesh;
class FArchive;
struct FStreet;
struct FCreature;
struct FMinimalViewInfo;
struct FInputFrame;

// What the flesh leaves on everything it touches: prints, smears, drips,
// slicks and, after rain and time, the stain that stays in the pores.
//
// The street is covered on demand by square tiles lying on a surface
// plane. Each tile holds a small field on the CPU (amount, moisture,
// soaked stain, powder) plus a coarse map of open sky. Deposits, drying,
// rain wash, run-off and staining all edit that field. The field is drawn
// as one projected decal per tile on opaque surfaces and as a thin film on
// glass. Far, settled tiles are compressed and release their GPU texture.
struct FResidue
{
    static constexpr uint32 SaveTag=0x52534401; // 'RSD' 1
    static constexpr int32 Res=128;              // texels across a tile
    static constexpr int32 Sky=16;               // shelter cells across a tile

    explicit FResidue(FStreet& InStreet);
    ~FResidue();

    enum class EShape : uint8 { Pad, Palm, Drag, Belly, Slick, Drop, Run };
    struct FStamp {
        FVector At=FVector::ZeroVector, Normal=FVector::UpVector, Along=FVector::ForwardVector;
        UPrimitiveComponent* Surface=nullptr;
        double Radius=10., Length=0., Amount=.5, Moisture=1., Paste=0.;
        EShape Shape=EShape::Pad;
        uint32 Seed=0;
        int32 Level=0;
    };

    // Called once per street step after movement and contacts.
    void Step(float Dt);
    // Adds one deposit. Returns the fresh amount already lying under the
    // centre of the stamp before it was applied, so feet can pick it up.
    double Paint(const FStamp& Stamp);
    double Sample(FVector At,FVector Normal,UPrimitiveComponent* Surface) const;

    // Optional trailing extension of the checkpoint: tag, size, payload.
    void Save(FArchive& Ar);
    bool Load(FArchive& Ar,int64 PayloadEnd);

    // Regression control for the Write/Read checkpoint pair.
    void SeedCheck();
    bool VerifyCheck() const;

    // Test route: a walk in from the road under an awning, a meal, rain.
    bool Route=false;
    bool RouteStart(FVector& Start);
    void RouteInput(FInputFrame& I,float Dt);
    bool RouteCamera(FMinimalViewInfo& Out) const;

    // Review of the residue another scripted take leaves behind
    // (-ResidueReview=seconds): stops the player, takes gameplay, trail,
    // wall and glass views, rains on it and takes the same views again.
    bool Steering() const {return Route||Reviewing;}

    int32 TileCount() const {return Tiles.Num();}

private:
    struct FTile;
    struct FTrail;
    FStreet& S;
    TArray<TUniquePtr<FTile>> Tiles;
    TMap<uint64,int32> Lookup;
    TArray<TUniquePtr<FTrail>> Trails;
    UMaterialInterface* DecalMaterial=nullptr;
    UMaterialInterface* FilmMaterial=nullptr;
    UStaticMesh* Plane=nullptr;
    bool Ready=false,Warned=false;
    int32 NextTile=0,Loaded=0;
    double Clock=0.,RainDose=0.,Spent=0.,SpentFrames=0.;
    double NextReport=0.,NextDecals=0.,NextPools=0.,NextReceivers=0.;
    double Phase[4]={};
    mutable double FaceSpent=0.;
    mutable TMap<uint64,bool> Panes;
    int64 Stamps=0;
    TArray<TPair<FVector,double>> Pools;
    // Route state.
    double RouteLapse=1.;
    TOptional<TPair<FVector,FVector>> RouteEye;
    FVector RouteFacade=FVector::ZeroVector,RouteOut=FVector::ForwardVector,RouteSide=FVector::RightVector;
    int32 RouteLeg=0,RouteShots=0,NextRainView=0;
    bool RouteProbed=false;
    double RouteRain=-1.,RouteMeal=-1.,RouteEnd=-1.;
    int32 Rampage=0,ProfileStage=0;
    double ProfileAt=-1.;
    // Views for stills: a named eye, or none for the gameplay camera.
    struct FMark {FVector At=FVector::ZeroVector,Normal=FVector::UpVector;double Radius=10.;};
    struct FView {FString Name;TOptional<TPair<FVector,FVector>> Eye;TOptional<FVector> Face;};
    TArray<FMark> PrintMarks;
    TOptional<FMark> WallMark,GlassMark;
    TArray<FView> Views;
    int32 ViewIndex=-1,ViewHold=0;
    FString ViewSuffix;
    TOptional<TPair<FVector,FVector>> ViewEye;
    bool GameView=false,Reviewing=false,GlassTouched=false;
    double ReviewAt=-1.,ReviewStart=-1.;
    int32 ReviewStage=0;

    void PlanViews(bool Trail);
    bool RunViews(float Dt);
    void ReviewInput(struct FInputFrame& I,float Dt);
    void Still(const FString& Name);

    bool Setup();
    FTile* TileFor(FVector At,int32 Facing,uint64 Key,const FTransform& Base,int32 Level);
    void Classify(UPrimitiveComponent* Surface,FVector At,FVector Normal,int32& Facing,float& Porosity,bool& Glass,bool& Anchored) const;
    void Show(FTile& T);
    void Hide(FTile& T);
    void Upload(FTile& T);
    void Evolve(FTile& T,double Dt);
    void ShelterStep();
    void Retire();
    void Track(FCreature& G,FTrail& Trail,float Dt);
    void Body(FCreature& G,FTrail& Trail,float Dt);
    void SurveyHide(FCreature& G,FTrail& Trail);
    void Drip(FVector From,FVector Normal,UPrimitiveComponent* Surface,double Radius,double Amount,uint32 Seed,int32 Level);
    void WallTouch(FVector At,FVector Normal,UPrimitiveComponent* Surface,FVector Slide,double Radius,double Amount,double Moisture,double Paste,double Load,uint32 Seed,int32 Level);
    bool TouchGlass();
    void Scatter(int32 Count);
};
