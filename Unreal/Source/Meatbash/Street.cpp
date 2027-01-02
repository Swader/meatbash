#include "Street.h"
#include "StreetLens.h"
#include "Screen.h"
#include "SupportAudit.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "ProfilingDebugging/MiscTrace.h"
#include "Components/DirectionalLightComponent.h"
#include "Simulation.h"
#include "Residue.h"
#include "Fauna.h"
#include "Camera/CameraTypes.h"
#include "Camera/PlayerCameraManager.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Kismet/GameplayStatics.h"
#include "Kismet/KismetSystemLibrary.h"
#include "UnrealClient.h"
#include "RenderTimer.h"
#include "DynamicRHI.h"
#include "RHIGPUReadback.h"
#include "Async/ParallelFor.h"
#include "ImageUtils.h"
#include "Misc/FileHelper.h"
#include "LocalVertexFactory.h"
#include "PSOPrecache.h"
#include "MaterialShared.h"
#include "PhysicsEngine/PhysicsSettings.h"

AStreetMode::AStreetMode()
{
    DefaultPawnClass=AStreetPawn::StaticClass();
    HUDClass=AStreetHUD::StaticClass();
}
UStreetOrigin::UStreetOrigin()
{
    PrimaryComponentTick.bCanEverTick=true;
    PrimaryComponentTick.TickGroup=TG_PostPhysics;
}
void UStreetOrigin::TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* Tick)
{
    Super::TickComponent(Dt,Type,Tick);
    auto* OwnerPawn=Cast<AStreetPawn>(GetOwner());
    if(OwnerPawn&&OwnerPawn->Street) OwnerPawn->Street->Present();
}

UStreetSurfaces::UStreetSurfaces()
{
    PrimaryComponentTick.bCanEverTick=true;
    PrimaryComponentTick.TickGroup=TG_DuringPhysics;
}
void UStreetSurfaces::TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* Tick)
{
    Super::TickComponent(Dt,Type,Tick);
    auto* OwnerPawn=Cast<AStreetPawn>(GetOwner());
    if(!OwnerPawn||!OwnerPawn->Street) return;
    FStreet& S=*OwnerPawn->Street;
    const double Begin=FPlatformTime::Seconds();
    // Grit reads the public scene and the finished water grid.
    // These one-way sweeps can overlap Chaos. The post-physics
    // skin pass still resolves contacts with the new body poses.
    if(S.FragmentDt>0.) {
        S.ScatterStep(S.FragmentDt);
        S.FragmentDt=0.;
        if(S.Stress) {
            S.Cost.Fragments+=FPlatformTime::Seconds()-Begin;
            S.Cost.Chips+=S.Airborne.Num();
        }
    }
    S.FinishCrowd();
    // The shallow-water solve and buoyancy feed this physics step.
    // The mesh reads only that completed grid and has no collision.
    S.DrawFloods();
    if(S.PresentationDt>0) S.Precipitation(S.PresentationDt);
    if(S.Stress&&S.Cost.PhysicsBegin>0.) S.Cost.Overlap+=FPlatformTime::Seconds()-Begin;
}

AStreetPawn::AStreetPawn()
{
    PrimaryActorTick.bCanEverTick=true;
    PrimaryActorTick.TickGroup=TG_PrePhysics;
    RootComponent=CreateDefaultSubobject<UStreetOrigin>(TEXT("Origin"));
    CreateDefaultSubobject<UStreetSurfaces>(TEXT("Surfaces"));
}
void AStreetPawn::BeginPlay()
{
    Super::BeginPlay();
    StreetScreen::Start();
    Street=MakeShared<FStreet>(this);
    auto& S=*Street;
    S.Demo=FParse::Param(FCommandLine::Get(),TEXT("StreetDemo"));
    S.TitanRun=FParse::Param(FCommandLine::Get(),TEXT("StreetTitan"));
    S.WreckRun=FParse::Param(FCommandLine::Get(),TEXT("StreetWreck"));
    S.CounterRun=FParse::Param(FCommandLine::Get(),TEXT("StreetCounter"));
    S.CoverRun=FParse::Param(FCommandLine::Get(),TEXT("StreetCover"));
    S.Breach=FParse::Param(FCommandLine::Get(),TEXT("StreetBreach"));
    S.Demolition=FParse::Param(FCommandLine::Get(),TEXT("StreetCollapse"));
    S.SurgeRun=FParse::Param(FCommandLine::Get(),TEXT("StreetSurge"));
    S.FloodRun=FParse::Param(FCommandLine::Get(),TEXT("StreetFlood"));
    S.ArrivalRun=FParse::Param(FCommandLine::Get(),TEXT("StreetArrival"));
    S.FinalRun=FParse::Param(FCommandLine::Get(),TEXT("StreetFinale"));
    S.RaidRun=FParse::Param(FCommandLine::Get(),TEXT("StreetRaid"));
    S.SidewalkRun=FParse::Param(FCommandLine::Get(),TEXT("StreetSidewalk"));
    S.MasonryRun=FParse::Param(FCommandLine::Get(),TEXT("StreetMasonry"));
    const bool RoofGlides=FParse::Param(FCommandLine::Get(),TEXT("StreetGlides"));
    S.WingsRun=RoofGlides||FParse::Param(FCommandLine::Get(),TEXT("StreetWings"));
    S.FormsRun=FParse::Param(FCommandLine::Get(),TEXT("StreetForms"));
    S.CrowdRun=FParse::Param(FCommandLine::Get(),TEXT("StreetCrowd"));
    S.FaunaRun=FParse::Param(FCommandLine::Get(),TEXT("StreetFauna"));
    S.Review=S.CrowdRun||S.TitanRun||S.WreckRun||S.CounterRun||S.SidewalkRun||S.MasonryRun||S.WingsRun||S.FormsRun||S.RaidRun||S.CoverRun||S.SurgeRun||S.ArrivalRun||S.FinalRun||S.FloodRun||S.Breach||S.Demolition||FParse::Param(FCommandLine::Get(),TEXT("StreetFilm"));
    S.Stress=FParse::Param(FCommandLine::Get(),TEXT("StreetStress"));
    S.Demolition|=S.Stress;
    S.ProfileRun=S.Stress||FParse::Param(FCommandLine::Get(),TEXT("StreetProfile"));
    S.Trial=FParse::Param(FCommandLine::Get(),TEXT("StreetTrial"));
    S.ControlRun=FParse::Param(FCommandLine::Get(),TEXT("StreetControls"));
    S.RemainsRun=FParse::Param(FCommandLine::Get(),TEXT("StreetRemains"));
    // A recorded fight can use the normal mouse camera. The two
    // views share the same inputs, impact checks and save isolation.
    const bool FreeCamera=(S.Breach||S.CoverRun||S.Demolition||S.CounterRun||S.MasonryRun)&&FParse::Param(FCommandLine::Get(),TEXT("StreetOrbit"));
    S.Directed=S.Demo||(S.Review&&!S.TitanRun&&!S.CrowdRun&&!FreeCamera)||(S.ProfileRun&&!S.TitanRun)||S.Trial;
    // The remains route writes its own test checkpoint; the reload pass reads it back.
    S.ReadOnly=S.Directed||S.Review||S.ControlRun||(S.RemainsRun&&!FParse::Param(FCommandLine::Get(),TEXT("StreetRemainsReload")));
    auto* Mode=GetWorld()->GetAuthGameMode();
    S.MenuTest=FParse::Param(FCommandLine::Get(),TEXT("StreetMenu"));
    S.PlaySlot=FMath::Clamp(UGameplayStatics::GetIntOption(Mode->OptionsString,TEXT("StreetSlot"),0),0,StreetRoutes().Num()-1);
    if(S.ControlRun) S.PlaySlot=FParse::Param(FCommandLine::Get(),TEXT("StreetHatch"))?0:1;
    if(S.MasonryRun) S.PlaySlot=6;
    const bool GiantStrikes=S.ControlRun&&FParse::Param(FCommandLine::Get(),TEXT("StreetGiantStrikes"));
    const bool GiantStart=GiantStrikes||(S.ControlRun&&FParse::Param(FCommandLine::Get(),TEXT("StreetGiantGait")));
    const bool DuelTest=S.ControlRun&&FParse::Param(FCommandLine::Get(),TEXT("StreetDuel"));
    const bool GuardTest=S.ControlRun&&FParse::Param(FCommandLine::Get(),TEXT("StreetDefence"));
    const bool StreetFight=S.CounterRun||DuelTest||GuardTest;
    if(S.TitanRun||GiantStart) S.PlaySlot=7;
    // The crowd take films one body size per run. A Colossus uses its own street.
    float CrowdMass=0.f;
    if(S.CrowdRun) {
        CrowdMass=8.f;
        FParse::Value(FCommandLine::Get(),TEXT("CrowdMass="),CrowdMass);
        if(CrowdMass>=5000.f) S.PlaySlot=7;
    }
    S.NewGame=UGameplayStatics::HasOption(Mode->OptionsString,TEXT("NewStreet"));
    if(S.Interactive()) {
        PrimaryActorTick.bTickEvenWhenPaused=S.MenuTest;
        FCoreDelegates::ApplicationWillDeactivateDelegate.AddUObject(this,&AStreetPawn::LoseFocus);
    }
    S.StartTuning();
    S.StartContacts();
    // Blood first appears mid-strike. Its procedural mesh uses the local
    // vertex factory and casts no shadows. Prepare the translucent passes
    // while the city loads so this draw need not wait for the driver.
    S.BloodFilm=S.Asset<UMaterialInterface>(TEXT("/Game/Street/BloodFilm"));
    // Content made before Tools/Blood.py keeps the older film.
    S.BloodPool=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Street/BloodPool"));
    if(S.BloodPool) Assets.AddUnique(S.BloodPool);
    S.BloodRinse=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Street/BloodRinse"));
    if(S.BloodRinse) Assets.AddUnique(S.BloodRinse);
    else UE_LOG(LogTemp,Warning,TEXT("Blood decal material missing. Run Tools/Art.ps1 to build /Game/Street/BloodPool."));
    auto* SpraySheet=S.Asset<UMaterialInterface>(TEXT("/Game/Street/SpraySheet"));
    // Make the fracture material resident during street loading even
    // when the renderer has disabled component PSO precaching. The
    // intact shop panes use their own facade shader until impact.
    auto* SplitPane=S.Asset<UMaterialInterface>(TEXT("/Game/Street/FracturedGlass"));
    // The glide membrane opens in the air. Load it with the city so its
    // shaders are ready before the first jump (Tools/Membrane.py).
    auto* WebSkin=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Street/Membrane"));
    if(WebSkin) Assets.AddUnique(WebSkin);
#if WITH_EDITOR
    // Editor runs compile shaders on demand. Finish this one now so the
    // first glide does not open with the placeholder checkerboard.
    if(WebSkin) if(FMaterialResource* Resource=WebSkin->GetMaterialResource(GMaxRHIShaderPlatform))
        Resource->FinishCompilation();
#endif
    FGraphEventArray SurfacePasses;
    if(IsComponentPSOPrecachingEnabled()) {
        const FVertexFactoryType* Factory=&FLocalVertexFactory::StaticType;
        auto Prepare=[&](UMaterialInterface* Material,bool CastShadow) {
            FPSOPrecacheParams Params;
            Params.SetMobility(EComponentMobility::Movable);
            Params.bStaticLighting=false;
            Params.bUsesIndirectLightingCache=false;
            Params.bCastShadow=CastShadow;
            TArray<FMaterialPSOPrecacheRequestID> Requests;
            SurfacePasses.Append(Material->PrecachePSOs(MakeArrayView(&Factory,1),Params,EPSOPrecachePriority::High,Requests));
        };
        Prepare(S.BloodFilm,false);
        // The airborne water sheet uses the same movable local factory
        // without shadows. Load its after-DOF pass before the first breach.
        Prepare(SpraySheet,false);
        // Fracture switches the baked facade to movable procedural
        // panels. Their velocity and depth passes use the same local
        // factory as the folds of a creature, canopy or garment.
        for(const TCHAR* Name:{TEXT("Facade"),TEXT("ClayCore"),TEXT("Flesh"),TEXT("StreetCanvas"),TEXT("StreetWear")})
            Prepare(S.Asset<UMaterialInterface>(FString(TEXT("/Game/Street/"))+Name),true);
        Prepare(SplitPane,true);
        if(WebSkin) Prepare(WebSkin,true);
    }
    // A breach requests these meshes and the spray material in the
    // same physics step. Resolve them while loading the city, before
    // the first broken wall or water jet can flush the asset loader.
    for(const int Shape:{0,2,3,4,5})
        S.Asset<UStaticMesh>(FString::Printf(TEXT("/Game/Street/Rubble%d"),Shape));
    S.Asset<UStaticMesh>(TEXT("/Game/Street/SprayDrop"));
    S.Asset<UMaterialInterface>(TEXT("/Game/Street/SprayBead"));
    S.Asset<UMaterialInterface>(TEXT("/Game/Street/SheetWater"));
    S.BuildCity();
    // Fracture can expose both sides of hundreds of pieces on the same
    // frame. Resolve their surface scans before the first hit.
    for(const TCHAR* Finish:{TEXT("ph_brickgrit"),TEXT("ph_edge"),TEXT("ph_aggregate"),TEXT("ph_slab")})
        S.Surface(Finish)->SetForceMipLevelsToBeResident(false,false,60.f,0,true);
    // The residue take never touches the player's save.
    if(FParse::Param(FCommandLine::Get(),TEXT("StreetResidue"))) S.ReadOnly=true;
    const bool Opening=S.StartAtFlock();
    if(Opening) S.Player.Mass=8;
    const bool Barricade=S.CoverRun||S.PlaySlot==4;
    V Start(-561,0,95);
    if(Opening) Start=V(-561,0,470);
    else if(S.SurgeRun||S.PlaySlot==2) Start=FStreet::Waterworks()+V(793,0,99);
    else if(S.FloodRun) Start=V(1231,539,100);
    else if(S.Demolition||S.PlaySlot==3) Start=V(2010,2321,106);
    else if(S.WreckRun) Start=V(1570,-470,104);
    else if(StreetFight) Start=V(-7390,DuelTest?429:-429,97);
    else if(S.SidewalkRun) Start=V(3385,-266,102);
    else if(S.PlaySlot==6) Start=V(1571,514,108);
    else if(S.Breach) Start=V(1740,195,95);
    // Leave room for the foot spread on the pavement beside the coach.
    else if(Barricade) Start=FStreet::BarricadeStart();
    if(RoofGlides) {
        // Pick a real furnished roof. Prefer a west street edge and an
        // open deck over vents, stair enclosures or water tanks.
        S.PlaySlot=1;
        S.Player.Mass=100;
        S.Hour=17.09f;
        S.Rainfall=S.Wet=0;
        double RoofCost=DBL_MAX;
        for(const auto& Site:S.Sites) {
            if(Site.Center.Size2D()>16000.) continue;
            const bool WestEdge=FMath::IsNearlyZero(FMath::Fmod(Site.Center.X-1710.,double(CityBlockCm)));
            const double Venue=Site.Center.Size2D()+100000.*FMath::Abs(Site.Roof.Num()-8)
                +(WestEdge?0.:50000.)-25.*Site.Size.Z;
            if(Venue>=RoofCost) continue;
            RoofCost=Venue;
            S.GlideDeck=Site.Center+Up*(Site.Size.Z+12.);
        }
        Start=*S.GlideDeck+V(427,440,S.Player.FreeRadius()+10.);
        S.View=Rot(-9,197,0);
    } else if(S.WingsRun) S.PlaySlot=5;
    if(S.PlaySlot==5) {S.Player.Mass=180;Start=V(-2340,0,131);}
    if(S.PlaySlot==7) {
        S.Player.Mass=S.Tune.TitanMass;
        // Keep the new core inside the crossing. Starting in the
        // west arm crushed its lamp and injured the player at rest.
        // Compare wall strikes halfway along the street, clear of the
        // signal cables across the junction. Leave their collision live.
        Start=V(GiantStrikes?1.5*CityBlockCm:GiantStart?CityBlockCm:0.,0.,S.Player.FreeRadius()+23.);
        S.View.Pitch=-12.f;
        // Start after the storm. The wet road dries through the same
        // evaporation and grip model used when the rain stops in play.
        S.Hour=S.Tune.TitanHour;
        S.Rainfall=0;
    }
    // Residue lives beside the street. Its test route picks its own start.
    S.Filth=MakeShared<FResidue>(S);
    if(S.Filth->RouteStart(Start)) {
        S.Hour=14.6f;S.Rainfall=0;S.Wet=0;S.Player.Mass=100;
        FParse::Value(FCommandLine::Get(),TEXT("ResidueMass="),S.Player.Mass);
    }
    // Test-only: review the membrane on another form.
    int WingForm=2;
    if(S.WingsRun) FParse::Value(FCommandLine::Get(),TEXT("StreetWingForm="),WingForm);
    // Test-only membrane pass test: three glides at a set mass in clear
    // air, with the sun held behind the membrane as seen by the camera.
    S.WingTrial=S.WingsRun&&FParse::Param(FCommandLine::Get(),TEXT("StreetWingTrial"));
    if(S.WingTrial) {
        S.Hour=13.f;S.Rainfall=0;S.Wet=0;
        FParse::Value(FCommandLine::Get(),TEXT("StreetWingMass="),S.Player.Mass);
    }
    if(S.CrowdRun&&S.PlaySlot!=7) {S.Player.Mass=CrowdMass;S.Hour=14.6f;S.Rainfall=0;}
    // Street animals. Their test take stages the opening itself.
    S.Fauna=MakeShared<FFauna>(S);
    S.Fauna->RouteStart(Start);
    S.Spawn(S.Player,Start,S.PlaySlot==5?FMath::Clamp(WingForm,0,2):0);
    if(RoofGlides) S.Player.Facing=Dir(S.View.Vector());
    const bool Exposed=S.FinalRun||S.RaidRun;
    S.Rival.Mass=Exposed?15.f:120.f;
    // Use the hunt's far end of the block for the traversal lap so
    // the test crosses the market instead of starting a duel there.
    const bool FarStart=Opening||(S.ControlRun&&(FParse::Param(FCommandLine::Get(),TEXT("StreetCircuit"))||
        FParse::Param(FCommandLine::Get(),TEXT("StreetGait"))));
    S.Spawn(S.Rival,FarStart?V(3790,-221,113):Exposed?V(-393,0,51):Barricade?V(2050,0,105):StreetFight?Start+V(0,DuelTest?-1090:464,10):(S.FloodRun||S.WreckRun||S.RemainsRun||GiantStart||S.CrowdRun)?V(-3560,117,105):V(767,154,100),3);
    if(S.CrowdRun) S.Rival.Stun=1.e4f;
    if(S.RemainsRun) {S.Rival.Stun=1.e4f;S.Hour=15.2f;S.Rainfall=0;}
    if(S.SurgeRun||S.PlaySlot==2) {S.View.Yaw=180;S.Player.Facing=-V::ForwardVector;}
    if(S.FloodRun) {S.SideView=true;S.View.Yaw=142;S.Player.Facing=Dir(S.View.Vector());}
    if(S.Breach||S.PlaySlot==6||Barricade) {S.View.Yaw=90; S.Player.Facing=V::RightVector; S.SideView=S.Breach&&!FreeCamera;}
    S.Rival.Facing=-V::ForwardVector;
    S.People(0);
    S.FinishCrowd();
    S.Invasion.Seed();
    if(S.Demolition||S.PlaySlot==3||S.PlaySlot==6) S.Hour=14.85f;
    if(S.PlaySlot==6) S.View.Pitch=29.f;
    if(FreeCamera) {
        check(S.Orbit());
        UE_LOG(LogTemp,Display,TEXT("%s replay uses mouse orbit"),S.Demolition?TEXT("Collapse"):S.CounterRun?TEXT("Counter"):TEXT("Carry"));
    }
    if(S.WreckRun) {S.Hour=17.55f;S.SideView=true;S.View.Yaw=180;S.Player.Facing=-V::ForwardVector;}
    if(StreetFight) {
        S.Hour=15.64f;S.Locked=true;S.View.Yaw=DuelTest?-90.:90.;
        S.Player.Facing=DuelTest?-V::RightVector:V::RightVector;
        S.Rival.Facing=-S.Player.Facing;
    }
    if(S.SidewalkRun) {
        S.View=Rot(-11,193,0);
        S.Player.Facing=Dir(S.View.Vector());
        S.Hour=14.85f;
    }
    if(Barricade) S.Hour=16.09f;
    if(S.PlaySlot==5) {
        S.Invasion.Population[FInvasion::Player].Traits=FInvasion::Intake|FInvasion::Guard|FInvasion::Spring|
            FInvasion::Decoy|FInvasion::Bloom|FInvasion::Flight;
        S.Hour=17.09f;
    }
    S.Load();
    S.NewGame=false;
    S.Fauna->Populate();
    if(S.FinalRun) {
        // Stage the last two survivors. The player still has to take the exposed core.
        for(int i=2;i<S.Invasion.Population.Num();i++) S.Invasion.Consume(0,i);
        S.Invasion.Active=FInvasion::Witness;
    }
    if(S.RaidRun) S.Hour=16.f;
    if(S.FormsRun) {
        S.View.Yaw=180; S.SideView=true;
        S.Hour=16.48f;S.Player.Facing=-V::ForwardVector;
    }
    if(Exposed) {
        S.Rival.Stun=.73f;
        S.Locked=true;
    }
    S.FormBody(S.Player);
    S.IdentifyRival();
    S.Lighting();
    // At city scale the back hides the far shoulder. Start above it,
    // leaving the mouse, the centre ray and the swept eye on one axis.
    if(S.Orbit()&&!S.Targeting())
        S.View.Pitch=StreetLens::OpeningPitch(S.View.Pitch,S.Player.OpenRadius());
    S.Camera=S.Player.Pos()+Rot(0,S.View.Yaw,0).RotateVector(V(-517,74,175));
    S.Lens=S.View;
    if(S.Defeat) S.Announce(TEXT("DEVOURED     /     R   REMATCH"));
    else if(S.PlaySlot==2) S.Announce(TEXT("DRYDOCK     /     HOLD J AND RELEASE AT THE TANK"));
    else if(S.PlaySlot==3) S.Announce(TEXT("MARKET     /     CHARGE J    BREAK THE TWO EXPOSED STEEL CORES"));
    else if(S.PlaySlot==7) S.Announce(TEXT("COLOSSUS     /     MOVE INTO THE MARKET FACADE"));
    else if(S.PlaySlot==6) S.Announce(TEXT("BRICKWORK     /     HOLD J    JUMP    RELEASE AT THE TOP"));
    else if(S.PlaySlot==5) S.Announce(TEXT("ROOFTOPS     /     HOLD SPACE TO FLY      V   SHED DECOY      B   BLOOM"));
    else if(S.PlaySlot==4) S.Announce(TEXT("BARRICADE     /     J   BREAK WALL      HOLD F   LIFT      TAB   AIM"));
    else S.Announce(TEXT("BELL STREET     /     J   STRIKE      K   PARRY      E   FEED"));
    // Collection can finish before the driver compiles the last pass.
#if WITH_EDITOR
    // A freshly changed pane may still be compiling after the city loads.
    // The editor disables PSO precaching. Finish just this shader map
    // before the first strike can switch the facade to loose glass.
    if(FApp::CanEverRender()) {
        const bool PendingGlass=!SplitPane->IsComplete();
        const double GlassStart=FPlatformTime::Seconds();
        if(PendingGlass) SplitPane->EnsureIsComplete();
        UE_LOG(LogTemp,Display,TEXT("Fracture shaders pending %d ready %d wait %.2f ms"),
            int(PendingGlass),int(SplitPane->IsComplete()),(FPlatformTime::Seconds()-GlassStart)*1000.);
    }
#endif
    // Wait only on these requests, never on the entire city's PSO pool.
    if(!SurfacePasses.IsEmpty()) {
        const double StartWait=FPlatformTime::Seconds();
        FTaskGraphInterface::Get().WaitUntilTasksComplete(SurfacePasses,ENamedThreads::GameThread);
        UE_LOG(LogTemp,Display,TEXT("Film and fracture prewarm %d requests, %.2f ms wait before play"),
            SurfacePasses.Num(),(FPlatformTime::Seconds()-StartWait)*1000.);
    }
    UE_LOG(LogTemp,Display,TEXT("Street ready. %d sites, %d bodies, %d people."),S.Sites.Num(),S.Parts.Num(),S.Crowd.Num());
}
void AStreetPawn::EndPlay(const EEndPlayReason::Type Reason)
{
    FCoreDelegates::ApplicationWillDeactivateDelegate.RemoveAll(this);
    FCoreDelegates::OnEndFrame.RemoveAll(this);
    UGameViewportClient::OnViewportRendered().RemoveAll(this);
    if(Street&&Street->Dirty&&!Street->Switching) Street->Save();
    if(Street) {
        Street->StopContacts();
    }
    Street.Reset();Super::EndPlay(Reason);
}
void AStreetPawn::Tick(float Dt)
{
    Super::Tick(Dt);
    if(auto* PC=Cast<APlayerController>(GetController()); PC&&Street) {
        if(Street->ControlRun) Street->ReplayControls(PC,Dt);
        if(Street->MenuTest) Street->VerifyMenu(PC);
        if(!Street->Menu&&!Street->Switching) Street->Step(PC,FMath::Min(.064f,Dt));
        if(Street&&Street->LaunchedDebris.IsValid()) Street->SampleThrow();
    }
}
void FStreet::Announce(const FString& Text)
{
    Notice=Text;NoticeTime=4.5;
}
void FStreet::FBreakageCost::Report() const
{
    if(!Frames) return;
    double Rate=1000./Frames;
    UE_LOG(LogTemp,Display,TEXT("Breakdown solver interval %.2f ms (includes contact collection), movement %.2f, population %.2f, posing %.2f, camera %.2f, weather %.2f. Contact subset stock %.2f, mesh generation %.2f."),
        Solve*Rate,Move*Rate,Crowd*Rate,Skinning*Rate,Camera*Rate,Weather*Rate,Stock*Rate,RenderMesh*Rate);
    UE_LOG(LogTemp,Display,TEXT("Chips, crowd, water surface and rain during simulation %.2f ms within solver interval"),Overlap*Rate);
    UE_LOG(LogTemp,Display,TEXT("Street phases decisions %.2f ms, wildlife and cycle %.2f ms. Pose subsets joints %.2f ms, skin %.2f ms, striking muscle %.2f ms."),
        Decisions*Rate,Ambient*Rate,PoseBones*Rate,Surface*Rate,Arm*Rate);
    UE_LOG(LogTemp,Display,TEXT("Wall mesh subsets geometry %.2f ms, sections %.2f ms, cooking and registration %.2f ms."),
        WallPoints*Rate,WallSections*Rate,(RenderMesh-WallPoints-WallSections)*Rate);
    UE_LOG(LogTemp,Display,TEXT("Convex hulls %.2f ms, rigid body registration %.2f ms."),
        WallConvex*Rate,(RenderMesh-WallPoints-WallSections-WallConvex)*Rate);
    UE_LOG(LogTemp,Display,TEXT("Skin subsets slide %.3f ms, fold %.3f ms, steel %.3f ms, other %.3f ms"),
        HideSlide*Rate,FoldContact*Rate,SteelFold*Rate,(Surface-HideSlide-FoldContact-SteelFold)*Rate);
    UE_LOG(LogTemp,Display,TEXT("Chaos raw contact collection %.2f ms per frame"),Collection*Rate);
    UE_LOG(LogTemp,Display,TEXT("Chaos notifications per frame %.0f total, %.0f on rubble, %.0f on rubble below impact threshold."),
        double(Notifications)/Frames,double(LooseCalls)/Frames,double(SmallCalls)/Frames);
    UE_LOG(LogTemp,Display,TEXT("Collapse breakdown %d frames. Mean tick %.2f ms including water %.2f, fracture %.2f and other contact processing %.2f. Fragments during solve %.2f ms. %.0f contacts, %.0f active chips. %lld span breaks."),
        Frames,Tick*Rate,Fluid*Rate,Fracture*Rate,(Contact-Fracture)*Rate,Fragments*Rate,
        double(Hits)/Frames,double(Chips)/Frames,Spans);
}

FString FStreet::ReviewFolder() const
{
    return FPaths::ProjectSavedDir()/(FaunaRun?TEXT("Fauna"):CrowdRun?TEXT("Crowd"):ControlRun?TEXT("Controls"):TitanRun?TEXT("Titan"):WreckRun?TEXT("Wreck"):CounterRun?TEXT("Counter"):SidewalkRun?TEXT("Sidewalk"):MasonryRun?TEXT("Masonry"):GlideDeck.IsSet()?TEXT("Glides"):WingsRun?TEXT("Wings"):FormsRun?TEXT("Forms"):SurgeRun?TEXT("Surge"):ArrivalRun?TEXT("Arrival"):FinalRun?TEXT("Finale"):RaidRun?TEXT("Raid"):FloodRun?TEXT("Flood"):Demolition?TEXT("Collapse"):Breach?TEXT("Breach"):CoverRun?TEXT("Cover"):Review?TEXT("Film"):TEXT("Preview"));
}

// A collision can be delivered at either side of the physics step.
// Apply the rate on that same frame. Delaying by one whole game tick
// lets the chest rebound off a bumper before the slowdown even starts.
void FStreet::ImpactPause(float Seconds,float Rate)
{
    if(Tune.HitStop<=0.f) return;
    const float Previous=UGameplayStatics::GetGlobalTimeDilation(World);
    const float Left=HitPause/FMath::Max(.001f,Previous);
    UGameplayStatics::SetGlobalTimeDilation(World,HitPause>0.f?FMath::Min(Rate,Previous):Rate);
    HitPause=FMath::Max(Left,Seconds*Tune.HitStop)*UGameplayStatics::GetGlobalTimeDilation(World);
}

static double ChaseRange(const FStreet& S,double Radius,double Adult)
{
    const double Chase=FMath::Lerp(double(S.Tune.HatchBoom),536.,Adult);
    const double Lead=FMath::Min(173.,S.Player.Body->GetPhysicsLinearVelocity().Size2D()*.15);
    const double Range=FMath::Max(Chase,S.Tune.GiantBoom*Radius)+Lead*(.32+.68*Adult);
    if(!S.Orbit()||!S.Targeting()||S.Held||S.FightShoulder==0.f||(!S.WatchingScout()&&!S.Rival.Body)) return Range;
    // At arm's length the ordinary chase lead pulls the camera away
    // just as a lunge begins. Leave room for both bodies in profile.
    const double Gap=V::Distance(S.Player.Pos(),S.TrackedPosition());
    const double Close=FMath::Max(4.65*Radius,.86*Gap+2.42*Radius);
    return FMath::Lerp(Range,FMath::Min(Close,Range),double(FMath::Abs(S.FightShoulder)));
}

// The first transition after an input edge tells whether a key was
// held at that point. With no later transition use the final state.
static bool DownAfter(const UPlayerInput& Keys,FKey Key,uint32 Edge)
{
    const auto* State=Keys.GetKeyState(Key);
    if(!State) return false;
    auto Next=[&](EInputEvent Action) {
        for(uint32 When:State->EventCounts[Action]) if(When>Edge) return When;
        return uint32(MAX_uint32);
    };
    const uint32 Press=Next(IE_Pressed),Release=Next(IE_Released);
    return Press==Release?bool(State->bDown):Release<Press;
}

// Releasing one binding while the other stays down is still one hold.
static bool HoldEnded(const UPlayerInput& Keys,FKey A,FKey B)
{
    auto Opened=[&](FKey Key,FKey Other) {
        if(const auto* State=Keys.GetKeyState(Key))
            for(uint32 When:State->EventCounts[IE_Released])
                if(!DownAfter(Keys,Other,When)) return true;
        return false;
    };
    return Opened(A,B)||Opened(B,A);
}

void FStreet::ReadCombat(FInputFrame& I,const UPlayerInput& Keys,float Dt)
{
    // Both edges of a quick jab can arrive in one input frame. UE
    // reports the key up in that case, but still records its press.
    const bool FreshStrike=Keys.WasJustPressed(EKeys::J)||Keys.WasJustPressed(EKeys::LeftMouseButton);
    // A tap on the last tick of a throw still belongs to the occupied hand.
    I.Strike=!Held&&(FreshStrike||Keys.IsPressed(EKeys::J)||Keys.IsPressed(EKeys::LeftMouseButton));
    // Sample the modifier at the press, even if both keys came up this tick.
    I.Pierce=Keys.IsPressed(EKeys::H);
    if(FreshStrike&&I.Strike) {
        uint32 Edge=MAX_uint32;
        for(const auto& Button:{EKeys::J,EKeys::LeftMouseButton})
            if(const auto* Key=Keys.GetKeyState(Button);Key&&!Key->EventCounts[IE_Pressed].IsEmpty())
                Edge=FMath::Min(Edge,Key->EventCounts[IE_Pressed][0]);
        I.Pierce=DownAfter(Keys,EKeys::H,Edge);
    }
    I.Parry=Keys.WasJustPressed(EKeys::K)||Keys.WasJustPressed(EKeys::RightMouseButton);
    I.Brace=Keys.IsPressed(EKeys::K)||Keys.IsPressed(EKeys::RightMouseButton);
    // Honor the release of an existing windup or caught wrist even
    // when the next press is already in this batch. A one-tick jab
    // can also have ended with both buttons up in the previous batch.
    if(Player.Charge>0.f&&FreshStrike&&
       ((!DownAfter(Keys,EKeys::J,0)&&!DownAfter(Keys,EKeys::LeftMouseButton,0))||
        HoldEnded(Keys,EKeys::J,EKeys::LeftMouseButton))) I.Strike=false;
    if(Counter.Turning()&&I.Brace&&HoldEnded(Keys,EKeys::K,EKeys::RightMouseButton)) I.Brace=false;

    // Move spends Dt before it tests readiness. Keep one fresh press
    // during the last part of recovery from a connected hit. A
    // sustained guard and a drop always use the physical buttons.
    if(!Player.Connected||Player.Swing>0.f||Player.Stun>0.f||Player.Parry>0.f||Player.Charge>0.f||
       Player.Cool<=0.f||Tune.HitQueue<=0.f||Player.Cool-Dt>Tune.HitQueue||Player.Mass<=0.f||
       Held||WasLift||I.Lift||Counter.Turning()||Player.Flexor.Palm>0.||Defeat||Stage>=Leaving) {
        RecoilPress=ERecoilPress::None;
        return;
    }
    if(I.Parry) RecoilPress=ERecoilPress::Parry;
    else if(FreshStrike) RecoilPress=Player.Energy<10.f?ERecoilPress::None:
        I.Pierce?ERecoilPress::Pierce:ERecoilPress::Strike;
    if(Player.Cool<=Dt) {
        if((RecoilPress==ERecoilPress::Strike||RecoilPress==ERecoilPress::Pierce)&&Player.Energy>=10.f) {
            I.Strike=true;
            I.Pierce=RecoilPress==ERecoilPress::Pierce;
        }
        I.Parry|=RecoilPress==ERecoilPress::Parry;
        RecoilPress=ERecoilPress::None;
    }
}

void FInputFrame::ReadStep(const UPlayerInput& Keys,V Forward)
{
    auto Axis=[&](auto Down) {
        return (Forward*(Down(EKeys::W)-Down(EKeys::S))+(Up^Forward)*(Down(EKeys::D)-Down(EKeys::A))).GetSafeNormal();
    };
    Move=Axis([&](FKey Key){ return Keys.IsPressed(Key); });
    // A quick release and fresh press leave F down across both ticks.
    const auto* GripKey=Keys.GetKeyState(EKeys::F);
    LiftAgain=GripKey&&!GripKey->EventCounts[IE_Released].IsEmpty()&&!GripKey->EventCounts[IE_Pressed].IsEmpty()&&
        GripKey->EventCounts[IE_Released].Last()<GripKey->EventCounts[IE_Pressed].Last();
    Dodge=Keys.WasJustPressed(EKeys::LeftShift);
    Roll=Keys.IsPressed(EKeys::LeftShift);
    StepDirection.Reset();
    if(!Dodge) return;
    // Keep ordinary steering on the current keys, the step on the
    // direction held when Shift went down.
    const uint32 Edge=Keys.GetKeyState(EKeys::LeftShift)->EventCounts[IE_Pressed][0];
    StepDirection=Axis([&](FKey Key){ return DownAfter(Keys,Key,Edge); });
}

double FStreet::RunHeading(double From,double To,double Dt)
{
    const double Rate=Player.RunningTurn(Tune.BodyTurn);
    // Keep adult steering direct. Above that size the planted feet
    // must accelerate the extra reach of the shoulders. The lever
    // grows with radius and the moment grows with radius squared.
    // Automatic tracking must accelerate the planted body from its
    // current heading. Direct movement keeps its normal response.
    const double Reach=Player.FreeRadius()-(Targeting()?0.:88.);
    if(Reach<=0.) {
        StrideYawRate=0.;
        return FMath::FixedTurn(From,To,Dt*Rate);
    }
    const double Delta=FMath::FindDeltaAngleDegrees(From,To);
    const double Sign=FMath::Sign(Delta);
    const double Distance=FMath::Abs(Delta);
    const double Drive=Targeting()?TurnDrive():Tune.Gravity;
    const double Accel=FMath::RadiansToDegrees(Drive/(.16*Reach*Tune.SpinInertia));
    // Integrate the accelerating, cruising and braking arcs separately.
    // The signed initial speed includes any travel away from a new goal.
    const double Start=FMath::Clamp(Sign*StrideYawRate,-Rate,Rate);
    const double Peak=FMath::Min(Rate,FMath::Sqrt(Accel*Distance+.5*Start*Start));
    const double Rise=FMath::Clamp((Peak-Start)/Accel,0.,Dt);
    const double Top=Start+Accel*Rise;
    const double Run=FMath::Clamp((Distance-(Peak*Peak-.5*Start*Start)/Accel)/FMath::Max(Peak,1.e-6),0.,Dt-Rise);
    const double Fall=FMath::Clamp(Dt-Rise-Run,0.,FMath::Max(0.,Top)/Accel);
    const double Finish=Top-Accel*Fall;
    const double Arc=.5*(Start+Top)*Rise+Top*Run+.5*(Top+Finish)*Fall;
    StrideYawRate=Arc>=Distance-1.e-6?0.:Sign*Finish;
    return From+Sign*FMath::Min(Arc,Distance);
}

void FStreet::FaceMovement(const FInputFrame& I,V Forward,V ToOpponent,float Dt)
{
    if(!Orbit()||Counter.Turning()||Player.Stun) StrideYawRate=0.;
    if(!Orbit()) Player.Facing=Forward;
    else if(!Counter.Turning()&&!Player.Stun) {
        // The pad stays up through a tap's parry window. A sidestep
        // should carry it across the blow without turning it away.
        // Move keeps the final fraction in ClosingParry. The incoming
        // sweep needs the guard's bearing until that fraction expires.
        const bool Aim=I.Strike||I.Brace||I.Parry||Player.Parry>0.f||I.Sling||I.Lift||Held||Player.Charge>0.;
        const V Direction=Targeting()?Dir(ToOpponent):Aim?Forward:I.Move;
        if(Aim||Direction.IsNearlyZero()||Player.Swing>0.) StrideYawRate=0.;
        if(!Direction.IsNearlyZero()&&Player.Swing<=0.) {
            const double From=Player.Facing.Rotation().Yaw,To=Direction.Rotation().Yaw;
            const double Yaw=Aim?FMath::FixedTurn(From,To,Dt*Tune.BodyTurn):RunHeading(From,To,Dt);
            Player.Facing=Rot(0,Yaw,0).Vector();
        }
    }
}

static void SampleFrame(FStreet& Street,double Now)
{
    Street.Timings.Add((Now-Street.LastFrameTime)*1000);
    const double ToMs=1000*FPlatformTime::GetSecondsPerCycle();
    Street.Costs.Emplace(GGameThreadTime*ToMs,GRenderThreadTime*ToMs,RHIGetGPUFrameCycles()*ToMs);
}

static void ReportFrames(const FStreet& Street,const TCHAR* Name,int First,int Count)
{
    const auto& Costs=Street.Costs;
    const auto& Timings=Street.Timings;
    const int Frame=Street.Frame;
    double Total=0;
    int Slowest=First;
    V Mean=V::ZeroVector;
    TArray<double> Values;
    for(int i=First;i<First+Count;i++) {
        Total+=Timings[i];
        if(Timings[i]>Timings[Slowest]) Slowest=i;
        Mean+=Costs[i];
        Values.Add(Timings[i]);
    }
    Values.Sort();
    Mean/=Count;
    UE_LOG(LogTemp,Display,TEXT("Street %s %d frames %.2f fps, median %.2f ms, p95 %.2f ms, p99 %.2f ms, worst %.2f ms. Mean game %.2f render %.2f GPU %.2f ms"),
        Name,Count,Count*1000./Total,Values[Count/2],Values[FMath::CeilToInt(Count*.95)-1],
        Values[FMath::CeilToInt(Count*.99)-1],Values.Last(),Mean.X,Mean.Y,Mean.Z);
    const V Slow=Costs[Slowest];
    UE_LOG(LogTemp,Display,TEXT("Slowest %s interval ended at frame %d. Wall %.2f game %.2f render %.2f GPU %.2f ms"),
        Name,Frame-Timings.Num()+Slowest+1,Timings[Slowest],Slow.X,Slow.Y,Slow.Z);
}

// A screenshot waits for the entire GPU and compresses a PNG inside
// the game tick. Copy the completed HUD and scene before presentation,
// read back a few frames later, and compress only once the take ends.
struct FStreetTake
{
    static constexpr int Depth=4;
    TUniquePtr<FRHIGPUTextureReadback> Ring[Depth];
    TArray<TArray<FColor>> Pictures;
    FIntPoint Size{};
    EPixelFormat Format=PF_Unknown;
    int Written=0;

    void Read(int Index)
    {
        auto& Slot=Ring[Index%Depth];
        int Pitch=0,Height=0;
        const auto* Data=static_cast<const FColor*>(Slot->Lock(Pitch,&Height));
        checkf(Data&&Height>=Size.Y&&Pitch>=Size.X,TEXT("Incomplete street frame %d"),Index+1);
        auto& Pixels=Pictures[Index];
        Pixels.SetNumUninitialized(Size.X*Size.Y);
        for(int Y=0;Y<Size.Y;++Y)
            FMemory::Memcpy(Pixels.GetData()+Y*Size.X,Data+Y*Pitch,Size.X*sizeof(FColor));
        Slot->Unlock();
    }

    void Copy(FRHICommandListImmediate& Cmd,FRHITexture* Target,int Index)
    {
        if(!Written) Format=Target->GetFormat();
        checkf(Index==Written&&Target->GetFormat()==Format&&Target->GetSizeXY()==Size&&
            (Format==PF_B8G8R8A8||Format==PF_A2B10G10R10||Format==PF_R8G8B8A8),
            TEXT("Unexpected street viewport frame %d, format %d"),Index+1,int(Target->GetFormat()));
        auto& Slot=Ring[Index%Depth];
        if(Slot) Read(Index-Depth);
        else Slot=MakeUnique<FRHIGPUTextureReadback>(TEXT("StreetTake"));
        Cmd.Transition(FRHITransitionInfo(Target,ERHIAccess::Unknown,ERHIAccess::CopySrc));
        Slot->EnqueueCopy(Cmd,Target);
        Cmd.Transition(FRHITransitionInfo(Target,ERHIAccess::CopySrc,ERHIAccess::RTV));
        ++Written;
    }

    void Save(const FString& Folder)
    {
        ENQUEUE_RENDER_COMMAND(DrainStreetTake)([this](FRHICommandListImmediate&) {
            checkf(Written==Pictures.Num(),TEXT("Incomplete recording %d/%d"),Written,Pictures.Num());
            for(int i=FMath::Max(0,Written-Depth);i<Written;i++) Read(i);
        });
        FlushRenderingCommands();
        ParallelFor(Pictures.Num(),[&](int i) {
            auto& Pixels=Pictures[i];
            for(auto& Pixel:Pixels) {
                if(Format==PF_A2B10G10R10) {
                    const uint32 C=Pixel.ToPackedARGB();
                    Pixel=FColor::MakeRequantizeFrom1010102(C&1023,(C>>10)&1023,(C>>20)&1023,3);
                } else {
                    if(Format==PF_R8G8B8A8) Swap(Pixel.R,Pixel.B);
                    Pixel.A=255;
                }
            }
            TArray64<uint8> Encoded;
            FImageUtils::PNGCompressImageArray(Size.X,Size.Y,Pixels,Encoded);
            const FString Path=Folder/FString::Printf(TEXT("%04d.png"),i+1);
            if(Encoded.IsEmpty()||!FFileHelper::SaveArrayToFile(Encoded,*Path))
                UE_LOG(LogTemp,Error,TEXT("Could not write street frame %s"),*Path);
            Pixels.Empty();
        });
    }
};

static void BeginTake(AStreetPawn* Owner,bool Buffered)
{
    TSharedPtr<FStreetTake> Take;
    if(Buffered) {
        FViewport* Window=Owner->GetWorld()->GetGameViewport()->Viewport;
        IFileManager::Get().MakeDirectory(*Owner->Street->ReviewFolder(),true);
        Take=MakeShared<FStreetTake>();
        Take->Size=Window->GetSizeXY();
        Take->Pictures.SetNum(Owner->Street->ReviewEnd()-49);
        UGameViewportClient::OnViewportRendered().AddWeakLambda(Owner,[Take,Window,Owner](FViewport* Viewport) {
            if(Viewport!=Window||!Owner->Street) return;
            const int Index=Owner->Street->Frame-49;
            ENQUEUE_RENDER_COMMAND(CopyStreetTake)([Take,Viewport,Index](FRHICommandListImmediate& Cmd) {
                Take->Copy(Cmd,Viewport->GetRenderTargetTexture(),Index);
            });
        });
        Owner->Street->LastFrameTime=FPlatformTime::Seconds();
    }
    // Complete the last physics, pose, capture and audio update before
    // quitting. Another tick would move scenery against a stale pose.
    FCoreDelegates::OnEndFrame.AddWeakLambda(Owner,[Take,Owner]() {
        if(!Owner->Street||Owner->Street->Frame>=Owner->Street->ReviewEnd()) return;
        auto& Street=*Owner->Street;
        if(Take) {
            const double Now=FPlatformTime::Seconds();
            SampleFrame(Street,Now);
            Street.LastFrameTime=Now;
        }
        if(Street.Frame+1!=Street.ReviewEnd()) return;
        ++Street.Frame;
        if(FApp::CanEverRender()) Street.RecordMix();
        if(Take) {
            UGameViewportClient::OnViewportRendered().RemoveAll(Owner);
            // The added aftermath must not hide the cost of the run.
            const int Active=34*Street.ReviewRate();
            if(Street.TitanRun&&Street.Timings.Num()>Active)
                ReportFrames(Street,TEXT("rampage"),0,Active);
            ReportFrames(Street,TEXT("recording"),0,Street.Timings.Num());
            Take->Save(Street.ReviewFolder());
        }
        UKismetSystemLibrary::QuitGame(Owner->GetWorld(),Cast<APlayerController>(Owner->GetController()),
            EQuitPreference::Quit,false);
    });
}

void FStreet::Step(APlayerController* PC,float Dt)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_Step);
    if(Frame<=1&&(FParse::Param(FCommandLine::Get(),TEXT("StreetWrite"))||FParse::Param(FCommandLine::Get(),TEXT("StreetRead")))) {
        Verify(FParse::Param(FCommandLine::Get(),TEXT("StreetWrite")));
        ReadOnly=true;
        if(++Frame==2) FPlatformMisc::RequestExit(false);
        return;
    }
    const double TickStart=FPlatformTime::Seconds();
    Frame++;
    // Combine the profile flag with a recorded route to sample the same
    // input and physics ticks without PNG readback or recording audio.
    const bool RouteProfile=ProfileRun&&(SurgeRun||TitanRun);
    const bool Film=Recording()&&!RouteProfile&&FApp::CanEverRender();
    // Editor screenshot traces are part of the editor verification.
    const bool Buffered=Film&&!GIsEditor&&FApp::IsUnattended()&&
        FParse::Param(FCommandLine::Get(),TEXT("RenderOffscreen"));
    if(Recording()&&!RouteProfile&&Frame==49) BeginTake(Pawn,Buffered);
    if(Film&&Frame>=49) RecordMix();
    Ambience(Dt);
    if(Stress&&Frame==1) {
        const auto* Options=GetDefault<UPhysicsSettings>();
        const int Steps=Options->bSubstepping&&Options->MaxSubstepDeltaTime>0.f?
            FMath::Min(Options->MaxSubsteps,FMath::CeilToInt32(double(Dt)/Options->MaxSubstepDeltaTime)):1;
        UE_LOG(LogTemp,Display,TEXT("Physics step %.11f seconds, max %d substeps, %.11f s tick requests %d"),
            Options->MaxSubstepDeltaTime,Options->MaxSubsteps,Dt,Steps);
    }
    if(Stress&&Frame==228) {
        TRACE_BEGIN_REGION(TEXT("MarketFailure"));
        Cost={};
        FailureSamples.Reset(132);
    } else if(Stress&&Frame>228&&Frame<=360) {
        // Capture the same completed interval as Timings, with no
        // new physics queries or log formatting in the measured loop.
        FailureSamples.Add(Cost);
    }
    if(Stress&&Frame==360) {TRACE_END_REGION(TEXT("MarketFailure"));}
    if(ProfileRun) {
        double Now=FPlatformTime::Seconds();
        if(Frame>(RouteProfile?49:120)) SampleFrame(*this,Now);
        LastFrameTime=Now;
        if(Timings.Num()==(RouteProfile?ReviewEnd()-49:Stress?240:360)) {
            auto Report=[&](const TCHAR* Name,int First,int Count){ReportFrames(*this,Name,First,Count);};
            if(RouteProfile&&TitanRun) Report(TEXT("titan"),0,Timings.Num());
            else if(RouteProfile) {
                Report(TEXT("waterworks"),0,Timings.Num());
                Report(TEXT("surge"),30,Timings.Num()-30);
                Report(TEXT("breach"),30,48);
            } else Report(Stress?TEXT("stress"):TEXT("profile"),0,Timings.Num());
            if(Stress) {
                Report(TEXT("failure"),108,132);Cost.Report();
                check(FailureSamples.Num()==132);
                const FBreakageCost Empty{};
                for(int k=0;k<FailureSamples.Num();++k) {
                    const auto& A=k?FailureSamples[k-1]:Empty;
                    const auto& B=FailureSamples[k];
                    UE_LOG(LogTemp,Display,TEXT("Market sample end=%d proxies=%lld points=%lld calls=%lld hits=%lld spans=%lld chips=%lld wall=%.4f solve=%.4f collect=%.4f overlap=%.4f debris=%.4f contact=%.4f mesh=%.4f skin=%.4f"),
                        Frame-FailureSamples.Num()+k+1,B.TouchingProxies-A.TouchingProxies,B.RawPoints-A.RawPoints,
                        B.Notifications-A.Notifications,B.Hits-A.Hits,B.Spans-A.Spans,B.Chips-A.Chips,
                        Timings[108+k],(B.Solve-A.Solve)*1000.,(B.Collection-A.Collection)*1000.,
                        (B.Overlap-A.Overlap)*1000.,(B.Fragments-A.Fragments)*1000.,(B.Contact-A.Contact)*1000.,
                        (B.RenderMesh-A.RenderMesh)*1000.,(B.Surface-A.Surface)*1000.);
                    // Correlate spikes with the same completed interval.
                    // Subsets such as mesh and fracture can overlap.
                    UE_LOG(LogTemp,Display,TEXT("Market phases end=%d water=%.4f stock=%.4f break=%.4f convex=%.4f section=%.4f registration=%.4f slide=%.4f fold=%.4f wire=%.4f joints=%.4f arm=%.4f pose=%.4f proxy=%.4f"),
                        Frame-FailureSamples.Num()+k+1,(B.Fluid-A.Fluid)*1000.,(B.Stock-A.Stock)*1000.,
                        (B.Fracture-A.Fracture)*1000.,(B.WallConvex-A.WallConvex)*1000.,(B.WallSections-A.WallSections)*1000.,
                        ((B.RenderMesh-A.RenderMesh)-(B.WallPoints-A.WallPoints)-(B.WallSections-A.WallSections)-
                            (B.WallConvex-A.WallConvex))*1000.,
                        (B.HideSlide-A.HideSlide)*1000.,(B.FoldContact-A.FoldContact)*1000.,
                        (B.SteelFold-A.SteelFold)*1000.,(B.PoseBones-A.PoseBones)*1000.,
                        (B.Arm-A.Arm)*1000.,(B.Skinning-A.Skinning)*1000.,(B.ProxyClose-A.ProxyClose)*1000.);
                }
                struct FSolverShare {
                    int Count=0,Awake=0,Slow=0,Light=0;
                    double Kilograms=0;
                };
                TMap<FString,FSolverShare> ByMaterial;
                for(const auto& [Body,Part]:Parts) {
                    if(!Body->IsSimulatingPhysics()) continue;
                    auto& Group=ByMaterial.FindOrAdd(Part.Finish);
                    Group.Count++;
                    Group.Kilograms+=Body->GetMass();
                    Group.Light+=Body->GetMass()<12.f;
                    if(!Body->IsAnyRigidBodyAwake()) continue;
                    Group.Awake++;
                    Group.Slow+=Body->GetPhysicsLinearVelocity().SizeSquared()<100.&&
                        Body->GetPhysicsAngularVelocityInRadians().SizeSquared()<.04;
                }
                for(const auto& [Id,Group]:ByMaterial)
                    UE_LOG(LogTemp,Display,TEXT("Stress bodies %s %d total, %d active, %d nearly still, %d under 12 kg, %.1f tonnes"),
                        *Id,Group.Count,Group.Awake,Group.Slow,Group.Light,Group.Kilograms*.001);
            }
            UKismetSystemLibrary::QuitGame(World,PC,EQuitPreference::Quit,false);
            if(RouteProfile) return;
        }
    }
    // Physics is live during warm-up. Leave the engine idle while the
    // wheels support the car, so the floorpan never drops onto the road.
    if((ProfileRun&&!RouteProfile&&Frame<=120)||((Recording()||Demo)&&Frame<=48)) {
        for(auto* Hull:Vehicles) Ride(Hull,Coachwork.FindChecked(Hull),0.,Dt);
        PresentationDt=Dt;Weather(Dt);
        return;
    }
    Time+=Dt;
    if(HitPause>0) {
        HitPause=FMath::Max(0.f,HitPause-Dt);
        if(HitPause<=0.f) {
            UGameplayStatics::SetGlobalTimeDilation(World,1.f);
            if(FailureBeat>0.f) {ImpactPause(FailureBeat,.6f);FailureBeat=0.f;}
        }
    }
    if(Frame%12==1) OpenNearbyShops();
    const double FluidStart=FPlatformTime::Seconds();
    Player.WaterImpulse=Rival.WaterImpulse=V::ZeroVector;
    for(auto& Flood:Bursts) Flood.Update(*this,Dt);
    const double FluidEnd=FPlatformTime::Seconds();
    if(Stress) Cost.Fluid+=FluidEnd-FluidStart;
    if((SurgeRun||FloodRun)&&!Bursts.IsEmpty())
        UE_LOG(LogTemp,Display,TEXT("Water step %d ms %.4f spills %d"),Frame-48,(FluidEnd-FluidStart)*1000.,Bursts.Num());
    if(Stage==Hunting) NextHunt(Dt);
    auto Down=[&](FKey K){return PC->IsInputKeyDown(K);};
    auto Press=[&](FKey K){return PC->WasInputKeyJustPressed(K);};
    if(Press(EKeys::F5)&&Save()) Announce(TEXT("STREET SAVED"));
    if(Stage==Finished&&!Review) return;
    if(Press(EKeys::R)&&Defeat) Rematch();
    if(Press(EKeys::T)) Hour=FMath::Fmod(Hour+4.f,24.f);
    if(Press(EKeys::Y)) Rainfall=Rainfall>0?0:1;
    if(Press(EKeys::Tab)) {
        const bool Release=Orbit()&&Targeting();
        if(Locked&&Scout.Body&&!Won&&!ScoutLock) ScoutLock=true;
        else {Locked=!Locked;ScoutLock=Locked&&Won&&Scout.Body;}
        // A wall or guard can still arrest the boom. Hand the actual
        // sightline back to the mouse before reading this frame's turn.
        if(Release&&!Targeting()) View.Yaw=Lens.Yaw;
    }
    if(Press(EKeys::C)) {SideView=!SideView;Directed=false;}
    if(Press(EKeys::X)) {Directed=!Directed;SideView=false;}
    const int PreviewForm=Time<3.86?0:Time<8.72?1:Time<14.3?2:0;
    for(int i=0;i<3;i++) {
        const FKey Key=i==0?EKeys::One:i==1?EKeys::Two:EKeys::Three;
        if(Press(Key)||(FormsRun&&PreviewForm==i&&Player.Form!=i)) ChooseForm(i);
    }
    V P=Player.Pos(),R=Rival.Pos();
    // Read the orbit from the last completed physics step before
    // choosing the release and bracing the stance. Waiting until
    // after Move delayed both by a full frame at a fast turn.
    if(Counter.Turning()) Counter.Measure(Dir(R-P));
    // SceneViewport has already accumulated the counts for this frame.
    // AxisConfig and frame time must not scale them a second time.
    auto Counts=[&](FKey Key) {return PC->PlayerInput?PC->PlayerInput->GetRawKeyValue(Key):0.f;};
    const double DX=Counts(EKeys::MouseX),DY=Counts(EKeys::MouseY);
    View.Yaw=Rot::NormalizeAxis(View.Yaw+DX*Tune.MouseYaw+(Down(EKeys::Right)-Down(EKeys::Left))*Dt*162);
    const double Vertical=DY*Tune.MousePitch+(Down(EKeys::Up)-Down(EKeys::Down))*Dt*109;
    View.Pitch=FMath::Clamp(View.Pitch+Vertical,-76.,67.);
    // The paw on the parapet has peeled off its last hold. Carry the
    // eye above the landing. Another look input takes priority, even
    // while Q is still down. Keep the actual aim on the new sightline.
    if(Strand.OverRim) {
        if(Vertical!=0.||!Orbit()||Targeting()||View.Pitch<=-15.||Anchor) Strand.OverRim=false;
        else {
            const double Progress=FMath::Min(1.,Dt*6.4);
            View.Pitch=FMath::Max(-15.,View.Pitch-FMath::Min(91.*Dt,(View.Pitch+17.)*Progress));
            if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Landing pitch %d %.3f"),Frame-48,View.Pitch);
        }
    }
    const V Opposing=WatchingScout()?KnownScoutPosition():R;
    if(Targeting()) {
        const V Aim=Dir(Opposing-P);
        // A central ray can alternate between two walls at a corner.
        // Price both directions by the travel of the actual shoulder
        // camera. The fighter still aims directly at the opponent.
        const double Direct=Aim.Rotation().Yaw;
        const double Radius=Player.Radius();
        // The minimum framing radius understates the space needed
        // while walking. Test the actual chase arm before rotating.
        const double Boom=ChaseRange(*this,Radius,FMath::SmoothStep(37.,86.,Radius));
        const V LensPivot=StreetLens::Shoulder(P,Radius);
        const auto LensProbe=FCollisionShape::MakeSphere(StreetLens::ProbeRadius(Radius));
        FCollisionQueryParams Sight;
        Sight.AddIgnoredComponent(Player.Body);
        StreetLens::IgnoreHeld(*this,Sight);
        auto Shortfall=[&](double Bearing,double Offset=StreetLens::LockOffset) {
            const V End=StreetLens::Eye(P,Radius,Rot(View.Pitch,Bearing,0.),Boom,Offset);
            FHitResult Block;
            // A loose panel can hide a permanent wall behind it.
            // Track the wall here and let the orbit solver move the
            // eye around the panel without changing the aiming angle.
            for(int Layer=0;Layer<4;++Layer) {
                if(!World->SweepSingleByChannel(Block,LensPivot,End,FQuat::Identity,ECC_Camera,LensProbe,Sight)) break;
                if(!Block.GetComponent()||!Block.GetComponent()->IsSimulatingPhysics()) {
                    if(!Held) if(const auto Open=StreetLens::ClearRim(*World,LensPivot,End,Radius,Block,Sight))
                        return V::Dist(*Open,End);
                    return (1.-Block.Time)*V::Dist(End,LensPivot);
                }
                Sight.AddIgnoredComponent(Block.GetComponent());
            }
            return 0.;
        };
        double Azimuth=Direct;
        double RoomCost=Shortfall(Direct);
        if(RoomCost>.05*Radius) {
            // Moving away from the current view must buy enough space
            // to justify the extra turn. Keep a direct shot in the open.
            constexpr double Limit=37.;
            auto Loss=[&](double Angle) {
                return Radius*(FMath::Square(Angle/Limit)+.48*FMath::Square(
                    FMath::FindDeltaAngleDegrees(View.Yaw,Direct+Angle)/Limit));
            };
            RoomCost+=Loss(0.);
            constexpr double YawSpacing=Limit/5.;
            auto Consider=[&](double Angle) {
                const double Penalty=Loss(Angle);
                if(Penalty>=RoomCost) return;
                const double Score=Penalty+Shortfall(Direct+Angle);
                if(Score<RoomCost) {RoomCost=Score;Azimuth=Direct+Angle;}
            };
            for(int i=1;i<=5;++i) for(double Side:{-1.,1.}) Consider(Side*i*YawSpacing);
            // The first open sample can overshoot the wall by a whole
            // shoulder width. Approach the direct bearing within the
            // winning interval. Retain the same clearance and turn costs.
            if(Azimuth!=Direct) {
                const double Sign=FMath::Sign(Azimuth-Direct);
                // A fixed angular step can leave the eye a handspan
                // wide of a corner. Refine until moving one interval
                // would shift the probe by at most a tenth of its radius.
                const double ArmSpan=Boom+Radius*StreetLens::LockOffset;
                const double Resolution=FMath::RadiansToDegrees(.1*StreetLens::ProbeRadius(Radius)/ArmSpan);
                for(double Arc=YawSpacing*.5;Arc>=YawSpacing/128.;Arc*=.5) {
                    if(Arc<YawSpacing*.125&&2.*Arc<=Resolution) break;
                    const double StartAngle=Azimuth-Direct;
                    Consider(StartAngle-Sign*Arc);
                    if(FMath::Abs(StartAngle)+Arc<=Limit) Consider(StartAngle+Sign*Arc);
                }
            }
        }
        // When loose debris covers the shoulders, compare the two
        // reachable edges before the ordinary lock turns into it.
        // Price lateral travel at the current boom length, independent
        // of frame rate. Strike direction still comes from the target.
        if(Orbit()&&!Held) {
            FCollisionQueryParams Lane;
            Lane.AddIgnoredComponent(Player.Body);
            auto Transit=[&](double Bearing) {
                const V From=P+(Camera-P).RotateAngleAxis(FMath::FindDeltaAngleDegrees(Lens.Yaw,Bearing),Up);
                const V Lateral=Up^Dir(Rot(0.,Bearing,0.).Vector());
                int Lost=0;
                for(double Across:{-.55,.0,.55})for(double Alt:{-.4,.0,.4}) {
                    if(World->LineTraceTestByChannel(From,P+(Up*Alt+Lateral*Across)*Radius,ECC_Visibility,Lane)) ++Lost;
                }
                return Lost;
            };
            const int Cover=Transit(Lens.Yaw);
            if(Cover>=2) {
                const double Reach=StreetLens::LockStep(P-Camera,Radius,.14);
                const double AimSide=FMath::FindDeltaAngleDegrees(Lens.Yaw,Azimuth);
                const double Toward=FMath::Clamp(AimSide,-Reach,Reach);
                if(FMath::Abs(Toward)>StreetLens::LockStep(P-Camera,Radius,Dt)) {
                    const int Ahead=Transit(Lens.Yaw+Toward);
                    // Keep tracking the target under partial cover. A reversal
                    // costs the next pan as well as this one. Detour only
                    // when the obstacle would hide most of the torso.
                    if(Ahead>=5) {
                        const int Opposite=Transit(Lens.Yaw-Toward);
                        if(Opposite<Ahead&&Opposite<=Cover)
                            Azimuth=Lens.Yaw-Toward;
                    }
                }
            }
        }
        LockBearing=Azimuth;
        const double Pan=Orbit()?StreetLens::LockStep(P-Camera,Radius,Dt,LockShoulder.Get(1.)):280.*Dt;
        View.Yaw=FMath::FixedTurn(View.Yaw,LockBearing,Pan);

        // Choose the strike shoulder against the same walls as the
        // normal lock. Measure from the line of attack. Adding another
        // turn to an already deflected view could point it backwards.
        double Bank=0.;
        if(Orbit()&&!Held&&!Strand.Stuck&&Strand.Grip<=0.&&!Counter.Turning()&&Tune.CameraPair>0.) {
            const auto& Foe=WatchingScout()?Scout:Rival;
            const double Gap=V::Distance(P,Opposing);
            const double Span=Radius+Foe.Radius();
            const double Near=1.-FMath::SmoothStep(2.4*Span,4.6*Span,Gap);
            const double Winding=FMath::SmoothStep(.0,.24,double(FMath::Max(Player.Charge,Foe.Charge)));
            // A second draw can begin during the retraction. Hold the
            // open side long enough to show the tear before returning.
            const double Follow=LensKickAt>=0.f?1.-FMath::SmoothStep(.95,1.58,double(Time-LensKickAt)):0.;
            // The strongest hit opens the largest gap. Let the
            // recoil travel through that gap before closing the view.
            const double Recoil=Follow*(1.-FMath::SmoothStep(4.6*Span,6.2*Span,Gap));
            const double Action=Tune.CameraPair*FMath::Max(Recoil,Near*(Player.Swing>0.f||Foe.Swing>0.f?1.:Winding));
            if(Action>0.) {
                double Best=DBL_MAX;
                const double Turn=FMath::FindDeltaAngleDegrees(View.Yaw,Direct);
                constexpr double Limit=StreetLens::FightArc;
                const double Current=StreetLens::ProfileView(Camera,P,Opposing);
                for(double Side:{1.,-1.}) for(double Arc:{Limit,54.,30.,0.}) {
                    const double CandidateBank=Action*FMath::Clamp(Side*Arc-Turn,-Limit,Limit)/Limit;
                    const double Candidate=View.Yaw-Limit*CandidateBank;
                    const V Right=Up^Dir(Rot(0.,Candidate,0.).Vector());
                    const double Offset=StreetLens::FightOffset(StreetLens::LockOffset,
                        .5*((Opposing-P)|Right)/Radius,CandidateBank);
                    const double MissingRoom=Shortfall(Candidate,Offset);
                    const double Room=Boom-MissingRoom;
                    const double Slew=FMath::FindDeltaAngleDegrees(Lens.Yaw,Candidate);
                    const V At=StreetLens::Eye(P,Radius,Rot(View.Pitch,Candidate,0.),Room,Offset);
                    const double ExposureSide=StreetLens::ProfileView(At,P,Opposing);
                    const double ShoulderCost=MissingRoom+4.*FMath::Max(.0,4.25*Radius-Room)+Radius*(
                        .42*FMath::Square(Slew/Limit)+5.*FMath::Square(1.-FMath::Abs(ExposureSide))+
                        1.15*FMath::Max(.0,-Current*ExposureSide));
                    if(ShoulderCost<Best) {Best=ShoulderCost;Bank=CandidateBank;}
                }
            }
        }
        const bool Opening=FMath::Abs(Bank)>FMath::Abs(FightShoulder);
        FightShoulder=FMath::FInterpConstantTo(FightShoulder,float(Bank),Dt,Opening?2.75f:1.75f);
    }
    // The test player pans back toward the loaded side before
    // driving across the lane, using the ordinary orbit and boom.
    if(TitanRun) {
        if(Time<4.2||FollowPedestrian()>=0) {
            View.Yaw=FMath::FixedTurn(View.Yaw,Time<2.6?11.:Time<4.2?-12.:Time<7.64?16.:0.,Dt*22.);
        } else {
            const double Elapsed=Time-DistrictTurn;
            // Keep looking through the intersection while clearing the
            // struck face. Look back down the avenue from the far side.
            const double Bearing=Time<6.2?18.:!DistrictTurn?0.:Elapsed<2.4?-21.:
                Elapsed<6.2?-164.:P.X<2.*CityBlockCm-1120.?-179.:-155.;
            View.Yaw=FMath::FixedTurn(View.Yaw,Bearing,Dt*91.);
            View.Pitch=FMath::FInterpConstantTo(View.Pitch,Elapsed>6.2&&DistrictTurn?-10.:-19.,Dt,42.);
        }
    }
    const V Forward=Dir(View.Vector());
    FInputFrame I;
    if(PC->PlayerInput) I.ReadStep(*PC->PlayerInput,Forward);
    if(Down(EKeys::Z)) I.Move*=Tune.WalkFraction;
    I.Jump=Press(EKeys::SpaceBar);
    I.Lift=Down(EKeys::F); I.Feed=Down(EKeys::E);I.Sling=Down(EKeys::Q);I.Glide=Down(EKeys::SpaceBar);
    if(PC->PlayerInput) ReadCombat(I,*PC->PlayerInput,Dt);
    I.Compress=Down(EKeys::LeftControl);
    I.Decoy=Press(EKeys::V);
    I.Bloom=Down(EKeys::B);
    // Drive the district replay through the player's actual turn and
    // clearance code. Looking down the street leaves the legs free
    // to turn across it as they would with the movement stick.
    if(TitanRun&&Time>.63) {
        const V Travel=Player.Body->GetPhysicsLinearVelocity();
        const V Coast=P+Flat(Travel)*(.26*Tune.MonsterInertia);
        if(Time<4.2) {
            I.Move=Time<2.6?Dir(V(1.,.34,0.)):Time<3.19?V::ForwardVector:Dir(V(.76,1.,0.));
        } else {
            // Drive through the outside corner, then strafe away from
            // the cut while running forward. No reverse over the rubble.
            if(!DistrictTurn&&Coast.X>=CityBlockCm-220.) DistrictTurn=Time;
            const double Elapsed=Time-DistrictTurn;
            const double Run=FMath::Clamp((2.*CityBlockCm-Coast.X)/640.,-1.,1.);
            if(Time<6.45) {
                I.Move=Dir(V(.66,1.,0.));
                I.Jump=Time-Dt<4.2;
                I.Strike=Time<5.13;
            } else if(DistrictTurn&&Elapsed<3.85) {
                I.Move=Dir(V(1.,Elapsed<1.46?-1.14:-.55,0.));
                I.Jump=Elapsed>=.46&&Elapsed-Dt<.46;
                I.Strike=Elapsed>.96&&Elapsed<1.96;
            } else {
                const double Target=DistrictTurn?(Elapsed<5.14?145.:0.):Time<8.?-155.:0.;
                I.Move=V(Run,FMath::Clamp((Target-Coast.Y)/407.,-.71,.71),0.).GetClampedToMaxSize(1.);
                I.Jump=(!DistrictTurn&&P.X>3330.&&P.X<3520.)||
                    (DistrictTurn&&Elapsed>5.14&&Elapsed-Dt<=5.14);
                // Follow the swing with a diagonal step into the opposite
                // corner, then dodge back across the junction. The step
                // needs traction and stamina like a player's Shift tap.
                if(DistrictTurn&&Elapsed>6.2&&P.X>=2.*CityBlockCm-760.) {
                    I.Strike=(Time>23.&&Time<24.1)||(Time>26.&&Time<27.1);
                    if(Time>=24.7&&Time<27.3) {
                        I.Move=Dir(V(1.,-1.,0.));
                        I.Dodge=Time-Dt<24.7;
                    } else if(Time>=27.3&&Time<29.1) {
                        I.Move=Dir(V(-1.,1.,0.));
                        I.Dodge=Time-Dt<27.3;
                    } else if(Time>=29.1) {
                        // Keep running along the avenue to the next crossing.
                        // Leave the two damaged corners in sight behind us.
                        const double Ahead=FMath::Clamp((3.*CityBlockCm-Coast.X)/640.,-1.,1.);
                        I.Move=V(Ahead,FMath::Clamp(-Coast.Y/407.,-.71,.71),0.).GetClampedToMaxSize(1.);
                    }
                }
            }
        }
    }
    FaceMovement(I,Forward,Opposing-P,Dt);
    if(ControlRun) {
        const V Speed=Player.Body->GetPhysicsLinearVelocity();
        UE_LOG(LogTemp,Display,TEXT("Controls %d %.3f mouse %.1f %.1f view %.2f %.2f facing %.2f move %.2f %.2f jump %d held %d roll %d speed %.1f %.1f %.1f pos %.1f %.1f %.1f feet %d preload %.3f web %.2f strike %.2f %.2f charge %.2f stun %.2f"),
            Frame-48,Time,DX,DY,View.Yaw,View.Pitch,Player.Facing.Rotation().Yaw,I.Move.X,I.Move.Y,I.Jump,I.Glide,I.Roll,
            Speed.X,Speed.Y,Speed.Z,P.X,P.Y,P.Z,Player.Plants.Num(),Player.Preload,Web.Opening,Player.Strike.Rotation().Yaw,
            Player.Strike.Rotation().Pitch,Player.Charge,Player.Stun);
    }
    // Steering, braking and the camera need the same clearance test.
    // The chosen heading can differ from the view during a turn.
    auto ReadGap=[&](V Direction,bool Needed) {
        if(!Needed) {
            Passage={};
            FeelAgain=0.;
        } else if(Time>=FeelAgain||!Passage.Covers(Player.Pos(),Player.Radius())) {
            RefreshPassage(Direction);
        } else Passage.KeepCourse(Direction);
    };
    const bool UnderLoad=Player.Squeeze>.05f||Player.Trapped;
    if(!Demolition||Time<=8.5) ReadGap(I.Move.IsNearlyZero()?Player.Facing:Dir(I.Move),UnderLoad);
    if(Filth&&Filth->Steering()) Filth->RouteInput(I,Dt);
    else if(FaunaRun&&Fauna) Fauna->RouteInput(I,Dt);
    else if(Trial) {
        if(Won||Defeat||Time>80) {
            if(Won&&Invasion.Population[FInvasion::Saffron].Carrier==FInvasion::Player) {
                UE_LOG(LogTemp,Display,TEXT("STREET TRIAL PASS. Absorbed Saffron at %.2f seconds."),Time);
            } else UE_LOG(LogTemp,Error,TEXT("STREET TRIAL FAILED. Timeout or defeat at %.2f seconds"),Time);
            FPlatformMisc::RequestExit(false);
            return;
        }
        OpeningTrial(I,Dt);
    } else if(CrowdRun) {
        CrowdRoute(I,Dt);
    } else if(TitanRun) {
        if(Frame%12==0) UE_LOG(LogTemp,Display,TEXT("District walk %.2f mass %.0f at %s"),Time,Player.Mass,*P.ToCompactString());
    } else if(WreckRun) {
        I.Strike=Time<.78;
        if(Time>1.61&&Time<2.31) I.Move=Dir(V(-.28,1.,0.))*.61;
        View.Yaw=FMath::FixedTurn(View.Yaw,Time<1.6?180.:204.,Dt*33.);
        Player.Facing=Dir(View.Vector());
    } else if(CounterRun) {
        // Same player inputs as a sidestep and a timed parry. Aim the
        // release toward the brick mural across the pavement.
        // A missed wrist leaves the previous dodge time intact. The
        // next windup is still a new opportunity for a human player.
        if(!Counter.Landed&&!Counter.Turning()&&Rival.Charge>.63f&&Time-Counter.DodgeAt>1.f&&Time-Counter.Released>1.f) {
            I.Move=Player.Facing^Up;
            I.Dodge=true;
        }
        I.Parry=!Counter.Turning()&&Player.Parry<=0.f&&Rival.Charge>.71f;
        I.Brace=I.Parry||(Counter.Turning()&&Counter.Arc<46.);
        // Cut off the retreat along the curb, step in behind the
        // follow-up, then circle back out into the lane to guard.
        if(Counter.Landed&&Time>2.7) {
            const V Guard=Time<5.4?V(-7400,-404,0):Time<10.?V(-7120,-304,0):
                Time<17.2?V(-7550,-318,0):V(-7670,-99,0);
            const V Coast=Flat(Player.Body->GetPhysicsLinearVelocity())*.22;
            I.Move=((Guard-Flat(P)-Coast)/189.).GetClampedToMaxSize(1.);
        }
        I.Strike=Time>4.22&&Time<5.02;
    } else if(SidewalkRun) {
        // Approach the street tree with ordinary movement held against
        // the trunk, then step into the traffic lane and pass it.
        const V Aim=Time<3.86?V(2610,-663,0):Time<4.96?V(2540,-240,0):V(1021,-432,0);
        if(Time>.38&&Time<8.51) I.Move=Dir(Aim-P)*(Time<3.86?.83:.79);
        View.Yaw=FMath::FixedTurn(View.Yaw,Time<3.86?202.:Time<5.68?168.:192.,Dt*37.);
        Player.Facing=Dir(View.Vector());
        if(Frame%6==0) UE_LOG(LogTemp,Display,TEXT("Sidewalk route %.2f at %s, speed %.1f, distance from trunk %.1f"),
            Time,*P.ToCompactString(),Player.Body->GetPhysicsLinearVelocity().Size2D(),V::Dist2D(P,V(2610,-663,0)));
    } else if(MasonryRun) {
        // Jump and release J near the apex, then step sideways and hit
        // the adjacent pier. Aim and motion go through the player inputs.
        const float Beat=FMath::Fmod(Time,2.77f);
        const V Velocity=Player.Body->GetPhysicsLinearVelocity();
        const V Plant=Time<4.?V(1890,565,0):V(1710,525,0);
        const V Coast=Flat(Velocity)*.21;
        if(Time<5.54) {
            I.Jump=Beat>.53&&Beat<=.53+Dt;
            I.Strike=Beat>.32&&Beat<1.225;
        } else {
            // The condenser can fall across the run-up or bounce us
            // away from the pier. Wait for a firm plant in reach, then
            // time the release from the jump rather than the last hit.
            int Firm=0;
            for(const auto& Foot:Player.Plants)
                if(Foot.Floor.IsValid()&&!Foot.Floor->IsSimulatingPhysics()&&
                   Foot.Normal.Z>.8&&P.Z-Foot.Point.Z<1.45*Player.Radius()) ++Firm;
            I.Jump=Time>=6.07&&PierLeap<0.f&&Player.Stun<=0.f&&Firm>=2&&
                FMath::Abs(Velocity.Z)<64.&&V::Dist2D(P+Coast,Plant)<95.;
            if(I.Jump) PierLeap=Time;
            I.Strike=Time>5.86&&(PierLeap<0.f||Time-PierLeap<.686);
        }
        // Feather the stick as the body approaches its plant, including
        // the distance it will coast on loose masonry and wet paint.
        if(Time>2.14&&PierLeap<0.f&&(Beat>2.14||Beat<.43||
            (Time>=5.54&&V::Dist2D(P+Coast,Plant)>=95.)))
            I.Move=((Flat(Plant-P)-Coast)/165.).GetClampedToMaxSize(1.);
        if(Time>2.14) {
            const V Target=V(1710,830,0)-P;
            View.Yaw=FMath::FixedTurn(View.Yaw,Target.Rotation().Yaw,Dt*91.);
            Player.Facing=Dir(View.Vector());
        }
        if(PierLeap>=0.f) {
            // A glancing push off the condenser can send the jump back
            // towards the street. Steer into the pier until release.
            if(I.Strike)
                I.Move=((Flat(V(1710,565,0)-P)-Coast)/165.).GetClampedToMaxSize(1.);
            else if(Time-PierLeap>1.64&&Time-PierLeap<2.8) I.Move=-Player.Facing*.48;
        }
        if(Frame%12==0) UE_LOG(LogTemp,Display,TEXT("Masonry approach %.2f at %s, aim %s"),
            Time,*P.ToCompactString(),*View.Vector().ToCompactString());
    } else if(GlideDeck.IsSet()) {
        // Run across the roof, turn across the light, then go over the
        // parapet. Press and hold jump on each leg. Only the review eye
        // tracks the setting sun. The same mantle and air loads run in play.
        const int PassId=Time<3.19f?0:Time<6.36f?1:2;
        const double SincePress=Time-(PassId==0?.62:PassId==1?3.79:6.96);
        const V TowardSun=-Sun->GetForwardVector();
        // The last run heads down the centre of the crossing. Following
        // the sun exactly sends the trailing camera through a signal.
        const double CourseYaw=TowardSun.Rotation().Yaw+(PassId==1?85.:PassId==2?13.:0.);
        View.Yaw=FMath::FixedTurn(View.Yaw,CourseYaw,Dt*158.);
        I.Jump=SincePress>=0.&&SincePress<Dt;
        I.Glide=SincePress>=0.&&SincePress<(PassId==2?3.29:1.97);
        const V ToMark=Flat(*GlideDeck+V(-235,PassId==0?233:-394,0)-P);
        if(PassId==2) I.Move=Dir(View.Vector())*FMath::SmoothStep(-.38,.05,SincePress);
        else I.Move=(ToMark/1060.).GetClampedToMaxSize(.39);
        const double Rglide=Player.Radius();
        const V AimWeb=P+Up*(.35*Rglide);
        // Keep the lens over the coping while the body lands.
        V FromWeb=AimWeb-TowardSun*(6.7*Rglide);
        FromWeb.Z=FMath::Max(FromWeb.Z,FMath::Min(P.Z+Rglide,GlideDeck->Z+75.));
        RouteEye=FRouteEye{FromWeb,(AimWeb-FromWeb).Rotation(),57.f};
        UE_LOG(LogTemp,Display,TEXT("Roof glide %d frame %d kg %.1f deck %.1f rise %.1f vz %.1f jump %d web %.3f sheet %d facing %.2f light %.2f"),
            PassId+1,Frame-48,Player.Mass,GlideDeck->Z,P.Z-GlideDeck->Z,Player.Body->GetPhysicsLinearVelocity().Z,
            I.Jump,Web.Opening,int(Web.Sheet&&Web.Sheet->IsVisible()&&Web.SheetSkin),Player.Facing.Rotation().Yaw,TowardSun.Rotation().Yaw);
    } else if(WingsRun) {
        // The pass test glides at its set mass: no decoy is shed.
        I.Decoy=!WingTrial&&Time>.21&&Time<=.21+Dt;
        I.Jump=Time>1.17&&Time<=1.17+Dt;
        I.Glide=Time>1.17&&Time<4.20;
        // Three glides in one take, folding between them.
        if(WingTrial) I.Glide=(Time>1.17&&Time<2.3)||(Time>2.75&&Time<3.75)||(Time>4.2&&Time<5.6);
        if(Time>.49&&Time<2.91) I.Move=Player.Facing;
        // Test a deliberate follow-up against the landed surface.
        // A cushioned touchdown alone need not puncture concrete.
        I.Strike=Time>6.47&&Time<7.43;
        // Bank while there is still air across the web. Aim the
        // descent onto the deck instead of glancing off the next tower.
        // Clear the near cornice before banking onto the lower
        // landing strip on the street side of the stair enclosure.
        if(Time>2.155&&Time<6.73) {
            // Optional recorded turn after the powered run ends. Only
            // rotate the view input, leaving momentum and all flight
            // responses to exactly the same code used by the player.
            float Turn=87.f;
            const bool Extra=Time>2.91&&FParse::Value(FCommandLine::Get(),TEXT("StreetWingTurn="),Turn);
            View.Yaw=FMath::FixedTurn(View.Yaw,Turn,Dt*(Extra?178.:44.));
            View.Pitch=FMath::FInterpConstantTo(View.Pitch,-24.,Dt,17.);
        }
        if(Frame-48==100)
            UE_LOG(LogTemp,Display,TEXT("Flight input yaw %.3f jump %.4f"),FRotator::NormalizeAxis(View.Yaw),Tune.Jump);
        if(Time>=6.73) View.Pitch=FMath::FInterpConstantTo(View.Pitch,Time<7.58?-52.:-8.,Dt,57.);
        if(Frame%12==0) UE_LOG(LogTemp,Display,TEXT("Flight at %.2f seconds, height %.1f m, airspeed %.1f m/s at %s"),
            Time,P.Z*.01,Player.Body->GetPhysicsLinearVelocity().Size()*.01,*P.ToCompactString());
        // Test-only review eyes for the membrane: beside the body and
        // below it against the sky. The default keeps the play camera.
        FString Eye;
        if(FParse::Value(FCommandLine::Get(),TEXT("StreetWingEye="),Eye)) {
            const double WingR=Player.Radius();
            const V Side=Up^Player.Facing;
            const V From=Eye==TEXT("below")?P-Up*(5.2*WingR)-Player.Facing*(2.6*WingR)+Side*(.6*WingR):
                Eye==TEXT("close")?P+Side*(3.4*WingR)+Up*(1.9*WingR)-Player.Facing*(2.2*WingR):
                P+Side*(6.5*WingR)+Up*(.9*WingR)-Player.Facing*(1.2*WingR);
            RouteEye=FRouteEye{From,(P+Up*(.3*WingR)-From).Rotation(),Eye==TEXT("close")?48.f:55.f};
        }
        if(WingTrial&&Sun) {
            // Light travels toward the camera: the sun sits beyond the
            // membrane, low above the horizon, so the thin skin is backlit.
            const V Look=RouteEye?RouteEye->Look.Vector():View.Vector();
            Rot SunAim=(-Look).Rotation();
            SunAim.Pitch=-14.;
            Sun->SetWorldRotation(SunAim);
        }
    } else if(FormsRun) {
        if(Time>.62&&Time<3.24) I.Move=Player.Facing*.59;
        if(Time>4.33&&Time<7.47) I.Move=Player.Facing*.72;
        I.Feed=Time>6.81&&Time<8.17;
        I.Strike=Time>5.22&&Time<5.96;
        if(Time>9.2&&Time<13.62) I.Move=Player.Facing*.71;
        I.Jump=Time>=10.3&&Time<10.3+Dt;
        I.Glide=Time>=10.98&&Time<12.48;
        if(Time>14.68&&Time<16.25) I.Move=Player.Facing*.86;
        I.Dodge=Time>=14.9&&Time<14.9+Dt;
        I.Roll=Time>=14.9&&Time<16.25;
    } else if(RaidRun) {
        I.Feed=Time<1.6;
        // Steer only the recorded pursuit. Keep the same clearance
        // around corners before and after the target breaks sight.
        auto Follow=[&](V Goal,double Pace) {
            const V Toward=Dir(Goal-P);
            const double Reach=FMath::Min(V::Dist2D(P,Goal),Player.FreeRadius()*4.6);
            const V Running=Dir(Player.Body->GetPhysicsLinearVelocity());
            double Best=-1.;
            for(double Turn:{0.,32.,-32.,63.,-63.,87.,-87.}) {
                const V Course=Toward.RotateAngleAxis(Turn,Up);
                const auto Path=Trace(P,P+Course*Reach,.89*Player.Radius(),Player.Body);
                const double Clear=Path.bBlockingHit?Path.Distance:Reach;
                const double Score=Clear*(.4+.5*(Course|Toward)+.1*(Course|Running));
                if(Score>Best) {Best=Score;I.Move=Course*Pace;}
                if(Turn==0.&&!Path.bBlockingHit) break;
            }
        };
        if(Scout.Body) {
            Locked=ScoutLock=true;
            const V Seen=KnownScoutPosition();
            const double Gap=V::Dist(P,Seen);
            if(Time>3.1&&Time<5.4&&Gap>461) I.Move=Player.Facing*.62;
            if(Scout.Mass>Loan+5&&Gap>361) {
                // Ease off after the sprint so the scout has a chance
                // to lose the player at the second intersection.
                const double Pace=FMath::Lerp(1.,.46,FMath::SmoothStep(8.5,12.,double(Time)));
                Follow(Seen-V(277,0,0),Pace);
            }
        } else if(!LastScoutSight.IsZero()) {
            View.Yaw=FMath::FixedTurn(View.Yaw,(LastScoutSight-P).Rotation().Yaw,Dt*98.);
            Player.Facing=Dir(View.Vector());
            // Finish the pursuit at the last visible corner. Let go
            // of the stick early enough for the final stride to stop.
            const double ToCorner=V::Dist2D(P,LastScoutSight);
            const double ClosingSpeed=Flat(Player.Body->GetPhysicsLinearVelocity())|Dir(LastScoutSight-P);
            const double Coast=FMath::Max(.0,ClosingSpeed)*.24;
            if(ToCorner>219.+Coast) Follow(LastScoutSight,.69);
            else if(ToCorner<=219.) LastScoutSight=V::ZeroVector;
        }
    } else if(RemainsRun) {
        RemainsRoute(I,Dt);
        // Keep the meal and checkpoint times. During the optional
        // residue review, walk the fed animal along the pavement and
        // climb with the same reach and load limits as the player.
        if(Time>36.&&FParse::Param(FCommandLine::Get(),TEXT("ResidueClimb"))) {
            const bool Along=Time<38.6;
            const V Heading=Along?Dir(V(1660.,655.,0.)-P):V::RightVector;
            View.Yaw=FMath::FixedTurn(View.Yaw,Heading.Rotation().Yaw,Dt*152.);
            View.Pitch=FMath::FInterpConstantTo(View.Pitch,Along?-12.:58.,Dt,108.);
            I.Move=Heading*(Along?Tune.WalkFraction:1.);
            I.Sling=Time>39.5;
            if(Frame%12==0) UE_LOG(LogTemp,Display,
                TEXT("Fed climb %.3f mass %.2f root %s climbing %d grip %.3f"),
                Time,Player.Mass,*P.ToCompactString(),int(Strand.Climbing),Strand.Grip);
        }
    } else if(FinalRun) {
        I.Feed=true;
    } else if(ArrivalRun) {
        if(Stage==Hunting) {
            OpeningTrial(I,Dt);
            // Give the pavement exposure test a deliberate downward
            // strike. A horizontal swipe at prey only grazes the road.
            if(Time>8.&&Time<9.5) View.Pitch=FMath::FInterpConstantTo(View.Pitch,-70.,Dt,186.);
            else View.Pitch=FMath::FInterpConstantTo(View.Pitch,-16.,Dt,186.);
        } else {
            I.Strike=Time>1.76&&Time<2.61;
            I.Feed=Stage==Feeding&&Time>2.91;
        }
    } else if(SurgeRun) {
        I.Strike=Time>.19&&Time<1.17;
        I.Move=Time>2.65&&Time<4.1?V::ForwardVector:V::ZeroVector;
        if(Time>4.87&&Time<8.57) {
            I.Move=Dir(V(-1,FMath::Cos(Time*1.8)*.83,0))*.74;
            View.Yaw=FMath::FixedTurn(View.Yaw,I.Move.Rotation().Yaw,Dt*59.);
            Player.Facing=Dir(View.Vector());
        }
    } else if(FloodRun) {
        // Use the live pavement queries, after the first Chaos step.
        if(Time<=Dt) {
            Splatter(V(1051,537,66),V(170,-415,0));
            Splatter(V(924,535,66),V(-235,-217,0));
            Splatter(V(955,585,61),V(-511,-155,0));
            UE_LOG(LogTemp,Display,TEXT("Street before rupture has %d fresh deposits"),Fresh.Num());
        }
        I.Strike=Time<.67;
        // Stay within a step of the outlet. Walk across the current
        // using the same stick and look controls as normal play.
        if(Time>1.3&&!Bursts.IsEmpty()) {
            const V Outlet=Flat(Bursts[0].Origin-P);
            const V Toward=Outlet+V(143.,-221.,0.);
            const V Walk=Toward-Flat(Player.Body->GetPhysicsLinearVelocity())*.31;
            if(Time<4.2&&Walk.Size()>38.) I.Move=Walk.GetClampedToMaxSize(157.)/157.;
            View.Yaw=FMath::FixedTurn(View.Yaw,Outlet.Rotation().Yaw+5.,Dt*36.);
        }
        Player.Facing=Dir(View.Vector());
    } else if(Demolition) {
        if(Time<=2.65) {
            if(!Orbit()) View.Yaw=FMath::Clamp((Time-1.42)*149.,0.,180.);
            else if(Time>1.42) View.Yaw=FMath::FixedTurn(View.Yaw,180.,Dt*149.);
        }
        Player.Facing=Dir(View.Vector());
        if(Time>2.65&&Time<4.5) {
            const V ToColumn=Flat(V(1099,2321,0)-P);
            if(!Orbit()) View.Yaw=FMath::FixedTurn(View.Yaw,ToColumn.Rotation().Yaw,Dt*85.);
            Player.Facing=Dir(View.Vector());
            // Let go of forward early enough to coast into punching range.
            const double ColumnCoast=Orbit()?.26*Tune.MonsterInertia*
                FMath::Max(0.,Dir(ToColumn)|Player.Body->GetPhysicsLinearVelocity()):0.;
            if(Time<4.2&&ToColumn.Size()>345.+ColumnCoast) I.Move=Dir(ToColumn);
        }
        // Aim the replay through the same offset lens used by the mouse.
        // Match the projected centre of the post as the boom moves. The
        // live sight trace and pad sweep still decide what the punch hits.
        if(Orbit()&&(Time<=1.42||(Time>2.65&&Time<4.5))) {
            const V Post=V(Time<=1.42?2321.:1099.,2321.,155.5)-P;
            const V Offset=Lens.UnrotateVector(Camera-P);
            const double Width=Post.Size2D();
            if(Width>FMath::Abs(Offset.Y)) {
                const double Yaw=Post.Rotation().Yaw-FMath::RadiansToDegrees(FMath::Asin(Offset.Y/Width));
                const double Run=FMath::Sqrt(Width*Width-Offset.Y*Offset.Y);
                const double Span=FMath::Sqrt(Run*Run+Post.Z*Post.Z);
                const double Pitch=FMath::RadiansToDegrees(FMath::Atan2(Post.Z,Run)-FMath::Asin(FMath::Clamp(Offset.Z/Span,-1.,1.)));
                View.Yaw=FMath::FixedTurn(View.Yaw,Yaw,Dt*115.);
                View.Pitch=FMath::FInterpConstantTo(View.Pitch,FMath::Clamp(Pitch,-55.,55.),double(Dt),85.);
                Player.Facing=Dir(View.Vector());
            }
        }
        I.Strike=(Time>.35&&Time<1.24)||(Time>3.32&&Time<4.2);
        I.Dodge=Time>4.49&&Time<4.54;
        // The player can work free under the same load that brought the
        // building down. Repeat the overhead stroke until there is daylight.
        if(Time>5.1&&Player.Trapped) I.Strike=Player.Energy>=36&&Player.Charge<.85f;
        if(Time>8.5&&!Defeat) {
            I.Move=Dir(V(-1,-.23,0));
            // Head for the junction. Picking the nearest frontage
            // every frame can keep steering into the same party wall
            // while a longer open aisle leads to the other pavement.
            // Deep inside, the junction gives a stable bearing. Once
            // the creature is close to either pavement, look through
            // that opening instead of continuing along the frontage.
            const V Verge=P.X<P.Y?-V::ForwardVector:-V::RightVector;
            const double ToStreet=FMath::Min(P.X,P.Y)-689.;
            const double NearKerb=1.-FMath::SmoothStep(0.,6.2*Player.FreeRadius(),ToStreet);
            const double ClearSide=FMath::SmoothStep(0.,2.8*Player.FreeRadius(),FMath::Abs(P.X-P.Y));
            const V EscapeDirection=Dir(FMath::Lerp(Dir(-Flat(P)),Verge,NearKerb*ClearSide));
            const bool Upright=(P.X<=689||P.Y<=689)&&!Player.Trapped&&Player.Squeeze==0&&
                BurialClip<=0.&&Player.Radius()>=Player.FreeRadius()-.8;
            // Standing up inside the ruin does not complete the escape.
            // Keep feeling along the lane until the first clear stride,
            // including the instant the last fold of skin unfolds.
            const bool Seeking=EscapedAt<0.;
            const double SurveyRadius=Passage.CheckedRadius;
            ReadGap(EscapeDirection,Seeking);
            if(Seeking) {
                // Pick a route past the obstruction, then hold the move
                // for a few strides instead of reversing it every tick.
                const auto& Gap=Passage;
                if(Time>=Reconsider||Gap.RoomAhead||Gap.RoomHere) {
                    const V Exit=EscapeDirection;
                    TunnelHeading=Gap.Heading;
                    // A long chassis can block every ray in the forward
                    // cone. Steer along the hull to the nearer end.
                    const auto Ahead=Trace(P,P+Exit*155.,Player.Radius()*.71,Player.Body);
                    if(auto* Blocker=Ahead.GetComponent();Blocker&&Coachwork.Contains(Blocker)&&!Gap.RoomAhead) {
                        V Along=Dir(Up^Ahead.ImpactNormal);
                        if((Along|(P-Blocker->GetComponentLocation()))<0.) Along=-Along;
                        TunnelHeading=Dir(Along+Exit*.13);
                    }
                    Reconsider=Time+(Gap.RoomAhead?.13:FMath::Clamp(.21+.051*Gap.Reach/Player.Radius(),.21,.49));
                    if(Review) UE_LOG(LogTemp,Display,TEXT("Exit choice %.2f root %s direction %s reach %.1f room %d ahead %d"),
                        Time,*P.ToCompactString(),*TunnelHeading.ToCompactString(),Gap.Reach,int(Gap.RoomHere),int(Gap.RoomAhead));
                }
                I.Move=TunnelHeading;
                if(Player.Squeeze>0.&&Passage.RoomAhead&&!Passage.RoomHere) {
                    // With inertia the animal will glide past a narrow
                    // pocket even after input stops. Aim the stick so
                    // the coasting distance ends at the tested opening.
                    const V Speed=Flat(Player.Body->GetPhysicsLinearVelocity());
                    const V Aim=Passage.Heading*Passage.Reach;
                    const double Coast=.26*Tune.MonsterInertia;
                    const double Drive=FMath::Max(1.,420.*Coast*Tune.RunSpeed);
                    I.Move=((Aim-Speed*Coast)/Drive).GetClampedToMaxSize(1.);
                }
            }
            bool MarketEscaped=EscapedAt>=0;
            if(MarketEscaped) I.Move=V::ZeroVector;
            // Keep the crawl until the same shoulder and stride probes
            // that drive the HUD say there is room to stand. Crossing
            // a kerb is no guarantee of clearing a fallen landing.
            const bool EmergeHere=Passage.RoomHere&&!Passage.Narrow;
            I.Feed=!MarketEscaped&&!EmergeHere&&(Player.Trapped||Player.Squeeze>0||Passage.Narrow);
            if(I.Feed||Passage.RoomHere) I.Strike=false;
            // An opening may let a fighter stand repeatedly without
            // getting any closer to daylight. Keep progress measured
            // across changes of stance, and break through the load in
            // the intended direction if the same pocket holds us.
            const double Progress=(P-TunnelStart)|EscapeDirection;
            // ReadGap may have just replaced the previous measurement. While
            // the mantle is actually opening, let it finish before starting a
            // low strike. Keep the original deadline if the rise stalls.
            const bool Regaining=EmergeHere&&Player.Squeeze>0.f&&!Player.Trapped&&
                Player.Charge<=0.f&&Player.Swing<=0.f&&SurveyRadius>0.&&Player.Radius()>SurveyRadius;
            if(TunnelSince<=0.||MarketEscaped||(!Levering&&Progress>Player.FreeRadius()*1.42)||
                (Levering&&Player.Swing>0)) {
                TunnelStart=P;TunnelSince=Time;
                Levering=false;
            } else if(!Levering&&!Regaining&&Time>TunnelSince+1.54) {
                const auto Face=Trace(P,P+EscapeDirection*Player.FreeRadius()*2.9,
                    Player.Radius()*.52,Player.Body);
                Levering=Player.Trapped||Face.bBlockingHit;
                if(Levering&&Review) if(const auto* Stop=Parts.Find(Face.GetComponent()))
                    UE_LOG(LogTemp,Display,TEXT("Blocking piece %.2f %s kg %.1f glass %d wear %.3f strike threshold %.2f outline %d centre %s at %s"),
                        Time,*Stop->Size.ToCompactString(),Stop->ContactMass,int(Stop->Glazing()),Stop->Wear,
                        Tune.Threshold(*Stop),Stop->Outline.Num(),*Face.GetComponent()->GetComponentLocation().ToCompactString(),*Face.ImpactPoint.ToCompactString());
                if(Levering&&Review)
                    UE_LOG(LogTemp,Display,TEXT("Clearing route %.2f progress %.1f cm pinned %d energy %.1f against %s"),
                        Time,Progress,int(Player.Trapped),Player.Energy,Parts.Contains(Face.GetComponent())?
                        *Parts.FindChecked(Face.GetComponent()).Finish:*GetNameSafe(Face.GetComponent()));
            }
            if(Levering) {
                View.Yaw=FMath::FixedTurn(View.Yaw,EscapeDirection.Rotation().Yaw,Dt*213.);
                Player.Facing=Dir(View.Vector());
                I.Move=EscapeDirection*.72;
                const bool Recovering=Player.Energy<33.f&&!Player.Charge;
                const auto Across=Trace(P,P+EscapeDirection*Player.Radius()*3.24,
                    Player.Radius()*.46,Player.Body);
                // Stay compressed to punch a heavy face. A loose chip
                // underfoot is a poor target while the roof is pinning
                // us. Release the crawl control to drive up against it.
                // Keep that choice until the charged stroke is released.
                const auto* Blocker=Parts.Find(Across.GetComponent());
                const bool Light=Blocker&&Blocker->Kind==FPart::Loose&&
                    Blocker->ContactMass<.61*Player.PhysicalMass();
                const bool LowStrike=Player.Charge>0.?Player.Strike.Z<.8:
                    Across.bBlockingHit&&Across.ImpactNormal.Z>-.72&&!(Light&&Player.Trapped);
                I.Feed=(Player.Squeeze>0.||Player.Trapped)&&(Recovering||LowStrike);
                I.Strike=!Recovering&&Player.Charge<.72f;
            }
            // The core can stand while a broken beam still pins one
            // shoulder. A grounded player may barge sideways at full
            // height too. Keep braking while the body is expanding.
            // Save a charge for the actual obstruction. Dashing down
            // a clear but winding passage overshoots the turn and spends
            // the stamina the player needs to move the next joist.
            const bool Behind=(Passage.Heading|EscapeDirection)<-.08;
            const bool Obstructed=Passage.Reach<1.46*Player.Radius()||Behind;
            const bool StraightRun=Passage.Reach>3.32*Player.Radius()&&(EscapeDirection|I.Move)>.69;
            I.Dodge=!Passage.RoomAhead&&!Levering&&(Obstructed||StraightRun)&&(Player.Squeeze>0||Player.Trapped)&&
                Player.Energy>=(Obstructed?24.:51.)&&Player.Body->GetPhysicsLinearVelocity().Size2D()<221&&Time>9.2;
            if(I.Dodge&&(EscapeDirection|I.Move)<.51&&
                (Behind||Trace(P,P+I.Move*Player.Radius()*1.8,Player.Radius()*.94,Player.Body).bBlockingHit)) {
                I.Move=EscapeDirection;
                TunnelHeading=EscapeDirection;
                Reconsider=Time+.36;
            }
            // Use the same clearance hint as the HUD. Stop pushing into
            // the next obstruction while the mantle is regaining its size.
            if(Player.Squeeze>0&&EmergeHere&&!Levering) {
                const V Drift=Flat(Player.Body->GetPhysicsLinearVelocity());
                I.Move=(-Drift/457.).GetClampedToMaxSize(.61);
                I.Feed=I.Strike=I.Dodge=false;
                Levering=false;
            }
            // A gap can take a full-size body without letting it move.
            // Verify a grounded stride at full size before turning back.
            if(!Upright) FirstFreeStep.Reset();
            const bool OnFoot=Upright&&!MarketEscaped&&
                Trace(P,P-Up*(Player.Radius()+18.),Player.Radius()*.19,Player.Body).bBlockingHit;
            if(OnFoot&&!FirstFreeStep) {
                FirstFreeStep=P;
                Reconsider=Time;
                UE_LOG(LogTemp,Display,TEXT("Standing at %.2f s %s"),Time,*P.ToCompactString());
            }
            if(OnFoot&&V::Dist2D(P,*FirstFreeStep)>=.86*Player.FreeRadius()) {
                MarketEscaped=true;EscapedAt=Time;
                UE_LOG(LogTemp,Display,TEXT("Free stride %.1f cm"),V::Dist2D(P,*FirstFreeStep));
                UE_LOG(LogTemp,Display,TEXT("Market escape on foot at %.2f s with radius %.1f, %s"),Time,Player.Radius(),*P.ToCompactString());
            }
            // Turn back on foot, then play through the aftermath with
            // the same lift, release and strike inputs as a live player.
            const double After=Time-EscapedAt;
            const V Look=MarketEscaped?(After>3.64?R:V(1500,1941,417))-P:EscapeDirection;
            View.Yaw=FMath::FixedTurn(View.Yaw,Look.Rotation().Yaw,Dt*(MarketEscaped?77.:91.));
            if(MarketEscaped) View.Pitch=FMath::FInterpConstantTo(View.Pitch,-8.,Dt,12.);
            Player.Facing=Dir(View.Vector());
            if(MarketEscaped&&After<.87) I.Move=Dir(V(-1.,-.37,0.))*.54;
            if(MarketEscaped&&After>1.92&&!Player.Trapped) {
                if(After<3.64) I.Move=Player.Facing*.73;
                else if(After<6.35) {
                    const V Ahead=P+Player.Facing*286.;
                    const auto Hit=Trace(P,Ahead,38.,Player.Body);
                    const auto* Found=Parts.Find(Hit.GetComponent());
                    if(Held||(Found&&Found->Kind==FPart::Loose&&Found->ContactMass<1800.))
                        I.Lift=true;
                    if(Held) Locked=true;
                    I.Move=Held?V::ZeroVector:Player.Facing*.61;
                } else {
                    if(V::Dist(P,R)>310.) I.Move=Player.Facing*.69;
                    I.Strike=After>7.23&&Player.Charge<.86f&&Player.Energy>=36;
                }
            }
            if(!MarketEscaped&&!Levering&&!I.Feed&&!Player.Trapped&&!Player.Squeeze&&Player.Energy>=35) {
                const auto Ahead=Trace(P,P+Player.Facing*306.,35.,Player.Body);
                const auto* Debris=Parts.Find(Ahead.GetComponent());
                if(Debris&&Debris->Kind==FPart::Loose) I.Strike=Player.Charge<.8f;
            }
        }
    } else if(CoverRun) {
        I.Strike=Time>.05&&Time<.94;
        // Keep the shield up through the opponent's approach.
        I.Lift=Time>1.3&&Time<8.5;
        if(Time>1.72) {
            Locked=true;
            if(V::Dist(P,R)>456) I.Move=Dir(R-P);
        }
    } else if(Breach) {
        if(!EnteredShop&&P.Y>971) {
            EnteredShop=true;
            UE_LOG(LogTemp,Display,TEXT("Breach crossed shop threshold %s"),*P.ToCompactString());
        }
        if(!BodyInside&&!Crowd[0].Bones.IsEmpty()&&Crowd[0].Bones[0]->GetComponentLocation().Y>893) {
            BodyInside=true;
            UE_LOG(LogTemp,Display,TEXT("Breach torso crossed storefront"));
        }
        I.Move=((Time>.32&&Time<1.01)||(Time>1.85&&P.Y<1101&&Time<4.25))?Player.Facing:V::ZeroVector;
        I.Strike=(Time>.05&&Time<.94)||(Time>2.36&&Time<3.22);
        if(Time>3.52) {
            View.Yaw=FMath::FixedTurn(View.Yaw,Time<6.08?71.:Time<6.4?119.:87.,Dt*83);
            Player.Facing=Dir(View.Vector());
        }
        // Once the rack is clear, aim along the unblocked aisle.
        if(Time<4.86&&Held&&Held->GetMass()>43.) FirstLoadHeavy=true;
        if(Time>6.4||(Time>4.22&&FirstLoadHeavy)) {
            View.Pitch=FMath::FInterpConstantTo(View.Pitch,8.,Dt,48.);
            Player.Facing=Dir(View.Vector());
        }
        I.Lift=(Time>4.19&&Time<(FirstLoadHeavy?5.51:5.14))||(Time>6.36&&Time<7.56);
        // Throw the heavier load down the aisle. Drop the lighter one
        // with K. The order depends on which objects were within reach.
        I.Parry=FirstLoadHeavy?(Time>7.23&&Time<7.41):(Time>4.86&&Time<5.03);
        if(Frame%12==0) {
            auto Sight=Trace(P,P+Player.Facing*338,Player.Radius()*.89,Player.Body);
            auto* Blocker=Parts.Find(Sight.GetComponent());
            UE_LOG(LogTemp,Display,TEXT("Shop approach %.2f at %s. Obstacle %s at %.1f cm"),
                Time,*P.ToCompactString(),Blocker?*Blocker->Finish:*GetNameSafe(Sight.GetComponent()),Sight.Distance);
        }
    } else if(!FinalRun&&(Demo||Review||ProfileRun)) {
        I.Move=Time>1.3&&Time<3.25?Player.Facing:V::ZeroVector;
        I.Strike=(Time>1.75&&Time<2.6)||(Time>4&&Time<4.77)||(Time>6.1&&Time<6.9);
        I.Feed=Time>3.3&&Time<3.95;
        if(Time>2.14&&!Won) Locked=true;
    }
    if(!Defeat&&Stage<Leaving) MoveMimics(I,Dt);
    FInputFrame AI;
    if(!Won&&!Defeat&&Stage==Hunting) AI=RivalIntent(P,R,Dt);
    if(!Defeat&&Stage<Leaving) {
        const double MoveStart=FPlatformTime::Seconds();
        if(Counter.Turning()) {
            Move(Player,{},Dt);
            Move(Rival,{},Dt);
            TurnCounter(Dt,I.Brace);
        } else {
            HandleDebris(I,Dt);
            Move(Player,I,Dt);Move(Rival,AI,Dt);
            Attack(Player,Rival,Dt); Attack(Rival,Player,Dt);
        }
        if(Counter.CanLand(Time))
            Counter.ApproachSpin=Rival.Body->GetPhysicsAngularVelocityInRadians().Z;
        const double ContactStart=FPlatformTime::Seconds();
        ProcessContacts(Dt);
        StepCanvas(Dt);
        const double SpillStart=FPlatformTime::Seconds();
        ShiftStock(Dt);
        const double PeopleStart=FPlatformTime::Seconds();
        if(Stress) {
            Cost.Decisions+=MoveStart-TickStart-(FluidEnd-FluidStart);
            Cost.Move+=ContactStart-MoveStart;
            Cost.Contact+=PeopleStart-ContactStart;
            Cost.Stock+=PeopleStart-SpillStart;
        }
        Eat(Player,Rival,Dt,I.Move);if(!Won) Eat(Rival,Player,Dt);
        Scavenge(Dt);
        Traffic(Dt);
        People(Dt);
        if(Stress||CrowdRun) Cost.Crowd+=FPlatformTime::Seconds()-PeopleStart;
    }
    const double LifeStart=FPlatformTime::Seconds();
    ShowGraft();
    Wildlife(Dt);
    Cycle(Dt);
    PresentationDt=Dt;
    const double AtmosphereStart=FPlatformTime::Seconds();
    if(Stress) Cost.Ambient+=AtmosphereStart-LifeStart;
    Weather(Dt);
    if(Filth) Filth->Step(Dt);
    if(Stress) Cost.Weather+=FPlatformTime::Seconds()-AtmosphereStart;
    NoticeTime-=Dt; Shake=FMath::Max(0.f,Shake-Dt);
    FeelBreak();
    if(!ReadOnly&&Time-LastSave>=15) Save();
    if(Frame%90==0||Frame==49) UE_LOG(LogTemp,Display,TEXT("Rival %s at %s. Capture %.2f"),*Opponent,*R.ToCompactString(),Player.Capture);
    if(Frame%90==0) UE_LOG(LogTemp,Display,TEXT("Street frame %d t %.2f mass %.2f vs %.2f position %s parts %d"),Frame,Time,Player.Mass,Rival.Mass,*P.ToCompactString(),Parts.Num());
    if(Stress) {
        Cost.PhysicsBegin=FPlatformTime::Seconds();
        Cost.Tick+=Cost.PhysicsBegin-TickStart;Cost.Frames++;
        if(Frame%60==0) {
            int32 Dynamic=0,Awake=0,Plates=0,Boxes=0,Sections=0;
            struct FActivity { int32 Live=0,Slow=0,Small=0; };
            TMap<FString,FActivity> Activity;
            for(const auto& [Object,Part]:Parts) if(Object->IsSimulatingPhysics()) {
                Dynamic++;
                if(Object->IsAnyRigidBodyAwake()) {
                    Awake++;
                    auto& Group=Activity.FindOrAdd(Part.Finish.StartsWith(TEXT("stock"))?FString(TEXT("shelf goods")):Part.Finish);
                    Group.Live++;
                    Group.Small+=Part.ContactMass>0.&&Part.ContactMass<5.;
                    Group.Slow+=Object->GetPhysicsLinearVelocity().SizeSquared()<100.&&
                        Object->GetPhysicsAngularVelocityInRadians().SizeSquared()<.04;
                }
                Plates+=Part.Finish==TEXT("cement")&&Part.Size.X<30;
                Boxes+=Part.Outline.Num()==4&&FMath::Abs(Part.Area()-Part.Size.Y*Part.Size.Z)<.001;
                if(auto* Geo=Cast<Skin>(Object)) Sections+=Geo->GetNumSections();
            }
            UE_LOG(LogTemp,Display,TEXT("Street load %d simulated, %d active, %d concrete plates, %d rectangular pieces, %d procedural sections"),
                Dynamic,Awake,Plates,Boxes,Sections);
            for(const auto& [Finish,Group]:Activity) if(Group.Live>=12)
                UE_LOG(LogTemp,Display,TEXT("Active material %s bodies %d small %d slow %d"),
                    *Finish,Group.Live,Group.Small,Group.Slow);
        }
    }
    if(!Buffered&&(Demo||Recording())&&!RouteProfile&&FApp::CanEverRender()) {
        int Shot=Frame-48;
        if(Recording() || Shot==24 || Shot==70 || Shot==130 || Shot==191) {
            FString Folder=ReviewFolder();
            IFileManager::Get().MakeDirectory(*Folder,true);
            FScreenshotRequest::RequestScreenshot(Folder/FString::Printf(TEXT("%04d.png"),Shot),true,false);
        }
        if(Demo&&!Review&&Shot>=216) UKismetSystemLibrary::QuitGame(World,PC,EQuitPreference::Quit,false);
    }
}

void FStreet::Present()
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_Present);
    const float Dt=PresentationDt;
    PresentationDt=0;
    if(Dt<=0||Switching||Menu||Stage>=Leaving) return;
    const double Begin=FPlatformTime::Seconds();
    const V PriorBody=Player.Previous;
    if(!Defeat) {
        // Chaos has already stopped the thrown body. Resolve the slam
        // before posing it, while the last visible pose still describes
        // the approach. Waiting for the next input tick let the chest
        // bounce away from the hull before it took any of the load.
        float ApproachTime=0;
        if(Counter.CanLand(Time)) {
            for(int i=0;i<Contacts.Num();++i) {
                const FContact Contact=Contacts[i];
                if(Contact.Object!=Rival.Body||!IsValid(Contact.Hit.GetComponent())) continue;
                if(!CounterImpact(Contact,Dt,ApproachTime)) continue;
                // The slamming fighter spent this collision. Preserve
                // the reciprocal event for the vehicle or loose wall.
                for(int j=Contacts.Num()-1;j>=i;--j) if(Contacts[j].Object==Rival.Body)
                    Contacts.RemoveAt(j,1,EAllowShrinking::No);
                break;
            }
        }
        float PlayerApproach=0.f,ScoutApproach=0.f;
        FinishStroke(Player,Rival,PlayerApproach);
        FinishStroke(Rival,Player,ApproachTime);
        if(Scout.Body) FinishStroke(Scout,Player,ScoutApproach);
        // Post-physics hits can also create fresh cuts. Pose them
        // before any attachment reads their vertices for this frame.
        RelaxTissue(Dt);
        LoadSteel(Dt);
        ReadReceivers();
        SettleDebris(Dt);
        // Resolve the struck skin before placing the other animal's
        // wrist. Impact can advect the target by a whole pad in a step.
        const bool Follow=Counter.Turning()||(Player.DrivingStroke()&&Player.Receiver.Get()==Rival.Body);
        if(Scout.Body&&ScoutAge>0.f) Animate(Scout,Dt,ScoutApproach);
        Animate(Follow?Rival:Player,Dt,Follow?ApproachTime:PlayerApproach);
        Animate(Follow?Player:Rival,Dt,Follow?PlayerApproach:ApproachTime);
        PlaceGrip(Dt);
        if(Frame>=48&&Player.UsesPads()&&InspectLimbTravel()) AuditPadTravel();
        for(auto& Flood:Bursts) Flood.DrawContacts(*this);
        if(Review&&MasonryRun&&Frame%3==0) {
            for(const auto& [Object,Stone]:Parts) {
                if(Stone.Kind!=FPart::Loose||Stone.Finish!=TEXT("brick")||Stone.Outline.IsEmpty()) continue;
                const V Out=Stone.Angle.Vector();
                const V Travel=Object->GetComponentLocation()-Stone.Center;
                const V Speed=Object->GetPhysicsLinearVelocity();
                UE_LOG(LogTemp,Display,TEXT("Course travel %.3f mass %.2f facing %d bed %.1f out %.1f drop %.1f normal %.1f slide %.1f"),
                    Time,Stone.Kilograms(),int(!Stone.Facing.IsEmpty()),Stone.Size.X,Travel|Out,-Travel.Z,Speed|Out,
                    V::VectorPlaneProject(Speed,Out).Size());
            }
        }
        if(Review&&Player.Flexor.Palm>.01&&Player.Tendon->IsVisible()) {
            const auto& Data=LoadScan(Player.Anatomy)[0];
            const auto& Rows=Player.Tendon->GetProcMeshSection(0)->ProcVertexBuffer;
            const int N=Data.Rims[0].Num();
            double Narrow=DBL_MAX;
            for(int i=FSkinStrip::Forearm/3;i<FSkinStrip::Forearm;++i) {
                V Twice=V::ZeroVector;
                for(int j=0;j<N;++j) Twice+=Rows[i*N+j].Position^Rows[i*N+(j+1)%N].Position;
                Narrow=FMath::Min(Narrow,FMath::Sqrt(Twice.Size()/(2.*PI)));
            }
            UE_LOG(LogTemp,Display,TEXT("Palm %.3f grip %d span %.1f cm narrow %.1f cm volume %.4f"),
                Time,Held?1:0,V::Distance(Player.Flexor.At(0),Player.Flexor.At(1)),Narrow,Player.ArmVolume/Data.RestVolume);
        }
        BrushPast(Player);
        BrushPast(Rival);
        RoadLight();
        // Use the rendered skin for film measurements. A valid ankle
        // target by itself cannot tell us whether the sole is hovering.
        if(Review&&Frame>=49&&Player.UsesPads()&&(Player.Swing>0||Counter.Turning())&&!Player.Pose.IsEmpty()) {
            const auto& Data=LoadScan(Player.Anatomy)[0];
            const auto& WorldPose=Player.Hide->GetComponentTransform();
            double Gap[]={999.,999.,999.,999.};
            for(int i=0;i<Data.P.Num();++i) if(Data.P[i].Z<.14) {
                const int Leg=Data.Bones[i].R/3-1;
                if(Leg<0||Leg>=4) continue;
                V P=WorldPose.TransformPosition(Player.Pose[i]);
                Gap[Leg]=FMath::Min(Gap[Leg],P.Z);
            }
            for(int i=0;i<4;i++) {
                V Origin=Player.Feet[i+6];
                const auto Ground=Trace(Origin+Up*Player.Radius(),Origin-Up*Player.Radius()*2.,1,Player.Body,Rival.Body);
                Gap[i]=Ground.bBlockingHit?Gap[i]-Ground.ImpactPoint.Z:999.;
            }
            UE_LOG(LogTemp,Display,TEXT("Ankle slice %d diameters %.2f and %.2f cm"),Frame-48,
                Data.AnkleDiameter(Player.Pose,2)*Player.FreeRadius(),Data.AnkleDiameter(Player.Pose,3)*Player.FreeRadius());
            UE_LOG(LogTemp,Display,TEXT("Strike support %d speed %.1f, %d planted, sole clearance cm %.1f %.1f %.1f %.1f"),
                Frame-48,Player.Body->GetPhysicsLinearVelocity().Size2D(),Player.Plants.Num(),Gap[0],Gap[1],Gap[2],Gap[3]);
        }
        if(Review&&!Demolition&&Frame>=49&&Player.UsesPads()&&!Player.Pose.IsEmpty()) {
            const auto& Data=LoadScan(Player.Anatomy)[0];
            double Bulk[4]{};
            for(int i=0;i<4;i++) if(!(Player.Severed&(1<<i)))
                Bulk[i]=Data.PadBulk(Player.Pose,i)/Data.PadBulk(Data.P,i);
            UE_LOG(LogTemp,Display,TEXT("Foot bulk %d mask %d cut %d ratios %.3f %.3f %.3f %.3f"),
                Frame-48,int(Player.SupportMask>>6),int(Player.Severed),Bulk[0],Bulk[1],Bulk[2],Bulk[3]);
        }
        if(Review&&Demolition&&Frame%4==0&&Player.UsesPads()&&!Player.Pose.IsEmpty()) {
            const auto& Data=LoadScan(Player.Anatomy)[0];
            const auto& Transform=Player.Hide->GetComponentTransform();
            const auto Bulk=Player.MeasureBulk(Data);
            UE_LOG(LogTemp,Display,TEXT("Displaced %.2f bulk %.4f trapped %d squeeze %.3f radius %.1f rest %.1f"),
                Time,Bulk.Total/Data.RestVolume,int(Player.Trapped),Player.Squeeze,Player.Radius(),Player.FreeRadius());
            if(Player.ArmVolume>0.) UE_LOG(LogTemp,Display,TEXT("Elbow reserve %.2f assigned %.6f limb %.6f torso %.6f"),
                Time,Player.ArmVolume/Data.RestVolume,Bulk.Arm/Data.RestVolume,(Bulk.Total-Bulk.Arm)/Data.RestVolume);
            for(int i=0;i<4;i++) if(!(Player.Severed&(1<<i))) {
                const double Width=Data.AnkleDiameter(Player.Pose,i);
                const double Base=Data.AnkleDiameter(Data.P,i);
                UE_LOG(LogTemp,Display,TEXT("Leg section %.2f foot %d width %.2f ratio %.3f loaded %d"),
                    Time,i,Width*Player.FreeRadius(),Width/FMath::Max(.0001,Base),int(Player.Pads[i].Support.IsValid()));
            }
            double Sole[4]={999.,999.,999.,999.},Gap[4]={-1.,-1.,-1.,-1.};
            V Low[4]{};
            for(int i=0;i<Data.P.Num();i++) {
                const int Bone=Data.Bones[i].R;
                if(Data.P[i].Z>=.18||!Bone||Bone>12||Bone%3) continue;
                const int Leg=Bone/3-1;
                const V At=Transform.TransformPosition(Player.Pose[i]);
                if(At.Z<Sole[Leg]) {Low[Leg]=At;Sole[Leg]=At.Z;}
            }
            for(int i=0;i<4;i++) if(auto* Support=Player.Pads[i].Support.Get()) {
                V Surface;
                if(auto* FloorBody=Support->GetBodyInstance(NAME_None,true,Player.Pads[i].Instance))
                    Gap[i]=FloorBody->GetDistanceToBody(Low[i],Surface);
            }
            if(Player.Squeeze>.5f) for(const auto& Leg:Player.Plants) {
                if(Leg.Index<6||Leg.Index>7) continue;
                const int Index=Leg.Index-6;
                const auto& Paw=Player.Pads[Index];
                auto* Floor=Paw.Support.Get();
                FTransform Surface;
                if(!AttachmentFrame(Floor,Paw.Instance,Surface)) continue;
                const V AnchorPoint=Surface.TransformPosition(Paw.Local);
                const V FootLocal=Surface.InverseTransformVectorNoScale(AnchorPoint-Surface.GetLocation());
                const V ToCore=Surface.InverseTransformVectorNoScale(Player.Pos()-AnchorPoint);
                const V Front=Surface.InverseTransformVectorNoScale(Player.Facing);
                const double Push=Player.Support(Leg,Player.LastSpeed);
                UE_LOG(LogTemp,Display,TEXT("Forepaw %.2f side %d base %u.%d point %s core %s ahead %.1f load %.2f"),
                    Time,Index,Floor->GetUniqueID(),Paw.Instance,*FootLocal.ToCompactString(),*ToCore.ToCompactString(),
                    -(ToCore|Front),Push/Tune.Gravity);
            }
            UE_LOG(LogTemp,Display,TEXT("Tread %.2f root %.1f speed %.0f mask %d sole %.1f %.1f %.1f %.1f gap %.1f %.1f %.1f %.1f"),
                Time,Player.Pos().Z,Player.LastSpeed.Size2D(),int(Player.SupportMask>>6),Sole[0],Sole[1],Sole[2],Sole[3],
                Gap[0],Gap[1],Gap[2],Gap[3]);
        }
        if(FormsRun&&Frame%12==0&&!Player.Pose.IsEmpty()&&Player.Hide->IsVisible()) {
            UE_LOG(LogTemp,Display,TEXT("Active mantle %s, %d vertices, %d tendons, %d load points, speed %.1f, height %.1f"),
                *Player.Anatomy,Player.Pose.Num(),Player.LimbState.Num(),Player.Plants.Num(),Player.Body->GetPhysicsLinearVelocity().Size2D(),Player.Pos().Z);
        }
    }
    const double CameraStart=FPlatformTime::Seconds();
    const V OldCamera=Camera;
    const Rot OldLens=Lens;
    CameraStep(Dt,Player.Pos()-PriorBody);
    if(TitanRun&&Frame%12==0) UE_LOG(LogTemp,Display,TEXT("City camera %.2f radius %.1f back %.1f elevation %.1f orbit %d"),
        Time,Player.Radius(),V::Dist(Camera,Player.Pos()),Camera.Z-Player.Pos().Z,int(Orbit()));
    // Foliage tracks the body through orbit, lock-on, and director
    // transitions. Update once for the published pose in all modes.
    UpdateLeafSight(Dt);
    if(MasonryRun&&BreachAt>=0&&Frame%6==0) {
        // Look along the player's actual line of sight. A broken plug
        // or a section of backing can remain wedged between the jambs.
        const V Ray=(BreachPoint-Camera).GetSafeNormal();
        for(double Level:{-24.,0.,24.}) {
            const V Mark=BreachPoint+Up*Level;
            const auto Stop=Trace(Camera,Mark+(Mark-Camera).GetSafeNormal()*780.,0.,Player.Body);
            const auto* Piece=Parts.Find(Stop.GetComponent());
            const double Gap=Stop.bBlockingHit?(Stop.ImpactPoint-Mark)|Ray:780.;
            UE_LOG(LogTemp,Display,TEXT("Breach depth %.3f level %.0f cm past %.1f plane %s kind %d kg %.2f at %s"),
                Time,Level,Gap,Piece?*Piece->Finish:*GetNameSafe(Stop.GetComponent()),Piece?int(Piece->Kind):-1,
                Piece?Piece->Kilograms():0.,*Stop.ImpactPoint.ToCompactString());
        }
        double Outside=0.,Inside=0.,Grounded=0.,Still=0.;
        int Stones=0,InSight=0;
        for(auto& [M,Part]:Parts) {
            if(Part.Kind!=FPart::Loose||Part.Finish!=TEXT("brick")||V::DistSquared(Part.Center,BreachPoint)>210.*210.) continue;
            const V Now=M->GetComponentLocation();
            const auto Kg=Part.Kilograms();
            if(((Now-BreachPoint)|Flat(Ray))<0.) Outside+=Kg; else Inside+=Kg;
            if(Now.Z<90.) Grounded+=Kg;
            if(M->GetPhysicsLinearVelocity().SizeSquared()<64.) Still+=Kg;
            ++Stones;
            if(Trace(Camera,Now,0.).GetComponent()==M) ++InSight;
        }
        if(Stones) UE_LOG(LogTemp,Display,TEXT("Breach stone %.3f count %d visible %d inside %.2f outside %.2f ground %.2f resting %.2f"),
            Time,Stones,InSight,Inside,Outside,Grounded,Still);
    }
    if(Review&&Frame>49) {
        if(!Demolition) for(auto* Fighter:{&Player,&Rival}) {
            if(!Fighter->Tendon->IsVisible()||
               (Fighter->Swing<=0&&Fighter->Parry<=0&&!Counter.Turning()&&Fighter->Recovery<=0)) continue;
            const auto Fold=Fighter->TestForearm(LoadScan(Fighter->Anatomy)[0].Rims[0].Num());
            UE_LOG(LogTemp,Display,TEXT("Loaded muscle %s %.2f inward faces %d of %d"),
                *Fighter->Anatomy,Time,Fold.X,Fold.Y);
            if(Fighter==&Player&&Fighter->Flexor.Palm>0.) {
                const auto& Rim=LoadScan(Fighter->Anatomy)[0].Rims[0];
                const auto& X=Fighter->Hide->GetComponentTransform();
                const V ShoulderAt=Fighter->Socket(Rim);
                V Normal=V::ZeroVector;
                for(int j=0;j<Rim.Num();++j)
                    Normal+=(X.TransformPosition(Fighter->Pose[Rim[j]])-ShoulderAt)^
                            (X.TransformPosition(Fighter->Pose[Rim[(j+1)%Rim.Num()]])-ShoulderAt);
                double Narrow=DBL_MAX,Wide=-DBL_MAX,Lip=0.,Minimum=DBL_MAX;
                const V Direction=Normal.GetSafeNormal();
                for(int j=0;j<Rim.Num();++j) {
                    const V A=X.TransformPosition(Fighter->Pose[Rim[j]])-ShoulderAt;
                    const V B=X.TransformPosition(Fighter->Pose[Rim[(j+1)%Rim.Num()]])-ShoulderAt;
                    const double RadiusAt=V::VectorPlaneProject(A,Direction).Size();
                    Narrow=FMath::Min(Narrow,RadiusAt);
                    Wide=FMath::Max(Wide,RadiusAt);
                    Lip=FMath::Max(Lip,FMath::Abs(Direction|A));
                    Minimum=FMath::Min(Minimum,Direction|(A^B));
                }
                UE_LOG(LogTemp,Display,TEXT("Socket ellipse %.3f radius %.2f %.2f depth %.2f segment %.3f direction %s"),
                    Time,Narrow,Wide,Lip,Minimum,*Direction.ToCompactString());
                const V Reach=Fighter->Pos()+Fighter->RetractFrom-ShoulderAt;
                const V End=Fighter->Flexor.At(1.)-ShoulderAt;
                UE_LOG(LogTemp,Display,TEXT("Arm recovery %.3f yaw %.1f axis %.1f reach %.1f depth %.1f true %.1f depth %.1f palm %.2f digits %d"),
                    Time,Fighter->Facing.Rotation().Yaw,Normal.Rotation().Yaw,Reach.Size(),Reach|Normal.GetSafeNormal(),
                    End.Size(),End|Normal.GetSafeNormal(),Fighter->Flexor.Palm,int(Fighter->Tendon->IsMeshSectionVisible(2)));
            }
        }
        if(Frame%2==0) {
            if(auto* Object=Held?Held:ReleaseView.Follow(Time)) {
                const V Package=Object->Bounds.Origin;
                const auto Hit=Trace(Camera,Package,0,Player.Body);
                const V Relative=Lens.UnrotateVector(Package-Camera);
                const double Reach=FMath::Max(1.,Relative.X);
                const double Clear=V::Distance(Player.Pos()+Up*37.,FMath::ClosestPointOnSegment(Player.Pos()+Up*37.,Camera,Package));
                UE_LOG(LogTemp,Display,TEXT("Object at %.2f grip %d view %.2f %.2f clearance %.0f blocked %d travel %.0f velocity %.0f"),
                    Time,Held?1:0,Relative.Y/Reach,Relative.Z/Reach,Clear,Hit.bBlockingHit&&Hit.GetComponent()!=Object?1:0,
                    Held?0.:V::Distance(ReleaseView.Origin,Object->GetComponentLocation()),Object->GetPhysicsLinearVelocity().Size());
            }
        }
        if(Rival.Body&&Rival.Mass>0&&V::DistSquared(Camera,Rival.Pos())<550.*550.) {
            const V Near=Rival.Pos()+Up*(Rival.Radius()*.32);
            const double Gap=V::Distance(Camera,Near)-Rival.Radius();
            UE_LOG(LogTemp,Display,TEXT("Passing camera %.2f rival clearance %.1f, body %s, eye %s"),
                Time,Gap,*Rival.Pos().ToCompactString(),*Camera.ToCompactString());
        }
        double StepDistance=V::Dist(Camera,OldCamera);
        double Yaw=FMath::Abs(FMath::FindDeltaAngleDegrees(Lens.Yaw,OldLens.Yaw));
        UE_LOG(LogTemp,Display,TEXT("Lens motion %d time %.3f pitch %.3f yaw %.3f boom %.1f"),
            Frame,Time,Lens.Pitch,Lens.Yaw,V::Distance(Player.Pos(),Camera));
        if(StepDistance>121.||Yaw>16.)
            UE_LOG(LogTemp,Display,TEXT("Camera transition at %.2f moved %.0f cm, %.1f degrees, from %s to %s body %s"),
                Time,StepDistance,Yaw,*OldCamera.ToCompactString(),*Camera.ToCompactString(),*Player.Pos().ToCompactString());
    }
    if(Stress&&Cost.PhysicsBegin>0.) {
        const double Finish=FPlatformTime::Seconds();
        Cost.Skinning+=CameraStart-Begin;
        Cost.Camera+=Finish-CameraStart;
        Cost.Tick+=Finish-Begin;
        Cost.Solve+=Begin-Cost.PhysicsBegin;
    }
}

int FStreet::FollowPedestrian()
{
    static const int FollowId=[]() {
        int32 Id=INDEX_NONE;
        FParse::Value(FCommandLine::Get(),TEXT("StreetObserve="),Id);
        return Id;
    }();
    return FollowId;
}

// The camera still follows the squeezed core when the slab unloads
// for a step. Keep the same subject through the exterior handoff.
static constexpr double FallDescentTime=3.54;
static bool FollowFallCore(const FStreet& S)
{
    return S.OutsideFall&&(S.Player.Trapped||S.Player.Squeeze>.22f);
}

void FStreet::UpdateLeafSight(float Dt)
{
    const V LeafFocus=Player.Pos();
    const bool ScoutView=WatchingScout();
    const auto& Foe=ScoutView?Scout:Rival;
    // Close the old cone in place when switching targets. Never sweep a
    // clearing across the tree or follow an unseen scout around a corner.
    const bool Follow=Targeting()&&!Defeat&&IsValid(Foe.Body)&&(!ScoutView||OutOfSight<=0.f)&&
        (LeafWeight==0.f||LeafScout==ScoutView);
    LeafWeight=FMath::FInterpConstantTo(LeafWeight,Follow?1.f:0.f,Dt,7.f);
    FLinearColor LeafOpponent=FLinearColor::Transparent;
    if(Follow) {
        LeafScout=ScoutView;
        const V At=TrackedPosition();
        // The full-density centre covers one radius and the dither
        // runs out at two. Keep the same upper bound as the player.
        LeafOpponent=FLinearColor(At.X,At.Y,At.Z,FMath::Min(Foe.Radius()/.86f,250.f));
    }
    for(const TCHAR* Leaf:{TEXT("leafLime"),TEXT("leafElm"),TEXT("leafOchre")}) {
        if(auto* LeafMaterial=Materials.Find(Leaf)) {
            (*LeafMaterial)->SetVectorParameterValue(TEXT("Subject"),FLinearColor(LeafFocus.X,LeafFocus.Y,LeafFocus.Z));
            (*LeafMaterial)->SetScalarParameterValue(TEXT("Span"),FMath::Min(2.2*Player.Radius(),250.));
            if(Follow) (*LeafMaterial)->SetVectorParameterValue(TEXT("LockBody"),LeafOpponent);
            (*LeafMaterial)->SetScalarParameterValue(TEXT("LockWeight"),LeafWeight);
        }
    }
}

// Project both the current silhouette and its short approach
// in one pass. A dangling hand or an unplanted heel can pass
// well below the support points during a throw.
static V BodyPitchLimits(const FCreature& Body,V Travel,V Camera,V Heading,double VerticalRoom,V Vertical=Up) {
    double Low=DBL_MAX,Next=DBL_MAX,Top=-DBL_MAX;
    for(auto* SurfaceBody:{Body.Hide,Body.Tendon}) {
        if(!SurfaceBody||!SurfaceBody->IsVisible()) continue;
        const auto* SkinData=SurfaceBody->GetProcMeshSection(0);
        if(!SkinData) continue;
        const auto& X=SurfaceBody->GetComponentTransform();
        const V EyeLocal=X.InverseTransformPosition(Camera);
        const V Ahead=X.InverseTransformVectorNoScale(Heading)*X.GetScale3D();
        const V High=X.InverseTransformVectorNoScale(Vertical)*X.GetScale3D();
        const double Delta=Travel|Heading,Climb=Travel|Vertical;
        for(const auto& Vertex:SkinData->ProcVertexBuffer) {
            const V Ray=Vertex.Position-EyeLocal;
            const double D=Ray|Ahead,Z=Ray|High;
            const double Slope=Z/FMath::Max(.01,D);
            Low=FMath::Min(Low,Slope);
            Top=FMath::Max(Top,Slope);
            Next=FMath::Min(Next,(Z+Climb)/FMath::Max(.01,D+Delta));
        }
    }
    return V(FMath::RadiansToDegrees(FMath::Atan(Low))+VerticalRoom,
             FMath::RadiansToDegrees(FMath::Atan(Next))+VerticalRoom,
             FMath::RadiansToDegrees(FMath::Atan(Top))-VerticalRoom);
}

void FStreet::CameraStep(float Dt,V BodyStep)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_CameraStep);
    // Inspect an existing pedestrian during the input replay, with
    // normal steering, contact, animation, lighting and physics.
    if(Review) {
        const int FollowId=FollowPedestrian();
        if(Crowd.IsValidIndex(FollowId)) {
            const auto& Person=Crowd[FollowId];
            const V At=Person.Bones.IsEmpty()?Person.Body->GetComponentLocation():Person.Bones[0]->GetComponentLocation();
            const V Moving=Person.Heading;
            V Aim=At+Up*4.;
            // The navigation capsule steps onto a kerb instantly. Keep
            // the lens level while the visible body climbs by degrees.
            if(Frame>1&&!Person.Down) {
                const double Previous=(Camera+Lens.Vector()*V::Distance(Camera,Aim)).Z;
                Aim.Z=FMath::FInterpTo(Previous,Aim.Z,Dt,3.8);
            }
            // At the kerb, observe from the roadway. A side that
            // follows the runner's heading can swing through the shop
            // as the runner shoulders past someone or turns to brace.
            const double StreetX=At.X-FMath::RoundToDouble(At.X/CityBlockCm)*CityBlockCm;
            const double StreetY=At.Y-FMath::RoundToDouble(At.Y/CityBlockCm)*CityBlockCm;
            const double ToEdge=FMath::Min(FMath::Abs(StreetX),FMath::Abs(StreetY));
            const double Edge=FMath::SmoothStep(383.,548.,ToEdge);
            const V RoadSide=FMath::Abs(StreetX)<FMath::Abs(StreetY)?
                -V::ForwardVector*FMath::Sign(StreetX):-V::RightVector*FMath::Sign(StreetY);
            const V PavementEye=RoadSide*205.-Dir(V(StreetX,StreetY,0.))*82.+Up*79.;
            // When two pedestrians cross, keep depth between the lens
            // and the nearer shoulder. Ease to a three-quarter view
            // before contact instead of jumping to an overhead angle.
            const V Profile=(Up^Moving)*226.+Moving*138.+Up*13.;
            double Neighbour=0.;
            double Crossing=0.;
            V Across=V::ZeroVector;
            for(const auto& Ped:Crowd) {
                if(&Ped==&Person||Ped.Down||Ped.Escaped) continue;
                const V Delta=Flat(Ped.Body->GetComponentLocation()-At);
                const V Relative=Ped.Heading*Ped.Speed-Moving*Person.Speed;
                const double When=FMath::Clamp(-(Delta|Relative)/FMath::Max(1.,Relative.SizeSquared()),.0,.69);
                // A second runner can move parallel to the subject
                // directly through the lens without approaching them.
                // Look ahead along the actual line of sight as well.
                const V Screen=Flat(Profile);
                const V Next=Delta+Relative*.29;
                const V Ray=Screen*FMath::Clamp((Next|Screen)/Screen.SizeSquared(),.0,1.);
                const double Cross=1.-FMath::SmoothStep(41.,135.,(Next-Ray).Size());
                const double Close=(1.-FMath::SmoothStep(65.,158.,(Delta+Relative*When).Size()))*
                    (1.-FMath::SmoothStep(258.,368.,Delta.Size()));
                Neighbour=FMath::Max(Neighbour,FMath::Max(Close,Cross));
                // Looking straight down the approach hides the hand
                // behind the nearer torso. Find the side of the line
                // between the two pedestrians nearest the current boom.
                const double Intersect=Close*FMath::SmoothStep(132.,274.,Relative.Size2D());
                if(Intersect>Crossing&&Delta.SizeSquared()>1.) {
                    const V Axis=Dir(Up^Delta);
                    const V PriorAxis=Frame>1?Flat(Camera-At):Screen;
                    Across=(PriorAxis|Axis)>=0.?Axis:-Axis;
                    Crossing=Intersect;
                }
            }
            const V Pair=(Up^Moving)*122.+Moving*264.+Up*71.;
            // Blend directions on the orbit. A straight interpolation
            // between opposing views passes through the subject and
            // forces a sudden top-down view even on an empty road.
            const V SideEye=FMath::Lerp(Profile,Pair,Neighbour);
            const double SideAngle=SideEye.Rotation().Yaw;
            const double BlendTurn=FMath::FindDeltaAngleDegrees(SideAngle,Across.Rotation().Yaw);
            const V RoadEye=Rot(0,SideAngle+BlendTurn*Crossing,0).Vector()*
                FMath::Lerp(SideEye.Size2D(),295.,Crossing)+Up*FMath::Lerp(SideEye.Z,56.,Crossing);
            // When the two views oppose each other, stay on the
            // same arc as the runner turns the corner.
            double Sweep=FMath::FindDeltaAngleDegrees(RoadEye.Rotation().Yaw,PavementEye.Rotation().Yaw);
            if(Frame>=2&&FMath::Abs(Sweep)>126.) {
                const double Previous=FMath::FindDeltaAngleDegrees(RoadEye.Rotation().Yaw,Lens.Yaw+180.);
                if(FMath::Abs(Previous)>17.&&Sweep*Previous<0.) Sweep-=360.*FMath::Sign(Sweep);
            }
            const V Boom=Dir(RoadEye).RotateAngleAxis(Edge*Sweep,Up)*FMath::Lerp(RoadEye.Size2D(),PavementEye.Size2D(),Edge);
            const V Eye=Aim+Boom+Up*FMath::Lerp(RoadEye.Z,PavementEye.Z,Edge);
            V Position=Person.Down?Camera:Eye;
            // Neighbouring pedestrians are the subjects of the shot.
            // Keep the lens outside the group as they pass each other.
            FCollisionQueryParams Sight;
            for(const auto& Ped:Crowd) {
                Sight.AddIgnoredComponent(Ped.Body);
                for(const auto* Bone:Ped.Bones) Sight.AddIgnoredComponent(Bone);
            }
            if(Frame>=2&&!Person.Down) {
                // Rotate around the subject. Sliding straight from the
                // rear view to the side cuts through the runner's back.
                // Start backing around a parked vehicle before it
                // reaches the lens. Keep the runner between us and
                // the street rather than cutting through the bonnet.
                V CameraArm=Eye-Aim;
                const V Probe=Aim+Flat(CameraArm)*.75;
                const double Lead=Person.Speed*.96;
                FHitResult Block;
                if(Lead>100.&&World->SweepSingleByChannel(Block,Probe,Probe+Lead*Moving,
                    FQuat::Identity,ECC_Visibility,FCollisionShape::MakeSphere(47.f),Sight)) {
                    const double Turn=FMath::FindDeltaAngleDegrees(CameraArm.Rotation().Yaw,(-Moving).Rotation().Yaw);
                    CameraArm=CameraArm.RotateAngleAxis(Turn*(1.-FMath::SmoothStep(.16,.98,double(Block.Time))),Up);
                }
                // A bystander can cross between camera and subject even
                // when the final view is clear. Stay on this side of
                // their silhouette until there is room to pass.
                double Wanted=CameraArm.Rotation().Yaw;
                for(const auto& Ped:Crowd) {
                    if(&Ped==&Person||Ped.Down||Ped.Escaped) continue;
                    const V Delta=Flat(Ped.Body->GetComponentLocation()-At);
                    const double Range=Delta.Size();
                    if(Range<1.||Range>CameraArm.Size2D()+42.) continue;
                    const double Limit=FMath::RadiansToDegrees(FMath::Asin(FMath::Min(.964,72./Range)));
                    const double Azimuth=Delta.Rotation().Yaw;
                    const double Gap=FMath::FindDeltaAngleDegrees(Azimuth,Lens.Yaw+180.);
                    const double Turn=FMath::FindDeltaAngleDegrees(Lens.Yaw+180.,Wanted);
                    if(FMath::Abs(Gap)<Limit+9.&&FMath::Sign(Gap)*(Gap+Turn)<Limit)
                        Wanted=Azimuth+FMath::Sign(Gap)*Limit;
                }
                const double Bearing=FMath::FixedTurn(Lens.Yaw+180.,Wanted,Dt*132.);
                const double Elevation=FMath::FInterpTo(Camera.Z,Eye.Z,Dt,6.);
                Position=Aim+Rot(0,Bearing,0).Vector()*V::Dist2D(Eye,Aim);
                Position.Z=Elevation;
            }
            auto Clear=[&](V Goal) {
                FHitResult Hit;
                World->SweepSingleByChannel(Hit,Aim,Goal,FQuat::Identity,ECC_Visibility,FCollisionShape::MakeSphere(14.f),Sight);
                return Hit.bBlockingHit&&!Hit.bStartPenetrating?Hit.Location:Goal;
            };
            const V Prior=Camera;
            Camera=Clear(Position);
            // At the trailing end of a vehicle the desired angle
            // can be clear while the camera's arc is still blocked.
            // Test the reachable arc before changing to a high view.
            if(Frame>=2&&!Person.Down&&V::Dist(Position,Camera)>4.) {
                double Space=V::Dist(Aim,Camera);
                for(double Step:{.0,-1.,1.}) {
                    const V Offset=Rot(0,Lens.Yaw+180.+Step*Dt*132.,0).Vector()*V::Dist2D(Aim,Position);
                    const V Candidate=Clear(Aim+Offset+Up*(Position.Z-Aim.Z));
                    const double Gap=V::Dist(Candidate,Aim);
                    if(Gap>Space+2.) {Camera=Candidate;Space=Gap;}
                }
            }
            // A ragdoll can lie against the sill. Its centre may
            // begin inside the wall probe. Check the reverse rays to
            // the actual head, chest and lower body from the lens.
            const V Head=Person.Bones.IsValidIndex(9)?Person.Bones[9]->GetComponentLocation():Aim+Up*57.;
            const V Legs=Person.Bones.IsValidIndex(9)?Person.Bones[2]->GetComponentLocation():Aim-Up*61.;
            auto Visible=[&](V Spot,V Subject) {
                FHitResult Hit;
                World->SweepSingleByChannel(Hit,Spot,Subject,FQuat::Identity,ECC_Visibility,FCollisionShape::MakeSphere(6.f),Sight);
                return !Hit.bBlockingHit||(!Hit.bStartPenetrating&&V::Dist(Hit.Location,Subject)<19.);
            };
            auto ViewQuality=[&](V Spot) {
                const double Gap=V::Distance(Aim,Spot);
                const double Elevation=(Spot.Z-Aim.Z)/FMath::Max(1.,Gap);
                return FMath::Min(257.,Gap)+FMath::Min(.49,Elevation)*66.-V::Distance(Prior,Spot)*.17
                    -Edge*V::Dist(Spot,Eye)*.24
                    -(!Visible(Spot,Aim)?400.:0.)-(!Visible(Spot,Head)?182.:0.)-(!Visible(Spot,Legs)?88.:0.);
            };
            double Quality=ViewQuality(Camera);
            // A large angular distance to the intended view is not
            // an obstruction. Let the orbit catch up if the runner
            // still fits and both head and chest remain visible.
            if(Frame>1&&(Person.Down||V::Dist(Aim,Camera)<174.||
                !Visible(Camera,Aim)||!Visible(Camera,Head))) {
                for(double Yaw:{0.,-47.,47.,-104.,104.,-135.,135.,180.}) {
                    const V High=Clear(Aim+Flat(Position-Aim).RotateAngleAxis(Yaw,Up)*.88+Up*134.);
                    const double Candidate=ViewQuality(High);
                    if(Candidate>Quality+13.) {Camera=High;Quality=Candidate;}
                }
            }
            Lens=(Aim-Camera).Rotation();
            UE_LOG(LogTemp,Display,TEXT("Observer %.3f id %d speed %.2f ankle %.2f %.2f shielding %.2f stumble %.2f down %d"),
                Time,FollowId,Person.Speed,Person.Plants[0].Z,Person.Plants[1].Z,Person.Cower,Person.Stumble,int(Person.Down));
            return;
        }
    }
    V P=Player.Pos(), Pivot=P+Up*(Player.Radius()*.92);
    if(!Orbit()&&(Stage==Landing||Stage==Feeding)) {
        const V Axis=Player.Facing;
        const double Size=Player.Radius();
        const double Follow=Stage==Landing?FMath::SmoothStep(.67,1.27,double(StageTime)):1.;
        V Focal=FMath::Lerp(FlockSite()+V(92,0,24),P+Axis*(33.+Size*.4)+Up*4,Follow);
        const double Emerge=1.-double(Player.HatchFold);
        const double Boom=Tune.HatchBoom/203.;
        V Eye=V(P.X,P.Y,0)-Axis*((73.+Size*1.67+Emerge*92.)*Boom)
            -(Up^Axis)*((74.+Size*1.94-Emerge*174.)*Boom)+Up*(15.+Size*1.46+Emerge*46.);
        if(Stage==Feeding) {
            // Let the first grip play in profile. The hatchling grows
            // across the sightline if the lens stays behind its back.
            const V Meal=Player.Grip.IsValid()?Player.Grip->GetComponentLocation():P+Axis*93.;
            const V Out=Dir(Meal-P);
            // Hold the profile while the legs open. Follow the first
            // planted step into the chase view as the meal finishes.
            const double Arc=Tune.HuntFrame*FMath::SmoothStep(.0,.74,double(StageTime))*
                FMath::SmoothStep(.0,.16,double(Player.HatchFold));
            const V Focus=P+(Meal-P).GetClampedToMaxSize(139.)*.39+Up*(Size*.21);
            const V SideEye=Focus+Out*(Size*.79)-(Up^Out)*((104.+Size*2.33)*Boom)+Up*(Size*.75+21.);
            const V Rear=Eye-Focal,ProfileArm=SideEye-Focus;
            const FQuat Orbit=FQuat::FindBetweenNormals(Rear.GetSafeNormal(),ProfileArm.GetSafeNormal());
            Focal=FMath::Lerp(Focal,Focus,Arc);
            Eye=Focal+FQuat::Slerp(FQuat::Identity,Orbit,Arc).RotateVector(Rear.GetSafeNormal())*
                FMath::Lerp(Rear.Size(),ProfileArm.Size(),Arc);
            const V Desired=FMath::VInterpTo(Camera,Eye,Dt,9);
            // The pivot also moves from the meal to the chest. Bound
            // the displayed sightline, including that change of pivot.
            Eye=Focal+StreetLens::FeedingArm(-Lens.Vector(),Desired-Focal,Dt);
            FHitResult Block;
            FCollisionQueryParams Sight;
            Sight.AddIgnoredComponent(Player.Body);
            if(Player.Grip.IsValid()) Sight.AddIgnoredComponent(Player.Grip.Get());
            if(World->SweepSingleByChannel(Block,Focal,Eye,FQuat::Identity,ECC_Visibility,
                FCollisionShape::MakeSphere(6.f),Sight)&&!Block.bStartPenetrating) Eye=Block.Location;
        }
        Camera=Stage==Feeding?Eye:FMath::VInterpTo(Camera,Eye,Dt,9);
        Lens=(Focal-Camera).Rotation();
        return;
    }
    const double Falling=Time-FallStart;
    // A torn leg can precede the upper storeys by several seconds.
    // Let the last street impact finish in the directed shot. FallUntil
    // already accounts for heavy aftershocks. Free look and an existing
    // crawl keep their close view even during a second collapse.
    // Once the descending eye is within the burial orbit, let the
    // actual overhead load decide the handover. Late impacts elsewhere
    // must not hold the camera against a solid slab for another second.
    // At expiry give the close orbit the incoming arm before clearing
    // OutsideFall. A rolling slab can delay the descent by a few strides.
    const bool Rolling=OutsideFall&&!Orbit()&&Falling<6.25&&Time<FallUntil&&V::Dist2D(P,FallCenter)<1900.&&
        V::DistSquared(P,Camera)>FMath::Square(StreetLens::BurialRange(Player.FreeRadius()));
    if(FallStart>=0&&Falling>=0.&&(Falling<6.25||OutsideFall)&&
       (BurialClip>0.||(!Rolling&&Falling>=4.2&&(Player.Trapped||Player.Squeeze>.22f||Overburden(Player))))&&BurialView(Dt)) {
        OutsideFall=false;
        return;
    }
    // Keep contact and the first motion of a failing support in the shot.
    // A shrunken core is already under the debris. Get clear immediately.
    // The highest courses can reach the road after the first floors
    // have already fallen. Keep the impact in view for the collapse
    // interval. Limit automatic framing through a chain of failures.
    const bool FallingHere=FallStart>=0&&Falling>=0.&&(Falling<4.2||(Time<FallUntil&&Falling<6.25))&&V::Dist2D(P,FallCenter)<1900;
    if(!FallingHere) OutsideFall=false;
    auto ShowFailure=[&]() {
            V Junction(FMath::RoundToDouble(FallCenter.X/CityBlockCm)*CityBlockCm,
                FMath::RoundToDouble(FallCenter.Y/CityBlockCm)*CityBlockCm,0);
            V Out=Dir(Junction-FallCenter);
            // Establish the scale against the street furniture. Follow
            // the bearing down into the impact and let the dust overtake
            // the eye. Lift only to clear a car or a crossing obstruction.
            const double Settle=FMath::SmoothStep(.69,FallDescentTime,Falling);
            // A slab can unload for several steps while the body
            // stays in its slit. Match the hold in BurialView.
            if(Settle>=1.&&FollowFallCore(*this)) {
                // Once the upper storeys are down, carry the street view
                // toward the trapped body from this side of the pile.
                // Bound travel in the street and change in apparent scale
                // near the body. The burial orbit can then inherit the arm.
                const V CoreAim=P+Up*(.11*Player.Radius());
                const V Arm=Camera-CoreAim;
                const double Follow=Dt*FMath::SmoothStep(FallDescentTime,4.2,Falling);
                const double Budget=2300.*Dt;
                const double EndRange=4.32*Player.FreeRadius();
                // Reserve the next body length in a closing lane. A
                // tumbling slab can reach the eye in the time it takes
                // to rise above it. Plan only to the end of the exterior
                // arm, so the load on the player cannot force this lift.
                const V LandingEye=CoreAim+Arm.GetSafeNormal()*EndRange;
                const double Guard=27.+FMath::Min(74.,Budget);
                const auto Ahead=Arm.Size()>EndRange+Guard?
                    Trace(Camera,LandingEye,Guard,Player.Body,Held):FHitResult();
                const bool Blocked=Ahead.bBlockingHit;
                Rot Elevation=Arm.Rotation();
                double EntryPitch=Blocked?59.:28.;
                // A clear path for the eye can still end above a slab.
                // Start lifting while the arm closes if the pavement
                // would stop the incoming section short of the chest.
                const double Chest=Player.Radius();
                const auto Inside=Trace(CoreAim,LandingEye,.43*Chest,Player.Body,Held);
                const auto* Slab=Parts.Find(Inside.GetComponent());
                if(Slab&&(Slab->Kind==FPart::Loose||Slab->Kind==FPart::FallingSpan)) {
                    const double Front=FMath::Max(1.03*Chest,double(Inside.Distance));
                    const double Handoff=FMath::Min(Arm.Size(),StreetLens::BurialRange(Player.FreeRadius()));
                    EntryPitch=FMath::Max(EntryPitch,StreetLens::FloorPitch(CoreAim.Z-BurialFloor()-6.,Front,Handoff));
                }
                const double Raise=EntryPitch>28.?FMath::Min(90.,double(Tune.OrbitSpeed)):22.;
                Elevation.Pitch+=FMath::Clamp(EntryPitch-Elevation.Pitch,-22.*Follow,Raise*Follow);
                const double Reach=FMath::Max(EndRange,Arm.Size()*FMath::Exp(-1.82*Follow));
                V Dolly=(Elevation.Vector()*Reach-Arm).GetClampedToMaxSize(Budget);
                // Keep one foreground depth of air in front of the
                // lens. Start sliding up a closing wall before the
                // small collision probe would let it fill the frame.
                if(Blocked&&Dolly.SizeSquared()>0.) {
                    const V N=Ahead.Normal;
                    const double Gap=Ahead.bStartPenetrating?Guard-Ahead.PenetrationDepth:
                        ((Camera-Ahead.Location)|N)+Guard;
                    auto* Face=Ahead.GetComponent();
                    const double Speed=Face&&Face->IsSimulatingPhysics()?
                        FMath::Max(0.,N|Face->GetPhysicsLinearVelocityAtPoint(Ahead.ImpactPoint)):0.;
                    const double Retreat=FMath::Min(Budget,150.+Speed*Dt-Gap);
                    if((Dolly|N)<Retreat) {
                        const V Slide=V::VectorPlaneProject(Dolly+Up*Dolly.Size(),N);
                        const double Spare=FMath::Sqrt(FMath::Max(0.,Budget*Budget-Retreat*Retreat));
                        Dolly=N*Retreat+Slide.GetClampedToMaxSize(Spare);
                    }
                }
                const auto Hit=Trace(Camera,Camera+Dolly,27.f,Player.Body,Held);
                if(!Hit.bBlockingHit) Camera+=Dolly;
                else {
                    // A rolling face can overtake the eye on every step.
                    // Clear any initial overlap, reserve its next normal
                    // travel and use the same remaining budget to slide.
                    const double Restore=Hit.bStartPenetrating?FMath::Min(Budget,double(Hit.PenetrationDepth)+2.):0.;
                    const V ClearEye=Camera+Hit.Normal*Restore;
                    if(!Hit.bStartPenetrating||!Trace(ClearEye,ClearEye+Hit.Normal,27.f,Player.Body,Held).bBlockingHit) {
                        auto* MovingFace=Hit.GetComponent();
                        const double Closing=MovingFace&&MovingFace->IsSimulatingPhysics()?
                            (Hit.Normal|MovingFace->GetPhysicsLinearVelocityAtPoint(Hit.ImpactPoint)):0.;
                        const double Lead=FMath::Clamp(Closing*Dt,0.,Budget-Restore);
                        const double Spare=FMath::Sqrt(FMath::Max(0.,Budget*Budget-FMath::Square(Restore+Lead)));
                        const V Slide=V::VectorPlaneProject(Dolly+Up*Dolly.Size(),Hit.Normal);
                        const V Path=Hit.Normal*Lead+Slide.GetClampedToMaxSize(FMath::Min(Spare,Dolly.Size()));
                        if(!Path.IsNearlyZero()&&!Trace(ClearEye,ClearEye+Path,27.f,Player.Body,Held).bBlockingHit)
                            Camera=ClearEye+Path;
                        else if(Hit.bStartPenetrating) Camera=ClearEye;
                        else Camera+=Dolly.GetSafeNormal()*FMath::Max(.0,double(Hit.Distance)-Lead-2.);
                    }
                }
                Lens=FMath::RInterpConstantTo(Lens,(CoreAim-Camera).Rotation(),Dt,Tune.OrbitSpeed);
                return;
            }
            const double Size=Cascade.Size2D();
            const V Subject=FallCenter+Up*FMath::Lerp(961.,325.,Settle);
            V Eye=Junction+Out*(425.+Size*.38)+(Up^Out)*(Settle*344.-148.)+
                Up*(Tune.CollapseHeight+.21*Size);
            const auto Stop=Trace(Eye+Up*616.,Eye,49.);
            if(Stop.bBlockingHit) Eye.Z=FMath::Max(Eye.Z,Stop.Location.Z+3.);
            const V Focus=FMath::Lerp(Subject,P+Up*128,Settle*.51)+Cascade*.56+Up*(Size*.19);
            if(!OutsideFall) {
                OutsideFall=true;
                Camera=Eye;Lens=(Focus-Camera).Rotation();
                if(auto* PC=World->GetFirstPlayerController();PC&&PC->PlayerCameraManager)
                    PC->PlayerCameraManager->SetGameCameraCutThisFrame();
            }
            else {
                Camera=FMath::VInterpTo(Camera,Eye,Dt,3.8f);
                Lens=FMath::RInterpTo(Lens,(Focus-Camera).Rotation(),Dt,4.6f);
            }
    };
    if(!Orbit()&&FallingHere&&(OutsideFall||Player.Radius()<61||Falling>=.47)) {
        ShowFailure();
        return;
    }
    // The slab can arrive during this very solver step. Test the solved
    // load before a collapsed boom sends the eye to the opposite side.
    if(Falling>=4.2&&(Player.Trapped||BurialClip>0||Falling<13.||Overburden(Player))&&BurialView(Dt)) return;
    // The wounded core and its predator share the same obstruction,
    // framing and orbit limits as a full-sized combatant. A short ray
    // ending at the other creature can put the eye inside its skin.
    const auto& Foe=WatchingScout()?Scout:Rival;
    const bool Closing=Foe.Body&&Foe.Mass>0&&V::Dist(P,Foe.Pos())<480.
        &&(Player.Radius()<61.||Foe.Capture>0.||Player.Capture>0.||Defeat);
    const bool Profile=Closing||(Locked&&(!Won||Scout.Body));
    const double RoomForBoth=!Orbit()&&Closing?FMath::Max(double(Player.Radius()),double(Foe.Radius())):Player.Radius();
    // Resolve the camera against the contact radius so squeezing does
    // not put a distant eye through a ceiling. Track actual limb growth
    // between meals without resetting the camera or the user's look.
    const double Adult=FMath::SmoothStep(37.,86.,RoomForBoth);
    const double Towering=StreetLens::CityScale(RoomForBoth);
    const double Back=ChaseRange(*this,RoomForBoth,Adult);
    if(Orbit()) {
        OrbitCamera(Dt,Back,BodyStep);
        return;
    }
    const double AngleUp=FMath::DegreesToRadians(-View.Pitch+Towering*FMath::Clamp(21.+View.Pitch*.43,0.,38.));
    const V Sightline=Dir(View.Vector())*FMath::Cos(AngleUp)-Up*FMath::Sin(AngleUp);
    V Goal=Pivot-Sightline*Back+(Up^Player.Facing)*(FMath::Lerp(47.,118.,Adult)+Towering*RoomForBoth*.88);
    // A small animal running directly away vanishes behind the haunch.
    // Slide across the shoulder before the boom sweep. Keep input and
    // strike direction independent of the pan, even at feeding distance.
    double HuntView=0.;
    V HuntTargetPoint=P;
    if(!Profile&&!SideView&&!Held&&HuntTarget.IsValid()&&Tune.HuntFrame>0.) {
        HuntTargetPoint=HuntTarget->GetComponentLocation();
        const V Offset=HuntTargetPoint-P;
        HuntView=Tune.HuntFrame*FMath::SmoothStep(.37,.84,Player.Facing|Dir(Offset))*
            (1.-FMath::SmoothStep(463.,894.,Offset.Size2D()))*
            (1.-FMath::SmoothStep(21.,41.,FMath::Abs(View.Pitch+14.)));
        // A straight run hides the meal immediately in front of the
        // chest. Orbit toward the loaded side in the last two strides.
        const double Capture=1.-FMath::SmoothStep(1.7,5.6,Offset.Size2D()/RoomForBoth);
        const bool DrawingMeal=Player.Grip.Get()==HuntTarget.Get();
        // Start clearing the leading foreleg when the strike lands.
        // Waiting for the first bite left less than one stride to pan.
        const auto* Meal=Parts.Find(HuntTarget.Get());
        const bool Down=DrawingMeal||(Meal&&Meal->Kind==FPart::Meat);
        const double Heave=Down?FMath::SmoothStep(.0,.63,double(Player.Feed)):0.;
        // The last bite is below the front shoulder, so look
        // diagonally into the fold as it closes on the meal.
        const double SideAngle=Down?FMath::Lerp(61.,95.,Heave):49.;
        const double Azimuth=FMath::DegreesToRadians(35.+SideAngle*Capture);
        const double Range=FMath::Lerp(Back,RoomForBoth*4.32,Capture);
        // Keep the meal in profile when a vehicle passes down one
        // side. Reserve the clearer shoulder before the lane sweep
        // has to push a low eye back behind the player's spine.
        const V Lateral=Up^Player.Facing;
        const double CurrentSide=Dir(Camera-P)|Lateral;
        auto Clearance=[&](double Side) {
            double Room=1.;
            const V Probe=Lateral*Side*Range;
            for(auto* Vehicle:Vehicles) {
                const auto& Car=Coachwork.FindChecked(Vehicle);
                const V From=Vehicle->GetComponentLocation()-P;
                if((From|Lateral)*Side<0.||Vehicle->Bounds.GetBox().Max.Z<P.Z+RoomForBoth) continue;
                const V Axis=Dir(Vehicle->GetForwardVector());
                const V Relative=Flat(Vehicle->GetPhysicsLinearVelocity()-Player.Body->GetPhysicsLinearVelocity());
                const V Drift=(Relative*2.08).GetClampedToMaxSize(2340.);
                for(double U:{0.,.25,.5,.75,1.}) {
                    const V At=From+Drift*U;
                    const double Gap=FMath::Abs(At|(Up^Axis))-Car.Extent.Y-FMath::Abs(Probe|(Up^Axis));
                    const double End=FMath::Abs(At|Axis)-Car.Extent.X-FMath::Abs(Probe|Axis);
                    Room=FMath::Min(Room,FMath::SmoothStep(42.,271.,FMath::Max(Gap,End)));
                }
            }
            return Room+.51*CurrentSide*Side;
        };
        const double HuntSide=Clearance(-1.)>Clearance(1.)?-1.:1.;
        const V Behind=Player.Facing*FMath::Cos(Azimuth)-Lateral*(HuntSide*FMath::Sin(Azimuth));
        const double Elevation=AngleUp-FMath::DegreesToRadians(3.8+(6.6-4.3*Heave)*Capture);
        const V Track=Pivot-Behind*(Range*FMath::Cos(Elevation))+Up*(Range*FMath::Sin(Elevation));
        Goal=FMath::Lerp(Goal,Track,HuntView);
    }
    // As the player lands from a high strike, keep the line from
    // the opening to the pavement clear of the returning shoulder.
    // Turning away immediately returns control to the normal orbit.
    const double Age=Time-BreachAt;
    double Follow=0.;
    if(Age>=0.&&Age<1.78&&!Profile&&!SideView&&!Held) {
        const V Offset=BreachPoint-P;
        Follow=FMath::SmoothStep(0.,.31,Age)*(1.-FMath::SmoothStep(1.29,1.78,Age))*
            FMath::SmoothStep(.52,.92,Dir(Offset)|Player.Facing)*(1.-FMath::SmoothStep(610.,1100.,Offset.Size2D()));
        const V Across=(Up^Player.Facing);
        V EyeAbove=P-Player.Facing*Back+Across*FMath::Min(428.,3.91*RoomForBoth)+Up*(RoomForBoth*2.85);
        // Keep the entire descending trajectory clear of street light
        // arms. The existing camera sweep checks the adjusted position.
        for(const auto& Light:Crossings) {
            if(!Light.Lamp||Light.Slots.IsEmpty()||V::DistSquared2D(Light.Base,P)>1120.*1120.) continue;
            const V Ray=Flat(EyeAbove-BreachPoint);
            const V Head=Flat(Light.Head()-BreachPoint);
            const double T=(Head|Ray)/FMath::Max(1.,Ray.SizeSquared());
            if(T<=.08||T>=1.) continue;
            const double Gap=V::Distance(Ray*T,Head);
            const V Side=Up^Dir(Ray);
            const double StreetSide=(Light.Outward|Side)>0.?1.:-1.;
            EyeAbove+=Side*StreetSide*(1.-FMath::SmoothStep(26.,142.,Gap))*FMath::Min(242.,89./T);
        }
        Goal=FMath::Lerp(Goal,EyeAbove,Follow);
    }
    // An elevated blow needs a view across the shoulder before
    // impact. Following the falling brick alone starts several frames
    // too late. Keep the mouse direction and move the eye up the arc.
    const double Windup=Player.Swing>0.?Player.Power:
        FMath::Max(double(Player.Charge),Player.Power*Player.Returning());
    const double RiseView=Profile||SideView||Held?0.:
        FMath::SmoothStep(.11,.54,Windup)*FMath::SmoothStep(.14,.46,Player.Strike.Z)*
        (1.-Towering)*(1.-Follow);
    if(RiseView>0.) {
        const double Level=P.Z+RoomForBoth*1.41;
        Goal.Z+=RiseView*FMath::Max(0.,Level-Goal.Z);
        Goal+=(Up^Player.Facing)*(RoomForBoth*1.58*RiseView);
    }
    const double Height=FMath::SmoothStep(647.,1520.,P.Z-FMath::Max(0.,RoomForBoth-88.));
    if(Profile||SideView) {
        V Axis=Profile?Dir(TrackedPosition()-P):Player.Facing;
        if(Axis.IsNearlyZero()) Axis=Player.Facing;
        V Side=Up^Axis;
        if(Profile&&FMath::Abs((Camera-P)|Side)>145) Shoulder=((Camera-P)|Side)>0?1:-1;
        double Gap=Profile?V::Distance(P,TrackedPosition()):402;
        V Focus=P+Axis*Gap*.45+Up*37;
        const double Clearance=Closing?2.36*RoomForBoth:1.27*(Player.Radius()+Foe.Radius());
        V Alternate=Profile?Focus-Axis*84+Side*Shoulder*(Clearance+Gap*.624)+Up*((Closing?164:74)+Gap*.105):
            Focus-Axis*545+Side*Shoulder*407+Up*75;
        FHitResult Obstacle;
        World->SweepSingleByChannel(Obstacle,P+Up*90,P+Up*90+Axis*400+Side*Shoulder*125,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(47));
        float Amount=Obstacle.bBlockingHit?FMath::Clamp((Obstacle.Distance-194.f)/190.f,0.f,1.f):1;
        // In side view a vehicle in striking range is the subject.
        // Look along the front of the grille even when it would trip
        // the forward doorway probe. Reserve the open side before
        // the wrist moves and keep it through the recoil.
        if(!Profile) {
            const auto Strike=Trace(P,P+Axis*(RoomForBoth*5.2),RoomForBoth*.48,Player.Body,Held);
            if(Coachwork.Contains(Strike.GetComponent())||Coachwork.Contains(Player.Receiver.Get())) {
                const V At=P+Axis*(RoomForBoth*1.35)+Up*(RoomForBoth*.4);
                FCollisionQueryParams Clear;
                Clear.AddIgnoredComponent(Player.Body);
                for(double Sign:{double(Shoulder),-double(Shoulder)}) {
                    const V Flank=At-Axis*(2.*RoomForBoth)+Side*Sign*Back+Up*(1.36*RoomForBoth);
                    if(World->SweepTestByChannel(P,Flank,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(25.),Clear)) continue;
                    Shoulder=Sign;
                    Alternate=Flank;
                    Focus=At;
                    Amount=1.f;
                    break;
                }
            }
        }
        // Begin the move behind the shoulder as the target accelerates
        // away, before a broadside camera reaches the opposite buildings.
        const double Escape=Profile?FMath::Max(0.,TrackedMotion()|Axis):0.;
        const double Pursuit=Profile?FMath::Max(FMath::SmoothStep(580.,1050.,Gap),
            FMath::SmoothStep(321.,773.,Escape)*FMath::SmoothStep(306.,553.,Gap)):0.;
        if(Profile) {
            Amount*=1.-Pursuit;
            const V Trail=P-Axis*(Back*.83)+Up*(Player.Radius()+211);
            // Follow on the open side of the street when a canopy or
            // projecting sign would pass between the lens and a runner.
            auto Clear=[&](double Across){
                const V Eye=Trail+Side*Across;
                FHitResult Hit;
                World->SweepSingleByChannel(Hit,P+Up*64,Eye,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(74));
                return Hit.bBlockingHit?double(Hit.Distance):V::Dist(P+Up*64,Eye);
            };
            const double Width=246.;
            if(Pursuit>.21&&Clear(-Width*Shoulder)>Clear(Width*Shoulder)+84) Shoulder=-Shoulder;
            const V Following=Trail+Side*Shoulder*Width;
            Goal=FMath::Lerp(Goal,Following,Pursuit);
            Pivot=FMath::Lerp(Pivot,P+Axis*224+Up*52,Pursuit);
        }
        // Probe ahead of the actual movement through an aperture. Bring
        // the eye behind the shoulder before a jamb crosses the sight line.
        const V Path=Player.Body->GetPhysicsLinearVelocity().GetClampedToMaxSize(970.)*.29;
        if(Path.SizeSquared()>28.*28.) {
            FHitResult Future;
            const V Through=P+Up*64.+Path;
            FCollisionQueryParams Query;
            StreetLens::IgnoreHeld(*this,Query);
            World->SweepSingleByChannel(Future,Through,Alternate+Path,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(47),Query);
            if(Future.bBlockingHit&&Future.Distance>25) {
                Amount*=FMath::Clamp((Future.Distance-314.)/231.,0.,1.);
                V Behind=P+Up*91.-Dir(Path)*Back;
                Goal=FMath::Lerp(Goal,Behind,.79*FMath::Max(0.,Dir(Path)|Player.Facing));
            }
        }
        // Keep both bodies in view through contact, even while the
        // wounded one is below the attacker's head. Test the final
        // boom for the obstruction instead of falling back to its chest.
        SideBlend=FMath::FInterpTo(SideBlend,Closing?1.f:Amount,Dt,Closing?13.f:7.f);
        if(Profile&&Gap>1670) SideBlend=FMath::Min(SideBlend,float(260./Gap));
        Pivot=FMath::Lerp(Pivot,Focus,SideBlend);
        Goal=FMath::Lerp(Goal,Alternate,SideBlend);
    }
    // Hold the original side of the street while the bodies turn.
    // Tracking every degree of the wrist orbit makes a horizontal slam
    // look like a straight throw and spins the street under the player.
    if(Towering>0.) {
        const V LookAhead=(Player.Body->GetPhysicsLinearVelocity()*.37).GetClampedToMaxSize(RoomForBoth);
        Pivot+=Flat(LookAhead)*Towering;
    }
    const double CounterView=FMath::SmoothStep(0.,.255,double(Time-Counter.Started))*
        (Counter.Turning()?1.:1.-FMath::SmoothStep(.69,1.43,double(Time-Counter.Released)));
    if(CounterView>0.) {
        const double Hold=CounterView;
        const V Relative=Flat(Rival.Body->GetPhysicsLinearVelocity()-Player.Body->GetPhysicsLinearVelocity());
        const V Span=Rival.Pos()-P+(Relative*(Counter.Turning()?.14:.21)).GetClampedToMaxSize(386.);
        const V Mid=P+Span.GetClampedToMaxSize(1680.)*.5+Up*Player.Radius()*.41;
        const double Distance=FMath::Max(5.35*RoomForBoth,312.+V::Dist(P,Mid)*1.48);
        // A long release towards the lens can put the eye beyond
        // the thrown body. Round the nearer flank while the opponent
        // is still in flight. Recover the chase angle on the same side.
        const V Path=Dir(Span);
        const double Along=Counter.EyeSide|Path;
        const double Run=FMath::SmoothStep(4.21,9.81,Span.Size()/RoomForBoth);
        const double ReleaseEase=Counter.Turning()?0.:FMath::SmoothStep(.0,.64,double(Time-Counter.Released));
        const double TargetYaw=Path.Rotation().Yaw+((Path^Counter.EyeSide).Z<0.?-1.:1.)*128.;
        const double Turn=FMath::FindDeltaAngleDegrees(Counter.EyeSide.Rotation().Yaw,TargetYaw);
        const V FollowSide=Counter.EyeSide.RotateAngleAxis(Turn*Run*ReleaseEase*FMath::SmoothStep(-.51,.2,Along),Up);
        // Keep the linked wrists in profile while the pair is still
        // close. Forecast a short continuation of the turn, then
        // let the camera settle as soon as the bodies separate.
        const V Between=Rival.Pos()-P;
        const double Close=1.-FMath::SmoothStep(3.21,6.53,Between.Size()/RoomForBoth);
        const double InProfile=Close*(Counter.Turning()?1.:1.-FMath::SmoothStep(.0,.13,double(Time-Counter.Released)));
        const V Future=Between+Relative*(Counter.Turning()?StreetLens::WristLead:.043);
        const V Flank=Up^Dir(Future);
        const V SideViewDir=Dir(Flank*Counter.ViewSign-Dir(Future)*.21);
        const V Track=Dir(FMath::Lerp(FollowSide,SideViewDir,InProfile));
        const V WristLine=FMath::Lerp(Mid,P+Future*.5+Up*Player.Radius()*.46,InProfile);
        const double Range=FMath::Lerp(Distance,RoomForBoth*5.61,InProfile);
        const double Engage=FMath::Max(Hold,InProfile*FMath::SmoothStep(0.,StreetLens::WristBlend,double(Time-Counter.Started)));
        Goal=FMath::Lerp(Goal,WristLine+Track*Range+Up*(Range*(.264+.102*InProfile)),Engage);
        Pivot=FMath::Lerp(Pivot,WristLine,Engage);
    }
    // Check enough space for the whole shoulder, including the space in
    // front of the lens. Narrow shelves can hide a hit without ever
    // crossing a single sight ray aimed at the creature's centre.
    if(!Profile&&!SideView) {
        // Show the ground and the leading feet before touchdown. Keep
        // looking in the direction the player selects with the mouse.
        const V Velocity=Player.Body->GetPhysicsLinearVelocity();
        const double Descent=FMath::SmoothStep(120.,680.,-Velocity.Z);
        // Height above the nearest tread controls the landing view.
        // Look a stride ahead while descending so the camera can come
        // down beside the feet before they load the leading edge.
        double FreeDrop=Height;
        if(FreeDrop>0.) {
            const double R=Player.Radius();
            const double Reach=FMath::Max(6.8*R,-Velocity.Z*.56+1.5*R);
            for(double Lead:{0.,.26}) {
                if(Lead>0.&&Descent<=0.) break;
                const V From=P+Flat(Velocity)*(Lead*Descent);
                const auto Tread=Trace(From,From-Up*Reach,.28*R,Player.Body,Held);
                if(!Tread.IsValidBlockingHit()||Tread.ImpactNormal.Z<=.54) continue;
                const double Lift=FMath::SmoothStep(1.61*R,Reach,P.Z-Tread.ImpactPoint.Z);
                FreeDrop=FMath::Min(FreeDrop,Height*Lift);
            }
        }
        const double Rise=FreeDrop*(.68+.32*Descent);
        Pivot-=Up*(Rise*Player.Radius()*.75);
        Goal=FMath::Lerp(Goal,P-Dir(View.Vector())*(Back*.67)+(Up^Player.Facing)*162.+Up*(Back*.96),Rise);
        FCollisionQueryParams Probe;
        StreetLens::IgnoreHeld(*this,Probe);
        // The hunt orbit already reserves a shoulder. Ease the normal
        // chase mount out by the same amount as the hunt camera comes in.
        const V Across=(Up^Player.Facing)*(1.-HuntView);
        auto ClearLength=[&](V EyePoint) {
            FHitResult Obstruction;
            World->SweepSingleByChannel(Obstruction,Pivot,EyePoint,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(54),Probe);
            return Obstruction.bBlockingHit?double(Obstruction.Distance):V::Dist(Pivot,EyePoint);
        };
        V Left=Goal-Across*273;
        // A high chase eye looks straight through the trunk at a
        // descending fist. Follow the load from beside the shoulder
        // once a nearby deck takes over from the distant street.
        const double Downstroke=FMath::SmoothStep(.18,.67,-Player.Strike.Z)*
            FMath::SmoothStep(.07,.39,Windup);
        const double Land=FMath::Max(Height-FreeDrop,Downstroke)*(1.-HuntView)*(1.-Towering);
        if(Land>0.&&!Held) {
            const V Heading=Dir(View.Vector());
            const V Side=Up^Heading;
            const double ShoulderAngle=FMath::DegreesToRadians(41.+34.*Downstroke);
            const V FollowFrom=P-Heading*(Back*FMath::Cos(ShoulderAngle))+
                Up*(Back*(.239+.09*Downstroke));
            const V ReachOut=Side*(Back*FMath::Sin(ShoulderAngle));
            Goal=FMath::Lerp(Goal,FollowFrom+ReachOut,Land);
            Left=FMath::Lerp(Left,FollowFrom-ReachOut,Land);
            Pivot-=Up*(Player.Radius()*Land*(.18+.28*Downstroke));
        }
        const double East=ClearLength(Goal),West=ClearLength(Left);
        if(East+66<West) CameraMount=-1;
        else if(West+66<East||(East>Back*.95&&Land<.1)) CameraMount=1;
        // Frame the striking point across the player's shoulder. A narrow
        // aisle or rear wall may leave only one usable side of the body.
        if(Player.Charge>0||Player.Swing>0) {
            const V End=(RiseView>0.||Downstroke>0.)?Player.StrokePoint(Windup,1.):P+Player.Facing*454.;
            auto Hit=Trace(P,End,7,Player.Body);
            if(Hit.bBlockingHit) {
                const V Contact=Hit.ImpactPoint;
                auto Sight=[&](V EyePoint,double Length) {
                    const V From=Pivot+(EyePoint-Pivot).GetSafeNormal()*Length;
                    FCollisionQueryParams Line;
                    Line.AddIgnoredComponent(Player.Body);
                    FHitResult Occluded;
                    World->SweepSingleByChannel(Occluded,From,Contact,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(9),Line);
                    double Distance=V::Dist(P,FMath::ClosestPointOnSegment(P,From,Contact));
                    if(Occluded.bBlockingHit&&Occluded.GetComponent()!=Hit.GetComponent()) return -1000.;
                    return FMath::Min(Length,354.)*.26+Distance;
                };
                const V WideRight=Goal+Across*(245.*(1.-Land));
                const V WideLeft=Left-Across*(245.*(1.-Land));
                const double ScoreR=Sight(WideRight,ClearLength(WideRight));
                const double ScoreL=Sight(WideLeft,ClearLength(WideLeft));
                if(ScoreL>ScoreR+15) CameraMount=-1;
                if(ScoreR>ScoreL+15) CameraMount=1;
                if(FMath::Max(ScoreL,ScoreR)>90) {Left=WideLeft;Goal=WideRight;}
            }
        }
        if(CameraMount<0) Goal=Left;
    }
    auto* Cargo=CameraLoad();
    const bool Flying=Cargo&&Cargo!=Held&&Cargo==LaunchedDebris.Get();
    const double Rebound=Cargo&&Cargo!=Held?ReleaseView.Rebound(Time):0.;
    const bool InFlight=Flying||Rebound>0.||(!Held&&Cargo&&
        V::DistSquared(P,Cargo->GetComponentLocation())<1380.*1380.);
    const bool ShowCargo=(Held||InFlight)&&!Profile;
    // A palm-sized throw leaves the wrist in view. Reserve the wide
    // orbit for a load that fills the silhouette or can recoil the body.
    const double CargoShare=ShowCargo?FMath::Max(
        FMath::SmoothStep(.32,1.31,Cargo->Bounds.SphereRadius/RoomForBoth),
        FMath::SmoothStep(.04,.53,Cargo->GetMass()/double(Player.PhysicalMass()))):0.;
    const float HandView=ShowCargo?float(.31+.69*CargoShare):0.f;
    CarryFraming=FMath::FInterpConstantTo(CarryFraming,HandView,Dt,ShowCargo?2.54f:1.55f);
    const double Casting=ShowCargo?(Flying?1.:FMath::Max(Rebound,FMath::SmoothStep(.0,.2,double(ThrowTime)))):0.;
    const V CastAxis=Dir(InFlight?ReleaseView.Heading:ThrowAim);
    // Keep both the boom and its target continuous. Blend in the hand
    // during the settle instead of cutting to it on the collision tick.
    const V LoadAt=ShowCargo?Cargo->Bounds.Origin:P;
    const V FramedAt=Rebound>0.?
        FMath::Lerp(Held?Held->Bounds.Origin:P+Player.Facing*179.+Up*96.,LoadAt,Rebound):LoadAt;
    if(CarryFraming>0&&!Profile) {
        const V Forward=InFlight?Dir(ReleaseView.Heading):Player.Facing;
        const V Side=Up^Forward;
        const V Package=ShowCargo?FramedAt:P+Forward*179.+Up*96.;
        const V Weight=(Package-P).GetClampedToMaxSize(750.);
        const V Subject=P+Weight*.48+Up*37.;
        const V Behind=P-Forward*353.+Up*316.;
        // The wrist winds outward. Pick the side that sees both the
        // hand and its exit path without passing through the torso.
        if(Held&&!InFlight&&ThrowTime==0) {
            FCollisionQueryParams Sight;
            StreetLens::IgnoreHeld(*this,Sight);
            Sight.AddIgnoredComponent(Player.Body);
            auto Visibility=[&](int Sign) {
                const V From=Behind+Side*(Sign*533.);
                FHitResult ObstacleHit;
                World->SweepSingleByChannel(ObstacleHit,P+Up*62.,From,FQuat::Identity,ECC_Camera,
                    FCollisionShape::MakeSphere(39.),Sight);
                const V At=ObstacleHit.bBlockingHit?ObstacleHit.Location:From;
                double Value=FMath::Min(578.,V::Distance(At,P))-.21*V::Distance(Camera,At);
                const V Arc=P+Forward*336.+Up*148.;
                for(V To:{Package,Arc,Arc+Forward*237.}) {
                    if(World->LineTraceTestByChannel(At,To,ECC_Visibility,Sight)) {Value-=165.;continue;}
                    const V Closest=FMath::ClosestPointOnSegment(P+Up*51.,At,To);
                    Value+=FMath::Min(144.,V::Distance(Closest,P+Up*51.));
                }
                return Value;
            };
            const double Gap=Visibility(1)-Visibility(-1);
            if(Gap>114.) LiftSide=1;
            else if(Gap<-114.) LiftSide=-1;
        }
        const V Oblique=Behind+Side*(LiftSide*533.)+Up*(InFlight?FMath::Min(147.,Weight.Size()*.205):0.);
        Goal=FMath::Lerp(Goal,Oblique,double(CarryFraming));
        Pivot=FMath::Lerp(Pivot,Subject,double(CarryFraming));
    }
    // Bring the lens behind the throw during the wind-up. Otherwise
    // the recoil can carry the body past the eye before the landing.
    if(Casting>0.) {
        const V Offset=-CastAxis*587.+(Up^CastAxis)*(LiftSide*189.)+Up*166.;
        Goal=FMath::Lerp(Goal,P+Offset,Casting*CargoShare);
    }
    // Check the foreground in the current orbit as well as the desired
    // orbit. A roof can clear the ribs while still covering the rear
    // heels. Include the next part of the carrier's movement.
    double RoofLift=0.;
    const double LegHeight=Player.Radius();
    // A tall vehicle alongside a shop can leave a clear lane for the
    // eye along the pavement even when there is no useful view above
    // its roof. Find the nearer end of that lane before lifting the boom.
    double LaneWeight=0.;
    V LaneEye=Goal;
    for(auto* Vehicle:Vehicles) {
        const auto& Car=Coachwork.FindChecked(Vehicle);
        // A jumping animal can see over a coach at the top of
        // the arc, then land beside a window before the eye can turn.
        // Reserve the pavement during the descent. Use the same time
        // horizon as the lateral forecast. A low car still permits the
        // ordinary view over its roof.
        constexpr double Horizon=.58;
        const double Fall=FMath::Max(0.,Horizon*(.5*Tune.Gravity*Horizon-Player.Body->GetPhysicsLinearVelocity().Z));
        const FBox Bounds=Vehicle->Bounds.GetBox();
        const double Tall=FMath::SmoothStep(1.03,1.49,Bounds.GetExtent().Z/LegHeight);
        const double HeightNow=(Bounds.Max.Z-P.Z)/LegHeight;
        const double Landing=HeightNow+Tall*Fall/LegHeight;
        const double RoofRisk=FMath::SmoothStep(1.06,1.62,Landing);
        if(RoofRisk<=0.) continue;
        const V Along=Dir(Vehicle->GetForwardVector()),Side=Up^Along;
        const V Offset=P-Vehicle->GetComponentLocation();
        // A moving coach can close off the orbit in the time it takes
        // to pan through a right angle. Reserve a lane while the nose
        // is still clear, using the relative movement of the two bodies.
        const V Relative=Flat(Player.Body->GetPhysicsLinearVelocity()-Vehicle->GetPhysicsLinearVelocity());
        const V Forecast=(Relative*Horizon).GetClampedToMaxSize(532.);
        const auto NearLane=[&](V At) {
            const double Gap=FMath::Abs(At|Side)-Car.Extent.Y;
            const double End=FMath::Abs(At|Along)-Car.Extent.X;
            return (1.-FMath::SmoothStep(133.,277.,Gap))*(1.-FMath::SmoothStep(42.,302.,End));
        };
        // A camera trailing by five metres is exposed long before the
        // struck body is. Predict the entire sight line in the moving
        // vehicle's frame. The final collision sweep stays in world space.
        const V Boom=Flat(Goal-P).GetClampedToMaxSize(678.);
        const V Trail=Flat(Camera-P).GetClampedToMaxSize(678.);
        double Near=0.;
        for(double Fraction:{0.,.33,.67,1.}) {
            const V Future=Offset+Boom*Fraction;
            Near=FMath::Max3(Near,NearLane(Future),NearLane(Future+Forecast));
            const V CurrentTrail=Offset+Trail*Fraction;
            Near=FMath::Max3(Near,NearLane(Future+Forecast*.5),NearLane(CurrentTrail+Forecast*.5));
            Near=FMath::Max3(Near,NearLane(CurrentTrail),NearLane(CurrentTrail+Forecast));
        }
        if(Near<=LaneWeight) continue;
        const V Away=Side*FMath::Sign(Offset|Side);
        double LaneSlide;
        const double Need=Near*RoofRisk*StreetLens::LaneReserve(Offset|Side,Car.Extent.Y,Dir(Goal-P)|Side,LaneSlide);
        if(Need<=LaneWeight) continue;
        FCollisionQueryParams Query;
        StreetLens::IgnoreHeld(*this,Query);
        const V LaneStart=P+Up*64.;
        const bool ShowFoe=Foe.Body&&Foe.Mass>0&&V::Dist(P,Foe.Pos())<1920.;
        const V Sight=Dir(View.Vector());
        const V RivalSight=ShowFoe||Profile?Dir(TrackedPosition()-P):Sight;
        // A rival closing from behind can raise the sight line but
        // should not swap ends of a clear lane. Fade its influence on
        // the two ranking scores as it enters the forward view.
        const double AcrossLane=1.-FMath::SmoothStep(.0,.29,FMath::Abs(Sight|Along));
        const double ClosingIn=FMath::SmoothStep(.0,.46,double(ExchangeHold));
        const double Share=FMath::SmoothStep(.0,.54,Sight|RivalSight)*FMath::Max(AcrossLane,ClosingIn);
        const V Look=Profile?RivalSight:FMath::Lerp(Sight,RivalSight,Share);
        const V Shift=Side*LaneSlide;
        double Best=-DBL_MAX;
        for(double Sign:{-1.,1.}) {
            V EndPoint=P+Along*(Sign*Back)+Up*FMath::Max(138.,LegHeight*2.39)+Shift;
            if(ShowFoe&&!Profile&&!Held&&Tune.CameraPair>0.) {
                // Both fighters can fit beside a coach at street level.
                // Keep the lane if the shopfront blocks the angled arm.
                const V Alternative=P+StreetLens::LaneTangent(EndPoint-P,Away,Foe.Pos()-P,1.53*Foe.Radius()+28.);
                if(!Alternative.Equals(EndPoint,1.)&&
                   !World->SweepTestByChannel(LaneStart,Alternative,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(47.),Query)&&
                   !World->LineTraceTestByChannel(Alternative,Foe.Pos()+Up*(.32*Foe.Radius()),ECC_Camera,Query))
                    EndPoint=Alternative;
            }
            FHitResult Contact;
            World->SweepSingleByChannel(Contact,LaneStart,EndPoint,FQuat::Identity,ECC_Camera,
                FCollisionShape::MakeSphere(47.),Query);
            const V Candidate=Contact.bBlockingHit?Contact.Location:EndPoint;
            const double Gap=V::Distance(LaneStart,Candidate);
            if(Gap<LegHeight*2.85) continue;
            // The coach can force a choice of two clear pavements just as
            // the guard closes. Crossing the line of action hides the grip.
            // Price that crossing against a full reversal of the look bias.
            constexpr double LookWeight=246.;
            double LostGrip=0.;
            if(ShowFoe&& &Foe==&Rival&&!Held&&!Anchor&&
                (Counter.Turning()||Player.CanCatch(Foe,Time-Counter.DodgeAt+Dt,Tune.StepTime))) {
                const V Span=Foe.Pos()-P;
                const V Drift=(Foe.Body->GetPhysicsLinearVelocity()-Player.Body->GetPhysicsLinearVelocity())*StreetLens::WristLead;
                LostGrip=StreetLens::FlankLoss(Camera-P,Candidate-P,Span,Drift,RoomForBoth+Foe.Radius());
            }
            const double Rank=FMath::Min(459.,Gap)+128.*(Dir(Camera-P)|Along)*Sign-
                LookWeight*((Look|Along)*Sign+2.*LostGrip);
            if(Rank>Best) {Best=Rank;LaneEye=Candidate;LaneWeight=Need;}
        }
    }
    if(LaneWeight>0.) {
        // Blend on the orbit. A straight chord dives into the back of
        // the fighter as the preferred view changes ends of the lane.
        const V From=Goal-P,To=LaneEye-P;
        const Rot Orientation=FMath::Lerp(From.Rotation(),To.Rotation(),LaneWeight);
        Goal=P+Orientation.Vector()*FMath::Lerp(From.Size(),To.Size(),LaneWeight);
        Pivot=FMath::Lerp(Pivot,P+Up*54.+Player.Facing*141.,LaneWeight);
    }
    const V Travel=Flat(Player.Body->GetPhysicsLinearVelocity()).GetClampedToMaxSize(910.)*.184;
    for(auto* Vehicle:Vehicles) {
        const FBox Bounds=Vehicle->Bounds.GetBox();
        if(Bounds.ComputeSquaredDistanceToPoint(P)>FMath::Square(794.)) continue;
        // A broadside camera can pass the end of a parked coach before
        // the player clears it. Remain below the roof in that corridor.
        if(Bounds.Max.Z>P.Z+LegHeight*1.52) continue;
        FCollisionQueryParams Probe;
        auto ClearFoot=[&](V At,V Destination) {
            FHitResult Screen;
            if(!Vehicle->LineTraceComponent(Screen,At,Destination,Probe)) return;
            const double Far=V::Dist2D(At,Destination);
            const double Near=FMath::Max(64.,V::Dist2D(At,Screen.ImpactPoint));
            const double HeightNeeded=At.Z+(Bounds.Max.Z+16.-At.Z)*Far/Near;
            RoofLift=FMath::Max(RoofLift,HeightNeeded-Goal.Z);
        };
        const V Towards=Dir(Camera-P),Side=Up^Towards;
        for(double Index:{-1.,0.,1.}) {
            const V At=P+(Towards*.61+Side*(.71*Index)-Up*.824)*LegHeight;
            ClearFoot(At,Goal);
            ClearFoot(At,Camera);
            ClearFoot(At+Travel,FMath::Lerp(Camera,Goal,.48)+Travel);
        }
    }
    // The camera channel ignores small loose pieces so a flying
    // brick cannot knock the boom sideways. A settled pile of the same
    // bricks can still cover the whole lower body. Check the actual
    // sight corridor from the knees as well as the orbit's centre.
    if(!FallingHere&&Player.Squeeze<=0.) {
        auto RiseAboveRubble=[&](V EyePoint) {
            const V Side=Dir(Up^(EyePoint-P));
            const V Ahead=Dir(EyePoint-P);
            double Raise=0.;
            for(double Across:{-.54,.54}) {
                const V Start=P+(Side*Across+Ahead*.32-Up*.41)*LegHeight;
                constexpr float KneeProbe=6.f;
                const auto Hit=Trace(Start,EyePoint,KneeProbe,Player.Body,Held);
                auto* Debris=Hit.GetComponent();
                const auto* Blocker=Parts.Find(Debris);
                if(!Blocker||Blocker->Kind!=FPart::Loose||Blocker->Size.GetMax()<46.) continue;
                // A fragment crossing the sight line faster than the
                // camera can clear it should pass through the foreground.
                // Elevate only if the moving stone will remain in the way.
                // A long thin end can cross the ray well inside its enclosing
                // sphere. Test the same shape at the end of the chase lead.
                constexpr double ClearTime=.19;
                const V Relative=Debris->GetPhysicsLinearVelocity()-Player.Body->GetPhysicsLinearVelocity();
                const V Slide=Relative*ClearTime;
                const V Spin=Debris->GetPhysicsAngularVelocityInRadians()*ClearTime;
                if(!Slide.IsNearlyZero()||!Spin.IsNearlyZero()) {
                    const V PivotPoint=Debris->GetCenterOfMass();
                    const FQuat Undo=FQuat::MakeFromRotationVector(-Spin);
                    auto LocalRay=[&](V At){return PivotPoint+Undo.RotateVector(At-PivotPoint-Slide);};
                    FHitResult Later;
                    if(!Debris->SweepComponent(Later,LocalRay(Start),LocalRay(EyePoint),
                       FQuat::Identity,FCollisionShape::MakeSphere(KneeProbe))) continue;
                }
                const double Reach=V::Distance(Start,EyePoint);
                const double HeightAbove=Debris->Bounds.GetBox().Max.Z+LegHeight*.18-Start.Z;
                const double Slope=HeightAbove/FMath::Max(LegHeight,Hit.Distance);
                Raise=FMath::Max(Raise,Start.Z+Slope*Reach-EyePoint.Z);
            }
            return Raise;
        };
        RoofLift=FMath::Max3(RoofLift,RiseAboveRubble(Goal),RiseAboveRubble(Camera));
    }
    Goal.Z+=FMath::Min(RoofLift,FMath::Max(0.,P.Z+514.-Goal.Z))*(1.-LaneWeight);
    // The orbit sweeps through a different arc from the requested eye.
    // Test the live arm against standing masts, including while it turns.
    TArray<V,TInlineAllocator<8>> Nearby;
    for(const V& Mast:LampPoles)
        if(V::DistSquared2D(Mast,P)<1200.*1200.) Nearby.Add(Mast);
    TArray<FBox,TInlineAllocator<8>> Signals;
    for(const auto& Light:Crossings) {
        if(Light.Lamp||Light.Slots.IsEmpty()||V::DistSquared2D(Light.Base,P)>2200.*2200.) continue;
        // Include the projecting visors and the top mounting post.
        const V Extent=Light.Outward.GetAbs()*7.+V(21.,21.,66.);
        for(int k:{0,1}) {
            const V Centre=Light.Housing(k)+Light.Outward*14.+Up*9.;
            Signals.Emplace(Centre-Extent,Centre+Extent);
        }
    }
    FHitResult H;
    FCollisionQueryParams Q;
    StreetLens::IgnoreHeld(*this,Q);
    // Start the whole probe inside the collision core. An injured
    // body can fit beside a jamb that overlaps the old fixed pivot.
    // In that case every possible boom angle returned zero distance.
    // The pile camera aims just above the belly. Keep that pivot
    // through the first uncompressed step. Moving the pivot up to
    // the chest in one frame makes the street drop out from under it.
    const double Restore=FMath::SmoothStep(.0,1.31,double(Time-Emerged));
    const V Root=P+Up*FMath::Lerp(.11*Player.Radius(),FMath::Min(62.,Player.Radius()*.53),Restore);
    const double ProbeRadius=FMath::Min(Profile&&V::Dist(P,Foe.Pos())>541?54.:28.,Player.Radius()*.41);
    // Once under an intact shop ceiling, keep the lens on the same
    // side of the glass as the player. Open doors and missing panes
    // otherwise let an orbit slip out behind the neighbouring mullions.
    FBox Room(ForceInit);
    double Through=1.;
    if(P.Z<353.) {
        const auto Roof=Trace(P+Up*54.,P+Up*429.,0,Player.Body,Held);
        const auto* Slab=Parts.Find(Roof.GetComponent());
        if(Slab&&Slab->Kind==FPart::Floor&&Sites.IsValidIndex(Slab->Site)) {
            const V Center=Sites[Slab->Site].Center;
            const V RoomGap=(P-Center).GetAbs();
            if(RoomGap.X<799.&&RoomGap.Y<799.) {
                Room=FBox(Center-V(798,798,0),Center+V(798,798,341));
                // The animal can cross the sill with the camera still
                // outside. Pull the eye through that opening at walking
                // distance per frame. Never expand a side already inside.
                const V Excess=Camera-Room.GetClosestPointTo(Camera);
                // Leave headroom for the lintel and the canvas on the
                // way inside. Only rise once the lens has followed.
                const V Inset=Room.GetExtent()-(Camera-Room.GetCenter()).GetAbs();
                Through=FMath::SmoothStep(.0,149.,FMath::Min(Inset.X,Inset.Y));
                const double Reach=Excess.Size2D();
                if(Reach>1.) {
                    const V Return=Flat(Excess)*FMath::Max(0.,1.-Dt*632./Reach);
                    Room+=Room.GetClosestPointTo(Camera)+Return;
                }
            }
        }
    }
    // A rival is a moving silhouette, including the shoulders above
    // its contact sphere. Take the upper tangent before the lens reaches
    // it. The world sweep below still owns the ceiling and the street.
    const bool Crossing=!Profile&&Foe.Body&&Foe.Mass>0.&&V::DistSquared(P,Foe.Pos())<1250.*1250.;
    const double Radius=Crossing?Foe.Radius():0.;
    const V RivalCentre=Crossing?Foe.Pos()+Up*(.32*Radius):V::ZeroVector;
    const V Advance=Crossing?(Foe.Body->GetPhysicsLinearVelocity()*.16).GetClampedToMaxSize(154.):V::ZeroVector;
    // Once a strike sends a fighter sideways, allow the eye to
    // retreat along the boom before the opponent reaches the edge.
    // Keep using the actual world sweep to limit this move at a wall.
    ExchangeHold=Tune.CameraHold>0.f?FMath::Max(0.f,ExchangeHold-Dt/Tune.CameraHold):0.f;
    if(Crossing&&!Held&&Tune.CameraPair>0.) {
        const double Reach=FMath::Max(1.,Radius+Player.Radius());
        const V Offset=Foe.Pos()-P;
        const double Near=1.-FMath::SmoothStep(2.79,4.23,Offset.Size()/Reach);
        ExchangeHold=FMath::Max(ExchangeHold,float(Near));
        const V Axis=Dir(P-Goal);
        const V Across=Up^Axis;
        const V Forecast=Offset+Advance-(Player.Body->GetPhysicsLinearVelocity()*.16).GetClampedToMaxSize(154.);
        const double Width=FMath::Abs(Forecast|Across)+Reach*1.36;
        const double Needed=Width/(2.*FMath::Tan(FMath::DegreesToRadians(32.)))-
            (V::Dist(P,Goal)+.5*(Forecast|Axis));
        // A retreating shoulder needs the widest shot just after the
        // blow. Ease out once, instead of shortening the boom while
        // the fighter is still accelerating towards the edge.
        const double Hold=FMath::SmoothStep(0.,.46,double(ExchangeHold));
        Goal+=(Goal-P).GetSafeNormal()*(Tune.CameraPair*Hold*FMath::Clamp(Needed,0.,398.));
    } else ExchangeHold=0;
    auto PassAbove=[&](V Target,V Centre,double Padding) {
        const V Offset=Centre-Root,Boom=Target-Root;
        const double Depth=Offset|Dir(Boom);
        const double Width=FMath::Abs(Offset|(Up^Dir(Boom)));
        if(Depth<1.||Depth>Boom.Size()+Padding*1.52||Width>=Padding) return Target;
        const double Span=FMath::Sqrt(Padding*Padding-Width*Width);
        const double Range=FMath::Sqrt(Depth*Depth+Offset.Z*Offset.Z);
        const double Elevation=FMath::Atan2(Offset.Z,Depth)+FMath::Asin(FMath::Min(1.,Span/Range));
        const double Approach=FMath::SmoothStep(.0,.83*Padding,Depth)*
            (1.-FMath::SmoothStep(Boom.Size()+.54*Padding,Boom.Size()+1.52*Padding,Range));
        Rot Sight=Boom.Rotation();
        // Once the rival reaches the player, keep the horizon in
        // view instead of following the tangent straight overhead.
        const double High=FMath::Clamp(FMath::RadiansToDegrees(Elevation),-25.,39.);
        Sight.Pitch+=FMath::Max(0.,High-Sight.Pitch)*Approach;
        return Root+Sight.Vector()*Boom.Size();
    };
    if(Crossing) Goal=PassAbove(Goal,RivalCentre+Advance,Radius*1.72+ProbeRadius);
    // Looking up at a pierced wall used to put the requested eye
    // underground on landing. Rotate the boom onto a road-level
    // tangent before sweeping for obstructions. Leave strike aim alone.
    const double StreetLevel=FMath::Max(ProbeRadius+32.,FMath::Min(158.,1.61*RoomForBoth));
    auto Unobstructed=[&](V Target,bool Forecast=false,double* TrappedMargin=nullptr) {
        if(Target.Z<StreetLevel&&!Room.IsValid&&Target.Z<Root.Z) {
            const V Offset=Target-Root;
            const double HeightAbove=FMath::Min(StreetLevel,Root.Z)-Root.Z;
            const double Range=FMath::Sqrt(FMath::Max(0.,Offset.SizeSquared()-HeightAbove*HeightAbove));
            Target=Root+Dir(Offset)*Range+Up*HeightAbove;
        }
        if(Crossing) Target=PassAbove(Target,RivalCentre,Radius*1.53+ProbeRadius);
        if(Room.IsValid) {
            // A low orbit at the back of a counter hides the floor and
            // the creature's footing. Clear the case while keeping the
            // whole eye below the ceiling.
            Target.Z=StreetLens::ThresholdEye(Target.Z,Root.Z,Through,Casting);
            // A cast can drive the player back out of an open bay.
            // Let the same swept camera move through first, keeping
            // the lintel height limit and testing the jambs below.
            Target=FMath::Lerp(Room.GetClosestPointTo(Target),Target,Casting*CargoShare);
        }
        // The two hanging housings are well away from their mast.
        // Ease the eye below them before they cross the foreground.
        // Above the junction the chase camera can pass over the arm.
        for(const FBox& Housing:Signals)
            Target=StreetLens::ClearSignal(Housing,Root,Target,Forecast);
        for(const V& Mast:Nearby) {
            const V Along=Dir(Target-Root);
            const double Reach=V::Dist2D(Target,Root);
            const double Depth=(Mast-Root)|Along;
            if(Depth<67.||Depth>Reach+108.) continue;
            const double Gap=FMath::Abs((Mast-Root)|(Up^Along));
            if(Gap>=110.||Reach<1.) continue;
            const V Axis=(Target-Root)/Reach;
            const double Z=(Root+Axis*Depth).Z-Mast.Z;
            if(Z>823.||Z<0.) continue;
            // Move in before the pole enters the foreground, then
            // recover gradually after the player has passed it.
            const double Limit=FMath::Max(0.,Depth-69.);
            Target=Root+Axis*FMath::Lerp(FMath::Min(Reach,Limit),Reach,FMath::SmoothStep(33.,110.,Gap));
        }
        const auto LensBall=FCollisionShape::MakeSphere(ProbeRadius);
        World->SweepSingleByChannel(H,Root,Target,FQuat::Identity,ECC_Camera,LensBall,Q);
        const bool Rim=H.bStartPenetrating&&H.PenetrationDepth<ProbeRadius&&
            ((Target-Root)|H.Normal)>0.&&V::DistSquared(Root,Target)>ProbeRadius*ProbeRadius;
        if(Rim) {
            // Recover only the departing rim. This centre is still inside
            // the core (.53R + .41R). Its full sphere contains the entire
            // centreline from Root, so even a thin second wall blocks it.
            const V Exit=Root+(Target-Root).GetSafeNormal()*(ProbeRadius-.01);
            World->SweepSingleByChannel(H,Exit,Target,FQuat::Identity,ECC_Camera,LensBall,Q);
            if(H.bStartPenetrating) return Root;
        }
        if(H.bBlockingHit) Target=H.Location;
        const V Clipped=StreetLens::FrameEnd(Root,Target,RoomForBoth,Room.IsValid!=0,[&](V From,V To,double Width) {
            FHitResult FrameHit;
            World->SweepSingleByChannel(FrameHit,From,To,FQuat::Identity,ECC_Camera,
                FCollisionShape::MakeSphere(Width),Q);
            if(TrappedMargin&&FrameHit.bStartPenetrating&&!H.bBlockingHit) *TrappedMargin=Width;
            return FrameHit;
        });
        if(Rim&&(((Clipped-Root)|(Target-Root))<=0.||
                V::DistSquared(P,FMath::ClosestPointOnSegment(P,Camera,Clipped))<
                    FMath::Square(Player.Radius()+ProbeRadius)||
                World->SweepTestByChannel(Camera,Clipped,FQuat::Identity,ECC_Camera,LensBall,Q))) return Root;
        return Clipped;
    };
    V Eye=Unobstructed(Goal,true);
    const double Clearance=RoomForBoth*3.24;
    // In a narrow alley a straight arm can end inside the body. Prefer
    // a shoulder view along the pavement before compressing the boom.
    bool Tight=V::Dist(Eye,Root)<Clearance;
    if(Tight||(Room.IsValid&&V::Dist(P,Eye)<325.)) {
        double Best=V::Dist(Eye,Root);
        const V Boom=Goal-Root;
        for(double Angle:{38.,-38.,69.,-69.,96.,-96.}) {
            V Candidate=Unobstructed(Root+Boom.RotateAngleAxis(Angle,Up),true);
            double Score=FMath::Min(Clearance*1.41,V::Dist(Candidate,Root))-FMath::Abs(Angle)*1.31;
            if(Score>Best) {Best=Score; Eye=Candidate;}
        }
    }
    // A clear ray to the player is not enough on lock. Reserve space
    // for both bodies at their projected sizes, and test the other
    // sight line against poles and vehicles before starting the orbit.
    const double CameraSpeed=1470.+FMath::Min(710.,Travel.Size2D()/.184);
    const bool LockedPair=Profile&&!Closing&&Foe.Body&&Foe.Mass>0;
    bool Duel=LockedPair&&V::DistSquared(P,Foe.Pos())<FMath::Square(16.*RoomForBoth);
    if(LockedPair&&!Duel&&!Held&&!WatchingScout()&&!Room.IsValid&&!FallingHere&&!Vehicles.IsEmpty()) {
        // The pursuit boom may already clear the street while the body
        // on the far pavement is behind a vehicle. Test the ordinary
        // destination, so a clear step on the flank cannot cancel itself.
        FHitResult Screen;
        const V Trunk=Foe.Pos()-Up*(.34*Foe.Radius());
        Duel=World->LineTraceSingleByChannel(Screen,Eye,Trunk,ECC_Camera,Q)&&
            Coachwork.Contains(Screen.GetComponent());
    }
    const double Pairing=Crossing&&!Held&&!Closing?Tune.CameraPair*FMath::SmoothStep(.0,.46,double(ExchangeHold)):0.;
    const V OpposingRoot=(Duel||Pairing>0.)?TrackedPosition()+Up*(.38*Foe.Radius()):Root;
    TArray<V,TInlineAllocator<3>> LoadPoints;
    if(Held) {
        if(Player.Flexor.Active) LoadPoints.Add(Player.Flexor.At(.63));
        LoadPoints.Add(Held->GetComponentTransform().TransformPosition(GripPatch));
        LoadPoints.Add(Held->Bounds.Origin);
    }
    bool PassingRoof=false;
    TOptional<V> ClearTangent;
    constexpr double RoofPitch=64.;
    if((Duel||Pairing>0.)&&!Room.IsValid) {
        const V PairTravel=Advance-(Player.Body->GetPhysicsLinearVelocity()*.16).GetClampedToMaxSize(154.);
        const double Other=Foe.Radius();
        const V Orbit=Goal-Root;
        const double Reach=FMath::Max(Orbit.Size(),RoomForBoth*5.57);
        // A fast throw can cross the edge of a bonnet before the
        // camera gets around the corner. Forecast along the shoulder's
        // trajectory. Prefer an orbit on the impact side of the panel,
        // even when a sight line to the opponent's centre is clear.
        FHitResult LandingFace;
        const double LandingRadius=.81*Other;
        if(CounterView>0.&& &Foe==&Rival) {
            const V TravelLine=Flat(Foe.Body->GetPhysicsLinearVelocity());
            if(!Counter.Landed&&TravelLine.SizeSquared()>FMath::Square(171.))
                LandingFace=Trace(Foe.Pos(),Foe.Pos()+(TravelLine*.49).GetClampedToMaxSize(6.*Other),
                    LandingRadius,Player.Body,Foe.Body);
            if(!LandingFace.bBlockingHit&&Counter.Landed) {
                // After impact use the nearest actual contact. The
                // shoulder may already be moving back from the grille.
                for(auto* Hull:Vehicles) {
                    if(Hull->Bounds.GetBox().ComputeSquaredDistanceToPoint(Foe.Pos())>FMath::Square(2.*Other)) continue;
                    V SkinPoint;
                    const float Gap=Hull->GetClosestPointOnCollision(Foe.Pos(),SkinPoint);
                    if(Gap<=0||Gap>1.92*Other) continue;
                    auto Found=Trace(Foe.Pos(),SkinPoint+(SkinPoint-Foe.Pos()).GetSafeNormal()*7.,0.,Player.Body,Foe.Body);
                    if(Found.GetComponent()==Hull&&(!LandingFace.bBlockingHit||Found.Distance<LandingFace.Distance))
                        LandingFace=Found;
                }
            }
        }
        const bool ShowImpact=LandingFace.bBlockingHit&&!LandingFace.bStartPenetrating&&
            Coachwork.Contains(LandingFace.GetComponent())&&FMath::Abs(LandingFace.ImpactNormal.Z)<.57;
        // The shoulder will cover the contact itself. Keep the adjacent
        // metal on the visible side of the incoming sweep in view, but
        // only if that part of the panel exists on the same vehicle.
        TOptional<V> LandingRim;
        if(ShowImpact&&Duel&&!Held&&!Counter.Turning()&&!Counter.Landed) {
            const V Along=Dir(Up^LandingFace.ImpactNormal);
            const V Offset=Along*(LandingRadius*FMath::Sign((Camera-LandingFace.ImpactPoint)|Along));
            const auto Panel=Trace(LandingFace.Location+Offset,
                LandingFace.ImpactPoint+Offset-LandingFace.ImpactNormal*LandingRadius,0.,Player.Body,Foe.Body);
            if(Panel.GetComponent()==LandingFace.GetComponent()&&!Panel.bStartPenetrating&&
               (Panel.ImpactNormal|LandingFace.ImpactNormal)>0.) LandingRim=Panel.ImpactPoint;
        }
        const auto Exposure=[&](V At) {
            const double Gap=(At-LandingFace.ImpactPoint)|LandingFace.ImpactNormal;
            const double BackFace=1.-FMath::SmoothStep(.13*Other,2.1*Other,Gap);
            if(!LandingRim.IsSet()) return BackFace;
            const V Seat=LandingFace.Location;
            return FMath::Max3(BackFace,StreetLens::WristMask(Camera-P,At-P,*LandingRim-P,RoomForBoth),
                StreetLens::WristMask(Camera-Seat,At-Seat,*LandingRim-Seat,LandingRadius));
        };
        // Keep a stolen meal readable when a locked opponent is
        // feeding. An unobstructed view of its back can still hide
        // the food entirely. Prefer a profile with space around it.
        const auto* Taken=Foe.Grip.Get();
        const V FoodAt=Taken?Taken->GetComponentLocation():OpposingRoot;
        const double Chewing=Taken?FMath::SmoothStep(.0,.24,double(Foe.Chew)):0.;
        // The player can have clear pavement while a coach crosses
        // the rival's sight line. Predict both ends in the moving
        // vehicle's frame. Solid geometry still limits the actual orbit.
        struct FTrafficScreen {
            FTransform LocalSpace;
            FBox Hull;
            V From,Travel,Lead;
        };
        TArray<FTrafficScreen,TInlineAllocator<4>> Screens;
        for(auto* Vehicle:Vehicles) {
            const FBox Bounds=Vehicle->Bounds.GetBox();
            if(Bounds.Max.Z<=FMath::Max(Root.Z,OpposingRoot.Z)+Other||
                Bounds.ComputeSquaredDistanceToPoint(P)>FMath::Square(Reach+V::Dist(P,Foe.Pos())+624.)) continue;
            const auto& Hull=Coachwork.FindChecked(Vehicle).ContactRange;
            if(!Hull.IsValid) continue;
            const auto LocalSpace=Vehicle->GetComponentTransform().Inverse();
            const V Speed=Vehicle->GetPhysicsLinearVelocity();
            auto Forecast=[&](const FCreature& Animal) {
                return LocalSpace.TransformVector((Flat(Animal.Body->GetPhysicsLinearVelocity()-Speed)*.58).GetClampedToMaxSize(624.));
            };
            Screens.Add({LocalSpace,Hull.ExpandBy(.21*Other),LocalSpace.TransformPosition(OpposingRoot),Forecast(Player),Forecast(Foe)});
        }
        auto Masked=[&](V At,double Lower=0.,const V* Meal=nullptr) {
            // A clear view that closes before the eye can reach it is
            // already lost. Discount only time beyond the earliest arrival.
            const double Arrival=Duel&&!Held?V::Dist(Camera,At)/(.58*CameraSpeed):0.;
            double Risk=0.,GuardRisk=0.;
            for(const auto& Screen:Screens) {
                if(Held) GuardRisk=FMath::Max(GuardRisk,StreetLens::GuardMask(
                    At,P,RoomForBoth,LoadPoints,Screen.LocalSpace,Screen.Hull,Screen.Travel));
                const V To=Screen.LocalSpace.TransformPosition(At);
                const V Subject=Meal?Screen.LocalSpace.TransformPosition(*Meal):
                    Lower>0.?Screen.From-Screen.LocalSpace.TransformVector(Up*Lower):Screen.From;
                for(double T:{0.,.5,1.}) {
                    const V Start=Subject+Screen.Lead*T,End=To+Screen.Travel*T;
                    if(FMath::LineBoxIntersection(Screen.Hull,Start,End,End-Start)) {
                        Risk=FMath::Max(Risk,1.-.52*FMath::Max(0.,T-Arrival));
                        break;
                    }
                }
            }
            return Risk+GuardRisk;
        };
        // Prefer a clear strike on the current flank over a pan through
        // the back of the attacker. Keep the vehicle forecast in force.
        const double ActiveBlow=(Held||Counter.Turning())?0.:
            FMath::SmoothStep(.11,.54,Windup)*(1.-Towering)*(1.-CounterView)*(1.-Player.Flexor.Palm);
        const V HandAt=(Player.Connected&&Player.DrivingStroke()?P+Player.RetractFrom:Player.StrokePoint(Windup,1.))-Root;
        // A clear wrist in front of a distant foreleg can read as a
        // contact. Ease the existing flank toward the plane of the
        // loaded knuckles while the player is still drawing the arm.
        // Keep the same side and let the existing duel checks own the
        // actual eye, including vehicle forecasts, sweep and slew.
        V StrikeView=Goal;
        if(Duel&&ActiveBlow>0.&&Chewing<=0.&&!ShowImpact) {
            const V Along=Dir(OpposingRoot-Root),Side=Up^Along;
            const double Gap=V::Distance(OpposingRoot,Root);
            const double Rim=(HandAt|Along)+RoomForBoth*Player.StrikePad(Windup)*(Player.Strike|Along);
            const double ArmSide=(Camera-Root)|Side;
            if(Rim>0.&&Gap>0.&&ArmSide*(Orbit|Side)>0.) {
                // At transverse distance L the two centre rays span
                // at most Gap/L radians. Reserve both outer shoulders
                // in the same angular gate as Score below.
                const double Width=FMath::Max(4.51*FMath::Max(RoomForBoth,Other),(Gap+1.37*(RoomForBoth+Other))/1.09);
                const V Flank=Root+Along*FMath::Min(Gap,Rim)+Side*(FMath::Sign(ArmSide)*Width)+Up*Orbit.Z;
                const double Amount=ActiveBlow*FMath::SmoothStep(.0,Gap,2.*Rim)*
                    FMath::SmoothStep(.0,RoomForBoth,FMath::Abs(ArmSide));
                const V Proposal=FMath::Lerp(Goal,Flank,Amount);
                if(Unobstructed(Proposal).Equals(Proposal,.01)&&!World->SweepTestByChannel(
                    Camera,Proposal,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(ProbeRadius),Q)) StrikeView=Proposal;
            }
        }
        struct FPairFrame {double Far,Near,Separation,Crop;};
        auto FramingAt=[&](V At) {
            const V A=Root-At,B=OpposingRoot-At;
            const double Far=A.Size(),Near=B.Size();
            // Use the same angle at the eye that the lens bisects.
            // Dropping Z makes a clear elevated view seem too wide.
            const double Separation=FMath::Acos(FMath::Clamp(A.GetSafeNormal()|B.GetSafeNormal(),-1.,1.));
            // The approach also needs room for the lateral silhouettes.
            // A low shoulder turn consumes the horizontal gate first.
            const double Azimuth=FMath::Acos(FMath::Clamp(Dir(A)|Dir(B),-1.,1.));
            const double Width=FMath::Max(Separation,Azimuth)+
                FMath::Atan2(1.37*RoomForBoth,Far)+FMath::Atan2(1.37*Other,Near);
            const double Crop=FMath::Max(0.,Width-1.09)*3.+
                FMath::Max(0.,4.51-FMath::Min(Far/RoomForBoth,Near/Other));
            return FPairFrame{Far,Near,Separation,Crop};
        };
        auto Score=[&](V At) {
            const auto [Far,Near,Separation,Crop]=FramingAt(At);
            const double TravelCost=.42*V::Dist(At,Camera)/Reach+.71*V::Dist(At,StrikeView)/Reach;
            const double Pole=World->SweepTestByChannel(At,OpposingRoot,FQuat::Identity,ECC_Camera,
                FCollisionShape::MakeSphere(FMath::Min(48.,Other*.56)),Q)?1.21:0.;
            const double Apparent=FMath::Atan2(1.09*RoomForBoth,Far)+FMath::Atan2(1.09*Other,Near);
            const double Overlap=1.-FMath::SmoothStep(Apparent*.19,Apparent,Separation);
            const double Bonnet=ShowImpact?Exposure(At)*3.1:0.;
            double Hidden=0.;
            if(Chewing>0.) {
                const double ReachGap=V::Distance(FMath::ClosestPointOnSegment(Foe.Pos(),At,FoodAt),Foe.Pos())/Other;
                const double Block=V::Distance(FMath::ClosestPointOnSegment(P,At,FoodAt),P)/RoomForBoth;
                // The two profiles have the same silhouette. The rear
                // one looks through the shoulder and hides the lift.
                Hidden=Chewing*(2.08*(1.-FMath::SmoothStep(.65,1.08,ReachGap))+
                    1.63*(1.-FMath::SmoothStep(.84,1.49,Block))+
                    // A side profile cannot show the bite through a coach.
                    FMath::Max(StreetLens::MealProfile(At-Foe.Pos(),FoodAt-Foe.Pos()),2.4*Masked(At,0.,&FoodAt)));
            }
            const double Veiled=Held?StreetLens::ShieldMask(Camera,At,Root,RoomForBoth,OpposingRoot,Other,
                LoadPoints.Last(1),LoadPoints.Last()):
                ActiveBlow>0.?ActiveBlow*StreetLens::WristMask(Camera-Root,At-Root,HandAt,RoomForBoth):0.;
            const double Passing=Pairing*StreetLens::CrossingMask(At-Root,OpposingRoot-Root,PairTravel,RoomForBoth+Other);
            const double Turn=Pairing*StreetLens::FlankLoss(Camera-Root,At-Root,OpposingRoot-Root,PairTravel,RoomForBoth+Other);
            return Crop+Pole+TravelCost+1.24*FMath::Max(Overlap,Veiled)+Bonnet+Hidden+3.1*Masked(At)+2.4*Passing+1.83*Turn;
        };
        double Best=Score(Eye);
        if(StrikeView!=Goal) {
            const double Value=Score(StrikeView);
            if(Value<Best) {Eye=StrikeView;Best=Value;}
            else {StrikeView=Goal;Best=Score(Eye);}
        }
        if(ShowImpact) {
            // Rotate towards the visible side from the current arm. A
            // clear destination on the far side of a bus would take
            // most of a second to reach at the normal orbit speed.
            const V Along=Dir(Up^LandingFace.ImpactNormal);
            const double Sign=FMath::Sign((Camera-Root)|Along);
            if(LandingRim.IsSet()) {
                // A short rise on this bearing can clear the nearer
                // shoulder before there is time to round the bonnet.
                const V Option=Unobstructed(Root+Rot(39.,(Camera-Root).Rotation().Yaw,0.).Vector()*Reach);
                const double Value=Score(Option);
                if(Value<Best) {Eye=Option;Best=Value;}
            }
            for(double Bank:{-.24,.0,.35,.68}) {
                const V Side=Dir(Along*Sign+LandingFace.ImpactNormal*Bank);
                const V Option=Unobstructed(Root+(Side*.891+Up*.454)*Reach);
                const double Value=Score(Option);
                if(Value<Best) {Eye=Option;Best=Value;}
            }
            if(CounterRun) UE_LOG(LogTemp,Display,TEXT("Impact view %.3f surface %s normal %s old %.2f proposed %.2f"),
                Time,*LandingFace.ImpactPoint.ToCompactString(),*LandingFace.ImpactNormal.ToCompactString(),
                Exposure(Camera),Exposure(Eye));
        }
        if(Chewing>0.) {
            // The player-centred orbit can stop behind a feeding rival
            // even at full extension. Offer the same low shoulder shot
            // from the lip's side of the pair, with the same boom sweep.
            const V Along=Dir(FoodAt-Foe.Pos());
            const V Side=Dir(Up^Along);
            for(double Sign:{-1.,1.}) {
                const V Option=Unobstructed(OpposingRoot+Along*Other+(Side*(Sign*.91)+Up*.24)*Reach);
                const double Value=Score(Option);
                if(Value+.073<Best) {Eye=Option;Best=Value;}
            }
        }
        if(!Screens.IsEmpty()&&FMath::Max(Masked(Eye),Masked(Camera))>0.) {
            // Search above the roof before committing to a long
            // turn round the end of the vehicle. Keep the road in view.
            const double StreetYaw=Orbit.Rotation().Yaw;
            const double PresentYaw=(Camera-Root).Rotation().Yaw;
            const bool KeepSide=Pairing>0.&&FMath::Abs(FMath::FindDeltaAngleDegrees(StreetYaw,PresentYaw))>32.;
            auto OverRoof=[&](double Pitch,double Yaw) {
                const V Along=Rot(Pitch,Yaw,0.).Vector();
                const V Option=Unobstructed(Root+Along*(1.28*Reach));
                const double Value=Score(Option);
                if(Value+.073<Best) {Eye=Option;Best=Value;}
            };
            for(double Pitch:{39.,52.,RoofPitch}) {
                // A passing bus can mask the held flank while the
                // nominal lane is already behind the other fighter.
                if(KeepSide) OverRoof(Pitch,PresentYaw);
                for(double Yaw:{0.,-32.,32.}) OverRoof(Pitch,StreetYaw+Yaw);
            }
            // When the fighters are on opposite pavements, a high
            // street-side orbit can still stare into the far windows.
            // Meet the two roof tangents before choosing the orbit.
            if(Duel&&!Held) for(const auto& Screen:Screens) {
                const V NearBank=Screen.LocalSpace.TransformPosition(Root);
                const V FarBank=Screen.From-Screen.LocalSpace.TransformVector(Up*(.72*Other));
                const double Margin=FMath::Max(0.,ProbeRadius-.21*Other);
                const auto Above=StreetLens::RoofCrossing(Screen.Hull,NearBank,FarBank,Reach,Margin,&Screen.From);
                if(!Above.IsSet()) continue;
                const V RoofPoint=Screen.LocalSpace.InverseTransformPosition(*Above);
                const V Option=Unobstructed(RoofPoint);
                const double Value=Score(Option);
                if(Value+.073<Best) {
                    Eye=Option;
                    Best=Value;
                    const V Here=Screen.LocalSpace.TransformPosition(Camera);
                    if(Option.Equals(RoofPoint,.01)&&FMath::LineBoxIntersection(Screen.Hull,Screen.From,Here,Here-Screen.From))
                        ClearTangent=Option;
                    // Beyond the end, the boom no longer crosses the
                    // near window. Keep the far belly tangent and try
                    // its closest point to the middle of the pan.
                    const bool EndFree=FMath::Min(NearBank.X,Above->X)+FMath::Min(0.,Screen.Travel.X)>Screen.Hull.Max.X+Margin||
                        FMath::Max(NearBank.X,Above->X)+FMath::Max(0.,Screen.Travel.X)<Screen.Hull.Min.X-Margin;
                    if(EndFree&&Option.Equals(RoofPoint,.01)&&Masked(Camera)==0.) {
                        const V FarEave(Above->X,FarBank.Y>NearBank.Y?Screen.Hull.Max.Y:Screen.Hull.Min.Y,Screen.Hull.Max.Z+1.);
                        const V EaveStep=FMath::ClosestPointOnSegment(Screen.LocalSpace.TransformPosition((Camera+Goal)*.5),*Above,FarEave);
                        const V AroundEnd=Screen.LocalSpace.InverseTransformPosition(EaveStep);
                        if(Masked(AroundEnd,.72*Other)==0.&&Unobstructed(AroundEnd).Equals(AroundEnd,.01)) {
                            const double FlankScore=Score(AroundEnd);
                            if(FlankScore<Best) {Eye=AroundEnd;Best=FlankScore;}
                        }
                    }
                }
            }
        }
        if(Best>.5) {
            const V Out=Dir(Orbit);
            double SelectedYaw=0.;
            // Keep the existing side wherever a short pan suffices.
            for(double Offset:{0.,-23.,23.,-48.,48.,-76.,76.,-108.,108.}) {
                const V Option=Unobstructed(Root+(Out.RotateAngleAxis(Offset,Up)*.907+Up*.421)*Reach);
                const double Value=Score(Option);
                if(Value+.073<Best) {Eye=Option;Best=Value;SelectedYaw=Offset;}
            }
            // Turning to fit both shoulders need not lift the eye above
            // the striking arm. Refine the winning turn at profile height
            // before checking one more route through the street.
            if(Duel&&!Held&&SelectedYaw!=0.&&Eye.Z>Goal.Z&&FramingAt(Goal).Crop>0.) {
                const V LowOrbit=Orbit.GetSafeNormal()*Reach;
                auto AtTurn=[&](double Yaw){return Root+LowOrbit.RotateAngleAxis(Yaw,Up);};
                double WideYaw=0.,FittedYaw=SelectedYaw;
                if(FramingAt(AtTurn(FittedYaw)).Crop==0.) {
                    for(int i=0;i<3;i++) {
                        const double Mid=(WideYaw+FittedYaw)*.5;
                        if(FramingAt(AtTurn(Mid)).Crop>0.) WideYaw=Mid;
                        else FittedYaw=Mid;
                    }
                    const V FitEye=AtTurn(FittedYaw);
                    const V Option=Unobstructed(FitEye);
                    if(Option.Equals(FitEye,.01)&&Score(Option)+.073<Best) Eye=Option;
                }
            }
        }
        // A passing coach can leave the upper shoulders visible while
        // shielding the entire trunk. Compare the selected route with
        // the live eye using the low torso in the same forecast.
        if(Duel&&!Held&&!Nearby.IsEmpty()&&!Screens.IsEmpty())
            PassingRoof=Masked(Camera,.72*Other)>Masked(Eye,.72*Other);
    }
    // A solid wall shortens the boom. A rolling front of dust may
    // leave a much better view a few metres to one side. Test both
    // actors through the actual ellipsoids without thinning the fog.
    const bool InReach=Foe.Body&&Foe.Mass>0&&V::DistSquared(P,Foe.Pos())<
        FMath::Square(3.84*(Player.Radius()+Foe.Radius()));
    const V FoePoint=InReach?Foe.Pos()+Up*(Foe.Radius()*.34):Root;
    auto Haze=[&](V At) {
        double Near=0.,Far=0.;
        for(int i=0;i<LitVolumes;i++) {
            Near+=Air[i].Column(At,Root);
            if(InReach) Far+=Air[i].Column(At,FoePoint);
        }
        return FMath::Max(Near,Far)+.34*Near;
    };
    double DustTurn=0.;
    if(LitVolumes&&!Room.IsValid&&!FallingHere&&CounterView<.01&&InReach&&!Held) {
        const double Cloud=Haze(Eye);
        const V Orbit=Eye-Root;
        if(Cloud>.61&&Orbit.Size()>Clearance) {
            const double Far=Orbit.Size();
            const V Out=Dir(Orbit);
            // The camera can follow the underside of a rising plume.
            // Obstructions, the player's chosen side and the distance
            // needed to read the incoming strike all carry a cost.
            auto CostOfView=[&](V At,double Column) {
                const double Width=V::Distance(At,FoePoint)/Foe.Radius();
                const V A=Root-At,B=FoePoint-At;
                const double Overlap=FMath::Abs(Dir(A)|Dir(B));
                const double Pole=World->LineTraceTestByChannel(At,FoePoint,ECC_Camera,Q)?2.7:0.;
                return FMath::Loge(1.+Column)+Pole+.52*FMath::Max(0.,3.84-Width)
                    +.61*FMath::SmoothStep(.922,.999,Overlap)
                    +(.57*V::Dist(At,Camera)+.58*V::Dist(At,Eye))/Far;
            };
            V Open=Eye;
            double Best=CostOfView(Eye,Cloud);
            for(double Yaw:{0.,-29.,29.,-58.,58.,-88.,88.}) for(double Pitch:{12.,32.,53.}) {
                const V Offset=Rot(Pitch,Out.Rotation().Yaw+Yaw,0.).Vector();
                V At=Root+Offset*Far;
                if(Crossing) At=PassAbove(At,RivalCentre+Advance,Radius*1.72+ProbeRadius);
                At=Unobstructed(At);
                if(V::Dist(At,Root)<Clearance) continue;
                const double NewDepth=Haze(At);
                if(NewDepth>.86*Cloud) continue;
                const double Grade=CostOfView(At,NewDepth);
                if(Grade+.09<Best) {Best=Grade;Open=At;}
            }
            DustTurn=FMath::SmoothStep(.61,1.88,Cloud)*FMath::SmoothStep(.05,.42,V::Dist(Open,Eye)/Far);
            Eye=Open;
        }
    }
    // The chase arm slews relative to the moving body. During a
    // fast flight the body alone can outrun the entire slew budget.
    // Carry the eye by the actual solved travel before rotating the
    // arm, stopping that motion at any intervening obstruction.
    const double Limit=Dt*CameraSpeed;
    const double FlightFollow=Profile||SideView||Held||FallingHere||CounterView>0.||Defeat?
        0.:Height*FMath::SmoothStep(.5*Limit,Limit,BodyStep.Size());
    const double Minimum=StreetLens::LaneClearance(RoomForBoth,LaneWeight,V::Dist(Camera,Root-BodyStep),Dt);
    const double FreeDepth=InFlight?((Root-BodyStep-Camera)|CastAxis)-Minimum:0.;
    const V FollowStep=FMath::Lerp(BodyStep*FlightFollow,StreetLens::Recoil(BodyStep,CastAxis,FreeDepth),Casting);
    V CarriedEye=Camera+FollowStep;
    if(!FollowStep.IsNearlyZero()) {
        FHitResult Stop;
        if(World->SweepSingleByChannel(Stop,Camera,CarriedEye,FQuat::Identity,ECC_Camera,
           FCollisionShape::MakeSphere(ProbeRadius),Q))
            CarriedEye=Stop.bStartPenetrating?Camera:Stop.Location;
    }
    // Orbit around the player instead of interpolating across the
    // diameter of the boom when a target crosses behind the shoulder.
    const V Current=CarriedEye-Root,Intended=Eye-Root;
    // A turn towards a clear roof can initially point away from the
    // vehicle. Extending to the full length then moves the lens farther
    // behind the windows. Use the closest point at the desired height
    // on the present bearing, preserving the orbit clearance and final yaw.
    V SlewTo=Intended;
    if(ClearTangent.IsSet()&&Eye.Equals(ClearTangent.GetValue(),.01)) {
        const double AlongRoof=FMath::Max(Minimum,Intended|Dir(Current));
        if(AlongRoof<Intended.Size2D()) SlewTo=Dir(Intended)*AlongRoof+Up*Intended.Z;
    }
    Rot AimArm=SlewTo.Rotation();
    // Closing the horizontal part of the arm can steepen the approach
    // beyond every roof view we searched. Go higher only when the
    // actual two-fighter tangent itself requires that elevation.
    if(AimArm.Pitch>RoofPitch) AimArm.Pitch=FMath::Max(RoofPitch,Intended.Rotation().Pitch);
    if(Duel&&!Room.IsValid) {
        // A retreating eye should keep the landing at street level.
        // Pulling back at constant pitch raises the camera several
        // storeys as the airborne body closes on the current flank.
        const V Path=OpposingRoot-Root+
            (Foe.Body->GetPhysicsLinearVelocity()-Player.Body->GetPhysicsLinearVelocity())*.146;
        const double ClosingSpan=FMath::Max(0.,Dir(Current)|Path);
        const double Toward=FMath::SmoothStep(3.7,7.44,ClosingSpan/RoomForBoth);
        const double SpanLength=FMath::Max(Current.Size2D(),ClosingSpan+3.33*Foe.Radius());
        const double Rail=FMath::RadiansToDegrees(FMath::Atan2(3.29*RoomForBoth,SpanLength));
        AimArm.Pitch=FMath::Lerp(AimArm.Pitch,FMath::Min(AimArm.Pitch,Rail),Toward);
    }
    // A passing roof can move much faster than the two subjects.
    // Use the ordinary slow pan for a stationary duel. A lunge or
    // throw still gets the full pursuit speed.
    double Slew=Restore;
    if(Duel&&!Room.IsValid) {
        const double Pace=FMath::Max(Player.Body->GetPhysicsLinearVelocity().Size2D(),
            Foe.Body->GetPhysicsLinearVelocity().Size2D());
        Slew*=FMath::SmoothStep(.26*RoomForBoth,2.*RoomForBoth,Pace);
    }
    const Rot PriorArm=Current.Rotation();
    const double ChaseRate=49.+135.*Slew;
    Rot Arm=FMath::RInterpConstantTo(PriorArm,AimArm,Dt,ChaseRate);
    // Following the side of a bus rotates the arm even when the
    // player looks straight ahead. Ease that automatic pan at the
    // pivot, before the framing limit has to drag the lens around.
    // Keep full vertical travel and let collision choose the final eye.
    if(LaneWeight>0.&&!Profile) {
        const double Pan=FMath::Lerp(ChaseRate,FMath::Min(ChaseRate,108.),LaneWeight);
        Arm.Yaw=FMath::FixedTurn(PriorArm.Yaw,AimArm.Yaw,Pan*Dt);
    }
    const double ClosingSpeed=FMath::FInterpTo(Current.Size(),SlewTo.Size(),Dt,2.1+4.9*Restore);
    // Keep the first metre of travel gradual as the eye leaves cover.
    // An approaching obstruction can still shorten the arm immediately.
    int32 ScreenX=0,ScreenY=0;
    if(auto* Controller=World->GetFirstPlayerController()) Controller->GetViewportSize(ScreenX,ScreenY);
    const double Aspect=ScreenY>0&&ScreenX>0?double(ScreenX)/ScreenY:16./9.;
    const double LowerHalf=(1.-2.*Tune.CameraMargin)*FMath::Tan(FMath::DegreesToRadians(38.5))/Aspect;
    double Requested=ClosingSpeed;
    if(Follow>0.&&!Room.IsValid) {
        // Fit the loaded foot and the opening in the same gate as the
        // player descends. Leave the existing boom and sweep in control.
        const V Behind=Arm.Vector();
        const V Rise=Behind^Dir(Up^Behind);
        // Give the boom the same lead as a closing fighter. Otherwise
        // the eye is still shortening when the feet reach the street.
        const V Drop=(Player.Body->GetPhysicsLinearVelocity()*.105).GetClampedToMaxSize(RoomForBoth);
        const V Span=BreachPoint-Root-Up*FMath::Min(0.,Drop.Z);
        const double Need=StreetLens::FarReach(Requested,-(Behind|Span),Rise|Span,
            RoomForBoth,.55*RoomForBoth,LowerHalf);
        // Price the extra reach along the arm as it turns. Looking
        // through a trunk to fit more pavement costs the whole strike.
        if(Need>Requested) {
            const V Clear=Unobstructed(Root+Behind*Need,true);
            const double Reach=FMath::Clamp((Clear-Root)|Behind,Requested,Need);
            Requested=FMath::Lerp(Requested,Reach,Follow);
        }
    }
    if(Duel&&!Room.IsValid) {
        // During a throw the foe can pass under the current orbit
        // while the chosen flank is clear. Fit the two silhouettes
        // along the actual arm for this frame, including the descent.
        const V Behind=Arm.Vector();
        const V Lateral=Dir(Up^Behind);
        const V Rise=Behind^Lateral;
        const V Relative=Foe.Body->GetPhysicsLinearVelocity()-Player.Body->GetPhysicsLinearVelocity();
        const V Span=OpposingRoot-Root;
        const double Other=Foe.Radius();
        auto WidthNeeded=[&](V Delta,double Size) {
            return (FMath::Abs(Lateral|Delta)+1.62*Size)/1.22;
        };
        auto Fit=[&](V Delta) {
            const double HeightNeeded=(FMath::Abs(Rise|Delta)+1.48*Other)/.56;
            return (Behind|Delta)+FMath::Max3(WidthNeeded(Delta,Other),HeightNeeded,Other*4.18);
        };
        // Ease in before the rival reaches the lens. The regular boom
        // sweep below remains authoritative for walls and passing buses.
        const double Need=FMath::Max(Fit(Span),Fit(Span+(Relative*.109).GetClampedToMaxSize(1.48*Other)));
        const double NearEye=FMath::SmoothStep(.41,2.38,(Behind|Span)/Other);
        // Keep the same margin as the final foot projection. The
        // release tracker, boom speed and world sweeps still apply.
        Requested=StreetLens::FarReach(Requested,-(Behind|Span),Rise|Span,RoomForBoth,Other,LowerHalf);
        // The release forecast can jump straight to the landing. Track
        // the changing scale of the actual pair while the arm turns.
        // Keep the faster clearance for a rival crossing under the eye.
        if(CounterView>0.&&!Counter.Turning()&& &Foe==&Rival&&Current.Size()>0.&&Requested>Current.Size()) {
            const double PairWidth=WidthNeeded(Span,Player.Radius()+Other);
            const double Track=StreetLens::TrackDistance(Current.Size(),Intended.Size(),FMath::Max(Need,PairWidth),Dt);
            Requested=FMath::Lerp(Requested,FMath::Min(Requested,Track),CounterView);
        }
        Requested=FMath::Lerp(Requested,FMath::Max(Requested,Need),NearEye);
    }
    const double Pursuit=FMath::Min(Requested,Current.Size()+Dt*(136.+3170.*Restore));
    const double Distance=Casting>0.&&!Duel?
        FMath::Lerp(Pursuit,StreetLens::CastReach(Current.Size(),Pursuit,Dt),Casting):Pursuit;
    V Next=Root+Arm.Vector()*Distance;
    // The lane forecast already aims along the clear pavement. Use
    // the finite boom sweep here. Constraining the orbit to an infinite
    // tangent kept it trapped on the wrong side of an oncoming bus.
    double TrappedMargin=0.;
    V Safe=Unobstructed(Next,false,&TrappedMargin);
    // The destination may be clear while the turning boom still
    // looks through a checkout. Judge this step after clipping to
    // the room. Keep the low entry limit under the lintel.
    auto CounterLoss=[&](V At) {
        if(Profile||FallingHere||(!ShowCargo&&!Room.IsValid)) return 0.;
        FCollisionQueryParams Rays(Q);
        Rays.AddIgnoredComponent(Player.Body);
        if(InFlight) Rays.AddIgnoredComponent(Cargo);
        double Loss=0.;
        if(Casting>0.) {
            const V AtLoad=Cargo->Bounds.Origin;
            const V Shoulder=P+Up*(.46*RoomForBoth);
            const auto Stop=Trace(At,AtLoad,0,Player.Body,Cargo);
            const bool Hidden=Stop.bBlockingHit&&V::DistSquared(Stop.ImpactPoint,AtLoad)>1.;
            Loss=Casting*CargoShare*(StreetLens::CastLoss(At,P,Shoulder,AtLoad,RoomForBoth)+(Hidden?2.*RoomForBoth:0.));
        }
        return Loss+StreetLens::CarryMask(At,P,RoomForBoth,LoadPoints,[&](V From,V To) {
            FHitResult Screen;
            if(!World->LineTraceSingleByChannel(Screen,From,To,ECC_Camera,Rays)) return false;
            const auto* Fixture=Parts.Find(Screen.GetComponent());
            return Fixture&&Fixture->Kind==FPart::Prop&&Fixture->Furnished();
        });
    };
    const double HiddenWork=CounterLoss(Safe);
    // Use the same clearance around a passing bus. The sweep still
    // takes priority when the lane itself is blocked.
    if(V::Dist(Safe,Next)>31.||V::Dist(Safe,Root)<Minimum||HiddenWork>0.) {
        // The free arcs on either side of a shopfront are disconnected.
        // Look for a continuation of this arc before turning into the
        // glass. Retain the old direction as a candidate, not just the
        // opposite end of the new boom.
        auto Error=[&](V At) {
            const double Gap=FMath::Max(0.,Minimum-V::Dist(At,Root));
            const double Jump=FMath::Max(0.,V::Dist(At,Camera)-Dt*2160.);
            return V::Dist(At,Next)+3.6*Jump+6.9*Gap+CounterLoss(At);
        };
        double Best=Error(Safe);
        auto Try=[&](Rot Orientation,double Reach) {
            Orientation.Pitch=FMath::Clamp(Orientation.Pitch,-39.,73.);
            const V Candidate=Unobstructed(Root+Orientation.Vector()*Reach);
            const double CostOfMove=Error(Candidate);
            if(CostOfMove<Best) {Best=CostOfMove;Safe=Candidate;}
        };
        Try(Current.Rotation(),Current.Size());
        Try(Current.Rotation(),Distance);
        // From a high lock, the next azimuth can cross a suspended
        // signal while the full descent still fits on this bearing.
        // Price that step against the same clipped orbit and hold.
        if(Duel&&!Room.IsValid&&!FallingHere&&Arm.Pitch<PriorArm.Pitch) {
            const V LowerEye=Root+Rot(Arm.Pitch,PriorArm.Yaw,0.).Vector()*Current.Size();
            const double LowerCost=Error(LowerEye);
            if(LowerCost<Best&&V::DistSquared(Camera,LowerEye)<=Limit*Limit&&
               Unobstructed(LowerEye).Equals(LowerEye,.01)&&
               !World->SweepTestByChannel(Camera,LowerEye,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(24.),Q)) {
                Safe=LowerEye;
                Best=LowerCost;
            }
        }
        if(LaneWeight>0.) {
            const double Gap=FMath::FindDeltaAngleDegrees(Arm.Yaw,AimArm.Yaw);
            for(double Fraction:{.33,.67,1.}) {
                Try(Rot(Arm.Pitch,Arm.Yaw+Fraction*Gap,0.),FMath::Max(Distance,Minimum));
            }
        }
        const double Step=FMath::Min(11.,Dt*184.);
        const double Reach=FMath::Max(Minimum,Distance);
        if(HiddenWork>0.) {
            for(double Yaw:{-Step,0.,Step})
                Try(PriorArm+Rot(Step,Yaw,0),Current.Size());
        }
        for(double Yaw:{0.,-Step,Step}) {
            for(double Pitch:{0.,-Step,Step}) Try(Arm+Rot(Pitch,Yaw,0),Reach);
        }
        // An approaching vehicle or a moving beam can consume the whole
        // local arc. Only then take the closest clear line out of danger.
        if(V::Dist(Safe,Root)<RoomForBoth*1.59) {
            for(double Pitch:{-16.,16.,31.,53.}) {
                for(double Yaw:{0.,-19.,19.,-38.,38.}) Try(Arm+Rot(Pitch,Yaw,0),Reach);
            }
            if(V::Dist(Safe,Root)<RoomForBoth*1.59) {
                // A moving fragment may cover the high boom pivot without
                // obscuring the body. Probe the ribs from both shoulders
                // before discarding the whole visible side of the street.
                const V Side=Dir(Up^Current);
                for(double Offset:{0.,-.46,.46}) {
                    const V Start=P+(Side*Offset+Up*.22)*Player.Radius();
                    FHitResult RibHit;
                    World->SweepSingleByChannel(RibHit,Start,Next,FQuat::Identity,ECC_Camera,
                        FCollisionShape::MakeSphere(17.),Q);
                    const V Option=RibHit.bBlockingHit?RibHit.Location:Next;
                    if(V::Dist(Option,Root)<Minimum||Error(Option)>=Best) continue;
                    World->LineTraceSingleByChannel(RibHit,Option,Root,ECC_Camera,Q);
                    if(!RibHit.bBlockingHit) {Safe=Option;Best=Error(Option);}
                }
            }
            if(V::Dist(Safe,Root)<RoomForBoth*1.41&&V::Dist(Eye,Root)>Clearance) Safe=Eye;
        }
    }
    // A bus alongside a building can cut the orbit into separate
    // arcs. First try a short lateral step if the spherical path
    // stalls on a pole. Spend the full clearance on the current side
    // before cutting to an unobstructed view of both combatants.
    if(Duel&&!Room.IsValid) {
        // Use the same rays as the search above. Mixing ground bearings
        // and eye angles makes the correction fight the orbit every tick.
        auto Alignment=[&](V At){return (Root-At).GetSafeNormal()|(OpposingRoot-At).GetSafeNormal();};
        const double Step=Dt*(1260.+Player.Body->GetPhysicsLinearVelocity().Size2D());
        // A throw can overtake a shortening boom. Look along the
        // fighter's relative flight before taking a shortcut across
        // the street. Step sideways on the current arc while there
        // is still room to keep the impact in front of the lens.
        const V Flight=Foe.Body->GetPhysicsLinearVelocity()-Player.Body->GetPhysicsLinearVelocity();
        const V LeadPoint=OpposingRoot+(Flight*.30).GetClampedToMaxSize(4.2*RoomForBoth);
        auto Framing=[&](V At) {
            return FMath::Min(Alignment(At),(Root-At).GetSafeNormal()|(LeadPoint-At).GetSafeNormal());
        };
        const V LastArm=Camera+BodyStep-Root;
        auto Flank=[&](V Proposed) {
            return Unobstructed(Root+StreetLens::FlankStep(LastArm,Proposed,Dt));
        };
        const bool Overtaken=Framing(Safe)<.71&&
            ((Flight|Dir(Current))>0.||Alignment(Safe)<.71);
        if(Overtaken) {
            const double Turn=FMath::RadiansToDegrees(Step/FMath::Max(Current.Size2D(),Minimum));
            auto Merit=[&](V At) {
                return Framing(At)-.14*V::Dist(At,Eye)/Back;
            };
            for(double Yaw:{-Turn,Turn,0.}) {
                const V Candidate=Flank(Current.RotateAngleAxis(Yaw,Up));
                if(V::Dist(Candidate,Root)<Minimum||V::Dist(Candidate,Camera)>Step+BodyStep.Size()+1.||
                    Merit(Candidate)<=Merit(Safe)) continue;
                if(!World->SweepTestByChannel(Camera,Candidate,FQuat::Identity,ECC_Camera,
                    FCollisionShape::MakeSphere(24.),Q)) Safe=Candidate;
            }
        }
        // The large foreground probe can stop at the same mast every
        // tick. Advance tangentially while the selected lane would
        // clear the opponent. Keep both the arm and eye sweeps.
        // Test the stall in world space and on the moving fighter.
        // A fast release can pan well with a stationary world eye.
        const double StallTravel=Dt*(1260.*.25);
        if(PassingRoof&&V::Dist(Safe,Camera)<StallTravel&&
           V::Dist(Safe,Camera+BodyStep)<StallTravel) for(const V& Mast:Nearby) {
            const V LensArc=StreetLens::MastStep(Camera-Root,Eye-Root,Mast-Root,Step,Dt);
            if(LensArc.Equals(Camera-Root,.01)) continue;
            const V PostEye=Unobstructed(Root+LensArc);
            const double Progress=V::Dist2D(Safe,Eye)-V::Dist2D(PostEye,Eye);
            if(Progress>1.&&V::Dist(PostEye,Root)>Minimum&&V::Dist(PostEye,Camera)<=Step+1.&&
                FMath::Abs(FMath::FindDeltaAngleDegrees((PostEye-Root).Rotation().Yaw,(Camera-Root).Rotation().Yaw))<=Dt*184.&&
                !World->SweepTestByChannel(Camera,PostEye,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(24.),Q))
                Safe=PostEye;
        }
        // A stall can happen on a clear but foreshortened side,
        // including behind a feeding opponent. Try sliding there too.
        // Reserve an abrupt cut for an actual loss of framing below.
        if(V::Dist(Safe,Eye)>RoomForBoth*2.7&&
            V::Dist(Safe,Eye)>V::Dist(Camera,Eye)-Step*.51) {
            const V Direct=Camera+(Eye-Camera).GetClampedToMaxSize(Step);
            const V Turned=StreetLens::FlankStep(LastArm,Direct-Root,Dt);
            const V Slide=Unobstructed(Root+StreetLens::SlideStep(Camera-Root,Turned,Minimum));
            // Clipping the turning arm can turn a short slide into a
            // full retraction. Keep the swept orbit in that case.
            if(V::Dist(Slide,Camera)<=Step+1.&&StreetLens::DuelSlide(Camera-Root,Slide-Root,Minimum)&&
                (!Overtaken||Framing(Slide)>=Framing(Safe))&&
                V::Dist(Slide,Root)>Minimum&&V::Dist(Slide,Eye)<V::Dist(Safe,Eye)-Step*.25&&
                !World->SweepTestByChannel(Camera,Slide,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(24.),Q))
                Safe=Slide;
            else if(Alignment(Safe)<.17) {
                V Best=Safe;
                double Penalty=DBL_MAX;
                // Keep the horizon and the shoulder side on a cut.
                const V FacingAway=Dir(Root-OpposingRoot);
                for(double Yaw:{-56.,56.,-78.,78.,-31.,31.}) {
                    const V Offset=FacingAway.RotateAngleAxis(Yaw,Up);
                    const V At=Unobstructed(Root+(Offset*5.77+Up*2.54)*RoomForBoth);
                    const double Dot=Alignment(At);
                    if(Dot<.59||V::Dist(Root,At)<4.03*RoomForBoth||
                        V::Dist(OpposingRoot,At)<4.03*Foe.Radius()) continue;
                    const double Obstruction=World->LineTraceTestByChannel(At,OpposingRoot,ECC_Camera,Q)?4.:0.;
                    const double CostOfMove=Obstruction+FMath::Abs(Dot-.79)*2.1+V::Dist(At,Goal)/Back;
                    if(CostOfMove<Penalty) {Best=At;Penalty=CostOfMove;}
                }
                if(Penalty<DBL_MAX) {
                    Safe=Best;
                    Lens=((Root-Best).GetSafeNormal()+(OpposingRoot-Best).GetSafeNormal()).Rotation();
                    if(Review) UE_LOG(LogTemp,Display,TEXT("Occluded exchange cut %.3f"),Time);
                }
            }
        }
    }
    // A falling beam can remove the last usable arc during a physics
    // step. Cut once on that step, before the near plane enters the skin.
    if(FallingHere&&(V::Dist(Safe,P)<RoomForBoth*1.94||V::Dist(Safe,Camera)>Dt*3470.+57.)) {
        ShowFailure();
        return;
    }
    // The wide frame probe anticipates an obstacle before it reaches
    // the lens. Spend that clearance on a smooth approach, provided
    // the real near plane and line of sight remain clear throughout.
    auto CanEase=[&](V At) {
        return (!Crossing||V::Dist(At,RivalCentre)>Radius*1.53+ProbeRadius)&&V::Dist(At,Root)>=Minimum&&
           !World->SweepTestByChannel(Root,At,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(ProbeRadius),Q)&&
           !World->SweepTestByChannel(Camera,At,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(18.),Q);
    };
    // Retraction can start the wide framing probe inside a trunk even
    // though the lens is still clear. A stationary eye would request
    // that same blocked step forever. Sweep the wide lens along its
    // actual travel, keeping the narrow boom clear to the player.
    if(TrappedMargin>0.&&!Room.IsValid&&!FallingHere&&!Duel&&!ShowCargo&&
       Safe.Equals(Camera,.01)&&V::DistSquared(Root,Next)<V::DistSquared(Root,Camera)) {
        const V Ease=Camera+(Next-Camera).GetClampedToMaxSize(Limit);
        if(CanEase(Ease)&&!World->SweepTestByChannel(Camera,Ease,FQuat::Identity,ECC_Camera,
                FCollisionShape::MakeSphere(TrappedMargin),Q)) Safe=Ease;
    }
    const V TravelToEye=Safe-CarriedEye;
    if(!FallingHere&&TravelToEye.SizeSquared()>Limit*Limit) {
        const V Ease=CarriedEye+TravelToEye.GetClampedToMaxSize(Limit);
        if(CanEase(Ease)) Safe=Ease;
    }
    if(Duel&&!Room.IsValid&&!FallingHere) {
        const V At=Root+StreetLens::Descend(Camera+BodyStep-Root,Safe-Root,Dt);
        if(!At.Equals(Safe,.01)&&CanEase(At)&&!World->LineTraceTestByChannel(At,OpposingRoot,ECC_Camera,Q))
            Safe=At;
    }
    if(Review&&(CounterRun||MasonryRun)) {
        FHitResult Contact;
        World->SweepSingleByChannel(Contact,Root,Goal,FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(ProbeRadius),Q);
        if(CounterRun&&Profile&&!Closing&&Foe.Body&&Foe.Mass>0.) {
            // Validate against the existing vehicle collision, independent
            // of the camera's forecast. Sample both shoulders and the core.
            const V SeenRoot=TrackedPosition()+Up*(.38*Foe.Radius());
            const V AcrossBody=Dir(Up^(SeenRoot-Safe))*(.67*Foe.Radius());
            FCollisionQueryParams SightTest;
            auto HiddenAt=[&](V Target) {
                int Obscured=0;
                for(double Side:{-1.,0.,1.}) {
                    const V At=Target+AcrossBody*Side;
                    FHitResult Screen;
                    for(auto* Vehicle:Vehicles) if(Vehicle->LineTraceComponent(Screen,Safe,At,SightTest)) {
                        ++Obscured;
                        break;
                    }
                }
                return Obscured;
            };
            UE_LOG(LogTemp,Display,TEXT("Traffic sight %.3f hidden %d lockDt %.7f distant %d duel %d"),
                Time,HiddenAt(SeenRoot),Dt,int(V::DistSquared(P,Foe.Pos())>=FMath::Square(16.*RoomForBoth)),int(Duel));
            UE_LOG(LogTemp,Display,TEXT("Traffic trunk %.3f hidden %d approaching %d"),
                Time,HiddenAt(SeenRoot-Up*(.72*Foe.Radius())),int(PassingRoof));
        }
        UE_LOG(LogTemp,Display,TEXT("Exchange view %.3f player %s foe %s goal %s eye %s result %s lane %.2f facing %.2f object %s"),
            Time,*P.ToCompactString(),*Foe.Pos().ToCompactString(),*(Goal-Root).ToCompactString(),
            *(Eye-Root).ToCompactString(),*(Safe-Root).ToCompactString(),LaneWeight,View.Yaw,*GetNameSafe(Contact.GetComponent()));
    }
    Camera=Safe;
    if(Demolition&&Review&&InReach&&LitVolumes) UE_LOG(LogTemp,Display,
        TEXT("Dust sight %.3f through %.3f desired %.3f alternate %.3f active %.2f mass %.1f"),
        Time,Haze(Camera),Haze(Goal),Haze(Eye),DustTurn,Player.Mass);
    const double Lead=V::Dist(Camera,P)*(.47+.25*CounterView);
    V Aim=Profile||SideView?P+(Pivot-P).GetClampedToMaxSize(Lead):Pivot+View.Vector()*Player.Radius()*(2.2-1.74*Height)*(1.-CarryFraming)*(1.-LaneWeight);
    Aim=FMath::Lerp(Aim,P+(Pivot-P).GetClampedToMaxSize(Lead),FMath::Max(CounterView,Towering));
    if(ArrivalRun&&HuntTarget.IsValid()) {
        const V Meal=HuntTargetPoint;
        const V Delta=Dir(Camera-P);
        UE_LOG(LogTemp,Display,TEXT("Meal view %.3f focus %.2f lane %.2f profile %d target %d azimuth %.1f height %.1f meal %.1f"),
            Time,HuntView,LaneWeight,int(Profile),int(HuntTarget.Get()==Player.Grip.Get()),
            FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(Delta|-Player.Facing,-1.,1.))),
            Camera.Z-P.Z,(Meal-P)|Player.Facing);
    }
    if(HuntView>0.) {
        const V Subject=P+Up*(.44*RoomForBoth);
        const V Rays=FMath::Lerp((Subject-Camera).GetSafeNormal(),(HuntTargetPoint-Camera).GetSafeNormal(),.44);
        Aim=FMath::Lerp(Aim,Camera+Rays*Back,HuntView);
    }
    if(DustTurn>0.) Aim=FMath::Lerp(Aim,Root+(FoePoint-Root)*.37,DustTurn);
    if(RiseView>0.) {
        const V Target=Player.StrokePoint(Windup,.82);
        Aim=FMath::Lerp(Aim,FMath::Lerp(P+Up*.44*RoomForBoth,Target,.39),RiseView);
    }
    if(Follow>0.) {
        // The hole stays put while the fist and chips fall. Frame the
        // two sight lines after the boom retracts against the scenery.
        const V BodyRay=P+Up*.44*RoomForBoth-Camera;
        const V StrikeRay=BreachPoint-Camera;
        const V Rays=FMath::Lerp(BodyRay.GetSafeNormal(),StrikeRay.GetSafeNormal(),.44);
        Aim=FMath::Lerp(Aim,Camera+Rays*BodyRay.Size(),Follow);
    }
    if(Duel) {
        // Bisect the visible angle, not the world-space separation.
        // Pull the centre toward the larger subject in a close pass.
        const V A=Root-Camera,B=OpposingRoot-Camera;
        const double Share=FMath::Clamp(.5+.47*(FMath::Atan2(Foe.Radius(),B.Size())-
            FMath::Atan2(RoomForBoth,A.Size())),.24,.68);
        const V Bisector=FMath::Lerp(A.GetSafeNormal(),B.GetSafeNormal(),Share);
        const double Include=(1.-FMath::SmoothStep(13.,16.,V::Dist(P,Foe.Pos())/RoomForBoth))*
            (1.-FMath::SmoothStep(1.04,1.58,FMath::Acos(FMath::Clamp(A.GetSafeNormal()|B.GetSafeNormal(),-1.,1.))));
        Aim=FMath::Lerp(Aim,Camera+Bisector*A.Size(),Include);
    }
    if(ShowCargo&&!Duel&&CarryFraming>0.f) {
        // Bisect the two actual sight rays after the camera sweep.
        // A shelf can force the lens right over the animal during a
        // throw. A midpoint in world space then loses the near hand.
        const V Near=P+Up*(.46*RoomForBoth)-Camera;
        const V Far=FramedAt-Camera;
        const V Focus=FMath::Lerp(Near.GetSafeNormal(),Far.GetSafeNormal(),.49);
        if(!Focus.IsNearlyZero())
            Aim=FMath::Lerp(Aim,Camera+Focus.GetSafeNormal()*Near.Size(),double(CarryFraming));
    }
    const double Deflection=FMath::Max3(FMath::Max3(Height,Towering,double(CarryFraming)),Follow+RiseView,FMath::Clamp(V::Dist(Camera,Goal)/228.,0.,1.));
    const Rot Facing=FMath::Lerp(View,(Aim-Camera).Rotation(),Profile||SideView||Player.Charge>0||Player.Swing>0?1.:FMath::Max(HuntView,Deflection));
    const Rot Turn=FMath::RInterpTo(Lens,Facing,Dt,19);
    // The first distant prey changes both the boom and the aim.
    // Bring in automatic tracking gradually. Keep ordinary aiming and
    // the projected foot and shoulder limits in control throughout.
    const double Pickup=HuntView>0.?FMath::SmoothStep(.0,.48,double(StageTime)):1.;
    const Rot Smoothed=FMath::RInterpConstantTo(Lens,Turn,Dt,FMath::Lerp(32.,275.,Pickup));
    // Even in a narrow doorway keep the body in the central portion
    // of the frame. Aim down the boom as its actual length changes.
    const Rot Centre=(P+Up*Player.Radius()*.51-Camera).Rotation();
    const double OldYaw=Lens.Yaw,OldPitch=Lens.Pitch;
    Lens=Centre;
    const double YawRoom=CarryFraming>0.f&&!Duel&&!Profile?
        StreetLens::CarryYaw(V::Dist2D(P,Camera),Player.Radius(),CarryFraming):
        Duel?StreetLens::DuelYaw(Centre.Pitch,OldPitch):21.;
    Lens.Yaw+=FMath::Clamp(FMath::FindDeltaAngleDegrees(Centre.Yaw,Smoothed.Yaw),-YawRoom,YawRoom);
    // The true pitch to the feet changes quickly as a second body
    // passes the camera and raises the eye. Bound the lens against the
    // projection of the sole, without changing the player's strike aim.
    // Side-on collisions can put the opponent in front of the lens
    // even while its body is still a few metres from the player.
    // Lead a short exchange and let go as the two bodies move apart.
    double Pair=0.;
    if(Crossing&&!Held&&Tune.CameraPair>0.) {
        const double Bearing=FMath::FindDeltaAngleDegrees(Centre.Yaw,(RivalCentre-Camera).Rotation().Yaw);
        Pair=Tune.CameraPair*FMath::SmoothStep(0.,.46,double(ExchangeHold))*
            (1.-FMath::SmoothStep(58.,77.,FMath::Abs(Bearing)));
        const double Bias=FMath::Clamp(Bearing*.5,-25.,25.);
        const double Error=FMath::FindDeltaAngleDegrees(Lens.Yaw,Centre.Yaw+Bias);
        const double Demand=FMath::FindDeltaAngleDegrees(OldYaw,Lens.Yaw+Error*Pair);
        // Keep the eye on the separation. Let the boom swing back
        // gently until a deliberate change of aim calls for more speed.
        // A lane change rotates the boom even when aim stays still.
        // Accelerate only the part of a guided turn that actually
        // takes the lens toward the player's selected bearing.
        const double ToView=FMath::FindDeltaAngleDegrees(OldYaw,View.Yaw);
        const double Steering=Demand*ToView>0.?FMath::Abs(ToView):0.;
        const double Away=FMath::Lerp(FMath::Abs(FMath::FindDeltaAngleDegrees(Centre.Yaw,View.Yaw)),
            Steering,LaneWeight);
        const double Rate=FMath::Lerp(51.+53.*Pair,275.,FMath::SmoothStep(15.,29.,Away));
        const double Guided=OldYaw+FMath::Clamp(Demand,-Rate*Dt,Rate*Dt);
        Lens.Yaw=Centre.Yaw+FMath::Clamp(FMath::FindDeltaAngleDegrees(Centre.Yaw,Guided),-25.,25.);
    }
    const V Heading=Rot(0,Lens.Yaw,0).Vector();
    const double VerticalRoom=FMath::RadiansToDegrees(FMath::Atan(LowerHalf));
    // The projected depth of a planted toe is its component along
    // the lens heading. Using radial distance clips off-axis feet.
    auto SoleLimit=[&](const FCreature& Body,V Travel=V::ZeroVector) {
        auto FloorAngle=[&](V Point) {
            const V Ray=Point+Travel-Camera;
            return FMath::RadiansToDegrees(FMath::Atan2(Ray.Z,FMath::Max(1.,Ray|Heading)));
        };
        double Pitch=FloorAngle(Body.Pos()-Up*Body.Radius());
        for(const auto& Plant:Body.Plants)
            if(Plant.Floor.IsValid()) Pitch=FMath::Min(Pitch,FloorAngle(Plant.Point));
        // A foot leaving the road can still fill the bottom of the view.
        // Keep tracking the ankle during the swing and through plant swaps.
        if(Body.UsesPads()&&Body.Feet.Num()>=10) for(int i=0;i<4;i++) {
            if(Body.Severed&(1<<i)) continue;
            const V SolePoint=Body.Feet[i+6]-Up*(.079*Body.Radius());
            Pitch=FMath::Min(Pitch,FloorAngle(SolePoint));
        }
        return Pitch+VerticalRoom;
    };
    // When the rival crosses under the lens, use the actual top of
    // the far shoulder to measure the available downward pitch.
    double MinPitch=-12.;
    double Sole=SoleLimit(Player);
    double FootLimit=0.;
    if(Duel||Pair>0.) FootLimit=SoleLimit(Foe);
    if(Duel&&!Room.IsValid&&!Player.Pose.IsEmpty()) {
        const V FootTravel=Foe.Body->GetPhysicsLinearVelocity()*.105;
        // Look a short distance ahead when a released foot is closing
        // on the eye. A rising leg still has to clear its current pose.
        const double ApproachRate=FMath::SmoothStep(.04,.62,-(Heading|FootTravel)/Foe.Radius());
        // During a pivot the loaded hip can hang below the planted
        // heel. Include the same projected outline for both sides.
        const V NearBody=BodyPitchLimits(Player,V::ZeroVector,Camera,Heading,VerticalRoom);
        Sole=FMath::Min(Sole,NearBody.X);
        const V Extent=BodyPitchLimits(Foe,FootTravel,Camera,Heading,VerticalRoom);
        // Long steps can use the space reserved above the other
        // fighter. Share the remaining margin instead of forcing the
        // full lower margin and cutting off the far shoulder.
        double Crown=FMath::Max(NearBody.Z,Extent.Z);
        if(Crown>Sole&&((OpposingRoot-Camera)|Heading)>1.3*Foe.Radius()) {
            const double EdgeRoom=FMath::RadiansToDegrees(
                FMath::Atan(FMath::Tan(FMath::DegreesToRadians(38.5))/Aspect))-VerticalRoom;
            const double Trim=FMath::Min(.5*(Crown-Sole),.84*EdgeRoom);
            Sole+=Trim;
            Crown-=Trim;
        }
        FootLimit=FMath::Min(FootLimit,Extent.X);
        const double NextFoot=FMath::Min(SoleLimit(Foe,FootTravel),Extent.Y);
        FootLimit+=ApproachRate*FMath::Clamp(NextFoot-FootLimit,-7.3,0.);
        const double Foot=FootLimit;
        // A retreating ankle can end paired framing in one tick. Keep
        // measuring the available room above both shoulders as the
        // lens returns so that the lower bound never jumps by 9 degrees.
        MinPitch=FMath::Clamp(Crown-Centre.Pitch,-21.,-12.);
        Pair=FMath::Max(Pair,FMath::SmoothStep(7.,11.,Centre.Pitch-Foot));
    }
    // When the hip sinks through the pivot, spend the measured
    // headroom above the two shoulders before cropping a loaded foot.
    const double MaxPitch=FMath::Clamp(Sole-Centre.Pitch,Duel&&!Room.IsValid?MinPitch:-11.,12.);
    double Pitch=FMath::FindDeltaAngleDegrees(Centre.Pitch,Smoothed.Pitch);
    if(Pair>0.) {
        // A foot passing behind the optical centre projects nearly
        // straight down. Bring it into the frame as it clears the eye.
        // Only the opponent's correction is rate limited. A wall can
        // still retract the boom or a player can aim down immediately.
        const double Depth=((Duel?OpposingRoot:RivalCentre)-Camera)|Heading;
        const double Weight=Pair*FMath::SmoothStep(.04,1.58,Depth/Foe.Radius());
        const double Include=FMath::Lerp(Sole,FMath::Min(Sole,FootLimit),Weight);
        const double PairLimit=FMath::Max(Include,OldPitch-(Duel?78.:49.)*Dt);
        Pitch=FMath::Min(Pitch,PairLimit-Centre.Pitch);
    }
    // As the opponent drops out of the lower edge, ease the return
    // inside the same player-centred bounds. A sudden change in visible
    // feet should not whip the lens back up on the next frame.
    if(Pair>0.||Duel) Pitch=FMath::Min(Pitch,OldPitch+58.*Dt-Centre.Pitch);
    Lens.Pitch+=FMath::Clamp(Pitch,MinPitch,MaxPitch);
    // Keep the eye on the player through release. Introduce the
    // street look-ahead and opponent framing with the same blend as
    // the pivot, after the boom has cleared the real obstacles.
    if(Restore<1.) Lens=FMath::Lerp((Root-Camera).Rotation(),Lens,Restore);
    if(CounterRun) UE_LOG(LogTemp,Display,
        TEXT("Grip lens %.3f centre %.2f sole %.2f smoothed %.2f foot %.2f pair %.3f final %.2f eye %s player %s"),
        Time,Centre.Pitch,Sole,Smoothed.Pitch,FootLimit,Pair,Lens.Pitch,*Camera.ToCompactString(),*P.ToCompactString());
}

void AStreetPawn::CalcCamera(float Dt,FMinimalViewInfo& Out)
{
    if(!Street) {Super::CalcCamera(Dt,Out);return;}
    auto& S=*Street;
    Out.Location=S.Camera;
    Out.Rotation=S.Lens; Out.FOV=StreetLens::FOV;
    if(S.Filth&&S.Filth->RouteCamera(Out)) return;
    if(S.Fauna&&S.Fauna->RouteCamera(Out)) return;
    // At arm's length a retracted eye needs a wider field than an
    // unobstructed chase. Match the gate used by the projection below.
    if((S.Orbit()||S.CarryFraming>0.f)&&S.Player.Body&&S.BurialClip<=0) {
        const double Close=StreetLens::OrbitFOV(S.Lens.UnrotateVector(S.Player.Pos()-S.Camera),S.Player.Radius());
        // When an obstruction compresses the boom during a lift, allow
        // the same close lens through the release and its recovery.
        Out.FOV=FMath::Lerp(double(StreetLens::FOV),Close,S.Orbit()?1.:double(S.CarryFraming));
    }
    // Shake the lens about the eye. Neither the collision sweep nor
    // the direction used to aim the next strike inherits this rotation.
    const double KickAge=S.Time-S.LensKickAt;
    const bool Recoiling=KickAge>=0.&&KickAge<.15;
    if(S.Shake>0.f||Recoiling) {
        const double Amplitude=FMath::Min(1.,S.Shake*3.1);
        double Pitch=Amplitude*FMath::Sin(48.*S.Time),Yaw=Amplitude*FMath::Sin(37.*S.Time);
        if(Recoiling) {
            // Pitch for a head-on blow. Keep the existing angular limits.
            const V Local=S.Lens.UnrotateVector(S.LensKick)*FMath::Square(1.-KickAge/.15);
            Pitch=FMath::Clamp(Pitch+Local.Z-.75*Local.X,-1.,1.);
            Yaw=FMath::Clamp(Yaw+Local.Y,-1.,1.);
        }
        const double Scale=S.Tune.CameraShake;
        Out.Rotation+=Rot(1.34*Pitch*Scale,.67*Yaw*Scale,.88*Amplitude*Scale*FMath::Cos(28.*S.Time));
        Out.FOV=FMath::Min(StreetLens::MaxFOV,Out.FOV+float(4.2*FMath::Square(Amplitude*Scale)));
    }
    // A wall can shorten the boom while the grounded hip continues
    // its pivot. Fit the actual outline after recoil, including roll
    // allowance. This is a lock-on correction, never a mouse input.
    if(S.Orbit()&&S.Targeting()&&!S.Held&&S.Player.Body&&S.Tune.CameraPair>0.&&S.BurialClip<=0) {
        const double Depth=((S.Player.Pos()-Out.Location)|Out.Rotation.Vector())/S.Player.Radius();
        if(Depth>0.&&Depth<4.6) {
            const double Mix=FMath::Clamp(double(S.Tune.CameraPair),0.,1.);
            const double Tight=1.-FMath::SmoothStep(3.35,4.6,Depth);
            Out.FOV=FMath::Max(Out.FOV,float(FMath::Lerp(double(StreetLens::FOV),double(StreetLens::MaxFOV),Mix*Tight)));
            // A steep lock can look behind the plumb line through
            // the eye. Use the actual lens basis to measure that heel.
            const V Heading=Out.Rotation.Vector();
            const double Half=FMath::RadiansToDegrees(FMath::Atan(
                FMath::Tan(FMath::DegreesToRadians(.5*Out.FOV))/Out.AspectRatio))-1.4;
            const V Limit=BodyPitchLimits(S.Player,V::ZeroVector,Out.Location,Heading,Half,Out.Rotation.RotateVector(Up));
            // Once the body alone fills the gate, share the error at
            // both edges instead of following a single swinging foot.
            const double High=FMath::Max(Limit.X,.5*(Limit.X+Limit.Z));
            const double Low=FMath::Min(Limit.Z,High);
            const double Pitch=FMath::Clamp(0.,Low,High);
            Out.Rotation.Pitch+=FMath::Clamp(Pitch,-16.,10.)*Mix*FMath::SmoothStep(0.,.2,Tight);
        }
    }
    if(S.RouteEye.IsSet()) {
        Out.Location=S.RouteEye->At;Out.Rotation=S.RouteEye->Look;Out.FOV=S.RouteEye->FOV;
        if(S.Frame>48&&S.WingsRun&&!S.ProfileRun) S.SurfaceMap(Out);
        return;
    }
    if(S.ControlRun||((S.SidewalkRun||S.CounterRun||S.MasonryRun)&&S.Rival.Body&&S.Rival.Mass>0&&V::DistSquared(S.Player.Pos(),S.Rival.Pos())<1250.*1250.)) {
        const FTransform Eye(Out.Rotation,Out.Location);
        const double Project=.5/FMath::Tan(FMath::DegreesToRadians(Out.FOV*.5));
        auto Bounds=[&](const FCreature& G) {
            double Left=DBL_MAX,Right=-DBL_MAX,Top=DBL_MAX,Bottom=-DBL_MAX;
            for(auto* MeshBody:{G.Hide,G.Tendon,G.Legs}) {
                if(!MeshBody||!MeshBody->IsVisible()) continue;
                const auto* SkinData=MeshBody->GetProcMeshSection(0);
                if(!SkinData) continue;
                const auto& X=MeshBody->GetComponentTransform();
                // Trace the actual centres of the rings on both animals.
                // Two retreating hands can cross in screen space while the
                // centreline of each forearm is individually straight.
                if(S.CounterRun&&MeshBody==G.Tendon) {
                    const int N=S.LoadScan(G.Anatomy)[0].Rims[0].Num();
                    const auto& Points=SkinData->ProcVertexBuffer;
                    if(N>0&&Points.Num()>=N*FSkinStrip::ArmRows) {
                        FString Path;
                        for(int k=0;k<=4;k++) {
                            const int First=N*(k*FSkinStrip::Forearm/4);
                            V Centre=V::ZeroVector;
                            for(int j=0;j<N;j++) Centre+=Points[First+j].Position;
                            const V D=Eye.InverseTransformPosition(X.TransformPosition(Centre/N));
                            const double Scale=1440.*Project/FMath::Max(1.,D.X);
                            Path+=FString::Printf(TEXT(" %.0f,%.0f,%.0f"),720.+Scale*D.Y,405.-Scale*D.Z,D.X);
                        }
                        UE_LOG(LogTemp,Display,TEXT("Arm path %.3f %s%s"),S.Time,
                            &G==&S.Player?TEXT("player"):TEXT("rival"),*Path);
                    }
                }
                for(int Section=0;Section<(MeshBody==G.Legs?2:1);++Section) {
                    const auto* SurfaceData=MeshBody->GetProcMeshSection(Section);
                    if(!SurfaceData) continue;
                    for(const auto& Vertex:SurfaceData->ProcVertexBuffer) {
                        const V D=Eye.InverseTransformPosition(X.TransformPosition(Vertex.Position));
                        if(D.X<=1.) continue;
                        const double U=.5+Project*D.Y/D.X;
                        Left=FMath::Min(Left,U); Right=FMath::Max(Right,U);
                        const double Down=.5-Project*(16./9.)*D.Z/D.X;
                        Top=FMath::Min(Top,Down); Bottom=FMath::Max(Bottom,Down);
                    }
                }
            }
            return FVector4(Left,Right,Top,Bottom);
        };
        const auto A=Bounds(S.Player),B=S.ControlRun&&(!S.Targeting()||!S.Rival.Body)?FVector4(0.,0.,0.,0.):Bounds(S.Rival);
        if(S.ControlRun) {
            // The rig above uses a fixed horizontal gate to compare
            // arm measurements. Actual play holds the vertical field
            // at the view's reference aspect on a wider viewport.
            const double Fit=Out.AspectRatio/(16./9.);
            UE_LOG(LogTemp,Display,TEXT("Orbit mesh %.3f left %.4f right %.4f top %.4f bottom %.4f fov %.1f"),
                S.Time,.5+(A.X-.5)*Fit,.5+(A.Y-.5)*Fit,.5+(A.Z-.5)*Fit,.5+(A.W-.5)*Fit,Out.FOV);
        }
        UE_LOG(LogTemp,Display,TEXT("Fighter bounds %.3f player %.4f %.4f rival %.4f %.4f"),S.Time,A.X,A.Y,B.X,B.Y);
        UE_LOG(LogTemp,Display,TEXT("Vertical bounds %.3f player %.4f %.4f rival %.4f %.4f"),S.Time,A.Z,A.W,B.Z,B.W);
    }
    Out.PerspectiveNearClipPlane=-1.f;
    if(S.Breach&&S.Frame>48) S.MeasureThrow(Out);
    // The orbit report starts when the section plane opens. Also
    // sample the preceding exterior shot so that a full frame of
    // foreground concrete cannot disappear from the camera audit.
    if(S.Demolition&&S.OutsideFall&&S.BurialClip<=0.&&S.Frame>48) {
        int NearCount=0;
        for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x) {
            const V Ray=Out.Rotation.RotateVector(V(1.,x*.41,y*.23));
            if(S.Trace(Out.Location,Out.Location+Ray*150.,0.,S.Player.Body).bBlockingHit) ++NearCount;
        }
        UE_LOG(LogTemp,Display,TEXT("Exterior sight %d time %.3f near %d"),S.Frame-48,S.Time,NearCount);
    }
    if(S.Frame>48&&(S.ControlRun||((S.WingsRun||S.SurgeRun||S.TitanRun||((S.Breach||S.CoverRun)&&S.InspectLimbTravel()))&&!S.ProfileRun)||
       (S.Review&&FParse::Param(FCommandLine::Get(),TEXT("StreetFilm"))))) S.SurfaceMap(Out);
    // The eye approaches continuously, but its first close section can
    // otherwise skip an entire storey. Descend through the loose cover
    // over the last orbit length, without entering the close orbit early.
    double Descent=0.;
    if(FollowFallCore(S)&&!S.Orbit()&&S.BurialClip<=0.&&S.Player.Body&&
        S.Time-S.FallStart>=FallDescentTime) {
        const double Handoff=StreetLens::BurialRange(S.Player.FreeRadius());
        const double Remaining=V::Distance(S.Camera,S.Player.Pos())-Handoff;
        if(Remaining<Handoff) {
            const auto Stop=S.Trace(S.Camera,S.Player.Pos(),0.,S.Player.Body,S.Held);
            const auto* Roof=S.Parts.Find(Stop.GetComponent());
            if(Roof&&(Roof->Kind==FPart::Loose||Roof->Kind==FPart::FallingSpan))
                Descent=1.-FMath::SmoothStep(0.,Handoff,Remaining);
        }
    }
    if(S.BurialClip>0||Descent>0.) {
        // A section through a nearby wall cannot cut the ground open
        // below the animal. Check the lowest ray after shake and pitch,
        // including the first frame entering an overhang from a long arm.
        int Width=0,Height=0;
        if(auto* PC=Cast<APlayerController>(GetController())) PC->GetViewportSize(Width,Height);
        const double Aspect=Width>0&&Height>0?double(Width)/Height:16./9.;
        // The FOV belongs to the camera's reference gate. Unreal
        // maintains its vertical angle as the viewport gets wider.
        // Using the viewport aspect for both clips the street on 16:9.
        Out.AspectRatioAxisConstraint=AspectRatio_MaintainYFOV;
        Out.AspectRatio=StreetLens::Aspect;
        const double HalfY=FMath::Tan(FMath::DegreesToRadians(.5*Out.FOV))/Out.AspectRatio;
        const V Forward=Out.Rotation.Vector();
        const double Drop=-Forward.Z+HalfY*(FMath::Abs(Out.Rotation.RotateVector(Up).Z)+
            Aspect*FMath::Abs(Out.Rotation.RotateVector(V::RightVector).Z));
        const double Bed=S.BurialFloor();
        const double ToFloor=(Out.Location.Z-Bed-6.)/FMath::Max(.001,Drop);
        double CutDepth=S.BurialClip;
        if(Descent>0.) {
            // Only the falling pile may be sectioned. Use the submitted
            // bounds before the close view takes over with its live skin.
            const FTransform ToEye=FTransform(Out.Rotation,Out.Location).Inverse();
            double StopDepth=((S.Player.Pos()-Out.Location)|Forward)-1.03*S.Player.Radius();
            auto Keep=[&](UPrimitiveComponent* Surface) {
                if(!Surface||!Surface->IsVisible()) return;
                const FBox Bounds=Surface->Bounds.GetBox().TransformBy(ToEye);
                StopDepth=FMath::Min(StopDepth,StreetLens::FirstDepth(Bounds,Aspect,0.,0.)-2.);
            };
            for(const auto* Animal:{&S.Player,&S.Rival,&S.Scout}) if(Animal->Body) {
                Keep(Animal->Hide);Keep(Animal->Tendon);Keep(Animal->Legs);
                Keep(Animal->Ribbons);Keep(Animal->Fibres);Keep(Animal->Torn.Get());
            }
            Keep(S.Held);
            CutDepth=Descent*FMath::Min(ToFloor,StopDepth);
        }
        Out.PerspectiveNearClipPlane=FMath::Clamp(CutDepth,2.,FMath::Max(2.,ToFloor));
        if(S.Review&&S.Demolition&&S.BurialClip>0.) {
            S.SurfaceMap(Out);
            const double R=S.Player.Radius();
            int Blocked=0;
            FString Material;
            for(V Offset:{V::ZeroVector,V(0,.43,0),V(0,-.43,0),Up*.43,-Up*.43}) {
                const V Aim=S.Player.Pos()+Out.Rotation.RotateVector(Offset)*R;
                const V Ray=Aim-Out.Location;
                const double Depth=Ray|Forward;
                if(Depth<Out.PerspectiveNearClipPlane) {++Blocked;continue;}
                const V Start=Out.Location+Ray*(Out.PerspectiveNearClipPlane/Depth);
                const auto Obstruction=S.Trace(Start,Aim,0,S.Player.Body);
                if(Obstruction.bBlockingHit) {
                    if(const auto* Front=S.Parts.Find(Obstruction.GetComponent())) Material=Front->Finish;
                    else Material=GetNameSafe(Obstruction.GetComponent());
                    ++Blocked;
                }
            }
            UE_LOG(LogTemp,Display,TEXT("Buried view %.2f blocked %d clip %.1f of %.1f core %.1f pinch %.2f energy %.1f %s"),
                S.Time,Blocked,Out.PerspectiveNearClipPlane,S.BurialClip,R,S.Player.Squeeze,S.Player.Energy,*Material);
        }
    }
    Out.PostProcessBlendWeight=1;
    auto& PP=Out.PostProcessSettings;
    const float Daylight=S.BurialClip>0?0.f:float(1.-Descent)*FMath::SmoothStep(0.f,1.1f,float(S.Time-S.Emerged));
    PP.bOverride_AutoExposureBias=true;
    // Retain surface colour on sunlit concrete while keeping the low
    // practical lights readable as the sun drops below the roofline.
    const float SolarHeight=FMath::Sin((S.Hour-6)*PI/12);
    const float HighSun=FMath::SmoothStep(.11f,.68f,SolarHeight);
    PP.AutoExposureBias=FMath::Lerp(-.76f,-.17f-S.RainIntensity()*(.38f+.16f*HighSun),Daylight)-HighSun*.61f+S.Tune.Exposure;
    PP.bOverride_LocalExposureShadowContrastScale=true;PP.LocalExposureShadowContrastScale=.625f;
    // In a clear street a sunlit face may fill only a small part of
    // the frame. Compress the bright region locally and close the iris
    // faster on leaving shade. Keep the existing dark adaptation.
    const float DirectSun=HighSun*Daylight*(1.f-S.RainIntensity());
    // At a sunlit edge the blurred base mixes the bright street
    // into the shaded face in front of it. Favour the existing
    // edge-preserving filter when direct sunlight is strongest.
    if(DirectSun>0.f) {
        PP.bOverride_LocalExposureBlurredLuminanceBlend=true;
        PP.LocalExposureBlurredLuminanceBlend=FMath::Lerp(.6f,S.Tune.DayBlur,DirectSun);
    }
    PP.bOverride_LocalExposureHighlightContrastScale=true;
    PP.LocalExposureHighlightContrastScale=FMath::Lerp(.68f,S.Tune.DayHighlights,DirectSun);
    PP.bOverride_AutoExposureSpeedUp=true;
    PP.AutoExposureSpeedUp=FMath::Lerp(3.f,S.Tune.DayIris,DirectSun);
    PP.bOverride_BloomIntensity=true;PP.BloomIntensity=.22f;
    PP.bOverride_MotionBlurAmount=true;PP.MotionBlurAmount=.092f;
    PP.bOverride_VignetteIntensity=true;PP.VignetteIntensity=.22f;
    PP.bOverride_ColorSaturation=true;PP.ColorSaturation=FVector4(1,1,1,.984);
    // The directional light also supplies moonlight. Only a visible
    // solar disc can close the iris. Sample its centre and four points
    // partway to the rim so a narrow rail can shade part of the source.
    const float SunUp=Daylight*FMath::SmoothStep(.04f,.47f,SolarHeight)*(1.f-S.RainIntensity());
    if(S.Sun&&SunUp>0.f) {
        const V SunAxis=-S.Sun->GetForwardVector();
        const double Sunward=FMath::SmoothStep(.67,.987,SunAxis|Out.Rotation.Vector());
        if(Sunward>0.) {
            const double HalfDisc=FMath::Tan(FMath::DegreesToRadians(.5*S.Sun->LightSourceAngle));
            const V RimX=S.Sun->GetRightVector()*(.7071*HalfDisc);
            const V RimY=S.Sun->GetUpVector()*(.7071*HalfDisc);
            int Visible=0;
            for(const V& Shift:{V::ZeroVector,RimX,-RimX,RimY,-RimY}) {
                const V Distant=Out.Location+(SunAxis+Shift)*60000.;
                if(!S.WitnessBarrier(Out.Location,Distant,0.,S.Player.Body).bBlockingHit) ++Visible;
            }
            PP.AutoExposureBias-=Sunward*SunUp*(.24f*Visible/5.f);
        }
    }
    const float Miniature=S.Tune.Miniature*FMath::SmoothStep(197.f,541.f,S.Player.Radius());
    const bool CloseObserver=S.Review&&S.Crowd.IsValidIndex(S.FollowPedestrian());
    if(!CloseObserver&&Miniature>.001f&&S.Stage!=FStreet::Leaving&&S.BurialClip<=0) {
        // A wide virtual sensor and a shallow focal plane put foreground
        // rooftops and distant blocks out of focus at city scale.
        const V Subject=S.Player.Pos()+Up*(S.Player.Radius()*.35);
        PP.bOverride_DepthOfFieldFocalDistance=true;
        PP.DepthOfFieldFocalDistance=FMath::Max(40.,(Subject-Out.Location)|Out.Rotation.Vector());
        PP.bOverride_DepthOfFieldSensorWidth=true;
        PP.DepthOfFieldSensorWidth=FMath::Lerp(36.f,732.f,Miniature);
        PP.bOverride_DepthOfFieldFstop=true;
        PP.DepthOfFieldFstop=FMath::Lerp(4.f,1.f,Miniature);
    }
    if(S.Stage==FStreet::Leaving&&S.StageTime>3.1f) {
        PP.bOverride_AutoExposureSpeedUp=true;PP.AutoExposureSpeedUp=9;
        PP.bOverride_AutoExposureSpeedDown=true;PP.AutoExposureSpeedDown=5;
        if(S.StageTime>=4.55f) {
            PP.AutoExposureBias=-.57f;
            PP.bOverride_DepthOfFieldFocalDistance=true;
            PP.DepthOfFieldFocalDistance=115-16*(S.StageTime-4.55f);
            PP.bOverride_DepthOfFieldFstop=true;PP.DepthOfFieldFstop=2.24f;
        }
    }
    float Submerged=0.f;
    for(const auto& Wave:S.Bursts) {
        const int i=Wave.CellAt(Out.Location);
        if(i>=0&&Wave.H[i]>=1) Submerged=FMath::Max(Submerged,float(Wave.H[i]+Wave.Bed[i]-Out.Location.Z));
    }
    // A turbulent crest can cross the lens several times in one tenth of a
    // second. Integrate the water film on the lens before changing exposure.
    S.LensDepth=FMath::Lerp(S.LensDepth,Submerged,1.f-FMath::Exp(-Dt*(Submerged>S.LensDepth?11.f:5.7f)));
    if(S.LensDepth>.35f) {
        float Wet=FMath::SmoothStep(.35f,45.f,S.LensDepth);
        float Transmission=FMath::Exp(-S.LensDepth*.013f);
        PP.bOverride_SceneColorTint=true;
        const FLinearColor Water(.17f+.37f*Transmission,.44f+.29f*Transmission,.49f+.26f*Transmission);
        PP.SceneColorTint=FMath::Lerp(FLinearColor::White,Water,Wet);
        PP.ColorSaturation.W=FMath::Lerp(.93f,.61f,Wet);
        PP.VignetteIntensity=FMath::Lerp(.22f,.54f,Wet);
        PP.bOverride_DepthOfFieldFocalDistance=true;PP.DepthOfFieldFocalDistance=FMath::Lerp(460.f,73.f,Wet);
        PP.bOverride_DepthOfFieldFstop=true;PP.DepthOfFieldFstop=FMath::Lerp(16.f,1.65f,Wet);
    }
}

const TCHAR* StreetLens::PartLabel(const FPart& Piece)
{
    if(Piece.Product()) {
        if(Piece.Finish.EndsWith(TEXT("0"))) return TEXT("CARTON");
        return Piece.Finish.EndsWith(TEXT("1"))?TEXT("CAN"):TEXT("BOTTLE");
    }
    return Piece.Glazing()?TEXT("GLASS"):
        Piece.Finish==TEXT("display")?TEXT("CABINET"):
        Piece.TimberStock()?TEXT("TIMBER"):
        Piece.Spall()==ESpall::Brick?TEXT("BRICK"):
        Piece.Masonry()||Piece.ShopInfill()?TEXT("MASONRY"):TEXT("DEBRIS");
}

namespace StreetLens {
    // An empty choice means a visible rack but no load. No choice
    // means the player is looking elsewhere and no search was needed.
    TOptional<FStreet::FGripChoice> PreviewGrip(const FStreet& S,bool SeeRack)
    {
        FHitResult Pointed;
        const V From=S.Player.Pos();
        S.SightAim(From,&Pointed);
        const auto* Part=S.Parts.Find(Pointed.GetComponent());
        // A swing can reach a bolted case before the hand can. Warn
        // about the loose piece F would lift without marking the case.
        const bool SwingRack=Pointed.IsValidBlockingHit()&&Part&&Part->Kind==FPart::Prop&&
            S.Displays.Contains(Pointed.GetComponent())&&V::DistSquared(From,Pointed.ImpactPoint)<=
            FMath::Square(S.Player.Radius()*(FCreature::ReachScale(1.)+FCreature::PadScale(1.)));
        if(SeeRack||SwingRack||(Pointed.IsValidBlockingHit()&&Part&&
            (Part->Kind==FPart::Loose||S.Displays.Contains(Pointed.GetComponent()))&&
            Pointed.GetComponent()->Bounds.GetBox().ComputeSquaredDistanceToPoint(From)<=FMath::Square(FStreet::PickupReach))) {
            const auto Pick=S.ChooseLoad();
            return Pick;
        }
        return {};
    }
}

// A broken pane can sweep several different weights under the cursor
// before the palm could close on any one of them. Filter the label only.
bool StreetLens::FGripPreview::Ready(UPrimitiveComponent* Pick,int Frame,double Time)
{
    if(Item.Get()!=Pick||Time<Since||Frame<LastFrame||Frame-LastFrame>1) Since=Time;
    Item=Pick;
    LastFrame=Frame;
    return Pick&&Time-Since>=FStreet::PalmCloseSeconds;
}

FString StreetLens::GripOffer(const FStreet& Street,UPrimitiveComponent* Item)
{
    if(!Item) {
        const float Price=Street.SpareTissue();
        return Price>0.f?FString::Printf(TEXT("F    THROW YOUR FLESH    /    -%.0f KG"),Price):TEXT("F    EMPTY HAND");
    }
    const auto& Load=Street.Parts.FindChecked(Item);
    // A broad beam may span both sides. Only call a pickup rearward
    // when the entire piece is beyond the player's back in this view.
    const V Forward=Dir(Street.View.Vector());
    const auto& Bounds=Item->Bounds;
    const double Front=((Bounds.Origin-Street.Player.Pos())|Forward)+(Bounds.BoxExtent|Forward.GetAbs());
    return FString::Printf(TEXT("F    %s    %.1f KG%s"),PartLabel(Load),Item->IsSimulatingPhysics()?Item->GetMass():Load.ContactMass,
        Front<-Street.Player.Radius()?TEXT("    /    BEHIND YOU"):TEXT(""));
}

void FStreet::ReportInjury(int Leg,float LostMass)
{
    // A wound supersedes a failed reach or a previous block. Keep
    // the spent press and its release cue after the wound fades.
    if(GripLoss!=EGripLoss::None) GripLoss=EGripLoss::ReleaseOnly;
    InjuryText=Leg<0?TEXT("HIT"):Leg<2?TEXT("FORELEG LOST"):TEXT("HIND LEG LOST");
    if(LostMass>=.05f) InjuryText+=FString::Printf(TEXT("    /    -%.1f KG"),LostMass);
    InjuryUntil=Time+1.f;
}

FString FStreet::GripLine() const
{
    if(Defeat) return {};
    // The upper line can change twice during a single held press.
    // Keep the action on the same baseline until the player releases F.
    constexpr auto Regrip=TEXT("RELEASE F TO GRIP AGAIN");
    if(ShowInjury()) return WasLift?InjuryText+TEXT("\n")+Regrip:InjuryText;
    FString Line;
    if(Held) {
        const auto* Part=Parts.Find(Held);
        if(!Part) return {};
        Line=FString::Printf(TEXT("%s    %.1f KG"),StreetLens::PartLabel(*Part),Held->GetMass());
    } else if(WasLift&&!LiftConsumed) {
        const float Price=MeatThrowCost();
        Line=Price>0.f?FString::Printf(TEXT("EMPTY HAND    /    RELEASE F TO THROW %.0f KG OF YOUR BODY    /    K CANCELS"),Price):
            TEXT("EMPTY HAND");
    } else if(WasLift) {
        // A lost load spends this press. There is no cut to throw
        // and a different object under the sight did not cause it.
        switch(GripLoss) {
            case EGripLoss::Blocked: return FString(TEXT("ARM BLOCKED    /    EMPTY HAND    /    STEP CLEAR\n"))+Regrip;
            case EGripLoss::ReleaseOnly: return Regrip;
            case EGripLoss::OutOfReach: return TEXT("OUT OF REACH    /    MOVE CLOSER AND HOLD F AGAIN");
            case EGripLoss::ShieldBroken: return TEXT("STRIKE BLOCKED    /    SHIELD BROKEN    /    RELEASE F");
            case EGripLoss::Split:
            case EGripLoss::Lost: return TEXT("GRIP LOST    /    RELEASE F AND TRY AGAIN");
            case EGripLoss::None: return {};
        }
    }
    return Line;
}

TOptional<FVector> StreetLens::FallPoint(const FStreet& Street)
{
    if(!Street.Defeat&&FollowFallCore(Street)&&
       (Street.Player.Trapped||Street.Time-Street.FallStart>=FallDescentTime)) return Street.Player.Pos();
    return {};
}

TOptional<StreetLens::FCabinetMark> StreetLens::CabinetMark(const FStreet& Street)
{
    // The hand can close on loose glass in front of a rack. Keep the
    // mass on the hand display and put the bolt cue on the rack itself.
    const bool Reaching=Street.WasLift||Street.Held;
    if(!Street.Orbit()||Street.Targeting()||Street.Defeat||Street.ShowInjury()||
       Street.Player.Trapped||Street.Counter.Turning()||Street.Displays.IsEmpty()||
       Street.Player.Charge>0.f||Street.Player.Swing>0.f) return {};
    if(Reaching) {
        if(!Street.GripMount.IsValid()||(!Street.Held&&Street.LiftConsumed)) return {};
    } else if(Street.CameraLoad()) return {};
    const V Root=Street.Player.Pos();
    const auto Stop=Street.Trace(Root,Root+Street.SightAim(Root)*FStreet::PickupReach,0.,Street.Player.Body);
    auto* Rack=Stop.GetComponent();
    if(!Stop.IsValidBlockingHit()||!Rack||!Street.Displays.Contains(Rack)||Rack==Street.Held||
       (Reaching&&Street.GripMount.Get()!=Rack)) return {};
    const auto* Part=Street.Parts.Find(Rack);
    if(!Part) return {};
    const bool Loose=Rack->IsSimulatingPhysics();
    if(Part->Kind!=(Loose?FPart::Loose:FPart::Prop)) return {};
    const auto Seen=Street.Trace(Street.Camera,Stop.ImpactPoint,0.,Street.Player.Body,Rack);
    if(Seen.bBlockingHit) return {};
    const auto Caption=Loose?TEXT("LOOSE CABINET"):
        Street.Held?TEXT("BOLTED CABINET    /    K  DROP FIRST"):TEXT("BOLTED CABINET    /    J  BREAK MOUNT");
    // A centred lift often has the back of the player directly
    // between the eye and the picked shelf. Keep the pick unchanged
    // and put its marker on the exposed upper edge of this same case.
    auto Clearance=[&](V At){return FMath::PointDistToSegmentSquared(Root,Street.Camera,At);};
    V Point=Stop.ImpactPoint;
    const double Guard=FMath::Square(Street.Player.Radius()*1.08);
    if(Clearance(Point)<Guard) {
        const FQuat Frame=Rack->GetComponentQuat();
        const V From=Rack->GetComponentLocation();
        const double FaceSide=FMath::Sign(Frame.UnrotateVector(Street.Camera-From).X);
        for(double Side:{1.,-1.}) {
            const V Near=From+Frame.RotateVector(Part->Size*V(.49*FaceSide,.46*Side,.445));
            const FHitResult Edge=Street.Trace(Street.Camera,Near);
            if(Edge.IsValidBlockingHit()&&Edge.GetComponent()==Rack&&Clearance(Edge.ImpactPoint)>Clearance(Point)) {
                Point=Edge.ImpactPoint;
                if(Clearance(Point)>=Guard) break;
            }
        }
    }
    // The rack can come loose while the hand still holds a different
    // item. Name that load until the player commits to the throw.
    const auto* Load=Loose&&HeldAction(Street)?Street.Parts.Find(Street.Held):nullptr;
    return FCabinetMark{Point,Caption,Load?PartLabel(*Load):nullptr};
}

static TOptional<V> VisibleGrip(const FStreet& Street,UPrimitiveComponent* Load,V Local)
{
    if(!Load) return {};
    // Follow the seized patch even as the piece turns. If the palm
    // rolls behind it, the first visible face of the same piece wins.
    const V Patch=Load->GetComponentTransform().TransformPosition(Local);
    for(const V& Mark:{Patch,Load->Bounds.Origin}) {
        const V Ray=(Mark-Street.Camera).GetSafeNormal();
        const auto Face=Street.Trace(Street.Camera,Mark+Ray*2.,0.,nullptr);
        if(Face.IsValidBlockingHit()&&Face.GetComponent()==Load) return Face.ImpactPoint;
    }
    return {};
}

const TCHAR* StreetLens::HeldAction(const FStreet& S)
{
    // F can already be down again while the previous throw finishes.
    return S.Held&&S.WasLift&&S.ThrowTime==0.f&&!S.Defeat&&!S.ShowInjury()
        ?TEXT("RELEASE F TO THROW    /    K TO DROP"):nullptr;
}

TOptional<FVector> StreetLens::GripPoint(const FStreet& Street)
{
    return VisibleGrip(Street,Street.Held,Street.GripPatch);
}

// The world arrow and the verified keyboard stroke are separate.
bool StreetLens::CrawlMark(const FStreet& S,const FMinimalViewInfo& Eye,FVector Point)
{
    const double Depth=(Point-Eye.Location)|Eye.Rotation.Vector();
    const double Cut=Eye.GetFinalPerspectiveNearClipPlane();
    if(Depth<=Cut) return false;
    const FVector Start=FMath::Lerp(Eye.Location,Point,Cut/Depth);
    return !S.WitnessBarrier(Start,Point,0.,S.Player.Body).bBlockingHit;
}

TOptional<FVector> StreetLens::CrawlPoint(const FStreet& Street,FString* Reason)
{
    return Street.Passage.CrawlPoint(Street,Reason);
}

TOptional<V> FStreet::FPassage::CrawlPoint(const FStreet& Street,FString* Reason) const
{
    if(Reason) *Reason=TEXT("NO CLEAR STEP");
    const auto& Body=Street.Player;
    const auto& Gap=*this;
    const V Root=Body.Pos();
    const double R=Body.Radius();
    if(!Gap.ShowLane(R)||(!Gap.Covers(Root,R)&&!Gap.CanRedraw(Street))) return {};
    // The path finder may accept light debris and a 5% squeeze.
    // Mark only a stroke the present body can make before either yields.
    const double Sweep=FMath::Max(1.,R-.12);
    auto Blocked=[&](V A,V B,bool Turn=false) {
        const auto Hit=Street.Trace(A,B,Sweep,Body.Body);
        if(Reason&&Hit.bBlockingHit) {
            // Name only the first direct contact, never a hidden
            // object beyond the corner or an ambiguous initial overlap.
            const auto* Piece=!Turn&&Hit.IsValidBlockingHit()?Street.Parts.Find(Hit.GetComponent()):nullptr;
            if(Piece) {
                const TCHAR* Name=StreetLens::PartLabel(*Piece);
                *Reason=Piece->CanNudge(Hit.GetComponent(),Body.PhysicalMass())?
                    FString::Printf(TEXT("%s IN PATH"),Name):FString::Printf(TEXT("BLOCKED BY %s"),Name);
            } else *Reason=Turn?TEXT("TURN BLOCKED"):TEXT("PATH BLOCKED");
        }
        return Hit.bBlockingHit;
    };
    const V First=Gap.Waypoint();
    if(Gap.LastTread.IsSet()&&((First-Root)|Gap.Heading)<=1.16*R) return {};
    const V High=Root+Up*FMath::Max(0.,First.Z-Root.Z);
    if(((High.Z>Root.Z&&Blocked(Root,High))||Blocked(High,First))&&
       !StreetLens::CrawlLedge(Street,Root,First,Sweep)) {
        // A grade gains height along the stroke. If there is no room
        // to lift it all at once, check the direct, full belly sweep
        // against the same support plane before marking the opening.
        if(High.Z<=Root.Z||Blocked(Root,First)) return {};
        const auto Base=Street.Trace(Root,Root-Up*(.05*R),Sweep,Body.Body);
        if(!Base.IsValidBlockingHit()||Base.ImpactNormal.Z<=.61||
            FMath::Abs((First-Root)|Base.ImpactNormal)>.05*R) return {};
    }
    const V Beyond=First+Gap.CrawlTurn;
    bool CheckTurnFloor=!Gap.CrawlTurn.IsZero();
    if(CheckTurnFloor&&Blocked(First,Beyond,true)) {
        if(!StreetLens::CrawlLedge(Street,First,Beyond,Sweep)) return {};
        CheckTurnFloor=false; // The ledge sweep verified its landing.
    }
    // A clear ray can extend beyond the end of a slab. Require
    // an actual tread beneath the indicated opening.
    const double Depth=Gap.RoomAhead&&Gap.CrawlTurn.IsZero()&&!Gap.StandStep.IsZero()?
        FStreet::FPassage::StandingDepth(R,Body.FreeRadius(),Sweep):
        FStreet::FPassage::CrawlDepth(Street,Body,Sweep);
    auto Supported=[&](const FHitResult& Tread) {
        if(Tread.IsValidBlockingHit()&&Tread.ImpactNormal.Z>=.51) return true;
        if(Reason&&!Tread.bBlockingHit) *Reason=TEXT("NO FOOTING");
        return false;
    };
    const auto Floor=Street.Trace(First,First-Up*Depth,Sweep,Body.Body);
    if(!Supported(Floor)) return {};
    // The second tread can move while the first stays under the bend.
    if(CheckTurnFloor&&!Supported(Street.Trace(Beyond,Beyond-Up*Depth,Sweep,Body.Body))) return {};
    if(Reason) Reason->Reset();
    // For a straight crawl the exact mouse correction may be needless.
    // Project the waypoint onto the nearest key direction and show that
    // stroke only if it still reaches this lane on the same tread.
    if(!Gap.RoomHere&&!Gap.RoomAhead&&!Gap.ThroughCrawl&&Gap.CrawlTurn.IsZero()&&Gap.Elevation==0.) {
        const V Along=First-Root;
        const double Turn=FMath::FindDeltaAngleDegrees(Street.View.Yaw,Along.Rotation().Yaw);
        const V Key=Dir(Street.View.Vector()).RotateAngleAxis(45.*FMath::RoundToInt(Turn/45.),Up);
        const V Tip=Root+Key*(Key|Along);
        const double Miss=V::DistSquared(Tip,First);
        if(Miss>FMath::Square(.05*R)&&Miss<=FMath::Square(.5*FMath::Min(R,Gap.CheckedRadius))&&
           !Street.Trace(Root,Tip,Sweep,Body.Body).bBlockingHit) {
            const auto Ground=Street.Trace(Tip,Tip-Up*Depth,Sweep,Body.Body);
            if(Ground.IsValidBlockingHit()&&Ground.ImpactNormal.Z>=.51&&
               Ground.GetComponent()==Floor.GetComponent()&&Ground.Item==Floor.Item) return Tip;
        }
    }
    return First;
}

// The first bite can weigh less than the displayed 100 g.
static bool HasBite(const FCreature& G)
{
    return G.Grip.IsValid()&&G.Chew>=FCreature::BitePeriod*FCreature::BiteStart;
}

bool StreetLens::FeedingAtLock(const FStreet& S,bool Visible)
{
    const auto& G=S.Rival;
    if(!S.Targeting()||S.WatchingScout()||S.Counter.Turning()||!G.Feeding||
        !G.ReadyToAct()||G.Charge>0.f||G.Parry>0.f||!HasBite(G)) return false;
    if(Visible) return true;
    // A meal can cover the aim point while the rival eats in full
    // view. Only its own grip can qualify on a clear shoulder ray.
    const V At=S.TrackedPosition();
    const auto Stop=S.Trace(S.Camera,At,0.,S.Player.Body,G.Body);
    return Stop.GetComponent()==G.Grip.Get()&&!S.Trace(S.Camera,At+Up*51.,0.,S.Player.Body,G.Body).bBlockingHit;
}

FString StreetLens::NoticeLine(const FStreet& S)
{
    if(S.Defeat) return S.Notice;
    const auto& P=S.Player;
    if(S.Counter.Turning()||P.Trapped||P.Squeeze>.05f) return {};
    if(S.NoticeTime>0) return S.Notice;
    if(S.Won||!P.Body) return {};

    // The next animal appears only on the last bite. A long meal
    // can outlast the first announcement or a checkpoint reload.
    auto Finish=[&](float Kg) {
        return FString::Printf(TEXT("HOLD E TO %s     /     %.1f KG LEFT"),
            HasBite(P)?TEXT("FINISH"):TEXT("FEED"),FMath::Max(.1f,Kg));
    };
    const V Origin=P.Pos();
    float Nearest=FLT_MAX,Remaining=0.f;
    V Towards=V::ZeroVector;
    auto CheckMeal=[&](UPrimitiveComponent* Piece,const FPart& Food) {
        const V At=Piece->GetComponentLocation();
        const float Gap=V::Dist(Origin,At);
        if(Gap>=Nearest||S.Trace(Origin,At,0,P.Body).GetComponent()!=Piece) return;
        Nearest=Gap;
        Towards=At-Origin;
        Remaining=Food.Food;
    };
    if(S.Stage==FStreet::Feeding) {
        if(const auto* Held=S.Parts.Find(P.Grip.Get());Held&&Held->Finish==TEXT("cut")&&Held->Food>0.f)
            return Finish(Held->Food);
        for(const auto& [Piece,Food]:S.Parts)
            if(Food.Kind==FPart::Meat&&Food.Finish==TEXT("cut")&&Food.Food>0.f) CheckMeal(Piece,Food);
    } else {
        if(S.Stage!=FStreet::Hunting||S.PlaySlot||S.Rival.Engaged||S.Rival.Open()||S.Targeting()||
           S.Held||S.Invasion.Learned(FInvasion::Intake)) return {};
        auto* Quarry=S.HuntTarget.Get();
        const auto* Marked=S.Parts.Find(Quarry);
        // The approach and spent bite both have a non-positive clock.
        // A new windup can outlast the first lesson or a prior parry.
        if(Marked&&Marked->Kind==FPart::Prey&&Marked->Finish==TEXT("dog")&&Marked->Wear>0.f&&
           P.ReadyToAct()&&P.Parry<=0.f&&S.Trace(Origin,Quarry->GetComponentLocation(),0.f,P.Body).GetComponent()==Quarry)
            return TEXT("TAP K AS THE DOG LUNGES");
        if(Marked&&(Marked->Kind==FPart::Prey||Marked->Kind==FPart::Bird)) return {};
        // A fresh windup can clear the aim. Fallen lesson animals keep
        // their limb rigs through sleep and reload. As in Eat, keep
        // the actual grip first, otherwise use the nearest clear meal.
        auto* Grip=P.Grip.Get();
        auto Offer=[&](UPrimitiveComponent* Piece,const FPart* Food) {
            if(!Food||Food->Kind!=FPart::Meat||Food->LooseCut()||Food->Food<=0.f||
               (Grip&&Grip!=Piece)||!IsValid(Piece)) return false;
            if(Grip) Remaining=Food->Food;
            else CheckMeal(Piece,*Food);
            return true;
        };
        bool Known=Offer(Quarry,Marked);
        for(const auto& [Piece,Cut]:S.Offcuts) if(Piece!=Quarry&&!Cut.Limbs.IsEmpty())
            Known|=Offer(Piece,S.Parts.Find(Piece));
        if(!Known) return {};
        if(Grip) return Finish(Remaining);
    }
    if(!Remaining) return TEXT("FIND THE MEAL     /     MOVE CLOSE TO FINISH IT");
    if(Nearest<P.FeedReach()) return Finish(Remaining);
    const double Turn=FMath::FindDeltaAngleDegrees(S.Lens.Yaw,Towards.Rotation().Yaw);
    const TCHAR* Bearing=FMath::Abs(Turn)>150.?TEXT("BEHIND"):FMath::Abs(Turn)<15.?TEXT("AHEAD"):
        Turn>0.?TEXT("RIGHT"):TEXT("LEFT");
    return FString::Printf(TEXT("MOVE CLOSER     /     MEAL %s     %.1f m"),Bearing,Nearest*.01);
}

static constexpr float CrawlPower=.69f;

FString StreetLens::CrawlWindup(const FStreet& S,const FHitResult& Hit,bool& Ready)
{
    const auto& P=S.Player;
    Ready=false;
    if(S.Defeat||P.Charge<=0.f||S.Counter.Turning()) return {};
    // The mantle can recover while the lens still cuts through the pile.
    // Keep the empty-hand strike cue until normal sight takes over.
    if(!P.Trapped&&P.Squeeze<=.05f&&(S.BurialClip<=0.f||S.Held||S.Targeting()||
       (!S.Won&&S.Stage==FStreet::Hunting&&S.Rival.Open()&&!S.WatchingScout()))) return {};
    if(!P.ReadyToAct()||P.Parry>0.f) return TEXT("RECOVERING");
    const bool Lift=P.Trapped&&P.Strike.Z>.8;
    const bool Loaded=Lift?P.Charge>FCreature::LiftThreshold:P.Charge>=CrawlPower;
    // Letting go alone commits a strike and spends its energy, even
    // when the available charge can never lift the overhead load.
    if(!Loaded&&(P.Charge>=P.ChargeLimit()||(Lift&&P.ChargeLimit()<=FCreature::LiftThreshold)))
        return TEXT("LOW ENERGY     /     TAP K TO CANCEL AS YOU LET GO");
    Ready=Loaded;
    if(Lift) return Loaded?TEXT("RELEASE J TO LIFT"):TEXT("HOLD J TO LIFT");
    if(!Loaded) return TEXT("HOLD J TO STRIKE");
    if(S.BurialClip>0.) {
        // Show the reach available now. Movement can still change
        // the first receiver while the released arm extends.
        if(!Hit.bBlockingHit) {
            Ready=false;
            return TEXT("NO CONTACT     /     AIM OR MOVE CLOSER");
        }
        if(Hit.IsValidBlockingHit()) {
            const auto* Face=S.Parts.Find(Hit.GetComponent());
            if(Face&&Face->Kind!=FPart::Meat&&Face->Kind!=FPart::Prey)
                return FString::Printf(TEXT("%s IN REACH     /     RELEASE J TO STRIKE"),PartLabel(*Face));
        }
    }
    return TEXT("RELEASE J TO STRIKE");
}

static bool MayLiftRubble(const FCreature& Player)
{
    return Player.Trapped&&Player.ReadyToAct()&&Player.Parry<=0.f&&Player.ChargeLimit()>FCreature::LiftThreshold;
}

static bool CrawlProbe(const FStreet& S,TOptional<V>& Opening,FString& Reason)
{
    Opening.Reset();
    if(S.Passage.CanStand(S)) return true;
    // The camera can clear the pile before the shoulders do. Verify
    // the same step from the moving core on either side of the roof.
    Opening=StreetLens::CrawlPoint(S,&Reason);
    return false;
}

static FString CrawlPrompt(const FStreet& S,const TOptional<V>& CrawlOpening,const FString& Reason,bool Stand,int* PriorKey=nullptr);

// The last fraction of the rise outlives the crawl scan. Only report
// body size then. A full-size body can still be inside the wreckage.
bool StreetLens::FCrawlGuide::Finishing(const FStreet& S) const
{
    return Recovering&&S.Player.Squeeze<=.05f&&S.BurialClip>0.&&!S.Player.Trapped&&
        S.Time>=Seen&&S.Time-Seen<=.15;
}

FString StreetLens::FCrawlGuide::Read(const FStreet& S,TOptional<FVector>& Opening)
{
    if(S.Time<Seen||S.Time-Seen>.15) *this={};
    Seen=S.Time;
    const auto& Body=S.Player;
    const bool Growing=Body.Squeeze<PreviousFold;
    const bool SameFold=Body.Squeeze==PreviousFold;
    PreviousFold=Body.Squeeze;
    auto SizeNow=[&]() {
        const int Size=FMath::Clamp(FMath::FloorToInt(100.*Body.Radius()/Body.FreeRadius()),0,99);
        return FString::Printf(TEXT("%s   /   %d%%"),Growing?TEXT("RISING"):TEXT("BODY SIZE"),Size);
    };
    if(Recovering&&Body.Squeeze<=.05f) {
        Opening.Reset();
        Stand=false;
        if(!Finishing(S)) {*this={};return {};}
        if(!Body.Squeeze&&Body.Radius()>=Body.FreeRadius()-.8) return TEXT("FULL SIZE");
        return SizeNow();
    }
    if(S.Time-Last>.15) Changing=false;
    FString Reason;
    const bool Headroom=CrawlProbe(S,Opening,Reason);
    // Keep a specific obstruction only while the same detail survives
    // the live sweep. Drop it or the arrow immediately on any change.
    const V Along=Opening.IsSet()?(*Opening-S.Player.Pos()).GetSafeNormal2D():V::ZeroVector;
    const V Next=S.Passage.CrawlTurn.GetSafeNormal2D();
    const bool Different=Opening.IsSet()?(Lane|Along)<.98||V::DistSquared(Next,Bend)>.04:
        !Lane.IsZero()||Obstacle!=Reason;
    if(Headroom!=Rising||(!Headroom&&Different)) {
        if(Stand||(!Lane.IsZero()&&Last-Since>=.08)) Changing=true;
        Rising=Headroom;
        Lane=Along;
        Bend=Next;
        FirstKey=INDEX_NONE;
        Obstacle=Reason;
        Since=S.Time;
    }
    Stand=false;
    if(Headroom||Opening.IsSet()) Last=S.Time;
    // Keep the release instruction while E holds the fold. A verified
    // opening plus measured recovery means the release already worked.
    Recovering=Headroom&&!Body.Feeding&&(Growing||(Recovering&&SameFold));
    if(S.Time-Since>=(Changing?.21:.08)) Stand=Headroom;
    else {
        // A replacement stroke passed the whole-body and tread checks.
        // Withdraw the old arrow until the new bearing settles.
        const bool PendingStep=Changing&&Opening.IsSet();
        Opening.Reset();
        if(Headroom) return Recovering?SizeNow():FString(TEXT("CHECKING HEADROOM"));
        Reason=PendingStep?TEXT("CHECKING STEP"):TEXT("NO CLEAR STEP");
    }
    if(Stand&&Recovering) return FString(TEXT("CLEAR ABOVE     /     "))+SizeNow();
    // Always use current energy, charge and recovery. No extra traces.
    return CrawlPrompt(S,Opening,Reason,Stand,&FirstKey);
}

FString StreetLens::CrawlResult(const FStreet& S,const TOptional<FVector>& ConfirmedOpening,bool Stand,bool* Lifting)
{
    const auto& Contact=S.ShoulderContact;
    if(Lifting) *Lifting=false;
    // Track the point that took the lift, even when its support is
    // also moving. The gap belongs to this bearing alone. Only an
    // independent check of the route can advertise the next step.
    const TCHAR* Room=Stand?TEXT("CAN STAND"):ConfirmedOpening.IsSet()?TEXT("CRAWL NOW"):TEXT("NO CLEAR STEP");
    if(S.BurialClip>0.&&Contact.LiftStartZ.IsSet()&&S.Player.Body&&!S.Held) {
        FHitResult Face;
        const double Radius=S.Player.FreeRadius();
        if(const auto Rise=Contact.LiftTravel(S.Time,S.Player.Pos(),Radius,&Face);Rise.IsSet()) {
            if(Lifting) *Lifting=true;
            const V At=Face.ImpactPoint;
            const int Cm=FMath::RoundToInt(*Rise);
            FString Motion=Cm?FString::Printf(TEXT("OVERHEAD LOAD   /   %s %d CM"),
                Cm>0?TEXT("UP"):TEXT("DOWN"),FMath::Abs(Cm)):TEXT("OVERHEAD LOAD   /   0 CM");
            if(Face.ImpactNormal.Z<0.) {
                const auto Tread=S.Trace(At-Up*.1,At-Up*(2.*Radius+18.),0.,S.Player.Body);
                if(Tread.IsValidBlockingHit()&&Tread.ImpactNormal.Z>=.51&&Tread.GetComponent()!=Face.GetComponent())
                    Motion+=FString::Printf(TEXT("   /   GAP %d CM"),FMath::RoundToInt32(At.Z-Tread.ImpactPoint.Z));
            }
            return Motion+TEXT("   /   ")+Room;
        }
    }
    const auto* ResultText=Contact.Report(S.Time);
    if(S.BurialClip<=0.) return ResultText?FString(ResultText):FString();
    FString Result;
    if(Contact.RecentHit(S.Time)) Result=FString::Printf(TEXT("%s %s   /   "),Contact.StruckName,
        Contact.Split?TEXT("SPLIT"):ResultText);
    if(!Contact.PushAxis.IsZero()&&S.Player.Body&&!S.Held) {
        FHitResult Face;
        if(Contact.Follow(S.Time,S.Player.Pos(),S.Player.FreeRadius(),Face)>0.) {
            const auto* Piece=S.Parts.Find(Face.GetComponent());
            const int Cm=FMath::RoundToInt((Face.ImpactPoint|Contact.PushAxis)-Contact.PushStart);
            // The piece taking most of the shove may be behind one
            // that just split. Report its motion, never inferred room.
            return Result+FString::Printf(TEXT("%s %s%d CM   /   %s"),Piece?PartLabel(*Piece):TEXT("LOAD"),
                Cm>0?TEXT("OUT "):Cm<0?TEXT("BACK "):TEXT(""),FMath::Abs(Cm),Room);
        }
    }
    if(!Result.IsEmpty()) return Result+Room;
    return ResultText?FString(ResultText):FString();
}

FString StreetLens::CrawlOrder(const FStreet& S,TOptional<FVector>& CrawlOpening,bool* Headroom)
{
    FString Reason;
    const bool Stand=CrawlProbe(S,CrawlOpening,Reason);
    if(Headroom) *Headroom=Stand;
    return CrawlPrompt(S,CrawlOpening,Reason,Stand);
}

static FString CrawlPrompt(const FStreet& S,const TOptional<V>& CrawlOpening,const FString& Reason,bool Stand,int* PriorKey)
{
    const auto& Gap=S.Passage;
    const bool Tired=!S.Player.ReadyToAct()||S.Player.Energy<FCreature::DodgeCost;
    const bool ArmFree=S.Player.ReadyToAct()&&S.Player.Parry<=0.f;
    const bool CanPunch=ArmFree&&S.Player.ChargeLimit()>=CrawlPower;
    const bool CanLift=MayLiftRubble(S.Player);
    // Holding E with a direction keeps the stroke low. The same charge
    // goes up when E is released, even when no crawl lane is open.
    constexpr const TCHAR* BothCourses=TEXT("E + MOVE + J TO STRIKE     /     RELEASE E AND CHARGE J TO LIFT");
    if(Stand)
        return TEXT("CLEAR ABOVE     /     RELEASE E TO STAND");
    if(!CrawlOpening.IsSet()&&(S.BurialClip>0.||Gap.ShowLane(S.Player.Radius()))) {
        if(Tired) return Reason+TEXT("     /     HOLD E     /     REST FOR RAM");
        if(CanLift&&CanPunch) return BothCourses;
        if(CanLift)
            return TEXT("PINNED     /     RELEASE E AND CHARGE J TO LIFT");
        if(CanPunch) return Reason+TEXT("     /     HOLD E AND MOVE     /     J STRIKE OR SHIFT RAM");
        return Reason+TEXT("     /     HOLD E AND MOVE     /     TAP SHIFT TO RAM");
    }
    FString Status;
    if(CrawlOpening.IsSet()) {
        const TCHAR* Keys[]={TEXT("W"),TEXT("W + D"),TEXT("D"),TEXT("S + D"),
                            TEXT("S"),TEXT("S + A"),TEXT("A"),TEXT("W + A")};
        // ReadStep uses the mouse heading even when the burial camera
        // looks across the lane. A rounded key can point through a pier.
        // Use the same fixed bend as the arrow, allowing for body drift.
        double Heading=S.View.Yaw;
        bool NeedsTurn=false;
        const bool Bend=!Gap.CrawlTurn.IsZero();
        auto LaneKeys=[&](V Along,const TCHAR* Action,int* Previous=nullptr) {
            const double Turn=FMath::FindDeltaAngleDegrees(Heading,Along.Rotation().Yaw);
            int Sector=FMath::RoundToInt(Turn/45.);
            if(Previous) {
                // At a tie either key reaches the same whole-degree
                // bearing. Keep the current one within half a printed
                // degree of the boundary. Always recompute the turn.
                if(*Previous!=INDEX_NONE&&FMath::Abs(FMath::FindDeltaAngleDegrees(*Previous*45.,Turn))<=45.*.5+.5)
                    Sector=*Previous;
                *Previous=(Sector+8)%8;
            }
            const double Error=FMath::FindDeltaAngleDegrees(Sector*45.,Turn);
            const int Adjust=FMath::RoundToInt(Error);
            FString Step;
            if(Adjust&&
               Along.Size2D()*FMath::Abs(FMath::Sin(FMath::DegreesToRadians(Error)))>.05*S.Player.Radius()) {
                NeedsTurn=true;
                Step=FString::Printf(TEXT("TURN %s %d DEG"),Adjust<0?TEXT("LEFT"):TEXT("RIGHT"),FMath::Abs(Adjust));
                Heading+=Adjust;
            }
            // Keep the key names stationary as the shoulder moves and
            // the alignment changes. The next step uses the corrected yaw.
            const FString Stroke=FString(Action)+Keys[(Sector+8)%8];
            if(Step.IsEmpty()) return Stroke;
            return Bend?Stroke+TEXT("   /   ")+Step:Step+TEXT(" / ")+Stroke;
        };
        const V Approach=*CrawlOpening-S.Player.Pos();
        const FString First=LaneKeys(Approach,Bend?TEXT("CRAWL "):TEXT(""),PriorKey);
        if(Bend) Status=FString::Printf(TEXT("HOLD E / %s\nTHEN %s"),*First,*LaneKeys(Gap.CrawlTurn,TEXT("")));
        else Status=FString::Printf(TEXT("HOLD E / %s %s / %s"),
            *First,Gap.RoomAhead?TEXT("TO HEADROOM"):TEXT("TO CRAWL"),
            Tired?TEXT("REST FOR RAM"):TEXT("TAP SHIFT TO RAM"));
        if(NeedsTurn&&S.Targeting()) return TEXT("HOLD E / RELEASE LOCK TO LINE UP");
    } else if(Tired) Status=TEXT("HOLD E + MOVE TO SQUEEZE     /     REST FOR RAM");
    else if(CanLift&&!CanPunch) Status=TEXT("PINNED     /     RELEASE E AND CHARGE J TO LIFT");
    else if(!CanPunch) Status=TEXT("HOLD E AND MOVE     /     TAP SHIFT TO RAM");
    else if(CanLift) Status=BothCourses;
    else Status=TEXT("HOLD E TO SQUEEZE     /     MOVE + J TO STRIKE     /     TAP SHIFT TO RAM");
    return Status;
}

const TCHAR* StreetLens::ScoutTrail(const FStreet& Street)
{
    // Keep the remembered turn after escape. Only a locked scout still
    // running behind cover can give the player reason to regain sight.
    if(Street.ScoutTurnMark().IsSet()) return TEXT("SCOUT ESCAPED");
    if(Street.Locked&&Street.WatchingScout()&&Street.OutOfSight>0.f) return TEXT("REGAIN SIGHT");
    return nullptr;
}

// The direction brackets can lie over a shelf while the charged pad
// stops on pavement behind the player mesh. Name that stop without
// drawing a marker through the body or changing the shot.
bool StreetLens::GroundFirst(const FStreet& S,const FHitResult& Stop)
{
    const auto& P=S.Player;
    if(P.Charge<=0.f||P.Trapped||P.Squeeze>.05f||S.BurialClip>0.||P.Strike.Z>=0.||
       !Stop.IsValidBlockingHit()||Stop.ImpactNormal.Z<=.98||!S.IsPavement(Stop.GetComponent())) return false;
    FHitResult Pointed;
    S.SightAim(P.Pos(),&Pointed);
    return Pointed.IsValidBlockingHit()&&!S.IsPavement(Pointed.GetComponent())&&
        Pointed.ImpactPoint.Z>Stop.ImpactPoint.Z&&((Pointed.ImpactPoint-Stop.ImpactPoint)|P.Strike)>0.;
}

TOptional<FVector> StreetLens::StrikeBearing(const FStreet& Street)
{
    if(!Street.Orbit()||Street.Defeat||Street.Held||Street.Targeting()) return {};
    if(Street.Player.Charge>0.f) return Street.View.Vector();
    // The wrist keeps its release bearing while the mouse is free to
    // turn. This cue ends at the first contact or the start of return.
    const auto& P=Street.Player;
    if(!P.Connected&&P.DrivingStroke()&&Street.BurialClip<=0.f&&!P.Trapped&&!Street.Counter.Turning())
        return P.Strike;
    return {};
}

TOptional<FVector> StreetLens::LockPoint(const FStreet& Street,TOptional<FTrafficMark>& Traffic)
{
    Traffic.Reset();
    // Keep the lock and its aim. Draw its sight only on a clear ray
    // to the actual point, just as for the named fighter label.
    const V Position=Street.TrackedPosition();
    const auto& Foe=Street.WatchingScout()?Street.Scout:Street.Rival;
    const auto Screen=Street.Trace(Street.Camera,Position,0.,Street.Player.Body,Foe.Body);
    if(!Screen.bBlockingHit) return Position;
    // Traffic crosses the line of sight even when the target is inside
    // the frame. Mark the vehicle, leaving the hidden fighter unmarked.
    auto* Vehicle=Screen.GetComponent();
    if(Screen.IsValidBlockingHit()&&Vehicle&&!Street.WatchingScout()) {
        if(const auto* Car=Street.Coachwork.Find(Vehicle)) {
            V Top=Screen.ImpactPoint;
            Top.Z=Vehicle->Bounds.Origin.Z+Vehicle->Bounds.BoxExtent.Z;
            const auto Upper=Street.Trace(Street.Camera,Top,0.,Street.Player.Body,Foe.Body);
            if(!Upper.bBlockingHit||Upper.GetComponent()==Vehicle)
                Traffic=FTrafficMark{Top,Car->Model==TEXT("coach")?TEXT("BEHIND BUS"):TEXT("BEHIND VEHICLE")};
        }
    }
    return {};
}

void AStreetHUD::DrawHUD()
{
    Super::DrawHUD();
    auto* P=Cast<AStreetPawn>(GetOwningPawn());
    if(!P||!P->Street||!Canvas) return;
    auto& S=*P->Street;
    // Lay out for 1440 x 810 and scale by the shorter axis, so a 21:9 or
    // 32:9 display keeps the 16:9 proportions instead of doubling them.
    float W=Canvas->SizeX,H=Canvas->SizeY,Scale=FMath::Min(W/1440.f,H/810.f);
    if(S.Menu||S.Defeat||(S.Player.Squeeze<=.05f&&!CrawlGuide.Finishing(S))||S.Player.Charge>0.f||S.Counter.Turning()) CrawlGuide={};
    if(S.Menu) {GripPreview={};DrawPause(S);return;}
    // The monster's aiming mark covers the pedestrian's leg when
    // recording from the close observer instead of the player.
    if(S.Review&&S.Crowd.IsValidIndex(S.FollowPedestrian())) return;
    if(S.Stage==FStreet::Finished) {DrawRect(FLinearColor::Black,0,0,W,H);return;}
    if(S.Stage==FStreet::Leaving) return;
    FLinearColor Ink(.009f,.007f,.006f,.84f), Paper(.93f,.87f,.71f);
    auto Label=[&](float X,float Y,const FString& Line,float Size,FLinearColor TextColor,float Limit=0.f) {
        float Width=0,Height=0;
        Measure(Line,Width,Height,Size*Scale);
        if(Limit>0.f&&Width>Limit) {
            Size*=Limit/Width;
            Height*=Limit/Width;
            Width=Limit;
        }
        DrawRect(FLinearColor(.008f,.006f,.005f,.63f),X-7*Scale,Y-4*Scale,Width+14*Scale,Height+8*Scale);
        Print(Line,TextColor,X,Y,Size*Scale);
    };
    if(S.Interactive()) Label(W*.787,H*.06,TEXT("ESC    /    STREETS AND CONTROLS"),.92f,Paper);
    const bool LockSight=!S.SideView&&!S.Defeat&&S.Targeting();
    bool VisibleLock=false,VisibleRival=false;
    auto Meter=[&](float X,const TCHAR* Name,FCreature& G,FLinearColor Color){
        const bool Core=G.Open()&&G.CarriesCore&&S.Stage==FStreet::Hunting;
        FString Identity=FString::Printf(TEXT("%s    %03d KG"),Name,FMath::RoundToInt(G.Mass));
        if(Core) Identity+=TEXT("   /   CORE");
        const float Price=(&G==&S.Player)?S.MeatThrowCost():0.f;
        if(Price>0.f) Identity+=FString::Printf(TEXT("    /    %.0f KG AFTER THROW"),G.Mass-Price);
        // The rival's meter outlasts the lock. Keep its state legible
        // through a blocked sightline and the handoff back to the mouse.
        const bool Selected=LockSight&& &G==(S.WatchingScout()?&S.Scout:&S.Rival);
        if(Selected) Identity+=TEXT("   /   LOCKED");
        if(Selected&&(VisibleLock||VisibleRival)&&StreetLens::FeedingAtLock(S,VisibleLock))
            Label(X,H-111*Scale,TEXT("FEEDING"),.98f,Color);
        Label(X,H-82*Scale,Identity,1.04f,Price>0.f?FLinearColor(1.f,.56f,.2f):Core?FLinearColor(1,.38f,.16f):Paper,
            Selected?243*Scale:0.f);
        DrawRect(Ink,X,H-54*Scale,243*Scale,8*Scale);
        DrawRect(Color,X,H-54*Scale,FMath::Min(243.f,G.Mass*1.62f)*Scale,8*Scale);
        if(Price>0.f) {
            const float Start=FMath::Min(243.f,(G.Mass-Price)*1.62f);
            DrawRect(FLinearColor(1.f,.36f,.08f),X+Start*Scale,H-54*Scale,
                (FMath::Min(243.f,G.Mass*1.62f)-Start)*Scale,8*Scale);
        }
        DrawRect(Paper,X,H-41*Scale,G.Energy*2.43*Scale,2*Scale);
        if(&G==&S.Player&&(G.Charge>0||G.Capture>0)) {
            const float Progress=FMath::Clamp(FMath::Max(G.Charge,G.Capture/.8f),0.f,1.f);
            DrawRect(Ink,X,H-34*Scale,243*Scale,5*Scale);
            DrawRect(G.Capture>0?Color:Paper,X,H-34*Scale,243*Scale*Progress,5*Scale);
        }
    };
    const TCHAR* PlayerName=S.Player.Form==0?TEXT("BOULDER"):S.Player.Form==1?TEXT("MAW"):TEXT("STRIDER");
    const FLinearColor PlayerInk(.07f,.92f,.78f);
    Meter(W*.04,PlayerName,S.Player,PlayerInk);
    if(CrawlGuide.Finishing(S)) {
        TOptional<V> NoArrow;
        Label(W*.04,H-111*Scale,CrawlGuide.Read(S,NoArrow),.98f,PlayerInk,243*Scale);
    }
    auto Pointer=[&](float X,float Y,FLinearColor Hue) {
        DrawLine(X-6*Scale,Y-8*Scale,X,Y-2*Scale,Hue,2*Scale);
        DrawLine(X+6*Scale,Y-8*Scale,X,Y-2*Scale,Hue,2*Scale);
    };
    auto MarkFighter=[&](const V& Point,const FString& Name,FLinearColor Hue) {
        const float X=Point.X,Y=Point.Y;
        float Length=0,Height=0;
        Measure(Name,Length,Height,Scale*.95f);
        const float Left=FMath::Clamp(X-Length*.5f,W*.04f,W*.96f-Length);
        Label(Left,Y-Height-18*Scale,Name,.95f,Hue);
        Pointer(X,Y,Hue);
    };
    const auto Rack=StreetLens::CabinetMark(S);
    const FString Grip=S.GripLine();
    const V RackPoint=Rack.IsSet()?Project(Rack->Point):V::ZeroVector;
    const bool SeeRack=RackPoint.Z>0.&&RackPoint.X>W*.12&&RackPoint.X<W*.88&&RackPoint.Y>H*.15&&RackPoint.Y<H*.87;
    const FLinearColor RackInk(1.f,.68f,.19f);
    FString Cause,GripPrompt;
    if(Grip.Split(TEXT("\n"),&Cause,&GripPrompt)) {
        const FLinearColor Amber(1.f,.68f,.19f);
        Label(W*.04,H-140*Scale,Cause,.98f,S.ShowInjury()?FLinearColor(1.f,.31f,.18f):Amber);
        Label(W*.04,H-111*Scale,GripPrompt,.98f,Amber);
    } else if(!Grip.IsEmpty()) {
        // Keep the load and release keys beside the meter through
        // the throw. Only the small pointer follows a visible patch.
        const auto Patch=!Rack.IsSet()&&S.Orbit()&&!S.Targeting()?StreetLens::GripPoint(S):TOptional<V>();
        const V Item=Patch.IsSet()?Project(*Patch):V::ZeroVector;
        const bool AtHand=Item.Z>0.&&Item.X>W*.16&&Item.X<W*.84&&Item.Y>H*.15&&Item.Y<H*.87;
        if(AtHand&&!S.ShowInjury()) Pointer(Item.X,Item.Y,PlayerInk);
        Label(W*.04,H-111*Scale,Grip,.98f,
            S.ShowInjury()?FLinearColor(1.f,.31f,.18f):
            S.Held||S.GripLoss==FStreet::EGripLoss::ShieldBroken?PlayerInk:FLinearColor(1.f,.68f,.19f));
        if(const auto* Release=StreetLens::HeldAction(S))
            Label(W*.04,H-140*Scale,Release,.93f,Paper,W*.47f);
    }
    // A cabinet can stay bolted while F selects a shard at the feet.
    // Ask the hand only while looking at a nearby load or its mount.
    if(!S.WasLift&&!S.Held&&Grip.IsEmpty()&&S.Orbit()&&!S.Targeting()&&!S.Defeat&&!S.Player.Trapped&&
       !S.Counter.Turning()&&!S.Player.Charge&&!S.Player.Swing&&!S.CameraLoad()) {
        if(const auto Picked=StreetLens::PreviewGrip(S,SeeRack)) {
            const auto& Pick=*Picked;
            if(GripPreview.Ready(Pick.Item,S.Frame,S.Time)) {
                const FString Offer=StreetLens::GripOffer(S,Pick.Item);
                const auto Spot=VisibleGrip(S,Pick.Item,Pick.Patch);
                const V Screen=Spot.IsSet()?Project(*Spot):V::ZeroVector;
                if(Screen.Z>0.&&Screen.X>W*.16&&Screen.X<W*.84&&Screen.Y>H*.15&&Screen.Y<H*.87&&
                    (!SeeRack||FMath::Abs(Screen.Y-RackPoint.Y)>44*Scale))
                    MarkFighter(Screen,Offer,PlayerInk);
                else Label(W*.04,H-111*Scale,Offer,.98f,PlayerInk);
            } else if(!Pick.Item&&SeeRack) {
                // Leave the bolt instruction on the fixture. Show what F
                // costs before the press, by the mass it would spend.
                Label(W*.04,H-111*Scale,StreetLens::GripOffer(S,nullptr),.98f,RackInk);
            }
        } else if(!S.Player.Squeeze&&S.Player.ReadyToAct()&&S.Player.Parry<=0.f&&
                  S.Player.ChargeLimit()>=CrawlPower) {
            if(const auto* Prompt=StreetLens::GlassOrder(S)) Label(W*.04,H-111*Scale,Prompt,.98f,RackInk);
        }
    }
    if(SeeRack) MarkFighter(RackPoint,Rack->Caption(),RackInk);
    // In the exterior view the only fighter visible on the street may
    // be the rival. Locate the buried core using its own meter colour.
    if(const auto BodyMark=StreetLens::FallPoint(S);BodyMark.IsSet()) {
        const auto Point=Project(*BodyMark);
        if(Point.Z>0&&Point.X>W*.056&&Point.X<W*.944&&Point.Y>H*.15&&Point.Y<H*.91) {
            MarkFighter(Point,PlayerName,PlayerInk);
        }
    }
    const bool OrbitSight=S.Orbit()&&!S.Defeat;
    // The automatic chase camera also keeps the combat lock when
    // traffic cuts across the view. Aim still belongs to the player.
    // The reticle and the charge prompt must report the same contact.
    const auto Bearing=StreetLens::StrikeBearing(S);
    const bool Releasing=S.Player.Charge<=0.f&&Bearing.IsSet();
    const FHitResult Stop=Releasing||(S.Player.Charge>0.f&&!S.Defeat&&(OrbitSight||S.BurialClip>0.))?
        StreetLens::StrikeHit(S):FHitResult();
    bool Loaded=false;
    const FString Action=StreetLens::CrawlWindup(S,Stop,Loaded);
    const bool StrikeSight=OrbitSight||(Loaded&&S.BurialClip>0.&&Stop.bBlockingHit);
    bool TrafficShown=false;
    bool ShowBearing=false;
    const float Unit=FMath::Max(.85f,Scale);
    if(LockSight||StrikeSight) {
        auto Sight=[&](float X,float Y,float Radius,FLinearColor Hue) {
            for(int j:{-1,1}) for(int k:{-1,1}) {
                const float A=X+j*Radius*Unit,B=Y+k*Radius*Unit;
                for(int Pass:{0,1}) {
                    const auto Tint=Pass?Hue:Ink;
                    const float Width=(Pass?1.6f:3.6f)*Unit;
                    DrawLine(A,B,A-j*4*Unit,B,Tint,Width);
                    DrawLine(A,B,A,B-k*4*Unit,Tint,Width);
                }
            }
        };
        auto AimSight=[&](V Axis,float Radius,FLinearColor Hue) {
            const V Aim=Project(S.Camera+Axis*12000.);
            const float Border=(Radius+2.f)*Unit;
            if(!S.Held&&S.Player.Swing>0.f&&(Aim.X<Border||Aim.X>W-Border||Aim.Y<Border||Aim.Y>H-Border)) return;
            if(Aim.Z>0.) Sight(Aim.X,FMath::Clamp(float(Aim.Y),Border,H-Border),Radius,Hue);
        };
        if(LockSight) {
            TOptional<StreetLens::FTrafficMark> Traffic;
            const auto At=StreetLens::LockPoint(S,Traffic);
            if(Traffic.IsSet()) {
                const V Roof=Project(Traffic->Roof);
                if(Roof.Z>0.&&Roof.X>W*.056&&Roof.X<W*.944&&Roof.Y>H*.15&&Roof.Y<H*.87) {
                    const double Gap=V::Distance(S.TrackedPosition(),S.Player.Pos());
                    MarkFighter(Roof,FString::Printf(TEXT("%s   %.0f m"),Traffic->Label,Gap*.01),RackInk);
                    TrafficShown=true;
                }
            }
            const V Target=At.IsSet()?Project(*At):V::ZeroVector;
            if(Target.Z>0.&&Target.X>=18*Unit&&Target.X<W-18*Unit&&Target.Y>=18*Unit&&Target.Y<H-18*Unit) {
                VisibleLock=true;
                Sight(Target.X,Target.Y,11,Paper);
            } else ShowBearing=!TrafficShown&&!S.WatchingScout();
        } else if(OrbitSight&&S.Held) {
            AimSight(S.View.Vector(),9,Paper);
        }
        // In clear air the empty end of the swing projects back onto
        // the player's shoulder. Aim down the same ray as the throw.
        // Show the actual contact instead when the fist will stop short.
        if(StrikeSight&&(S.Player.Charge>0.f||S.Player.Swing>0.f)) {
            const double Power=S.Player.Charge>0.f?S.Player.Charge:S.Player.Power;
            const auto* OwnerPC=Stop.IsValidBlockingHit()?GetOwningPlayerController():nullptr;
            const auto* StrikeShot=OwnerPC&&OwnerPC->PlayerCameraManager?&OwnerPC->PlayerCameraManager->GetCameraCacheView():nullptr;
            if(const auto At=StreetLens::StrikePoint(S,Stop,Loaded,StrikeShot)) {
                const V Mark=Project(*At);
                if(Mark.Z>0.) Sight(Mark.X,Mark.Y,12.-4.*Power,FLinearColor(1.f,.46f,.19f));
            } else if(Bearing&&(!Stop.bBlockingHit||(!Releasing&&S.BurialClip<=0.))) {
                AimSight(*Bearing,12.-4.*Power,PlayerInk);
                if(Grip.IsEmpty()&&StreetLens::GroundFirst(S,Stop))
                    Label(W*.04,H-111*Scale,TEXT("FIST WILL HIT THE GROUND"),.98f,RackInk);
            }
        }
    }
    const auto Corner=S.ScoutTurnMark();
    if(Corner.IsSet()||(S.Locked&&S.Stage==FStreet::Hunting&&(!S.Won||S.Scout.Body))) {
        const bool TrailScout=Corner.IsSet()||S.WatchingScout();
        const FCreature& Tracked=S.WatchingScout()?S.Scout:S.Rival;
        const V Seen=Corner.IsSet()?S.LastScoutSight:S.TrackedPosition();
        const TCHAR* Lost=StreetLens::ScoutTrail(S);
        const double Gap=V::Dist(Seen,S.Player.Pos());
        if(Corner.IsSet()||(!TrafficShown&&Gap>710.)) {
            const V Target=Corner.IsSet()?*Corner:Seen+Up*(Tracked.Radius()*1.75+36);
            const auto Projection=Project(Target);
            if(Projection.Z>0&&Projection.X>W*.056&&Projection.X<W*.944&&Projection.Y>H*.095&&Projection.Y<H*.91&&
                (Lost||!S.Trace(S.Camera,S.WatchingScout()?Seen:Seen+Up*51,0,S.Player.Body,Tracked.Body).bBlockingHit)) {
                const TCHAR* Alert=S.ScoutWarning(Gap);
                const FLinearColor Hue=Corner.IsSet()?FLinearColor(.68f,.69f,.68f):
                    Alert?FLinearColor(1.f,.56f,.17f):TrailScout?FLinearColor(.25f,.93f,1):FLinearColor(1,.68f,.19f);
                const TCHAR* Tag=Alert?Alert:TrailScout?TEXT("SCOUT"):*S.Opponent;
                const FString Trail=Lost?FString(Lost):FString::Printf(TEXT("%s   %.0f m"),Tag,Gap*.01);
                MarkFighter(Projection,Trail,Hue);
                // The shoulder can remain visible over cover when the
                // centre is hidden. Keep the name and leave aim blocked.
                if(!TrailScout) {ShowBearing=false;VisibleRival=true;}
                const int Turn=TrailScout?S.ScoutTurn(S.Camera):0;
                if(Turn) {
                    const float X=Projection.X+Turn*20*Scale,Y=Projection.Y-7*Scale;
                    for(int Side:{-1,1}) {
                        DrawLine(X,Y,X-Turn*6*Scale,Y+Side*5*Scale,Ink,5*Scale);
                        DrawLine(X,Y,X-Turn*6*Scale,Y+Side*5*Scale,Hue,2*Scale);
                    }
                }
            }
        }
    }
    if(ShowBearing) {
        // The arrow sits on the bearing of the unseen rival.
        // Keep the brackets for an actual clear sight line.
        const FVector2D DirOnDial=StreetLens::ThreatDirection(S.Lens.Yaw,S.TrackedPosition()-S.Player.Pos());
        const FVector2D Hub=StreetLens::ThreatHub(DirOnDial,W,H);
        const FVector2D Wing(-DirOnDial.Y,DirOnDial.X);
        const FVector2D Tip=Hub+DirOnDial*(16.*Unit);
        if(!DirOnDial.IsNearlyZero()) for(int Edge:{0,1}) {
            const FLinearColor Hue=Edge?FLinearColor(1.f,.63f,.17f):Ink;
            const float Width=(Edge?3.f:6.f)*Unit;
            for(double Side:{-1.,1.}) {
                const FVector2D End=Hub+Wing*(Side*11.*Unit);
                DrawLine(Tip.X,Tip.Y,End.X,End.Y,Hue,Width);
            }
            const FVector2D Tail=Hub-DirOnDial*(15.*Unit);
            DrawLine(Tip.X,Tip.Y,Tail.X,Tail.Y,Hue,Width);
        }
    }
    if(S.WatchingScout()) Meter(W*.79,TEXT("WITNESS SCOUT"),S.Scout,FLinearColor(.024f,.68f,1.f));
    if(!S.Won&&!S.WatchingScout()&&S.Stage==FStreet::Hunting) Meter(W*.79,*S.Opponent,S.Rival,FLinearColor(1,.54f,.05f));
    TOptional<V> CrawlOpening;
    const FString NoticeText=StreetLens::NoticeLine(S);
    if(!S.Defeat&&S.Counter.Turning())
        Label(W*.04,H*.06,TEXT("ARM CAUGHT     /     RELEASE PARRY TO THROW"),1.04f,Paper);
    else if(!S.Defeat&&S.Player.Barb.Damage>0.f)
        Label(W*.04,H*.06,TEXT("PINNED     /     RELEASE H TO TEAR FREE"),1.04f,Paper);
    else if(!S.Defeat&&S.Player.Pierce&&S.Player.Charge>0.f&&Action.IsEmpty()) {
        Label(W*.04,H*.06,TEXT("PIERCE     /     HOLD H TO PIN"),1.04f,PlayerInk);
        DrawRect(Ink,W*.04,H*.06+26*Scale,197*Scale,6*Scale);
        DrawRect(PlayerInk,W*.04,H*.06+26*Scale,S.Player.Charge*197*Scale,6*Scale);
    }
    else if(!Action.IsEmpty()&&NoticeText.IsEmpty()) {
        const bool Lift=S.Player.Trapped&&S.Player.Strike.Z>.8;
        const float X=W*.04f,Y=H*.06f;
        Label(X,Y,Action,1.22f,Loaded?PlayerInk:Paper);
        DrawRect(Ink,X,Y+26*Scale,197*Scale,6*Scale);
        DrawRect(Loaded?PlayerInk:Paper,X,Y+26*Scale,S.Player.Charge*197*Scale,6*Scale);
        if(Lift) DrawRect(Paper,X+FCreature::LiftThreshold*197*Scale,Y+24*Scale,2*Scale,10*Scale);
    }
    else if(!S.Defeat&&S.Player.Squeeze>.05f) {
        const auto& Gap=S.Passage;
        const FString Status=CrawlGuide.Read(S,CrawlOpening);
        // Project the tested bend from its original street position.
        // Rebuilding it from the moving body makes the turn recede.
        if(CrawlOpening.IsSet()) {
            const auto From=Project(S.Player.Pos());
            const auto To=Project(*CrawlOpening);
            const FVector2D Delta(To.X-From.X,To.Y-From.Y);
            const auto* CrawlController=GetOwningPlayerController();
            const auto* CrawlShot=CrawlController&&CrawlController->PlayerCameraManager?
                &CrawlController->PlayerCameraManager->GetCameraCacheView():nullptr;
            if(From.Z>0.&&To.Z>0.&&Delta.Size()>14.*Scale&&CrawlShot&&StreetLens::CrawlMark(S,*CrawlShot,*CrawlOpening)) {
                const auto Forward=Delta.GetSafeNormal();
                const FVector2D BendPoint(To.X,To.Y);
                const FLinearColor Guide=PlayerInk;
                auto Stroke=[&](FVector2D A,FVector2D B) {
                    DrawLine(A.X,A.Y,B.X,B.Y,Ink,5*Scale);
                    DrawLine(A.X,A.Y,B.X,B.Y,Guide,2*Scale);
                };
                // Keep the tip on the opening as the eye moves. Only
                // shorten the line if the turn lies outside the frame.
                const bool OnScreen=To.X>W*.08&&To.X<W*.92&&To.Y>H*.18&&To.Y<H*.83;
                const double Run=OnScreen?Delta.Size():FMath::Min(Delta.Size(),154.*Scale);
                FVector2D Tip=FVector2D(From.X,From.Y)+Forward*Run;
                // Show the tested approach even when there is no turn.
                // A lone chevron can disappear against the moving back.
                Stroke(Tip-Forward*FMath::Min(56.*Scale,.74*Run),Tip);
                FVector2D Along=Forward;
                if(!Gap.CrawlTurn.IsZero()&&OnScreen) {
                    const auto Next=Project(Gap.Waypoint()+Gap.CrawlTurn);
                    const FVector2D Outgoing=FVector2D(Next.X,Next.Y)-BendPoint;
                    if(Next.Z>0.&&Outgoing.Size()>18.*Scale) {
                        Along=Outgoing.GetSafeNormal();
                        Tip=BendPoint+Along*FMath::Min(Outgoing.Size(),56.*Scale);
                        Stroke(BendPoint,Tip);
                    }
                }
                const FVector2D Side(-Along.Y,Along.X);
                for(double Sign:{-1.,1.}) Stroke(Tip-Along*11.*Scale+Side*(Sign*7.*Scale),Tip);
            }
        }
        FString Now,Next;
        if(CrawlOpening.IsSet()&&Status.Split(TEXT("\n"),&Now,&Next)) {
            Label(W*.04,H*.06,Now,1.04f,PlayerInk,W*.32f);
            Label(W*.39,H*.06,Next,.92f,Paper,W*.32f);
        } else Label(W*.04,H*.06,Status,1.04f,CrawlOpening.IsSet()||CrawlGuide.Stand?PlayerInk:Paper,W*.70f);
    }
    else if(S.Player.Trapped&&!S.Defeat)
        Label(W*.04,H*.06,!S.Player.ReadyToAct()||S.Player.Parry>0.f||S.Player.ChargeLimit()<=FCreature::LiftThreshold?
            TEXT("PINNED     /     HOLD E AND MOVE TO SQUEEZE THROUGH"):
            TEXT("PINNED     /     SHIFT TO BURST     /     CHARGE J TO LIFT     /     E + MOVE TO SQUEEZE THROUGH"),1.04f,Paper);
    else if(!S.Defeat&&!S.Won&&S.Stage==FStreet::Hunting&&S.Rival.Open()&&S.NoticeTime<=0&&!S.WatchingScout()) {
        const double Gap=V::Distance(S.Rival.Pos(),S.Player.Pos());
        const bool Close=Gap<S.Rival.Radius()+S.Player.Radius()+85.;
        if(Close) Label(W*.04,H*.06,TEXT("CORE EXPOSED     /     HOLD E UNTIL THE TRANSFER FINISHES"),1.04f,Paper);
        else if(Gap<S.TendonReach()+S.Rival.Radius()) Label(W*.04,H*.06,S.Anchor==S.Rival.Body?
            TEXT("CORE TETHERED     /     KEEP HOLDING Q     /     HOLD E TO FEED"):
            TEXT("CORE EXPOSED     /     AIM AT THE RIVAL AND HOLD Q TO PULL IT CLOSER"),1.04f,Paper);
        else Label(W*.04,H*.06,FString::Printf(TEXT("EXPOSED CORE     /     %.0f m     /     TAB TO TRACK"),Gap*.01),1.04f,Paper);
    }
    else if(S.NoticeTime<=0&&S.Invasion.Learned(FInvasion::Intake)) {
        V Delta=(S.Won?S.Destination:S.Rival.Pos())-S.Player.Pos();
        double Turn=FMath::FindDeltaAngleDegrees(S.View.Yaw,Delta.Rotation().Yaw);
        FString Guide=S.Invasion.Remaining()==1?TEXT("ONE REMAINS"):FString::Printf(TEXT("%s    %d m    %s"),
            S.Won?TEXT("TRAIL"):*S.Opponent,FMath::RoundToInt32(Delta.Size2D()/100),
            FMath::Abs(Turn)<12?TEXT("AHEAD"):Turn>0?TEXT("RIGHT"):TEXT("LEFT"));
        if(S.Won&&S.Invasion.Remaining()>1) {
            const int Grid=FMath::RoundToInt(S.Destination.X/CityBlockCm);
            Guide+=FString::Printf(TEXT("    /    %s"),FInvasion::District(Grid));
        }
        Label(W*.04,H*.06,Guide,1.,Paper);
        FString Moves;
        if(S.Invasion.Learned(FInvasion::Guard)) Moves+=TEXT("K  GUARD    ");
        if(S.Invasion.Learned(FInvasion::Spring)) Moves+=TEXT("CTRL  SPRING    ");
        if(S.Invasion.Learned(FInvasion::Decoy)) Moves+=TEXT("V  DECOY    ");
        if(S.Invasion.Learned(FInvasion::Bloom)) Moves+=TEXT("B  BLOOM");
        if(S.Invasion.Learned(FInvasion::Flight)) Moves+=TEXT("   SPACE  FLIGHT");
        if(!Moves.IsEmpty()) Label(W*.04,H*.101,Moves,.82f,Paper);
    }
    // A live bearing has priority over the grip report on the same line.
    if(!S.Defeat&&!S.Counter.Turning()&&S.Player.Charge<=0.f&&
       (S.Player.Squeeze>.05f||(S.BurialClip>0.&&S.ShoulderContact.LiftStartZ.IsSet()))) {
        bool Lifting=false;
        const auto ResultText=StreetLens::CrawlResult(S,CrawlOpening,CrawlGuide.Stand,&Lifting);
        if((Lifting||S.Player.Squeeze>.05f)&&!ResultText.IsEmpty())
            Label(W*.04,H*.101,ResultText,.91f,Lifting&&(CrawlGuide.Stand||CrawlOpening.IsSet())?PlayerInk:Paper,W*.92f);
    }
    if(!NoticeText.IsEmpty()) Label(W*.04,H*.06,NoticeText,1.04f,Paper);
}
