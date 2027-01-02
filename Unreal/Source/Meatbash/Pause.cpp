#include "Simulation.h"
#include "Components/InputComponent.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "GameFramework/PlayerController.h"
#include "InputKeyEventArgs.h"
#include "HAL/IConsoleManager.h"
#include "Kismet/GameplayStatics.h"
#include "Kismet/KismetSystemLibrary.h"

const TArray<FStreetRoute>& StreetRoutes()
{
    static const TArray<FStreetRoute> Routes={
        {EKeys::One,TEXT("INVASION"),TEXT("The flock and the hunt"),TEXT("BellStreet.bin")},
        {EKeys::Two,TEXT("BELL STREET"),TEXT("Saffron and the market"),TEXT("Duel.bin")},
        {EKeys::Three,TEXT("DRYDOCK"),TEXT("Rupture the reservoir"),TEXT("Drydock.bin")},
        {EKeys::Four,TEXT("MARKET"),TEXT("Break the last ties at a demolition site"),TEXT("Market.bin")},
        {EKeys::Five,TEXT("BARRICADE"),TEXT("Break the wall and raise a shield"),TEXT("Barricade.bin")},
        {EKeys::Six,TEXT("ROOFTOPS"),TEXT("All traits. Hold Space to fly."),TEXT("Rooftops.bin")},
        {EKeys::Seven,TEXT("BRICKWORK"),TEXT("Jump and strike the first floor windows"),TEXT("Brickwork.bin")},
        {EKeys::Eight,TEXT("COLOSSUS"),TEXT("Cross the district at building height"),TEXT("Colossus.bin")}
    };
    return Routes;
}

void AStreetPawn::SetupPlayerInputComponent(UInputComponent* Input)
{
    Super::SetupPlayerInputComponent(Input);
    TArray<FKey> Keys={EKeys::P,EKeys::Escape,EKeys::N,EKeys::Enter,EKeys::Q,EKeys::F5};
    const TArray<FKey> TuningKeys={EKeys::M,EKeys::Up,EKeys::Down,EKeys::Left,EKeys::Right,EKeys::PageUp,EKeys::PageDown,
        EKeys::BackSpace,EKeys::R,EKeys::L,EKeys::B};
    Keys.Append(TuningKeys);
    for(const auto& Key:TuningKeys) {
        if(Key!=EKeys::Left&&Key!=EKeys::Right&&Key!=EKeys::Up&&Key!=EKeys::Down) continue;
        auto& Repeat=Input->BindKey(Key,IE_Repeat,this,&AStreetPawn::MenuKey);
        Repeat.bExecuteWhenPaused=true;
        Repeat.bConsumeInput=false;
    }
    for(const auto& Route:StreetRoutes()) Keys.Add(Route.Key);
    for(const FKey& Key:Keys) {
        auto& Binding=Input->BindKey(Key,IE_Pressed,this,&AStreetPawn::MenuKey);
        Binding.bExecuteWhenPaused=true;
        Binding.bConsumeInput=false;
    }
}

void AStreetPawn::LoseFocus()
{
    if(Street&&!Street->Menu&&Street->Interactive()&&!Street->MenuTest) MenuKey(EKeys::P);
}

void AStreetPawn::MenuKey(FKey Key)
{
    auto* PC=Cast<APlayerController>(GetController());
    if(!PC||!Street||!Street->Interactive()) return;
    auto& S=*Street;
    if(S.Menu&&(S.Tuning.Visible||(!S.NewGame&&Key==EKeys::M))) {
        S.TuningKey(Key);
        return;
    }
    if(Key==EKeys::P||Key==EKeys::Escape) {
        if(S.NewGame) {S.NewGame=false;return;}
        if(!UGameplayStatics::SetGamePaused(S.World,!S.Menu)) return;
        S.Menu=!S.Menu;
        S.MenuNotice.Reset();
        if(S.Menu) {
            S.InputRelease();
            UE_LOG(LogTemp,Display,TEXT("Street paused in slot %d at frame %d"),S.PlaySlot,S.Frame);
        } else UE_LOG(LogTemp,Display,TEXT("Street resumed at frame %d"),S.Frame);
        PC->FlushPressedKeys();
        return;
    }
    if(!S.Menu) return;
    if(Key==EKeys::N) {S.NewGame=!S.NewGame;return;}
    if(S.NewGame&&Key!=EKeys::Enter) return;
    int Destination=S.PlaySlot;
    const auto& Routes=StreetRoutes();
    for(int i=0;i<Routes.Num();i++) if(Routes[i].Key==Key) Destination=i;
    if(Destination==S.PlaySlot&&Key!=Routes[S.PlaySlot].Key&&Key!=EKeys::Q&&Key!=EKeys::F5&&Key!=EKeys::Enter) return;
    if(!S.ReadOnly&&!S.Save()) {
        S.MenuNotice=TEXT("SAVE FAILED    /    CHECK FREE DISK SPACE");
        return;
    }
    if(Key==EKeys::F5) {
        S.MenuNotice=S.ReadOnly?TEXT("CHECKPOINT DAMAGED    /    WRITING DISABLED"):TEXT("STREET SAVED");
        return;
    }
    if(Key==EKeys::Q) {
        UKismetSystemLibrary::QuitGame(S.World,PC,EQuitPreference::Quit,false);
        return;
    }
    if(S.NewGame&&!S.ArchiveSlot()) {
        S.MenuNotice=TEXT("BACKUP FAILED    /    THE CURRENT STREET IS SAFE");
        S.NewGame=false;
        return;
    }
    if(Destination==S.PlaySlot&&!S.NewGame) {MenuKey(EKeys::P);return;}
    S.Switching=true;
    PC->FlushPressedKeys();
    UGameplayStatics::SetGamePaused(S.World,false);
    const FString Options=FString::Printf(TEXT("StreetSlot=%d%s"),Destination,S.NewGame?TEXT("?NewStreet"):TEXT(""));
    UGameplayStatics::OpenLevel(S.World,FName(TEXT("/Engine/Maps/Entry")),true,Options);
}

void FStreet::InputRelease()
{
    RecoilPress=ERecoilPress::None;
    Player.Charge=Player.Spring=0;
    Player.Feeding=Player.Braced=false;
    WasLift=LiftConsumed=false;
    GripLoss=EGripLoss::None;
    GripMount.Reset();
    PeeledLoad.Reset();
    Anchor=nullptr;
    Strand.Peel=Strand.Grip=Strand.Pull=0.;
    Strand.Routed=false;
    Strand.Swing=Strand.TurnRate=V::ZeroVector;
    Strand.Stuck=Strand.Climbing=Strand.AwaitRelease=false;
    Strand.Balance=Strand.LaunchVelocity=V::ZeroVector;
    for(auto& Paw:Strand.Paws) Paw=FTether::FPaw{};
    if(Strand.SkinMesh) Strand.SkinMesh->SetVisibility(false);
    Held=nullptr;
}

void AStreetHUD::DrawPause(const FStreet& S)
{
    if(S.Tuning.Visible) {DrawTuning(S);return;}
    const float W=Canvas->SizeX,H=Canvas->SizeY;
    const float U=FMath::Min(W/1440.f,H/810.f),L=(W-1240.f*U)*.5f,T=(H-680.f*U)*.5f;
    const FLinearColor Ink(.006f,.009f,.009f,.89f),Bone(.96f,.899f,.78f),Quiet(.49f,.53f,.5f);
    const FLinearColor Flesh(1,.27f,.10f),Mint(.21f,.9f,.73f);
    auto Write=[&](float X,float Y,const FString& Line,FLinearColor Color,float Size=1.f) {
        Print(Line,Color,L+X*U,T+Y*U,Size*U);
    };
    auto Rule=[&](float Y){ DrawRect(FLinearColor(.57f,.62f,.60f,.27f),L,T+Y*U,U*1240,U); };
    DrawRect(Ink,0,0,W,H);
    Write(0,0,TEXT("MEATBASH"),Bone,2.77f);
    Write(1095,26,TEXT("PAUSED"),Mint,1.22f);
    Rule(87);
    Write(0,119,TEXT("STREETS"),Quiet,.98f);
    Write(679,119,TEXT("CONTROLS"),Quiet,.98f);
    const auto& Routes=StreetRoutes();
    for(int i=0;i<Routes.Num();i++) {
        float Y=147+i*47;
        if(S.PlaySlot==i) DrawRect(Mint,L,T+Y*U,U*4,U*43);
        Write(23,Y+4,FString::Printf(TEXT("%d"),i+1),Mint,1.11f);
        Write(72,Y,Routes[i].Name,S.PlaySlot==i?Mint:Bone,1.24f);
        Write(72,Y+25,Routes[i].Goal,Quiet,.96f);
    }
    Write(23,532,TEXT("Each street saves separately."),Quiet,.96f);
    const TCHAR* Keys[]={TEXT("WASD"),TEXT("MOUSE"),TEXT("J   /   H + J   /   K"),TEXT("E   /   Q"),TEXT("Q + L CTRL"),TEXT("ON WALL"),TEXT("F"),TEXT("SPACE   /   SHIFT"),TEXT("1   2   3"),TEXT("TAB   /   C   /   X"),TEXT("T   /   Y"),TEXT("R"),TEXT("V   /   B   /   CTRL"),TEXT("A/D + SHIFT + K")};
    const TCHAR* Actions[]={TEXT("Camera relative. Hold Z to walk."),TEXT("Look and aim. Arrows also work."),TEXT("Blunt   /   Pierce   /   Parry"),TEXT("Feed or climb   /   Tether"),TEXT("Hold length and swing. A/D steer."),TEXT("W/S climb. A/D cross. Space kicks."),TEXT("Lift and throw. K drops or cancels."),TEXT("Jump, hold to glide   /   Dodge"),S.PlaySlot==0?TEXT("Change form at the landing site"):TEXT("Boulder   /   Maw   /   Strider"),TEXT("Lock   /   Side   /   Cinematic"),TEXT("Advance time   /   Toggle rain"),TEXT("Rematch after defeat"),TEXT("Decoy   /   Bloom   /   Spring"),TEXT("Catch swing. Release K to throw.")};
    static_assert(UE_ARRAY_COUNT(Actions)==UE_ARRAY_COUNT(Keys));
    for(int i=0;i<int(UE_ARRAY_COUNT(Keys));i++) {
        Write(679,151+i*29,Keys[i],Mint,.96f);
        Write(878,151+i*29,Actions[i],Bone,.96f);
    }
    Rule(560);
    if(S.NewGame) {
        Write(0,590,TEXT("Archive this save and restart this street?"),Flesh,1.29f);
        Write(0,642,TEXT("ENTER    Confirm                ESC    Cancel"),Bone);
    } else {
        Write(0,590,TEXT("ESC    Resume         M    Tuning         F5    Save         Q    Save and quit         N    Restart this street"),Bone,1.13f);
        if(S.Tuning.Error) Write(0,642,S.Tuning.Message,Flesh);
        else if(!S.MenuNotice.IsEmpty()) Write(0,642,S.MenuNotice,Flesh);
        else if(S.ReadOnly) Write(0,642,TEXT("Damaged save. Writing is disabled."),Flesh);
        else if(!S.PlaySlot&&S.Invasion.Learned(FInvasion::Intake))
            Write(0,642,FString::Printf(TEXT("%d core linings    /    Landing site %.0f m away    /    Select a form twice to confirm its cost"),
                S.Invasion.Linings(),V::Dist2D(S.Player.Pos(),S.LandingSite())*.01),Quiet,.98f);
        else Write(0,642,FString::Printf(TEXT("%d surviving cores      /      %.0f kg      /      %02d.%02d"),
            S.Invasion.Remaining(),S.Player.Mass,int(S.Hour),int(FMath::Frac(S.Hour)*60)),Quiet,.98f);
    }
}

void FStreet::VerifyMenu(APlayerController* PC)
{
    // Use real press/release events. A separate folder protects player saves.
    ++MenuFrame;
    auto Send=[&](FKey Key,EInputEvent Action) {
        PC->InputKey(FInputKeyEventArgs(World->GetGameViewport()->Viewport,
            FInputDeviceId::CreateFromInternalId(0),Key,Action,FPlatformTime::Cycles64()));
    };
    auto Check=[&](bool OK,const TCHAR* Claim) {
        if(OK) return;
        UE_LOG(LogTemp,Error,TEXT("Street menu invariant failed: %s in slot %d"),Claim,PlaySlot);
        FPlatformMisc::RequestExit(false);
    };
    if(MenuFrame==5) {
        Check(!Menu,TEXT("starts unpaused"));
        if(!PlaySlot) Check(Stage==Landing&&Player.Mass==8,TEXT("the campaign starts at the flock"));
        if(PlaySlot==1) Check(Stage==Hunting&&Player.Mass==100,TEXT("the duel has a separate starting mass"));
        if(PlaySlot==2) Check(V::Dist2D(Player.Pos(),Waterworks())<1000,TEXT("the reservoir is reachable at arrival"));
        if(PlaySlot==3) Check(V::Dist2D(Player.Pos(),V(2010,2321,0))<110,TEXT("market starts beside the supports"));
        if(PlaySlot==5) Check(Invasion.Learned(FInvasion::Flight)&&Invasion.Learned(FInvasion::Decoy)&&Player.Mass==180.f,
            TEXT("the rooftop sandbox starts with flight and living bait"));
        if(PlaySlot==7) {
            UE_LOG(LogTemp,Display,TEXT("Colossus entry %.2f of %.2f kg radius %.2f cm at %s"),
                Player.Mass,Tune.TitanMass,Player.Radius(),*Player.Pos().ToCompactString());
            Check(Player.Mass==Tune.TitanMass&&Player.Radius()>180.f,
                TEXT("Colossus uses a full scale body on a separate street"));
        }
        if(PlaySlot==6||PlaySlot==3) {
            int Supports=0,Cut=0;
            for(const auto& [M,Part]:Parts) if(Part.Kind==FPart::Column&&Sites[Part.Site].Center.Equals(V(1710,1710,9))) {
                Supports++;
                Cut+=Part.Size.X*Part.Size.Y<100.;
            }
            Check(Supports==4&&Cut==(PlaySlot==3?2:0),TEXT("only the demolition route starts with two prepared columns"));
        }
        if(PlaySlot==6) Check(V::Dist2D(Player.Pos(),V(1571,514,0))<110&&Player.Facing.Y>.9,
            TEXT("brickwork starts under the intact windows"));
        if(PlaySlot==4) {
            const V At=Player.Pos();
            const auto Wall=Trace(At,At+Player.Facing*454.,7.,Player.Body);
            Check(V::Dist2D(At,BarricadeStart())<110&&Player.Facing.Y>.9&&Wall.bBlockingHit&&
                (Buildings.Contains(Wall.GetComponent())||Parts.Contains(Wall.GetComponent())),
                TEXT("barricade starts facing a wall within reach"));
            if(const auto* Pool=Buildings.Find(Wall.GetComponent())) {
                if(const auto* Site=Pool->Find(Wall.Item)) {
                    const auto& Building=Sites[*Site];
                    if(Building.Front.StartsWith(TEXT("repair"))) {
                        const auto Door=Building.GarageDoor(-Player.Facing);
                        const V FromDoor=Door.Angle.UnrotateVector(Wall.ImpactPoint-Door.Center);
                        Check(FMath::Abs(FromDoor.Y)>Door.Size.Y*.5+Player.Radius(),
                            TEXT("barricade leaves room for the wrist between the strike and the shutter"));
                    }
                }
            }
            for(auto* Vehicle:Vehicles) {
                V Nearest;
                const double Gap=Vehicle->GetClosestPointOnCollision(At,Nearest);
                Check(Gap>Player.Radius()*1.41,TEXT("barricade has room for a full stride beside the vehicle"));
            }
        }
    }
    if(MenuFrame==19||MenuFrame==32) Send(EKeys::Escape,IE_Pressed);
    if(MenuFrame==20||MenuFrame==33) Send(EKeys::Escape,IE_Released);
    if(MenuFrame==22) {
        Check(Menu&&UGameplayStatics::IsGamePaused(World),TEXT("Escape pauses the world"));
        FrozenFrame=Frame;
        if(!PlaySlot) FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir()/TEXT("Pause.png"),true,false);
    }
    // Exercise the same bindings and per-project files as a player. Only the
    // test path changes. A level transition must keep the applied settings.
    if(MenuFrame==23) Send(EKeys::M,IE_Pressed);
    if(MenuFrame==24) Send(EKeys::M,IE_Released);
    auto Tap=[&](FKey Key) {Send(Key,IE_Pressed);Send(Key,IE_Released);};
    if(MenuFrame==25) {
        Check(Tuning.Visible&&!Tuning.Error,TEXT("the pause menu opens tuning"));
        if(PlaySlot==0) Tap(EKeys::Left);
        if(PlaySlot==1) {
            Check(Tune.Gravity==970.f&&World->GetGravityZ()==-970.f,TEXT("the next street inherits gravity"));
            Tap(EKeys::Down);
        }
        if(PlaySlot==2) {
            Check(Tune.MonsterWeight==1.05f,TEXT("physical weight survives a street change"));
            FFileHelper::SaveStringToFile(TEXT("Gravity = 420\nCarYield = -1\n"),*Tuning.Path);
            Tap(EKeys::L);
        }
        if(PlaySlot==3) {
            Check(Tune.Gravity==420.f&&Tune.CarYield==150.f,TEXT("external tuning persists"));
            Tap(EKeys::PageDown);
        }
        if(PlaySlot==4) {
            Check(Tuning.Defaults.CarYield==150.f,TEXT("baked defaults load in a new street"));
            Tap(EKeys::Right);
        }
        if(PlaySlot==5) Tap(EKeys::PageUp);
        if(PlaySlot==6) Tap(EKeys::PageDown);
    }
    if(MenuFrame==26) {
        if(PlaySlot==0) {
            Check(Tuning.Draft.Gravity==970.f&&Tune.Gravity==980.f,TEXT("draft gravity does not change the live world"));
            FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir()/TEXT("Tuning.png"),true,false);
        }
        if(PlaySlot==1) Tap(EKeys::Right);
        if(PlaySlot==2) {
            Check(Tuning.Error&&Tune.Gravity==970.f&&Tuning.Draft.Gravity==970.f,TEXT("invalid profile rejects all changes"));
            FFileHelper::SaveStringToFile(TEXT("Gravity = 420\nCarYield = 150\nVehicleWeight = 2\nSpinInertia = 2\nCoverMass = 61\nFibreStretch = 1.45\nCameraHold = 0.4\nSurgeImpulse = 29\n"
                "RenderScale = 74\nSharpen = 0.20\nGlassBreak = 0.16\nBrickBreak = 0.33\nConcreteBreak = 1.1\nWoodBreak = 0.83\nPropBreak = 0.35\nCaseTear = 0.72\n"),*Tuning.Path);
            Tap(EKeys::L);
        }
        if(PlaySlot==3) Tap(EKeys::B);
        if(PlaySlot==4) Tap(EKeys::Escape);
        if(PlaySlot==5) Tap(EKeys::Right);
        if(PlaySlot==6) Tap(EKeys::PageDown);
    }
    if(MenuFrame==27) {
        if(PlaySlot==1) Check(Tuning.Draft.MonsterWeight==1.05f,TEXT("monster weight accepts arrow keys"));
        if(PlaySlot==2) Check(!Tuning.Error&&Tuning.Draft.Gravity==420.f&&Tuning.Draft.CarYield==150.f,
            TEXT("the corrected profile loads without a restart"));
        if(PlaySlot==3) Check(Tuning.Confirm&&Tuning.Defaults.Gravity==980.f,TEXT("baking needs confirmation"));
        if(PlaySlot==4) Check(!Tuning.Visible&&Tune.Gravity==420.f,TEXT("Escape discards the edit"));
        if(PlaySlot==5) Tap(EKeys::Down);
        if(PlaySlot==6) Tap(EKeys::PageDown);
    }
    if(MenuFrame==28&&PlaySlot==5) Tap(EKeys::Right);
    if(MenuFrame==28&&PlaySlot==6)
        FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir()/TEXT("TuningMasonry.png"),true,false);
    if(MenuFrame==29&&PlaySlot==5) {
        Check(Tuning.Draft.RenderScale==75.f&&Tuning.Draft.Sharpen==.25f&&
            Tune.RenderScale==74.f&&Tune.Sharpen==.20f,TEXT("Display edits are staged until Enter"));
        FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir()/TEXT("TuningDisplay.png"),true,false);
    }
    if(MenuFrame==29&&PlaySlot!=4) Tap(PlaySlot<=5?EKeys::Enter:EKeys::Escape);
    if(MenuFrame==31) {
        Check(Menu&&!Tuning.Visible&&!Tuning.Error,TEXT("return to pause with valid settings"));
        if(!PlaySlot) Check(World->GetGravityZ()==-970.f,TEXT("applied gravity updates the live world"));
        if(PlaySlot==1) Check(FMath::Abs(Player.Body->GetMass()-105.f)<.1f&&Player.Mass==100.f&&
            FMath::Abs(Rival.Body->GetMass()-126.f)<.1f,TEXT("tuning updates both physics bodies without changing food"));
        if(PlaySlot==2) {
            Check(Tune.CoverMass==61.f&&Tune.FibreStretch==1.45f&&Tune.CameraHold==.4f&&Tune.SurgeImpulse==29.f,
                  TEXT("reload applies the cover, tissue, camera and dust controls"));
            Check(Player.Body->BodyInstance.InertiaTensorScale==V(2.)&&
                  FMath::Abs(Vehicles[0]->GetMass()-2.f*Coachwork.FindChecked(Vehicles[0]).Mass)<.1,
                  TEXT("reloading a profile changes existing monsters and cars"));
        }
        if(PlaySlot==3) Check(Tuning.Defaults.Gravity==420.f,TEXT("baking promotes current values"));
        if(PlaySlot==5||PlaySlot==6) {
            const auto* Scale=IConsoleManager::Get().FindConsoleVariable(TEXT("r.ScreenPercentage"));
            const auto* Sharp=IConsoleManager::Get().FindConsoleVariable(TEXT("r.Tonemapper.Sharpen"));
            Check(Scale&&Sharp&&Tune.RenderScale==75.f&&Tune.Sharpen==.25f&&
                Scale->GetFloat()==Tune.RenderScale&&Sharp->GetFloat()==Tune.Sharpen,
                TEXT("both Display edits reach the renderer and survive a street change"));
            UE_LOG(LogTemp,Display,TEXT("Display slot %d live resolution %.0f%% sharpening %.2f"),PlaySlot,
                Scale?Scale->GetFloat():-1.f,Sharp?Sharp->GetFloat():-1.f);
        }
        if(PlaySlot>=2&&PlaySlot<=4) {
            // Ask the same material selector that resolves a live strike.
            auto RoutesWork=[](const FStreetTuning& Profile) {
                FPart Sample;
                Sample.Kind=FPart::Wall;Sample.Finish=TEXT("sash");Sample.Size=V(2,240,220);
                if(Profile.Threshold(Sample)!=.16f) return false;
                Sample.Finish=TEXT("brick");Sample.Size.X=28.;
                if(Profile.Threshold(Sample)!=.33f) return false;
                Sample.Finish=TEXT("cement");
                if(Profile.Threshold(Sample)!=1.1f) return false;
                Sample.Kind=FPart::Timber;Sample.Finish=TEXT("bark");
                if(Profile.Threshold(Sample)!=.83f) return false;
                Sample.Kind=FPart::Loose;Sample.Finish=TEXT("log");
                if(Profile.Threshold(Sample)!=.83f) return false;
                Sample.Kind=FPart::Prop;Sample.Finish=TEXT("display");
                if(Profile.Threshold(Sample)!=.35f) return false;
                Sample.Kind=FPart::Loose;
                return Profile.Threshold(Sample)==.72f;
            };
            Check(RoutesWork(Tune),TEXT("applied break limits follow the struck material"));
            if(PlaySlot>=3) Check(RoutesWork(Tuning.Defaults),TEXT("baked break limits survive loading a new street"));
        }
        UE_LOG(LogTemp,Display,TEXT("Tuning slot %d applied gravity %.1f, body %.2f kg, food %.2f kg"),
            PlaySlot,World->GetGravityZ(),Player.Body->GetMass(),Player.Mass);
    }
    if(MenuFrame==30) Check(Frame==FrozenFrame,TEXT("no simulation steps during pause"));
    if(MenuFrame==39) {
        Check(!Menu&&Frame>FrozenFrame,TEXT("resume advances the simulation"));
        Send(EKeys::P,IE_Pressed);
    }
    if(MenuFrame==40) Send(EKeys::P,IE_Released);
    if(MenuFrame==45) {
        Check(Menu,TEXT("P opens the same controls"));
        const auto& Routes=StreetRoutes();
        if(PlaySlot+1<Routes.Num()) Send(Routes[PlaySlot+1].Key,IE_Pressed);
        else {
            const FString Folder=FPaths::GetPath(SavePath());
            Check(Save()&&ArchiveSlot(),TEXT("the last route can be backed up"));
            TSet<FString> Slots;
            for(const auto& Route:Routes) {
                Slots.Add(FString(Route.File));
                Check(FPaths::FileExists(Folder/Route.File),TEXT("each route was saved"));
            }
            Check(Slots.Num()==Routes.Num(),TEXT("each route has a unique checkpoint"));
            UE_LOG(LogTemp,Display,TEXT("STREET MENU PASS"));
            FPlatformMisc::RequestExit(false);
        }
    }
    if(MenuFrame>96) Check(false,TEXT("slot switch timed out"));
}
