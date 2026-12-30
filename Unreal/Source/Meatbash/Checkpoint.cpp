#include "Simulation.h"
#include "Serialization/MemoryWriter.h"
#include "Serialization/MemoryReader.h"
#include "Misc/Crc.h"

FString FStreet::SavePath() const
{
    if(FParse::Param(FCommandLine::Get(),TEXT("StreetWrite"))||FParse::Param(FCommandLine::Get(),TEXT("StreetRead")))
        return FPaths::ProjectSavedDir()/TEXT("Tests/BellStreet.bin");
    const FString Folder=MenuTest?FString::Printf(TEXT("Tests/Slots/%u"),FPlatformProcess::GetCurrentProcessId()):TEXT("SaveGames");
    return FPaths::ProjectSavedDir()/Folder/StreetRoutes()[PlaySlot].File;
}

bool FStreet::ArchiveSlot() const
{
    const FString Active=SavePath();
    if(!FPaths::FileExists(Active)) return true;
    const FString Folder=FPaths::GetPath(Active)/TEXT("History");
    IFileManager::Get().MakeDirectory(*Folder,true);
    const FString Copy=Folder/FString::Printf(TEXT("%s-%lld.bin"),*FPaths::GetBaseFilename(Active),FDateTime::UtcNow().GetTicks());
    return IFileManager::Get().Copy(*Copy,*Active,false)==COPY_OK;
}

namespace
{
constexpr uint32 CheckpointVersion=0x4D420037;
struct FBodyState
{
    V P,Velocity,Spin;
    Rot R;
    FBodyState()=default;
    explicit FBodyState(UPrimitiveComponent* C):P(C->GetComponentLocation()),Velocity(C->GetPhysicsLinearVelocity()),Spin(C->GetPhysicsAngularVelocityInRadians()),R(C->GetComponentRotation()){}
    void Apply(UPrimitiveComponent* C) const {
        C->SetWorldLocationAndRotation(P,R,false,nullptr,ETeleportType::TeleportPhysics);
        C->SetPhysicsLinearVelocity(Velocity);
        C->SetPhysicsAngularVelocityInRadians(Spin);
    }
    friend FArchive& operator<<(FArchive& Ar,FBodyState& B) {return Ar<<B.P<<B.R<<B.Velocity<<B.Spin;}
};
struct FRecord
{
    FPart Part;
    FBodyState Body;
    friend FArchive& operator<<(FArchive& Ar,FRecord& Item) {
        auto& P=Item.Part;
        uint8 Type=P.Kind;
        Ar<<Item.Body<<Type<<P.Site<<P.Size<<P.UV<<P.Wear<<P.Food<<P.Finish<<P.Outline<<P.Leg;
        if(P.Finish==TEXT("graft")) Ar<<P.Carrier;
        P.Kind=static_cast<FPart::EKind>(Type);
        return Ar;
    }
    FArchive& Header(FArchive& Ar,uint32 Version) {
        Ar<<*this;
        if(Ar.IsLoading()) {Part.Center=Body.P;Part.Angle=Body.R;}
        // A falling wall can rotate and land beside a different facade.
        // Its current transform cannot recover the original load path.
        if(Part.Kind==FPart::FallingSpan) {
            if(Version>=0x4D420037u) {
                uint8 Known=Part.BearingKnown?1:0;
                Ar<<Known;
                if(Known>1) {Ar.SetError();return Ar;}
                Part.BearingKnown=Known!=0;
                if(Part.BearingKnown) {
                    // A thin cement lip is a floor in its seated orientation.
                    // A tumble must not turn it into a supporting wall on load.
                    Ar<<Part.Center<<Part.Angle;
                    if(Part.Center.ContainsNaN()||Part.Angle.ContainsNaN()) Ar.SetError();
                }
            } else if(Ar.IsLoading()) Part.BearingKnown=false;
        }
        return Ar;
    }
    UPrimitiveComponent* Spawn(FStreet& Street,const FStreet::FDisplay* Stock=nullptr) {
        // Build collision and trim at the actual pose, then restore the
        // bearing used by FailureFront, as when a sash breaks in flight.
        const V Seat=Part.Center;
        const Rot Rest=Part.Angle;
        Part.Center=Body.P;
        Part.Angle=Body.R;
        auto* Created=Street.Add(Part,Body.Velocity,Body.Spin,Stock);
        if(Created&&Part.Kind==FPart::FallingSpan) {
            FPart& Piece=Street.Parts.FindChecked(Created);
            Piece.Center=Seat;
            Piece.Angle=Rest;
        }
        return Created;
    }
};

// The three lower bays are the last supports for one hanging bay.
// Only the middle one moves. The same next FailureFront must run
// whether or not its body has just crossed the archive.
bool CheckBearingResume(FStreet& Source)
{
    auto Rig=MakeUnique<FStreet>(Source.Pawn);
    Rig->Materials=Source.Materials;
    Rig->RubbleContact=Source.RubbleContact;
    Rig->Player.Body=Source.Player.Body;
    auto& Tower=Rig->Sites.AddDefaulted_GetRef();
    Tower.Open=true;Tower.Top=TEXT("loft2");
    Tower.Center=V(8300.,4200.,23000.);
    Tower.Size=V(1760.,1760.,1350.);
    constexpr double Rise=940./3.;
    FPart Wall;
    Wall.Finish=Tower.Top;Wall.Site=0;Wall.Kind=FPart::Wall;
    Wall.Center=Tower.Center+V(858.,0.,410.+.5*Rise);
    Wall.Size=V(44.,1670.,Rise);
    Wall.UV=FLinearColor(1.f,1.f/3.f,0.f,2.f/3.f);
    Wall.Outline={{0.,0.},{1.,0.},{1.,.96},{0.,1.}};
    const auto Bays=Wall.SplitBays(Rig->Tune);
    if(Bays.Num()<3) return false;
    // The upper row starts on the actual sloping bed of this wall.
    // An isolated middle bay has no deck or returns to bridge the site.
    FPart Course=Wall;
    const double RightFraction=Wall.Outline[2].Y;
    Course.Center.Z+=RightFraction*Rise;
    Course.UV.A-=float(RightFraction)*Wall.UV.G;
    Course.Outline={{0.,1.-RightFraction},{1.,0.},{1.,1.},{0.,1.}};
    const auto NextBays=Course.SplitBays(Rig->Tune);
    if(!NextBays.IsValidIndex(1)) return false;
    FPart MiddleBay=NextBays[1];
    MiddleBay.Kind=FPart::Hanging;
    V Joint=MiddleBay.Center;
    const double Bed=FPart::SharedCut(Bays[1],MiddleBay,0.,Joint);
    if(Bed<=0.) return false;
    auto FreeBay=[&](int Index) {
        auto* Lower=Rig->Add(Bays[Index]);
        Rig->LoseBearing(Lower,{});
        return Lower;
    };
    auto* Left=FreeBay(0);
    auto* Right=FreeBay(2);
    FPart Upper=Bays[1];
    Upper.Kind=FPart::Hanging;
    Upper.Center.Z+=Rise;
    Upper.UV.A-=1.f/3.f;
    bool Valid=true;
    for(int Trial=0;Trial<6;++Trial) {
        auto* Lower=FreeBay(1);
        const V Seat=Bays[1].Center;
        V Where=Seat;
        Rot Turn=Wall.Angle;
        if(Trial==0) Where+=V(54.,0.,-41.);
        if(Trial==1) Where+=V(56.,0.,0.);
        if(Trial==2) Where.Z-=43.;
        if(Trial==3) {
            Where=Tower.Center+V(-858.,Tower.Center.Y-Seat.Y,Seat.Z-Tower.Center.Z);
            Turn.Yaw+=180.;
        }
        Lower->SetWorldLocationAndRotation(Where,Turn,false,nullptr,ETeleportType::TeleportPhysics);
        auto Holds=[&]() {
            auto* Above=Rig->Add(Upper);
            Rig->Failing.Add(0);
            Rig->FailureFront();
            const auto State=Rig->Parts.FindChecked(Above).Kind;
            Valid&=State==FPart::Hanging||State==FPart::FallingSpan;
            Rig->Remove(Above);
            return State==FPart::Hanging;
        };
        const bool Live=Holds();
        // 036 carried the world transform alone. An old load re-saved
        // today must not turn an unknown seat into a bearing.
        for(int Pass=0;Pass<1+(Trial==5);++Pass) {
            const bool Legacy=Trial>=4&&Pass==0;
            FRecord From{Rig->Parts.FindChecked(Lower),FBodyState(Lower)};
            TArray<uint8> Bytes;
            FMemoryWriter Out(Bytes);
            if(Legacy) Out<<From;
            else From.Header(Out,CheckpointVersion);
            Out<<From.Part.Facing<<From.Part.GlazedBays<<From.Part.TornEdges<<From.Part.BulkDensity;
            Rig->Remove(Lower);
            FMemoryReader In(Bytes);
            FRecord To;
            To.Header(In,Legacy?0x4D420036u:CheckpointVersion)<<To.Part.Facing<<To.Part.GlazedBays<<To.Part.TornEdges<<To.Part.BulkDensity;
            Valid&=!In.IsError()&&In.AtEnd();
            Lower=To.Spawn(*Rig);
            Valid&=Lower->IsSimulatingPhysics()&&Lower->GetComponentLocation().Equals(Where,.01)&&
                Lower->GetComponentRotation().Equals(Turn,.01);
            if(Trial<4) {
                const FPart& Rebuilt=Rig->Parts.FindChecked(Lower);
                Valid&=Rebuilt.Center.Equals(Seat,.01)&&Rebuilt.Angle.Equals(Bays[1].Angle,.01);
            }
        }
        const bool Restored=Holds();
        UE_LOG(LogTemp,Display,TEXT("Bay seat %d live %d restored %d"),Trial,int(Live),int(Restored));
        Valid&=Live==(Trial==0||Trial>=4)&&Restored==(Trial==0);
        Rig->Remove(Lower);
    }
    // Three neighbours on one wall can hold one bay above them. They
    // cannot balance a whole floor on one side of its gravity line.
    auto* Middle=FreeBay(1);
    FPart Deck;
    Deck.Site=0; Deck.Kind=FPart::Hanging; Deck.Finish=TEXT("cement");
    Deck.Center=Tower.Center+Up*(410.+Rise);
    Deck.Size=V(1668.,1668.,23.);
    auto StaysUp=[&](const FPart& Member) {
        auto* Above=Rig->Add(Member);
        Rig->Failing.Add(0);
        Rig->FailureFront();
        const auto State=Rig->Parts.FindChecked(Above).Kind;
        const bool Standing=State==FPart::Hanging;
        Valid&=(Standing||State==FPart::FallingSpan)&&Above->IsSimulatingPhysics()!=Standing;
        Rig->Remove(Above);
        Rig->FailureFront();
        Valid&=Rig->Failing.IsEmpty();
        return Standing;
    };
    const bool OneWall=StaysUp(Deck);
    Valid&=Rig->Parts.Num()==3;
    const bool NearBay=StaysUp(MiddleBay);
    FPart Opposed=MiddleBay;
    Opposed.Center-=2.*Flat(Opposed.Center-Tower.Center);
    Opposed.Angle.Yaw+=180.;
    auto Landing=[&](const FPart& Member) {
        FPart Platform;
        Platform.Site=0;Platform.Kind=FPart::Prop;Platform.Finish=TEXT("EscapeLanding");
        Platform.Angle=Member.Angle;Platform.Size=V(130.,474.,164.);
        Platform.Center=Member.Center+Platform.Angle.Vector()*88.;
        return Rig->Add(Platform);
    };
    for(bool Struck:{false,true}) {
        auto* Near=Rig->Add(MiddleBay);
        auto* Far=Rig->Add(Opposed);
        auto* Kept=Landing(MiddleBay);
        auto* Lost=Landing(Opposed);
        if(Struck) Rig->LoseBearing(Far,{});
        Rig->Failing.Add(0);
        Rig->FailureFront();
        const bool Independent=Rig->Parts.FindChecked(Near).Kind==FPart::Hanging&&!Near->IsSimulatingPhysics()&&
            Rig->Parts.FindChecked(Far).Kind==FPart::FallingSpan&&Far->IsSimulatingPhysics()&&
            Rig->Parts.FindChecked(Kept).Kind==FPart::Prop&&!Kept->IsSimulatingPhysics()&&
            Rig->Parts.FindChecked(Lost).Kind==FPart::Loose&&Lost->IsSimulatingPhysics();
        UE_LOG(LogTemp,Display,TEXT("Independent bays and landings struck %d valid %d"),int(Struck),int(Independent));
        Valid&=Independent;
        Rig->Remove(Near);Rig->Remove(Far);Rig->Remove(Kept);Rig->Remove(Lost);
    }
    TArray<UPrimitiveComponent*,TInlineAllocator<3>> FarWall;
    for(int i=0;i<3;i++) {
        FPart Opposite=Bays[i];
        Opposite.Center-=2.*Flat(Opposite.Center-Tower.Center);
        Opposite.Angle.Yaw+=180.;
        auto* Bay=Rig->Add(Opposite);
        Rig->LoseBearing(Bay,{});
        FarWall.Add(Bay);
    }
    const bool Balanced=StaysUp(Deck);
    // Punch the standing slab before losing support. Only
    // the plug leaves. The same ring then sees both walls or just one.
    FPart Plate=Deck;
    Plate.Kind=FPart::Floor;
    FRandomStream Cracks(712);
    const auto Cut=Plate.PunchPlate(Plate.Center,153.,Cracks);
    bool Ring=Cut.Num()>2&&Cut[0].Kind==FPart::Loose&&!Cut[0].Outline.IsEmpty();
    for(int i=1;i<Cut.Num()&&Ring;++i) {
        const auto& Rim=Cut[i];
        V Seam=Deck.Center;
        Ring=Rim.Kind==FPart::Floor&&Rim.Deck()&&!Rim.HasWindows()&&!Rim.Outline.IsEmpty()&&
            FMath::IsNearlyEqual(Rim.Center.Z,Deck.Center.Z,.001)&&FPart::SharedCut(Rim,Cut[0],0.,Seam)>0.;
    }
    Valid&=Ring;
    auto CheckRing=[&](bool Both) {
        if(!Ring) return;
        const int Before=Rig->Parts.Num();
        TArray<UPrimitiveComponent*> Members;
        for(int i=1;i<Cut.Num();++i) {
            auto* Slab=Rig->Add(Cut[i]);
            Rig->Parts.FindChecked(Slab).Kind=FPart::Hanging;
            Members.Add(Slab);
        }
        Rig->Failing.Add(0);
        Rig->FailureFront();
        int Held=0,Fell=0;
        for(auto* Slab:Members) {
            const auto State=Rig->Parts.FindChecked(Slab).Kind;
            Held+=State==FPart::Hanging&&!Slab->IsSimulatingPhysics();
            Fell+=State==FPart::FallingSpan&&Slab->IsSimulatingPhysics();
            Rig->Remove(Slab);
        }
        Rig->FailureFront();
        UE_LOG(LogTemp,Display,TEXT("Punched deck both %d remnants %d held %d fell %d"),
            int(Both),Members.Num(),Held,Fell);
        Valid&=(Both?Held:Fell)==Members.Num()&&Rig->Parts.Num()==Before&&Rig->Failing.IsEmpty();
    };
    CheckRing(true);
    Rig->Remove(Middle);
    Rig->Remove(Left);
    Rig->Remove(Right);
    const bool OtherWall=StaysUp(Deck);
    CheckRing(false);
    Valid&=Rig->Parts.Num()==3;
    const bool FarBay=StaysUp(MiddleBay);
    for(auto* Member:FarWall) Rig->Remove(Member);
    UE_LOG(LogTemp,Display,TEXT("Deck balance near %d both %d far %d"),
        int(OneWall),int(Balanced),int(OtherWall));
    Valid&=!OneWall&&Balanced&&!OtherWall;
    UE_LOG(LogTemp,Display,TEXT("Isolated bay bed %.2f cm near %d far %d"),Bed,int(NearBay),int(FarBay));
    Valid&=NearBay&&!FarBay&&Rig->Parts.IsEmpty();
    if(Ring) {
        // The surviving beds straddle both coordinates of the load, but
        // all three lie behind one diagonal, even at full wall thickness.
        double RingKg=0.;
        V RingMoment=V::ZeroVector;
        for(int i=1;i<Cut.Num();++i) {
            const double Kg=Cut[i].Kilograms();
            RingKg+=Kg;
            RingMoment+=Kg*Cut[i].MassCenter();
        }
        if(RingKg<=0.) return false;
        const V Load=RingMoment/RingKg;
        FBox Bounds(ForceInit);
        TArray<UPrimitiveComponent*,TInlineAllocator<3>> Seats;
        auto SeatAt=[&](double Side,double Y) {
            FPart Strip=Wall;
            Strip.Angle.Yaw=Side>0.?0.:180.;
            Strip.Center=Tower.Center+V(858.*Side,Y,410.+.5*Rise);
            Strip.Size.Y=200.;
            Strip.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
            Strip.Finish=TEXT("loft1"); // One 940 cm repeat over the service level.
            const double Height=Tower.Size.Z-410.;
            Strip.UV=FLinearColor(Strip.Size.Y/Wall.Size.Y,Rise/Height,
                .5+(Side*Y-.5*Strip.Size.Y)/Wall.Size.Y,1.-Rise/Height);
            auto* Member=Rig->Add(Strip);
            Rig->LoseBearing(Member,{});
            Seats.Add(Member);
            const V End(0.,.5*Strip.Size.Y,0.);
            Bounds+=Strip.Center-End;
            Bounds+=Strip.Center+End;
            return Strip.Center+End;
        };
        SeatAt(1.,-700.);
        const V East=SeatAt(1.,-500.);
        const V West=SeatAt(-1.,100.);
        const V Out=(Up^(East-West)).GetSafeNormal();
        const double Margin=(West-Load)|Out;
        UE_LOG(LogTemp,Display,TEXT("Offset deck kg %.1f centre %s margin %.3f cm box %d"),
            RingKg,*(Load-Deck.Center).ToCompactString(),Margin,int(Bounds.IsInsideOrOnXY(Load)));
        Valid&=Bounds.IsInsideOrOnXY(Load)&&Margin<-.5*Wall.Size.X*FMath::Abs(Out.X);
        CheckRing(false);
        for(auto* Member:Seats) Rig->Remove(Member);
        Valid&=Rig->Parts.IsEmpty()&&Rig->Failing.IsEmpty();
    }
    return Valid;
}
}

bool FCreature::ReadWounds(FArchive& Ar,uint32 Version)
{
    if(Version<0x4D42002d) {
        // The old record stored only a location and always cut the
        // entire width. Do not consume the next injury or facing field.
        TArray<V> Sites;
        Ar<<Sites;
        Wounds.Reset(Sites.Num());
        for(V At:Sites) Wounds.Add({At,1.f});
    } else Ar<<Wounds;
    ScarCount=-1;
    if(Ar.IsError()) return false;
    for(const FWound& Scar:Wounds)
        if(Scar.Site.ContainsNaN()||!FMath::IsFinite(Scar.Width)||Scar.Width<=0.f||Scar.Width>1.f) return false;
    return true;
}

bool FSite::ReadTrim(FArchive& Ar,uint32 Version,Batch* Concrete,Batch* Lenses)
{
    if(Version<0x4D42002a) return true;
    // Through 02e only cement ledges could occupy the slot list.
    int32 Count=0;
    Ar<<Count;
    if(Ar.IsError()||Count<0||Count>Instances.Num()) return false;
    for(int32 j=0;j<Count;++j) {
        int32 Slot=INDEX_NONE;
        Ar<<Slot;
        if(Ar.IsError()||(Version<0x4D420030&&DoorFitting(Slot))||
           (Version<0x4D420033&&WindowRails.Contains(Slot))||
           !RetireTrim(Concrete,Version>=0x4D42002f?Lenses:nullptr,Slot)) return false;
    }
    return true;
}

bool FPart::SerializeRegister(FArchive& Ar,uint32 Version)
{
    if(Version<0x4D42002e||Finish!=TEXT("register")) {
        if(Ar.IsLoading()) RegisterRoll=0.f;
        return true;
    }
    Ar<<RegisterRoll;
    return !Ar.IsError()&&FMath::IsFinite(RegisterRoll)&&FMath::Abs(RegisterRoll)<=RegisterStop;
}

bool FPart::SerializeScars(FArchive& Ar,bool Legacy)
{
    if(Ar.IsLoading()) Scars.Reset();
    if(Ar.IsLoading()&&Legacy) {
        // Versions 023 through 027 stored a single energy. There was
        // a position only if the energy was positive.
        FScar Old{};
        Ar<<Old.Joules;
        if(Ar.IsError()||!FMath::IsFinite(Old.Joules)||Old.Joules<0.) return false;
        if(Old.Joules==0.) return true;
        Ar<<Old.Local;
        if(Ar.IsError()||Old.Local.ContainsNaN()) return false;
        Scars.Add(Old);
        return true;
    }
    int32 Count=Scars.Num();
    Ar<<Count;
    // Reject impossible counts before allocating the damage records.
    if(Ar.IsError()||Count<0||(Ar.IsLoading()&&Count>(Ar.TotalSize()-Ar.Tell())/int64(4*sizeof(double)))) return false;
    if(Ar.IsLoading()) Scars.SetNum(Count);
    for(auto& Scar:Scars) {
        Ar<<Scar.Joules<<Scar.Local.X<<Scar.Local.Y<<Scar.Local.Z;
        if(Ar.IsError()||!FMath::IsFinite(Scar.Joules)||Scar.Joules<=0.||Scar.Local.ContainsNaN()) return false;
    }
    return true;
}

bool FStreet::SerializeStage(FArchive& Ar,uint32 Version)
{
    uint8 SavedStage=Stage>=Leaving?uint8(Hunting):uint8(Stage);
    uint8 Lesson=Ar.IsLoading()?0:PendingLesson;
    Ar<<SavedStage<<StageTime;
    // Older hunts may have ended with the dog. Never infer a new
    // animal from an empty street or from the player's current mass.
    if(Version>=0x4D420034) Ar<<Lesson;
    // Older saves resumed immediately. Keep that behavior when no
    // remaining time was recorded. The next survivor can move while
    // we wait, so NextHunt must still select the current destination.
    float RemainingDelay=Ar.IsLoading()?0.f:HuntDelay;
    if(Version>=0x4D420035) Ar<<RemainingDelay;
    // A rematch keeps the stake but clears pursuit. Older saves
    // resume with the normal distance and injury checks in RivalIntent.
    uint8 Pursuit=Ar.IsLoading()?0:uint8(Rival.Engaged&&!Won&&!Defeat&&Stage==Hunting);
    if(Version>=0x4D420036) Ar<<Pursuit;
    if(Ar.IsError()||SavedStage>Hunting||!FMath::IsFinite(StageTime)||
       Pursuit>1||(Pursuit&&SavedStage!=Hunting)||
       !FMath::IsFinite(RemainingDelay)||RemainingDelay<0.f||RemainingDelay>HuntRespite||
       Lesson>LessonCount||(Lesson&&SavedStage!=Hunting)) return false;
    if(Ar.IsLoading()) {
        Stage=static_cast<EStage>(SavedStage);
        Rival.Engaged=Pursuit!=0;
        HuntDelay=RemainingDelay;
        Destination=V::ZeroVector;
        PendingLesson=Lesson;
        LessonDelay=0.f;
    }
    return true;
}

bool FStreet::Save()
{
    if(ReadOnly) return false;
    LastSave=Time;
    TArray<uint8> Bytes;
    FMemoryWriter Ar(Bytes);
    uint32 Magic=CheckpointVersion;
    Ar<<Magic<<Hour<<Wet<<Rainfall<<Lost<<Player.Form<<Invasion<<Invasion.SpentLinings;
    for(FCreature* G:{&Player,&Rival}) {
        FBodyState State(G->Body);
        Ar<<State<<G->Mass<<G->Energy<<G->Wounds<<G->Severed<<G->TendonCuts<<G->Squeeze;
    }
    for(auto* M:Vehicles) {
        FBodyState State(M);
        auto& Shell=Coachwork.FindChecked(M);
        Ar<<State<<Shell.Crush<<Shell.Fuel<<Shell.Scorch;
        for(auto& Offset:Shell.Offsets) Ar<<Offset;
        Ar<<Shell.FoldLeft;
        for(auto& Offset:Shell.FoldTarget) Ar<<Offset;
    }
    int32 PeopleCount=Crowd.Num();
    Ar<<PeopleCount;
    for(auto& H:Crowd) {
        FTransform FrameOf=H.Model->GetComponentTransform();
        Ar<<H.Down<<H.Last<<H.Heading<<H.Cycle<<H.Alarm<<H.Plants[0]<<H.Plants[1]<<FrameOf<<H.AtImpact;
        Ar<<H.TearCenter<<H.Speed<<H.Danger<<H.Hiding<<H.Escaped<<H.Cuts;
        for(auto* M:H.Bones) {FBodyState State(M);Ar<<State;}
    }
    TArray<int32> Changed;
    for(int i=0;i<Sites.Num();i++) if(Sites[i].Open) Changed.Add(i);
    Ar<<Changed<<Stockrooms<<StockedStreets;
    for(int i:Changed) Ar<<Sites[i].RetiredTrim;
    TArray<int32> Roofs;
    for(int i:Changed) if(Sites[i].RoofResolved) Roofs.Add(i);
    Ar<<Roofs;
    // The street grid is static. Store only damaged anchors. Detached
    // metal already has normal body records with its own pose and spin.
    int32 Worn=0;
    for(const auto& Light:Crossings) if(Light.Damaged()) ++Worn;
    Ar<<Worn;
    for(auto& Light:Crossings) if(Light.Damaged()) {
        bool Broken=Light.Slots.IsEmpty();
        bool Cut=Light.Cut();
        Ar<<Light.Base<<Light.Wear<<Broken<<Cut;
    }
    int32 Count=Parts.Num();
    Ar<<Count;
    TMap<UPrimitiveComponent*,int32> WireIds;
    int32 RecordIndex=0;
    for(auto& [M,Part]:Parts) {
        if(Part.Finish==TEXT("rubber")) WireIds.Add(M,RecordIndex);
        ++RecordIndex;
        FRecord Entry{Part,FBodyState(M)};
        Entry.Header(Ar,Magic)<<Part.Facing<<Part.GlazedBays<<Part.TornEdges<<Part.BulkDensity;
        if(!Part.SerializeRegister(Ar,Magic)) return false;
        if(Part.Finish==TEXT("bark")||Part.Finish==TEXT("bough")) Ar<<Part.TreeForks;
        if(((Part.Kind==FPart::Loose&&Part.Masonry())||(Part.Kind==FPart::Wall&&Part.Glazing()))&&
           !Part.SerializeScars(Ar)) return false;
        if(Part.Kind==FPart::Meat) Ar<<Part.MimicLife;
        if(Part.Kind==FPart::Stain) Ar<<Part.Residue;
        if(Part.Finish==TEXT("display")) Ar<<Displays.FindChecked(M);
    }
    // Piece order is local to this save. An explicitly paired link
    // survives a folded wire, a missing section or a neighbouring span.
    int32 JointCount=WireJoints.Num();
    Ar<<JointCount;
    for(const auto& Joint:WireJoints) {
        int32 A=WireIds.FindChecked(Joint.Key),B=WireIds.FindChecked(Joint.Value.Next);
        Ar<<A<<B;
    }
    for(auto& Stream:Bursts) Stream.RefreshBed(*this);
    Ar<<Chips<<Bursts;
    if(Ar.IsError()) return false;
    for(auto& Stream:Bursts) Ar<<Stream.Dye;
    // Swallowing sets the target size. Foot pressure determines how
    // much of that size actually fits, independently of the fold.
    float FittedRadius=Player.Body->GetUnscaledSphereRadius();
    if(!SerializeStage(Ar,Magic)) return false;
    Ar<<FittedRadius<<Player.HatchFold<<Stripped;
    Ar<<Stake.PlayerKg<<Stake.RivalKg<<Stake.Graft;
    for(auto& D:Districts) Ar<<D.Last<<D.Casualties<<D.Unsafe;
    Ar<<Loan<<ScoutAge<<ScoutDelay;
    if(Loan>0) {
        FBodyState Body(Scout.Body);
        Ar<<Body<<Scout.Mass<<Scout.Energy<<Scout.Wounds<<Scout.Facing<<Scout.TendonCuts<<Scout.Squeeze;
    }
    uint32 CRC=FCrc::MemCrc32(Bytes.GetData(),Bytes.Num());
    Ar<<CRC;
    FString Path=SavePath(),Temp=Path+TEXT(".tmp");
    IFileManager::Get().MakeDirectory(*FPaths::GetPath(Path),true);
    if(!FFileHelper::SaveArrayToFile(Bytes,*Temp)||!IFileManager::Get().Move(*Path,*Temp,true)) {
        Announce(TEXT("SAVE FAILED")); UE_LOG(LogTemp,Error,TEXT("Street checkpoint write failed"));return false;
    }
    Dirty=false;
    UE_LOG(LogTemp,Display,TEXT("Saved %d pieces and %d structural sites"),Count,Changed.Num());
    return true;
}

bool FStreet::StartAtFlock() const
{
    if(Trial||ArrivalRun||(ControlRun&&!PlaySlot)) return true;
    if(ReadOnly||PlaySlot!=0||FParse::Param(FCommandLine::Get(),TEXT("StreetWrite"))||
        FParse::Param(FCommandLine::Get(),TEXT("StreetRead"))) return false;
    return NewGame||!FPaths::FileExists(SavePath());
}

void FStreet::Load()
{
    FString Path=SavePath();
    if(ReadOnly||NewGame||FParse::Param(FCommandLine::Get(),TEXT("StreetWrite"))||!FPaths::FileExists(Path)) {
        StockShops();
        if(StartAtFlock()) FirstLight();
        FPart Lump; Lump.Kind=FPart::Meat;Lump.Finish=TEXT("cut");Lump.Size=V(59,46,41);
        Lump.Food=18;Lump.Center=StartAtFlock()?V(3992,-168,32):V(498,125,32);Add(Lump);return;
    }
    TArray<uint8> Bytes;
    auto Reject=[&](){ReadOnly=true; UE_LOG(LogTemp,Error,TEXT("Bad checkpoint. Preserving file and disabling saves."));};
    if(!FFileHelper::LoadFileToArray(Bytes,*Path)||Bytes.Num()<32) {Reject();return;}
    uint32 CRC;
    FMemory::Memcpy(&CRC,Bytes.GetData()+Bytes.Num()-4,4);
    if(CRC!=FCrc::MemCrc32(Bytes.GetData(),Bytes.Num()-4)) {Reject(); return;}
    FMemoryReader Ar(Bytes);
    uint32 Magic=0;
    Ar<<Magic;
    if(Magic<0x4D420007||Magic>CheckpointVersion) {Reject();return;}
    Ar<<Hour<<Wet<<Rainfall<<Lost<<Player.Form<<Invasion;
    if(Magic>=0x4D420018) Ar<<Invasion.SpentLinings;
    if(Invasion.SpentLinings<0||Invasion.SpentLinings>2846||Invasion.Linings()<0||Player.Form>2) {Reject();return;}
    if(Ar.IsError()||Invasion.Population.Num()!=2847||!Invasion.Population.IsValidIndex(Invasion.Active)) {Reject();return;}
    for(FCreature* G:{&Player,&Rival}) {
        FBodyState State; Ar<<State<<G->Mass<<G->Energy;
        if(!G->ReadWounds(Ar,Magic)) {Reject();return;}
        Ar<<G->Severed;
        if(Magic>=0x4D420016) Ar<<G->TendonCuts<<G->Squeeze;
        if(G->TendonCuts>=64||!FMath::IsFinite(G->Squeeze)||G->Squeeze<0.f||G->Squeeze>1.f) {Reject();return;}
        if(G->Mass>0) G->FitCore(FleshContact,Mucus);
        State.Apply(G->Body);
        if(G->Mass<=0) {
            G->Body->SetSimulatePhysics(false);
            G->Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            G->Hide->SetVisibility(false);G->Legs->SetVisibility(false);
        }
    }
    Won=Rival.Mass<=0;Defeat=Player.Mass<=0;
    for(auto* M:Vehicles) {
        FBodyState State;
        Ar<<State;
        if(Magic>=0x4D420011) {
            auto& Shell=Coachwork.FindChecked(M);
            Ar<<Shell.Crush;
            if(Magic>=0x4D42001f) {
                Ar<<Shell.Fuel;
                if(Magic>=0x4D420020) {
                    Ar<<Shell.Scorch;
                    if(!(Shell.Scorch>=0.f&&Shell.Scorch<=1.f)) {Reject();return;}
                }
                if(Ar.IsError()||!(Shell.Fuel==-1.f||(Shell.Fuel>=0&&Shell.Fuel<=1))) {Reject();return;}
            }
            if(!FMath::IsFinite(Shell.Crush)||Shell.Crush<0||Shell.Crush>1) {Reject();return;}
            for(auto& Offset:Shell.Offsets) {
                Ar<<Offset;
                if(Offset.ContainsNaN()||Offset.Size()>Shell.Extent.Z) {Reject();return;}
            }
            if(Magic>=0x4D420022) {
                Ar<<Shell.FoldLeft;
                if(Ar.IsError()||!(Shell.FoldLeft>=0.&&Shell.FoldLeft<=.25)) {Reject();return;}
                if(Shell.FoldLeft>0.) {
                    Shell.FoldTarget.SetNum(FCoachwork::Count);
                    for(auto& Offset:Shell.FoldTarget) {
                        Ar<<Offset;
                        if(Ar.IsError()||Offset.ContainsNaN()||Offset.Size()>Shell.Extent.Z) {Reject();return;}
                    }
                }
            }
            if(Shell.Crush>0) FitVehicle(M,0.);
        }
        State.Apply(M);
    }
    int32 PeopleCount=14;
    if(Magic>=0x4D42000a) Ar<<PeopleCount;
    if(PeopleCount<0||PeopleCount>Crowd.Num()) {Reject();return;}
    for(int i=0;i<PeopleCount;i++) {
        auto& H=Crowd[i];
        bool Down=false; Ar<<Down;
        if(Magic>=0x4D42000a) {
            FTransform FrameOf;
            Ar<<H.Last<<H.Heading<<H.Cycle<<H.Alarm<<H.Plants[0]<<H.Plants[1]<<FrameOf<<H.AtImpact;
            if(Magic>=0x4D42000d) Ar<<H.TearCenter;
            if(Magic>=0x4D420010) Ar<<H.Speed<<H.Danger<<H.Hiding<<H.Escaped;
            else H.Danger=Player.Pos();
            if(Magic>=0x4D420019) {
                Ar<<H.Cuts;
                if(H.Cuts.Num()>6||H.LostKg()>18.001f) {Reject();return;}
                for(const auto& W:H.Cuts) if(W.Center.ContainsNaN()||W.Kg<=0||!FMath::IsFinite(W.Kg)) {Reject();return;}
            } else if(Down) H.Cuts.Add({H.TearCenter,18.f});
            if(Ar.IsError()||(!H.AtImpact.IsEmpty()&&H.AtImpact.Num()!=10)) {Reject();return;}
            H.Model->SetWorldTransform(FrameOf);
            H.Body->SetWorldLocation(H.Last);
        }
        if(H.Escaped) {
            Evacuate(H);
        } else if(Down&&!H.AtImpact.IsEmpty()) {
            H.Bind=H.AtImpact;
            Ragdoll(H,V::ZeroVector);
            for(auto* M:H.Bones) {FBodyState State;Ar<<State;State.Apply(M);}
        } else if(Down) {
            H.Down=true;H.Model->SetVisibility(false);H.Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        }
    }
    TArray<int32> Changed;
    Ar<<Changed;
    if(Magic>=0x4D420012) {
        Ar<<Stockrooms;
        for(int i:Stockrooms) if(!Shops.Contains(i)||!Changed.Contains(i)) {Reject();return;}
    }
    if(Magic>=0x4D420015) Ar<<StockedStreets;
    else StockedStreets=0x7fff;
    if(Ar.IsError()||StockedStreets>0x7fff) {Reject();return;}
    for(int i:Changed) {
        if(!Sites.IsValidIndex(i)) {Reject();return;}
        Sites[i].Resolve();
        if(!Sites[i].ReadTrim(Ar,Magic,CementTrim,StockLenses)) {Reject();return;}
    }
    if(Magic>=0x4D42001a) {
        TArray<int32> Roofs;
        Ar<<Roofs;
        for(int i:Roofs) {
            if(!Changed.Contains(i)) {Reject();return;}
            Sites[i].UnbatchRoof();
            Sites[i].Roof.Reset();
        }
    }
    if(Magic>=0x4D42001d) {
        int32 Worn=0;Ar<<Worn;
        if(Ar.IsError()||Worn<0||Worn>Crossings.Num()) {Reject();return;}
        TSet<V> Restored;
        for(int i=0;i<Worn;++i) {
            V Base;
            float Wear=0.f;
            bool Broken=false;
            bool Cut=false;
            Ar<<Base<<Wear<<Broken;
            if(Magic>=0x4D420024) Ar<<Cut;
            if(Ar.IsError()||Base.ContainsNaN()||!FMath::IsFinite(Wear)||Wear<0.f||(!Cut&&Wear==0.f)) {Reject();return;}
            auto* Light=Crossings.FindByPredicate([&](const FCrossing& Post){return Post.Base==Base;});
            if(!Light||Restored.Contains(Base)||(Cut&&Light->Lamp)) {Reject();return;}
            Restored.Add(Base);
            Light->Wear=Wear;
            if(Broken||Cut) DisconnectSignal(*Light,Broken,Cut,V::ZeroVector,true);
        }
    }
    int32 Count=0; Ar<<Count;
    if(Count<0||Count>1000000) {Reject();return;}
    // Do not assume iteration order puts rubble before its stain.
    // Rebuild deposits once all receiving bodies and roofs exist.
    TArray<FPart> Deposits;
    TMap<int32,UPrimitiveComponent*> WirePieces;
    const bool CheckMotion=FParse::Param(FCommandLine::Get(),TEXT("StreetRead"));
    int32 MovingRecords=0,SpinningRecords=0,LostRecords=0;
    for(int i=0;i<Count;i++) {
        FRecord Entry;Entry.Header(Ar,Magic);
        if(Magic>=0x4D42001b) Ar<<Entry.Part.Facing<<Entry.Part.GlazedBays;
        if(Magic>=0x4D42001c) {
            Ar<<Entry.Part.TornEdges;
            for(int32 Edge:Entry.Part.TornEdges)
                if(!Entry.Part.Outline.IsValidIndex(Edge)) {Reject();return;}
        }
        if(Ar.IsError()) {Reject();return;}
        FPart& P=Entry.Part;
        if(Magic>=0x4D420021) {
            Ar<<P.BulkDensity;
            if(Ar.IsError()||!FMath::IsFinite(P.BulkDensity)||P.BulkDensity<0.) {Reject();return;}
        }
        if(!P.SerializeRegister(Ar,Magic)) {Reject();return;}
        if(Magic>=0x4D420026&&(P.Finish==TEXT("bark")||P.Finish==TEXT("bough"))) {
            Ar<<P.TreeForks;
            if(Ar.IsError()||(P.Finish==TEXT("bough")&&
                (P.Kind!=FPart::Loose||FMath::CountBits64(P.TreeForks)!=1))) {Reject();return;}
        }
        if(((Magic>=0x4D420023&&P.Kind==FPart::Loose&&P.Masonry())||
            (Magic>=0x4D42002b&&P.Kind==FPart::Wall&&
             (Magic>=0x4D42002c?P.Glazing():P.Finish==TEXT("sash"))))&&
           !P.SerializeScars(Ar,Magic<0x4D420028)) {Reject();return;}
        if(Magic>=0x4D42001e&&P.Kind==FPart::Stain) {
            Ar<<P.Residue;
            if(Ar.IsError()||!(P.Residue>0.f&&P.Residue<=1.f)) {Reject();return;}
        }
        if(Magic>=0x4D420017&&P.Kind==FPart::Meat) {
            Ar<<P.MimicLife;
            if(Ar.IsError()||!FMath::IsFinite(P.MimicLife)||P.MimicLife<0||P.MimicLife>6) {Reject();return;}
        }
        if(P.ShopSign()&&(!Sites.IsValidIndex(P.Site)||(P.Kind!=FPart::Prop&&P.Kind!=FPart::Loose)||
            !(P.UV.B==0.f||P.UV.B==1.f)||!Sites[P.Site].Signs.IsValidIndex(int(P.UV.B)))) {Reject();return;}
        if(P.Kind==FPart::Stain) {Deposits.Add(MoveTemp(P));continue;}
        if(P.Site<=-1000) {
            const int64 Tile=-1000LL-P.Site;
            if(Tile>=Asphalt->GetInstanceCount()) {Reject();return;}
            ExposeSubgrade(int32(Tile));
        }
        UPrimitiveComponent* Created=nullptr;
        if(Magic>=0x4D420014&&P.Finish==TEXT("display")) {
            FDisplay Stock;
            Ar<<Stock;
            if(Ar.IsError()||Stock.Items.Num()>256||!FMath::IsFinite(Stock.Mass)||Stock.Mass<=0||Stock.Mass>175)
                {Reject();return;}
            for(const auto& Item:Stock.Items) if(Item.Center.ContainsNaN()||Item.Size.ContainsNaN()||
                Item.Shape<0||Item.Shape>2) {Reject();return;}
            Created=Entry.Spawn(*this,&Stock);
        } else {
            Created=Entry.Spawn(*this);
            if(Created&&P.Kind==FPart::Loose&&P.Finish==TEXT("rubber")&&
               P.BulkDensity>0.&&P.Size.Z>0.&&P.Size.X==P.Size.Y) WirePieces.Add(i,Created);
        }
        if(CheckMotion&&(P.Kind==FPart::Loose||P.Kind==FPart::Meat||P.Kind==FPart::FallingSpan)) {
            const auto& State=Entry.Body;
            MovingRecords+=!State.Velocity.IsNearlyZero(.01);
            SpinningRecords+=!State.Spin.IsNearlyZero(.001);
            if(!Created||!Created->IsSimulatingPhysics()||
               !Created->GetPhysicsLinearVelocity().Equals(State.Velocity,.01)||
               !Created->GetPhysicsAngularVelocityInRadians().Equals(State.Spin,.001)) {
                if(++LostRecords<=5)
                    UE_LOG(LogTemp,Error,TEXT("Lost motion on piece %d %s, expected %s spin %s"),i,*P.Finish,
                        *State.Velocity.ToCompactString(),*State.Spin.ToCompactString());
            }
        }
        if(P.Kind==FPart::Hanging) Failing.Add(P.Site);
    }
    if(CheckMotion) {
        ChecksOK&=LostRecords==0;
        if(!CheckBearingResume(*this)) {
            ChecksOK=false;
            UE_LOG(LogTemp,Error,TEXT("A checkpoint changed the release of the next storey"));
        }
        UE_LOG(LogTemp,Display,TEXT("Restored motion moving %d spinning %d failed %d"),
            MovingRecords,SpinningRecords,LostRecords);
    }
    if(Magic>=0x4D420027) {
        int32 JointCount=0;
        Ar<<JointCount;
        if(Ar.IsError()||JointCount<0||JointCount>WirePieces.Num()) {Reject();return;}
        TMap<int32,int32> Connections;
        TSet<int32> Incoming;
        for(int i=0;i<JointCount;++i) {
            int32 A=0,B=0;
            Ar<<A<<B;
            if(Ar.IsError()||!WirePieces.Contains(A)||!WirePieces.Contains(B)||
               Connections.Contains(A)||Incoming.Contains(B)) {Reject();return;}
            Connections.Add(A,B);
            Incoming.Add(B);
        }
        // A released row is an open chain of at most four bodies.
        // Reject branches, cycles and bad identities before linking.
        for(const auto& Pair:Connections) {
            int32 At=Pair.Key;
            int Length=1;
            while(const int32* Next=Connections.Find(At)) {
                if(++Length>4) {Reject();return;}
                At=*Next;
            }
        }
        for(const auto& Pair:Connections)
            JoinWire(WirePieces.FindChecked(Pair.Key),WirePieces.FindChecked(Pair.Value));
    }
    if(Magic>=0x4D420008) {
        Ar<<Chips;
        if(Ar.IsError()) {Reject();return;}
        for(int i=0;i<Chips.Num();i++) {
            if(Chips[i].Kind>=FChip::Kinds||Chips[i].Kind==1||Chips[i].Size<=0) {Reject();return;}
            RegisterChip(i);
        }
    }
    if(Magic>=0x4D420009) {
        FFlood::ReadPools(Ar,Magic,Bursts);
        if(Ar.IsError()) {Reject();return;}
        const int Counted=Magic<0x4D42000e?65*65:FFlood::Cells;
        for(auto& Wave:Bursts) {
            if(Wave.H.Num()!=Counted||Wave.Bed.Num()!=Counted||Wave.Qx.Num()!=Counted||Wave.Qy.Num()!=Counted) {Reject();return;}
            if(Magic<0x4D42000e) Wave.Extend(*this);
            if(Magic>=0x4D42001e) {
                Ar<<Wave.Dye;
                if(Ar.IsError()||(!Wave.Dye.IsEmpty()&&Wave.Dye.Num()!=FFlood::Cells)||
                    Wave.Dye.ContainsByPredicate([](float C){return !(C>=0&&C<=1);})) {Reject();return;}
            }
        }
    }
    if(Magic<0x4D42000c) {
        // Old checkpoints record edge flux, new simulations use cell momentum.
        for(auto& Wave:Bursts) for(int i=FFlood::Cells-1;i>=0;i--) {
            Wave.Qx[i]=i%FFlood::N?(Wave.Qx[i]+Wave.Qx[i-1])*.5f:0;
            Wave.Qy[i]=i>=FFlood::N?(Wave.Qy[i]+Wave.Qy[i-FFlood::N])*.5f:0;
        }
    }
    if(Magic>=0x4D42000a) {
        if(!SerializeStage(Ar,Magic)) {Reject();return;}
        if((Stage==Landing||Stage==Feeding)&&Player.Mass>0) {
            Player.FoldAtBirth();
            if(Magic<0x4D420031) Player.FitCore(FleshContact,Mucus);
        }
        if(Magic>=0x4D420031) {
            float FittedRadius=0.f,ReleaseFold=0.f;
            Ar<<FittedRadius<<ReleaseFold;
            if(Ar.IsError()||!FMath::IsFinite(FittedRadius)||FittedRadius<=0.f||
                !FMath::IsFinite(ReleaseFold)||ReleaseFold<0.f||ReleaseFold>1.f) {Reject();return;}
            if(Player.Mass>0) {
                // Restore clearance even if the last bite finished the
                // lesson. SqueezeThrough will pay for any remaining rise.
                Player.HatchFold=Player.Curl=ReleaseFold;
                Player.Body->SetSphereRadius(FittedRadius);
            }
        }
    }
    if(Magic>=0x4D42000b) {
        TArray<FVector4> PaintLoss;
        Ar<<PaintLoss;
        if(Ar.IsError()) {Reject();return;}
        for(auto Loss:PaintLoss) StripSurface(V(Loss.X,Loss.Y,Loss.Z),Loss.W);
    }
    if(Magic>=0x4D42000f) {
        Ar<<Stake.PlayerKg<<Stake.RivalKg<<Stake.Graft;
        if(Ar.IsError()||Stake.Graft<0||Stake.Graft>12) {Reject();return;}
    }
    if(Magic>=0x4D420010) for(auto& D:Districts) {
        Ar<<D.Last<<D.Casualties<<D.Unsafe;
        if(Ar.IsError()||D.Last.ContainsNaN()||D.Casualties<0||D.Casualties>255) {Reject();return;}
    }
    if(Magic>=0x4D420013) {
        float Borrowed=0,Age=0;
        Ar<<Borrowed<<Age<<ScoutDelay;
        if(Ar.IsError()||!FMath::IsFinite(Borrowed)||Borrowed<0||Borrowed>42||
           !FMath::IsFinite(Age)||Age<0||!FMath::IsFinite(ScoutDelay)) {Reject();return;}
        if(Borrowed>0) {
            FBodyState Body;
            float Mass=0;
            Ar<<Body<<Mass<<Scout.Energy;
            if(!Scout.ReadWounds(Ar,Magic)) {Reject();return;}
            Ar<<Scout.Facing;
            if(Magic>=0x4D420016) Ar<<Scout.TendonCuts<<Scout.Squeeze;
            if(Scout.TendonCuts>=64||!FMath::IsFinite(Scout.Squeeze)||Scout.Squeeze<0.f||Scout.Squeeze>1.f) {Reject();return;}
            if(Ar.IsError()||Body.P.ContainsNaN()||Body.Velocity.ContainsNaN()||Body.Spin.ContainsNaN()||
               Body.R.ContainsNaN()||Scout.Facing.ContainsNaN()||!FMath::IsFinite(Mass)||Mass<8||Mass>10000)
                {Reject();return;}
            const V Heading=Scout.Facing;
            LaunchScout(Body.P,Mass);
            Loan=Borrowed;
            ScoutAge=Age;
            Scout.Facing=Heading;
            Body.Apply(Scout.Body);
        }
    }
    TSet<int> Standing;
    for(auto& [M,P]:Parts) if(P.Kind==FPart::Column) Standing.Add(P.Site);
    for(int i:Changed) if(!Standing.Contains(i)) {PowerOff(i); DropSignals(Sites[i].Center,true);}
    TSet<int> Attached;
    for(auto& [M,P]:Parts) if(Sites.IsValidIndex(P.Site)&&
        (P.Kind==FPart::Floor||P.Kind==FPart::Hanging)&&Sites[P.Site].IsRoof(P)) Attached.Add(P.Site);
    for(int i:Changed) {
        if(!Standing.Contains(i)) Sites[i].ClearTrim(false);
        else if(Shops.Contains(i)) {
            if(Magic<0x4D420015) Awnings(i);
            if(Magic<0x4D420025) Soffits(i);
            else SoffitLights(i);
            if(Magic<0x4D420029) Signs(i);
        }
        if(!Attached.Contains(i)) {
            if(!Sites[i].RoofResolved) Sites[i].UnbatchRoof();
            Sites[i].ClearTrim(true);
        }
    }
    for(const auto& Deposit:Deposits) Add(Deposit);
    // The camera is placed at the restored core. Its first follow
    // step and the limb solve must start there too, at the existing
    // velocity. The initial skin uses the final fitted radius.
    for(FCreature* G:{&Player,&Rival,&Scout}) if(G->Body&&G->Mass>0.f) {
        G->Previous=G->Pos();
        G->LastSpeed=G->Body->GetPhysicsLinearVelocity();
        G->Feet.Init(G->Previous,10);
        G->Hide->SetWorldLocation(G->Previous);
        G->Hide->SetWorldScale3D(V(G->Radius()));
    }
    if((Stage==Landing||Stage==Feeding)&&Player.Mass>0) PlaceOpeningWitness();
    UE_LOG(LogTemp,Display,TEXT("Restored %d pieces and %d structural sites"),Count,Changed.Num());
}
