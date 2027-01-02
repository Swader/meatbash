#include "Simulation.h"
#include "Residue.h"
#include "Fauna.h"
#include "Serialization/MemoryWriter.h"
#include "Serialization/MemoryReader.h"
#include "Misc/Crc.h"
#include "Misc/ScopeExit.h"

FString FStreet::SavePath() const
{
    if(FParse::Param(FCommandLine::Get(),TEXT("StreetWrite"))||FParse::Param(FCommandLine::Get(),TEXT("StreetRead")))
        return FPaths::ProjectSavedDir()/TEXT("Tests/BellStreet.bin");
    if(RemainsRun) return FPaths::ProjectSavedDir()/TEXT("Tests/Remains.bin");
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
constexpr uint32 CheckpointVersion=0x4D42003A;
constexpr uint32 HideCoatV1=0x48494401;
// Bodies a creature fed on: index, flesh eaten, where it started, blood age.
constexpr uint32 RemainsV1=0x52454D01;
// Written by FStreet::SaveCrowd in Crowd.cpp with the same value.
constexpr uint32 CrowdV1=0x43524401;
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
    TOptional<FStreet::FBrickJoint> Joint{};
    bool Sleeping=false;
    friend FArchive& operator<<(FArchive& Ar,FRecord& Item) {
        auto& P=Item.Part;
        constexpr uint8 JoinedBrick=0xfe;
        // Bit 7 is available on simple debris. JoinedBrick has its own
        // type and independent bearing policy. Old records have no flag.
        constexpr uint8 Asleep=0x80;
        uint8 Type=Item.Joint?JoinedBrick:uint8(P.Kind)|(Item.Sleeping?Asleep:0);
        Ar<<Item.Body<<Type<<P.Site<<P.Size<<P.UV<<P.Wear<<P.Food<<P.Finish<<P.Outline<<P.Leg;
        if(P.Finish==TEXT("graft")) Ar<<P.Carrier;
        if(Type==JoinedBrick) {
            if(Ar.IsLoading()) Item.Joint.Emplace();
            P.Kind=FPart::Loose;
        } else {
            Item.Sleeping=Type==(Asleep|FPart::Loose)||Type==(Asleep|FPart::FallingSpan);
            P.Kind=static_cast<FPart::EKind>(Item.Sleeping?Type&~Asleep:Type);
        }
        return Ar;
    }
    FArchive& Header(FArchive& Ar,uint32 Version) {
        Ar<<*this;
        if(Joint&&Version<0x4D420038u) {Ar.SetError();return Ar;}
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
    bool MasonryFields(FArchive& Ar,uint32 Magic) {
        FPart& P=Part;
        if(Magic>=0x4D42001b) Ar<<P.Facing<<P.GlazedBays;
        if(Magic>=0x4D42001c) {
            Ar<<P.TornEdges;
            for(int32 Edge:P.TornEdges)
                if(!P.Outline.IsValidIndex(Edge)) return false;
        }
        if(Ar.IsError()) return false;
        if(Magic>=0x4D420021) {
            Ar<<P.BulkDensity;
            if(Ar.IsError()||!FMath::IsFinite(P.BulkDensity)||P.BulkDensity<0.) return false;
        }
        if(!P.SerializeRegister(Ar,Magic)) return false;
        if(Magic>=0x4D420026&&(P.Finish==TEXT("bark")||P.Finish==TEXT("bough"))) {
            Ar<<P.TreeForks;
            if(Ar.IsError()||(P.Finish==TEXT("bough")&&
                (P.Kind!=FPart::Loose||FMath::CountBits64(P.TreeForks)!=1))) return false;
        }
        if(((Magic>=0x4D420023&&P.Kind==FPart::Loose&&P.Masonry())||
            (Magic>=0x4D42002b&&P.Kind==FPart::Wall&&
             (Magic>=0x4D42002c?P.Glazing():P.Finish==TEXT("sash"))))&&
           !P.SerializeScars(Ar,Magic<0x4D420028)) return false;
        if(!Joint) return !Ar.IsError();
        auto& Bed=Joint.GetValue();
        if(Magic<0x4D420038u||P.Kind!=FPart::Loose||P.Finish!=TEXT("brick")||
            Body.P.ContainsNaN()||Body.R.ContainsNaN()||Body.Velocity.ContainsNaN()||Body.Spin.ContainsNaN()) return false;
        // A 038 pair has one implicit link to member zero. Every offset
        // is in that same frame. Rebind the cooked shape IDs on spawn.
        const bool Tree=Magic>=0x4D420039u;
        if(!Ar.IsLoading()&&(Bed.Links.IsEmpty()||Bed.Links.Num()>254||(!Tree&&Bed.Links.Num()!=1))) return false;
        uint8 Count=Ar.IsLoading()?1:uint8(Bed.Links.Num());
        Ar<<Bed.Seat;
        if(Tree) Ar<<Count;
        if(Ar.IsError()||!Count||Count>254||Bed.Seat.ContainsNaN()||!Bed.Seat.GetRotation().IsNormalized()||
           !Bed.Seat.GetScale3D().Equals(V::OneVector)) return false;
        if(Ar.IsLoading()) Bed.Links.SetNum(Count);
        for(int i=0;i<Count;++i) {
            auto& Link=Bed.Links[i];
            // 038 and 039 each carry exactly one earlier bearing.
            // A 03A return path can have several, and a member can
            // also connect to the pivot exclusively via later cells.
            if(Magic>=0x4D42003A) {
                if(!Ar.IsLoading()&&Link.Beds.Num()>i+1) return false;
                uint8 Size=uint8(Link.Beds.Num());
                Ar<<Size;
                if(Ar.IsError()||Size>i+1) return false;
                if(Ar.IsLoading()) Link.Beds.SetNum(Size);
                for(auto& Edge:Link.Beds) Ar<<Edge.Parent<<Edge.Wear;
            } else {
                if(Ar.IsLoading()) Link.Beds.Add({0,0.f});
                if(Link.Beds.Num()!=1) return false;
                auto& Edge=Link.Beds[0];
                if(Tree) Ar<<Edge.Parent;
                if(Ar.IsError()||Edge.Parent<0||Edge.Parent>i) return false;
            }
            auto& Other=Link.Other;
            if(Ar.IsLoading()) {
                Other.Kind=FPart::Loose;
                Other.Finish=P.Finish;
                // The whole course shares one facade. Each cell has
                // its own crop, so no additional name is stored.
                Other.Facing=P.Facing;
                Other.Site=P.Site;
                Other.Size.X=P.Size.X;
                Other.BulkDensity=P.BulkDensity;
            }
            Ar<<Link.Offset;
            if(Magic<0x4D42003A) Ar<<Link.Beds[0].Wear;
            Ar<<Other.Size.Y<<Other.Size.Z<<Other.UV<<Other.Wear;
            if(Ar.IsError()||Link.Offset.ContainsNaN()) return false;
            Ar<<Other.Outline<<Other.TornEdges;
            if(Ar.IsError()||!Other.SerializeScars(Ar)) return false;
        }
        if(Ar.IsLoading()) Bed.Place(P);
        return Bed.Fits(P);
    }
    UPrimitiveComponent* Spawn(FStreet& Street,const FStreet::FDisplay* Stock=nullptr) {
        // Build collision and trim at the actual pose, then restore the
        // bearing used by FailureFront, as when a sash breaks in flight.
        const V Seat=Part.Center;
        const Rot Rest=Part.Angle;
        Part.Center=Body.P;
        Part.Angle=Body.R;
        if(Joint) {
            Joint->Place(Part);
            return Street.Add(Part,Body.Velocity,Body.Spin,nullptr,nullptr,nullptr,&Joint.GetValue());
        }
        auto* Created=Street.Add(Part,Body.Velocity,Body.Spin,Stock);
        if(Created&&Sleeping) Created->PutRigidBodyToSleep();
        if(Created&&Part.Kind==FPart::FallingSpan) {
            FPart& Piece=Street.Parts.FindChecked(Created);
            Piece.Center=Seat;
            Piece.Angle=Rest;
        }
        return Created;
    }
};

// The same two clipped solids are separate records in a 037 checkpoint.
// Their opposing vertical speeds and distinct rest and live poses make
// stale transforms, swapped bodies and an invented bond observable.
FRecord BrickRecord(bool Upper)
{
    FRecord R;
    FPart& P=R.Part;
    P.Kind=Upper?FPart::FallingSpan:FPart::Loose;
    P.Finish=TEXT("brick");
    P.Angle=Rot(0.,31.,0.);
    P.Center=V(271.,493.,33100.)+P.Angle.RotateVector(Upper?V(0.,-72.,96.):V(0.,0.,-40.));
    P.Wear=Upper?.375f:.125f;
    if(Upper) {
        P.Size=V(24.,80.,192.);
        P.Outline={{0.,0.},{1.,0.},{1.,1.},{.25,1.},{0.,.75}};
        P.UV=FLinearColor(.25f,.75f,.5f,.125f);
    } else {
        P.Size=V(24.,224.,80.);
        P.Outline={{0.,0.},{.75,0.},{1.,.25},{1.,1.},{0.,1.}};
        P.UV=FLinearColor(.75f,.25f,.125f,.5f);
        P.MarkCourse(V(12.,-72.,0.),260.);
        P.MarkCourse(V(12.,72.,0.),137.);
    }
    R.Body.P=V(-6110.,8100.,Upper?31900.:31200.);
    R.Body.R=Rot(14.,42.,-9.);
    R.Body.Velocity=V(67.,-41.,Upper?-123.:87.);
    R.Body.Spin=V(.25,-.375,.5);
    return R;
}

bool CheckBrick037(FStreet& Source)
{
    constexpr uint32 Version=0x4D420037u;
    FRecord Low=BrickRecord(false),High=BrickRecord(true);
    TArray<uint8> Bytes;
    FMemoryWriter Out(Bytes);
    int64 CountAt=-1,KnownAt=-1;
    // Freeze the old wire order independently of the current writer.
    for(FRecord* Entry:{&Low,&High}) {
        auto& B=Entry->Body;
        auto& P=Entry->Part;
        uint8 Type=P.Kind;
        Out<<B.P<<B.R<<B.Velocity<<B.Spin<<Type<<P.Site<<P.Size<<P.UV<<P.Wear<<P.Food<<P.Finish<<P.Outline<<P.Leg;
        if(Entry==&High) {
            uint8 Known=1;
            KnownAt=Out.Tell();
            Out<<Known<<P.Center<<P.Angle;
        }
        Out<<P.Facing<<P.GlazedBays<<P.TornEdges<<P.BulkDensity;
        if(Entry==&Low) {
            int32 Count=P.Scars.Num();
            CountAt=Out.Tell();
            Out<<Count;
            for(auto& S:P.Scars) Out<<S.Joules<<S.Local.X<<S.Local.Y<<S.Local.Z;
        }
    }
    uint32 Marker=0xa537cd62u;
    Out<<Marker;
    if(Out.IsError()||CountAt<0||KnownAt<0) return false;
    auto Decode=[&](const TArray<uint8>& Data,FRecord& A,FRecord& B) {
        FMemoryReader In(Data);
        for(FRecord* Entry:{&A,&B}) {
            Entry->Header(In,Version);
            if(In.IsError()||!Entry->MasonryFields(In,Version)||In.IsError()||Entry->Joint.IsSet()) return false;
        }
        uint32 Tail=0;
        In<<Tail;
        return !In.IsError()&&In.AtEnd()&&Tail==Marker;
    };
    auto Rejects=[&](int64 At,auto Value) {
        auto Broken=Bytes;
        FMemoryWriter Edit(Broken);
        Edit.Seek(At);
        Edit<<Value;
        FRecord A,B;
        return !Edit.IsError()&&!Decode(Broken,A,B);
    };
    if(!Rejects(CountAt,int32(-1))||!Rejects(CountAt+sizeof(int32),0.)||!Rejects(KnownAt,uint8(2))) return false;
    FRecord Rising,Falling;
    if(!Decode(Bytes,Rising,Falling)||!Falling.Part.BearingKnown||
       !Rising.Part.Center.Equals(Low.Body.P)||!Rising.Part.Angle.Equals(Low.Body.R)||
       !Falling.Part.Center.Equals(High.Part.Center)||!Falling.Part.Angle.Equals(High.Part.Angle)||
       Rising.Part.Scars.Num()!=2||!Falling.Part.Scars.IsEmpty()) return false;
    auto Rig=MakeUnique<FStreet>(Source.Pawn);
    Rig->Materials=Source.Materials;
    Rig->RubbleContact=Source.RubbleContact;
    Rig->Tune=Source.Tune;
    Rig->Player.Body=Source.Player.Body;
    auto Resume=[&](FRecord& Read,const FRecord& Before) {
        auto* M=Read.Spawn(*Rig);
        if(!M) return false;
        const auto* P=Rig->Parts.Find(M);
        const auto& B=Before.Body;
        bool Good=P&&P->Kind==Before.Part.Kind&&P->Outline==Before.Part.Outline&&P->UV==Before.Part.UV&&
            P->Wear==Before.Part.Wear&&M->IsSimulatingPhysics()&&FMath::Abs(M->GetMass()-Before.Part.Kilograms())<.01&&
            M->GetComponentLocation().Equals(B.P,.01)&&M->GetComponentRotation().Equals(B.R,.01)&&
            M->GetPhysicsLinearVelocity().Equals(B.Velocity,.01)&&M->GetPhysicsAngularVelocityInRadians().Equals(B.Spin,.001);
        if(Good&&P->Kind==FPart::Loose)
            Good=P->DamagedWork(B.P+B.R.RotateVector(V(12.,-72.,0.)))==260.&&
                P->DamagedWork(B.P+B.R.RotateVector(V(12.,72.,0.)))==137.;
        if(Good&&P->Kind==FPart::FallingSpan)
            Good=P->Center.Equals(Before.Part.Center)&&P->Angle.Equals(Before.Part.Angle);
        Rig->Remove(M);
        return Good;
    };
    if(!Resume(Rising,Low)||!Resume(Falling,High)||!Rig->Parts.IsEmpty()) return false;
    // The sleeping flag must preserve a solid, movable receiver.
    // Use the same slab as the legacy check and apply a real impulse.
    FRecord Bed=Rising;
    Bed.Sleeping=true;
    Bed.Body.Velocity=Bed.Body.Spin=V::ZeroVector;
    TArray<uint8> RestBytes;
    FMemoryWriter SaveBed(RestBytes);
    Bed.Header(SaveBed,CheckpointVersion);
    if(!Bed.MasonryFields(SaveBed,CheckpointVersion)||SaveBed.IsError()) return false;
    FMemoryReader OpenBed(RestBytes);
    FRecord LoadedBed;
    LoadedBed.Header(OpenBed,CheckpointVersion);
    if(!LoadedBed.MasonryFields(OpenBed,CheckpointVersion)||OpenBed.IsError()||
       !OpenBed.AtEnd()||!LoadedBed.Sleeping||LoadedBed.Part.Kind!=FPart::Loose) return false;
    auto* Slab=LoadedBed.Spawn(*Rig);
    if(!Slab) return false;
    const bool Still=!Slab->IsAnyRigidBodyAwake()&&Slab->IsPhysicsCollisionEnabled()&&
        Slab->GetComponentLocation().Equals(Bed.Body.P,.01);
    Slab->AddImpulse(Up*(Slab->GetMass()*120.));
    const bool Woke=Slab->IsAnyRigidBodyAwake();
    Rig->Remove(Slab);
    return Still&&Woke&&Rig->Parts.IsEmpty();
}


bool SameStoredBrick(const FPart& Piece,const FPart& Reference)
{
    if(Piece.Kind!=Reference.Kind||Piece.Site!=Reference.Site||Piece.Finish!=Reference.Finish||
       Piece.Wear!=Reference.Wear||Piece.Size!=Reference.Size||Piece.Outline!=Reference.Outline||
       Piece.UV!=Reference.UV||Piece.Scars.Num()!=Reference.Scars.Num()||
       Piece.TornEdges!=Reference.TornEdges||Piece.BulkDensity!=Reference.BulkDensity) return false;
    for(int32 i=0;i<Piece.Scars.Num();++i)
        if(Piece.Scars[i].Joules!=Reference.Scars[i].Joules||
           Piece.Scars[i].Local!=Reference.Scars[i].Local) return false;
    return true;
}

// A 038 joint sits between ordinary records. Verify the archive and
// the moving body's two material faces, including the open quadrant.
bool CheckBrick038(FStreet& Source)
{
    constexpr uint32 Version=0x4D420038u;
    FRecord Low=BrickRecord(false),Pair=Low,High=BrickRecord(true);
    auto& PairBed=Pair.Joint.Emplace();
    PairBed.Seat=FTransform(Low.Part.Angle,Low.Part.Center);
    auto& Joint=PairBed.Links.AddDefaulted_GetRef();
    Joint.Offset=FVector2D(-72.,136.);
    Joint.Beds.Add({0,.5625f});
    Joint.Other=High.Part;
    Joint.Other.Kind=FPart::Loose;
    Joint.Other.MarkCourse(V(-12.,0.,0.),81.);
    V Seam=Low.Part.Center+Low.Part.Angle.RotateVector(V(0.,-72.,40.));
    if(FMath::Abs(FPart::SharedCut(Low.Part,Joint.Other,0.,Seam)-80.)>.001) return false;

    auto Transfer=[&](FArchive& Ar,FRecord& Item) {
        Item.Header(Ar,Version);
        return !Ar.IsError()&&Item.MasonryFields(Ar,Version)&&!Ar.IsError();
    };
    TArray<uint8> Bytes;
    FMemoryWriter Out(Bytes);
    if(!Transfer(Out,Low)) return false;
    const int64 Start=Out.Tell();
    if(!Transfer(Out,Pair)) return false;
    const int64 End=Out.Tell();
    if(!Transfer(Out,High)||End<=Start) return false;

    // Change the reader's actual input, without relying on a permissive
    // writer or on an unrelated trailing field failing to deserialize.
    auto Refuses=[&](const TArray<uint8>& Broken) {
        FMemoryReader In(Broken);
        In.Seek(Start);
        FRecord Trial;
        return !Transfer(In,Trial);
    };
    auto Rejects=[&](auto Field,auto Bad) {
        TArray<uint8> Pattern;
        FMemoryWriter Probe(Pattern);
        Probe<<Field;
        if(Probe.IsError()||Pattern.IsEmpty()) return false;
        int64 At=-1;
        for(int64 i=Start;i+Pattern.Num()<=End;++i)
            if(!FMemory::Memcmp(Bytes.GetData()+i,Pattern.GetData(),Pattern.Num())) {
                if(At>=0) return false;
                At=i;
            }
        if(At<0) return false;
        auto Broken=Bytes;
        FMemoryWriter Edit(Broken);
        Edit.Seek(At);
        Edit<<Bad;
        return !Edit.IsError()&&Edit.Tell()==At+Pattern.Num()&&Refuses(Broken);
    };
    TArray<uint8> Short;
    Short.Append(Bytes.GetData(),int32(End-1));
    if(!Refuses(Short)||!Rejects(Joint.Offset,FVector2D(-72.,137.))||
       !Rejects(Joint.Offset,FVector2D(-72.,135.))||!Rejects(Joint.Offset,FVector2D(-152.,136.))||
       !Rejects(Joint.Beds[0].Wear,-.5f)||!Rejects(81.,0.)) return false;

    FMemoryReader In(Bytes);
    FRecord Before,Restored,After;
    if(!Transfer(In,Before)||In.Tell()!=Start||Before.Joint.IsSet()||
       !Transfer(In,Restored)||In.Tell()!=End||!Restored.Joint.IsSet()||
       !Transfer(In,After)||!In.AtEnd()||After.Joint.IsSet()||
       Before.Part.Scars.Num()!=2||After.Part.Kind!=FPart::FallingSpan||
       !After.Part.BearingKnown||!After.Part.Center.Equals(High.Part.Center)) return false;
    const auto& ReadBed=Restored.Joint.GetValue();
    if(ReadBed.Links.Num()!=1||ReadBed.Links[0].Beds[0].Parent!=0||!ReadBed.Seat.Equals(PairBed.Seat)) return false;
    const auto& Read=ReadBed.Links[0];
    if(!SameStoredBrick(Restored.Part,Low.Part)||!SameStoredBrick(Read.Other,Joint.Other)||
       Read.Offset!=Joint.Offset||Read.Beds[0].Wear!=Joint.Beds[0].Wear) return false;

    auto Rig=MakeUnique<FStreet>(Source.Pawn);
    Rig->Materials=Source.Materials;
    Rig->RubbleContact=Source.RubbleContact;
    Rig->Tune=Source.Tune;
    Rig->Player.Body=Source.Player.Body;
    auto* M=Restored.Spawn(*Rig);
    if(!M) return false;
    const auto& B=Low.Body;
    const V Normal=B.R.Vector();
    const double Kg=Low.Part.Kilograms()+High.Part.Kilograms();
    const V Centroid=(Low.Part.MassCenter()*Low.Part.Kilograms()+High.Part.MassCenter()*High.Part.Kilograms())/Kg;
    const V Com=B.P+B.R.RotateVector(Low.Part.Angle.UnrotateVector(Centroid-Low.Part.Center));
    bool Good=Rig->Parts.Num()==1&&Rig->Parts.Contains(M)&&M->IsSimulatingPhysics()&&
        FMath::Abs(M->GetMass()-Kg)<.01&&M->GetCenterOfMass().Equals(Com,.02)&&
        M->GetComponentLocation().Equals(B.P,.01)&&M->GetComponentRotation().Equals(B.R,.01)&&
        M->GetPhysicsLinearVelocity().Equals(B.Velocity,.01)&&M->GetPhysicsAngularVelocityInRadians().Equals(B.Spin,.001);
    const V Samples[]={V(0.,62.,0.),V(0.,-72.,133.),V(0.,62.,133.)};
    for(int i=0;i<3;++i) {
        const V C=B.P+B.R.RotateVector(Samples[i]),Face=C+Normal*12.;
        FHitResult Hit;
        const bool Found=M->SweepComponent(Hit,C+Normal*64.,C-Normal*64.,FQuat::Identity,FCollisionShape::MakeSphere(2.f),false);
        if(i==2) {Good&=!Found;continue;}
        Good&=Found&&!Hit.bStartPenetrating&&Hit.GetComponent()==M&&Hit.ElementIndex==i&&Hit.ImpactPoint.Equals(Face,.1)&&
            M->GetPhysicsLinearVelocityAtPoint(Face).Equals(B.Velocity+(B.Spin^(Face-Com)),.05);
    }

    // Let the restored elbow fall with its saved spin. Strike the jamb 20 cm
    // above the bed with no floor, wall or second contact to supply impulse.
    auto StrikeFree=[&]() {
        M->SetPhysicsLinearVelocity(High.Body.Velocity);
        FCollisionQueryParams Query;
        Query.AddIgnoredComponent(M);
        if(!M->IsGravityEnabled()||M->GetPhysicsLinearVelocity().Z>=0.||!Rig->BrickJoints.Contains(M)||
           Rig->World->OverlapBlockingTestByChannel(M->Bounds.Origin,FQuat::Identity,ECC_Visibility,
               FCollisionShape::MakeBox(M->Bounds.BoxExtent+V(1.)),Query)) return false;
        const V Target=B.P+B.R.RotateVector(V(0.,-48.,60.));
        // A per-component query reports the shape but carries no
        // channel response. Strike through the actual gameplay sweep.
        const auto Blow=Rig->Trace(Target+Normal*64.,Target-Normal*64.,2.);
        if(!Blow.IsValidBlockingHit()||Blow.GetComponent()!=M||Blow.ElementIndex!=Rig->BrickJoints[M].Shape[1]||
           !Blow.ImpactPoint.Equals(Target+Normal*12.,.1)||(Blow.ImpactNormal|Normal)<.999) return false;

        const V At=Blow.ImpactPoint,Axis=-Blow.ImpactNormal.GetSafeNormal();
        const FTransform Basis=M->BodyInstance.GetMassSpaceToWorldSpace();
        const V Hub=Basis.GetLocation(),Lever=(At-Hub)^Axis;
        const V Arm=Basis.InverseTransformVectorNoScale(Lever);
        const double Inverse=1./M->GetMass()+(Arm|(Arm/M->BodyInstance.GetBodyInertiaTensor()));
        constexpr double Striker=100.;
        const double Reduced=1./(1./Striker+Inverse);
        const FPart& Jamb=Read.Other;
        V BedPoint=At;
        const double Bed=FPart::SharedCut(Restored.Part,Jamb,0.,BedPoint);
        const double Unit=Jamb.Size.X*Jamb.CourseHeight()*Rig->Tune.BrickBonds*Rig->Tune.BendScale(Jamb);
        const double Due=Bed*Unit*(1.-Read.Beds[0].Wear),Course=FMath::Sqrt(Jamb.Area())*Unit-Jamb.DamagedWork(At);
        // This would cut the jamb if the bed were free. Independently price
        // the differential as the change of point compliance on detachment.
        const double Work=Course+.5*Due;
        const double Speed=FMath::Sqrt(20000.*Work/Reduced),Kick=Speed*Reduced;
        const V FreeArm=(At-Jamb.MassCenter())^Axis;
        const double FreeInverse=1./Jamb.Kilograms()+(FreeArm|Jamb.Moment(FreeArm,true));
        const double Demand=.00005*Kick*Kick*(FreeInverse-Inverse);
        if(FMath::Abs(Bed-80.)>.001||Due<=0.||Work<=Due||Demand<=Due||.00005*Striker*Speed*Speed>38000.) return false;
        auto SpinL=[](UPrimitiveComponent* Body) {
            const auto Frame=Body->BodyInstance.GetMassSpaceToWorldSpace();
            return Frame.TransformVectorNoScale(Body->BodyInstance.GetBodyInertiaTensor()*
                Frame.InverseTransformVectorNoScale(Body->GetPhysicsAngularVelocityInRadians()));
        };
        V MissingP=M->GetPhysicsLinearVelocity()*M->GetMass()+Axis*Kick;
        V MissingL=SpinL(M)+Lever*Kick;
        Rig->Impact(Blow,Axis*Speed,1.f,Striker);
        int Seen=0;
        for(const auto& Entry:Rig->Parts) {
            auto* Child=Entry.Key;
            const auto& Piece=Entry.Value;
            const bool Upper=Piece.Size==Jamb.Size;
            const auto& Original=Upper?Jamb:Restored.Part;
            if(!Child->IsSimulatingPhysics()||Piece.Kind!=FPart::Loose||Piece.Finish!=Original.Finish||
               Piece.Size!=Original.Size||Piece.Outline!=Original.Outline||Piece.UV!=Original.UV||
               !Child->GetComponentLocation().Equals(Original.Center,.02)||!Child->GetComponentRotation().Equals(Original.Angle,.01)||
               FMath::Abs(Child->GetMass()-Original.Kilograms())>.01||!Child->GetCenterOfMass().Equals(Original.MassCenter(),.02)) return false;
            const V P=Child->GetPhysicsLinearVelocity()*Child->GetMass();
            MissingP-=P;
            MissingL-=SpinL(Child)+((Child->GetCenterOfMass()-Hub)^P);
            Seen|=Upper?2:1;
        }
        UE_LOG(LogTemp,Display,TEXT("Free brick strike work %.2f differential %.2f seam %.2f course %.2f J parts %d residual %.4f kg cm/s %.3f kg cm2/s"),
            Work,Demand,Due,Course,Rig->Parts.Num(),MissingP.Size(),MissingL.Size());
        return Seen==3&&Rig->Parts.Num()==2&&Rig->BrickJoints.IsEmpty()&&
            MissingP.Size()<.0001*Kick&&MissingL.Size()<.001*Lever.Size()*Kick;
    };
    Good=Good&&StrikeFree();
    TArray<UPrimitiveComponent*> Released;
    Rig->Parts.GetKeys(Released);
    for(auto* Body:Released) Rig->Remove(Body);
    return Good&&Rig->Parts.IsEmpty()&&Rig->BrickJoints.IsEmpty();
}

// Divide the 038 jamb across its middle. The tip is carried by member
// one but its offset is still measured from the sill, member zero.
bool CheckBrick039(FStreet& Source)
{
    constexpr uint32 Version=0x4D420039u;
    FRecord Island=BrickRecord(false);
    const auto High=BrickRecord(true);
    auto& Bed=Island.Joint.Emplace();
    Bed.Seat=FTransform(Island.Part.Angle,Island.Part.Center);
    Bed.Shape={7,9,8}; // Transient slots must never cross the archive.
    for(int i=0;i<2;++i) {
        auto& Link=Bed.Links.AddDefaulted_GetRef();
        Link.Beds.Add({i,i?.8125f:.1875f});
        Link.Offset=FVector2D(-72.,88.+96.*i);
        auto& Cell=Link.Other;
        Cell=High.Part;
        Cell.Kind=FPart::Loose;
        Cell.Size.Z=96.;
        Cell.UV.G*=.5f;
        if(i) Cell.Outline.Last().Y=.5;
        else {
            Cell.Outline={{0,0},{1,0},{1,1},{0,1}};
            Cell.UV.A+=Cell.UV.G;
            Cell.Wear=.25f;
        }
        Cell.TornEdges.Add(i);
        Cell.MarkCourse(V(12.,0.,0.),81.+i);
    }
    Bed.Place(Island.Part);
    auto Transfer=[&](FArchive& Ar,FRecord& Item) {
        Item.Header(Ar,Version);
        return !Ar.IsError()&&Item.MasonryFields(Ar,Version)&&!Ar.IsError();
    };
    TArray<uint8> Bytes;
    FMemoryWriter Out(Bytes);
    if(!Transfer(Out,Island)) return false;
    // Measure both boundaries with real records. Corrupt the count and
    // the final link in the input, without relaxing writer validation.
    FRecord Prefix=Island;
    Prefix.Joint.Reset();
    TArray<uint8> Bound;
    FMemoryWriter Mark(Bound);
    if(!Transfer(Mark,Prefix)) return false;
    Mark<<Bed.Seat;
    const int64 CountAt=Mark.Tell();
    Prefix=Island;
    Prefix.Joint->Links.SetNum(1);
    Prefix.Joint->Shape.Reset();
    Mark.Seek(0);
    if(!Transfer(Mark,Prefix)) return false;
    const int64 TipAt=Mark.Tell();
    auto Refuses=[&](const TArray<uint8>& Data) {
        FRecord Trial;
        FMemoryReader In(Data);
        return !Transfer(In,Trial);
    };
    auto Rejects=[&](int64 At,auto Value) {
        auto Broken=Bytes;
        FMemoryWriter Edit(Broken);
        Edit.Seek(At);
        Edit<<Value;
        return !Edit.IsError()&&Broken.Num()==Bytes.Num()&&Refuses(Broken);
    };
    TArray<uint8> Short;
    Short.Append(Bytes.GetData(),Bytes.Num()-1);
    const int64 OffsetAt=TipAt+sizeof(int32);
    if(!Refuses(Short)||!Rejects(CountAt,uint8(0))||!Rejects(CountAt,uint8(255))||
       !Rejects(TipAt,int32(-1))||!Rejects(TipAt,int32(2))||!Rejects(TipAt,int32(0))||
       !Rejects(OffsetAt,FVector2D(-72.,183.))||!Rejects(OffsetAt,FVector2D(-72.,185.))||
       !Rejects(OffsetAt+sizeof(FVector2D),1.f)) return false;
    FRecord Restored;
    FMemoryReader In(Bytes);
    if(!Transfer(In,Restored)||!In.AtEnd()||!Restored.Joint||!Restored.Joint->Shape.IsEmpty()) return false;
    auto Rig=MakeUnique<FStreet>(Source.Pawn);
    Rig->Materials=Source.Materials;
    Rig->RubbleContact=Source.RubbleContact;
    Rig->Tune=Source.Tune;
    Rig->Player.Body=Source.Player.Body;
    auto* M=Restored.Spawn(*Rig);
    if(!M) return false;
    ON_SCOPE_EXIT {Rig->Remove(M);};
    const auto* Read=Rig->BrickJoints.Find(M);
    const auto& B=Island.Body;
    const V Normal=B.R.Vector();
    const double Kg=Island.Part.Kilograms()+High.Part.Kilograms();
    const V Hub=(Island.Part.MassCenter()*Island.Part.Kilograms()+High.Part.MassCenter()*High.Part.Kilograms())/Kg;
    const V Com=B.P+B.R.RotateVector(Bed.Seat.InverseTransformPosition(Hub));
    if(!Read||Read->Links.Num()!=2||Read->Shape.Num()!=3||!Read->Seat.Equals(Bed.Seat)||
       Rig->Parts.Num()!=1||!M->IsSimulatingPhysics()||!M->IsGravityEnabled()||
       !M->GetComponentLocation().Equals(B.P,.01)||!M->GetComponentRotation().Equals(B.R,.01)||
       FMath::Abs(M->GetMass()-Kg)>.01||!M->GetCenterOfMass().Equals(Com,.02)||
       !M->GetPhysicsLinearVelocity().Equals(B.Velocity,.01)||!M->GetPhysicsAngularVelocityInRadians().Equals(B.Spin,.001))
        return false;
    auto Ray=[&](V At){return Rig->Trace(At+Normal*64.,At-Normal*64.,2.);};
    for(int i=0;i<3;++i) {
        const auto& Cell=i?Read->Links[i-1].Other:Rig->Parts.FindChecked(M);
        const auto& Original=i?Bed.Links[i-1].Other:Island.Part;
        if(i&&(Read->Links[i-1].Beds[0].Parent!=i-1||Read->Links[i-1].Offset!=Bed.Links[i-1].Offset||
           Read->Links[i-1].Beds[0].Wear!=Bed.Links[i-1].Beds[0].Wear)) return false;
        const V C=B.P+B.R.RotateVector(Bed.Seat.InverseTransformPosition(Original.Center));
        if(!SameStoredBrick(Cell,Original)||!Cell.Center.Equals(C,.01)||!Cell.Angle.Equals(B.R,.01)) return false;
        const auto Hit=Ray(C);
        const V Face=C+Normal*12.;
        if(!Hit.IsValidBlockingHit()||Hit.GetComponent()!=M||Hit.ElementIndex!=Read->Shape[i]||
           !Hit.ImpactPoint.Equals(Face,.1)||!M->GetPhysicsLinearVelocityAtPoint(Face).Equals(B.Velocity+(B.Spin^(Face-Com)),.05))
            return false;
    }
    return !Ray(B.P+B.R.RotateVector(V(0.,62.,133.))).bBlockingHit;
}

// Opposite corners arrive first. The diagonal is not a bond. Each
// later cell has two support paths with different accumulated damage.
bool CheckBrickLoop(FStreet& Source,const FString& Facing)
{
    FRecord Square=BrickRecord(false);
    auto& Base=Square.Part;
    Base.Size=V(24.,80.,80.);
    Base.Outline={{0,0},{1,0},{1,1},{0,1}};
    Base.Scars.Reset();
    Base.Facing=Facing;
    auto& Joint=Square.Joint.Emplace();
    Joint.Seat=FTransform(Base.Angle,Base.Center);
    Joint.Links.Add({Base,FVector2D(80.,80.),{}});
    Joint.Links.Add({Base,FVector2D(80.,0.),{{0,.125f},{1,.25f}}});
    Joint.Links.Add({Base,FVector2D(0.,80.),{{0,.625f},{1,.8125f}}});
    if(!Facing.IsEmpty()) {
        Base.UV=FLinearColor(.05f,.04f,.25f,.85f);
        for(auto& Link:Joint.Links)
            Link.Other.UV=FLinearColor(.05f,.04f,.25f+Link.Offset.X*.05/80.,.85f-Link.Offset.Y*.04/80.);
    }
    Joint.Place(Base);
    auto Transfer=[](FArchive& Ar,FRecord& Item) {
        Item.Header(Ar,CheckpointVersion);
        return !Ar.IsError()&&Item.MasonryFields(Ar,CheckpointVersion)&&!Ar.IsError();
    };
    TArray<uint8> Bytes;
    FMemoryWriter Out(Bytes);
    if(!Transfer(Out,Square)) return false;
    FRecord Mixed=Square;
    Mixed.Joint->Links.Last().Other.Facing=TEXT("factory1");
    TArray<uint8> InvalidBytes;
    FMemoryWriter Bad(InvalidBytes);
    if(Transfer(Bad,Mixed)) return false;
    Mixed.Part.Facing=TEXT("sash");
    for(auto& Link:Mixed.Joint->Links) Link.Other.Facing=Mixed.Part.Facing;
    if(Mixed.Joint->Fits(Mixed.Part)) return false;
    FRecord Restored;
    FMemoryReader In(Bytes);
    if(!Transfer(In,Restored)||!In.AtEnd()||!Restored.Joint||!Restored.Joint->Shape.IsEmpty()) return false;
    auto Rig=MakeUnique<FStreet>(Source.Pawn);
    Rig->Materials=Source.Materials;
    Rig->RubbleContact=Source.RubbleContact;
    Rig->Tune=Source.Tune;
    Rig->Player.Body=Source.Player.Body;
    auto* M=Restored.Spawn(*Rig);
    if(!M) return false;
    ON_SCOPE_EXIT {Rig->Remove(M);};
    const auto* Read=Rig->BrickJoints.Find(M);
    const auto& B=Square.Body;
    if(!Read||Read->Links.Num()!=3||Read->Shape.Num()!=4||!Read->Links[0].Beds.IsEmpty()||
       !M->IsSimulatingPhysics()||FMath::Abs(M->GetMass()-4.*Base.Kilograms())>.01||
       !M->GetCenterOfMass().Equals(B.P+B.R.RotateVector(V(0.,40.,40.)),.02)||
       !M->GetPhysicsLinearVelocity().Equals(B.Velocity,.01)||!M->GetPhysicsAngularVelocityInRadians().Equals(B.Spin,.001))
        return false;
    for(int i=0;i<4;++i) {
        const auto& Cell=Read->Cell(Rig->Parts.FindChecked(M),i);
        if(Cell.Facing!=Facing||Cell.UV!=Joint.Cell(Base,i).UV) return false;
    }
    for(int i=1;i<=2;++i) {
        const auto& Edges=Read->Links[i].Beds;
        if(Edges.Num()!=2) return false;
        for(int j=0;j<2;++j) if(Edges[j].Parent!=j||Edges[j].Wear!=Joint.Links[i].Beds[j].Wear) return false;
    }
    // Locate the last pair of bonds by writing the same three-cell
    // corner. Reject missing, duplicate, self and exhausted beds.
    FRecord Partial=Square;
    Partial.Joint->Links.Pop();
    TArray<uint8> Prefix;
    FMemoryWriter Short(Prefix);
    if(!Transfer(Short,Partial)) return false;
    const int64 End=Short.Tell();
    auto Rejects=[&](int64 At,auto Value) {
        auto Invalid=Bytes;
        FMemoryWriter Edit(Invalid);
        Edit.Seek(End+At);
        Edit<<Value;
        FRecord Trial;
        FMemoryReader Input(Invalid);
        return !Edit.IsError()&&!Transfer(Input,Trial);
    };
    return Rejects(0,uint8(4))&&Rejects(1,int32(1))&&Rejects(9,int32(3))&&Rejects(13,1.f);
}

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
    // An opposite ground pier is 314 cm short of the upper plate.
    // Only the upright from BuildFrame can close the load path.
    {
        FPart Pier;
        Pier.Site=0; Pier.Kind=FPart::Pier; Pier.Finish=TEXT("cement");
        Pier.Size=V(56.,56.,398.);
        Pier.Center=Tower.Center+V(-611.,611.,199.);
        auto* Foot=Rig->Add(Pier);
        const bool Bare=StaysUp(Deck);
        FPart Post;
        Post.Site=0; Post.Kind=FPart::Post; Post.Finish=TEXT("oxidized");
        Post.Size=V(27.,27.,Rise-26.);
        Post.Center=Tower.Center+V(-611.,611.,410.+.5*Rise);
        auto* Strut=Rig->Add(Post);
        const bool Braced=StaysUp(Deck);
        UE_LOG(LogTemp,Display,TEXT("Upper deck on one wall and opposite pier bare %d braced %d"),int(Bare),int(Braced));
        Valid&=!Bare&&Braced;
        Rig->Remove(Strut);Rig->Remove(Foot);
    }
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
    {
        // Two opposing bays already span the centre in XY bounds, but
        // their shared diagonal misses the gravity line. Only the third
        // masonry head closes the triangle under this uncut slab.
        auto LowerBay=[&](int Side,int Column) {
            FPart Bay=Wall;
            Bay.Finish=TEXT("loft1");
            Bay.Angle.Yaw=Side>0?0.:180.;
            Bay.Size.Y=Wall.Size.Y/6.;
            Bay.Center=Tower.Center+V(Side*858.,Side*(Column-2.5)*Bay.Size.Y,410.+.5*Rise);
            Bay.UV=FLinearColor(1.f/6.f,1.f/3.f,Column/6.f,2.f/3.f);
            Bay.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
            return Bay;
        };
        const FPart A=LowerBay(1,0),B=LowerBay(-1,2),C=LowerBay(1,5);
        TArray<FPart> Panes;
        const auto FrameCells=C.WindowFrame(&Panes);
        if(FrameCells.Num()!=4||Panes.Num()!=1) return false;
        FPart Sash=Panes[0];
        Sash.Kind=FPart::Wall;
        Sash.GlazedBays=0; // ResolveBay publishes the glass separately.
        auto ReleaseSeat=[&](const FPart& Piece) {
            auto* Body=Rig->Add(Piece);
            Rig->LoseBearing(Body,{});
            return Body;
        };
        auto* First=ReleaseSeat(A);
        auto* Second=ReleaseSeat(B);
        const V Across=(Up^(B.Center-A.Center)).GetSafeNormal();
        const double Clear=FMath::Abs((Deck.Center-A.Center)|Across)-.5*(A.Size|Across.GetAbs());
        const bool Bracket=(First->Bounds.GetBox()+Second->Bounds.GetBox()).IsInsideOrOnXY(Deck.Center);
        const bool Two=StaysUp(Deck);
        auto* Glass=ReleaseSeat(Sash);
        const double Gap=Deck.Center.Z-.5*Deck.Size.Z-Glass->Bounds.GetBox().Max.Z;
        const bool Pane=StaysUp(Deck);
        Valid&=Glass->IsSimulatingPhysics()&&Rig->Parts.FindChecked(Glass).Glazing();
        Rig->Remove(Glass);
        auto* Whole=ReleaseSeat(C);
        const bool Three=StaysUp(Deck);
        UE_LOG(LogTemp,Display,TEXT("Glass prop bounds %d margin %.2f height %.2f gap %.2f two %d sash %d three %d"),
            int(Bracket),Clear,Sash.Size.Z,Gap,int(Two),int(Pane),int(Three));
        Valid&=Bracket&&Clear>0.&&V::Dist2D(A.Center*.3+B.Center*.5+C.Center*.2,Deck.Center)<.001&&
            FMath::IsNearlyEqual(Sash.Size.Z,.614*Rise,.01)&&Gap>40.&&!Two&&!Pane&&Three;
        Rig->Remove(Whole);
        // Resolve C before releasing it. The two remaining bays cannot
        // carry the deck on their own. Its third reaction must come from
        // one intact surround at C, regardless of which cell is slot zero.
        TGuardValue<FString> Facade(Tower.Top,C.Finish);
        // A lone jamb still brackets the load in plan. Without the
        // sill and lintel it cannot reach either end of the course.
        const auto* Jamb=FrameCells.FindByPredicate([&](const FPart& Cell) {
            return Cell.Center.Y>C.Center.Y&&FMath::IsNearlyEqual(Cell.Size.Z,Sash.Size.Z,.01);
        });
        if(!Jamb) return false;
        FPart Post=*Jamb;
        Post.Kind=FPart::Hanging;
        auto* Single=Rig->Add(Post);
        Rig->Failing.Add(0);
        Rig->FailureFront();
        if(!Rig->Parts.Contains(Single)) return false;
        const auto& Released=Rig->Parts.FindChecked(Single);
        const FBox Extent=Single->Bounds.GetBox();
        const double FootGap=Extent.Min.Z-(Deck.Center.Z-Rise+.5*Deck.Size.Z);
        const double HeadGap=Deck.Center.Z-.5*Deck.Size.Z-Extent.Max.Z;
        const double Share=(Deck.Center.Y-.5*(A.Center.Y+B.Center.Y))/(Post.Center.Y-A.Center.Y);
        Valid&=Rig->Parts.Num()==3&&Rig->BrickJoints.IsEmpty()&&Single->IsSimulatingPhysics()&&
            Released.Kind==FPart::FallingSpan&&Released.Finish==TEXT("brick")&&!Released.Glazing()&&
            Share>0.&&Share<.5&&V::Dist2D(A.Center*(.5-Share)+B.Center*.5+Post.Center*Share,Deck.Center)<.001;
        const bool JambHeld=StaysUp(Deck);
        UE_LOG(LogTemp,Display,TEXT("Single jamb height %.2f gaps %.2f %.2f share %.4f held %d"),
            Post.Size.Z,FootGap,HeadGap,Share,int(JambHeld));
        Valid&=FootGap>42.&&HeadGap>42.&&!JambHeld;
        Rig->Remove(Single);
        auto JoinedSupport=[&](double Drop) {
            ON_SCOPE_EXIT {
                TArray<UPrimitiveComponent*> ClearFrame;
                Rig->Parts.GenerateKeyArray(ClearFrame);
                for(auto* Member:ClearFrame) if(Member!=First&&Member!=Second) Rig->Remove(Member);
            };
            for(auto Cell:FrameCells) {
                Cell.Kind=FPart::Hanging;
                Rig->Add(Cell);
            }
            Rig->Failing.Add(0);
            Rig->FailureFront();
            if(Rig->BrickJoints.Num()!=1||Rig->Parts.Num()!=3) return false;
            auto* Group=Rig->BrickJoints.CreateConstIterator().Key();
            const FTransform Home=Group->GetComponentTransform();
            const V Position=Home.GetLocation()-Up*Drop;
            if(Drop>0.) Group->SetWorldLocation(Position,false,nullptr,ETeleportType::TeleportPhysics);
            auto ValidAssembly=[&]() {
                const auto* FrameJoint=Rig->BrickJoints.Find(Group);
                if(!FrameJoint||FrameJoint->Links.Num()!=3||FrameJoint->Shape.Num()!=4||!FrameJoint->Seat.Equals(Home,.001)||
                   !Group->IsSimulatingPhysics()||!Group->GetComponentLocation().Equals(Position,.01)||
                   !Group->GetPhysicsLinearVelocity().IsNearlyZero(.01)) return false;
                const auto& RootCell=Rig->Parts.FindChecked(Group);
                int Slots=0,Beds=0;
                for(int i=0;i<4;++i) {
                    const auto& Cell=FrameJoint->Cell(RootCell,i);
                    const auto Offset=i?FrameJoint->Links[i-1].Offset:FVector2D::ZeroVector;
                    const V Rest=FrameJoint->Seat.TransformPosition(V(0.,Offset.X,Offset.Y));
                    const int Slot=FrameCells.IndexOfByPredicate([&](const FPart& Old) {
                        return Rest.Equals(Old.Center,.001)&&Cell.Facing==Old.Facing&&Cell.UV==Old.UV&&Cell.Outline==Old.Outline;
                    });
                    if(Slot==INDEX_NONE) return false;
                    Slots|=1<<Slot;
                    if(i) Beds+=FrameJoint->Links[i-1].Beds.Num();
                }
                return Slots==15&&Beds==4;
            };
            if(!ValidAssembly()) return false;
            const bool Live=StaysUp(Deck);
            FRecord Record{Rig->Parts.FindChecked(Group),FBodyState(Group)};
            Record.Joint=Rig->BrickJoints.FindChecked(Group);
            TArray<uint8> Bytes;
            FMemoryWriter Out(Bytes);
            Record.Header(Out,CheckpointVersion);
            if(Out.IsError()||!Record.MasonryFields(Out,CheckpointVersion)||Out.IsError()) return false;
            Rig->Remove(Group);
            FMemoryReader In(Bytes);
            FRecord Loaded;
            Loaded.Header(In,CheckpointVersion);
            if(In.IsError()||!Loaded.MasonryFields(In,CheckpointVersion)||In.IsError()||!In.AtEnd()||!Loaded.Joint) return false;
            Group=Loaded.Spawn(*Rig);
            if(!Group||!ValidAssembly()) return false;
            const bool Restored=StaysUp(Deck);
            UE_LOG(LogTemp,Display,TEXT("Joined prop drop %.1f cm live %d restored %d"),Drop,int(Live),int(Restored));
            return Live==(Drop==0.)&&Restored==Live;
        };
        Valid&=JoinedSupport(0.);
        Valid&=JoinedSupport(43.);
        if(Ring) {
            // With a punched deck the next sill bears on the actual
            // head below. Resolving the upper window leaves that bed intact.
            for(auto Cell:FrameCells) {
                Cell.Kind=FPart::Hanging;
                Rig->Add(Cell);
            }
            Rig->Failing.Add(0);
            Rig->FailureFront();
            if(Rig->BrickJoints.Num()!=1||Rig->Parts.Num()!=3) return false;
            auto* Support=Rig->BrickJoints.CreateConstIterator().Key();
            FPart Next=C;
            Next.Center.Z+=Rise;
            Next.UV.A-=Next.UV.G;
            TArray<FPart> UpperPanes;
            const auto UpperFrame=Next.WindowFrame(&UpperPanes);
            const auto* Sill=UpperFrame.FindByPredicate([&](const FPart& Cell) {
                return FMath::IsNearlyEqual(Cell.Center.Z-.5*Cell.Size.Z,Deck.Center.Z,.001);
            });
            const auto* SideOnly=UpperFrame.FindByPredicate([&](const FPart& Cell) {
                return Cell.Center.Y>Next.Center.Y&&FMath::IsNearlyEqual(Cell.Size.Z,Sash.Size.Z,.01);
            });
            if(!Sill||!SideOnly) return false;
            const double Air=SideOnly->Center.Z-.5*SideOnly->Size.Z-Deck.Center.Z-.5*Deck.Size.Z;
            double Span=0.;
            for(const auto& Cell:FrameCells) {
                V At=Sill->Center;
                Span+=FPart::SharedCut(Cell,*Sill,0.,At);
            }
            TArray<UPrimitiveComponent*> RimBodies;
            for(int i=1;i<Cut.Num();++i) {
                auto* Slab=Rig->Add(Cut[i]);
                Rig->Parts.FindChecked(Slab).Kind=FPart::Hanging;
                RimBodies.Add(Slab);
            }
            auto Seated=[&](FPart Piece) {
                Piece.Kind=FPart::Hanging;
                auto* Body=Rig->Add(Piece);
                Rig->Failing.Add(0);
                Rig->FailureFront();
                const auto State=Rig->Parts.FindChecked(Body).Kind;
                const bool Held=State==FPart::Hanging;
                Valid&=(Held||State==FPart::FallingSpan)&&Body->IsSimulatingPhysics()!=Held&&
                    Rig->BrickJoints.Contains(Support);
                for(auto* Slab:RimBodies)
                    Valid&=Rig->Parts.FindChecked(Slab).Kind==FPart::Hanging&&!Slab->IsSimulatingPhysics();
                Rig->Remove(Body);
                return Held;
            };
            const bool BayHeld=Seated(Next),SillHeld=Seated(*Sill),GapHeld=Seated(*SideOnly);
            UE_LOG(LogTemp,Display,TEXT("Upper seat bed %.2f gap %.2f bay %d sill %d jamb %d"),
                Span,Air,int(BayHeld),int(SillHeld),int(GapHeld));
            Valid&=FMath::IsNearlyEqual(Span,C.Size.Y,.01)&&Air>42.&&BayHeld&&SillHeld&&!GapHeld;
            // The pane rests on the sill and touches the lintel. Only a
            // surviving masonry jamb can carry that lintel back to the sill.
            const auto* Lintel=UpperFrame.FindByPredicate([&](const FPart& Cell) {
                return FMath::IsNearlyEqual(Cell.Center.Z+.5*Cell.Size.Z,Next.Center.Z+.5*Rise,.001);
            });
            if(!Lintel||UpperPanes.Num()!=1||!UpperPanes[0].Glazing()) return false;
            auto Touch=[](const FPart& One,const FPart& Two) {
                V At=One.Center;
                return FPart::SharedCut(One,Two,0.,At);
            };
            const auto& Sheet=UpperPanes[0];
            Valid&=Touch(*Sill,*Lintel)==0.&&Touch(*Sill,Sheet)>90.&&Touch(Sheet,*Lintel)>90.&&
                   Touch(*Sill,*SideOnly)>90.&&Touch(*SideOnly,*Lintel)>90.;
            for(bool WithJamb:{false,true}) {
                auto Raise=[&](FPart Piece) {
                    Piece.Kind=FPart::Hanging;
                    Piece.GlazedBays=0;
                    return Rig->Add(Piece);
                };
                auto* Bottom=Raise(*Sill);
                auto* Top=Raise(*Lintel);
                auto* PaneBody=Raise(Sheet);
                auto* Side=WithJamb?Raise(*SideOnly):nullptr;
                Rig->Failing.Add(0);
                Rig->FailureFront();
                auto Held=[&](UPrimitiveComponent* Body) {
                    const auto* Part=Rig->Parts.Find(Body);
                    return Part&&Part->Kind==FPart::Hanging&&!Body->IsSimulatingPhysics();
                };
                const auto* Cap=Rig->Parts.Find(Top);
                const bool Fell=Cap&&Cap->Kind==FPart::FallingSpan&&Top->IsSimulatingPhysics();
                UE_LOG(LogTemp,Display,TEXT("Sash bridge jamb %d sill %d pane %d lintel %d fell %d"),
                    int(WithJamb),int(Held(Bottom)),int(Held(PaneBody)),int(Held(Top)),int(Fell));
                Valid&=Held(Bottom)&&Held(PaneBody)&&(WithJamb?(Held(Side)&&Held(Top)):Fell);
                Valid&=Rig->BrickJoints.Contains(Support);
                for(auto* Slab:RimBodies) Valid&=Held(Slab);
                TArray<UPrimitiveComponent*> Sweep;
                Rig->Parts.GenerateKeyArray(Sweep);
                for(auto* Body:Sweep) if(Body!=First&&Body!=Second&&Body!=Support&&!RimBodies.Contains(Body))
                    Rig->Remove(Body);
            }
            for(auto* Slab:RimBodies) Rig->Remove(Slab);
            // Filling the central hole cannot close a 49 cm air gap
            // under the jamb at the far edge of the same slab.
            RimBodies.Reset();
            RimBodies.Add(Rig->Add(Deck));
            const bool FullSill=Seated(*Sill),FullJamb=Seated(*SideOnly);
            UE_LOG(LogTemp,Display,TEXT("Whole deck gap %.2f sill %d jamb %d"),Air,int(FullSill),int(FullJamb));
            Valid&=FullSill&&!FullJamb;
            Rig->Remove(RimBodies[0]);
            Rig->Remove(Support);
            Rig->FailureFront();
        }
        // The landing belongs to the -Y frontage. Bay 3 carries the
        // adjacent strip of bay 4 through a vertical cut, without a slab.
        // The two strips have the same span but only the sill reaches steel.
        const Rot Egress(0.,-90.,0.);
        auto EgressBay=[&](int Column,int Level) {
            FPart Bay=LowerBay(1,Column);
            Bay.Angle=Egress;
            Bay.Center=Tower.Center+Egress.RotateVector(Bay.Center-Tower.Center)+Up*(Level*Rise);
            Bay.UV.A-=Level*Bay.UV.G;
            if(Level) Bay.Kind=FPart::Hanging;
            return Bay;
        };
        auto* ThirdSeat=ReleaseSeat(EgressBay(3,0));
        const FPart Adjacent=EgressBay(3,1),Opening=EgressBay(4,1);
        // No slab or return. The lower bay carries the bay directly
        // above it but cannot bridge a missing bay on the top storey.
        {
            const FPart Crown=EgressBay(3,2),Isolated=EgressBay(5,2);
            V Point=Crown.Center;
            const double Width=FPart::SharedCut(Adjacent,Crown,0.,Point);
            const double BayGap=V::Dist2D(Crown.Center,Isolated.Center)-.5*(Crown.Size.Y+Isolated.Size.Y);
            auto* Base=Rig->Add(Adjacent);
            auto* Top=Rig->Add(Crown);
            auto* Far=Rig->Add(Isolated);
            Rig->Failing.Add(0);
            Rig->FailureFront();
            Rig->FailureFront();
            auto Seated=[&](UPrimitiveComponent* Body) {
                return Rig->Parts.FindChecked(Body).Kind==FPart::Hanging&&!Body->IsSimulatingPhysics();
            };
            const bool Free=Rig->Parts.FindChecked(Far).Kind==FPart::FallingSpan&&Far->IsSimulatingPhysics();
            UE_LOG(LogTemp,Display,TEXT("Upper bay bed %.2f gap %.2f base %d top %d isolated fell %d"),
                Width,BayGap,int(Seated(Base)),int(Seated(Top)),int(Free));
            Valid&=Width>278.&&BayGap>278.&&Seated(Base)&&Seated(Top)&&Free;
            Rig->Remove(Far);Rig->Remove(Top);Rig->Remove(Base);
            Rig->FailureFront();
            Valid&=Rig->Failing.IsEmpty();
        }
        TArray<FPart> OpeningPanes;
        const auto Strips=Opening.WindowFrame(&OpeningPanes);
        // The pane rests on the surviving side jamb. A ladder aligned
        // only with that glass cannot keep its bolts in the building.
        const auto* LadderJamb=Strips.FindByPredicate([&](const FPart& Cell) {
            return Egress.UnrotateVector(Cell.Center-Opening.Center).Y<-.1*Opening.Size.Y;
        });
        if(!LadderJamb||OpeningPanes.Num()!=1) return false;
        for(bool OnGlass:{false,true}) {
            FPart SideCell=*LadderJamb,SheetCell=OpeningPanes[0];
            SideCell.Kind=SheetCell.Kind=FPart::Hanging;
            SheetCell.GlazedBays=0;
            auto* PierBay=Rig->Add(Adjacent);
            auto* JambBody=Rig->Add(SideCell);
            auto* SheetBody=Rig->Add(SheetCell);
            FPart Rungs;
            Rungs.Site=0;Rungs.Kind=FPart::Prop;Rungs.Finish=TEXT("EscapeLadder");
            Rungs.Angle=Egress;Rungs.Size=V(66.,8.4,311.);
            Rungs.Center=Opening.Center+Egress.Vector()*88.;
            if(!OnGlass) Rungs.Center+=Flat(SideCell.Center-Opening.Center);
            auto* Ladder=Rig->Add(Rungs);
            Rig->Failing.Add(0);
            Rig->FailureFront();
            const bool Attached=Rig->Parts.FindChecked(Ladder).Kind==FPart::Prop&&!Ladder->IsSimulatingPhysics();
            const bool Dropped=Rig->Parts.FindChecked(Ladder).Kind==FPart::Loose&&Ladder->IsSimulatingPhysics();
            const bool Held=Rig->Parts.FindChecked(JambBody).Kind==FPart::Hanging&&!JambBody->IsSimulatingPhysics()&&
                Rig->Parts.FindChecked(SheetBody).Kind==FPart::Hanging&&!SheetBody->IsSimulatingPhysics();
            UE_LOG(LogTemp,Display,TEXT("Ladder glass %d jamb and glass held %d mounted %d detached %d"),
                int(OnGlass),int(Held),int(Attached),int(Dropped));
            Valid&=Held&&(OnGlass?Dropped:Attached);
            Rig->Remove(Ladder);Rig->Remove(SheetBody);Rig->Remove(JambBody);Rig->Remove(PierBay);
            Rig->FailureFront();
            Valid&=Rig->Failing.IsEmpty();
        }
        FPart Grate;
        Grate.Site=0;Grate.Kind=FPart::Prop;Grate.Finish=TEXT("EscapeLanding");
        Grate.Angle=Egress;Grate.Size=V(130.,474.,164.);
        Grate.Center=Tower.Center+Egress.RotateVector(V(946.,549.,462.+Rise));
        const double SideGap=Egress.UnrotateVector(Grate.Center-Adjacent.Center).Y-.5*(Grate.Size.Y+Adjacent.Size.Y);
        for(bool Low:{true,false}) {
            const auto* Strip=Strips.FindByPredicate([&](const FPart& Cell) {
                return FMath::IsNearlyEqual(Cell.Size.Y,Opening.Size.Y,.001)&&(Cell.Center.Z<Opening.Center.Z)==Low;
            });
            if(!Strip) return false;
            V At=Strip->Center;
            const double JointLength=FPart::SharedCut(Adjacent,*Strip,0.,At);
            const double Overhead=Strip->Center.Z-.5*Strip->Size.Z-Grate.Center.Z-.5*Grate.Size.Z;
            FPart Fixed=*Strip;
            Fixed.Kind=FPart::Hanging;
            auto* PierBay=Rig->Add(Adjacent);
            auto* Edge=Rig->Add(Fixed);
            auto* Iron=Rig->Add(Grate);
            // Probe each actual plate and the masonry behind both bolt rows.
            const auto Pose=Iron->GetComponentTransform();
            int Plates=0,Backed=0;
            for(int i=-2;i<=2;++i) {
                const double Y=i*113.6;
                auto Pin=[&](double X,double Z){return Pose.TransformPosition(V(X,Y,Z));};
                const auto Hit=Rig->Trace(Pin(-48.,-53.),Pin(-65.,-53.));
                Plates+=Hit.GetComponent()==Iron&&FMath::Abs(Hit.Distance-13.75)<.15;
                for(double Z:{-37.,-73.}) {
                    const auto Bolt=Rig->Trace(Pin(-60.,Z),Pin(-80.,Z),0,Iron);
                    if(Bolt.bBlockingHit) {
                        Valid&=Bolt.GetComponent()==Edge;
                        ++Backed;
                    }
                }
            }
            Rig->Failing.Add(0);
            Rig->FailureFront();
            const bool Bonded=Rig->Parts.FindChecked(PierBay).Kind==FPart::Hanging&&!PierBay->IsSimulatingPhysics()&&
                Rig->Parts.FindChecked(Edge).Kind==FPart::Hanging&&!Edge->IsSimulatingPhysics();
            const bool Mounted=Rig->Parts.FindChecked(Iron).Kind==FPart::Prop&&!Iron->IsSimulatingPhysics();
            const bool Detached=Rig->Parts.FindChecked(Iron).Kind==FPart::Loose&&Iron->IsSimulatingPhysics();
            UE_LOG(LogTemp,Display,TEXT("Landing bed low %d joint %.2f side %.2f above %.2f plates %d bolts %d bonded %d mounted %d detached %d"),
                int(Low),JointLength,SideGap,Overhead,Plates,Backed,int(Bonded),int(Mounted),int(Detached));
            Valid&=Bonded&&JointLength>60.&&SideGap>33.&&Plates==5&&
                (Low?(Backed==3&&Mounted):(Overhead>118.&&Backed==0&&Detached));
            Rig->Remove(Iron);Rig->Remove(Edge);Rig->Remove(PierBay);
            Rig->FailureFront();
            Valid&=Rig->Failing.IsEmpty();
        }
        Rig->Remove(ThirdSeat);
        Rig->Remove(Second);Rig->Remove(First);
        Valid&=Rig->Parts.IsEmpty()&&Rig->Failing.IsEmpty();
        // Shape zero can come from either storey. The upper head carries
        // the next slab until the actual assembly slides off its seat.
        auto RaiseBay=[&](FPart Bay) {
            Bay.Center+=Up*Rise;
            Bay.UV.A-=Bay.UV.G;
            return Bay;
        };
        auto* HighA=ReleaseSeat(RaiseBay(A));
        auto* HighB=ReleaseSeat(RaiseBay(B));
        FPart AbovePlate=Deck;
        AbovePlate.Center+=Up*Rise;
        const auto Crown=RaiseBay(C).WindowFrame();
        if(Crown.Num()!=4) return false;
        for(bool HighRoot:{false,true}) for(double Slide:{0.,56.}) {
            auto TowerCells=HighRoot?Crown:FrameCells;
            TowerCells.Append(HighRoot?FrameCells:Crown);
            FStreet::FBrickJoint TowerBed;
            TowerBed.Seat=FTransform(TowerCells[0].Angle,TowerCells[0].Center);
            double Kg=0.;
            for(int i=0;i<TowerCells.Num();++i) {
                Kg+=TowerCells[i].Kilograms();
                if(!i) continue;
                auto& Link=TowerBed.Links.AddDefaulted_GetRef();
                Link.Other=TowerCells[i];
                const V D=TowerBed.Seat.InverseTransformPosition(TowerCells[i].Center);
                Link.Offset=FVector2D(D.Y,D.Z);
                V At=TowerCells[i].Center;
                for(int j=0;j<i;++j) if(FPart::SharedCut(TowerCells[i],TowerCells[j],0.,At)>.001)
                    Link.Beds.Add({j,.125f});
            }
            auto* Pair=Rig->Add(TowerCells[0],V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&TowerBed);
            if(!Pair) return false;
            const V Position=TowerCells[0].Center+TowerCells[0].Angle.Vector()*Slide;
            Pair->SetWorldLocation(Position,false,nullptr,ETeleportType::TeleportPhysics);
            const bool Live=StaysUp(AbovePlate);
            FRecord Saved{Rig->Parts.FindChecked(Pair),FBodyState(Pair)};
            Saved.Joint=Rig->BrickJoints.FindChecked(Pair);
            TArray<uint8> Bytes;
            FMemoryWriter Out(Bytes);
            Saved.Header(Out,CheckpointVersion);
            if(Out.IsError()||!Saved.MasonryFields(Out,CheckpointVersion)||Out.IsError()) return false;
            Rig->Remove(Pair);
            FMemoryReader In(Bytes);
            FRecord Loaded;
            Loaded.Header(In,CheckpointVersion);
            if(In.IsError()||!Loaded.MasonryFields(In,CheckpointVersion)||!In.AtEnd()||In.IsError()) return false;
            Pair=Loaded.Spawn(*Rig);
            if(!Pair||!Rig->BrickJoints.Contains(Pair)) return false;
            const auto& Rebound=Rig->BrickJoints.FindChecked(Pair);
            int Beds=0;
            for(const auto& Link:Rebound.Links) for(const auto& Seam:Link.Beds) Beds+=Seam.Wear==.125f;
            Valid&=Beds==9&&Rebound.Shape.Num()==8&&Rebound.Seat.Equals(TowerBed.Seat,.001)&&
                FMath::Abs(Pair->GetMass()-Kg)<.01&&Pair->GetComponentLocation().Equals(Position,.01);
            const bool Restored=StaysUp(AbovePlate);
            UE_LOG(LogTemp,Display,TEXT("Stack seat high root %d slide %.1f beds %d live %d restored %d"),
                int(HighRoot),Slide,Beds,int(Live),int(Restored));
            Valid&=Live==(Slide==0.)&&Restored==Live;
            Rig->Remove(Pair);
        }
        Rig->Remove(HighB);Rig->Remove(HighA);
        Valid&=Rig->Parts.IsEmpty()&&Rig->Failing.IsEmpty();
    }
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

        // Even the outer corners of the three live bays miss the
        // uncut slab's gravity line on the same side of this diagonal.
        double Reach=-DBL_MAX;
        FBox Combined(ForceInit);
        for(auto* Member:Seats) {
            const FPart& Bay=Rig->Parts.FindChecked(Member);
            Valid&=Bay.Kind==FPart::FallingSpan&&Bay.BearingKnown&&!Bay.Glazing()&&
                Member->IsSimulatingPhysics()&&Member->GetPhysicsLinearVelocity().Z>-190.;
            const FBox Box=Member->Bounds.GetBox();
            Combined+=Box;
            Reach=FMath::Max(Reach,((Box.GetCenter()-Deck.Center)|Out)+(Box.GetExtent()|Out.GetAbs()));
        }
        Valid&=Rig->Parts.Num()==3&&Combined.IsInsideOrOnXY(Deck.Center)&&Reach<0.;
        const bool OffsetHeld=StaysUp(Deck);
        // Move only the first east bay. Now positive reactions at the
        // three head centres balance the same load in both directions.
        Rig->Remove(Seats[0]);
        Seats.RemoveAt(0);
        SeatAt(1.,500.);
        const V Resultant=.3*Seats[0]->GetComponentLocation()+.5*Seats[1]->GetComponentLocation()+
            .2*Seats[2]->GetComponentLocation();
        const bool CentredHeld=StaysUp(Deck);
        UE_LOG(LogTemp,Display,TEXT("Whole deck reach %.3f cm box %d offset %d centred %d miss %.4f cm"),
            Reach,int(Combined.IsInsideOrOnXY(Deck.Center)),int(OffsetHeld),int(CentredHeld),V::Dist2D(Resultant,Deck.Center));
        Valid&=Rig->Parts.Num()==3&&V::Dist2D(Resultant,Deck.Center)<.001&&!OffsetHeld&&CentredHeld;
        for(auto* Member:Seats) Rig->Remove(Member);
        Valid&=Rig->Parts.IsEmpty()&&Rig->Failing.IsEmpty();

        // A diagonal through the web can separate its head from its foot.
        // Leave only one half at the third seat. Neither half reaches both floors.
        FPart Rack=Wall;
        Rack.Kind=FPart::Hanging; Rack.Finish=TEXT("loft1");
        Rack.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
        FStreetTuning Strong=Rig->Tune;
        Strong.BrickBend=4.f;
        bool FoundWeb=false;
        for(int Repeat=0;Repeat<8&&!FoundWeb;++Repeat) {
            // Different fracture seeds, same three-storey texture repeat.
            const V Shift=Up*(940.*Repeat);
            Rack.Center=Wall.Center+Shift;
            const auto Cracked=Rack.SplitBays(Rig->Tune,V::RightVector);
            const auto Intact=Rack.SplitBays(Strong,V::RightVector);
            if(Cracked.Num()!=Intact.Num()+1) continue;
            for(int i=0;i<Intact.Num();++i) {
                const FPart& Web=Intact[i];
                const FPart& Foot=Cracked[i];
                const FPart& Head=Cracked.Last();
                if(Foot.Size.Z>=Rise-60.||Head.Size.Z>=Rise-60.||
                    !FMath::IsNearlyEqual(Web.Area(),Foot.Area()+Head.Area(),.001)) continue;
                FoundWeb=true;
                const double Y=Web.Center.Y-Deck.Center.Y;
                const double Sign=Y<0.?-1.:1.;
                Valid&=Web.Size.Y<670.&&Web.GlazedBays==0;
                Seats.Reset();
                SeatAt(1.,-500.*Sign);
                SeatAt(-1.,100.*Sign);
                // Both full seat boxes miss the line through the load. At
                // the intact web a positive third reaction closes the triangle.
                const V SplitLine(600./1716.,Sign,0.);
                for(auto* Member:Seats) {
                    const FBox Box=Member->Bounds.GetBox();
                    Valid&=((Box.GetCenter()-Load)|SplitLine)+(Box.GetExtent()|SplitLine.GetAbs())<0.;
                }
                const double Share=200./(500.+Sign*Y);
                const V Centre=Seats[0]->GetComponentLocation()*(.5-Share)+
                    Seats[1]->GetComponentLocation()*.5+Web.Center*Share;
                Valid&=Share>0.&&Share<.5&&V::Dist2D(Centre,Deck.Center)<.001;
                for(auto* Cell:{&Web,&Foot,&Head}) {
                    FPart Part=*Cell;
                    Part.Center-=Shift;
                    auto* Body=Rig->Add(Part);
                    Rig->LoseBearing(Body,{});
                    const FBox Box=Body->Bounds.GetBox();
                    const double Toe=Box.Min.Z-(Deck.Center.Z-Rise+.5*Deck.Size.Z);
                    const double Top=Deck.Center.Z-.5*Deck.Size.Z-Box.Max.Z;
                    const bool Whole=Cell==&Web;
                    Valid&=Part.HasWindows()&&Part.Facing.IsEmpty()&&!Part.Glazing()&&Part.Size.Z>=80.&&
                        Body->IsSimulatingPhysics()&&Rig->Parts.Num()==3&&
                        (Cell==&Foot?Top>42.&&Toe<0.:Cell==&Head?Toe>42.&&Top<0.:Toe<0.&&Top<0.);
                    const bool Held=StaysUp(Deck);
                    UE_LOG(LogTemp,Display,TEXT("Racked web whole %d gaps %.2f %.2f held %d"),
                        int(Whole),Toe,Top,int(Held));
                    Valid&=Held==Whole;
                    CheckRing(Whole);
                    Rig->Remove(Body);
                }
                for(auto* Member:Seats) Rig->Remove(Member);
                break;
            }
        }
        Valid&=FoundWeb&&Rig->Parts.IsEmpty()&&Rig->Failing.IsEmpty();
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
    TMap<UPrimitiveComponent*,int32> WireIds,BirdIds;
    int32 RecordIndex=0;
    for(auto& [M,Part]:Parts) {
        if(Part.Finish==TEXT("rubber")) WireIds.Add(M,RecordIndex);
        if(Part.Site==FFauna::Tag&&Part.Kind==FPart::Bird) BirdIds.Add(M,RecordIndex);
        ++RecordIndex;
        FRecord Entry{Part,FBodyState(M)};
        Entry.Sleeping=SettledPieces.Contains(M)||((Part.Kind==FPart::Loose||Part.Kind==FPart::FallingSpan)&&
            M->IsSimulatingPhysics()&&!M->IsAnyRigidBodyAwake());
        if(Entry.Sleeping) Entry.Body.Velocity=Entry.Body.Spin=V::ZeroVector;
        if(const auto* Paired=BrickJoints.Find(M)) Entry.Joint=*Paired;
        Entry.Header(Ar,Magic);
        if(Ar.IsError()||!Entry.MasonryFields(Ar,Magic)) return false;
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
    // Older readers stop after the scout and accept one unknown tag,
    // so the remains precede the hide coat, which must end the payload.
    int32 Fed=0;
    for(const auto& H:Crowd) Fed+=H.Down&&H.Eaten>0.f;
    if(Fed) {
        uint32 Tag=RemainsV1;
        Ar<<Tag<<Fed;
        for(int32 i=0;i<Crowd.Num();++i) if(Crowd[i].Down&&Crowd[i].Eaten>0.f) {
            auto& H=Crowd[i];
            Ar<<i<<H.Eaten<<H.BiteAt<<H.BloodAge<<H.Smears;
        }
    }
    // Street residue also precedes the hide coat.
    if(Filth) Filth->Save(Ar);
    // Crowd temperaments, acts and reinforcements, also before the hide coat.
    SaveCrowd(Ar);
    if(Fauna) {
        Fauna->SaveMeal(Ar);
        Fauna->SaveOpening(Ar,BirdIds);
    }
    // Older readers stop after the scout. Keep the optional deposit
    // inside the same CRC and atomic save, one signed byte per vertex.
    if(Player.Fouled||Rival.Fouled||(Loan>0&&Scout.Fouled)) {
        uint32 Tag=HideCoatV1;
        Ar<<Tag;
        for(auto* G:{&Player,&Rival,&Scout}) {
            if(G==&Scout&&Loan<=0) break;
            int32 Size=G->Fouled?G->SkinFilm.Num():0;
            Ar<<Size;
            TArray<int8> Coat;
            Coat.Reserve(Size);
            for(int i=0;i<Size;++i) Coat.Add(int8(FMath::RoundToInt(127.*G->SkinFilm[i].Y)));
            if(Size) Ar.Serialize(Coat.GetData(),Size);
        }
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
    TMap<int32,UPrimitiveComponent*> WirePieces,BirdPieces;
    const bool CheckMotion=FParse::Param(FCommandLine::Get(),TEXT("StreetRead"));
    int32 MovingRecords=0,SpinningRecords=0,LostRecords=0;
    for(int i=0;i<Count;i++) {
        FRecord Entry;Entry.Header(Ar,Magic);
        if(Ar.IsError()||!Entry.MasonryFields(Ar,Magic)) {Reject();return;}
        FPart& P=Entry.Part;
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
            if(Created&&P.Site==FFauna::Tag&&P.Kind==FPart::Bird) BirdPieces.Add(i,Created);
            if(Created&&P.Kind==FPart::Loose&&P.Finish==TEXT("rubber")&&
               P.BulkDensity>0.&&P.Size.Z>0.&&P.Size.X==P.Size.Y) WirePieces.Add(i,Created);
        }
        if(Entry.Joint&&!Created) {Reject();return;}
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
        if(!CheckBrick037(*this)) {
            ChecksOK=false;
            UE_LOG(LogTemp,Error,TEXT("Mixed 037 brick records lost their independent motion, seat or local damage"));
        } else {
            UE_LOG(LogTemp,Display,TEXT("Mixed 037 brick records restored independent rise and fall, seat and scars, rejected three corrupt records"));
        }
        if(!CheckBrick038(*this)) {
            ChecksOK=false;
            UE_LOG(LogTemp,Error,TEXT("Mixed 038 brick joint changed damage, shape or motion, or accepted corrupt material"));
        } else {
            UE_LOG(LogTemp,Display,TEXT("Mixed 038 brick joint restored one moving body, two faces and a clear opening, rejected six corrupt records"));
        }
        if(!CheckBrick039(*this)) {
            ChecksOK=false;
            UE_LOG(LogTemp,Error,TEXT("A 039 course changed a bed, shape or motion, or accepted an invalid link"));
        } else {
            UE_LOG(LogTemp,Display,TEXT("039 course restored three moving cells, both beds and a clear corner, rejected nine corrupt records"));
        }
        if(!CheckBrickLoop(*this,TEXT(""))||!CheckBrickLoop(*this,TEXT("loft2"))) {
            ChecksOK=false;
            UE_LOG(LogTemp,Error,TEXT("A loop lost a path or its wear, or accepted corrupt material"));
        } else {
            UE_LOG(LogTemp,Display,TEXT("03A rings restored bare and faced brick, four UV crops, four joints and rejected mixed finishes and corrupt paths"));
        }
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
    const int64 PayloadEnd=Bytes.Num()-sizeof(uint32);
    while(Magic>=0x4D42003A&&Ar.Tell()<PayloadEnd) {
        uint32 Tag=0;
        Ar<<Tag;
        if(Tag==RemainsV1) {
            int32 Fed=0;
            Ar<<Fed;
            if(Ar.IsError()||Fed<0||Fed>Crowd.Num()) {Reject();return;}
            for(int32 k=0;k<Fed;++k) {
                int32 i=INDEX_NONE;
                float Eaten=0.f,Age=0.f;
                V Bite;
                int32 Smears=0;
                Ar<<i<<Eaten<<Bite<<Age<<Smears;
                if(Ar.IsError()||!Crowd.IsValidIndex(i)||!Crowd[i].Down||!FMath::IsFinite(Eaten)||Eaten<=0.f||
                   Eaten>FPedestrian::FleshKg+.01f||Bite.ContainsNaN()||Bite.Size()>2.||!FMath::IsFinite(Age)||Age<0.f||
                   Smears<0||Smears>1000) {Reject();return;}
                auto& H=Crowd[i];
                H.Eaten=FMath::Min(Eaten,FPedestrian::FleshKg-H.LostKg());
                H.BiteAt=Bite;H.BloodAge=Age;H.Smears=Smears;
                for(int b=0;b<H.Bones.Num();++b) H.Bones[b]->SetMassOverrideInKg(NAME_None,H.BoneMass(b),true);
            }
            continue;
        }
        if(Tag==FResidue::SaveTag) {
            if(!Filth||!Filth->Load(Ar,PayloadEnd)||Ar.IsError()) {Reject();return;}
            continue;
        }
        if(Tag==CrowdV1) {
            if(!LoadCrowd(Ar,PayloadEnd)||Ar.IsError()) {Reject();return;}
            continue;
        }
        if(Tag==FFauna::OpeningTag) {
            if(!Fauna||!Fauna->LoadOpening(Ar,PayloadEnd,BirdPieces)) {Reject();return;}
            continue;
        }
        if(Tag==FFauna::MealTag) {
            if(!Fauna||!Fauna->LoadMeal(Ar,PayloadEnd)) {Reject();return;}
            continue;
        }
        if(Tag==HideCoatV1) {
            // FormBody resets the film on a change of sculpt. Bind the
            // restored form first and skip deposits for replaced scans.
            Rival.Form=Invasion.Population[Invasion.Active].Form;
            for(auto* G:{&Player,&Rival,&Scout}) {
                if(G==&Scout&&Loan<=0) break;
                int32 Size=0;
                Ar<<Size;
                if(Ar.IsError()||Size<0||Size>PayloadEnd-Ar.Tell()) {Reject();return;}
                if(!Size) continue;
                FormBody(*G);
                if(LoadScan(G->Anatomy)[0].P.Num()!=Size) {Ar.Seek(Ar.Tell()+Size);continue;}
                const auto* Coat=reinterpret_cast<const int8*>(Bytes.GetData()+Ar.Tell());
                G->SkinFilm.SetNumUninitialized(Size);
                for(int i=0;i<Size;++i)
                    G->SkinFilm[i]=FVector2D(0.,FMath::Max(-1.,Coat[i]/127.));
                Ar.Seek(Ar.Tell()+Size);
                G->Fouled=true;
            }
            if(Ar.IsError()||Ar.Tell()!=PayloadEnd) {Reject();return;}
        }
        // A later tag from a newer build: keep what was read.
        break;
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
    if((Stage==Landing||Stage==Feeding)&&Player.Mass>0&&!(Fauna&&Fauna->WaitingForMove())) PlaceOpeningWitness();
    if(Fauna) Fauna->Restored=true;
    UE_LOG(LogTemp,Display,TEXT("Restored %d pieces and %d structural sites"),Count,Changed.Num());
}
