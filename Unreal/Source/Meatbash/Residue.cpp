#include "Residue.h"
#include "Simulation.h"
#include "Async/ParallelFor.h"
#include "Camera/CameraTypes.h"
#include "Components/DecalComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/Texture2D.h"
#include "HAL/IConsoleManager.h"
#include "Kismet/GameplayStatics.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/Compression.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"
#include "UnrealClient.h"

namespace
{
// Debug only: 1 amount/moisture/stain as red/green/blue, 2 powder,
// 3 the residue with no specular or normal of its own, 4 coverage.
TAutoConsoleVariable<int32> CVarResidueDebug(TEXT("meatbash.ResidueDebug"),0,
    TEXT("Residue channel view: 0 off, 1 amount/moisture/stain, 2 powder, 3 unlit-specular, 4 coverage."));
TAutoConsoleVariable<int32> CVarResidueDraw(TEXT("meatbash.ResidueDraw"),1,
    TEXT("Draw residue tiles. Profiling only: the simulation continues when this is 0."));

inline uint32 Mix(uint32 X)
{
    X^=X>>16; X*=0x7feb352du; X^=X>>15; X*=0x846ca68bu; X^=X>>16;
    return X;
}
inline double Hash(int32 X,int32 Y,uint32 Seed)
{
    return Mix(uint32(X)*0x9E3779B1u^Mix(uint32(Y)+0x85ebca6bu+Seed*0xC2B2AE35u))*(1./4294967296.);
}
// Smooth value noise. Inputs in noise cells, output in [0,1].
double Noise(double X,double Y,uint32 Seed)
{
    const double FX=FMath::Floor(X),FY=FMath::Floor(Y);
    const int32 IX=int32(FX),IY=int32(FY);
    double TX=X-FX,TY=Y-FY;
    TX=TX*TX*(3.-2.*TX);TY=TY*TY*(3.-2.*TY);
    const double A=Hash(IX,IY,Seed),B=Hash(IX+1,IY,Seed),C=Hash(IX,IY+1,Seed),D=Hash(IX+1,IY+1,Seed);
    return FMath::Lerp(FMath::Lerp(A,B,TX),FMath::Lerp(C,D,TX),TY);
}
inline uint8 Quant(double Value,double Dither)
{
    return uint8(FMath::Clamp(FMath::FloorToInt(Value*255.+Dither),0,255));
}
constexpr double GroundBand=120.,WallBand=60.;
constexpr double TileBase=200.;
double TileSize(int32 Level) {return TileBase*double(1<<Level);}
// Surface frame for a facing bucket. 0 faces up, 1 faces down and the
// rest are vertical faces in five degree steps of their outward yaw.
void FrameOf(int32 Facing,V& U,V& W,V& N)
{
    if(Facing==0) {U=V(1,0,0);W=V(0,1,0);N=V(0,0,1);return;}
    if(Facing==1) {U=V(1,0,0);W=V(0,-1,0);N=V(0,0,-1);return;}
    const double Yaw=FMath::DegreesToRadians((Facing-2)*5.);
    N=V(FMath::Cos(Yaw),FMath::Sin(Yaw),0.);
    U=V(-FMath::Sin(Yaw),FMath::Cos(Yaw),0.);
    W=V(0,0,1);
}
}

struct FResidue::FTile
{
    uint64 Key=0;
    int32 Facing=0,Level=0;
    FIntVector Cell=FIntVector::ZeroValue;
    bool Glass=false,Anchored=false;
    float Porosity=1.f;
    TWeakObjectPtr<UPrimitiveComponent> Anchor;
    V Centre=V::ZeroVector,U=V(1,0,0),W=V(0,1,0),N=V(0,0,1);
    double Size=TileBase;
    // R amount, G moisture, B stain soaked into the surface, A powder.
    TArray<FColor> Field;
    TArray<uint8> Packed;
    bool PackedCurrent=false;
    uint8 Open[Sky*Sky];
    int32 SkyDone=0;
    double Fresh=-1.e9,Updated=0.,Touched=0.,NextEvolve=0.,Dose=0.;
    int32 MinX=Res,MinY=Res,MaxX=-1,MaxY=-1;
    float Total=0.f,Moist=0.f,Stain=0.f,Wash=0.f,Exposure=0.f;
    FIntPoint Flow=FIntPoint(0,-1);
    bool Upload=false,Retiring=false,Shown=false;
    float Fade=0.f;
    double Seen=0.;
    UTexture2D* Texture=nullptr;
    USceneComponent* Visual=nullptr;
    UMaterialInstanceDynamic* Material=nullptr;
    FTransform LastBase=FTransform::Identity;
    bool Framed=false;
    int32 Debug=0;

    FTile() {FMemory::Memzero(Open,sizeof(Open));}
    FTransform Base() const {
        if(!Anchored) return FTransform::Identity;
        const auto* A=Anchor.Get();
        if(!A) return FTransform::Identity;
        FTransform T=A->GetComponentTransform();
        T.SetScale3D(V::OneVector);
        return T;
    }
    double Depth() const {return Glass?4.:FMath::Max(Facing>1?26.:34.,Size*.11);}
    V Texel(int32 X,int32 Y) const {
        return Centre+U*((X+.5)/Res*Size-.5*Size)+W*((Y+.5)/Res*Size-.5*Size);
    }
    void Grow(int32 X0,int32 Y0,int32 X1,int32 Y1) {
        MinX=FMath::Min(MinX,X0);MinY=FMath::Min(MinY,Y0);
        MaxX=FMath::Max(MaxX,X1);MaxY=FMath::Max(MaxY,Y1);
    }
    bool Empty() const {return MaxX<MinX;}
    bool Unpack() {
        if(!Field.IsEmpty()) return true;
        Field.SetNumZeroed(Res*Res);
        if(Packed.IsEmpty()) return true;
        if(!FCompression::UncompressMemory(NAME_Oodle,Field.GetData(),Res*Res*sizeof(FColor),Packed.GetData(),Packed.Num())) {
            FMemory::Memzero(Field.GetData(),Res*Res*sizeof(FColor));
            return false;
        }
        return true;
    }
    void Pack(bool Release) {
        if(Field.IsEmpty()) return;
        if(!PackedCurrent) {
            const int32 Raw=Res*Res*sizeof(FColor);
            int32 Bound=FCompression::CompressMemoryBound(NAME_Oodle,Raw);
            Packed.SetNumUninitialized(Bound);
            if(FCompression::CompressMemory(NAME_Oodle,Packed.GetData(),Bound,Field.GetData(),Raw)) Packed.SetNum(Bound);
            else Packed.Reset();
            PackedCurrent=true;
        }
        if(Release&&!Packed.IsEmpty()) Field.Empty();
    }
};

struct FResidue::FTrail
{
    FCreature* G=nullptr;
    // Liquid carried on the surfaces that touch the street: blood, serum,
    // fat and slime. Raw flesh never dries out completely.
    double Load=.35;
    double Blood=0.,Dust=0.,NextSurvey=0.,Feeding=-1.,NextSlick=0.,NextBrush=0.,NextDrip=0.;
    float LastMass=-1.f;
    int32 LastWounds=-1;
    struct FContact {
        int32 Index;
        V Point,Normal;
        TWeakObjectPtr<UPrimitiveComponent> Floor;
    };
    TArray<FContact,TInlineAllocator<8>> Feet,Paws,Sides;
    bool Belly=false;
    V LastBelly=V::ZeroVector;
    TWeakObjectPtr<UPrimitiveComponent> BellyFloor;
    uint32 Seed=1;
};

FResidue::FResidue(FStreet& InStreet):S(InStreet)
{
    Route=FParse::Param(FCommandLine::Get(),TEXT("StreetResidue"));
    // Profiling only: paint a long rampage's worth of deposits at once.
    FParse::Value(FCommandLine::Get(),TEXT("ResidueRampage="),Rampage);
    // Test takes only: review the residue another scripted take leaves.
    FParse::Value(FCommandLine::Get(),TEXT("ResidueReview="),ReviewAt);
    // Profiling only: the same take with the residue hidden.
    if(FParse::Param(FCommandLine::Get(),TEXT("ResidueHidden"))) CVarResidueDraw->Set(0);
    {int32 Debug=0;if(FParse::Value(FCommandLine::Get(),TEXT("ResidueDebug="),Debug)) CVarResidueDebug->Set(Debug);}
    // Load the materials while the street loads, not on the first step.
    if(S.Pawn) Setup();
}
FResidue::~FResidue()
{
    for(auto& T:Tiles) if(T) Hide(*T);
}

bool FResidue::Setup()
{
    if(Ready) return true;
    if(Warned) return false;
    DecalMaterial=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Street/ResidueDecal"));
    FilmMaterial=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Street/ResidueFilm"));
    Plane=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Plane.Plane"));
    if(!DecalMaterial||!FilmMaterial||!Plane) {
        Warned=true;
        UE_LOG(LogTemp,Warning,TEXT("Residue materials missing. Run Tools/Art.ps1 -ImportOnly to build /Game/Street/ResidueDecal and ResidueFilm. Deposits are kept but not drawn."));
        return false;
    }
    S.Pawn->Assets.AddUnique(DecalMaterial);
    S.Pawn->Assets.AddUnique(FilmMaterial);
    S.Pawn->Assets.AddUnique(Plane);
    Ready=true;
    return true;
}

void FResidue::Classify(UPrimitiveComponent* Surface,V At,V Normal,int32& Facing,float& Porosity,bool& Glass,bool& Anchored) const
{
    if(Normal.Z>.62) Facing=0;
    else if(Normal.Z<-.62) Facing=1;
    else {
        const double Yaw=FMath::RadiansToDegrees(FMath::Atan2(Normal.Y,Normal.X));
        Facing=2+(FMath::RoundToInt(Yaw/5.)%72+72)%72;
    }
    Glass=false;Anchored=false;Porosity=.6f;
    if(!Surface) return;
    const auto* Part=S.Parts.Find(Surface);
    if(Part&&Part->Glazing()) Glass=true;
    else if(Facing>1) {
        // A pane is often one section of a facade mesh. Ask the face once
        // per 40 cm cell of each surface; complex traces are not cheap.
        const FIntVector Cell(FMath::FloorToInt(At.X/40.),FMath::FloorToInt(At.Y/40.),FMath::FloorToInt(At.Z/40.));
        const int64 Packet[4]={int64(UPTRINT(Surface)),Cell.X,Cell.Y,Cell.Z};
        const uint64 Key=CityHash64(reinterpret_cast<const char*>(Packet),sizeof(Packet));
        if(const bool* Known=Panes.Find(Key)) Glass=*Known;
        else {
        const double ClassifyStart=FPlatformTime::Seconds();
        FHitResult Face;
        FCollisionQueryParams Params(SCENE_QUERY_STAT(ResidueFace),true);
        Params.bReturnFaceIndex=true;
        // A world trace uses the broadphase; tracing the component itself
        // walks every instance of an instanced facade batch.
        Params.bTraceComplex=true;
        for(const FCreature* G:{&S.Player,&S.Rival,&S.Scout})
            for(const UPrimitiveComponent* C:{(UPrimitiveComponent*)G->Body,(UPrimitiveComponent*)G->Hide,(UPrimitiveComponent*)G->Legs,(UPrimitiveComponent*)G->Tendon})
                if(C) Params.AddIgnoredComponent(C);
        if(S.World->LineTraceSingleByChannel(Face,At+Normal*6.,At-Normal*6.,ECC_Visibility,Params)&&
           Face.GetComponent()==Surface&&Face.FaceIndex>=0) {
            int32 Section=0;
            if(const auto* Finish=Surface->GetMaterialFromCollisionFaceIndex(Face.FaceIndex,Section)) {
                const EBlendMode Blend=Finish->GetBlendMode();
                Glass=Blend==BLEND_Translucent||Blend==BLEND_Additive||Blend==BLEND_Modulate;
            }
        }
        Panes.Add(Key,Glass);
        FaceSpent+=FPlatformTime::Seconds()-ClassifyStart;
        }
    }
    const bool Moving=Surface->Mobility==EComponentMobility::Movable||Surface->IsSimulatingPhysics();
    Anchored=Moving&&Surface!=S.Asphalt&&!S.Buildings.Contains(Surface);
    if(Glass) Porosity=.05f;
    else if(Surface==S.Asphalt) Porosity=1.f;
    else if(S.IsPavement(Surface)) Porosity=.88f;
    else if(S.Coachwork.Contains(Surface)) Porosity=.18f;
    else if(S.Buildings.Contains(Surface)) Porosity=.95f;
    else if(Part) Porosity=Part->Masonry()?.95f:Part->Kind==FPart::Timber?.9f:.45f;
}

FResidue::FTile* FResidue::TileFor(V At,int32 Facing,uint64 Key,const FTransform& Base,int32 Level)
{
    if(const int32* Found=Lookup.Find(Key)) return Tiles[*Found].Get();
    auto Tile=MakeUnique<FTile>();
    FTile& T=*Tile;
    T.Key=Key;T.Facing=Facing;T.Level=Level;T.Size=TileSize(Level);
    FrameOf(Facing,T.U,T.W,T.N);
    const double PU=At|T.U,PW=At|T.W;
    T.Cell=FIntVector(FMath::FloorToInt(PU/T.Size),FMath::FloorToInt(PW/T.Size),0);
    T.Centre=T.U*((T.Cell.X+.5)*T.Size)+T.W*((T.Cell.Y+.5)*T.Size)+T.N*(At|T.N);
    T.Field.SetNumZeroed(Res*Res);
    T.Updated=T.Touched=Clock;T.NextEvolve=Clock+.5;T.Dose=RainDose;
    if(Facing>1) T.Flow=FIntPoint(0,-1);
    else {
        // Water on the street runs toward the gutter and the low spots of
        // the bed. Follow the same bed the rain film uses.
        const V C=Base.TransformPositionNoScale(T.Centre);
        const double DX=S.BedDepth(C+V(60,0,0))-S.BedDepth(C-V(60,0,0));
        const double DY=S.BedDepth(C+V(0,60,0))-S.BedDepth(C-V(0,60,0));
        FVector2D Down((V(DX,DY,0)|T.U),(V(DX,DY,0)|T.W));
        if(Down.SizeSquared()<1.e-8) Down=FVector2D(Hash(T.Cell.X,T.Cell.Y,11)-.5,Hash(T.Cell.X,T.Cell.Y,12)-.5);
        Down.Normalize();
        T.Flow=FIntPoint(FMath::RoundToInt(Down.X*1.2),FMath::RoundToInt(Down.Y*1.2));
        if(T.Flow==FIntPoint::ZeroValue) T.Flow=FIntPoint(Down.X>0?1:-1,0);
    }
    const int32 Index=Tiles.Add(MoveTemp(Tile));
    Lookup.Add(Key,Index);
    return Tiles[Index].Get();
}

static double ShapeAt(FResidue::EShape Shape,double X,double Y,double R,double L,double Coarse,double Fine,uint32 Seed)
{
    using EShape=FResidue::EShape;
    switch(Shape) {
    case EShape::Pad:
    case EShape::Palm: {
        // A fleshy sole: a broad heel pad and short digits, pressed so
        // hard that the fibres of the muscle print across it.
        // Every contact differs: the heel lands where the weight fell, a
        // digit may not touch, and a moving foot skids forward before it
        // grips. Weight sets the amount, so the heel carries most of it.
        const bool Hand=Shape==EShape::Palm;
        auto J=[&](int32 K){return Hash(K,K*7+3,Seed)-.5;};
        // A hand keeps its outline: fingers and thumb must read on a wall.
        const double WX=X+(Coarse-.5)*(Hand?.12:.34)*R,WY=Y+(Coarse-.5)*(Hand?.08:.2)*R+(Fine-.5)*.06*R;
        const double HX=(WX+(.1+.12*J(1))*R)/((.6+.16*J(2))*R),HY=(WY-.1*J(3)*R)/((.5+.14*J(4))*R);
        const double Heel=1.-(HX*HX+HY*HY);
        double Best=Heel,Weight=Heel>0.?1.:.5;
        const int32 Digits=Hand?4:3;
        const int32 Missing=Hash(Digits,9,Seed)<.3?int32(Hash(Digits,11,Seed)*Digits):-1;
        for(int32 D=0;D<Digits;D++) {
            if(D==Missing) continue;
            const double T=D/(Digits-1.)-.5;
            const double CY=(T*(Hand?1.2:.98)+.12*J(20+D))*R;
            const double CX=((Hand?.82:.66)-(Hand?.44:.16)*FMath::Abs(T)+.14*J(30+D))*R;
            const double RX=((Hand?.42:.22)+.08*J(40+D))*R,RY=((Hand?.105:.17)+(Hand?.02:.05)*J(50+D))*R;
            const double DX=(WX-CX)/RX,DY=(WY-CY)/RY;
            const double Toe=1.-(DX*DX+DY*DY);
            if(Toe>Best) {Best=Toe;Weight=.5+.2*J(60+D);}
        }
        if(Hand) {
            // The thumb, splayed off one side of the heel.
            const double Side=Hash(5,13,Seed)<.5?-1.:1.;
            const double TX=WX-.18*R,TY=WY-Side*.62*R;
            const double CA=.77,SA=.64*Side;
            const double AX=(TX*CA+TY*SA)/(.34*R),AY=(-TX*SA+TY*CA)/(.12*R);
            const double Thumb=1.-(AX*AX+AY*AY);
            if(Thumb>Best) {Best=Thumb;Weight=.6;}
        }
        // Skid: a streaked tongue pushed ahead of the heel.
        const double Skid=(.25+.6*(J(70)+.5))*R;
        if(!Hand&&WX>-.1*R&&WX<Skid+.5*R) {
            const double Along=FMath::Clamp((WX+.1*R)/(Skid+.6*R),0.,1.);
            const double Tongue=1.-FMath::Abs(WY-.15*J(71)*R)/((.42-.3*Along)*R);
            if(Tongue>Best) {Best=Tongue;Weight=.55*(1.-.6*Along);}
        }
        // Broken rim: big bites from the coarse noise, fine tearing at the edge.
        const double Edge=Best+(Coarse-.5)*(Hand?.3:.75)+(Fine-.5)*(Hand?.3:.5);
        if(Edge<=0.) return 0.;
        const double Lane=Noise(WY/(R*.055)+Seed%61,WX/(R*1.4),Seed+9u);
        const double Fibre=.55+.45*Lane;
        return FMath::SmoothStep(0.,.35,Edge)*Fibre*Weight;
    }
    case EShape::Drag:
    case EShape::Belly: {
        const double T=L>0.?FMath::Clamp(X/L,0.,1.):0.;
        // A long thin wipe that narrows and runs dry toward its end.
        const double Width=R*(Shape==EShape::Belly?.9:.55)*(1.-.45*T)*(.78+.44*Coarse);
        const double Beyond=X<0.?-X*1.6:X>L?(X-L)*.7:0.;
        const double D=FMath::Sqrt(Beyond*Beyond+Y*Y);
        const double Edge=1.-D/Width+(Fine-.5)*.4+(Coarse-.5)*.3;
        if(Edge<=0.) return 0.;
        // Fibre streaks follow the direction of travel; lanes break up as
        // the wipe runs dry, leaving separate scratches at the tail.
        const double Lane=Noise(Y/(R*.06)+Seed%97,X/(R*2.6),Seed);
        const double Broad=Noise(Y/(R*.3)+Seed%89,X/(R*3.),Seed+3u);
        const double Streak=FMath::SmoothStep(.1+.3*T,.9,.6*Lane+.4*Broad);
        return FMath::SmoothStep(0.,.3,Edge)*(.3+.7*Streak)*(1.-.55*T);
    }
    case EShape::Slick: {
        const double D=FMath::Sqrt(X*X+Y*Y)/R;
        const double Edge=1.-D+(Coarse-.5)*.7+(Fine-.5)*.3;
        return Edge>0.?FMath::SmoothStep(0.,.5,Edge):0.;
    }
    case EShape::Drop: {
        const double D=FMath::Sqrt(X*X+Y*Y)/R;
        const double Edge=1.-D+(Fine-.5)*.25;
        return Edge>0.?FMath::SmoothStep(0.,.3,Edge):0.;
    }
    case EShape::Run: {
        if(X<-R||X>L+R) return 0.;
        const double T=L>0.?FMath::Clamp(X/L,0.,1.):0.;
        const double Wobble=Y-R*.45*FMath::Sin(X/(R*1.7)+(Seed%13))*T;
        const double Width=R*(.3+.22*Coarse)*(1.-.45*T);
        double Edge=1.-FMath::Abs(Wobble)/Width;
        if(X<0.) Edge=FMath::Min(Edge,1.+X/R);
        const double Bead=1.-FMath::Sqrt(FMath::Square(X-L)+Wobble*Wobble)/(R*.5);
        Edge=FMath::Max(Edge,Bead)+(Fine-.5)*.2;
        return Edge>0.?FMath::SmoothStep(0.,.3,Edge)*(1.-.35*T):0.;
    }
    }
    return 0.;
}

double FResidue::Paint(const FStamp& Stamp)
{
    if(Stamp.Amount<=0.||Stamp.Radius<=0.) return 0.;
    int32 Facing;float Porosity;bool Glass,Anchored;
    Classify(Stamp.Surface,Stamp.At,Stamp.Normal,Facing,Porosity,Glass,Anchored);
    FTransform Base=FTransform::Identity;
    if(Anchored) {
        Base=Stamp.Surface->GetComponentTransform();
        Base.SetScale3D(V::OneVector);
    }
    const V At=Base.InverseTransformPositionNoScale(Stamp.At);
    V U,W,N;
    FrameOf(Facing,U,W,N);
    const V Along=Base.InverseTransformVectorNoScale(Stamp.Along);
    V A=V::VectorPlaneProject(Along,N).GetSafeNormal();
    if(A.IsNearlyZero()) A=U;
    const V B=N^A;
    const double R=Stamp.Radius,L=FMath::Max(0.,Stamp.Length);
    const int32 Level=FMath::Clamp(Stamp.Level,0,4);
    const double Size=TileSize(Level);
    double MinU=DBL_MAX,MaxU=-DBL_MAX,MinW=DBL_MAX,MaxW=-DBL_MAX;
    for(double X:{-1.4*R,L+1.4*R}) for(double Y:{-1.4*R,1.4*R}) {
        const V P=At+A*X+B*Y;
        MinU=FMath::Min(MinU,P|U);MaxU=FMath::Max(MaxU,P|U);
        MinW=FMath::Min(MinW,P|W);MaxW=FMath::Max(MaxW,P|W);
    }
    const int32 Band=FMath::FloorToInt((At|N)/(Facing>1?WallBand:GroundBand));
    const int64 Owner=Anchored?int64(UPTRINT(Stamp.Surface)):0;
    auto KeyOf=[&](int32 CU,int32 CW) {
        const int64 Packet[7]={Owner,Facing,Level,CU,CW,Band,Glass?1:0};
        return CityHash64(reinterpret_cast<const char*>(Packet),sizeof(Packet));
    };
    double Before=0.;
    const int32 CU0=FMath::FloorToInt(MinU/Size),CU1=FMath::FloorToInt(MaxU/Size);
    const int32 CW0=FMath::FloorToInt(MinW/Size),CW1=FMath::FloorToInt(MaxW/Size);
    if((CU1-CU0+1)*(CW1-CW0+1)>9) return 0.;
    for(int32 CU=CU0;CU<=CU1;++CU) for(int32 CW=CW0;CW<=CW1;++CW) {
        const V Seat=U*((CU+.5)*Size)+W*((CW+.5)*Size)+N*(At|N);
        FTile* T=TileFor(Seat,Facing,KeyOf(CU,CW),Base,Level);
        if(!T) continue;
        if(T->Retiring) {T->Retiring=false;T->Fade=0.f;}
        T->Glass=Glass;T->Porosity=Porosity;
        if(Anchored&&!T->Anchored) {T->Anchored=true;T->Anchor=Stamp.Surface;}
        if(!T->Unpack()) UE_LOG(LogTemp,Warning,TEXT("Residue tile %llx could not be restored"),T->Key);
        const double Texel=T->Size/Res;
        const double LU=(MinU-(T->Centre|U))/T->Size+.5,HU=(MaxU-(T->Centre|U))/T->Size+.5;
        const double LW=(MinW-(T->Centre|W))/T->Size+.5,HW=(MaxW-(T->Centre|W))/T->Size+.5;
        const int32 X0=FMath::Clamp(FMath::FloorToInt(LU*Res),0,Res-1),X1=FMath::Clamp(FMath::CeilToInt(HU*Res),0,Res-1);
        const int32 Y0=FMath::Clamp(FMath::FloorToInt(LW*Res),0,Res-1),Y1=FMath::Clamp(FMath::CeilToInt(HW*Res),0,Res-1);
        if(X0>X1||Y0>Y1) continue;
        {
            const V Local=At-T->Centre;
            const int32 CX=FMath::Clamp(FMath::FloorToInt(((Local|U)/T->Size+.5)*Res),0,Res-1);
            const int32 CY=FMath::Clamp(FMath::FloorToInt(((Local|W)/T->Size+.5)*Res),0,Res-1);
            if(FMath::Abs((Local|U))<=.5*T->Size&&FMath::Abs((Local|W))<=.5*T->Size)
                Before=FMath::Max(Before,T->Field[CY*Res+CX].R/255.*(T->Field[CY*Res+CX].G/255.));
        }
        bool Touched=false;
        for(int32 Y=Y0;Y<=Y1;++Y) for(int32 X=X0;X<=X1;++X) {
            const V P=T->Texel(X,Y);
            const V D=P-At;
            const double SX=D|A,SY=D|B;
            // Noise in surface coordinates, so neighbouring tiles agree.
            const double PU=P|U,PW=P|W;
            const double Coarse=Noise(PU/(R*.55+2.),PW/(R*.55+2.),Stamp.Seed);
            const double Fine=Noise(PU/(Texel*2.2),PW/(Texel*2.2),Stamp.Seed+5u);
            const double F=ShapeAt(Stamp.Shape,SX,SY,R,L,Coarse,Fine,Stamp.Seed);
            if(F<=.002) continue;
            FColor& C=T->Field[Y*Res+X];
            const double Old=C.R/255.,Wet=C.G/255.,Paste=C.A/255.;
            const double Add=Stamp.Amount*F;
            const double Amount=FMath::Min(1.,Old+Add*(1.-.5*Old));
            const double Moisture=FMath::Max(Wet,FMath::Lerp(Wet,Stamp.Moisture,FMath::Min(1.,F*1.6)));
            const double Powder=Amount>0.?FMath::Lerp(Paste,Stamp.Paste,(Amount-Old)/Amount):Paste;
            const double Dither=Hash(X,Y,Stamp.Seed*31u+17u);
            C.R=Quant(Amount,Dither);C.G=Quant(Moisture,Dither);C.A=Quant(Powder,Dither);
            Touched=true;
            T->Grow(X,Y,X,Y);
        }
        if(Touched) {
            T->Fresh=T->Touched=Clock;
            T->Upload=true;T->PackedCurrent=false;
            T->NextEvolve=FMath::Min(T->NextEvolve,Clock+.5);
        }
    }
    ++Stamps;
    return Before;
}

double FResidue::Sample(V At,V Normal,UPrimitiveComponent* Surface) const
{
    int32 Facing;float Porosity;bool Glass,Anchored;
    Classify(Surface,At,Normal,Facing,Porosity,Glass,Anchored);
    double Best=0.;
    for(const auto& T:Tiles) {
        if(T->Facing!=Facing||T->Field.IsEmpty()) continue;
        const V Local=T->Base().InverseTransformPositionNoScale(At)-T->Centre;
        if(FMath::Abs(Local|T->U)>.5*T->Size||FMath::Abs(Local|T->W)>.5*T->Size||FMath::Abs(Local|T->N)>T->Depth()) continue;
        const int32 X=FMath::Clamp(FMath::FloorToInt(((Local|T->U)/T->Size+.5)*Res),0,Res-1);
        const int32 Y=FMath::Clamp(FMath::FloorToInt(((Local|T->W)/T->Size+.5)*Res),0,Res-1);
        Best=FMath::Max(Best,T->Field[Y*Res+X].R/255.);
    }
    return Best;
}

// Drying, rain, run-off and staining. Runs on worker threads with inputs
// gathered on the game thread.
void FResidue::Evolve(FTile& T,double Dt)
{
    if(T.Field.IsEmpty()||T.Empty()||Dt<=0.) return;
    const auto& Tune=S.Tune;
    const double Rain=FMath::Max(0.,(RainDose-T.Dose)/Dt);
    const double DryTime=FMath::Max(5.,double(Tune.ResidueDrying))*(.7+.6*S.Wet);
    const double WashK=.02*Tune.ResidueWash;
    const double StainK=Tune.ResidueStain/260.;
    const double Wall=T.Facing>1?.55:T.Facing==1?0.:1.;
    const uint32 Seed=Mix(uint32(T.Key)^uint32(Clock*7.));
    const int32 X0=FMath::Max(0,T.MinX-1),X1=FMath::Min(Res-1,T.MaxX+1);
    const int32 Y0=FMath::Max(0,T.MinY-1),Y1=FMath::Min(Res-1,T.MaxY+1);
    TArray<float,TInlineAllocator<1>> Carry;
    const bool Running=(Rain>.005||T.Wash>0.f)||(T.Facing>1&&T.Moist>0.f);
    if(Running) Carry.SetNumZeroed(Res*Res);
    float Total=0.f,Moist=0.f,Stain=0.f;
    int32 NX0=Res,NY0=Res,NX1=-1,NY1=-1;
    for(int32 Y=Y0;Y<=Y1;++Y) for(int32 X=X0;X<=X1;++X) {
        FColor& C=T.Field[Y*Res+X];
        if(!C.R&&!C.G&&!C.B&&!C.A) continue;
        double A=C.R/255.,M=C.G/255.,St=C.B/255.,P=C.A/255.;
        const double Opening=(T.SkyDone>=Sky*Sky?T.Open[(Y*Sky/Res)*Sky+X*Sky/Res]/255.:0.)*Wall;
        const double Water=Rain*Opening+T.Wash;
        if(Water>.005) M+=(1.-M)*FMath::Min(1.,Water*Dt*.9);
        else M=FMath::Max(0.,M-Dt/DryTime*(1.25-.7*A));
        if(A>0.) {
            // Pigment soaks into porous surfaces while the deposit is wet.
            // Thin films barely mark; a standing pool soaks in deep.
            St=FMath::Min(FMath::Max(St,.6*double(T.Porosity)),St+A*A*1.6*T.Porosity*StainK*Dt*(.12+.88*M));
            if(Water>.005) {
                // Water finds channels: smooth over a few centimetres, not per texel.
                const double Uneven=.35+1.3*Noise(X*.19,Y*.19,uint32(T.Key));
                const double Lost=A*FMath::Min(1.,Water*Dt*WashK*(.3+.7*M)*Uneven);
                A-=Lost;
                P=FMath::Max(0.,P-Lost*.5);
                St=FMath::Min(1.,St+Lost*A*T.Porosity*.3*Tune.ResidueStain);
                if(Running) Carry[Y*Res+X]+=float(Lost*.3);
            } else if(T.Facing>1&&M>.55&&A>.42&&Running) {
                // Fresh, thick residue sags down a wall in a few runs.
                const double Column=Hash(X,7,uint32(T.Key>>8));
                const double Sag=(A-.38)*FMath::Min(1.,Dt*.4)*(Column>.62?1.:.08);
                A-=Sag;
                Carry[Y*Res+X]+=float(Sag);
            }
        }
        const double Dither=Hash(X,Y,Seed);
        C.R=Quant(A,Dither);C.G=Quant(A>.003||St>.003?M:0.,Dither);C.B=Quant(St,Dither);C.A=Quant(P,Dither);
        if(C.R||C.B) {NX0=FMath::Min(NX0,X);NY0=FMath::Min(NY0,Y);NX1=FMath::Max(NX1,X);NY1=FMath::Max(NY1,Y);}
        Total+=C.R/255.f;Moist+=(C.R/255.f)*(C.G/255.f);Stain+=C.B/255.f;
    }
    if(Running) {
        // Washed residue runs down a wall or along the fall of the street.
        // It leaves a thin pink track and eventually leaves the tile.
        // Only the window that holds moving water is visited; it spreads by
        // the flow and one texel of veer per pass.
        const int32 Steps=FMath::Clamp(FMath::RoundToInt(Dt*3.),1,4);
        // The street drains to the gutter along the kerb: the same road
        // section as the asphalt material and BedDepth. Water slows there
        // and drops what it carries into the joint and the channel.
        const bool Street=T.Facing==0&&!T.Anchored;
        const V Corner=T.Centre-T.U*(.5*T.Size)-T.W*(.5*T.Size);
        auto Sump=[&](int32 X,int32 Y) {
            if(!Street) return 0.;
            const V P=Corner+T.U*((X+.5)*T.Size/Res)+T.W*((Y+.5)*T.Size/Res);
            auto Off=[](double C){return FMath::Abs(C-FMath::RoundToDouble(C/CityBlockCm)*CityBlockCm);};
            const double Across=FMath::Min(Off(P.X),Off(P.Y));
            return FMath::SmoothStep(470.,560.,Across)*(1.-FMath::SmoothStep(592.,628.,Across));
        };
        int32 WX0=X0,WX1=X1,WY0=Y0,WY1=Y1;
        TArray<float,TInlineAllocator<1>> Next;
        for(int32 Pass=0;Pass<Steps;++Pass) {
            Next.SetNumZeroed(Res*Res);
            const int32 SX0=WX0,SX1=WX1,SY0=WY0,SY1=WY1;
            WX0=FMath::Clamp(SX0+FMath::Min(0,T.Flow.X)-1,0,Res-1);WX1=FMath::Clamp(SX1+FMath::Max(0,T.Flow.X)+1,0,Res-1);
            WY0=FMath::Clamp(SY0+FMath::Min(0,T.Flow.Y),0,Res-1);WY1=FMath::Clamp(SY1+FMath::Max(0,T.Flow.Y),0,Res-1);
            for(int32 Y=SY0;Y<=SY1;++Y) for(int32 X=SX0;X<=SX1;++X) {
                const float Moving=Carry[Y*Res+X];
                if(Moving<=.0002f) continue;
                int32 TX=X+T.Flow.X,TY=Y+T.Flow.Y;
                // Veer toward the wetter channel beside the path.
                const double L=Noise((TX-1)*.23,TY*.23,uint32(T.Key>>4)),Rt=Noise((TX+1)*.23,TY*.23,uint32(T.Key>>4));
                if(FMath::Abs(L-Rt)>.08) TX+=L>Rt?-1:1;
                else if(Hash(X,Y+Pass*131,Seed)<.1) TX+=(X&1)?1:-1;
                if(TX<0||TX>=Res||TY<0||TY>=Res) continue;
                FColor& C=T.Field[TY*Res+TX];
                // Water gathers into a few channels; most of it leaves
                // the tile. Deposits thin out toward the tile border so a
                // stream never ends on a straight line.
                const double Channel=Noise(TX*.23,TY*.23,uint32(T.Key>>4));
                const float Edge=float(FMath::Clamp(FMath::Min(FMath::Min(TX,Res-1-TX),FMath::Min(TY,Res-1-TY))/10.,0.,1.));
                const float Gutter=float(Sump(TX,TY));
                const float Keep=Moving*(.12f*float(FMath::SmoothStep(.45,.75,Channel))*Edge+.45f*Gutter);
                C.R=uint8(FMath::Min(255,C.R+FMath::RoundToInt(Keep*(255.f-130.f*Gutter))));
                C.G=uint8(FMath::Max<int32>(C.G,Keep>.002f?200:C.G));
                C.B=uint8(FMath::Min(255,C.B+FMath::RoundToInt(Keep*T.Porosity*(60.f+140.f*Gutter))));
                Next[TY*Res+TX]+=Moving-Keep;
                NX0=FMath::Min(NX0,TX);NY0=FMath::Min(NY0,TY);NX1=FMath::Max(NX1,TX);NY1=FMath::Max(NY1,TY);
            }
            Swap(Carry,Next);
        }
    }
    T.MinX=NX0;T.MinY=NY0;T.MaxX=NX1;T.MaxY=NY1;
    T.Total=Total;T.Moist=Moist;T.Stain=Stain;
    T.Dose=RainDose;T.Updated=Clock;
    T.Upload=true;T.PackedCurrent=false;
}

void FResidue::ShelterStep()
{
    if(Tiles.IsEmpty()) return;
    // Open sky along the falling rain. Wind slants it. Walls only take
    // the water that runs down them from above.
    FCollisionQueryParams Params(SCENE_QUERY_STAT(ResidueSky),false);
    for(auto* G:{&S.Player,&S.Rival,&S.Scout}) {
        if(G->Body) Params.AddIgnoredComponent(G->Body);
        if(G->Hide) Params.AddIgnoredComponent(G->Hide);
        if(G->Legs) Params.AddIgnoredComponent(G->Legs);
    }
    int32 Budget=32;
    const V Focus=S.Player.Body?S.Player.Pos():S.Camera;
    // Nearest unfinished tile first.
    FTile* Best=nullptr;double Near=DBL_MAX;
    for(const auto& T:Tiles) if(T->SkyDone<Sky*Sky) {
        const double D=V::DistSquared(T->Base().TransformPositionNoScale(T->Centre),Focus);
        if(D<Near) {Near=D;Best=T.Get();}
    }
    while(Best&&Budget-->0) {
        FTile& T=*Best;
        const int32 Cell=T.SkyDone;
        const int32 CX=Cell%Sky,CY=Cell/Sky;
        const FTransform Base=T.Base();
        const V Local=T.Centre+T.U*((CX+.5)/Sky*T.Size-.5*T.Size)+T.W*((CY+.5)/Sky*T.Size-.5*T.Size);
        const V P=Base.TransformPositionNoScale(Local)+Base.TransformVectorNoScale(T.N)*(T.Facing>1?9.:4.);
        // Ground shares the street's one rain query with the blood stains,
        // so a patch and the stain under it agree on what the rain reaches.
        FHitResult Cover;
        const bool Covered=T.Facing==1||(T.Facing>1?S.World->LineTraceSingleByChannel(Cover,P,P+Up*3200.,ECC_Visibility,Params):!S.OpenToRain(P,0.));
        T.Open[Cell]=Covered?0:255;
        if(++T.SkyDone>=Sky*Sky) {
            int32 Sum=0;
            for(uint8 O:T.Open) Sum+=O;
            T.Exposure=Sum/(255.f*Sky*Sky);
            break;
        }
    }
}

void FResidue::Show(FTile& T)
{
    if(!Ready||T.Visual||!FApp::CanEverRender()) return;
    if(!T.Unpack()) return;
    T.Texture=UTexture2D::CreateTransient(Res,Res,PF_B8G8R8A8);
    if(!T.Texture) return;
    T.Texture->SRGB=false;
    T.Texture->Filter=TF_Bilinear;
    T.Texture->AddressX=T.Texture->AddressY=TA_Clamp;
    T.Texture->NeverStream=true;
    // Register the decal with a populated mip. Newly visible footprints
    // can otherwise show uninitialised pixels while waiting in the dirty
    // tile queue, especially on a wet street.
    auto& Mip=T.Texture->GetPlatformData()->Mips[0].BulkData;
    FMemory::Memcpy(Mip.Lock(LOCK_READ_WRITE),T.Field.GetData(),Res*Res*sizeof(FColor));
    Mip.Unlock();
    T.Texture->UpdateResource();
    T.Material=UMaterialInstanceDynamic::Create(T.Glass?FilmMaterial:DecalMaterial,S.Pawn);
    T.Material->SetTextureParameterValue(TEXT("Field"),T.Texture);
    T.Material->SetScalarParameterValue(TEXT("Porosity"),T.Porosity);
    T.Material->SetScalarParameterValue(TEXT("Depth"),float(T.Depth()));
    const FTransform Base=T.Base();
    const V Centre=Base.TransformPositionNoScale(T.Centre);
    const V N=Base.TransformVectorNoScale(T.N),U=Base.TransformVectorNoScale(T.U);
    if(T.Glass) {
        auto* Film=NewObject<UStaticMeshComponent>(S.Pawn);
        Film->SetStaticMesh(Plane);
        Film->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Film->SetCastShadow(false);
        Film->SetReceivesDecals(false);
        Film->SetMaterial(0,T.Material);
        Film->TranslucencySortPriority=2;
        Film->SetWorldTransform(FTransform(FRotationMatrix::MakeFromZX(N,U).Rotator(),Centre+N*.35,V(T.Size/100.)));
        T.Visual=Film;
    } else {
        auto* Decal=NewObject<UDecalComponent>(S.Pawn);
        Decal->SetDecalMaterial(T.Material);
        Decal->DecalSize=V(T.Depth(),.5*T.Size,.5*T.Size);
        Decal->SortOrder=-4;
        Decal->SetFadeScreenSize(.0012f);
        Decal->SetWorldLocationAndRotation(Centre,FRotationMatrix::MakeFromXY(-N,U).Rotator());
        T.Visual=Decal;
    }
    if(T.Anchored&&T.Anchor.IsValid()) T.Visual->AttachToComponent(T.Anchor.Get(),FAttachmentTransformRules::KeepWorldTransform);
    T.Visual->SetVisibility(CVarResidueDraw.GetValueOnGameThread()!=0);
    T.Visual->RegisterComponent();
    T.Framed=false;
    T.Debug=0;
    T.Upload=false;
    T.Shown=true;
}

void FResidue::Hide(FTile& T)
{
    if(IsValid(T.Visual)&&!T.Visual->IsBeingDestroyed()) T.Visual->DestroyComponent();
    T.Visual=nullptr;T.Material=nullptr;T.Texture=nullptr;T.Shown=false;
}

void FResidue::Upload(FTile& T)
{
    if(!T.Texture||T.Field.Num()!=Res*Res) return;
    T.Upload=false;
    const int32 Bytes=Res*Res*sizeof(FColor);
    uint8* Copy=static_cast<uint8*>(FMemory::Malloc(Bytes));
    FMemory::Memcpy(Copy,T.Field.GetData(),Bytes);
    auto* Region=new FUpdateTextureRegion2D(0,0,0,0,Res,Res);
    T.Texture->UpdateTextureRegions(0,1,Region,Res*sizeof(FColor),sizeof(FColor),Copy,
        [](uint8* Data,const FUpdateTextureRegion2D* Regions) {FMemory::Free(Data);delete Regions;});
}

void FResidue::Retire()
{
    const int32 Budget=FMath::Max(64,FMath::RoundToInt(S.Tune.ResidueTiles));
    if(Tiles.Num()<=Budget) return;
    // Give up the faintest, oldest patches first, away from the view.
    const V Focus=S.Player.Body?S.Player.Pos():S.Camera;
    int32 Worst=INDEX_NONE;double Score=DBL_MAX;
    for(int32 i=0;i<Tiles.Num();++i) {
        const FTile& T=*Tiles[i];
        if(T.Retiring) continue;
        const double Away=V::Dist(T.Base().TransformPositionNoScale(T.Centre),Focus);
        if(Away<6000.) continue;
        const double Value=(T.Total+2.*T.Stain+1.)/(1.+(Clock-T.Touched)/600.)/(1.+Away/20000.);
        if(Value<Score) {Score=Value;Worst=i;}
    }
    if(Worst!=INDEX_NONE) Tiles[Worst]->Retiring=true;
}

void FResidue::Drip(V From,V Normal,UPrimitiveComponent* Surface,double Radius,double Amount,uint32 Seed,int32 Level)
{
    if(Amount<=.02) return;
    if(FMath::Abs(Normal.Z)<.62) {
        FStamp Run;
        Run.At=From;Run.Normal=Normal;Run.Surface=Surface;Run.Along=-Up;
        Run.Radius=Radius;Run.Length=Radius*(2.+5.*Hash(int32(Seed),3,Seed)*Amount);
        Run.Amount=FMath::Min(1.,Amount*1.2);Run.Shape=EShape::Run;Run.Seed=Seed;Run.Level=Level;
        Paint(Run);
        return;
    }
    if(Normal.Z<-.62) {
        // Strings part from an overhang and land below.
        FHitResult Floor;
        FCollisionQueryParams Params(SCENE_QUERY_STAT(ResidueDrip),false);
        for(auto* G:{&S.Player,&S.Rival,&S.Scout}) if(G->Body) Params.AddIgnoredComponent(G->Body);
        if(S.World->LineTraceSingleByChannel(Floor,From-Up*2.,From-Up*2500.,ECC_Visibility,Params)&&Floor.GetComponent()) {
            for(int32 k=0;k<3;++k) {
                FStamp Bead;
                Bead.At=Floor.ImpactPoint+V(Hash(k,1,Seed)-.5,Hash(k,2,Seed)-.5,0.)*Radius*2.;
                Bead.Normal=Floor.ImpactNormal;Bead.Surface=Floor.GetComponent();
                Bead.Radius=Radius*(.25+.3*Hash(k,3,Seed));Bead.Amount=FMath::Min(1.,Amount);
                Bead.Shape=EShape::Drop;Bead.Seed=Seed+k;Bead.Level=Level;
                Paint(Bead);
            }
        }
    }
}

// A hand or pad on a wall: the press, a stroke where the limb slid as it
// took the weight, and runs that sag below. Wet flesh always leaves some
// runs; a fed one leaves long ones.
void FResidue::WallTouch(V At,V Normal,UPrimitiveComponent* Surface,V Slide,double Radius,double Amount,double Moisture,double Paste,double Load,uint32 Seed,int32 Level)
{
    const V Rise=V::VectorPlaneProject(Up,Normal).GetSafeNormal();
    const V Down=-Rise;
    FStamp Palm;
    Palm.At=At;Palm.Normal=Normal;Palm.Surface=Surface;Palm.Along=Rise.IsNearlyZero()?V::VectorPlaneProject(V(1,0,0),Normal).GetSafeNormal():Rise;
    Palm.Radius=Radius;Palm.Amount=Amount;Palm.Moisture=Moisture;Palm.Paste=Paste;
    Palm.Shape=EShape::Palm;Palm.Seed=Seed;Palm.Level=Level;
    Paint(Palm);
    if(Rise.IsNearlyZero()) return;
    // The limb skids as it loads: mostly down, partly the way it slid.
    V Way=V::VectorPlaneProject(Slide,Normal);
    Way=Way.IsNearlyZero()?Down:(Down+Way.GetSafeNormal()*.45).GetSafeNormal();
    FStamp Stroke;
    Stroke.At=At+Down*Radius*.25;Stroke.Normal=Normal;Stroke.Surface=Surface;Stroke.Along=Way;
    Stroke.Length=Radius*(1.1+1.3*Hash(int32(Seed),41,Seed));Stroke.Radius=Radius*.8;
    Stroke.Amount=Amount*.85;Stroke.Moisture=Moisture;Stroke.Paste=Paste*.5;
    Stroke.Shape=EShape::Drag;Stroke.Seed=Seed+17u;Stroke.Level=Level;
    Paint(Stroke);
    const double Wet=FMath::Clamp(.35+.6*Load,.35,1.2);
    const int32 Runs=2+(Load>.6?1:0)+(Load>1.1?1:0);
    const V Side=(Normal^Way).GetSafeNormal();
    for(int32 k=0;k<Runs;++k) {
        const double T=Hash(k,43,Seed),S2=Hash(k,44,Seed)-.5;
        const V From=At+Way*Stroke.Length*(.2+.8*T)+Side*S2*Radius*1.1+Down*Radius*.3;
        Drip(From,Normal,Surface,Radius*(.2+.1*Hash(k,45,Seed)),FMath::Min(1.,Amount*Wet*(.8+.4*Hash(k,46,Seed))),Seed+31u+uint32(k),Level);
    }
}

void FResidue::SurveyHide(FCreature& G,FTrail& Trail)
{
    if(Clock<Trail.NextSurvey) return;
    Trail.NextSurvey=Clock+.5;
    if(!G.Hide||G.SkinFilm.Num()!=G.Pose.Num()||G.Pose.IsEmpty()) {Trail.Blood=Trail.Dust=0.;return;}
    // What the lower body carries decides what it leaves: blood from a
    // wound or a meal, powder from broken masonry.
    const FTransform Frame=G.Hide->GetComponentTransform();
    const double Low=G.Pos().Z-.2*G.Radius();
    double Blood=0.,Dust=0.;int32 Count=0;
    for(int32 i=0;i<G.Pose.Num();i+=5) {
        if(Frame.TransformPosition(G.Pose[i]).Z>Low) continue;
        const double Coat=G.SkinFilm[i].Y;
        Blood+=FMath::Max(0.,-Coat);Dust+=FMath::Max(0.,Coat);++Count;
    }
    Trail.Blood=Count?Blood/Count:0.;
    Trail.Dust=Count?Dust/Count:0.;
}

void FResidue::Track(FCreature& G,FTrail& Trail,float Dt)
{
    const double R=G.Radius(),Kg=FMath::Max(1.f,G.PhysicalMass());
    const bool Stilt=G.Form==2;
    const double Pad=R*(Stilt?.19:.29);
    const int32 Level=FMath::Clamp(FMath::FloorToInt(FMath::Log2(FMath::Max(1.,Pad*22./TileBase))+.5),0,4);
    const auto& Tune=S.Tune;
    // A meal or a wound wets every surface that touches the street.
    if(Trail.LastMass>0.f) {
        const float Gain=G.Mass-Trail.LastMass;
        if(Gain>.0004f*G.Mass&&Gain<.25f*G.Mass) {
            Trail.Load+=30.*Gain/G.Mass;
            Trail.Feeding=Clock+.6;
        }
    }
    if(Trail.LastWounds>=0&&G.Wounds.Num()>Trail.LastWounds) Trail.Load+=.55;
    Trail.LastMass=G.Mass;Trail.LastWounds=G.Wounds.Num();
    // A foot runs dry over fifteen to twenty-five prints unless it steps
    // back into wet. Raw flesh never comes away clean.
    const double Floor=.18+.35*Trail.Blood;
    Trail.Load=FMath::Clamp(Trail.Load,Floor,1.6);
    const V Velocity=G.Body->GetPhysicsLinearVelocity();
    const V Travel=Velocity.Size2D()>20.?Dir(Velocity):Dir(G.Facing);
    const double Heavy=1.+.2*FMath::LogX(10.,FMath::Max(1.,Kg/100.));
    auto Amount=[&](double Scale) {
        return Tune.ResidueAmount*FMath::Clamp(.2+.55*Trail.Load,0.,1.)*Heavy*Scale;
    };
    auto Moisture=[&]() {return FMath::Clamp(.62+.3*Trail.Load,0.,1.);};
    auto NearPool=[&](V P,double Reach) {
        for(const auto& Pool:Pools) if(V::DistSquared(Pool.Key,P)<FMath::Square(Pool.Value+Reach)) return true;
        return false;
    };
    const double Share=Kg*Tune.Gravity/FMath::Max(1,G.Plants.Num());
    // Feet: a print at every touchdown, a smear while a planted pad slips
    // and a flick of the toes as it leaves.
    TArray<FTrail::FContact,TInlineAllocator<8>> Kept;
    for(const auto& Plant:G.Plants) {
        auto* Surface=Plant.Floor.Get();
        if(!Surface) continue;
        auto* Prior=Trail.Feet.FindByPredicate([&](const FTrail::FContact& C){return C.Index==Plant.Index;});
        if(!Prior||Prior->Floor.Get()!=Surface) {
            const double Press=Plant.NormalForce>0.?FMath::Clamp(FMath::Sqrt(Plant.NormalForce/Share),.6,1.5):1.;
            FStamp Print;
            Print.At=Plant.Point;Print.Normal=Plant.Normal;Print.Surface=Surface;
            Print.Along=FMath::Abs(Plant.Normal.Z)>.62?Travel:V::VectorPlaneProject(Up,Plant.Normal);
            Print.Radius=Pad*(.9+.14*Press);
            Print.Amount=Amount(.75+.25*Press);
            Print.Moisture=Moisture();Print.Paste=FMath::Min(1.,Trail.Dust*1.4);
            Print.Shape=EShape::Pad;
            if(Stilt) Print.Radius*=.8;
            Print.Seed=Mix(++Trail.Seed);Print.Level=Level;
            const double Under=Paint(Print);
            Trail.Load+=.6*Under-.06*Print.Amount;
            if(&G==&S.Player) {
                if(Route) UE_LOG(LogTemp,Display,
                    TEXT("Residue step at %.3f leg %d foot %d amount %.3f moisture %.3f under %.3f load %.3f"),
                    S.Time,RouteLeg,int(Plant.Index),Print.Amount,Print.Moisture,Under,Trail.Load);
                PrintMarks.Add({Print.At,Print.Normal,Print.Radius});
                if(PrintMarks.Num()>96) PrintMarks.RemoveAt(0);
            }
            // A hard or wet contact tears off tissue: thick beads and
            // strings of slime drawn out of the print as the pad shifts.
            if(Press*Trail.Load>.95) {
                const int32 Bits=1+int32(Hash(int32(Trail.Seed),7,31)*2.99);
                for(int32 k=0;k<Bits;++k) {
                    const uint32 Fs=Mix(++Trail.Seed);
                    const double Yaw=Hash(k,11,Fs)*2.*PI;
                    const V Out=V::VectorPlaneProject(V(FMath::Cos(Yaw),FMath::Sin(Yaw),0.),Plant.Normal).GetSafeNormal();
                    FStamp Bit;
                    Bit.At=Plant.Point+Out*Print.Radius*(.3+.6*Hash(k,12,Fs));Bit.Normal=Plant.Normal;Bit.Surface=Surface;
                    Bit.Radius=Print.Radius*(.07+.07*Hash(k,13,Fs));Bit.Amount=1.;Bit.Moisture=1.;
                    Bit.Shape=EShape::Drop;Bit.Seed=Fs;Bit.Level=FMath::Max(0,Level-1);
                    Paint(Bit);
                    FStamp String;
                    String.At=Bit.At;String.Normal=Plant.Normal;String.Surface=Surface;String.Along=Out;
                    String.Radius=Print.Radius*.05;String.Length=Print.Radius*(.5+.9*Hash(k,14,Fs));
                    String.Amount=.75;String.Moisture=1.;String.Shape=EShape::Run;String.Seed=Fs+1u;String.Level=Bit.Level;
                    Paint(String);
                }
            }
            if(NearPool(Plant.Point,Pad)) Trail.Load+=.5;
            // Heavy feet throw fine spatter off the rim as they land.
            const int32 Flecks=FMath::Clamp(int32(1.+2.*FMath::LogX(10.,FMath::Max(1.,Kg/100.))*Print.Amount*2.),0,8);
            for(int32 k=0;k<Flecks;++k) {
                const uint32 Fs=Mix(++Trail.Seed);
                const double Yaw=Hash(k,1,Fs)*2.*PI,Reach=Print.Radius*(1.05+.9*Hash(k,2,Fs));
                V Out=V(FMath::Cos(Yaw),FMath::Sin(Yaw),0.);
                Out=V::VectorPlaneProject(Out+Travel*.6,Plant.Normal).GetSafeNormal();
                FStamp Fleck;
                Fleck.At=Plant.Point+Out*Reach;Fleck.Normal=Plant.Normal;Fleck.Surface=Surface;
                Fleck.Along=Out;Fleck.Radius=Print.Radius*(.025+.05*Hash(k,3,Fs));
                Fleck.Length=Fleck.Radius*(1.+3.*Hash(k,4,Fs));
                Fleck.Amount=Print.Amount*(.5+.6*Hash(k,5,Fs));Fleck.Moisture=Print.Moisture;
                Fleck.Shape=EShape::Run;Fleck.Seed=Fs;Fleck.Level=FMath::Max(0,Level-1);
                Paint(Fleck);
            }
            Kept.Add({Plant.Index,Plant.Point,Plant.Normal,Surface});
        } else {
            const V Slip=Plant.Point-Prior->Point;
            if(Slip.Size()>.33*Pad&&Slip.Size()<5.*Pad) {
                FStamp Smear;
                Smear.At=Prior->Point;Smear.Normal=Plant.Normal;Smear.Surface=Surface;
                Smear.Along=Slip;Smear.Length=Slip.Size();Smear.Radius=Pad*.55;
                Smear.Amount=Amount(.5);Smear.Moisture=Moisture();Smear.Paste=Trail.Dust;
                Smear.Shape=EShape::Drag;Smear.Seed=Mix(++Trail.Seed);Smear.Level=Level;
                Paint(Smear);
                Trail.Load-=.01*Smear.Amount;
                Kept.Add({Plant.Index,Plant.Point,Plant.Normal,Surface});
            } else if(Slip.Size()>=5.*Pad) Kept.Add({Plant.Index,Plant.Point,Plant.Normal,Surface});
            else Kept.Add(*Prior);
        }
    }
    for(const auto& Old:Trail.Feet) {
        if(Kept.ContainsByPredicate([&](const FTrail::FContact& C){return C.Index==Old.Index;})) continue;
        auto* Surface=Old.Floor.Get();
        if(!Surface) continue;
        FStamp Flick;
        Flick.At=Old.Point;Flick.Normal=Old.Normal;Flick.Surface=Surface;
        Flick.Along=FMath::Abs(Old.Normal.Z)>.62?Travel:V::VectorPlaneProject(Up,Old.Normal);
        // The toes drag ahead as the foot lifts; a heavy stride draws a long
        // streak toward the next print.
        const double Stride=FMath::Clamp(FMath::LogX(10.,FMath::Max(1.,Kg/100.))/2.5,0.,1.);
        Flick.Length=Pad*(.5+1.6*Stride);Flick.Radius=Pad*(.3-.08*Stride);
        Flick.Amount=Amount(.32);Flick.Moisture=Moisture();Flick.Paste=Trail.Dust;
        Flick.Shape=EShape::Drag;Flick.Seed=Mix(++Trail.Seed);Flick.Level=Level;
        Paint(Flick);
        if(FMath::Abs(Old.Normal.Z)<.62||Old.Normal.Z<-.62) Drip(Old.Point,Old.Normal,Surface,Pad*.32,Amount(.5)*Trail.Load,Mix(++Trail.Seed),Level);
    }
    Trail.Feet=MoveTemp(Kept);
    // Climbing hands: palms pressed into brick, glass and sills, dragged
    // while they slip and leaving a run when they peel away.
    if(&G==&S.Player) {
        TArray<FTrail::FContact,TInlineAllocator<8>> Held;
        for(int32 i=0;i<6;++i) {
            const auto& Paw=S.Strand.Paws[i];
            auto* Surface=Paw.Base.Get();
            if(!Paw.Seated||!Surface||Paw.Normal.IsNearlyZero()) continue;
            auto* Prior=Trail.Paws.FindByPredicate([&](const FTrail::FContact& C){return C.Index==i;});
            const V Finger=FMath::Abs(Paw.Normal.Z)>.62?Travel:V::VectorPlaneProject(Up,Paw.Normal);
            if(!Prior||Prior->Floor.Get()!=Surface) {
                double Used=Amount(.95);
                if(FMath::Abs(Paw.Normal.Z)<.62) {
                    // A wall shows the material best: even a hungry hand
                    // leaves a dark press, and the hand slips against the
                    // way the body climbs.
                    Used=FMath::Max(Used,Tune.ResidueAmount*.6*Heavy);
                    WallTouch(Paw.Point,Paw.Normal,Surface,-Velocity,Pad*1.02,Used,Moisture(),FMath::Min(1.,Trail.Dust*.5),Trail.Load,Mix(++Trail.Seed),Level);
                    int32 Facing;float Porosity;bool Glass,Anchored;
                    Classify(Surface,Paw.Point,Paw.Normal,Facing,Porosity,Glass,Anchored);
                    (Glass?GlassMark:WallMark)=FMark{Paw.Point,Paw.Normal,Pad*1.02};
                } else {
                    FStamp Palm;
                    Palm.At=Paw.Point;Palm.Normal=Paw.Normal;Palm.Surface=Surface;Palm.Along=Finger;
                    Palm.Radius=Pad*1.02;Palm.Amount=Used;Palm.Moisture=Moisture();
                    Palm.Paste=FMath::Min(1.,Trail.Dust*1.4);Palm.Shape=EShape::Palm;
                    Palm.Seed=Mix(++Trail.Seed);Palm.Level=Level;
                    Paint(Palm);
                }
                Trail.Load-=.02*Used;
                Held.Add({i,Paw.Point,Paw.Normal,Surface});
            } else {
                const V Slip=Paw.Point-Prior->Point;
                if(Slip.Size()>.3*Pad&&Slip.Size()<6.*Pad) {
                    FStamp Smear;
                    Smear.At=Prior->Point;Smear.Normal=Paw.Normal;Smear.Surface=Surface;
                    Smear.Along=Slip;Smear.Length=Slip.Size();Smear.Radius=Pad*.8;
                    Smear.Amount=Amount(.7);Smear.Moisture=Moisture();Smear.Paste=Trail.Dust;
                    Smear.Shape=EShape::Drag;Smear.Seed=Mix(++Trail.Seed);Smear.Level=Level;
                    Paint(Smear);
                    Held.Add({i,Paw.Point,Paw.Normal,Surface});
                } else if(Slip.Size()>=6.*Pad) Held.Add({i,Paw.Point,Paw.Normal,Surface});
                else Held.Add(*Prior);
            }
        }
        for(const auto& Old:Trail.Paws) {
            if(Held.ContainsByPredicate([&](const FTrail::FContact& C){return C.Index==Old.Index;})) continue;
            if(auto* Surface=Old.Floor.Get())
                Drip(Old.Point,Old.Normal,Surface,Pad*.34,Amount(.6)*FMath::Max(.5,Trail.Load),Mix(++Trail.Seed),Level);
        }
        Trail.Paws=MoveTemp(Held);
    }
    Trail.Load=FMath::Max(Trail.Load,Floor);
}

void FResidue::Body(FCreature& G,FTrail& Trail,float Dt)
{
    const double R=G.Radius();
    const double Pad=R*(G.Form==2?.19:.29);
    const int32 Level=FMath::Clamp(FMath::FloorToInt(FMath::Log2(FMath::Max(1.,Pad*22./TileBase))+.5),0,4);
    const auto& Tune=S.Tune;
    const double Base=Tune.ResidueAmount*FMath::Clamp(.22+.58*Trail.Load,0.,1.);
    FCollisionQueryParams Params(SCENE_QUERY_STAT(ResidueBody),false);
    for(auto* Other:{&S.Player,&S.Rival,&S.Scout}) {
        if(Other->Body) Params.AddIgnoredComponent(Other->Body);
        if(Other->Hide) Params.AddIgnoredComponent(Other->Hide);
        if(Other->Legs) Params.AddIgnoredComponent(Other->Legs);
    }
    // People, food and existing pools are not surfaces to smear.
    auto Fixed=[&](const FHitResult& H) {
        auto* C=H.GetComponent();
        if(!C||C->IsA<UCapsuleComponent>()||C->IsA<USphereComponent>()) return false;
        const auto* Part=S.Parts.Find(C);
        return !Part||(Part->Kind!=FPart::Meat&&Part->Kind!=FPart::Stain&&Part->Kind!=FPart::Bird&&Part->Kind!=FPart::Prey);
    };
    // Belly: the underside drags or rests on the street.
    FHitResult Under;
    const V P=G.Pos();
    const bool Touch=S.World->LineTraceSingleByChannel(Under,P,P-Up*R*1.25,ECC_Visibility,Params)&&
        Under.Distance<R*1.07&&Fixed(Under);
    if(Touch) {
        if(Trail.Belly&&Trail.BellyFloor.Get()==Under.GetComponent()) {
            const V Moved=Under.ImpactPoint-Trail.LastBelly;
            if(Moved.Size()>.28*R) {
                FStamp Smear;
                Smear.At=Trail.LastBelly;Smear.Normal=Under.ImpactNormal;Smear.Surface=Under.GetComponent();
                Smear.Along=Moved;Smear.Length=Moved.Size();Smear.Radius=.55*R;
                Smear.Amount=Base*.8;Smear.Moisture=FMath::Clamp(.62+.3*Trail.Load,0.,1.);Smear.Paste=Trail.Dust;
                Smear.Shape=EShape::Belly;Smear.Seed=Mix(++Trail.Seed);Smear.Level=Level;
                Paint(Smear);
                Trail.Load-=.03*Smear.Amount;
                Trail.LastBelly=Under.ImpactPoint;
            }
        } else Trail.LastBelly=Under.ImpactPoint;
        Trail.BellyFloor=Under.GetComponent();
    }
    Trail.Belly=Touch;
    // Drips fall from the underside between the prints while it moves.
    const double Moving=G.Body->GetPhysicsLinearVelocity().Size2D();
    if(Moving>40.&&Clock>=Trail.NextDrip) {
        const double Wet=FMath::Clamp(Trail.Load,.15,1.6);
        Trail.NextDrip=Clock+(.18+.3*Hash(int32(Trail.Seed),21,5))/(.35+Wet);
        const uint32 Fs=Mix(++Trail.Seed);
        const V From=P+V((Hash(1,2,Fs)-.5)*R*1.2,(Hash(3,4,Fs)-.5)*R*1.2,0.);
        FHitResult Fall;
        if(S.World->LineTraceSingleByChannel(Fall,From,From-Up*R*4.,ECC_Visibility,Params)&&Fixed(Fall)) {
            FStamp Drop;
            Drop.At=Fall.ImpactPoint;Drop.Normal=Fall.ImpactNormal;Drop.Surface=Fall.GetComponent();
            Drop.Radius=Pad*(.06+.08*Hash(5,6,Fs))*(.7+.3*Wet);
            Drop.Along=G.Body->GetPhysicsLinearVelocity();
            Drop.Length=Drop.Radius*(.5+2.*Hash(7,8,Fs));
            Drop.Amount=Tune.ResidueAmount*(.75+.25*Hash(9,10,Fs));Drop.Moisture=1.;
            Drop.Shape=EShape::Run;Drop.Seed=Fs;Drop.Level=FMath::Max(0,Level-1);
            Paint(Drop);
        }
    }
    // Feeding or resting leaves a slick that keeps spreading under it.
    const bool Eating=Clock<Trail.Feeding;
    const bool Resting=Touch&&G.Body->GetPhysicsLinearVelocity().Size()<25.;
    if((Eating||Resting)&&Clock>=Trail.NextSlick) {
        Trail.NextSlick=Clock+(Eating?.3:1.2);
        FHitResult Pool;
        const V Mouth=P+Dir(G.Facing)*R*(Eating?.85:0.);
        if(S.World->LineTraceSingleByChannel(Pool,Mouth,Mouth-Up*R*3.,ECC_Visibility,Params)&&Fixed(Pool)) {
            FStamp Slick;
            Slick.At=Pool.ImpactPoint;Slick.Normal=Pool.ImpactNormal;Slick.Surface=Pool.GetComponent();
            Slick.Radius=R*(Eating?.42:.5)*(.85+.3*Hash(int32(Trail.Seed),1,7));
            Slick.Amount=Tune.ResidueAmount*(Eating?.32:.07)*(.5+.5*Trail.Load);
            Slick.Moisture=1.;Slick.Paste=Trail.Dust*.5;
            Slick.Shape=EShape::Slick;Slick.Seed=Mix(++Trail.Seed);Slick.Level=Level;
            Slick.At+=V::VectorPlaneProject(V(Hash(int32(Trail.Seed),2,3)-.5,Hash(int32(Trail.Seed),3,3)-.5,0.),Pool.ImpactNormal)*R*.3;
            Paint(Slick);
        }
    }
    // Flanks: brushing a wall, a car, a hydrant or a door frame.
    if(Clock<Trail.NextBrush) return;
    Trail.NextBrush=Clock+.08;
    const V Speed=G.Body->GetPhysicsLinearVelocity();
    TArray<FTrail::FContact,TInlineAllocator<8>> Sides;
    for(int32 k=0;k<8;++k) {
        const double Yaw=k*PI/4.;
        const V Out(FMath::Cos(Yaw),FMath::Sin(Yaw),0.);
        for(double Lift:{.05,-.42}) {
            FHitResult Side;
            const V From=P+Up*(Lift*R);
            if(!S.World->LineTraceSingleByChannel(Side,From,From+Out*R*1.1,ECC_Visibility,Params)||!Fixed(Side)) continue;
            if(FMath::Abs(Side.ImpactNormal.Z)>.62) continue;
            // A trunk or pole curves away under a rub this wide: a projected
            // smear would wrap it in a flat band. Only flat faces take it.
            {
                const V Across=(Up^Side.ImpactNormal).GetSafeNormal();
                FHitResult L,Rt;
                const bool Flat=S.World->LineTraceSingleByChannel(L,From+Across*R*.25,From+Across*R*.25+Out*R*1.3,ECC_Visibility,Params)&&
                    S.World->LineTraceSingleByChannel(Rt,From-Across*R*.25,From-Across*R*.25+Out*R*1.3,ECC_Visibility,Params)&&
                    (L.ImpactNormal|Side.ImpactNormal)>.94&&(Rt.ImpactNormal|Side.ImpactNormal)>.94;
                if(!Flat) continue;
            }
            auto* Surface=Side.GetComponent();
            auto* Prior=Trail.Sides.FindByPredicate([&](const FTrail::FContact& C){return C.Index==k&&C.Floor.Get()==Surface;});
            FStamp Rub;
            Rub.Normal=Side.ImpactNormal;Rub.Surface=Surface;Rub.Level=Level;
            Rub.Moisture=FMath::Clamp(.6+.3*Trail.Load,0.,1.);Rub.Paste=Trail.Dust;Rub.Seed=Mix(++Trail.Seed);
            if(Prior) {
                const V Moved=Side.ImpactPoint-Prior->Point;
                if(Moved.Size()<.25*R) {Sides.Add(*Prior);break;}
                Rub.At=Prior->Point;Rub.Along=Moved;Rub.Length=FMath::Min(Moved.Size(),2.*R);
                Rub.Radius=.36*R;Rub.Amount=Base*.55;Rub.Shape=EShape::Belly;
            } else {
                if(Speed.Size()<15.) {Sides.Add({k,Side.ImpactPoint,Side.ImpactNormal,Surface});break;}
                Rub.At=Side.ImpactPoint;Rub.Along=Speed;Rub.Radius=.32*R;Rub.Amount=Base*.6;Rub.Shape=EShape::Slick;
            }
            Paint(Rub);
            Trail.Load-=.012*Rub.Amount;
            Sides.Add({k,Side.ImpactPoint,Side.ImpactNormal,Surface});
            break;
        }
    }
    Trail.Sides=MoveTemp(Sides);
}

void FResidue::Step(float Dt)
{
    const double Start=FPlatformTime::Seconds();
    const double Lapse=(Route||Reviewing)?RouteLapse:1.;
    const double Elapsed=Dt*Lapse;
    Clock+=Elapsed;
    RainDose+=S.RainIntensity()*Elapsed;
    Setup();
    // Keep a record for each creature that can walk the street.
    if(Trails.IsEmpty()) for(auto* G:{&S.Player,&S.Rival,&S.Scout}) {
        auto Trail=MakeUnique<FTrail>();
        Trail->G=G;Trail->Seed=Mix(uint32(Trails.Num()+11));
        Trails.Add(MoveTemp(Trail));
    }
    if(Panes.Num()>40000) Panes.Reset();
    if(Clock>=NextPools) {
        NextPools=Clock+1.;
        Pools.Reset();
        for(const auto& [M,Part]:S.Parts) if(Part.Kind==FPart::Stain&&Part.Finish==TEXT("blood")&&Part.Residue>.37f)
            Pools.Add({Part.Center,FMath::Max(Part.Size.X,Part.Size.Y)*.5});
    }
    for(auto& Trail:Trails) {
        FCreature& G=*Trail->G;
        if(!G.Body||G.Mass<=0.f||!G.Body->IsPhysicsCollisionEnabled()) {Trail->Feet.Reset();Trail->Paws.Reset();Trail->Belly=false;continue;}
        SurveyHide(G,*Trail);
        Track(G,*Trail,Dt);
        Body(G,*Trail,Dt);
    }
    double Mark=FPlatformTime::Seconds();
    Phase[0]+=Mark-Start;
    double Burst=0.;
    if(Rampage>0&&S.Player.Body) {
        Scatter(Rampage);Rampage=0;
        Burst=FPlatformTime::Seconds()-Mark;
        UE_LOG(LogTemp,Display,TEXT("Residue scatter took %.1f ms"),Burst*1000.);
        Mark+=Burst;
    }
    // Profiling aid for the rampage: a GPU profile with the residue drawn,
    // then without, then quit.
    if(Burst>0.&&FParse::Param(FCommandLine::Get(),TEXT("ResidueProfile"))) ProfileAt=Clock+6.;
    if(ProfileAt>0.&&GEngine) {
        const double Since=Clock-ProfileAt;
        if(ProfileStage==0&&Since>=0.) {GEngine->Exec(S.World,TEXT("ProfileGPU"));ProfileStage=1;UE_LOG(LogTemp,Display,TEXT("Residue profile with residue drawn, %d tiles"),Tiles.Num());}
        else if(ProfileStage==1&&Since>=2.) {CVarResidueDraw->Set(0);ProfileStage=2;}
        else if(ProfileStage==2&&Since>=4.) {GEngine->Exec(S.World,TEXT("ProfileGPU"));ProfileStage=3;UE_LOG(LogTemp,Display,TEXT("Residue profile without residue"));}
        else if(ProfileStage==3&&Since>=6.) {CVarResidueDraw->Set(1);ProfileStage=4;if(!Reviewing) FPlatformMisc::RequestExit(false,TEXT("Residue profile"));}
    }
    if(ReviewAt>0.&&!Reviewing&&S.Time>=ReviewAt&&S.Player.Body) {
        Reviewing=true;ReviewStart=S.Time;ReviewStage=0;
        UE_LOG(LogTemp,Display,TEXT("Residue review at %.2f s, %d tiles, %d prints, wall %d, glass %d"),
            S.Time,Tiles.Num(),PrintMarks.Num(),WallMark.IsSet()?1:0,GlassMark.IsSet()?1:0);
        if(FParse::Param(FCommandLine::Get(),TEXT("ResidueProfile"))&&!S.Recording()) ProfileAt=Clock+.5;
    }
    ShelterStep();
    Phase[1]+=FPlatformTime::Seconds()-Mark;Mark=FPlatformTime::Seconds();
    // Flood water from a broken hydrant or tank scours the street.
    const V Eye=ViewEye.IsSet()?ViewEye->Key:Route&&RouteEye.IsSet()?RouteEye->Key:S.Camera;
    const V Focus=S.Player.Body?S.Player.Pos():Eye;
    TArray<FTile*,TInlineAllocator<16>> Due;
    const int32 Count=Tiles.Num();
    for(int32 k=0;k<Count&&Due.Num()<8;++k) {
        FTile& T=*Tiles[(NextTile+k)%Count];
        if(T.Field.IsEmpty()||T.Empty()||Clock<T.NextEvolve) continue;
        T.Wash=0.f;
        if(T.Facing==0&&!S.Bursts.IsEmpty()) {
            const V C=T.Base().TransformPositionNoScale(T.Centre);
            for(const auto& Stream:S.Bursts) T.Wash=FMath::Max(T.Wash,FMath::Min(2.f,Stream.Depth(C)/3.f)*S.Tune.WashRate);
        }
        Due.Add(&T);
    }
    NextTile=Count?(NextTile+8)%Count:0;
    ParallelFor(Due.Num(),[&](int32 i) {
        FTile& T=*Due[i];
        Evolve(T,Clock-T.Updated);
    });
    Phase[2]+=FPlatformTime::Seconds()-Mark;Mark=FPlatformTime::Seconds();
    for(FTile* T:Due) {
        const bool Active=T->Moist>.01f||(S.RainIntensity()>0.f&&T->Exposure>0.f)||T->Wash>0.f;
        T->NextEvolve=Clock+(Active?1.:8.);
    }
    // Draw what is near. Far, settled tiles give back their texture and
    // keep only a compressed field.
    if(Clock>=NextDecals) {
        NextDecals=Clock+.25*Lapse;
        const bool Draw=CVarResidueDraw.GetValueOnGameThread()!=0;
        // Creating a texture, material and decal costs about 30 us; a
        // burst of new patches is spread over a few visual updates.
        int32 Shows=0;
        for(int32 i=Tiles.Num()-1;i>=0;--i) {
            FTile& T=*Tiles[i];
            if(T.Anchored&&!T.Anchor.IsValid()) {T.Retiring=true;T.Fade=1.f;}
            const V C=T.Base().TransformPositionNoScale(T.Centre);
            const double Range=9000.+T.Size*25.;
            const bool Near=V::DistSquared(C,Eye)<Range*Range||V::DistSquared(C,Focus)<Range*Range;
            if(T.Retiring) T.Fade=FMath::Min(1.f,T.Fade+float(.25*Lapse/3.));
            if(T.Retiring&&(T.Fade>=1.f||!T.Visual)) {
                Hide(T);
                Lookup.Remove(T.Key);
                if(i!=Tiles.Num()-1) {
                    Tiles.Swap(i,Tiles.Num()-1);
                    Lookup.Add(Tiles[i]->Key,i);
                }
                Tiles.Pop();
                continue;
            }
            if(Near&&!T.Empty()) {
                if(!T.Visual&&Shows<8) {
                    ++Shows;
                    // Catch up on the weather the patch saw while hidden.
                    if(T.Unpack()&&Clock-T.Updated>1.) Evolve(T,Clock-T.Updated);
                    Show(T);
                }
                if(T.Material) {
                    T.Material->SetScalarParameterValue(TEXT("Age"),float((Clock-T.Fresh)/1800.));
                    T.Material->SetScalarParameterValue(TEXT("Rain"),FMath::Min(1.f,S.RainIntensity()*FMath::Max(.2f,T.Exposure)));
                    T.Material->SetScalarParameterValue(TEXT("Fade"),T.Fade);
                    const int32 Debug=CVarResidueDebug.GetValueOnGameThread();
                    if(Debug!=T.Debug) {T.Debug=Debug;T.Material->SetScalarParameterValue(TEXT("Debug"),float(Debug));}
                    const FTransform Base=T.Base();
                    if(!T.Framed||!Base.Equals(T.LastBase,.01)) {
                        T.LastBase=Base;T.Framed=true;
                        const V N=Base.TransformVectorNoScale(T.N),U=Base.TransformVectorNoScale(T.U),W=Base.TransformVectorNoScale(T.W);
                        T.Material->SetVectorParameterValue(TEXT("Origin"),FLinearColor(C.X,C.Y,C.Z,T.Size));
                        T.Material->SetVectorParameterValue(TEXT("AxisU"),FLinearColor(U.X,U.Y,U.Z,Res));
                        T.Material->SetVectorParameterValue(TEXT("AxisV"),FLinearColor(W.X,W.Y,W.Z,0.f));
                        T.Material->SetVectorParameterValue(TEXT("Normal"),FLinearColor(N.X,N.Y,N.Z,0.f));
                    }
                }
                if(T.Visual&&T.Visual->IsVisible()!=Draw) T.Visual->SetVisibility(Draw);
                T.Seen=Clock;
            } else if(T.Visual) Hide(T);
            if(!T.Visual&&!T.Field.IsEmpty()&&Clock-T.Touched>20.&&Clock-T.Seen>5.) T.Pack(true);
        }
        Retire();
    }
    int32 Sent=0;
    for(auto& T:Tiles) if(T->Upload&&T->Texture&&Sent<8) {Upload(*T);++Sent;}
    // Neither the monster nor a passer-by should wear the street's
    // projected residue as they walk through it.
    if(Clock>=NextReceivers) {
        NextReceivers=Clock+2.;
        for(auto* G:{&S.Player,&S.Rival,&S.Scout})
            for(UPrimitiveComponent* C:{(UPrimitiveComponent*)G->Hide,(UPrimitiveComponent*)G->Legs,(UPrimitiveComponent*)G->Tendon})
                if(C&&C->bReceivesDecals) C->SetReceivesDecals(false);
        for(auto& H:S.Crowd) if(H.Model&&H.Model->bReceivesDecals) H.Model->SetReceivesDecals(false);
    }
    Phase[3]+=FPlatformTime::Seconds()-Mark;
    Spent+=FPlatformTime::Seconds()-Start-Burst;SpentFrames+=1.;
    if(Clock>=NextReport) {
        NextReport=Clock+10.*Lapse;
        int32 Shown=0,Open=0;int64 Packed=0;
        for(const auto& T:Tiles) {Shown+=T->Visual!=nullptr;Open+=!T->Field.IsEmpty();Packed+=T->Packed.Num();}
        UE_LOG(LogTemp,Display,TEXT("Residue %d tiles, %d drawn, %d open fields %.1f MB, packed %.2f MB, %lld stamps, game thread %.3f ms per frame (contacts %.3f incl. face %.3f, sky %.3f, evolve %.3f, draw %.3f), load %.2f/%.2f"),
            Tiles.Num(),Shown,Open,Open*Res*Res*4./1048576.,Packed/1048576.,Stamps,SpentFrames>0.?Spent*1000./SpentFrames:0.,
            Phase[0]*1000./FMath::Max(1.,SpentFrames),FaceSpent*1000./FMath::Max(1.,SpentFrames),Phase[1]*1000./FMath::Max(1.,SpentFrames),Phase[2]*1000./FMath::Max(1.,SpentFrames),Phase[3]*1000./FMath::Max(1.,SpentFrames),
            Trails.IsEmpty()?0.:Trails[0]->Load,Trails.Num()>1?Trails[1]->Load:0.);
        Spent=SpentFrames=0.;
        for(double& P:Phase) P=0.;
        FaceSpent=0.;
    }
}

// Checkpoint extension: tag, payload size, payload. Only street surfaces
// are kept. Residue on cars and loose pieces goes with them.
void FResidue::Save(FArchive& Ar)
{
    TArray<FTile*> Kept;
    for(auto& T:Tiles) if(!T->Anchored&&!T->Retiring&&!T->Empty()) Kept.Add(T.Get());
    if(Kept.IsEmpty()) return;
    TArray<uint8> Body;
    FMemoryWriter Out(Body);
    int32 Count=Kept.Num(),Resolution=Res,Cells=Sky;
    Out<<Count<<Resolution<<Cells;
    for(FTile* T:Kept) {
        T->Pack(false);
        int32 Facing=T->Facing,Level=T->Level,SkyDone=T->SkyDone;
        uint8 Glass=T->Glass;
        float Porosity=T->Porosity,Age=float(FMath::Min(1.e6,Clock-T->Fresh));
        FIntPoint Flow=T->Flow;
        int32 Box[4]={T->MinX,T->MinY,T->MaxX,T->MaxY};
        Out<<T->Key<<Facing<<Level<<T->Cell<<T->Centre<<Glass<<Porosity<<Age<<Flow<<SkyDone;
        for(int32& Edge:Box) Out<<Edge;
        Out.Serialize(T->Open,sizeof(T->Open));
        Out<<T->Packed;
    }
    uint32 Tag=SaveTag;
    int64 Size=Body.Num();
    Ar<<Tag<<Size;
    Ar.Serialize(Body.GetData(),Size);
}

bool FResidue::Load(FArchive& Ar,int64 PayloadEnd)
{
    int64 Size=0;
    Ar<<Size;
    if(Ar.IsError()||Size<0||Size>PayloadEnd-Ar.Tell()) return false;
    TArray<uint8> Body;
    Body.SetNumUninitialized(Size);
    Ar.Serialize(Body.GetData(),Size);
    FMemoryReader In(Body);
    int32 Count=0,Resolution=0,Cells=0;
    In<<Count<<Resolution<<Cells;
    if(In.IsError()||Count<0||Count>100000||Resolution!=Res||Cells!=Sky) return false;
    for(auto& T:Tiles) Hide(*T);
    Tiles.Reset();Lookup.Reset();
    for(int32 k=0;k<Count;++k) {
        auto Tile=MakeUnique<FTile>();
        FTile& T=*Tile;
        int32 Facing=0,Level=0,SkyDone=0;
        uint8 Glass=0;
        float Porosity=1.f,Age=0.f;
        FIntPoint Flow;
        int32 Box[4];
        In<<T.Key<<Facing<<Level<<T.Cell<<T.Centre<<Glass<<Porosity<<Age<<Flow<<SkyDone;
        for(int32& Edge:Box) In<<Edge;
        In.Serialize(T.Open,sizeof(T.Open));
        In<<T.Packed;
        if(In.IsError()||Facing<0||Facing>73||Level<0||Level>4||SkyDone<0||SkyDone>Sky*Sky||
           !FMath::IsFinite(Porosity)||Porosity<0.f||Porosity>1.f||!FMath::IsFinite(Age)||Age<0.f||
           T.Centre.ContainsNaN()||FMath::Abs(Flow.X)>2||FMath::Abs(Flow.Y)>2||T.Packed.Num()>Res*Res*sizeof(FColor)+4096||
           Lookup.Contains(T.Key)) return false;
        T.Facing=Facing;T.Level=Level;T.SkyDone=SkyDone;T.Glass=Glass!=0;T.Porosity=Porosity;T.Flow=Flow;
        T.Size=TileSize(Level);
        FrameOf(Facing,T.U,T.W,T.N);
        T.MinX=FMath::Clamp(Box[0],0,Res);T.MinY=FMath::Clamp(Box[1],0,Res);
        T.MaxX=FMath::Clamp(Box[2],-1,Res-1);T.MaxY=FMath::Clamp(Box[3],-1,Res-1);
        T.Fresh=Clock-Age;T.Updated=T.Touched=Clock;T.NextEvolve=Clock+.5;T.Dose=RainDose;
        T.PackedCurrent=true;
        if(T.SkyDone>=Sky*Sky) {
            int32 Sum=0;
            for(uint8 O:T.Open) Sum+=O;
            T.Exposure=Sum/(255.f*Sky*Sky);
        }
        Lookup.Add(T.Key,Tiles.Num());
        Tiles.Add(MoveTemp(Tile));
    }
    if(In.Tell()!=Body.Num()) return false;
    Loaded=Tiles.Num();
    UE_LOG(LogTemp,Display,TEXT("Residue restored %d tiles"),Loaded);
    return true;
}

namespace
{
FResidue::FStamp CheckStamp(UPrimitiveComponent* Surface)
{
    FResidue::FStamp Print;
    Print.At=V(1234.5,-321.25,2.);Print.Normal=Up;Print.Along=V(1,.3,0);Print.Surface=Surface;
    Print.Radius=14.;Print.Amount=.8;Print.Moisture=.9;Print.Paste=.3;Print.Seed=7;
    return Print;
}
}

void FResidue::SeedCheck()
{
    Paint(CheckStamp(S.Asphalt));
    for(auto& T:Tiles) {
        for(int32 i=0;i<Sky*Sky;++i) T->Open[i]=uint8((i*37)&255);
        T->SkyDone=Sky*Sky;
    }
}

bool FResidue::VerifyCheck() const
{
    if(!Loaded) return true;
    // Repaint the same print into a scratch field and compare byte for byte.
    FResidue Scratch(S);
    Scratch.Paint(CheckStamp(S.Asphalt));
    int32 Matched=0;
    for(const auto& Fresh:Scratch.Tiles) {
        const int32* Found=Lookup.Find(Fresh->Key);
        if(!Found) return false;
        FTile& T=*Tiles[*Found];
        if(!T.Unpack()||T.Field.Num()!=Fresh->Field.Num()||
           FMemory::Memcmp(T.Field.GetData(),Fresh->Field.GetData(),Fresh->Field.Num()*sizeof(FColor))) return false;
        for(int32 i=0;i<Sky*Sky;++i) if(T.Open[i]!=uint8((i*37)&255)) return false;
        ++Matched;
    }
    UE_LOG(LogTemp,Display,TEXT("Residue check matched %d of %d restored tiles"),Matched,Loaded);
    return Matched>0;
}

// Profiling aid: the prints, palms and runs of a long rampage around the
// player, painted through the same path as live contact.
void FResidue::Scatter(int32 Count)
{
    FRandomStream Rng(913);
    const V Home=S.Player.Pos();
    V P=Home,Heading=Dir(S.Player.Facing);
    const double R=S.Player.Radius(),Pad=R*.29;
    const int32 Level=FMath::Clamp(FMath::FloorToInt(FMath::Log2(FMath::Max(1.,Pad*22./TileBase))+.5),0,4);
    FCollisionQueryParams Params(SCENE_QUERY_STAT(ResidueScatter),false);
    Params.AddIgnoredComponent(S.Player.Body);
    int32 Painted=0;
    for(int32 k=0;k<Count*3&&Painted<Count;++k) {
        Heading=Heading.RotateAngleAxis(Rng.FRandRange(-24.f,24.f),Up);
        if(V::Dist2D(P,Home)>15000.) Heading=FMath::Lerp(Heading,Dir(Home-P),.5).GetSafeNormal();
        const V Next=P+Heading*Pad*3.1+(Up^Heading)*Pad*((k&1)?.8:-.8);
        FHitResult Ground;
        if(!S.World->LineTraceSingleByChannel(Ground,Next+Up*250.,Next-Up*600.,ECC_Visibility,Params)||Ground.ImpactNormal.Z<.62) {
            Heading=-Heading;continue;
        }
        FStamp Print;
        Print.At=Ground.ImpactPoint;Print.Normal=Ground.ImpactNormal;Print.Surface=Ground.GetComponent();
        Print.Along=Heading;Print.Radius=Pad;Print.Amount=Rng.FRandRange(.2f,.8f);Print.Moisture=Rng.FRand();
        Print.Seed=uint32(k);Print.Level=Level;
        Paint(Print);++Painted;
        P=Ground.ImpactPoint+Up*R;
        if(k%10==0) {
            const V Out=V(Rng.FRandRange(-1.f,1.f),Rng.FRandRange(-1.f,1.f),0.).GetSafeNormal();
            FHitResult Wall;
            const V From=P+Up*Rng.FRandRange(0.f,500.f);
            if(S.World->LineTraceSingleByChannel(Wall,From,From+Out*900.,ECC_Visibility,Params)&&FMath::Abs(Wall.ImpactNormal.Z)<.62) {
                FStamp Palm=Print;
                Palm.At=Wall.ImpactPoint;Palm.Normal=Wall.ImpactNormal;Palm.Surface=Wall.GetComponent();
                Palm.Along=Up;Palm.Shape=EShape::Palm;
                Paint(Palm);++Painted;
                Drip(Wall.ImpactPoint,Wall.ImpactNormal,Wall.GetComponent(),Pad*.35,.6,uint32(k),Level);
            }
        }
    }
    UE_LOG(LogTemp,Display,TEXT("Residue scatter painted %d deposits into %d tiles"),Painted,Tiles.Num());
}

// Test route. The player starts on the road in front of a canvas awning,
// walks in under it, feeds at the shop front and walks back out. Rain
// then falls on a trail that is partly sheltered. Residue time runs
// faster during the rain so a few minutes of weather fit in the take.
bool FResidue::RouteStart(V& Start)
{
    if(!Route) return false;
    // Shops open as the player arrives, so work from the plan of the
    // nearest canvas awning. The real shop front is found on arrival.
    const V Home(-561,0,95);
    double Near=DBL_MAX;
    for(int32 Site:S.Shops) {
        const auto& B=S.Sites[Site];
        if(B.Front.StartsWith(TEXT("repair"))||B.Front.StartsWith(TEXT("diner"))||
           B.Front.StartsWith(TEXT("pharmacy"))||B.Front.StartsWith(TEXT("market"))) continue;
        const V Origin(FInvasion::City(FMath::RoundToInt(B.Center.X/CityBlockCm))*FInvasion::Spacing*CityBlockCm,0,0);
        const V Arm=B.Center-Origin;
        for(V N:{V(-FMath::Sign(Arm.X),0,0),V(0,-FMath::Sign(Arm.Y),0)}) {
            if(N.IsNearlyZero()) continue;
            const V Bay=B.Center+N*952.+(Up^N)*(-.5*249.);
            const double D=V::DistSquared2D(Bay,Home);
            if(D<Near) {Near=D;RouteOut=N;RouteSide=Up^N;RouteFacade=V(Bay.X,Bay.Y,0.)-N*100.;}
        }
    }
    if(Near==DBL_MAX) {UE_LOG(LogTemp,Error,TEXT("Residue route found no canvas awning"));Route=false;return false;}
    Start=RouteFacade+RouteOut*900.-RouteSide*260.+Up*100.;
    RouteEye=TPair<V,V>(RouteFacade+RouteOut*900.+RouteSide*450.+Up*330.,RouteFacade+RouteOut*200.+Up*60.);
    UE_LOG(LogTemp,Display,TEXT("Residue route awning plan %s out %s start %s"),*RouteFacade.ToCompactString(),*RouteOut.ToCompactString(),*Start.ToCompactString());
    return true;
}
void FResidue::Still(const FString& Name)
{
    // A recorded take keeps every frame itself; a screenshot request or a
    // GPU profile would change its viewport format mid-take.
    if(S.Recording()) {
        UE_LOG(LogTemp,Display,TEXT("Residue still %s is recorded frame %04d at %.2f s, tiles %d"),*Name,S.Frame-48,S.Time,Tiles.Num());
        return;
    }
    const FString Folder=FPaths::ProjectSavedDir()/TEXT("Residue");
    IFileManager::Get().MakeDirectory(*Folder,true);
    FScreenshotRequest::RequestScreenshot(Folder/(Name+TEXT(".png")),false,false);
    UE_LOG(LogTemp,Display,TEXT("Residue shot %s at %.2f s, clock %.1f s, rain %.2f, wet %.2f, tiles %d, load %.2f"),
        *Name,S.Time,Clock,S.RainIntensity(),S.Wet,Tiles.Num(),Trails.IsEmpty()?0.:Trails[0]->Load);
}

// Stills of what the player left: the gameplay camera turned toward it,
// a view from above, one from street level along the trail and close
// views of the last handprints on a wall and on glass.
void FResidue::PlanViews(bool Trail)
{
    Views.Reset();
    // A still is useless if a tree, awning or the creature sits between
    // the eye and the residue: swing the eye around the target until the
    // line is clear, otherwise bring it in to the first obstacle.
    FCollisionQueryParams Clear(SCENE_QUERY_STAT(ResidueView),true);
    for(auto* G:{&S.Player,&S.Rival,&S.Scout})
        for(const UPrimitiveComponent* C:{(UPrimitiveComponent*)G->Body,(UPrimitiveComponent*)G->Hide,(UPrimitiveComponent*)G->Legs,(UPrimitiveComponent*)G->Tendon})
            if(C) Clear.AddIgnoredComponent(C);
    auto Eye=[&](V From,V To){
        const V Off=From-To;
        FHitResult Block;
        for(const double Turn:{0.,35.,-35.,70.,-70.,110.,-110.,150.,-150.,180.}) {
            const V Try=To+Off.RotateAngleAxis(Turn,Up);
            // The creature keeps moving while the stills are taken, so keep
            // the line well clear of it as well as of the street.
            const bool Body=S.Player.Body&&FMath::PointDistToSegment(S.Player.Pos(),To,Try)<S.Player.Radius()*2.2;
            if(!Body&&!S.World->LineTraceSingleByChannel(Block,To+(Try-To).GetSafeNormal()*20.,Try,ECC_Visibility,Clear)) return TOptional<TPair<V,V>>(TPair<V,V>(Try,To));
        }
        S.World->LineTraceSingleByChannel(Block,To+Off.GetSafeNormal()*20.,From,ECC_Visibility,Clear);
        const V In=Block.bBlockingHit?To+(Block.Location-To)*.85:From;
        return TOptional<TPair<V,V>>(TPair<V,V>(In,To));
    };
    // Frame the part of the trail the creature has left behind: a giant
    // standing on its own last prints hides them from every side.
    TArray<FMark> Behind;
    const double Clearance=S.Player.Body?S.Player.Radius()*2.5:0.;
    for(const FMark& M:PrintMarks)
        if(!S.Player.Body||V::Dist2D(M.At,S.Player.Pos())>Clearance) Behind.Add(M);
    const TArray<FMark>& Marks=Behind.Num()>=4?Behind:PrintMarks;
    const int32 N=Marks.Num();
    if(Trail&&N>=4) {
        const int32 First=FMath::Max(0,N-40);
        V Mid=V::ZeroVector;
        for(int32 i=First;i<N;++i) Mid+=Marks[i].At;
        Mid/=double(N-First);
        const V P0=Marks[First].At,P1=Marks[N-1].At;
        V D=P1-P0;D.Z=0.;
        D=D.IsNearlyZero()?Dir(S.Player.Facing):D.GetSafeNormal();
        const double Rad=Marks.Last().Radius;
        const double Span=FMath::Max(V::Dist2D(P0,P1),Rad*10.);
        const V Side=(Up^D).GetSafeNormal();
        // The close view picks a recent print clear of the creature.
        V Close=Marks[FMath::Max(First,N-8)].At;
        const double Body=S.Player.Body?S.Player.Radius()*2.5:0.;
        for(int32 i=N-3;i>=First;--i)
            if(!S.Player.Body||V::Dist2D(Marks[i].At,S.Player.Pos())>Body+Rad*3.) {Close=Marks[i].At;break;}
        Views.Add({TEXT("trail-game"),{},Mid});
        Views.Add({TEXT("trail-roof"),Eye(Mid-D*Span*.35+Side*Span*.3+Up*(Span*.85+350.),Mid),{}});
        Views.Add({TEXT("trail-street"),Eye(P0-D*FMath::Min(Span*.12+Rad*3.,1400.)+Side*FMath::Min(Rad*1.5,500.)+Up*FMath::Clamp(Rad*1.1,150.,420.),P0+D*Span*.55),{}});
        Views.Add({TEXT("trail-close"),Eye(Close+Up*(Rad*5.+60.)-D*Rad*4.+Side*Rad*2.,Close),{}});
    }
    for(const auto& [Mark,Name]:{TPair<const TOptional<FMark>*,const TCHAR*>(&WallMark,TEXT("wall")),TPair<const TOptional<FMark>*,const TCHAR*>(&GlassMark,TEXT("glass"))}) {
        if(!Mark->IsSet()) continue;
        const FMark& M=Mark->GetValue();
        Views.Add({FString(Name)+TEXT("-close"),Eye(M.At+M.Normal*FMath::Max(140.,M.Radius*6.)+Up*15.,M.At-Up*M.Radius*.8),{}});
        Views.Add({FString(Name)+TEXT("-wide"),Eye(M.At+M.Normal*FMath::Max(450.,M.Radius*16.)+Up*60.,M.At-Up*M.Radius*2.),{}});
        Views.Add({FString(Name)+TEXT("-game"),{},M.At});
    }
    UE_LOG(LogTemp,Display,TEXT("Residue views %d, prints %d"),Views.Num(),N);
}

bool FResidue::RunViews(float Dt)
{
    if(ViewIndex<0) return false;
    if(ViewIndex>=Views.Num()) {
        ViewIndex=-1;ViewEye.Reset();GameView=false;
        if(Reviewing) UGameplayStatics::SetGlobalTimeDilation(S.World,1.f);
        return false;
    }
    // Hold the world still for review stills, so a coasting giant or its
    // dust does not walk into the frame.
    if(Reviewing&&ViewIndex==0&&ViewHold==0) UGameplayStatics::SetGlobalTimeDilation(S.World,.002f);
    const FView& View=Views[ViewIndex];
    if(ViewHold==0) {ViewEye=View.Eye;GameView=!View.Eye.IsSet();}
    // The gameplay camera, turned by the player toward the residue.
    if(GameView&&View.Face.IsSet()&&S.Player.Body) {
        S.View.Yaw=(View.Face.GetValue()-S.Player.Pos()).Rotation().Yaw;
        S.View.Pitch=-24.;
    }
    ++ViewHold;
    // Let the temporal upscaler and exposure settle, then hold the view
    // for the frame the screenshot reads.
    if(ViewHold==16) Still(View.Name+ViewSuffix);
    if(ViewHold>=19) {ViewHold=0;++ViewIndex;}
    return true;
}

// Test takes only: the climb review presses a hand onto the nearest pane
// of glass the way a climbing hand does, so the film is in every take.
bool FResidue::TouchGlass()
{
    if(!S.Player.Body||Trails.IsEmpty()) return false;
    FCollisionQueryParams Params(SCENE_QUERY_STAT(ResidueGlass),false);
    for(auto* G:{&S.Player,&S.Rival,&S.Scout})
        for(const UPrimitiveComponent* C:{(UPrimitiveComponent*)G->Body,(UPrimitiveComponent*)G->Hide,(UPrimitiveComponent*)G->Legs,(UPrimitiveComponent*)G->Tendon})
            if(C) Params.AddIgnoredComponent(C);
    const V P=S.Player.Pos();
    // The nearest pane: a glazing part is thin along its own X axis, so
    // press on the face turned toward the creature.
    double Best=1.e12;FHitResult Pane;
    for(const auto& [Component,Part]:S.Parts) {
        if(!Component||!Part.Glazing()) continue;
        const V Centre=Component->Bounds.Origin;
        const double D=V::DistSquared(Centre,P);
        if(D>=Best||D>FMath::Square(4000.)) continue;
        V Face=Component->GetForwardVector();
        if((Face|(P-Centre))<0.) Face=-Face;
        TArray<FHitResult> Hits;
        S.World->LineTraceMultiByObjectType(Hits,Centre+Face*150.,Centre-Face*20.,FCollisionObjectQueryParams(FCollisionObjectQueryParams::AllObjects),Params);
        for(const auto& H:Hits) if(H.GetComponent()==Component) {Best=D;Pane=H;break;}
    }    if(Best>1.e11) {UE_LOG(LogTemp,Warning,TEXT("Residue review found no glass near the climb"));return false;}
    const double Load=FMath::Max(.6,Trails[0]->Load);
    const double Pad=S.Player.Radius()*(S.Player.Form==2?.19:.29);
    WallTouch(Pane.ImpactPoint,Pane.ImpactNormal,Pane.GetComponent(),-Up,FMath::Max(22.,Pad*1.1),.9,1.,0.,Load,Mix(977u),1);
    GlassMark=FMark{Pane.ImpactPoint,Pane.ImpactNormal,FMath::Max(22.,Pad*1.1)};
    UE_LOG(LogTemp,Display,TEXT("Residue review glass touch on %s at %s"),*Pane.GetComponent()->GetName(),*Pane.ImpactPoint.ToCompactString());
    return true;
}

void FResidue::ReviewInput(FInputFrame& I,float Dt)
{
    I=FInputFrame();
    const double Since=S.Time-ReviewStart;
    switch(ReviewStage) {
    case 0:
        if(Since<.05&&!GlassTouched&&FParse::Param(FCommandLine::Get(),TEXT("StreetStriderClimb"))) {GlassTouched=true;TouchGlass();}
        // A fresh touch needs a few visual updates to appear before the
        // world is held still for the stills.
        if(Since>=(ProfileAt>0.?7.:GlassTouched?1.5:.5)) {PlanViews(true);ViewSuffix=TEXT("-fresh");ViewIndex=0;ViewHold=0;ReviewStage=1;}
        break;
    case 1:
        if(!RunViews(Dt)) {ReviewStage=2;ReviewStart=S.Time;S.Rainfall=1.f;RouteLapse=60.;UE_LOG(LogTemp,Display,TEXT("Residue review rain"));}
        break;
    case 2:
        if(Since>=10.) {S.Rainfall=0.f;ReviewStage=3;ReviewStart=S.Time;}
        break;
    case 3:
        if(Since>=3.) {RouteLapse=1.;ViewSuffix=TEXT("-after-rain");ViewIndex=0;ViewHold=0;ReviewStage=4;}
        break;
    case 4:
        if(!RunViews(Dt)) {
            ReviewStage=5;UE_LOG(LogTemp,Display,TEXT("Residue review done at %.2f s"),S.Time);
            // A recorded take ends itself and writes its frames.
            if(!S.Recording()) FPlatformMisc::RequestExit(false,TEXT("Residue review"));
        }
        break;
    default: break;
    }
}

void FResidue::RouteInput(FInputFrame& I,float Dt)
{
    if(!Route) {if(Reviewing) ReviewInput(I,Dt);return;}
    if(!S.Player.Body) return;
    const double Now=S.Time;
    const V P=S.Player.Pos();
    if(Now<.1&&!Trails.IsEmpty()) Trails[0]->Load=1.3;
    if(!RouteProbed&&Now>.4) {
        RouteProbed=true;
        // The shop has opened. Seat the route on its actual front.
        FCollisionQueryParams Params(SCENE_QUERY_STAT(ResidueRoute),false);
        Params.AddIgnoredComponent(S.Player.Body);
        FHitResult Face,Ground;
        // Walk in from the road until a building wall or pane faces
        // straight back out: skip trees, poles, rails and kerbs.
        auto Building=[&](const FHitResult& H) {
            auto* C=H.GetComponent();
            if(!C) return false;
            if(S.Buildings.Contains(C)) return true;
            const auto* Part=S.Parts.Find(C);
            return Part&&(Part->Kind==FPart::Wall||Part->Kind==FPart::Column||Part->Glazing());
        };
        V Probe=RouteFacade+RouteOut*700.+Up*140.;
        bool Found=false;
        for(int32 Try=0;Try<12&&!Found;++Try) {
            if(!S.World->LineTraceSingleByChannel(Face,Probe,Probe-RouteOut*1600.,ECC_Visibility,Params)) break;
            if(!Face.bStartPenetrating&&(Face.ImpactNormal|RouteOut)>.9&&Building(Face)) Found=true;
            else Probe=Face.ImpactPoint-RouteOut*(Face.bStartPenetrating?40.:6.);
        }
        if(Found) {
            const V Foot=Face.ImpactPoint+RouteOut*60.;
            S.World->LineTraceSingleByChannel(Ground,Foot+Up*60.,Foot-Up*500.,ECC_Visibility,Params);
            RouteFacade=V(Face.ImpactPoint.X,Face.ImpactPoint.Y,Ground.bBlockingHit?Ground.ImpactPoint.Z:RouteFacade.Z);
        } else UE_LOG(LogTemp,Warning,TEXT("Residue route found no shop front behind the awning"));
        FPart Lump;
        Lump.Kind=FPart::Meat;Lump.Finish=TEXT("cut");Lump.Size=V(59,46,41);Lump.Food=18;
        Lump.Center=RouteFacade+RouteOut*110.+RouteSide*230.+Up*22.;
        S.Add(Lump);
        RouteEye=TPair<V,V>(RouteFacade+RouteOut*900.+RouteSide*450.+Up*330.,RouteFacade+RouteOut*200.+Up*60.);
        // A reference swatch beside the route: a fresh slick, a drag and
        // a palm on the front, so each take shows every kind of deposit.
        auto Onto=[&](V From,V Ray,FStamp Stamp) {
            FHitResult Hit;
            if(!S.World->LineTraceSingleByChannel(Hit,From,From+Ray,ECC_Visibility,Params)) return;
            Stamp.At=Hit.ImpactPoint;Stamp.Normal=Hit.ImpactNormal;Stamp.Surface=Hit.GetComponent();
            Paint(Stamp);
        };
        FStamp Swatch;
        Swatch.Moisture=1.;Swatch.Level=1;Swatch.Seed=901;
        Swatch.Shape=EShape::Slick;Swatch.Radius=42.;Swatch.Amount=.95;
        Onto(RouteFacade+RouteOut*330.-RouteSide*300.+Up*200.,-Up*400.,Swatch);
        Swatch.Shape=EShape::Belly;Swatch.Radius=26.;Swatch.Length=190.;Swatch.Amount=.6;Swatch.Along=RouteSide;Swatch.Seed=902;
        Onto(RouteFacade+RouteOut*460.-RouteSide*120.+Up*200.,-Up*400.,Swatch);
        {
            FHitResult Hit;
            const V From=RouteFacade+RouteOut*150.-RouteSide*330.+Up*150.;
            if(S.World->LineTraceSingleByChannel(Hit,From,From-RouteOut*400.,ECC_Visibility,Params))
                WallTouch(Hit.ImpactPoint,Hit.ImpactNormal,Hit.GetComponent(),-RouteSide,30.,.9,1.,0.,.6,903u,1);
        }
        // Handprints with runs on the shop glass under the awning and on
        // the pier past its end, where the rain reaches the wall.
        for(const double Along:{360.,1010.}) {
            // Shop glass ignores visibility traces; look for a pane first.
            FHitResult Wall;
            const V From=RouteFacade+RouteOut*150.+RouteSide*Along+Up*135.;
            TArray<FHitResult> Along3;
            S.World->LineTraceMultiByObjectType(Along3,From,From-RouteOut*400.,FCollisionObjectQueryParams(FCollisionObjectQueryParams::AllObjects),Params);
            bool Seated=false;
            for(const auto& H:Along3) {
                const auto* Part=H.GetComponent()?S.Parts.Find(H.GetComponent()):nullptr;
                if(Part&&Part->Glazing()) {Wall=H;Seated=true;break;}
            }
            if(!Seated&&!S.World->LineTraceSingleByChannel(Wall,From,From-RouteOut*400.,ECC_Visibility,Params)) continue;
            // The same touch a climbing hand leaves.
            WallTouch(Wall.ImpactPoint,Wall.ImpactNormal,Wall.GetComponent(),RouteSide,28.,.9,1.,0.,1.,uint32(904+Along),1);
            Swatch.Length=0.;
            int32 Facing;float Porosity;bool Glass,Anchored;
            Classify(Wall.GetComponent(),Wall.ImpactPoint,Wall.ImpactNormal,Facing,Porosity,Glass,Anchored);
            (Glass?GlassMark:WallMark)=FMark{Wall.ImpactPoint,Wall.ImpactNormal,28.};
            UE_LOG(LogTemp,Display,TEXT("Residue route wall swatch at %.0f cm: %s, glass %d, porosity %.2f"),Along,*Wall.GetComponent()->GetName(),Glass?1:0,Porosity);
        }
        UE_LOG(LogTemp,Display,TEXT("Residue route front %s hit %s"),*RouteFacade.ToCompactString(),Face.GetComponent()?*Face.GetComponent()->GetName():TEXT("none"));
    }
    // Walk in under the awning along the front, feed at the lump, walk
    // back out into the open road.
    // After the meal, step out past the street tree before turning along
    // the front, so the walk never pins itself against the trunk.
    const V Legs[]={RouteFacade+RouteOut*100.-RouteSide*260.,RouteFacade+RouteOut*100.+RouteSide*130.,
                    RouteFacade+RouteOut*540.+RouteSide*40.,RouteFacade+RouteOut*540.+RouteSide*560.,
                    RouteFacade+RouteOut*820.+RouteSide*640.};
    auto Go=[&](V Target,double Speed) {
        const V Way=Dir(Target-P);
        I.Move=Way*Speed;
        S.Player.Facing=Way;
        S.View.Yaw=Way.Rotation().Yaw;
    };
    if(S.Frame%48==0) UE_LOG(LogTemp,Display,TEXT("Residue route at %.1f s leg %d %s"),Now,RouteLeg,*P.ToCompactString());
    if(RouteLeg<5) {
        const V Target=Legs[RouteLeg];
        if(V::Dist2D(P,Target)<55.) {
            ++RouteLeg;
            UE_LOG(LogTemp,Display,TEXT("Residue route leg %d at %.2f s %s"),RouteLeg,Now,*P.ToCompactString());
            if(RouteLeg==2) RouteMeal=Now;
            if(RouteLeg==5) RouteRain=Now+7.;
        } else if(RouteLeg==2&&RouteMeal>=0.&&Now<RouteMeal+5.) {
            // Feed at the shop front before walking back out.
            const V Food=RouteFacade+RouteOut*120.+RouteSide*200.;
            S.Player.Facing=Dir(Food-P);
            S.View.Yaw=S.Player.Facing.Rotation().Yaw;
            I.Feed=true;
        } else Go(Target,.5);
        if(Now>40.&&RouteLeg<5) {RouteLeg=5;RouteRain=Now+7.;}
    }
    // Named stills take the frame's screenshot request; the video frames
    // every fourth step otherwise.
    bool Named=false;
    auto Shot=[&](const TCHAR* Name) {
        const FString Folder=FPaths::ProjectSavedDir()/TEXT("Residue");
        IFileManager::Get().MakeDirectory(*Folder,true);
        FScreenshotRequest::RequestScreenshot(Folder/FString::Printf(TEXT("%s.png"),Name),false,false);
        Named=true;
        UE_LOG(LogTemp,Display,TEXT("Residue shot %s at %.2f s, clock %.1f s, rain %.2f, wet %.2f, tiles %d"),Name,Now,Clock,S.RainIntensity(),S.Wet,Tiles.Num());
    };
    // Gameplay and close views pause the route clock.
    if(RouteRain>0.&&RunViews(Dt)) {RouteRain+=Dt;RouteLapse=1.;Named=true;}
    else if(RouteRain>0.) {
        // Fresh trail, a few minutes of drying, fifteen minutes of rain
        // and the street after it, in residue time.
        const double Into=Now-RouteRain;
        static const double Marks[]={-6.9,-.2,3.,7.,11.,19.};
        static const TCHAR* Names[]={TEXT("trail-fresh"),TEXT("trail-dried"),TEXT("rain-03m"),TEXT("rain-07m"),TEXT("rain-11m"),TEXT("after-rain")};
        // A late frame or float clock drift can skip a narrow time
        // window. Capture each crossing once, in order, even after a cut.
        if(NextRainView<UE_ARRAY_COUNT(Marks)&&Into>=Marks[NextRainView]) {
            const int32 k=NextRainView++;
            Shot(Names[k]);
            if(k==0||k==5) {
                PlanViews(true);
                Views.RemoveAll([](const FView& View){return View.Name.EndsWith(TEXT("-wide"))||View.Name==TEXT("trail-roof")||View.Name==TEXT("trail-street")||View.Name==TEXT("wall-game");});
                ViewSuffix=k==0?TEXT("-fresh"):TEXT("-after-rain");ViewIndex=0;ViewHold=0;
            }
        }
        if(Into<-6.) RouteLapse=1.;
        else if(Into<0.) RouteLapse=40.;
        else if(Into<15.) {S.Rainfall=1.f;RouteLapse=60.;}
        else {S.Rainfall=0.f;RouteLapse=60.;}
        if(Into>=20.) FPlatformMisc::RequestExit(false,TEXT("Residue route"));
    }
    if(!Named&&S.Frame%4==0&&FApp::CanEverRender()) {
        const FString Folder=FPaths::ProjectSavedDir()/TEXT("Residue")/TEXT("Frames");
        IFileManager::Get().MakeDirectory(*Folder,true);
        FScreenshotRequest::RequestScreenshot(Folder/FString::Printf(TEXT("%04d.png"),RouteShots++),false,false);
    }
}
bool FResidue::RouteCamera(FMinimalViewInfo& Out) const
{
    if(GameView) return false;
    const auto& Eye=ViewEye.IsSet()?ViewEye:RouteEye;
    if(!(Route||Reviewing)||!Eye.IsSet()) return false;
    Out.Location=Eye->Key;
    Out.Rotation=(Eye->Value-Eye->Key).Rotation();
    Out.FOV=52.f;
    return true;
}
