#pragma once
#include "Street.h"
#include "StreetTuning.h"
#include "Invasion.h"
#include "Flood.h"
#include "Rebar.h"
#include "Crowd.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/SphereComponent.h"
#include "Components/CapsuleComponent.h"
#include "Components/BoxComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "ProceduralMeshComponent.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Sound/SoundWave.h"

namespace Chaos {struct FCollisionEventData;}
class IPhysicsProxyBase;
using V = FVector;
using Rot = FRotator;
using Mesh = UStaticMeshComponent;
using Batch = UInstancedStaticMeshComponent;
using Skin = UProceduralMeshComponent;
using Mat = UMaterialInstanceDynamic;
constexpr double CityBlockCm = 5200;
inline const V Up = V::UpVector;
inline V Flat(V P) {return V(P.X,P.Y,0);}
inline V Dir(V P) {return Flat(P).GetSafeNormal();}

// A fixed upper and lower bone sharing a bend pole. The caller decides
// when the support must give way or the pelvis must be lowered.
struct FLegBend
{
    V Knee,Ankle,Natural;
    FLegBend(V Hip,V Foot,V Upper,V Lower,V Pole,V Incoming=V::ZeroVector,double Arc=DBL_MAX) {
        const V Ray=(Foot-Hip).GetSafeNormal(1.e-6,-Up);
        const double Min=FMath::Max(.026,FMath::Abs(Upper.Size()-Lower.Size())+.0001);
        const double Reach=FMath::Clamp(V::Dist(Hip,Foot),Min,Upper.Size()+Lower.Size()-.0001);
        const double Along=(Upper.SizeSquared()-Lower.SizeSquared()+Reach*Reach)/(2.*Reach);
        const V Forward=V::VectorPlaneProject(Pole,Ray).GetSafeNormal(1.e-6,V::ForwardVector);
        const double Radius=FMath::Sqrt(FMath::Max(0.,Upper.SizeSquared()-Along*Along));
        const V Centre=Hip+Ray*Along;
        Knee=Natural=Centre+Forward*Radius;
        Ankle=Hip+Ray*Reach;
        // A tilted tread can admit two bends a whole diameter apart.
        // Advance the previous bend around today's chord before contact
        // chooses a side. Only this rotation costs travel, not the
        // motion of the hip and foot or a change in flexion.
        if(!Incoming.IsZero()&&Arc<PI*Radius) {
            const V From=V::VectorPlaneProject(Incoming,Ray).GetSafeNormal(1.e-6,Forward);
            const double Turn=FMath::Atan2((From^Forward)|Ray,From|Forward);
            if(FMath::Abs(Turn)*Radius>Arc)
                Knee=Centre+FQuat(Ray,FMath::Sign(Turn)*Arc/Radius).RotateVector(From)*Radius;
        }
    }
    // The leg's reach sphere and the minimum separation of the
    // shoulder and pad bound the joint before the knee is solved.
    struct FSeat {
        V Surface,Vertical;
        double Rise,Depth;
        static FSeat Swing(V PadUp,V Above,double PadDepth,bool HasTread,V FromTread) {
            // A sweep can put the foot beyond the edge offered by
            // the probe. That slope still rolls the foot but cannot
            // lever the shoulder when there is no tread under it.
            if(!HasTread) return {Above,Above,0.,PadDepth};
            const double Gap=FMath::Max(.0,(FromTread|PadUp)-PadDepth);
            return {PadUp,Above,Gap,PadDepth};
        }
        V Axis() const {
            // A lifted toe may still roll toward the tread, but the
            // shoulder braces against its slope only as the pad seats.
            // Across the pad's depth the calf still clears that same
            // plane through ClearPad, independently of the hip.
            if(Rise<=0.) return Surface;
            if(Rise>=Depth) return Vertical;
            return FMath::Lerp(Surface,Vertical,FMath::SmoothStep(.0,Depth,Rise)).GetSafeNormal();
        }
        V Place(V Sole,V WithinReach,double MaxReach,double Minimum,V WristStep = V::ZeroVector) const {
            const V Along=Axis();
            // A running shoulder can slide along the paw's stroke.
            // Keep the distance across the lane, project the remaining
            // chord onto its reach circle, and spend at most that step.
            // The tread and knee limits below still take precedence.
            const double Excess=WithinReach.SizeSquared()-MaxReach*MaxReach;
            if(Excess>0.&&!WristStep.IsZero()) {
                const V Path=V::VectorPlaneProject(WristStep,Along);
                const double Path2=Path.SizeSquared(),Advance=-(WithinReach|Path);
                if(Advance>0.&&Path2>UE_SMALL_NUMBER) {
                    const double Chord2=FMath::Square(WithinReach|Along)+Advance*Advance/Path2;
                    const double Ratio=FMath::Sqrt(FMath::Max(.0,1.-Excess/Chord2));
                    WithinReach+=Path*FMath::Min(1.,(1.-Ratio)*Advance/Path2);
                }
            }
            const double Side=FMath::Sqrt(FMath::Max(0.,MaxReach*MaxReach-Minimum*Minimum));
            const V Run=V::VectorPlaneProject(WithinReach,Along).GetClampedToMaxSize(Side);
            const double Limit=FMath::Sqrt(FMath::Max(0.,MaxReach*MaxReach-Run.SizeSquared()));
            return Sole+Run+Along*FMath::Clamp(WithinReach|Along,Minimum,Limit);
        }
    };
    V HingePole(V Hip) const {
        return V::VectorPlaneProject(Knee-Hip,(Ankle-Hip).GetSafeNormal());
    }
    // Rotate around the hip-ankle chord, on the circle shared by both
    // bone lengths. Select the nearer arc that clears the bearing plane.
    void ClearTread(V Hip,V Normal,double Minimum) {
        if(((Knee-Ankle)|Normal)>=Minimum) return;
        const V Ray=(Hip-Ankle).GetSafeNormal();
        const V Axis=V::VectorPlaneProject(Normal,Ray);
        const double Gradient=Axis.Size();
        if(Gradient<1.e-6) return;
        const V Top=Axis/Gradient;
        const V Side=Ray^Top;
        const V Center=Ankle+Ray*((Knee-Ankle)|Ray);
        const double RadiusSq=V::DistSquared(Knee,Center);
        const double Rise=FMath::Min(FMath::Sqrt(RadiusSq),(Minimum-((Center-Ankle)|Normal))/Gradient);
        const double Across=FMath::Sqrt(FMath::Max(0.,RadiusSq-Rise*Rise));
        Knee=Center+Top*Rise+Side*(((Knee-Center)|Side)<0.?-Across:Across);
    }
    void ClearPad(V Hip,V Normal,double RestShin,double Crawl,double FreeRise) {
        // The knee clears the tread. Lifting a free ankle does not
        // lift that plane with it. A planted pad keeps the full bend.
        ClearTread(Hip,Normal,(.69-.39*Crawl)*RestShin-FreeRise);
    }
};

struct FStreetRoute
{
    FKey Key;
    const TCHAR* Name;
    const TCHAR* Goal;
    const TCHAR* File;
};
const TArray<FStreetRoute>& StreetRoutes();

struct FScan
{
    TArray<V> P,N;
    TArray<FVector2D> UV;
    TArray<FVector2D> Grain;
    TArray<FProcMeshTangent> Tangents;
    TArray<int32> Index;
    TArray<FColor> Bones,Weights;
    // The first loop carries the striking limb. The others carry feet.
    TArray<TArray<int32>> Rims;
    struct FInsertion {
        struct FWeight { int32 Vertex;float Draw,Lip,Sheath; };
        TArray<FWeight> Region;
        struct FGuide { int32 Vertex,Sample; float Influence,Distance; };
        TArray<FGuide> Collar;
        TArray<FIntPoint> Edges,Strip,Splits;
    };
    TArray<FInsertion> Insertions;
    // One relaxation stencil per geometric vertex. Texture seams share
    // the same neighbourhood, even where an atlas uses multiple corners.
    struct FFanPoint {
        int32 Vertex,Start,End;
        double Influence;
    };
    TArray<FFanPoint> ShoulderFan;
    TArray<int32> ShoulderNeighbours;
    TArray<FIntPoint> ShoulderCopies;
    void BindShoulder(const TArray<int32>& Weld);
    TArray<int32> Extended,Adjacent,ArmFaces;
    TArray<FVector2f> GrainSlope;
    TArray<float> RestArea2;
    static constexpr int SweepBatch=3*48;
    static constexpr int FoldBatch=SweepBatch/3;
    TArray<int32> SweepStart,SweepCorners;
    int FoldStart[4]{};
    TConstArrayView<int32> SweepGroup(int Group) const
    {
        return MakeConstArrayView(SweepCorners).Slice(SweepStart[Group],SweepStart[Group+1]-SweepStart[Group]);
    }
    void BindSweeps();
    void BindFans(const TArray<int32>& Weld);
    // One pad width, including its available elastic draw.
    static double SeatReach(double Stretch) {return .21*Stretch;}
    void ReleaseFolds(TArray<V>& Surface,bool Open,TConstArrayView<FProcMeshVertex> Submitted={},TConstArrayView<int> Changed={}) const;
    TConstArrayView<int32> StrokeCorners(int First,int Common) const;
    TArray<V> MantleFlow,CompressionFlow;
    TArray<float> SocketFree;
    V OpenPressure(int i) const { return CompressionFlow[i]*double(SocketFree[i]); }
    // The vulnerable organ shares the moving surface, including its
    // texture seams. The feeding target is one of those same vertices.
    int32 Heart=INDEX_NONE;
    struct FVein { int32 Vertex; float Weight; };
    TArray<FVein> Veins;
    double RestVolume=0;
    double LegShare[4]{},SectionRatio[4]{};
    void BindLegMass();
    static double Pressurize(TArray<V>& Mesh,const TArray<V>& Flow,const TArray<int32>& Faces,
        V Origin,double Target,double Inward,double Outward,double* Loss=nullptr);
    TArray<FIntPoint> Fan;
    TArray<int32> NextCopy;
    // A stitched edge can border two triangles. Keep both counts because
    // opening a shoulder removes the cap, including its half of that edge.
    struct FStretchEdge {
        double RestSquared;
        int32 Vertex;
        uint16 Closed,Open;
    };
    TArray<FStretchEdge> StretchEdges;
    TArray<int32> StretchOffset;
    void LoadRoots(const FString& Path);
    double PadBulk(const TArray<V>& Mesh,int Leg) const;
    double AnkleDiameter(const TArray<V>& Mesh,int Leg) const;
    V Pads[4]{},Hips[4]{},Knees[4]{};
    TArray<int32> Soles[4];
    // The rolling ankle path for each shoe, sampled once per scan.
    TArray<FVector2D> ShoeRoll[2];
    FBox Outsole[2];
    // X is the atlas corner, Y the matching smooth normal across UV seams.
    TMap<int32,FIntPoint> HemSlots,YokeSlots;
    int32 PedestrianPoints=0; // original grip and survey landmarks, before refining the fabric
    TArray<int32> HemFaces,YokeFaces;
    void BindHem(double Hem);
    void PreparePedestrian();
    FVector2D AnkleLift(int Side,double Angle) const;
    struct FFibre {
        int32 Vertex,Section;
        float Fraction,Influence;
    };
    TArray<FFibre> Calves[4];
    struct FAnkleBind {int32 Vertex,Leg; double Carry;};
    TArray<FAnkleBind> AnkleBind;
    void SettleCalf(TArray<V>& Surface,TArray<V>& Prior,int Leg,double Limit2,bool Open,
                    TFunctionRef<V(int,V)> Constrain) const;
    TArray<int32> LimbFaces[4];
    // Skinning tags continue up to the shoulder. Only the sole and
    // the lower calf take their contact tangent from the ankle.
    double PadInfluence(int Id,bool Loaded) const
    {
        const int Bone=Bones[Id].R;
        if(!Bone||Bone>12||P[Id].Z>=.59) return 0.;
        return (1.-Weights[Id].A/255.)*(1.-FMath::SmoothStep(Loaded?.107:.19,.59,P[Id].Z));
    }
    bool PadFace(int First) const
    {
        // The falloff ends at the same height in swing and in stance.
        for(int t=0;t<3;++t) if(PadInfluence(Index[First+t],false)>0.) return true;
        return false;
    }
    template<typename Visitor>
    void FoldCorners(int Leg,int Start,int Visible,int Prior,Visitor&& Visit) const
    {
        const auto& Faces=LimbFaces[Leg];
        const int Stop=FMath::Min(Start+FoldBatch,Faces.Num());
        const int Last=Faces[Stop-1];
        if(Last<Visible&&(!Prior||Last<Prior)) {
            for(int Id:SweepGroup(FoldStart[Leg]+Start/FoldBatch)) Visit(Id,Prior!=0);
            return;
        }
        // A cap can be present in only one of the two poses.
        // Walk the exact prefix if the batch straddles either end.
        for(int j=Start;j<Stop&&Faces[j]<Visible;++j)
            for(int t=0;t<3;++t) Visit(Index[Faces[j]+t],Faces[j]<Prior);
    }
    int32 Material=0;
    bool VehicleGlass=false;
    void PrepareGlass(FScan& Glazing);
};
struct FTissue
{
    TArray<V> Offsets,Rates,Force;
    bool Awake=false;
    void Strike(V At,V Outward,double Speed);
    void Step(double Dt);
    V Sample(V P) const;
};
struct FTendon
{
    static constexpr int Segments=8;
    static constexpr double LinkSpring=2130.,LinkDamping=65.;
    V P[Segments+1]{},Speed[Segments+1]{};
    V LastRest[Segments-1]{};
    bool Active=false;
    V LastDrive=V::ZeroVector,DrawRate=V::ZeroVector;
    V Withdraw(V Drive,V Seat,double Rate,double Dt);
    // The last palm velocity is relative to the moving torso. It stays
    // with the wrist after the object leaves the hand.
    V PalmVelocity=V::ZeroVector;
    // Measured shoulder-to-wrist vector at the last loaded grip.
    V GripSpan=V::ZeroVector;
    // Material contacts on the near side of a braced panel, relative
    // to the published wrist. No reference to the released body.
    static constexpr int Fingers=5,FingerRows=17,FingerSides=9;
    struct FGripSeat { V Tip[Fingers]; };
    TOptional<FGripSeat> GripEnds;
    double Palm=0.,GripVolume=0.;
    // Fraction of the last requested knot that could not clear the socket.
    double KnotLoss=0.;
    // Last loaded posture. A guard can interrupt the wrist's return
    // without restarting the release of weight through the hips.
    double GripHeft=0.,LiftDrive=0.,UnloadAge=0.;
    V ReleaseArc(double Age,double Radius) const {
        // Critically damped follow-through. At t=0 the derivative is
        // the grip velocity. The largest excursion occurs at t=1/13.
        return PalmVelocity.GetClampedToMaxSize(Radius*8.)*(Age*FMath::Exp(-13.*Age));
    }
    void Advance(V Root,V Tip,V Outlet,double Radius,double Stretch,double Compression,double Gravity,double Unloaded,double Dt,
        double Brace=0.,double Pad=0.,double Shortening=0.,bool FreeReturn=false);
    V At(double U) const;
};
struct FCreature;
struct FSkinStrip
{
    static constexpr int Forearm=33,ArmRows=Forearm+17;
    static void ClearArm(const FStreet& Street,V Root,TArray<V>& Mesh,int Pitch,double Radius,TConstArrayView<int32> Faces);
    TArray<V> P,N;
    TArray<FVector2D> UV,Grain;
    TArray<FColor> Color;
    TArray<int32> Indices;
    TArray<FProcMeshTangent> T;
    static bool SleeveAcross(const FCreature& G,V Root,const TArray<V>& SkinPoints,int Pitch,const FHitResult& Lip,V Grip);
    void PublishBundle(UProceduralMeshComponent* Mesh,int Section,int Rows,int Sides,bool Fresh);
    void Join(const FCreature& G,const FScan& D,int Site,int Base,int Rows,int Neck,bool New);
};
struct FCreature
{
    FTendon Flexor;
    double ArmVolume=0.;
    float WeightScale=1.f;
    float PhysicalMass() const {return Mass*WeightScale;}
    bool GuardFaces(V Incoming) const {
        return Stun<=0.f&&FMath::Abs(Incoming.Z)<.79&&
            (Facing|Incoming)<(Form==1?-.19:Form==2?-.58:-.36);
    }
    bool Deflects(V Incoming,float ClosingParry=0.f) const {
        return (Parry>0.f||ClosingParry>0.f)&&GuardFaces(Incoming);
    }
    double CatchWindow(const FCreature& Attacker,double Timing) const {
        const double Dexterity=Form==1?1.18:Form==2?.88:1.;
        return Timing*Dexterity*(1.16-.24*Attacker.Power);
    }
    bool CanCatch(const FCreature& Attacker,double Age,double Timing,float ClosingParry=0.f) const {
        return Deflects(Attacker.Strike,ClosingParry)&&
            Age>0.&&Age<=CatchWindow(Attacker,Timing)&&Attacker.Power>=.38f&&
            Attacker.PhysicalMass()<=PhysicalMass()*(Form==2?1.77:2.86)&&
            Swing<=0&&Charge<=0&&Squeeze<=0&&!Trapped&&Energy>=8.f;
    }
    // The part of the mantle paid out to form the arm is also the
    // severable mass and the mass behind a blow, at every growth stage.
    static double StrikingFraction(double Effort) { return .1+.14*FMath::Clamp(Effort,0.,1.); }
    double StrikingFraction() const { return StrikingFraction(Power); }
    double StrikingMass() const { return Mass*StrikingFraction(); }
    // A heavier knot takes longer to extend. At a given drive the
    // stroke time grows with the square root of the accelerated mass.
    static double StrokeRate(double Effort) { return FMath::Sqrt(.1/StrikingFraction(Effort)); }
    double StrokeRate() const { return StrokeRate(Power); }
    static float LungeSpeed(float Effort) { return 72+138*Effort; }
    float AdvanceStroke(float Dt) const {
        if(Connected) return Dt/(1.f+3.f*Shove);
        if(Swing<=.16f) return Dt;
        const double Rate=StrokeRate();
        const double Out=FMath::Min(double(Dt),(Swing-.16f)/Rate);
        return float(Out*Rate+(Dt-Out));
    }
    bool OpenShoulder=false;
    V Socket(const TArray<int32>& Rim) const;
    struct FBulk { double Total,Arm; V Centre; };
    FBulk MeasureBulk(const FScan& D) const;
    FIntPoint TestForearm(int Pitch) const;
    void SkinJoin(int Index,double S,FVector2D& UV,FVector2D& Grain,FColor& Color,FProcMeshTangent& Tangent) const;
    USphereComponent* Body=nullptr;
    FString Anatomy;
    Skin* Hide=nullptr;
    // The compressed layer follows the mantle component between
    // steps, even when a new stance takes over the same contact.
    struct FPrint {
        TWeakObjectPtr<Skin> Mesh;
        TArray<V> Compression;
        FBox Bounds{ForceInit};
        static V Position(const FPrint* History,TConstArrayView<FProcMeshVertex> SkinPoints,int Id) {
            const V P=SkinPoints[Id].Position;
            return History?P+History->Compression[Id]:P;
        }
    };
    TSharedPtr<FPrint> ContactPrint;
    const FPrint* LastPrint() const;
    V SocketVertex(int i) const;
    Skin* Ribbons=nullptr;
    Skin* Tendon=nullptr;
    Skin* Fibres=nullptr;
    TWeakObjectPtr<UPrimitiveComponent> Torn;
    V TearAt=V::ZeroVector;
    float TearTime=0,TensionPeak=0;
    int32 CutCenter=INDEX_NONE;
    struct FTie {
        int32 Mantle,Limb;
        double Peak=0.;
        V RootSpan=V::ZeroVector,TipSpan=V::ZeroVector;
    };
    static constexpr int Bundles=13,TieRings=14,TieSides=7;
    TArray<FTie> TearLinks;
    TWeakObjectPtr<UPrimitiveComponent> Grip;
    float Chew=0,Gulp=0,ReachTime=0;
    float GripMass=0;
    int GripSide=1;
    // Longest span actually under load on this grip. The food can
    // move by a whole body radius between Eat and the skin solve.
    double GripReach=0.;
    struct FFeedingStroke {
        V Offset;
        double Gather;
        bool Held;
    };
    FFeedingStroke FeedingStroke() const {
        if(GripReach>0.&&Feeding&&!Ingest.IsZero()) if(const auto* Food=Grip.Get()) {
            const V D=Food->GetComponentLocation()-Pos();
            const double Pulled=FMath::Max(0.,GripReach-D.Size());
            // Only the tissue outside the body can bunch at the lip.
            return {D,FMath::Clamp(Pulled/FMath::Max(double(Radius()),GripReach-Radius()),0.,1.),true};
        }
        return {LastMouthful,0.,false};
    }
    // The muscle loads before the teeth close. Only the closing
    // stroke transfers mass, even if a timestep crosses a cycle.
    static constexpr float DodgeCost=18.f;
    bool ReadyToAct() const { return Stun<=0&&Cool<=0&&Swing<=0; }
    static constexpr float LiftThreshold=.44f;
    float ChargeLimit() const {return FMath::Min(1.f,(Energy-10)/30+.001f);}
    static constexpr float BitePeriod=.31f;
    static constexpr float BiteStart=.32f;
    static constexpr float BiteEnd=.63f;
    static constexpr float SwallowTime=.72f*BitePeriod;
    static constexpr double LipGap=.19;
    static float Mouthfuls(float Elapsed) {
        const float Cycles=Elapsed/BitePeriod;
        return FMath::FloorToFloat(Cycles)+FMath::SmoothStep(BiteStart,BiteEnd,FMath::Frac(Cycles));
    }
    double JawLoad() const {
        const double Stroke=FMath::Frac(double(Chew)/BitePeriod);
        return FMath::SmoothStep(.04,double(BiteStart),Stroke)*(1.-FMath::SmoothStep(double(BiteEnd),.86,Stroke));
    }
    float CatchVolume(float Before,float RemainingKg,double Approach,double Mouth) const {
        // Once per new cut. Only an arrival fast enough to cross the lip
        // clearance during closure carries an impact distinct from chewing.
        if(RemainingKg<=0.f||RemainingKg!=GripMass||Mouth<=0.||
           Mouthfuls(Before)>0.f||Mouthfuls(Chew)<=0.f) return 0.f;
        const double Overrun=Approach*(BiteEnd-BiteStart)*BitePeriod/Mouth-LipGap;
        const double Share=RemainingKg/(PhysicalMass()+RemainingKg);
        return float(FMath::Clamp(Overrun*Share,0.,.29));
    }
    V LastMouthful=V::ZeroVector;
    V Throat=V::ForwardVector;
    // Already paid into body mass. Keep the removed material in the
    // jaw's local frame until the same swallow takes it under the skin.
    struct FMouthCut {
        FQuat Turn=FQuat::Identity;
        V Centre=V::ZeroVector,Span=V::ZeroVector;
        float Taken=0.f;
    } MouthCut;
    // Keep the last world contact even when a fracture destroys the
    // receiver. ContactLocal follows the surviving face through rotation.
    V ContactPoint=V::ZeroVector,ContactLocal=V::ZeroVector;
    V ImpactSeat=V::ZeroVector;
    int32 StruckVertex=INDEX_NONE;
    // Material coordinates on a live, deforming receiver. The rigid
    // body alone cannot follow the last stride or the dent in the coat.
    struct FFleshSeat {
        TWeakObjectPtr<Skin> Surface;
        int32 Layer=0,Triangle=INDEX_NONE;
        FIntVector Vertices=FIntVector::ZeroValue;
        V Weight=V::ZeroVector;
        void Bind(Skin* Mesh,int32 Section,int32 First,V Barycentric);
        V Knuckle=V::ZeroVector;
        // The pad gives back its compressed thickness as the loaded
        // skin and shoulder separate. Measure both ends in the same
        // pose. Whole-body translation does not unload the joint.
        static constexpr double PadTravel=.49;
        double ShortestChord=DBL_MAX;
        double UnrollPad(double Chord,double Pad) {
            ShortestChord=FMath::Min(ShortestChord,Chord);
            return Pad>0.?FMath::SmoothStep(.0,PadTravel*Pad,Chord-ShortestChord):0.;
        }
        void Bear(const FStreet& Street,const FCreature& Hand,const FCreature& Other,
                  int Pitch,TArray<V>& Points,TArray<V>& Flow);
        void Imprint(const FCreature& Hand,FCreature& Other) const;
        static double Bulge(double Depth,double R) {return .39+.61*FMath::SmoothStep(.08,.81,Depth/R);}
        static double WristSpan(double Reach,double Pad,double R);
        TOptional<V> Location() const;
    } StrikeSeat;
    // A clear outward sweep is provisional until the carried root has
    // finished its step. Keep only the unpaid interval, never a target.
    struct FFreeStroke {
        V Root,From,To;
        double Radius;
        float Before,Timer,Step;
        TWeakObjectPtr<UPrimitiveComponent> Grazed;
    };
    TOptional<FFreeStroke> FreeStroke;
    enum class EEvasion : uint8 { None, Step, Late };
    EEvasion Evaded=EEvasion::None;
    TWeakObjectPtr<UPrimitiveComponent> Receiver;
    static constexpr float ImpactDuration=.115f;
    static constexpr float HitCooldown=.067f;
    static constexpr double CoreStopSpeed(bool Unbraced) {return Unbraced?49.:144.;}
    float WoundDelay=0.f;
    static constexpr float SwingDuration=.32f;
    double StrikeLiftLeft=0.; // cm/s still available from the loaded stance
    double StrikeRunIn=0.; // forward running speed at release, before the lunge
    V ImpulseLeft=V::ZeroVector;
    V BluntDrive=V::ZeroVector;
    uint32 BluntStrike=0;
    struct FBluntStop {
        uint32 Strike=0;
        TWeakObjectPtr<UPrimitiveComponent> Face;
        int Item=INDEX_NONE,Step=INDEX_NONE;
        V Normal=V::ZeroVector;
        double Paid=0.,Impulse=0.;
        bool Spent=false;
    } BluntStop;
    // Only the part transmitted by held cover compresses the pectoral fold.
    double GuardSpeedLeft=0.;
    float ContactLeft=0;
    // The wrist stops first. The shoulder continues into the narrowing
    // gap while the rearward change in speed travels through the torso.
    // ImpulseLeft already falls to zero as TransferImpact brakes the body.
    double ShoulderCoast(double SocketRoom,double R) const {
        if(!Connected||!DrivingStroke()||ContactLeft<=0.f||SocketRoom<=0.) return 0.;
        const double Closing=FMath::Max(.0,-(ImpulseLeft|Strike));
        const double Run=Closing*(ImpactDuration-ContactLeft);
        const double Limit=FMath::Min(.32*R,.5*SocketRoom);
        return Limit*FMath::Tanh(Run/Limit)*(1.-Flexor.Palm);
    }
    void CatchStep(V Change);
    void PlaceCatch(V Shift,double Gravity);
    void FollowThrough(double SpinInertia);
    V TurnBody(V AngularChange);
    double SwingFeet(const FScan& Scan,V Carry,double Spin,float Seconds,bool Report);
    void LoadImpact(V Change,double GuardSpeed=0.);
    void TransferImpact(float Dt);
    V Lean=V::ZeroVector,LeanRate=V::ZeroVector;
    V HipShift=V::ZeroVector,HipRate=V::ZeroVector;
    // x = v_in t + v_out (dt - t), projected on the contact normal.
    static float BeforeImpact(float Dt,V Travel,V Incoming,V Outgoing,V Normal) {
        const double Loss=(Outgoing-Incoming)|Normal;
        if(Loss<=UE_KINDA_SMALL_NUMBER) return 0.f;
        return FMath::Clamp(float(((Outgoing*Dt-Travel)|Normal)/Loss),0.f,Dt);
    }
    void Balance(float Dt);
    void ResetImpact();
    void ResetPose();
    float ContactTime=0;
    float FaceResistance=0,Shove=0;
    double LoadedSpan=0.;
    // The compressed arm releases fastest just after bearing peaks.
    // Integrate a pulse proportional to t*(1-t)^2. Both ends are
    // stationary and release slows when the receiver gives way.
    double ElbowRelease(double Age) const {
        const double Arrest=1.-FMath::Square(1.-double(FaceResistance));
        const double ReleasePhase=FMath::Clamp((Age-.042)*FMath::Sqrt(Arrest)/(.115-.042),0.,1.);
        const double HeldPart=1.-ReleasePhase;
        return 1.-HeldPart*HeldPart*HeldPart*(1.+3.*ReleasePhase);
    }
    V CheckedArm(V ToPad,double Free,double R,double Age,double Follow);
    static double RibLoad(double Age,double Forward) {
        // The wrist stops first. The shoulder catches up, then the
        // rear of the rib cage takes the load as the pad unloads.
        const double Delay=.023+.046*FMath::SmoothStep(.0,1.65,1.-Forward);
        const double LocalAge=Age-Delay;
        return FMath::SmoothStep(.0,.043,LocalAge)*(1.-FMath::SmoothStep(.05,.091,LocalAge));
    }
    static constexpr float ReturnTime=.63f;
    // Start behind the elbow and accelerate the striking mass before
    // reaching peak extension. Reuse this travel for sweep, cut tests,
    // tissue and camera. Swing counts down from .32 to .16 on the way out.
    static double ExtensionAt(double SwingTime) {
        const double U=FMath::Clamp(1.-FMath::Abs(SwingTime-.16)/.16,0.,1.);
        return FMath::CubicInterp(0.,.61,1.,0.,U);
    }
    double RunSpeed() const { return Form==1?550.:Form==2?1160.:990.; }
    double JumpSpeed(double Scale) const { return (Form==2?1090.:UsesPads()?769.:485.)*Scale; }
    double DriveSpeedLimit() const { return RunSpeed()*(Feeding?.27:Stun>0?.06:1.); }
    static constexpr double DriveResponse=4.3;
    static double GatherFor(double Effort) { return FMath::SmoothStep(.05,.85,Effort); }
    static double WindupSpan(double Gather) { return .13+.414*Gather; }
    double SurfaceGrip(double Slip) const {return 1.-Slip*(Form==1?.12:.49);}
    static double PadScale(double Effort) { return .23+.42*Effort; }
    bool Pierce=false;
    // The pinned wrist belongs to the current stroke. The wound and
    // fallen matter use the ordinary persistent damage records.
    struct FBarb {
        float Damage=0.f,Age=0.f;
        bool Held=false;
        V Offset=V::ZeroVector;
    } Barb;
    struct FPuncture {
        int32 Vertex=INDEX_NONE;
        float Remaining=0.f,Next=0.f;
    } Puncture;
    double TipRatio() const { return Pierce?1./3.:1.; }
    double StrikePad(double Effort) const { return PadScale(Effort)*TipRatio(); }
    static double ReachScale(double Effort) { return 2.8+1.6*Effort; }
    double FullReach() const { return ReachScale(Power); }
    V StrokePoint(double Effort,double Extension,V Axis) const {
        return Pos()+Axis*Radius()*(.65+Extension*(ReachScale(Effort)-.65));
    }
    V StrokePoint(double Effort,double Extension) const {
        return StrokePoint(Effort,Extension,Strike);
    }
    // Return from the actual stroke length. A checked blow should not
    // drive the breast forward again once the contact has ended.
    double ShoulderDrive(V Span) const {
        return .14+.86*FMath::SmoothStep(.69,2.95,(Span|Strike)/Radius());
    }
    double RecoilDrive() const { return .78*Returning()*ShoulderDrive(RetractFrom); }
    double BraceRelease(double Age) const { return FMath::SmoothStep(.061,.115,Age); }
    float Recovery=0,Load=0;
    static constexpr double CollarClose=.409, WristSettle=.07;
    double Returning() const {
        if(Connected||Flexor.Palm>0.) return FMath::SmoothStep(WristSettle,double(ReturnTime),double(Recovery));
        // A free wrist can accelerate as soon as the outward sweep ends.
        // Reel at steady speed until the socket starts closing, then
        // brake through the narrowing aperture. Integrate both ramps
        // in stroke time so a long frame cannot skip part of the draw.
        const double Left=Recovery-WristSettle;
        if(Left<=0.) return 0.;
        const double Start=ReturnTime-Recovery;
        if(Start<=0.) return 1.;
        // Build tension through the return half of the attack.
        // The pad has a finite acceleration at the reversal. Match
        // speed and acceleration to the constant draw at both joins.
        constexpr double Wind=.5*SwingDuration,Brake=CollarClose-WristSettle;
        constexpr double Pull=ReturnTime-WristSettle-(Wind+Brake)/3.;
        auto Ramp=[](double T) {return T*T*(1.-T/3.);};
        if(Start<Wind) return 1.-Wind*Ramp(Start/Wind)/Pull;
        if(Left<Brake) return Brake*Ramp(Left/Brake)/Pull;
        return (Left-Brake/3.)/Pull;
    }
    // Remaining excursion obeys dx/dt = -tone * (1 + (k*x)^2).
    // Resistance fades as the contracted fibres return to the chest.
    void RecoverWrist(double Seconds,double Stiffness) {
        const double X=Recovery;
        Recovery=Stiffness>0.?
            FMath::Tan(FMath::Max(0.,FMath::Atan(Stiffness*X)-Stiffness*Seconds))/Stiffness:
            FMath::Max(0.,X-Seconds);
    }
    // The timer is reset on impact to hold the contact. Replaying a
    // sine of that timer unwound the hips just as the hand caught.
    float ParryWindow(float Base) const { return Base*(Form==1?1.19f:Form==2?.85f:1.f); }
    double GuardRaise(float Base,float Dt) const {
        return FMath::SmoothStep(.0,.092,double(ParryWindow(Base)-Parry+Dt));
    }
    bool DrivingStroke() const {
        // After the impulse has passed through the receiver, recover
        // the wrist even while the next attack is still locked out.
        if(Connected&&(Receiver.IsValid()||FaceResistance>0.f)) return Swing>0.f&&ContactTime-Swing<.115f;
        return Connected?Swing>0.f:Swing>.16f;
    }
    double StrokeLoad() const {
        if(!DrivingStroke()) return RecoilDrive();
        if(Connected) {
            // A close obstruction checks the drive early. The shoulder
            // cannot travel its full stroke past a wrist held at the chest.
            const double Age=ContactTime-Swing;
            const double Loaded=ShoulderDrive(ContactPoint-Pos())*(1.-.22*FMath::SmoothStep(.04,.21,Age));
            // The same flexion that releases the pad brings the shoulder
            // from the impact reach to the checked wrist span.
            return FaceResistance>0.f?FMath::Lerp(Loaded,.78*ShoulderDrive(RetractFrom),BraceRelease(Age)):Loaded;
        }
        return ExtensionAt(Swing);
    }
    double ShoulderOpen() const {
        // Contact can end before the attack lockout. Aperture follows
        // the exposed muscle through both sides of that transition.
        return DrivingStroke()?1.:FMath::Max(FMath::SmoothStep(.0,.54,double(Charge)),
            FMath::SmoothStep(.0,CollarClose,double(Recovery)));
    }
    V RetractFrom=V::ZeroVector;
    float Enveloped=0;
    V DrawTo=V::ZeroVector;
    uint8 Severed=0,TendonCuts=0;
    bool InjuredStance() const {return UsesPads()?Severed!=0:TendonCuts!=0;}
    Skin* Legs=nullptr;
    struct FLimb {
        V Hinge=V::ZeroVector,Speed=V::ZeroVector,Local=V::ZeroVector;
        V Hip=V::ZeroVector,Tip=V::ZeroVector,GroundNormal=Up;
        float Fold=0,Reaction=0,SeatBend=0;
        static double Response(double Prior,double NewLoad,double Dt) {
            return FMath::Lerp(Prior,NewLoad,1.-FMath::Exp(-Dt*(NewLoad>Prior?21.:9.7)));
        }
        V At(double U) const {
            // Two muscle bellies share a short tangent at the joint. The
            // knee, sole and collision sweep all use this exact curve.
            const bool Shin=U>.5;
            const double T=Shin?2.*U-1.:2.*U;
            const V A=Shin?Hinge:Hip,B=Shin?Tip:Hinge;
            const V Joint=(Tip-Hip)*.24;
            return FMath::CubicInterp(A,Shin?Joint:B-A,B,Shin?B-A:Joint,T);
        }
        static double Width(double U) {
            const double Joint=FMath::Exp(-FMath::Square((U-.47)*14.));
            const double Pad=FMath::Exp(-FMath::Square((U-.965)*22.));
            const double Collar=FMath::Exp(-FMath::Square((U-.16)*9.));
            return 1.-.62*U+.25*Joint+.13*Pad+.22*Collar;
        }
        TWeakObjectPtr<UPrimitiveComponent> Anchor;
        int32 Instance=INDEX_NONE;
        V LocalNormal=Up,LocalAxis=V::ZeroVector,ToeAxis=V::ZeroVector;
        bool Seat(UPrimitiveComponent* Surface,int32 Slot,V Ankle,V Normal,V Axis);
        bool Follow(V& Ankle);
    };
    static constexpr int LegRows=33;
    TArray<FLimb> LimbState;
    double ShaftRadius() const {return Radius()*(Form==1?.262:.184);}
    TArray<V> Feet;
    struct FWound {
        V Site;
        float Width=1.f;
        // The open fascia lasts through later hits. Checkpoints retain the healed scar.
        bool Barbed=false;
        static constexpr double Rim=.55,Depth=.39,Aspect=1.36;
        static FWound Partial(V At,double Loss,double Before,double Volume) {
            // A half ellipsoid in bind space. Charge the bed to the
            // volume removed, then grow the scar with the same skin.
            constexpr double Bed=(2.*PI/3.)*Rim*(Rim/Aspect)*Depth;
            const double WidthRatio=FMath::Min(1.,Loss*Volume/(Before*Bed));
            return {At,float(FMath::Pow(WidthRatio,1./3.))};
        }
        friend FArchive& operator<<(FArchive& Ar,FWound& Cut) {return Ar<<Cut.Site<<Cut.Width;}
    };
    TArray<FWound> Wounds;
    bool ReadWounds(FArchive& Ar,uint32 Version);
    TArray<V> Rest,Pose;
    int SkinStep=INDEX_NONE;
    uint8 SkinCuts=0;
    TArray<FIntPoint> SeamSources; // New wound vertices and their surviving rim origins, for one skin submission.
    FVector4 SkinIntake{0.,0.,0.,0.}; // Local throat and progress of that submitted skin.
    TArray<FColor> Pigment;
    TArray<int32> ExposedFascia;
    int32 ScarCount=-1;
    struct FIncision {
        int32 Vertex;
        V Loaded,Relaxed;
        FColor Skin,Bed;
    };
    TArray<FIncision> Incision;
    struct FPlant {
        static constexpr double Stiffness=123.;
        static constexpr double MaxResponse=2380.;
        TWeakObjectPtr<UPrimitiveComponent> Floor;
        V Point,Normal;
        int Index=0;
        int32 Instance=INDEX_NONE;
        V LocalPoint=V::ZeroVector,LocalNormal=V::ZeroVector;
        // Normal reaction actually applied during the last physics step.
        double NormalForce=0.;
        // The core can squeeze below the height of a bent leg. Keep
        // its solved socket offset and full span for this plant only.
        V HipOffset=V::ZeroVector;
        double LinkSpan=0.;
        // This step's pressure available to brace a caught wrist.
        double TurnPressure=0.;
        // Material point of the verified bearing on this stance.
        int32 TreadDigit=INDEX_NONE;
        double ExtensionLoad(double Drive,double Height) const {
            return Drive*Normal.Z*FMath::SmoothStep(.25,.68,Height);
        }
        static double Purchase(double Weight,double Gravity) {
            return FMath::SmoothStep(.0,.54*Gravity,Weight);
        }
    };
    void RefreshPlants(bool SaveSeat);
    TArray<FPlant,TInlineAllocator<6>> Plants;
    uint16 SupportMask=0;
    float NextStep=0;
    V Recoil=V::ZeroVector,RecoilRate=V::ZeroVector,LastSpeed=V::ZeroVector;
    V CompressionAxis=V::ForwardVector,ContactPatch=V::ZeroVector;
    FTissue Tissue;
    TArray<V> Normals;
    // The vertex fan gathers all three values at the same face index.
    struct FSkinFace {
        V Normal;
        FVector3f Axis;
        float Area2;
    };
    TArray<FSkinFace> FaceFrames;
    TArray<FVector2D> SkinDraw;
    TArray<FProcMeshTangent> Tangents;
    TArray<float> Indent,RecoveryRate;
    TArray<FVector3f> YieldOffset;
    TArray<int,TInlineAllocator<8>> TrappedChips;
    TArray<FVector3f> Swell;
    float ResidualPressure=0;
    double LostVolume=0.,LastIndentRadius=0.;
    struct FSoftTread {
        UPrimitiveComponent* Cut;
        V Contact;
        double Blocked=0.;
        V Bearing=V::ZeroVector;
        bool Exposed=false;
        V LocalTouch=V::ZeroVector;
    };
    void Deform(const FScan& D,FStreet& Street,float Dt,const FTransform* PriorFrame=nullptr,
                TConstArrayView<FSoftTread> Pressed={},TConstArrayView<FTransform> PriorJoints={});
    void SlideHide(FStreet& Street,const FScan& D,const FTransform& Before,TConstArrayView<V> FreeSurface={});
    // UV2.x drains. UV2.y stays on the sculpt, positive for dirt and
    // mineral dust, negative for blood. Fresh fluid covers either.
    TArray<FVector2D> SkinFilm;
    static constexpr float RunoffSeconds=.86f;
    bool Fouled=false;
    bool CoatHide(V Centre,double Span,double Dose,double Aspect=1.,double Limit=1.);
    float FilmLife=0.f;
    void WetHide(TConstArrayView<FFlood> Pools,float Dt);
    struct FLoadedSkin;
    void PublishSkin(const FScan& D,bool KeepSockets=false,const FLoadedSkin* SkinBed=nullptr);
    double Compression=0;
    float Spring=0,Spread=0,Squeeze=0,Wading=0,Preload=0,JumpBuffer=0;
    V LaunchLean=V::ZeroVector;
    static constexpr float ThrustBegin=.17f,ThrustEnd=.286f;
    static float Extension(float Age) {return FMath::SmoothStep(ThrustBegin,ThrustEnd,Age);}
    float NextPreload(float Dt,float WallStroke) const {
        const float Cadence=Form==2?1.f:UsesPads()?1.86f:2.16f;
        if(!UsesPads()||WallStroke<=0.f) return Preload+Dt*Cadence;
        // Transfer weight to the hind feet at the usual cadence.
        // On a wall the adhesive pad stays loaded along the push.
        // Split a tick at the boundary so the same work is available
        // at high and low frame rates.
        const float Coil=FMath::Clamp((ThrustBegin-Preload)/Cadence,0.f,Dt);
        return Preload+Coil*Cadence+(Dt-Coil)*(ThrustEnd-ThrustBegin)/WallStroke;
    }
    double CrouchDepth() const {
        return FMath::Max(FMath::SmoothStep(.0,.148,double(Preload))*(1.-Extension(Preload)),
            LandingBend);
    }
    float Curl=0,LandingLoad=0;
    // The first mouthful frees the folded legs. An injured adult can
    // reach the same mass without returning to its hatchling form.
    float HatchFold=0;
    // A swallowed bite releases the limbs. Growth changes their size,
    // but an interrupted meal must never freeze them midway through
    // the tuck. Roll and Move interpolate the release over time.
    float FeedingFold() const { return Mass<=8.f?1.f:0.f; }
    void FoldAtBirth() {
        HatchFold=Curl=FeedingFold();
        RollFrame=Facing.Rotation().Quaternion();
        LastRotation=Body->GetComponentQuat();
    }
    double LandingBend=0.,LandingRate=0.,LandingSpring=0.;
    double BrakeBend=0.;
    double PelvicYaw=0.,PelvicSpeed=0.;
    double HeelMoment=0.,HeelMomentRate=0.;
    double WristMoment=0.,WristMomentRate=0.;
    double LandingMoment=0.,LandingMomentRate=0.;
    // Radians of socket rotation per unit of filtered ground reaction.
    static constexpr double PadRoll=-.071,PadPitch=.13;
    // The leg spring and the membrane share the same shoulder stroke.
    static constexpr double PadSettle=.191;
    static constexpr double PadRecovery=12.6; // extension spring frequency in radians/s
    double PadSink(double Stroke) const {
        const double Travel=.24+.055*LandingBend;
        return Travel*FMath::Tanh(Stroke/Travel);
    }
    double BearingShare() const {
        return UsesPads()&&!Preload?(1.-Curl)*(1.-Squeeze)*(1.-Wading):0.;
    }
    V Resistance=V::ZeroVector;
    V WaterImpulse=V::ZeroVector; // Horizontal impulse delivered to the body this step.
    FQuat WadeTurn=FQuat::Identity; // Upper mantle relative to the moving foreleg sockets.
    // Movement requested this step. An immersed body can drift without
    // paddling, or paddle upstream without gaining ground.
    TOptional<V> WadeCourse;
    V StrokeTravel(V Ground,double Seconds) const {
        if(!WadeCourse.IsSet()) return Ground;
        if(Mass<=0.f||Stun>0.f||Trapped) return V::ZeroVector;
        return FMath::Lerp(Ground,WadeCourse.GetValue()*Seconds,double(Wading));
    }
    double PadSlip=0.,HindLoad=0.;
    double PlantShare(int Index) const {
        // A positive transfer unloads pad 2 and loads pad 3. Once
        // airborne its share is already absent from the plant count.
        if((SupportMask&0x300)!=0x300) return 1.;
        return Index==8?1.-HindLoad:Index==9?1.+HindLoad:1.;
    }
    FQuat RollFrame=FQuat::Identity,LastRotation=FQuat::Identity;
    static constexpr float CurlRate=2.16f,UncurlRate=2.55f;
    double Roll(float Dt,V Travel,bool Pressing,bool Supported,float Wet,const FStreetTuning& Settings,float ReelTime=0.f);
    FTransform Attitude(FTransform Stance);
    bool Braced=false,Trapped=false,SupportingLoad=false;
    static constexpr int Sectors=16;
    struct FFootHold {
        TWeakObjectPtr<UPrimitiveComponent> Support;
        V Local=V::ZeroVector;
    };
    struct FPad : FFootHold {
        int32 Instance=INDEX_NONE;
        // Tangent at first contact in the frame of the supporting body.
        V FootAxis=V::ZeroVector;
        // In the plane of the tread the forward end of the sole
        // turns about the contact it made when the foot came down.
        static V PivotShift(V Toe,V First,FQuat Tilt,double Load) {
            return (First-Flat(Toe))*Load+Toe-Tilt.RotateVector(Toe);
        }
        V Release=V::ZeroVector,CatchShift=V::ZeroVector;
        // World space, relative to the moving ankle target. The last
        // unsupported part of the leg keeps its velocity on impact.
        V Drift=V::ZeroVector,DriftRate=V::ZeroVector;
        // Ankle motion relative to the rigid body and passive recoil.
        V WaterStroke=V::ZeroVector;
        void Follow(double Dt,double Frequency) {
            const V Rate=DriftRate+Drift*Frequency;
            const double Decay=FMath::Exp(-Frequency*Dt);
            Drift=(Drift+Rate*Dt)*Decay;
            DriftRate=(DriftRate-Rate*(Frequency*Dt))*Decay;
        }
        // Each planted pad stores its own drive. The tendon recoils
        // after toe-off. A foot that slipped never acquires the load.
        double DriveSpeed=0.,Drawn=0.;
        double StanceBend=0.;
        // In-plane angle held by the planted sole, released with the leg.
        double StanceTwist=0.;
        void ToeOff(double Dt,double Frequency,bool Planted) {
            const double Decay=FMath::Exp(-Frequency*Dt);
            Drawn=Planted?0.:(Drawn+DriveSpeed*Dt)*Decay;
            DriveSpeed*=Decay;
        }
        float StepSpan=0;
        static float Duration(int Id) {return Id==0||Id==3?.138f:.168f;}
        void StartStep(int Id,double Gravity=0.,double SwingRate=1.) {
            StepSpan=Duration(Id)/SwingRate;
            // Recover a slipping pad under load by accelerating halfway
            // and braking onto the tread. A free running step can be faster.
            if(Gravity>0.) {
                const double Reach=CatchShift.Size2D();
                StepSpan=FMath::Clamp(2.*FMath::Sqrt(Reach/(1.85*Gravity)),double(StepSpan),.417);
            }
            StepTime=StepSpan;
        }
        // Ankle transform in the same local space as the skin.
        FTransform Joint=FTransform::Identity;
        // World direction while the knee rolls off a post or tread.
        V TreadPole=V::ZeroVector;
        void RecordBend(const FLegBend& Bend,V HipAt,const FTransform& Frame,bool TrackingArc) {
            // Both ClearKnee and ClearPad redirect a free shin. Keep
            // the solved bend until it unwinds, without granting load.
            TreadPole=TrackingArc&&!Bend.Knee.Equals(Bend.Natural,1.e-6)?
                Frame.TransformVectorNoScale(Bend.HingePole(HipAt)).GetSafeNormal():V::ZeroVector;
        }
        float StepTime=0;
    };
    FPad Pads[4];
    double SlipShare(int Pad) const {
        // The increasingly loaded stance heel grips, then stays fixed
        // through its partner's swing, when PlantShare goes back to one.
        if(Pads[Pad].StepTime>0.f||Pads[5-Pad].StepTime>0.f) return 0.;
        return FMath::Clamp(2.-PlantShare(Pad+6),0.,1.);
    }
    float Pressure=0;
    double Deflection=0,DeflectionRate=0;
    float Limp=0,Buckle=0;
    bool UsesPads() const {return Form!=1&&Form!=2;}
    V MissingSupport() const;
    V Ingest=V::ZeroVector;
    V Facing=V::ForwardVector, Strike=V::ForwardVector, Previous=V::ZeroVector;
    float Mass=100,Energy=100,Charge=0,Cool=0,Parry=0,Swing=0,Power=0,Feed=0,Capture=0,Stun=0,Phase=0;
    int Form=0;
    bool CarriesCore=true;
    bool Connected=false,Feeding=false,Engaged=false;
    V Pos() const {return Body->GetComponentLocation();}
    float Radius() const {return Body->GetScaledSphereRadius();}
    double PadSpeedLimit() const {return Radius()*5.6;}
    // A longer leg takes more time to swing through a given angle.
    // Keep the stick response up to adult size and the full turn
    // rate for deliberate aim, independently of the camera.
    double LegSwingRate() const {return FMath::Sqrt(88./FMath::Max(88.f,FreeRadius()));}
    double RunningTurn(double Degrees) const {return Degrees*LegSwingRate();}
    float OpenRadius() const {return 88.f*FMath::Pow(Mass/100.f,1.f/3);}
    float FreeRadius() const {return OpenRadius()*(1.f-.38f*HatchFold);}
    static constexpr float BiteGap=61.f;
    float FeedReach() const {
        // A large mouth can surround the entire ordinary feeding fan.
        // Keep the existing bite distance available beyond its surface.
        return FMath::Max(Form==1?350.f:236.f,OpenRadius()+BiteGap)*(1.f-.59f*Squeeze);
    }
    float CaptureReach(const FCreature& Target) const {return Radius()+Target.Radius()+85.f;}
    void FitCore(class UPhysicalMaterial* Flesh,class UPhysicalMaterial* Film) {
        Body->SetPhysMaterialOverride(Squeeze>0?Film:Flesh);
        Body->SetSphereRadius(FreeRadius()*(1.f-.59f*Squeeze));
        Body->SetMassOverrideInKg(NAME_None,PhysicalMass(),true);
    }
    bool Open() const {return Mass<=20;}
    V CorePosition(const FScan& D) const {
        return Pose.IsValidIndex(D.Heart)?Hide->GetComponentTransform().TransformPosition(Pose[D.Heart]):Pos();
    }
    double Support(const FPlant& Foot,V Velocity,double* WetCompression=nullptr) const;
    float Cut(float Amount) {float Loss=FMath::Clamp(Amount,0.f,FMath::Max(0.f,Mass-8)); Mass-=Loss; return Loss;}
};
struct FPedestrian
{
    FString Id;
    UCapsuleComponent* Body=nullptr;
    Skin* Model=nullptr;
    TArray<UPrimitiveComponent*> Bones;
    TArray<FTransform> Bind,AtImpact;
    TArray<V> Deformed,Normals,Damaged;
    TArray<FProcMeshTangent> ClothTangents;
    TArray<FVector2D> PreviousXY,PreviousZ;
    double LastSkinTime=-1.;
    V LastSkinPosition=V::ZeroVector;
    TOptional<FVector2D> LastCoatSpeed;
    FLinearColor ShoeShade[2]{FLinearColor::Transparent,FLinearColor::Transparent};
    FLinearColor ShoeAxis[2]{FLinearColor::Transparent,FLinearColor::Transparent};
    V LastBelt=V::ZeroVector;
    FVector2D LastWaistXY=FVector2D::ZeroVector;
    V LastYoke[2]={V::ZeroVector,V::ZeroVector};
    TOptional<FQuat> LastCoatFrame;
    FVector2D HemSwing=FVector2D::ZeroVector; // relative offset and panel speed in model space
    // Left and right garment panels in street axes, in body lengths.
    V CoatOffset[2]={V::ZeroVector,V::ZeroVector};
    V CoatVelocity[2]={V::ZeroVector,V::ZeroVector};
    V TearCenter=V(.07,0,.54);
    struct FCut {
        V Center;
        float Kg;
        friend FArchive& operator<<(FArchive& Ar,FCut& W) {return Ar<<W.Center<<W.Kg;}
    };
    TArray<FCut> Cuts;
    float LostKg() const {
        float Kg=0;
        for(const auto& W:Cuts) Kg+=W.Kg;
        return Kg;
    }
    // Flesh taken by a feeding animal. Clothes, shoes and belongings
    // (about 4 kg of the 64) are inorganic and always stay behind.
    static constexpr float FleshKg=60.f;
    float Eaten=0.f;
    float FleshLeft() const {return FMath::Max(0.f,FleshKg-LostKg()-Eaten);}
    float Consumed() const {
        const float Start=FleshKg-LostKg();
        return Start>0.f?FMath::Clamp(Eaten/Start,0.f,1.f):1.f;
    }
    float BoneMass(int Joint) const {return (Joint?4.f:28.f)*FMath::Max(1.f-FleshKg/64.f,1.f-(LostKg()+Eaten)/64.f);}
    // Rest-space point where the feeding began. The body empties from there.
    V BiteAt=V(.07,0,.6);
    // Seconds since fresh blood last reached the clothes.
    float BloodAge=1.e4f;
    // Street level under each bone in model space, refreshed while feeding.
    double Ground[10]{};
    float GroundAge=1.e4f;
    V LastSmear=V::ZeroVector;
    int Smears=0;
    // Per vertex: how empty the clothes are there, whether it is skin
    // (consumed with the flesh) and how much blood the cloth holds.
    TArray<float> Emptied;
    TArray<FColor> Soak;
    // Pieces torn from this body, taken with the last mouthful.
    TArray<TWeakObjectPtr<UPrimitiveComponent>> Scraps;
    // The emptied garment draped once on the street when the body is gone:
    // laid positions per vertex, the cloth vertex each skin vertex tucks
    // under, and when it was laid, to ease it in.
    TArray<V> Drape;
    TArray<int32> DrapeFrom;
    double DrapeAt=-1.;
    float EmptiedFor=-1.f;
    int SoakedCuts=-1;
    bool Settled=false;
    TArray<float> WoundDepth;
    TArray<int32> TornPoints,FleshIndex;
    TArray<FVector2D> FleshUV;
    V Heading,Last,Plants[2];
    V WalkStep=V::ZeroVector;
    static double Crossing(V A,V B,double Radius,double Stem,V& Out,double& TimeOfHit);
    struct FShoe : FCreature::FFootHold {
        double Release=1.;
        double YieldStart=0.,YieldTravel=0.;
        double Splay=0.;
    } Soles[2];
    TOptional<V> TakeoffSeat;
    double TreadRoll=0.;
    double HipBank=0.;
    double Bank=0.,Cower=0.,Stumble=0.,OffBalance=0.,StruckSide=0.;
    double FootPitch[2]{},FootYaw[2]{};
    FVector2D TurnShoe(const FScan& Scan,int Side,double Target,double Dt,bool WasLocked);
    FQuat Palms[2]{FQuat::Identity,FQuat::Identity};
    bool Falling=false,HandFirst=false;
    double HitTurn=0.;
    V Rebound=V::ZeroVector,HitPoint=V::ZeroVector;
    FIntPoint HandContact{INDEX_NONE,INDEX_NONE}; // pedestrian and surface vertex
    double PivotShift=0.,PivotVelocity=0.;
    double LoadPivot(double Demand,double Left,double Right,double Traction,float Dt);
    static double HipLimit(int Side,V Foot,V Shift);
    void FitLeg(int Side,V Foot,V Shift,V Pole);
    double FootError(int Side,V Target) const;
    double LookOffset=0.;
    static constexpr double SightHeight=54.;
    // An 88 cm hip centre can take a rise of at most 30 cm.
    static constexpr double MinTreadDepth=58.;
    // The route forecast can clear before the shoulders pass.
    V PassingLook=V::ZeroVector;
    int PassingPeer=INDEX_NONE;
    V HeardStep=V::ZeroVector;
    float HeardAt=-1.f;
    double NeckTilt(V Level,double Motion,double Focus,bool Watching,bool SeesHunter,double Dt,double CounterLean=0.);
    V JointSpeed[10]{},Spin[10]{};
    bool HasPose=false;
    float Cycle=0,Alarm=0,Decision=0,Speed=0;
    double LoadedTurnRate(float Grip) const {
        return FMath::Lerp(312.,227.,FMath::SmoothStep(126.,210.,double(Speed)))*Grip;
    }
    int FirstStep=INDEX_NONE;
    bool TurningStart=false;
    double ToeLead=0.;
    V Danger=V::ZeroVector,Route=V::ZeroVector;
    bool Hiding=false,Escaped=false;
    bool Down=false;
    FCrowdMind Mind;
};
enum class ESpall : uint8 { Concrete, Brick, Glass };
struct FReleaseArm;
struct FPart
{
    FString Finish;
    V Center,Size;
    Rot Angle=Rot::ZeroRotator;
    FLinearColor UV=FLinearColor(1,1,0,0);
    int Site=-1,Carrier=INDEX_NONE;
    // Each bit names a complete, seeded fork with two leaf sprays.
    uint8 TreeForks=0xff;
    int8 Leg=-1;
    enum EKind : uint8 { Wall, Column, Floor, Timber, Loose, Meat, Prop, Stain, FallingSpan, Post, Pier, Bird, Hanging, Retained, Road, Prey } Kind=Wall;
    bool BearingKnown=true; // Legacy falling spans have only a current pose.
    float Wear=0,Food=0,MimicLife=0,Residue=1;
    float RegisterRoll=0.f; // permanent bend about the terminal post's local X axis
    // At 0.48 rad the housing clears the top of the till by 5 mm.
    static constexpr float RegisterStop=.48f;
    bool SerializeRegister(FArchive& Ar,uint32 Version);
    uint8 QuietFrames=0;
    float QuietGravity=0.f;
    float ContactMass=0; // Derived when the body is created.
    // Hollow casings carry their actual stock per enclosed cubic cm.
    // A cut changes the volume but cannot turn sheet into solid iron.
    static constexpr double HollowSteel=.00061; // kg per cubic cm of the enclosing section
    double BulkDensity=0.;
    double BendLimit=DBL_MAX;
    double Endurance() const { return BendLimit*.46; }
    bool Shatters(double RimSpeed) const { return Glazing()&&RimSpeed>BendLimit; }
    // J * v / 2 estimates the energy lost at a striking corner.
    // Use this equivalent speed for fracture, never for a launch impulse.
    static double ImpactWorkSpeed(double Stop,double Approach) {
        return FMath::Sqrt(Stop*FMath::Max(Stop,Approach));
    }
    bool Bend(V Arm,V Normal,double Stop);
    double SupportDamage(V Velocity,V Normal,double Mass,const FStreetTuning& Settings) const;
    TArray<FVector2D> Outline;
    double Area() const;
    bool GroundGirder() const {return Kind==Floor&&Finish==TEXT("iron");}
    bool LooseBeam() const {
        return Kind==Loose&&Finish==TEXT("iron")&&BulkDensity>0.&&Outline.IsEmpty()&&!RoundShaft();
    }
    bool AttachedSpan() const {return Kind==Hanging||Kind==Retained||GroundGirder();}
    bool Deck() const {
        return Finish==TEXT("cement")&&((Size.Z<30&&Size.X>1600.)||
            (Size.X<30&&!Outline.IsEmpty()&&FMath::Abs(Angle.Vector().Z)>.997));
    }
    TArray<FPart> PunchPlate(V At,double Radius,FRandomStream& Noise) const;
    TArray<FPart> PunchBrick(V At,double Radius,FRandomStream& Noise) const;
    bool RoundShaft() const {
        // The torn canopy tube, diagonal brace and lamp arms are
        // cylinders even though their mass is specified per length.
        return CanopyRail()||Finish==TEXT("lampTube")||
            (BulkDensity>0.&&Size.X==Size.Y&&(Finish==TEXT("rubber")||Finish==TEXT("iron")));
    }
    V MorselScale() const {return Size*V(.64,.49,.5);}
    bool DetachedLeg() const { return Kind==Meat&&Leg>=0; }
    bool LooseCut() const { return Kind==Meat&&!DetachedLeg()&&(Finish==TEXT("cut")||Finish==TEXT("graft")); }
    bool BearsPad(const FCreature& G) const { return ContactMass>=G.PhysicalMass()*.47; }
    bool CanNudge(const UPrimitiveComponent* Surface,double BodyMass) const {
        return Kind==Loose&&Surface->IsSimulatingPhysics()&&ContactMass>0.&&ContactMass<=BodyMass*.075;
    }
    bool Product() const { return Finish.StartsWith(TEXT("stock"))&&UV.B==1.f; }
    bool Packed() const { return Product()&&!Finish.StartsWith(TEXT("stockFold")); }
    // The footprint starts square. A side crease shortens one edge,
    // while a lid crease leaves both edges equal. Saved sizes retain it.
    static int FoldAxis(V Shape) {return Shape.X==Shape.Y?2:Shape.X<Shape.Y?0:1;}
    static constexpr double FoldLimit=2.;
    // Fan motor and coil remain after the shroud and rails concertina.
    static constexpr double CoilDepth=31.;
    bool CrushableCoil() const { return Finish==TEXT("compressor")&&Size.X>CoilDepth; }
    double CrushWork(const FStreetTuning& Settings) const;
    // Keep failed strikes in the material frame. Work already spent
    // weakens the local section and never drives released fragments.
    struct FScar {V Local;double Joules;};
    TArray<FScar> Scars;
    bool SerializeScars(FArchive& Ar,bool Legacy=false);
    void MarkCourse(V Local,double Joules) {
        if(Joules<=0.) return;
        // A run of taps cannot walk a crack across a slab. Keep the
        // first contact fixed and add only the newly spent work.
        FScar* Nearest=nullptr;
        double D2=FMath::Square(CourseHeight());
        for(auto& Scar:Scars) {
            const double Gap=V::DistSquared(Local,Scar.Local);
            if(Gap<=D2) {D2=Gap;Nearest=&Scar;}
        }
        if(Nearest) Nearest->Joules+=Joules;
        else Scars.Add({Local,Joules});
    }
    double DamagedWork(V WorldPoint) const {
        if(Scars.IsEmpty()) return 0.;
        const double Range=CourseHeight();
        const V Local=Angle.UnrotateVector(WorldPoint-Center);
        double Work=0.;
        for(const auto& Scar:Scars)
            Work+=Scar.Joules*(1.-FMath::SmoothStep(Range,5.*Range,V::Distance(Local,Scar.Local)));
        return Work;
    }
    bool RollingDoor() const { return Finish==TEXT("roller"); }
    TArray<FPart> TearDoor(V At,double Work) const;
    static constexpr double LaminateCm=.9;
    bool Glazing() const {return Size.X<7.&&(Finish==TEXT("sash")||Finish.EndsWith(TEXT("_pane")));}
    // A windowed jamb keeps the elevation name while it falls. Its
    // exposed contact surface is masonry even with glass in the frame.
    double CourseHeight() const { return Spall()==ESpall::Brick?7.5:11.; }
    bool HasBondedPair() const { return Area()>=2.*22.*CourseHeight(); }
    static constexpr double MinSplitMass=4.1;
    bool CastWall() const {return Kind==Wall&&Finish==TEXT("cement")&&Facing.IsEmpty();}
    // The paint is part of the street atlas. The substrate and the
    // exposed edges of a mural are fired brick, not a concrete panel.
    bool Brickwork() const { return Finish==TEXT("brick")||Finish==TEXT("mural"); }
    // A solid shop bay keeps the storefront atlas after fracture.
    // Its paint does not replace the substrate with prop material.
    bool ShopInfill() const {
        if(Size.X<7.) return false;
        // The shopfront atlas continues across the solid transom.
        if(Finish.EndsWith(TEXT("_pane"))) return true;
        return (Kind==Wall||Kind==Loose)&&(Finish.EndsWith(TEXT("_closed"))||
            Finish==TEXT("market")||Finish==TEXT("bakery")||Finish==TEXT("diner")||
            Finish==TEXT("repair")||Finish==TEXT("pharmacy"));
    }
    bool Masonry() const {
        return ShopInfill()||Brickwork()||Finish==TEXT("cement")||Finish==TEXT("ph_edge")||
            HasWindows();
    }
    bool LoadBearing() const {
        return Kind==Wall||Kind==Floor||Kind==Column||Kind==Post||Kind==Pier||
            Kind==Retained||Kind==Road||Kind==Timber;
    }
    bool HasWindows() const {
        return !Outline.IsEmpty()&&(Finish.StartsWith(TEXT("loft"))||Finish.StartsWith(TEXT("factory"))||Finish.StartsWith(TEXT("limestone")));
    }
    // Finish is the substrate. A detached piece also carries its exterior
    // scan, in the same UV space as the storey it came from.
    FString Facing;
    uint8 GlazedBays=0;
    uint8 IntactGlass(const TArray<FPart>& Panes,V At,V Spin,double Stop,double Limit) const;
    // Indices of outline segments exposed by a breach. Other segments
    // of an attached polygon may still meet intact masonry.
    TArray<int32> TornEdges;
    bool ExposeCut(const FPart& Piece);
    static double MortarContact(const FPart& Outer,const FPart& Inner,V& Contact);
    void CompactJoint(double Depth);
    ESpall Spall() const {
        if(Glazing()) return ESpall::Glass;
        return Brickwork()||Finish.StartsWith(TEXT("loft"))||Finish.StartsWith(TEXT("factory"))
            ?ESpall::Brick:ESpall::Concrete;
    }
    TArray<FPart> SplitBays(const FStreetTuning& Settings,V Tip=V::ZeroVector,TArray<FPart>* LostPanes=nullptr,TConstArrayView<V> Bearings={},TArray<V>* OpenBeds=nullptr,bool SingleBay=false) const;
    TArray<FPart> WindowFrame(TArray<FPart>* Panes=nullptr) const;
    static FLinearColor RailPixels(const FString& Elevation);
    void OpenSash(V At,double Reach,TArray<FPart>& InFrame);
    TArray<FPart> WindowSolids() const;
    V ClosestOnPrism(V Observer) const;
    V SpallSite(V At,TConstArrayView<FPart> Frame) const;
    TArray<FPart> Shear(int Sections,FRandomStream& Noise) const;
    void ReleasePanel();
    double Kilograms() const;
    static constexpr double GreenWoodDensity=.00061; // kg per cubic centimetre of solid branch
    bool TimberStock() const { return Finish==TEXT("bark")||Finish==TEXT("log")||Finish==TEXT("barkPlank"); }
    float SpecificGravity() const;
    bool Furnished() const {
        return (Kind==Loose&&Finish==TEXT("yellow"))||Finish==TEXT("display")||Finish==TEXT("register")||Finish==TEXT("compressor")||
            Finish==TEXT("booth")||Finish==TEXT("tabletop")||Finish==TEXT("ventCap");
    }
    bool FireEscape() const { return Finish==TEXT("EscapeLanding")||Finish==TEXT("EscapeLadder"); }
    bool IsAwning() const {return Finish.StartsWith(TEXT("awning_"));}
    bool FabricCanopy() const {return IsAwning()&&Finish!=TEXT("awning_steel");}
    bool FoldedCanvas() const {return Finish.StartsWith(TEXT("folded_"));}
    bool CanopyRail() const {return Finish==TEXT("canopyRail");}
    static constexpr double SoffitOffset=934.,SoffitWidth=106.,SoffitTubeOffset=35.; // cm from site, width, cm from centre
    static constexpr double SoffitStock=.00074; // kg per square cm
    bool Soffit() const {return Finish==TEXT("soffit");}
    bool CabinetSkin() const {return Kind==Loose&&BulkDensity>0.&&Outline.Num()>=3&&Finish==TEXT("enamel");}
    static double SharedCut(const FPart& A,const FPart& B,double Crush,V& Contact,TPair<V,V>* Edge=nullptr);
    bool MountedRail() const {return Kind==Wall&&Finish==TEXT("wroughtIron");}
    bool ShopSign() const {return Finish==TEXT("shopSign");}
    bool CanopyFitting() const {return IsAwning()||CanopyRail()||Soffit();}
    TArray<FPart> TearCanopy(V At) const;
    TArray<FPart> Divide(int Across,int Rise,FRandomStream& Noise,const FHitResult* Hit=nullptr) const;
    TArray<FPart> CrushWall(V Point,double Arrest,const FStreetTuning& Settings,FRandomStream& Noise,V Reaction=V::ZeroVector) const;
    TArray<FPart> Crack(V Point,double Stop,const FStreetTuning& Settings,FRandomStream& Noise,V Reaction=V::ZeroVector) const;
    TArray<FPart> Cells(const TArray<FVector2D>& Sites) const;
    double BreakingSpeed() const;
    struct FRelease { V Velocity=V::ZeroVector,Spin=V::ZeroVector; };
    V MassCenter() const;
    V Moment(V Omega,bool Inverse=false) const;
    // Unscaled response at the centre of one side of the opening.
    // Members that break off it later inherit the same rigid field.
    struct FRecoil { V Pivot,Velocity,Spin; };
    static constexpr double OpeningKineticFraction=.121;
    static TArray<FRelease> Release(const TArray<FPart>& Pieces,V Hit,V Normal,double Lost,V Travel,V Turn,double Crush=0.,
        V Drive=V::ZeroVector,TConstArrayView<FReleaseArm> Arms={},TConstArrayView<FRecoil> Recoil={});
};

// Principal integrals in the prism's local axes. Several prisms in
// one wall share those axes even when the wall turns in flight.
struct FFragmentMass {
    V Pivot,X,Y,Z;
    double Kg;
    explicit FFragmentMass(const FPart& Piece);
    void Join(const FFragmentMass& Other,const Rot& Angle);
    static V Solve(V First,V Second,V Third,V Torque);
    V Transform(const Rot& Angle,V World,bool Inverse) const;
};
struct FReleaseArm { int Head,Count; FFragmentMass Mass; };
// The steel is one welded frame. Static instances and the loose
// compound use the same local centres, dimensions and open spaces.
struct FBalustrade {
    static V Extent() {return V(6.,209.,100.);}
    static V Crown() {return Up*47.;}
    template<class Emit> static void Bars(V Centre,Rot Angle,Emit Add) {
        const V Tangent=Angle.RotateVector(V::RightVector);
        for(int Picket=-4;Picket<=4;++Picket)
            Add(Centre+Tangent*(Picket*24)-Up*3.,V(4,4,94));
        Add(Centre+Crown(),V(6,209,6));
    }
};

struct FSite
{
    V Center,Size;
    FString Front,Top,RoofSurface;
    double RoofYaw=0;
    TArray<TPair<Batch*,int32>> Instances;
    TArray<int32> FittingSlots;
    TArray<int32> WindowRails;
    TArray<FIntPoint> Balconies; // concrete deck slot, last steel slot
    int32 WindowRailSlot(const Batch* Trim,int32 Item) const {
        // Balconies, door plates and lighting share the iron instance pool.
        for(int32 Slot:WindowRails)
            if(Instances.IsValidIndex(Slot)&&Instances[Slot].Key==Trim&&Instances[Slot].Value==Item) return Slot;
        return INDEX_NONE;
    }
    struct FSign {
        static constexpr double PanelOffset=13.,PanelGauge=4.;
        static constexpr double ShellWidth=2.*PanelOffset+PanelGauge;
        static constexpr double HousingLength=130.;
        V Center;
        Rot Angle;
        class UPointLightComponent* Light;
        class UMaterialInterface* Neon;
        TArray<TPair<Batch*,FTransform>> Trim;
        int32 LowerRail=INDEX_NONE,UpperRail=INDEX_NONE,Housing=INDEX_NONE;
        bool RailSeats(V& Lower,V& Upper) const {
            if(!Trim.IsValidIndex(LowerRail)||!Trim.IsValidIndex(UpperRail)) return false;
            const FTransform Mount(Angle,Center);
            Lower=Mount.TransformPosition(Trim[LowerRail].Value.TransformPosition(V(-50.,0.,0.)));
            Upper=Mount.TransformPosition(Trim[UpperRail].Value.TransformPosition(V(-50.,0.,0.)));
            return true;
        }
    };
    TArray<FSign> Signs;
    TArray<class ULocalLightComponent*> Fixtures;
    // The undamaged instance and the physical tray use the same
    // diffuser, on the awning circuit rather than the stockroom one.
    static constexpr const TCHAR* WarmTube=TEXT("soffitWarm");
    static constexpr const TCHAR* CoolTube=TEXT("soffitCool");
    bool CoolBank() const {return Front.StartsWith(TEXT("market"))||Front.StartsWith(TEXT("pharmacy"));}
    const TCHAR* Diffuser() const {return CoolBank()?CoolTube:WarmTube;}
    static FLinearColor TubeColour(bool Cool) {
        // The area light stores sRGB bytes. Use its displayed colour on the glass too.
        const FLinearColor Hue=Cool?FLinearColor(.54f,.89f,.86f):FLinearColor(1,.38f,.19f);
        return FLinearColor(Hue.ToFColorSRGB());
    }
    class UPointLightComponent* StockLight=nullptr;
    int32 StockLensSlot[2]={INDEX_NONE,INDEX_NONE};
    // The personnel door on each street face has a steel plate
    // followed by a short oxidized handle. Both pools are shared.
    int32 DoorHardware[2]={INDEX_NONE,INDEX_NONE};
    bool DoorFitting(int32 Slot) const {
        for(int32 First:DoorHardware)
            if(First!=INDEX_NONE&&(Slot==First||Slot==First+1)) return true;
        return false;
    }
    TArray<FPart> Roof;
    TArray<Skin*> Curtains;
    // At the ends of each row the last booth clears the column
    // on one side and the perpendicular row on the other by 21 cm.
    static constexpr double DiningBay(int Row) { return 266.*Row+98.; }
    FPart GarageDoor(V Normal) const;
    int32 RoofBegin=0,HardwareBegin=0,RoofEnd=0;
    void Resolve();
    void UnbatchRoof();
    bool RoofResolved=false;
    bool Equipment(const FPart& Piece) const;
    TArray<int32> RetiredTrim;
    bool RetireTrim(Batch* Concrete,Batch* Lenses,int32 Slot);
    bool ReadTrim(FArchive& Ar,uint32 Version,Batch* Concrete,Batch* Lenses);
    void ClearTrim(bool RoofOnly);
    bool IsRoof(const FPart& Piece) const;
    bool Open=false;
};
struct FInputFrame
{
    void ReadStep(const class UPlayerInput& Keys,V Forward);
    V Move=V::ZeroVector;
    // A neutral Shift press is distinct from a frame with no key sample.
    TOptional<V> StepDirection;
    V StepBearing(V Idle) const {
        const V& Bearing=Dodge&&StepDirection.IsSet()?StepDirection.GetValue():Move;
        return Bearing.IsNearlyZero()?Idle:Bearing;
    }
    bool Brace=false,Compress=false,Decoy=false,Bloom=false,Roll=false;
    bool Jump=false,Strike=false,Parry=false,Feed=false,Dodge=false,Lift=false,Sling=false,Glide=false;
    bool LiftAgain=false,Pierce=false;
};
struct FWheel
{
    TWeakObjectPtr<Skin> MeshPart;
    V Rest{};
    double Radius=0.,Pitch=0.,Travel=0.;
    double Flank=0.,Inside=0.,PreviousTravel=0.,AppliedTravel=0.;
    double HubWidth=0.,HubRadius=0.;
    static constexpr int Sections=3;
    static constexpr double Stop=12.;
};

struct FCoachwork
{
    FWheel Wheels[4];
    int TyreBegin=INDEX_NONE;
    FBox ContactRange{ForceInit};
    void SeatTyres(Skin* Hull);
    double SpringLoad(double Travel,double Rate,double Dt,const FStreetTuning& Tune) const;
    static constexpr int NX=11,NY=4,NZ=5,Count=NX*NY*NZ;
    V Extent;
    FString Model;
    float Mass=0,Crush=0;
    // Negative is sealed. Zero is quenched or spent.
    float Fuel=-1,Emit=0,Scorch=0;
    TMap<int32,Mat*> Paint;
    void SpreadSoot() const {
        for(const auto& Finish:Paint) Finish.Value->SetScalarParameterValue(TEXT("Scorch"),Scorch*1.77f);
    }
    class UPointLightComponent* FireLight=nullptr;
    Mesh* Flames=nullptr;
    // Deformed grille in chassis space, refitted with the sheet metal.
    V Radiator=V::ZeroVector;
    V EnginePoint() const { return Extent*V(Model==TEXT("coach")?-.81:.74,0.,.04); }
    int32 LostGlass=0;
    // Newly shed glass in this fold, in square centimetres. The whole
    // car can lose several panes over separate impacts.
    double ShedArea=0.;
    enum class EPaneSound { Quiet, Chip, Crash };
    EPaneSound Shed(double Area,double Limit) {
        const double Before=ShedArea;
        ShedArea+=Area;
        if(Before<Limit&&ShedArea>=Limit) return EPaneSound::Crash;
        return Before==0.&&ShedArea>0.?EPaneSound::Chip:EPaneSound::Quiet;
    }
    V Offsets[Count]{};
    // Permanent displacement committed by the impact. Only an
    // actively folding cage needs storage for the rest of the stroke.
    TArray<V> FoldTarget;
    double FoldLeft=0.;
    bool Denting() const {return !FoldTarget.IsEmpty();}
    const V& Destination(int k) const {return Denting()?FoldTarget[k]:Offsets[k];}
    V Sample(V Point) const;
    V Rest(int i) const;
    static double SurfaceGap(Skin* Hull,V WorldPoint,FCreature::FFleshSeat* Seat=nullptr);
};
struct FStreet
{
    explicit FStreet(AStreetPawn* Owner):Pawn(Owner),World(Owner->GetWorld()){}
    AStreetPawn* Pawn;
    UWorld* World;
    FStreetTuning Tune;
    FTuningMenu Tuning;
    void StartTuning();
    void ApplyTuning();
    void TuningKey(FKey Key);
    float RainIntensity() const {return Rainfall*Tune.RainStrength;}
    TMap<FString,Mat*> Materials;
    UMaterialInterface* BloodFilm=nullptr;
    TMap<FString,TArray<FScan>> Scans;
    TMap<FString,Batch*> Batches;
    TMap<FString,USoundWave*> Sounds;
    USoundWave* Foley(const FString& Name);
    FRandomStream FoleyNoise{397};
    class USoundAttenuation* StreetSound=nullptr;
    TWeakObjectPtr<class UAudioComponent> RainBed;
    float RainGain=0,Shelter=1;
    void Footfall(V Where,UPrimitiveComponent* Floor,bool Human,float Weight);
    USoundAttenuation* Acoustics();
    struct FAirSound {
        explicit FAirSound(int Seed):Noise(Seed) {}
        FRandomStream Noise;
        float Fast=0,Slow=0,Drift=0;
        TWeakObjectPtr<UAudioComponent> Voice;
        TArray<int16> Buffer;
        void Fill(int16* Out,int Count);
    };
    FAirSound GlideAir{728},SlingAir{1191},ThrowAir{493};
    void AirSounds();
    bool CheckAir();
    void Ambience(float Dt);
    FString ReviewFolder() const;
    int32 ReviewSeconds() const {
        // Test takes only: room for a residue review after the scripted part.
        int32 Longer=0;
        if(FParse::Value(FCommandLine::Get(),TEXT("ResidueReviewSeconds="),Longer)&&Longer>0) return Longer;
        if(ControlRun) {
            if(FParse::Param(FCommandLine::Get(),TEXT("StreetDefence"))) return 90;
            if(FParse::Param(FCommandLine::Get(),TEXT("StreetDuel"))) return 60;
            if(FParse::Param(FCommandLine::Get(),TEXT("StreetGiantGait"))) return 20;
            if(FParse::Param(FCommandLine::Get(),TEXT("StreetCircuit"))||FParse::Param(FCommandLine::Get(),TEXT("StreetGait"))) return 60;
        }
        if(FaunaRun) return 60;
        if(GlideDeck.IsSet()) return 12;
        if(CrowdRun) {
            int32 Seconds=20;
            FParse::Value(FCommandLine::Get(),TEXT("CrowdSeconds="),Seconds);
            return FMath::Clamp(Seconds,4,120);
        }
        if(FormsRun||(ControlRun&&FParse::Param(FCommandLine::Get(),TEXT("StreetCrossing")))) return 17;
        // Keep the pursuit through the second turn at street pace.
        if(RaidRun) return 28;
        if(Demolition) return 32;
        if(MasonryRun||CounterRun) return 20;
        // Stay at the junction long enough to see through the front
        // and judge the dust fifteen seconds after the last blow.
        if(TitanRun&&FollowPedestrian()<0) return 48;
        return TitanRun||WreckRun||SidewalkRun||WingsRun||SurgeRun||FinalRun||FloodRun?9:12;
    }
    int32 ReviewRate() const {
        // The 24 Hz controller recording can also be played against
        // faster game ticks. Preserve each raw input exactly once.
        if(ControlRun&&FApp::IsBenchmarking()&&!FApp::CanEverRender())
            return FMath::Max(24,FMath::RoundToInt(1./FApp::GetFixedDeltaTime()));
        return 24;
    }
    int32 ReviewEnd() const {return 49+ReviewRate()*ReviewSeconds();}
    void RecordMix();
    TMap<UPrimitiveComponent*,FPart> Parts;
    // Parts owns cell zero. Store every mortar bed once at the higher
    // of its two cell indices. Offsets use cell zero's frame.
    struct FBrickJoint {
        struct FBed {int Parent; float Wear;};
        struct FLink {
            FPart Other;
            FVector2D Offset=FVector2D::ZeroVector;
            TArray<FBed,TInlineAllocator<1>> Beds;
        };
        TArray<FLink> Links;
        FTransform Seat=FTransform::Identity;
        TArray<int> Shape;
        const FPart& Cell(const FPart& First,int Index) const {return Index?Links[Index-1].Other:First;}
        void Place(const FPart& First);
        bool Fits(const FPart& First) const;
        bool Bind(Skin* Hull);
    };
    TMap<UPrimitiveComponent*,FBrickJoint> BrickJoints;
    FRegisterComponentContext* FractureBatch=nullptr;
    struct FOffcut {
        Skin* Surface=nullptr;
        FTissue Field;
        V Center;
        double Scale;
        TArray<V> Rest,Normal,Pose,N,Release;
        TSharedPtr<FScan> CutSkin;
        TArray<FVector2D> Plumage;
        V ReleaseShift=V::ZeroVector;
        double Extension=0,Rate=0;
        struct FJoint {
            V Pivot=V::ZeroVector,End=V::ZeroVector;
            V Bend=V::ZeroVector,Rate=V::ZeroVector;
        };
        TArray<FJoint> Limbs;
        V Travel=V::ZeroVector,Spin=V::ZeroVector;
        double Fallen=0.;
    };
    TMap<UPrimitiveComponent*,FOffcut> Offcuts;
    TMap<UPrimitiveComponent*,FSlabSteel> Reinforcement;
    void LoadSteel(float Dt);
    void LoadTissue(UPrimitiveComponent* Body,V ForcePoint,V Direction,double Strength);
    void BindWound(FCreature& G,int32 Leg,V CutOrigin);
    void RelaxTissue(float Dt);
    TArray<UPrimitiveComponent*> Mimics;
    void MoveMimics(const FInputFrame& I,float Dt);
    TArray<FSite> Sites;
    // A cut face keeps the rain film of the standing wall but loses power.
    struct FExterior {
        Mat* Material;
        float DryRoughness;
        bool Powered;
        void Moisten(float Saturation) const {
            // Exposed walls and round shafts drain. The continuous film
            // wets the grain while the existing mask collects local beads.
            Material->SetScalarParameterValue(TEXT("Rough"),DryRoughness*(1.f-.12f*Saturation));
            Material->SetScalarParameterValue(TEXT("Wet"),DryRoughness*.47f*Saturation);
        }
    };
    TArray<FExterior> Exteriors;
    // Only wet rolling stock needs its own material instance. A lifted
    // log carries its film away from the pool until it dries.
    struct FTimberFilm {
        float Dip=0.f,Soak=0.f,Run=0.f,Diameter=1.f;
        FVector2f CutDip=FVector2f::ZeroVector,CutRun=FVector2f::ZeroVector;
        float RimSpan=0.f;
        float EndSoak[2][FFlood::FCutFilm::Sectors]{}; // absorbed area on each radius
        float SpokeRun[2][FFlood::FCutFilm::Sectors]{};
        float BarkSoak[FFlood::FCutFilm::Sectors]{};
        FLinearColor DryDetail=FLinearColor::White;
    };
    TMap<TWeakObjectPtr<Mat>,FTimberFilm> SoakedTimber;
    void WetTimber(UPrimitiveComponent* Piece,float Immersed,FVector2f CutDip=FVector2f::ZeroVector,
        const FFlood::FCutFilm* Rim=nullptr);
    void TimberLine(Mat* Coat,bool Plus,V DepthPlane);
    void DryTimberFilm(float Dt);
    TArray<int> Shops;
    TArray<FFlood> Bursts;
    void DrawFloods();
    UTexture2D* StreetRipple=nullptr;
    Skin* ReflectedSheet=nullptr;
    void OpenNearbyShops();
    void Furnish(int Site);
    void Awnings(int Site);
    void Soffits(int Site);
    void SoffitLights(int Site);
    void Signs(int Site);
    Skin* SignMesh(const FPart& Piece,Skin* Existing=nullptr);
    void DisconnectSign(UPrimitiveComponent* Body,const FPart& Piece);
    Skin* StreetTree(const FPart& Piece);
    V ImpactAnchored(UPrimitiveComponent* Object,V At,V Velocity,float Force,double StrikerKg,float WearLimit=FLT_MAX);
    struct FHeelStrike {
        UPrimitiveComponent* Surface=nullptr;
        V SkinStart,PadStart,Goal;
        double Depth=0.;
        int32 Instance=INDEX_NONE;
        void Strike(FStreet& Street,FCreature& G,int Leg,double Dt) const;
    };
    UPrimitiveComponent* SnapFork(UPrimitiveComponent* Tree,V Point,V Force,double* HeldFraction=nullptr);
    void Sidewalk(V C,Batch* Grade);
    Skin* DoorMesh(const FPart& Piece,bool Collision);
    void CreaseDoor(FPart& Strip,const FHitResult& Hit,V Velocity,double Kg,double Work,double Surplus);
    Skin* AwningMesh(const FPart& Piece);
    struct FCanvasMotion {
        static constexpr int Cols=9,Rows=8;
        V Rest[Rows][Cols],Point[Rows][Cols],Velocity[Rows][Cols];
        TArray<V> Pattern,FaceNormal,Position,Normals;
        TArray<int32> DyeSeams;
        FTransform Previous;
        double RestTime=0.;
        V Load=V::ZeroVector,At=V::ZeroVector;
        double HalfRun=0.;
        struct FPress { V Local,Impulse; };
        TArray<FPress,TInlineAllocator<2>> Presses;
        void PressAt(V Local,V Across,double Thickness,V Normal,double Impulse);
        void Bind(Skin* Panel);
        struct FPass;
        void Bend(FPass& Work,double Dt,V Wind,double Gravity);
        void Step(Skin* Panel,double Dt,V Wind,double Gravity);
    };
    TMap<UPrimitiveComponent*,FCanvasMotion> CanvasMotion;
    void LoadCanvas(UPrimitiveComponent* Panel,V At,V Force);
    void StepCanvas(float Dt);
    TSet<int32> Stockrooms;
    uint32 StockedStreets=0;
    void OpenStreet(int Region,int Index);
    void OpenStockroom(int Site);
    void DressFixture(Skin* Body,const FPart& Piece,bool Refit=false);
    double BendRegister(Skin* Body,FPart& Piece,V At,V Axis,double WorkJ);
    static V Waterworks();
    static constexpr double TankBoreRadius=526.;
    static constexpr double TankHead(double VolumeCm3) {
        return VolumeCm3/(PI*TankBoreRadius*TankBoreRadius);
    }
    // The roll-up door occupies x=3400..4290. Face the centre of
    // the masonry bay so a first blow can leave a shield on the walk.
    static V BarricadeStart() {return V(3011,638,105);}
    void Dock();
    Skin* WaterTower(const FPart& Piece);
    void BurstTower(UPrimitiveComponent* Body,V Contact);
    Skin* VesselSkin(const FPart& Piece);
    void FitTank(UPrimitiveComponent* Tank,const FPart& Piece);
    void Rupture(UPrimitiveComponent* Tank,V Where);
    Mesh* FitHydrant(const FPart& Part);
    TMap<UPrimitiveComponent*,TMap<int32,int32>> Buildings;
    TArray<FPedestrian> Crowd;
    struct FCrowdPose {
        int32 Index;
        FTransform Bones[10];
    };
    TArray<FCrowdPose> CrowdPoses;
    void FinishCrowd();
    struct FDistrict {
        V Last=V::ZeroVector;
        int32 Casualties=0;
        bool Unsafe=false;
        bool Evacuate() const {return Unsafe||Casualties>=3;}
    } Districts[3];
    TArray<Skin*> Vehicles;
    TMap<UPrimitiveComponent*,FCoachwork> Coachwork;
    void VehicleContact(UPrimitiveComponent* Body,V Point,V Impulse,double MinDent=.25);
    void FitVehicle(Skin* Hull,double Dt);
    struct FFoldBearing {
        struct FStep {double Time,Push[2]{},Depth[2]{};};
        TArray<FStep,TInlineAllocator<4>> Steps;
        void Add(double StepTime,double AxialImpulse,double Depth);
        void Face(double StepTime,const FQuat& Basis,V Arm,V Normal,V Impulse,double Depth);
        double Work(double Travel,double Dt) const;
        void PaneEdge(double Time,double Offset,double Dot,double NormalImpulse,double Depth);
        double BucklingLoad(const FPart& Piece,int Axis,double StiffnessGPa,double StepDt) const;
    };
    struct FContact {
        UPrimitiveComponent* Object;
        FHitResult Hit;
        V Impulse;
        double Approach=0.,CrushJ=0.;
        bool PressFold=false;
        // A solver impact can be read after the stance has changed.
        TOptional<uint16> LandingPads{};
        struct FDescent {
            float BeforeZ=0.f,AfterZ=0.f;
            FVector2f ArrivalXY=FVector2f::ZeroVector;

            // Convert the loss of downward kinetic energy to the speed
            // of a single stop. This support can claim only its share
            // of the solved motion, including refunds on breakage.
            double WorkSpeed(double Paid) const {
                const double Down=FMath::Max(0.,-double(BeforeZ));
                const double Taken=FMath::Clamp(double(AfterZ)-BeforeZ,0.,FMath::Min(Down,Paid));
                return FMath::Sqrt(Taken*(2.*Down-Taken));
            }
        };
        FDescent Descent{};

        // One solved stop can press several different pieces of a wall.
        // Keep full Chaos indices here. Hit.Item names an instance and
        // Hit.ElementIndex cannot distinguish a missing shape from zero.
        struct FReaction {
            V Point,Impulse;
            int Shape,Against;
        };
        struct FLoad {
            int Shape=INDEX_NONE,Against=INDEX_NONE;
            TArray<FReaction> Points;
            double BuckleN=0.;
            double BluntSpeed=0.,BluntPaid=0.;
            uint32 BluntStrike=0;
        };
        FLoad Load{};

        static bool StopsThrow(double Change,double Joules) {
            return Change>=295.||Joules>=720.;
        }
        double ClosingWork() const {
            return .00005*FMath::Abs(Impulse|Hit.ImpactNormal)*Approach;
        }
    };
    TArray<FContact> Contacts;
    double LastContactTime=-1;
    struct FThrowStep {
        const IPhysicsProxyBase* Owner=nullptr;
        double Stamp=0.;
        V Centre,Linear,Angular;
    };
    TArray<FThrowStep> ThrowSteps;
    struct FThrowClock;
    FThrowClock* ThrowClock=nullptr;
    void SampleThrow();
    void StartContacts();
    void StopContacts();
    void CollectContacts(const Chaos::FCollisionEventData& Event);
    TArray<FHitResult> ChipHits;
    TArray<UPrimitiveComponent*> Fresh;
    TArray<TPair<Mesh*,float>> Spray;
    FCreature Player,Rival,Scout;
    // One wrist can be held at a time. Body transforms stay in Chaos.
    struct FCounter {
        V DodgeOrigin=V::ZeroVector,PreviousAxis=V::ZeroVector,EyeSide=V::ZeroVector;
        V Intercept=V::ZeroVector;
        double Rest=0.,Arc=0.,GripLoad=0.,ApproachSpin=0.;
        float DodgeAt=-10.f,Started=-10.f,Released=-10.f;
        float ClosingParry=0.f;
        int Side=0,PlantSide=0,ViewSign=1;
        bool Landed=false,ReleasePending=false;
        bool Turning() const { return Side!=0; }
        bool CanLand(float Now) const { return !Landed&&(Turning()||Now-Released<=.78f); }
        void Measure(V Axis) {
            const double Angle=FMath::Atan2((PreviousAxis^Axis).Z,PreviousAxis|Axis);
            Arc+=Side*FMath::RadiansToDegrees(Angle);
            PreviousAxis=Axis;
        }
    } Counter;
    bool CounterRun=false,WreckRun=false,TitanRun=false;
    double DistrictTurn=0.;
    // The contact queue is consumed before CalcCamera. Keep only the
    // contact site and a weak receiver identity for the review rays.
    struct FShoulderSight {
        int Step=INDEX_NONE;
        V Point=V::ZeroVector,Normal=V::ZeroVector;
        TWeakObjectPtr<UPrimitiveComponent> Receiver;
        int Slot=INDEX_NONE,Building=INDEX_NONE;
    } ShoulderSight,CompressorSight;
    double CompressorJ2=0.;
    bool TryCatch(V From,V To,double Pad,const FHitResult& Obstacle,float Before=0.f,float Dt=0.f);
    void TurnCounter(float Dt,bool Hold);
    void EndCounter();
    static double SlamForce(double Work) { return FMath::Min(1.46,Work/14800.); }
    double SlamYield(const FPart* Face) const;
    bool CounterImpact(const FContact& Contact,float Dt,float& ApproachTime);
    void ImpactPause(float Seconds,float Rate=.34f);
    struct FBreakPulse {
        V At=V::ZeroVector,Out=V::ZeroVector;
        double Kg=0.,Work=0.;
        bool Stone=false;
    };
    double LooseMassTotal=0.;
    FBreakPulse PeakBreak;
    float FailureBeat=0.f,NextBreak=0.f,NextFailure=0.f,TailAt=-1.f,TailGain=0.f;
    V TailSource=V::ZeroVector;
    TMap<Mat*,Mat*> Chalk;
    TArray<TWeakObjectPtr<UPrimitiveComponent>> FreshStone;
    void RecordBreak(V At,V Out,double Kg,double Work,bool Stone);
    void FeelBreak();
    void BreakSound(V At,float Gain);
    V CounterWrist() const;
    float Loan=0,ScoutDelay=1.5f,ScoutAge=0;
    void LaunchScout(V Start,float Mass);
    void EndScout(bool Escaped);
    void Scavenge(float Dt);
    FInvasion Invasion;
    static constexpr float HuntRespite=7.f;
    float HuntDelay=0,HitPause=0;
    V Destination=V::ZeroVector;
    FString Opponent=TEXT("SAFFRON");
    void NextHunt(float Dt);
    void IdentifyRival();
    FInputFrame RivalIntent(V P,V R,float Dt);
    static constexpr double FightingPace=.56;
    double FightingBrake(double Effort,double Reach,double Runout) const;
    TOptional<V> FlankVehicle(V From,V Target,double Radius) const;
    UPrimitiveComponent* Held=nullptr;
    TWeakObjectPtr<UPrimitiveComponent> GripMount;
    TWeakObjectPtr<UPrimitiveComponent> PeeledLoad;
    enum class EGripLoss : uint8 { None, Blocked, OutOfReach, Lost, Split, ShieldBroken, ReleaseOnly };
    EGripLoss GripLoss=EGripLoss::None;
    float SpareTissue() const { return Player.Mass>=16.f?8.f:0.f; }
    float MeatThrowCost() const {
        return WasLift&&!Held&&!LiftConsumed?SpareTissue():0.f;
    }
    // Temporary feedback at the meter. Keep live grip and throw prompts.
    float InjuryUntil=0.f;
    FString InjuryText;
    void ReportInjury(int Leg,float LostMass);
    bool ShowInjury() const {
        const bool Spent=LiftConsumed&&(GripLoss==EGripLoss::Lost||GripLoss==EGripLoss::Split||GripLoss==EGripLoss::ReleaseOnly);
        return !Defeat&&!Held&&Time<InjuryUntil&&(!WasLift||Spent);
    }
    FString GripLine() const;
    V LastScoutSight=V::ZeroVector,LastScoutMotion=V::ZeroVector;
    double LastScoutRise=0.,NearestScoutTurn=0.;
    void SeeScout(V Here);
    void PassScoutTurn(V Here);
    TOptional<V> ScoutTurnMark() const {
        if(NearestScoutTurn<=0.||Locked||Scout.Body||Defeat||Stage!=Hunting) return {};
        return LastScoutSight+Up*LastScoutRise;
    }
    bool ScoutLock=false,ScoutFleeing=false;
    static constexpr double ScoutCornerRange=1190.,ScoutEscapeRange=1920.;
    const TCHAR* ScoutWarning(double Range) const {
        // Report only a seen retreat. Neither its direction nor its
        // distance can change the hint once the scout rounds the bend.
        if(!WatchingScout()||!Locked||!ScoutFleeing||OutOfSight>0.f||Range<=ScoutCornerRange) return nullptr;
        return Range>ScoutEscapeRange?TEXT("KEEP IN SIGHT"):TEXT("CLOSE GAP");
    }
    float OutOfSight=0;
    bool WatchingScout() const {return Scout.Body&&(Won||ScoutLock);}
    V KnownScoutPosition() const {return OutOfSight>0.f?LastScoutSight:Scout.Pos();}
    V TrackedPosition() const {return WatchingScout()?KnownScoutPosition():Rival.Pos();}
    V TrackedMotion() const {
        if(WatchingScout()&&OutOfSight>0.f) return V::ZeroVector;
        return (WatchingScout()?Scout:Rival).Body->GetPhysicsLinearVelocity();
    }
    // A transverse run is visible as a turn, even when the scout is
    // small on screen. Freeze the last visible motion at occlusion.
    int ScoutTurn(V Eye) const {
        const double Across=LastScoutMotion|(Up^Dir(LastScoutSight-Eye));
        return FMath::Abs(Across)>FMath::Max(162.,.42*LastScoutMotion.Size2D())?(Across>0.?1:-1):0;
    }
    static constexpr double PalmCloseSeconds=.182;
    float GripAge=0,GripRecoil=0,ThrowTime=0,CarryFraming=0;
    V ThrowAim=V::ForwardVector,GripPatch=V::ZeroVector;
    V GuardImpulse=V::ZeroVector;
    TWeakObjectPtr<UPrimitiveComponent> LaunchedDebris;
    V LaunchPoint=V::ZeroVector;
    bool ClearedLaunch(UPrimitiveComponent* Piece) const {
        return Piece&&Piece==LaunchedDebris.Get()&&V::DistSquared(LaunchPoint,Piece->GetComponentLocation())>69.*69.;
    }
    int LiftSide=1;
    // A cover drop and a thrown object both need a landing shot.
    // Only the latter is eligible for projectile damage.
    struct FReleaseView {
        TWeakObjectPtr<UPrimitiveComponent> Piece;
        V Origin=V::ZeroVector,Heading=V::ForwardVector;
        float At=-2.f,HitAt=-2.f;
        V Contact=V::ZeroVector;
        // A torn panel can inherit the remaining rebound, never the
        // projectile lifetime or the right to spend a second impact.
        TWeakObjectPtr<UPrimitiveComponent> TornPanel=nullptr;
        double Rebound(double Now) const {
            if(HitAt<At||Now<HitAt) return 0.;
            return 1.-FMath::SmoothStep(.125,.375,Now-HitAt);
        }
        UPrimitiveComponent* Follow(double Now) const {
            if(!TornPanel.IsExplicitlyNull()) return Rebound(Now)>0.?TornPanel.Get():nullptr;
            return Now>=At&&(Now-At<1.38||Rebound(Now)>0.)?Piece.Get():nullptr;
        }
    } ReleaseView;
    // Damage ends at impact. Retain the view for the initial rebound
    // unless the hand starts another throw.
    UPrimitiveComponent* CameraLoad() const {
        auto* Released=ReleaseView.Follow(Time);
        if(!Held||(Released&&ThrowTime<=0.f&&
            (Released==LaunchedDebris.Get()||ReleaseView.Rebound(Time)>0.))) return Released;
        return Held;
    }
    TWeakObjectPtr<UPrimitiveComponent> HuntTarget;
    float BreachAt=-3.f;
    V BreachPoint=V::ZeroVector;
    bool EnteredShop=false,BodyInside=false,FirstLoadHeavy=false;
    struct FWeb {
        static constexpr int Ribs=25,Steps=11,Total=2*Ribs*Steps;
        static constexpr float ReelRate=2.54f;
        static constexpr double RibLength=4.4; // fully drawn length in body radii
        // The four-footed forms once stretched their own back skin over the
        // ribs. The membrane is now its own tissue (DrawMembrane) on every
        // form, so the hide keeps its rest shape while gliding.
        static constexpr bool SkinSail=false;
        Skin* Panels=nullptr;
        // The rendered membrane: a refined sheet with its own skin material,
        // a fleshy leading edge and finger ridges. Rest holds the largest
        // arc-length coordinates reached since the web began to open, so
        // the texture grows with the tissue and never smears as it stretches.
        Skin* Sheet=nullptr;
        UMaterialInstanceDynamic* SheetSkin=nullptr;
        TArray<FVector2f> Rest;
        V Point[Total],Speed[Total];
        float Opening=0;
        // A glide that touches down folds once and stays folded until
        // the glide input is released.
        bool AirOpened=false,HeldShut=false;
        double Stroke=0, Bank=0, RibDrop=0;
        double Extension[2]{};
        // Contact shear opposing the reel, in units of deployed tissue weight.
        double ReelLoad[2]{};
        double Area=0;
        static double SpanLimit2(double RestSquared) {
            return FMath::Max(.0121,RestSquared*4.4*4.4);
        }
        void Spread(FCreature& G,const FScan& Scan) const;
        void Fold() {
            if(Panels) Panels->SetVisibility(false);
            if(Sheet) Sheet->SetVisibility(false);
            Rest.Reset();
            Opening=0;
            Stroke=Bank=Area=RibDrop=0;
            AirOpened=HeldShut=false;
            Extension[0]=Extension[1]=0;
            ReelLoad[0]=ReelLoad[1]=0;
        }
    } Web;
    V WindAtStreet() const;
    void Membrane(const FInputFrame& I,float Dt,bool OnGround,float CurlTime=0.f);
    void Drape();
    void DrawMembrane(const V* Nodes);
    struct FTether {
        Skin* SkinMesh=nullptr;
        V ContactNormal=V::ZeroVector,LastTip=V::ZeroVector;
        V Handhold=V::ZeroVector,WallNormal=V::ZeroVector;
        // The force, body pose and skin all read this same path.
        static constexpr int Links=24;
        V Line[Links+1]{},Velocity[Links+1]{};
        V PullAxis=V::ZeroVector,TerminalAxis=V::ZeroVector;
        V Swing=V::ZeroVector,TurnRate=V::ZeroVector;
        bool Routed=false;
        int FirstGuide=Links,LastGuide=0;
        double LastLoad=0.;
        struct FGuide {
            TWeakObjectPtr<UPrimitiveComponent> Body;
            V Point,Turn;
            int32 Slot;
        };
        TArray<FGuide,TInlineAllocator<Links>> Guides;
        double Route(FStreet& Street,V Start,V End,float Dt);
        double SupportedWeight(double Weight) const {
            return Stuck?FMath::SmoothStep(.0,1.,Tension/Weight):0.;
        }
        void Rotate(const FCreature& G,V Speed,float Dt);
        V TipNormal=V::ZeroVector,ClimbNormal=V::ZeroVector,Trail=V::ZeroVector;
        double Grip=0.,CastAt=0.,ContactAt=0.,Pull=0.;
        double CastRadius=3.;
        struct FPaw {
            TWeakObjectPtr<UPrimitiveComponent> Base;
            V Local=V::ZeroVector,Point=V::ZeroVector,Normal=V::ZeroVector;
            int32 Instance=INDEX_NONE;
            double Load=0.;
            // Reaction in body weights. A candidate or a reaching
            // hand contributes nothing until its skin is seated.
            V Reaction=V::ZeroVector;
            // Delayed strain of living tissue. Only Reaction carries
            // body weight. A peeling pad cannot supply any force.
            double Strain=0.;
            // Fraction of the two-link leg's full extension at contact.
            double Extension=0.;
            TWeakObjectPtr<UPrimitiveComponent> SkinBase;
            int32 SkinInstance=INDEX_NONE;
            V SkinPoint=V::ZeroVector,SkinNormal=V::ZeroVector;
            bool Adhesion(V& At,V& Face) const;
            // Last solved sole position, used to transfer load only after contact.
            V Sole=V::ZeroVector;
            // Keep the last solved ankle in world space so the leg
            // trails its departing shoulder after the bond peels.
            V Ankle=V::ZeroVector,Hinge=V::ZeroVector;
            double Recover=0.;
            bool Seated=false;
        } Paws[6];
        // Clockwise from the right foreleg. The first four pads
        // keep the same front/rear and left/right ordering as Boulder.
        static constexpr int PadForLeg[6]={1,5,3,2,4,0};
        static constexpr int LegForPad[6]={5,0,3,2,4,1};
        V Balance=V::ZeroVector,LaunchVelocity=V::ZeroVector;
        // Shortening draws the same tissue up through the base
        // of the tendon and the adjacent shoulder skin.
        double Gathering(double Radius) const {
            return Stuck?Grip*FMath::SmoothStep(.0,1.9,3.2-Rest/Radius):0.;
        }
        V Outlet(V Core) const {
            return Routed&&Stuck?PullAxis:(LastTip-Core).GetSafeNormal();
        }
        double Rest=0.,Tension=0.,Travelled=0.,Peel=0.,ClimbPhase=0.;
        bool Stuck=false,Climbing=false,AwaitRelease=false;
        bool OverRim=false;
        int32 Instance=INDEX_NONE;
    } Strand;
    double TendonReach() const;
    void Tendril(const FInputFrame& I,float Dt);
    void DrawTendril();
    UPrimitiveComponent* Anchor=nullptr;
    V FallCenter=V::ZeroVector;
    float FallStart=-100,FallUntil=-100;
    float LensDepth=0;
    V BurialArm=V::ZeroVector;
    V BurialRate=V::ZeroVector;
    double BurialRise=0.;
    float LiftFraming=0;
    float BuriedUntil=-100,BurialClip=0,Emerged=-100;
    FVector2D ExitPan=FVector2D::ZeroVector;
    class UPointLightComponent* CoreLight=nullptr;
    static double PointMass(const FBodyInstance& Body,V At,V Axis);
    double Heave(FCreature& G,V Direction=V::ZeroVector,double EffortScale=1.);
    double StepRise(const FCreature& G,V Heading) const;
    struct FRecovery {
        float Radius;
        double Lift=0.;
    };
    bool NarrowOpening(const FCreature& G,V Heading) const;
    FRecovery SqueezeThrough(FCreature& G,bool Compress,float Dt,V Heading=V::ZeroVector);
    double DriveThrough(FCreature& G,double Grip,float Dt,FVector2D PalmGrip=FVector2D::ZeroVector);
    struct FCrawlBrace {
        double WetReserve=0.;
        V BedNormal=V::ZeroVector;
        // The pad can still buy shear only from the loose mass.
        // Transfer remaining compression along the real bed normal.
        V Backing(V Lift,double Purchase) const
        {
            return BedNormal*(FMath::Max(0.,Lift|BedNormal)*(1.-Purchase));
        }
    };
    FCrawlBrace PressAgainstPile(FCreature& G,V Heading,float Dt,const FHitResult& Ground,double RisePush=0.);
    struct FPassage {
        V Heading=V::ZeroVector;
        double Reach=0.;
        bool RoomHere=false,RoomAhead=false,Narrow=false;
        // A short stub is useful only when a supported path continues
        // around it. A crawl turn by itself says nothing about headroom.
        // Displacement along the first swept step after the corner.
        V CrawlTurn=V::ZeroVector;
        bool ThroughCrawl=false;
        // Once the shoulders fit, the feet can reach a lower tread.
        // Measure the drop to the bottom of the actual sphere in use.
        static double StandingDepth(double Radius,double Full,double Sweep) {
            return FMath::Max(1.59*Radius,Full+18.-Sweep);
        }
        static double CrawlDepth(const FStreet& S,const FCreature& G,double Sweep);
        // Keep the fixed destination of a straight stroke already in
        // progress. A new short stub never qualifies on its own.
        TOptional<V> LastTread;
        bool ShowLane(double Radius) const {
            // A reversal invalidates the corner even inside the scan radius.
            if(ThroughCrawl) return !Intent.IsNearlyZero();
            return RoomAhead||LastTread.IsSet()||Reach>Radius*1.68;
        }
        double Elevation=0.;
        V Waypoint() const { return LastTread.Get(From+Heading*Reach+V::UpVector*Elevation); }
        V From=V::ZeroVector;
        double CheckedRadius=0.;
        // A direct opening records the stride that made it usable.
        // The HUD may recheck it after physics has moved the core.
        V Intent=V::ZeroVector,StandStep=V::ZeroVector;
        void KeepCourse(V HeadingNow) {
            if((Intent|HeadingNow)<.99) {
                StandStep=V::ZeroVector;
                LastTread.Reset();
                // Following the first leg of a bend can mean moving
                // sideways to the original search direction.
                if(ThroughCrawl&&(Heading|HeadingNow)<.99) Intent=V::ZeroVector;
            }
        }
        bool CanStand(const FStreet& S) const;
        TOptional<V> CrawlPoint(const FStreet& S,FString* Reason=nullptr) const;
        bool CanRedraw(const FStreet& S) const;
        TWeakObjectPtr<UPrimitiveComponent> Bearing;
        V LocalSeat=V::ZeroVector,CheckedSeat=V::ZeroVector;
        bool Covers(V Now,double Radius) const {
            // The core can stay fixed while its bearing rises or falls.
            // Reuse the scan only inside the same 5% sweep margin.
            if(!Bearing.IsExplicitlyNull()) {
                const auto* Slab=Bearing.Get();
                if(!Slab||!Slab->IsRegistered()||
                    V::DistSquared(Slab->GetComponentTransform().TransformPosition(LocalSeat),CheckedSeat)>
                    FMath::Square(.05*CheckedRadius)) return false;
            }
            // The crawl sweeps use 95% of the current core. A rising
            // shoulder can consume that margin before the next scan.
            if(Radius>CheckedRadius/.95) return false;
            const double Moved=FMath::Min(Radius,CheckedRadius)*.5;
            return V::DistSquared(From,Now)<=Moved*Moved;
        }
    };
    FPassage FindPassage(const FCreature& G,V Intended,V Prior) const;
    void RefreshPassage(V Direction);
    FPassage Passage;
    double FeelAgain=0.;
    struct FShoulderContact {
        double At=-1.;
        bool Split=false;
        const TCHAR* StruckName=TEXT("RUBBLE");
        TWeakObjectPtr<UPrimitiveComponent> Bearing=nullptr;
        V Seat=V::ZeroVector,Normal=V::ZeroVector;
        double LoadedAt=-1.,LoadShare=0.;
        TOptional<double> LiftStartZ{};
        V PushAxis=V::ZeroVector;
        double PushStart=0.;
        // The contacted face moves after the impulse. Follow it only
        // through the shove, and never steer to a detached far fragment.
        double Follow(double Now,V Root,double Radius,FHitResult& Face) const {
            auto* Body=Bearing.Get();
            const double Age=Now-LoadedAt;
            if(!Body||!Body->IsRegistered()||Age<0.||Age>=.56) return 0.;
            const auto& Pose=Body->GetComponentTransform();
            const V AtWorld=Pose.TransformPosition(Seat);
            const V Outward=Pose.TransformVectorNoScale(Normal);
            if(((Root-AtWorld)|Outward)<=0.) return 0.;
            const double Weight=LoadShare*(1.-FMath::SmoothStep(.18,.56,Age))*
                (1.-FMath::SmoothStep(1.76,3.2,V::Dist(AtWorld,Root)/Radius));
            if(Weight>0.) {
                Face=FHitResult();
                Face.Component=Body;
                Face.bBlockingHit=true;
                Face.ImpactPoint=AtWorld;
                Face.ImpactNormal=Outward;
            }
            return Weight;
        }
        TOptional<double> LiftTravel(double Now,V Root,double Radius,FHitResult* Loaded=nullptr) const {
            if(!LiftStartZ.IsSet()) return {};
            FHitResult Face;
            if(Follow(Now,Root,Radius,Face)<=0.) return {};
            if(Loaded) *Loaded=Face;
            return Face.ImpactPoint.Z-*LiftStartZ;
        }
        // Share the impact result line. Only report sustained resistance
        // while the player is trying to advance in the same direction.
        double TreadAt=-1.,TreadTime=0.;
        V TreadAxis=V::ZeroVector;
        void CrawlPush(double Now,double Dt,V Desired,V Velocity,V Demand,V Delivered) {
            const V Along=Desired.GetSafeNormal2D();
            const double Asked=Demand|Along,Received=Delivered|Along;
            if(Now<TreadAt||Now-TreadAt>.1||(Along|TreadAxis)<.5) TreadTime=0.;
            TreadAxis=Along;
            TreadAt=Now;
            if(Dt<=0.||Dt>.1||Asked<=0.||(Velocity|Along)>=.25*Desired.Size2D()) TreadTime=0.;
            else if(Received>=Asked*2./3.) TreadTime=FMath::Max(0.,TreadTime)+Dt;
            else if(Received<=Asked/3.) TreadTime=FMath::Min(0.,TreadTime)-Dt;
            else TreadTime=0.;
        }
        bool RecentHit(double Now) const { return Now>=At&&Now-At<.85; }
        const TCHAR* Report(double Now) const {
            if(RecentHit(Now)) return Split?TEXT("RUBBLE SPLIT"):TEXT("HIT   /   NO BREAK");
            if(Now!=TreadAt||FMath::Abs(TreadTime)<.12) return nullptr;
            return TreadTime<0.?TEXT("LOW GRIP"):TEXT("PUSHING HARD");
        }
    } ShoulderContact,ReleasedBracket;
    double BurialFloor() const;
    void LeaveBurial();
    bool BurialView(float Dt);
    V Cascade=V::ZeroVector;
    V Hook,Camera=V(-1040,0,260);
    Rot View=Rot(-16,0,0);
    double LockBearing=0.;
    double StrideYawRate=0.;
    double TurnDrive();
    double RunHeading(double From,double To,double Dt);
    void FaceMovement(const FInputFrame& I,V Forward,V ToOpponent,float Dt);
    Rot Lens=View;
    float Shoulder=1,SideBlend=0,ExchangeHold=0;
    bool OutsideFall=false;
    float PierLeap=-1.f;
    int CameraMount=1;
    bool SideView=false,Directed=false,ControlRun=false;
    // Keep the interactive opening, including civilian reactions, on the low camera.
    bool Recording() const {return Review||ControlRun||FaunaRun;}
    bool Orbit() const {return !SideView&&!Directed;}
    bool Targeting() const {return Locked&&(!Won||Scout.Body);}
    void ReplayControls(APlayerController* PC,float Dt);
    V SightAim(V From,FHitResult* SightHit=nullptr) const;
    void OrbitCamera(float Dt,double Back,V Motion);
    double ArmFraction=1.,OrbitTrim=0.;
    TOptional<V> LastReleasePoint;
    TOptional<double> LockShoulder;
    class UDirectionalLightComponent* Sun=nullptr;
    class USkyLightComponent* Sky=nullptr;
    class UExponentialHeightFogComponent* Fog=nullptr;
    class UPointLightComponent* Flash=nullptr;
    float FlashAge=2,PealDelay=-1;
    FRandomStream Storm{64131};
    class UPhysicalMaterial* FleshContact=nullptr;
    UPhysicalMaterial* Pavement=nullptr;
    struct {
        UPhysicalMaterial* Loose=nullptr;
        UPhysicalMaterial* Bonded=nullptr;
    } RubbleContact;
    UPhysicalMaterial* StockContact=nullptr;
    UPhysicalMaterial* Mucus=nullptr;
    Batch* Drops=nullptr;
    // Each bounds mesh writes density into the 3D fog grid.
    struct FAirCell {
        Mesh* Bounds;
        Mat* Density;
        double Extinction=0.;
        // The mean envelope from the rendered fog volume. Integrate
        // (1-r²) over the part of the view segment inside its ellipsoid.
        double Column(V From,V To) const;
    };
    TArray<FAirCell> Air;
    UMaterialInterface* Aerosol=nullptr;
    UStaticMesh* AirBounds=nullptr;
    V AirDrift=V::ZeroVector;
    int LitVolumes=0;
    void DepositAir(V At,double Radius,float Fog,float Age,float Seed,float Height,
                    FLinearColor Albedo,FLinearColor Glow=FLinearColor::Black,V Surge=V::ZeroVector,V Sweep=V::ZeroVector);
    struct FChip {
        // Shape numbers are part of the save. Keep existing stones
        // seated at their original depths when new split faces appear.
        enum : uint8 { SlabFace=8, Splinter, Mortar, Kinds };
        bool IsGlass() const {return Kind==6||Kind==7;}
        bool IsClay() const {return Kind==4||Kind==5;}
        int Shape() const {return Kind==SlabFace?2:Kind==Splinter?3:Kind==Mortar?5:Kind;}
        V P,Velocity;
        FQuat Turn;
        float Size=0,Age=0;
        V Dimensions() const {
            if(Kind>=SlabFace) {
                // Grain widths are stable across sleep and reload. The
                // same principal axes drive the visible mesh and contacts.
                const uint32 Seed=GetTypeHash(Size)*2654435761u;
                const double Broad=((Seed>>8)&255)/255.,Thick=(Seed>>24)/255.;
                if(Kind==SlabFace) return V(1.,.51+.39*Broad,.125+.19*Thick)*Size;
                if(Kind==Splinter) return V(1.,.29+.26*Broad,.15+.13*Thick)*Size;
                return V(1.,.54+.33*Broad,.21+.27*Thick)*Size;
            }
            return (IsGlass()?V(1,.57,.047):IsClay()?V(1,.51,.33):V(1,.83,.68))*Size;
        }
        double Reach() const {return Size*.85+.42;}
        double Height() const {return .42+.5*Dimensions().Z;}
        double Depth(V Normal) const {
            return .42+.5*(Turn.UnrotateVector(Normal).GetAbs()|Dimensions());
        }
        uint8 Kind=0;
        bool Asleep=false;
        int Instance=INDEX_NONE;
        friend FArchive& operator<<(FArchive& Ar,FChip& C) {
            return Ar<<C.P<<C.Velocity<<C.Turn<<C.Size<<C.Age<<C.Kind<<C.Asleep;
        }
    };
    Batch* ChipPools[FChip::Kinds]={};
    TArray<FChip> Chips;
    TArray<int32> Airborne;
    TMap<FIntVector,TArray<int32>> Resting;
    double RestReach=0;
    void BedChip(int32 Id);
    void WakeChip(int32 Id,V Before);
    void LiftGrit(V At,double Reach,TFunctionRef<bool(UPrimitiveComponent*)> Lifted);
    int32 NextRestingChip=0;
    FRandomStream Scatter{1907};
    // A full grit pool must not change the next load-bearing crack.
    FRandomStream GritNoise{7429};
    void Eject(V At,V Impulse,int Count,ESpall Material=ESpall::Concrete,V HalfSheet=V::ZeroVector,double GlassArea=DBL_MAX);
    void ShedBed(V Joint,FQuat BedFrame,V Flow,double Separation,int Beds,
        double Span=DBL_MAX,V Spin=V::ZeroVector);
    void RegisterChip(int32 Id);
    void ScatterStep(float Dt);
    void BrushPast(FCreature& G);
    struct FPlume {
        V Center,Velocity;
        float Age,Life,Radius,Roll,Surge;
        float Fines;
        FLinearColor Albedo;
        // Actual grains per source area after sharing the street bed.
        // Fines remains the dry or rain-bound yield used for fill time.
        double Grains=1.;
        static constexpr double InitialWidth=.41;
        static inline const FLinearColor Mortar=FLinearColor(.86f,.765f,.624f);
        // Distance the pressure front has swept through ambient air.
        double RollTravel=0.;
        // The chord carries the arc direction through a deflection.
        V ArcTravel=V::ZeroVector;
        // Only a new puff from a loaded surface waits for a solve.
        TWeakObjectPtr<UPrimitiveComponent> LiftFace=nullptr;
        V LiftPoint=V::ZeroVector;
        V Draft=V::ZeroVector;
        // Fresh fracture powder plus loose fines lifted by the pressure front.
        static double SourceLoad(double Power) {return 1.+8.*Power;}
    };
    TArray<FPlume> Plumes;
    FRandomStream DustNoise{4613};
    FPlume* Plume(V P,V Drift,float Size,float Surge=0.f,float Fines=1.f,
        FLinearColor Albedo=FPlume::Mortar,double BedShare=1.);
    void DustStep(float Dt);
    void PowerOff(int Index);
    TArray<FTransform> Rain;
    struct FRainPath {
        V End;
        bool OnRoad;
        bool Entered=false;
        double Waterline(TArrayView<FFlood> Pools,V From,V At,V Focus,double Speed,float Dt,double Diameter);
    };
    TArray<FRainPath> RainPaths;
    struct FSplash {
        V At;
        float Age,Radius;
        V Drift=V::ZeroVector;
        float Kick=0,PeakLift=0;
        // Road-facing edge normal XY, setback and drop to the asphalt.
        FVector4f Verge{0,0,0,0};
        float LowerLift=0;
        double SurfaceTime() const { return Kick>0?.48:.27; }
    };
    void WetStep(const FCreature::FPlant& Foot,V Velocity,double Radius,double Kg,bool PushOff=false);
    // Prints, smears and stains left by the flesh. See Residue.h.
    TSharedPtr<struct FResidue> Filth;
    // Pigeons, mice, a cat and a dog, and the shared "loud or fast thing
    // near here" query that animals and people both read. See Fauna.h.
    TSharedPtr<struct FFauna> Fauna;
    TArray<FSplash> Impacts;
    FRandomStream WeatherNoise{775};
    Skin* Ripples=nullptr;
    TArray<uint8> StormDepth;
    int32 NextWake=0,NextSkim=0;
    Batch* DrainCovers=nullptr;
    Batch* Manholes=nullptr;
    Skin* Streamlets=nullptr;
    double BedDepth(V At) const;
    double PavementPool(V At,const UPrimitiveComponent* Floor) const {return Floor==Asphalt?BedDepth(At):.23;}
    bool RainReaches(V At,const UPrimitiveComponent* Floor) const;
    double DrainDistance=0.;
    void Drainage(V Viewer,float Dt=0.f);
    void Precipitation(float Dt);
    float Time=0,Hour=17.87f,Rainfall=.94f,Wet=.94f,NextFlash=5,LastSave=0,Shake=0,NoticeTime=0;
    V LensKick=V::ZeroVector;
    float LensKickAt=-1.f;
    float FightShoulder=0.f;
    float RivalDraw=0.f; // intended release effort for the visible windup
    struct FStake {float PlayerKg=0,RivalKg=0,Graft=0;} Stake;
    Skin* Graft=nullptr;
    void Rematch();
    void ShowGraft();
    float ShedGraft(V Push);
    int Frame=0,Lost=0;
    bool ProfileRun=false,Stress=false,Trial=false;
    void OpeningTrial(FInputFrame& Input,float Dt);
    TArray<FVector3d> Costs;
    struct FBreakageCost {
        double ProxyClose=0.;
        double Collection=0,Tick=0,Contact=0,Fracture=0,Fragments=0,Fluid=0;
        double PhysicsBegin=0,Solve=0,Overlap=0,Move=0,Crowd=0,Skinning=0,Camera=0,Stock=0,Weather=0,RenderMesh=0;
        double Decisions=0,Ambient=0,PoseBones=0,Surface=0,Arm=0,WallPoints=0,WallSections=0,WallConvex=0;
        int64 Hits=0,Spans=0,Chips=0,Notifications=0,LooseCalls=0,SmallCalls=0;
        mutable double HideSlide=0.,FoldContact=0.,SteelFold=0.;
        int64 RawPoints=0,TouchingProxies=0;
        int32 Frames=0;
        void Report() const;
    } Cost;
    TArray<FBreakageCost> FailureSamples;
    double LastFrameTime=0;
    TArray<double> Timings;
    FString Notice;
    enum EStage:uint8 { Landing, Feeding, Hunting, Leaving, Finished };
    EStage Stage=Hunting;
    static constexpr uint8 LessonCount=3;
    uint8 PendingLesson=0; // 1-based quarry index, zero when placed
    float LessonDelay=0.f;
    float StageTime=0,DepartureHour=0,DepartureRain=0;
    TOptional<V> GlideDeck;
    bool SidewalkRun=false,MasonryRun=false,ArrivalRun=false,FinalRun=false,RaidRun=false,FormsRun=false,WingsRun=false,WingTrial=false;
    Skin* Observer=nullptr;
    V DepartureEye=V::ZeroVector,DepartureTarget=V::ZeroVector;
    Skin* NextBird=nullptr;
    Skin* NewSeed=nullptr;
    Batch* SkySeeds=nullptr;
    TArray<FTransform> Seeds;
    struct FBud {V P,Dir; double Release;};
    TArray<FBud> Vesicles;
    TArray<V> Launch;
    bool StartAtFlock() const;
    static V FlockSite() {return V(-561,0,0);}
    void PlaceOpeningWitness();
    void FirstLight();
    void Cycle(float Dt);
    void Disperse();
    void Wildlife(float Dt);
    void NextAnimal(const FString& Last);
    void PlaceLesson(int Id);
    void AnimalStep(UPrimitiveComponent* Body,FPart& Animal,float Dt);
    void FitAnimal(Skin* Hull,const FPart& Animal);
    void RelaxAnimal(UPrimitiveComponent* Body,FOffcut& Cut,float Dt);
    V FellAnimal(UPrimitiveComponent* Body,V Force,V StrikePoint,V Normal,double StrikerKg);
    void PlaceBird(V At,float Height,Rot Turn);
    V FellBird(const FHitResult& Strike,V Kick);
    bool FloodRun=false,SurgeRun=false;
    float EscapedAt=-1;
    TOptional<V> FirstFreeStep;
    V TunnelHeading=V::ZeroVector,TunnelStart=V::ZeroVector;
    float Reconsider=0,TunnelSince=0;
    bool Levering=false;
    bool Demo=false,Review=false,Breach=false,CoverRun=false,Demolition=false,Locked=false,Won=false,Defeat=false,WasLift=false,LiftConsumed=false,Dirty=false,ReadOnly=false;
    FRandomStream Random{424242};

    template<class T> T* Component()
    {
        T* C=NewObject<T>(Pawn);
        C->SetMobility(EComponentMobility::Movable);
        C->RegisterComponent();
        return C;
    }
    template<class T> T* Asset(const FString& Path)
    {
        T* O=LoadObject<T>(nullptr,*Path);
        if(!O) UE_LOG(LogTemp,Fatal,TEXT("Missing required street asset %s. Run Tools/Art.ps1."),*Path);
        Pawn->Assets.AddUnique(O);
        return O;
    }
    Mat* Surface(const FString& Name);
    // One world-space rain film covers the opaque street, including the
    // concrete channel between the asphalt and the raised kerbstones.
    TArray<Mat*,TInlineAllocator<4>> RoadFilms()
    {
        return {Surface(TEXT("asphalt")),Surface(TEXT("crossing")),Surface(TEXT("curbline")),Surface(TEXT("gutter"))};
    }
    void RoadLight();
    Mesh* PrepareShape(const FString& Type,const FString& Finish,V Pos,V Size,Rot R);
    Mesh* Shape(const FString& Type,const FString& Finish,V Pos,V Size,Rot R=Rot::ZeroRotator);
    void Solid(UPrimitiveComponent* C,bool Sim,float Kg=0,ECollisionResponse CameraResponse=ECR_Block);
    // A settled piece is a solid kinematic body on a verified support.
    // Leaving that support, a strike or an approaching hand frees it.
    struct FSettled {
        TWeakObjectPtr<UPrimitiveComponent> Support;
        FTransform Base;
        int32 Instance;
        bool Hit=false;
    };
    TMap<UPrimitiveComponent*,FSettled> SettledPieces;
    void ThawDebris(UPrimitiveComponent* Body);
    void SettleDebris(float Dt);
    // Both creatures pose against the same published physics step.
    struct FReceiverPose {
        FTransform Start,End;
        FBox Local{ForceInit};
        FGuid Geometry;
        int Step=INDEX_NONE;
        bool Continuous=false;
        bool Cable=false;
        uint8 ShaftPaid=0;
        void ReadLocked(FBodyInstance& Body,int Current,const FCoachwork* Car=nullptr);
    };
    TMap<TWeakObjectPtr<UPrimitiveComponent>,FReceiverPose> RigidReceivers;
    // Tread and shin share one reaction per animal per receiver pose.
    uint8 ShaftShare(const FCreature& Animal) const {
        return &Animal==&Player?1:&Animal==&Rival?2:&Animal==&Scout?4:8;
    }
    TArray<TWeakObjectPtr<UPrimitiveComponent>> MovingWires;
    static bool InspectLimbTravel();
    void CaptureRelease(TConstArrayView<UPrimitiveComponent*> Pieces);
    void ReadReceivers();
    // Both body types share a final world-space mantle history.
    // Allocate it only while inspecting motion, independently of IK.
    struct FHideTrace {
        TWeakObjectPtr<Skin> Surface;
        TArray<V> World;
        int Faces=0;
    } PreviousHide;
    void AuditPadTravel();
    Batch* Group(const FString& Name,const FString& Type=TEXT("Cube"),bool Collision=true);
    int Place(Batch* B,V P,V Size,Rot R=Rot::ZeroRotator);
    const TArray<FScan>& LoadScan(const FString& Id);
    Skin* Model(const FString& Id,V P,float Scale);
    void Sound(const FString& Name,V P,float Volume=1);
    void Announce(const FString& Text);
    void Frontage(int Id,V N,Batch* FrameSteel,class UPointLightComponent* Lamp);
    void Junction(V Center);
    Batch* Asphalt=nullptr;
    Batch* CementTrim=nullptr;
    Batch* FrameTrim=nullptr;
    Batch* StockLenses=nullptr;
    // The street, sidewalk, curb ramp and recut roadbed use the same
    // physical override. Decorative pavers have no contact shapes.
    bool IsPavement(const UPrimitiveComponent* Floor) const {
        return Floor&&(Floor==Asphalt||(Pavement&&Floor->BodyInstance.GetPhysMaterialOverride()==Pavement));
    }
    TArray<Batch*> Markings;
    TArray<V> LampPoles;
    struct FCrossing {
        V Base,Outward;
        bool Lamp=false;
        float Wear=0.f;
        // Two bending modes per span with pinned endpoints. Each
        // mode stores transverse displacement, velocity and pending
        // transverse force in the same cm/kg system as Chaos.
        struct FRun {
            // Each sine mode carries half the line mass.
            static constexpr double ModeKg=.5*1478.*9.*.00089;
            V Offset[2]{},Rate[2]{},Load[2]{};
            template<typename T>
            static void Advance(int Mode,double Dt,T& X,T& Speed,const T& Force) {
                const double Omega=(Mode+1)*20.;
                for(double Left=Dt;Left>0.;Left-=.006) {
                    const double H=FMath::Min(.006,Left);
                    const T Accel=Force/ModeKg-X*(Omega*Omega)-Speed*(.41*Omega);
                    Speed+=H*Accel;
                    X+=H*Speed;
                }
            }
            bool Active=false;
            V Bend(double U) const {
                return Offset[0]*FMath::Sin(PI*U)+Offset[1]*FMath::Sin(2.*PI*U);
            }
        } Runs[2];
        V CablePoint(int Row,double U) const {
            return Base-Outward*(1478.*U)+Up*(679.+85.*Row-98.*FMath::Sin(PI*U))+Runs[Row].Bend(U);
        }
        bool Cut() const {return !Lamp&&Cables.IsEmpty();}
        bool Damaged() const {return Wear>0.f||Cut();}
        int CableIndex(UPrimitiveComponent* Object,int Slot) const {
            return Cables.IndexOfByPredicate([&](const auto& Piece){return Piece.Key==Object&&Piece.Value==Slot;});
        }
        bool Carries(UPrimitiveComponent* Object,int Slot) const {return CableIndex(Object,Slot)!=INDEX_NONE;}
        // Apply the same two mode weights as PullWire. Map speed to
        // the point of contact, and impulse back through both modes.
        double CableMobility(int Segment,V& Speed,double Dt=0.) const {
            const auto& Run=Runs[Segment/14];
            const double U=(Segment%14+.5)/14.;
            double Mobility=0.;
            Speed=V::ZeroVector;
            for(int m=0;m<2;++m) {
                const double Weight=FMath::Sin((m+1)*PI*U);
                if(Dt<=0.) {
                    Speed+=Run.Rate[m]*Weight;
                    Mobility+=Weight*Weight/Run.ModeKg;
                    continue;
                }
                // During a sustained snag the pins pull back. Predict
                // the free displacement and the displacement per unit
                // impulse with the integrator that will move the span.
                V X=Run.Offset[m],Rate=Run.Rate[m];
                Run.Advance(m,Dt,X,Rate,Run.Load[m]);
                Speed+=(X-Run.Offset[m])*(Weight/Dt);
                double Move=0.,Gain=0.;
                Run.Advance(m,Dt,Move,Gain,1./Dt);
                Mobility+=Weight*Weight*Move/Dt;
            }
            return Mobility;
        }
        // Force here is the same normalized work used by direct strikes.
        // Return what remains after the anchor has absorbed its share.
        double LoadSocket(V At,double Force,double Limit) {
            const double Lever=FMath::Clamp((At.Z-Base.Z)/172.,.25,2.4);
            const double Available=FMath::Max(0.,Limit-Wear)/Lever;
            Wear+=Force*Lever;
            return FMath::Max(0.,Force-Available);
        }
        V Head() const {return Base+Outward*220.+Up*566.;}
        V Housing(int Index) const {return Base-(Up^Outward)*(473.+468.*Index)+Up*488.;}
        static V CaseSize() {return V(24.,41.,113.);}
        enum class EFace { Rim,Lens,Shade };
        // Same rows in the local frame of a bolted or detached case.
        template<class F> static void Faces(F Visit) {
            for(int h=-1;h<=1;++h) {
                const V Row=Up*(h*35.);
                Visit(h,EFace::Rim,Row+V(17.5,0.,0.),V(31.,31.,9.));
                Visit(h,EFace::Lens,Row+V(22.5,0.,0.),V(22.,22.,1.));
                Visit(h,EFace::Shade,Row+V(29.,0.,15.),V(24.,26.,2.));
            }
        }
        ULocalLightComponent* Bulb=nullptr;
        TArray<TPair<Batch*,int32>> Slots,Cables;
        int ArmBegin=INDEX_NONE;
        V Flex=V::ZeroVector,AngularRate=V::ZeroVector;
        TArray<FTransform> Unloaded;
        void StepArm(double Dt,double Frequency);
        V ArmPivot() const {return Base+Up*561.;}
        struct FArmStop { V Refund=V::ZeroVector; double Work=0.; };
        FArmStop StrikeArm(V At,V Impulse,double Kg);

    };
    TArray<FCrossing> Crossings;
    Batch* LampMasts=nullptr;
    TMap<TPair<UPrimitiveComponent*,int32>,int32> SignalParts;
    // Poses of live slots immediately before this tick's cable and arm step.
    TMap<TPair<UPrimitiveComponent*,int32>,FTransform> SignalPrior;
    int32 SignalStep=INDEX_NONE;
    using FLampDebris=TMap<TPair<UPrimitiveComponent*,int32>,UPrimitiveComponent*>;
    struct FSocketRelease { V Impulse,PriorRate; double Joules; };
    void DisconnectSignal(FCrossing& Signal,bool Mast,bool Line,V Away,bool Restore,FLampDebris* HitParts=nullptr,
        const FSocketRelease* Shear=nullptr);
    struct FWireJoint {
        UPrimitiveComponent* Next;
        class UPhysicsConstraintComponent* Pivot;
    };
    TMap<UPrimitiveComponent*,FWireJoint> WireJoints;
    void JoinWire(UPrimitiveComponent* First,UPrimitiveComponent* Next);
    void UnlinkWire(UPrimitiveComponent* Piece);
    bool PullWire(UPrimitiveComponent* Object,int Slot,V Force);
    void StepCables(float Dt);
    void DropSignals(V Corner,bool Restore);
    TSet<int32> CrackedRoads;
    TArray<FVector4> Stripped;
    void Crater(int Tile,V At,V Kick,double WorkJ);
    void BreakRoad(const FPart& Bed,V At,V Kick,double WorkJ,UPrimitiveComponent* RoadReceiver,int Tile=INDEX_NONE);
    void ExposeSubgrade(int Tile);
    TArray<FTransform> StripSurface(V At,double Extent);
    void ImpactFront(V At,double Momentum,double Down,double Mass,double DriverArea);
    void DustFront(V At,double Momentum,double Mass,double DriverArea=DBL_MAX,UPrimitiveComponent* Course=nullptr);
    void BuildCity();
    void StockShops();
    // Each packed product retains its pose on the fixture until its
    // support tips or is struck. Loose products use normal saved bodies.
    struct FProduct {
        V Center,Size;
        FVector2D Label;
        int32 Shape;
        bool SameRow(const FProduct& Other) const {
            return Shape==Other.Shape&&Size==Other.Size&&Label==Other.Label;
        }
        friend FArchive& operator<<(FArchive& Ar,FProduct& P) {
            return Ar<<P.Center<<P.Size<<P.Label<<P.Shape;
        }
    };
    // One profile for the visible shelf, its contact members, the
    // stock resting on it and the panels released by a torn case.
    struct FCaseLayout {
        V S;
        int Levels;
        double Step;
        explicit FCaseLayout(V Size) : S(Size),Levels(FMath::Max(1,FMath::RoundToInt(S.Z/45))),Step(S.Z/Levels) {}
        double Height(int Level) const {return Level*Step-S.Z*.5+3.;}
        V TraySize() const {return V(25.,S.Y,3.);}
        bool Refrigerated() const {return S.Z>230.;}
        V HoodSize() const {return V(32.,S.Y,24.);}
        V Hood() const {return V(S.X*.5+13.,0.,S.Z*.5+11.);}
        V Tray(int Level) const {
            return V((S.X+TraySize().X)*.5,0.,Level==Levels?S.Z*.5:Height(Level)-.5*TraySize().Z);
        }
    };
    struct FStockForm;
    struct FDisplay {
        Skin* MeshBody=nullptr;
        TArray<Mesh*,TInlineAllocator<6>> Tubes;
        void Disconnect(UMaterialInterface* Diffuser) {
            for(auto* Tube:Tubes) Tube->SetMaterial(0,Diffuser);
        }
        TArray<FProduct> Items;
        // Exact release profiles are local to this cabinet and never saved.
        TArray<TPair<FProduct,TSharedPtr<FStockForm>>> OpenRows;
        float Mass=174.f;
        double Shock=0.;
        V Contact=V::ZeroVector;
        static int ShockCount(double Change,double Limit) {
            const double Jolt=Change/Limit;
            return Jolt>1.?FMath::Min(12,FMath::CeilToInt((Jolt-1.)*3.)):0;
        }
        float Release=0;
        int Pinched=0; // Gravity retries after each pass over the loaded trays.
        friend FArchive& operator<<(FArchive& Ar,FDisplay& D) {return Ar<<D.Items<<D.Mass;}
    };
    TMap<UPrimitiveComponent*,FDisplay> Displays;
    void FitDisplay(UPrimitiveComponent* Cabinet,const FPart& Part,const FDisplay* Saved);
    void Dismantle(UPrimitiveComponent* Cabinet,const FHitResult& Hit,V Impulse,double WorkJ);
    void DropProducts(UPrimitiveComponent* Cabinet,TOptional<V> At,int Count,V Shift=V::ZeroVector);
    void ShiftStock(float Dt);
    static TSharedPtr<FStockForm> MakeStockForm(const FPart& Part);
    Skin* FitProduct(const FPart& Part,Skin* Existing=nullptr,FStockForm* Form=nullptr);
    void CrushProduct(Skin* MeshBody,FPart& Part,V Normal,double Work,bool PressFold=false);
    FHitResult FilmSeat(const FPart& Part) const;
    Skin* Spill(const FPart& Part,Skin* Existing=nullptr);
    void WashFilm(UPrimitiveComponent* Film,float Residue);
    // Blood deposits draw as projected liquid. The film keeps the
    // footprint, its receiver and its save record.
    UMaterialInterface* BloodPool=nullptr;
    // The same stain once rain has rinsed it: colour only, under the wet sheen.
    UMaterialInterface* BloodRinse=nullptr;
    TArray<UPrimitiveComponent*> Drying;
    float BloodWashClock=0.f,RinseDose=0.f;
    void StainDecal(Skin* Film,const FPart& Part);
    void DryStains(float Dt);
    bool OpenToRain(V At,double Lift) const;
    UPrimitiveComponent* Bleed(V At,V Along,double Length,double Width,float Kind);
    bool FeedOnRemains(FCreature& G,float Dt,float Range,double Mouth);
    int MealOf=INDEX_NONE,MealBone=INDEX_NONE;
    Skin* SeveredLimb(const FPart& Part);
    void Lighting();
    void Weather(float Dt);
    void OpenBuilding(int Index);
    UPrimitiveComponent* Add(FPart Part,V Velocity=V::ZeroVector,V Spin=V::ZeroVector,const FDisplay* SavedDisplay=nullptr,FStockForm* Form=nullptr,Skin* PreparedWall=nullptr,
        const FBrickJoint* Joint=nullptr);
    Skin* WallMesh(const FPart& Part,Skin* Existing=nullptr,TArray<UBodySetup*>* PendingBays=nullptr,
        TConstArrayView<FPart> Course={});
    bool CheckClayElbow(bool& Balanced,bool Send);
    struct FClayFlight {
        TWeakObjectPtr<UPrimitiveComponent> Hull,Stop[3];
        V Axis;
        int Id[2]{},Rows[3]{},Raw[2]{INDEX_NONE,INDEX_NONE};
        bool Known=true;
        TUniquePtr<FStreet> FreeRoom;
        TWeakObjectPtr<UPrimitiveComponent> FreePair,MortarShot;
        int JambId=INDEX_NONE;
        double InitialZ=0.;
        bool CheckBedStep(FStreet& Main);
    };
    TSharedPtr<FClayFlight> ClayFlight;
    TArray<Skin*,TInlineAllocator<8>> PrepareWalls(TConstArrayView<FPart> Pieces);
    void CookBays(TConstArrayView<UBodySetup*> Setups);
    void Remove(UPrimitiveComponent* Object);
    // Joined ranges within the release list each represent one body.
    struct FBondedRange {int Start,Count; UPrimitiveComponent* Body;};
    // Returns the number of grains already shed from opening joints.
    int ReleasePieces(UPrimitiveComponent* M,const FPart& Slab,const FHitResult& H,const TArray<FPart>& Pieces,
        V Travel,V Turn,double Speed,TConstArrayView<FPart> Panes,V Drive=V::ZeroVector,
        TConstArrayView<FBondedRange> Groups={},TConstArrayView<FPart::FRecoil> Recoil={});
    // A work-limited fracture leaves only the unused impact work for the receiver.
    bool BreakLoose(UPrimitiveComponent* M,const FHitResult& Contact,double Speed,V Delta,double Approach=0.,double* BudgetJ=nullptr,
        TOptional<V> PaidTurn={},TConstArrayView<int> Partition={},TConstArrayView<FPart::FRecoil> Response={});
    void Unbolt(UPrimitiveComponent* Object,FPart& Part);
    bool LoadCanopy(UPrimitiveComponent* Object,V Foot,double Force);
    bool ResolveTrim(FHitResult& Hit);
    bool ResolveBay(FHitResult& Hit,float PadRadius);
    struct FFacadeLoad {double Work,Impulse; TArray<FPart> Torn;};
    struct FPanePulse {V Impulse; double Joules,Radius;};
    void Impact(const FHitResult& Hit,V Velocity,float Force,double StrikerKg=100.,UPrimitiveComponent* Striker=nullptr,
        const FPanePulse* Pulse=nullptr,const V* CastingContact=nullptr,FFacadeLoad* Load=nullptr);
    void BuildFrame(int Index,int Storeys,double Rise);
    static void SetDebrisDrag(UPrimitiveComponent* Body,const FPart& Piece);
    void ReleaseMember(UPrimitiveComponent* Member,FPart& Piece);
    void CheckWallSupport(const FPart& Cut);
    void Redistribute(int Index);
    TSet<int32> Failing;
    void LoseBearing(UPrimitiveComponent* M,TConstArrayView<V> Seats);
    void FailureFront();
    void Collapse(int Index);
    void RipCanvas(UPrimitiveComponent* Body,V At,V Delta);
    void Shatter(UPrimitiveComponent* Body,V Velocity,double Arrest=0.,const FHitResult* Hit=nullptr,double Approach=0.,
                 const V* ReleaseTurn=nullptr);
    double BendSpan(UPrimitiveComponent* Shell,FPart& Piece,const FHitResult& Strike,double DV,double Approach);
    void ShedCourses(UPrimitiveComponent* Shell,const FPart& Piece,const FHitResult& Strike,double Shock,int PriorBeds);
    bool ShedPanes(UPrimitiveComponent* Shell,FPart& Piece,const FHitResult& Strike,double Shock);
    UPrimitiveComponent* ReplacePanes(UPrimitiveComponent* Shell,const FPart& FramePart,V Travel,V Turn);
    void UnseatRoof(int Index,V Velocity,V Spin,const FPart* Struck=nullptr,double StrikerKg=0.,UPrimitiveComponent* Striker=nullptr);
    void Splatter(V P,V Velocity,double SourceSpan=UE_DOUBLE_BIG_NUMBER);
    void ProcessContacts(float Dt);
    bool SerializeStage(FArchive& Ar,uint32 Version);
    bool Save();
    FString SavePath() const;
    bool ArchiveSlot() const;
    int32 PlaySlot=0;
    bool Menu=false,Switching=false,NewGame=false,MenuTest=false;
    FString MenuNotice;
    bool Interactive() const {return !Demo&&!Trial&&!Review&&!ProfileRun&&!Switching;}
    void InputRelease();
    int MenuFrame=0,FrozenFrame=0;
    void VerifyMenu(APlayerController* PC);
    void Load();
    bool ChecksOK=true;
    void Verify(bool Write);
    void Spawn(FCreature& G,V P,int Form);
    void ClearKnee(const FCreature& G,const FScan& Scan,int Leg,const FTransform& Before,
        V Hip,FLegBend& Bend,const FCollisionQueryParams& Probe) const;
    void Animate(FCreature& G,float Dt,float ApproachTime=0);
    struct FExhaust { V At,Velocity; float Age,Roll; float Vapour=0.f; };
    TArray<FExhaust> Exhaust;
    double Throttle(Skin* Hull,const FCoachwork& Car,float Dt,double FloodShare=0.) const;
    double LoadRoof(UPrimitiveComponent* Body,V Point,double Down,double Purchase,float Dt);
    void Ride(Skin* Hull,FCoachwork& Car,TOptional<double> Demand,float Dt);
    void Burn(UPrimitiveComponent* Hull,FCoachwork& Car,float Dt);
    UMaterialInterface* EngineFlame=nullptr;
    void DrawFires(float Dt);
    void Traffic(float Dt);
    void BreakThrough(FPedestrian& H,float Dt);
    void People(float Dt);
    bool CheckSprint();
    enum class ESighting : uint8 {None,Watch,Alarm};
    FHitResult WitnessBarrier(V At,V To,float Width,UPrimitiveComponent* Observer,UPrimitiveComponent* Skip=nullptr) const;
    ESighting WitnessSight(int WalkerId,V At,V Seen,float Dt) const;
    FVector2D PassingGlance(FPedestrian& Runner,V At,Rot Facing,double RibYaw) const;
    void HearStep(const FPedestrian& Runner,V Heel,V Motion);
    void StepOnCrowd(FCreature& G,const FScan& D,const FTransform& Before,
                     const FProcMeshSection& Last,const FBox& Path,float Dt);
    void Incident(V Where,bool Building);
    void Evacuate(FPedestrian& H);
    float PedestrianGrip(const FPedestrian& H) const;
    FHitResult WalkClearance(const FPedestrian& H,V P,V Goal,float& LaneWidth) const;
    V EscapeRoute(FPedestrian& H,V P,bool Evacuating);
    void Evade(FPedestrian& H,V P,bool Watching,float Dt,bool Flooded);
    void Ragdoll(FPedestrian& H,V Kick);
    // Crowd brains (Crowd.cpp). The test route -StreetCrowd films them.
    bool CrowdRun=false,FaunaRun=false;
    TSharedPtr<struct FCrowdBrain> Brain;
    void SeedCrowd();
    void CrowdStep(float Dt);
    FCrowdOrders Think(FPedestrian& H,int Id,V P,bool SeesHunter,bool Forced,float Dt);
    void CrowdVoice(FPedestrian& H,ECrowdVoice Event,float Gain=1.f);
    void CrowdRoute(FInputFrame& I,float Dt);
    void SaveCrowd(FArchive& Ar);
    bool LoadCrowd(FArchive& Ar,int64 PayloadEnd);
    bool CheckCrowd();
    enum class EKick : uint8 {Incoming,Transferred};
    void Injure(FPedestrian& Human,V Force,TOptional<V> Contact={},EKick Delivery=EKick::Incoming);
    void Hurt(FCreature& G,float Amount,V Push,TOptional<V> At={},bool Solved=false);
    void Tear(FCreature& G,float Dt);
    void Intake(FCreature& G,float Dt);
    void Stride(FCreature& G,float Dt);
    void FormBody(FCreature& G);
    V LandingSite() const;
    void ChooseForm(int Form);
    int PendingForm=INDEX_NONE;
    float FormUntil=-1,QuotedLoss=0;
    void CutAttack(FCreature& G,V Contact,V Kick);
    bool CutSupport(FCreature& Attacker,FCreature& Target,V From,V To,double Radius,const FHitResult& Obstacle);
    void WorkBarb(FCreature& G,FCreature& Target,float Dt);
    void Attack(FCreature& G,FCreature& Target,float Dt);
    void FinishStroke(FCreature& G,FCreature& Target,float& ApproachTime);
    void MeetStroke(FCreature& G,FCreature& Target,const FHitResult& H,double Radius,V PanelSpeed,float ClosingParry=0.f);
    void Eat(FCreature& G,FCreature& Target,float Dt,V Movement=V::ZeroVector);
    // Test route: knock down, feed on and photograph street casualties.
    bool RemainsRun=false;
    struct FRouteEye {V At; Rot Look; float FOV;};
    TOptional<FRouteEye> RouteEye;
    int RouteShot=0;
    void RemainsRoute(FInputFrame& I,float Dt);
    void Move(FCreature& G,const FInputFrame& Input,float Dt);
    V WindupDirection(const FCreature& G,UPrimitiveComponent** SelectedPrey=nullptr) const;
    V WindupDirection(const FCreature& G,float Effort,UPrimitiveComponent** SelectedPrey) const;
    bool OverburdenAt(const FCreature& G,V At,double R,FHitResult* Seat=nullptr) const;
    bool Overburden(const FCreature& G) const {return OverburdenAt(G,G.Pos(),G.Radius());}
    static V CastDirection(V Gap,V Speed,double LaunchSpeed,double Gravity,
        V Inherited=V::ZeroVector,double WristLimit=DBL_MAX);
    static constexpr double PickupReach=330.;
    struct FGripChoice {
        UPrimitiveComponent* Item=nullptr;
        UPrimitiveComponent* Mount=nullptr;
        V Patch=V::ZeroVector;
    };
    FGripChoice ChooseLoad() const;
    void HandleDebris(const FInputFrame& Input,float Dt);
    float PresentationDt=0,FragmentDt=0;
    void Present();
    void PlaceGrip(float Dt);
    enum class ERecoilPress : uint8 { None, Strike, Parry, Pierce };
    ERecoilPress RecoilPress=ERecoilPress::None;
    void ReadCombat(FInputFrame& I,const UPlayerInput& Keys,float Dt);
    void Step(APlayerController* PC,float Dt);
    static int FollowPedestrian();
    void CameraStep(float Dt,V BodyStep=V::ZeroVector);
    void UpdateLeafSight(float Dt);
    float LeafWeight=0.f;
    bool LeafScout=false;
    void MeasureThrow(const FMinimalViewInfo& Eye);
    void SurfaceMap(const FMinimalViewInfo& Eye);
    FHitResult Trace(V A,V B,float Radius=0,UPrimitiveComponent* Ignore=nullptr,UPrimitiveComponent* Second=nullptr,UPrimitiveComponent* Third=nullptr) const;
};

void SweepWeb(FStreet& Street,const V* Previous,double Dt);
