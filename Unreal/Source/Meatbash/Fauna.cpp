#include "Fauna.h"
#include "Simulation.h"
#include "Serialization/MemoryWriter.h"
#include "Serialization/MemoryReader.h"
#include "Camera/CameraTypes.h"
#include "Components/CapsuleComponent.h"
#include "Components/SphereComponent.h"
#include "Misc/CommandLine.h"
#include "HAL/IConsoleManager.h"
#include "Engine/OverlapResult.h"
#include "Engine/World.h"
#include "Materials/MaterialInterface.h"

namespace FaunaDetail
{
#include "FaunaWing.inl"

enum class ESpecies : uint8 { Pigeon, Mouse, Cat, Dog };
enum class EMode : uint8 {
    Forage, Peck, Look, Wary, Crouch, Flight, Curious, PeckBall, Drawn,   // pigeon
    Scurry, Freeze, Dart, Hidden,                                          // mouse
    Rest, Watch, Arch, Bolt, Climb,                                        // cat
    Sniff, Bark, Hold, Lunge, Flee,                                        // dog
    Walk
};

// Sizes in centimetres. Food is in the game's own mass units, the same as
// the lessons and the opening pigeon (height*.29).
struct FKind { const TCHAR* Scan; double Height,Length,Food,Run,Walk; };
const FKind Kinds[]={
    {TEXT("bird"),34.,34.,6.,0.,34.},
    {TEXT("rat"),7.8,14.,3.,240.,40.},     // the rat scan at mouse size
    {TEXT("cat"),42.,49.,19.,560.,70.},
    {TEXT("dog"),62.,70.,34.,650.,110.},
};

double TurnYaw(double From,double To,double Step)
{
    const double D=FMath::FindDeltaAngleDegrees(From,To);
    return FMath::Abs(D)<=Step?To:From+FMath::Sign(D)*Step;
}

// One weighted vertex of a deforming region. Low is the share of a leg
// below the knee, or the distance along a tail from its root (0..1).
struct FInfluence { int32 Vertex; float Weight,Low; };

// A procedural rig fitted once to a scan, in scan units (height 1, X
// forward, Z up, feet at Z 0). The scans carry only coarse bind weights,
// so the regions are rebuilt here from the geometry itself.
struct FRig
{
    TArray<FVector3f> P,N;
    TArray<FInfluence> Leg[4],Head,Tail,Back,Wing[2];
    TArray<int32> Touched;
    FVector3f Hip[4],Knee[4],Neck,TailRoot,Shoulder[2];
    float HipZ=.5f,KneeZ=.25f,Front=.3f,Rear=-.3f;
    bool Bird=false;
};

// Rises from A to B; with A above B it falls instead (FMath::SmoothStep only rises).
float Smooth(float A,float B,float X) {return A<=B?FMath::SmoothStep(A,B,X):1.f-FMath::SmoothStep(B,A,X);}

void Finish(FRig& R)
{
    TBitArray<> Seen(false,R.P.Num());
    auto Mark=[&](const TArray<FInfluence>& L){for(const auto& I:L) if(!Seen[I.Vertex]) {Seen[I.Vertex]=true;R.Touched.Add(I.Vertex);}};
    for(auto& L:R.Leg) Mark(L);
    Mark(R.Head);Mark(R.Tail);Mark(R.Back);Mark(R.Wing[0]);Mark(R.Wing[1]);
    R.Touched.Sort();
}

void BuildQuadruped(FRig& R,ESpecies Kind)
{
    // Paw centres from the soles, one per quadrant.
    FVector3f Paw[4];float Count[4]={};
    for(int k=0;k<4;k++) Paw[k]=FVector3f::ZeroVector;
    float MinX=1e9f;
    for(const auto& At:R.P) MinX=FMath::Min(MinX,At.X);
    const bool Mouse=Kind==ESpecies::Mouse;
    for(const auto& At:R.P) {
        if(At.Z>.06f) continue;
        // The rat's tail rests on the road. Ignore everything behind the rump.
        if(Mouse&&At.X<-.55f) continue;
        const int k=(At.X<0?2:0)+(At.Y<0?1:0);
        Paw[k]+=At;Count[k]+=1;
    }
    for(int k=0;k<4;k++) Paw[k]=Count[k]>0?Paw[k]/Count[k]:FVector3f(k<2?.3f:-.3f,k%2?-.1f:.1f,0);
    R.HipZ=Kind==ESpecies::Dog?.56f:Kind==ESpecies::Cat?.5f:.42f;
    R.KneeZ=Kind==ESpecies::Dog?.27f:Kind==ESpecies::Cat?.24f:.16f;
    const float LegR=Kind==ESpecies::Dog?.085f:Kind==ESpecies::Cat?.075f:.11f;
    for(int k=0;k<4;k++) {
        R.Hip[k]=FVector3f(Paw[k].X+(k<2?-.02f:.03f),Paw[k].Y*.75f,R.HipZ);
        R.Knee[k]=FVector3f(Paw[k].X+(k<2?-.01f:.04f),Paw[k].Y*.9f,R.KneeZ);
    }
    R.Front=FMath::Max(Paw[0].X,Paw[1].X);
    R.Rear=FMath::Min(Paw[2].X,Paw[3].X);
    R.Neck=FVector3f(R.Front+(Mouse?.02f:.0f),0,R.HipZ+(Kind==ESpecies::Dog?.12f:.08f));
    R.TailRoot=FVector3f(R.Rear-(Mouse?.18f:.1f),0,Mouse?.3f:R.HipZ+.08f);
    const float TailSpan=FMath::Max(.1f,R.TailRoot.X-MinX);
    for(int i=0;i<R.P.Num();i++) {
        const FVector3f At=R.P[i];
        // Legs: near the vertical through the paw, below the trunk.
        for(int k=0;k<4;k++) {
            if((At.X<0)!=(k>=2)||(At.Y<0)!=(k%2==1)) continue;
            const float D=FVector2f(At.X-Paw[k].X*.9f-R.Hip[k].X*.1f,At.Y-Paw[k].Y).Size();
            float W=1.f-Smooth(LegR*.8f,LegR*1.6f,D);
            W*=1.f-Smooth(R.HipZ-.2f,R.HipZ+.02f,At.Z);
            if(W<=.01f) continue;
            R.Leg[k].Add({i,W,1.f-Smooth(R.KneeZ-.04f,R.KneeZ+.05f,At.Z)});
        }
        // The head and neck, above the shoulder line and clear of the chest.
        const float Head=Mouse?Smooth(R.Neck.X-.05f,R.Neck.X+.1f,At.X)*Smooth(R.KneeZ,R.HipZ-.02f,At.Z)
            :Smooth(R.Neck.X,R.Neck.X+.14f,At.X)*Smooth(R.HipZ-.06f,R.HipZ+.08f,At.Z);
        if(Head>.01f) R.Head.Add({i,Head,0.f});
        const float Tail=Smooth(R.TailRoot.X+.04f,R.TailRoot.X-.06f,At.X)*(Mouse?1.f:Smooth(R.KneeZ,R.HipZ-.05f,At.Z));
        if(Tail>.01f) R.Tail.Add({i,Tail,FMath::Clamp((R.TailRoot.X-At.X)/TailSpan,0.f,1.f)});
        // Trunk arch profile: zero at the shoulders and rump, one mid-back.
        const float Along=FMath::Clamp((At.X-R.Rear)/FMath::Max(.05f,R.Front-R.Rear),0.f,1.f);
        const float Back=FMath::Sin(PI*Along)*Smooth(R.KneeZ,R.HipZ,At.Z);
        // Only the cat arches; the others keep a rigid trunk (most vertices stay put).
        if(Kind==ESpecies::Cat&&Back>.02f&&Head<.5f&&Tail<.5f) R.Back.Add({i,Back,0.f});
    }
    Finish(R);
}

void BuildPigeon(FRig& R,const FScan& Scan)
{
    R.Bird=true;
    R.Neck=FVector3f(.14f,0,.6f);
    R.TailRoot=FVector3f(-.2f,0,.34f);
    R.HipZ=.22f;R.KneeZ=.1f;
    for(int k=0;k<2;k++) {
        R.Hip[k]=FVector3f(.0f,k?-.055f:.055f,.24f);
        R.Knee[k]=FVector3f(.0f,k?-.055f:.055f,.1f);
        R.Shoulder[k]=FVector3f(.06f,k?-.11f:.11f,.6f);
    }
    const bool Bound=Scan.Bones.Num()==R.P.Num()&&Scan.Weights.Num()==R.P.Num();
    for(int i=0;i<R.P.Num();i++) {
        const FVector3f At=R.P[i];
        // The scan binds the skull to bone 1. Carry the neck with a falloff.
        float Skull=0.f;
        if(Bound) {
            const FColor& J=Scan.Bones[i];const FColor& W=Scan.Weights[i];
            Skull=((J.R==1?W.R:0)+(J.G==1?W.G:0)+(J.B==1?W.B:0)+(J.A==1?W.A:0))/255.f;
        }
        const float Head=FMath::Max(Skull,Smooth(.5f,.7f,At.Z)*Smooth(-.08f,.08f,At.X));
        if(Head>.01f) R.Head.Add({i,Head,Skull});
        if(At.Z<.2f&&FMath::Abs(At.X)<.16f) {
            const int k=At.Y<0?1:0;
            R.Leg[k].Add({i,1.f-Smooth(.15f,.2f,At.Z),1.f-Smooth(.06f,.12f,At.Z)});
        }
        const float Tail=Smooth(-.2f,-.32f,At.X)*(1.f-Smooth(.4f,.5f,At.Z));
        if(Tail>.01f) R.Tail.Add({i,Tail,FMath::Clamp((-.2f-At.X)/.32f,0.f,1.f)});
        // The folded wing plates on either flank.
        const float Plate=Smooth(.09f,.14f,FMath::Abs(At.Y))*Smooth(.28f,.36f,At.Z)*(1.f-Smooth(.62f,.7f,At.Z));
        if(Plate>.01f) R.Wing[At.Y<0?1:0].Add({i,Plate,0.f});
        const float Breast=Smooth(.0f,.2f,At.X)*Smooth(.25f,.4f,At.Z)*(1.f-Smooth(.55f,.62f,At.Z));
        if(Breast>.02f) R.Back.Add({i,Breast,0.f});
    }
    Finish(R);
}

// Pose inputs shared by every species. Angles in radians.
struct FPoseInput
{
    double Gait=0.;        // cycle position, cycles
    double Stride=0.;      // 0 stand .. 1 full stride
    int Pattern=0;         // 0 walk, 1 trot, 2 gallop
    double HeadYaw=0.,HeadPitch=0.,HeadRoll=0.;
    FVector3f HeadShift=FVector3f::ZeroVector;
    double TailYaw=0.,TailPitch=0.,TailSpread=0.;
    double Arch=0.,Squash=0.,Breath=0.;
    double LegTuck=0.;     // pigeon: legs folded in flight
    double WingLift=0.;    // pigeon: folded plates raised for the spread wing
};

FQuat4f Turn(FVector3f Axis,double Angle) {return FQuat4f(Axis,float(Angle));}

// Rebuild only the influenced vertices from the rest scan. Everything
// else in Pose keeps its rest position from the first call.
void Deform(const FRig& R,const FPoseInput& In,TArray<FVector>& Pose,TArray<FVector>& Normal,
            TArray<FVector3f>& Work,TArray<FVector3f>& WorkN)
{
    const int32 Count=R.P.Num();
    if(Work.Num()!=Count) {
        Work=R.P;WorkN=R.N;
        Pose.SetNumUninitialized(Count);Normal.SetNumUninitialized(Count);
        for(int i=0;i<Count;i++) {Pose[i]=FVector(R.P[i]);Normal[i]=FVector(R.N[i]);}
    }
    for(int32 Vi:R.Touched) {Work[Vi]=R.P[Vi];WorkN[Vi]=R.N[Vi];}
    // Legs.
    static const double WalkPhase[4]={.25,.75,0.,.5},TrotPhase[4]={0.,.5,.5,0.},GallopPhase[4]={.55,.45,.0,.1};
    const int Legs=R.Bird?2:4;
    for(int k=0;k<Legs;k++) {
        const double Offset=R.Bird?k*.5:In.Pattern==0?WalkPhase[k]:In.Pattern==1?TrotPhase[k]:GallopPhase[k];
        const double Duty=R.Bird?.55:In.Pattern==0?.64:In.Pattern==1?.5:.38;
        const double P=FMath::Frac(In.Gait+Offset);
        double Swing,Lift;
        if(P<Duty) {Swing=.5-P/Duty;Lift=0.;}
        else {const double Q=(P-Duty)/(1.-Duty);Swing=-.5+FMath::SmoothStep(0.,1.,Q);Lift=FMath::Sin(PI*Q);}
        const double Reach=R.Bird?.75:In.Pattern==2?.7:.45;
        // Positive pitch swings the paw forward: stance carries it back.
        double Hip=Swing*Reach*In.Stride;
        double Knee=Lift*In.Stride*(R.Bird?1.2:.8);
        if(R.Bird&&In.LegTuck>0.) {Hip=FMath::Lerp(Hip,-1.2,In.LegTuck);Knee=FMath::Lerp(Knee,1.9,In.LegTuck);}
        // A crouch folds every joint; the paw stays on the ground.
        Hip+=In.Squash*(k<2?-.35:.45);Knee+=In.Squash*(k<2?.9:-1.1);
        const FQuat4f HipTurn=Turn(FVector3f(0,-1,0),Hip);
        const FVector3f KneeAt=HipTurn.RotateVector(R.Knee[k]-R.Hip[k])+R.Hip[k];
        const FQuat4f KneeTurn=Turn(FVector3f(0,-1,0),Hip+(k<2&&!R.Bird?-Knee:Knee));
        for(const auto& I:R.Leg[k]) {
            const FVector3f Rest=Work[I.Vertex];
            const FVector3f Upper=HipTurn.RotateVector(Rest-R.Hip[k])+R.Hip[k];
            const FVector3f Lower=KneeTurn.RotateVector(Rest-R.Knee[k])+KneeAt;
            FVector3f Moved=FMath::Lerp(Upper,Lower,I.Low);
            if(In.Squash>0.) Moved.Z*=1.f-float(In.Squash)*.55f*FMath::Max(0.f,1.f-Rest.Z/R.HipZ);
            Work[I.Vertex]=FMath::Lerp(Rest,Moved,I.Weight);
            const FVector3f N=FMath::Lerp(HipTurn.RotateVector(WorkN[I.Vertex]),KneeTurn.RotateVector(WorkN[I.Vertex]),I.Low);
            WorkN[I.Vertex]=FMath::Lerp(WorkN[I.Vertex],N,I.Weight).GetSafeNormal();
        }
    }
    // Trunk: arch, breathing and the bird's breast swell.
    for(const auto& I:R.Back) {
        FVector3f& At=Work[I.Vertex];
        At.Z+=float((R.Bird?.0:In.Arch*.14)*I.Weight);
        const float Swell=float(In.Breath*.012*I.Weight);
        At.Y*=1.f+Swell*4.f;At.Z+=Swell;
    }
    // Head: look, peck, bob. The neck bends with the partial weights.
    const FQuat4f Look=Turn(FVector3f(0,0,1),In.HeadYaw)*Turn(FVector3f(0,-1,0),In.HeadPitch)*Turn(FVector3f(1,0,0),In.HeadRoll);
    for(const auto& I:R.Head) {
        const FVector3f Rest=Work[I.Vertex];
        const FVector3f Moved=Look.RotateVector(Rest-R.Neck)+R.Neck+In.HeadShift;
        Work[I.Vertex]=FMath::Lerp(Rest,Moved,I.Weight);
        WorkN[I.Vertex]=FMath::Lerp(WorkN[I.Vertex],Look.RotateVector(WorkN[I.Vertex]),I.Weight).GetSafeNormal();
    }
    // Tail: bend grows along its length.
    for(const auto& I:R.Tail) {
        const FVector3f Rest=Work[I.Vertex];
        const double Along=R.Bird?1.:I.Low;
        const FQuat4f Bend=Turn(FVector3f(0,0,1),In.TailYaw*Along)*Turn(FVector3f(0,-1,0),In.TailPitch*Along);
        FVector3f Moved=Bend.RotateVector(Rest-R.TailRoot)+R.TailRoot;
        if(R.Bird) Moved.Y*=1.f+float(In.TailSpread)*1.6f*I.Low;
        Work[I.Vertex]=FMath::Lerp(Rest,Moved,I.Weight);
        WorkN[I.Vertex]=FMath::Lerp(WorkN[I.Vertex],Bend.RotateVector(WorkN[I.Vertex]),I.Weight).GetSafeNormal();
    }
    // Folded plates lift a little off the back when the real wing opens.
    for(int s=0;s<2;s++) for(const auto& I:R.Wing[s]) {
        FVector3f& At=Work[I.Vertex];
        At.Z+=float(In.WingLift*.05*I.Weight);
        At.Y*=1.f-float(In.WingLift*.25*I.Weight);
    }
    for(int32 Vi:R.Touched) {Pose[Vi]=FVector(Work[Vi]);Normal[Vi]=FVector(WorkN[Vi]);}
}

// One spread wing: flap about the shoulder, the hand lagging and folding.
void PoseWing(int Side,double Flap,double Hand,double Fold,double Sweep,TArray<FVector>& P,TArray<FVector>& N,
              TArray<int32>& Index,TArray<FVector2D>& UV,FVector3f Shoulder)
{
    const float Mirror=Side?-1.f:1.f;
    if(P.Num()!=WingVertexCount) {
        P.SetNumUninitialized(WingVertexCount);N.SetNumUninitialized(WingVertexCount);UV.SetNumUninitialized(WingVertexCount);
        Index.SetNumUninitialized(WingIndexCount);
        for(int i=0;i<WingVertexCount;i++) UV[i]=FVector2D(WingVertices[i*9+6],WingVertices[i*9+7]);
        // The generator winds counter-clockwise like the scans, which
        // LoadScan turns over for Unreal; the mirrored wing turns back.
        for(int i=0;i<WingIndexCount;i+=3) {
            Index[i]=WingIndices[i];
            Index[i+1]=Side?WingIndices[i+1]:WingIndices[i+2];
            Index[i+2]=Side?WingIndices[i+2]:WingIndices[i+1];
        }
    }
    // Radians; Flap positive raises the tip. Fold 1 draws the hand back
    // along the body, Sweep turns the whole wing back about the shoulder.
    const FQuat4f Arm=Turn(FVector3f(1,0,0),Flap*Mirror)*Turn(FVector3f(0,0,1),-Sweep*Mirror);
    const FQuat4f Wrist=Turn(FVector3f(1,0,0),Hand*Mirror)*Turn(FVector3f(0,0,1),-Fold*1.9*Mirror);
    const float Close=1.f-float(Fold)*.45f;
    const FVector3f Joint=FVector3f(0.02f,.40f*Mirror,0)*Close;
    for(int i=0;i<WingVertexCount;i++) {
        const float* W=&WingVertices[i*9];
        FVector3f At(W[0],W[1]*Mirror*Close,W[2]),Nr(W[3],W[4]*Mirror,W[5]);
        const float Share=W[8];
        const FVector3f Outer=Wrist.RotateVector(At-Joint)+Joint;
        const FVector3f Bent=FMath::Lerp(At,Outer,Share);
        const FVector3f BentN=FMath::Lerp(Nr,Wrist.RotateVector(Nr),Share);
        P[i]=FVector(Arm.RotateVector(Bent)+Shoulder);
        N[i]=FVector(Arm.RotateVector(BentN).GetSafeNormal());
    }
}

struct FTuft {FVector At,Velocity;FQuat Turn;float Age,Size,Spin;bool Down;};
struct FImplBody
{
    FStreet& S;
    explicit FImplBody(FStreet& In):S(In){}
    struct FBeast
    {
        TWeakObjectPtr<UPrimitiveComponent> Body;
        Skin* Pelt=nullptr;
        Skin* Wings=nullptr;
        ESpecies Kind=ESpecies::Pigeon;
        EMode Mode=EMode::Forage;
        FRandomStream Dice;
        double Height=30.,Scale=30.,Food=1.;
        FVector Feet=FVector::ZeroVector,Home=FVector::ZeroVector,Goal=FVector::ZeroVector;
        FVector Velocity=FVector::ZeroVector;
        double Yaw=0.,YawGoal=0.,Speed=0.,SpeedGoal=0.;
        double Clock=0.,ModeTime=0.,Think=0.,Alarm=0.,Gait=0.;
        double HeadYaw=0.,HeadYawGoal=0.,HeadRoll=0.,LookHold=0.;
        double Arch=0.,Squash=0.,BodyPitch=0.,Lift=0.;
        double Peck=0.,Bark=0.,Bob=0.;
        int Pecks=0,Barks=0;
        bool Curious=false,Opening=false,Leashed=false,WallLeft=false;
        FVector Wall=FVector::ZeroVector;    // mouse: wall normal it hugs
        double Perch=0.;                     // cat: on a sill
        FVector Ledge=FVector::ZeroVector;   // cat: sill to climb; mouse: its drain
        // Flight.
        FVector From=FVector::ZeroVector,To=FVector::ZeroVector;
        double FlightTime=0.,FlightSpan=1.,Altitude=300.,Flap=0.,FlapRate=7.;
        // Absorption.
        FVector DrawFrom=FVector::ZeroVector;
        double Shrink=1.;
        bool Fluffed=false;
        // Scratch, kept for the life of the animal.
        TArray<FVector> Pose,Normal,WingP[2],WingN[2];
        TArray<FVector3f> Work,WorkN;
        TArray<int32> WingIndex[2];
        TArray<FVector2D> WingUV[2];
        double PoseDue=0.,Signature=1e30;
        bool Posed=false;
        FTransform Base=FTransform::Identity;
    };
    TArray<FBeast> Beasts;
    TMap<FString,FRig> Rigs;
    struct FNoise {FVector At;double Loud,Radius,Age;};
    TArray<FNoise> Noises;
    struct FMover {FVector At,Velocity;double Radius;};
    TArray<FMover> Movers;
    TArray<FVector> CrowdLast;
    double CrowdClock=0.;
    TArray<TWeakObjectPtr<UPrimitiveComponent>> Carcasses;
    TArray<FVector> Drains;
    // Feathers and fur left behind.
    Batch* Fluff[3]={};
    TArray<FTuft> Tufts[3];
    TArray<FTransform> TuftScratch;
    bool Active=true,Ambient=false,Populated=false,Route=false;
    double Spent=0.,Report=0.,Shaping=0.,Upload=0.;int64 Frames=0,PosedCount=0;int32 PosesThisFrame=0;
    double StillTime=0.;FVector LastBall=FVector::ZeroVector;
    // Route.
    bool Big=false;
    double RouteClock=0.;
    FVector Kerb=FVector::ZeroVector,KerbAlong=FVector::ForwardVector,WallOut=FVector::ForwardVector,WallAt=FVector::ZeroVector;
    TOptional<TPair<FVector,FVector>> Eye;
    double Lens=50.;
    int32 Star=INDEX_NONE;  // the curious pigeon, for the camera
    FVector DrawnAt=FVector::ZeroVector;double DrawnClock=-1.;

    const FRig& Rig(ESpecies Kind)
    {
        const FString Id=Kinds[int(Kind)].Scan;
        if(const FRig* Found=Rigs.Find(Id)) return *Found;
        FRig& R=Rigs.Add(Id);
        const FScan& Scan=S.LoadScan(Id)[0];
        R.P.Reserve(Scan.P.Num());R.N.Reserve(Scan.N.Num());
        for(const FVector& At:Scan.P) R.P.Add(FVector3f(At));
        for(const FVector& At:Scan.N) R.N.Add(FVector3f(At));
        if(Kind==ESpecies::Pigeon) BuildPigeon(R,Scan);
        else BuildQuadruped(R,Kind);
        UE_LOG(LogTemp,Display,TEXT("Fauna rig %s: %d vertices, %d posed, legs %d %d %d %d head %d tail %d"),*Id,R.P.Num(),R.Touched.Num(),
            R.Leg[0].Num(),R.Leg[1].Num(),R.Leg[2].Num(),R.Leg[3].Num(),R.Head.Num(),R.Tail.Num());
        return R;
    }

    FHitResult Ground(FVector At,const UPrimitiveComponent* Skip,double Above=60.,double Below=260.) const
    {
        FCollisionQueryParams Q(SCENE_QUERY_STAT(FaunaGround),false);
        if(Skip) Q.AddIgnoredComponent(Skip);
        if(S.Player.Body) Q.AddIgnoredComponent(S.Player.Body);
        if(S.Rival.Body) Q.AddIgnoredComponent(S.Rival.Body);
        FHitResult H;
        S.World->LineTraceSingleByChannel(H,At+Up*Above,At-Up*Below,ECC_Visibility,Q);
        return H;
    }
    FHitResult Ray(FVector A,FVector B,double Radius,const UPrimitiveComponent* Skip) const
    {
        FCollisionQueryParams Q(SCENE_QUERY_STAT(FaunaRay),false);
        if(Skip) Q.AddIgnoredComponent(Skip);
        if(S.Player.Body) Q.AddIgnoredComponent(S.Player.Body);
        FHitResult H;
        if(Radius>0.) S.World->SweepSingleByChannel(H,A,B,FQuat::Identity,ECC_Visibility,FCollisionShape::MakeSphere(Radius),Q);
        else S.World->LineTraceSingleByChannel(H,A,B,ECC_Visibility,Q);
        return H;
    }

    // ---- Spawning and adoption ----
    FBeast* Adopt(UPrimitiveComponent* Body)
    {
        if(!Body) return nullptr;
        for(auto& B:Beasts) if(B.Body.Get()==Body) return &B;
        FPart* Part=S.Parts.Find(Body);
        if(!Part||Part->Site!=FFauna::Tag) return nullptr;
        ESpecies Kind;
        if(Part->Kind==FPart::Bird) Kind=ESpecies::Pigeon;
        else if(Part->Kind!=FPart::Prey) return nullptr;
        else if(Part->Finish==TEXT("rat")) Kind=ESpecies::Mouse;
        else if(Part->Finish==TEXT("cat")) Kind=ESpecies::Cat;
        else if(Part->Finish==TEXT("dog")) Kind=ESpecies::Dog;
        else return nullptr;
        Skin* Pelt=nullptr;
        for(int c=0;c<Body->GetNumChildrenComponents()&&!Pelt;c++) Pelt=Cast<Skin>(Body->GetChildComponent(c));
        if(!Pelt) return nullptr;
        FBeast& B=Beasts.AddDefaulted_GetRef();
        B.Body=Body;B.Pelt=Pelt;B.Kind=Kind;
        B.Dice.Initialize(int32(Beasts.Num()*7919+int(Kind)*131+int(Body->GetComponentLocation().X)));
        B.Height=Part->Size.Z;B.Scale=Pelt->GetComponentScale().Z;B.Food=Part->Food;
        B.Yaw=B.YawGoal=Part->Angle.Yaw;
        B.Feet=Pelt->GetComponentLocation();
        B.Home=B.Goal=B.Feet;
        B.Clock=B.Dice.FRandRange(0.,10.);
        B.Think=B.Dice.FRandRange(0.,.3);
        B.LookHold=B.Dice.FRandRange(0.,1.);
        B.Mode=Kind==ESpecies::Pigeon?EMode::Forage:Kind==ESpecies::Mouse?EMode::Scurry:Kind==ESpecies::Cat?EMode::Rest:EMode::Sniff;
        // Keep the visibility hull for strikes. A driven animal yields
        // in GiveGround and cannot brace a foot or trap the moving hide.
        // FellAnimal restores the solid body when the animal falls.
        Body->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
        B.Opening=Kind==ESpecies::Pigeon&&S.Stage==FStreet::Landing;
        B.Leashed=B.Opening;
        Rig(Kind);
        return &B;
    }

    FBeast* Place(ESpecies Kind,FVector Feet,double Yaw,double SizeScale=1.)
    {
        const FKind& K=Kinds[int(Kind)];
        FPart Part;
        Part.Site=FFauna::Tag;
        Part.Angle=Rot(0,Yaw,0);
        const double H=K.Height*SizeScale;
        Part.Food=float(K.Food*SizeScale);
        if(Kind==ESpecies::Pigeon) {
            Part.Kind=FPart::Bird;Part.Finish=TEXT("bird");Part.Size=V(H);
            Part.Center=Feet+Up*H*.5;
        } else {
            Part.Kind=FPart::Prey;Part.Finish=K.Scan;Part.Size=V(K.Length*SizeScale,.52*H,H);
            Part.Center=Feet+Up*(H*.5+1.);
        }
        // A street animal is not the lesson's quarry.
        const auto Keep=S.HuntTarget;
        auto* Body=S.Add(Part);
        S.HuntTarget=Keep;
        return Body?Adopt(Body):nullptr;
    }

    FVector Floor(FVector At,bool* Found=nullptr) const
    {
        const auto H=Ground(At,nullptr,120.,900.);
        if(Found) *Found=H.bBlockingHit&&H.ImpactNormal.Z>.85;
        return H.bBlockingHit?FVector(H.ImpactPoint):At;
    }

    void Flock(FVector Centre,int Count,int Seed)
    {
        FRandomStream R(Seed);
        for(int i=0;i<Count;i++) {
            const FVector At=Centre+FVector(R.FRandRange(-160.,160.),R.FRandRange(-90.,90.),0.);
            bool Ok=false;const FVector Feet=Floor(At,&Ok);
            if(!Ok||FMath::Abs(Feet.Z-Centre.Z)>40.) continue;
            Place(ESpecies::Pigeon,Feet,R.FRandRange(-180.,180.),R.FRandRange(.9,1.1));
        }
    }

    // From the road, find the kerb face and the building face beyond it.
    // Walks the ground profile: the kerb is the first step up of a
    // hand's height, the wall the first face at knee height beyond it.
    bool Survey(FVector From,FVector Across,FVector& KerbOut,FVector& WallFoot,FVector& Out) const
    {
        const FVector Road=Ground(From,nullptr,60.,200.).bBlockingHit?FVector(Ground(From,nullptr,60.,200.).ImpactPoint):From;
        // The building face first, at knee height, then the kerb between.
        const FVector Knee=Road+Up*70.;
        const auto Face=Ray(Knee,Knee+Across*3200.,0.,nullptr);
        if(!Face.bBlockingHit||FMath::Abs(Face.ImpactNormal.Z)>.5) {
            UE_LOG(LogTemp,Display,TEXT("Fauna survey from %s along %s: no wall (%s)"),*Road.ToCompactString(),*Across.ToCompactString(),
                Face.bBlockingHit?*GetNameSafe(Face.GetComponent()):TEXT("nothing"));
            return false;
        }
        Out=Face.ImpactNormal.GetSafeNormal2D();
        WallFoot=Ground(FVector(Face.ImpactPoint)+Out*30.-Up*70.,nullptr,60.,120.).ImpactPoint;
        if(WallFoot.IsZero()) WallFoot=FVector(Face.ImpactPoint)+Out*30.-Up*70.;
        // Walk back from the wall: the kerb is where the ground drops a hand.
        double Last=WallFoot.Z;
        KerbOut=WallFoot+Out*250.;
        bool Found=false;
        for(double Back=40.;Back<Face.Distance;Back+=12.) {
            const auto Hit=Ground(WallFoot+Out*Back,nullptr,40.,80.);
            if(!Hit.bBlockingHit) continue;
            const double Drop=Last-Hit.ImpactPoint.Z;
            if(Drop>5.&&Drop<40.) {KerbOut=FVector(Hit.ImpactPoint)-Out*6.;Found=true;break;}
            Last=Hit.ImpactPoint.Z;
        }
        UE_LOG(LogTemp,Display,TEXT("Fauna survey wall %s (%s) %.0f cm from the road, kerb %s%s"),*WallFoot.ToCompactString(),*GetNameSafe(Face.GetComponent()),
            Face.Distance,*KerbOut.ToCompactString(),Found?TEXT(""):TEXT(" (no step found, assumed)"));
        return true;
    }

    // Look for a sill or ledge on a wall, above the pavement.
    bool FindLedge(FVector WallFoot,FVector Out,FVector Along,FVector& Seat) const
    {
        for(double Slide:{0.,80.,-80.,160.,-160.,260.,-260.,380.,-380.})
        for(double H=70.;H<=240.;H+=14.) {
            const FVector Probe=WallFoot+Along*Slide+Out*22.+Up*(H+30.);
            const auto Top=Ray(Probe,Probe-Up*34.,0.,nullptr);
            if(!Top.bBlockingHit||Top.bStartPenetrating||Top.ImpactNormal.Z<.92) continue;
            if(Top.ImpactPoint.Z-WallFoot.Z<55.) continue;
            // Room for a cat: nothing directly above the seat.
            if(Ray(Top.ImpactPoint+Up*6.,Top.ImpactPoint+Up*44.,8.,nullptr).bBlockingHit) continue;
            Seat=Top.ImpactPoint;
            return true;
        }
        return false;
    }

    void Populate(bool FromSave)
    {
        if(Populated) return;
        Populated=true;
        if(!Active) return;
        for(auto& [Body,Part]:S.Parts) if(Part.Site==FFauna::Tag) Adopt(Body);
        if(S.DrainCovers) for(int i=0;i<S.DrainCovers->GetInstanceCount();i++) {
            FTransform T;
            if(S.DrainCovers->GetInstanceTransform(i,T,true)&&!T.GetScale3D().IsNearlyZero()) Drains.Add(T.GetLocation());
        }
        if(Route) {RouteScene();return;}
        if(!Ambient) return;
        // Saved bodies already account for the surviving flock. Their
        // transforms persist, but a flight path is not a ground perch.
        if(FromSave) {
            for(auto& B:Beasts) if(B.Kind==ESpecies::Pigeon) {
                if(B.Mode==EMode::Drawn) continue;
                const auto Foot=Ground(B.Feet,B.Body.Get(),5.,5.);
                if(Foot.IsValidBlockingHit()) continue;
                Takeoff(B,B.Feet-Rot(0.,B.Yaw,0.).Vector());
                B.FlightTime=0.;
                SetMode(B,EMode::Flight);
            }
            return;
        }
        // Two flocks, two mice, a cat and a dog around the start.
        const FVector Start=S.Player.Body?S.Player.Pos():FVector::ZeroVector;
        int Placed=0;
        for(int Side=0;Side<2;Side++) {
            const FVector Across=Side?-FVector::RightVector:FVector::RightVector;
            for(double Along:{-1400.,1800.}) {
                FVector KerbAt,WallFoot,Out;
                if(!Survey(Start+FVector(Along,0,0),Across,KerbAt,WallFoot,Out)) continue;
                const FVector Walkway=(KerbAt+WallFoot)*.5;
                if(Placed==0) Flock(Walkway,7,811);
                else if(Placed==1) {
                    Place(ESpecies::Mouse,KerbAt-Across*4.,0.);
                    Place(ESpecies::Dog,Walkway+FVector(300,0,0),180.);
                } else if(Placed==2) {
                    FVector Seat;
                    if(FindLedge(WallFoot,Out,FVector::ForwardVector,Seat)) {
                        if(FBeast* Cat=Place(ESpecies::Cat,Seat,Out.Rotation().Yaw)) {Cat->Perch=1.;Cat->Ledge=Seat;Cat->Mode=EMode::Watch;}
                    } else Place(ESpecies::Cat,WallFoot+Out*20.,Out.Rotation().Yaw);
                    Place(ESpecies::Mouse,WallFoot+Out*5.+FVector(-300,0,0),90.);
                } else Flock(Walkway,6,977);
                Placed++;
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Fauna populated %d animals (%d drains)"),Beasts.Num(),Drains.Num());
    }

    // ---- Senses ----
    double Threat(const FBeast& B,FVector& From,double& Size) const
    {
        double Worst=0.;
        From=FVector::ZeroVector;Size=0.;
        const double Base=B.Kind==ESpecies::Pigeon?260.:B.Kind==ESpecies::Mouse?190.:B.Kind==ESpecies::Cat?320.:420.;
        for(const FCreature* G:{&S.Player,&S.Rival,&S.Scout}) {
            if(!G->Body||G->Mass<=0.f) continue;
            const FVector At=G->Pos();
            const FVector Off=B.Feet-At;
            const double R=G->Radius();
            const double D=FMath::Max(0.,Off.Size2D()-R);
            const double Range=Base+2.2*R;
            if(D>Range*2.5) continue;
            const FVector Vel=G->Body->GetPhysicsLinearVelocity();
            const double Speed=Vel.Size();
            const double Closing=FMath::Max(0.,Vel|Off.GetSafeNormal2D());
            const double Near=FMath::Clamp((Range*1.6-D)/(Range*1.6),0.,1.);
            // A lump of meat lying still is not a threat until it is big.
            // Anything that moves, or anything the size of a monster, is.
            const double Presence=FMath::Max(FMath::Clamp((Speed-10.)/60.,0.,1.),FMath::Clamp((G->Mass-14.)/40.,0.,1.));
            double F=Presence*Near*(.3+.7*FMath::Clamp(Speed/260.,0.,1.))*(1.+.6*FMath::Clamp(Closing/200.,0.,1.));
            if(D<Range*.35) F=FMath::Max(F,Presence*(.55+.45*(1.-D/(Range*.35))));
            if(F>Worst) {Worst=F;From=At;Size=G->Mass;}
        }
        // Running people and loud events.
        FVector Source=FVector::ZeroVector;
        const double Loud=Commotion(B.Feet,B.Kind==ESpecies::Dog?2400.:1500.,&Source);
        // Pigeons flush at any bang; a mouse freezes first and bolts at a real threat.
        const double Scare=B.Kind==ESpecies::Dog?.35:B.Kind==ESpecies::Cat?.5:B.Kind==ESpecies::Mouse?.45:1.;
        if(Loud*Scare>Worst) {Worst=Loud*Scare;From=Source;Size=0.;}
        return Worst;
    }

    double Commotion(FVector At,double Radius,FVector* Source) const
    {
        double Most=0.;
        for(const auto& N:Noises) {
            const double D=FVector::Dist(N.At,At);
            const double Reach=FMath::Min(Radius+N.Radius,N.Radius*1.5);
            if(D>Reach) continue;
            const double L=N.Loud*FMath::Exp(-N.Age*1.6)*(1.-D/Reach);
            if(L>Most) {Most=L;if(Source) *Source=N.At;}
        }
        for(const auto& M:Movers) {
            const double D=FMath::Max(0.,FVector::Dist2D(M.At,At)-M.Radius);
            if(D>Radius*.5) continue;
            const double Fast=FMath::Clamp((M.Velocity.Size2D()-180.)/320.,0.,1.);
            const double L=Fast*(1.-D/(Radius*.5));
            if(L>Most) {Most=L;if(Source) *Source=M.At;}
        }
        return Most;
    }

    void SampleMovers(float Dt)
    {
        CrowdClock+=Dt;
        if(CrowdClock<.1) return;
        const double Span=CrowdClock;CrowdClock=0.;
        Movers.Reset();
        if(CrowdLast.Num()!=S.Crowd.Num()) CrowdLast.Init(FVector(BIG_NUMBER),S.Crowd.Num());
        for(int i=0;i<S.Crowd.Num();i++) {
            const auto* Body=S.Crowd[i].Body;
            if(!Body) continue;
            const FVector At=Body->GetComponentLocation();
            if(CrowdLast[i].X<BIG_NUMBER*.5) {
                const FVector Vel=(At-CrowdLast[i])/Span;
                if(Vel.Size2D()>150.&&Vel.Size2D()<2000.) Movers.Add({At,Vel,40.});
            }
            CrowdLast[i]=At;
        }
        for(const FCreature* G:{&S.Player,&S.Rival,&S.Scout}) if(G->Body&&G->Mass>0.f)
            Movers.Add({G->Pos(),G->Body->GetPhysicsLinearVelocity(),double(G->Radius())});
    }

    // ---- Motion helpers ----
    static void Face(FBeast& B,FVector Towards)
    {
        const FVector D=(Towards-B.Feet).GetSafeNormal2D();
        if(!D.IsNearlyZero()) B.YawGoal=D.Rotation().Yaw;
    }
    FVector Escape(const FBeast& B,FVector From,double Reach) const
    {
        const FVector Away=(B.Feet-From).GetSafeNormal2D(1.e-4,FVector::ForwardVector);
        FVector Best=Away;double Score=-1e9;
        const auto* Body=B.Body.Get();
        for(double Angle:{0.,30.,-30.,60.,-60.,95.,-95.,130.,-130.}) {
            const FVector D=Away.RotateAngleAxis(Angle,Up);
            const FVector A=B.Feet+Up*FMath::Max(4.,B.Height*.5);
            const auto H=Ray(A,A+D*Reach,FMath::Max(1.5,B.Height*.2),Body);
            const double Free=H.bBlockingHit?H.Distance:Reach;
            const double Value=Free-FMath::Abs(Angle)*2.5;
            if(Value>Score) {Score=Value;Best=D;}
        }
        return Best;
    }
    static double StrideLength(const FBeast& B)
    {
        switch(B.Kind) {
            case ESpecies::Pigeon: return B.Height*.36;
            case ESpecies::Mouse: return B.Height*(B.Speed>80.?2.6:1.2);
            case ESpecies::Cat: return B.Height*(B.Speed>220.?2.6:1.15);
            default: return B.Height*(B.Speed>300.?2.7:B.Speed>140.?1.7:1.1);
        }
    }
    // Move the feet along the ground toward Yaw at Speed; slide along walls,
    // turn back at drops. Returns false when blocked.
    bool Stride(FBeast& B,float Dt,bool Hug=false)
    {
        const double TurnRate=B.Kind==ESpecies::Pigeon?420.:B.Kind==ESpecies::Mouse?900.:B.Kind==ESpecies::Cat?560.:360.;
        B.Yaw=TurnYaw(B.Yaw,B.YawGoal,TurnRate*Dt);
        B.Speed=FMath::FInterpTo(B.Speed,B.SpeedGoal,double(Dt),B.SpeedGoal>B.Speed?7.:9.);
        if(FMath::Abs(B.Speed)<.5) {B.Velocity=FVector::ZeroVector;return true;}
        const FVector D=Rot(0,B.Yaw,0).Vector();
        const auto* Body=B.Body.Get();
        const FVector Chest=B.Feet+Up*FMath::Max(3.,B.Height*.45);
        const double Ahead=B.Speed*Dt+B.Height*.35;
        const auto Block=Ray(Chest,Chest+D*Ahead,FMath::Max(1.5,B.Height*.18),Body);
        if(Block.bBlockingHit&&!Block.bStartPenetrating) {
            const FVector N=Block.ImpactNormal.GetSafeNormal2D();
            const FVector Along=FVector::VectorPlaneProject(D,N).GetSafeNormal2D();
            if(Along.IsNearlyZero()) {B.Speed*=.3;return false;}
            B.YawGoal=Along.Rotation().Yaw;
            B.Yaw=TurnYaw(B.Yaw,B.YawGoal,TurnRate*Dt*2.);
            if(!Hug) return false;
        }
        FVector Next=B.Feet+Rot(0,B.Yaw,0).Vector()*B.Speed*Dt;
        const auto Step=Ground(Next,Body,FMath::Max(8.,B.Height*.6),FMath::Max(12.,B.Height*.8));
        if(!Step.bBlockingHit||Step.ImpactNormal.Z<.6) {B.Speed*=.2;B.YawGoal=B.Yaw+180.;return false;}
        Next.Z=Step.ImpactPoint.Z;
        B.Velocity=(Next-B.Feet)/FMath::Max(1.e-4f,Dt);
        B.Feet=Next;
        B.Gait+=B.Speed*Dt/FMath::Max(1.,StrideLength(B));
        return true;
    }
    // Step backwards while still facing the same way.
    void Backstep(FBeast& B,double Rate,float Dt)
    {
        const FVector Next=B.Feet-Rot(0,B.Yaw,0).Vector()*Rate*Dt;
        const auto Step=Ground(Next,B.Body.Get(),30.,60.);
        if(Step.bBlockingHit&&!Ray(B.Feet+Up*30.,Next+Up*30.,10.,B.Body.Get()).bBlockingHit) {
            B.Feet=FVector(Next.X,Next.Y,Step.ImpactPoint.Z);
            B.Gait-=Rate*Dt/FMath::Max(1.,StrideLength(B));
        }
        B.Speed=0.;
    }
    // Birds on the ground keep a body's width apart.
    void Spacing(FBeast& B)
    {
        for(const auto& O:Beasts) {
            if(&O==&B||O.Kind!=ESpecies::Pigeon||!O.Body.IsValid()||O.Mode==EMode::Flight||O.Mode==EMode::Drawn) continue;
            const FVector Off=FVector(B.Feet.X-O.Feet.X,B.Feet.Y-O.Feet.Y,0.);
            const double Gap=Off.Size(),Room=(B.Height+O.Height)*.3;
            if(Gap<Room) B.Feet+=(Gap>.1?Off/Gap:Rot(0,B.Yaw+90.,0).Vector())*(Room-Gap)*.5;
        }
    }
    static void SetMode(FBeast& B,EMode M) {if(B.Mode!=M) {B.Mode=M;B.ModeTime=0.;}}
    bool Opening(const FBeast& B) const {return B.Opening&&S.Stage==FStreet::Landing;}

    // ---- Pigeon ----
    void ThinkPigeon(FBeast& B,double Fear,FVector From)
    {
        if(B.Mode==EMode::Flight||B.Mode==EMode::Drawn||B.Mode==EMode::Crouch) return;
        const bool Ball=S.Player.Body&&S.Player.Mass<=24.f;
        const FVector BallAt=S.Player.Body?S.Player.Pos():FVector::ZeroVector;
        const double BallGap=S.Player.Body?FVector::Dist2D(BallAt,B.Feet)-S.Player.Radius():1e9;
        // A struck flockmate (FellBird marks Wear) or a real scare.
        const FPart* Part=S.Parts.Find(B.Body.Get());
        const bool Struck=Part&&Part->Wear>0.f;
        double Limit=B.Mode==EMode::Wary?.38:.55;
        if(Opening(B)) Limit=1.6;   // the first lesson keeps its flock
        if(Struck||Fear>Limit) {Takeoff(B,From.IsZero()?BallAt:From);return;}
        const bool Tempted=B.Curious&&Ball&&StillTime>3.5&&Fear<.5&&BallGap<900.;
        if(Tempted) {
            if(B.Mode!=EMode::Curious&&B.Mode!=EMode::PeckBall) SetMode(B,EMode::Curious);
            return;
        }
        if(B.Mode==EMode::Curious||B.Mode==EMode::PeckBall) SetMode(B,EMode::Look);
        if(Fear>.22&&!Opening(B)) {SetMode(B,EMode::Wary);return;}
        if(B.Mode==EMode::Wary&&Fear<.12&&B.ModeTime>1.2) SetMode(B,EMode::Forage);
        if((B.Mode==EMode::Forage||B.Mode==EMode::Look)&&B.ModeTime>B.Dice.FRandRange(1.2,3.4)) {
            const double Roll=B.Dice.FRand();
            SetMode(B,Roll<.45?EMode::Peck:Roll<.7?EMode::Look:EMode::Forage);
            if(B.Mode==EMode::Forage) {
                const double Leash=B.Leashed?70.:420.;
                FVector Next=B.Feet+FVector(B.Dice.FRandRange(-1.,1.),B.Dice.FRandRange(-1.,1.),0.).GetSafeNormal()*B.Dice.FRandRange(25.,110.);
                if(FVector::Dist2D(Next,B.Home)>Leash) Next=B.Home+(Next-B.Home).GetSafeNormal2D()*Leash*.5;
                B.Goal=Next;
            }
            B.Pecks=B.Dice.RandRange(1,4);
        }
    }

    void Takeoff(FBeast& B,FVector From)
    {
        if(B.Mode==EMode::Flight||B.Mode==EMode::Drawn||B.Mode==EMode::Crouch) return;
        const FVector Away=(B.Feet-From).GetSafeNormal2D(1.e-4,Rot(0,B.Yaw,0).Vector());
        FVector Best=FVector::ZeroVector;
        const auto* Body=B.Body.Get();
        for(int Try=0;Try<14&&Best.IsZero();Try++) {
            const FVector D=Away.RotateAngleAxis(B.Dice.FRandRange(-70.,70.),Up);
            const double Reach=B.Dice.FRandRange(1100.,2400.);
            bool Ok=false;
            const FVector Land=Floor(B.Feet+D*Reach+Up*20.,&Ok);
            if(!Ok||FMath::Abs(Land.Z-B.Feet.Z)>180.) continue;
            const double Cruise=FMath::Clamp(Reach*.16,180.,420.);
            const FVector A=B.Feet+Up*Cruise,C=Land+Up*Cruise;
            if(Ray(B.Feet+Up*40.,A,8.,Body).bBlockingHit||Ray(A,C,14.,Body).bBlockingHit||Ray(C,Land+Up*20.,8.,Body).bBlockingHit) continue;
            Best=Land;B.Altitude=Cruise;
        }
        if(Best.IsZero()) {
            // Nowhere clear to land: climb away over the street and leave.
            Best=B.Feet+Away*3500.+Up*900.;B.Altitude=600.;
        }
        B.From=B.Feet;B.To=Best;B.FlightTime=-B.Dice.FRandRange(.04,.18);   // a short, staggered crouch
        B.FlightSpan=FMath::Max(1.2,FVector::Dist2D(B.From,B.To)/760.+.6);
        SetMode(B,EMode::Crouch);
        B.Home=Best;B.Curious=false;
        if(FPart* Part=S.Parts.Find(B.Body.Get())) Part->Wear=0.f;
        // One bird leaving startles those near it a moment later.
        for(auto& O:Beasts) if(&O!=&B&&O.Kind==ESpecies::Pigeon&&O.Body.IsValid()&&
            FVector::Dist2D(O.Feet,B.Feet)<520.&&!Opening(O)) O.Alarm=FMath::Max(O.Alarm,1.);
        Disturb(B.Feet,.35,500.);
    }

    void StepPigeon(FBeast& B,float Dt,FPoseInput& Pose)
    {
        const double Walk=Kinds[0].Walk*B.Height/34.;
        const FVector BallAt=S.Player.Body?S.Player.Pos():FVector::ZeroVector;
        B.Leashed=Opening(B);
        if(B.Alarm>.5&&B.Mode!=EMode::Flight&&B.Mode!=EMode::Crouch&&B.Mode!=EMode::Drawn&&B.Dice.FRand()<Dt*8.)
            Takeoff(B,B.Feet-Rot(0,B.Yaw,0).Vector()*100.);
        B.Alarm=FMath::Max(0.,B.Alarm-Dt*.8);
        double Alert=0.;
        switch(B.Mode) {
        case EMode::Forage:
            if((B.Goal-B.Feet).Size2D()>8.) {Face(B,B.Goal);B.SpeedGoal=Walk;}
            else {B.SpeedGoal=0.;if(B.ModeTime>.6) SetMode(B,EMode::Peck);}
            break;
        case EMode::Peck:
            B.SpeedGoal=0.;
            B.Peck+=Dt*3.4;
            if(B.Peck>=1.) {B.Peck=0.;if(--B.Pecks<=0) SetMode(B,EMode::Look);}
            break;
        case EMode::Look: B.SpeedGoal=0.;break;
        case EMode::Wary: {
            // Stretch up, face the trouble, edge away.
            FVector From;double Size;Threat(B,From,Size);
            const bool Close=!From.IsZero()&&FVector::Dist2D(From,B.Feet)<300.;
            B.SpeedGoal=Close?Walk*1.25:0.;
            if(Close) B.YawGoal=(B.Feet-From).Rotation().Yaw;
            Alert=1.;
            break;
        }
        case EMode::Curious: {
            // Stop-and-go toward the meat, looking at it.
            // Stop at beak's reach: the breast stays clear of the meat.
            const double Gap=FVector::Dist2D(BallAt,B.Feet)-S.Player.Radius()-B.Height*.5;
            Face(B,BallAt);
            const bool Pause=FMath::Frac(B.ModeTime*.55)>.72;
            B.SpeedGoal=Gap>3.&&!Pause?Walk*.8:0.;
            if(Gap<=3.) {SetMode(B,EMode::PeckBall);B.Pecks=0;B.Peck=0.;}
            break;
        }
        case EMode::PeckBall:
            B.SpeedGoal=0.;Face(B,BallAt);
            B.Peck+=Dt*(B.Pecks==0?2.2:3.2);
            if(B.Peck>=1.) {
                B.Peck=0.;++B.Pecks;
                if(Route) UE_LOG(LogTemp,Display,TEXT("Fauna peck %d at %.2f s"),B.Pecks,S.Time);
                S.Sound(TEXT("slap1"),B.Feet+Up*B.Height*.3,.12f);
                if(S.Player.Hide) {
                    const FVector Local=S.Player.Hide->GetComponentTransform().InverseTransformVectorNoScale((B.Feet-BallAt).GetSafeNormal());
                    S.Player.Tissue.Strike(FVector(0,0,.5)+Local*.8,Local,2.4);
                }
                if(B.Pecks>=3) {BeginDraw(B);return;}
            }
            break;
        case EMode::Crouch:
            B.SpeedGoal=0.;
            B.FlightTime+=Dt;
            if(B.FlightTime>=0.) {
                SetMode(B,EMode::Flight);
                B.Flap=0.;B.FlapRate=9.5;
                S.Sound(TEXT("fold1"),B.Feet,.25f);
            }
            break;
        case EMode::Flight: {
            B.FlightTime+=Dt;
            const double T=FMath::Clamp(B.FlightTime/B.FlightSpan,0.,1.);
            const double Travel=FMath::InterpEaseInOut(0.,1.,T,1.6);
            FVector Flat=FMath::Lerp(B.From,B.To,Travel);
            // Steep climb, long glide, flare.
            const double Climb=FMath::Sin(PI*FMath::Min(1.,T*1.35))*FMath::SmoothStep(0.,.18,T);
            const double Settle=1.-FMath::SmoothStep(.78,1.,T);
            Flat.Z=FMath::Lerp(B.From.Z,B.To.Z,Travel)+B.Altitude*FMath::Min(FMath::Max(Climb,FMath::SmoothStep(0.,.3,T)),Settle);
            const FVector Vel=(Flat-B.Feet)/FMath::Max(1.e-4f,Dt);
            B.Velocity=Vel;
            if(Vel.Size2D()>20.) B.YawGoal=Vel.Rotation().Yaw;
            B.Yaw=TurnYaw(B.Yaw,B.YawGoal,540.*Dt);
            B.Feet=Flat;
            // Wing beats: hard at takeoff and before landing, glides between.
            const double Cadence=T<.22?9.5:T>.82?8.:FMath::Frac(B.FlightTime*.6)<.45?7.:0.;
            B.FlapRate=FMath::FInterpTo(B.FlapRate,Cadence,double(Dt),10.);
            B.Flap+=Dt*B.FlapRate;
            B.BodyPitch=FMath::FInterpTo(B.BodyPitch,T>.86?-.65:T<.12?-.35:.0,double(Dt),6.);
            if(T>=1.) {
                if(B.To.Z>B.From.Z+700.) {S.Remove(B.Body.Get());B.Body=nullptr;return;}
                SetMode(B,EMode::Look);
                B.Feet=B.To;B.Velocity=FVector::ZeroVector;B.Speed=B.SpeedGoal=0.;B.BodyPitch=0.;
                B.Goal=B.Home=B.Feet;B.Opening=false;B.Leashed=false;
            }
            break;
        }
        case EMode::Drawn: {
            // The ball draws the bird in, wings flung open.
            // It is not shrunk: it sinks whole into the flesh, which swells and closes over it.
            const double T=FMath::Clamp(B.ModeTime/2.4,0.,1.);
            const FVector Core=S.Player.Body?S.Player.Pos():B.DrawFrom;
            const FVector Toward=(Core-B.DrawFrom).GetSafeNormal2D();
            const double Skin=S.Player.Body?S.Player.Radius():20.;
            // First the lip: body pressed to the surface; then in, tail last.
            const FVector Lip=Core-Toward*(Skin*.9)-Up*Skin*.35;
            B.Feet=T<.3?FMath::Lerp(B.DrawFrom,Lip,FMath::InterpEaseIn(0.,1.,T/.3,2.)):FMath::Lerp(Lip,Core-Up*B.Height*.3,FMath::SmoothStep(.3,1.,T));
            B.Yaw=Toward.Rotation().Yaw;
            B.Shrink=1.-.35*FMath::SmoothStep(.75,1.,T);
            if(T>.3&&!B.Fluffed) {B.Fluffed=true;SpawnTufts(0,Core-Toward*Skin,14,80.);}
            // Lips rise either side of the bird, then a lump rolls in over the top.
            if(S.Player.Hide) {
                const FTransform Skinward=S.Player.Hide->GetComponentTransform();
                const FVector Out=Skinward.InverseTransformVectorNoScale(-Toward);
                const FVector Across=Skinward.InverseTransformVectorNoScale(Toward^Up);
                const FVector Top=Skinward.InverseTransformVectorNoScale(Up);
                auto Pull=[&](FVector Dir,double Speed){Dir=Dir.GetSafeNormal();S.Player.Tissue.Strike(FVector(0,0,.5)+Dir*.8,Dir,-Speed);};
                const double Was=(B.ModeTime-Dt)/2.4;
                auto At=[&](double Mark){return Was<Mark&&T>=Mark;};
                if(At(.3)||At(.42)) {Pull(Out+Across*.55+Top*.2,.8);Pull(Out-Across*.55+Top*.2,.8);}
                if(At(.5)) Pull(Out+Top*.5,.9);
                if(At(.62)) Pull(Out*.4+Top,.8);
                if(At(.74)) Pull(-Out*.2+Top,.7);
                if(At(.86)) Pull(-Out+Top*.6,.6);
                if(At(.97)) Pull(-Out+Top*.1,.5);
            }
            B.Flap+=Dt*11.;
            B.BodyPitch=.18*FMath::Sin(B.ModeTime*23.)*(1.-T)-.1;
            if(T>=1.) {Swallow(B);return;}
            break;
        }
        default: SetMode(B,EMode::Forage);break;
        }
        if(B.Mode!=EMode::Flight&&B.Mode!=EMode::Drawn) {
            Stride(B,Dt);
            Spacing(B);
            B.BodyPitch=FMath::FInterpTo(B.BodyPitch,0.,double(Dt),8.);
        }
        // Head: saccades while looking, fixed on the meat when curious.
        B.LookHold-=Dt;
        if(B.Mode==EMode::Curious||B.Mode==EMode::PeckBall) {
            const double Rel=FMath::FindDeltaAngleDegrees(B.Yaw,(BallAt-B.Feet).Rotation().Yaw);
            B.HeadYawGoal=FMath::DegreesToRadians(FMath::Clamp(Rel,-60.,60.));
            // Pigeons look with one eye: the head cocks side to side.
            if(B.LookHold<=0.) {B.HeadRoll=B.Dice.FRandRange(-.4,.4);B.HeadYawGoal+=B.Dice.FRandRange(-.5,.5);B.LookHold=B.Dice.FRandRange(.3,.8);}
        } else if(B.LookHold<=0.) {
            const bool Lively=B.Mode==EMode::Look||B.Mode==EMode::Wary;
            B.HeadYawGoal=Lively?B.Dice.FRandRange(-1.,1.):B.Dice.FRandRange(-.3,.3);
            B.HeadRoll=Lively?B.Dice.FRandRange(-.3,.3):0.;
            B.LookHold=B.Dice.FRandRange(Lively?.25:.6,Lively?.9:1.6);
        }
        // Saccade: the head snaps, then holds.
        B.HeadYaw=FMath::FInterpConstantTo(B.HeadYaw,B.HeadYawGoal,double(Dt),9.);
        Pose.Pattern=0;
        Pose.Gait=B.Gait;
        Pose.Stride=FMath::Clamp(B.Speed/(Walk*.8),0.,1.);
        // Head-bob: held still in space while the body walks under it, then thrust.
        const double Step=FMath::Frac(B.Gait*2.);
        const double Hold=.62;
        const double Bob=Step<Hold?(.5-Step/Hold):(-.5+FMath::SmoothStep(0.,1.,(Step-Hold)/(1.-Hold)));
        Pose.HeadShift=FVector3f(float(Bob*.11*Pose.Stride),0,float(-.015*Pose.Stride*FMath::Abs(Bob)));
        // Peck: head down hard, body tips forward.
        double Dip=0.;
        if(B.Mode==EMode::Peck||B.Mode==EMode::PeckBall) {
            const double P=B.Peck;
            Dip=P<.35?FMath::SmoothStep(0.,1.,P/.35):P<.5?1.:1.-FMath::SmoothStep(0.,1.,(P-.5)/.5);
        }
        Pose.HeadPitch=-1.05*Dip+Alert*.2;
        Pose.HeadShift+=FVector3f(float(.05*Dip),0,float(-.06*Dip+Alert*.05));
        Pose.HeadYaw=B.HeadYaw;Pose.HeadRoll=B.HeadRoll;
        B.Lift=Dip;
        Pose.TailPitch=-.15*Dip+.08*FMath::Sin(B.Clock*1.7);
        Pose.Breath=FMath::Sin(B.Clock*5.5);
        if(B.Mode==EMode::Crouch) {Pose.Squash=.5;Pose.HeadPitch=.2;Pose.TailPitch=-.3;}
        if(B.Mode==EMode::Flight||B.Mode==EMode::Drawn) {
            const double T=B.Mode==EMode::Flight?FMath::Clamp(B.FlightTime/B.FlightSpan,0.,1.):.5;
            Pose.LegTuck=B.Mode==EMode::Drawn?0.:FMath::SmoothStep(.05,.2,T)*(1.-FMath::SmoothStep(.8,.93,T));
            Pose.TailSpread=B.Mode==EMode::Drawn?1.:FMath::Max(1.-FMath::SmoothStep(.0,.15,T),FMath::SmoothStep(.78,.95,T));
            Pose.WingLift=B.Mode==EMode::Drawn?.5+.5*FMath::Sin(B.Flap*2.*PI):1.;Pose.Stride=0.;
            Pose.HeadPitch=.25;Pose.HeadShift=FVector3f(.04f,0,-.05f);
        }
    }

    void BeginDraw(FBeast& B)
    {
        if(B.Mode==EMode::Drawn||Held>0.) return;
        if(Opening(B)&&Beasts.ContainsByPredicate([](const FBeast& Other){
            return Other.Body.IsValid()&&Other.Opening&&Other.Mode==EMode::Drawn;
        })) return;
        SetMode(B,EMode::Drawn);
        B.DrawFrom=B.Feet;
        DrawnAt=B.Feet;DrawnClock=S.Time;
        Disturb(B.Feet,1.4,900.);
        S.Sound(TEXT("slap2"),B.Feet,.8f);
        S.Sound(TEXT("rip1"),B.Feet,.4f);
        SpawnTufts(0,B.Feet+Up*B.Height*.45,6,140.);
        if(FPart* Part=S.Parts.Find(B.Body.Get())) Part->Wear=0.f;
        // The trailer beat: at the pull the whole flock bursts off the road.
        if(B.Opening) for(auto& O:Beasts) if(&O!=&B&&O.Kind==ESpecies::Pigeon&&O.Body.IsValid()&&FVector::Dist2D(O.Feet,B.Feet)<2000.) Takeoff(O,B.Feet);
        // It goes into the flesh: nothing of it may push the skin.
        if(B.Body.IsValid()) B.Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        UE_LOG(LogTemp,Display,TEXT("Fauna pigeon drawn into the ball at %.2f s"),S.Time);
    }

    // The flesh takes an animal whole: mass to the player, a little blood
    // on the street, feathers or fur left where it was.
    void Swallow(FBeast& B)
    {
        auto* Body=B.Body.Get();
        if(!Body) return;
        const FVector At=B.Feet;
        FCreature& G=S.Player;
        const bool First=Opening(B);
        if(G.Body) {
            // The opening meal is held in the folded ball until it first stirs.
            if(First) Held+=B.Food;
            else {G.Mass+=float(B.Food);G.Body->SetMassOverrideInKg(NAME_None,G.PhysicalMass(),true);}
            G.Gulp=1.f;
            if(G.Hide) {
                const FVector Local=G.Hide->GetComponentTransform().InverseTransformVectorNoScale((At-G.Pos()).GetSafeNormal());
                G.Tissue.Strike(FVector(0,0,.91)+Local*.81,Local,8.9);
            }
        }
        S.Splatter(At+Up*4.,(At-(G.Body?G.Pos():At)).GetSafeNormal2D()*60.,B.Kind==ESpecies::Pigeon?22.:14.);
        SpawnTufts(B.Kind==ESpecies::Pigeon?0:B.Kind==ESpecies::Dog?2:1,At+Up*B.Height*.3,B.Kind==ESpecies::Pigeon?22:12,120.);
        S.Sound(TEXT("gulp1"),At);
        Disturb(At,1.1,1200.);
        S.Dirty=true;
        if(B.Wings) {B.Wings->DestroyComponent();B.Wings=nullptr;}
        S.Remove(Body);
        B.Body=nullptr;
        UE_LOG(LogTemp,Display,TEXT("Fauna %s absorbed whole, player %.2f kg"),Kinds[int(B.Kind)].Scan,G.Mass);
        if(First) {
            // The first meal of the opening: the same hand-off as eating the cut.
            // The ball stays folded, fed and pulsing, until it first stirs; only then
            // do the legs push out and the hunt begin.
            if(S.Observer) {S.Observer->DestroyComponent();S.Observer=nullptr;}
            HatchFrom=G.Pos();HatchClock=S.Time;
        }
    }

    // ---- Mouse ----
    void ThinkMouse(FBeast& B,double Fear,FVector From)
    {
        if(B.Mode==EMode::Hidden) return;
        if(Fear>.4&&B.Mode!=EMode::Dart) {
            // The nearest drain that is not toward the danger.
            FVector Refuge=FVector::ZeroVector;double Near=900.;
            for(const FVector& D:Drains) {
                const double Dist=FVector::Dist2D(D,B.Feet);
                if(Dist<Near&&((D-B.Feet)|(B.Feet-From))>-Dist*.3) {Near=Dist;Refuge=D;}
            }
            B.Goal=Refuge.IsZero()?B.Feet+Escape(B,From,600.)*600.:Refuge;
            B.Ledge=Refuge;
            SetMode(B,EMode::Dart);
            S.Sound(TEXT("scrap2"),B.Feet,.08f);
            return;
        }
        if(Fear>.12&&B.Mode==EMode::Scurry) {SetMode(B,EMode::Freeze);return;}
        if(B.Mode==EMode::Freeze&&B.ModeTime>B.Dice.FRandRange(.8,2.2)&&Fear<.2) SetMode(B,EMode::Scurry);
    }

    void StepMouse(FBeast& B,float Dt,FPoseInput& Pose)
    {
        const FKind& K=Kinds[1];
        switch(B.Mode) {
        case EMode::Scurry: {
            // Along the wall or kerb: bursts, then a sniff.
            if(B.Wall.IsZero()) {
                double Best=1e9;
                for(int a=0;a<8;a++) {
                    const FVector D=Rot(0,a*45.,0).Vector();
                    const auto H=Ray(B.Feet+Up*3.,B.Feet+Up*3.+D*300.,0.,B.Body.Get());
                    if(H.bBlockingHit&&H.ImpactNormal.Z<.4&&H.Distance<Best) {Best=H.Distance;B.Wall=H.ImpactNormal.GetSafeNormal2D();}
                }
                if(B.Wall.IsZero()) B.Wall=-Rot(0,B.Yaw+90.,0).Vector();
            }
            const FVector Along=(Up^B.Wall)*(B.WallLeft?-1.:1.);
            // Keep a few centimetres off the face.
            const auto Side=Ray(B.Feet+Up*3.,B.Feet+Up*3.-B.Wall*40.,0.,B.Body.Get());
            double Pull=.6;
            if(Side.bBlockingHit&&Side.ImpactNormal.Z<.4) {B.Wall=Side.ImpactNormal.GetSafeNormal2D();Pull=FMath::Clamp((Side.Distance-4.)/10.,-1.,1.);}
            const FVector Heading=(Along-B.Wall*Pull*.5).GetSafeNormal2D();
            B.YawGoal=Heading.Rotation().Yaw;
            const double Burst=FMath::Frac(B.ModeTime*.4+B.Clock*.013);
            B.SpeedGoal=Burst<.55?K.Run*.55:Burst<.7?0.:K.Walk;
            if((!Stride(B,Dt,true)&&B.Speed<5.)||FVector::Dist2D(B.Feet,B.Home)>900.) {B.WallLeft=!B.WallLeft;B.Home=B.Feet;}
            break;
        }
        case EMode::Freeze: B.SpeedGoal=0.;Stride(B,Dt);break;
        case EMode::Dart: {
            Face(B,B.Goal);
            B.SpeedGoal=K.Run;
            const bool Moved=Stride(B,Dt);
            const double Left=FVector::Dist2D(B.Goal,B.Feet);
            if(Left<10.&&!B.Ledge.IsZero()) {
                SetMode(B,EMode::Hidden);
                B.Pelt->SetVisibility(false);
                if(auto* Body=B.Body.Get()) Body->SetWorldLocation(B.Feet-Up*60.,false,nullptr,ETeleportType::TeleportPhysics);
            } else if(Left<12.||(!Moved&&B.ModeTime>1.5)||B.ModeTime>6.) {SetMode(B,EMode::Freeze);B.Wall=FVector::ZeroVector;}
            break;
        }
        case EMode::Hidden: {
            B.SpeedGoal=B.Speed=0.;
            FVector From;double Size;
            if(B.ModeTime>8.&&Threat(B,From,Size)<.05) {
                // Out of another drain or back at the same one.
                FVector Exit=B.Ledge;
                for(const FVector& D:Drains) if(FVector::Dist2D(D,B.Ledge)>300.&&FVector::Dist2D(D,B.Ledge)<1800.) {Exit=D;break;}
                B.Feet=Floor(Exit+Up*30.);B.Home=B.Feet;B.Wall=FVector::ZeroVector;
                B.Pelt->SetVisibility(true);
                SetMode(B,EMode::Freeze);
            }
            break;
        }
        default: SetMode(B,EMode::Scurry);break;
        }
        // Low scurry, nose twitch, tail trailing.
        Pose.Pattern=B.Speed>90.?2:1;
        Pose.Gait=B.Gait;
        Pose.Stride=FMath::Clamp(B.Speed/90.,0.,1.);
        const bool Still=B.Mode==EMode::Freeze;
        Pose.HeadPitch=(Still?.18:0.)+FMath::Sin(B.Clock*31.)*(Still?.015:.04);
        Pose.HeadYaw=Still?.35*FMath::Sin(B.Clock*.9):.1*FMath::Sin(B.Clock*4.);
        Pose.TailYaw=.35*FMath::Sin(B.Gait*PI*2.+1.)*Pose.Stride+.15*FMath::Sin(B.Clock*.7);
        Pose.TailPitch=-.05;
        Pose.Squash=Still?.35:.1;
        Pose.Breath=FMath::Sin(B.Clock*14.);
    }

    // ---- Cat ----
    void ThinkCat(FBeast& B,double Fear,FVector From,double Size)
    {
        const bool Small=Size>0.&&Size<30.;
        const double Gap=From.IsZero()?1e9:FVector::Dist2D(From,B.Feet);
        switch(B.Mode) {
        case EMode::Rest: case EMode::Watch: case EMode::Walk:
            if(Fear>.15&&B.Mode!=EMode::Watch) SetMode(B,EMode::Watch);
            if(B.Perch>0.&&Gap>200.+S.Player.Radius()) break;   // safe on the sill: keep watching
            if(Fear>.5||(Size>=30.&&Fear>.3)) {SetMode(B,Small?EMode::Arch:EMode::Bolt);B.Goal=B.Feet+Escape(B,From,900.)*900.;}
            else if(Small&&Gap<260.+S.Player.Radius()) {SetMode(B,EMode::Arch);B.Goal=B.Feet+Escape(B,From,900.)*900.;}
            else if(B.Mode==EMode::Watch&&Fear<.05&&B.ModeTime>6.) SetMode(B,B.Perch>0.?EMode::Rest:EMode::Walk);
            break;
        case EMode::Arch:
            if(B.ModeTime>1.4||Fear>.85) {SetMode(B,EMode::Bolt);B.Goal=B.Feet+Escape(B,From,900.)*900.;}
            break;
        case EMode::Bolt:
            if(B.ModeTime>2.5&&Fear<.1) SetMode(B,EMode::Walk);
            break;
        default: break;
        }
    }

    void StepCat(FBeast& B,float Dt,FPoseInput& Pose,FVector From)
    {
        const FKind& K=Kinds[2];
        switch(B.Mode) {
        case EMode::Rest: B.SpeedGoal=0.;B.Squash=FMath::FInterpTo(B.Squash,.9,double(Dt),2.);break;
        case EMode::Watch:
            B.SpeedGoal=0.;B.Squash=FMath::FInterpTo(B.Squash,B.Perch>0.?.75:.2,double(Dt),4.);
            break;
        case EMode::Walk:
            B.Squash=FMath::FInterpTo(B.Squash,0.,double(Dt),4.);
            if(FVector::Dist2D(B.Goal,B.Feet)<30.||B.ModeTime>9.) {
                B.Goal=B.Home+FVector(B.Dice.FRandRange(-300.,300.),B.Dice.FRandRange(-120.,120.),0.);
                B.ModeTime=0.;
                if(B.Dice.FRand()<.3) {SetMode(B,EMode::Rest);break;}
            }
            Face(B,B.Goal);B.SpeedGoal=K.Walk;
            Stride(B,Dt);
            break;
        case EMode::Arch: {
            // Side-on, back up, tail up.
            B.SpeedGoal=0.;
            const FVector To=(From-B.Feet).GetSafeNormal2D();
            if(!To.IsNearlyZero()) B.YawGoal=To.Rotation().Yaw+70.;
            B.Arch=FMath::FInterpTo(B.Arch,1.,double(Dt),9.);B.Squash=FMath::FInterpTo(B.Squash,-.1,double(Dt),9.);
            if(B.ModeTime<Dt*1.5) S.Sound(TEXT("spit1"),B.Feet,.35f);
            Stride(B,Dt);
            break;
        }
        case EMode::Bolt: {
            B.Arch=FMath::FInterpTo(B.Arch,0.,double(Dt),8.);B.Squash=FMath::FInterpTo(B.Squash,.15,double(Dt),8.);
            if(B.Perch>0.) {
                // Off the sill and away along the pavement.
                B.Perch=0.;
                B.Feet=Floor(B.Feet+Rot(0,B.Yaw,0).Vector()*40.);
                B.Home=B.Feet;
            }
            Face(B,B.Goal);B.SpeedGoal=K.Run;
            // A ledge within reach: climb it instead.
            if(!B.Ledge.IsZero()&&FVector::Dist2D(B.Ledge,B.Feet)<120.&&B.Ledge.Z>B.Feet.Z+50.) {SetMode(B,EMode::Climb);B.From=B.Feet;break;}
            if(!Stride(B,Dt)&&B.ModeTime>.4) B.Goal=B.Feet+Escape(B,From,900.)*900.;
            if(FVector::Dist2D(B.Goal,B.Feet)<60.) B.Goal=B.Feet+Rot(0,B.Yaw+B.Dice.FRandRange(-40.,40.),0).Vector()*700.;
            break;
        }
        case EMode::Climb: {
            // Up the face in one bound to the ledge.
            B.SpeedGoal=B.Speed=0.;
            const double T=FMath::Clamp(B.ModeTime/.7,0.,1.);
            const FVector Flat=FMath::Lerp(B.From,B.Ledge,FMath::SmoothStep(0.,1.,T));
            B.Feet=FVector(Flat.X,Flat.Y,FMath::Lerp(B.From.Z,B.Ledge.Z,FMath::Sin(T*PI*.5)));
            B.BodyPitch=-1.1*FMath::Sin(PI*T);
            B.Gait+=Dt*2.6;
            if(T>=1.) {B.Feet=B.Ledge;B.Perch=1.;B.BodyPitch=0.;SetMode(B,EMode::Watch);}
            break;
        }
        default: SetMode(B,EMode::Rest);break;
        }
        if(B.Mode!=EMode::Arch) B.Arch=FMath::FInterpTo(B.Arch,0.,double(Dt),5.);
        Pose.Pattern=B.Speed>200.?2:0;
        Pose.Gait=B.Gait;
        Pose.Stride=B.Mode==EMode::Climb?1.:FMath::Clamp(B.Speed/(B.Speed>200.?K.Run*.6:K.Walk),0.,1.);
        Pose.Arch=B.Arch;
        Pose.Squash=FMath::Max(0.,B.Squash);
        // Watching: the head follows the monster, the tail tip flicks.
        const FVector Target=From.IsZero()?B.Feet+Rot(0,B.Yaw,0).Vector()*100.:From;
        const double Rel=FMath::FindDeltaAngleDegrees(B.Yaw,(Target-B.Feet).Rotation().Yaw);
        const bool Tracking=B.Mode!=EMode::Rest||FVector::Dist2D(Target,B.Feet)<1500.;
        B.HeadYawGoal=Tracking?FMath::DegreesToRadians(FMath::Clamp(Rel,-75.,75.)):.25*FMath::Sin(B.Clock*.3);
        B.HeadYaw=FMath::FInterpTo(B.HeadYaw,B.HeadYawGoal,double(Dt),B.Mode==EMode::Watch?5.:3.);
        Pose.HeadYaw=B.HeadYaw;
        Pose.HeadPitch=B.Mode==EMode::Arch?-.2:B.Mode==EMode::Bolt?-.15:(B.Perch>0.?-.25:0.);
        const double Flick=(B.Mode==EMode::Watch?.6:.25)*FMath::Sin(B.Clock*(B.Mode==EMode::Watch?5.:1.4));
        Pose.TailYaw=Flick+(B.Speed>200.?.1*FMath::Sin(B.Gait*PI*2.):0.);
        Pose.TailPitch=B.Mode==EMode::Arch?-.9:B.Mode==EMode::Bolt?.35:B.Mode==EMode::Rest?.6:-.15;
        Pose.Breath=FMath::Sin(B.Clock*(B.Mode==EMode::Arch?9.:3.));
    }

    // ---- Dog ----
    void ThinkDog(FBeast& B,double Fear,FVector From,double Size)
    {
        const double Gap=From.IsZero()?1e9:FVector::Dist2D(From,B.Feet);
        if(Size<=0.) {
            // Only noise: bark at it.
            if(Fear>.8&&B.Mode!=EMode::Flee&&B.Mode!=EMode::Bark) {SetMode(B,EMode::Bark);B.Goal=From;}
            else if((B.Mode==EMode::Bark||B.Mode==EMode::Hold)&&B.ModeTime>4.&&Fear<.2) SetMode(B,EMode::Sniff);
            return;
        }
        const double Reach=S.Player.Radius();
        if(Size>90.&&Gap<1400.+Reach*3.) {if(B.Mode!=EMode::Flee) {SetMode(B,EMode::Flee);S.Sound(TEXT("scrap1"),B.Feet,.2f);}B.Goal=From;return;}
        if(Size>30.&&Gap<600.+Reach) {SetMode(B,EMode::Flee);B.Goal=From;return;}
        if(Gap<1100.+Reach) {
            if(Size<=30.&&Gap<260.+Reach&&B.Mode==EMode::Hold&&B.ModeTime>1.5&&B.Dice.FRand()<.08) SetMode(B,EMode::Lunge);
            else if(B.Mode!=EMode::Lunge) SetMode(B,Size<=30.?EMode::Hold:EMode::Bark);
            B.Goal=From;
        } else if(B.Mode==EMode::Flee&&Gap>2400.) SetMode(B,EMode::Sniff);
        else if((B.Mode==EMode::Hold||B.Mode==EMode::Bark)&&Gap>1500.) SetMode(B,EMode::Sniff);
    }

    void StepDog(FBeast& B,float Dt,FPoseInput& Pose)
    {
        const FKind& K=Kinds[3];
        double Thrust=0.;
        switch(B.Mode) {
        case EMode::Sniff:
            if(FVector::Dist2D(B.Goal,B.Feet)<40.||B.ModeTime>7.) {
                B.Goal=B.Home+FVector(B.Dice.FRandRange(-380.,380.),B.Dice.FRandRange(-150.,150.),0.);B.ModeTime=0.;
            }
            Face(B,B.Goal);B.SpeedGoal=FMath::Frac(B.ModeTime*.3)<.7?K.Walk:0.;
            Stride(B,Dt);
            break;
        case EMode::Hold: case EMode::Bark: {
            // Square to the monster, keep a distance, bark in bouts.
            Face(B,B.Goal);
            const double Gap=FVector::Dist2D(B.Goal,B.Feet)-S.Player.Radius();
            const double Keep=B.Mode==EMode::Hold?260.:650.;
            // It gives ground grudgingly: a slow backstep, never a retreat.
            if(Gap<Keep-120.) Backstep(B,K.Walk*.35,Dt);
            else {B.SpeedGoal=Gap>Keep+200.&&B.Mode==EMode::Hold?K.Walk*.8:0.;Stride(B,Dt);}
            B.Bark-=Dt;
            if(B.Bark<=0.) {
                if(B.Barks<=0) {B.Barks=B.Dice.RandRange(2,5);B.Bark=B.Dice.FRandRange(.6,1.6);}
                else {--B.Barks;B.Bark=B.Dice.FRandRange(.32,.45);Thrust=1.;
                    Disturb(B.Feet+Up*B.Height*.7,.9,1600.);
                    S.Sound(TEXT("slam1"),B.Feet+Up*B.Height*.7,.18f);}
            }
            break;
        }
        case EMode::Lunge: {
            Face(B,B.Goal);
            const double T=B.ModeTime;
            if(T<.35) {B.SpeedGoal=K.Run*.55;Stride(B,Dt);}
            else if(T<.8) Backstep(B,K.Walk,Dt);
            if(T<Dt*1.5) {Disturb(B.Feet,1.,1400.);S.Sound(TEXT("slam1"),B.Feet+Up*40.,.25f);Thrust=1.;}
            if(T>1.) SetMode(B,EMode::Hold);
            break;
        }
        case EMode::Flee:
            if(B.ModeTime<Dt*1.5||B.Dice.FRand()<Dt*3.) B.YawGoal=Escape(B,B.Goal,1200.).Rotation().Yaw;
            B.SpeedGoal=K.Run;
            Stride(B,Dt);
            break;
        default: SetMode(B,EMode::Sniff);break;
        }
        B.Bob=Thrust>0.?1.:FMath::FInterpTo(B.Bob,0.,double(Dt),6.);
        const bool Barking=B.Mode==EMode::Bark||B.Mode==EMode::Hold||B.Mode==EMode::Lunge;
        Pose.Pattern=B.Speed>360.?2:B.Speed>150.?1:0;
        Pose.Gait=B.Gait;
        Pose.Stride=FMath::Clamp(FMath::Abs(B.Speed)/(B.Speed>360.?K.Run*.55:B.Speed>150.?260.:K.Walk),0.,1.);
        if(B.Speed<1.&&B.Velocity.IsNearlyZero()&&Barking) Pose.Stride=FMath::Min(Pose.Stride,.3);
        const double Nose=B.Mode==EMode::Sniff?(.45+.1*FMath::Sin(B.Clock*6.)):0.;
        Pose.HeadPitch=-Nose+(Barking?.18:0.)+B.Bob*.35-(B.Mode==EMode::Flee?.25:0.);
        Pose.HeadShift=FVector3f(float(.05*B.Bob),0,float(.02*B.Bob));
        Pose.HeadYaw=B.Mode==EMode::Sniff?.3*FMath::Sin(B.Clock*.8):0.;
        // Tail: wagging while sniffing, up and stiff at a threat, tucked in flight.
        Pose.TailYaw=B.Mode==EMode::Sniff?.45*FMath::Sin(B.Clock*9.):Barking?.12*FMath::Sin(B.Clock*14.):0.;
        Pose.TailPitch=B.Mode==EMode::Flee?.9:Barking?-.55:-.1;
        Pose.Squash=B.Mode==EMode::Flee?.15:Barking?.12+.15*B.Bob:0.;
        Pose.Breath=FMath::Sin(B.Clock*(B.Mode==EMode::Flee?11.:4.));
    }

    // ---- Tufts ----
    void SpawnTufts(int Kind,FVector At,int Count,double Burst)
    {
        if(!Fluff[Kind]) {
            Fluff[Kind]=S.Component<Batch>();
            Fluff[Kind]->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Fluff[Kind]->SetStaticMesh(S.Asset<UStaticMesh>(TEXT("/Game/Street/StreetCube")));
            Fluff[Kind]->SetMaterial(0,S.Surface(Kind==0?TEXT("bird"):Kind==1?TEXT("cat"):TEXT("dog")));
            Fluff[Kind]->SetCastShadow(false);
            Tufts[Kind].Reserve(96);
        }
        FRandomStream R(int32(At.X*13.+At.Y*7.)+Tufts[Kind].Num());
        for(int i=0;i<Count;i++) {
            FTuft T;
            T.At=At+R.VRand()*R.FRandRange(1.,6.);
            T.Velocity=R.VRand()*R.FRandRange(.2,1.)*Burst+Up*R.FRandRange(40.,160.);
            T.Turn=FQuat(R.VRand(),R.FRandRange(0.,PI));
            T.Size=R.FRandRange(.7,1.4)*(Kind==0?1.f:.7f);
            T.Spin=R.FRandRange(-9.,9.);
            T.Age=0.f;T.Down=false;
            if(Tufts[Kind].Num()>=90) {Tufts[Kind].RemoveAt(0,EAllowShrinking::No);Fluff[Kind]->RemoveInstance(0);}
            Tufts[Kind].Add(T);
            Fluff[Kind]->AddInstance(FTransform(T.Turn,T.At,FVector(.035,.014,.0025)*T.Size),true);
        }
    }

    void StepTufts(float Dt)
    {
        for(int k=0;k<3;k++) {
            if(!Fluff[k]) continue;
            bool Any=false;
            TuftScratch.Reset();
            for(auto& T:Tufts[k]) {
                if(!T.Down) {
                    Any=true;
                    T.Age+=Dt;
                    // Feathers fall slowly and swing; fur drops faster.
                    const double Drag=k==0?4.2:2.4;
                    T.Velocity.Z-=980.*Dt;
                    T.Velocity-=T.Velocity*FMath::Min(1.,Drag*Dt);
                    const double Terminal=k==0?-38.:-90.;
                    if(T.Velocity.Z<Terminal) T.Velocity.Z=Terminal;
                    T.At+=(T.Velocity+FVector(FMath::Sin(T.Age*5.+T.Spin)*30.,FMath::Cos(T.Age*4.+T.Spin)*24.,0.)*(k==0?1.:.3))*Dt;
                    T.Turn=FQuat(FVector(FMath::Sin(T.Spin),FMath::Cos(T.Spin),.3).GetSafeNormal(),T.Spin*Dt*.3)*T.Turn;
                    if(T.Velocity.Z<0.) {
                        const auto H=Ground(T.At,nullptr,2.,3.);
                        if(H.bBlockingHit) {T.At=H.ImpactPoint+Up*.3;T.Down=true;T.Turn=FQuat(H.ImpactNormal,T.Spin);}
                    }
                    if(T.Age>12.) T.Down=true;
                }
                TuftScratch.Emplace(T.Turn,T.At,FVector(.035,.014,.0025)*T.Size);
            }
            if(Any) Fluff[k]->BatchUpdateInstancesTransforms(0,TuftScratch,true,true,true);
        }
    }

    // ---- Per animal step ----
    // A live animal can sidestep or brace. The pelvis sweep ignores the
    // player so we can take edible animals whole. Resolve those too large
    // to swallow here, before moving their kinematic hull into the hide.
    void GiveGround(FBeast& B,const FPart& Part,FVector Previous,float Dt)
    {
        const auto& G=S.Player;
        const double R=G.Radius();
        const FVector Centre=G.Pos();
        const FVector Axis=Rot(0,B.Yaw,0).Vector();
        const FVector Side=Up^Axis;
        const FVector Offset=B.Feet-Centre;
        const double Rise=FMath::Max3(.0,Offset.Z,-Offset.Z-B.Height);
        if(Rise>=R) return;
        const FVector Away=Offset.GetSafeNormal2D(1.e-6,-Axis);
        const double Coat=FMath::Sqrt(R*R-Rise*Rise);
        const double Stand=Coat+.5*(FMath::Abs(Away|Axis)*Part.Size.X+FMath::Abs(Away|Side)*Part.Size.Y);
        if(Offset.SizeSquared2D()>=Stand*Stand) return;

        const auto* Hull=B.Body.Get();
        const double Pad=.5*Part.Size.Y;
        const FVector Chest=Previous+Up*(.5*B.Height);
        // Try the contact normal first and both wall tangents if a
        // kerb or shop corner prevents the straight backward step.
        const double Hand=(Away|Side)>0.?1.:-1.;
        for(double Bend:{0.,32.,-32.,65.,-65.}) {
            const FVector Normal=Away.RotateAngleAxis(Hand*Bend,Up);
            const double Gap=Coat+.5*(FMath::Abs(Normal|Axis)*Part.Size.X+FMath::Abs(Normal|Side)*Part.Size.Y);
            FVector To=Centre+Normal*(Gap+1.);
            To.Z=Previous.Z;
            const auto GroundAt=Ground(To,Hull,.55*B.Height,.75*B.Height);
            if(!GroundAt.IsValidBlockingHit()||GroundAt.ImpactNormal.Z<.6) continue;
            To.Z=GroundAt.ImpactPoint.Z;
            if(Ray(Chest,To+Up*(.5*B.Height),Pad,Hull).bBlockingHit) continue;
            const FVector Approach=(B.Feet-Previous)/Dt-G.Body->GetPhysicsLinearVelocity();
            const double Closing=FMath::Max(.0,-(Approach|Away));
            if(Closing>0.) {
                const double Mass=G.PhysicalMass();
                const double Reduced=Mass*B.Food/(Mass+B.Food);
                G.Body->AddImpulse(-Away*(Reduced*Closing));
            }
            B.Feet=To;
            B.Velocity=(To-Previous)/Dt;
            B.Speed=FMath::Max(.0,B.Velocity|Axis);
            B.YawGoal=(-Away).Rotation().Yaw;
            if(B.Mode==EMode::Lunge) SetMode(B,EMode::Hold);
            return;
        }
        B.Feet=Previous;
        B.Speed=0.;
        B.Velocity=FVector::ZeroVector;
    }

    void StepBeast(FBeast& B,float Dt)
    {
        const FVector Previous=B.Feet;
        auto* Body=B.Body.Get();
        FPart* Part=Body?S.Parts.Find(Body):nullptr;
        if(!Part||(Part->Kind!=FPart::Bird&&Part->Kind!=FPart::Prey)) {
            // Felled by a strike (now meat) or removed. A carcass is still ours.
            if(Part&&Part->Kind==FPart::Meat) Carcasses.Add(Body);
            if(B.Wings) {B.Wings->DestroyComponent();B.Wings=nullptr;}
            B.Body=nullptr;
            return;
        }
        B.Clock+=Dt;B.ModeTime+=Dt;B.Think-=Dt;
        FVector From=FVector::ZeroVector;double Size=0.;
        // Brains at about 10 Hz.
        if(B.Think<=0.) {
            B.Think=.1;
            const double Fear=Threat(B,From,Size);
            switch(B.Kind) {
                case ESpecies::Pigeon: ThinkPigeon(B,Fear,From);break;
                case ESpecies::Mouse: ThinkMouse(B,Fear,From);break;
                case ESpecies::Cat: ThinkCat(B,Fear,From,Size);break;
                case ESpecies::Dog: ThinkDog(B,Fear,From,Size);break;
            }
            if(!B.Body.IsValid()) return;
        }
        FPoseInput Pose;
        switch(B.Kind) {
            case ESpecies::Pigeon: StepPigeon(B,Dt,Pose);break;
            case ESpecies::Mouse: StepMouse(B,Dt,Pose);break;
            case ESpecies::Cat: StepCat(B,Dt,Pose,S.Player.Body?S.Player.Pos():FVector::ZeroVector);break;
            case ESpecies::Dog: StepDog(B,Dt,Pose);break;
        }
        if(!B.Body.IsValid()) return;
        // Caught: the ball rolls over a small animal, or a big monster over any.
        if(S.Player.Body&&S.Player.Mass>0.f&&B.Mode!=EMode::Hidden&&B.Mode!=EMode::Flight&&B.Mode!=EMode::Drawn&&B.Mode!=EMode::Crouch&&!(B.Kind==ESpecies::Cat&&B.Perch>0.)) {
            const double Reach=S.Player.Radius()+B.Height*.25;
            const bool Small=B.Kind==ESpecies::Mouse||B.Kind==ESpecies::Pigeon||S.Player.Mass>=B.Food*3.;
            if(Small&&FVector::Dist(S.Player.Pos(),B.Feet+Up*B.Height*.4)<Reach) {
                if(B.Kind==ESpecies::Pigeon) BeginDraw(B);
                else {Swallow(B);return;}
            }
            if(!Small) GiveGround(B,*Part,Previous,Dt);
        }
        // Place the hull and the pelt.
        const FRotator Facing(0,B.Yaw,0);
        if(B.Mode!=EMode::Hidden) {
            Body->SetWorldLocationAndRotation(B.Feet+Up*(B.Height*.5+(B.Kind==ESpecies::Pigeon?0.:1.)),Facing,false,nullptr,ETeleportType::TeleportPhysics);
            Body->ComponentVelocity=B.Velocity;
        }
        Part->Center=Body->GetComponentLocation();
        Part->Angle=Facing;
        // Body attitude: pitch for flight, climbing and pecking; crouch.
        const double Pitch=B.BodyPitch+(B.Kind==ESpecies::Pigeon?.22*B.Lift:0.);
        double Sink=0.;
        if(B.Kind==ESpecies::Cat) Sink=-.2*FMath::Max(0.,B.Squash)*B.Height+.05*B.Arch*B.Height;
        else Sink=-(B.Kind==ESpecies::Mouse?.15:.1)*Pose.Squash*B.Height;
        // Turn about the body's middle, not the feet.
        const FQuat Attitude=FQuat(Facing)*FQuat(FVector::RightVector,-Pitch);
        const FVector Pivot=B.Feet+Up*B.Height*(B.Kind==ESpecies::Pigeon?.35:.3);
        const FVector Origin=Pivot-Attitude.RotateVector(FVector(0,0,B.Height*(B.Kind==ESpecies::Pigeon?.35:.3)))+Up*Sink;
        const double Grow=B.Kind==ESpecies::Cat?1.+.06*B.Arch:1.;
        B.Base=FTransform(Attitude,Origin,FVector(B.Scale*B.Shrink*Grow));
        B.Pelt->SetWorldTransform(B.Base);
        // Pose only what the camera can see, at a rate by distance.
        const FVector Viewer=Eye.IsSet()?Eye->Key:S.Camera;
        const FVector Sight=Eye.IsSet()?(Eye->Value-Eye->Key).GetSafeNormal():S.Lens.Vector();
        const double Range=FVector::Dist(Viewer,B.Feet);
        const bool InView=((B.Feet-Viewer).GetSafeNormal()|Sight)>.35||Range<600.;
        B.PoseDue-=Dt;
        // A still animal keeps its last pose; breathing alone waits for the next.
        const double Signature=Pose.Gait*Pose.Stride*7.+Pose.Stride+Pose.HeadYaw*3.1+Pose.HeadPitch*5.3+Pose.HeadRoll*2.9+
            (Pose.HeadShift.X+Pose.HeadShift.Z)*37.+Pose.TailYaw*1.7+Pose.TailPitch*2.3+Pose.TailSpread+Pose.Arch*4.1+Pose.Squash*3.7+Pose.LegTuck*2.2+Pose.WingLift;
        const bool Changed=FMath::Abs(Signature-B.Signature)>.004||(Range<450.&&B.PoseDue<-.12);
        // Rate by size on screen, and only a few uploads in any one frame.
        const double Screen=B.Height/FMath::Max(50.,Range)*(B.Kind==ESpecies::Mouse?.5:1.);
        const bool Budget=PosesThisFrame<(Screen>.09?8:4);
        if(InView&&Screen>.01&&B.Mode!=EMode::Hidden&&Budget&&(!B.Posed||(B.PoseDue<=0.&&Changed))) {
            B.PoseDue=Screen>.09?0.:Screen>.035?1./12.:1./6.;
            ++PosesThisFrame;
            B.Signature=Signature;
            const double T0=FPlatformTime::Seconds();
            Deform(Rig(B.Kind),Pose,B.Pose,B.Normal,B.Work,B.WorkN);
            const double T1=FPlatformTime::Seconds();
            B.Pelt->UpdateMeshSection(0,B.Pose,B.Normal,TArray<FVector2D>(),TArray<FColor>(),TArray<FProcMeshTangent>());
            Shaping+=T1-T0;Upload+=FPlatformTime::Seconds()-T1;
            B.Posed=true;++PosedCount;
        }
        if(B.Kind==ESpecies::Pigeon) PoseWings(B,InView&&Range<4000.);
    }

    void PoseWings(FBeast& B,bool Visible)
    {
        // Spread wings only in flight; drawn in, the folded wings beat against the pull.
        const bool Open=B.Mode==EMode::Flight;
        if(!Open) {if(B.Wings&&B.Wings->IsVisible()) B.Wings->SetVisibility(false);return;}
        if(!B.Wings) {
            B.Wings=S.Component<Skin>();
            B.Wings->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            B.Wings->AttachToComponent(B.Pelt,FAttachmentTransformRules::SnapToTargetIncludingScale);
            B.Wings->SetCastShadow(true);
        }
        if(!B.Wings->IsVisible()) B.Wings->SetVisibility(true);
        if(!Visible&&B.Wings->GetNumSections()>=2) return;
        const FRig& R=Rig(ESpecies::Pigeon);
        double Flap,Hand,Fold,Sweep;
        if(B.Mode==EMode::Drawn) {
            // Flung open, beating against the pull.
            const double Phase=B.Flap*2.*PI;
            Flap=.6*FMath::Sin(Phase)+.2;Hand=.3*FMath::Sin(Phase-.8);Fold=.1;Sweep=.1;
        } else {
            const double T=FMath::Clamp(B.FlightTime/B.FlightSpan,0.,1.);
            const double Phase=B.Flap*2.*PI;
            const double Power=FMath::Clamp(B.FlapRate/9.,0.,1.);
            // Downstroke faster than the upstroke.
            const double Wave=FMath::Sin(Phase+.35*FMath::Sin(Phase));
            Flap=(.95*Wave+.15)*Power+(1.-Power)*(.08+.03*FMath::Sin(B.Clock*3.));
            Hand=.45*FMath::Sin(Phase-.9)*Power-.05*(1.-Power);
            // The hand folds on the upstroke and at the start and end.
            const double Rise=FMath::Max(0.,FMath::Cos(Phase));
            Fold=.55*Rise*Power+.6*(1.-FMath::SmoothStep(0.,.06,T))+.2*FMath::SmoothStep(.93,1.,T);
            Sweep=.15*Rise*Power-(T>.82?.25:0.);
        }
        for(int s=0;s<2;s++) {
            PoseWing(s,Flap,Hand,FMath::Clamp(Fold,0.,1.),Sweep,B.WingP[s],B.WingN[s],B.WingIndex[s],B.WingUV[s],R.Shoulder[s]);
            if(B.Wings->GetNumSections()<=s) {
                B.Wings->CreateMeshSection(s,B.WingP[s],B.WingIndex[s],B.WingN[s],B.WingUV[s],TArray<FColor>(),TArray<FProcMeshTangent>(),false);
                B.Wings->SetMaterial(s,S.Surface(TEXT("bird")));
            } else B.Wings->UpdateMeshSection(s,B.WingP[s],B.WingN[s],B.WingUV[s],TArray<FColor>(),TArray<FProcMeshTangent>());
        }
    }

    // The resting hatchling is alive: a slow lub-dub swells the flesh
    // while it lies still. It fades as the body grows past a small meal.
    double Beat=0.;
    double Ripple=0.;int32 Breaths=0;
    void Heartbeat(float Dt)
    {
        FCreature& G=S.Player;
        if(!G.Body||!G.Hide||G.Mass>24.f||StillTime<.3) {Beat=0.;return;}
        const double Period=1.15;
        const double Before=Beat;
        Beat=FMath::Fmod(Beat+Dt,Period);
        const double Strength=FMath::Clamp((24.-G.Mass)/16.,0.,1.)*FMath::Min(1.,(StillTime-.3)/1.5);
        auto Crossed=[&](double At){return Before<At&&(Beat>=At||Beat<Before);};
        // A negative strike pulls the skin outward at a point; a ring of them swells it.
        auto Swell=[&](double Speed,int Count,double Turn,double Rise) {
            for(int k=0;k<Count;k++) {
                const double A=Turn+k*2.*PI/Count;
                const FVector Local=FVector(FMath::Cos(A),FMath::Sin(A),Rise).GetSafeNormal();
                G.Tissue.Strike(FVector(0,0,.5)+Local*.8,Local,-Speed*Strength);
            }
        };
        if(Crossed(.02)) Swell(.9,3,Before,.6);
        if(Crossed(.27)) Swell(.55,3,Before+1.,.4);
        // Something shifts under the skin between beats, a slow ripple round the flank.
        if(Crossed(.6)) {Ripple+=1.3;Swell(.5,1,Ripple,.15);}
        // And it breathes: a slow full swell every third beat.
        Breaths+=Crossed(.02)?1:0;
        if(Crossed(.02)&&Breaths%3==0) Swell(.7,6,0.,.2);
    }

    bool Ready(FVector At,double Now) const
    {
        return Held>0.&&(FVector::DistSquared2D(At,HatchFrom)>25.*25.||Now-HatchClock>=6.);
    }

    void Step(float Dt)
    {
        if(Dt<=0.f) return;
        const double Begin=FPlatformTime::Seconds();
        if(S.Player.Body&&Ready(S.Player.Pos(),S.Time)) {
            // Now the meal takes: the mass arrives and the legs push out.
            S.Player.Mass+=float(Held);Held=0.;
            S.Player.Body->SetMassOverrideInKg(NAME_None,S.Player.PhysicalMass(),true);
            S.Stage=FStreet::Hunting;S.StageTime=0;
            UE_LOG(LogTemp,Display,TEXT("Opening hunt at %.2f mass, %.2f s after the meal, %.1f cm from the swallow"),S.Player.Mass,S.Time-HatchClock,FVector::Dist2D(S.Player.Pos(),HatchFrom));
            S.NextAnimal(TEXT("bird"));
            S.Dirty=true;
        }
        if(!Active) return;
        for(auto& N:Noises) N.Age+=Dt;
        Noises.RemoveAll([](const FNoise& N){return N.Age>2.5;});
        Carcasses.RemoveAll([this](const TWeakObjectPtr<UPrimitiveComponent>& C){return !C.IsValid()||!S.Parts.Contains(C.Get());});
        SampleMovers(Dt);
        // How long the ball has lain still.
        if(S.Player.Body) {
            const FVector At=S.Player.Pos();
            const double Moving=S.Player.Body->GetPhysicsLinearVelocity().Size();
            if(Moving<12.&&FVector::Dist(At,LastBall)<30.) StillTime+=Dt;
            else {StillTime=0.;LastBall=At;}
        }
        Heartbeat(Dt);
        // New opening birds appear after a reload or FirstLight.
        if(S.Stage==FStreet::Landing) for(auto& [Body,Part]:S.Parts)
            if(Part.Site==FFauna::Tag&&Part.Kind==FPart::Bird) Adopt(Body);
        // One curious pigeon near the ball at a time.
        bool HasCurious=false;
        for(const auto& B:Beasts) HasCurious|=B.Curious&&B.Body.IsValid();
        if(!HasCurious&&Held<=0.&&S.Player.Body&&S.Player.Mass<=24.f) {
            double Best=900.;int32 Pick=INDEX_NONE;
            for(int32 i=0;i<Beasts.Num();i++) {
                const auto& B=Beasts[i];
                if(!B.Body.IsValid()||B.Kind!=ESpecies::Pigeon||B.Mode==EMode::Flight||B.Mode==EMode::Crouch) continue;
                const double D=FVector::Dist2D(B.Feet,S.Player.Pos());
                if(D<Best) {Best=D;Pick=i;}
            }
            if(Pick!=INDEX_NONE) Beasts[Pick].Curious=true;
        }
        PosesThisFrame=0;
        for(auto& B:Beasts) if(B.Body.IsValid()) StepBeast(B,Dt);
        // Keep the star's index valid for the camera across removals.
        UPrimitiveComponent* StarBody=Beasts.IsValidIndex(Star)?Beasts[Star].Body.Get():nullptr;
        Beasts.RemoveAll([](const FBeast& B){return !B.Body.IsValid();});
        Star=INDEX_NONE;
        for(int32 i=0;i<Beasts.Num();i++) {
            if(StarBody&&Beasts[i].Body.Get()==StarBody) Star=i;
            if(Star==INDEX_NONE&&Beasts[i].Curious) Star=i;
        }
        StepTufts(Dt);
        Spent+=FPlatformTime::Seconds()-Begin;++Frames;
        if(S.Time>=Report) {
            Report=S.Time+10.;
            if(Frames) UE_LOG(LogTemp,Display,TEXT("Fauna cost %.3f ms per frame (deform %.3f, upload %.3f), %d animals, %.2f poses per frame"),
                Spent*1000./Frames,Shaping*1000./Frames,Upload*1000./Frames,Beasts.Num(),double(PosedCount)/Frames);
            Spent=0.;Shaping=0.;Upload=0.;Frames=0;PosedCount=0;
        }
    }

    // ---- Route ----
    void RouteScene()
    {
        // The real opening: the ball falls among the flock on the road.
        S.FirstLight();
        if(Big) {S.Player.Mass=140.f;S.Player.Body->SetMassOverrideInKg(NAME_None,S.Player.PhysicalMass(),true);}
        for(auto& [Body,Part]:S.Parts) if(Part.Site==FFauna::Tag) Adopt(Body);
        UE_LOG(LogTemp,Display,TEXT("Fauna route scene %d animals"),Beasts.Num());
    }

    // The quarry waits by the nearest kerb until the pigeon beat is over.
    bool Staged=false;
    double Held=0.;FVector HatchFrom=FVector::ZeroVector;double HatchClock=0.;
    void StageQuarry(FVector Site)
    {
        Staged=true;
        FVector KerbAt,WallFoot,Out;
        bool Surveyed=false;
        for(double Along:{0.,600.,-600.,1200.}) for(double Side:{1.,-1.})
            if(!Surveyed) Surveyed=Survey(Site+FVector(Along,0,0),FVector::RightVector*Side,KerbAt,WallFoot,Out);
        if(!Surveyed) {
            // No building in reach: stage the quarry on the road itself.
            KerbAt=Floor(Site+FVector(0,420,0));WallFoot=Floor(Site+FVector(0,700,0));Out=-FVector::RightVector;Surveyed=true;
            UE_LOG(LogTemp,Warning,TEXT("Fauna route found no wall near the flock; staging on the road"));
        }
        if(Surveyed) {
            Kerb=KerbAt;WallOut=Out;WallAt=WallFoot;
            KerbAlong=(Up^Out).GetSafeNormal2D();
            if((KerbAlong|FVector::ForwardVector)<0.) KerbAlong=-KerbAlong;
            Place(ESpecies::Mouse,Floor(KerbAt+Out*8.+KerbAlong*180.),KerbAlong.Rotation().Yaw);
            FVector Seat;
            const FVector CatFoot=WallFoot+KerbAlong*500.;
            if(FindLedge(CatFoot,Out,KerbAlong,Seat)) {
                if(FBeast* Cat=Place(ESpecies::Cat,Seat,Out.Rotation().Yaw+30.)) {Cat->Perch=1.;Cat->Ledge=Seat;Cat->Mode=EMode::Watch;}
            } else if(FBeast* Cat=Place(ESpecies::Cat,Floor(CatFoot+Out*25.),Out.Rotation().Yaw+30.)) {Cat->Mode=EMode::Watch;Cat->Home=Cat->Feet;}
            if(FBeast* Dog=Place(ESpecies::Dog,Floor(KerbAt+Out*120.+KerbAlong*950.),(-KerbAlong).Rotation().Yaw)) Dog->Home=Dog->Feet;
            // A second flock up the pavement.
            Flock(Floor((KerbAt+WallFoot)*.5-KerbAlong*700.),5,433);
            UE_LOG(LogTemp,Display,TEXT("Fauna route kerb %s wall %s out %s"),*Kerb.ToCompactString(),*WallFoot.ToCompactString(),*Out.ToCompactString());
        }
        UE_LOG(LogTemp,Display,TEXT("Fauna route quarry staged, %d animals"),Beasts.Num());
    }

    void Disturb(FVector At,double Loudness,double Radius)
    {
        if(Loudness<=0.) return;
        if(Noises.Num()>=48) Noises.RemoveAt(0,EAllowShrinking::No);
        Noises.Add({At,Loudness,Radius,0.});
    }

    // A clear view of Target from about Distance away: keep the last bearing
    // while it stays clear, otherwise swing round until nothing is between.
    double Bearing=1e9;int32 Shot=0;FVector Fixed=FVector::ZeroVector;
    void Frame(const FBeast& Animal,FVector Target,double Distance,double Height,FVector Prefer,double InLens)
    {
        auto Clear=[&](double Yaw,FVector& At) {
            At=Target+Rot(0,Yaw,0).Vector()*Distance+Up*Height;
            const auto Under=Ground(At,nullptr,40.,200.);
            if(Under.bBlockingHit&&At.Z<Under.ImpactPoint.Z+5.) At.Z=Under.ImpactPoint.Z+5.;
            if(!Under.bBlockingHit||Under.bStartPenetrating) return false;
            return !Ray(Target,At,4.,Animal.Body.Get()).bBlockingHit;
        };
        // A fixed tripod: once placed it only pans, until the subject leaves or is hidden.
        if(Bearing<1e8&&FVector::Dist(Fixed,Target)<Distance*2.4&&!Ray(Target,Fixed,4.,Animal.Body.Get()).bBlockingHit) {Eye=TPair<FVector,FVector>(Fixed,Target);Lens=InLens;return;}
        FVector At;
        const double Start=Prefer.GetSafeNormal2D().Rotation().Yaw;
        for(double Step:{0.,25.,-25.,50.,-50.,75.,-75.,105.,-105.,140.,-140.,180.})
            if(Clear(Start+Step,At)) {Bearing=Start+Step;Fixed=At;Eye=TPair<FVector,FVector>(At,Target);Lens=InLens;return;}
        // Boxed in: stay low and close rather than looking down on it.
        Fixed=Target+Prefer.GetSafeNormal2D()*Distance*.45+Up*FMath::Max(Height,6.);Bearing=Start;
        Eye=TPair<FVector,FVector>(Fixed,Target);Lens=InLens;
    }

    const FBeast* Find(ESpecies Kind) const
    {
        for(const auto& B:Beasts) if(B.Kind==Kind&&B.Body.IsValid()) return &B;
        return nullptr;
    }

    FVector CloseEye=FVector::ZeroVector,CloseLook=FVector::ZeroVector;
    void RouteInput(FInputFrame& I,float Dt)
    {
        I=FInputFrame();
        RouteClock+=Dt;
        const double T=RouteClock;
        const FVector Ball=S.Player.Body?S.Player.Pos():FVector::ZeroVector;
        auto Go=[&](FVector Target,double Speed) {
            const FVector Way=(Target-Ball).GetSafeNormal2D();
            I.Move=Way*Speed;S.Player.Facing=Way;
        };
        // Staging adds animals, so it runs before any pointer into them is taken.
        if(DrawnClock>0.&&S.Time-DrawnClock>6.&&!Staged) StageQuarry(Ball);
        const FVector Site=FStreet::FlockSite();
        const FBeast* Pigeon=Beasts.IsValidIndex(Star)&&Beasts[Star].Body.IsValid()?&Beasts[Star]:nullptr;
        const FBeast* Mouse=Find(ESpecies::Mouse);
        const FBeast* Cat=Find(ESpecies::Cat);
        const FBeast* Dog=Find(ESpecies::Dog);
        const double Drawn=DrawnClock>0.?S.Time-DrawnClock:-1.;
        const FVector Side=KerbAlong^Up;
        const FBeast* Subject=nullptr;
        if(T<5.) {
            // Low along the road across the flock.
            const FVector Look=Site+FVector(150,0,14);
            Eye=TPair<FVector,FVector>(Look+FVector(-40.+T*10.,-300.+T*8.,22.),Look);Lens=38.;
        } else if(Drawn<0.||Drawn<6.5) {
            Subject=Pigeon;
            // Close, side-on at pavement level: one tripod for the approach, the pecks,
            // the pull, and the legs pushing out when the ball first moves.
            if(Pigeon&&Pigeon->Mode!=EMode::Forage&&Pigeon->Mode!=EMode::Peck&&Shot!=9) {
                Shot=9;CloseLook=(Pigeon->Feet+Ball)*.5+FVector(0,0,6);
                // Profile the beak against the lip instead of looking
                // through the ball towards the centre of the flock.
                const FVector Approach=(Pigeon->Feet-Ball).GetSafeNormal2D();
                CloseEye=CloseLook+Approach.RotateAngleAxis(-87.,Up)*222.+Up*25.;
            }
            if(Shot==9) {
                // Pull back as it unfolds, so the legs coming out stay in frame.
                const double Follow=FMath::SmoothStep(.5,2.5,Drawn);
                const double Rise=FMath::SmoothStep(2.,4.7,Drawn);
                const FVector Back=(CloseEye-CloseLook).GetSafeNormal();
                const FVector Look=FMath::Lerp(CloseLook,Ball+Up*5.,.26+.74*Follow);
                Eye=TPair<FVector,FVector>(Look+Back*(224.+168.*Rise)+Up*24.*Rise,Look);
                Lens=46.;
            }
            else {const FVector Look=Pigeon?(Pigeon->Feet+Ball)*.5+FVector(0,0,8):Ball;
                const FVector Across=Pigeon?((Pigeon->Feet-Ball).GetSafeNormal2D()^Up):FVector::RightVector;
                Eye=TPair<FVector,FVector>(Look+Across*190.+FVector(0,0,14),Look);Lens=40.;}
            // Fed, the ball stirs: a few steps past the camera's subject, legs out.
            if(Drawn>4.) Go(Ball-(CloseEye-CloseLook).GetSafeNormal2D()*100.+(CloseEye-CloseLook).GetSafeNormal2D().RotateAngleAxis(90.,Up)*60.,.35);
            if(T>45.&&Drawn<0.) {UE_LOG(LogTemp,Warning,TEXT("Fauna route: no pigeon came to the ball"));DrawnClock=S.Time-2.5;}
        } else if(Drawn<9.) {
            // Wide: the flock leaving, the ball swelling.
            FVector Flock=FVector::ZeroVector;int Flying=0;
            for(const auto& O:Beasts) if(O.Kind==ESpecies::Pigeon&&O.Body.IsValid()&&O.Mode==EMode::Flight) {Flock+=O.Feet;++Flying;}
            const FVector Look=Flying?(Flock/Flying)*.5+Ball*.5:Ball+FVector(150,0,60);
            Eye=TPair<FVector,FVector>(Ball+(Ball-Look).GetSafeNormal2D()*380.+FVector(0,0,70),Look);Lens=58.;
        } else if(Mouse&&Drawn<20.) {
            if(Shot!=1) {Shot=1;Bearing=1e9;}
            const double U=Drawn-9.;
            const FVector M=Mouse->Feet;
            // At the mouse's own height, along the kerb from the road side.
            Subject=Mouse;
            Frame(*Mouse,M+FVector(0,0,3),90.,9.,WallOut-KerbAlong*.6,30.);
            if(U>3.) Go(M,.6);
        } else if(Cat&&Drawn<30.) {
            if(Shot!=2) {Shot=2;Bearing=1e9;}
            const double U=Drawn-19.;
            const FVector C=Cat->Feet+Up*20.;
            // From the monster's side, a little off its line: the cat's face, not its back.
            Subject=Cat;
            Frame(*Cat,C,190.,-4.,(Ball-Cat->Feet).GetSafeNormal2D().RotateAngleAxis(50.,Up),36.);
            if(U>2.) Go(Cat->Feet,.6);
        } else if(Dog&&Drawn<42.) {
            if(Shot!=3) {Shot=3;Bearing=1e9;}
            const double U=Drawn-30.;
            const FVector D=Dog->Feet+Up*35.;
            // Side-on across the pavement: the dog holds its ground as the flesh comes.
            const FVector Mid=FVector::Dist2D(D,Ball)<700.?D*.65+Ball*.35:D;
            Subject=Dog;
            Frame(*Dog,Mid,340.,12.,(Ball-Dog->Feet).GetSafeNormal2D().RotateAngleAxis(80.,Up),44.);
            if(U>1.) Go(Dog->Feet,.5);
        } else {
            // The game's own chase camera, closing on whatever is left.
            Eye.Reset();
            if(Dog) Go(Dog->Feet,.8); else if(Cat) Go(Cat->Feet,.8);
        }
        (void)Side;
        // Keep the lens out of kerbs, walls and the ground.
        if(Eye.IsSet()) {
            // The beak crosses the sightline at each peck. Keep
            // collision against the street, not the subject of the shot.
            const auto Block=Ray(Eye->Value,Eye->Key,3.,Subject?Subject->Body.Get():nullptr);
            if(Block.bBlockingHit&&!Block.bStartPenetrating) Eye->Key=FVector(Block.Location)+(Eye->Value-Eye->Key).GetSafeNormal()*4.;
        }
        if(S.Frame%24==0) {
            UE_LOG(LogTemp,Display,TEXT("Fauna route %.2f ball %.1f kg still %.1f drawn %.2f"),T,S.Player.Mass,StillTime,Drawn);
            for(const auto& B:Beasts) UE_LOG(LogTemp,Display,TEXT("  Fauna %s mode %d at %s speed %.0f"),Kinds[int(B.Kind)].Scan,int(B.Mode),*B.Feet.ToCompactString(),B.Speed);
        }
    }
};

} // namespace FaunaDetail

struct FFauna::FImpl : FaunaDetail::FImplBody
{
    using FImplBody::FImplBody;
};

FFauna::FFauna(FStreet& InStreet):Impl(MakeUnique<FImpl>(InStreet))
{
    const TCHAR* Cmd=FCommandLine::Get();
    Impl->Route=InStreet.FaunaRun;
    Impl->Big=FParse::Param(Cmd,TEXT("FaunaBig"));
    // Checks and scripted runs keep the street they were written for.
    const bool Check=FParse::Param(Cmd,TEXT("StreetWrite"))||FParse::Param(Cmd,TEXT("StreetRead"))||FParse::Param(Cmd,TEXT("StreetMenu"));
    Impl->Active=Impl->Route||(!Check&&!FParse::Param(Cmd,TEXT("NoFauna")));
}
FFauna::~FFauna()=default;

void FFauna::SaveOpening(FArchive& Ar,const TMap<UPrimitiveComponent*,int32>& Birds) const
{
    if(Impl->S.Stage!=FStreet::Landing) return;
    int32 Piece=INDEX_NONE,ObserverId=FirstWitness;
    uint8 Moved=Stirred?1:0;
    FVector From=FVector::ZeroVector;
    double Age=0.;
    for(const auto& B:Impl->Beasts) if(B.Mode==FaunaDetail::EMode::Drawn&&B.Opening) {
        const int32* Found=Birds.Find(B.Body.Get());
        if(!Found) continue;
        Piece=*Found;
        From=B.DrawFrom;
        Age=B.ModeTime;
        break;
    }
    if(!Moved&&ObserverId==INDEX_NONE&&Piece==INDEX_NONE) return;
    uint32 Kind=OpeningTag;
    Ar<<Kind<<Moved<<ObserverId<<Piece;
    if(Piece!=INDEX_NONE) Ar<<From<<Age;
}

bool FFauna::LoadOpening(FArchive& Ar,int64 PayloadEnd,const TMap<int32,UPrimitiveComponent*>& Birds)
{
    int32 Piece=INDEX_NONE,ObserverId=INDEX_NONE;
    uint8 Moved=0;
    Ar<<Moved<<ObserverId<<Piece;
    if(Ar.IsError()||Ar.Tell()>PayloadEnd||Impl->S.Stage!=FStreet::Landing||Moved>1||
       (ObserverId!=INDEX_NONE&&!Impl->S.Crowd.IsValidIndex(ObserverId))) return false;
    FirstWitness=ObserverId;
    Stirred=Moved!=0;
    if(Piece==INDEX_NONE) return true;
    FVector From;
    double Age=0.;
    Ar<<From<<Age;
    if(Ar.IsError()||Ar.Tell()>PayloadEnd||WaitingForMove()||From.ContainsNaN()||
       !FMath::IsFinite(Age)||Age<0.||Age>=2.4) return false;
    auto* Bird=Birds.FindRef(Piece);
    if(!Bird) return false;
    if(!Impl->Active) return true;
    auto* B=Impl->Adopt(Bird);
    if(!B||!B->Opening||B->Mode==FaunaDetail::EMode::Drawn) return false;
    B->Curious=true;
    B->Mode=FaunaDetail::EMode::Drawn;
    B->DrawFrom=From;
    B->ModeTime=Age;
    B->Fluffed=Age>.72;
    Bird->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    return true;
}

bool FFauna::WaitingForMove() const {return Impl->Held>0.;}

void FFauna::SaveMeal(FArchive& Ar) const
{
    if(!WaitingForMove()) return;
    uint32 TagValue=MealTag;
    double Age=FMath::Clamp(Impl->S.Time-Impl->HatchClock,0.,6.);
    Ar<<TagValue<<Impl->Held<<Impl->HatchFrom<<Age;
}

bool FFauna::LoadMeal(FArchive& Ar,int64 PayloadEnd)
{
    if(WaitingForMove()) return false;
    FVector Origin;
    double Kg=0.,Age=0.;
    Ar<<Kg<<Origin<<Age;
    if(Ar.IsError()||Ar.Tell()>PayloadEnd||Origin.ContainsNaN()||Kg>TNumericLimits<float>::Max()||
       !FMath::IsFinite(Kg)||Kg<=0.||!FMath::IsFinite(Age)||Age<0.||Age>6.) return false;
    Impl->Held=Kg;
    Impl->HatchFrom=Origin;
    Impl->HatchClock=Impl->S.Time-Age;
    return true;
}

bool FFauna::CheckMeal() const
{
    FFauna Before(Impl->S),After(Impl->S);
    const double Now=Impl->S.Time;
    const FVector Origin(183.,-291.,22.);
    Before.Impl->Held=10.44;
    Before.Impl->HatchFrom=Origin;
    Before.Impl->HatchClock=Now-4.;
    TArray<uint8> Bytes;
    FMemoryWriter Out(Bytes);
    Before.SaveMeal(Out);
    uint32 Kind=0;
    FMemoryReader In(Bytes);
    In<<Kind;
    return Kind==MealTag&&After.LoadMeal(In,Bytes.Num())&&In.AtEnd()&&After.Impl->Held==Before.Impl->Held&&
        !After.Impl->Ready(Origin+FVector(25,0,50),Now+1.9)&&After.Impl->Ready(Origin+FVector(26,0,0),Now)&&
        After.Impl->Ready(Origin,Now+2.)&&!After.LoadMeal(In,Bytes.Num());
}

void FFauna::Disturb(FVector At,double Loudness,double Radius)
{
    Impl->Disturb(At,Loudness,Radius);
}
double FFauna::Commotion(FVector At,double Radius,FVector* Source) const {return Impl->Commotion(At,Radius,Source);}
void FFauna::Populate()
{
    auto& I=*Impl;
    const FStreet& S=I.S;
    // Test only: -FaunaProfile keeps the animals in the frame-time profile.
    const bool Measure=S.ProfileRun&&FParse::Param(FCommandLine::Get(),TEXT("FaunaProfile"));
    if(!I.Route&&!Measure&&(S.Trial||S.Demo||S.Review||S.ProfileRun||S.ControlRun||S.MenuTest||S.ReadOnly)) I.Active=false;
    I.Ambient=I.Active&&!I.Route&&(Measure||S.Interactive());
    I.Populate(Restored);
    // The street now has a human witness. Retain the lesson marker
    // for the original strike checks, out of the live opening.
    if(I.Active&&S.Observer&&S.Tune.CrowdBrains) S.Observer->SetHiddenInGame(true);
}
void FFauna::Step(float Dt) {Impl->Step(Dt);}
bool FFauna::Owns(const UPrimitiveComponent* Body) const
{
    if(!Body||!Impl->Active) return false;
    if(const FPart* Part=Impl->S.Parts.Find(const_cast<UPrimitiveComponent*>(Body))) return Part->Site==Tag&&(Part->Kind==FPart::Bird||Part->Kind==FPart::Prey);
    return false;
}
bool FFauna::Swallowed()
{
    bool Found=false;
    for(const auto& C:Impl->Carcasses) if(!C.IsValid()||!Impl->S.Parts.Contains(C.Get())) Found=true;
    if(Found) Impl->Carcasses.RemoveAll([this](const TWeakObjectPtr<UPrimitiveComponent>& C){return !C.IsValid()||!Impl->S.Parts.Contains(C.Get());});
    return Found;
}
bool FFauna::RouteStart(FVector& Start)
{
    if(!Impl->Route) return false;
    // The take never touches the player's save, and stages its own opening.
    Impl->S.ReadOnly=true;
    // Judged frame by frame: no smear from the cuts or the pans.
    if(auto* Blur=IConsoleManager::Get().FindConsoleVariable(TEXT("r.MotionBlurQuality"))) Blur->Set(0,ECVF_SetByCode);
    Start=FStreet::FlockSite()+FVector(0,0,470);
    return true;
}
void FFauna::RouteInput(FInputFrame& I,float Dt) {Impl->RouteInput(I,Dt);}
bool FFauna::RouteCamera(FMinimalViewInfo& Out) const
{
    if(!Impl->Route||!Impl->Eye.IsSet()) return false;
    Out.Location=Impl->Eye->Key;
    Out.Rotation=(Impl->Eye->Value-Impl->Eye->Key).Rotation();
    Out.FOV=float(Impl->Lens);
    return true;
}
