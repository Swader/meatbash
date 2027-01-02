#include "Simulation.h"
#include "StreetLens.h"
#include "BearingPatch.h"
#include "RearCarry.h"
#include "ContactHull.h"
#include "SkinProbe.h"
#include "LimbMotion.h"
#include "SupportAudit.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "Async/ParallelFor.h"
#include "Math/DualQuat.h"
#include "Engine/OverlapResult.h"
#include "Physics/GenericPhysicsInterface.h"
#include "PhysicsEngine/PhysicsSettings.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "Chaos/ImplicitObject.h"

// The elbow, chest and palm take the same pulse from a shield.
static constexpr double GuardSeconds=.29;
static double GuardSink(float Remaining)
{
    return FMath::Square(Remaining/GuardSeconds);
}

static double GuardYield(float Remaining)
{
    return FMath::Sin(PI*GuardSink(Remaining));
}

void FStreet::FormBody(FCreature& G)
{
    const FString ModelId=G.Form==1?TEXT("maw"):G.Form==2?TEXT("strider"):G.Form==3?TEXT("ochre"):TEXT("brute");
    if(G.Hide&&G.Anatomy==ModelId) return;
    if(G.Hide) G.Hide->DestroyComponent();
    G.Anatomy=ModelId;
    G.Hide=Model(G.Anatomy,G.Pos(),G.Radius());
    // Set the mantle before the legs and wrist inherit its wound rim.
    if(&G==&Scout) G.Hide->SetMaterial(0,Surface(TEXT("scout")));
    G.Flexor.Active=false;
    for(auto* Member:{G.Legs,G.Tendon}) if(Member) {
        Member->ClearAllMeshSections();
        Member->SetMaterial(0,G.Hide->GetMaterial(0));
    }
    G.JumpBuffer=G.Preload=G.LandingLoad=0;
    G.Curl=G.HatchFold;
    G.BrakeBend=G.LandingBend=G.LandingRate=G.LandingSpring=G.HeelMoment=G.HeelMomentRate=G.WristMoment=G.WristMomentRate=0.;
    G.LandingMoment=G.LandingMomentRate=0.;
    G.Hide->SetVisibility(G.Mass>0);
    G.ResetPose();
}

// A new encounter can reuse the previous mesh. Its first stroke must
// begin at the new body, without a sweep from the last street.
void FCreature::ResetPose()
{
    ScarCount=-1;
    OpenShoulder=false;
    SkinStep=INDEX_NONE;
    SkinCuts=0;
    ContactPrint=MakeShared<FPrint>();
    SeamSources.Empty();
    Feet.Init(Pos(),10);
    Pose.Reset();
    Indent.Reset();
    RecoveryRate.Reset();
    YieldOffset.Reset();
    Swell.Reset();
    SkinFilm.Reset();FilmLife=0.f;Fouled=false;
    LastIndentRadius=0.;
    ResidualPressure=0;
    Resistance=WaterImpulse=V::ZeroVector;PadSlip=HindLoad=0.;
    WadeTurn=FQuat::Identity;
    WadeCourse.Reset();
    Rest.Reset();
    LimbState.Reset();
    Plants.Reset();
    SupportMask=0;
    CutCenter=INDEX_NONE;
    TearLinks.Reset();
    for(auto& Leg:Pads) Leg={};
}

static void Stretch(Mesh* M,V A,V B,double Width)
{
    M->SetWorldTransform(FTransform(FRotationMatrix::MakeFromZ(B-A).ToQuat(),(A+B)*.5,V(Width,Width,(A-B).Size()+Width*.63)/100));
}

void FStreet::Spawn(FCreature& G,V P,int Form)
{
    G.Form=Form;
    G.Body=Component<USphereComponent>();
    G.Body->SetSphereRadius(G.FreeRadius()*(1.f-.59f*G.Squeeze));
    G.Body->SetWorldLocation(P);
    G.WeightScale=Tune.MonsterWeight;
    G.Body->BodyInstance.InertiaTensorScale=V(Tune.SpinInertia);
    Solid(G.Body,true,G.PhysicalMass());
    G.Body->SetCollisionResponseToChannel(ECC_Camera,ECR_Ignore);
    G.Body->SetAngularDamping(2);
    G.Body->SetPhysMaterialOverride(G.Squeeze>0?Mucus:FleshContact);
    FormBody(G);
    G.Ribbons=Component<Skin>();
    G.Ribbons->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    G.Ribbons->SetMaterial(0,Surface(TEXT("flexor")));
    G.Tendon=Component<Skin>();
    G.Tendon->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    G.Tendon->SetMaterial(0,G.Hide->GetMaterial(0));
    G.Tendon->SetMaterial(1,Surface(TEXT("fascia")));
    G.Tendon->SetMaterial(2,Surface(TEXT("flexor")));
    G.Fibres=Component<Skin>();
    G.Fibres->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    G.Fibres->SetMaterial(0,Surface(TEXT("fascia")));
    G.Legs=Component<Skin>();
    G.Legs->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    G.Legs->SetMaterial(0,G.Hide->GetMaterial(0));
    G.Legs->SetMaterial(1,Surface(TEXT("fascia")));
    G.Legs->SetVisibility(false);
    G.Previous=P;
}

// Both the stump and the detached skin use the same irregular cut in bind space.
static int CutRegion(const FScan& D,int i)
{
    const V& P=D.P[i];
    int Joint=D.Bones[i].R;
    if(!Joint||P.Z>.61+.036*FMath::Sin(18*P.X+7*P.Y)+.019*FMath::Cos(33*P.Y)) return -1;
    return (Joint-1)/3;
}

// Measure each distal limb at the same seam as SeveredLimb. Use
// the rim centroid as the origin so the closing fan adds no volume.
// Count the intact scan once, before an impact flattens the limb.
void FScan::BindLegMass()
{
    TArray<int8> Region;
    V Opening[4]{V::ZeroVector,V::ZeroVector,V::ZeroVector,V::ZeroVector};
    FBox Extent[4]{FBox(ForceInit),FBox(ForceInit),FBox(ForceInit),FBox(ForceInit)};
    Region.Reserve(P.Num());
    for(int i=0;i<P.Num();++i) {
        const int Limb=CutRegion(*this,i);
        Region.Add(int8(Limb));
        if(Limb>=0&&Limb<4) Extent[Limb]+=P[i];
    }
    V Origin[4]={V::ZeroVector,V::ZeroVector,V::ZeroVector,V::ZeroVector};
    int Edges[4]{};
    for(int k=0;k<Index.Num();k+=3) for(int j=0;j<3;++j) {
        const int A=Index[k+j],B=Index[k+(j+1)%3],C=Index[k+(j+2)%3];
        const int Leg=Region[A];
        if(Leg<0||Leg>=4||Region[B]!=Leg||Region[C]==Leg) continue;
        Origin[Leg]+=P[A]+P[B];
        // The vector area of a closed rim cancels the corrugation of
        // the cut. Only its projected section can carry axial tension.
        Opening[Leg]+=P[A]^P[B];
        ++Edges[Leg];
    }
    for(int Leg=0;Leg<4;++Leg) {
        check(Edges[Leg]>0&&RestVolume>0.);
        Origin[Leg]/=2.*Edges[Leg];
        check(Extent[Leg].GetSize().GetMax()>0.&&Opening[Leg].SizeSquared()>0.);
        SectionRatio[Leg]=FMath::Sqrt(.5*Opening[Leg].Size()/PI)/Extent[Leg].GetSize().GetMax();
        LegShare[Leg]=0.;
    }
    for(int k=0;k<Index.Num();k+=3) {
        const int A=Index[k],B=Index[k+1],C=Index[k+2];
        const int Leg=Region[A];
        if(Leg<0||Leg>=4||Region[B]!=Leg||Region[C]!=Leg) continue;
        const V& O=Origin[Leg];
        LegShare[Leg]-=(P[A]-O)|((P[B]-O)^(P[C]-O));
    }
    for(double& Share:LegShare) Share/=6.*RestVolume;
}

Skin* FStreet::SeveredLimb(const FPart& Piece)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_SeveredLimb);
    const auto& D=LoadScan(Piece.Finish)[0];
    Skin* S=NewObject<Skin>(Pawn);
    S->SetMobility(EComponentMobility::Movable);
    S->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    TArray<V> P,N;
    TArray<FVector2D> UV,Grain;
    TArray<FProcMeshTangent> T;
    TArray<int32> Index,Cap,Map;
    Map.Init(INDEX_NONE,D.P.Num());
    FBox Box(ForceInit);
    for(int i=0;i<D.P.Num();++i) if(CutRegion(D,i)==Piece.Leg) {
        Map[i]=P.Add(D.P[i]);
        Box+=D.P[i];
        UV.Add(D.UV[i]); Grain.Add(D.Grain[i]);
        N.Add(D.N[i]);T.Add(D.Tangents[i]);
    }
    const int Center=P.Add(Box.GetCenter()+Up*Box.GetExtent().Z);
    UV.Emplace(.5,.5);Grain.Emplace(.5,.5);N.Add(Up);T.Emplace(V::ForwardVector,false);
    for(int i=0;i<D.Index.Num();i+=3) {
        int32 A=Map[D.Index[i]],B=Map[D.Index[i+1]],C=Map[D.Index[i+2]];
        if(A>=0&&B>=0&&C>=0) Index.Append({A,B,C});
        else if(A>=0&&B>=0) Cap.Append({A,B,Center});
        else if(B>=0&&C>=0) Cap.Append({B,C,Center});
        else if(C>=0&&A>=0) Cap.Append({C,A,Center});
    }
    // Follow every cut edge into the wound. A single smooth cap hides
    // the torn circumference as soon as the foot rotates away.
    V Centroid=V::ZeroVector;
    for(int k=0;k<Cap.Num();k+=3) Centroid+=P[Cap[k]]+P[Cap[k+1]];
    Centroid/=FMath::Max(1,2*Cap.Num()/3);
    P[Center]=Centroid-Up*.096;
    TArray<int32> Middle,Marrow,Rim;
    TMap<int32,int32> Sections;
    auto Section=[&](int32 Outside){
        if(auto* Old=Sections.Find(Outside)) return *Old;
        const V Ray=P[Outside]-Centroid;
        const double A=FMath::Atan2(Ray.Y,Ray.X);
        const double Wrinkle=FMath::Sin(11*A)+.67*FMath::Sin(27*A+1.4);
        const int Base=P.Num();
        for(int i=0;i<4;i++) {
            double U=i==0?.93:i==1?.76:i==2?.59:.31;
            V Point=Centroid+Ray*(U+.054*Wrinkle);
            Point.Z+=i==0?.031:i==1?.061+.033*Wrinkle:i==2?-.028:.042*Wrinkle-.05;
            P.Add(Point); N.Add((Up+Dir(Ray)*(i==0?.6:-.46)).GetSafeNormal());
            Grain.Emplace((Point.X-Centroid.X)*2.1+.5,(Point.Y-Centroid.Y)*1.8+.5);
            UV.Add(Grain.Last());T.Emplace(V::ForwardVector,false);
        }
        Sections.Add(Outside,Base);
        return Base;
    };
    for(int k=0;k<Cap.Num();k+=3) {
        const int A=Cap[k],B=Cap[k+1],C=Section(A),D2=Section(B);
        Middle.Append({A,B,C,B,D2,C});
        Rim.Append({C,D2,C+1,D2,D2+1,C+1,C+1,D2+1,C+2,D2+1,D2+2,C+2});
        Middle.Append({C+2,D2+2,C+3,D2+2,D2+3,C+3});
        Marrow.Append({C+3,D2+3,Center});
    }
    for(auto& Point:P) Point=(Point-Box.GetCenter())*Piece.Size/Box.GetSize().GetMax();
    // Use the extremities of the actual severed piece. A sphere rolls
    // under the cut even when the heel should stop on the pavement.
    TArray<V> Hull;
    for(int X=-1;X<=1;X++) for(int Y=-1;Y<=1;Y++) for(int Z=-1;Z<=1;Z++) {
        if(!X&&!Y&&!Z) continue;
        V Axis(X,Y,Z),Support=P[0];
        for(const auto& Point:P) if((Point|Axis)>(Support|Axis)) Support=Point;
        Hull.AddUnique(Support);
    }
    S->bUseComplexAsSimpleCollision=false;
    S->SetWorldLocationAndRotation(Piece.Center,Piece.Angle);
    S->CreateMeshSection(0,P,Index,N,UV,Grain,{},{},{},T,false);
    S->SetMaterial(0,Surface(Piece.Finish));
    S->CreateMeshSection(1,P,Middle,N,Grain,{},{},false);
    S->SetMaterial(1,Surface(TEXT("cut")));
    S->CreateMeshSection(2,P,Rim,N,Grain,{},{},false);
    S->SetMaterial(2,Surface(TEXT("fascia")));
    S->CreateMeshSection(3,P,Marrow,N,Grain,{},{},false);
    S->SetMaterial(3,Surface(TEXT("blood")));
    S->AddCollisionConvexMesh(Hull);
    return S;
}

// Preserve the deformed foot pose at the instant of separation. The
// detached hull is independent. Its tissue recoils from this loaded shape.
void FStreet::BindWound(FCreature& G,int32 Leg,V CutOrigin)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_BindWound);
    auto* Piece=G.Torn.Get();
    if(!Piece) return;
    const auto& D=LoadScan(G.Anatomy)[0];
    G.TearLinks.Reset();
    G.TearAt=D.Pads[Leg];
    G.TearAt.Z=.64;
    if(G.Pose.Num()!=D.P.Num()) return;
    FTransform Source=G.Hide->GetComponentTransform();
    Source.AddToTranslation(G.Pos()-G.Previous);
    const FTransform& Debris=Piece->GetComponentTransform();
    const V Pull=(Piece->GetComponentLocation()-G.Pos()).GetSafeNormal();
    LoadTissue(Piece,Source.TransformPosition(G.TearAt),-Pull,-1.7);
    auto* Cut=Offcuts.Find(Piece);
    if(!Cut) return;
    int k=0;
    FBox Bound(ForceInit);
    for(int j=0;j<D.P.Num();++j) if(CutRegion(D,j)==Leg) Bound+=D.P[j];
    // The sweep translated the hull clear of its neighbours. Keep that
    // displacement in world space so the loaded leg turns about its own
    // centre while the spring returns it to the physical hull.
    Cut->ReleaseShift=CutOrigin-Debris.GetLocation();
    Cut->Release.SetNumZeroed(Cut->Rest.Num());
    TArray<int> SourceVertices;
    for(int j=0;j<D.P.Num();++j) if(CutRegion(D,j)==Leg) {
        SourceVertices.Add(j);
        V Posed=Debris.InverseTransformPosition(Source.TransformPosition(G.SocketVertex(j))-Cut->ReleaseShift);
        Cut->Release[k]=Posed-Cut->Rest[k];
        ++k;
    }
    // The marrow centre is the first point after the anatomical vertices.
    G.CutCenter=k;
    G.TearAt=Bound.GetCenter()+Cut->Rest[k]*Bound.GetSize().GetMax()/Parts[Piece].Size+Up*.096;
    // The muscle section shares actual vertices with the torn edge.
    // Spread the anchors over the wound, irrespective of how densely
    // the sculpt or the UV seams sample each part of its perimeter.
    const auto& Muscle=Cut->Surface->GetProcMeshSection(1)->ProcIndexBuffer;
    // Move the entire section with the loaded skin. The inner four
    // rings follow the displacement of their own edge, tending to the
    // mean motion of the cut at its centre. Bone motion is already
    // included in Release, unlike a sample of the lattice alone.
    TArray<int> Border;
    V Mean=V::ZeroVector,Hub=V::ZeroVector;
    TMap<int,int> Ring;
    int Edges=0;
    for(int i=0;i<Muscle.Num();i+=3) {
        const int A=Muscle[i],B=Muscle[i+1];
        if(A>=k) continue;
        // The two skin triangles at an edge start with A,B,C
        // and B,D,C. C and D begin the respective inner rings.
        Ring.Add(A,B<k?int(Muscle[i+2]):B);
        if(B>=k) continue;
        ++Edges;
        Border.AddUnique(A);
        Border.AddUnique(B);
        Mean+=Cut->Release[A]+Cut->Release[B];
        Hub+=Cut->Rest[A]+Cut->Rest[B];
    }
    if(Edges>0) {
        Mean/=2*Edges;
        Hub/=2*Edges;
        Cut->Release[k]=Mean;
        for(const auto& [A,First]:Ring) {
            const V Ray=Cut->Rest[A]-Hub;
            for(int j=First;j<First+4;++j) {
                const double U=FMath::Clamp(((Cut->Rest[j]-Hub)|Ray)/FMath::Max(.001,Ray.SizeSquared()),.0,1.);
                Cut->Release[j]=FMath::Lerp(Mean,Cut->Release[A],U);
            }
        }
    }
    TArray<double> Gap;
    Gap.Init(DBL_MAX,Border.Num());
    int Next=0;
    for(int n=0;n<FCreature::Bundles&&!Border.IsEmpty();n++) {
        const int Limb=Border[Next];
        G.TearLinks.Add({SourceVertices[Limb],Limb});
        double Widest=0.;
        for(int i=0;i<Border.Num();++i) {
            const double Width=V::DistSquared(Cut->Rest[Limb],Cut->Rest[Border[i]]);
            Gap[i]=FMath::Min(Gap[i],Width);
            if(Gap[i]>Widest) {Widest=Gap[i];Next=i;}
        }
        if(Widest<.0001) break;
    }
    Cut->Extension=1;
}

// The remaining side of the tear shares its rim with the loose limb.
// Draw tissue into that opening only as far as the skin path back to
// the rim permits. This keeps the thigh intact even where the incision
// crosses a skinning boundary or a fold on the underside of the chest.
static void CloseWounds(FCreature& G,const FScan& Scan)
{
    struct FPath {
        int Vertex,Source;
        double Length;
        bool operator<(const FPath& Other) const {return Length<Other.Length;}
    };
    const int Fresh=G.SkinStep==INDEX_NONE?0:G.Severed&~G.SkinCuts;
    G.SeamSources.Reset();
    TArray<int8> Cut;
    TArray<double> Distance;
    TArray<FPath> Front;
    V Socket[4]={V::ZeroVector,V::ZeroVector,V::ZeroVector,V::ZeroVector};
    int Count[4]{};
    Cut.Reserve(Scan.P.Num());
    Distance.Init(DBL_MAX,Scan.P.Num());
    for(int i=0;i<Scan.P.Num();++i) {
        const int Leg=CutRegion(Scan,i);
        Cut.Add(Leg>=0&&(G.Severed&(1<<Leg))?Leg:INDEX_NONE);
    }
    for(int i=0;i<Cut.Num();++i) if(Cut[i]>=0) {
        int Source=INDEX_NONE;
        for(int k=Scan.StretchOffset[i];k<Scan.StretchOffset[i+1];++k) {
            const auto& Edge=Scan.StretchEdges[k];
            if(Cut[Edge.Vertex]==Cut[i]) continue;
            const double Gap=FMath::Sqrt(Edge.RestSquared);
            if(Gap<Distance[i]) {Distance[i]=Gap;Source=Edge.Vertex;}
        }
        if(Distance[i]<DBL_MAX) {
            Socket[Cut[i]]+=G.Rest[i];
            ++Count[Cut[i]];
            Front.HeapPush(FPath{i,Source,Distance[i]});
        }
    }
    while(!Front.IsEmpty()) {
        FPath From;
        Front.HeapPop(From,EAllowShrinking::No);
        if(From.Length>Distance[From.Vertex]) continue;
        // The old outer skin now belongs to the loose limb. The new
        // bed opens from the surviving end of this same tissue path.
        if((Fresh&(1<<Cut[From.Vertex]))&&Cut[From.Source]==INDEX_NONE)
            G.SeamSources.Emplace(From.Vertex,From.Source);
        for(int k=Scan.StretchOffset[From.Vertex];k<Scan.StretchOffset[From.Vertex+1];++k) {
            const auto& Edge=Scan.StretchEdges[k];
            const int j=Edge.Vertex;
            if(Cut[j]!=Cut[From.Vertex]) continue;
            const double Length=From.Length+FMath::Sqrt(Edge.RestSquared);
            if(Length>=Distance[j]) continue;
            Distance[j]=Length;
            Front.HeapPush(FPath{j,From.Source,Length});
        }
    }
    for(int i=0;i<Cut.Num();++i) if(Cut[i]>=0) {
        const int Leg=Cut[i];
        const V Mid=Count[Leg]?Socket[Leg]/Count[Leg]:Scan.Knees[Leg];
        const V Deep=(Scan.Hips[Leg]-Mid).GetSafeNormal(1.e-6,Up);
        const V Inward=Mid+Deep*.088-G.Rest[i];
        // Retain a small bed of fibres at the base of the wound.
        // One centimetre of travel along the cut cannot pull more
        // than one centimetre of adjacent skin towards the marrow.
        const double Travel=FMath::Min(.954*Inward.Size(),Distance[i]);
        G.Rest[i]+=Inward.GetSafeNormal()*Travel;
        G.Pigment[i]=FColor(0,255,255,255);
    }
    // A cut creates a new rest bed. Resolve it before the next
    // pressure solve so the scar doesn't pull on the surviving sole.
    Scan.ReleaseFolds(G.Rest,false);
}

// The sole is clear on the far side of the panel. Its old vertices
// leave with a cut leg. Only a surviving sole can strike this panel.
bool CheckSeamTrack(FStreet& Rig,V Base)
{
    bool Valid=true;
    for(int Lost:{0,1}) {
        auto Lane=MakeUnique<FStreet>(Rig.Pawn);
        Lane->Frame=49;
        auto& Walker=Lane->Player;
        Walker.Mass=93.54f;
        Walker.Facing=V::ForwardVector;
        Lane->Spawn(Walker,Base+Up*(.97*Walker.FreeRadius()),0);
        const auto& Scan=Lane->LoadScan(Walker.Anatomy)[0];
        const double Scale=Walker.FreeRadius();
        const FTransform Basis(FQuat::Identity,Base,V(Scale));
        Walker.Hide->SetWorldTransform(Basis);
        Walker.Tendon->SetVisibility(false);
        Walker.Pigment.Init(FColor::White,Scan.P.Num());
        Walker.Rest=Walker.Pose=Scan.P;
        for(int i=0;i<Walker.Pose.Num();++i) if(CutRegion(Scan,i)==1)
            Walker.Pose[i].X+=.15*Scan.PadInfluence(i,false);
        Walker.SkinStep=Lane->Frame;
        Walker.PublishSkin(Scan);
        const auto Old=Walker.Pose;
        ++Lane->Frame;
        Walker.Severed=1<<Lost;
        CloseWounds(Walker,Scan);
        Walker.Pose=Walker.Rest;
        extern bool CheckSeamLoads(FStreet&,const FScan&,const FTransform&);
        Valid&=CheckSeamLoads(*Lane,Scan,Basis);
        auto* Panel=Lane->Shape(TEXT("Cube"),TEXT("iron"),Basis.TransformPosition(V(.618,.79,.12)),V(.214,.78,.34)*Scale);
        Lane->Solid(Panel,false);
        const auto Aim=Walker.Pose;
        Walker.SlideHide(*Lane,Scan,Basis);
        Walker.PublishSkin(Scan);
        const auto& Sent=Walker.Hide->GetProcMeshSection(0)->ProcVertexBuffer;
        double Prior=0.,Offered=0.,Final=0.,Pull=0.,Extra=0.;
        int Cuts=0,Travels=0;
        VisitContactHulls(Panel->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
            const auto Into=Basis.GetRelativeTransform(Frame);
            for(int Tip:Scan.Soles[1]) {
                const V A=Into.TransformPosition(Old[Tip]);
                auto Crosses=[&](V Target) {
                    const V Delta=Into.TransformPosition(Target)-A;
                    const double Length=Delta.Size();
                    Chaos::FReal T;
                    Chaos::FVec3 Point,Normal;
                    int32 Face=INDEX_NONE;
                    return Length>.0001&&Hull.Raycast(A,Delta/Length,Length,0.,T,Point,Normal,Face)&&T>0.&&T<Length;
                };
                Cuts+=int(Crosses(Aim[Tip]));
                Travels+=int(Crosses(Sent[Tip].Position));
            }
            auto Depth=[&](V A,V B,V C,double& Peak) {
                A=Into.TransformPosition(A);B=Into.TransformPosition(B);C=Into.TransformPosition(C);
                if(!Bounds.Intersect(FBox(A.ComponentMin(B).ComponentMin(C),A.ComponentMax(B).ComponentMax(C)))) return;
                V Witness;
                Peak=ProbeTriangle(Hull,A,B,C,Witness,Peak);
            };
            for(int t=0;t<Scan.Index.Num();t+=3) {
                const int A=Scan.Index[t],B=Scan.Index[t+1],C=Scan.Index[t+2];
                Depth(Old[A],Old[B],Old[C],Prior);
                Depth(Aim[A],Aim[B],Aim[C],Offered);
                Depth(Sent[A].Position,Sent[B].Position,Sent[C].Position,Final);
                for(int j=0;j<3;++j) {
                    const int Tip=Scan.Index[t+j],Peer=Scan.Index[t+(j+1)%3];
                    Pull=FMath::Max(Pull,Scale*V::Dist(Sent[Tip].Position,Aim[Tip]));
                    Extra=FMath::Max(Extra,Scale*(V::Dist(Sent[Tip].Position,Sent[Peer].Position)-V::Dist(Aim[Tip],Aim[Peer])));
                }
            }
        });
        UE_LOG(LogTemp,Display,TEXT("Seam track cut %d rays %d sent %d prior %.5f offered %.5f final %.5f pull %.5f extra %.5f cm"),
            Lost,Cuts,Travels,Prior,Offered,Final,Pull,Extra);
        Valid&=Walker.SkinStep+1==Lane->Frame&&Scale*.15<=Walker.PadSpeedLimit()/24.&&
            Cuts>0&&Prior<.001&&Final<.001&&(Lost==1?
                Offered<.001&&Travels==Cuts&&Pull<.001&&Extra<.001:
                Offered>.25&&Travels==0&&Pull>.25);
        Panel->DestroyComponent();
        for(auto* Member:{Walker.Hide,Walker.Legs,Walker.Ribbons,Walker.Tendon,Walker.Fibres}) Member->DestroyComponent();
        Walker.Body->DestroyComponent();
    }
    return Valid;
}

using FSoftTread=FCreature::FSoftTread;
using FSoftTreads=TArray<FSoftTread,TInlineAllocator<2>>;

static bool RollingTimber(const FPart* Piece)
{
    return Piece&&Piece->Kind==FPart::Loose&&Piece->Finish==TEXT("log");
}

// Detached sheets span local YZ. A tank course gets its convex
// collision surface from the rolled shell, without a polygon outline.
static bool LoosePlate(const FPart& Piece)
{
    if(Piece.Size.X>=FMath::Min(Piece.Size.Y,Piece.Size.Z)) return false;
    if(Piece.Finish==TEXT("cisternPlate")) return true;
    return !Piece.Outline.IsEmpty()&&
        (Piece.Glazing()||(Piece.BulkDensity>0.&&(Piece.Finish==TEXT("enamel")||Piece.Finish==TEXT("iron"))));
}

// Window bars retain their rectangular hull after the mounts fail.
// A loose end can reach the printed toe before it reaches the ankle.
static bool LooseBar(const FPart& Piece)
{
    return Piece.Kind==FPart::Loose&&Piece.Finish==TEXT("wroughtIron");
}

// Broad rigid decks can support a print beyond the ankle gauges.
static bool RigidDeck(const FPart& Piece)
{
    return (Piece.IsAwning()&&!Piece.FabricCanopy())||Piece.Soffit()||Piece.Finish==TEXT("EscapeLanding");
}

static bool LooseTread(const FPart* Part)
{
    // Even a cut too light to stand on can strike a planted toe.
    // The free heel still follows a light cut with its whole pad.
    if(Part&&Part->LooseCut()) return true;
    // A fallen fork has several convex stems. Pay the first actual
    // closing toe contact once, leaving the space between branches free.
    return Part&&Part->Kind==FPart::Loose&&(Part->Masonry()||Part->ShopSign()||Part->Product()||
        // A released rack can move a tray through a standing cuff.
        Part->Finish==TEXT("display")||
        // The released road course and compacted base can strike the
        // outer toe while its centre still rests on the crater rim.
        (!Part->Outline.IsEmpty()&&(Part->Finish==TEXT("asphalt")||Part->Finish==TEXT("ph_aggregate")))||
        Part->Finish==TEXT("bough")||Part->Finish==TEXT("bark")||
        // A fallen mast can sweep the toe between ankle samples.
        // Cable segments already exchange their impulse in Deform.
        (Part->RoundShaft()&&Part->Finish!=TEXT("rubber"))||
        Part->FireEscape()||Part->CanopyFitting()||Part->FoldedCanvas()||LoosePlate(*Part)||LooseBar(*Part));
}

static double TreadPairMass(const FCreature& G,UPrimitiveComponent* Loose,V At,V Into,double* FreeInverse=nullptr)
{
    const double ContactKg=FStreet::PointMass(Loose->BodyInstance,At,Into);
    const double CoreKg=FStreet::PointMass(G.Body->BodyInstance,At,Into);
    const double LimbKg=FMath::Min(.25*G.PhysicalMass(),CoreKg);
    if(FreeInverse) *FreeInverse=LimbKg>0.?1./LimbKg-1./CoreKg:0.;
    return ContactKg*LimbKg/FMath::Max(UE_SMALL_NUMBER,ContactKg+LimbKg);
}

// The printed foot has no separate Chaos body. A turning fold already
// bearing on it can drive through the tread before the next pose. Resolve
// the contact at this boundary, before the next physics substep.
static void BraceFold(const FCreature& G,const FScan& Scan,int Leg,UPrimitiveComponent* Sheet,float Dt)
{
    auto* Floor=G.Pads[Leg].Support.Get();
    if(!Floor||Floor->IsSimulatingPhysics()||!Sheet->IsSimulatingPhysics()) return;
    const auto* Plant=G.Plants.FindByPredicate([&](const auto& Seat) {
        return Seat.Index==6+Leg&&Seat.Floor.Get()==Floor&&Seat.Normal.Z>.5;
    });
    if(!Plant) return;
    auto& Body=Sheet->BodyInstance;
    const auto& Actor=Body.GetPhysicsActor()->GetGameThreadAPI();
    const V Centre=Sheet->GetCenterOfMass();
    const V Velocity=Sheet->GetPhysicsLinearVelocity()+V(Actor.LinearImpulseVelocity());
    const V Spin=Sheet->GetPhysicsAngularVelocityInRadians()+V(Actor.AngularImpulseVelocity());
    if(Spin.IsNearlyZero()||Dt<=0.f) return;
    const auto* Options=GetDefault<UPhysicsSettings>();
    const int Steps=Options->bSubstepping&&Options->MaxSubstepDeltaTime>0.f?
        FMath::Min(Options->MaxSubsteps,FMath::CeilToInt32(double(Dt)/Options->MaxSubstepDeltaTime)):1;
    const double Step=double(Dt)/FMath::Max(1,Steps);
    const FQuat Back=FQuat::MakeFromRotationVector(-Spin*Step);
    const auto& SkinFrame=G.Hide->GetComponentTransform();
    double Closing=0.;
    V Point=V::ZeroVector,Normal=V::ZeroVector;
    VisitContactHulls(Body,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
        auto Test=[&](int Id) {
            // The nearest point on a rolled hem can be its side face.
            // Find the entering face on the path into the turning body.
            const V Printed=SkinFrame.TransformPosition(G.Pose[Id]);
            const V P=Frame.InverseTransformPosition(Printed);
            const V Q=Frame.InverseTransformPosition(Centre+Back.RotateVector(Printed-Centre-Velocity*Step));
            if(!Bounds.Intersect(FBox(P.ComponentMin(Q),P.ComponentMax(Q)))) return;
            const V Ray=Q-P;
            const double Length=Ray.Size();
            Chaos::FReal Entry;
            Chaos::FVec3 Local,Axis;
            int32 Face=INDEX_NONE;
            if(Length<=.0001||!Hull.Raycast(P,Ray/Length,Length,0.,Entry,Local,Axis,Face)||
               Entry<=0.||Entry>=Length) return;
            const V Out=Frame.TransformVectorNoScale(Axis);
            if((Out|Plant->Normal)>=0.) return;
            const V Touch=Frame.TransformPosition(Local);
            // Acquire only a hit in the next substep. This impulse
            // lasts until the next pad solve, so the remaining speed
            // can spend the free gap only once over that interval.
            const double Gap=FMath::Max(.0,((Printed-Touch)|Out)-FSkinPlane::Clearance);
            const double Rate=((Velocity+(Spin^(Touch-Centre)))|Out)-Gap/Dt;
            if(Rate>Closing) {Closing=Rate;Point=Touch;Normal=Out;}
        };
        for(int Id:Scan.Soles[Leg]) Test(Id);
        for(const auto& Fibre:Scan.Calves[Leg]) if(Fibre.Section<3&&Scan.P[Fibre.Vertex].Z>=.18) Test(Fibre.Vertex);
    });
    if(Closing<=0.) return;
    Closing-=FMath::Max(.0,G.Body->GetPhysicsLinearVelocityAtPoint(Point)|Normal);
    if(Closing<=0.) return;
    const V Impulse=Normal*(TreadPairMass(G,Sheet,Point,Normal)*Closing);
    Sheet->AddImpulseAtLocation(-Impulse,Point);
    G.Body->AddImpulseAtLocation(Impulse,Point);
}

static double AnkleGauge(const FCreature& G,V Home)
{
    return FMath::Clamp(.81*Home.Z,.054,.143)*G.FreeRadius();
}

// An ankle can miss a rail while the broad toe and wrist rotate through
// it. Sweep these as one patch, using the last published skin and the
// proposed pad pose. A hit redirects the ankle before either link is
// bound. No vertex stays pinned when the shoulder takes the next step.
static V CarryPad(const FStreet& Street,const FCreature& G,const FScan& Scan,int Leg,
                  const FTransform& Before,const FQuat& Rotation,V Sole,const FCollisionQueryParams& Probe,
                  const V* Socket,double Reach,const FQuat& Calf,bool Descending,FSoftTreads& Soft,
                  FStreet::FHeelStrike& PadBlow,const FHitResult& Bed,double Dt,bool Anchored,
                  const UPrimitiveComponent* HeelBlocker,const V& StoppedStroke)
{
    const auto& Basis=G.Hide->GetComponentTransform();
    const V Home=Scan.Pads[Leg];
    const V Ankle=Basis.TransformPosition(Sole);
    const V Pivot=Basis.TransformPosition(Sole+Rotation.RotateVector(Up*(.115-Home.Z)));
    TArray<V> Source,Target;
    const int Capacity=Scan.Soles[Leg].Num()+Scan.Calves[Leg].Num();
    Source.Reserve(Capacity);
    Target.Reserve(Capacity);
    FBox Path(ForceInit);
    double SoleFloor=DBL_MAX;
    auto Sample=[&](int Id,const FQuat& Joint) {
        Source.Add(Before.TransformPosition(G.Pose[Id]));
        // A planted footprint already bears load. Transport its
        // compressed shape with the joint. Restoring the bind
        // pose would push the calf into an approaching panel.
        const V LoadedPoint=Anchored?G.Pads[Leg].Joint.InverseTransformPositionNoScale(G.Pose[Id]):G.Rest[Id];
        Target.Add(Ankle+Basis.TransformVector(Joint.RotateVector(LoadedPoint-Home)));
        SoleFloor=FMath::Min(SoleFloor,Target.Last().Z);
        Path+=Source.Last();Path+=Target.Last();
    };
    for(int Id:Scan.Soles[Leg]) Sample(Id,Rotation);
    const FBox ToePath=Path;
    const double CrawlWidth=G.Squeeze?2.*AnkleGauge(G,Home):0.;
    // Include the thick base of the shin up to the end of the ankle
    // transition. The rest of the lower link bends with the elbow.
    const bool FoldedAnkle=G.Squeeze&&!Anchored;
    if(!G.Squeeze||!Anchored) for(const auto& Fibre:Scan.Calves[Leg]) if(Scan.P[Fibre.Vertex].Z>=.18) {
        if(Fibre.Section<3) Sample(Fibre.Vertex,Rotation);
        else if(Descending&&!Anchored&&!G.Squeeze) Sample(Fibre.Vertex,Calf);
    }
    // A fallen grate can clear the sole and still catch the shin.
    // Follow the centres of the same three anatomical bands. Leave
    // the softer skin around those centres to the final face sweep.
    V OldCore[3]={V::ZeroVector,V::ZeroVector,V::ZeroVector};
    V NewCore[3]={V::ZeroVector,V::ZeroVector,V::ZeroVector};
    V OldShin=V::ZeroVector;
    bool Sampled=false;
    auto SampleCore=[&]() {
        if(Sampled) return;
        int N[3]{};
        auto AddPoint=[&](int Section,int Id,const FQuat& Joint) {
            // The first two bands rotate with the ankle. Sweep those
            // centres from the same joint as the toe closure test. A
            // stretched print can unwind across a plate without the
            // joint crossing it. The upper shin bends independently.
            OldCore[Section]+=Section<2?G.Rest[Id]:G.Pose[Id];
            if(Section==2) OldShin+=G.Rest[Id];
            NewCore[Section]+=Joint.RotateVector(G.Rest[Id]-Home);
            ++N[Section];
        };
        for(int Id:Scan.Soles[Leg]) AddPoint(0,Id,Rotation);
        for(const auto& Fibre:Scan.Calves[Leg]) if(Scan.P[Fibre.Vertex].Z>=.18)
            AddPoint(Fibre.Section<3?1:2,Fibre.Vertex,Fibre.Section<3?Rotation:Calf);
        for(int k=0;k<3;++k) {
            if(!N[k]) {OldCore[k]=OldCore[0];NewCore[k]=NewCore[0];continue;}
            const V PriorBand=OldCore[k]/N[k];
            if(k==2) OldShin=Before.TransformPosition(G.Pads[Leg].Joint.TransformPositionNoScale(OldShin/N[k]));
            OldCore[k]=Before.TransformPosition(k<2?G.Pads[Leg].Joint.TransformPositionNoScale(PriorBand):PriorBand);
            NewCore[k]=Ankle+Basis.TransformVector(NewCore[k]/N[k]);
        }
        Sampled=true;
    };
    V Shift=V::ZeroVector;
    TArray<FOverlapResult> Surfaces;
    TArray<V> From,To;
    TArray<double> Travel;
    for(int Pass=0;Pass<4;++Pass) {
        // A falling member can reach the bent shin above every printed
        // toe. Include the same three strokes that HoldPad will test,
        // keeping the sole's own bounds for the toe impulse.
        FBox Search=Path;
        if(FoldedAnkle||(!G.Squeeze&&(Anchored||Descending))) {
            SampleCore();
            for(int k=0;k<3;++k) {Search+=OldCore[k];Search+=NewCore[k]+Shift;}
        }
        if(!Street.World->OverlapMultiByChannel(Surfaces,Search.GetCenter(),FQuat::Identity,ECC_Visibility,
            FCollisionShape::MakeBox(Search.GetExtent()),Probe)) break;
        const V Start=Shift;
        for(const auto& Hit:Surfaces) {
            auto* Object=Hit.GetComponent();
            if(!Hit.bBlockingHit||!Object||!Object->IsPhysicsCollisionEnabled()||
               Object==Street.Player.Body||Object==Street.Rival.Body||Object==Street.Scout.Body) continue;
            const FStreet::FReceiverPose* Moving=nullptr;
            const FCoachwork* Car=nullptr;
            bool Yielding=false,Shell=false,Timber=false,SweepToe=false,ToeOnly=false;
            bool PaidToe=false,FreeShaft=false;
            const bool FreePad=!Anchored&&!G.Pads[Leg].Support.IsValid();
            const auto* Fixture=Street.Parts.Find(Object);
            // A broad broken floor can catch a crawling pad on its
            // incoming face. Test the actual printed toes before
            // allowing the ankle to brace on the far side.
            bool CrawlWall=false,CrawlBeam=false;
            if(G.Squeeze&&Fixture&&Fixture->Kind==FPart::Loose) {
                // A cut owns its YZ outline. An uncut box can carry the
                // same face on any axis. Compare widths as in OrientMasonry
                // without rotating the cooked hull or its swept path.
                V Span=Fixture->Size;
                const int Corners=Fixture->Outline.Num();
                if(!Corners&&Span.X>FMath::Min(Span.Y,Span.Z)) Swap(Span.X,Span[Span.Y<Span.Z?1:2]);
                // An uncut column head can bear the paw on either of
                // two equally broad faces. Keep the thin-plate rule for cuts.
                const double FaceWidth=FMath::Min(Span.Y,Span.Z);
                CrawlWall=(Corners>=3||(!Corners&&Span.X>0.))&&FaceWidth>CrawlWidth&&
                    (FaceWidth>Span.X||(!Corners&&Fixture->BearsPad(G)))&&Fixture->Masonry();
                // A solid girder can stop the shin even when the sole
                // misses its end. A rolled shaft or cut sheet cannot
                // claim the full section of its bounding box.
                CrawlBeam=!Corners&&Span.X>=CrawlWidth&&Fixture->Finish==TEXT("iron")&&
                    !Fixture->RoundShaft()&&Fixture->BearsPad(G)&&Object!=Street.Held&&
                    Object!=G.Grip.Get()&&Object!=G.Pads[Leg].Support.Get();
            }
            // A moving sheet can redirect the crawling ankle. A loose
            // packet exchanges only the first closing toe impulse, never
            // the sheet's full-pad correction, even when it is crushed.
            // A chipped column leaves separate load-bearing sections. A
            // folded shin can catch a projecting shoulder above the sole.
            // Test the core and each surviving piece of facing separately.
            const bool CrawlPier=FoldedAnkle&&Fixture&&
                (Fixture->Kind==FPart::Column||Fixture->Kind==FPart::Pier||Fixture->Finish==TEXT("jacket"))&&
                Object!=G.Pads[Leg].Support.Get()&&!Object->IsSimulatingPhysics();
            // The cabinet keeps its separate trays. Torn canvas keeps
            // its three folds and can sweep the sole during a crawl.
            if(G.Squeeze&&!CrawlPier&&!(Fixture&&Fixture->Furnished())) {
                if(!Fixture) continue;
                // The folded foot still sweeps its sole. A cut can yield
                // to it or become load-bearing as the animal loses mass.
                // Leave the actual supporting cut to the planted reaction.
                if(Fixture->LooseCut()||Fixture->FoldedCanvas()) {
                    if(Object==Street.Held||Object==G.Grip.Get()||Object==G.Pads[Leg].Support.Get()) continue;
                } else if(Fixture->Kind!=FPart::Loose||
                    (!CrawlWall&&!CrawlBeam&&!LoosePlate(*Fixture)&&!Fixture->Product())) continue;
                if(!Object->IsSimulatingPhysics()) continue;
            }
            const bool Rooted=Fixture&&Fixture->Kind==FPart::Timber&&Fixture->Finish==TEXT("bark")&&
                !G.Pads[Leg].Support.IsValid();
            if(Object->IsSimulatingPhysics()) {
                Car=Street.Coachwork.Find(Object);
                Shell=Car||(Fixture&&Fixture->Furnished());
                // The ten moving bodies of a fallen person have no FPart.
                // Their narrow surfaces can pass between the tread probes
                // and the shin centre. Sweep the full pad in the bone frame.
                Timber=RollingTimber(Fixture);
                if(Timber&&(Object==Street.Held||G.Pads[Leg].Support.Get()==Object)) continue;
                Yielding=Fixture?Timber||(!Anchored&&Fixture->LooseCut()&&!Fixture->BearsPad(G)):Object->IsA<UCapsuleComponent>();
                const bool Bands=Fixture&&(CrawlBeam||Fixture->FireEscape()||Fixture->CanopyFitting()||Fixture->FoldedCanvas()||
                    // A fallen crown retains its trunk and several forks.
                    // Guide the shin against each real stem before the
                    // final surface solve, leaving gaps between them free.
                    ((Fixture->ShopSign()||LooseBar(*Fixture)||(Fixture->Kind==FPart::Loose&&Fixture->Finish==TEXT("bark")))&&
                     Object!=Street.Held&&G.Pads[Leg].Support.Get()!=Object));
                ToeOnly=!Shell&&!Yielding&&!Bands;
                // A tyre or side panel can intercept the printed toe
                // without taking a roof load. Keep the shell clearance
                // and share one contact across its convex members.
                // A free heel can wrap around a rolling offcut. Its
                // previous print then has no single supporting plane.
                // Keep the first closing point for the ankle solve.
                const bool MovingCut=FreePad&&Yielding&&Fixture&&Fixture->LooseCut();
                SweepToe=(Car||CrawlBeam||MovingCut||((Anchored||!Shell)&&!Yielding&&LooseTread(Fixture)))&&Object!=Street.Held&&
                    Object!=G.Grip.Get()&&G.Pads[Leg].Support.Get()!=Object;
                // The street can lift the deflected sole back into the
                // rolling cut. Keep that bearing through the remaining
                // geometry passes without paying a second reaction.
                PaidToe=SweepToe&&Soft.ContainsByPredicate([&](const auto& Seat){return Seat.Cut==Object;});
                FreeShaft=FreePad&&ToeOnly&&SweepToe&&Fixture&&Fixture->RoundShaft();
                if(PaidToe&&(Car||!Fixture->LooseCut())) SweepToe=false;
                if(ToeOnly&&!SweepToe&&!FreeShaft) continue;
                Moving=Street.RigidReceivers.Find(Object);
                if(!Moving||!Moving->Continuous||Moving->Step!=Street.Frame) {
                    // A panel recook replaces the old shape. Keep contact
                    // with the new shell without inventing its history.
                    if(!Shell) continue;
                    Moving=nullptr;
                    SweepToe=false;
                }
                if(!ToeOnly) SampleCore();
            }
            // Only a moving cut that reaches the printed skin can
            // disturb a planted heel. Ignore its own support and
            // the stationary objects inside the broad query.
            if(Anchored&&(!SweepToe||!Moving||Moving->Start.Equals(Moving->End))) continue;
            auto* Rigid=Object->GetBodyInstance(NAME_None,true,Hit.GetItemIndex());
            if(!Rigid) continue;
            bool Rail=FreePad&&Fixture&&Fixture->MountedRail();
            if(FreePad&&Object==Street.FrameTrim) {
                const auto* Owners=Street.Buildings.Find(Object);
                const int32* Owner=Owners?Owners->Find(Hit.GetItemIndex()):nullptr;
                Rail=Owner&&Street.Sites[*Owner].WindowRailSlot(Street.FrameTrim,Hit.GetItemIndex())!=INDEX_NONE;
            }
            const bool Post=!Moving&&!Shell&&!Rooted&&RoundPost(Object);
            const auto* PreviousPost=Post&&Street.SignalStep==Street.Frame?
                Street.SignalPrior.Find({Object,Hit.GetItemIndex()}):nullptr;
            FTransform PostFrame;
            if(PreviousPost&&!AttachmentFrame(Object,Hit.GetItemIndex(),PostFrame)) PreviousPost=nullptr;
            const int* Signal=Post?Street.SignalParts.Find({Object,Hit.GetItemIndex()}):nullptr;
            const bool Cable=Signal&&Street.Crossings[*Signal].Carries(Object,Hit.GetItemIndex());
            double FirstToe=1.;
            V ToeFrom=V::ZeroVector,ToeAt=V::ZeroVector;
            FSoftTread ToeLoad{};
            const V BeforeObject=Shift;
            // Clearing the top of a moving panel and bracing on the
            // road both spend the same available lateral stroke.
            const double Recovery=Moving?FMath::Min(Reach,G.PadSpeedLimit()*Dt):Reach;
            const bool BlockBed=ToeOnly&&!Anchored&&Bed.IsValidBlockingHit()&&Bed.ImpactNormal.Z>.5&&
                Bed.GetComponent()&&!Bed.GetComponent()->IsSimulatingPhysics();
            V DeflectingFace=V::ZeroVector;
            VisitContactShapes(*Rigid,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds,const auto& Shape) {
                const FBox Obstacle=Bounds.TransformBy(Frame);
                // The weight-bearing face on a loose cut rotates with it.
                FTransform Prior=Moving?Moving->Start:Frame;
                if(PreviousPost) {
                    // The live span is kinematic. Use the same old pose
                    // as the skin sweep, including changes in wire length.
                    Prior=FLimbMotion(*PreviousPost,PostFrame).Start;
                }
                if(!Moving&&!PreviousPost&&!Obstacle.Intersect(CrawlPier?Search:Path)) return;
                if(Car&&Moving) Prior.AddToTranslation(Prior.TransformVector(Up*TyreStep(*Rigid,*Car,Shape)));
                const FLimbMotion Track(Prior,Frame);
                if(Car&&Moving&&!Track.Swept(Bounds).Intersect(Path)) return;
                auto JointStart=[&](int j) {
                    const V BindPoint=Home+Rotation.UnrotateVector(Basis.InverseTransformPosition(Target[j])-Sole);
                    return Before.TransformPosition(G.Pads[Leg].Joint.TransformPositionNoScale(BindPoint));
                };
                int ClosingTip=INDEX_NONE;
                V ToeFace=V::ZeroVector;
                double Closed=0.;
                bool WholeSole=false,FreeBlock=false;
                // A broken bay has one convex member per sill or jamb.
                // A narrower member, including a retained sash, can take
                // a toe impulse but cannot tow the whole ankle.
                const bool CrawlPlate=CrawlWall&&(!Fixture->HasWindows()||Bounds.GetSize().GetMin()>=CrawlWidth);
                // The sole ray starts at the old printed skin and only
                // its goal moves with the correction. A calf-only pass
                // still needs the ordinary band solve and its clearance.
                // A falling lip can catch the folded ankle above the print.
                // Its core strokes are in Search even when the sole does
                // not reach the underside of a passing piece of floor.
                // A loose shelf can sweep the folded shin above the toes
                // even while the ankle is level. SampleCore already put
                // these three band strokes in the crawl search.
                const bool SweepShin=ToeOnly&&SweepToe&&((CrawlPlate&&!Anchored)||
                    ((FoldedAnkle||(!G.Squeeze&&(Anchored||(FreePad&&Descending))))&&Fixture&&LoosePlate(*Fixture)));
                const bool SweepCuff=FoldedAnkle&&(CrawlPlate||CrawlBeam);
                bool ShinHit=false,CuffHit=false;
                const FBox& PrintPath=SweepShin?Search:(Anchored||SweepCuff)?Path:ToePath;
                if(SweepToe&&Track.Swept(Bounds).Intersect(FBox(PrintPath.Min+Shift.ComponentMin(V::ZeroVector),
                                                                PrintPath.Max+Shift.ComponentMax(V::ZeroVector)))) {
                    // A small cut can cross the tip and miss all three
                    // bone centres. Intercept the first real heel point
                    // in the moving hull, never its infinite tangent.
                    const auto& Toes=Scan.Soles[Leg];
                    const int Prints=Anchored?Source.Num():Toes.Num();
                    // A mounting arm can hit first and take the impulse.
                    // A broad face on the same receiver can still block
                    // the heel later in this stroke. Test its own interval.
                    const V Size=Bounds.GetSize();
                    const double Width=2.*AnkleGauge(G,Home);
                    if(Car) WholeSole=false; // each tyre keeps its own finite footprint
                    else if(Fixture->Kind==FPart::Meat) WholeSole=Size.GetMin()>=Width;
                    else if(!Anchored&&!G.Squeeze&&ToeOnly&&Fixture->Outline.Num()>=3&&
                            Fixture->Masonry()&&!Fixture->HasWindows()&&Size.GetMin()>=Width) {
                        // A thick fragment can intercept a swinging print
                        // across its full ankle gauge, even between steps.
                        FreeBlock=WholeSole=true;
                    }
                    else if(CrawlPlate||CrawlBeam) WholeSole=true;
                    else if(LoosePlate(*Fixture))
                        WholeSole=FMath::Min(Fixture->Size.Y,Fixture->Size.Z)>=Width;
                    else if((Anchored&&Shell)||RigidDeck(*Fixture)||Fixture->FoldedCanvas()) {
                        // A broad fold or deck can stop the whole print.
                        // Test each cooked piece separately so an open
                        // bracket or the gap between folds stays clear.
                        const double FaceSpan=FMath::Min(Size.X,Size.Y);
                        WholeSole=Size.Z<FaceSpan&&FaceSpan>=Width;
                    } else if(Fixture->ShopSign()||(!Anchored&&LooseBar(*Fixture))) {
                        // The ankle can clear the end of a broad upright
                        // while the outer toe crosses it. Steer the free
                        // print on a real toe hit, as for a sign housing.
                        const double FaceSpan=FMath::Min(Size.X,Size.Z);
                        WholeSole=Size.Y<FaceSpan&&FaceSpan>=Width;
                    }
                    double FaceEnd=WholeSole?1.:FirstToe;
                    // The early gauge has already moved the free ankle out of
                    // this vehicle. Sweep its intended stroke for impulse only.
                    // Keep the corrected target for clearance and every other body.
                    const V Offered=Car&&!Anchored&&Object==HeelBlocker&&!Prior.Equals(Frame)?
                        StoppedStroke:V::ZeroVector;
                    const V PrintShift=Shift+Offered;
                    auto SweepPrint=[&](const V* Origin,const V* Goal,int Count,bool Core,int First=0) {
                        From.Reset(Count);To.Reset(Count);
                        for(int j=0;j<Count;++j) {
                            From.Add(Track.Start.InverseTransformPosition(Origin[j]));
                            To.Add(Track.End.InverseTransformPosition(Goal[j]+PrintShift));
                        }
                        FBox Relative(ForceInit);
                        double RingSq=0.;
                        const double Bend=Track.ChordBend(From,To,Relative,RingSq);
                        const int Segments=FMath::Max(1,FMath::CeilToInt(FMath::Sqrt(Bend/.16)));
                        const FBox Around=Bounds.ExpandBy(.125*Bend+.001);
                        FLimbMotion::FKnots Knots(&Track);
                        for(int j=First;j<Count;++j) {
                            if(!Around.Intersect(FBox(From[j].ComponentMin(To[j]),From[j].ComponentMax(To[j])))) continue;
                            const V Aim=Goal[j]+PrintShift;
                            V A=From[j];
                            for(int k=1;k<=Segments&&k-1<FaceEnd*Segments;++k) {
                                const double T=double(k)/Segments;
                                const V B=k==Segments?To[j]:Knots.Get(T).InverseTransformPosition(FMath::Lerp(Origin[j],Aim,T));
                                const V Ray=B-A;
                                const double Length=Ray.Size();
                                Chaos::FReal Entry;
                                Chaos::FVec3 Local,Normal;
                                int32 Face=INDEX_NONE;
                                if(Length>.0001&&Bounds.Intersect(FBox(A.ComponentMin(B),A.ComponentMax(B)))&&
                                   Hull.Raycast(A,Ray/Length,Length,0.,Entry,Local,Normal,Face)&&Entry>0.&&Entry<Length) {
                                    const double Fraction=(k-1+Entry/Length)/Segments;
                                    if(Fraction>=FaceEnd) break;
                                    const V Touch=Track.End.TransformPosition(Local);
                                    const V Delta=Touch-Track.Start.TransformPosition(Local);
                                    const V Into=-Track.End.TransformVectorNoScale(Normal);
                                    // Closing is shared motion of skin and joint.
                                    // A pose correction cannot kick the piece.
                                    if(Anchored&&(Delta|Into)>=0.) break;
                                    const V OldJoint=Core?(j==2?OldShin:OldCore[j]):Toes.IsValidIndex(j)?
                                        Before.TransformPosition(G.Pads[Leg].Joint.TransformPositionNoScale(G.Rest[Toes[j]])):JointStart(j);
                                    const double Closing=TreadClosure(OldJoint,Origin[j],Goal[j]+Offered,
                                        Basis.GetLocation()-Before.GetLocation(),Delta,Into,G.PadSpeedLimit()*Dt);
                                    if(Closing>0.&&((Aim-Origin[j]-Delta)|Into)>0.) {
                                        FaceEnd=Fraction;
                                        ClosingTip=j;
                                        if(Bend<.001) {
                                            ToeFace=Normal;
                                            Closed=((Local-To[j])|ToeFace)+FSkinPlane::Clearance;
                                        }
                                        // A yielding cut already receives the pad
                                        // reaction at its exposed surface below.
                                        if(Yielding||Fraction>=FirstToe) break;
                                        FirstToe=Fraction;
                                        ToeFrom=Origin[j];ToeAt=FMath::Lerp(Origin[j],Aim,Fraction);
                                        // Both bodies receive the reaction at the
                                        // crossing, before the edge sweeps beyond
                                        // the anchored foot in the rest of the tick.
                                        ToeLoad={Object,Anchored?ToeAt:Touch,Closing,-Into,false,Local};
                                    }
                                    break;
                                }
                                A=B;
                            }
                        }
                    };
                    SweepPrint(Source.GetData(),Target.GetData(),Prints,false);
                    // An upright shard can pass above the entire print
                    // and still cross the shin. Require a real closing
                    // hit before guiding the joint. The sole and the shin
                    // share the first impulse on this piece.
                    if(SweepShin&&ClosingTip==INDEX_NONE) {
                        SampleCore();
                        SweepPrint(OldCore,NewCore,3,true);
                        if(ClosingTip!=INDEX_NONE) {
                            // A braced foot already has a seat. Pass the
                            // closing impulse out of the shape read below
                            // without towing the print along with a shard.
                            if(Anchored) return;
                            ShinHit=true;
                            WholeSole=false;
                        }
                    }
                    // A broad steel panel can miss the toes and all three
                    // centres just like a girder. Only try the cuff on a
                    // face wide enough to stop the whole folded print.
                    const bool MetalSheet=FoldedAnkle&&SweepShin&&WholeSole&&Fixture->BulkDensity>0.&&!Fixture->Glazing();
                    if((SweepCuff||MetalSheet)&&ClosingTip==INDEX_NONE&&Source.Num()>Prints) {
                        SweepPrint(Source.GetData(),Target.GetData(),Source.Num(),false,Prints);
                        CuffHit=ClosingTip!=INDEX_NONE;
                    }
                    if(Street.CoverRun&&Street.Review&&!Street.Stress&& &G==&Street.Player&&
                       Street.Frame>=49&&Prints>0&&Fixture&&Fixture->Kind==FPart::Loose&&Fixture->Masonry()&&!G.Squeeze) {
                        // Diagnostic only. Try the same moving-face seat on a private copy.
                        // No secondary floor trace under the shape lock. Report the signed
                        // bed and reach margins before either outer correction.
                        FSkinPlane TrialSeat,TrialCheck;
                        int TrialDeep=0;
                        TArray<double> TrialTravel;
                        const double TrialCm=Track.HoldPad(Hull,Bounds,From,To,TrialSeat,TrialDeep,TrialTravel,
                                                           FSkinPlane::Clearance,ClosingTip);
                        const V TrialAxis=TrialCm>.0?Frame.TransformVectorNoScale(TrialSeat.Normal):V::ZeroVector;
                        const V TrialStep=TrialAxis.Z<.0&&SoleFloor+Shift.Z>=Obstacle.Max.Z?
                            FSkinPlane{TrialAxis,TrialCm}.Restore(V::ZeroVector,Up,TrialCm,Recovery*Recovery):TrialAxis*TrialCm;
                        const V TrialGoal=Ankle+Shift+TrialStep;
                        const double TrialBed=Bed.IsValidBlockingHit()?
                            ((TrialGoal-Bed.ImpactPoint)|Bed.ImpactNormal)-Home.Z*Basis.GetScale3D().Z:0.;
                        auto TrialTo=To;
                        const V TrialLocal=Frame.InverseTransformVectorNoScale(TrialStep);
                        double TrialStart=DBL_MAX,TrialEnd=DBL_MAX,TrialAfter=DBL_MAX;
                        Chaos::FVec3 TrialN;
                        FBox TrialArm(ForceInit);
                        for(int q=0;q<Prints;++q) {
                            TrialArm+=JointStart(q);TrialArm+=Target[q]+Shift;
                            TrialTo[q]+=TrialLocal;
                            TrialStart=FMath::Min(TrialStart,double(Hull.PhiWithNormal(From[q],TrialN)));
                            TrialEnd=FMath::Min(TrialEnd,double(Hull.PhiWithNormal(To[q],TrialN)));
                            TrialAfter=FMath::Min(TrialAfter,double(Hull.PhiWithNormal(TrialTo[q],TrialN)));
                        }
                        const bool TrialHeld=TrialCm>=.01&&Track.Hold(Hull,Bounds,From,TrialTo,TrialCheck,{},{},0.);
                        UE_LOG(LogTemp,Display,TEXT("Paw seat %d leg %d pass %d %s anchored %d toeonly %d plate %d width %.2f span %s joint %d tip %d t %.4f pay %.3f step %s need %.3f stroke %.3f gap %.3f -> %.3f after %.3f held %d socket %d room %.3f bed %d floor %.3f"),
                            Street.Frame-48,Leg,Pass,*Object->GetName(),int(Anchored),int(ToeOnly),int(WholeSole),Width,
                            *Fixture->Size.ToCompactString(),int(Track.Swept(Bounds).ExpandBy(FSkinPlane::Clearance).Intersect(TrialArm)),
                            ClosingTip,FaceEnd,ToeLoad.Blocked,*TrialStep.ToCompactString(),TrialCm,Recovery,
                            TrialStart,TrialEnd,TrialAfter,int(TrialHeld),int(Socket!=nullptr),
                            Socket?Reach-V::Dist(TrialGoal,*Socket):0.,int(Bed.IsValidBlockingHit()),TrialBed);
                    }
                }
                // A sole crossing a broad sheet cannot have individual
                // skin points on opposite sides. Reuse the printed heel
                // sweep only on a real closing hit on this finite hull.
                // A chip smaller than the joint can still take an impulse.
                WholeSole&=ClosingTip!=INDEX_NONE;
                if(WholeSole&&!Anchored) {
                    // A stretched digit can strike the edge as it unwinds.
                    // Keep the paid hit and the skin sweep. Don't tow the
                    // ankle to the other side if the entire rigid print
                    // clears the receiver's full translation and turn.
                    const FBox MovingFace=Track.Swept(Bounds).ExpandBy(FSkinPlane::Clearance);
                    FBox JointStroke(ForceInit);
                    for(int j=0;j<To.Num();++j) {
                        JointStroke+=JointStart(j);
                        JointStroke+=Target[j]+Shift;
                        if(MovingFace.Intersect(JointStroke)) break;
                    }
                    WholeSole=MovingFace.Intersect(JointStroke);
                }
                if((ToeOnly||Anchored)&&!WholeSole&&!ShinHit&&!FreeShaft) return;
                if(Post||Rooted) {
                    // Redirect the core first. The ordinary full sole
                    // sweep checks the result against the shaft and
                    // each separate hull of its support casting.
                    const V Earlier=Before.TransformPosition(G.Pads[Leg].Joint.TransformPositionNoScale(Home));
                    const V Enter=Prior.InverseTransformPosition(Earlier),Offer=Frame.InverseTransformPosition(Ankle+Shift);
                    const V Chest=Frame.InverseTransformPosition(G.Pos());
                    const double Width=AnkleGauge(G,Home);
                    const V Turn=Rooted?GuideBark(Hull,Bounds,*Fixture,Enter,Offer,Chest,Width):
                        GuideAnkle(Bounds,Enter,Offer,Chest,Width);
                    if(!Turn.IsNearlyZero()) {
                        Shift+=Frame.TransformVectorNoScale(Turn);
                        for(const V& At:Target) Path+=At+Shift;
                    }
                }
                bool Shorten=false;
                if(FreeShaft) {
                    // A fallen mast can enter the joint between printed toes.
                    // Keep the toe impulse, but seat the free ankle on its
                    // incoming side only when the actual hull contains it.
                    const V Aim=Frame.InverseTransformPosition(Ankle+Shift);
                    Chaos::FVec3 Gauge;
                    if(!Bounds.IsInside(Aim)||Hull.PhiWithNormal(Aim,Gauge)>=0.) return;
                    From.Reset();To.Reset();
                    const V Earlier=Before.TransformPosition(G.Pads[Leg].Joint.TransformPositionNoScale(Home));
                    From.Add(Prior.InverseTransformPosition(Earlier));
                    To.Add(Aim);
                } else if(!WholeSole) {
                    const V Centre=Frame.InverseTransformPosition(Pivot+Shift);
                    Chaos::FVec3 Out;
                    const double Gap=Hull.PhiWithNormal(Centre,Out);
                    From.Reset(Source.Num());To.Reset(Source.Num());
                    // A vehicle or loose fixture can intercept the outside
                    // of a heel while every bone centre clears. Deflect the
                    // joint first, before compressing the softer surface.
                    const bool Bands=CrawlPier||(Moving&&!Yielding&&!Shell);
                    const int Samples=Bands?3:FoldedAnkle?Scan.Soles[Leg].Num():Source.Num();
                    // Use the joint stroke for every tray on that case.
                    // Deform still sweeps the published skin.
                    const bool Returning=FoldedAnkle&&Object==HeelBlocker&&(!Moving||Shell);
                    for(int j=0;j<Samples;++j) {
                        From.Add(Prior.InverseTransformPosition(Bands?OldCore[j]:Returning?JointStart(j):Source[j]));
                        To.Add(Frame.InverseTransformPosition((Bands?NewCore[j]:Target[j])+Shift));
                    }
                    // A planted foot can compress against a shared
                    // face. When a free paw spans both sides of a
                    // thin edge, sweep the whole print round the lip
                    // before letting it flatten onto the ankle's face.
                    bool Compress=!Bands&&!Rooted&&!Rail&&(!Moving||Shell);
                    if(Compress&&FreePad&&!Moving&&!PreviousPost&&(Gap>.31||FoldedAnkle)) {
                        const V Size=Bounds.GetSize();
                        const int Thin=Size.X==Size.GetMin()?0:Size.Y==Size.GetMin()?1:2;
                        const FBox Print(From.GetData(),From.Num());
                        Compress=Print.Min[Thin]>=Bounds.Min[Thin]||Print.Max[Thin]<=Bounds.Max[Thin];
                        Shorten=Compress&&FoldedAnkle&&!Cable&&!Socket&&Shift.IsZero()&&Gap<=.31;
                    }
                    if(Compress&&Gap>.31) for(V& Goal:To) Goal+=Out*FMath::Max(.0,.31-Gap-((Goal-Centre)|Out));
                }
                FSkinPlane Wall;
                double Push=0.;
                int Deepest=0;
                if(Moving||PreviousPost||CrawlPier) {
                    // Seat the joint on the actual cut. The subsequent
                    // skin sweep adds the surface clearance once.
                    const double Gap=Yielding?0.:FSkinPlane::Clearance+(FreeShaft?AnkleGauge(G,Home):0.);
                    Push=Track.HoldPad(Hull,Bounds,From,To,Wall,Deepest,Travel,Gap,(WholeSole||ShinHit)?ClosingTip:INDEX_NONE);
                } else {
                    if(!HoldSkinPatch(Hull,Bounds,From,To,Wall,Rooted?0.:FSkinPlane::Clearance)) return;
                    for(int j=0;j<To.Num();++j) {
                        const double Depth=Wall.Height-(To[j]|Wall.Normal);
                        if(Depth>Push) {Push=Depth;Deepest=j;}
                    }
                }
                if(Push<.01) return;
                if(FreeBlock&&FMath::Abs(Wall.Normal.X)>=Wall.Normal.GetAbs().GetMax()) {
                    // A broad cut can first touch the bevel, then sweep
                    // its flat face under the same toe. Keep the cooked
                    // normal, but leave room for that face if the whole
                    // print started on its near side.
                    const double Side=FMath::Sign(Wall.Normal.X);
                    const double Limit=Side>0.?Bounds.Max.X:-Bounds.Min.X;
                    double StartGap=DBL_MAX,EndGap=DBL_MAX;
                    for(const V& P:From) StartGap=FMath::Min(StartGap,Side*P.X-Limit);
                    for(const V& P:To) EndGap=FMath::Min(EndGap,Side*P.X-Limit);
                    if(StartGap>=0.) {
                        const double Extra=(FMath::Min(StartGap,FSkinPlane::Clearance)-EndGap)/FMath::Abs(Wall.Normal.X);
                        if(Extra<=Recovery) Push=FMath::Max(Push,Extra);
                    }
                }
                // A finite tilted edge can end between the shin and the
                // toe. The plane of the entire pad then carries both
                // along empty space. Try bracing at the actual first hit.
                if(WholeSole&&Closed>0.&&Bed.IsValidBlockingHit()) {
                    const V Ground=Frame.InverseTransformVectorNoScale(Bed.ImpactNormal);
                    const V Slide=V::VectorPlaneProject(ToeFace,Ground);
                    const V Along=V::VectorPlaneProject(Wall.Normal,Ground);
                    const bool Braced=Anchored&&(ToeFace|Ground)<0.&&(Wall.Normal|Ground)<0.&&
                        Slide.SizeSquared()>1.e-6&&Closed*Along.Size()<Push*Slide.Size();
                    // A descending toe can stop on the deck itself. The
                    // separating plane for the entire print may instead
                    // retract it past the rim, even when lifting costs less.
                    const bool Landing=!Anchored&&Descending&&!G.Squeeze&&Closed<Push&&Fixture&&
                        RigidDeck(*Fixture)&&G.Pads[Leg].Support.Get()==Bed.GetComponent()&&
                        Frame.TransformVectorNoScale(ToeFace).Z>=.54;
                    if(Braced||Landing) {
                        const V Carry=Braced?Slide*(Closed/Slide.SizeSquared()):ToeFace*Closed;
                        // Check every printed point through the shortened
                        // stroke before accepting the smaller correction.
                        bool Clear=true;
                        for(int j=0;j<From.Num();++j) {
                            const V Ray=To[j]+Carry-From[j];
                            const double Length=Ray.Size();
                            Chaos::FReal T;
                            Chaos::FVec3 Local,Normal;
                            int32 Face=INDEX_NONE;
                            if(Length>.0001&&Hull.Raycast(From[j],Ray/Length,Length,0.,T,Local,Normal,Face)&&
                               (Landing||T>0.)&&T<Length) {
                                Clear=false;
                                break;
                            }
                        }
                        if(Clear) {Wall.Normal=ToeFace;Push=Closed;}
                    }
                }
                // A toe can clear the end of a fixed rim while the other
                // hits its front. If a single tangent would fling the
                // ankle sideways, shorten its stroke on the incoming face.
                if(Shorten) {
                    const V Earlier=Before.TransformPosition(G.Pads[Leg].Joint.TransformPositionNoScale(Home));
                    const V Step=Frame.InverseTransformVectorNoScale(Ankle-Earlier);
                    const double Budget=G.PadSpeedLimit()*Dt*G.FreeRadius()/G.Radius();
                    if((Step+Wall.Normal*Push).SizeSquared()>FMath::Max(Step.SizeSquared(),Budget*Budget)) {
                        const V Heel=Frame.InverseTransformPosition(Pivot)-Step;
                        Chaos::FVec3 Cap;
                        const double Room=Hull.PhiWithNormal(Heel,Cap);
                        const double Closing=-(Step|Cap);
                        if(Room>.31&&Closing>.0) {
                            const double Seat=(Heel|Cap)-Room+FSkinPlane::Clearance;
                            const FBox Margin=Bounds.ExpandBy(FSkinPlane::Clearance);
                            double Stop=0.;
                            for(int j=0;j<From.Num();++j) {
                                if((From[j]|Cap)<Seat) {Stop=DBL_MAX;break;}
                                // Include the entire stroke in this bound.
                                // A toe already beyond the rim can uncurl.
                                FBox TravelBox(From[j],From[j]);
                                TravelBox+=To[j];TravelBox+=To[j]-Step;
                                if(TravelBox.Intersect(Margin)) Stop=FMath::Max(Stop,Seat-(To[j]|Cap));
                            }
                            if(Stop>0.&&Stop<=Closing&&Room-Closing+Stop>.31) {
                                Wall.Normal=-Step.GetSafeNormal();
                                Push=Step.Size()*(Stop/Closing);
                            }
                        }
                    }
                }
                const V Axis=Frame.TransformVectorNoScale(Wall.Normal);
                if(Rooted||Cable||Rail) {
                    // A point can go furthest past the tangent but miss
                    // the fork entirely. Sweep actual material trajectories
                    // through this finite hull, even if both ends are clear.
                    const int Count=Rail?FMath::Min(Scan.Soles[Leg].Num(),To.Num()):To.Num();
                    for(int j=0;j<Count;++j) {
                        const V Aim=Shift.IsZero()?To[j]:Frame.InverseTransformPosition(Target[j]);
                        if((Aim|Wall.Normal)>=Wall.Height) continue;
                        const V Ray=Aim-From[j];
                        const double Length=Ray.Size();
                        if(Length<=FMath::Max(.0001,PadBlow.Depth)) continue;
                        Chaos::FReal Entry;
                        Chaos::FVec3 CutAt,CutNormal;
                        int32 CutFace=INDEX_NONE;
                        if(!Hull.Raycast(From[j],Ray/Length,Length,0.,Entry,CutAt,CutNormal,CutFace)||
                           Entry<=0.||Entry>=Length) continue;
                        const double Against=(CutAt-Aim)|CutNormal;
                        if(Against<=PadBlow.Depth) continue;
                        const V Earlier=JointStart(j);
                        const double Closing=(Prior.InverseTransformPosition(Earlier)-Aim)|CutNormal;
                        const double Blocked=FMath::Min(Against,Closing);
                        // One payment per pad across all branches and IK
                        // passes. The later world ray still checks shielding.
                        if(Blocked>PadBlow.Depth) PadBlow={Object,Source[j],Earlier,Target[j],Blocked,Hit.GetItemIndex()};
                    }
                } else if(Yielding) {
                    // Record the intercepted stroke before the IK removes
                    // it. Rechecking the same cut must not add another load.
                    auto* Press=Soft.FindByPredicate([&](const auto& Seat){return Seat.Cut==Object;});
                    double Stroke=Push;
                    if(Timber) {
                        // Compare the same point on the moving pad and the
                        // last skin in the turning log's frame. Restoring a
                        // compressed heel cannot drive receding timber.
                        const V OldPad=Prior.InverseTransformPosition(JointStart(Deepest));
                        Stroke=FMath::Min3(Push,(From[Deepest]-To[Deepest])|Wall.Normal,(OldPad-To[Deepest])|Wall.Normal);
                        if(Stroke<=0.) return;
                    }
                    if(!Press||Stroke>Press->Blocked) {
                        V First=To[Deepest];
                        First+=Wall.Normal*Push;
                        Chaos::FVec3 SurfaceNormal;
                        const double Distance=Hull.PhiWithNormal(First,SurfaceNormal);
                        V Touch=Frame.TransformPosition(First-SurfaceNormal*Distance);
                        // A tangent may bridge two lobes. Put the reaction
                        // on the nearer exposed lobe of the actual cut.
                        // Never pull a compressed cut up to the plane.
                        auto* CutSkin=Cast<Skin>(Object);
                        const auto* Section=CutSkin?CutSkin->GetProcMeshSection(0):nullptr;
                        bool Exposed=false;
                        if(Section) {
                            double Nearest=DBL_MAX;
                            const auto ToBody=CutSkin->GetComponentTransform().GetRelativeTransform(Frame);
                            for(const auto& Vertex:Section->ProcVertexBuffer) {
                                const V P=ToBody.TransformPosition(Vertex.Position);
                                if(FMath::Abs((P|Wall.Normal)-Wall.Height)>FSkinPlane::Clearance*.5) continue;
                                const double D2=V::DistSquared(P,First);
                                if(D2>=Nearest) continue;
                                Nearest=D2;
                                Exposed=true;
                                Touch=Frame.TransformPosition(P);
                            }
                        }
                        // Use the exposed point's travel through the turn.
                        // A withdrawing pad cannot pull a cut back with it.
                        if((Fixture&&Fixture->LooseCut())||Object->IsA<UCapsuleComponent>()) {
                            const V Travelled=Touch-Prior.TransformPosition(Frame.InverseTransformPosition(Touch));
                            const double Closing=TreadClosure(JointStart(Deepest),Source[Deepest],Target[Deepest],
                                Basis.GetLocation()-Before.GetLocation(),Travelled,-Axis,G.PadSpeedLimit()*Dt);
                            Stroke=FMath::Min(Stroke,Closing);
                        }
                        if(Stroke>0.&&(!Press||Stroke>Press->Blocked)) {
                            if(!Press) Soft.Add({Object,Touch,Stroke,Axis,Exposed});
                            else *Press={Object,Touch,Stroke,Axis,Exposed};
                        }
                    }
                }
                // The whole arriving foot clears the top of this
                // ledge. A diagonal tangent on its lower corner can
                // cancel that lift and leave the heel hooked beneath
                // the lip. Pay the same normal clearance horizontally
                // when the leg can withdraw that far, then step over.
                const bool Over=Axis.Z<.0&&SoleFloor+Shift.Z>=Obstacle.Max.Z;
                const FSkinPlane Block{Axis,Push};
                V Retreat=Over?Block.Restore(V::ZeroVector,Up,Push,Recovery*Recovery):Axis*Push;
                // The loose folds share one ankle stroke. Keep the full
                // impact at the toe and let the soft surface take the rest.
                if(Moving&&Fixture&&Fixture->FoldedCanvas()&&!Anchored&&!Retreat.IsNearlyZero()) {
                    const V Along=Retreat.GetSafeNormal();
                    Retreat=Along*FLimbMotion::WireTravel(Shift,Along,Recovery,Retreat.Size());
                    if(Retreat.IsNearlyZero()) return;
                }
                // A tray can slide the print along its bed within this
                // stroke. A longer sweep still pays the first toe hit.
                if(Anchored&&Shell&&(Shift+Retreat).SizeSquared()>Recovery*Recovery) return;
                if(FreeBlock||ShinHit||CuffHit||FreeShaft) {
                    // Before rejecting a downward shove, try the nearest
                    // point on the fixed bed along the fragment's tangent.
                    // A vertical pin has no tangent that can pay both.
                    if(Bed.IsValidBlockingHit()&&(Retreat|Bed.ImpactNormal)<0.) {
                        const FSkinPlane BedPlane{Bed.ImpactNormal,
                            ((Bed.ImpactPoint-Ankle-Shift)|Bed.ImpactNormal)+Home.Z*Basis.GetScale3D().Z};
                        if((Retreat|BedPlane.Normal)<BedPlane.Height) {
                            if(!BlockBed) return;
                            const V Lift=BedPlane.Restore(Retreat,Axis,BedPlane.Height,Recovery*Recovery);
                            if((Lift|Axis)<-.0001) return;
                            Retreat+=Lift;
                        }
                    }
                    // A turning fragment can demand a long sweep for a
                    // single toe. Accept only a reachable, clear print.
                    // The original toe impulse and skin sweep still apply.
                    const V Seat=Ankle+Shift+Retreat;
                    if((Shift+Retreat).SizeSquared()>Recovery*Recovery||
                       (Socket&&V::DistSquared(Seat,*Socket)>Reach*Reach)) return;
                    const V MovePrint=Frame.InverseTransformVectorNoScale(Retreat);
                    Chaos::FVec3 Outside;
                    for(int j=0;j<To.Num();++j) {
                        To[j]+=MovePrint;
                        if((Bounds.IsInside(From[j])&&Hull.PhiWithNormal(From[j],Outside)<0.)||
                           (Bounds.IsInside(To[j])&&Hull.PhiWithNormal(To[j],Outside)<0.)) return;
                    }
                    FSkinPlane Again;
                    if(Track.Hold(Hull,Bounds,From,To,Again,{},{},0.)) return;
                }
                if(Moving&&Street.TitanRun&& &G==&Street.Player)
                    UE_LOG(LogTemp,Display,TEXT("Loose tread %d leg %d pass %d %s from %s to %s shift %s"),
                        Street.Frame-48,Leg,Pass,*Object->GetName(),*OldCore[0].ToCompactString(),
                        *(NewCore[0]+Shift).ToCompactString(),*Retreat.ToCompactString());
                if(Over&&Street.ControlRun&& &G==&Street.Player&&!Retreat.Equals(Axis*Push,.01))
                    UE_LOG(LogTemp,Display,TEXT("Pad lift %d leg %d from %s to %s"),
                        Street.Frame-48,Leg,*(Axis*Push).ToCompactString(),*Retreat.ToCompactString());
                DeflectingFace=Axis;
                Shift+=Retreat;
                if(Socket) {
                    // Once the girdle has reached its limit, moving
                    // the ankle radially back to the reach sphere can
                    // drive it back through the obstacle. Slide within
                    // the disc where that sphere meets the contact plane.
                    const V Arm=Ankle+Shift-*Socket;
                    const double Radius=FMath::Clamp(Arm|Axis,-Reach,Reach);
                    const double Room=FMath::Sqrt(FMath::Max(.0,Reach*Reach-Radius*Radius));
                    Shift=*Socket-Ankle+Axis*Radius+V::VectorPlaneProject(Arm,Axis).GetClampedToMaxSize(Room);
                }
                for(const V& At:Target) Path+=At+Shift;
            });
            // Check shielding outside the receiver lock. Multiple hulls,
            // passes and reach corrections pay only one impulse per foot.
            if(!PaidToe&&ToeLoad.Cut&&!Street.Trace(ToeFrom,ToeAt,0,G.Body,Object).bBlockingHit)
                Soft.Add(ToeLoad);
            // The bed trace must run outside the receiver read lock.
            if(!DeflectingFace.IsZero()&&Shift.Z<BeforeObject.Z) {
                const V Bottom=Ankle+BeforeObject-Bed.ImpactNormal*(Home.Z*Basis.GetScale3D().Z);
                // A falling object can drive the ankle faster than the
                // muscles can follow. Only the extra slide to get clear
                // of a pin is restricted by the available foot stroke.
                const V Advance=Moving&&!Anchored?
                    Ankle+BeforeObject-Before.TransformPosition(G.Pads[Leg].Joint.TransformPositionNoScale(Home)):V::ZeroVector;
                const V Braced=BeforeObject+BraceTread(Bed,Bottom,Shift-BeforeObject,DeflectingFace,Recovery,Advance);
                if(!Braced.Equals(Shift,1.e-6)) {
                    Shift=Braced;
                    for(const V& At:Target) Path+=At+Shift;
                }
            }
        }
        if(Shift.Equals(Start,.01)) break;
    }
    return Shift;
}

// A fallen top tray swept through the braced forepaw. Keep the
// published cuff fixed on the deck and move only the receiver.
static bool CheckTrayCarry(FStreet& Rig,V Base,bool Pair)
{
    const auto& Brute=Rig.LoadScan(TEXT("brute"))[0];
    if(!Brute.Soles[0].Contains(203)||!Brute.Index.IsValidIndex(3*1823+2)) return false;
    if(Pair&&(!Brute.Index.IsValidIndex(3*1826+2)||Brute.Index[3*1826+1]!=Brute.Index[3*1823+1]||
        Brute.Index[3*1826+2]!=Brute.Index[3*1823])) return false;
    const Rot Before(-87.439372,172.591784,-3.032011),After(-88.355275,169.720388,.037247);
    const V Travel(6.340143,-9.459326,-2.228445);
    const V Ankle=Base+V(1720.24,1124.15,14.55)-V(1876.804339,1302.071551,76.904002);
    const V Local[]={V(52.31,207.96,109.78),V(55.30,206.22,109.78),V(55.45,206.22,109.78),V(53.35,198.66,109.78)};
    const int Corner[][3]={{0,1,2},{3,1,0}};
    FCreature Foot;
    Foot.Body=Rig.Player.Body;
    Foot.Hide=Rig.Player.Hide;
    Foot.Mass=100.f;
    const auto Original=Foot.Hide->GetComponentTransform();
    const float Radius=Foot.Body->GetUnscaledSphereRadius();
    Foot.Body->SetSphereRadius(Foot.FreeRadius());
    const double Scale=Foot.FreeRadius();
    FScan Print;
    const V Home=Print.Pads[0]=Brute.Pads[0];
    const FQuat Facing=Rot(0.,87.,0.).Quaternion();
    const FTransform Basis(Facing,Ankle-Facing.RotateVector(Home*Scale),V(Scale));
    Foot.Hide->SetWorldTransform(Basis);
    auto* Deck=Rig.PrepareShape(TEXT("Cube"),TEXT("cement"),Ankle-Up*10.55,V(240.,240.,10.),Rot::ZeroRotator);
    Rig.Solid(Deck,false);
    const auto Bed=Rig.Trace(Ankle,Ankle-Up*12.,0.,Foot.Body);
    auto& Pad=Foot.Pads[0];
    Pad.Joint=FTransform::Identity;
    Pad.Support=Deck;
    Pad.Instance=Bed.Item;
    Pad.Local=Deck->GetComponentTransform().InverseTransformPosition(Ankle);
    Foot.Plants.Add({Deck,Bed.ImpactPoint,Bed.ImpactNormal,6,Bed.Item});
    Foot.SupportMask=1<<6;
    // Face 1826 shares two loaded vertices with 1823. Its fourth
    // corner lies inside the span of the tray, below its underside.
    V Toe=Basis.TransformPosition(Brute.P[203]);
    Toe.Z=Bed.ImpactPoint.Z+FSkinPlane::Clearance;
    Print.Soles[0].Add(0);
    Print.P.Add(Brute.P[203]);
    Foot.Pose.Add(Basis.InverseTransformPosition(Toe));
    bool Valid=Bed.IsValidBlockingHit()&&Bed.GetComponent()==Deck&&Bed.ImpactNormal.Z>.999;
    for(int i=0;i<3+int(Pair);++i) {
        const int Id=Brute.Index[i==3?3*1826:3*1823+i];
        const auto* Band=Brute.Calves[0].FindByPredicate([&](const auto& K){return K.Vertex==Id;});
        if(!Band||Band->Section>=3) {Valid=false;break;}
        Print.P.Add(Brute.P[Id]);
        Print.Calves[0].Add(*Band);
        Print.Calves[0].Last().Vertex=i+1;
        Foot.Pose.Add(Basis.InverseTransformPosition(Base+Before.RotateVector(Local[i])));
    }
    Foot.Rest=Print.P;
    const double Budget=Foot.PadSpeedLimit()/24.;
    if(Valid) for(int Lane:{1,0,-1}) {
        ++Rig.Frame;
        FPart Rack;
        Rack.Kind=FPart::Loose;Rack.Finish=TEXT("display");
        Rack.Size=V(75.,412.,223.);Rack.Center=Base;Rack.Angle=Before;
        auto* Piece=Rig.Add(Rack);
        Rig.CaptureRelease(MakeArrayView(&Piece,1));
        Piece->SetWorldLocationAndRotation(Base+Travel*Lane,Lane>0?After:Before,false,nullptr,ETeleportType::TeleportPhysics);
        Rig.ReadReceivers();
        const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
        const FLimbMotion Motion(Track.Start,Track.End);
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Shift=CarryPad(Rig,Foot,Print,0,Basis,FQuat::Identity,Home,FCollisionQueryParams(),
            nullptr,Scale,FQuat::Identity,false,Touch,Blow,Bed,1./24.,true,nullptr,V::ZeroVector);
        // Sliding past the end clears only 1823. The same stroke
        // along the deck away from the underside can clear both.
        const V Side=Flat(Track.End.TransformVectorNoScale(V(0.,8.7,0.)));
        const V Known=Pair?Flat(Track.End.TransformVectorNoScale(V(0.,0.,-9.67))):Side;
        double Raw[2]{},SideCut=0.,Held=0.,Proof=0.,Ends=0.,Tip=DBL_MAX;
        VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform&,const FBox&) {
            for(int j=0;j<=96;++j) {
                const double T=j/96.;
                const auto Frame=Motion.At(T);
                for(int Face=0;Face<=int(Pair);++Face) {
                    auto Depth=[&](V Step) {
                        V Tri[3],Point;
                        for(int i=0;i<3;++i)
                            Tri[i]=Frame.InverseTransformPosition(Base+Before.RotateVector(Local[Corner[Face][i]])+Step*T);
                        return ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,0.);
                    };
                    const double Cut=Depth(V::ZeroVector);
                    if(!j||j==96) Ends=FMath::Max(Ends,Cut);
                    Raw[Face]=FMath::Max(Raw[Face],Cut);
                    Held=FMath::Max(Held,Depth(Shift));
                    if(Lane>0) {
                        Proof=FMath::Max(Proof,Depth(Known));
                        if(Face==1) SideCut=FMath::Max(SideCut,Depth(Side));
                    }
                }
                Chaos::FVec3 Normal;
                Tip=FMath::Min(Tip,double(Hull.PhiWithNormal(Frame.InverseTransformPosition(Toe+Shift*T),Normal)));
            }
        });
        const auto Seat=Rig.Trace(Ankle+Shift,Ankle+Shift-Up*12.,0.,Foot.Body);
        const double Paid=Touch.IsEmpty()?0.:Touch[0].Blocked;
        const bool Routed=LooseTread(&Rig.Parts.FindChecked(Piece))&&
            Piece->Bounds.GetBox().ComputeSquaredDistanceToPoint(Ankle)<=FMath::Square(.58*Scale);
        UE_LOG(LogTemp,Display,TEXT("Tray carry lane %d routed %d ends %.4f raw %.4f proof %.4f held %.4f toe %.3f step %s budget %.3f contacts %d stroke %.4f pair %d adjacent %.4f side %.4f"),
            Lane,int(Routed),Ends,Raw[0],Proof,Held,Tip,*Shift.ToCompactString(),Budget,Touch.Num(),Paid,int(Pair),Raw[1],SideCut);
        Valid&=Track.Continuous&&Ends<.001&&Tip>0.&&Tip<DBL_MAX&&Held<.01&&Shift.Size()<=Budget+.001&&
            Seat.GetComponent()==Deck&&FMath::Abs(Shift.Z)<=FSkinPlane::Clearance&&Blow.Depth==0.&&
            (Lane>0?Routed&&Raw[0]>1.3&&(!Pair||(Raw[1]>1.4&&SideCut>1.4))&&Proof<.001&&Known.Size()<=Budget&&
                Touch.Num()==1&&Touch[0].Cut==Piece&&Paid>0.:
                Raw[0]<.001&&Raw[1]<.001&&Touch.IsEmpty()&&Shift.IsNearlyZero());
        Rig.Remove(Piece);
    }
    Deck->DestroyComponent();
    Foot.Hide->SetWorldTransform(Original);
    Foot.Body->SetSphereRadius(Radius);
    return Valid;
}

// Two previously compressed patches at the end of a display. Only
// the inner toe must stop. The outer one can open above the low tray.
static bool CheckRackReturn(FStreet& Rig,V Base)
{
    const auto& Brute=Rig.LoadScan(TEXT("brute"))[0];
    const int Id[]={258,261,257,1303,1304,1301};
    for(int k:Id) if(!Brute.Soles[0].Contains(k)) return false;
    // Both triangles and the previous heel are in the same fixed case
    // frame. Keep the prior material positions, not the bind print.
    const V Old[]={V(35.191,-161.398,-67.197),V(32.678,-161.142,-66.594),V(36.820,-162.449,-66.291),
                  V(38.807,-158.363,-60.098),V(38.431,-158.407,-61.138),V(39.090,-158.469,-61.193)};
    FPart Rack;
    Rack.Kind=FPart::Prop;Rack.Finish=TEXT("display");
    Rack.Size=V(75.,316.,138.);Rack.Center=Base;
    auto* Piece=Rig.Add(Rack);
    FCreature Foot;
    Foot.Body=Rig.Player.Body;
    Foot.Hide=Rig.Player.Hide;
    Foot.Mass=97.55f;Foot.Squeeze=1.f;
    const float Radius=Foot.Body->GetUnscaledSphereRadius();
    const auto Original=Foot.Hide->GetComponentTransform();
    const double Scale=Foot.FreeRadius(),Dt=1./60.;
    Foot.Body->SetSphereRadius(.41f*Foot.FreeRadius());
    const FTransform Basis(FQuat::Identity,Base,V(Scale));
    Foot.Hide->SetWorldTransform(Basis);
    FScan Print;
    const V Home=Print.Pads[0]=Brute.Pads[0];
    const V Start=V(32.025,-162.863,-59.609)-Up*((.115-Home.Z)*Scale);
    for(int j=0;j<6;++j) {
        Print.Soles[0].Add(Print.P.Add(Brute.P[Id[j]]));
        Foot.Pose.Add(Old[j]/Scale);
    }
    Foot.Rest=Print.P;
    // Give the foot even the full, uncompressed crawl step at rest.
    const double Budget=Foot.PadSpeedLimit()*Dt*Scale/Foot.Radius();
    bool Valid=true;
    for(int Lane:{0,1,2}) {
        const FQuat Facing=Rot(0.,Lane?80.:0.,0.).Quaternion();
        Foot.Pads[0].Joint=FTransform(Facing,Start/Scale-Facing.RotateVector(Home));
        const V Forward(0.,Lane==2?-6.:6.,0.);
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Move=CarryPad(Rig,Foot,Print,0,Basis,Facing,(Start+Forward)/Scale,FCollisionQueryParams(),
            nullptr,Scale,Facing,false,Touch,Blow,FHitResult(),Dt,false,nullptr,V::ZeroVector);
        double Raw[2]{},Held=0.,Proof=0.;
        VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
            for(int j=0;j<=32;++j) for(int Face=0;Face<2;++Face) {
                auto Depth=[&](V Stroke) {
                    V Tri[3],Point;
                    for(int i=0;i<3;++i) {
                        const int k=Face*3+i;
                        const V Aim=Start+Stroke+Facing.RotateVector(Print.P[k]-Home)*Scale;
                        Tri[i]=Frame.InverseTransformPosition(Base+FMath::Lerp(Old[k],Aim,j/32.));
                    }
                    return ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,0.);
                };
                Raw[Face]=FMath::Max(Raw[Face],Depth(Forward));
                Held=FMath::Max(Held,Depth(Forward+Move));
                Proof=FMath::Max(Proof,Depth(V::ZeroVector));
            }
        });
        const double Step=(Forward+Move).Size();
        UE_LOG(LogTemp,Display,TEXT("Rack return %d cut %.4f side %.4f proof %.4f held %.4f move %s step %.3f budget %.3f"),
            Lane,Raw[0],Raw[1],Proof,Held,*Move.ToCompactString(),Step,Budget);
        Valid&=Forward.Size()<Budget&&Proof<.001&&Held<.01&&Step<=Budget+.001&&Touch.IsEmpty()&&
            Blow.Depth==0.&&Raw[1]<.001&&(Lane==2?Raw[0]<.001&&Move.IsNearlyZero():Raw[0]>1.);
    }
    Foot.Hide->SetWorldTransform(Original);
    Foot.Body->SetSphereRadius(Radius);
    Rig.Remove(Piece);
    return Valid;
}

// The ankle passes a steel tray while the core crawls below rubble.
// The gap between trays and the aisle past the end must stay open.
bool CheckRackStep(FStreet& Rig,V Base)
{
    FPart Rack;
    Rack.Kind=FPart::Prop;
    Rack.Finish=TEXT("display");
    Rack.Size=V(75.,412.,223.);
    Rack.Center=Base;
    auto* Piece=Rig.Add(Rack);
    const FStreet::FCaseLayout Layout(Rack.Size);
    const V Lip=Layout.Tray(1)+V::ForwardVector*(.5*Layout.TraySize().X);
    FCreature Foot;
    Foot.Body=Rig.Player.Body;
    Foot.Hide=Rig.Player.Hide;
    const auto Original=Foot.Hide->GetComponentTransform();
    const double Scale=Foot.FreeRadius();
    const FTransform Basis(FQuat::Identity,Base,V(Scale));
    Foot.Hide->SetWorldTransform(Basis);
    FScan Print;
    const V Home=Print.Pads[0]=Up*.115;
    const V SolePoints[]={V(-6.,-5.,-3.),V(-6.,5.,-3.),V(-6.,0.,3.),
        V(6.,-5.,-3.),V(6.,5.,-3.),V(6.,0.,3.)};
    for(V P:SolePoints) {
        const int Vertex=Foot.Rest.Add(Home+P/Scale);
        Print.Soles[0].Add(Vertex);
        Print.P.Add(Foot.Rest[Vertex]);
    }
    bool Valid=true;
    for(float Fold:{0.f,1.f}) for(int Lane:{0,1,2}) {
        Foot.Squeeze=Fold;
        const V Path=Lip+V(0.,Lane==2?.5*Rack.Size.Y+7.:0.,Lane==1?.5*Layout.Step:0.);
        const V Start=Path+V::ForwardVector*19.,End=Path-V::ForwardVector*12.;
        Foot.Pads[0].Joint=FTransform(FQuat::Identity,Start/Scale-Home);
        Foot.Pose.Reset();
        for(V P:SolePoints) Foot.Pose.Add((Start+P)/Scale);
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Move=CarryPad(Rig,Foot,Print,0,Basis,FQuat::Identity,End/Scale,FCollisionQueryParams(),
            nullptr,Scale,FQuat::Identity,false,Touch,Blow,FHitResult(),1./24.,false,nullptr,V::ZeroVector);
        double Raw=0.,Fitted=0.;
        VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
            for(int j=0;j<=32;++j) {
                const double T=j/32.;
                for(bool Guided:{false,true}) {
                    const V Shift=Guided?Move:V::ZeroVector;
                    V Tri[3],Point;
                    for(int k=0;k<3;++k)
                        Tri[k]=Frame.InverseTransformPosition(Base+SolePoints[k]+FMath::Lerp(Start,End+Shift,T));
                    double& Depth=Guided?Fitted:Raw;
                    Depth=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Depth);
                }
            }
        });
        UE_LOG(LogTemp,Display,TEXT("Rack step fold %.1f lane %d cut %.4f after %.4f move %s"),
            Fold,Lane,Raw,Fitted,*Move.ToString());
        Valid&=Touch.IsEmpty()&&Fitted<.01&&(Lane?Raw<.01&&Move.IsZero():
            Raw>1.&&Move.X>=18.&&Move.Size()<V::Dist(Start,End));
    }
    Foot.Hide->SetWorldTransform(Original);
    Rig.Remove(Piece);
    const bool Single=CheckTrayCarry(Rig,Base,false);
    const bool Return=CheckRackReturn(Rig,Base);
    return CheckTrayCarry(Rig,Base,true)&&Single&&Valid&&Return;
}

// The same 56 cm column shoe can reach the ground as an uncut
// block or a rectangular cut. Both have a 29 cm thickness.
bool CheckCrawlShoe(FStreet& Rig,V Base)
{
    FCreature Foot;
    Foot.Body=Rig.Player.Body;
    Foot.Hide=Rig.Player.Hide;
    Foot.Squeeze=1.f;
    Foot.Mass=67.f;
    const float Radius=Foot.Body->GetUnscaledSphereRadius();
    const FTransform Previous=Foot.Hide->GetComponentTransform();
    const double Scale=Foot.FreeRadius();
    Foot.Body->SetSphereRadius(.41f*Foot.FreeRadius());
    const FTransform Basis(FQuat::Identity,Base,V(Scale));
    Foot.Hide->SetWorldTransform(Basis);
    FScan Print;
    const V Home=Print.Pads[0]=Up*.115;
    const V Tips[]={V(-6.,-5.,-3.),V(-6.,5.,-3.),V(-6.,0.,3.),
                    V(6.,-5.,-3.),V(6.,5.,-3.),V(6.,0.,3.)};
    for(V P:Tips) {
        Print.Soles[0].Add(Foot.Rest.Add(Home+P/Scale));
        Print.P.Add(Foot.Rest.Last());
    }
    bool Valid=true;
    // A cover strip can be thinner than the ankle gauge while
    // the two dimensions of the loaded face stay unchanged.
    auto TryBlock=[&](double Thickness,bool Cut,int Lane) {
        ++Rig.Frame;
        const bool Thin=Thickness==10.,Head=Thickness==56.,Away=Lane==1,Corner=Lane>=3;
        // A toe traverses the fallen head from +X to -Y. Both endpoints
        // clear it. Move the same chord 9.5 cm out to miss the finite rim.
        const V Offset(Lane==4?9.5:0.,0.,0.);
        const V Entry=V(30.80,-3.75,66.63)+Offset,Exit=V(18.27,-30.27,61.23)+Offset;
        const V Stroke(-4.,-4.,0.);
        FPart Shoe;
        Shoe.Kind=FPart::Loose;
        Shoe.Finish=TEXT("cement");
        Shoe.Size=Head?V(56.,56.,134.):Cut?V(Thickness,56.,56.):Thin?V(56.,Thickness,56.):V(56.,56.,Thickness);
        Shoe.Angle=(Cut||Head)?Rot::ZeroRotator:Thin?Rot(0.,90.,0.):Rot(90.,0.,0.);
        Shoe.Center=Base+(Corner?Exit-Entry-Stroke:V(Away?2.:-2.,0.,0.));
        if(Cut) Shoe.Outline={{0,0},{1,0},{1,1},{0,1}};
        auto* Piece=Rig.Add(Shoe);
        Rig.CaptureRelease(MakeArrayView(&Piece,1));
        Piece->SetWorldLocation(Base,false,nullptr,ETeleportType::TeleportPhysics);
        Rig.ReadReceivers();
        const V From=Corner?Exit-Tips[1]-Stroke:V(.5*Thickness+9.,Lane==2?35.:0.,0.);
        const V To=From+(Corner?Stroke:V(Away?6.:-6.,0.,0.));
        Foot.Pads[0].Joint=FTransform(FQuat::Identity,From/Scale-Home);
        Foot.Pose.Reset();
        for(V P:Tips) Foot.Pose.Add((From+P)/Scale);
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Move=CarryPad(Rig,Foot,Print,0,Basis,FQuat::Identity,To/Scale,FCollisionQueryParams(),
            nullptr,Scale,FQuat::Identity,false,Touch,Blow,FHitResult(),1./24.,false,nullptr,V::ZeroVector);
        // The hull translates without turning. Test the actual segment
        // through the cooked solid when the two endpoints clear different faces.
        const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
        double Raw=0.,Fitted=0.,Crossing=0.,Remaining=0.;
        VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
            V Triangle[3],Point;
            for(int j=0;j<3;++j) Triangle[j]=Frame.InverseTransformPosition(Base+To+Tips[j]);
            Raw=ProbeTriangle(Hull,Triangle[0],Triangle[1],Triangle[2],Point,Raw);
            for(V& P:Triangle) P+=Frame.InverseTransformVectorNoScale(Move);
            Fitted=ProbeTriangle(Hull,Triangle[0],Triangle[1],Triangle[2],Point,Fitted);
            if(Corner) for(int j=0;j<UE_ARRAY_COUNT(Tips);++j) {
                const V A=Track.Start.InverseTransformPosition(Base+From+Tips[j]);
                const V B=Frame.InverseTransformPosition(Base+To+Tips[j]);
                const V C=B+Frame.InverseTransformVectorNoScale(Move);
                if(j==1) Valid&=A.Equals(Entry,.01)&&B.Equals(Exit,.01);
                Chaos::FVec3 Axis;
                Valid&=Hull.PhiWithNormal(A,Axis)>2.&&Hull.PhiWithNormal(B,Axis)>2.;
                Crossing=ProbeTriangle(Hull,A,B,B,Point,Crossing);
                Remaining=ProbeTriangle(Hull,A,C,C,Point,Remaining);
            }
        });
        if(Head) {
            UE_LOG(LogTemp,Display,TEXT("Crawl head lane %d kg %.2f raw %.4f after %.4f across %.4f left %.4f paid %d step %s"),
                Lane,Piece->GetMass(),Raw,Fitted,Crossing,Remaining,Touch.Num(),*Move.ToString());
        } else {
            UE_LOG(LogTemp,Display,TEXT("Crawl shoe cut %d lane %d kg %.2f raw %.4f after %.4f paid %d step %s"),
                int(Cut),Lane,Piece->GetMass(),Raw,Fitted,Touch.Num(),*Move.ToString());
        }
        Valid&=Track.Continuous&&FMath::Abs(Piece->GetMass()-Shoe.Kilograms())<.05&&Fitted<.01;
        if(Head) Valid&=Rig.Parts.FindChecked(Piece).BearsPad(Foot);
        const bool Paid=Touch.Num()==1&&Touch[0].Cut==Piece&&Touch[0].Blocked>0.;
        if(Corner) {
            // The moving head contributes to closing speed. It can
            // redirect the toe farther than the active stroke alone.
            Valid&=Raw<.01&&Remaining<.01&&(Lane==3?
                Crossing>2.9&&Paid&&Touch[0].Blocked<=Entry.X-Exit.X+.01&&Move.X>0.&&Move.Size()<=Entry.X-Exit.X:
                Crossing<.01&&Touch.IsEmpty()&&Move.IsZero());
        } else Valid&=(Lane?Raw<.01&&Touch.IsEmpty()&&Move.IsZero():
            Raw>2.9&&Paid&&Move.X>=3.&&Move.Size()<Foot.PadSpeedLimit()/24.);
        Rig.Remove(Piece);
    };
    for(double Thickness:{29.,10.}) for(bool Cut:{true,false}) for(int Lane:{0,1,2}) TryBlock(Thickness,Cut,Lane);
    for(int Lane:{0,1,2,3,4}) TryBlock(56.,false,Lane);
    // A fallen awning still sweeps all three cooked folds across a
    // crawling heel. Test a closing fold and the lane beyond its end.
    for(bool Miss:{false,true}) {
        ++Rig.Frame;
        FPart Cloth;
        Cloth.Kind=FPart::Loose;
        Cloth.Finish=TEXT("folded_bottle");
        Cloth.Size=V(46.72,193.83,16.);
        Cloth.Site=1106;
        Cloth.UV=FLinearColor(.78f,1.f,2.f,0.f);
        Cloth.Center=Base+Up*24.;
        auto* Sheet=Rig.Add(Cloth);
        Rig.CaptureRelease(MakeArrayView(&Sheet,1));
        Sheet->SetWorldLocation(Base+Up*2.,false,nullptr,ETeleportType::TeleportPhysics);
        Rig.ReadReceivers();
        const V Heel=V::RightVector*(Miss?107.:0.);
        Foot.Pads[0].Joint=FTransform(FQuat::Identity,Heel/Scale-Home);
        Foot.Pose.Reset();
        for(V P:Tips) Foot.Pose.Add((Heel+P)/Scale);
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Move=CarryPad(Rig,Foot,Print,0,Basis,FQuat::Identity,Heel/Scale,FCollisionQueryParams(),
            nullptr,Scale,FQuat::Identity,false,Touch,Blow,FHitResult(),1./24.,false,nullptr,V::ZeroVector);
        double Gap=DBL_MAX,After=DBL_MAX;
        int Sections=0;
        VisitContactHulls(Sheet->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
            ++Sections;
            Chaos::FVec3 Normal;
            Gap=FMath::Min(Gap,Hull.PhiWithNormal(Frame.InverseTransformPosition(Base+Heel),Normal));
            After=FMath::Min(After,Hull.PhiWithNormal(Frame.InverseTransformPosition(Base+Heel+Move),Normal));
        });
        // Compare in cm/s. Dividing the separately inlined speed by
        // 24 can round a full legal stroke down by one machine step.
        const double Speed=Move.Size()*24.;
        UE_LOG(LogTemp,Display,TEXT("Folded step miss %d members %d gap %.4f after %.4f contacts %d move %s speed %.17g limit %.17g stroke %.4f"),
            int(Miss),Sections,Gap,After,Touch.Num(),*Move.ToString(),Speed,Foot.PadSpeedLimit(),
            Touch.IsEmpty()?0.:Touch[0].Blocked);
        Valid&=Sections==3&&Rig.RigidReceivers.FindChecked(Sheet).Continuous&&After>=0.&&Blow.Depth==0.&&
            (Miss?Gap>0.&&Move.IsZero()&&Touch.IsEmpty():
                Gap< -1.&&Move.Z<0.&&Speed<=Foot.PadSpeedLimit()&&Touch.Num()==1&&
                Touch[0].Cut==Sheet&&Touch[0].Blocked>0.&&Touch[0].Blocked<=22.001);
        Rig.Remove(Sheet);
    }
    // The remaining column and its attached facing occupy different
    // parts of the original footprint. The gap below the facing is open.
    FPart Core;
    Core.Kind=FPart::Column;
    Core.Finish=TEXT("cement");
    Core.Size=V(31.,43.16,398.);
    Core.Center=Base-V::ForwardVector*15.5;
    auto* Column=Rig.Add(Core);
    FPart Coat;
    Coat.Kind=FPart::Prop;
    Coat.Finish=TEXT("jacket");
    Coat.Size=V(25.,43.16,100.);
    Coat.Center=Base+V(12.5,0.,65.);
    auto* Shoulder=Rig.Add(Coat);
    for(int Band:{1,4}) {
        const int Vertex=Foot.Rest.Add(Home+Up*((Band==1?20.:32.)/Scale));
        Print.P.Add(Foot.Rest.Last());
        Print.Calves[0].Add({Vertex,Band,0.f,1.f});
    }
    for(int Lane:{0,1,2,3}) {
        const V From(Lane==0?-15.5:Lane==3?34.:12.5,37.,Lane==2?-23.:0.);
        const V To=From-V::RightVector*22.;
        Foot.Pads[0].Joint=FTransform(FQuat::Identity,From/Scale-Home);
        Foot.Pose.Reset();
        for(V P:Foot.Rest) Foot.Pose.Add(P+From/Scale-Home);
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Move=CarryPad(Rig,Foot,Print,0,Basis,FQuat::Identity,To/Scale,FCollisionQueryParams(),
            nullptr,Scale,FQuat::Identity,false,Touch,Blow,FHitResult(),1./24.,false,nullptr,V::ZeroVector);
        double Raw=DBL_MAX,Fitted=DBL_MAX;
        for(auto* Fixed:{Column,Shoulder}) VisitContactHulls(Fixed->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
            Chaos::FVec3 Normal;
            for(double Level:{0.,20.,32.}) {
                const V Tip=Base+To+Up*Level;
                Raw=FMath::Min(Raw,Hull.PhiWithNormal(Frame.InverseTransformPosition(Tip),Normal));
                Fitted=FMath::Min(Fitted,Hull.PhiWithNormal(Frame.InverseTransformPosition(Tip+Move),Normal));
            }
        });
        UE_LOG(LogTemp,Display,TEXT("Column ankle lane %d raw %.4f after %.4f step %s"),Lane,Raw,Fitted,*Move.ToString());
        Valid&=Touch.IsEmpty()&&Blow.Depth==0.&&Fitted>=0.&&Fitted<DBL_MAX&&
            (Lane>=2?Raw>0.&&Move.IsZero():Raw< -6.5&&Move.Y>=6.5&&Move.Size()<Foot.PadSpeedLimit()/24.);
    }
    Rig.Remove(Shoulder);
    Rig.Remove(Column);
    // One fallen bay. The cuff can hit the lintel above a clear sole.
    // The full stroke through the empty opening must remain available.
    for(double Side:{-6.,6.}) {
        const int Vertex=Foot.Rest.Add(Home+V(Side,0.,12.)/Scale);
        Print.P.Add(Foot.Rest.Last());
        Print.Calves[0].Add({Vertex,1,0.f,1.f});
    }
    enum class EBay { Sill, Cuff, Opening, Sash, Retreat, Supported };
    for(auto Lane:{EBay::Sill,EBay::Cuff,EBay::Opening,EBay::Sash,EBay::Retreat,EBay::Supported}) {
        ++Rig.Frame;
        const bool Away=Lane==EBay::Retreat,Braced=Lane==EBay::Supported;
        FPart Bay;
        Bay.Kind=FPart::Loose;Bay.Finish=TEXT("loft2");
        Bay.Outline={{0,0},{1,0},{1,1},{0,1}};
        Bay.Size=V(44.,186.67,303.97);
        Bay.UV=FLinearColor(1.f/6,1.f/6,0,0);
        Bay.GlazedBays=Lane==EBay::Sash?1:0;
        Bay.Center=Base;
        TArray<FPart> Openings;
        Bay.WindowFrame(&Openings);
        if(Openings.Num()!=1) {Valid=false;continue;}
        const V Half=Openings[0].Size*.5;
        V From(26.,0.,0.);
        if(Lane==EBay::Sill||Away) From.Z=-Half.Z-25.;
        if(Lane==EBay::Cuff) From.Z=Half.Z-6.;
        if(Lane==EBay::Sash) From.X=Openings[0].Center.X-Base.X+6.;
        if(Braced) From=V(26.,Half.Y+2.,3.-Half.Z);
        if(Away) From.X+=8.;
        const V To=Lane==EBay::Opening?V(-30.,0.,0.):From;
        Bay.Center.X+=Away?4.:-4.;
        auto* Piece=Rig.Add(Bay);
        Rig.CaptureRelease(MakeArrayView(&Piece,1));
        Piece->SetWorldLocation(Base,false,nullptr,ETeleportType::TeleportPhysics);
        Rig.ReadReceivers();
        const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
        Foot.Pads[0].Joint=FTransform(FQuat::Identity,From/Scale-Home);
        Foot.Pose.Reset();
        for(V P:Foot.Rest) Foot.Pose.Add(P+From/Scale-Home);
        FHitResult Bed;
        if(Braced) {
            const V Plant=Base+From+Tips[0];
            Bed=Rig.Trace(Plant+Up*4.,Plant-Up*4.,0.,Foot.Body);
            Valid&=Bed.GetComponent()==Piece&&Bed.ImpactNormal.Z>.999&&Bed.ImpactPoint.Equals(Plant,.01);
            Foot.Pads[0].Support=Bed.GetComponent();
            Foot.Pads[0].Instance=Bed.Item;
        }
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Move=CarryPad(Rig,Foot,Print,0,Basis,FQuat::Identity,To/Scale,FCollisionQueryParams(),
            nullptr,Scale,FQuat::Identity,false,Touch,Blow,Bed,1./24.,Braced,nullptr,V::ZeroVector);
        double Prior=DBL_MAX,Raw=DBL_MAX,Printed=DBL_MAX,After=DBL_MAX;
        VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
            Chaos::FVec3 Normal;
            for(int j=0;j<Foot.Rest.Num();++j) {
                const V P=(Foot.Rest[j]-Home)*Scale;
                const V A=Track.Start.InverseTransformPosition(Base+From+P);
                const V B=Frame.InverseTransformPosition(Base+To+P);
                const V C=Frame.InverseTransformPosition(Base+To+Move+P);
                Prior=FMath::Min(Prior,Hull.PhiWithNormal(A,Normal));
                const double Gap=Hull.PhiWithNormal(B,Normal);
                Raw=FMath::Min(Raw,Gap);
                if(Print.Soles[0].IsValidIndex(j)) Printed=FMath::Min(Printed,Gap);
                for(int k=0;k<=16;++k) After=FMath::Min(After,Hull.PhiWithNormal(FMath::Lerp(A,C,k/16.),Normal));
            }
        });
        const bool Paid=Touch.Num()==1&&Touch[0].Cut==Piece&&Touch[0].Bearing.X>.999&&
            FMath::IsNearlyEqual(Touch[0].Blocked,4.,.001);
        UE_LOG(LogTemp,Display,TEXT("Crawl window lane %d prior %.3f sole %.3f raw %.3f after %.3f step %s contacts %d stroke %.3f"),
            int(Lane),Prior,Printed,Raw,After,*Move.ToCompactString(),Touch.Num(),Touch.IsEmpty()?0.:Touch[0].Blocked);
        Valid&=Track.Continuous&&Prior>0.&&Prior<DBL_MAX&&Blow.Depth==0.&&Move.Size()*24.<=Foot.PadSpeedLimit();
        if(Lane==EBay::Sill||Lane==EBay::Cuff)
            Valid&=Raw< -1.9&&After>=0.&&Move.X>=2.&&Paid&&(Lane==EBay::Sill?Printed< -1.9:Printed>0.);
        else if(Lane==EBay::Sash) Valid&=Printed< -1.&&Paid&&Move.IsZero();
        else Valid&=(Braced?Raw< -1.:After>0.)&&Move.IsZero()&&Touch.IsEmpty();
        Foot.Pads[0].Support.Reset();
        Rig.Remove(Piece);
    }
    Foot.Hide->SetWorldTransform(Previous);
    Foot.Body->SetSphereRadius(Radius);
    return Valid;
}

// A loose beam can descend through the bent rear shin while all
// printed toes stay below it. The free pad has room to yield down.
bool CheckCrawlShin(FStreet& Rig,V Base,bool& HindCuff)
{
    const auto& Scan=Rig.LoadScan(TEXT("brute"))[0];
    FCreature Foot;
    Foot.Body=Rig.Player.Body;
    Foot.Hide=Rig.Player.Hide;
    Foot.Squeeze=1.f;
    Foot.Mass=26.63f;
    Foot.Rest=Scan.P;
    Foot.Pose=Foot.Rest;
    const auto Previous=Foot.Hide->GetComponentTransform();
    const float Radius=Foot.Body->GetUnscaledSphereRadius();
    const double Scale=Foot.FreeRadius();
    const FTransform Basis(FQuat::Identity,Base,V(Scale));
    Foot.Body->SetSphereRadius(.41f*Foot.FreeRadius());
    Foot.Hide->SetWorldTransform(Basis);
    const V Home=Scan.Pads[3],Lower=Home-Scan.Knees[3];
    V Hip=Scan.Hips[3];
    Hip.Z=Foot.Radius()/Scale;
    const FQuat Swing=FQuat::FindBetweenNormals((Home-Scan.Hips[3]).GetSafeNormal(),(Home-Hip).GetSafeNormal());
    const V Pole=Swing.RotateVector(Scan.Knees[3]-(Home+Scan.Hips[3])*.5)+V::RightVector*.28;
    const FLegBend Bend(Hip,Home,Scan.Knees[3]-Scan.Hips[3],Lower,Pole);
    const FQuat Calf=FQuat::FindBetweenNormals(Lower.GetSafeNormal(),(Bend.Ankle-Bend.Knee).GetSafeNormal());
    FBox Sole(ForceInit),Shin(ForceInit);
    V Centre=V::ZeroVector;
    int Count=0;
    for(int Id:Scan.Soles[3]) Sole+=Basis.TransformPosition(Foot.Pose[Id]);
    for(const auto& Band:Scan.Calves[3]) if(Band.Section>=3) {
        V& P=Foot.Pose[Band.Vertex];
        P=Home+Calf.RotateVector(P-Home);
        const V World=Basis.TransformPosition(P);
        Shin+=World;Centre+=World;++Count;
    }
    bool Valid=Count>0;
    if(Valid) Centre/=Count;
    // The girder grazes the outside of the ankle band. Its lower edge
    // clears every toe and its side stops short of all three centres.
    // Slide the end away in Y for the same X stroke in clear space.
    V Rim=V::ZeroVector,BandCentre=V::ZeroVector;
    int Samples=0;
    double Side=FMath::Min(Sole.Min.Y,Shin.Min.Y);
    for(const auto& Band:Scan.Calves[3]) if(Band.Section<3&&Scan.P[Band.Vertex].Z>=.18) {
        const V P=Basis.TransformPosition(Foot.Pose[Band.Vertex]);
        if(!Samples||P.X<Rim.X) Rim=P;
        BandCentre+=P;++Samples;
        Side=FMath::Min(Side,P.Y);
    }
    Valid&=Samples>0;
    if(Samples) BandCentre/=Samples;
    if(Samples) for(bool PastEnd:{false,true}) {
        ++Rig.Frame;
        FPart Beam;
        Beam.Kind=FPart::Loose;Beam.Finish=TEXT("iron");
        Beam.Size=V(291.,23.,26.);Beam.Angle=Rot(0.,90.,0.);
        Beam.Center=V(Rim.X-1.-.5*Beam.Size.Y,(PastEnd?Side-1.:Rim.Y+5.)-.5*Beam.Size.X,
                      Sole.Max.Z+1.+.5*Beam.Size.Z);
        auto* Piece=Rig.Add(Beam);
        Rig.CaptureRelease(MakeArrayView(&Piece,1));
        Beam.Center.X+=5.;
        Piece->SetWorldLocation(Beam.Center,false,nullptr,ETeleportType::TeleportPhysics);
        Rig.ReadReceivers();
        const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Shift=CarryPad(Rig,Foot,Scan,3,Basis,FQuat::Identity,Home,FCollisionQueryParams(),
            nullptr,Scale,Calf,false,Touch,Blow,FHitResult(),1./24.,false,nullptr,V::ZeroVector);
        double Prior=DBL_MAX,Raw=DBL_MAX,After=DBL_MAX;
        VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
            Chaos::FVec3 Normal;
            Prior=Hull.PhiWithNormal(Track.Start.InverseTransformPosition(Rim),Normal);
            Raw=Hull.PhiWithNormal(Frame.InverseTransformPosition(Rim),Normal);
            After=Hull.PhiWithNormal(Frame.InverseTransformPosition(Rim+Shift),Normal);
        });
        const FBox Bounds=Piece->Bounds.GetBox();
        const double Clear=FMath::Min3(Bounds.Min.Z-Sole.Max.Z,BandCentre.X-Bounds.Max.X,Centre.X-Bounds.Max.X);
        const double EndGap=Side-Bounds.Max.Y;
        const double Incoming=Track.End.GetLocation().X-Track.Start.GetLocation().X;
        UE_LOG(LogTemp,Display,TEXT("Girder cuff past %d clear %.4f end %.4f prior %.4f raw %.4f after %.4f move %s contacts %d"),
            int(PastEnd),Clear,EndGap,Prior,Raw,After,*Shift.ToString(),Touch.Num());
        Valid&=Track.Continuous&&Piece->IsSimulatingPhysics()&&FMath::Abs(Incoming-5.)<.001&&Clear>.5&&
            Basis.TransformPosition(Bend.Knee).X-Bounds.Max.X>.25*Scale&&Prior>0.&&Prior<DBL_MAX&&
            After>=0.&&After<DBL_MAX&&Shift.Size()<=Foot.PadSpeedLimit()/24.&&Blow.Depth==0.&&
            (Touch.IsEmpty()||(Touch.Num()==1&&Touch[0].Cut==Piece&&Touch[0].Blocked>0.&&Touch[0].Blocked<=Incoming+.001))&&
            (PastEnd?EndGap>.5&&Raw>.5&&Shift.IsNearlyZero()&&Touch.IsEmpty():Raw< -3.9&&Shift.X>=3.9);
        Rig.Remove(Piece);
    }
    // A torn cheek from the low shop case catches the outer fore cuff
    // above the entire print. All three band centres miss its finite sweep.
    const V Outward=V(1.,1.,0.).GetSafeNormal();
    const V EdgeA=Basis.TransformPosition(Foot.Pose[3320]),EdgeB=Basis.TransformPosition(Foot.Pose[3323]);
    V Centres[3]={V::ZeroVector,V::ZeroVector,V::ZeroVector};
    int Totals[3]{};
    double PrintTop=-DBL_MAX;
    for(int Id:Scan.Soles[0]) {
        PrintTop=FMath::Max(PrintTop,Basis.TransformPosition(Foot.Pose[Id]).Z);
        Centres[0]+=Foot.Rest[Id];++Totals[0];
    }
    for(const auto& Band:Scan.Calves[0]) if(Scan.P[Band.Vertex].Z>=.18) {
        const int Level=Band.Section<3?1:2;
        Centres[Level]+=Foot.Rest[Band.Vertex];++Totals[Level];
    }
    for(int k=0;k<3;++k) {
        Valid&=Totals[k]>0;
        Centres[k]=Basis.TransformPosition(Centres[k]/FMath::Max(1,Totals[k]));
    }
    for(int Lane:{0,1,2}) {
        ++Rig.Frame;
        const bool Past=Lane==1,Short=Lane==2;
        const double Rate=Short?120.:24.;
        FPart Cheek;
        Cheek.Kind=FPart::Loose;Cheek.Finish=TEXT("iron");
        Cheek.Size=V(4.,71.,138.);Cheek.Angle=Rot(0.,45.,0.);
        Cheek.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
        const double SheetArea=316.*138.+2.*71.*138.+2.*308.*71.+4.*316.*25.;
        Cheek.BulkDensity=144.56/(SheetArea*Cheek.Size.X);
        Cheek.Center=EdgeB+Outward*6.;
        Cheek.Center.Z=PrintTop+1.+.5*Cheek.Size.Z;
        if(Past) Cheek.Center+=(Up^Outward)*Cheek.Size.Y;
        auto* Piece=Rig.Add(Cheek);
        Rig.CaptureRelease(MakeArrayView(&Piece,1));
        Piece->SetWorldLocation(Cheek.Center-Outward*5.,false,nullptr,ETeleportType::TeleportPhysics);
        Rig.ReadReceivers();
        const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Shift=CarryPad(Rig,Foot,Scan,0,Basis,FQuat::Identity,Scan.Pads[0],FCollisionQueryParams(),
            nullptr,Scale,FQuat::Identity,false,Touch,Blow,FHitResult(),1./Rate,false,nullptr,V::ZeroVector);
        double Prior=DBL_MAX,Raw=-DBL_MAX,After=DBL_MAX,Room=DBL_MAX;
        VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
            Chaos::FVec3 N;
            for(V P:Centres) Room=FMath::Min(Room,Bounds.Min.X-Frame.InverseTransformPosition(P).X);
            for(V P:{EdgeA,EdgeB}) {
                Prior=FMath::Min(Prior,Hull.PhiWithNormal(Track.Start.InverseTransformPosition(P),N));
                Raw=FMath::Max(Raw,Hull.PhiWithNormal(Frame.InverseTransformPosition(P),N));
                After=FMath::Min(After,Hull.PhiWithNormal(Frame.InverseTransformPosition(P+Shift),N));
            }
        });
        const bool Paid=Touch.Num()==1&&Touch[0].Cut==Piece&&Touch[0].Blocked>0.&&Touch[0].Blocked<=5.001;
        UE_LOG(LogTemp,Display,TEXT("Cheek cuff lane %d room %.3f prior %.3f raw %.3f after %.3f stroke %.3f paid %d"),
            Lane,Room,Prior,Raw,After,Shift.Size(),int(Paid));
        Valid&=Track.Continuous&&Piece->IsSimulatingPhysics()&&Piece->Bounds.GetBox().Min.Z>PrintTop&&Room>0.&&
            Prior>0.&&Prior<DBL_MAX&&Blow.Depth==0.&&Shift.Size()<=Foot.PadSpeedLimit()/Rate+.001&&
            (Past?Raw>0.&&After>0.&&Shift.IsNearlyZero()&&Touch.IsEmpty():
            Raw< -.9&&Paid&&(Short?After< -Foot.PadSpeedLimit()/Rate&&Shift.IsNearlyZero():After>=0.));
        Rig.Remove(Piece);
    }
    for(bool PastEnd:{false,true}) {
        ++Rig.Frame;
        FPart Beam;
        Beam.Kind=FPart::Loose;
        Beam.Finish=TEXT("iron");
        Beam.Size=V(291.,23.,26.);
        Beam.Angle=Rot(0.,0.,90.);
        Beam.Center=Centre;
        if(PastEnd) Beam.Center.X=Shin.Max.X+.5*Beam.Size.X+2.;
        Beam.Center.Z=Shin.Max.Z+.5*Beam.Size.Y+1.;
        auto* Piece=Rig.Add(Beam);
        Rig.CaptureRelease(MakeArrayView(&Piece,1));
        Beam.Center.Z=Centre.Z+.5*Beam.Size.Y-2.;
        Piece->SetWorldLocation(Beam.Center,false,nullptr,ETeleportType::TeleportPhysics);
        Rig.ReadReceivers();
        const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
        const double Clear=Piece->Bounds.GetBox().Min.Z-Sole.Max.Z;
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Shift=CarryPad(Rig,Foot,Scan,3,Basis,FQuat::Identity,Home,FCollisionQueryParams(),
            nullptr,Scale,Calf,false,Touch,Blow,FHitResult(),1./24.,false,nullptr,V::ZeroVector);
        double Prior=DBL_MAX,Raw=DBL_MAX,After=DBL_MAX;
        VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
            Chaos::FVec3 Normal;
            Prior=Hull.PhiWithNormal(Track.Start.InverseTransformPosition(Centre),Normal);
            Raw=Hull.PhiWithNormal(Frame.InverseTransformPosition(Centre),Normal);
            After=Hull.PhiWithNormal(Frame.InverseTransformPosition(Centre+Shift),Normal);
        });
        UE_LOG(LogTemp,Display,TEXT("Crawl shin past %d sole %.4f prior %.4f raw %.4f after %.4f move %s"),
            int(PastEnd),Clear,Prior,Raw,After,*Shift.ToString());
        Valid&=Track.Continuous&&Clear>0.&&Prior>0.&&Prior<DBL_MAX&&Touch.IsEmpty()&&After>=0.&&
            (PastEnd?Raw>0.&&Shift.IsNearlyZero():Raw< -1.9&&Shift.Size()<=Foot.PadSpeedLimit()/24.);
        Rig.Remove(Piece);
    }
    // In a crawl the supported pad still goes through the free sweep.
    // Move one loose slab across the ankle band above the whole print.
    FBox CuffBounds(ForceInit);
    V Cuff=V::ZeroVector;
    int CuffCount=0;
    for(const auto& Band:Scan.Calves[3]) if(Band.Section<3&&Scan.P[Band.Vertex].Z>=.18) {
        const V P=Basis.TransformPosition(Foot.Pose[Band.Vertex]);
        CuffBounds+=P;Cuff+=P;++CuffCount;
    }
    HindCuff=CuffCount>0;
    // Drop a dismantled display cheek through the bent upper shin,
    // entirely above the toes. Both endpoints clear the moving plate.
    auto CheckShelf=[&](const FHitResult& Bed,bool PastEnd,double Hz) {
        ++Rig.Frame;
        const bool Braced=Bed.IsValidBlockingHit();
        FPart Sheet;
        Sheet.Kind=FPart::Loose;Sheet.Finish=TEXT("iron");
        Sheet.Size=V(4.,71.,223.);Sheet.Angle=Rot(90.,0.,0.);
        Sheet.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
        // Dismantle spreads 99.12 kg over the back, two cheeks,
        // two caps and six trays of the empty 75 x 412 x 223 case.
        const double Area=412.*223.+2.*71.*223.+2.*404.*71.+6.*412.*25.;
        Sheet.BulkDensity=99.12/(Area*Sheet.Size.X);
        Sheet.Center=Centre;
        Sheet.Center.Z=Shin.Max.Z+.5*Sheet.Size.X+1.;
        if(PastEnd) Sheet.Center.Y=FMath::Max3(Sole.Max.Y,CuffBounds.Max.Y,Shin.Max.Y)+.5*Sheet.Size.Y+2.;
        auto* Piece=Rig.Add(Sheet);
        Rig.CaptureRelease(MakeArrayView(&Piece,1));
        Sheet.Center.Z=Centre.Z-.5*Sheet.Size.X-.5;
        Piece->SetWorldLocation(Sheet.Center,false,nullptr,ETeleportType::TeleportPhysics);
        Rig.ReadReceivers();
        const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Shift=CarryPad(Rig,Foot,Scan,3,Basis,FQuat::Identity,Home,FCollisionQueryParams(),
            nullptr,Scale,Calf,false,Touch,Blow,Bed,1./Hz,false,nullptr,V::ZeroVector);
        double Ends=DBL_MAX,Raw=DBL_MAX,After=DBL_MAX;
        VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
            const V A=Track.Start.InverseTransformPosition(Centre),B=Frame.InverseTransformPosition(Centre);
            const V C=Frame.InverseTransformPosition(Centre+Shift);
            Chaos::FVec3 Normal;
            for(int j=0;j<=96;++j) {
                const double Gap=Hull.PhiWithNormal(FMath::Lerp(A,B,j/96.),Normal);
                if(!j||j==96) Ends=FMath::Min(Ends,Gap);
                Raw=FMath::Min(Raw,Gap);
                After=FMath::Min(After,double(Hull.PhiWithNormal(FMath::Lerp(A,C,j/96.),Normal)));
            }
        });
        const double Budget=Foot.PadSpeedLimit()/Hz;
        const double Need=Centre.Z-(Sheet.Center.Z-.5*Sheet.Size.X);
        const double Clear=Piece->Bounds.GetBox().Min.Z-Sole.Max.Z;
        const double Incoming=Track.Start.GetLocation().Z-Track.End.GetLocation().Z;
        const bool Paid=Touch.Num()==1&&Touch[0].Cut==Piece&&Touch[0].Bearing.Z<-.999&&
            Touch[0].Blocked>0.&&Touch[0].Blocked<=Incoming+.001;
        UE_LOG(LogTemp,Display,TEXT("Crawl shelf bed %d past %d Hz %.0f kg %.3f sole %.3f ends %.3f raw %.3f after %.3f step %.3f budget %.3f paid %d"),
            int(Braced),int(PastEnd),Hz,Piece->GetMass(),Clear,Ends,Raw,After,Shift.Z,Budget,int(Paid));
        Valid&=Track.Continuous&&Clear>0.&&Ends>0.&&Ends<DBL_MAX&&Blow.Depth==0.&&
            LoosePlate(Rig.Parts.FindChecked(Piece))&&!Rig.Parts.FindChecked(Piece).BearsPad(Foot)&&
            (Budget>=Need)==(Hz==24.)&&Shift.Size()<=Budget+.001&&(PastEnd?Raw>0.&&Shift.IsNearlyZero()&&Touch.IsEmpty():
            Raw< -1.8&&Paid&&(Braced||Budget<Need?Shift.IsNearlyZero()&&After< -1.8:After>=0.&&Shift.Z<0.));
        Rig.Remove(Piece);
    };
    if(HindCuff) {
        Cuff/=CuffCount;
        const V Ankle=Basis.TransformPosition(Home);
        auto* Deck=Rig.PrepareShape(TEXT("Cube"),TEXT("cement"),Base-Up*5.,V(240.,240.,10.),Rot::ZeroRotator);
        Rig.Solid(Deck,false);
        const auto Bed=Rig.Trace(Ankle,Ankle-Up*12.,0.,Foot.Body);
        auto& Pad=Foot.Pads[3];
        Pad.Support=Deck;
        Pad.Instance=Bed.Item;
        Pad.Local=Deck->GetComponentTransform().InverseTransformPosition(Ankle);
        Foot.Plants.Add({Deck,Bed.ImpactPoint,Bed.ImpactNormal,9,Bed.Item});
        Foot.SupportMask|=1<<9;
        for(bool PastEnd:{false,true}) {
            ++Rig.Frame;
            FPart Slab;
            Slab.Kind=FPart::Loose;
            Slab.Finish=TEXT("cement");
            Slab.Size=V(54.,60.,5.4);
            Slab.Angle=Rot::ZeroRotator;
            Slab.Center=Cuff;
            Slab.Center.X=CuffBounds.Min.X-1.-Slab.Size.X*.5;
            if(PastEnd) Slab.Center.Y=CuffBounds.Min.Y-1.-Slab.Size.Y*.5;
            auto* Piece=Rig.Add(Slab);
            Rig.CaptureRelease(MakeArrayView(&Piece,1));
            Slab.Center.X=Cuff.X+2.-Slab.Size.X*.5;
            Piece->SetWorldLocation(Slab.Center,false,nullptr,ETeleportType::TeleportPhysics);
            Rig.ReadReceivers();
            const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
            const double Clear=Piece->Bounds.GetBox().Min.Z-Sole.Max.Z;
            FSoftTreads Touch;
            FStreet::FHeelStrike Blow{};
            const V Shift=CarryPad(Rig,Foot,Scan,3,Basis,FQuat::Identity,Home,FCollisionQueryParams(),
                nullptr,Scale,Calf,false,Touch,Blow,Bed,1./24.,false,nullptr,V::ZeroVector);
            double Prior=DBL_MAX,Raw=DBL_MAX,After=DBL_MAX;
            VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
                Chaos::FVec3 Normal;
                Prior=Hull.PhiWithNormal(Track.Start.InverseTransformPosition(Cuff),Normal);
                Raw=Hull.PhiWithNormal(Frame.InverseTransformPosition(Cuff),Normal);
                After=Hull.PhiWithNormal(Frame.InverseTransformPosition(Cuff+Shift),Normal);
            });
            const auto Seat=Rig.Trace(Ankle+Shift,Ankle+Shift-Up*12.,0.,Foot.Body);
            const bool Supported=Bed.IsValidBlockingHit()&&Bed.GetComponent()==Deck&&Bed.ImpactNormal.Z>.999&&
                FMath::Abs(Bed.ImpactPoint.Z-Base.Z)<.01&&Seat.GetComponent()==Deck&&FMath::Abs(Shift.Z)<.001;
            const double Incoming=Track.End.GetLocation().X-Track.Start.GetLocation().X;
            const double Stroke=Touch.IsEmpty()?0.:Touch[0].Blocked;
            UE_LOG(LogTemp,Display,TEXT("Crawl cuff past %d support %d sole %.4f prior %.4f raw %.4f after %.4f move %s incoming %.4f contacts %d stroke %.4f"),
                int(PastEnd),int(Supported),Clear,Prior,Raw,After,*Shift.ToString(),Incoming,Touch.Num(),Stroke);
            HindCuff&=Supported&&Track.Continuous&&Piece->IsSimulatingPhysics()&&Incoming>0.&&Clear>0.&&
                Prior>0.&&Prior<DBL_MAX&&After>=0.&&Shift.Size()<=Foot.PadSpeedLimit()/24.&&Blow.Depth==0.&&
                (Touch.IsEmpty()||(Touch.Num()==1&&Touch[0].Cut==Piece&&Stroke>0.&&Stroke<=Incoming+.001))&&
                (PastEnd?Raw>0.&&Shift.IsNearlyZero()&&Touch.IsEmpty():Raw< -1.9&&Shift.X>=1.9);
            Rig.Remove(Piece);
        }
        CheckShelf(Bed,false,24.);
        Pad=FCreature::FPad{};
        Foot.SupportMask=0;
        Foot.Plants.Reset();
        Deck->DestroyComponent();
        CheckShelf(FHitResult(),false,24.);
        CheckShelf(FHitResult(),true,24.);
        CheckShelf(FHitResult(),false,60.);
    }
    // In a normal descending step a light pane can sweep through the
    // shin above the whole print. Both ends of the centre path are clear.
    Foot.Squeeze=0.f;
    Foot.Body->SetSphereRadius(Foot.FreeRadius());
    const V Lift=Up*1.5;
    Foot.Pads[2].Joint=FTransform(FQuat::Identity,Lift/Scale);
    Foot.Pose=Foot.Rest;
    for(V& P:Foot.Pose) P+=Lift/Scale;
    FBox Print(ForceInit),Upper(ForceInit);
    V Mid=V::ZeroVector;
    int Fibres=0;
    for(int Id:Scan.Soles[2]) Print+=Basis.TransformPosition(Foot.Pose[Id]);
    for(const auto& Band:Scan.Calves[2]) if(Band.Section>=3) {
        const V P=Basis.TransformPosition(Foot.Rest[Band.Vertex]);
        Upper+=P;Mid+=P;++Fibres;
    }
    Valid&=Fibres>0;
    if(Fibres) Mid/=Fibres;
    if(Fibres) for(int Stroke:{0,1,2}) {
        // The last sweep needs more than a full step. Pay the contact
        // once but do not tow a free ankle beyond its stroke.
        const bool PastEnd=Stroke==1,TooFar=Stroke==2;
        const double Rate=TooFar?60.:24.;
        ++Rig.Frame;
        FPart Pane;
        Pane.Kind=FPart::Loose;Pane.Finish=TEXT("market_pane");
        Pane.Size=V(.9,28.,12.);Pane.Angle=Rot(0.,90.,0.);
        Pane.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
        Pane.Center=Mid;
        Pane.Center.Y=Upper.Max.Y+2.;
        if(PastEnd) Pane.Center.X=Upper.Max.X+.5*Pane.Size.Y+2.;
        auto* Piece=Rig.Add(Pane);
        Rig.CaptureRelease(MakeArrayView(&Piece,1));
        Pane.Center.Y=Mid.Y-(TooFar?7.:2.5);
        Piece->SetWorldLocation(Pane.Center,false,nullptr,ETeleportType::TeleportPhysics);
        Rig.ReadReceivers();
        const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Shift=CarryPad(Rig,Foot,Scan,2,Basis,FQuat::Identity,Scan.Pads[2],FCollisionQueryParams(),
            nullptr,Scale,FQuat::Identity,true,Touch,Blow,FHitResult(),1./Rate,false,nullptr,V::ZeroVector);
        double Ends=DBL_MAX,Raw=DBL_MAX,After=DBL_MAX;
        VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
            const V A=Track.Start.InverseTransformPosition(Mid+Lift),B=Frame.InverseTransformPosition(Mid);
            const V C=Frame.InverseTransformPosition(Mid+Shift);
            Chaos::FVec3 Normal;
            for(int j=0;j<=96;++j) {
                const double D=Hull.PhiWithNormal(FMath::Lerp(A,B,j/96.),Normal);
                if(!j||j==96) Ends=FMath::Min(Ends,D);
                Raw=FMath::Min(Raw,D);
                After=FMath::Min(After,double(Hull.PhiWithNormal(FMath::Lerp(A,C,j/96.),Normal)));
            }
        });
        const double Clear=Piece->Bounds.GetBox().Min.Z-Print.Max.Z;
        UE_LOG(LogTemp,Display,TEXT("Free shin past %d Hz %.0f sole %.4f endpoints %.4f raw %.4f after %.4f move %s paid %d"),
            int(PastEnd),Rate,Clear,Ends,Raw,After,*Shift.ToString(),Touch.Num());
        Valid&=Track.Continuous&&Clear>0.&&Ends>0.&&Ends<DBL_MAX&&!Rig.Parts.FindChecked(Piece).BearsPad(Foot)&&
            (TooFar?Shift.IsNearlyZero()&&After<-.3:After>=0.)&&Shift.Size()<=Foot.PadSpeedLimit()/Rate&&
            (PastEnd?Raw>0.&&Shift.IsNearlyZero()&&Touch.IsEmpty():
                Raw<-.3&&Touch.Num()==1&&Touch[0].Cut==Piece&&Touch[0].Blocked>0.&&Touch[0].Bearing.Y<0.);
        Rig.Remove(Piece);
    }
    // The same band can be hit from the other side while the foot is
    // bearing on solid ground. A light sheet must take the reaction
    // without dragging the planted ankle off the deck.
    if(Fibres) {
        Foot.Pose=Foot.Rest;
        auto& Pad=Foot.Pads[2];
        Pad.Joint=FTransform::Identity;
        const V Ankle=Basis.TransformPosition(Scan.Pads[2]);
        auto* Deck=Rig.PrepareShape(TEXT("Cube"),TEXT("cement"),Base-Up*5.,V(240.,240.,10.),Rot::ZeroRotator);
        Rig.Solid(Deck,false);
        const auto Bed=Rig.Trace(Ankle,Ankle-Up*12.,0.,Foot.Body);
        Pad.Support=Deck;
        Pad.Instance=Bed.Item;
        Pad.Local=Deck->GetComponentTransform().InverseTransformPosition(Ankle);
        Foot.Plants.Add({Deck,Bed.ImpactPoint,Bed.ImpactNormal,8,Bed.Item});
        Foot.SupportMask|=1<<8;
        double Top=Print.Max.Z-Lift.Z;
        for(const auto& Band:Scan.Calves[2]) if(Band.Section<3)
            Top=FMath::Max(Top,Basis.TransformPosition(Foot.Rest[Band.Vertex]).Z);
        for(bool PastEnd:{false,true}) {
            ++Rig.Frame;
            FPart Pane;
            Pane.Kind=FPart::Loose;Pane.Finish=TEXT("market_pane");
            Pane.Size=V(.9,28.,12.);Pane.Angle=Rot(0.,90.,0.);
            Pane.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
            Pane.Center=Mid;
            Pane.Center.Y=Upper.Min.Y-2.;
            if(PastEnd) Pane.Center.X=Upper.Max.X+.5*Pane.Size.Y+2.;
            auto* Piece=Rig.Add(Pane);
            Rig.CaptureRelease(MakeArrayView(&Piece,1));
            Pane.Center.Y=Mid.Y+2.5;
            Piece->SetWorldLocation(Pane.Center,false,nullptr,ETeleportType::TeleportPhysics);
            Rig.ReadReceivers();
            const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
            FSoftTreads Touch;
            FStreet::FHeelStrike Blow{};
            const V Shift=CarryPad(Rig,Foot,Scan,2,Basis,FQuat::Identity,Scan.Pads[2],FCollisionQueryParams(),
                nullptr,Scale,FQuat::Identity,false,Touch,Blow,Bed,1./24.,true,nullptr,V::ZeroVector);
            double Ends=DBL_MAX,Cut=DBL_MAX;
            VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
                const V A=Track.Start.InverseTransformPosition(Mid),B=Frame.InverseTransformPosition(Mid);
                Chaos::FVec3 Normal;
                Ends=FMath::Min3(Ends,double(Hull.PhiWithNormal(A,Normal)),double(Hull.PhiWithNormal(B,Normal)));
                if(A.X*B.X<0.) Cut=FMath::Min(Cut,double(Hull.PhiWithNormal(FMath::Lerp(A,B,A.X/(A.X-B.X)),Normal)));
            });
            const double Gap=Piece->Bounds.GetBox().Min.Z-Top;
            const double Incoming=Track.End.GetLocation().Y-Track.Start.GetLocation().Y;
            const double Paid=Touch.Num()==1?Touch[0].Blocked:0.;
            UE_LOG(LogTemp,Display,TEXT("Braced shin past %d lower %.4f endpoints %.4f raw %.4f move %.4f contacts %d stroke %.4f incoming %.4f"),
                int(PastEnd),Gap,Ends,Cut,Shift.Size(),Touch.Num(),Paid,Incoming);
            Valid&=Bed.IsValidBlockingHit()&&Bed.GetComponent()==Deck&&Track.Continuous&&Gap>0.&&Ends>0.&&Ends<DBL_MAX&&Cut<DBL_MAX&&
                LooseTread(&Rig.Parts.FindChecked(Piece))&&!Rig.Parts.FindChecked(Piece).BearsPad(Foot)&&
                Shift.IsNearlyZero()&&Blow.Depth==0.&&Incoming>0.&&
                (PastEnd?Cut>0.&&Touch.IsEmpty():
                    Cut<-.3&&Piece->Bounds.GetBox().ComputeSquaredDistanceToPoint(Ankle)<FMath::Square(.58*Scale)&&
                    Touch.Num()==1&&Paid>0.&&Paid<=Incoming+.001&&Touch[0].Cut==Piece&&Touch[0].Bearing.Y>.99);
            Rig.Remove(Piece);
        }
        Pad=FCreature::FPad{};
        Foot.SupportMask=0;
        Foot.Plants.Reset();
        Deck->DestroyComponent();
    }
    Foot.Hide->SetWorldTransform(Previous);
    Foot.Body->SetSphereRadius(Radius);
    return Valid;
}

// A returning forepaw can take a tread with its old print still
// beyond two short uprights. Neither upright spans the diagonal.
bool CheckEndPrint(FStreet& Rig,V Base)
{
    bool Valid=true;
    for(bool Ends:{false,true}) {
        auto Lane=MakeUnique<FStreet>(Rig.Pawn);
        Lane->Frame=49;
        auto& Foot=Lane->Player;
        Foot.Mass=77.37f;
        Foot.Squeeze=1.f;
        const auto& Scan=Lane->LoadScan(TEXT("brute"))[0];
        const double Scale=Foot.FreeRadius();
        const FTransform Basis(FQuat::Identity,Base-Flat(Scan.Pads[1])*Scale,V(Scale));
        Lane->Spawn(Foot,Basis.TransformPosition(Up*.97),0);
        Foot.Hide->SetWorldTransform(Basis);
        Foot.Tendon->SetVisibility(false);
        Foot.Rest=Scan.P;
        Foot.Pose=Foot.Rest;
        Foot.Pigment.Init(FColor::White,Scan.P.Num());
        TArray<FTransform,TInlineAllocator<4>> Joints;
        for(auto& Pad:Foot.Pads) {Pad.Joint=FTransform::Identity;Joints.Add(Pad.Joint);}
        for(int i=0;i<Scan.P.Num();++i) if(Scan.Bones[i].R>=4&&Scan.Bones[i].R<=6)
            Foot.Pose[i]+=V(64.,64.,0.)*(Scan.PadInfluence(i,false)/Scale);
        const auto Prior=Foot.Pose;
        Foot.SkinStep=Lane->Frame;
        ++Lane->Frame;
        Foot.PublishSkin(Scan);
        auto* Ground=Lane->PrepareShape(TEXT("Cube"),TEXT("cement"),Base-Up*10.,V(600.,600.,20.),Rot::ZeroRotator);
        Lane->Solid(Ground,false);
        Foot.Pads[1].Support=Ground;
        Foot.Feet[7]=Basis.TransformPosition(Scan.Pads[1]);
        Foot.SupportMask=1<<7;
        TArray<UPrimitiveComponent*> Stops;
        if(Ends) for(V Axis:{V::ForwardVector,V::RightVector}) {
            FPart Stop;
            Stop.Kind=FPart::Prop;Stop.Finish=TEXT("iron");
            Stop.Size=V(14.,12.,32.);Stop.Angle=Axis.Rotation();
            Stop.Center=Base+Axis*44.+Up*16.;
            auto* Post=Lane->Add(Stop);
            Stops.Add(Post);
            const V At=Base+Up*9.;
            Valid&=Lane->Trace(At,At+Axis*64.,.31f,Foot.Body).GetComponent()==Post;
        }
        Foot.Pose=Foot.Rest;
        Foot.Deform(Scan,*Lane,1.f/24,&Basis,{},Joints);
        Foot.PublishSkin(Scan);
        const auto& Delivered=Foot.Hide->GetProcMeshSection(0)->ProcVertexBuffer;
        const double Stroke=Foot.PadSpeedLimit()/24.;
        double Travel=0.;
        // The three neighbours form a fully loaded face of the right sole.
        for(int i:{30698,31102,30703}) {
            const V Old=Basis.TransformPosition(Prior[i]),Aim=Basis.TransformPosition(Scan.P[i]);
            const V Now=Basis.TransformPosition(Delivered[i].Position);
            Valid&=Scan.PadInfluence(i,true)==1.&&!Lane->Trace(Old,Aim,.31f,Foot.Body).bBlockingHit&&
                !Lane->Trace(Old,Now,.31f,Foot.Body).bBlockingHit&&V::Dist2D(Aim,Now)<V::Dist2D(Aim,Old);
            Travel=FMath::Max(Travel,V::Dist2D(Old,Now));
        }
        UE_LOG(LogTemp,Display,TEXT("Sole diagonal ends %d travel %.3f of %.3f cm"),int(Ends),Travel,Stroke);
        Valid&=Travel<=Stroke+.1;
        for(auto* Post:Stops) Lane->Remove(Post);
        Ground->DestroyComponent();
        for(auto* Member:{Foot.Hide,Foot.Legs,Foot.Ribbons,Foot.Tendon,Foot.Fibres}) Member->DestroyComponent();
        Foot.Body->DestroyComponent();
    }
    return Valid;
}

// The joint can pass below the deck while its previous print is still
// above it. Measure the actual published stroke after pressure and slide.
bool CheckGrateFinish(FStreet& Rig,V Base)
{
    bool Valid=true;
    for(bool Beyond:{true,false}) {
        auto Lane=MakeUnique<FStreet>(Rig.Pawn);
        Lane->Frame=Beyond?49:51;
        auto& Foot=Lane->Player;
        Foot.Mass=32000.f;
        Foot.Facing=V::ForwardVector;
        const auto& Scan=Lane->LoadScan(TEXT("brute"))[0];
        const double Scale=Foot.FreeRadius();
        const V Home=Scan.Pads[3];
        const FTransform Basis(FQuat::Identity,Base-Flat(Home)*Scale,V(Scale));
        Lane->Spawn(Foot,Basis.TransformPosition(Up*.97),0);
        Foot.Hide->SetWorldTransform(Basis);
        Foot.Tendon->SetVisibility(false);
        Foot.Rest=Scan.P;
        Foot.Pigment.Init(FColor::White,Scan.P.Num());
        const FQuat Turn(Up,FMath::DegreesToRadians(60.));
        const V Out=Turn.RotateVector(V(-60.67,-186.47,224.54).GetSafeNormal());
        const V Along=(Up^Out).GetSafeNormal(),Across=Out^Along;
        const double Budget=Foot.PadSpeedLimit()/24.;
        const V Offered=Turn.RotateVector(V(-130.51,44.41,-33.03)).GetClampedToMaxSize(Budget);
        auto PoseAt=[&](V Travel) {
            Foot.Pose=Foot.Rest;
            for(int i=0;i<Scan.P.Num();++i) if(Scan.Bones[i].R>=10&&Scan.Bones[i].R<=12)
                Foot.Pose[i]+=Travel*(Scan.PadInfluence(i,false)/Scale);
        };
        PoseAt(Turn.RotateVector(V(-32.60,-133.58,176.35)));
        TArray<FTransform,TInlineAllocator<4>> PriorJoints;
        for(const auto& Pad:Foot.Pads) PriorJoints.Add(Pad.Joint);
        Foot.SkinStep=Lane->Frame;
        Foot.PublishSkin(Scan);
        if(Lane->InspectLimbTravel()) Lane->AuditPadTravel();
        const auto Old=Foot.Pose;
        ++Lane->Frame;
        FPart Deck;
        Deck.Kind=FPart::Loose;Deck.Finish=TEXT("EscapeLanding");
        Deck.Size=V(130.,474.,164.);
        Deck.Angle=FRotationMatrix::MakeFromXZ(-Along,-Out).Rotator();
        Deck.Center=Basis.TransformPosition(Home)-Along*145.+Across*(Beyond?433.:313.)+Out*79.;
        auto* Landing=Lane->Add(Deck);
        Lane->CaptureRelease(MakeArrayView(&Landing,1));
        Lane->ReadReceivers();
        const auto& Track=Lane->RigidReceivers.FindChecked(Landing);
        Valid&=Track.Continuous&&Track.Start.Equals(Track.End)&&Track.Step==Lane->Frame&&
            Foot.SkinStep+1==Lane->Frame&&!Foot.Pads[3].Support.IsValid();
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Shift=CarryPad(*Lane,Foot,Scan,3,Basis,FQuat::Identity,Home+Offered/Scale,FCollisionQueryParams(),
            nullptr,Scale,FQuat::Identity,true,Touch,Blow,{},1./24.,false,nullptr,V::ZeroVector);
        const V Step=Offered+Shift;
        Foot.Pads[3].Joint=FTransform(Step/Scale);
        Foot.Feet[9]=Basis.TransformPosition(Home)+Step;
        PoseAt(Step);
        FSoftTread Pressed[4]{};
        for(const auto& Hit:Touch) if(Hit.Exposed&&Hit.Blocked>Pressed[3].Blocked) Pressed[3]=Hit;
        Foot.Deform(Scan,*Lane,1.f/24,&Basis,Pressed,PriorJoints);
        Foot.PublishSkin(Scan);
        if(Lane->InspectLimbTravel()) Lane->AuditPadTravel();
        const auto& SkinPoints=Foot.Hide->GetProcMeshSection(0)->ProcVertexBuffer;
        int Raw=0,Routed=0,Final=0,Inside=0;
        double PriorDepth=0.,FinalDepth=0.,BeforeGrowth=0.,AfterGrowth=0.;
        VisitContactHulls(Landing->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
            const auto Into=Basis.GetRelativeTransform(Frame);
            for(int Id:Scan.Soles[3]) {
                const V A=Into.TransformPosition(Old[Id]),B=Into.TransformPosition(SkinPoints[Id].Position);
                auto Crosses=[&](V End) {
                    if(!FMath::LineBoxIntersection(Bounds,A,End,End-A)) return false;
                    const double Length=V::Distance(A,End);
                    Chaos::FReal T;
                    Chaos::FVec3 Point,Normal;
                    int32 Face=INDEX_NONE;
                    return Length>.0001&&Hull.Raycast(A,(End-A)/Length,Length,0.,T,Point,Normal,Face)&&T<Length;
                };
                const V Rest=Basis.TransformPosition(Scan.P[Id]);
                Raw+=int(Crosses(Frame.InverseTransformPosition(Rest+Offered)));
                Routed+=int(Crosses(Frame.InverseTransformPosition(Rest+Step)));
                Final+=int(Crosses(B));
                Chaos::FVec3 Normal;
                if(Bounds.IsInside(B)&&Hull.PhiWithNormal(B,Normal)<0.) ++Inside;
            }
            for(int First:Scan.LimbFaces[3]) if(Scan.PadFace(First)) {
                V A[3],B[3],Witness;
                for(int j=0;j<3;++j) {
                    const int Id=Scan.Index[First+j];
                    A[j]=Into.TransformPosition(Old[Id]);
                    B[j]=Into.TransformPosition(SkinPoints[Id].Position);
                }
                if(Bounds.Intersect(FBox(A,3))) PriorDepth=FMath::Max(PriorDepth,ProbeTriangle(Hull,A[0],A[1],A[2],Witness,0.));
                if(Bounds.Intersect(FBox(B,3))) FinalDepth=FMath::Max(FinalDepth,ProbeTriangle(Hull,B[0],B[1],B[2],Witness,0.));
            }
        });
        for(int First:Scan.LimbFaces[3]) if(Scan.PadFace(First)) for(int j=0;j<3;++j) {
            const int A=Scan.Index[First+j],B=Scan.Index[First+(j+1)%3];
            const double Rest=V::Dist(Scan.P[A],Scan.P[B]);
            BeforeGrowth=FMath::Max(BeforeGrowth,V::Dist(Old[A],Old[B])-Rest);
            AfterGrowth=FMath::Max(AfterGrowth,V::Dist(SkinPoints[A].Position,SkinPoints[B].Position)-Rest);
        }
        UE_LOG(LogTemp,Display,TEXT("Grate finish beyond %d raw %d routed %d final %d inside %d depth %.4f -> %.4f excess %.3f -> %.3f draw %.3f step %.3f budget %.3f contacts %d"),
            int(Beyond),Raw,Routed,Final,Inside,PriorDepth,FinalDepth,Scale*BeforeGrowth,Scale*AfterGrowth,Shift.Size(),Step.Size(),Budget,Touch.Num());
        Valid&=Foot.SkinStep==Lane->Frame&&PriorDepth<=.001&&FinalDepth<=.001&&Final==0&&Inside==0&&
            Shift.Size()<=Budget+.01&&Step.Size()<=Budget+.01&&Scale*AfterGrowth<=Budget+.01&&
            (Beyond?Raw==0&&Routed==0&&Touch.IsEmpty()&&Shift.IsNearlyZero():
                Raw>0&&Touch.Num()==1&&Touch[0].Cut==Landing&&Touch[0].Blocked>0.);
        Lane->Remove(Landing);
        for(auto* Member:{Foot.Hide,Foot.Legs,Foot.Ribbons,Foot.Tendon,Foot.Fibres}) Member->DestroyComponent();
        Foot.Body->DestroyComponent();
    }
    return Valid;
}

// A loose signal arm runs between the printed points of the rear foot.
// Take the measured transverse closure in the ankle frame. The support
// and cable controls see the same geometric crossing.
bool CheckLooseMast(FStreet& Rig,V Base)
{
    const auto& Scan=Rig.LoadScan(TEXT("brute"))[0];
    FCreature Foot;
    Foot.Body=Rig.Player.Body;
    Foot.Hide=Rig.Player.Hide;
    Foot.Mass=32000.f;
    Foot.Rest=Scan.P;
    Foot.Pose=Foot.Rest;
    const auto Previous=Foot.Hide->GetComponentTransform();
    const float Radius=Foot.Body->GetUnscaledSphereRadius();
    const double Scale=Foot.FreeRadius();
    const V Home=Scan.Pads[3];
    const FTransform Basis(FQuat::Identity,Base-Flat(Home)*Scale,V(Scale));
    Foot.Body->SetSphereRadius(Foot.FreeRadius());
    Foot.Hide->SetWorldTransform(Basis);
    Foot.Pads[3].Joint=FTransform::Identity;
    const V Ankle=Basis.TransformPosition(Home);
    bool Valid=true;
    enum class EArmPass { Free, Cable, End, Short, Planted };
    for(auto Lane:{EArmPass::Free,EArmPass::Cable,EArmPass::End,EArmPass::Short,EArmPass::Planted}) {
        ++Rig.Frame;
        const bool Braced=Lane==EArmPass::Planted,Past=Lane==EArmPass::End;
        FHitResult Bed;
        if(Braced) {
            auto* Deck=Rig.PrepareShape(TEXT("Cube"),TEXT("cement"),Base-Up*5.,V(600.,600.,10.),Rot::ZeroRotator);
            Rig.Solid(Deck,false);
            Bed=Rig.Trace(Ankle,Base-Up*5.,0.,Foot.Body);
            Valid&=Bed.IsValidBlockingHit()&&Bed.GetComponent()==Deck;
            Foot.Pads[3].Support=Deck;
            Foot.Pads[3].Instance=Bed.Item;
            Foot.Pads[3].Local=Deck->GetComponentTransform().InverseTransformPosition(Ankle);
            Foot.Plants.Add({Deck,Bed.ImpactPoint,Bed.ImpactNormal,9,Bed.Item});
            Foot.SupportMask|=1<<9;
        }
        FPart Arm;
        Arm.Kind=FPart::Loose;
        Arm.Finish=Lane==EArmPass::Cable?TEXT("rubber"):TEXT("iron");
        Arm.Size=V(13.,13.,1002.);
        Arm.BulkDensity=83./(Arm.Size.X*Arm.Size.Y*Arm.Size.Z);
        Arm.Angle=FRotationMatrix::MakeFromZ(V::ForwardVector).Rotator();
        Arm.Center=Ankle+V(Past?501.+AnkleGauge(Foot,Home)+2.:32.,47.,0.);
        auto* Piece=Rig.Add(Arm);
        Rig.CaptureRelease(MakeArrayView(&Piece,1));
        Piece->SetWorldLocation(Arm.Center-V::RightVector*42.,false,nullptr,ETeleportType::TeleportPhysics);
        Rig.ReadReceivers();
        const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Hip=Ankle+V::RightVector*Scale;
        const V Shift=CarryPad(Rig,Foot,Scan,3,Basis,FQuat::Identity,Home,FCollisionQueryParams(),
            Lane==EArmPass::Short?&Hip:nullptr,Scale,FQuat::Identity,false,Touch,Blow,Bed,1./24.,Braced,nullptr,V::ZeroVector);
        double Prior=DBL_MAX,Raw=DBL_MAX,Kept=DBL_MAX;
        VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
            Chaos::FVec3 Normal;
            const V A=Track.Start.InverseTransformPosition(Ankle),B=Frame.InverseTransformPosition(Ankle+Shift);
            Prior=Hull.PhiWithNormal(A,Normal);
            Raw=Hull.PhiWithNormal(Frame.InverseTransformPosition(Ankle),Normal);
            for(int j=0;j<=96;++j)
                Kept=FMath::Min(Kept,double(Hull.PhiWithNormal(FMath::Lerp(A,B,j/96.),Normal)));
        });
        const double Paid=Touch.IsEmpty()?0.:Touch[0].Blocked;
        UE_LOG(LogTemp,Display,TEXT("Loose mast %d prior %.4f raw %.4f kept %.4f shift %s contacts %d stroke %.4f"),
            int(Lane),Prior,Raw,Kept,*Shift.ToCompactString(),Touch.Num(),Paid);
        Valid&=Track.Continuous&&Track.Cable==(Lane==EArmPass::Cable)&&Piece->IsSimulatingPhysics()&&
            Prior>0.&&Prior<DBL_MAX&&(Past?Raw>0.:Raw< -1.3)&&Blow.Depth==0.&&
            (Touch.IsEmpty()||(Touch.Num()==1&&Touch[0].Cut==Piece&&Paid>0.&&Paid<=42.001))&&
            (Lane==EArmPass::Free?Kept>=0.&&Shift.Y<0.&&Shift.Size()<=Foot.PadSpeedLimit()/24.:Shift.IsNearlyZero());
        Rig.Remove(Piece);
        if(Braced) Foot.Pads[3].Support->DestroyComponent();
    }
    Foot.Hide->SetWorldTransform(Previous);
    Foot.Body->SetSphereRadius(Radius);
    return Valid;
}

// The loose shop upright just misses both bone centres. The edge
// of the printed sole and the lower calf cross it between poses.
bool CheckRailSweep(FStreet& Rig,V Base)
{
    ++Rig.Frame;
    FPart Bar;
    Bar.Kind=FPart::Wall;
    Bar.Finish=TEXT("wroughtIron");
    Bar.Size=V(25.,11.,283.);
    Bar.BulkDensity=FPart::HollowSteel;
    Bar.Center=Base+V(.062,0.,0.);
    auto* Piece=Rig.Add(Bar);
    Rig.Unbolt(Piece,Rig.Parts.FindChecked(Piece));
    Piece->SetWorldRotation(FQuat(Up,.000579),false,nullptr,ETeleportType::TeleportPhysics);
    Rig.CaptureRelease(MakeArrayView(&Piece,1));
    Piece->SetWorldLocationAndRotation(Base,FQuat::Identity,false,nullptr,ETeleportType::TeleportPhysics);
    Rig.ReadReceivers();
    const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
    bool Valid=Track.Continuous;
    // A torso fold just catches the near edge of a loose shop post.
    // By the time the point crosses the mid-plane it is past the side.
    int Grazes=0;
    VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Last,const FBox& Bounds) {
        const FLimbMotion Rail(Track.Start,Last);
        for(double Side:{-1.,1.}) for(bool Past:{false,true}) {
            auto At=[&](double X,double Y,double Z){return V(X*Side,Y,Z+(Past?80.:0.));};
            const V From[]={At(12.720,5.723,76.679),At(12.720,5.723,77.117),At(11.419,5.720,75.580)};
            const V To[]={At(18.217,-30.832,76.782),At(18.310,-29.278,77.002),At(18.766,-28.321,79.443)};
            const double Draw=14.784;
            const V Stop=At(18.766,5.72,79.443);
            V Seated[3]={To[0],To[1],To[2]};
            for(int j:{2,0,1}) {
                const V FreePoint=To[j]-V::RightVector*Draw;
                const V Press(To[j].X,Stop.Y,To[j].Z);
                Seated[j]=Rail.ReleasePatch(Hull,Bounds,From,Seated,j,FreePoint,Press,Draw);
            }
            const V Fitted=Seated[2];
            auto Depth=[&](const V (&Goal)[3]) {
                double Peak=0.;
                for(int k=0;k<=128;++k) {
                    const double T=k/128.;
                    const FTransform Pose=Rail.At(T);
                    V Face[3],Point;
                    for(int j=0;j<3;++j) Face[j]=Pose.InverseTransformPosition(FMath::Lerp(
                        Track.Start.TransformPosition(From[j]),Last.TransformPosition(Goal[j]),T));
                    Peak=FMath::Max(Peak,ProbeTriangle(Hull,Face[0],Face[1],Face[2],Point,0.));
                }
                return Peak;
            };
            V Exit[3];
            for(int j=0;j<3;++j) Exit[j]=To[j]+V(Side*11.,-Draw,0.);
            FSkinPlane Contact;
            const bool Blocked=Rail.Hold(Hull,Bounds,Seated,Exit,Contact,{},{},0.);
            const double Free=Depth(To),Held=Depth(Seated);
            UE_LOG(LogTemp,Display,TEXT("Rail graze %.0f cap %d free %.4f fitted %.4f step %.4f exit %d"),Side,
                int(Past),Free,Held,V::Dist(From[2],Fitted),int(!Blocked));
            Valid&=!Blocked&&Held<=.001&&(Past?(Free<=.001&&Fitted.Equals(To[2],.001)):
                (Free>.75&&V::DistSquared(From[2],Fitted)<V::DistSquared(From[2],To[2])));
            for(int j=0;j<3;++j) Valid&=Past?Seated[j].Equals(To[j],.001):
                V::DistSquared(Seated[j],From[j])<=V::DistSquared(To[j],From[j])&&
                V::DistSquared(Seated[j],Seated[(j+1)%3])<=V::DistSquared(To[j],To[(j+1)%3])+.001;
            ++Grazes;
        }
    });
    Valid&=Grazes==4;
    // Recorded in the upright's two local frames. Reflect each
    // outside triangle around the ankle to give the print its width.
    const V Old[]={V(-1.86,14.25,-71.90),V(-1.65,16.18,-70.89),V(-2.45,13.08,-71.62),
        V(.47,12.99,-59.63),V(1.63,13.15,-59.11),V(2.17,10.91,-60.44)};
    const V New[]={V(21.01,-22.48,-77.32),V(23.81,-21.95,-76.36),V(19.82,-23.39,-77.03),
        V(24.82,-22.24,-66.14),V(27.24,-22.74,-65.61),V(25.75,-24.78,-66.24)};
    FCreature Foot;
    Foot.Body=Rig.Player.Body;
    Foot.Hide=Rig.Player.Hide;
    const FTransform Basis(FQuat::Identity,Base,V(Foot.FreeRadius()));
    Foot.Hide->SetWorldTransform(Basis);
    for(double Side:{-1.,1.}) for(bool PastCap:{false,true}) {
        FScan Print;
        const V Home=Print.Pads[0]=Up*.063;
        const V Above=PastCap?Up*232.:V::ZeroVector;
        const V Start(16.,17.,-71.9),End(31.,-33.,-77.5);
        auto Mirror=[&](V P){return Above+V(P.X*Side,P.Y,P.Z);};
        const V Sole=Mirror(End)/Foot.FreeRadius();
        Foot.Pads[0].Joint=FTransform(Track.Start.GetRotation(),
            Basis.InverseTransformPosition(Track.Start.TransformPosition(Mirror(Start)))-Home);
        Foot.Rest.Reset();
        Foot.Pose.Reset();
        for(int i=0;i<12;++i) {
            const int j=i%6;
            const V A=i<6?Old[j]:2.*Start-Old[j]+Up*(2.*(Old[j].Z-Start.Z));
            const V B=i<6?New[j]:2.*End-New[j]+Up*(2.*(New[j].Z-End.Z));
            Foot.Pose.Add(Basis.InverseTransformPosition(Track.Start.TransformPosition(Mirror(A))));
            Foot.Rest.Add(Home+Mirror(B)/Foot.FreeRadius()-Sole);
            Print.P.Add(Foot.Rest.Last());
            if(j<3) Print.Soles[0].Add(i);
            else Print.Calves[0].Add({i,1,1.f,1.f});
        }
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Shift=CarryPad(Rig,Foot,Print,0,Basis,FQuat::Identity,Sole,FCollisionQueryParams(),
            nullptr,Foot.FreeRadius(),FQuat::Identity,true,Touch,Blow,FHitResult(),1./24.,false,nullptr,V::ZeroVector);
        double Cut[2]{},After=0.,Endpoint=0.;
        VisitContactHulls(Piece->BodyInstance,[&](const auto& Hull,const FTransform& Last,const FBox&) {
            const FLimbMotion Arc(Track.Start,Last);
            for(int k=0;k<=96;++k) {
                const double T=k/96.;
                const FTransform At=Arc.At(T);
                for(int Face=0;Face<4;++Face) {
                    V Raw[3],Held[3],Point;
                    for(int j=0;j<3;++j) {
                        const int Id=3*Face+j;
                        const V A=Basis.TransformPosition(Foot.Pose[Id]);
                        const V B=Basis.TransformPosition(Sole+Foot.Rest[Id]-Home);
                        Raw[j]=At.InverseTransformPosition(FMath::Lerp(A,B,T));
                        Held[j]=At.InverseTransformPosition(FMath::Lerp(A,B+Shift,T));
                    }
                    const double Depth=ProbeTriangle(Hull,Raw[0],Raw[1],Raw[2],Point,0.);
                    Cut[Face%2]=FMath::Max(Cut[Face%2],Depth);
                    if(k==0||k==96) Endpoint=FMath::Max(Endpoint,Depth);
                    After=FMath::Max(After,ProbeTriangle(Hull,Held[0],Held[1],Held[2],Point,0.));
                }
            }
        });
        const V Travel=Base+Mirror(End)-Track.Start.TransformPosition(Mirror(Start));
        UE_LOG(LogTemp,Display,TEXT("Rail sweep %.0f cap %d contacts %d sole %.4f shin %.4f ends %.4f after %.4f shift %s"),
            Side,int(PastCap),Touch.Num(),Cut[0],Cut[1],Endpoint,After,*Shift.ToCompactString());
        Valid&=Endpoint<.001&&After<.001&&(PastCap?
            Cut[0]<.001&&Cut[1]<.001&&Touch.IsEmpty()&&Shift.IsNearlyZero():
            Cut[0]>5.&&Cut[1]>4.&&Touch.Num()==1&&Touch[0].Cut==Piece&&Touch[0].Blocked>0.&&
            (Travel+Shift).SizeSquared()<Travel.SizeSquared());
    }
    Rig.Remove(Piece);
    // Breach 2277, front print 39524. Replay the published triangle for
    // comparison, but move the old print rigidly along its first corner's
    // stroke. Its stretched end shape must not become the next bind pose.
    const V PriorToe[]={V(12.02,-14.78,13.29),V(8.30,-15.14,13.73),V(11.14,-14.29,9.33)};
    const V SeenToe[]={V(-2.09,10.40,-24.74),V(-6.81,-8.09,-27.16),V(-2.98,11.06,-28.34)};
    const double Scale=Foot.FreeRadius();
    const float PreviousRadius=Foot.Body->GetUnscaledSphereRadius();
    Foot.Body->SetSphereRadius(Foot.FreeRadius());
    ++Rig.Frame;
    FPart Carton;
    Carton.Kind=FPart::Loose;Carton.Finish=TEXT("stock0");
    Carton.Size=V(19.81,19.81,31.54);Carton.Center=Base;
    Carton.UV=FLinearColor(.24f,.63f,1.f,1.f);
    auto* Goods=Rig.Add(Carton);
    Rig.CaptureRelease(MakeArrayView(&Goods,1));
    Rig.ReadReceivers();
    const auto& Packet=Rig.RigidReceivers.FindChecked(Goods);
    Valid&=Packet.Continuous&&Goods->IsSimulatingPhysics()&&FMath::IsNearlyEqual(Goods->GetMass(),.64f,.001f);
    for(int Lane:{0,1,2}) {
        const V Offset=Lane==1?V(14.,0.,0.):V::ZeroVector;
        const V Delta=(SeenToe[0]-PriorToe[0])*(Lane==2?-1.:1.);
        FScan Print;
        const V Home=Print.Pads[1]=Up*.063;
        const V Origin=(PriorToe[0]+Offset)/Scale;
        Foot.Pads[1].Joint=FTransform(FQuat::Identity,Origin-Home);
        Foot.Rest.Reset();Foot.Pose.Reset();
        V A[3],B[3];
        for(int j=0;j<3;++j) {
            A[j]=PriorToe[j]+Offset;B[j]=A[j]+Delta;
            Foot.Pose.Add(A[j]/Scale);
            Foot.Rest.Add(Home+Foot.Pose.Last()-Origin);
            Print.P.Add(Foot.Rest.Last());Print.Soles[1].Add(j);
        }
        FSoftTreads Touch;
        FStreet::FHeelStrike Blow{};
        const V Shift=CarryPad(Rig,Foot,Print,1,Basis,FQuat::Identity,Origin+Delta/Scale,FCollisionQueryParams(),
            nullptr,Scale,FQuat::Identity,Delta.Z<0.,Touch,Blow,FHitResult(),1./24.,false,nullptr,V::ZeroVector);
        double Seen=0.,Ends=0.,Cut=0.,After=0.,Full=0.,Seated=0.;
        VisitContactHulls(Goods->BodyInstance,[&](const auto& Hull,const FTransform& Last,const FBox& Bounds) {
            const FLimbMotion Arc(Packet.Start,Last);
            FSkinPlane Wall;
            TArray<double> Advances;
            int Tip=0;
            Full=Arc.HoldPad(Hull,Bounds,A,B,Wall,Tip,Advances,FSkinPlane::Clearance);
            const V Stop=Full>0.?Wall.Normal*Full:V::ZeroVector;
            for(int k=0;k<=96;++k) {
                const double T=k/96.;
                V Point;
                auto Depth=[&](const V* Goal,V Move) {
                    return ProbeTriangle(Hull,FMath::Lerp(A[0],Goal[0]+Move,T),FMath::Lerp(A[1],Goal[1]+Move,T),
                        FMath::Lerp(A[2],Goal[2]+Move,T),Point,0.);
                };
                if(!Lane) Seen=FMath::Max(Seen,Depth(SeenToe,V::ZeroVector));
                const double Raw=Depth(B,V::ZeroVector);
                if(!k||k==96) Ends=FMath::Max(Ends,Raw);
                Cut=FMath::Max(Cut,Raw);
                After=FMath::Max(After,Depth(B,Shift));
                Seated=FMath::Max(Seated,Depth(B,Stop));
            }
        });
        const double Budget=Foot.PadSpeedLimit()/24.;
        const double Paid=Touch.Num()==1?Touch[0].Blocked:0.;
        const double Kg=Paid>0.?FStreet::PointMass(Goods->BodyInstance,Touch[0].Contact,Touch[0].Bearing):0.;
        UE_LOG(LogTemp,Display,TEXT("Product toe %d seen %.4f ends %.4f raw %.4f after %.4f shift %.4f full %.4f seated %.4f budget %.4f paid %d %.4f pointkg %.4f"),
            Lane,Seen,Ends,Cut,After,Shift.Size(),Full,Seated,Budget,Touch.Num(),Paid,Kg);
        Valid&=Ends<.001&&Shift.Size()<=Budget&&(Lane?Cut<.001&&Shift.IsNearlyZero()&&Touch.IsEmpty():
            Seen>6.5&&Cut>7.&&Paid>0.&&Paid<=Budget&&Kg>0.&&Kg<=.641&&Touch[0].Cut==Goods&&Touch[0].Bearing.Y<-.99);
    }
    Rig.Remove(Goods);
    Foot.Body->SetSphereRadius(PreviousRadius);
    return Valid;
}

// A near-straight limb can put the knee inside an upright even when
// the sole and chest are clear. Use the remaining hinge arc. A common
// separating plane keeps the knee on the same side as the departing
// shin, without moving the ankle or stretching either bone.
void FStreet::ClearKnee(const FCreature& G,const FScan& Scan,int Leg,const FTransform& Before,
                        V Hip,FLegBend& Bend,const FCollisionQueryParams& Probe) const
{
    const auto& Basis=G.Hide->GetComponentTransform();
    const V Hinge=Basis.TransformPosition(Bend.Knee);
    // The compressed core is the RMS width in one direction across
    // the upper calf section. Use its previous posed centre as well.
    V Centre=V::ZeroVector,Previous=V::ZeroVector;
    double Square=0.;
    int Count=0;
    for(const auto& Fibre:Scan.Calves[Leg]) {
        const V X=Scan.P[Fibre.Vertex];
        if(FMath::Abs(X.Z-.456)>=.047) continue;
        Centre+=X;
        Square+=X.SizeSquared2D();
        Previous+=G.Pose[Fibre.Vertex];
        ++Count;
    }
    if(!Count) return;
    const double Spread=Square/Count-(Centre/Count).SizeSquared2D();
    // In a crawl the shin folds across the plane of travel. Both
    // transverse directions now sweep the edge of a moving bearing.
    const double Width=FMath::Sqrt(FMath::Max(.0,G.Squeeze?Spread:.5*Spread));
    const double Gauge=Width*Basis.GetScale3D().X;
    TArray<FOverlapResult> Surfaces;
    if(!World->OverlapMultiByChannel(Surfaces,Hinge,FQuat::Identity,ECC_Visibility,
        FCollisionShape::MakeSphere(FMath::Max(.31f,float(Gauge))),Probe)) return;
    const V Incoming=Before.TransformPosition(Previous/Count);
    const V Foot=Basis.TransformPosition(Bend.Ankle);
    const V Chord=(Bend.Ankle-Hip).GetSafeNormal();
    const V Old=V::VectorPlaneProject(Bend.Knee-Hip,Chord);
    const V Pivot=Bend.Knee-Old;
    for(const auto& Hit:Surfaces) {
        auto* Object=Hit.GetComponent();
        if(!Hit.bBlockingHit||!Object||!Object->IsPhysicsCollisionEnabled()) continue;
        const FReceiverPose* Receiver=nullptr;
        if(G.Squeeze) {
            // The crawl folds the knee outside the printed toe. A loose
            // bearing can reach the hinge even after the ankle yielded.
            const auto* Block=Parts.Find(Object);
            if(!Block||Block->Kind!=FPart::Loose||!Block->BearsPad(G)||Object==Held||
               Object==G.Grip.Get()||Object==G.Pads[Leg].Support.Get()) continue;
            Receiver=RigidReceivers.Find(Object);
            if(!Receiver||!Receiver->Continuous||Receiver->Step!=Frame) continue;
        } else if(Object->IsSimulatingPhysics()) continue;
        auto* Rigid=Object->GetBodyInstance(NAME_None,true,Hit.GetItemIndex());
        if(!Rigid) continue;
        const V Core=G.Pos();
        VisitContactHulls(*Rigid,[&](const auto& Hull,const FTransform& PartFrame,const FBox& Bounds) {
            const V Local=PartFrame.InverseTransformPosition(Basis.TransformPosition(Bend.Knee));
            if(Bounds.ComputeSquaredDistanceToPoint(Local)>Gauge*Gauge) return;
            Chaos::FVec3 Out;
            const double Gap=Hull.PhiWithNormal(Local,Out);
            if(Gap>=Gauge) return;
            // A trunk can already be through most of the compressed
            // calf while missing the centre. Sweep the leading surface
            // into this hull and retain the same approach-side witness.
            const V Tip=Gap<0.?Local:Local-Out*Gauge;
            const V Fixed[]={PartFrame.InverseTransformPosition(Foot),PartFrame.InverseTransformPosition(Core),
                             PartFrame.InverseTransformPosition(Incoming)};
            const V Moving[]={Tip,Tip,Tip};
            FSkinPlane Wall;
            if(Receiver) {
                // Transport the last posed shin through the moving
                // receiver. The foot and torso may flank opposite ends.
                const FLimbMotion Track(Receiver->Start,PartFrame);
                const V From=Track.Start.InverseTransformPosition(Incoming);
                if(!Track.Hold(Hull,Bounds,MakeArrayView(&From,1),MakeArrayView(&Tip,1),Wall)) return;
            } else if(!HoldSkinPatch(Hull,Bounds,Fixed,Moving,Wall)) return;
            const V Axis=Basis.InverseTransformVectorNoScale(PartFrame.TransformVectorNoScale(Wall.Normal));
            Bend.ClearTread(Hip,Axis,Width+(Wall.Height-(Fixed[0]|Wall.Normal))/Basis.GetScale3D().X);
            // Stop at the boundary of the anatomical half circle.
            if(((Bend.Knee-Pivot)|Old)<0.) {
                const V Side=Chord^Old;
                Bend.Knee=Pivot+(((Bend.Knee-Pivot)|Side)<0.?-Side:Side);
            }
        });
    }
    if(ControlRun&& &G==&Player) {
        const V Arrived=Basis.TransformPosition(Bend.Knee);
        if(!Arrived.Equals(Hinge,.01)) UE_LOG(LogTemp,Display,TEXT("Knee route %d leg %d from %s to %s width %.2f"),
            Frame-48,Leg,*Hinge.ToCompactString(),*Arrived.ToCompactString(),Gauge);
    }
}

// A longer foreleg covers more pavement per plant. Above adult
// length, cadence falls with the square root of the leg length.
double StridePace(const FCreature& G,const FStreetTuning& Tune)
{
    const double LengthRatio=G.FreeRadius()/88.;
    return LengthRatio<=1.?
        FMath::Lerp(double(Tune.HatchPace),1.,FMath::Clamp((LengthRatio-.431)/.569,0.,1.)):
        1.+Tune.GiantPace*(FMath::Min(2.75,FMath::Sqrt(LengthRatio))-1.);
}

// Velocity carried by the mantle while the rigid core changes speed.
static V MantleVelocity(const FCreature& G,V CoreSpeed)
{
    return CoreSpeed+G.RecoilRate+G.Recoil*14.;
}

// The loaded pad travels with the ground while the free pad reaches
// into the current. Opposing directions can cancel horizontal reach,
// but the two distances still advance the stroke and lift the shoulder.
static double StrokeDistance(const FCreature& G,V Net,double Seconds)
{
    if(!G.WadeCourse.IsSet()) return Net.Size();
    const V Swim=G.StrokeTravel(V::ZeroVector,Seconds);
    return Swim.Size()+(Net-Swim).Size();
}

static void PoseMuscle(FStreet& Street,FCreature& G,const FScan& Scan,double Effort,float Dt,float AfterImpact,
                       const FTransform& PriorFrame,TConstArrayView<FCreature::FPlant> LastPlants,V Incoming,V CoreTravel)
{
    // Keep scars in bind space. Only recompute the cut surface on a new injury.
    const bool Rebuild=G.ScarCount!=G.Wounds.Num();
    // The loaded limb and the living side of its wound share a spring.
    // Charge the damage immediately. Expose the bed only as the cut
    // recoils, leaving old scars and the amputated limb independent.
    const auto* Cut=G.CutCenter!=INDEX_NONE&&(Rebuild||!G.Incision.IsEmpty())?
        Street.Offcuts.Find(G.Torn.Get()):nullptr;
    double Held=Cut&&!Cut->Release.IsEmpty()&&Cut->Rate<=0.?FMath::Clamp(Cut->Extension,0.,1.):0.;
    // A partial wound has no detached leg spring. Propagate its
    // opening through the cut at the same rate as the body impulse.
    // Small nicks finish sooner because there is less tissue to cross.
    if(!G.Wounds.IsEmpty()&&G.Torn.IsValid()&&G.TearLinks.Num()==1&&G.TearLinks[0].Limb==INDEX_NONE) {
        const double Span=FCreature::ImpactDuration*G.Wounds.Last().Width;
        Held=1.-FMath::SmoothStep(.0,Span,double(G.TearTime+Dt));
    }
    if(Rebuild) {
        G.Incision.Reset();
        const bool Opening=Held>0.&&G.ScarCount>=0&&G.ScarCount+1==G.Wounds.Num()&&
            G.Rest.Num()==Scan.P.Num()&&G.Pigment.Num()==Scan.P.Num();
        G.Rest.SetNumUninitialized(Scan.P.Num());
        G.Pigment.SetNumUninitialized(Scan.P.Num());
        G.ScarCount=G.Wounds.Num();
        G.ExposedFascia.Reset();
        for(int i=0;i<G.Rest.Num();i++) {
            V P=Scan.P[i];
            double Depth=0,Lip=0,Bruise=0,FreshLip=0.,BarbLip=0.;
            double DrawDepth=0.,DrawLip=0.,DrawWidth=1.;
            for(const auto& W:G.Wounds) {
                const V D=(P-W.Site)/double(W.Width);
                // The long axis follows the fibre and tapers at both ends.
                // A raised, torn seam borders the deep wound and the bruise.
                double Noise=.056*FMath::Sin(27*P.Z+13*P.Y)+.038*FMath::Cos(44*P.X-23*P.Y);
                const double Dist=V(D.X,D.Y,D.Z*FCreature::FWound::Aspect).Size()+Noise;
                const double BedWeight=1.-FMath::SmoothStep(.25,FCreature::FWound::Rim,Dist);
                const double RimWeight=1.-FMath::SmoothStep(.01,.155,FMath::Abs(Dist-.53));
                // Pull the sheath back across the bruised skin.
                if(W.Barbed) {
                    const double Band=FMath::SmoothStep(.30,.48,Dist)*(1.-FMath::SmoothStep(.79,1.04,Dist));
                    BarbLip=FMath::Max(BarbLip,Band);
                    if(&W==&G.Wounds.Last()) FreshLip=Band;
                }
                Depth=FMath::Max(Depth,BedWeight);
                Lip=FMath::Max(Lip,RimWeight);
                Bruise=FMath::Max(Bruise,1-FMath::SmoothStep(.45,.86,Dist));
                if(BedWeight*W.Width>DrawDepth) {
                    DrawDepth=BedWeight*W.Width;
                    DrawWidth=W.Width;
                }
                DrawLip=FMath::Max(DrawLip,RimWeight*W.Width);
            }
            // A nick depresses the local surface. Pulling a paw all
            // the way towards the trunk can invert the loaded calf.
            if(DrawDepth>0.) {
                const V BedCentre=DrawWidth==1.?V(0,0,1):FMath::Lerp(P-Scan.N[i],V(0,0,1),DrawWidth);
                P=FMath::Lerp(P,BedCentre,DrawDepth*FCreature::FWound::Depth);
            }
            P+=Scan.N[i]*DrawLip*.095;
            // The plug exposes wet fascia on the moving lip. Part the clot
            // there, leaving the dark floor and the paid cut geometry intact.
            // The deepest bed wins where two wounds overlap.
            Depth*=1.-BarbLip*(1.-FMath::SmoothStep(.45,.90,Depth));
            Lip=FMath::Max(Lip,BarbLip);
            if(FreshLip>0.) {
                if(FreshLip>.5&&Depth<.5) G.ExposedFascia.Add(i);
                if(G.SkinFilm.IsValidIndex(i)&&G.SkinFilm[i].Y<0.)
                    G.SkinFilm[i].Y*=1.-.96*FreshLip;
            }
            const FColor Bed(255*(1-Depth),255*(1-Lip),255*(1-Bruise),255);
            if(Opening&&!G.Rest[i].Equals(P,1.e-6)) {
                const int Leg=CutRegion(Scan,i);
                if(Leg<0||!(G.Severed&(1<<Leg))) G.Incision.Add({i,G.Rest[i],P,G.Pigment[i],Bed});
            }
            G.Rest[i]=P;
            G.Pigment[i]=Bed;
        }
        if(G.UsesPads()&&G.Severed) CloseWounds(G,Scan);
    }
    for(const auto& Edge:G.Incision) {
        G.Rest[Edge.Vertex]=FMath::Lerp(Edge.Relaxed,Edge.Loaded,Held);
        // Fascia is exposed along the raised edge, muscle at depth.
        // Bruising is immediate and stays in the blue channel.
        FColor& Dye=G.Pigment[Edge.Vertex];
        Dye.R=FMath::RoundToInt(FMath::Lerp(double(Edge.Bed.R),double(Edge.Skin.R),Held));
        Dye.G=FMath::RoundToInt(FMath::Lerp(double(Edge.Bed.G),double(Edge.Skin.G),Held));
    }
    if(Held<=0.) G.Incision.Reset();
    const FTransform& Frame=G.Hide->GetComponentTransform();
    V Delta[13];
    FQuat LinkRotation[13];
    V ShoulderOffset[4]{};
    double BearingLoad[4]{};
    FSoftTread Pressed[4]{};
    TArray<FTransform,TInlineAllocator<4>> PriorJoints;
    if(G.UsesPads()&&!G.Curl)
        for(const auto& Pad:G.Pads) PriorJoints.Add(Pad.Joint);
    struct FFoldSeat {UPrimitiveComponent* Sheet;int Leg;};
    TArray<FFoldSeat,TInlineAllocator<2>> FoldSeats;
    const bool SampleStroke=!Street.Bursts.IsEmpty()&&G.UsesPads()&&!G.Curl&&!G.Squeeze&&Dt>0.f&&!G.Pose.IsEmpty();
    const V CoreSpin=SampleStroke?G.Body->GetPhysicsAngularVelocityInRadians():V::ZeroVector;
    // The leg that just absorbed the load may already be lifting.
    // A proposed new tread has not carried any of that impulse.
    double PadShare[4]{};
    bool CatchingPad[4]{};
    const bool AcceptingWeight=G.UsesPads()&&G.LandingBend>0.&&!G.Preload&&!G.Squeeze;
    // A missed swing can leave a directed step in flight after
    // the legs have unbent. Sample both sides before either lands.
    if(G.UsesPads()&&!G.Preload&&!G.Squeeze)
        for(int i=0;i<4;i++) CatchingPad[i]=G.Pads[i].StepTime>0.f&&!G.Pads[i].CatchShift.IsZero();
    if(AcceptingWeight) {
        double Sum=0.;
        for(const auto& Leg:LastPlants) if(Leg.Index>=6&&Leg.Index<10) {
            const double Upward=Leg.NormalForce*FMath::Max(.0,Leg.Normal.Z);
            PadShare[Leg.Index-6]+=Upward;
            Sum+=Upward;
        }
        // A slipping toe must not get a full brace just because
        // it was the last one touching the floor.
        const double Weight=G.Body->GetMass()*Street.Tune.Gravity;
        if(Sum>0.) for(double& Reaction:PadShare) Reaction/=FMath::Max(Sum,Weight);
    }
    TOptional<FHitResult> BellySeat;
    for(auto& Q:LinkRotation) Q=FQuat::Identity;
    int Injured=-1;
    if(G.Wounds.Num()) {
        V W=G.Wounds.Last().Site;
        Injured=(W.X<0?2:0)+(W.Y>0?1:0);
    }
    G.Limp=G.Wounds.IsEmpty()?0.f:FMath::Clamp((100.f-G.Mass)/78.f,0.f,.88f);
    if(G.InjuredStance()) G.Limp=FMath::Max(G.Limp,.58f);
    V Velocity=Flat(G.Body->GetPhysicsLinearVelocity());
    // Phase is measured in body radii. A juvenile travels as many
    // strides per second as an adult at a much lower road speed.
    // At adult road speed a giant is still walking. Use the same
    // reference as the drive so a glancing stop does not pull the
    // free diagonal out of a full running stroke in one frame.
    const double Running=G.UsesPads()?470.*FMath::Max(1.,StridePace(G,Street.Tune)):470.;
    const double Pace=G.UsesPads()?FMath::Min(Running,G.FreeRadius()*5.34):Running;
    const double Cadence=FMath::Min(1.,Velocity.Size()/Pace);
    const V FreeCourse=G.StrokeTravel(Velocity,1.);
    auto StrokeSpeed=[&](double Rate) {
        if(G.Severed) return FMath::Min(1.,Rate/(G.Radius()*1.97))*(1.-.56*G.Buckle);
        return FMath::Min(1.,Rate/Running)*(G.SupportingLoad?.18:1.);
    };
    const double ReachSpeed=StrokeSpeed(FreeCourse.Size());
    const double Speed=G.WadeCourse.IsSet()?StrokeSpeed(StrokeDistance(G,FreeCourse,1.)):ReachSpeed;
    const double Stroke=G.StrokeLoad();
    const double OnHeel=G.Swing>0?1.:FMath::Max(FMath::SmoothStep(.54,.91,double(G.Charge)),
        FMath::SmoothStep(.28,.48,double(G.Recovery)));
    const double Push=Stroke*G.Power;
    // The impact first unloads the receiving shoulder, then reaches
    // the haunches. Brace through that interval, even mid-stride.
    const double Arrest=FMath::SmoothStep(.04,.24,double(G.Stun));
    const double ImpactBend=FMath::Min(1.,G.Deflection+.47*G.Load)*Arrest;
    const double PushOff=G.Swing>0?(G.Connected?Stroke:FMath::SmoothStep(.0,.147,.32-G.Swing))*G.Power:0.;
    // A missed wrist is already coming back during the last half
    // of the swing. Pass its thrust to the forefeet over that interval.
    // A connected wrist still follows the receiver's braking clock.
    const double PushWeight=G.Swing<=0.f?0.:G.Connected?1.:
        FMath::SmoothStep(.0,.5*FCreature::SwingDuration,double(G.Swing));
    const double Drive=PushWeight>=1.?PushOff:FMath::Lerp(Push,PushOff,PushWeight);
    const bool Uncoiling=G.Swing>.16&&!G.Connected;
    const double ReleaseDraw=Uncoiling?1.-FMath::SmoothStep(.016,.131,.32-double(G.Swing)):1.;
    const double Windup=Uncoiling?G.Power*ReleaseDraw:FMath::SmoothStep(.09,.88,double(G.Charge));
    // Charge alone makes every opening identical up to the jab's
    // release. Show the planned stroke from the first weight transfer.
    const double Intention=Uncoiling?G.Power:Street.RivalDraw;
    const double DrawPhase=Uncoiling?ReleaseDraw:FMath::SmoothStep(.04,.31,double(G.Charge));
    const double CoilLoad=&G==&Street.Rival&&Intention>0.?
        (1.5*FMath::SmoothStep(.52,.98,Intention)-.50)*DrawPhase*(1.-G.Squeeze):0.;
    const double Deceleration=G.Swing>0.&&G.Connected?FMath::SmoothStep(.0,.063,double(G.ContactTime-G.Swing)):0.;
    const double ReturnBrake=(1.-PushWeight)*(.74*G.Returning()*G.Power);
    const double CatchLoad=Deceleration*G.Power+ReturnBrake;
    // The carrier's forward motion already advances the hip. Spend
    // only the remaining stride on rotation about the planted pads.
    const double Advance=FMath::Max(0.,Velocity|G.Facing);
    const double FollowThrough=FMath::Max(0.,(G.Recoil|G.Facing)+.031*(G.RecoilRate|G.Facing));
    const double ShiftRoom=(1.-FMath::SmoothStep(43.,G.Radius()*5.6,Advance))*
        (1.-FMath::SmoothStep(.018,.151,FollowThrough/G.Radius()));
    // A fractured shield stops pulling on the hand immediately.
    // The compressed shoulder and haunches unload over the same
    // interval that transfers the blow through the body.
    if(&G==&Street.Player&&Street.Held) {
        const double Mass=Street.Held->GetMass();
        const double Cargo=Mass/(G.PhysicalMass()+Mass);
        G.Flexor.GripHeft=Cargo*FMath::SmoothStep(.04,.31,double(Street.GripAge));
        G.Flexor.LiftDrive=FMath::SmoothStep(.35,.91,Street.ThrowTime/(.151+.48*Cargo));
        G.Flexor.UnloadAge=0.;
    } else if(G.Flexor.GripHeft>0.) {
        G.Flexor.UnloadAge+=Dt;
        if(G.Flexor.UnloadAge>=FCreature::ImpactDuration||G.Flexor.GripSpan.IsNearlyZero())
            G.Flexor.GripHeft=0.;
    }
    const double Heft=G.Flexor.GripHeft*(1.-FMath::SmoothStep(.0,double(FCreature::ImpactDuration),G.Flexor.UnloadAge));
    const double LiftDrive=G.Flexor.LiftDrive;
    const double SquatLoad=Heft*(1.-LiftDrive);
    // The wrist decelerates at the planted shoulder. Recover from the
    // hind feet, with a larger excursion for a heavier, longer stroke.
    const double Returning=G.DrivingStroke()?0.:G.Returning();
    const double StrokeLength=FMath::Clamp(((G.RetractFrom|G.Strike)/G.Radius()-1.)/3.,0.,1.);
    const double Recover=FMath::Sin(PI*Returning)*StrokeLength*G.Power;
    // A weight shift alone can move the pelvis by .13 radii. The
    // folds under the hindquarters deepen beyond that normal travel.
    const double LoadedPress=FMath::SmoothStep(.087,.317,-G.HipShift.X);
    const bool Clinging=&G==&Street.Player&&Street.Strand.Grip>0.;
    // SwingFeet already integrates the ongoing pull and the hanging
    // gait follows that load. As the tendon takes the body's weight,
    // remove the separate free-flight return to the last ankle pose.
    const double LineLoad=&G==&Street.Player&&Street.Strand.Stuck?
        Street.Strand.SupportedWeight(G.PhysicalMass()*FMath::Max(1.,double(-G.Body->GetWorld()->GetGravityZ()))):0.;
    const double RearSupport=((G.Pads[2].Support.IsValid()?1.:0.)+(G.Pads[3].Support.IsValid()?1.:0.))*.5;
    const double Decel=G.UsesPads()?RearSupport*FMath::Max(LoadedPress,Recover):0.;
    const V Resistance=Frame.InverseTransformVectorNoScale(G.Resistance);
    const double Strain=Resistance.Size();
    const V LoadAxis=Resistance.GetSafeNormal();
    const V AcrossLoad=Up^LoadAxis;
    // Roll the shoulder girdle over the heel carrying the reaction.
    // The loaded side drops and the free scapula sweeps up in an arc.
    const double HeelBank=FMath::Clamp(4.*(G.HipShift|AcrossLoad),-1.,1.);
    const FQuat Girdle=Strain>.001?FQuat(LoadAxis,-.31*HeelBank*Strain):FQuat::Identity;
    const double Settle=G.CrouchDepth()*(1.-G.Curl)*(1.-G.Squeeze);
    // The leg opposite the moving wrist carries the reaction. Transfer
    // support from the heel to the front pair as the opponent goes past.
    const bool Pivoting=&G==&Street.Player&&Street.Counter.Turning();
    const bool Sidestep=&G==&Street.Player&&G.Parry>0&&Street.Time-Street.Counter.DodgeAt<Street.Tune.StepTime;
    const double TurnLoad=Pivoting?.58+.42*FMath::SmoothStep(0.,.091,double(Street.Time-Street.Counter.Started)):
        Sidestep?.58:(&G==&Street.Player?1.-FMath::SmoothStep(.049,.437,double(Street.Time-Street.Counter.Released)):0.);
    // Before the wrist is caught the current sidestep supplies the
    // direction. The side and arc of a previous throw are stale.
    const double Through=Sidestep?0.:FMath::SmoothStep(12.,73.,Street.Counter.Arc);
    const double LeadSide=Sidestep?(Dir(G.Pos()-Street.Counter.DodgeOrigin)|(Up^G.Facing)):-Street.Counter.PlantSide;
    // The actual plant moment is integrated by Balance. Never flip
    // the whole pelvis when the second heel touches or leaves the road.
    const double WeightSide=LeadSide*(1.-2.*Through);
    const V ToRival=Pivoting?Street.Rival.Pos()-G.Pos():V::ZeroVector;
    const double YawRate=Pivoting?FMath::Clamp((ToRival^(Street.Rival.Body->GetPhysicsLinearVelocity()-Velocity)).Z/
        FMath::Max(1.,ToRival.SizeSquared2D()),-7.,7.):0.;
    const double Take=TurnLoad*(1.-.71*Through);
    // The leg spring already takes the downward reaction of a catch.
    // Turn the pelvis over that support without spending the vertical
    // travel a second time as the hand begins to carry the rival.
    const double Sink=FMath::Max(0.,Take-Settle);
    const double HipTravel=.169*Drive*ShiftRoom-.249*Windup-.168*ImpactBend-.151*SquatLoad-.24*Recover-.039*Decel;
    // Recoil is in world centimetres. The mantle retains its full
    // scale as the core squeezes and follows the roll frame in a curl.
    V Sway=Frame.InverseTransformVector(G.Recoil);
    if(G.Severed) Sway=Sway.GetClampedToMaxSize(.29);
    // The pelvis can carry past the ribs. Keep the arrested
    // shoulder close to the impact while the hind legs swing around.
    const double TwistLoad=FMath::SmoothStep(.01,.21,FMath::Abs(G.PelvicYaw));
    // A rung can sit one tread behind the contact at the chest.
    // Pitch the pelvis towards a real rear target before committing
    // either leg. This gives the recovering heel room to take the load
    // while the first is still planted. Both hips and the rump follow
    // the same rotation, without lengthening either bone.
    double Tuck=0.;
    if(Clinging&&G.UsesPads()&&G.LastSpeed.Z>0.) {
        for(int k=2;k<4;k++) {
            const auto& Rear=Street.Strand.Paws[k];
            V At=Rear.Point,Face=Rear.Normal;
            double Draw=Rear.Load;
            if(!Rear.Base.IsValid()||Draw<=0.) {
                // A peeling heel has stopped pushing. Its flexors are
                // still wound around the ankle as the wrists carry the
                // chest over the rim. Follow the actual free joint.
                if(Street.Strand.ClimbNormal.Z<=0.||!Street.Strand.LaunchVelocity.IsNearlyZero()||
                   Rear.Recover<=0.||!Rear.Adhesion(At,Face)) continue;
                At=Rear.Ankle;
                Draw=FMath::Min(1.,Rear.Strain)*FMath::SmoothStep(.0,.178,Rear.Recover);
            }
            if(Face.Z>.5) continue;
            const V Rest=Scan.Pads[k]-Up*Scan.Pads[k].Z;
            const V Gap=Rest-Frame.InverseTransformPosition(At);
            const double Depth=Gap|Frame.InverseTransformVectorNoScale(Face);
            Tuck=FMath::Max(Tuck,Draw*FMath::SmoothStep(.1,.51,Depth));
        }
        // Under a ledge the wrists roll out first. Let the pelvis
        // counter-rotate towards the loaded rear toes. Preserve that
        // bend even when the lip has arrested most of the ascent.
        const double Lip=FMath::Max(.0,-Street.Strand.ClimbNormal.Z);
        const double Motion=FMath::Max(.0,G.LastSpeed|Dir(Street.Strand.WallNormal));
        Tuck*=(.27+.54*Lip)*Street.Strand.Grip*
            FMath::SmoothStep(.0,.88,(G.LastSpeed.Z+Lip*Motion)/G.FreeRadius());
    }
    const FQuat HipTurn=FQuat(V::RightVector,-Tuck)*FQuat(Up,G.PelvicYaw);
    const V Spine=FRearCarry::Pivot();
    auto RotateHip=[&](V At){return HipTurn.RotateVector(At-Spine)-(At-Spine);};
    Sway+=G.HipShift*(.72-.59*TwistLoad);
    // Each closure transfers load to a forepad and the opposite
    // haunch. The stroke starts at the actual grip and arrives at
    // the ribs a fraction later. Keep the rear pads under the pelvis.
    const double Chews=G.Chew/FCreature::BitePeriod;
    const double BiteWeight=G.Feed*FMath::SmoothStep(.0,.13,double(G.Chew))*(1.-G.Squeeze);
    const double Swallow=BiteWeight*(.5-.5*FMath::Cos(2.*PI*(Chews-.24)));
    // The same jaw keeps the cut until it is swallowed or lost.
    const double ChewSide=BiteWeight*G.GripSide*G.JawLoad();
    const auto FeedingStroke=G.FeedingStroke();
    const V LocalMeal=Frame.InverseTransformVectorNoScale(FeedingStroke.Held?FeedingStroke.Offset:G.Ingest-G.Pos());
    const V TowardsMeal=BiteWeight>0.?Dir(LocalMeal):V::ZeroVector;
    const V HaulAxis=LocalMeal.GetSafeNormal();
    const double DrawFold=FeedingStroke.Gather*(1.-G.Squeeze)*(1.-FMath::SmoothStep(.0,.24,double(G.Chew)));
    const V FeedingShift=TowardsMeal*(.068*BiteWeight-.139*Swallow)+
        (Up^TowardsMeal)*(.082*ChewSide)-Up*(.071*BiteWeight-.077*Swallow);
    if(G.UsesPads()) Sway+=FeedingShift;
    if(TurnLoad>0.&&G.UsesPads())
        Sway+=V(-.17*Take,.187*WeightSide*TurnLoad,-.087*Sink);
    if(G.UsesPads()) {
        // The leg spring and the inertial lag of the torso share one
        // stroke. After a hard stop, let the legs take over as the
        // downward motion of the tissue dies away.
        const double Bend=Settle*G.PadSettle;
        const double Arrested=FMath::Min(Bend,FMath::Max(.0,-Sway.Z));
        Sway+=Resistance*.145-Up*(Strain*.115+Bend-Arrested);
        if(G.LandingBend>0.&&Sway.Z<0.) Sway.Z=G.PadSink(Sway.Z);
    }
    auto TrotAt=[&](double Rate) {
        return G.UsesPads()&&!G.Severed?FMath::SmoothStep(.16,.83,Rate)*
            (1.-G.Curl)*(1.-G.Squeeze)*(1.-G.Wading)*(1.-FMath::Clamp(TurnLoad+OnHeel,0.,1.)):0.;
    };
    const double Trot=TrotAt(Cadence);
    // At a glancing stop the free diagonal still has momentum. Keep
    // its track and lift on the same velocity between the measured
    // approach and exit. The stance and step clock use actual travel.
    const bool GroundStride=G.UsesPads()&&!G.Squeeze&&!G.Preload&&!Clinging&&
        !G.WadeCourse.IsSet()&&!LastPlants.IsEmpty();
    const bool InStride=GroundStride&&!G.Severed;
    const V CarriedCourse=InStride?FMath::ClosestPointOnSegment(Flat(MantleVelocity(G,Velocity)),
        Velocity,Flat(Incoming)):FreeCourse;
    const double CarriedRate=CarriedCourse.Size();
    const double SwingSpeed=StrokeSpeed(CarriedRate);
    const double SwingCadence=FMath::Min(1.,CarriedRate/Pace);
    const double SwingTrot=TrotAt(SwingCadence);
    // At a trot the pad already takes a full stride relative to
    // the animal's size. Draw the heel and rock the mantle at that
    // cadence too. Keep the actual speed of a walk, swim or carry.
    const bool FreeTrot=InStride&&!G.SupportingLoad&&!G.Wading;
    // The wrist loads the chest. Only the share carried by the
    // rear pair compresses the haunches. Count the paid vertical
    // reaction, including both heels during a change of support.
    double RearReaction=0.;
    if(FreeTrot&&Trot>0.) {
        for(const auto& Leg:LastPlants) if((Leg.Index==8||Leg.Index==9)&&Leg.Floor.IsValid())
            RearReaction+=Leg.NormalForce*FMath::Max(.0,Leg.Normal.Z);
        RearReaction=FMath::Clamp(RearReaction/FMath::Max(1.,double(G.Body->GetMass())*Street.Tune.Gravity),0.,1.);
    }
    const double TrunkRate=FreeTrot?FMath::Lerp(Speed,Cadence,Trot):Speed;
    const double SwingRate=FreeTrot?FMath::Lerp(SwingSpeed,SwingCadence,SwingTrot):SwingSpeed;
    const double LoadPhase=G.Phase*2.35;
    // Road speed can stay high while a heel takes the landing.
    // Spend the compressed share of the roll on that reaction,
    // as at the trailing wing roots. Recover the running cycle
    // as the brace extends without changing the stepping clock.
    const double RunningRoll=AcceptingWeight&&!Clinging?Trot*(1.-FMath::Clamp(G.LandingBend,.0,1.)):Trot;
    const double HipRoll=RunningRoll*FMath::Sign(Scan.Pads[3].Y)*FMath::Cos(LoadPhase-.29);
    const double HipRise=-Trot*.014*FMath::Cos(2.*LoadPhase-.43);
    // At low speed, give the unused part of the stride roll to the
    // heel taking the load. Rotate around the two sockets. Only move
    // their roots before fitting the bones, never the tread targets.
    const double BankShare=Clinging?0.:G.BearingShare();
    const double RearBank=BankShare*G.HeelMoment;
    const double LoadedRock=(1.-RunningRoll)*RearBank;
    const double WristBank=BankShare*G.WristMoment;
    const double SpineAngle=G.PadPitch*BankShare*G.LandingMoment;
    const FQuat SpineTurn(V::RightVector,SpineAngle);
    const V ChestAxis=WristBank!=0.?(Scan.Hips[0]+Scan.Hips[1])*.5:V::ZeroVector;
    const FQuat ChestBank(V::ForwardVector,G.PadRoll*WristBank);
    auto RollChest=[&](V At){return ChestBank.RotateVector(At-ChestAxis)-(At-ChestAxis);};
    const V HipAxis=LoadedRock!=0.?(Scan.Hips[2]+Scan.Hips[3])*.5:V::ZeroVector;
    const FQuat HipBank(V::ForwardVector,G.PadRoll*LoadedRock);
    auto RollHip=[&](V At){return HipTurn.RotateVector(HipBank.RotateVector(At-HipAxis)-(At-HipAxis));};
    // Both diagonals share one pelvic cycle. The sockets and mantle
    // must rise twice per stride, even as the stride radius changes.
    const double RootPhase=G.UsesPads()&&!G.Severed?LoadPhase:2.*G.Phase;
    Delta[0]=V(-Effort*.16,.083*TrunkRate*FMath::Sin(RootPhase),.08*TrunkRate*FMath::Cos(2.*RootPhase))+Sway;
    Delta[0]+=V(0.,.042*HipRoll,HipRise);
    // Fold during free fall. Sample a ballistic arc ahead of the core
    // and unfold the front and rear feet at different times on approach.
    double TimeToGround=1.;
    const double Dropping=G.UsesPads()&&!G.Curl&&!G.Plants.Num()?
        FMath::SmoothStep(92.,358.,-G.LastSpeed.Z):0.;
    const double Unbound=&G==&Street.Player?1.-Street.Strand.Grip:1.;
    const double Glide=&G==&Street.Player?Street.Web.Opening:0.;
    // A real braking support can be carrying the descent before the
    // sail closes. The other feet still have their free landing reach.
    const bool GlideBrake=Glide>0.&&InStride&&PadShare[0]+PadShare[1]+PadShare[2]+PadShare[3]>0.;
    const double Falling=Dropping*Unbound;
    const V Carry=Falling>0.?Frame.InverseTransformVectorNoScale(Flat(G.LastSpeed)):V::ZeroVector;
    const double FallScale=Falling>0.?FMath::Sqrt(Street.Tune.Gravity*G.FreeRadius()):1.;
    if(Falling>0.) {
        V Previous=G.Pos();
        for(int k=1;k<=4;k++) {
            const double T=.105*k;
            const V Future=G.Pos()+G.LastSpeed*T-Up*(.5*Street.Tune.Gravity*T*T);
            const auto Forecast=Street.Trace(Previous,Future,.84*G.Radius(),G.Body);
            // Predict the bearing of the swept core. At a join between
            // two slabs the chosen polygon can be a vertical side even
            // when the reaction on the sphere is straight up. The tread
            // traces still decide where each print can take weight.
            if(Forecast.bBlockingHit&&!Forecast.bStartPenetrating&&Forecast.Normal.Z>.51) {
                TimeToGround=(k-1.+Forecast.Time)*.105;
                break;
            }
            Previous=Future;
        }
    }
    // The first mouthful frees a forefoot, then its diagonal
    // support, before the other pair opens. Keep ordinary rolling
    // synchronous. Only the tread sweep can actually seat a foot.
    const bool OpeningPads=G.UsesPads()&&G.HatchFold>0.f&&G.Curl<=G.HatchFold;
    // A half-roll accepted for a jump can open within the dip.
    // Start the swept reach during that dip. A still-folded foot
    // remains free until the normal print and joint tests accept it.
    const bool RollRelease=G.Curl>0.f&&!G.HatchFold&&!Clinging&&G.Preload>0.f&&
        G.NextPreload(G.Curl/FCreature::UncurlRate,0.f)<=FCreature::ThrustBegin;
    double PadCurl[4]={G.Curl,G.Curl,G.Curl,G.Curl};
    if(OpeningPads) {
        constexpr int Order[]={0,3,1,2};
        const double Open=1.-G.HatchFold;
        // Leave the far heel tucked until the lead forefoot can take
        // weight. The inner diagonal passes through the middle of
        // that transfer without changing the duration of the first bite.
        constexpr double UnfoldAt[]={0.,.11,.22,.52};
        for(int j=0;j<4;++j)
            PadCurl[Order[j]]=1.-FMath::SmoothStep(UnfoldAt[j],1.-UnfoldAt[3-j],Open);
    }
    if(!G.UsesPads()) {
        // The mantle is suspended by the living socket at each root.
        // Pull the skin with the loaded knee. An injured root withdraws.
        for(int i=0;i<6;i++) {
            const double A=i*PI/3+PI/6;
            V Ray(FMath::Cos(A),FMath::Sin(A),0.);
            V Draw=Ray*(.037*FMath::Sin(6.*Street.Time+i));
            if(G.TendonCuts&(1<<i)) Draw-=Ray*.31+Up*.13;
            else if(G.LimbState.IsValidIndex(i)) {
                const auto& Leg=G.LimbState[i];
                const V Weight=Frame.InverseTransformPosition(Leg.Hinge)-V(0,0,.91);
                Draw+=Weight.GetClampedToMaxSize(1.)*.18;
                // The tripod loads each shoulder independently. Keep
                // some shear as a foot releases rather than snapping
                // its socket back up on the first frame of the stride.
                const double Lift=FMath::Min(1.47,double(Leg.Reaction));
                const V Pad=Frame.InverseTransformPosition(Leg.Tip);
                const V Along=V::VectorPlaneProject(Flat(Pad),Ray).GetClampedToMaxSize(.81);
                Draw+=(Along*.173+Up*(G.Form==2?.052:-.126))*Lift;
                if(G.Form==2&&!Clinging) Draw.Z-=Leg.SeatBend;
                Draw-=Ray*(Leg.Fold*.132);
            }
            // The six shoulder girdles descend with the core's
            // vertical inertia. Their lateral shear is more independent.
            const V Fall=G.Form==2?Up*FMath::Min(0.,Sway.Z):V::ZeroVector;
            Delta[i+1]=Draw+Delta[0]*.37+Fall*.53;
            Delta[i+7]=Draw*.46+Delta[0]*.64+Fall*.31;
        }
    } else for(int i=0;i<4;i++) {
        V Home=Scan.Pads[i];
        if(G.Severed&(1<<i)) {
            G.Pads[i].Support.Reset();
            V DrawBack(-Home.X*.23,-Home.Y*.23,.21+.09*FMath::Cos(3*G.Phase));
            Delta[i*3+1]=DrawBack*.64;
            Delta[i*3+2]=Delta[i*3+3]=DrawBack;
            Delta[0].Z-=.054+.042*Speed*FMath::Cos(G.Phase*2+i);
            continue;
        }
        double Phase=G.Phase*2.35+((i==0||i==3)?PI:0);
        const int Wounded=FMath::CountBits64(uint64(G.Severed));
        if(Wounded) {
            const int Earlier=i-FMath::CountBits64(uint64(G.Severed&((1<<i)-1)));
            Phase=G.Phase*2.83+Earlier*(2.*PI/FMath::Max(1,4-Wounded));
        }
        // During stance the road travels exactly one radius per unit
        // of phase beneath the hip. The cubic return matches that road
        // velocity at both ends, including the instant of toe-off.
        const double Half=PI*.5;
        const double Sweep=FMath::Fmod(Phase+Half,2.*PI)/Half-1.;
        const double Travel=Sweep<=1.?2.*Sweep-Sweep*Sweep*Sweep:2.-Sweep;
        if(PadCurl[i]>.05&&!RollRelease) {
            // A rolling body wraps its legs around the core.
            G.Pads[i]={};
            const V Draw=V(-Home.X*.47,-Home.Y*.47,.39)*PadCurl[i];
            Delta[i*3+1]=Draw*.28;
            Delta[i*3+2]=Draw*.67;
            Delta[i*3+3]=Draw;
            // Carry the unweighted ankle with the same joint as its
            // skin. The next sweep starts here even after a long roll.
            G.Pads[i].Joint=FTransform(FQuat::Identity,Draw);
            G.Feet[6+i]=Frame.TransformPosition(Home+Draw);
            continue;
        }
        // Transfer load through the rear feet. The run cycle cannot
        // lift a pad while it drives the shoulder. Large knockbacks
        // can still break contact when a leg runs out of reach.
        const bool Hind=i>=2;
        // Put the first diagonal back on the ground before the
        // opposite haunch runs out of reach during a lunge.
        const bool Leading=i==0||i==3;
        // The opposite foreleg takes the load as the hind pair push.
        const double Landing=FMath::Max(CatchLoad,ReturnBrake+PushWeight*FMath::SmoothStep(.0,.091,.32-double(G.Swing)));
        const double Crawl=FMath::SmoothStep(.0,.86,double(G.Squeeze));
        const double ForePull=Hind?0.:Crawl;
        // A spread mantle keeps the limbs trailing until the cast
        // finds a landing. Reach with the limbs ahead of the actual
        // drift. The tread probes still decide if they take any load.
        const double Lead=Falling>0.?(Dir(Home)|Dir(Carry))*FMath::Min(1.,Carry.Size()/FallScale):0.;
        const double Open=1.-FMath::SmoothStep(.025+.023*Lead,.34+.074*Lead,TimeToGround);
        const double Prepare=Glide*Falling*Open*FMath::SmoothStep(.0,.63,Lead);
        const double EffortOnFoot=FMath::Max(FMath::Max(Hind?.63*Crawl:ForePull,Prepare),FMath::Max3(FMath::Max(Hind?OnHeel:Landing,Arrest*(Hind?1.:.77)),
            TurnLoad*(Hind?1.:.77),Strain*(Hind?.92:.72)));
        const double BearingOnFoot=FMath::Max(EffortOnFoot,Settle*.73);
        const bool Loaded=BearingOnFoot>.48||G.Preload>0;
        // A halt requests the seat under the hip. Carrying the old
        // swing into that target would let the heel take load in air
        // instead of stepping back to the requested tread.
        const double SwingLift=FMath::Max(0.,FMath::Cos(Phase)-(Wounded?.085:0.));
        auto ArcLift=[&](double Rate,double Blend) {
            // A wading animal still has to drive its foot through the
            // current. Reserve the high recovery stroke for swimming.
            const double Swim=FMath::SmoothStep(.56,.94,double(G.Wading))*(1.-RearSupport);
            const double StepHeight=.39-.14*Blend+G.Wading*FMath::Lerp(.052,.31,Swim);
            return Rate*FMath::Lerp(SwingLift,SwingLift*SwingLift,Blend)*StepHeight*(1.-.73*Crawl);
        };
        const bool StancePhase=SwingLift==0.;
        constexpr double TreadTolerance=1.4;
        // The start speed is for breaking contact. A glancing impact can
        // slow the body below it while the free diagonal is still clear
        // of the road. Finish that arc only while both core and moving
        // leg retain clearance. At a stop the recovery below still wins.
        const bool FreeDiagonal=InStride&&!Loaded&&!G.Pads[i].Support.IsValid()&&!G.Pads[i].StepTime;
        const bool SwingPhase=!StancePhase&&!G.SupportingLoad&&(Speed>=.1||
            (FreeDiagonal&&ArcLift(FMath::Min(Speed,SwingSpeed),SwingTrot)*G.FreeRadius()>TreadTolerance));
        const bool CarriedStep=FreeDiagonal&&SwingPhase;
        const double LegTrot=CarriedStep?SwingTrot:Trot;
        const double Track=FMath::Lerp(FMath::Sin(Phase)*(CarriedStep?SwingSpeed:ReachSpeed)*(.59-.19*G.Wading),
            Travel*(Half/2.35),LegTrot);
        // A planted foot still tracks its actual support. The free
        // diagonal reaches into the stroke, even when carried backwards.
        const V& LegCourse=CarriedStep?CarriedCourse:G.Pads[i].Support.IsValid()?Velocity:FreeCourse;
        V Step=LegCourse.GetSafeNormal()*Track*G.Radius();
        // While crawling, the core descends between the elbows. Keep
        // all four pads in the contact solver and shorten the stride,
        // so the stance pair can push off a moving slab.
        // Reach from the shoulder to the next tread. A compressed
        // chest shortens the vertical stroke, freeing reach ahead of
        // the body. The two bones retain their individual lengths.
        const double Links=V::Distance(Scan.Hips[i],Scan.Knees[i])+V::Distance(Home,Scan.Knees[i]);
        const double Extend=ForePull*FMath::Min(.415,Links*.48);
        const V Crouching=V(Home.X*.057+Extend,Home.Y*.21,.59*G.Squeeze);
        double Shelf=0.;
        // The two elbows reach around different sides of the chest.
        // Leave the opposite palm its own patch on the ledge, including
        // while the player turns past a pad on a moving support.
        const V Outward=(Up^G.Facing)*FMath::Sign(Home.Y);
        const double HandWidth=ForePull*.36*G.FreeRadius();
        const auto* Partner=Hind?nullptr:&G.Pads[1-i];
        FTransform PartnerFrame;
        const bool OppositeHeld=HandWidth>0.&&Partner&&
            AttachmentFrame(Partner->Support.Get(),Partner->Instance,PartnerFrame);
        const V OppositeAt=OppositeHeld?PartnerFrame.TransformPosition(Partner->Local):G.Pos();
        auto Crowding=[&](V At) {
            if(HandWidth<=0.) return .0;
            const double Inside=HandWidth*.45-((At-G.Pos())|Outward);
            const double Overlap=OppositeHeld?HandWidth-V::Dist2D(At,OppositeAt):.0;
            return FMath::Max3(.0,Inside,Overlap);
        };
        // A wide, straight brace cannot rotate over a fixed toe.
        // Leave the hip some travel on the inside of a tight turn.
        const V Stance=V(Hind?-.141:.04,FMath::Sign(Home.Y)*.181,0.)*TurnLoad*(1.-.86*Through);
        const V SwingOver=Hind?RotateHip(Home):V::ZeroVector;
        auto& Hold=G.Pads[i];
        FTransform TreadFrame;
        if(!AttachmentFrame(Hold.Support.Get(),Hold.Instance,TreadFrame)) Hold.Support.Reset();
        if(Hold.Support.IsValid()||Crawl>0.) Hold.Drift=Hold.DriftRate=V::ZeroVector;
        const double FreeArc=(&G==&Street.Player&&!Hold.Support.IsValid()&&!Clinging)?
            FMath::SmoothStep(7.,32.,Street.Strand.Swing.Size()):0.;
        const double Frequency=Street.Tune.LegRecovery*(Hind?1.:1.38)*(1.-.41*FreeArc);
        const V PreviousDrift=Hold.Drift.GetClampedToMaxSize(.62*G.FreeRadius());
        Hold.Follow(AfterImpact,Frequency);
        const double FreeHeel=FMath::SmoothStep(.017,.16,
            (Hold.Drift.Size()+Hold.DriftRate.Size()/Frequency)/G.FreeRadius());
        const V AnkleDrift=Hold.Drift.GetClampedToMaxSize(.62*G.FreeRadius());
        V Target=Frame.TransformPosition(Home+Crouching*Crawl+Stance+SwingOver)+
            Step*((1.-BearingOnFoot)*(1.-FreeHeel))+AnkleDrift;
        // As adhesion releases above a parapet, the same wrist can
        // still push against its top. Offer the last confirmed point
        // to the normal tread probes. Never carry the attachment itself.
        bool Receiving=false;
        if(!Hind&&Clinging&&Street.Strand.ClimbNormal.Z>.8&&!Hold.StepTime&&
           Street.Strand.LaunchVelocity.IsNearlyZero()) {
            const auto& Hand=Street.Strand.Paws[i];
            V Seat,Face;
            if(!Hand.Base.IsValid()&&Hand.Adhesion(Seat,Face)&&Face.Z>.8) {
                const V Wrist=Seat+Face*(Home.Z*Frame.GetScale3D().Z);
                if(V::DistSquared(Hand.Ankle,Wrist)<FMath::Square(.16*G.FreeRadius())) {
                    Target=Wrist;
                    Receiving=true;
                }
            }
        }
        // Limit abduction in the plane of the pelvis. A sideways
        // slide past a corner used to add a full running stride to
        // the planted stance width, pulling the hind legs apart.
        const bool Plantar=Hind&&Crawl==0.&&!Pivoting&&!Sidestep;
        const double SpreadRoom=(FMath::Abs(Home.Y)+.22)*G.FreeRadius();
        if(Plantar) Target-=Outward*FMath::Max(0.,((Target-G.Pos())|Outward)-SpreadRoom);
        if(Crawl>0.) {
            // Search along the underside of the actual leg before probing
            // for a floor. A vertical cast alone can plant behind a wall,
            // where the skin solver has to pull the toe off its support.
            // Swing around a corner when possible, else tuck that pad in.
            const V Start=G.Pos();
            const V Run=Flat(Target-Start);
            const double Width=FMath::Max(2.,double(G.FreeRadius())*.118);
            V Foothold=V::ZeroVector;
            double Best=-DBL_MAX;
            for(double Angle:{0.,24.,-24.,47.,-47.}) {
                const V Route=Run.RotateAngleAxis(Angle,Up);
                const auto Hit=Street.Trace(Start,Start+Route,Width,G.Body);
                V Shift=Hit.bBlockingHit?Route*FMath::Max(.0,double(Hit.Time)-.028):Route;
                double Raise=0.;
                if(!Angle&&Hit.bBlockingHit&&ForePull>.5&&!Hit.bStartPenetrating) {
                    // Clear a low sill with the elbow before lowering
                    // the terminal pad. Do not reach through a joist.
                    const V Elbow=Start+Up*(G.FreeRadius()*.32*ForePull);
                    if(!Street.Trace(Start,Elbow,Width,G.Body).bBlockingHit) {
                        const V Over=Shift+Route.GetSafeNormal()*(2.45*Width);
                        if(!Street.Trace(Elbow,Elbow+Over,Width,G.Body).bBlockingHit) {
                            const V Above=Elbow+Over;
                            const auto Lip=Street.Trace(Above,Above-Up*(.69*G.FreeRadius()),Width,G.Body);
                            if(Lip.bBlockingHit&&!Lip.bStartPenetrating&&Lip.ImpactNormal.Z>.62&&
                                Lip.ImpactPoint.Z<=Start.Z+.11*G.FreeRadius()&&Over.Size()<=Run.Size()) {
                                Shift=Over;
                                Raise=Elbow.Z-Start.Z;
                            }
                        }
                    }
                }
                const double Crowded=Crowding(Start+Shift);
                const double Score=Shift.Size()-.65*(Shift-Run).Size()-3.4*Crowded;
                if(Score>Best) {Best=Score;Foothold=Shift;Shelf=Raise;}
                if(!Angle&&!Hit.bBlockingHit&&Crowded<=0.) break;
            }
            Target+=(Foothold-Run)*Crawl;
        }
        V& Foot=G.Feet[i+6];
        const V LastAnkle=Foot;
        const double PreviousZ=LastAnkle.Z;
        // A planted foot must stay within the remaining muscle's reach.
        // A compressed core travels below the shoulders. The forearm
        // and shin keep their full length when it passes under a ledge.
        const double LegSpan=G.FreeRadius()*FMath::Min(1.,Links);
        const double TreadRadius=FMath::Lerp(double(G.Radius()),FMath::Max(double(G.Radius()),LegSpan),Crawl);
        const double Slip=(Hind?TreadRadius:G.Radius())*((G.Severed?.72:.61)+BearingOnFoot*(Leading?.028:.139))+
            ForePull*G.FreeRadius()*(Leading?.31:.46);
        // A stop can request all four pads in the middle of a stride.
        // The cubic return stroke reaches twice the running speed
        // relative to the hip. If a free toe cannot get back in time,
        // swing from the last solved ankle before it can take load.
        // A pinned core is not running. A crawl stroke follows its
        // actual travel, but the arm keeps its full muscle reach.
        const double StrokeRange=2.*Dt*FMath::Max(Pace*(1.-Crawl),Incoming.Size2D());
        const double FootSpeed=G.PadSpeedLimit();
        const double StepRangeXY=FMath::Max(StrokeRange,FootSpeed*Dt*(Crawl?TreadRadius/G.Radius():1.));
        const auto* PriorSeat=Hold.Support.IsValid()?LastPlants.FindByPredicate([&](const FCreature::FPlant& Seat) {
            return Seat.Index==6+i&&Seat.Floor.Get()==Hold.Support.Get()&&Seat.Instance==Hold.Instance;
        }):nullptr;
        const bool PaidTread=PriorSeat&&PriorSeat->NormalForce>0.;
        const bool Settling=Settle>.025&&!G.Preload&&!Clinging&&!Crawl;
        const bool Unbracing=G.LandingRate<0.&&Settling;
        // Braking can compress the legs again before the other foot
        // arrives. The direction of the hip stroke cannot release the
        // tread carrying the load. Contact and joint limits still can.
        // A fresh vertical impact can need another catching step.
        // On compression retain the print when ground shear alone
        // accounts for the current knee bend.
        const bool Transferring=Unbracing||(Settling&&G.BrakeBend>=G.LandingBend);
        // A turn can send both outside feet into the air, just as a
        // straight landing can send both heels. Keep the loaded side
        // until another foot can take weight, even late in the rebound.
        const int InFlight=CatchingPad[i^1]+CatchingPad[i^2]+CatchingPad[i^3];
        const bool CarryPair=InFlight>=2&&!Clinging&&(Transferring||G.LandingRate<0.);
        // A missed swing throws one hand forward to catch the falling
        // chest. The other hand still carries its share until that
        // step lands. Keep the same reach and obstacle limits below.
        const bool Reeling=!Hind&&G.Swing<=0.f&&G.Charge<=0.f&&CatchLoad>0.&&StrokeLength>0.&&G.Flexor.Palm<=0.;
        const bool CatchingStroke=((G.Swing>0.f&&Loaded)||Reeling)&&!G.Connected&&!Clinging&&!Crawl;
        const bool PassingLoad=PaidTread&&(((Transferring||CatchingStroke)&&CatchingPad[i^1])||CarryPair);
        const bool Brace=Loaded||Receiving||PassingLoad||(G.Severed&&(G.Buckle>.78f||Speed<.1));
        bool Plant=PadCurl[i]<.05&&(Brace||!SwingPhase);
        // A loose surface sliding free of an unloaded foot cannot
        // supply shear. Release the old local anchor before choosing
        // a step. Keep the receiver in the ordinary tread and pad sweeps.
        if(InStride&&PriorSeat&&!PaidTread&&PriorSeat->TurnPressure<=0.&&Hold.Support->IsSimulatingPhysics()) {
            const V TreadTravel=TreadFrame.TransformPosition(Hold.Local)-LastAnkle;
            const V SlipStep=V::VectorPlaneProject(TreadTravel-CoreTravel,PriorSeat->Normal);
            if(SlipStep.SizeSquared()>FMath::Square(StepRangeXY)) Hold.Support.Reset();
        }
        if(Plant&&!StancePhase&&!Brace&&!G.SupportingLoad&&!Clinging&&!Crawl&&
           !Hold.Support.IsValid()&&!Hold.StepTime&&!LastPlants.IsEmpty()) {
            if(V::DistSquared2D(LastAnkle+CoreTravel,Target)>FMath::Square(StrokeRange)) {
                Hold.Release=LastAnkle;
                Hold.StartStep(i);
            }
        }
        // A heel can finish a catch in the middle of the free stroke
        // while the current carries the torso past it. Measure the error
        // relative to the carried body. Outside the stance range, use
        // the same swept return as a pad released after a hard landing.
        const bool SweptOff=Hind&&G.Wading>0.&&!G.WaterImpulse.IsNearlyZero()&&!Clinging&&!Crawl&&
            V::DistSquared2D(Target,LastAnkle+CoreTravel)>FMath::Square(Slip);
        const bool ReleaseStep=!Plant&&(Unbracing||SweptOff)&&Hold.Support.IsValid();
        // The cubic return has nonnegative ground speed (3 - 3*s*s).
        // Growth or a long brace can leave the actual heel ahead of
        // that curve. Lift from its receiver until the stroke catches
        // up and recover the width at the pace of the hip or foot.
        if(Hind&&InStride&&SwingPhase&&!Loaded&&!ReleaseStep&&!Hold.StepTime&&!FreeHeel&&
           (LegCourse|CoreTravel)>0.) {
            const V FromSeat=Hold.Support.IsValid()?TreadFrame.TransformPosition(Hold.Local):LastAnkle;
            const V Course=LegCourse.GetSafeNormal();
            const V ToStroke=Flat(Target-FromSeat);
            const double Progression=ToStroke|Course;
            const V Widen=ToStroke-Course*Progression;
            const double Transfer=FMath::Max(CoreTravel.Size2D(),Progression);
            Target+=Widen.GetClampedToMaxSize(Transfer)-Widen-Course*FMath::Min(Progression,0.);
        }
        auto PadReach=[&](V Heading) {
            const V Front=TreadFrame.TransformVectorNoScale(Hold.FootAxis);
            const V PatchAxis(Heading|Front,Heading|(Up^Front),0.);
            double SoleReach=0.;
            for(int Vertex:Scan.Soles[i]) if(Scan.P[Vertex].Z<.081)
                SoleReach=FMath::Max(SoleReach,(Scan.P[Vertex]-Home)|PatchAxis);
            return SoleReach*G.FreeRadius();
        };
        const bool FreeRebound=!Pivoting&&!Sidestep&&!G.Swing&&!G.Charge&&Hold.CatchShift.IsZero();
        auto LandingCatch=[&](V Relative) {
            // Centre the load halfway through the opposite foot's
            // recovery. The rear of the pad accepts the initial weight.
            const V Coast=Flat(Relative)*(.5*FCreature::FPad::Duration(i^1));
            const V AcrossPad=Coast.GetClampedToMaxSize(PadReach(-Coast.GetSafeNormal()));
            // The target already moved with the hip this tick. The free
            // step spends that tick below. A loaded print instead has
            // its own braking time and can release after the swing solve.
            const float LandingLead=FCreature::FPad::Duration(i);
            const V Intercept=Velocity*(PaidTread?LandingLead:FMath::Max(0.f,LandingLead-Dt))+AcrossPad;
            Hold.CatchShift=Flat(Target-Hold.Release)+Intercept.GetClampedToMaxSize(G.Radius()*1.04);
            Hold.StartStep(i,PaidTread?Street.Tune.Gravity:0.);
        };
        Foot=Target;
        if((Plant||ReleaseStep)&&Hold.Support.IsValid()) {
            const V AnchorPoint=TreadFrame.TransformPosition(Hold.Local);
            if(ReleaseStep) {
                // Measure the sole along the intended step, in the
                // frame where it landed. A one-frame travel limit
                // silently discarded the whole return stroke at low
                // frame rates. Outside this patch start a real step.
                const V Shift=Flat(Target-AnchorPoint);
                Plant=Shift.Size()<=PadReach(Shift.GetSafeNormal());
            }
            // Release before the hip has gone past the end of the leg.
            // Forecast only the outward speed relative to this support.
            const V Relative=Velocity-Hold.Support->GetComponentVelocity();
            // A loaded pad reaching into a landing cannot predict free
            // flight beyond the impact that prompted that same reach.
            const double LookTime=PaidTread&&Prepare>0.?FMath::Min(.048,TimeToGround):.048;
            const V Ahead=Target+(Loaded?Flat(Relative)*LookTime:V::ZeroVector);
            const double WidthNext=(AnchorPoint-G.Pos()-Flat(Relative)*.063)|Outward;
            // Keep the loaded foot under the crouch until it drives.
            // Only the walking forecast is suspended. The tread sweep
            // and joint limits below can still release the ankle.
            const bool Pushing=G.Preload>0.f&&!Hold.StepTime&&
                (G.Preload<=FCreature::ThrustBegin?PaidTread:Hold.DriveSpeed>0.);
            // A loaded carrier transfers weight before lifting the other
            // pad. Defer only the scheduled step. The tread sweep and
            // two-link reach below still decide whether the seat holds.
            const bool BearingLoadNow=G.SupportingLoad&&Plant&&!Hold.StepTime&&!G.Preload&&!Crawl&&!Clinging&&
                G.Pads[i^1].StepTime>0.f&&PaidTread;
            // The skeleton grows as soon as a bite lands, but the
            // core rises off a loaded tread over several steps. A rest
            // ankle drawn below its print by that unfinished rise is
            // not a request to step. Keep the actual pose, tread sweep
            // and joint limits. An ankle lifting away gets no credit.
            double PrintHeightError=Target.Z-AnchorPoint.Z;
            if(PrintHeightError<0.&&PaidTread&&!Crawl&&PriorSeat->Normal.Z>.5)
                PrintHeightError+=FMath::Clamp(double(G.FreeRadius())-G.Radius(),.0,-PrintHeightError);
            if(Pushing||PassingLoad||BearingLoadNow||(Plant&&(!Plantar||WidthNext<SpreadRoom)&&V::Dist2D(Ahead,AnchorPoint)<=Slip&&FMath::Abs(PrintHeightError)<Slip&&
               Crowding(AnchorPoint)<.082*G.FreeRadius())) {
                Foot=AnchorPoint;
                // The old palm may still be on a high tread even though
                // the next swing target would be below the lip.
                Shelf=FMath::Max(Shelf,FMath::Clamp(Foot.Z+.131*G.FreeRadius()-G.Pos().Z,
                    0.,ForePull*.32*G.FreeRadius()));
            }
            else if(!Hind&&ForePull>.5&&G.Pads[1-i].StepTime>0.f&&
                    V::Dist2D(Target,AnchorPoint)<=Slip+.17*G.FreeRadius()&&
                    FMath::Abs(Target.Z-AnchorPoint.Z)<Slip) Foot=AnchorPoint;
            else if(Hind&&TurnLoad>0.&&G.Pads[5-i].StepTime>0.f&&!Hold.StepTime) {
                // Both heels cannot take a recovery step together.
                // Keep the pivot down and let it skid only as far as
                // the leg requires to remain inside its working reach.
                Foot=Target+Flat(AnchorPoint-Target).GetClampedToMaxSize(Slip);
            } else if(!Hold.StepTime) {
                // A pad which leaves its anchor must swing to the new
                // tread even if the body unloaded during this step.
                // Replanting immediately teleports it by a full stride.
                Hold.Release=AnchorPoint;
                // A replant clears a fixed fraction of the limb length.
                // Use the same pendulum rate as the turn that freed it.
                // A landing or a deliberate counter has its own timing.
                if(Unbracing&&FreeRebound) LandingCatch(Relative);
                else Hold.StartStep(i,0.,InStride&&FreeRebound?G.LegSwingRate():1.);
                if(ReleaseStep&&Street.ControlRun&& &G==&Street.Player)
                    UE_LOG(LogTemp,Display,TEXT("Landing release %d leg %d span %.2f"),
                        Street.Frame-48,i,V::Dist2D(Target,AnchorPoint));
            }
        }
        // A running strike can outrun its last foothold. Carry the heel
        // through a short swing before the next plant. Stagger the pair.
        const double StepDuration=Hold.StepSpan>0.f?Hold.StepSpan:FCreature::FPad::Duration(i);
        const bool Catch=Hold.StepTime>0.f;
        double Progress=0.,Arch=0.;
        V LandingPoint=V::ZeroVector;
        if(Catch) {
            Hold.StepTime=FMath::Max(0.f,Hold.StepTime-Dt);
            const double T=1.-Hold.StepTime/StepDuration;
            // A step aims ahead in world space. Chasing the moving hip
            // produces a second surge just before contact. Ease out of
            // contact and into the new plant with a coasting interval.
            constexpr double Ramp=.19;
            const double Swing=T<Ramp?.5*T*T/Ramp:T>1.-Ramp?
                (1.-Ramp)-.5*FMath::Square(1.-T)/Ramp:T-.5*Ramp;
            // The outside heel has to land ahead of the travelling hip.
            // Account for rotation around the opposing wrist as well as
            // translation. Land across the arc, then rotate over the toe.
            const V StanceSpeed=Flat(Velocity)+(Up^(Target-G.Pos()))*YawRate;
            // A parrying heel is already crossing the road before the
            // wrist catches. Lead that travel before the intercept
            // instead of adding a second stride on the catch frame.
            const double LeadTime=Hind&&(Pivoting||Sidestep)?.049:0.;
            const V Ahead=(StanceSpeed*LeadTime).GetClampedToMaxSize(G.Radius()*.51);
            LandingPoint=Hold.CatchShift.IsZero()?
                Target+((Pivoting?StanceSpeed:Velocity)*Hold.StepTime+Ahead).GetClampedToMaxSize(G.Radius()*1.04):
                Hold.Release+Hold.CatchShift;
            Progress=Swing/(1.-Ramp);
            // A short recovery on wet paving skims the ground. A long
            // running step still has to clear the opposite ankle.
            const double Reach=V::Dist2D(Hold.Release,LandingPoint)/G.Radius();
            const bool FreeReplant=Hold.CatchShift.IsZero()&&!Unbracing;
            const double Lift=FreeReplant?.213:
                FMath::Lerp(.064,.207,FMath::SmoothStep(.04,.52,Reach));
            // A pad dragging back under a loaded torso cannot rise like
            // a free stride. The tread probe below still clears a kerb.
            const double Drag=Hold.CatchShift.IsZero()?0.:FMath::SmoothStep(.14,.57,Strain);
            // A replant leaves the planted tread at rest. Follow the
            // shoulder's unloading curve through the lift and return.
            // Squaring the sine keeps peak speed, height and duration.
            // A directed catch retains the incoming vertical motion.
            const double LiftArc=FMath::Sin(PI*T);
            Arch=G.Radius()*FMath::Lerp(Lift,.027,Drag)*(FreeReplant?LiftArc*LiftArc:LiftArc);
            Foot=FMath::Lerp(Hold.Release,LandingPoint,Progress);
            Foot.Z+=Arch;
            Plant=Hold.StepTime<=0.f;
            // The replant clock can expire inside the next free swing.
            // With the other heel bearing, let this arc clear the road
            // instead of pinning the ankle for a single contact. A directed
            // catch, braced landing or stopped stride still lands here.
            if(Plant&&Hind&&InStride&&SwingPhase&&!Brace&&!Unbracing&&!FreeHeel&&!G.Wading&&
               Hold.CatchShift.IsZero()&&ArcLift(Speed,Trot)*G.FreeRadius()>TreadTolerance&&
               LastPlants.ContainsByPredicate([i](const FCreature::FPlant& Seat) {
                   return Seat.Index==6+(5-i)&&Seat.Floor.IsValid();
               })) Plant=false;
            if(Plant) Hold.CatchShift=V::ZeroVector;
        }
        // A counterstep starts in world space. If the body is still
        // lunging, the chosen landing can already lie a full stride
        // behind the hip. Redirect the heel before probing so that
        // the planted pad and its two-link solve use the same point.
        const V RestFoot=Frame.TransformPosition(Home+Crouching*Crawl);
        const double ReturnReach=G.Radius()*.756;
        bool LongReturn=false;
        if(Catch) {
            const V Along=Flat(Foot-RestFoot);
            double Reach=ReturnReach;
            // A fully extended braking leg can begin outside the normal
            // return arc. Retain only its previous reach along that ray.
            // The joint stop below still enforces the real limit.
            // The landing spring can settle before the hind foot has
            // finished its booked return. Preserve that reach while
            // crossing the old print, even after the pelvis has risen.
            const bool ReturningHeel=Plantar&&!G.Preload&&!Clinging;
            if(CatchingPad[i]&&(Settling||ReturningHeel)&&StepDuration>FCreature::FPad::Duration(i)&&
               (Along|Hold.CatchShift)<0.) {
                const double CarriedReach=(LastAnkle+CoreTravel-RestFoot)|Along.GetSafeNormal();
                LongReturn=CarriedReach>Reach;
                Reach=FMath::Max(Reach,CarriedReach);
            }
            Foot+=Along.GetClampedToMaxSize(Reach)-Along;
            // A braking print is fixed in the street. Once the hip passes
            // it, carrying the old extension to touchdown drags the leg.
            // Recover only the trailing distance on the existing swing.
            if(CatchingPad[i]&&Speed>=.1&&!TurnLoad&&!G.Swing&&!G.Charge&&!Clinging&&!G.Wading) {
                const V StrideAxis=Dir(CoreTravel);
                const double Overrun=FMath::Min((RestFoot-LandingPoint)|StrideAxis,(RestFoot-Foot)|StrideAxis);
                Foot+=StrideAxis*(Progress*FMath::Max(.0,Overrun));
            }
        }
        if(HandWidth>0.&&Crowding(Foot)>.17*HandWidth) {
            // Tuck the free wrist and raise it out of the partner's
            // path. The clearance pass still fits it to the real slab.
            Foot+=Outward*Crowding(Foot)+Up*(HandWidth*.47);
            Plant=false;
        }
        auto* EarlierTread=Hold.Support.Get();
        const int EarlierSlot=Hold.Instance;
        // A loaded brace can run out of reach as the torso pivots.
        // Its first active replant still leaves from the moving tread.
        // Impulse-driven catches already have their own release arc.
        const bool BracedLift=EarlierTread&&InStride&&Brace&&Catch&&!Plant&&Hold.CatchShift.IsZero()&&PaidTread;
        const bool PaidTurn=EarlierTread&&Plant&&!TurnLoad&&!Clinging&&!Crawl&&PaidTread;
        Hold.Support.Reset();
        // A belly strike can stop the sphere before either heel lands.
        // The free pad still carries its incoming velocity. Spend its
        // stroke once, between sideways placement and reaching down.
        // A shard may hold the heel behind while the hips advance.
        // If the previous joint still owns this ankle, keep sweeping
        // from it through the return stroke, even outside the stance.
        // A new rig or a teleported body has no such continuous step.
        const double StanceRangeSq=FMath::Square(2.8*G.FreeRadius());
        const bool Tracking=V::DistSquared(LastAnkle,G.Pos())<StanceRangeSq||
            (CoreTravel.SizeSquared()<StanceRangeSq&&G.Pose.Num()==Scan.P.Num()&&
             PriorFrame.TransformPosition(Hold.Joint.TransformPositionNoScale(Home)).Equals(LastAnkle,.01));
        const bool OffGround=Tracking&&!EarlierTread&&!Clinging&&!G.Curl&&!Crawl&&LastPlants.IsEmpty();
        const bool Airborne=OffGround&&!Catch;
        const bool ArrestedFall=Airborne&&Incoming.Z<-FootSpeed&&G.LastSpeed.Z>Incoming.Z;
        // In the air both the hip and the previous impulse carry the
        // ankle. Ease toward the new stance once, then limit only the
        // active return and sweep the point the foot can actually reach.
        // On toe-off the heel still has its receiver's motion. Adding
        // the pelvis travel to the first free stroke lets the ankle
        // cover that extra distance in a single tick on the street.
        // A surviving leg still leaves its own print, even when the
        // missing leg has changed the order of the return strokes.
        const bool LeavingTread=BracedLift||(EarlierTread&&(Crawl||(GroundStride&&SwingPhase&&!Plant&&!Brace&&!Catch)));
        V CarriedPad=LeavingTread?TreadFrame.TransformPosition(Hold.Local):LastAnkle+CoreTravel;
        if(Airborne&&!ArrestedFall&&FreeHeel>0.&&LineLoad<1.) {
            CarriedPad+=AnkleDrift-PreviousDrift;
            Foot=FMath::Lerp(Foot,CarriedPad,FreeHeel*(1.-LineLoad)*FMath::Exp(-Frequency*AfterImpact));
        }
        // A turning hip can move the landing target by a whole leg
        // length in one tick. Spend the lateral stroke after selecting
        // the step, before probing the street and solving contacts.
        // A foot still on its holder travels with that surface.
        const bool Seated=EarlierTread&&Foot.Equals(TreadFrame.TransformPosition(Hold.Local),.01);
        // A request to brace after an impact is not yet a plant.
        // An unsupported ankle has to travel to that footprint too.
        const bool FreePad=!EarlierTread&&!G.Severed;
        auto ReturnCorrection=[&](V Goal) {
            const V Gap=Flat(Goal-CarriedPad);
            return Gap.GetClampedToMaxSize(StepRangeXY)-Gap;
        };
        // A crawl ray can find another side of a slab as the paw
        // leaves its print. Reach it from the carried ankle. A palm
        // still seated on a moving support follows that support.
        bool LimitedStep=Tracking&&!Seated&&!Clinging&&(!G.Curl||RollRelease)&&G.Pose.Num()==Scan.P.Num()&&
           (Crawl?!(G.Severed&(1<<i)):(!Brace||FreePad||BracedLift)&&!G.Wading&&
            (Catch||SwingPhase||InStride||((Airborne||G.Preload>0.)&&FreePad)));
        UPrimitiveComponent* HeelBlocker=nullptr;
        bool ObstructedReturn=false;
        if(LimitedStep) {
            V ReturnStep=ReturnCorrection(Foot);
            // An unforced withdrawal costs the same stroke as reaching.
            // If rubble closes on the returning limb, the shorter
            // route selected above still takes priority over that rate.
            const bool Inward=(Foot-G.Pos()).SizeSquared2D()<=(CarriedPad-G.Pos()).SizeSquared2D();
            if(Crawl&&!ReturnStep.IsNearlyZero()&&(Inward||!EarlierTread)) {
                const V From=G.Pos();
                const V Lane=From+Flat(Foot+ReturnStep-From);
                const double Width=FMath::Max(2.,double(G.FreeRadius())*.118);
                if(Street.Trace(From,Lane,Width,G.Body).bBlockingHit) {
                    // A shelf can close the level ray above a low return.
                    // Aim the same thick sweep down to the carried sole,
                    // with room for the cuff above the ankle probe.
                    const double HeelGauge=AnkleGauge(G,Home);
                    const V ReturnHeel=CarriedPad+Flat(Lane-CarriedPad);
                    const V LowLane=ReturnHeel+Up*FMath::Max(0.,Width-HeelGauge);
                    // A high heel can already be level with the core.
                    // Confirm a blocked cuff against the narrower ankle
                    // before shortening the stroke around a closing slab.
                    const bool CuffBlocked=LowLane.Z>=From.Z||Street.Trace(From,LowLane,Width,G.Body).bBlockingHit;
                    const auto HeelStop=Street.Trace(LastAnkle,ReturnHeel,HeelGauge,G.Body);
                    // The back of an intruding slab can reach the old
                    // ankle before the ankle starts to move. A sweep in
                    // the final pose alone would hold it on the far side.
                    auto BlocksReturn=[&](const FHitResult& Stop) {
                        auto* Barrier=Stop.GetComponent();
                        if(!Stop.IsValidBlockingHit()||!Barrier) return false;
                        if(!Barrier->IsSimulatingPhysics()) return true;
                        const auto* BarrierTrack=Street.RigidReceivers.Find(Barrier);
                        if(!BarrierTrack||!BarrierTrack->Continuous||BarrierTrack->Step!=Street.Frame) return false;
                        if(BarrierTrack->Start.Equals(BarrierTrack->End)) return true;
                        if(EarlierTread) return false;
                        // Accept a moving face only if no corner can overtake
                        // this free ankle on the way to the final plane.
                        const FLimbMotion BarrierMotion(BarrierTrack->Start,BarrierTrack->End);
                        const FBox& BarrierBox=BarrierTrack->Local;
                        const double BarrierSpan=BarrierBox.Min.GetAbs().ComponentMax(BarrierBox.Max.GetAbs()).Size();
                        const V BarrierShift=BarrierTrack->End.GetLocation()-BarrierTrack->Start.GetLocation();
                        const double BarrierSpeed=BarrierMotion.Travel(BarrierSpan,FMath::Abs(BarrierShift|Stop.Normal)).Speed;
                        return ((LastAnkle-Stop.Location)|Stop.Normal)>BarrierSpeed;
                    };
                    // When the whole old print is beyond the blocking face,
                    // sweeping it to the returning ankle crosses the case
                    // backwards. Compare both in the receiver's old pose.
                    auto ReturnFace=[&](const FHitResult& Stop) {
                        ObstructedReturn=true;
                        if(EarlierTread) return;
                        V Point=Stop.ImpactPoint,Axis=Stop.ImpactNormal;
                        auto* Barrier=Stop.GetComponent();
                        if(Barrier->IsSimulatingPhysics()) {
                            const auto& Old=Street.RigidReceivers.FindChecked(Barrier);
                            Point=Old.Start.TransformPosition(Old.End.InverseTransformPosition(Point));
                            Axis=Old.Start.TransformVectorNoScale(Old.End.InverseTransformVectorNoScale(Axis));
                        }
                        if(((LastAnkle-Point)|Axis)<HeelGauge) return;
                        for(int Id:Scan.Soles[i])
                            if(((PriorFrame.TransformPosition(G.Pose[Id])-Point)|Axis)>=0.) return;
                        HeelBlocker=Barrier;
                    };
                    // Going around the end can bring the heel closer
                    // to the chest than its destination. A wall between
                    // them still blocks the next step from that heel.
                    if(BlocksReturn(HeelStop)) {
                        ReturnFace(HeelStop);
                        // A clear ankle approaching the near face cannot
                        // plant on the lower tread beyond it. Spend only
                        // the clear fraction of this return. A receiver
                        // already closing on the heel still carries it.
                        const V Approach=ReturnHeel-LastAnkle;
                        const double HeelTravel=FMath::Max(.0,HeelStop.Distance-.15);
                        const V Edge=LastAnkle+Approach.GetSafeNormal()*HeelTravel;
                        ReturnStep=Flat(Edge-Foot);
                        // Pull along the face toward the chest. The slide
                        // spends only the unused part of this stroke. Test
                        // the chord too, since the wrist follows it directly.
                        const V Along=(Up^HeelStop.Normal).GetSafeNormal();
                        const double Spare=StepRangeXY-Flat(Edge-CarriedPad).Size();
                        if(Spare>0.&&!EarlierTread&&!Along.IsZero()&&((From-Edge)|HeelStop.Normal)<0.) {
                            const V Slide=Along*FMath::Clamp((From-Edge)|Along,-Spare,Spare);
                            const auto Side=Street.Trace(Edge,Edge+Slide,HeelGauge,G.Body);
                            const V Draw=Side.bBlockingHit?Slide.GetClampedToMaxSize(FMath::Max(.0,Side.Distance-.15)):Slide;
                            if(!Draw.IsNearlyZero()&&!Street.Trace(LastAnkle,Edge+Draw,HeelGauge,G.Body).bBlockingHit) {
                                ReturnStep+=Draw;
                                Plant=false;
                            }
                        }
                    } else if(Inward&&HeelStop.bBlockingHit) LimitedStep=false;
                    else if(Inward&&CuffBlocked&&Street.Trace(From,ReturnHeel,HeelGauge,G.Body).bBlockingHit) {
                        // Test the bent arm at the paid step. A beam can
                        // block the chest ray under an already raised elbow.
                        const V Elbow=From+Up*Shelf;
                        LimitedStep=Shelf>0.&&!Street.Trace(From,Elbow,Width,G.Body).bBlockingHit&&
                            !Street.Trace(Elbow,ReturnHeel,Width,G.Body).bBlockingHit;
                        // A low shelf can screen the carried ankle even
                        // when the forearm can bend down at its intended
                        // print and withdraw along the open lane below.
                        if(!LimitedStep&&ReturnHeel.Z<From.Z) {
                            const V Bend=ReturnHeel+Flat(Foot-ReturnHeel);
                            LimitedStep=!Street.Trace(From,Bend,HeelGauge,G.Body).bBlockingHit&&
                                !Street.Trace(Bend,ReturnHeel,HeelGauge,G.Body).bBlockingHit;
                        }
                        // A short step can stop clear of the cabinet even
                        // though the full return would cross it. The blocked
                        // cuff must not authorize that longer stride.
                        if(!LimitedStep&&!EarlierTread) {
                            const V Destination=ReturnHeel+Flat(Foot-ReturnHeel);
                            const auto FullStop=Street.Trace(LastAnkle,Destination,HeelGauge,G.Body);
                            LimitedStep=BlocksReturn(FullStop);
                            if(LimitedStep) ReturnFace(FullStop);
                        }
                    }
                }
            }
            if(LimitedStep) Foot+=ReturnStep;
        }
        const V CarriedAnkle=LastAnkle+Incoming*Dt;
        if(ArrestedFall) Foot=CarriedAnkle+(Foot-CarriedAnkle).GetClampedToMaxSize(FootSpeed*Dt);
        // Lean moves the unloaded side up by more than half a radius.
        // Probe from above the ankle with respect to the core, so a
        // rotated foot cannot start its cast inside the road.
        const double Reach=TreadRadius*(G.Severed||Loaded?1.18:.77);
        V High=Foot+Up*Reach,Low=Foot-Up*Reach;
        if(G.Severed||Crawl>0.) {
            // A compressed animal probes from the exposed route at
            // core height. Raising the origin beyond it starts the cast
            // embedded in the very ceiling that forced it to crawl.
            High.Z=FMath::Lerp(FMath::Max(High.Z,G.Pos().Z+G.Radius()*.19),G.Pos().Z+Shelf,Crawl);
            const double Depth=FMath::Lerp(1.34*G.Radius(),.94*TreadRadius,Crawl);
            Low.Z=FMath::Max(Low.Z,G.Pos().Z-Depth);
        }
        // A centre ray can slip between two blocks even though
        // the toe and heel both meet stone. Probe the bearing patch.
        // A loose meal can be pressed aside. It cannot lift the pelvis
        // by its full height in one step. Probe down to a load-bearing
        // surface and keep the intervening pieces for the toe reaction.
        FCollisionQueryParams Probe;
        Probe.AddIgnoredComponent(G.Body);
        // Looking through a loose cut to find the street must not
        // remove it from the approaching foot and shin sweeps.
        FCollisionQueryParams TreadQuery=Probe;
        FSoftTreads Soft;
        FStreet::FHeelStrike PadBlow;
        auto BearingAt=[&](V Shift,double Radius) {
            FHitResult Hit;
            V Top=High+Shift;
            for(;;) {
                const auto Gauge=FCollisionShape::MakeSphere(Radius);
                Street.World->SweepSingleByChannel(Hit,Top,Low+Shift,FQuat::Identity,ECC_Visibility,Gauge,TreadQuery);
                auto* Object=Hit.GetComponent();
                const auto* Part=Street.Parts.Find(Object);
                // A downward sample can see the upper skin of an overhang
                // while the returning pad is under it. Check the approach
                // in the actual receiver's frame before accepting that top.
                if(Tracking&&Object&&Hit.IsValidBlockingHit()&&Hit.ImpactNormal.Z>.5&&Hit.ImpactPoint.Z>PreviousZ&&
                   !(Seated&&Object==EarlierTread&&Hit.Item==EarlierSlot)) {
                    const V PriorPoint=LastAnkle+Shift;
                    V From=PriorPoint;
                    if(Object->IsSimulatingPhysics())
                        if(const auto* M=Street.RigidReceivers.Find(Object);M&&M->Continuous&&M->Step==Street.Frame)
                            From=M->End.TransformPosition(M->Start.InverseTransformPosition(PriorPoint));
                    auto* Body=Object->GetBodyInstance(NAME_None,true,Hit.Item);
                    FHitResult Face;
                    if(Body&&Body->Sweep(Face,From,Hit.ImpactPoint,FQuat::Identity,Gauge,false)&&!Face.bStartPenetrating) {
                        // A loose sheet can slide across the pad edge first.
                        // The sole sweep still takes that collision and pays
                        // the reaction. It cannot also carry the heel on top.
                        if(Part&&Part->Kind==FPart::Loose&&LoosePlate(*Part)&&Face.ImpactNormal.Z<.5&&
                           ((From-PriorPoint)|Face.ImpactNormal)>0.) {
                            TreadQuery.AddIgnoredComponent(Object);
                            continue;
                        }
                        if(Face.ImpactNormal.Z<-.5&&Top.Z>PreviousZ&&PreviousZ>(Low+Shift).Z) {
                            Top.Z=PreviousZ;
                            continue;
                        }
                    }
                }
                if(!Part||Part->Kind!=FPart::Meat||Part->BearsPad(G)||!Object->IsSimulatingPhysics()) break;
                TreadQuery.AddIgnoredComponent(Object);
                // The probe sees through loose cuts to find the road.
                // Only an actual closing stroke transfers momentum.
                if(!Part->LooseCut()) Soft.Add({Object,Hit.ImpactPoint});
            }
            return Hit;
        };
        V StoppedStroke=V::ZeroVector;
        // The pad can find a curb, but not stand on a bonnet above
        // the entire swing. Sweep the width of the toe into the side
        // of a high obstacle before choosing the support below it.
        if(Tracking&&Crawl==0.) {
            const double Width=G.Radius()*.16;
            const double Rise=FMath::Max(PreviousZ,Foot.Z)+G.Radius()*.235;
            if(High.Z>Rise) High.Z=Rise;
            // A planted foot already reached the far side of the
            // obstacle. Sweeping it again from the chest as the body
            // settles can replant it several metres away on that same
            // floor. Follow the ankle as the support moves under it.
            const V Depart=Seated?LastAnkle:G.Pos();
            const V From(Depart.X,Depart.Y,Rise);
            FHitResult Edge;
            Street.World->SweepSingleByChannel(Edge,From,High,FQuat::Identity,
                ECC_Visibility,FCollisionShape::MakeSphere(Width),Probe);
            // A free heel can straddle a low obstacle as the chest
            // lands on it. If the entire old gauge is past the near
            // face, sweep the remaining step from that heel. The
            // chest ray would pull it back through the obstacle.
            if(!Seated&&Edge.bBlockingHit&&!Edge.bStartPenetrating&&Edge.ImpactNormal.Z<.54) {
                const V PriorToe(LastAnkle.X,LastAnkle.Y,Rise);
                // At a grazing contact the tangent can span well past
                // the obstacle. If backing up to the chest hit costs
                // more travel than the step, test the actual toe path.
                const bool Backtrack=V::DistSquared2D(Edge.Location,High)>V::DistSquared2D(PriorToe,High);
                if(Backtrack||((PriorToe-Edge.ImpactPoint)|Edge.ImpactNormal)<-Width) {
                    FHitResult StepHit;
                    Street.World->SweepSingleByChannel(StepHit,PriorToe,High,FQuat::Identity,
                        ECC_Visibility,FCollisionShape::MakeSphere(Width),Probe);
                    if(StepHit.bStartPenetrating&&StepHit.PenetrationDepth>0.f) {
                        // A moving obstacle can already overlap the toe
                        // gauge. Recover on its own side, then sweep the
                        // rest of that step against all the nearby faces.
                        const V ClearToe=PriorToe+StepHit.Normal*(StepHit.PenetrationDepth+.15);
                        Street.World->SweepSingleByChannel(StepHit,ClearToe,High,FQuat::Identity,
                            ECC_Visibility,FCollisionShape::MakeSphere(Width),Probe);
                    }
                    if(StepHit.bStartPenetrating) {
                        // Still wedged. Leave this step unloaded and let
                        // the full sole solve contact from the prior toe.
                        const V Wait=Flat(PriorToe-High);
                        Foot+=Wait;High+=Wait;Low+=Wait;
                        Plant=false;
                    }
                    Edge=StepHit;
                }
            }
            if(Edge.bBlockingHit&&!Edge.bStartPenetrating&&Edge.ImpactNormal.Z<.54) {
                const V Retreat=Flat(Edge.Location-High);
                if(Seated) Plant=false;
                else {
                    HeelBlocker=Edge.GetComponent();
                    StoppedStroke=-Retreat;
                }
                Foot+=Retreat;
                High+=Retreat;
                Low+=Retreat;
            }
        }
        // The support is cleared before the new floor probe. A seated
        // heel still belongs to the old tread until it lifts or loses
        // reach. Only an unseated step follows the hip's width limit.
        if(Plantar&&!Seated) {
            const V Back=Outward*FMath::Max(0.,((Foot-G.Pos())|Outward)-SpreadRoom);
            Foot-=Back;High-=Back;Low-=Back;
        }
        // During the wall stroke the pad has one owner. A free hand
        // cannot acquire a second tread from a downward probe against
        // a balcony or mast. The planted wall solver handles the lip
        // until the body turns back onto its feet.
        const bool Suspended=&G==&Street.Player&&Street.Strand.Grip>0.&&
            Street.Strand.ClimbNormal.Z<.72;
        if(Suspended) Plant=false;
        auto Floor=Suspended?FHitResult():BearingAt(V::ZeroVector,3.);
        const bool UnloadedStep=LimitedStep&&FreePad&&!ArrestedFall&&!FreeArc&&!LineLoad&&(!Glide||(Catch&&GlideBrake));
        // The last print can outlive its reaction on takeoff. While
        // the hips rise with no weight on the other feet, a free pad
        // still has one stroke from its carried position to the ground.
        const bool FirstLanding=UnloadedStep&&(LastPlants.IsEmpty()||
            (CoreTravel.Z>0.&&!LastPlants.ContainsByPredicate([](const FCreature::FPlant& Seat) {
                return Seat.NormalForce>0.&&Seat.Normal.Z>0.;
            })));
        if(FirstLanding&&Plant&&Floor.IsValidBlockingHit()&&Floor.ImpactNormal.Z>.5&&
           !Floor.GetComponent()->IsSimulatingPhysics()) {
            // A turning heel can touch down a little closer on the
            // same face. Intersect the actual heel plane with the
            // stroke sphere, then check the tread and the approach.
            const V Face=Floor.ImpactNormal;
            const double Gap=((Floor.ImpactPoint-CarriedPad)|Face)+Home.Z*Frame.GetScale3D().Z;
            const V Run=Flat(Foot-CarriedPad);
            const V Goal=Run+Up*((Gap-(Run|Face))/Face.Z);
            const double Room=FMath::Square(StepRangeXY-UE_KINDA_SMALL_NUMBER)-Gap*Gap;
            if(Room>0.&&Goal.SizeSquared()>FMath::Square(StepRangeXY)) {
                const V NearHeel=CarriedPad+Face*Gap+V::VectorPlaneProject(Goal,Face).GetSafeNormal()*FMath::Sqrt(Room);
                const V Retreat=Flat(NearHeel-Foot);
                High+=Retreat;
                Low+=Retreat;
                const auto Seat=BearingAt(V::ZeroVector,3.);
                if(Seat.IsValidBlockingHit()&&Seat.GetComponent()==Floor.GetComponent()&&Seat.Item==Floor.Item&&
                   Seat.ImpactNormal.Equals(Face,UE_KINDA_SMALL_NUMBER)&&
                   !(Plantar&&((NearHeel-G.Pos())|Outward)>SpreadRoom)&&
                   !Street.Trace(LastAnkle,NearHeel,3.,G.Body).bBlockingHit) {
                    Foot+=Retreat;
                    Floor=Seat;
                } else {
                    High-=Retreat;
                    Low-=Retreat;
                }
            }
        }
        // A flat print turns with its support while it bears weight.
        // Once the forward gauge reaches the side of the footprint
        // the toe must slip. The counter rolls on a single toe instead.
        constexpr double TreadLength=.154,TreadWidth=.105;
        const double FreeTwist=Hold.StanceTwist&&!TurnLoad&&!Clinging&&!Crawl&&!G.Curl&&Tracking?
            Hold.StanceTwist*FMath::Exp(-Frequency*Dt):0.;
        double PrintYaw=FMath::Abs(FreeTwist)<1.e-6?0.:FreeTwist;
        const bool FixedPrint=PaidTurn&&Seated&&Plant&&Tracking&&!Hold.FootAxis.IsZero();
        if(FixedPrint) {
            const V Front=TreadFrame.TransformVectorNoScale(Hold.FootAxis);
            const double Wanted=FMath::Atan2((G.Facing^Front).Z,G.Facing|Front);
            const double Limit=FMath::Asin(TreadWidth/TreadLength);
            PrintYaw=FMath::Clamp(Wanted,-Limit,Limit);
        }
        const V PrintHeading=PrintYaw?FQuat(Up,PrintYaw).RotateVector(G.Facing):G.Facing;
        // A braking pad does not have to reach the centre of its
        // intended print before it can take the departing leg's load.
        // Lower it as the two prints overlap, leaving lateral motion
        // on its original clock. Offer the whole sole to the usual
        // bearing tests only once the destination lies inside it.
        auto SwingGap=[&](double Height) {
            const double Lift=FMath::Max(0.,Hold.Release.Z-Height);
            return Lift*(1.-Progress)+Arch*(1.-FMath::Clamp(Lift/(.26*G.Radius()),0.,1.));
        };
        double PrintOverlap=0.;
        const bool BrakingPrint=Transferring&&CatchingPad[i]&&PadShare[i^1]>0.&&!Hold.CatchShift.IsZero();
        // A returning pad can touch down while another leg is still
        // extending. Only offer the descending sole inside its last print.
        // The tread must be backed and a real digit must survive Deform.
        const bool LaunchPrint=G.Preload>0.f&&Catch&&Progress>.5&&Hold.CatchShift.IsZero()&&
            !Crawl&&!Clinging&&!G.Curl&&!G.Wading;
        if((BrakingPrint||LaunchPrint)&&Tracking&&!Plant&&Floor.IsValidBlockingHit()&&Floor.ImpactNormal.Z>.5) {
            const V Missing=(BrakingPrint?Hold.Release+Hold.CatchShift:LandingPoint)-Foot;
            const double GapInPrint=FMath::Sqrt(FMath::Square((Missing|PrintHeading)/TreadLength)+
                FMath::Square((Missing|(Up^PrintHeading))/TreadWidth))/TreadRadius;
            // Ease into the landing during the upward arc. A short
            // catch can cross almost a whole print in one tick. Waiting
            // for halfway before lowering it snaps the hip to the floor.
            // Brake over one sole length. Leave the first half of
            // the step free to swing even on a very short catch.
            const double GapToSeat=FMath::Max(.0,GapInPrint-1.);
            const double Easing=FMath::Min(2.*Progress,FMath::Max(0.,1.-.5*GapToSeat));
            if(BrakingPrint) {
                PrintOverlap=Easing*Easing;
                Plant=Progress>.5&&GapInPrint<=1.;
            } else if(GapInPrint<=1.) {
                const V N=Floor.ImpactNormal;
                const double Height=Foot.Z+(((Floor.ImpactPoint-Foot)|N)+Home.Z*Frame.GetScale3D().Z)/N.Z;
                const double Gap=SwingGap(Height);
                if(Gap<=TreadTolerance&&PreviousZ>=Height+Gap) {
                    PrintOverlap=1.;
                    Plant=true;
                }
            }
        }
        V TreadPoints[5];
        int TreadCount=0;
        if(Plant) {
            if(Floor.IsValidBlockingHit()&&Floor.ImpactNormal.Z>.5) TreadPoints[TreadCount++]=Floor.ImpactPoint;
            const V Length=PrintHeading*(TreadRadius*TreadLength);
            const V Width=(Up^PrintHeading)*(TreadRadius*TreadWidth);
            for(V Shift:{Length,-Length,Width,-Width}) {
                auto Tread=BearingAt(Shift,2.);
                if(!Tread.bBlockingHit||Tread.bStartPenetrating||Tread.ImpactNormal.Z<.54) continue;
                // A wide pad can straddle a round support and hit the
                // descending face. Its tangent can then put the sole plane
                // above the crown at the ankle. Confirm the high point under
                // the pad before fitting the usual sole and load point.
                if(const auto* Ball=Cast<USphereComponent>(Tread.GetComponent())) {
                    const V ToTop=Flat(Ball->GetComponentLocation()-Foot);
                    const V Out=Tread.ImpactNormal;
                    const double Headroom=Ball->GetScaledSphereRadius()*(1.-Out.Z);
                    if((ToTop|Shift)>0.&&ToTop.SizeSquared()<Shift.SizeSquared()&&
                       (Flat(Tread.ImpactPoint-Foot)|Out)>(Headroom+TreadTolerance)*Out.Z) {
                        const auto Crown=BearingAt(ToTop,2.);
                        if(Crown.IsValidBlockingHit()&&Crown.GetComponent()==Ball&&Crown.ImpactNormal.Z>Out.Z) {
                            Tread=Crown;
                            Shift=ToTop;
                        }
                    }
                }
                // The outside gauge can reach past a short heel. Before
                // leaving a real lower tread, verify the raised edge
                // extends under the nearest material on this actual pad.
                if(Floor.IsValidBlockingHit()&&Floor.ImpactNormal.Z>.5&&
                   Tread.ImpactPoint.Z>Floor.ImpactPoint.Z+TreadTolerance&&
                   (Tread.GetComponent()!=Floor.GetComponent()||Tread.Item!=Floor.Item)) {
                    const V SideAxis=Up^PrintHeading;
                    const V Aim((Shift|PrintHeading)/G.FreeRadius(),(Shift|SideAxis)/G.FreeRadius(),0.);
                    double GapSq=DBL_MAX;
                    V LowPoint=V::ZeroVector;
                    for(int j:Scan.Soles[i]) if(Scan.P[j].Z<=Home.Z) {
                        const V DeltaSole=Scan.P[j]-Home;
                        const double Gap=V::DistSquared2D(DeltaSole,Aim);
                        if(Gap<GapSq) { GapSq=Gap; LowPoint=DeltaSole; }
                    }
                    if(GapSq>FMath::Square(3.1/G.FreeRadius())) {
                        const auto UnderPad=BearingAt((PrintHeading*LowPoint.X+SideAxis*LowPoint.Y)*G.FreeRadius(),2.);
                        if(!UnderPad.IsValidBlockingHit()||UnderPad.GetComponent()!=Tread.GetComponent()||
                           UnderPad.Item!=Tread.Item||UnderPad.ImpactNormal.Z<.54) continue;
                    }
                }
                TreadPoints[TreadCount++]=Tread.ImpactPoint;
                if(!Floor.bBlockingHit||Floor.bStartPenetrating||Floor.ImpactNormal.Z<=.5||
                    Tread.ImpactPoint.Z>Floor.ImpactPoint.Z+TreadTolerance) Floor=Tread;
            }
        }
        // A core can come to rest between a narrow rail and the
        // facade. A vertical probe beneath a dangling foot will miss
        // both. Find the object under the belly once, then reach
        // along its edge for a tread on the same collision instance.
        if(Plant&&Tracking&&!Crawl&&!G.Preload&&FMath::Abs(Velocity.Z)<1.5*TreadRadius&&
           (!Floor.bBlockingHit||Floor.bStartPenetrating||Floor.ImpactNormal.Z<=.5)) {
            const V Core=G.Pos();
            if(!BellySeat.IsSet())
                BellySeat=Street.Trace(Core,Core-Up*(.16*TreadRadius),.94*TreadRadius,G.Body);
            const auto& Edge=BellySeat.GetValue();
            if(Edge.bBlockingHit&&!Edge.bStartPenetrating&&Edge.Normal.Z>.55&&
               Edge.GetComponent()->IsPhysicsCollisionEnabled()) {
                const V Radial=Dir(Edge.ImpactPoint-Core);
                const V Line=Up^Radial;
                const V Lip=Edge.ImpactPoint+Radial*1.6;
                const double Project=(Foot-Lip)|Line;
                for(double Slide:{1.,.72,.46}) {
                    const V Place=Lip+Line*(Slide*Project);
                    if(((Place-Core)|Outward)<.09*TreadRadius||
                       V::DistSquared2D(Place,Foot)>FMath::Square(TreadRadius*.83)) continue;
                    const V DeltaFoot=Flat(Place-Foot);
                    const auto Seat=BearingAt(DeltaFoot,2.);
                    if(!Seat.bBlockingHit||Seat.bStartPenetrating||Seat.ImpactNormal.Z<.72||
                       Seat.GetComponent()!=Edge.GetComponent()||Seat.Item!=Edge.Item) continue;
                    const V AnkleAt=Seat.ImpactPoint+Seat.ImpactNormal*(Home.Z*G.FreeRadius());
                    const V Socket=Frame.TransformPosition(Scan.Hips[i]);
                    if(V::Dist(Socket,AnkleAt)>(Links+.37)*G.FreeRadius()) continue;
                    const auto Path=Street.Trace(Socket,AnkleAt+Seat.ImpactNormal*5.,3.,G.Body);
                    if(Path.bBlockingHit) continue;
                    Floor=Seat;
                    Foot+=DeltaFoot;
                    High+=DeltaFoot;
                    Low+=DeltaFoot;
                    break;
                }
            }
        }
        V Normal=Up;
        bool HasTread=Floor.bBlockingHit&&!Floor.bStartPenetrating&&Floor.ImpactNormal.Z>.5;
        const double LowestHeel=PreviousZ-Dt*(FMath::Max(0.,-G.LastSpeed.Z)+FootSpeed);
        double HighestHeel=PreviousZ+Dt*(FMath::Max(0.,G.LastSpeed.Z)+FootSpeed);
        bool FreeDescent=false,ReachingTread=false,RisingStep=false;
        auto BackedTread=[&](const FHitResult& TopFace) {
            // A loose fragment in free fall can brush a pad, but
            // cannot be used as a tread. Compare its mass to the
            // load of one leg and look under the contact for backing.
            auto* Receiver=TopFace.GetComponent();
            if(Receiver->IsSimulatingPhysics()&&Receiver->GetMass()<.25*G.PhysicalMass()) {
                const V At=TopFace.ImpactPoint;
                // A tilted sheet can extend far above the paw. Only
                // the part below the contact can bridge a gap. The
                // chassis also carries the full wheel stroke.
                double TreadBase=Receiver->Bounds.GetBox().Min.Z;
                if(const auto* Chassis=Street.Coachwork.Find(Receiver);Chassis&&Chassis->ContactRange.IsValid)
                    TreadBase=FMath::Min(TreadBase,Chassis->ContactRange.TransformBy(Receiver->GetComponentTransform()).Min.Z);
                const double Below=FMath::Clamp(At.Z-TreadBase,0.,2.*Receiver->Bounds.BoxExtent.Z);
                const double ReachBelow=FMath::Min(.88*G.Radius(),Below+3.);
                const auto Backing=Street.Trace(At,At-Up*ReachBelow,1.,G.Body,Receiver);
                return Backing.IsValidBlockingHit()&&Backing.ImpactNormal.Z>=.45;
            }
            return true;
        };
        if(HasTread) {
            auto* Receiver=Floor.GetComponent();
            if(Plant&&!BackedTread(Floor)) Plant=false;
            // A toe may glance off a swaying cable, but it cannot
            // plant a rigid ankle on it. Core collisions still load
            // and deflect the cable or tear its mounting clips.
            if(const auto* Rod=Street.SignalParts.Find({Floor.GetComponent(),Floor.Item});
               Rod&&Street.Crossings[*Rod].Carries(Floor.GetComponent(),Floor.Item)) {
                Plant=false;
                Hold.Support.Reset();
            }
            // The heel may have won the probe. Put the centre of the
            // sole on that same plane, even when the slab is inclined.
            Normal=Floor.ImpactNormal;
            // A toe on a steep rib and a heel on pavement span two
            // faces. Pivot the sole about the high contact only until
            // it clears the other measured points. The reaction still
            // acts at the hit and along its actual face normal.
            double SoleSlope=1.;
            for(int j=0;j<TreadCount;++j) {
                const V Span=TreadPoints[j]-Floor.ImpactPoint;
                const double Across=Span.X*Normal.X+Span.Y*Normal.Y;
                const double Drop=FMath::Max(0.,-Span.Z*Normal.Z);
                if(Across>Drop+TreadTolerance) SoleSlope=FMath::Min(SoleSlope,Drop/Across);
            }
            if(SoleSlope<1.) Normal=V(Normal.X*SoleSlope,Normal.Y*SoleSlope,Normal.Z).GetSafeNormal();
            const double Level=(Floor.ImpactPoint-Foot)|Normal;
            const double Height=Foot.Z+(Level+Home.Z*Frame.GetScale3D().Z)/Normal.Z;
            if(PrintOverlap>0.) {
                const double Room=FMath::Square(StepRangeXY)-V::DistSquared2D(CarriedPad,Foot);
                const double Down=CarriedPad.Z-FMath::Sqrt(FMath::Max(0.,Room));
                const double FloorLimit=FMath::Max(Down,LowestHeel);
                Arch-=FMath::Min(Arch*PrintOverlap,FMath::Max(.0,Height+Arch-FloorLimit));
                if(Height<FloorLimit||Height>HighestHeel||FMath::Square(Height-CarriedPad.Z)>Room)
                    Plant=false;
            }
            const bool BelowStance=G.Pos().Z-Height>1.07*G.FreeRadius();
            FreeDescent=BelowStance&&LowestHeel>Height&&Airborne&&!ArrestedFall;
            // A probe can see a tread beneath a flying limb before the
            // sole can bear weight. Keep the free arc and the bent knee
            // until the descending ankle actually reaches the ground.
            const double DownReach=ArrestedFall?CarriedAnkle.Z-FMath::Sqrt(FMath::Max(.0,
                FMath::Square(FootSpeed*Dt)-V::DistSquared2D(Foot,CarriedAnkle))):Height;
            // A catch already above its tread spends the remaining
            // height through SwingGap. Lateral recoil alone must not
            // put a second arch on top of that airborne release.
            const bool DescendingCatch=Catch&&!Plant&&G.LastSpeed.Z<0.&&Hold.Release.Z>Height;
            if(DownReach>Height) {
                Foot.Z=DownReach;
                Plant=false;
            } else if(FreeHeel>0.&&((!DescendingCatch&&Foot.Z-Height>.06*G.FreeRadius()&&
               BelowStance)||Hold.DriftRate.Z>G.FreeRadius())) {
                Plant=false;
            } else if(!FreeDescent&&!ArrestedFall&&!Catch&&G.LastSpeed.Z<-156.&&LowestHeel>Height&&
               PreviousZ-Height<2.8*G.Radius()) {
                Foot.Z=LowestHeel;
                Plant=false;
            } else if(Catch&&!Plant) {
                Foot.Z=Height+SwingGap(Height);
            } else Foot.Z=Height;
            // A newly visible tread can be a whole leg below a free
            // heel even when the torso has already stopped on a ledge.
            // A new top face under a swinging foot may be several
            // strokes away, even while the other feet are planted.
            // The old ankle can be riding a moving tread while a new
            // one enters the cast. Only its actual receiver can carry
            // that ankle farther than a single active stroke.
            const bool Riding=Seated&&EarlierTread==Receiver&&EarlierSlot==Floor.Item;
            const bool ActiveStep=Tracking&&InStride&&!Riding&&!G.Wading&&!G.Curl;
            // A lamp or rail crossing the probe can offer a new top
            // for just one frame. Lift toward it on the return swing's
            // clock. Preserve the normal arch on level ground and the
            // full landing stroke on descent. A real hit still carries
            // the foot in the pad sweep below.
            if(ActiveStep&&LimitedStep&&!ArrestedFall) {
                const double LiftLimit=PreviousZ+Dt*(FMath::Max(0.,G.LastSpeed.Z)+FootSpeed*G.LegSwingRate());
                if(Height>LiftLimit) HighestHeel=LiftLimit;
            }
            // Once all four feet leave their supports the last timed
            // step can expire while the ankle is still high. A floor
            // within reach of the hip still costs a full downstroke.
            ReachingTread=(ActiveStep&&Height>HighestHeel)||((ActiveStep||UnloadedStep)&&Height<LowestHeel);
            // A first landing, like a launch, needs a real footprint.
            // Turning and reaching the new tread share one stroke
            // relative to the carried ankle, even on a high step.
            if(((G.Preload>0.&&LimitedStep&&FreePad)||(FirstLanding&&Plant))&&
               V::DistSquared(CarriedPad,Foot)>FMath::Square(StepRangeXY))
                ReachingTread=true;
            RisingStep=ActiveStep&&!Plant&&Height>PreviousZ;
            if(FreeDescent||ReachingTread) Plant=false;
            if(Plant&&AttachmentFrame(Floor.GetComponent(),Floor.Item,TreadFrame)) {
                if(PrintOverlap>0.) {
                    Hold.StepTime=0.f;
                    Hold.CatchShift=V::ZeroVector;
                }
                Hold.Support=Floor.GetComponent();
                Hold.Drift=Hold.DriftRate=V::ZeroVector;
                if(Hold.Support.Get()!=EarlierTread||Hold.Instance!=Floor.Item||Hold.FootAxis.IsZero()) {
                    const V Axis=V::VectorPlaneProject(G.Facing,Normal).GetSafeNormal();
                    Hold.FootAxis=TreadFrame.InverseTransformVectorNoScale(Axis);
                }
                Hold.Instance=Floor.Item;
                Hold.Local=TreadFrame.InverseTransformPosition(Foot);
            }
        }
        // A fast ascent gives the ankle time to fold. As upward travel
        // runs out the tendon opens the leg ahead of the landing.
        const double ToApex=FMath::Max(.0,G.LastSpeed.Z/Street.Tune.Gravity);
        const double RecoilSpeed=Frequency*(1.-.61*FMath::SmoothStep(.04,.31,ToApex));
        Hold.ToeOff(Dt,RecoilSpeed,Hold.Support.IsValid());
        const double ToeCurl=.38*FMath::Tanh(Hold.Drawn/(.38*G.FreeRadius()))*(1.-Crawl);
        V Offset=Frame.InverseTransformPosition(Foot)-Home;
        // The free heel draws under the pelvis. A foreleg which
        // unloaded first folds back toward the sternum.
        Offset+=V(Hind?.64:-.53,FMath::Sign(Home.Y)*.19,1.)*ToeCurl;
        // A timed step has already spent its travel and lifted clear of
        // its print. Do not send it back through the flying wrist pose.
        const bool Recovering=Catch&&(Unbracing||GlideBrake||(!Hold.CatchShift.IsZero()&&(Glide>0.||G.LandingBend>0.)));
        double ReturnLift=0.;
        if(!G.SupportingLoad&&!Brace&&!Recovering) {
            ReturnLift=ArcLift((CarriedStep?SwingRate:TrunkRate)*(1.-FreeHeel),LegTrot);
            Offset.Z+=ReturnLift;
        }
        // Sweep outwards and pull the pad back in on the return stroke.
        Offset.Y+=FMath::Sign(Home.Y)*G.Wading*Speed*(.14-.21*FMath::Cos(Phase));
        if(&G==&Street.Player&&!Hold.Support.IsValid()&&!Street.Strand.Swing.IsNearlyZero()) {
            const auto& Cast=Street.Strand;
            const double Hang=FMath::Min(1.,Cast.Swing.Size()/54.)*(1.-Cast.Grip);
            const double Trail=FMath::Clamp(G.LastSpeed.Z/846.,-.81,1.);
            const double Turn=FMath::Clamp(Cast.TurnRate.Z*.003,-.6,.6);
            const double Side=FMath::Sign(Home.Y);
            // The tether turns the shoulder, not the free ankle.
            // Preserve the ankle's world-space response to impacts
            // when the airborne leg folds into the swing.
            Offset=FMath::Lerp(Offset,V(Hind?-.26-.14*Trail:.16-.17*Trail,
                -.22*Side-Turn*(Hind?.43:-.18),(Hind?.37:.55)+.24*Trail+Side*Turn*.23)
                +Frame.InverseTransformVector(AnkleDrift),Hang);
        }
        if(Glide>0.&&!Hold.Support.IsValid()&&!Recovering) {
            const double Roll=FMath::Sign(Home.Y)*Street.Web.Bank;
            const double Down=FMath::Clamp(-G.LastSpeed.Z/510.,-.56,1.);
            const double Lift=Street.Web.Opening*(.45+.32*Down+.38*Roll);
            // The accelerating shoulder trails its pads. Let the rear
            // legs bend outwards as the web takes the weight.
            Offset+=V(Hind?.32:-.56,FMath::Sign(Home.Y)*(Hind?.31:.18),Hind?.39:.22)*Lift;
            // A wrist withdrawing ahead of a rail also folds the free
            // foot under the shoulder. Use the actual difference in rib
            // stroke so that a normal two-sided landing can still reach.
            const double Gather=FMath::Max(.0,Glide-Street.Web.Extension[Home.Y>0.]);
            const V Palm=Home+Offset;
            Offset.Y-=Palm.Y*Gather;
            Offset.Z+=.18*Gather;
        }
        if(Falling>0.&&!Hold.Support.IsValid()&&!Recovering) {
            // Reach into the oncoming ground with the leading limb.
            // A backwards fall catches on the haunches first. Delay
            // the opposite leg so there is still a stroke to recover.
            const V Fold(Hind?.36:-.38,-.21*Home.Y,Hind?.43:.37);
            const V Meet=V(Hind?-.076:.15,.055*Home.Y,-.012-.08*Lead)+
                (Flat(Carry)*(.18/FallScale)).GetClampedToMaxSize(.29);
            // The body can hit a branch before a foot finds ground.
            // Retain the free joint velocity through the landing reach.
            const V Recovery=Frame.InverseTransformVector(AnkleDrift);
            const double ReachWeight=Falling*.91*FMath::Lerp(1.,Open,Glide);
            const V BeforeFold=Offset;
            Offset=FMath::Lerp(Offset,FMath::Lerp(Fold,Meet,Open)+Recovery,ReachWeight);
            if(LimitedStep&&!ArrestedFall&&!FreeArc&&!LineLoad&&!Glide) {
                Offset+=Frame.InverseTransformVector(ReturnCorrection(Frame.TransformPosition(Home+Offset)));
                // A dropping pelvis can ask for a tuck during a real
                // step. Spend only the stroke left after the driven
                // arc. On release the ankle still rides its own tread.
                if(!G.Preload&&(InStride||Catch)) {
                    const V TuckStart=EarlierTread?TreadFrame.TransformPosition(Hold.Local):CarriedPad;
                    const V Driven=Frame.TransformPosition(Home+BeforeFold)-TuckStart;
                    const V TuckTravel=Frame.TransformVector(Offset-BeforeFold);
                    const double Budget=FMath::Square(StepRangeXY);
                    if(TuckTravel.Z>0.&&(Driven+TuckTravel).SizeSquared()>Budget) {
                        // Clip the added motion along the fold, keeping
                        // the full prescribed step and all later sweeps.
                        const double AlongTuck=Driven|TuckTravel;
                        const double Room=FMath::Max(.0,Budget-Driven.SizeSquared());
                        const double FoldPart=(FMath::Sqrt(AlongTuck*AlongTuck+Room*TuckTravel.SizeSquared())-AlongTuck)/TuckTravel.SizeSquared();
                        Offset=FMath::Lerp(BeforeFold,Offset,FMath::Min(1.,FoldPart));
                    }
                }
            }
        }
        if(i==Injured&&!Hold.Support.IsValid()) Offset=FMath::Lerp(Offset,V(-.32,0,.26),G.Limp);
        // The socket has a three-dimensional limit as well as the
        // horizontal one above. Retain the same departing heel here.
        // Clipping it twice would pull it a full stroke on toe-off.
        const double SwingReach=.768+.28*ForePull;
        double SocketReach=SwingReach;
        if(LongReturn) SocketReach=FMath::Max(SocketReach,
            V::Distance(Frame.InverseTransformPosition(LastAnkle+CoreTravel),Home));
        Offset=Offset.GetClampedToMaxSize(SocketReach);
        // The socket turns with the body. Projecting the free ankle
        // inside its new reach can skip the entire return stroke.
        // Settle from the carried heel before the calf and pad sweep.
        const bool Unseated=LimitedStep&&!Hold.Support.IsValid()&&!ArrestedFall&&!FreeArc&&!LineLoad;
        const bool FreeReturn=Unseated&&!Glide;
        // After touchdown the closing web still tucks a free limb.
        // It shares the lateral stroke already spent on the turn.
        if(FreeReturn||(Unseated&&GlideBrake&&FreePad&&!Catch))
            Offset+=Frame.InverseTransformVector(ReturnCorrection(Frame.TransformPosition(Home+Offset)));
        const double Transfer=Hind?Push*(Catch?.46:1.):Landing*Push;
        const V Upper=Scan.Knees[i]-Scan.Hips[i],Lower=Home-Scan.Knees[i];
        // A planted foot is the endpoint of the lower link. The cap
        // above limits a free swing and the pull it exerts on the hip.
        // Clipping the target of an anchored ankle here and moving the
        // toes to the real contact later tore the shin away from them.
        // A heel sliding along a case is also constrained. Pulling it
        // inside nominal socket reach cuts straight through the face.
        V Sole=Hold.Support.IsValid()||ObstructedReturn?Frame.InverseTransformPosition(Foot):Home+Offset;
        // A free toe reaches a kerb before the ankle clears the riser.
        // Lift on approach, without borrowing a plant from the next tread.
        // The pad and calf sweeps below still constrain the offered stroke.
        if(InStride&&Tracking&&!Plant&&!Brace&&!G.Wading&&HasTread&&!ReachingTread) {
            const V Offered=Frame.TransformPosition(Sole);
            const V Course=Frame.InverseTransformVectorNoScale(Flat(Offered-LastAnkle));
            const double Over=Floor.ImpactPoint.Z+.235*TreadRadius;
            if(Course.SizeSquared()>1.&&Offered.Z<HighestHeel&&Offered.Z-Home.Z*TreadRadius<Over) {
                V Front=V::ZeroVector;
                for(int Id:Scan.Soles[i]) if(Scan.P[Id].Z<=Home.Z) {
                    const V Tip=G.Rest[Id]-Home;
                    if((Tip|Course)>(Front|Course)) Front=Tip;
                }
                const V ToeAt=Frame.TransformPosition(Sole+Front);
                if(ToeAt.Z<Over) {
                    const auto Rim=Street.Trace(V(ToeAt.X,ToeAt.Y,Over),ToeAt,0.,G.Body);
                    if(Rim.IsValidBlockingHit()&&Rim.ImpactNormal.Z>.54&&!Rim.GetComponent()->IsSimulatingPhysics()&&
                       Rim.ImpactPoint.Z>Floor.ImpactPoint.Z+TreadTolerance) {
                        const double Above=FMath::Min(HighestHeel,Rim.ImpactPoint.Z+Home.Z*TreadRadius);
                        Sole+=Frame.InverseTransformVector(Up*FMath::Max(.0,Above-Offered.Z));
                    }
                }
            }
        }
        // A new tread may itself be within reach while the free arch
        // above it is not. Charge the complete lift to the same stroke,
        // before any obstacle or moving receiver displaces the heel.
        // Losing the last foothold also loses the surface probe.
        // The airborne ankle still has to swing up from its last
        // position. A ceiling or a lifting support acts on it later.
        if((RisingStep||FreeReturn)&&Frame.TransformPosition(Sole).Z>HighestHeel) ReachingTread=true;
        // A released foot can still be above the hip as the body
        // falls past a thin ledge. Losing that tread cannot pay for
        // an instantaneous swing to the floor below it.
        const bool LeavingLip=Catch&&OffGround&&!Hold.Support.IsValid()&&PreviousZ>G.Pos().Z;
        if(FreeDescent||ReachingTread||LeavingLip) {
            // Budget the final free pose, including toe curl and lift.
            // Adding the lift to the last raised heel every step would
            // hold it in the air. Let the usual swept contacts act next.
            const double EndZ=Frame.TransformPosition(Sole).Z;
            const double ReachZ=ReachingTread?FMath::Clamp(EndZ,LowestHeel,HighestHeel):FMath::Max(EndZ,LowestHeel);
            if(ReachZ!=EndZ) Sole+=Frame.InverseTransformVector(Up*(ReachZ-EndZ));
        }
        // The arch and the forward reach come from the same stroke
        // off the tread. Sweep the reachable portion of that arc before
        // allowing a moving obstacle to displace the free ankle.
        const bool Gathering=(G.Preload>0.&&FreePad&&!Plant)||(FirstLanding&&HasTread&&ReachingTread);
        // A passing roof can be within reach by itself while the
        // arch above it is not. Charge the complete free swing from
        // the carried ankle, including the return when the roof leaves.
        // A directed catch or a landing retains its own stroke.
        // A brief gap between prints removes InStride, but the free
        // diagonal is still swinging over the sampled tread. The
        // ballistic tuck and impact recoil keep their own motion.
        const bool BetweenPrints=Airborne&&HasTread&&!Falling&&!FreeHeel&&!G.Preload&&!G.WadeCourse.IsSet();
        const bool RunningSwing=UnloadedStep&&(InStride||BetweenPrints)&&SwingPhase&&!Brace&&!Plant&&Hold.CatchShift.IsZero();
        // A running step can outlast the ledge. Limit the free stroke
        // through web deployment until a catch or impact redirects it.
        const bool SailRecovery=Unseated&&OffGround&&Glide>0.&&(!Catch||(FreePad&&FreeRebound&&FreeHeel<=0.));
        const bool FreeRecovery=SailRecovery||
            (UnloadedStep&&InStride&&FreeRebound&&!Unbracing&&
             ((Catch&&!Plant)||(!HasTread&&!Brace&&!G.Wading)));
        if(LimitedStep&&(LeavingTread||Gathering||RunningSwing||FreeRecovery)) {
            const V HeelTravel=Frame.TransformPosition(Sole)-CarriedPad;
            V OfferedStep=HeelTravel;
            // The recovery clock can outlast the nominal swing.
            // Crossing that phase boundary adds no drive to the leg.
            if(RunningSwing||FreeRecovery) {
                const double LiftRange=FootSpeed*Dt*G.LegSwingRate();
                OfferedStep.Z=FMath::Clamp(HeelTravel.Z,-LiftRange,LiftRange);
            }
            if(OfferedStep.Z!=HeelTravel.Z||HeelTravel.SizeSquared()>FMath::Square(StepRangeXY)) {
                Foot=CarriedPad+OfferedStep.GetClampedToMaxSize(StepRangeXY);
                Sole=Frame.InverseTransformPosition(Foot);
                if(HasTread&&((Foot-Floor.ImpactPoint)|Normal)<Home.Z*Frame.GetScale3D().Z) ReachingTread=true;
            }
        }
        auto& Paw=Street.Strand.Paws[i];
        const bool OnWall=&G==&Street.Player&&Street.Strand.Grip>0.&&Paw.Base.IsValid();
        if(&G==&Street.Player&&!OnWall&&Street.Strand.Grip>0.&&!Hold.Support.IsValid()) {
            // Outboard legs without a return surface hang from their
            // girdle. Do not cycle the ground gait against empty sky.
            const V Fold(Hind?.22:-.31,-.27*FMath::Sign(Home.Y),Hind?.39:.49);
            Sole=FMath::Lerp(Sole,Home+Fold,Street.Strand.Grip);
            // Let the departing leg trail as the shoulder starts to
            // turn. There is no contact force in this recovery phase.
            if(Paw.Recover>0.) {
                Paw.Recover=FMath::Max(.0,Paw.Recover-Dt);
                const V Prior=Frame.InverseTransformPosition(Paw.Ankle);
                Sole=FMath::Lerp(Sole,Prior,FMath::SmoothStep(.0,.178,Paw.Recover));
            }
            Foot=Frame.TransformPosition(Sole);
            Normal=Frame.GetRotation().GetUpVector();
            if(Paw.Recover>0.&&!Street.Strand.LaunchVelocity.IsNearlyZero()) {
                const double Peel=FMath::SmoothStep(.0,.178,Paw.Recover);
                Normal=FMath::Lerp(Normal,Paw.Normal,Peel).GetSafeNormal(1.e-6,Normal);
            }
            HasTread=false;
        }
        if(OnWall) {
            const double Adhesion=Paw.Seated&&!Paw.Reaction.IsNearlyZero()?1.:Street.Strand.Grip;
            Hold.Support.Reset();
            Normal=FMath::Lerp(Normal,Paw.Normal,Adhesion).GetSafeNormal();
            V TargetAnkle=Paw.Point+Normal*(Home.Z*G.FreeRadius());
            // A new hit on the same upright can be half a metre up
            // the ladder. The last seated pad has to peel and swing
            // to it. Until the solved ankle arrives it cannot carry
            // the reaction on that new rung.
            if(Paw.Recover>0.&&Paw.Strain>.02&&Street.Strand.Grip>.95) {
                const double ReachRate=7.6*FMath::Sqrt(88.*G.FreeRadius());
                const V ToTarget=TargetAnkle-Paw.Ankle;
                // Even a short change of tread needs an unloaded
                // phase. Begin the step at the old patch, without
                // allowing a replacement contact in the same solve.
                const bool Peeling=Paw.Seated&&ToTarget.SizeSquared()>FMath::Square(.09*G.FreeRadius());
                const double StepRange=Peeling?FMath::Min(ReachRate*Dt,.53*ToTarget.Size()):ReachRate*Dt;
                const double TravelLeft=ToTarget.Size()-StepRange;
                if(TravelLeft>0.) {
                    const V AcrossStep=V::VectorPlaneProject(ToTarget,Normal);
                    const double ClearLift=FMath::Min3(TravelLeft*.68,.16*G.FreeRadius(),.45*AcrossStep.Size());
                    TargetAnkle=Paw.Ankle+(ToTarget+Normal*ClearLift).GetClampedToMaxSize(StepRange);
                }
            }
            Sole=FMath::Lerp(Sole,Frame.InverseTransformPosition(TargetAnkle),Adhesion);
            Foot=Frame.TransformPosition(Sole);
            HasTread=false;
        }
        // A swinging ankle can cross a wire or a rail and finish
        // completely clear on the far side. Sweep between successive
        // poses before solving the two links, preserving the part of
        // the stride that slides along the obstacle. A planted pad
        // already follows its own support in world space.
        // Seated still describes the departing hold while the opposite
        // hand takes the strain. A new point must clear the old post.
        const bool HoldingWall=OnWall&&Paw.Seated&&Paw.Load>.45&&V::DistSquared(Paw.Point,Paw.Sole)<=4.;
        // A downward probe can see the top of a ledge while the
        // departing ankle is still below it. A new seat must clear
        // the underside before it can carry a reaction.
        const bool RiseOntoSeat=!OnWall&&HasTread&&Normal.Z>.5&&
            (EarlierTread!=Floor.GetComponent()||EarlierSlot!=Floor.Item)&&
            ((LastAnkle-Floor.ImpactPoint)|Normal)<0.;
        // Sweep the reachable stroke. Projecting it back onto the
        // sampled plane here would skip the remaining climb.
        if(ReachingTread) HasTread=false;
        if(Tracking&&!HoldingWall&&((!Hold.Support.IsValid()&&!HasTread)||RiseOntoSeat)&&
           V::DistSquared(LastAnkle,Frame.TransformPosition(Sole))>1.) {
            const double Width=AnkleGauge(G,Home);
            const auto Gauge=FCollisionShape::MakeSphere(Width);
            V Origin=LastAnkle,Goal=Frame.TransformPosition(Sole);
            for(int Pass=0;Pass<2;++Pass) {
                FHitResult Edge;
                if(!Street.World->SweepSingleByChannel(Edge,Origin,Goal,FQuat::Identity,ECC_Visibility,Gauge,Probe)) break;
                if(RiseOntoSeat) {
                    Hold.Support.Reset();
                    HasTread=false;
                }
                if(Street.ControlRun&&OnWall)
                    UE_LOG(LogTemp,Display,TEXT("Reaching around %d paw %d clearance %.1f start %s goal %s surface %s hit %s depth %.1f"),
                        Street.Frame-48,i,Width,*Origin.ToCompactString(),*Goal.ToCompactString(),*Normal.ToCompactString(),
                        *Edge.Normal.ToCompactString(),Edge.PenetrationDepth);
                // A direct line to a horizontal hold crosses the face
                // below it. Lift the wrist on the approach side, then
                // curl over the edge. Both legs of the reach have to
                // clear the full thickness of the pad.
                if(((OnWall&&!Hind)||RiseOntoSeat)&&Normal.Z>.5&&(Edge.Normal|Normal)<.67) {
                    const V OutwardFace=V::VectorPlaneProject(RiseOntoSeat?Origin-Goal:Street.Strand.WallNormal,Normal).GetSafeNormal();
                    const V Side=V::VectorPlaneProject(Edge.Normal,Normal).GetSafeNormal(.12,OutwardFace);
                    const V Start=Edge.bStartPenetrating?Origin+Edge.Normal*(Edge.PenetrationDepth+.15):Origin;
                    auto Clear=[&](V A,V B) {
                        return !Street.World->SweepTestByChannel(A,B,FQuat::Identity,ECC_Visibility,Gauge,Probe);
                    };
                    // Flashing can project beyond the face. First
                    // withdraw from the recess, then lift. Approach
                    // the measured top from above, never through it.
                    const V Seat=RiseOntoSeat?Goal:Paw.Point+Paw.Normal*(Home.Z*G.FreeRadius());
                    bool Routed=false;
                    for(double Depth:{.63,1.58,2.7,4.36}) {
                        const V Away=Start+Side*(Depth*Width);
                        const V Over=Away+Normal*(FMath::Max(.0,(Seat-Away)|Normal)+Width*.69);
                        if(!Clear(Start,Away)) break;
                        if(!Clear(Away,Over)||!Clear(Over,Seat)) continue;
                        double Budget=7.6*FMath::Sqrt(88.*G.FreeRadius())*Dt;
                        Goal=Start;
                        for(V At:{Away,Over,Seat}) {
                            const V StepTo=At-Goal;
                            Goal+=StepTo.GetClampedToMaxSize(Budget);
                            Budget-=StepTo.Size();
                            if(Budget<=0.) break;
                        }
                        Routed=true;
                        break;
                    }
                    if(Routed) break;
                }
                if(Edge.bStartPenetrating) {
                    if(Edge.PenetrationDepth<=0.) break;
                    Origin+=Edge.Normal*(Edge.PenetrationDepth+.15);
                } else Origin=Edge.Location+Edge.Normal*.15;
                const V Remaining=Goal-Origin;
                Goal-=Edge.Normal*FMath::Min(.0,Remaining|Edge.Normal);
            }
            Sole=Frame.InverseTransformPosition(Goal);
            Foot=Goal;
        }
        const V SoleUp=Frame.InverseTransformVectorNoScale(Normal);
        if(HasTread) {
            const V Contact=Frame.InverseTransformPosition(Floor.ImpactPoint);
            Sole+=SoleUp*FMath::Max(0.,Home.Z-((Sole-Contact)|SoleUp));
        }
        const double Braking=!Hind&&Hold.Support.IsValid()?CatchLoad:0.;
        // Flex through the downswing. The ankle is still free until
        // contact, but the pelvis is already moving over the new tread.
        const double Prepared=Catch?FMath::SmoothStep(.22,.96,Progress):Hold.Support.IsValid()?1.:0.;
        const double HipBrace=TurnLoad*(.64+.36*WeightSide*FMath::Sign(Home.Y))*Prepared;
        const double PivotLoad=Hold.Support.IsValid()?HipBrace:0.;
        // Follow the centre of pressure to the front of the pad.
        // Twist around the loaded toe on the supporting body, allowing
        // the raised heel and ankle to follow the pelvis. Use the same
        // point for the ground reaction in the next physics step.
        V BearingPoint=Floor.ImpactPoint;
        const FQuat LevelPad=FQuat::FindBetweenNormals(Up,SoleUp);
        double HeelAngle=0.;
        if(Hind&&PivotLoad>0.&&Through>.0) {
            const V Front=TreadFrame.TransformVectorNoScale(Hold.FootAxis);
            double ReachToToe=0.;
            for(int Vertex:Scan.Soles[i]) if(Scan.P[Vertex].Z<.081)
                ReachToToe=FMath::Max(ReachToToe,Scan.P[Vertex].X-Home.X);
            const double Roll=FMath::Sqrt(PivotLoad)*FMath::SmoothStep(.05,.81,Through);
            const V Centre=Foot-Normal*((Foot-Floor.ImpactPoint)|Normal);
            const V OffsetOnGround=V::VectorPlaneProject(Front,Normal).GetSafeNormal()*(ReachToToe*Frame.GetScale3D().X);
            const auto TipContact=BearingAt(OffsetOnGround,2.);
            if(TipContact.GetComponent()==Hold.Support.Get()&&TipContact.Item==Floor.Item&&
               !TipContact.bStartPenetrating&&(TipContact.ImpactNormal|Normal)>.94&&
               FMath::Abs((TipContact.ImpactPoint-Centre)|Normal)<.035*G.Radius()) {
                BearingPoint=FMath::Lerp(Centre,TipContact.ImpactPoint,Roll);
                HeelAngle=Roll*.61;
                const V Hinge(ReachToToe,0.,-Home.Z);
                const V First=LevelPad.UnrotateVector(Frame.InverseTransformVector(OffsetOnGround));
                const FQuat Tilt(V::RightVector,HeelAngle);
                Sole+=LevelPad.RotateVector(FCreature::FPad::PivotShift(Hinge,First,Tilt,Roll));
                if(Street.CounterRun) UE_LOG(LogTemp,Display,TEXT("Toe pivot %.3f leg %d deg %.2f lift %.2f contact %s"),
                    Street.Time,i,FMath::RadiansToDegrees(HeelAngle),((Frame.TransformPosition(Sole)-Foot)|Normal),
                    *BearingPoint.ToCompactString());
            }
        }
        // The loaded limb leads the compression. A thigh follows the
        // shoulders only to the extent that the forefeet took the stop.
        // A heel-first landing starts flexing that heel immediately.
        const bool LandingPad=Hold.Support.IsValid()&&!OnWall&&!G.Preload&&!G.Squeeze;
        const double StrokeLead=.022*PadShare[i]-(Hind?.054*(PadShare[0]+PadShare[1]):0.);
        const double LegStroke=LandingPad||(!OnWall&&PadShare[i]>0.)?
            FMath::Clamp(G.LandingBend+G.LandingRate*StrokeLead,.0,1.):Settle;
        const double Supporting=FMath::Max(HipBrace*(Hind?.153:.124),(Hind?.144:.201)*LegStroke);
        const double BraceDown=Supporting+(Hind?.151*Windup+.18*ImpactBend+.142*SquatLoad+.143*Decel:
            .087*Drive+.13*ImpactBend+.122*Braking+.126*Heft)+(Hind?.084:.143)*Strain;
        // The wall solve replaced the airborne ankle target. While
        // that heel drives the launch, transfer its actual displacement
        // into the hip before solving the remaining leg extension.
        const bool DrivingHeel=OnWall&&Hind&&Paw.Seated&&!Paw.Reaction.IsNearlyZero()&&
            !Street.Strand.LaunchVelocity.IsNearlyZero();
        // A heel beside a blocker can trail by both the leg swing
        // and the travel of its socket. Bound the total here, not
        // just the free sweep, before feeding it into the pelvis.
        const double ShoulderTravel=.49+.13*Crawl;
        const V HipStep=DrivingHeel?Sole-Home:Offset.GetClampedToMaxSize(SwingReach+ShoulderTravel);
        V Hip=Scan.Hips[i]+HipStep*.18+Delta[0]*.27+G.HipShift*.71+
            V(HipTravel*(Hind?.73:.41)-.047*Transfer,Home.Y*(Transfer*.115+BraceDown*.38),
                -.195*Transfer-BraceDown+(Hind?-.136:.107)*Recover);
        // Keep the two links at their bind lengths. Let the pelvis
        // descend over a braced leg when the heel is far behind.
        Hip+=V(-.12*Scan.Hips[i].X,Home.Y*.16,-.19)*Crawl;
        if(BiteWeight>0.) {
            const double ShoulderWeight=FMath::Sign(Home.Y)*ChewSide;
            Hip+=FeedingShift*(Hind?.11:.58)+Up*(Hind?.048:-.087)*ShoulderWeight;
        }
        if(ForePull>0.) {
            const double Draw=Hold.Support.IsValid()?FMath::SmoothStep(.0,.52,Extend-Offset.X):0.;
            Hip+=V(Extend*.41-.117*Draw,FMath::Sign(Home.Y)*.113,-.106*Draw)*ForePull;
        }
        double WallCoil=0.;
        if(OnWall&&Paw.Load>.0) {
            // As the chest passes a planted hand, its elbow flexes.
            // Transfer that compression into the scapula and skin.
            const double HandTravel=FMath::SmoothStep(-.43,.41,Home.X-Sole.X);
            const double Press=FMath::Min(1.18,Paw.Strain);
            const double WallWeight=Street.Strand.Grip*(.28*Paw.Load+.91*Press);
            V TravelHip(.22-.42*HandTravel,.081*Home.Y,-.31*FMath::Sin(PI*HandTravel));
            const bool Ascending=Street.Strand.Climbing&&!G.Preload&&G.LastSpeed.Z>0.;
            if(Hind&&Paw.Seated&&Ascending) {
                // A hind leg extending on a fixed tread is not a
                // reaching hand. Close the knee while the toes are
                // high, then carry the socket upward as the pelvis
                // passes the planted foot. Retain the joint limits.
                // The cable can be attached without carrying weight.
                // Blend the pelvic stroke with the upward reaction at
                // this particular sole, including shared rope loads.
                const double Support=FMath::SmoothStep(.0,.21,Paw.Reaction.Z)*
                    FMath::SmoothStep(.0,.41,G.LastSpeed.Z/G.FreeRadius());
                // On an overhang the heel drives the hips out as well
                // as up. Measure the stroke in that direction before
                // opening the knee against the fixed foot.
                const V FromHeel=G.Pos()-Paw.Point;
                const double Rise=FMath::SmoothStep(.55,1.26,FromHeel.Z/G.FreeRadius());
                const double PressOut=FMath::SmoothStep(1.38,2.25,(FromHeel|Paw.Normal)/G.FreeRadius());
                const double Hinge=FMath::SmoothStep(.035,.31,-Street.Strand.ClimbNormal.Z);
                const double PushPast=FMath::Lerp(Rise,PressOut,Hinge);
                // Ask the joint for a bent knee on receipt of the
                // load. The solver below clips this to the available
                // travel without releasing the toes.
                WallCoil=Support*(1.-PushPast)*.84*FMath::Min(1.,WallWeight);
                const V PushHip(-.12+.23*PushPast,.093*Home.Y,-.41+.22*PushPast);
                TravelHip=FMath::Lerp(TravelHip,PushHip,Support);
            }
            Hip+=TravelHip*WallWeight;
            if(!Hind&&Ascending) {
                // Reach from the scapula before locking the elbow.
                // Slide the shoulder around the ribs in the direction
                // of the actual hand. Press into the hold as it loads,
                // then open the elbow as the wrist passes the chest.
                const V ToHand=Sole-Hip;
                const double ReachOut=FMath::SmoothStep(.85,1.43,ToHand.Size());
                const double Draw=Street.Strand.Grip*Paw.Load*(1.-FMath::Max(.0,Paw.Normal.Z))*
                    FMath::SmoothStep(.0,.79,G.LastSpeed.Z/G.FreeRadius());
                Hip+=ToHand.GetSafeNormal()*(Draw*ReachOut*.27);
                WallCoil=Draw*FMath::Min(1.,.51+Press)*(1.-.63*HandTravel);
            }
        }
        if(Hind) Hip+=RotateHip(Scan.Hips[i])-.18*SwingOver+V(0.,.069*HipRoll,HipRise-.046*Home.Y*HipRoll)+RollHip(Scan.Hips[i]);
        else if(WristBank!=0.) Hip+=RollChest(Scan.Hips[i]);
        const double MaxReach=Upper.Size()+Lower.Size()-.0002;
        // The shoulder leads a wall jump. Carry the pelvic mass
        // through the last part of the rear push before the hip
        // follows the chest. The two leg segments stay at rest length.
        if(Hind&& &G==&Street.Player&&!Hold.Support.IsValid()&&Street.Strand.Grip>0.) {
            // The shoulder can leave the wall a full extension stroke
            // ahead of a fixed heel. Follow the actual launch rate,
            // keeping the lift and lateral steering free.
            const auto& Line=Street.Strand;
            const double Duration=G.UsesPads()?Street.Tune.WallStroke:
                (G.ThrustEnd-G.ThrustBegin)/(G.NextPreload(1.f,0.f)-G.Preload);
            // Push-off can be shared by perpendicular faces at a
            // corner. The hips trail the resultant horizontal launch
            // rather than just the first wall's normal.
            const V Out=Flat(Line.LaunchVelocity).GetSafeNormal(1.e-6,Dir(Line.WallNormal));
            V Pull=Frame.InverseTransformVectorNoScale(Out);
            // Keep the pelvic girdle inside the mantle, with at
            // most half a body's radius between its loaded position
            // and its free-flight centre.
            double Lag=FMath::Clamp((Line.LaunchVelocity|Out)*Duration,.0,G.FreeRadius()*.5)*
                Line.Grip/Frame.GetScale3D().X;
            if(Lag>0.&&OnWall&&Paw.Seated) {
                // A close rung needs less lag than a distant face.
                // Stop when the fixed leg reaches its current stroke
                // length. Delaying it further would fold the knee
                // back up during the final part of the jump.
                // The torso can rotate during this last push. The
                // heel resists separation along the leg only. Leave
                // the tangential component of the turn unconstrained.
                const V FromFoot=Hip-Sole;
                const double Span=MaxReach*(1.-.33*G.CrouchDepth());
                Pull=FromFoot.GetSafeNormal(1.e-6,Pull);
                Lag=FMath::Clamp(FromFoot.Size()-Span,.0,Lag);
            } else if(Lag>0.&&Paw.Recover>0.) {
                // Transport the last loaded line of action into flight.
                // Switching straight to horizontal lag pulls a low hip
                // up through the rump in a single frame on uneven rungs.
                const V FromHeel=Hip-Frame.InverseTransformPosition(Paw.Ankle);
                const double Trail=FMath::SmoothStep(.0,.178,Paw.Recover)*FMath::SmoothStep(.0,.2,Paw.Strain);
                const V LoadedLine=FromHeel.GetSafeNormal(1.e-6,Pull);
                const double Separation=FMath::Max(.0,FromHeel.Size()-MaxReach);
                const V Drift=LoadedLine*FMath::Min(Separation,Lag+.46*Trail);
                Hip-=FMath::Lerp(Pull*Lag,Drift,Trail);
                Lag=0.;
            }
            Hip-=Pull*Lag;
        }
        if(Hind&& &G==&Street.Player&&!OnWall&&Paw.Recover>0.&&
           !Street.Strand.LaunchVelocity.IsNearlyZero()&&!Hold.Support.IsValid()) {
            // A heel leaves the wall at low speed. Let the moving
            // hip pull the free leg to its natural length, then
            // recover as the calf unloads. Never hold a released
            // ankle in space or let it pull the hip out of the torso.
            const double TrailWeight=FMath::SmoothStep(.0,.26,Paw.Strain)*FMath::SmoothStep(.0,.12,Paw.Recover);
            const V FreeLeg=Sole-Hip;
            const V Aft=Frame.InverseTransformVectorNoScale(-Street.Strand.LaunchVelocity.GetSafeNormal());
            const double RollOut=1.-FMath::SmoothStep(.0,.178,Paw.Recover);
            const V Lagged=FMath::Lerp(FreeLeg.GetSafeNormal(),Aft,.41*RollOut*TrailWeight).GetSafeNormal();
            Sole=Hip+Lagged*FMath::Lerp(FMath::Min(MaxReach,FreeLeg.Size()),MaxReach,TrailWeight);
            // At full extension a heel must follow the departing
            // pelvis. The calf cannot also take a whole recovery
            // step at toe-off. Transport the leg with the mass, and
            // pay out the relative motion at its ordinary reach speed.
            const V MassTravel=G.LastSpeed*Dt;
            const V Carried=Paw.Ankle+MassTravel;
            const V FreeSweep=Frame.TransformPosition(Sole)-Carried;
            const double StepRange=7.6*FMath::Sqrt(88.*G.FreeRadius())*Dt;
            const V LagMotion=Frame.InverseTransformVector(FreeSweep-FreeSweep.GetClampedToMaxSize(StepRange));
            const V JointLag=(LagMotion*TrailWeight).GetClampedToMaxSize(.43);
            Hip-=JointLag;
            Sole-=JointLag;
            Foot=Frame.TransformPosition(Sole);
        }
        const bool RolledOff=FixedPrint&&(Hold.Support.Get()!=EarlierTread||Hold.Instance!=EarlierSlot);
        Hold.StanceTwist=OnWall?0.:RolledOff?FreeTwist:PrintYaw;
        FQuat FootRoll=LevelPad;
        if(Hold.Support.IsValid()&&!TurnLoad&&!Crawl&&!Clinging&&Normal.Z>.5) {
            // Keep the horizontal heading on a pitched tread. Undo
            // the trunk lean here so yaw cannot accumulate at rest.
            const V Heading=RolledOff?G.Facing:PrintHeading;
            const V Tangent=(Heading-Up*((Heading|Normal)/Normal.Z)).GetSafeNormal();
            const V FlatPad=LevelPad.UnrotateVector(Frame.InverseTransformVectorNoScale(Tangent));
            FootRoll*=FQuat(Up,FMath::Atan2(FlatPad.Y,FlatPad.X));
            Hold.FootAxis=TreadFrame.InverseTransformVectorNoScale(Tangent);
        } else if(Hold.StanceTwist) FootRoll*=FQuat(Up,Hold.StanceTwist);
        FootRoll*=FQuat(V::RightVector,HeelAngle+(OnWall?0.:ToeCurl*(Hind?1.91:1.26)));
        const bool TreadFixed=Hold.Support.IsValid()&&EarlierTread==Hold.Support.Get()&&EarlierSlot==Hold.Instance&&
            V::DistSquared(LastAnkle,Frame.TransformPosition(Sole))<=1.;
        const bool TraceSole=Tracking&&(!G.Curl||RollRelease)&&G.Pose.Num()==Scan.P.Num();
        const bool TracePad=TraceSole&&!G.Squeeze;
        // Transport the sculpted bend plane with the whole leg, for
        // both the proposed calf sweep and the final two-link solve.
        const bool FollowTread=TracePad&&!OnWall&&!Clinging&&Dt>0.;
        const V PriorPole=FollowTread?Frame.InverseTransformVectorNoScale(Hold.TreadPole):V::ZeroVector;
        const double KneeArc=PriorPole.IsZero()?DBL_MAX:FootSpeed*G.LegSwingRate()*Dt/Frame.GetScale3D().X;
        auto BendFor=[&](V Goal) {
            const FQuat SwingAxis=FQuat::FindBetweenNormals((Home-Scan.Hips[i]).GetSafeNormal(),(Goal-Hip).GetSafeNormal());
            const V Pole=SwingAxis.RotateVector(Scan.Knees[i]-(Home+Scan.Hips[i])*.5)+V(0.,FMath::Sign(Home.Y)*.28*Crawl,0.);
            return FLegBend(Hip,Goal,Upper,Lower,Pole,PriorPole,KneeArc);
        };
        // An open wrist follows the forearm under gravity. Only a
        // close reach turns the palm square to the wall. The same
        // rotation drives the swept pad, the joint and the skin.
        if(!Hind&& &G==&Street.Player&&(Street.Strand.Grip>0.||!Street.Strand.Swing.IsNearlyZero())&&
           !Hold.Support.IsValid()&&!HasTread&&Paw.Reaction.IsNearlyZero()) {
            const FLegBend Arm=BendFor(Sole);
            const V Offered=Paw.Point+Normal*(Home.Z*G.FreeRadius());
            const double Gap=V::Distance(Offered,Frame.TransformPosition(Arm.Ankle))/G.FreeRadius();
            const double Unseat=OnWall?FMath::SmoothStep(.16,.67,Gap):1.;
            const auto& Cast=Street.Strand;
            const double Air=FMath::SmoothStep(0.,54.,Cast.Swing.Size());
            const double Yield=Unseat*FMath::Max(Air,Cast.Grip)*(1.-FMath::SmoothStep(.0,.18,Paw.Strain));
            if(Yield>0.) {
                // In the shoulder frame the free arm trails both
                // weight and the pull at the root of the tendon.
                const V Accel=Up*Street.Tune.Gravity+
                    Cast.PullAxis*(Cast.Tension/G.PhysicalMass());
                const V Trail=Frame.InverseTransformVectorNoScale(-Accel.GetSafeNormal());
                const V Aim=Arm.Ankle-Hip;
                const V Relaxed=Trail*Aim.Size()+V(0.,FMath::Sign(Home.Y)*.24,-.31);
                const V Next=Hip+FMath::Lerp(Aim,Relaxed,.47);
                const V Limit=Tracking?Frame.InverseTransformPosition(LastAnkle):Arm.Ankle;
                const double HandStroke=7.6*FMath::Sqrt(88./G.FreeRadius())*Dt;
                // Fade the stroke limit out with the free phase. A
                // nearly seated palm must not jump by a full tick of
                // lost travel as Yield reaches zero.
                Sole=FMath::Lerp(Sole,Limit+(Next-Limit).GetClampedToMaxSize(HandStroke),Yield);
                Foot=Frame.TransformPosition(Sole);
                const FLegBend Relax=BendFor(Sole);
                const V Fingers=FootRoll.GetForwardVector();
                const V ReachOut=(Relax.Ankle-Relax.Knee).GetSafeNormal();
                const V Down=Frame.InverseTransformVectorNoScale(-Up);
                const V Slack=(ReachOut+Down*.81).GetSafeNormal(1.e-6,Fingers);
                const FQuat Drop=FQuat::FindBetweenNormals(Fingers,Slack);
                const V Arc=Drop.ToRotationVector().GetClampedToMaxSize(1.16);
                FootRoll=FQuat::MakeFromRotationVector(Arc*Yield)*FootRoll;
            }
        }
        auto RoutePad=[&](V Goal,const V* Socket,bool Anchored=false) {
            // When stepping down, the foot can already be past the edge
            // while the wider upper shin still needs to clear the lip.
            const bool Descending=!OnWall&&Frame.TransformPosition(Goal).Z<LastAnkle.Z;
            const auto Offer=BendFor(Goal);
            const FQuat Calf=FQuat::FindBetweenNormals(Lower.GetSafeNormal(),(Offer.Ankle-Offer.Knee).GetSafeNormal());
            const V PadShift=CarryPad(Street,G,Scan,i,PriorFrame,FootRoll,Goal,Probe,Socket,
                                      MaxReach*Frame.GetScale3D().X,Calf,Descending,Soft,PadBlow,Floor,Dt,Anchored,
                                      HeelBlocker,StoppedStroke);
            if(!PadShift.IsNearlyZero()) {
                Sole=Goal+Frame.InverseTransformVector(PadShift);
                Foot=Frame.TransformPosition(Sole);
                // A sideways stop can shorten the step onto the road
                // without lifting the heel. Check the displaced sole on
                // the same finite receiver, just as for a standing print.
                // Deform still verifies the final skin after compression.
                const bool RoadLanding=Catch&&Plant&&Descending&&InStride&&FreePad&&StancePhase&&FreeRebound&&!G.Wading&&
                    Hold.Support.IsValid()&&!Hold.Support->IsSimulatingPhysics();
                auto PrintAt=[&](V Axis,V SeatAim,V& Nearest) {
                    double NearSq=DBL_MAX;
                    for(int Id:Scan.Soles[i]) {
                        // Use the compressed print swept by CarryPad. A giant
                        // toe at rest can be several cm off the loaded face.
                        const V PrintPoint=Anchored?Hold.Joint.InverseTransformPositionNoScale(G.Pose[Id]):G.Rest[Id];
                        const V End=Foot+Frame.TransformVector(FootRoll.RotateVector(PrintPoint-Home));
                        const V OffsetOnFace=End-SeatAim;
                        if(FMath::Abs(OffsetOnFace|Axis)>TreadTolerance||OffsetOnFace.SizeSquared()>=NearSq) continue;
                        NearSq=OffsetOnFace.SizeSquared();
                        Nearest=End;
                    }
                    return NearSq<DBL_MAX;
                };
                const bool OfferedBed=HasTread&&Hold.Support.IsValid()&&Hold.Support.Get()==Floor.GetComponent()&&
                    Hold.Instance==Floor.Item;
                V Nearest=V::ZeroVector;
                if((Crawl||Anchored||RoadLanding)&&OfferedBed&&FMath::Abs(PadShift|Floor.ImpactNormal)<=TreadTolerance) {
                    const V Axis=Floor.ImpactNormal;
                    auto* Bed=Floor.GetComponent()->GetBodyInstance(NAME_None,true,Floor.Item);
                    FHitResult Contact;
                    const V Gauge=Axis*TreadTolerance;
                    if(Bed&&PrintAt(Axis,BearingPoint+PadShift,Nearest)&&Bed->LineTrace(Contact,Nearest+Gauge,Nearest-Gauge,false)&&
                       !Contact.bStartPenetrating&&Contact.ImpactNormal.Equals(Axis,.001)) {
                        BearingPoint=Contact.ImpactPoint;
                        Hold.Local=TreadFrame.InverseTransformPosition(Foot);
                        return;
                    }
                }
                // An outer toe can stop on a higher deck while all five gauges
                // see the street. Keep the solved ankle only if its closing
                // face still carries a real digit. A side hit cannot seat it.
                if(OfferedBed&&Plant&&Descending&&!Anchored&&!Crawl&&!G.Wading&&
                   (PadShift|Normal)>TreadTolerance&&Foot.Z<=LastAnkle.Z+TreadTolerance&&
                   V::DistSquared(CarriedPad,Foot)<=FMath::Square(StepRangeXY)) {
                    for(const auto& Tap:Soft) {
                        if(Tap.Blocked<=0.||Tap.Bearing.Z<.54||(PadShift|Tap.Bearing)<=TreadTolerance||
                           Tap.Contact.Z<=Floor.ImpactPoint.Z+TreadTolerance) continue;
                        const auto* Deck=Street.Parts.Find(Tap.Cut);
                        if(!Deck||!RigidDeck(*Deck)||!PrintAt(Tap.Bearing,Tap.Contact,Nearest)) continue;
                        const V Gauge=Tap.Bearing*TreadTolerance;
                        const auto Raised=Street.Trace(Nearest+Gauge,Nearest-Gauge,0.,G.Body);
                        if(!Raised.IsValidBlockingHit()||Raised.GetComponent()!=Tap.Cut||
                           !Raised.ImpactNormal.Equals(Tap.Bearing,.001)||!BackedTread(Raised)) continue;
                        const V Heading=TreadFrame.TransformVectorNoScale(Hold.FootAxis);
                        if(!AttachmentFrame(Tap.Cut,Raised.Item,TreadFrame)) continue;
                        Floor=Raised;
                        BearingPoint=Raised.ImpactPoint;
                        Hold.Support=Tap.Cut;
                        Hold.Instance=Raised.Item;
                        Hold.FootAxis=TreadFrame.InverseTransformVectorNoScale(Heading);
                        Hold.Local=TreadFrame.InverseTransformPosition(Foot);
                        return;
                    }
                }
                // This was an offered tread, not an accepted one. The
                // trace can land below a projecting coping while the
                // ankle still has to swing over it.
                Hold.Support.Reset();
                HasTread=false;
                if(Street.ControlRun&& &G==&Street.Player)
                    UE_LOG(LogTemp,Display,TEXT("Pad route %d leg %d from %s goal %s shift %s"),
                        Street.Frame-48,i,*LastAnkle.ToCompactString(),*(Foot-PadShift).ToCompactString(),*PadShift.ToCompactString());
            }
        };
        // A paw can be still on its tread while an articulated limb
        // rolls into it. Offer the moving body the same full ankle
        // sweep as an incoming step. A distant fall costs no IK solve.
        auto RollingLimb=[&](const FPedestrian& H) {
            if(!H.Down) return false;
            for(const auto* Part:H.Bones) if(Part!=EarlierTread&&
                Part->Bounds.GetBox().ComputeSquaredDistanceToPoint(LastAnkle)<=FMath::Square(.58*G.FreeRadius()))
                return true;
            return false;
        };
        if(TraceSole&&!HoldingWall) {
            if(G.Squeeze||!TreadFixed||Street.Crowd.ContainsByPredicate(RollingLimb)) RoutePad(Sole,nullptr);
            else {
                // A parked car or the platform under the foot should
                // not build the full set of skin trajectories.
                TArray<FOverlapResult> NearTreads;
                Street.World->OverlapMultiByObjectType(NearTreads,LastAnkle,FQuat::Identity,
                    FCollisionObjectQueryParams(ECC_PhysicsBody),FCollisionShape::MakeSphere(.58*G.FreeRadius()),Probe);
                if(NearTreads.ContainsByPredicate([&](const FOverlapResult& Hit) {
                    auto* IncomingCut=Hit.GetComponent();
                    if(!IncomingCut||IncomingCut==EarlierTread||IncomingCut==Street.Held||IncomingCut==G.Grip.Get()) return false;
                    const auto* IncomingPose=Street.RigidReceivers.Find(IncomingCut);
                    return IncomingPose&&IncomingPose->Continuous&&IncomingPose->Step==Street.Frame&&
                        !IncomingPose->Start.Equals(IncomingPose->End)&&
                        (LooseTread(Street.Parts.Find(IncomingCut))||Street.Coachwork.Contains(IncomingCut));
                })) RoutePad(Sole,nullptr,true);
                // Reuse the planted heel query. The normal toe sweep
                // already paid any cut that reached the foot this step.
                if(Soft.IsEmpty()&&Hold.Support.IsValid()) for(const auto& Hit:NearTreads) {
                    auto* Sheet=Hit.GetComponent();
                    if(!Sheet||Sheet==EarlierTread||Sheet==Street.Held||Sheet==G.Grip.Get()) continue;
                    const auto* Part=Street.Parts.Find(Sheet);
                    if(Part&&Part->FoldedCanvas()) FoldSeats.Add({Sheet,i});
                }
            }
        }
        const V Approached=Sole;
        {
            // The thigh must still clear the calf on the return step.
            // A free heel used to reach the hip and flip the knee during
            // weight transfer. Lift the hip before the two links fold flat.
            // A hooked wrist flexes over the lip while the chest is
            // still against the wall. A standing ankle's clearance
            // would force it back off that horizontal hold.
            const double Flex=OnWall?FMath::Lerp(.46,.19,FMath::Max(.0,Paw.Normal.Z)):
                FMath::Lerp(Hold.Support.IsValid()?.73-.046*PivotLoad:.61,.26,Crawl);
            // Under compression the knee and upper arm run out of
            // space before the two links reach their mathematical limit.
            // Unload the extra straight-arm brace through the elbow.
            // Keep the calf clearance and both bone lengths intact.
            const double Lock=LandingPad?1.-LegStroke:1.;
            const double Minimum=(Flex+(Hind?.0:.179)*BearingOnFoot*Lock)*(Scan.Hips[i].Z-Home.Z);
            const V SocketVertical=Frame.InverseTransformVectorNoScale(Up);
            const FLegBend::FSeat LegSeat=!OnWall&&!Crawl&&!Hold.Support.IsValid()?
                FLegBend::FSeat::Swing(SoleUp,SocketVertical,Home.Z,HasTread,
                    HasTread?Sole-Frame.InverseTransformPosition(Floor.ImpactPoint):V::ZeroVector):
                FLegBend::FSeat{SoleUp,SocketVertical,0.,Home.Z};
            const V SocketUp=LegSeat.Axis();
            // The nearest feasible hip lies on the sphere of leg
            // reach. Holding the full tangential distance consumes
            // the entire extension and lifts a bearing toe early.
            const V ToHip=Hip-Sole;
            // Close a loaded knee as the trunk winds up. Keep the
            // foot fixed on its support and both bones at bind length.
            const double Coil=OnWall&&Hind&&Paw.Seated&&G.Preload>0.f?G.CrouchDepth():WallCoil;
            // Compression is limited by the actual travel remaining
            // at this hip. A long step cannot pull a fixed foot away
            // from its surface to match the opposite knee's bend.
            const double ExtendHip=OnWall&&Hind&&Paw.Seated&&!Street.Strand.LaunchVelocity.IsNearlyZero()?.13:.0;
            const double ReachLimit=OnWall&&Paw.Normal.Z>.7?.39:.46+ExtendHip;
            const double Shortening=Coil>0.?FMath::Min(MaxReach*.33*Coil,
                FMath::Max(.0,MaxReach+ReachLimit-ToHip.Size())):.0;
            const V WithinReach=OnWall?ToHip.GetClampedToMaxSize(MaxReach-Shortening):ToHip;
            // A free returning heel can carry its hip along the same
            // stroke as a forepaw. Keep a planted or directed rear
            // step on its existing axis. The ankle stays on its sweep.
            const bool CarryStep=FreeTrot&&!OnWall&&(!Hind||(Catch&&FreeRebound&&!Hold.Support.IsValid()));
            const V SocketStep=CarryStep?
                Frame.InverseTransformVector(Step)*(FMath::Max(.0,1.-BearingOnFoot)*(1.-FreeHeel)):V::ZeroVector;
            V SeatedHip=LegSeat.Place(Sole,WithinReach,MaxReach,Minimum,SocketStep);
            // The compression already carried by this leg sets the
            // elbow bend. At the bottom of the stroke its velocity
            // passes through zero while it still carries the landing.
            const double StrokeRoom=LandingPad?LegStroke:0.;
            // Each supporting leg yields under the load it actually carried.
            // A new receiver cannot borrow pressure from the departing one.
            // Let the joint unload over a recovery step, including toe-off.
            {
                double Bearing=0.;
                if(LandingPad) for(const auto& Leg:LastPlants) {
                    if(Leg.Index!=6+i||Leg.Floor!=Hold.Support||Leg.Instance!=Hold.Instance) continue;
                    const double Full=G.Body->GetMass()*Street.Tune.Gravity;
                    const double Paid=FMath::Clamp(Leg.NormalForce*Leg.Normal.Z/FMath::Max(1.,Full),.0,1.);
                    Bearing=Trot*Paid;
                    // A slow brace can put most of the weight on one
                    // foreleg. Only the excess over its resting share
                    // bends the elbow. The hind pair has its own bank.
                    if(!Hind) Bearing=FMath::Max(Bearing,TrotAt(1.)*(Paid-1./UE_ARRAY_COUNT(G.Pads)));
                    break;
                }
                if(OnWall||Clinging||G.Preload||Crawl) Hold.StanceBend=0.;
                else Hold.StanceBend=FMath::Lerp(Bearing,Hold.StanceBend,FMath::Exp(-Dt/FCreature::FPad::Duration(i)));
            }
            // The hock must yield under the side of the pelvis taking
            // the weight. Use the damped reaction before the trot blend
            // so braking cannot straighten the knee under a steady load.
            // Keep its recovery through toe-off. A landing, running step
            // and bank all draw on the same limited travel at this socket.
            const double BankBend=Hind?FMath::Max(.0,RearBank*FMath::Sign(Home.Y)):0.;
            double SwingRise=0.,SocketReturn=0.;
            if(Hind&&InStride&&!OnWall&&!Hold.Support.IsValid()&&!G.Curl&&!G.Wading&&
               (SwingPhase||Catch)&&Floor.IsValidBlockingHit()&&Floor.ImpactNormal.Z>.5) {
                // Use the surface as a height reference only. An obstacle
                // can restrict an active stroke but cannot add lift to it.
                const double Clear=((Sole-Frame.InverseTransformPosition(Floor.ImpactPoint))|SoleUp)-Home.Z;
                const double OfferedRise=FMath::Max(ReturnLift*SoleUp.Z,Arch*Normal.Z/Frame.GetScale3D().X);
                const double LiftRoom=FMath::Max(.0,FMath::Min(Clear,OfferedRise));
                // A new brace can load the other three legs while
                // this ankle is still in flight. Finish the active
                // bend over the swept heel until the pad lands.
                if(!Brace||BracedLift||(FreePad&&Catch&&!Plant)) SwingRise=LiftRoom;
                const double A=Upper.Size(),B=Lower.Size();
                const double FoldRoom=FMath::Max(.0,((SeatedHip-Sole)|SocketUp)-Minimum);
                const double Spare=FMath::Max(.0,ShoulderTravel-.0002-V::Dist(SeatedHip,Hip));
                // Invert the two-link chord only on release of the paid
                // tread. Subsequent samples use the bend already unwinding.
                if(SwingRise>0.&&EarlierTread) for(const auto& Leg:LastPlants) {
                    if(Leg.Index!=6+i||Leg.Floor.Get()!=EarlierTread||Leg.Instance!=EarlierSlot||Leg.NormalForce<=0.) continue;
                    const V PriorHip=Frame.InverseTransformPosition(G.Pos()+Leg.HipOffset);
                    const double Recall=FMath::Clamp((SeatedHip-PriorHip)|SocketUp,.0,FMath::Min3(SwingRise,Spare,FoldRoom));
                    const double DrawLoad=(2.*(A+B)-Recall)*Recall/(A*B);
                    Hold.StanceBend=FMath::Max(Hold.StanceBend,FMath::Min(1.,DrawLoad));
                    break;
                }
                // A lifted heel can already be closer than the loaded
                // chord. Return the socket over the remaining swing in
                // that case, still within the active lift and clearance.
                if(Catch&&Hold.StanceBend>0.) {
                    const double Short=A+B-FMath::Sqrt(A*A+B*B+(2.-Hold.StanceBend)*A*B);
                    SocketReturn=FMath::Min3(Short,LiftRoom,FoldRoom)*(Hold.StepTime/StepDuration);
                }
            }
            const double JointLoad=FMath::Max(Hold.StanceBend,BankBend);
            if(Hind&&!G.Curl&&!G.Squeeze&&!G.Enveloped) BearingLoad[i]=JointLoad;
            // The hind pair supports half the body on a level trot.
            // One ankle then takes the whole rear reaction. Keep the
            // whole-body fraction for pelvic balance and tissue, but
            // measure its joint stroke against the rear load alone.
            const double HockStroke=Hind&&LandingPad?
                FMath::Max(BankBend,FMath::Min(1.,Hold.StanceBend/.5)):JointLoad;
            const double Ready=FMath::Max3(StrokeRoom,FMath::SmoothStep(.3,.92,Prepare),HockStroke);
            if(!OnWall&&(Ready>1.e-5||SwingRise>0.)) {
                const double Spare=FMath::Max(.0,ShoulderTravel-.0002-V::Dist(SeatedHip,Hip));
                V DrawIn=FRearCarry::DrawOver(Upper,Lower,SeatedHip-Sole,SocketUp,Minimum,Spare,Ready,SwingRise);
                if(SocketReturn>0.) {
                    // The angular bend may already account for part or all
                    // of the drop. Never apply the two corrections twice.
                    DrawIn-=SocketUp*FMath::Max(.0,SocketReturn+(DrawIn|SocketUp));
                    DrawIn=DrawIn.GetClampedToMaxSize(Spare);
                }
                SeatedHip+=DrawIn;
                if(Street.ControlRun&& &G==&Street.Player) UE_LOG(LogTemp,Display,
                    TEXT("Landing reserve %d leg %d ready %.3f spare %.2f close %.2f"),
                    Street.Frame-48,i,Ready,Spare*G.FreeRadius(),DrawIn.Size()*G.FreeRadius());
            }
            const V Adjustment=SeatedHip-Hip;
            // A clear return stroke carries the previous heel with the
            // trunk. Let the free socket follow within the same bounded
            // swing, without spending a second step on the way back.
            // A hit on the heel or digit takes away that extra travel.
            const bool FreeStroke=FreeReturn&&!Hold.Support.IsValid()&&!ObstructedReturn&&
                !LongReturn&&Soft.IsEmpty();
            const double SocketLimit=FreeStroke?SwingReach:ShoulderTravel;
            // During a handoff the other foot may still be airborne.
            // Release at the return reach even if the socket can stretch
            // farther. Use the resting pad's travel to include turns.
            const bool PastReach=Seated&&FreeTrot&&FreeRebound&&!Catch&&
                ((RestFoot-Frame.TransformPosition(Sole))|Dir(RestFoot-PriorFrame.TransformPosition(Home)))>ReturnReach;
            // A departing slab cannot drag a planted leg beyond the
            // shoulder's travel. Release it and swing back to a real
            // support. Both endpoints move together, so the two link
            // lengths stay fixed even on the first frame off the tread.
            if(OnWall&&Adjustment.SizeSquared()>FMath::Square(ReachLimit)) {
                const V Return=Adjustment.GetClampedToMaxSize(ReachLimit)-Adjustment;
                // A hip crowded inwards by a projecting rail can
                // flex the knee further. It cannot drive the toe
                // through the other side of a metal upright.
                Hip=SeatedHip+Return;
                Sole+=Return-SoleUp*FMath::Min(.0,Return|SoleUp);
                Foot=Frame.TransformPosition(Sole);
            } else if(!OnWall&&(PastReach||Adjustment.SizeSquared()>FMath::Square(SocketLimit))) {
                V Return=Adjustment.GetClampedToMaxSize(SocketLimit)-Adjustment;
                Return-=SoleUp*FMath::Min(.0,Return|SoleUp);
                // Drawing the shoulder back cannot pull the swept heel
                // through a case or grant another stride. Keep both links
                // together while the supporting foot lets go.
                if(ObstructedReturn) {
                    const V Here=Frame.TransformPosition(Sole);
                    V Draw=Frame.TransformVector(Return);
                    const double Spare=FMath::Max(.0,StepRangeXY-Flat(Here-CarriedPad).Size());
                    const double Across=Draw.Size2D();
                    if(Across>Spare) Draw*=Spare/Across;
                    const double Gauge=AnkleGauge(G,Home);
                    const auto Stop=Street.Trace(Here,Here+Draw,Gauge,G.Body);
                    if(Stop.bBlockingHit) Draw=Draw.GetClampedToMaxSize(FMath::Max(.0,Stop.Distance-.15));
                    Return=Frame.InverseTransformVector(Draw);
                }
                // An unsupported toe can snag a parapet just as a planted
                // toe can. A blocked return may shorten the heel sweep,
                // never increase the shoulder's excursion. RoutePad below
                // sweeps the reachable endpoint against the same lip.
                Hip+=(Adjustment+Return).GetClampedToMaxSize(SocketLimit);
                Sole=Hip+(Sole+Return-Hip).GetClampedToMaxSize(MaxReach);
                Foot=Frame.TransformPosition(Sole);
                if(Hold.Support.IsValid()) {
                    // Reaching the joint stop breaks contact immediately,
                    // but the same braking print still pays for the catch.
                    Hold.Release=Frame.TransformPosition(Sole);
                    if(!Catch&&PassingLoad&&FreeRebound&&PriorSeat->Floor==Hold.Support&&PriorSeat->Instance==Hold.Instance)
                        LandingCatch(Velocity-Hold.Support->GetComponentVelocity());
                    else Hold.StartStep(i,0.,PastReach?G.LegSwingRate():1.);
                    Hold.Support.Reset();
                }
            } else Hip=SeatedHip;
        }
        // A ray may find a rung beyond the joint limit, or the new
        // contact can still be a full stroke away. Without a reaction
        // the elbow yields. Carry the last heel load through the peel
        // and straighten only on the approach to a reachable surface.
        if(OnWall&&Paw.Reaction.IsNearlyZero()) {
            const V Offered=Paw.Point+Normal*(Home.Z*G.FreeRadius());
            const V FreeChord=(Sole-Hip).GetClampedToMaxSize(MaxReach);
            const double Gap=V::Distance(Offered,Frame.TransformPosition(Hip+FreeChord))/G.FreeRadius();
            const double Loose=Street.Strand.Grip*FMath::SmoothStep(.25,.68,Gap)*
                (1.-FMath::SmoothStep(.0,.18,Paw.Strain));
            if(Loose>0.) {
                const double Fold=FMath::Sqrt(Upper.SizeSquared()+Lower.SizeSquared()+
                    (2.-1.38*Loose)*Upper.Size()*Lower.Size());
                const V Draw=FreeChord.GetClampedToMaxSize(Fold)-FreeChord;
                Sole=Hip+FreeChord+Draw-SoleUp*FMath::Min(.0,Draw|SoleUp);
                Foot=Frame.TransformPosition(Sole);
            }
        }
        // The shoulder reached its stop. Even a formerly seated pad
        // now has a real swing, which must clear the same rails.
        if(TracePad) {
            const V Reached=Hip+(Sole-Hip).GetClampedToMaxSize(MaxReach);
            if(Frame.TransformVector(Reached-Approached).SizeSquared()>.01) {
                const V Socket=Frame.TransformPosition(Hip);
                RoutePad(Reached,&Socket);
            }
        }
        if(Street.ControlRun&& &G==&Street.Player&&G.Preload>0.&&Street.Strand.Grip<=0.)
            UE_LOG(LogTemp,Display,TEXT("Launch step %d leg %d from %s to %s floor %s recovering %d anchor %s reach %.2f drive %.1f"),
                Street.Frame-48,i,*GetNameSafe(EarlierTread),*GetNameSafe(Hold.Support.Get()),*GetNameSafe(Floor.GetComponent()),
                int(Catch),*Foot.ToCompactString(),V::Dist(Sole,Hip)/MaxReach,Hold.DriveSpeed);
        if(Hold.Support.IsValid()) {
            G.SupportMask|=1<<(6+i);
            auto& Seat=G.Plants.Add_GetRef({Floor.GetComponent(),BearingPoint,Floor.ImpactNormal,6+i,Floor.Item});
            // A paid, stationary ankle need not switch toes every time
            // the nearest point to the probe changes. Preserve only the
            // candidate. The final skin still has to land on that face.
            if(TreadFixed&&PaidTread&&PriorSeat->Floor==Seat.Floor&&PriorSeat->Instance==Seat.Instance&&
               !Hold.Support->IsSimulatingPhysics()&&Seat.Normal.Equals(PriorSeat->Normal,.001)&&
               LastAnkle.Equals(Frame.TransformPosition(Sole),.01)&&
               (Frame.GetRotation()*FootRoll).Equals(PriorFrame.GetRotation()*Hold.Joint.GetRotation()))
                Seat.TreadDigit=PriorSeat->TreadDigit;
            // Report the solved joint on both axles. Only a compressed
            // stance has spare reach available to the support spring.
            Seat.HipOffset=Frame.TransformPosition(Hip)-G.Pos();
            if(Crawl>0.) Seat.LinkSpan=MaxReach*Frame.GetScale3D().X;
            if(Street.ControlRun&&Receiving)
                UE_LOG(LogTemp,Display,TEXT("Rim handoff %d pad %d surface %s slot %d at %s"),
                    Street.Frame-48,i,*GetNameSafe(Floor.GetComponent()),Floor.Item,*BearingPoint.ToCompactString());
            if(Street.ControlRun&& &G==&Street.Player&&Street.Web.Opening>.1f)
                UE_LOG(LogTemp,Display,TEXT("Sail tread %d leg %d receiver %s slot %d at %s foot %s"),
                    Street.Frame-48,i,*GetNameSafe(Floor.GetComponent()),Floor.Item,
                    *BearingPoint.ToCompactString(),*Foot.ToCompactString());
        }
        ShoulderOffset[i]=Hip-Scan.Hips[i];
        // The elbow remains coupled to the chest as the forefoot
        // changes supports. Take tension out over the return stride.
        const double Unloaded=Catch?FMath::Square(FMath::Sin(PI*Hold.StepTime/StepDuration)):0.;
        if(!Hind) {
            const double TreadBlend=HasTread&&(Hold.Support.IsValid()||Catch)?1.-.24*Unloaded:.0;
            BearingLoad[i]=AcceptingWeight?FMath::Max(TreadBlend*EffortOnFoot,Settle*PadShare[i]):
                TreadBlend*BearingOnFoot;
        }
        FLegBend Bend=BendFor(Sole);
        if(TraceSole) Street.ClearKnee(G,Scan,i,PriorFrame,Hip,Bend,Probe);
        if(HasTread) {
            const double FreeRise=Hold.Support.IsValid()?0.:
                FMath::Max(0.,((Bend.Ankle-Frame.InverseTransformPosition(Floor.ImpactPoint))|SoleUp)-Home.Z);
            Bend.ClearPad(Hip,SoleUp,Scan.Knees[i].Z-Home.Z,Crawl,FreeRise);
        }
        Hold.RecordBend(Bend,Hip,Frame,FollowTread);
        auto Bind=[&](int Bone,V Base,V Origin,V Rest,V Aim) {
            auto& Q=LinkRotation[Bone];
            Q=FQuat::FindBetweenNormals(Rest.GetSafeNormal(),Aim.GetSafeNormal());
            Delta[Bone]=Base-Q.RotateVector(Origin);
        };
        Bind(i*3+1,Hip,Scan.Hips[i],Upper,Bend.Knee-Hip);
        Bind(i*3+2,Bend.Knee,Scan.Knees[i],Lower,Bend.Ankle-Bend.Knee);
        // A pad bears weight against the supporting surface. Roll and
        // pitch of the wounded trunk stop at the ankle. Put this rotation
        // into the same dual-quaternion chain that bends the calf.
        FQuat& PadRotation=LinkRotation[i*3+3];
        PadRotation=FootRoll;
        const V Ankle=Frame.TransformPosition(Bend.Ankle);
        if(Hold.Support.IsValid())
            TreadAudit::Seat(Street,G,i,false,Floor.GetComponent(),Floor.Item,Ankle,BearingPoint,Floor.ImpactNormal);
        if(Street.ControlRun&& &G==&Street.Player&&(G.LandingBend>.0001||Recovering||Prepare>.45)) {
            const double Angle=FMath::Acos((Bend.Knee-Hip).GetSafeNormal()|(Bend.Ankle-Bend.Knee).GetSafeNormal());
            UE_LOG(LogTemp,Display,TEXT("Landing link %d leg %d support %d catch %d stroke %.3f flex %.1f joint %.1f ankle %s share %.4f blade %.4f"),
                Street.Frame-48,i,int(Hold.Support.IsValid()),int(Recovering),LegStroke,FMath::RadiansToDegrees(Angle),
                Frame.TransformPosition(Hip).Z,*Ankle.ToCompactString(),PadShare[i],BearingLoad[i]);
        }
        if(OnWall) {
            Paw.Ankle=Ankle;
            Paw.Hinge=Frame.TransformPosition(Bend.Knee);
            Paw.Extension=V::Distance(Hip,Bend.Ankle)/MaxReach;
            Paw.Recover=.178;
            Paw.Sole=Ankle-Normal*(Home.Z*G.FreeRadius());
            Paw.Seated=V::DistSquared(Paw.Point,Paw.Sole)<=1.&&Paw.Load>.45;
            if(Paw.Seated) TreadAudit::Seat(Street,G,i,true,Paw.Base.Get(),Paw.Instance,Ankle,Paw.Sole,Normal);
            if(!Hind) BearingLoad[i]=Paw.Seated?Paw.Load*Street.Strand.Grip:0.;
        } else if(&G==&Street.Player) {
            Paw.Ankle=Ankle;
            if(Street.Strand.Grip<=0.) Paw.Hinge=Frame.TransformPosition(Bend.Knee);
            if(Street.Strand.Grip<=0.||Hold.Support.IsValid()) Paw.Recover=0.;
        }
        if(Street.ControlRun&& &G==&Street.Player&&Hind&&Street.Strand.Grip>0.) {
            UE_LOG(LogTemp,Display,TEXT("Hind path %d id %d planted %d hip %s ankle %s normal %s loaded %.3f recover %.3f"),
                Street.Frame-48,i,int(OnWall),*Frame.TransformPosition(Hip).ToCompactString(),*Ankle.ToCompactString(),
                *Normal.ToCompactString(),Paw.Strain,Paw.Recover);
        }
        if(OnWall&&Street.ControlRun) {
            const V End=Ankle-Normal*(Home.Z*G.FreeRadius());
            UE_LOG(LogTemp,Display,TEXT("Wall link %d id %d hip %s knee %s extension %.3f angle %s"),
                Street.Frame-48,i,*Frame.TransformPosition(Hip).ToCompactString(),*Frame.TransformPosition(Bend.Knee).ToCompactString(),
                Paw.Extension,*Frame.Rotator().ToCompactString());
            UE_LOG(LogTemp,Display,TEXT("Wall pad %d id %d planted %.3f grip %.3f x %.2f y %.2f z %.2f miss %.3f"),
                Street.Frame-48,i,Paw.Load,Street.Strand.Grip,End.X,End.Y,End.Z,V::Distance(Paw.Point,End));
        }
        // A paw whose shoulder has run out of travel must reach for
        // another hold on the next step, not keep pulling on empty air.
        if(OnWall&&Street.Strand.Grip>.95&&
           V::DistSquared(Ankle,Paw.Point+Normal*(Home.Z*G.FreeRadius()))>FMath::Square(.068*G.FreeRadius()))
            Paw.Load=0.;
        if(Street.MasonryRun&& &G==&Street.Player&&(ToeCurl>.002||G.Preload>0))
            UE_LOG(LogTemp,Display,TEXT("Toe flight %.3f foot %d plant %d fold %.3f ankle %s hip %s"),
                Street.Time,i,Hold.Support.IsValid(),ToeCurl,*Ankle.ToCompactString(),*Frame.TransformPosition(Hip).ToCompactString());
        if(PadBlow.Surface&&!OnWall) PadBlow.Strike(Street,G,i,Dt);
        for(const auto& Hit:Soft) {
            auto* Loose=Hit.Cut;
            const V At=Loose->GetComponentLocation();
            const double Width=G.Radius()*.183;
            const double Cover=Loose->Bounds.SphereRadius+Width;
            const double Load=Hit.Blocked>0.?FMath::SmoothStep(.0,Width,Hit.Blocked):
                1.-FMath::SmoothStep(.38*Cover,Cover,V::Distance(Ankle,At));
            if(Load<=0.) continue;
            const V Out=Flat(At-Ankle).GetSafeNormal(1.e-6,Dir(At-G.Pos()));
            const V Into=Hit.Blocked>0.?-Hit.Bearing:-Up;
            if(Hit.Exposed&&Hit.Blocked>Pressed[i].Blocked) Pressed[i]=Hit;
            const auto* Piece=Street.Parts.Find(Loose);
            const bool Timber=RollingTimber(Piece);
            // A swept hit supplies its own closing stroke. Only the
            // loose food found by the downward probe lacks one.
            const bool Joint=Hit.Blocked>0.;
            // A seated support takes its reaction in Move. For an
            // interrupted stroke the limb and body share the same
            // point of action, including the moment about the hip.
            if(Joint&&Hold.Support.Get()==Loose) continue;
            const double Kg=Joint?FMath::Min(.25*G.PhysicalMass(),double(Loose->GetMass())):Loose->GetMass();
            V Pressure=(Hit.Blocked>0.?Into*1590.:Out*1320.-Up*1590.)*(Load*Kg);
            if(Joint) {
                if(Dt<=0.) continue;
                // A rolling bone and the loaded limb meet at one point.
                // Apply the inelastic normal impulse there, letting the
                // joints distribute it. Timber retains its crushing limit.
                double FreeInverse;
                const double PairKg=TreadPairMass(G,Loose,Hit.Contact,Into,&FreeInverse);
                const double NormalRate=Hit.Blocked/(Dt*Dt);
                Pressure=Into*(PairKg*(Timber?FMath::Min(1590.*Load,NormalRate):NormalRate));
                // The normal impulse already turns and translates the body.
                // Keep only the remaining velocity of the unseated joint,
                // perpendicular to the leg, for its damped return stroke.
                if(FreeInverse>0.&&!Hold.Support.IsValid()&&!OnWall&&!Crawl&&!(G.Severed&(1<<i))) {
                    const V LegAxis=(Ankle-Frame.TransformPosition(Hip)).GetSafeNormal();
                    Hold.DriftRate+=V::VectorPlaneProject(-Pressure,LegAxis)*(Dt*FreeInverse);
                }
            }
            Loose->AddForceAtLocation(Pressure,Hit.Contact);
            // A printed pad has no Chaos body. Use the same paid normal
            // impulse as a rigid hit, at the material point of entry.
            if(Hit.Blocked>0.&&Piece&&Piece->FabricCanopy()) if(auto* Sheet=Street.CanvasMotion.Find(Loose))
                Sheet->PressAt(Hit.LocalTouch,Loose->GetComponentTransform().GetUnitAxis(EAxis::Z),
                    Piece->Size.Z,Into,(Pressure|Into)*Dt);
            if(Piece&&(Piece->RoundShaft()||Piece->LooseCut()||Piece->Glazing()||Piece->Product())&&!Pressure.IsZero())
                if(auto* PoseAt=Street.RigidReceivers.Find(Loose)) PoseAt->ShaftPaid|=Street.ShaftShare(G);
            if(Joint) G.Body->AddForceAtLocation(-Pressure,Hit.Contact);
            else G.Body->AddForce(-Pressure);
            if(!Joint||(Piece&&Piece->LooseCut()&&!Piece->BearsPad(G)))
                Street.LoadTissue(Loose,Hit.Contact,Into,Dt*38.*Load);
        }
        if(Street.Review&&Street.Demolition&&Street.Frame%4==0&& &G==&Street.Player) {
            const V ReachAt=Hold.Support.IsValid()?
                TreadFrame.TransformPosition(Hold.Local):Foot;
            UE_LOG(LogTemp,Display,TEXT("Leg reach %.2f foot %d offset %.2f held %d"),
                Street.Time,i,V::Distance(Ankle,ReachAt),int(Hold.Support.IsValid()));
        }
        // A swinging shin can overtake the current while the torso
        // moves with it. Measure the solved ankle after collision. The
        // body velocity and passive drift already enter FWaterLeg.
        Hold.WaterStroke=V::ZeroVector;
        if(SampleStroke&&Tracking&&!Hold.Support.IsValid()&&!OnWall&&
           V::DistSquared(Ankle,LastAnkle)<=FMath::Square(2.*G.FreeRadius()))
            Hold.WaterStroke=(Ankle-LastAnkle-CoreTravel-(AnkleDrift-PreviousDrift))/Dt-
                (CoreSpin^(Ankle-G.Pos()));
        Foot=Ankle;
        Delta[i*3+3]=Frame.InverseTransformPosition(Ankle)-PadRotation.RotateVector(Home);
        Hold.Joint=FTransform(PadRotation,Delta[i*3+3]);
        if(Street.Review&&!Street.Demolition&&Street.Frame>48&& &G==&Street.Player) {
            const FPart* Part=Street.Parts.Find(Floor.GetComponent());
            const auto Ground=Part?Part->Finish:GetNameSafe(Floor.GetComponent());
            UE_LOG(LogTemp,Display,TEXT("%s %d frame %d ground %s height %.1f N %.2f ankle %s knee %s hip %s"),
                Hind?TEXT("Hindleg"):TEXT("Foreleg"),i,Street.Frame-48,*Ground,Floor.ImpactPoint.Z,Normal.Z,*Ankle.ToCompactString(),
                *Frame.TransformPosition(Bend.Knee).ToCompactString(),*Frame.TransformPosition(Hip).ToCompactString());
        }
    }
    // A diagonal pair takes weight as the other shoulder comes forward.
    // Keep the pads in world space. Only the upper mantle counter-rotates.
    const double Run=TrunkRate*(1.-G.Squeeze)*(1.-G.Feed*.76)*(1.-G.Enveloped);
    const double Beat=G.Phase*2.35;
    const double Turn=FMath::Sin(Beat-.57)*Run*(G.InjuredStance()?.22:.146);
    const double Rock=FMath::Cos(Beat+.33)*Run*.091;
    // The Tripo oral disc is centred just ahead of the mantle apex.
    // Present it to the sky at rest and fold it over the meal on intake.
    const double Cant=.667+.044*FMath::Sin(Street.Time*4.7)-G.Feed*.76;
    const double Sine=FMath::Sin(Cant),Cosine=FMath::Cos(Cant);
    const double Breath=.071*FMath::Sin(Street.Time*5.1)+.32*G.Feed-.57*G.Gulp;
    const double Squat=G.CrouchDepth();
    // Recover the centre of pressure and the imbalance between
    // tripods from the last six measured leg loads. The third angular
    // harmonic peaks at the three shoulders that belong to one tripod.
    V BearingCentre=V::ZeroVector,Opposed=V::ZeroVector;
    double Tripod=0.,SumLoad=0.;
    if(!G.UsesPads()) for(int i=0;i<G.LimbState.Num();i++) {
        const double A=i*PI/3+PI/6;
        const double Load=G.LimbState[i].Reaction;
        const V Ray(FMath::Cos(A),FMath::Sin(A),0.);
        BearingCentre+=Ray*Load;
        // Two opposing feet can both arrive late without changing
        // either the centre of pressure or the balance of the tripods.
        // Recover that second harmonic from the paid socket strokes.
        if(G.Form==2&&!Clinging)
            Opposed+=V(Ray.X*Ray.X-Ray.Y*Ray.Y,2.*Ray.X*Ray.Y,0.)*(G.LimbState[i].SeatBend/3.);
        Tripod+=(i%2?-1.:1.)*Load;
        SumLoad+=Load;
    }
    const double SupportWeight=1./FMath::Max(1.,SumLoad);
    BearingCentre*=SupportWeight;
    Tripod*=SupportWeight;
    const double Yield=G.Deflection*(.17+.12*G.Buckle)+.18*G.Spring+.07*G.Braced;
    // Breathing runs on time. Modulate it with a bounded stride
    // excursion, so walking farther cannot offset the next rib stroke.
    const double BreathTravel=G.UsesPads()&&!G.Severed?Run*FMath::Sin(Beat):G.Phase;
    const double Air=FMath::Sin(Street.Time*4.3+.11*BreathTravel);
    const V Bearing=Frame.InverseTransformVectorNoScale(G.Strike);
    const V ActiveSide=Frame.InverseTransformVectorNoScale(FVector::VectorPlaneProject(G.Body->GetPhysicsLinearVelocity(),Up).GetSafeNormal());
    const double Active=G.ShoulderOpen();
    const double Grip=Street.Counter.Turning()&&(&G==&Street.Player|| &G==&Street.Rival)?
        Street.Counter.GripLoad*G.Flexor.Palm:0.;
    const double DrawOut=FMath::Clamp(.2*Active+.86*FMath::Max(Stroke,Grip),0.,1.);
    const double BraceSide=FMath::Sin(Beat-.25)*Run;
    // The top of the breast rolls toward the arm about the axis
    // through the two scapulae. Rotate the original mantle points so
    // the front of the arch follows the same arc as its dorsal surface.
    // A rising blow rolls the breast up to the loaded arm. Driving
    // the shoulder down on every stroke left the elbow below the
    // sternum, forcing the entire extension through a narrow bend.
    const double HighBlow=FMath::SmoothStep(.04,.64,Bearing.Z)*(1.-G.Squeeze);
    // Start lifting the socket while the fist is still tucked. Without
    // this preparation a rising stroke has to clear the whole lip at
    // once, halfway through extension.
    const double SocketLift=HighBlow*FMath::Max(Windup,Push);
    const FQuat PitchOver(V::RightVector,(.391-.672*HighBlow)*Push-.34*SocketLift);
    // A checked hand sends a compression wave through the supporting
    // shoulder before the haunches take the load. A light receiver
    // yields sooner, returning less of the impulse into the breast.
    const double ContactAge=G.Connected&&G.Swing>0.?double(G.ContactTime-G.Swing):-1.;
    // Masonry has no moving receiver. Its reaction already includes
    // the loaded area and incidence angle at the swept contact.
    double Reaction=ContactAge>0.?G.FaceResistance:0.;
    if(ContactAge>0.&&Reaction==0.&&G.Receiver.IsValid()&&G.Receiver->IsSimulatingPhysics()) {
        const double ReceiverKg=G.Receiver->GetMass();
        Reaction=ReceiverKg/(ReceiverKg+G.StrikingMass()*G.WeightScale);
    }
    const double GuardShock=&G==&Street.Player?GuardYield(Street.GripRecoil):0.;
    // A linear average of rotated positions pinches the ankle through
    // the middle of a bend. Interpolate the rigid motions of adjoining
    // bones before applying them to the surface.
    TArray<FDualQuat,TInlineAllocator<13>> Bones;
    if(G.UsesPads()) for(int i=0;i<13;i++)
        Bones.Emplace(FTransform(LinkRotation[i],Delta[i]));
    G.Pose.SetNumUninitialized(G.Rest.Num());
    // The full skin uses independent weighted vertices. Finish the
    // batch before the deform pass reads any live attachment ring.
    const double Bounce=Run*FMath::Cos(2*Beat-.66);
    // Two bands of muscle contract around the folded legs. The second
    // follows the first from the haunch to the mouth. The floor keeps
    // the same purchase while the dorsal tissue takes up the slack.
    const V Upright=Frame.InverseTransformVectorNoScale(Up);
    const double BeatAt=Street.Time*6.37+.48*FMath::Sin(Street.Time*4.06);
    const double Diagonal=FMath::Cos(Beat);
    // Tip the breast over the actual surviving forefoot. The heel
    // anchor stays on its surface while the ribs settle into the catch.
    const double Left=(G.SupportMask&(1<<6))?1.:0.,Right=(G.SupportMask&(1<<7))?1.:0.;
    const double CatchForce=CatchLoad*FMath::Min(1.,Left+Right);
    const double AcrossCatch=CatchForce*(Right-Left);
    const double Sail=&G==&Street.Player&&!G.UsesPads()?Street.Web.Opening:0.;
    const double Reel=&G==&Street.Player?Street.Strand.Peel:0.;
    const V Branch=Reel>0.?Frame.InverseTransformVectorNoScale(Street.Strand.Outlet(G.Pos())):V::ZeroVector;
    const V Collar=Up+Branch*.77;
    const auto& Tether=Street.Strand;
    const double Haul=Reel>0.?Tether.Gathering(G.Radius()):0.;
    // The paw reactions already moved the core. Transfer the load
    // through the spine without disturbing the planted end of a leg.
    // The two girdles rotate about their own centres. A reaching
    // shoulder has no strain of its own until it has borne weight.
    const bool WallStroke=Clinging&&G.UsesPads();
    const double SwimCarry=!WallStroke&&G.UsesPads()&&!(G.Severed&3)?
        G.Wading*(1.-G.Curl)*(1.-G.Squeeze):0.;
    FQuat Shoulders=FQuat::Identity,Haunches=FQuat::Identity;
    if(WallStroke) {
        const auto& Line=Street.Strand;
        auto Pressure=[&](int k) {
            return Line.Grip*FMath::Min(1.,Line.Paws[k].Strain);
        };
        const double Hands=Pressure(0)+Pressure(1);
        const double Heels=Pressure(2)+Pressure(3);
        const double Wrist=Pressure(1)-Pressure(0);
        const double Heel=Pressure(3)-Pressure(2);
        // Under a front grip the sternum drops between the arms
        // and the opposite hip winds up. A heel driving behind the
        // body brings that side of the pelvis up towards the ribs.
        const double Arch=FMath::Clamp(.14*(Hands-Heels),-.19,.19);
        Shoulders=FQuat(V::ForwardVector,-.29*Wrist)*FQuat(V::RightVector,Arch)*
            FQuat(Up,.21*Wrist-.09*Heel);
        Haunches=FQuat(V::ForwardVector,-.26*Heel+.11*Wrist)*FQuat(V::RightVector,-Arch*.81)*
            FQuat(Up,-.34*Heel+.12*Wrist);
    } else if(SwimCarry>0.) {
        // The pad solve has already transferred drag and support
        // through the forelegs. Transport the rib cage with the solved
        // joint line in the torso frame, leaving both ankles in place.
        const V SocketLine=Scan.Hips[1]-Scan.Hips[0];
        const V RestAcross=SocketLine.GetSafeNormal();
        const V LoadedAcross=(SocketLine+ShoulderOffset[1]-ShoulderOffset[0]).GetSafeNormal(1.e-6,RestAcross);
        const FQuat Sweep=FQuat::FindBetweenNormals(RestAcross,LoadedAcross);
        // A forefoot can release in a single frame. Give the ribs the
        // same time constant as the recovering arm, including at low Hz.
        const double CarryRate=1.-FMath::Exp(-1.38*Street.Tune.LegRecovery*Dt);
        G.WadeTurn=FQuat::Slerp(G.WadeTurn,Sweep,CarryRate);
        Shoulders=FQuat::Slerp(FQuat::Identity,G.WadeTurn,SwimCarry);
    }
    if(SwimCarry<=0.) G.WadeTurn=FQuat::Identity;
    ParallelFor(TEXT("MantlePose"),G.Pose.Num(),1536,[&](int i) {
        auto B=Scan.Bones[i], W=Scan.Weights[i];
        V& Point=G.Pose[i];
        // Red, green and blue retain wounds. Surface exposure is the
        // union of the current vein, socket and shoulder influences.
        const V BindPoint=G.Rest[i];
        double Sheath=0.;
        const V Site=Scan.P[i];
        if(G.Form==0&&Site.Z>1.18&&Site.X>-.45) {
            // Let the red fibres branch over the pale connective band
            // in bind space. Carry those fibres when the shoulder opens.
            const double Width=FMath::Abs(Site.Y-.11*Site.X);
            const double Flare=FMath::SmoothStep(-.45,.09,Site.X)*FMath::SmoothStep(1.18,1.71,Site.Z);
            const double Stripe=FMath::Max(0.,1.-FMath::Square((Width-.47)*2.71));
            const double Strand=FMath::Max(0.,1.-FMath::Square((Width-.32)*12.));
            Sheath=Flare*(.78*Stripe+.16*Strand+.19*(1.-FMath::SmoothStep(.16,.42,Width)));
        }
        G.Pigment[i].A=FMath::RoundToInt(255.*(1.-Sheath));
        if(W.A==255) Point=BindPoint+Delta[B.A];
        else if(G.UsesPads()) {
            const FDualQuat& Shin=Bones[B.G];
            const FDualQuat& Thigh=Bones[B.B];
            const bool Opposite=(Shin.R|Thigh.R)<0.;
            const double UpperWeight=Opposite&&W.B<W.G?-double(W.B):double(W.B);
            const double LowerWeight=Opposite&&W.B>=W.G?-double(W.G):double(W.G);
            const FDualQuat Joint=Bones[B.R]*W.R+Shin*LowerWeight+Thigh*UpperWeight+Bones[B.A]*W.A;
            Point=Joint.Normalized().AsFTransform().TransformPositionNoScale(BindPoint);
        } else {
            const V Motion=Delta[B.R]*W.R+Delta[B.G]*W.G+Delta[B.B]*W.B+Delta[B.A]*W.A;
            Point=BindPoint+Motion/255.;
        }
        const V X=Scan.P[i];
        if(G.Curl>.0f) {
            const V Core=Point-Up;
            const double Reach=Core.Size();
            const double Skin=.976+.072*FMath::Sin(13.*X.X+5.*X.Z)*FMath::Cos(8.*X.Y);
            if(Reach>.1) {
                const V Ray=Core/Reach;
                double Wrap=G.Curl;
                if(OpeningPads) {
                    // Transfer the same release through the scan's
                    // original joint weights, including socket seams.
                    auto FoldAt=[&](int Id) {return Id>=1&&Id<=12?PadCurl[(Id-1)/3]:double(G.Curl);};
                    Wrap=(W.R*FoldAt(B.R)+W.G*FoldAt(B.G)+W.B*FoldAt(B.B)+W.A*FoldAt(B.A))/255.;
                }
                Point=FMath::Lerp(Point,Up+Ray*FMath::Lerp(Reach,Skin,.73),Wrap);
                if(G.HatchFold>0.f) {
                    const double Free=FMath::SmoothStep(-.83,-.21,Ray|Upright);
                    const double Pulse=BeatAt-2.95*Ray.X-1.11*Ray.Y;
                    const double Fold=FMath::Sin(Pulse)+.31*FMath::Sin(Pulse*2.17-.41);
                    const double Raise=FMath::SmoothStep(-.46,.65,Ray|Upright);
                    const double Gather=FMath::SmoothStep(.13,.96,double(G.Charge));
                    const double Press=G.HatchFold*Free;
                    Point+=Press*(Ray*(.082*Fold+.045*Air*(1.-2.*Raise))+
                        Upright*(Raise*(.066*Fold-.115*Gather))+
                        V(.0,.083*FMath::Cos(Pulse+.54)*Raise,0.));
                }
            }
        }
        V GaitMotion=V::ZeroVector;
        if(G.UsesPads()&&Run>.01&&X.Z>.28&&G.Curl<.05f) {
            const double Shoulder=FMath::SmoothStep(.28,1.15,X.Z);
            const double Twist=Turn*FMath::Clamp(X.X,-1.,1.);
            GaitMotion=V(-X.Y*Twist,X.X*Twist-Rock*(X.Z-.51),X.Y*Rock+.13*Turn*X.X)*Shoulder;
            Point+=GaitMotion;
        }
        if(G.Form==1) {
            const V Disc=V(.51,-.08,1.81);
            const V Axis=V(.49,-.09,.86).GetSafeNormal();
            const V Lip=V::VectorPlaneProject(X-Disc,Axis);
            const double Band=FMath::SmoothStep(.97,1.51,X.Z+X.X*.34)
                *(1.-FMath::SmoothStep(.44,.81,Lip.Size()));
            Point+=(Lip*Breath+Axis*(.064-.41*G.Gulp+.071*G.Charge))*Band;
            const double RotX=Point.X*Cosine-(Point.Z-1.)*Sine;
            Point.Z=1.+Point.X*Sine+(Point.Z-1.)*Cosine;
            Point.X=RotX;
        }
        // Broad resting shoulders, with a lower skirt on the Maw.
        // This is a fixed feature of the form, independent of load.
        if(G.Form==1) {
            const double Skirt=1.-FMath::SmoothStep(.73,1.8,Point.Z);
            Point+=Flat(Point)*(.22*Skirt)-Up*(.28*FMath::SmoothStep(.05,1.88,Point.Z));
        }
        if(G.Form==2) {
            // The six dorsal ridges transmit the thrust of the hips.
            // A broad fold advances over each joint during touchdown.
            const double WidthSq=X.SizeSquared2D();
            const double Three=X.Y*(3.*X.X*X.X-X.Y*X.Y);
            const double Ridge=FMath::Square(Three)/FMath::Max(.014,WidthSq*WidthSq*WidthSq);
            const double Crest=FMath::SmoothStep(1.01,2.1,X.Z);
            const double Wrap=FMath::Max(0.,1.-FMath::Square((X.Z-1.28)/.68));
            const double Compression=Squat*(1.-G.Enveloped);
            Point-=Up*(Compression*FMath::Square(Crest)*(.23+.068*(1.-Ridge)));
            Point+=Flat(X)*Wrap*(.074*Ridge+Compression*(.058+.089*Ridge));
            Point.Z+=Ridge*Wrap*(.057+.117*Compression);
        }
        if(G.Form==2&&G.Feed>.02&&X.X>.32) {
            const double Valve=FMath::SmoothStep(.32,.91,X.X)*(1.-FMath::SmoothStep(.42,.91,FMath::Abs(X.Z-.81)));
            const double Gap=Valve*G.Feed*(1.-G.Gulp);
            Point+=V(.12*Gap,FMath::Clamp(6.*X.Y,-1.,1.)*.106*Gap,-.28*Gap);
        }
        // Transfer load through the supporting shoulder. The sole stays
        // planted and the ribs rotate over it. Relaxed tissue spreads
        // around the compressed patch rather than widening every bone.
        const double Living=1.-G.Curl;
        // A planted leg already has the flexion solved above. Blend the
        // ribcage's large excursions into the deltoid above the joint.
        // The elbow is already following two rotated bones. Let only
        // the mantle's share of a vertex carry the additional axial
        // strain until the muscle reaches the shoulder girdle.
        const double Sleeve=G.UsesPads()?FMath::Lerp(FMath::SmoothStep(.72,1.14,X.Z),1.,W.A/255.):1.;
        const double Shoulder=FMath::SmoothStep(.19,1.17,X.Z)*Living*Sleeve;
        const double Flank=FMath::Max(0.,1.-FMath::Square(X.Z-.87));
        double ChestDip=Bounce;
        if(Trot>0.||LoadedRock!=0.) {
            const double Pelvis=1.-FMath::SmoothStep(-.78,.44,X.X);
            if(FreeTrot) ChestDip*=1.-Pelvis*Trot*(1.-RearReaction);
            Point+=Shoulder*Pelvis*V(.074*HipRoll*X.Y,.076*HipRoll,HipRise-.071*HipRoll*X.Y);
            // The thigh already follows the solved socket via its bone.
            if(LoadedRock!=0.&&Pelvis>0.&&W.A)
                Point+=RollHip(X)*(Shoulder*Pelvis*(W.A/255.));
        }
        // Carry the same rotation into the mantle. The forearm's
        // share of the vertex already follows the solved socket.
        if(WristBank!=0.&&Shoulder>0.&&W.A&&X.X>-.24)
            Point+=RollChest(X)*(Shoulder*FMath::SmoothStep(-.24,.61,X.X)*(W.A/255.));
        // The socket and the legs already take their share of the
        // landing. Carry the remaining rotation through the upper back.
        if(SpineAngle!=0.&&Shoulder>0.&&W.A) {
            const V Rib=X-Up*.81;
            Point+=(SpineTurn.RotateVector(Rib)-Rib)*(Shoulder*(W.A/255.));
        }
        const double LoadSide=FMath::Clamp(.63+.45*(G.Lean|X),.17,1.);
        // A foot that has taken the landing folds its own socket and
        // raises the opposite rib. Keep the centre of the mantle round.
        // A landing is already taking up travel at the knees and
        // pelvis. Let the crown settle later and keep the sternum
        // arched between the loaded shoulders.
        double LocalSquat=Squat;
        if(G.UsesPads()&&G.LandingBend>0.) {
            const double CrownShare=FMath::SmoothStep(.74,1.49,X.Z);
            const double Absorb=FMath::Clamp(double(G.LandingBend),.0,1.);
            LocalSquat*=1.-FMath::Sqrt(Absorb)*(.64+.25*CrownShare);
        }
        if(!G.UsesPads()) {
            const double Width=FMath::Max(.53,X.Size2D());
            const double Third=X.Y*(3.*X.X*X.X-X.Y*X.Y)/(Width*Width*Width);
            const double Bias=FMath::Clamp((BearingCentre|X)*1.62+Third*Tripod,-1.,1.);
            LocalSquat+=G.LandingBend*.51*Bias;
            // Keep the paired compression on the mantle share. The
            // socket and elbow shares already follow their own strokes.
            if(W.A&&B.A==0) {
                const double Pair=(Opposed.X*(X.X*X.X-X.Y*X.Y)+2.*Opposed.Y*X.X*X.Y)/(Width*Width);
                Point.Z-=Shoulder*(W.A/255.)*.46*Pair;
            }
            Point+=Shoulder*V(-X.Y*.061*Bias,Bias*.043,-.102*Bias)*Run;
        }
        const double Brace=Yield*LoadSide+.354*LocalSquat+.135*G.Buckle*LoadSide;
        const double Front=FMath::SmoothStep(-.14,.91,Point.X);
        const double Bolus=FMath::SmoothStep(.0,1.,double(G.Feed))*Front;
        if(DrawFold>0.) {
            // The patch that faces the pull folds inward. Its margins
            // roll out into the cheek before the teeth start to close.
            const V Radial=Point-Up;
            // The rolled hatchling has no weight on the shoulders.
            // Its exposed mantle still gathers around the live pull.
            const double Exposed=Shoulder+G.Curl*FMath::SmoothStep(-.83,-.21,Radial|Upright);
            const double Zone=Exposed*FMath::SmoothStep(.12,.88,Radial|HaulAxis);
            Point+=(V::VectorPlaneProject(Radial,HaulAxis)*.32-HaulAxis*.19+Upright*.07)*(Zone*DrawFold);
        }
        if(BiteWeight>0.) {
            const V Side=Up^TowardsMeal;
            const double NearSide=FMath::Clamp((Point|Side)*1.25,-1.,1.);
            const double Clasp=Shoulder*Front;
            // Keep the mouth wrapped around the grip while the cheek
            // on the loaded side rolls back and the opposite rib rises.
            Point+=Clasp*(TowardsMeal*(.086*BiteWeight-.177*Swallow)+
                Up*(.144*Swallow-.116*NearSide*ChewSide)+
                Side*(.073*ChewSide+.072*NearSide*Swallow));
        }
        const double Reach=FMath::SmoothStep(.16,.97,((Point-Up)|Bearing));
        const double Ribs=FMath::Max(0.,1.-FMath::Square(1.47*(X.Z-1.28)));
        Point+=Shoulder*(Flat(Point)*(.31*Brace*Flank+.022*Air*Ribs)
            -Up*(Brace*(.63+.55*Flank)+.33*Bolus+.19*Effort*Front)
            +Bearing*Reach*(.7*Effort+.13*G.Charge)
            -ActiveSide*(.053*Run*Flank));
        // Weight travels diagonally between the forepad and the
        // contralateral haunch. Compress the loaded shoulder and push
        // the adjacent flank out around the planted upper limb.
        const double Loaded=FMath::Clamp(.5-.78*X.X*X.Y*Diagonal,0.,1.);
        const double Muscle=Run*Flank*FMath::Min(1.,FMath::Abs(X.Y)*1.58);
        if(G.UsesPads()) {
            // The hips settle on the hind pair during windup. As the
            // shoulder travels forward, follow with the heavy rear folds.
            const double Transfer=Shoulder*(1.-Front*.61);
            if(TwistLoad>0.||Tuck>0.) {
                // Bone weights already carried the thigh. Bring only
                // the continuous rump over it and taper at the sternum.
                const double Seat=(1.-FMath::SmoothStep(-.56,.36,X.X))*
                    (1.-FMath::SmoothStep(.79,1.52,X.Z))*(W.A/255.);
                Point+=(RotateHip(X)+G.HipShift*(.59*TwistLoad))*Seat;
            }
            // The leg spring already took its share of the landing.
            // Only the remaining ribcage motion can displace the flank.
            const double Sternum=LocalSquat*(1.-G.Curl)*(1.-G.Squeeze);
            Point+=Shoulder*V(-.059*Strain*Front,X.Y*(.154*Sternum+.101*Strain),
                -(.079+.079*Front)*Sternum-.107*Strain*Front);
            if(Strain>.001) {
                // Compression travels from the trapped side of the chest
                // towards the scapulae. Let the folds part around the
                // contact normal and turn the spine over the braced pad.
                const V Side=AcrossLoad;
                const V Rib=X-Up*1.14;
                const double Longitudinal=Rib|LoadAxis;
                const double Lateral=Rib|Side;
                const double LoadPatch=FMath::SmoothStep(.13,.96,Longitudinal)*
                    (1.-FMath::SmoothStep(.14,.81,FMath::Abs(Lateral)));
                const double Pressure=Shoulder*Strain*(1.-G.Squeeze);
                const double ShoulderBlade=FMath::SmoothStep(-.56,.04,Longitudinal)*
                    (1.-FMath::SmoothStep(.24,.86,Longitudinal));
                const double Bank=FMath::Clamp(HeelBank*Lateral,-.68,.68);
                Point+=Shoulder*(1.-G.Squeeze)*ShoulderBlade*(Girdle.RotateVector(Rib)-Rib);
                Point+=Pressure*(LoadAxis*(.164*(1.-Front)-.185*Bank)
                    +Side*(.246*Lateral*LoadPatch+.128*ShoulderBlade*Lateral)
                    +Up*(.183*ShoulderBlade-.086*Bank-.086*LoadPatch));
            }
            // The braced heel carries the near half of the back while
            // the front pad remains fixed. Shorten the loaded side and
            // let the opposite shoulder advance around the obstacle.
            const double Roll=G.HipShift.Y*Strain;
            const double BearingSide=FMath::Clamp(X.Y*Roll*2.7,-.53,.53);
            Point+=Shoulder*V(-BearingSide*.18*Front,Roll*(.97-.47*Front),
                -.34*BearingSide-.211*Strain*Ribs*Front);
            Point+=Flank*Shoulder*V(-Strain*Front*.136,X.Y*Strain*.116,.0);
            const double RollOver=HipTravel*(.92+.19*X.Y)+.048*Push*(1.-ShiftRoom);
            Point+=Transfer*Recover*V(.129*X.Y,-.206*X.X,.223*X.X-.079);
            const double Hindquarters=Transfer*(1.-FMath::SmoothStep(-.56,.16,X.X));
            Point+=Hindquarters*Decel*V(.019,X.Y*.153,-.086);
            Point+=Transfer*(Bearing*RollOver+V(0.,X.Y*(.167*Push+.102*Windup+.17*ImpactBend),
                (-.249+.329*HighBlow)*Push+(.26*HighBlow-.162)*Windup-.242*ImpactBend+.026*Drive*ShiftRoom));
            // Draw one shoulder back and up as the other bears down.
            // Both pad forms carry the wrist rim inside the central .42.
            if(CoilLoad!=0.) {
                const double Scapula=X.Y-FMath::Clamp(X.Y,-.42,.42);
                Point+=V(-.20,.20,.40)*(Scapula*FMath::SmoothStep(.45,1.34,X.Z)*Living*CoilLoad);
            }
            // The hips sit behind the load. Unwind from the planted
            // hind pair while the front pads still carry the wrist.
            if(Heft>0.) Point+=Shoulder*V((.15*LiftDrive-.074)*Front*Heft,.073*X.Y*SquatLoad,
                -.147*SquatLoad-.11*Heft*Front+.09*LiftDrive*Heft);
            // A blow through raised cover loads the near shoulder
            // first. The rear leg and hip take the transmitted impulse.
            if(GuardShock>0.) {
                const double ShoulderLoad=GuardShock*Shoulder*(.31+.69*Front);
                Point+=V(-.217,.063*X.Y,-.154)*ShoulderLoad;
            }
            // Follow through around the planted side, without twisting
            // the foot or stretching the lower leg with the shoulder.
            Point+=Shoulder*Drive*ShiftRoom*V(-X.Y*.113,(X.X-.31)*.104,-Front*.089);
            Point+=Shoulder*V(-(.12*CatchForce+.19*LoadedPress)*Ribs,.12*AcrossCatch*Front,
                -.168*CatchForce*Front-.127*X.Y*AcrossCatch);
            Point+=Shoulder*(V(.025*BraceSide,.116*BraceSide,-.116*ChestDip)
                +Muscle*Loaded*V(.047*X.X,.14*X.Y,-.228));
        }
        // The attacking side draws volume out of the dorsal folds.
        // Leave the opposite hip as the fulcrum of the strike.
        if(DrawOut>0.) {
            if(G.UsesPads()&&X.Z>1.3) {
                const double ReachOver=FMath::SmoothStep(-.58,.44,X.X)*FMath::SmoothStep(1.3,1.93,X.Z);
                const V Dorsum=X-V(.19,0,1.51);
                Point+=(PitchOver.RotateVector(Dorsum)-Dorsum)*ReachOver;
            }
            if(Reaction>0.) {
                const V Rib=X-Up*1.17;
                const double Thrust=Rib|Bearing;
                const V Fold=V::VectorPlaneProject(Rib,Bearing);
                const double Wave=FCreature::RibLoad(ContactAge,Thrust)*Reaction*Shoulder;
                // The wrist stays seated while the shoulder yields.
                // Keep the rear support planted as the load reaches it.
                Point+=Wave*FMath::SmoothStep(-1.11,.82,Thrust)*(-Bearing*.41+Fold*.27+Up*.06);
            }
            const double Bank=FMath::Clamp((Point-Up)|Bearing,-1.,1.);
            // Take the first charge from the back. A hollow opens
            // between the two rear folds and travels toward the loaded
            // breast. The saddle behind it fills as the wrist recoils.
            const double Paid=G.ArmVolume/Scan.RestVolume;
            const double Haunch=FMath::SmoothStep(.83,2.07,X.Z);
            const double Channel=FMath::Clamp((X.X+.25-.39*Stroke)/1.07,-1.,1.);
            const double Trough=FMath::Square(1.-FMath::Square(Channel));
            // Drain the mantle through a broad saddle. The shoulders
            // share the draw with the spine. A narrow trench along each
            // side leaves an unsupported fin between them at full reach.
            const double RibsDraw=1.-FMath::Square(FMath::Clamp((X.Y-.14*Channel)/.87,-1.,1.));
            const double Draw=Haunch*Paid*Trough;
            // Advect the shoulder mass toward the opening. The crest
            // crosses the shoulder ahead of the volume leaving the back.
            const double AdvanceDraw=G.UsesPads()?FMath::SmoothStep(.04,.77,FMath::Max(Stroke,Grip))*FMath::SmoothStep(-.83,.21,Bank):0.;
            Point+=V(.173+.56*AdvanceDraw,-X.Y*(1.82+.58*AdvanceDraw),-.63-.48*RibsDraw-.47*AdvanceDraw)*Draw;
            const double Dorsal=FMath::Max(0.,1.-FMath::Square(1.13*(Bank-.1)));
            // The rear hip is the fulcrum. A planted hind leg must
            // not be dragged forward by the reaching shoulder.
            const double Carry=G.UsesPads()?FMath::SmoothStep(-.83,.21,Bank):1.;
            Point+=Shoulder*DrawOut*(Bearing*((.113+.045*Front)*Carry)
                -Up*(.084*Dorsal+.082*Front)
                -V::VectorPlaneProject(Point-Up,Bearing)*(.138*Dorsal));
        }
        if((WallStroke||SwimCarry>0.)&&W.A&&X.Z>.53) {
            // Skin over the moving shoulder blade is already coupled
            // to the upper arm. Carry its dorsal half into the mantle,
            // then distribute the twist smoothly through the waist.
            const V Rib=X-V(.44,0.,.94);
            const V Haunch=X-V(-.48,0.,.89);
            // Replace the same share of the ground gait as the actual
            // shoulder roll takes over across the upper mantle.
            const V DriveChest=Shoulders.RotateVector(Rib)-Rib-GaitMotion*SwimCarry;
            const V DriveBack=Haunches.RotateVector(Haunch)-Haunch;
            const double Band=FMath::SmoothStep(.53,1.31,X.Z)*(W.A/255.);
            Point+=FMath::Lerp(DriveBack,DriveChest,FMath::SmoothStep(-.56,.52,X.X))*Band;
        }
        // Couple the lower chest to its weight-bearing humerus. The
        // skin above the moving joint follows the solved hip even when
        // the thrust, follow-through and breath coincide. Let the forward
        // edge and the spine continue into the stroke.
        if(G.UsesPads()&&X.Z>.28&&X.X>-.31&&(BearingLoad[0]+BearingLoad[1])>0.) {
            // The broad shoulder blade glides with the humerus. Its
            // upper edge carries less vertical displacement than the
            // armpit, especially when both pads are taking a blow.
            const double Blade=FMath::SmoothStep(.92,1.6,X.Z)*
                (1.-FMath::SmoothStep(.52,.97,FMath::Abs(X.Y)));
            const double Height=FMath::SmoothStep(.28,.65,X.Z)*
                (1.-FMath::SmoothStep(.83,1.53,X.Z)+Blade*.41);
            const double Chest=FMath::SmoothStep(-.31,.41,X.X)*(1.-FMath::SmoothStep(.84,1.46,X.X));
            const double RightWeight=FMath::SmoothStep(-.32,.32,X.Y);
            const double A=(1.-RightWeight)*BearingLoad[0],BendWeight=RightWeight*BearingLoad[1];
            const V Support=ShoulderOffset[0]*A+ShoulderOffset[1]*BendWeight;
            const V Travel=Point-BindPoint;
            const V Displacement=Support-Travel*(A+BendWeight);
            const double Band=Height*Chest*(W.A/255.);
            Point+=V(.47*Displacement.X,.39*Displacement.Y,(.81-.32*Blade)*Displacement.Z)*Band;
        }
        // The leg already travelled with the pelvis. Lead the rear
        // folds around the solved hip instead of adding the impulse a
        // second time on the torso side of the joint. The wide belly
        // of the thigh bears against the fixed length of the femur.
        if(G.UsesPads()&&X.X<-.12&&X.Z>.28&&X.Z<1.53) {
            const int Leg=X.Y<0.?2:3;
            const double Squeeze=Clinging?FMath::Max(LoadedPress,FMath::Min(1.,Street.Strand.Paws[Leg].Strain)):LoadedPress;
            if(!(G.Severed&(1<<Leg))) {
                const double Root=FMath::SmoothStep(.12,.67,-X.X)*FMath::SmoothStep(.0,.28,FMath::Abs(X.Y));
                const double Band=Root*FMath::SmoothStep(.28,.64,X.Z)*(1.-FMath::SmoothStep(.89,1.53,X.Z));
                const V FromHip=X-Scan.Hips[Leg];
                if(Squeeze>0.||BearingLoad[Leg]>0.) {
                    const V Shift=ShoulderOffset[Leg]-(Point-BindPoint);
                    Point+=Shift*(Band*Squeeze*(W.A/255.)*.71);
                    // The rear pad can carry weight without braking.
                    // Transfer the remaining vertical motion only. Lean,
                    // grip and the socket's existing roll are already in Shift.
                    if(BearingLoad[Leg]>Squeeze) {
                        // The compressed share of the stride already rolled
                        // this flank down over the loaded hip. Let it yield
                        // above the socket instead of lifting it back up.
                        // Keep the full draw of a descending socket.
                        const double FollowZ=Shift.Z-FMath::Max(.0,Shift.Z)*(Trot-RunningRoll);
                        Point.Z+=FollowZ*(Band*(BearingLoad[Leg]-Squeeze)*(W.A/255.)*.71);
                    }
                }
                if(Squeeze>0.) {
                    const V Thigh=Scan.Knees[Leg]-Scan.Hips[Leg];
                    const double Position=(FromHip|Thigh)/FMath::Max(.001,Thigh.SizeSquared());
                    const double Belly=FMath::Max(0.,1.-FMath::Square((Position-.44)*1.6));
                    const V Axis=FromHip-Thigh*Position;
                    Point+=LinkRotation[Leg*3+1].RotateVector(Axis)*
                        (.22*Band*Belly*Squeeze*(1.-FMath::SmoothStep(.19,.57,Axis.Size())));
                }
                if(W.A&&!Clinging&&!G.Curl&&!G.Squeeze&&!G.Enveloped) {
                    const V FromSocket=Point-(Scan.Hips[Leg]+ShoulderOffset[Leg]);
                    Point+=FRearCarry::Tension(FromHip,FromSocket,Street.Tune.FibreStretch,Band*(W.A/255.));
                }
            }
        }
        if(G.Spread>0) {
            const double Spread=G.Spread*Flank*Living;
            Point+=Dir(Point)*Spread*.81-Up*Shoulder*G.Spread*.37;
        }
        if(Sail>0.) {
            // Deploy the back itself. The shoulders feed the outer
            // rays while the upper rump flows aft under the common
            // dorsal chord. The ventral surface and feet retain mass.
            const double Bank=FMath::SmoothStep(.74,1.52,X.Z)*(1.-FMath::SmoothStep(.28,.99,X.X));
            const double Tail=1.-FMath::SmoothStep(-1.06,.02,X.X);
            const double Away=FMath::Tanh(2.5*X.Y);
            // The membrane is its own tissue now (DrawMembrane). The back
            // only braces for it: a short rise and spread, no drawn sheet.
            Point+=V(-.69*Tail,.64*Away*(1.-Tail*.42),.182-.16*Tail)*Bank*Sail*.3;
        }
        if(Reel>0.) {
            const V D=Point-Collar;
            const double DrawWeight=FMath::Square(FMath::Max(0.,1.-D.SizeSquared()/.38))*Reel;
            const V Radial=V::VectorPlaneProject(D,Branch);
            // The moving root draws up a cuff from the surrounding
            // shoulder. Bulge at the base as the strand shortens,
            // keeping a narrow neck while the free end travels.
            Point+=(Branch*(.21+.19*Tether.Pull-.19*Haul)+Radial*(.51*Haul-.16))*DrawWeight;
        }
    });
    const double BeginSkin=FPlatformTime::Seconds();
    if(&G==&Street.Player) Street.Rival.StrikeSeat.Imprint(Street.Rival,G);
    if(&G==&Street.Rival) Street.Player.StrikeSeat.Imprint(Street.Player,G);
    G.Deform(Scan,Street,Dt,&PriorFrame,Pressed,PriorJoints);
    for(const auto& Seat:FoldSeats) BraceFold(G,Scan,Seat.Leg,Seat.Sheet,Dt);
    if(Street.Stress) Street.Cost.Surface+=FPlatformTime::Seconds()-BeginSkin;
}

// Use the transverse centres of the live forearm after pressurisation.
// A hook can miss both the torso and the tip while catching the elbow.
void FSkinStrip::ClearArm(const FStreet& Street,V Root,TArray<V>& Mesh,int Pitch,double Radius,TConstArrayView<int32> Faces)
{
    if(Street.Reinforcement.IsEmpty()) return;
    constexpr int Rows=FSkinStrip::ArmRows;
    const double Gap=FExposedBar::Radius+.77;
    FBox Bounds(ForceInit);
    for(const auto& KnotAt:Mesh) Bounds+=Root+KnotAt;
    Bounds=Bounds.ExpandBy(Gap);
    V Centre[Rows]{};
    FBox Sections[Rows];
    TArray<FSteelContact,TInlineAllocator<16>> Rods;
    bool Ready=false;
    for(const auto& Slab:Street.Reinforcement) {
        if(!Bounds.Intersect(Slab.Key->Bounds.GetBox())) continue;
        if(!Ready) {
            for(int i=0;i<Rows;i++) {
                Sections[i].Init();
                for(int j=0;j<Pitch;j++) {
                    const V KnotAt=Mesh[i*Pitch+j];
                    Centre[i]+=KnotAt;
                    Sections[i]+=KnotAt;
                }
                Centre[i]/=Pitch;
            }
            Ready=true;
        }
        const auto& Frame=Slab.Key->GetComponentTransform();
        for(const auto& Bar:Slab.Value.Bars) {
            V From=Frame.TransformPosition(Bar.At(0))-Root;
            for(int k=1;k<FExposedBar::Rings;k++) {
                const V A=From,B=Frame.TransformPosition(Bar.At(k))-Root;
                From=B;
                const FBox Contact=FBox(A.ComponentMin(B),A.ComponentMax(B)).ExpandBy(Gap);
                if(!Contact.ShiftBy(Root).Intersect(Bounds)) continue;
                V Inside=V::ZeroVector,Metal=V::ZeroVector;
                double Best=DBL_MAX;
                for(int i=1;i<Rows;i++) {
                    V Bone,Edge;
                    FMath::SegmentDistToSegmentSafe(Centre[i-1],Centre[i],A,B,Bone,Edge);
                    const double D=V::DistSquared(Bone,Edge);
                    if(D<Best) {Best=D;Inside=Bone;Metal=Edge;}
                }
                const V Out=(Inside-Metal).GetSafeNormal(1.e-8,(-Metal).GetSafeNormal());
                const FSteelContact Steel{A,B,Metal,Out,Gap,.024*Radius,.104*Radius};
                Rods.Add(Steel);
                const auto Zone=Contact.ExpandBy(Radius*.33);
                for(int i=1;i<Rows;i++) if(Zone.Intersect(Sections[i])) {
                    const double Sleeve=FMath::SmoothStep(.0,4.,double(i));
                    for(int j=0;j<Pitch;j++) {
                        auto& KnotAt=Mesh[i*Pitch+j];
                        KnotAt=Steel.Fit(KnotAt,Sleeve);
                    }
                }
            }
        }
    }
    // A wide triangle on a stretched wrist can straddle a hook with
    // all three corners clear. Recheck the published diagonal after
    // seating all rods and widen only the fold intersecting the steel.
    if(Rods.IsEmpty()) return;
    // Correcting one hook can move an earlier band into the next
    // hook. Refit the affected rings, including their two adjacent
    // bands. Leave the sewn rim fixed to the mantle throughout.
    int Folds=0;
    int FirstBand=1,LastBand=Rows-1;
    for(int Pass=0;Pass<6;Pass++) {
        int FirstChange=Rows,LastChange=0;
        for(int i=FirstBand;i<=LastBand;i++) {
            FBox Band(ForceInit);
            for(int p=(i-1)*Pitch;p<(i+1)*Pitch;++p) Band+=Mesh[p];
            for(const auto& Rod:Rods) {
                const FBox Bar=FBox(Rod.A.ComponentMin(Rod.B),Rod.A.ComponentMax(Rod.B)).ExpandBy(FExposedBar::Radius);
                if(!Band.Intersect(Bar)) continue;
                for(int f=(i-1)*6*Pitch;f<i*6*Pitch;f+=3) {
                    const V A=Mesh[Faces[f]],B=Mesh[Faces[f+1]],C=Mesh[Faces[f+2]];
                    if(!Bar.Intersect(FBox(A.ComponentMin(B).ComponentMin(C),A.ComponentMax(B).ComponentMax(C)))) continue;
                    V Point;
                    if(!FSteelContact::Touches(Rod.A,Rod.B,FExposedBar::Radius,A,B,C,Point)) continue;
                    const double Reach=FMath::Max3(V::Dist(A,Point),V::Dist(B,Point),V::Dist(C,Point));
                    FSteelContact Fold=Rod;
                    Fold.Shoulder=FMath::Max(Rod.Shoulder,Reach);
                    for(int p=Pitch;p<Mesh.Num();p++) {
                        const double Blend=1.-FMath::SmoothStep(Reach,Reach+.145*Radius,V::Dist(Mesh[p],Point));
                        if(Blend<=0.) continue;
                        const V Adjusted=Fold.Fit(Mesh[p],Blend);
                        if(Adjusted.Equals(Mesh[p],1.e-5)) continue;
                        Mesh[p]=Adjusted;
                        FirstChange=FMath::Min(FirstChange,p/Pitch);
                        LastChange=FMath::Max(LastChange,p/Pitch);
                    }
                    ++Folds;
                    // The radial fit can leave the first diagonal across a
                    // hook. Turn its tangent toward the fixed rim until
                    // both anchors support the full finite shaft.
                    if(i!=1||!FSteelContact::Touches(Rod.A,Rod.B,FExposedBar::Radius,
                            Mesh[Faces[f]],Mesh[Faces[f+1]],Mesh[Faces[f+2]],Point)) continue;
                    const int Left=f/6,Right=(Left+1)%Pitch;
                    V Rim,Wire;
                    FMath::SegmentDistToSegmentSafe(Mesh[Left],Mesh[Right],Rod.A,Rod.B,Rim,Wire);
                    auto Plane=[&](V Axis){return FMath::Max(Rod.A|Axis,Rod.B|Axis)+FExposedBar::Radius+1.e-4;};
                    auto Supports=[&](V Axis){return FMath::Min(Mesh[Left]|Axis,Mesh[Right]|Axis)>=Plane(Axis);};
                    V Seat=(Rim-Wire).GetSafeNormal(),Across=Rod.Normal;
                    if(!Supports(Seat)) continue;
                    if(Supports(Across)) Seat=Across;
                    else for(int k=0;k<8;++k) {
                        const V Trial=(Seat+Across).GetSafeNormal();
                        if(Supports(Trial)) Seat=Trial;
                        else Across=Trial;
                    }
                    const double Stop=Plane(Seat);
                    if((Centre[1]|Seat)<Stop) continue;
                    for(int j:{Left,Right}) {
                        V& Free=Mesh[Pitch+j];
                        const double Push=Stop-(Free|Seat);
                        if(Push<=0.) continue;
                        Free+=Seat*Push;
                        FirstChange=1;
                        LastChange=FMath::Max(LastChange,1);
                    }
                }
            }
        }
        if(!LastChange) break;
        FirstBand=FirstChange;
        LastBand=FMath::Min(Rows-1,LastChange+1);
    }
    if(Folds&&Street.Review)
        UE_LOG(LogTemp,Display,TEXT("Wrist fold %.3f faces %d"),Street.Time,Folds);
}

void FCreature::FFleshSeat::Bind(Skin* Mesh,int32 Section,int32 First,V Barycentric)
{
    Surface=Mesh; Layer=Section; Triangle=First; Weight=Barycentric;
    const auto& Id=Mesh->GetProcMeshSection(Section)->ProcIndexBuffer;
    Vertices=FIntVector(Id[First],Id[First+1],Id[First+2]);
}

TOptional<V> FCreature::FFleshSeat::Location() const
{
    auto* Coat=Surface.Get();
    const auto* Section=Coat?Coat->GetProcMeshSection(Layer):nullptr;
    if(!Section||Triangle<0||!Section->ProcIndexBuffer.IsValidIndex(Triangle+2)) return {};
    V Local=V::ZeroVector;
    for(int k=0;k<3;++k) {
        // A torn window can reuse this index for a different facet.
        if(Section->ProcIndexBuffer[Triangle+k]!=uint32(Vertices[k])) return {};
        Local+=Section->ProcVertexBuffer[Vertices[k]].Position*Weight[k];
    }
    return Coat->GetComponentTransform().TransformPosition(Local);
}

// A charging hand may already have reached the other animal. Test the
// foremost real knuckle, not the larger sphere used to transfer momentum.
// Resolve in the published skin frame so the same barycentric contact
// survives the receiver's next step.
void FCreature::FFleshSeat::Bear(const FStreet& Street,const FCreature& Hand,const FCreature& Other,
                                int Pitch,TArray<V>& Points,TArray<V>& Flow)
{
    *this={};
    const auto* Coat=Other.Hide?Other.Hide->GetProcMeshSection(0):nullptr;
    if(!Coat||Other.Mass<=0.f||!Other.Hide->IsVisible()||!Pitch) return;
    const V Root=Hand.Pos(),Aim=Hand.Strike;
    int Leading=FSkinStrip::Forearm*Pitch;
    for(int i=Leading+1;i<FSkinStrip::ArmRows*Pitch;++i)
        if((Points[i]|Aim)>(Points[Leading]|Aim)) Leading=i;
    const double Reach=Points[Leading]|Aim;
    if(Reach<=0.) return;
    const V End=Root+Points[Leading],Begin=End-Aim*Reach;
    FTransform Frame=Other.Hide->GetComponentTransform();
    Frame.AddToTranslation(Other.Pos()-Other.Previous);
    const V A=Frame.InverseTransformPosition(Begin),B=Frame.InverseTransformPosition(End);
    const FBox Path(A.ComponentMin(B),A.ComponentMax(B));
    if(!Path.Intersect(Coat->SectionLocalBox)) return;
    const auto& P=Coat->ProcVertexBuffer;
    const auto& Faces=Coat->ProcIndexBuffer;
    double First=DBL_MAX;
    for(int j=0;j+2<Faces.Num();j+=3) {
        const V X=P[Faces[j]].Position,Y=P[Faces[j+1]].Position,Z=P[Faces[j+2]].Position;
        if(!Path.Intersect(FBox(X.ComponentMin(Y).ComponentMin(Z),X.ComponentMax(Y).ComponentMax(Z)))) continue;
        // PublishSkin winds the outward normal from Z cross Y.
        if((((Z-X)^(Y-X))|(B-A))>=0.) continue;
        V At,Normal;
        if(!FMath::SegmentTriangleIntersection(A,B,X,Y,Z,At,Normal)) continue;
        const double Depth=V::DistSquared(A,At);
        if(Depth>=First) continue;
        First=Depth;
        Bind(Other.Hide,0,j,FMath::ComputeBaryCentric2D(At,X,Y,Z));
    }
    if(Triangle==INDEX_NONE) return;
    const V Hit=*Location()+Other.Pos()-Other.Previous;
    const double Over=(End-Hit)|Aim;
    if(Over<=0.||Street.Trace(Begin,Hit,0.f,Hand.Body,Other.Body).bBlockingHit) {
        *this={};
        return;
    }
    // Keep the entire joined lip fixed. Shorten in order along the
    // thrust line. The pressure solve can spread the displaced material
    // across the pad without forcing its leading edge back through skin.
    double Lip=-DBL_MAX;
    for(int i=0;i<Pitch;++i) Lip=FMath::Max(Lip,Points[i]|Aim);
    const double Share=FMath::Min(.95,Over/FMath::Max(.01,Reach-Lip));
    for(int i=Pitch;i<Points.Num();++i) {
        const double Height=(Points[i]|Aim)-Lip;
        if(Height<=0.) continue;
        Points[i]-=Aim*(Height*Share);
        Flow[i]=V::VectorPlaneProject(Flow[i],Aim);
    }
    Knuckle=End-Root;
}

// Invert the depth profile of the same rolled knuckle drawn below.
// A fully checked wrist exposes only the compressed end of the knot.
double FCreature::FFleshSeat::WristSpan(double Reach,double Pad,double R)
{
    double Low=0.,High=Reach;
    for(int i=0;i<12;++i) {
        const double D=(Low+High)*.5;
        if(D+Pad*Bulge(D,R)>Reach) High=D;
        else Low=D;
    }
    return Low;
}

// A resting knuckle can depress the soft layer without striking it.
// Re-evaluate the gap on the moving, unpressed pose. Neither rest
// positions, injury state nor the rates of the tissue solver change.
void FCreature::FFleshSeat::Imprint(const FCreature& Hand,FCreature& Other) const
{
    if(Hand.Charge<=0.f||Knuckle.IsZero()||Surface.Get()!=Other.Hide||!Location()) return;
    V At=V::ZeroVector;
    for(int k=0;k<3;++k) {
        if(!Other.Pose.IsValidIndex(Vertices[k])) return;
        At+=Other.Pose[Vertices[k]]*Weight[k];
    }
    const auto& Frame=Other.Hide->GetComponentTransform();
    const V Direction=Frame.InverseTransformVectorNoScale(Hand.Strike);
    const V Approach=Frame.InverseTransformPosition(Hand.Pos()+Knuckle)-At;
    const double Depth=Approach|Direction;
    const double Span=FMath::Min(.8,Hand.StrikePad(Hand.Charge)*Hand.Radius()/Other.FreeRadius());
    const double Across=V::VectorPlaneProject(Approach,Direction).Size();
    if(Depth<=0.||Across>=Span) return;
    const double KnuckleCompression=FMath::Min(.18*Span,.31*Depth)*(1.-FMath::SmoothStep(.0,Span,Across));
    for(V& P:Other.Pose) {
        const V Offset=P-At;
        const double U=Offset.SizeSquared()/(Span*Span);
        if(U>=1.) continue;
        P+=(Direction+V::VectorPlaneProject(Offset,Direction)/Span)*(KnuckleCompression*FMath::Square(1.-U));
    }
}

// Both the closing hand and the compressed wrist use this same
// contact frame. The thumb seats first, followed by the load-bearing
// fingers and the little finger. Sustained grip comes from the actual
// pull measured by the counter, independent of animation rate.
struct FClasp
{
    static constexpr int Count=FTendon::Fingers;
    static constexpr double Angles[Count]={-.71,.21,1.14,2.1,3.83};
    static constexpr double Widths[Count]={.99,1.12,.93,.73,1.29};
    static constexpr int Depth[Count]={5,6,5,4,2};
    static constexpr int Seat(int k) {return FSkinStrip::Forearm-Depth[k];}
    V Axis,T,B;
    FClasp(V Along):Axis(Along) {
        T=V::VectorPlaneProject(Up,Axis).GetSafeNormal(1.e-6,V::RightVector);
        B=Axis^T;
    }
    V Around(int k) const {return T*FMath::Cos(Angles[k])+B*FMath::Sin(Angles[k]);}
    static double Closure(int k,double Load) {
        constexpr double Start[Count]={.029,.11,.21,.33,0.};
        return FMath::SmoothStep(Start[k],.52+.71*Start[k],Load);
    }
    // Move material around each loaded section. Restore the displaced
    // area in the ridges between the fingers. The wrist centreline and
    // both endpoints remain fixed as pressure crosses the palm.
    double Squeeze(FSkinStrip& Surface,int Sides,double Load) const {
        constexpr int End=FSkinStrip::Forearm;
        auto& P=Surface.P;
        auto Hub=[&](int Row) {
            V Sum=V::ZeroVector;
            for(int j=0;j<Sides;++j) Sum+=P[Row*Sides+j];
            return Sum/Sides;
        };
        const V Along=(Hub(End-6)-Hub(End)).GetSafeNormal(1.e-6,Axis);
        const FQuat Roll=FQuat::FindBetweenNormals(Axis,Along);
        V Aim[Count];
        for(int k=0;k<Count;k++) Aim[k]=Roll.RotateVector(Around(k));
        TArray<double,TInlineAllocator<128>> Scale;
        Scale.SetNumUninitialized(Sides);
        double Deepest=0.;
        for(int Row=End-9;Row<=End+2;Row++) {
            const V Center=Hub(Row);
            const int Base=Row*Sides;
            for(int j=0;j<Sides;++j) {
                const V Out=V::VectorPlaneProject(P[Base+j]-Center,Along).GetSafeNormal();
                double Pressure=0.;
                for(int k=0;k<Count;k++) {
                    const double Across=FMath::Max(0.,1.-(Out|Aim[k]))/(.19*Widths[k]);
                    const double Down=(Row-Seat(k))/(3.1*Widths[k]);
                    const double Core=FMath::Max(0.,1.-Across-Down*Down);
                    Pressure=FMath::Max(Pressure,Core*Core*Closure(k,Load));
                }
                Scale[j]=1.-.33*Pressure;
                auto& Color=Surface.Color[Base+j];
                Color.B=FMath::RoundToInt(Color.B*(1.-.63*Pressure));
            }
            double Before=0.,After=0.;
            for(int j=0;j<Sides;++j) {
                const int Next=(j+1)%Sides;
                const double Sector=((P[Base+j]-Center)^(P[Base+Next]-Center))|Along;
                Before+=Sector;
                After+=Sector*Scale[j]*Scale[Next];
            }
            const double Restore=FMath::Abs(After)>1.e-6?FMath::Sqrt(FMath::Clamp(Before/After,1.,1.44)):1.;
            for(int j=0;j<Sides;++j) {
                V& Point=P[Base+j];
                const V Delta=V::VectorPlaneProject(Point-Center,Along)*(Scale[j]*Restore-1.);
                if(Scale[j]*Restore<1.) Deepest=FMath::Max(Deepest,Delta.Size());
                Point+=Delta;
            }
        }
        return Deepest;
    }
};

// A loose edge bears on complete tissue sections. With a translation
// along one normal, each joining triangle's signed volume about the
// sleeve axis varies linearly with the difference of the two offsets.
// Spread pressure into neighbouring sections until both triangles
// can keep their orientation. The first section is sewn to the trunk.
template<int Rows>
static bool BendSleeve(TArrayView<V> Points,int Pitch,V Axis,const double (&Pressure)[Rows],double Slope,double TipRoom=DBL_MAX)
{
    double Rise[Rows]{},Fall[Rows]{},Length[Rows]{},Travel[Rows]{};
    auto Centre=[&](int Row) {
        V Sum=V::ZeroVector;
        for(int i=0;i<Pitch;++i) Sum+=Points[Row*Pitch+i];
        return Sum/Pitch;
    };
    V Start=Centre(0);
    for(int Row=1;Row<Rows;++Row) {
        const V End=Centre(Row);
        Length[Row]=V::Dist(Start,End);
        Rise[Row]=Fall[Row]=DBL_MAX;
        auto Limit=[&](V Edge,V Across,V Radius,double Sign) {
            // A finger curls back toward the wrist. Its radius can
            // already point behind the facet at the crease. Preserve
            // the actual triangle normal through release as well.
            const V Normal=Rows==FTendon::FingerRows?Edge^(Across^Edge):Radius^Edge;
            const double Rate=(Normal|Axis)*Sign;
            if(FMath::Abs(Rate)<1.e-9) return;
            double& Room=Rate<0.?Rise[Row]:Fall[Row];
            Room=FMath::Min(Room,.99*FMath::Max(0.,Normal|Across)/FMath::Abs(Rate));
        };
        for(int i=0;i<Pitch;++i) {
            const int a=(Row-1)*Pitch+i,b=(Row-1)*Pitch+(i+1)%Pitch;
            const V A=Points[a],B=Points[b],C=Points[a+Pitch],D=Points[b+Pitch];
            Limit(B-A,C-A,A-Start,1.);
            Limit(C-D,B-D,D-End,-1.);
        }
        Start=End;
    }
    // Prefer the same pitch as a broad face. At a sharp edge use
    // the actual room left in each strip before compressing the pad.
    for(int Pass=0;Pass<2;++Pass) {
        Travel[Rows-1]=Pressure[Rows-1];
        for(int i=Rows-1;i>0;--i) {
            const double MaxStep=Pass?Rise[i]:FMath::Min(Rise[i],Length[i]*Slope);
            Travel[i-1]=FMath::Max(Pressure[i-1],Travel[i]-MaxStep);
        }
        if(Travel[0]>0.) continue;
        for(int i=1;i<Rows;++i) {
            const double MaxStep=Pass?Fall[i]:FMath::Min(Fall[i],Length[i]*Slope);
            Travel[i]=FMath::Max(Travel[i],Travel[i-1]-MaxStep);
        }
        if(Travel[Rows-1]>TipRoom) continue;
        for(int i=1;i<Rows;++i)
            for(int j=0;j<Pitch;++j) Points[i*Pitch+j]+=Axis*Travel[i];
        return true;
    }
    return false;
}

static double TrayFront(const FPart& Part)
{
    const FStreet::FCaseLayout Rack(Part.Size);
    return Rack.Tray(0).X+.5*Rack.TraySize().X;
}

static constexpr int CordPitch=5;
static constexpr double CordInset=.35;

// Two arches can straddle a corner while all their vertices miss.
// Press the raised part into the seated sleeve, keeping the width,
// insertion and original diagonal. A clear span takes no pressure.
static void SeatCordSpans(TArray<V>& Points,TConstArrayView<int32> Faces,const FBox& Box,
    const Chaos::FImplicitObject& Hull,const FTransform& Frame,const FBox& Bounds,V From)
{
    constexpr int Band=2*CordPitch,Indices=6*(CordPitch-1);
    for(int t=0;t<Faces.Num();t+=Indices) {
        V* Strip=Points.GetData()+Faces[t];
        if(!Box.Intersect(FBox(Strip,Band))) continue;
        V Tip[Band],Bed[Band];
        for(int i=0;i<Band;++i) Tip[i]=From+Frame.InverseTransformVectorNoScale(Strip[i]);
        // A common separator for two complete arches can fail
        // even at a clear bevel. Require an actual cord edge inside
        // the convex before allowing it to press the raised fibres.
        auto Cuts=[&](V A,V B) {
            if(!Bounds.Intersect(FBox(A.ComponentMin(B),A.ComponentMax(B)))) return false;
            for(int i=0;i<10;++i) {
                const V Mid=(A+B)*.5;
                Chaos::FVec3 Axis;
                const double Gap=Hull.PhiWithNormal(Mid,Axis);
                if(Gap<0.) return true;
                const double Fall=(Mid-B)|Axis;
                if(FMath::Abs(Fall)<=Gap) return false;
                if(Fall>0.) A=Mid;
                else B=Mid;
            }
            return false;
        };
        bool Crossed=Cuts(Tip[0],Tip[CordPitch]);
        for(int i=1;i<CordPitch&&!Crossed;++i)
            Crossed=Cuts(Tip[i],Tip[CordPitch+i])||Cuts(Tip[i-1],Tip[CordPitch+i])||
                Cuts(Tip[i-1],Tip[i])||Cuts(Tip[CordPitch+i-1],Tip[CordPitch+i]);
        if(!Crossed) continue;
        for(int r:{0,CordPitch}) {
            const V Height=Tip[r+CordPitch/2]-(Tip[r]+Tip[r+CordPitch-1])*.5;
            for(int j=0;j<CordPitch;++j)
                Bed[r+j]=Tip[r+j]-Height*FMath::Sin(UE_DOUBLE_PI*j/(CordPitch-1));
        }
        FSkinPlane Stop;
        if(!HoldSkinPatch(Hull,Bounds,Bed,Tip,Stop)) continue;
        for(int r:{0,CordPitch}) {
            double Press=0.;
            for(int i=r;i<r+CordPitch;++i) {
                const double Depth=Stop.Height-(Tip[i]|Stop.Normal);
                const double Travel=(Bed[i]-Tip[i])|Stop.Normal;
                if(Depth>0.&&Travel>0.) Press=FMath::Max(Press,FMath::Min(1.,Depth/Travel));
            }
            for(int i=r;i<r+CordPitch;++i)
                Strip[i]+=Frame.TransformVectorNoScale((Bed[i]-Tip[i])*Press);
        }
    }
}

static bool ClearSleeveFace(TConstArrayView<V> Stroke,TConstArrayView<FSkinPlane> Planes)
{
    // A convex combination of two supporting planes also
    // supports the hull. Intersect the permitted weight
    // intervals across the triangle or swept prism.
    for(int i=0;i<Planes.Num();++i) for(int k=i+1;k<Planes.Num();++k) {
        double Lo=0.,Hi=1.;
        for(V Point:Stroke) {
            const double U=(Point|Planes[i].Normal)-Planes[i].Height;
            const double W=(Point|Planes[k].Normal)-Planes[k].Height;
            if(U<=0.&&W<=0.) {Hi=-1.;break;}
            if(U<=0.) Lo=FMath::Max(Lo,U/(U-W));
            if(W<=0.) Hi=FMath::Min(Hi,U/(U-W));
            if(Lo>=Hi) break;
        }
        if(Lo<Hi) return true;
    }
    return false;
}

// The combat sweep transfers momentum before Chaos advances the
// receiver. Seat the final skin and its tendon sheaths against the
// individual hulls in their solved pose. A thin plate can already have
// its far face nearer the knuckles than the actual contact face.
static V SeatStroke(const FStreet& Street,const FCreature& G,V Root,TArray<V>& Points,int Welded,V Socket,V Out,TConstArrayView<int32> Faces)
{
    V Shortening=V::ZeroVector;
    if(Points.Num()<=Welded) return Shortening;
    constexpr double Clearance=.23;
    auto BoundsOfArm=[&] {return FBox(Points.GetData()+Welded,Points.Num()-Welded);};
    FBox SkinBox=BoundsOfArm();
    TArray<FOverlapResult> Surfaces;
    FCollisionQueryParams Query;
    Query.AddIgnoredComponent(G.Body);
    auto FindSurfaces=[&] {
        return Street.World->OverlapMultiByChannel(Surfaces,Root+SkinBox.GetCenter(),FQuat::Identity,
            ECC_Visibility,FCollisionShape::MakeBox(SkinBox.GetExtent()+V(Clearance)),Query);
    };
    if(!FindSurfaces()) return Shortening;
    const bool Bracing=Welded&&Street.Held&& &G==&Street.Player&&!G.DrivingStroke();
    const bool Stroke=G.Connected&&(G.DrivingStroke()||G.Returning()>0.);
    constexpr int MaxBevelPlanes=24;
    struct FPadSeat {
        FSkinPlane Face;
        int Point;
        FBox Bounds;
        FTransform Frame;
        FBox LocalBox;
        TArray<FSkinPlane> Bevel;
    };
    TArray<FPadSeat,TInlineAllocator<4>> PadSeats;
    V EarlierFace=V::ZeroVector;
    bool EarlierLip=false;
    auto FrontPlane=[&](const FPart& RackPart,const FTransform& Rack) {
        const double Lip=TrayFront(RackPart);
        const V Normal=Rack.GetUnitAxis(EAxis::X);
        const double Stop=Lip-Rack.InverseTransformPosition(Root).X+Clearance;
        const bool Outside=Street.GripPatch.X>=Lip-Clearance&&(Normal|Socket)>=Stop;
        return FSkinPlane{Outside?Normal:V::ZeroVector,Stop};
    };
    TArray<FBodyInstance*,TInlineAllocator<8>> FixedLips;
    auto Seat=[&](const FOverlapResult& Hit) {
        auto* Object=Hit.GetComponent();
        if(!Hit.bBlockingHit||!Object||!Object->IsPhysicsCollisionEnabled()||
           Object==Street.Rival.Body||Object==Street.Player.Body||Object==Street.Scout.Body) return;
        const auto* Part=Street.Parts.Find(Object);
        if(Part&&(Part->Kind==FPart::Meat||Part->Kind==FPart::Prey||Part->Kind==FPart::Bird)) return;
        auto* Body=Object->GetBodyInstance(NAME_None,true,Hit.GetItemIndex());
        if(!Body) return;
        const bool Loose=Part&&Part->Kind==FPart::Loose&&Object!=Street.Held;
        const bool FixedSleeve=Welded&&!Bracing&&!Loose&&Object!=Street.Held&&!Object->IsSimulatingPhysics();
        if(FixedSleeve) FixedLips.AddUnique(Body);
        const bool Flank=Bracing&&Object!=Street.Held;
        const bool MobileGuard=Flank&&Object->IsSimulatingPhysics();
        const bool FixedGuard=Flank&&!MobileGuard;
        // A thick sleeve can meet the undersurface of one ledge and
        // the top of the next. Their axial reactions can oppose each
        // other even though the entire sleeve can clear the front lip.
        const bool InHand=Welded&&Bracing&&Object==Street.Held;
        auto BendBand=[&](V Face,const double (&Pressure)[FSkinStrip::ArmRows],double Grade) {
            if(!Bracing) return BendSleeve(Points,Welded,Face,Pressure,Grade);
            // A held lip and a fixed support can load the same sleeve
            // in either order. Slide along the first face and pay the
            // full depth of the second, keeping the welded end fixed.
            const double Into=Face|EarlierFace;
            bool Bent=false;
            if(InHand!=EarlierLip&&Into<0.) {
                const V Slide=V::VectorPlaneProject(Face,EarlierFace);
                const double Share=Slide.Size();
                // Never add more lateral travel than the requested push.
                if(Share>=-Into) {
                    double Draw[FSkinStrip::ArmRows];
                    for(int i=0;i<FSkinStrip::ArmRows;++i) Draw[i]=Pressure[i]/Share;
                    Bent=BendSleeve(Points,Welded,Slide/Share,Draw,Grade);
                }
            }
            if(!Bent&&!BendSleeve(Points,Welded,Face,Pressure,Grade)) return false;
            EarlierFace=Face;
            EarlierLip=InHand;
            return true;
        };
        // A grip on the outer edge carries the whole sleeve on
        // the aisle side. Solve the shared support once, before a
        // tray can push that sleeve through its neighbour.
        if(InHand&&Part&&Part->Finish==TEXT("display")) {
            const auto& Rack=Object->GetComponentTransform();
            const auto [Normal,Stop]=FrontPlane(*Part,Rack);
            if(!Normal.IsZero()) {
                double Load[FSkinStrip::ArmRows]{};
                const FStreet::FCaseLayout Layout(Part->Size);
                const V Half=.5*Layout.TraySize()+V(Clearance);
                const FBox Tray(-Half,Half);
                bool Clear=true,Hand=false;
                for(int i=0;i<Points.Num();++i) {
                    const double Depth=Stop-(Normal|Points[i]);
                    if(Depth<=0.) continue;
                    Clear=false;
                    const int Row=i/Welded;
                    Load[Row]=FMath::Max(Load[Row],Depth);
                    if(Hand||Row<FSkinStrip::Forearm) continue;
                    Hand=Row==FSkinStrip::Forearm;
                    // A narrower wrist can clear the lip before the
                    // flared pad. Require material on a real tray,
                    // leaving the open slots and ends unconstrained.
                    if(!Hand&&!Layout.Refrigerated()) {
                        const V Local=Rack.InverseTransformPosition(Root+Points[i]);
                        for(int Level=0;Level<=Layout.Levels;++Level)
                            if(Tray.IsInsideOrOn(Local-Layout.Tray(Level))) {Hand=true;break;}
                    }
                }
                // Only an ordinary case has nothing ahead of its lips.
                if(Clear&&!Layout.Refrigerated()) return;
                if(Hand&&BendBand(Normal,Load,.74)) return;
            }
        }
        FBox Assembly(ForceInit);
        FTransform Basis;
        TArray<V,TInlineAllocator<8>> Seats;
        bool Opposed=false;
        VisitContactHulls(*Body,[&](const Chaos::FImplicitObject& Hull,const FTransform& Frame,const FBox& Bounds) {
            if(InHand) {
                Assembly+=Bounds;
                Basis=Frame;
            }
            const FBox Box=Bounds.TransformBy(Frame).ShiftBy(-Root).ExpandBy(Clearance);
            if(!Box.Intersect(SkinBox)) return;
            // Advance from the trunk to the nearest point of the
            // overlapping patch. Keep both sides of each knuckle on
            // the same tangent even when the centre passes the face.
            const V From=Frame.InverseTransformPosition(Root);
            const V To=From+Frame.InverseTransformVectorNoScale(Box.Overlap(SkinBox).GetCenter());
            V At=From;
            Chaos::FVec3 Normal;
            double Distance=0.;
            for(int Pass=0;Pass<8;++Pass) {
                Distance=Hull.PhiWithNormal(At,Normal);
                const double Closing=(At-To)|Normal;
                if(Distance<.01||Closing<=.01||Pass==7) break;
                if(Closing<=Distance) {
                    At=To;
                    Distance=Hull.PhiWithNormal(At,Normal);
                    break;
                }
                At+=(To-At)*(Distance/Closing);
            }
            const V Axis=Frame.TransformVectorNoScale(Normal);
            const double Limit=((At-From)|Normal)-Distance+Clearance;
            const bool Struck=Stroke&&(Axis|G.Strike)<0.;
            // An unstruck fragment needs a point on a free ring in
            // this same box. A fixed lip can bend the sleeve first.
            const bool NeedsRing=Welded&&Loose&&!Struck&&!FixedGuard;
            const bool CheckBox=MobileGuard||NeedsRing;
            // Bend the reach from its socket before compressing the
            // pad. Clipping every vertex to a flat plane independently
            // can turn the underside of an oblique blow inside out.
            double Slope=0.;
            const double Radius=G.Radius();
            int Limiting=INDEX_NONE;
            double RingDepth[FSkinStrip::ArmRows]{};
            auto LoadCorner=[&](int i,double Depth) {
                if(Welded) RingDepth[i/Welded]=FMath::Max(RingDepth[i/Welded],Depth);
                const double Bend=Depth/FMath::Max(.32*Radius,(Points[i]-Socket)|Out);
                if(Bend>Slope) { Slope=Bend; Limiting=i; }
            };
            bool WithinBox=false;
            for(int i=Welded;i<Points.Num();++i) {
                const V& Point=Points[i];
                const double Depth=Limit-(Point|Axis);
                if(Depth<=0.&&(!CheckBox||WithinBox)) continue;
                // Use the footprint on the loaded face. A point can
                // start behind a thin door before the wrist bends.
                const bool Inside=Box.IsInsideOrOn(Point);
                WithinBox|=Inside;
                if(Depth>0.&&(Inside||Box.IsInsideOrOn(Point+Axis*(Depth-Clearance)))) LoadCorner(i,Depth);
            }
            auto Crosses=[&](int j,double Slack) {
                const V A=Points[Faces[j]],B=Points[Faces[j+1]],C=Points[Faces[j+2]];
                if(!Box.Intersect(FBox(A.ComponentMin(B).ComponentMin(C),A.ComponentMax(B).ComponentMax(C)))) return false;
                V Witness;
                return ProbeTriangle(Hull,From+Frame.InverseTransformVectorNoScale(A),
                    From+Frame.InverseTransformVectorNoScale(B),From+Frame.InverseTransformVectorNoScale(C),
                    Witness,Slack)>Slack;
            };
            // The two ends of a stitch can clear different sides of a
            // fixed lip. Include its crossing in the same ring bend.
            if(FixedSleeve&&
               (SkinBox.GetCenter()|Axis)-(SkinBox.GetExtent()|Axis.GetAbs())<Limit-Clearance) {
                for(int j=0;j<Faces.Num();j+=3) {
                    bool Covered=true;
                    for(int i:Faces.Slice(j,3))
                        if(i>=Welded&&Limit-(Points[i]|Axis)>RingDepth[i/Welded]) Covered=false;
                    if(Covered||!Crosses(j,.04)) continue;
                    for(int i:Faces.Slice(j,3)) if(i>=Welded) LoadCorner(i,Limit-(Points[i]|Axis));
                }
            }
            if(!Welded&&Limiting==INDEX_NONE&&
               (SkinBox.GetCenter()|Axis)-(SkinBox.GetExtent()|Axis.GetAbs())<Limit-Clearance)
                SeatCordSpans(Points,Faces,Box,Hull,Frame,Bounds,From);
            if(Limiting==INDEX_NONE||(NeedsRing&&!WithinBox)||
               FBearingPatch::ClearsRim(Box,Socket,Points[Limiting],Points)) return;
            if(InHand) {
                for(const V& Earlier:Seats) Opposed|=(Earlier|Axis)<-.95;
                Seats.Add(Axis);
            }
            // A loose edge beside a braced hand can meet one digit
            // while only the projected wrist reaches the edge. Before
            // loading the wrist, check the spans between its vertices.
            if(MobileGuard&&!WithinBox) {
                bool Near=false;
                for(int j=0;j<Faces.Num();j+=3) if(Crosses(j,-Clearance)) {Near=true;break;}
                if(!Near) return;
            }
            // Keep a positive stroke along the original axis. At a
            // shallow angle the wrist can slide up the receiver.
            // The outer threads are built on the bent arm. Only press
            // their residual thickness into the underlying pad.
            constexpr double MaxSlope=.74;
            Slope=Welded?FMath::Min(Slope,MaxSlope):0.;
            // If a cabinet tray catches only the sleeve, carry its
            // pressure between the two anchored ends. A new slope on
            // every tray would move the wrist off an already clear grip.
            if(InHand&&Part&&Part->Finish==TEXT("display")) {
                constexpr int Wrist=FSkinStrip::Forearm;
                bool ClearGrip=true;
                for(int i=Wrist;i<FSkinStrip::ArmRows;++i) ClearGrip&=RingDepth[i]==0.;
                if(ClearGrip) {
                    double Sleeve[Wrist+1]{};
                    for(int i=1;i<Wrist;++i) Sleeve[i]=RingDepth[i];
                    if(BendSleeve(Points,Welded,Axis,Sleeve,MaxSlope,0.)) return;
                }
            }
            // A held plate can sit beyond the far edge of a fixed
            // course. Let the elbow bear on the lip without driving
            // the entire wrist back along its infinite front face.
            if(FixedGuard) {
                const V Base=Frame.InverseTransformPosition(Root+Socket);
                const V Grip=Frame.InverseTransformPosition(
                    Street.Held->GetComponentTransform().TransformPosition(Street.GripPatch));
                const FBox SeatBox=Bounds.ExpandBy(Clearance);
                for(int d=0;d<3;++d) {
                    if(FMath::Min(Base[d],Grip[d])>=SeatBox.Min[d]||FMath::Max(Base[d],Grip[d])<=SeatBox.Max[d]) continue;
                    const V Middle=FMath::Lerp(Base,Grip,(SeatBox.GetCenter()[d]-Base[d])/(Grip[d]-Base[d]));
                    // Choose the closest transverse edge on the side
                    // already occupied by the shoulder. A complete wall
                    // surrounding the shoulder projection has no such lip.
                    V Lift=V::ZeroVector;
                    double Top=0.,Best=DBL_MAX;
                    for(int e=0;e<3;++e) if(e!=d) {
                        const double Side=Base[e]>SeatBox.Max[e]?1.:Base[e]<SeatBox.Min[e]?-1.:0.;
                        if(!Side) continue;
                        const double Edge=Side>0.?SeatBox.Max[e]:-SeatBox.Min[e];
                        const double Gap=FMath::Abs(Edge-Side*Middle[e]);
                        if(Gap<Best) {Best=Gap;Top=Edge;Lift=V::ZeroVector;Lift[e]=Side;}
                    }
                    if(Best>.28*Radius) continue;
                    const V Bend=Frame.TransformVectorNoScale(Lift);
                    double Pressure[FSkinStrip::ArmRows]{},PriorDepth=0.;
                    FBox PriorBand(ForceInit);
                    bool Loaded=false;
                    for(int Row=0;Row<FSkinStrip::ArmRows;++Row) {
                        FBox Band(ForceInit);
                        for(int j=0;j<Welded;++j)
                            Band+=From+Frame.InverseTransformVectorNoScale(Points[Row*Welded+j]);
                        const double Depth=FMath::Max(.0,Top-(Band.GetCenter()|Lift)+(Band.GetExtent()|Lift.GetAbs()));
                        if(Row&&SeatBox.Intersect(Band+PriorBand)) {
                            Pressure[Row-1]=PriorDepth;
                            Pressure[Row]=Depth;
                            Loaded|=PriorDepth>0.||Depth>0.;
                        }
                        PriorBand=Band;
                        PriorDepth=Depth;
                    }
                    if(Loaded&&BendSleeve(Points,Welded,Bend,Pressure,MaxSlope)) return;
                }
            }
            // A charged pad can already rest against its opponent's
            // guard. Validate the witness on the finite hull. An edge
            // inside the broad box alone cannot load the arm.
            if(Welded&&Object==Street.Held&& &G!=&Street.Player&&G.Charge>0.f) {
                const V Tip=Points[Limiting];
                const double Push=Limit-(Tip|Axis)-Clearance;
                const double Depth=FMath::Max(.32*Radius,(Tip-Socket)|Out);
                // Axial shortening under p' = p + slope * (p . out) * axis.
                const double Loss=-FMath::Min(Slope,Push/Depth)*(Axis|Out);
                Chaos::FVec3 SkinNormal;
                if(Push>0.&&Loss>Shortening.Size()&&
                   Hull.PhiWithNormal(From+Frame.InverseTransformVectorNoScale(Tip+Axis*Push),SkinNormal)<.01)
                    Shortening=Axis*Loss;
            }
            const double Width=.28*Radius;
            const FBox Footprint=Bounds.ExpandBy(Clearance);
            // Once the wrist penetrates a panel, the nearest exit can
            // be on the far side. Keep the incident side while the
            // panel still carries the full pad of an active stroke.
            const bool FreeCut=Loose&&
                !(Struck&&FBearingPatch::Covers(Footprint,At-Normal*Distance,Normal,Width));
            // A rigid obstruction can arrest several consecutive bands.
            // Bend their intact sections before crushing fibres against the
            // face. Each section must clear its deepest point without
            // reversing either triangle or pulling the welded shoulder.
            if(Welded&&!FreeCut&&Object!=Street.Held&&!Object->IsSimulatingPhysics()&&
               BendBand(Axis,RingDepth,MaxSlope)) return;
            // After a plate breaks, the trunk is no longer a reliable
            // witness for which side of each fragment the arm occupies.
            // Find the contacting rings on the actual convex shard.
            if(FreeCut&&Welded&&!Struck) {
                V Hub=V::ZeroVector;
                int Count=0;
                bool Loaded[FSkinStrip::ArmRows]{};
                for(int Row=Welded;Row<Points.Num();Row+=Welded) {
                    bool Touch=false;
                    V Centre=V::ZeroVector;
                    for(int j=Row;j<Row+Welded;++j) {
                        Centre+=Points[j];
                        if(Touch||!Box.IsInsideOrOn(Points[j])) continue;
                        const V Local=From+Frame.InverseTransformVectorNoScale(Points[j]);
                        Chaos::FVec3 Face;
                        Touch=Footprint.IsInsideOrOn(Local)&&Hull.PhiWithNormal(Local,Face)<Clearance;
                    }
                    if(Touch) {Loaded[Row/Welded]=true;Hub+=Centre/Welded;++Count;}
                }
                if(!Count) return;
                const V Joint=From+Frame.InverseTransformVectorNoScale(Hub/Count);
                Chaos::FVec3 Bearing;
                const double Gap=Hull.PhiWithNormal(Joint,Bearing);
                // Once the centreline is inside a moving plate the
                // nearest surface can be its back. Pulling the whole
                // hand through that face drives the elbow through the
                // plate. Choose a plane supporting the welded insertion.
                const V Base=From+Frame.InverseTransformVectorNoScale(Socket);
                if(Gap<0.&&((Joint-Base)|Bearing)>Gap) {
                    TArray<V> Fixed,Moving;
                    Fixed.Reserve(Welded);Moving.Init(Joint,Welded);
                    for(int i=0;i<Welded;++i) Fixed.Add(From+Frame.InverseTransformVectorNoScale(Points[i]));
                    FSkinPlane Stop;
                    if(HoldSkinPatch(Hull,Bounds,Fixed,Moving,Stop,Clearance)) {
                        // The support plane determines the incident side,
                        // not the extent of the fragment. Find the actual
                        // front face under each ring, including any fibres
                        // already overrun by the receding rear surface.
                        const V N=Frame.TransformVectorNoScale(Stop.Normal);
                        const double Level=Stop.Height-(From|Stop.Normal);
                        double Pressure[FSkinStrip::ArmRows]{};
                        for(int i=Welded;i<Points.Num();++i) {
                            double& PushOut=Pressure[i/Welded];
                            const double Travel=Level-(Points[i]|N);
                            if(Travel<=PushOut) continue;
                            const V Local=From+Frame.InverseTransformVectorNoScale(Points[i]);
                            const V StartAt=Local+Stop.Normal*Travel;
                            if(!Bounds.Intersect(FBox(StartAt.ComponentMin(Local),StartAt.ComponentMax(Local)))) continue;
                            Chaos::FReal Entry;
                            Chaos::FVec3 TouchAt,Face;
                            int32 Feature=INDEX_NONE;
                            if(Travel>1.e-5&&Hull.Raycast(StartAt,-Stop.Normal,Travel,0.,Entry,TouchAt,Face,Feature)) {
                                const double Lip=Entry>0.?Clearance/FMath::Max(1.e-5,Face|Stop.Normal):0.;
                                PushOut=FMath::Max(PushOut,Travel-FMath::Max(0.,Entry-Lip));
                            }
                        }
                        if(BendSleeve(Points,Welded,N,Pressure,MaxSlope)) return;
                        // If no common row travel fits, shear along the
                        // face and compress only the remaining depth.
                        const V Along=V::VectorPlaneProject(Out,N).GetSafeNormal();
                        double Start=-DBL_MAX;
                        for(int i=0;i<Welded;++i) Start=FMath::Max(Start,Points[i]|Along);
                        double SlopeAtRim=0.,Deepest=0.;
                        for(int i=Welded;i<Points.Num();++i) {
                            const double Depth=Level-(Points[i]|N);
                            if(Depth<=0.) continue;
                            Deepest=FMath::Max(Deepest,Depth);
                            SlopeAtRim=FMath::Max(SlopeAtRim,Depth/FMath::Max(Depth/MaxSlope,(Points[i]|Along)-Start));
                        }
                        double Seam=DBL_MAX,Floor=DBL_MAX;
                        for(int i=0;i<Welded;++i) Seam=FMath::Min(Seam,Points[i]|N);
                        for(int i=Welded;i<Points.Num();++i) {
                            V& P=Points[i];
                            P+=N*FMath::Clamp(SlopeAtRim*((P|Along)-Start),0.,Deepest);
                            Floor=FMath::Min(Floor,P|N);
                        }
                        // A face closing squarely can exhaust that travel.
                        // Share only the residual across the available
                        // depth, keeping the insertion and row order.
                        if(Floor<Level&&Seam>Floor) {
                            const double Load=FMath::Clamp((Level-Floor)/(Seam-Floor),0.,1.);
                            for(int i=Welded;i<Points.Num();++i)
                                Points[i]+=N*(Load*FMath::Max(0.,Seam-(Points[i]|N)));
                        }
                        return;
                    }
                }
                const V Push=Frame.TransformVectorNoScale(Bearing);
                const double Plane=((Joint-From)|Bearing)-Gap+Clearance;
                double Penetration=0.;
                int Contact=INDEX_NONE;
                for(int i=Welded;i<Points.Num();++i) {
                    if(!Box.IsInsideOrOn(Points[i])) continue;
                    const double Required=Plane-(Points[i]|Push);
                    if(Required<=Penetration) continue;
                    const V Local=From+Frame.InverseTransformVectorNoScale(Points[i]);
                    Chaos::FVec3 Face;
                    if(Footprint.IsInsideOrOn(Local)&&Hull.PhiWithNormal(Local,Face)<Clearance) {
                        Penetration=Required;
                        Contact=i;
                    }
                }
                if(Penetration<=0.) return;
                // Transport the whole loaded thickness. Clamping both
                // faces of the same ring to a plane folds its triangles.
                // Keep the falloff gradient below one on deep strikes.
                // A fibre beyond the far wall can start clear but land
                // inside when the neighbouring fibres unload. Include
                // that depth only on a contacting ring and a real hit.
                const double First=Penetration;
                const double Span=FMath::Max(Width,3.8*First);
                // Two loose edges can bear on the same pad. If this
                // bend drives a seated fibre back through the first edge,
                // slide the whole patch in its tangent. Pay the same
                // depth on the new face within the local bend width.
                auto Overdraw=[&](const FPadSeat& SeatAt,double Into,double Band) {
                    const V N=SeatAt.Face.Normal;
                    const V P=Points[SeatAt.Point];
                    const double Room=(P|N)-SeatAt.Face.Height;
                    // Allow for rounding on the contact face. Keep the
                    // same conservative world footprint for other seats.
                    const V Witness=P-N*(Room/N.SizeSquared());
                    if(SeatAt.Bounds.ComputeSquaredDistanceToPoint(Witness)>FMath::Square(UE_KINDA_SMALL_NUMBER)) return false;
                    const V Local=From+Frame.InverseTransformVectorNoScale(P);
                    return Into*FBearingPatch::LocalBend(Footprint,Local,Band,First,0.)>FMath::Max(.0,Room);
                };
                V Across=Push;
                for(const auto& SeatAt:PadSeats) {
                    const V N=SeatAt.Face.Normal;
                    const double Into=-(Push|N);
                    if(Into<=0.||!Overdraw(SeatAt,Into,Span)) continue;
                    // A cooked bevel can return a slightly short normal.
                    // The slide must be tangent to its own seated face.
                    const V Slide=V::VectorPlaneProject(Push,N.GetSafeNormal());
                    const double Advance=Slide|Push;
                    if(Advance<=1.e-8) continue;
                    V Trial=Slide/Advance;
                    // A finite rim may end before the infinite tangent
                    // is affordable. Keep the full new normal pressure,
                    // spending only the remaining reach along the face.
                    const bool Rim=First*First>Width*Width*Advance;
                    if(Rim) {
                        const double Reserve=Width*Width-First*First*Push.SizeSquared();
                        if(Reserve<=0.||Faces.IsEmpty()) continue;
                        const V Side=V::VectorPlaneProject(N,Push.GetSafeNormal()).GetSafeNormal();
                        // A short second plate can lose the very point
                        // that paid for the slide. Stop at its actual
                        // edge before checking the earlier support.
                        const V Seat=From+Frame.InverseTransformVectorNoScale(Points[Contact]+Push*First);
                        const V Along=Frame.InverseTransformVectorNoScale(Side);
                        V Offset=V::ZeroVector;
                        auto Touches=[&](double Travel) {
                            Chaos::FVec3 Face;
                            const double Room=Hull.PhiWithNormal(Seat+Offset+Along*Travel,Face);
                            return Room<=Clearance+UE_KINDA_SMALL_NUMBER&&
                                (Offset.IsZero()||Room>=Clearance-UE_KINDA_SMALL_NUMBER);
                        };
                        double Travel=FMath::Sqrt(Reserve);
                        if(!Touches(Travel)) {
                            if(!Touches(0.)) {
                                // The deepest fibre can clear a bevel before
                                // reaching the joint's support plane. Start
                                // under the loaded joint on that same plane.
                                Offset=V::VectorPlaneProject(Joint-Seat,Bearing.GetSafeNormal());
                                const double Left=Reserve-Offset.SizeSquared();
                                if(Left<0.||!Touches(0.)) continue;
                                // Clip the offset ray to the original bend disc.
                                const double Lead=Offset|Along;
                                Travel=FMath::Sqrt(Left+Lead*Lead)-Lead;
                            }
                            double Low=0.,High=Travel;
                            for(int k=0;k<16;++k) {
                                const double Mid=.5*(Low+High);
                                if(Touches(Mid)) Low=Mid;
                                else High=Mid;
                            }
                            Travel=Low;
                        }
                        Trial=Push+Side*(Travel/First);
                        if(!Offset.IsZero()) {
                            Trial+=Frame.TransformVectorNoScale(Offset)/First;
                            if(First*First*Trial.SizeSquared()>Width*Width+1.e-6) continue;
                        }
                    }
                    auto Reentry=[&](const FPadSeat& Prior) {
                        if(Rim&& &Prior==&SeatAt) return false; // check the finite rim below
                        const double Along=Trial|Prior.Face.Normal;
                        if(Along>=-1.e-8) return false;
                        // Even a shallower slide can spend more room than
                        // remains at a second contact. Use its actual reach.
                        return Along<FMath::Min(.0,Push|Prior.Face.Normal)-1.e-8||
                            Overdraw(Prior,-Along,FMath::Max(Width,3.8*First*Trial.Size()));
                    };
                    if(const auto* Other=PadSeats.FindByPredicate(Reentry)) {
                        if(Rim) continue;
                        // Two earlier faces leave one common tangent.
                        // Pay the new depth along that edge only if the
                        // bend fits and no other contact becomes deeper.
                        const V Edge=N^Other->Face.Normal;
                        const double AlongEdge=Edge|Push;
                        if(FMath::Abs(AlongEdge)<=1.e-8) continue;
                        Trial=Edge/AlongEdge;
                        if(First*First*Trial.SizeSquared()>Width*Width||PadSeats.ContainsByPredicate(Reentry)) continue;
                    }
                    if(Rim) {
                        // The old witness can clear while a different
                        // ring cuts the edge. Require a common separator
                        // for each real triangle against the old cut.
                        const FBox& EdgeBox=SeatAt.LocalBox;
                        const double Band=FMath::Max(Width,3.8*First*Trial.Size());
                        TArray<V> Bent;
                        Bent.Reserve(Points.Num());
                        for(int i=0;i<Points.Num();++i) {
                            const V Local=From+Frame.InverseTransformVectorNoScale(Points[i]);
                            const double Travel=i<Welded?0.:FBearingPatch::LocalBend(Footprint,Local,Band,First,0.);
                            Bent.Add(SeatAt.Frame.InverseTransformPosition(Root+(Points[i]+Trial*Travel)));
                        }
                        FSkinPlane Limits[6+MaxBevelPlanes];
                        for(int i=0;i<3;++i) {
                            V BoxAxis=V::ZeroVector; BoxAxis[i]=1.;
                            Limits[2*i]={BoxAxis,EdgeBox.Max[i]};
                            Limits[2*i+1]={-BoxAxis,-EdgeBox.Min[i]};
                        }
                        int Used=6;
                        for(const auto& Face:SeatAt.Bevel) Limits[Used++]=Face;
                        bool Free=true;
                        for(int i=0;i<Faces.Num()&&Free;i+=3) {
                            const V Tri[3]={Bent[Faces[i]],Bent[Faces[i+1]],Bent[Faces[i+2]]};
                            if(EdgeBox.Intersect(FBox(Tri,3))) Free=ClearSleeveFace(Tri,MakeConstArrayView(Limits,Used));
                        }
                        if(!Free) continue;
                    }
                    Across=Trial;
                    break;
                }
                const double Reach=FMath::Max(Width,3.8*First*Across.Size());
                const V LocalShift=Frame.InverseTransformVectorNoScale(Across);
                for(int Row=Welded;Row<Points.Num();Row+=Welded) if(Loaded[Row/Welded]) {
                    for(int i=Row;i<Row+Welded;++i) {
                        const double Need=Plane-(Points[i]|Push);
                        if(Need<=First) continue;
                        const V Local=From+Frame.InverseTransformVectorNoScale(Points[i]);
                        // Keep the ordinary far-wall solution if the
                        // extra slide would catch a previously clear fibre.
                        if(Across!=Push) {
                            const V Trial=Local+LocalShift*FBearingPatch::LocalBend(Footprint,Local,Reach,First,0.);
                            Chaos::FVec3 TestNormal;
                            if(Footprint.IsInsideOrOn(Trial)&&Hull.PhiWithNormal(Trial,TestNormal)<0.) Across=Push;
                        }
                        const double Draw=FBearingPatch::LocalBend(Footprint,Local,Span,First,0.);
                        const V End=Local+Bearing*Draw;
                        Chaos::FVec3 Face;
                        if(!Footprint.IsInsideOrOn(End)||Hull.PhiWithNormal(End,Face)>=0.) continue;
                        // The final span can only increase. At this
                        // minimum span the weight is already positive
                        // since distance to the box is at most Draw.
                        const double Weight=FBearingPatch::LocalBend(Footprint,Local,FMath::Max(Width,3.8*Need),1.,0.);
                        Penetration=FMath::Max(Penetration,Need/Weight);
                    }
                }
                if(Penetration>First) Across=Push;
                const double Blend=Across==Push?FMath::Max(Width,3.8*Penetration):Reach;
                // Extending a loose face's pressure over the far wall can
                // pull an originally clear ring into that same wall. A
                // braced sleeve may pass over a shorter edge instead.
                if(Bracing&&Penetration>First) {
                    constexpr int Rows=FSkinStrip::ArmRows;
                    FBox Rings[Rows],Patch(ForceInit);
                    double Press[Rows]{};
                    bool Reentered=false;
                    for(int i=0;i<Rows;++i) {
                        Rings[i].Init();
                        for(int j=0;j<Welded;++j) {
                            const V P=Points[i*Welded+j];
                            const V Local=From+Frame.InverseTransformVectorNoScale(P);
                            Rings[i]+=Local;
                            if(!i||Loaded[i]||Reentered) continue;
                            const double Draw=FBearingPatch::LocalBend(Footprint,Local,Blend,Penetration,0.);
                            if(Draw<=0.) continue;
                            const V End=From+Frame.InverseTransformVectorNoScale(P+Across*Draw);
                            Chaos::FVec3 Face;
                            Reentered=Bounds.IsInside(End)&&Hull.PhiWithNormal(End,Face)<0.&&
                                Hull.PhiWithNormal(Local,Face)>=Clearance;
                        }
                        if(!i) continue;
                        const FBox Band=Rings[i-1]+Rings[i];
                        if(!Band.Intersect(Footprint)) continue;
                        Patch+=Band;
                        Press[i-1]=Press[i]=1.;
                    }
                    double Best=FMath::Min(First,Width);
                    V Shift=V::ZeroVector;
                    // A clear tray may already have been visited. Spend
                    // only its free gap before sliding along its lip,
                    // independently of the order of the two contacts.
                    V LipAxis=V::ZeroVector;
                    double LipRoom=DBL_MAX;
                    if(Reentered) {
                        const auto* RackPart=Street.Parts.Find(Street.Held);
                        if(RackPart&&RackPart->Finish==TEXT("display")) {
                            const auto Lip=FrontPlane(*RackPart,Street.Held->GetComponentTransform());
                            LipAxis=Lip.Normal;
                            if(!LipAxis.IsZero()) for(const V& P:Points)
                                LipRoom=FMath::Min(LipRoom,(P|LipAxis)-Lip.Height);
                        }
                    }
                    if(Reentered&&Patch.IsValid) for(int d=0;d<3;++d) {
                        const double Side=Joint[d]>Bounds.GetCenter()[d]?1.:-1.;
                        V Unit=V::ZeroVector; Unit[d]=Side;
                        const V N=Frame.TransformVectorNoScale(Unit);
                        V Along=N;
                        if((N|EarlierFace)<0.) Along=V::VectorPlaneProject(N,EarlierFace.GetSafeNormal()).GetSafeNormal();
                        const double Need=Side>0.?Footprint.Max[d]-Patch.Min[d]:Patch.Max[d]-Footprint.Min[d];
                        const double Gain=Along|N;
                        if(Gain<=1.e-6||Need<=0.||Need>=Best*Gain) continue;
                        double StrokeSize=Need/Gain;
                        const double Extra=-(Along|LipAxis)*StrokeSize-FMath::Max(.0,LipRoom);
                        if(Extra>0.) {
                            // Preserve the full separation from the carton.
                            const V Sideways=V::VectorPlaneProject(LipAxis,N);
                            if(Sideways.SizeSquared()<=1.e-8) continue;
                            const V Move=Along*StrokeSize+Sideways*(Extra/Sideways.SizeSquared());
                            if((Move|EarlierFace)<-1.e-6||Move.SizeSquared()>=Best*Best) continue;
                            StrokeSize=Move.Size();
                            Along=Move/StrokeSize;
                        }
                        Best=StrokeSize;
                        Shift=Along;
                    }
                    if(!Shift.IsZero()) {
                        for(double& Value:Press) Value*=Best;
                        auto Trial=Points;
                        if(BendSleeve(Trial,Welded,Shift,Press,MaxSlope,0.)) {
                            // A rigid ring translation carries the bounds
                            // of the whole strip, including its diagonal.
                            bool Clear=true;
                            for(int i=1;i<Rows&&Clear;++i) {
                                const V Delta=Trial[i*Welded]-Points[i*Welded];
                                Rings[i]=Rings[i].ShiftBy(Frame.InverseTransformVectorNoScale(Delta));
                                Clear=!(Rings[i-1]+Rings[i]).Intersect(Bounds);
                            }
                            if(Clear) {Points=MoveTemp(Trial);return;}
                        }
                    }
                }
                for(int i=Welded;i<Points.Num();++i) {
                    V& Vertex=Points[i];
                    const V Local=From+Frame.InverseTransformVectorNoScale(Vertex);
                    Vertex+=Across*FBearingPatch::LocalBend(Footprint,Local,Blend,Penetration,0.);
                }
                if(!Bracing) {
                    // Copy only the supporting planes of a paid bend while
                    // the shape is locked. As in SleeveAcross, the cooked
                    // vertices already enclose the outside of the bevel.
                    auto& PaidSeat=PadSeats.Add_GetRef(FPadSeat{{Push,Plane},Contact,Box,Frame,Bounds,{}});
                    if(!Faces.IsEmpty()) {
                        FSkinPlane Bevel[MaxBevelPlanes];
                        const int Used=FSkinPlane::Supports(Hull,MakeArrayView(Bevel),0.);
                        if(Used) PaidSeat.Bevel.Append(Bevel,Used);
                    }
                }
                return;
            }
            for(int i=Welded;i<Points.Num();++i) {
                V& Point=Points[i];
                const double Travel=FMath::Max(.0,(Point-Socket)|Out);
                const double Depth=Limit-(Point|Axis);
                double Move=Slope*Travel;
                if(Move<Depth) {
                    // Only distance past an edge relaxes the pressure.
                    // Counting penetration behind the panel as side
                    // clearance left the fingers in the middle of it.
                    const double Gap=Box.ComputeSquaredDistanceToPoint(Point+Axis*Depth);
                    Move+=(Depth-Move)*(1.-FMath::SmoothStep(.0,Width*Width,Gap));
                }
                if(FreeCut) {
                    // On an oblique cut the projection can miss the edge
                    // while the fibre itself is buried. Cover that depth
                    // within the local bend width, without adding travel.
                    const V Local=From+Frame.InverseTransformVectorNoScale(Point);
                    Move=FBearingPatch::LocalBend(Footprint,Struck?Local+Normal*Depth:Local,Width,Depth,Move);
                    if(Struck&&Move<Depth)
                        Move=FMath::Max(Move,FBearingPatch::LocalBend(Footprint,Local,Width,FMath::Min(Depth,Width),0.));
                }
                Point+=Axis*Move;
            }
        });
        if(Opposed) {
            // Compress only as far as the shared lip. This translation
            // leaves the first ring sewn to the shoulder. It is unavailable
            // if the shoulder itself is already between the plates.
            const V From=Basis.InverseTransformPosition(Root);
            const V Base=Basis.InverseTransformPosition(Root+Socket);
            const V Rim=Base.BoundToBox(Assembly.Min,Assembly.Max);
            const V Normal=(Base-Rim).GetSafeNormal();
            if(Normal.IsZero()) return;
            const V Axis=Basis.TransformVectorNoScale(Normal);
            const double Limit=((Rim-From)|Normal)+Clearance;
            double Pressure[FSkinStrip::ArmRows]{};
            for(int j=0;j<Points.Num();++j) {
                double& Move=Pressure[j/Welded];
                Move=FMath::Max(Move,Limit-(Points[j]|Axis));
            }
            BendSleeve(Points,Welded,Axis,Pressure,.74);
        }
    };
    for(const auto& Hit:Surfaces) Seat(Hit);
    // A guard can deflect the sleeve beyond the original overlap.
    // Keep the solved contacts in their original order. Check only
    // newly reached bodies, including separate instances of a mesh.
    const FBox Bent=BoundsOfArm();
    if(!SkinBox.IsInsideOrOn(Bent.Min)||!SkinBox.IsInsideOrOn(Bent.Max)) {
        SkinBox=Bent;
        const auto Prior=MoveTemp(Surfaces);
        if(FindSurfaces()) for(const auto& Hit:Surfaces) {
            if(!Prior.ContainsByPredicate([&](const auto& Old) {
                return Old.GetComponent()==Hit.GetComponent()&&Old.GetItemIndex()==Hit.GetItemIndex();
            })) Seat(Hit);
        }
    }
    // Bending against a neighbouring ledge can drag a stitch back
    // across a rim. Seat only the residual cut in the finished sleeve.
    const double BendWidth=.28*G.Radius();
    FBox SleeveBox=SkinBox;
    for(auto* Body:FixedLips) VisitContactHulls(*Body,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
        const FBox Box=Bounds.TransformBy(Frame).ShiftBy(-Root);
        if(!Box.Intersect(SleeveBox)) return;
        const V From=Frame.InverseTransformPosition(Root);
        Chaos::FVec3 Axis;
        const double Gap=Hull.PhiWithNormal(From,Axis);
        if(Gap<=0.) return;
        for(int j=0;j<Faces.Num();j+=3) {
            const auto Tri=Faces.Slice(j,3);
            const V Patch[]={Points[Tri[0]],Points[Tri[1]],Points[Tri[2]]};
            if(!Box.Intersect(FBox(Patch,3))) continue;
            V P[3],Witness;
            for(int i=0;i<3;++i) P[i]=From+Frame.InverseTransformVectorNoScale(Patch[i]);
            if(ProbeTriangle(Hull,P[0],P[1],P[2],Witness,.04)<=.04) continue;
            FSkinPlane Stop{Axis,(From|Axis)-Gap};
            const double Slack=FMath::Min3(P[0]|Axis,P[1]|Axis,P[2]|Axis)-Stop.Height;
            const double Room=Stop.SeatFold(Hull,Bounds,P,From,nullptr,Slack);
            if(Room>=-.04||Clearance-Room>BendWidth) continue;
            for(int i=0;i<3;++i) if(Tri[i]>=Welded) {
                const double Lift=Stop.Height+Clearance-(P[i]|Stop.Normal);
                if(Lift<=0.) continue;
                Points[Tri[i]]+=Frame.TransformVectorNoScale(Stop.Normal*Lift);
                SleeveBox+=Points[Tri[i]];
            }
        }
    });
    return Shortening;
}

// Follow the material patch as the load turns in the hand.
static bool PalmContact(UPrimitiveComponent& Load,V Start,V Patch,double Knuckle,const FPart* Part,FHitResult& Face)
{
    const bool Found=Load.LineTraceComponent(Face,Start,Patch+(Patch-Start).GetSafeNormal()*3.,FCollisionQueryParams{});
    if(!Found||Face.ImpactNormal.IsNearlyZero()) {
        // A grazing line can leave the edge of a tray before reaching
        // the retained grip. Require the same cooked face under the pad.
        if(!Part||Part->Finish!=TEXT("display")||Knuckle<=0.||Face.bStartPenetrating) return Found;
        constexpr double Tolerance=.05;
        const auto& Rack=Load.GetComponentTransform();
        const double Lip=TrayFront(*Part);
        if(Rack.InverseTransformPosition(Start).X<=Lip||
           FMath::Abs(Rack.InverseTransformPosition(Patch).X-Lip)>Tolerance||
           (Found&&V::DistSquared(Face.ImpactPoint,Patch)>Tolerance*Tolerance)) return Found;
        const V Out=Rack.GetUnitAxis(EAxis::X);
        FHitResult Rim;
        if(!Load.LineTraceComponent(Rim,Patch+Out*3.,Patch-Out*3.,FCollisionQueryParams{})||
           Rim.bStartPenetrating||(Rim.ImpactNormal|Out)<.999||
           V::DistSquared(Rim.ImpactPoint,Patch)>Tolerance*Tolerance) return Found;
        Face=Rim;
        return true;
    }
    if(Part&&Part->Finish==TEXT("display")&&Knuckle>0.&&!Face.bStartPenetrating) {
        // The middle finger can reach the backing through a slot
        // too narrow for the palm. Roll onto the first tray that
        // actually bears the knuckles. A clear slot keeps its patch.
        const auto& Rack=Load.GetComponentTransform();
        const double Back=Part->Size.X*.5;
        if(Rack.InverseTransformPosition(Start).X>Back&&
           Rack.InverseTransformPosition(Face.ImpactPoint).X<=Back+.01) {
            FHitResult Rim;
            if(Load.SweepComponent(Rim,Start,Face.ImpactPoint,FQuat::Identity,FCollisionShape::MakeSphere(Knuckle))&&
               !Rim.bStartPenetrating&&Rack.InverseTransformPosition(Rim.ImpactPoint).X>Back+.01)
                Face=Rim;
        }
    }
    return true;
}

static bool CheckTrayFinger(FStreet& Rig);

// Reuse the loose display after the pad checks. A loaded section
// wider than the space between trays has a clear path to their rims.
bool CheckTraySleeve(FStreet& Rig)
{
    auto* Case=Rig.Held;
    if(!Case||!Case->IsSimulatingPhysics()) return false;
    const FStreet::FCaseLayout Layout(Rig.Parts.FindChecked(Case).Size);
    const FTransform Saved=Case->GetComponentTransform();
    const double Middle=.5*(Layout.Tray(0).Z+Layout.Tray(1).Z);
    const double Edge=Layout.Tray(0).X+.5*Layout.TraySize().X;
    const V Root=Rig.Player.Pos();
    const FQuat Facing(Up,UE_DOUBLE_PI);
    constexpr int Pitch=8,Rows=FSkinStrip::ArmRows;
    TArray<int32> Faces;
    for(int i=1;i<Rows;++i) for(int j=0;j<Pitch;++j) {
        const int A=(i-1)*Pitch+j,B=(i-1)*Pitch+(j+1)%Pitch;
        Faces.Append({A,A+Pitch,B,B,A+Pitch,B+Pitch});
    }
    bool Valid=true;
    for(int Pass=0;Pass<3;++Pass) {
        // The narrow sleeve bears on only the upper tray. The last
        // stroke passes just beyond the end of the whole display.
        const double Span=Pass==1?12.:28.,Rise=Pass==1?10.:0.;
        const double Lateral=Pass==2?.5*Layout.S.Y+Span+1.:0.;
        Case->SetWorldLocationAndRotation(Root-Facing.RotateVector(V(163.,Lateral,Middle)),Facing,
            false,nullptr,ETeleportType::TeleportPhysics);
        TGuardValue<V> Grip(Rig.GripPatch,V(Layout.S.X*.5,FMath::Min(Lateral,.5*Layout.S.Y),Middle+Rise));
        const V Socket(78.,0.,Rise);
        TArray<V> Raw,Clear;
        for(int i=0;i<Rows;++i) for(int j=0;j<Pitch;++j) {
            const double T=double(i)/(Rows-1),Angle=2.*UE_DOUBLE_PI*j/Pitch;
            const V Rim=Socket+V(.0,Span*FMath::Cos(Angle),Span*FMath::Sin(Angle));
            Raw.Add(Rim+V::ForwardVector*(40.*T));
            Clear.Add(Rim+V::ForwardVector*((85.-Edge-.23)*T));
        }
        auto Seated=Raw;
        SeatStroke(Rig,Rig.Player,Root,Seated,Pitch,Socket,V::ForwardVector,Faces);
        double Before=0.,After=0.,Witness=0.;
        VisitContactHulls(Case->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
            auto Measure=[&](const TArray<V>& Strip,double& Worst) {
                for(int k=0;k<Faces.Num();k+=3) {
                    V Tri[3],Point;
                    for(int j=0;j<3;++j) Tri[j]=Frame.InverseTransformPosition(Root+Strip[Faces[k+j]]);
                    if(Bounds.Intersect(FBox(Tri,3))) Worst=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Worst);
                }
            };
            Measure(Raw,Before);
            Measure(Seated,After);
            Measure(Clear,Witness);
        });
        bool Anchored=true;
        for(int i=0;i<Pitch;++i) Anchored&=Seated[i]==Raw[i];
        UE_LOG(LogTemp,Display,TEXT("Tray sleeve %d depth %.4f after %.4f witness %.4f anchored %d"),
            Pass,Before,After,Witness,int(Anchored));
        Valid&=Anchored&&Witness<.01&&After<.01&&
            (Pass==2?(Before==0.&&Seated==Raw):Before>.25);
    }
    // Both surfaces touch at once on the street. Also put the second
    // surface outside the initial sleeve box, in each order. The first
    // bend must reach it before the second can reopen the paid seam.
    for(int Start=0;Start<3;++Start) {
        const bool DeckFirst=Start==1,LipFirst=Start==2;
        const V Base=Root+Up*(600.+400.*Start),Socket(78.,0.,0.);
        const FQuat Tilt=Rot(-3.2,180.,0.).Quaternion();
        const V Contact(Edge,0.,DeckFirst?Layout.Tray(0).Z:Middle);
        const V RackAt=DeckFirst?Base+Socket+V(28.,0.,30.75)-Tilt.RotateVector(V(Edge,0.,-.5*Layout.S.Z)):
            Base+Socket-Tilt.RotateVector(Contact+V(28.,0.,0.));
        TGuardValue<V> Grip(Rig.GripPatch,Contact);
        const double Level=LipFirst?-28.70:-28.30;
        auto* Deck=Rig.PrepareShape(TEXT("Cube"),TEXT("cement"),Base+V(110.,0.,Level-10.),V(180.,150.,20.),Rot::ZeroRotator);
        TArray<V> Raw,Clear;
        for(int i=0;i<Rows;++i) for(int j=0;j<Pitch;++j) {
            const double T=double(i)/(Rows-1),Angle=2.*UE_DOUBLE_PI*j/Pitch;
            const V Radial(0.,FMath::Cos(Angle),FMath::Sin(Angle));
            Raw.Add(Socket+Radial*(DeckFirst?28.+2.*T:28.)+V(44.*T,0.,Start==0?-.65*T:0.));
            Clear.Add(Socket+Radial*28.+V::ForwardVector*(20.*T));
        }
        auto Seat=[&](TArray<V>& Strip){SeatStroke(Rig,Rig.Player,Base,Strip,Pitch,Socket,V::ForwardVector,Faces);};
        auto Place=[&]{Case->SetWorldLocationAndRotation(RackAt,Tilt,false,nullptr,ETeleportType::TeleportPhysics);};
        auto First=Raw,Seated=Raw,Idle=Clear;
        if(DeckFirst) Rig.Solid(Deck,false);
        if(LipFirst) Place();
        if(Start) Seat(First);
        if(!DeckFirst) Rig.Solid(Deck,false);
        if(!LipFirst) Place();
        Seat(Seated);
        Seat(Idle);
        // Confirm an actual tray intersection, not just its front plane.
        double Cut=0.,Initial=0.;
        VisitContactHulls(Case->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
            auto Probe=[&](const TArray<V>& Strip,double& Worst) {
                for(int t=0;t<Faces.Num();t+=3) {
                    V Tri[3],Point;
                    for(int j=0;j<3;++j) Tri[j]=Frame.InverseTransformPosition(Base+Strip[Faces[t+j]]);
                    if(Bounds.Intersect(FBox(Tri,3))) Worst=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Worst);
                }
            };
            Probe(Raw,Initial);
            Probe(DeckFirst?First:Raw,Cut);
        });
        const auto& Rack=Case->GetComponentTransform();
        double LipGap=DBL_MAX;
        bool Anchored=true;
        for(int i=0;i<Seated.Num();++i) {
            LipGap=FMath::Min(LipGap,Rack.InverseTransformPosition(Base+Seated[i]).X-Edge);
            if(i<Pitch) Anchored&=Seated[i]==Raw[i];
        }
        const double Before=FBox(LipFirst?First:Raw).Min.Z-Level,Gap=FBox(Seated).Min.Z-Level;
        UE_LOG(LogTemp,Display,TEXT("Dual seat %d initial %.4f deck %.4f tray %.4f gaps %.4f %.4f anchored %d idle %d"),
            Start,Initial,Before,Cut,Gap,LipGap,int(Anchored),int(Idle==Clear));
        Valid&=(!DeckFirst||Initial==0.)&&(!LipFirst||FBox(Raw).Min.Z>Level+.23)&&
            Before<-.05&&Cut>.05&&Gap>=.229&&LipGap>=.229&&Anchored&&Idle==Clear;
        Deck->DestroyComponent();
    }
    // The upper arm and elbow cross different trays during a turn.
    // The wrist and grasping pad already clear the lip. The same
    // socket and grip admit a continuous sleeve on the aisle side.
    for(const double Turn:{-1.,1.}) {
        constexpr int Wrist=FSkinStrip::Forearm;
        const FQuat Tilt=Rot(0.,180.-23.*Turn,8.*Turn).Quaternion();
        const V Touch(Edge,-60.*Turn,Layout.Tray(2).Z);
        TGuardValue<V> Grip(Rig.GripPatch,Touch);
        const V Reach(-35.,-63.*Turn,76.),Along=Reach.GetSafeNormal();
        const V Across=(Up^Along).GetSafeNormal(),Rise=Along^Across;
        const V Base=Touch+V(13.,0.,0.)-Reach,Origin=Base-78.*Along;
        Case->SetWorldLocationAndRotation(Root-Tilt.RotateVector(Origin),Tilt,
            false,nullptr,ETeleportType::TeleportPhysics);
        const V Socket=Tilt.RotateVector(Base-Origin),Out=Tilt.RotateVector(Along);
        TArray<V> Raw,Clear;
        for(int i=0;i<Rows;++i) {
            const double T=FMath::Min(1.,double(i)/Wrist);
            const double Span=FMath::Min(30.,10.+100.*(1.-T));
            const double Flex=FMath::Sin(UE_DOUBLE_PI*T);
            const V Core=Base+Reach*T+Along*(2.5*FMath::Max(0,i-Wrist)/(Rows-Wrist-1));
            for(int j=0;j<Pitch;++j) {
                const double Angle=2.*UE_DOUBLE_PI*j/Pitch;
                const V P=Core-Origin+Span*(Across*FMath::Cos(Angle)+Rise*FMath::Sin(Angle));
                Raw.Add(Tilt.RotateVector(P-V(26.*Flex,0.,0.)));
                Clear.Add(Tilt.RotateVector(P+V(12.*Flex,0.,0.)));
            }
        }
        auto Seated=Raw,Idle=Clear;
        SeatStroke(Rig,Rig.Player,Root,Seated,Pitch,Socket,Out,Faces);
        SeatStroke(Rig,Rig.Player,Root,Idle,Pitch,Socket,Out,Faces);
        int Loaded=0;
        double After=0.,Witness=0.,Drift=0.;
        VisitContactHulls(Case->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
            auto Depth=[&](const TArray<V>& Strip) {
                double Cut=0.;
                for(int k=0;k<Faces.Num();k+=3) {
                    V Tri[3],Point;
                    for(int j=0;j<3;++j) Tri[j]=Frame.InverseTransformPosition(Root+Strip[Faces[k+j]]);
                    if(Bounds.Intersect(FBox(Tri,3))) Cut=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Cut);
                }
                return Cut;
            };
            if(Bounds.GetSize().Z<4.&&Depth(Raw)>.25) ++Loaded;
            After=FMath::Max(After,Depth(Seated));
            Witness=FMath::Max(Witness,Depth(Clear));
        });
        for(int i=0;i<Raw.Num();++i)
            if(i<Pitch||i>=Wrist*Pitch) Drift=FMath::Max(Drift,V::Dist(Seated[i],Raw[i]));
        UE_LOG(LogTemp,Display,TEXT("Tray turn %.0f trays %d depth %.4f witness %.4f drift %.4f idle %d"),
            Turn,Loaded,After,Witness,Drift,int(Idle==Clear));
        Valid&=Loaded>=2&&After<.01&&Witness<.01&&Drift<.01&&Idle==Clear;
    }
    // The wrist fits ahead of the lips while the flared pad meets
    // only one tray. The lower shelves have no purchase on that pad.
    for(double Side:{-1.,1.}) {
        constexpr int Wrist=FSkinStrip::Forearm;
        const FQuat Tilt=Rot(3.,-93.*Side,-.5*Side).Quaternion();
        const V Origin(200.,0.,-144.),Base(140.,30.*Side,-123.);
        const V Touch(Edge,184.*Side,Layout.Tray(2).Z);
        const V Run=V(Edge+10.,Touch.Y,-28.)-Base;
        const V Along=Run.GetSafeNormal(),Across=(Up^Along).GetSafeNormal(),Rise=Along^Across;
        const V Socket=Tilt.RotateVector(Base-Origin);
        TGuardValue<V> Grip(Rig.GripPatch,Touch);
        Case->SetWorldLocationAndRotation(Root-Tilt.RotateVector(Origin),Tilt,false,nullptr,ETeleportType::TeleportPhysics);
        TArray<V> Raw,Clear;
        double Paid=0.;
        for(int i=0;i<Rows;++i) {
            const double T=FMath::Max(.0,double(i-Wrist)/(Rows-Wrist-1));
            const V Hub=Base+Run*(FMath::Min(1.,double(i)/Wrist)+.10*T);
            const double Span=FMath::Lerp(9.,.1,T)+17.*FMath::Sin(UE_DOUBLE_PI*T);
            double Travel=0.;
            for(int j=0;j<Pitch;++j) {
                const double Angle=2.*UE_DOUBLE_PI*j/Pitch;
                const V P=Hub+Span*(Across*FMath::Cos(Angle)+Rise*FMath::Sin(Angle));
                Raw.Add(Tilt.RotateVector(P-Origin));
                Travel=FMath::Max(Travel,Edge+.24-P.X);
            }
            Paid=FMath::Max(Paid,Travel);
            for(int j=0;j<Pitch;++j) Clear.Add(Raw[i*Pitch+j]+Tilt.RotateVector(V(Travel,0.,0.)));
        }
        auto Seated=Raw,Idle=Clear;
        SeatStroke(Rig,Rig.Player,Root,Seated,Pitch,Socket,Tilt.RotateVector(Along),Faces);
        SeatStroke(Rig,Rig.Player,Root,Idle,Pitch,Socket,Tilt.RotateVector(Along),Faces);
        int Loaded=0;
        double After=0.,Witness=0.,Drift=0.;
        VisitContactHulls(Case->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
            auto Depth=[&](const TArray<V>& Strip) {
                double Cut=0.;
                for(int k=0;k<Faces.Num();k+=3) {
                    V Tri[3],Point;
                    for(int j=0;j<3;++j) Tri[j]=Frame.InverseTransformPosition(Root+Strip[Faces[k+j]]);
                    if(Bounds.Intersect(FBox(Tri,3))) Cut=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Cut);
                }
                return Cut;
            };
            if(Depth(Raw)>.25) ++Loaded;
            After=FMath::Max(After,Depth(Seated));
            Witness=FMath::Max(Witness,Depth(Clear));
        });
        bool Fixed=true;
        for(int i=0;i<Raw.Num();++i) {
            if(i<Pitch) Fixed&=Seated[i]==Raw[i];
            Drift=FMath::Max(Drift,V::Dist(Seated[i],Raw[i]));
        }
        UE_LOG(LogTemp,Display,TEXT("Tray flare %.0f loads %d depth %.4f witness %.4f drift %.4f paid %.4f idle %d"),
            Side,Loaded,After,Witness,Drift,Paid,int(Idle==Clear));
        Valid&=Fixed&&Loaded==1&&After<.01&&Witness<.01&&Drift<=Paid&&Idle==Clear;
    }
    // A ray between shelves reaches the backing. Check both a pad
    // that fits and one which will catch the near edge on its way in.
    for(double Side:{-1.,1.}) {
        const FQuat Tilt=Rot(13.,31.*Side,7.*Side).Quaternion();
        Case->SetWorldLocationAndRotation(Root+V(265.,0.,0.),Tilt,false,nullptr,ETeleportType::TeleportPhysics);
        const auto& Rack=Case->GetComponentTransform();
        const double ShelfZ=Layout.Tray(2).Z;
        const double Back=Layout.S.X*.5;
        auto Land=[&](double Gap,double Size) {
            const V Patch(Back,0.,ShelfZ+Side*Gap);
            const V Start=Rack.TransformPosition(Patch+V(158.,0.,0.));
            FHitResult Contact;
            if(!PalmContact(*Case,Start,Rack.TransformPosition(Patch),Size,Rig.Parts.Find(Case),Contact))
                return -1000.;
            return Rack.InverseTransformPosition(Contact.ImpactPoint).X;
        };
        const double Broad=Land(16.,20.),Small=Land(16.,9.),Open=Land(Layout.Step*.5,19.);
        UE_LOG(LogTemp,Display,TEXT("Shelf palm %.0f broad %.3f of %.3f small %.3f open %.3f back %.3f"),
            Side,Broad,Edge,Small,Open,Back);
        Valid&=FMath::Abs(Broad-Edge)<.1&&FMath::Abs(Small-Back)<.1&&FMath::Abs(Open-Back)<.1;
        // A stored grip within the pad contact tolerance can graze a
        // real tray edge. Verify the cooked distance independently of
        // the oblique forearm line, then test the adjacent open slot.
        const V Forward=Rack.GetUnitAxis(EAxis::X);
        const V RimAt=Rack.TransformPosition(V(Edge,-37.61,ShelfZ+Side*(Layout.TraySize().Z*.5-.01)));
        const V Retained=RimAt+Forward*.02;
        const V Across=Rack.TransformVectorNoScale(V(55.,28.,-95.*Side));
        const V FromRim=Retained+Across;
        double RimGap=DBL_MAX;
        VisitContactHulls(Case->BodyInstance,[&](const auto& Hull,const FTransform& Pose,const FBox&) {
            Chaos::FVec3 Axis;
            RimGap=FMath::Min(RimGap,double(Hull.PhiWithNormal(Pose.InverseTransformPosition(Retained),Axis)));
        });
        FHitResult Direct,Seat,Empty;
        const bool Crossing=Case->LineTraceComponent(Direct,FromRim,Retained-Across.GetSafeNormal()*3.,FCollisionQueryParams{});
        const bool Seated=PalmContact(*Case,FromRim,Retained,20.,Rig.Parts.Find(Case),Seat);
        const V Slot=Rack.TransformPosition(V(Edge,-37.61,ShelfZ+Side*.5*Layout.Step));
        const bool Occupied=PalmContact(*Case,Slot+Across,Slot,20.,Rig.Parts.Find(Case),Empty);
        const double Drift=Seated?V::Distance(Seat.ImpactPoint,RimAt):-1.;
        UE_LOG(LogTemp,Display,TEXT("Tray rim %.0f gap %.5f ray %d seat %d drift %.5f open hit %d"),
            Side,RimGap,int(Crossing),int(Seated),Drift,int(Occupied));
        Valid&=!Crossing&&FMath::Abs(RimGap-.02)<.001&&Seated&&!Seat.bStartPenetrating&&
            Drift<.001&&(Seat.ImpactNormal|Forward)>.999&&!Occupied;
    }
    // Opening the hand to block a blow can put the guard target
    // beyond the neighbouring case. The wrist is already loaded.
    {
        TGuardValue<UPrimitiveComponent*> Dropped(Rig.Held,nullptr);
        for(int Step=1;Step<=3;++Step) {
            auto Guard=MakeUnique<FCreature>(Rig.Player);
            for(Skin** Layer:{&Guard->Hide,&Guard->Tendon,&Guard->Legs,&Guard->Ribbons,&Guard->Fibres}) {
                auto* Surface=NewObject<Skin>(Rig.Pawn);
                Surface->SetWorldTransform((*Layer)->GetComponentTransform());
                *Layer=Surface;
            }
            const double R=Guard->Radius();
            const auto Axis=(-Guard->Facing).ToOrientationQuat();
            const V AimPoint=Root+Guard->Facing*(1.16*R);
            Case->SetWorldLocationAndRotation(AimPoint-Axis.RotateVector(V(Edge,0.,0.)),Axis,
                false,nullptr,ETeleportType::TeleportPhysics);
            Guard->Parry=Guard->ParryWindow(Rig.Tune.ParryTime)-(Step-1)/24.f;
            Rig.Animate(*Guard,1.f/24);
            const auto* Hand=Guard->Tendon->GetProcMeshSection(2);
            if(!Hand||!Hand->bSectionVisible||Hand->ProcVertexBuffer.IsEmpty()) {Valid=false;continue;}
            double Depth=0.;
            VisitContactHulls(*Case->GetBodyInstance(),[&](const auto& Hull,const FTransform& Frame,const FBox&) {
                const auto Local=Guard->Tendon->GetComponentTransform().GetRelativeTransform(Frame);
                for(const auto& Point:Hand->ProcVertexBuffer) {
                    Chaos::FVec3 Side;
                    Depth=FMath::Max(Depth,-double(Hull.PhiWithNormal(Local.TransformPosition(Point.Position),Side)));
                }
            });
            UE_LOG(LogTemp,Display,TEXT("Guard shelf %d depth %.4f"),Step,Depth);
            Valid&=Depth<.05;
        }
    }
    // A carton has rolled partly through a loaded ring. The two
    // diagonal fibres touch it, but the outermost one starts clear
    // of its far wall. Carry the entire section past the near face.
    // A widening cuff can reach the same carton from the far side
    // after only the narrower rings touched it. Keep the gripped
    // tray behind the sleeve clear on either side of the arm.
    for(int SleeveCase:{0,1,2,3}) for(double Side:{-1.,1.}) {
        const bool Flared=SleeveCase>0,Tilted=SleeveCase>=2,CartonFirst=SleeveCase==3;
        const V Origin=Root+Up*600.,Socket=V::ForwardVector*78.;
        FPart Carton;
        Carton.Kind=FPart::Loose;
        Carton.Finish=TEXT("stock0");
        Carton.UV=FLinearColor(.24f,.63f,1.f,1.f);
        Carton.Size=Flared?V(19.32,19.32,27.57):V(16.,16.,34.);
        Carton.Center=Origin+Socket+(Flared?V(79.49,Side*10.,-10.55):V(54.,Side*9.,0.));
        const auto PriorRack=Case->GetComponentTransform();
        const V Touch(Edge,0.,Layout.Tray(2).Z);
        TGuardValue<V> Grip(Rig.GripPatch,Flared?Touch:Rig.GripPatch);
        auto* Goods=CartonFirst?Rig.Add(Carton):nullptr;
        auto* Rack=Case;
        if(Tilted) {
            // Both registration orders of the same inclined tray.
            // z + 3*Side*y = 101 cuts the box enclosing the raw sleeve
            // but only the straight lift enters the actual tray.
            const FQuat Tilt=FQuat(V::ForwardVector,-Side*FMath::Atan(3.))*FQuat(V::RightVector,.5*UE_DOUBLE_PI);
            FPart Panel;
            Panel.Kind=FPart::Loose;
            Panel.Finish=TEXT("display");
            Panel.Size=Layout.S;
            Panel.Angle=Tilt.Rotator();
            Panel.Center=Origin+Socket+V(79.49,Side*30.3,10.1)-Tilt.RotateVector(Touch);
            Rack=Rig.Add(Panel);
        } else if(Flared) {
            const FQuat Tilt(Up,Side*.5*UE_DOUBLE_PI);
            Case->SetWorldLocationAndRotation(Origin+Socket+V(79.49,-Side*46.,0.)-Tilt.RotateVector(Touch),
                Tilt,false,nullptr,ETeleportType::TeleportPhysics);
        }
        if(!Goods) Goods=Rig.Add(Carton);
        TArray<V> Raw,Clear,Straight;
        for(int i=0;i<Rows;++i) for(int j=0;j<Pitch;++j) {
            const double X=(Flared?2.5:3.5)*i,Angle=2.*UE_DOUBLE_PI*j/Pitch;
            if(Flared) {
                // Row 32 starts at (.51, +/-19.90, 10.55) in the box.
                const double Width=29.90-1.7*FMath::Clamp(32-i,0,4);
                Raw.Add(Socket+V(X,Width*FMath::Cos(Angle),14.92*FMath::Sin(Angle)));
                const double Lift=FMath::Clamp(.7*(40.-FMath::Abs(X-79.49)),0.,18.5);
                if(Tilted) Straight.Add(Raw.Last()+Up*Lift);
                Clear.Add(Raw.Last()+(Tilted?V(0.,-Side*2.7,18.4)*(Lift/18.5):Up*Lift));
                continue;
            }
            const V P=Socket+V(X,22.*FMath::Cos(Angle),22.*FMath::Sin(Angle));
            Raw.Add(P);
            Clear.Add(P-V::RightVector*Side*FMath::Clamp(.7*(45.-FMath::Abs(X-54.)),0.,22.));
        }
        auto Seated=Raw,Idle=Clear;
        {
            TGuardValue<UPrimitiveComponent*> HeldRack(Rig.Held,Rack);
            SeatStroke(Rig,Rig.Player,Origin,Seated,Pitch,Socket,V::ForwardVector,Faces);
            SeatStroke(Rig,Rig.Player,Origin,Idle,Pitch,Socket,V::ForwardVector,Faces);
        }
        double Before=0.,After=0.,Witness=0.,Reentry=0.;
        VisitContactHulls(Goods->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
            for(int i=0;i<Raw.Num();++i) {
                Chaos::FVec3 N;
                if(Hull.PhiWithNormal(Frame.InverseTransformPosition(Origin+Raw[i]),N)>1.)
                    Reentry=FMath::Max(Reentry,-double(Hull.PhiWithNormal(Frame.InverseTransformPosition(Origin+Seated[i]),N)));
            }
            auto Check=[&](const TArray<V>& Strip,double& Worst) {
                for(int k=0;k<Faces.Num();k+=3) {
                    V Tri[3],Point;
                    for(int j=0;j<3;++j) Tri[j]=Frame.InverseTransformPosition(Origin+Strip[Faces[k+j]]);
                    if(Bounds.Intersect(FBox(Tri,3))) Worst=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Worst);
                }
            };
            Check(Raw,Before);
            Check(Seated,After);
            Check(Clear,Witness);
        });
        bool Anchored=true;
        for(int i=0;i<Pitch;++i) Anchored&=Seated[i]==Raw[i]&&Seated.Last(i)==Raw.Last(i);
        if(Flared) {
            double TrayCut=0.,Draw=0.,StraightCut=0.,ClearCut=0.;
            for(int i=0;i<Raw.Num();++i) Draw=FMath::Max(Draw,V::Dist(Seated[i],Raw[i]));
            VisitContactHulls(Rack->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
                for(const auto* Strip:{&Raw,&Clear,&Seated,&Straight}) for(int k=0;!Strip->IsEmpty()&&k<Faces.Num();k+=3) {
                    double& Cut=Strip==&Straight?StraightCut:Strip==&Seated?TrayCut:ClearCut;
                    V Tri[3],Point;
                    for(int j=0;j<3;++j) Tri[j]=Frame.InverseTransformPosition(Origin+(*Strip)[Faces[k+j]]);
                    if(Bounds.Intersect(FBox(Tri,3))) Cut=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Cut);
                }
            });
            if(Tilted) {
                UE_LOG(LogTemp,Display,TEXT("Tray tilt %.0f carton first %d straight %.4f clear %.4f seated %.4f draw %.4f"),
                    Side,int(CartonFirst),StraightCut,ClearCut,TrayCut,Draw);
                Valid&=StraightCut>1.&&Draw<=FMath::Sqrt(18.4*18.4+2.7*2.7);
                Rig.Remove(Rack);
            }
            UE_LOG(LogTemp,Display,TEXT("Carton flare %.0f tray %.4f draw %.4f"),Side,TrayCut,Draw);
            Valid&=ClearCut<.01&&TrayCut<.01&&Draw<=.28*Rig.Player.Radius();
            Case->SetWorldTransform(PriorRack,false,nullptr,ETeleportType::TeleportPhysics);
        }
        UE_LOG(LogTemp,Display,TEXT("Carton sleeve %.0f before %.4f after %.4f reentry %.4f witness %.4f anchored %d idle %d"),
            Side,Before,After,Reentry,Witness,int(Anchored),int(Idle==Clear));
        Valid&=Before>.5&&After<.01&&Reentry<.01&&Witness<.01&&Anchored&&Idle==Clear;
        Rig.Remove(Goods);
    }
    // Two disjoint plates reopen a paid contact. Reproduce the
    // opposing normals and both measured signed gaps. Extending the
    // lip into the open side closes the same escape around the rim.
    for(int LipCase:{0,1,2,3,4}) {
        const bool Closed=LipCase==1,Beveled=LipCase==2;
        TGuardValue<UPrimitiveComponent*> Dropped(Rig.Held,nullptr);
        TGuardValue<bool> Released(Rig.Player.Connected,false);
        const V Origin=Root+Up*600.,Base=Origin+V(13.,1.,-107.),Socket=Up*78.;
        constexpr double Depth=20.2954,Opposition=.836877406;
        const double Across=FMath::Sqrt(1.-Opposition*Opposition);
        const V Push(-Opposition,Across,0.),Rim(Across,Opposition,0.);
        const double Width=.28*Rig.Player.Radius();
        FPart Chip;
        Chip.Kind=FPart::Loose;
        Chip.Finish=TEXT("repair_closed");
        Chip.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
        Chip.Size=V(24.,Closed?60.:Beveled?29.:26.,24.);
        Chip.Center=Origin+V(-12.,Closed?4.:Beveled?-11.5:-13.,0.);
        Chip.Angle=Rot::ZeroRotator;
        auto* Old=Rig.Add(Chip);
        // The extra 3 cm of rim catches the turn on the enclosing box.
        // Take the independent diagonal separation from the cooked cut.
        double RimLimit=Closed?34.:0.;
        if(Beveled) {
            RimLimit=-DBL_MAX;
            VisitContactHulls(Old->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
                Chaos::FVec3 Scale;
                Chaos::FReal Margin;
                if(const auto* LipHull=Chaos::UnwrapImplicit<Chaos::FConvex>(Hull,Scale,Margin))
                    for(int i=0;i<LipHull->NumVertices();++i) {
                        const V Corner=Frame.TransformPositionNoScale(V(LipHull->GetVertex(i))*V(Scale))-Origin;
                        RimLimit=FMath::Max(RimLimit,Corner.X+Corner.Y);
                    }
            });
            Valid&=RimLimit>0.&&RimLimit<=.251;
        }
        TArray<V> Raw;
        auto Ring=[&](V Centre,double Wide,double Tall) {
            for(int j=0;j<Pitch;++j) {
                const double Angle=2.*UE_DOUBLE_PI*j/Pitch;
                Raw.Add(Origin-Base+Centre+Push*(Wide*FMath::Cos(Angle))-Rim*(Tall*FMath::Sin(Angle)));
            }
        };
        Ring(V(13.,1.,-29.),6.,6.);
        for(V P:{V(-1.5139,-4.3,.7),V(-1.1496,-5.8177,0.),V(4.25978,-11.2,-2.),
             V(9.70721,-16.57285,-4.60989),V(14.73977,-14.,-3.),V(15.87832,-7.,0.),
             V(10.3902,-2.,2.),V(3.25728,-1.,2.)}) Raw.Add(Origin-Base+P);
        Ring(V(13.,1.,25.),6.,6.);
        Ring(Push*(-18.7654)+Rim*7.+Up*55.,21.3,5.);
        // Tilt the last ring across the bevel. The same fibre still
        // takes the full normal load but ends above the flat face.
        // Move the hub 5 or 15 cm below it without changing its depth.
        const bool Tilted=LipCase>=3;
        const double Drop=LipCase==3?5.:15.;
        if(Tilted) for(int j=0;j<Pitch;++j)
            Raw[3*Pitch+j].Z=Origin.Z-Base.Z+54.522445+13.79-Drop*(1.+FMath::Cos(2.*UE_DOUBLE_PI*j/Pitch));
        const auto Strip=MakeConstArrayView(Faces.GetData(),18*Pitch);
        auto Paid=Raw;
        SeatStroke(Rig,Rig.Player,Base,Paid,Pitch,Socket,Up,Strip);
        Chip.Size=V(24.,60.,32.);
        Chip.Center=Origin-32.*Push-8.*Rim+Up*54.522445;
        Chip.Angle=Push.Rotation();
        auto* Late=Rig.Add(Chip);
        auto Seated=Raw;
        SeatStroke(Rig,Rig.Player,Base,Seated,Pitch,Socket,Up,Strip);
        // A constructive witness uses one smooth falloff. The first
        // leg stays on the old face. The second clears its 45 degree
        // rim. The new plate follows the normal component of each leg.
        // All three separations are linear on each triangle and leg.
        const V Turn=V::RightVector*7.,End=Push*Depth+Rim*10.;
        const double Path=Turn.Size()+(End-Turn).Size();
        double Gap=DBL_MAX,Cut=0.,Error=0.,Travelled=0.,LateCut=0.,SeatGap=DBL_MAX;
        auto Direct=Paid;
        VisitContactHulls(Late->BodyInstance,[&](const auto&,const FTransform& Frame,const FBox& Bounds) {
            const FBox Box=Bounds.ExpandBy(.23);
            for(int i=0;i<Paid.Num();++i) {
                const V P=Base+Paid[i]-Origin;
                const V Local=Frame.InverseTransformPosition(Base+Paid[i]);
                const double Blend=i<Pitch?0.:FBearingPatch::LocalBend(Box,Local,3.8*End.Size(),1.,0.);
                if(i>=Pitch) Direct[i]+=Push*FBearingPatch::LocalBend(Box,Local,3.8*Depth,Depth,0.);
                Gap=FMath::Min(Gap,P.X);
                for(V Travel:{V::ZeroVector,Turn,End}) {
                    const V Q=P+Travel*Blend;
                    if(!Travel.IsZero()) Gap=FMath::Min(Gap,(Q.X+Q.Y-RimLimit)/FMath::Sqrt(2.));
                    Gap=FMath::Min(Gap,(Push|(Q-Travel))+20.+Depth);
                }
                Error=FMath::Max(Error,V::Dist(Direct[i],Seated[i]));
                Travelled=FMath::Max(Travelled,V::Dist(Paid[i],Seated[i]));
                if(i<Pitch) Valid&=Seated[i]==Raw[i];
            }
        });
        for(auto* Plate:{Old,Late}) {
            VisitContactHulls(Plate->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
                double Worst=0.;
                for(int t=0;t<Strip.Num();t+=3) {
                    V Tri[3],Point;
                    for(int j=0;j<3;++j) Tri[j]=Frame.InverseTransformPosition(Base+Seated[Strip[t+j]]);
                    if(Bounds.Intersect(FBox(Tri,3))) Worst=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Worst);
                }
                Cut=FMath::Max(Cut,Worst);
                if(Plate==Late) {
                    LateCut=FMath::Max(LateCut,Worst);
                    Chaos::FVec3 FaceNormal;
                    const V P=Frame.InverseTransformPosition(Base+Seated[3*Pitch+Pitch/2]);
                    SeatGap=FMath::Min(SeatGap,double(Hull.PhiWithNormal(P,FaceNormal)));
                }
            });
        }
        if(Tilted) {
            const int Tip=3*Pitch+Pitch/2;
            V Hub=V::ZeroVector;
            for(int j=3*Pitch;j<4*Pitch;++j) Hub+=Paid[j]/Pitch;
            const V Lateral=V::VectorPlaneProject(Hub-Direct[Tip],Push);
            const V Motion=Seated[Tip]-Paid[Tip];
            const double Reserve=FMath::Sqrt(Width*Width-Depth*Depth);
            double EntryGap=DBL_MAX,DirectGap=DBL_MAX,HubGap=DBL_MAX;
            VisitContactHulls(Late->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
                Chaos::FVec3 FaceNormal;
                auto Room=[&](V P){return Hull.PhiWithNormal(Frame.InverseTransformPosition(Base+P),FaceNormal);};
                EntryGap=Room(Paid[Tip]);
                DirectGap=Room(Direct[Tip]);
                HubGap=Room(Direct[Tip]+Lateral);
            });
            UE_LOG(LogTemp,Display,TEXT("Plate pivot drop %.3f reserve %.3f before %.5f direct %.5f hub %.5f seat %.5f depth %.4f travel %.4f late %.4f cut %.4f"),
                Lateral.Size(),Reserve,EntryGap,DirectGap,HubGap,SeatGap,Motion|Push,Travelled,LateCut,Cut);
            Valid&=EntryGap<.23&&DirectGap>.231&&FMath::Abs(HubGap-.23)<.001&&Lateral.Equals(-Up*Drop,.001)&&
                FMath::Abs((Motion|Push)-Depth)<.001&&Travelled<=Width+.001&&LateCut<.01;
            if(LipCase==3) Valid&=Drop<Reserve&&Cut<.01&&FMath::Abs(SeatGap-.23)<.001;
            else Valid&=Drop>Reserve&&Error<.01&&FMath::Abs(SeatGap-DirectGap)<.001;
            Rig.Remove(Late);
            Rig.Remove(Old);
            continue;
        }
        auto Offset=[&](int j) {return Base+Direct[Pitch+j]-Origin;};
        if(Beveled) UE_LOG(LogTemp,Display,TEXT("Plate bevel support %.4f gap %.4f cut %.4f seat %.4f"),
            RimLimit,Gap,Cut,SeatGap);
        UE_LOG(LogTemp,Display,TEXT("Plate turn closed %d tangent %.4f width %.4f path %.4f gap %.4f key %.4f tip %.4f error %.4f travel %.4f seat %.4f late %.4f cut %.4f"),
            int(Closed),Depth/Across,Width,Path,Gap,Offset(1).Y,Offset(3).X,Error,Travelled,SeatGap,LateCut,Cut);
        Valid&=Depth/Across>Width&&Path<Width&&Travelled<=Width+.001&&LateCut<.01&&FMath::Abs(SeatGap-.23)<.01&&
            FMath::Abs(Offset(1).Y-3.0302)<.01&&FMath::Abs(Offset(3).X+1.7587)<.01;
        // A closed rim must not spend extra travel to push through a
        // different part of the same plate. A true clearance is valid.
        if(Closed) Valid&=Gap<0.&&(Error<.01||Cut<.01);
        else Valid&=Gap>.22&&Gap<.24&&Cut<.01;
        Rig.Remove(Late);
        Rig.Remove(Old);
    }
    // Two separated guard fragments bear on opposite sides of the
    // same free pad. Sliding up the open crease clears both faces.
    for(double Lead:{-1.,1.}) {
        TGuardValue<UPrimitiveComponent*> Dropped(Rig.Held,nullptr);
        TGuardValue<bool> Released(Rig.Player.Connected,false);
        const V Origin=Root+Up*600.,Socket=V::ForwardVector*78.;
        UPrimitiveComponent* Pair[2];
        for(int k=0;k<2;++k) {
            const double Side=k?-Lead:Lead;
            const V N(0.,Side*FMath::Sqrt(.75),.5),Rise(0.,-.5*Side,FMath::Sqrt(.75));
            FPart Chip;
            Chip.Kind=FPart::Loose;
            Chip.Finish=TEXT("repair_closed");
            Chip.Size=V(12.,38.,66.);
            Chip.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
            Chip.Center=Origin+Socket+V(146.,-.6*Side,-17.)-6.*N+19.*Rise;
            Chip.Angle=FRotationMatrix::MakeFromXY(N,Rise).Rotator();
            Pair[k]=Rig.Add(Chip);
        }
        TArray<V> Raw,Clear;
        for(int i=0;i<Rows;++i) for(int j=0;j<Pitch;++j) {
            const double X=3.5*i,Angle=2.*UE_DOUBLE_PI*j/Pitch;
            const V P=Socket+V(X,16.*FMath::Cos(Angle),16.*FMath::Sin(Angle));
            Raw.Add(P);
            Clear.Add(P+Up*FMath::Clamp(.5*(X-63.),0.,16.));
        }
        auto Seated=Raw,Idle=Clear;
        SeatStroke(Rig,Rig.Player,Origin,Seated,Pitch,Socket,V::ForwardVector,Faces);
        SeatStroke(Rig,Rig.Player,Origin,Idle,Pitch,Socket,V::ForwardVector,Faces);
        double Before[2]{},After[2]{},Witness=0.,Draw=0.;
        for(int k=0;k<2;++k) {
            VisitContactHulls(Pair[k]->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
                auto Check=[&](const TArray<V>& Strip,double& Worst) {
                    for(int t=0;t<Faces.Num();t+=3) {
                        V Tri[3],Point;
                        for(int j=0;j<3;++j) Tri[j]=Frame.InverseTransformPosition(Origin+Strip[Faces[t+j]]);
                        if(Bounds.Intersect(FBox(Tri,3))) Worst=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Worst);
                    }
                };
                Check(Raw,Before[k]);Check(Seated,After[k]);Check(Clear,Witness);
            });
            Rig.Remove(Pair[k]);
        }
        for(int i=0;i<Raw.Num();++i) Draw=FMath::Max(Draw,V::Dist(Seated[i],Raw[i]));
        for(int i=0;i<Pitch;++i) Valid&=Seated[i]==Raw[i];
        UE_LOG(LogTemp,Display,TEXT("Split sleeve %.0f before %.4f %.4f after %.4f %.4f witness %.4f draw %.4f idle %d"),
            Lead,Before[0],Before[1],After[0],After[1],Witness,Draw,int(Idle==Clear));
        Valid&=Before[0]>5.&&Before[1]>5.&&After[0]<.01&&After[1]<.01&&Witness<.01&&Draw<=16.&&Idle==Clear;
    }
    // Three loose faces close on one rounded pad. Each footprint
    // spans less than 80 degrees of its own 120-degree sector.
    // The common upward opening still gives the pad a clear route.
    // Also register a skew group in all six orders. The two nearer
    // normals now have a positive dot. A slide along one can still
    // cross the other. The 12 cm faces span less than 68 degrees.
    for(int Skew=0;Skew<=3;++Skew) for(int Lead:{-1,1}) {
        TGuardValue<UPrimitiveComponent*> Dropped(Rig.Held,nullptr);
        TGuardValue<bool> Released(Rig.Player.Connected,false);
        const V Origin=Root+Up*600.,Socket=V::ForwardVector*78.;
        constexpr int CrownRow=42;
        constexpr double Step=16./(Rows-1-CrownRow);
        const V PadCentre=Origin+Socket+V::ForwardVector*(Step*CrownRow);
        UPrimitiveComponent* Cheeks[3];
        for(int k=0;k<3;++k) {
            constexpr double SkewAngles[]={0.,80.,225.};
            const int Sector=Lead>0?k:2-k;
            const double Angle=Skew?FMath::DegreesToRadians(SkewAngles[(Sector+Skew-1)%3]):
                Sector*2.*UE_DOUBLE_PI/3.;
            const V N(-FMath::Sqrt(.84)*FMath::Cos(Angle),FMath::Sqrt(.84)*FMath::Sin(Angle),.4);
            FPart Chip;
            Chip.Kind=FPart::Loose;
            Chip.Finish=TEXT("repair_closed");
            Chip.Size=V(10.,15.,Skew?12.:14.);
            Chip.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
            Chip.Center=PadCentre-N*18.;
            Chip.Angle=FRotationMatrix::MakeFromXY(N,Up).Rotator();
            Cheeks[k]=Rig.Add(Chip);
        }
        TArray<V> Raw,Clear;
        for(int i=0;i<Rows;++i) for(int j=0;j<Pitch;++j) {
            const double X=Step*(i-CrownRow),Angle=2.*UE_DOUBLE_PI*j/Pitch;
            const double Ring=FMath::Max(i<CrownRow?8.:2.,FMath::Sqrt(FMath::Max(0.,256.-X*X)));
            const V P=Socket+V(Step*i,Ring*FMath::Cos(Angle),Ring*FMath::Sin(Angle));
            Raw.Add(P);
            Clear.Add(P+Up*FMath::Clamp(.5*(X+55.),0.,16.));
        }
        auto Seated=Raw,Idle=Clear;
        SeatStroke(Rig,Rig.Player,Origin,Seated,Pitch,Socket,V::ForwardVector,Faces);
        SeatStroke(Rig,Rig.Player,Origin,Idle,Pitch,Socket,V::ForwardVector,Faces);
        int Loaded=0;
        double After=0.,Witness=0.,Draw=0.;
        for(auto* Cheek:Cheeks) {
            VisitContactHulls(Cheek->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
                auto Depth=[&](const TArray<V>& Strip) {
                    double Worst=0.;
                    for(int t=0;t<Faces.Num();t+=3) {
                        V Tri[3],Point;
                        for(int j=0;j<3;++j) Tri[j]=Frame.InverseTransformPosition(Origin+Strip[Faces[t+j]]);
                        if(Bounds.Intersect(FBox(Tri,3))) Worst=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Worst);
                    }
                    return Worst;
                };
                Loaded+=Depth(Raw)>1.;
                After=FMath::Max(After,Depth(Seated));
                Witness=FMath::Max(Witness,Depth(Clear));
            });
            Rig.Remove(Cheek);
        }
        for(int i=0;i<Raw.Num();++i) Draw=FMath::Max(Draw,V::Dist(Seated[i],Raw[i]));
        for(int i=0;i<Pitch;++i) Valid&=Seated[i]==Raw[i];
        UE_LOG(LogTemp,Display,TEXT("Three faces %d loaded %d after %.4f witness %.4f draw %.4f idle %d skew %d"),
            Lead,Loaded,After,Witness,Draw,int(Idle==Clear),Skew);
        Valid&=Loaded==3&&After<.01&&Witness<.01&&Draw<=16.&&Idle==Clear;
    }
    // Two rows of a wrist cord straddle the corner of the garage
    // handle. All ten corners clear the steel. The strip between the
    // arches still cuts both faces, while the sleeve below is clear.
    for(double Side:{-1.,1.}) {
        const V Origin=Root+Up*600.,Socket=V::ForwardVector*78.;
        FPart Handle;
        Handle.Kind=FPart::Post;
        Handle.Finish=TEXT("iron");
        Handle.Center=Origin+V(178.,0.,0.);
        Handle.Size=V(18.,7.,40.);
        auto* SteelHandle=Rig.Add(Handle);
        const V Corner(169.,Side*3.5,0.),Across(1.,Side,0.),Normal(1.,-Side,0.);
        TArray<V> Raw,Clear;
        TArray<int32> CordFaces;
        for(int i=0;i<4;++i) for(int j=0;j<5;++j) {
            const double Arch=j*UE_DOUBLE_PI/4.,Width=i==1||i==2?.85:0.;
            const V Base=Corner+Across*((i-1.5)*1.92)-Normal*.1925;
            const V P=Base+Normal*(Width*(FMath::Sin(Arch)-.35))+Up*(FMath::Sqrt(2.)*Width*FMath::Cos(Arch));
            const int K=Raw.Add(P);
            Clear.Add(P-Normal*Width);
            if(i&&j) CordFaces.Append({K-6,K-5,K,K-6,K,K-1});
        }
        auto Seated=Raw,Idle=Clear;
        SeatStroke(Rig,Rig.Player,Origin,Seated,0,Socket,V::ForwardVector,CordFaces);
        SeatStroke(Rig,Rig.Player,Origin,Idle,0,Socket,V::ForwardVector,CordFaces);
        double Before=0.,After=0.,Gap=DBL_MAX,Witness=0.;
        VisitContactHulls(SteelHandle->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox&) {
            auto Check=[&](const TArray<V>& Strip,double& Worst) {
                for(int t=0;t<CordFaces.Num();t+=3) {
                    V Tri[3],Point;
                    for(int j=0;j<3;++j) Tri[j]=Frame.InverseTransformPosition(Origin+Strip[CordFaces[t+j]]);
                    Worst=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Worst);
                }
            };
            for(const V& P:Raw) {
                Chaos::FVec3 N;
                Gap=FMath::Min(Gap,double(Hull.PhiWithNormal(Frame.InverseTransformPosition(Origin+P),N)));
            }
            Check(Raw,Before);Check(Seated,After);Check(Clear,Witness);
        });
        Rig.Remove(SteelHandle);
        bool Fixed=true;
        for(int j=0;j<5;++j) Fixed&=Seated[j]==Raw[j]&&Seated[15+j]==Raw[15+j];
        UE_LOG(LogTemp,Display,TEXT("Cord corner %.0f gap %.4f cut %.4f after %.4f witness %.4f anchors %d idle %d"),
            Side,Gap,Before,After,Witness,int(Fixed),int(Idle==Clear));
        Valid&=Gap>.5&&Before>.35&&After<.01&&Witness<.01&&Fixed&&Idle==Clear;
    }
    Valid&=CheckTrayFinger(Rig);
    Case->SetWorldTransform(Saved,false,nullptr,ETeleportType::TeleportPhysics);
    return Valid;
}

// While the shoulder absorbs the impulse, material behind the
// arrested pad can still extend. The last part of the transfer
// releases it over the same .115 s as the body reaction.
static double LoadedReach(const FCreature& G,double Age)
{
    return G.FaceResistance>0.f?1.-G.BraceRelease(Age):0.;
}

// Track the shortest supported span before flexion. Feeding the
// retracted wrist back into this limit compounded the return on
// every rendered frame, especially at high refresh rates.
V FCreature::CheckedArm(V ToPad,double Free,double R,double Age,double Follow)
{
    LoadedSpan=FMath::Min3(LoadedSpan,ToPad.Size(),Free);
    const double Limit=FMath::Lerp(LoadedSpan,Free,Follow);
    // Only the stopped share of the stroke can gather into the
    // elbow. A moving receiver keeps the remaining forward energy.
    const double Arrest=1.-FMath::Square(1.-double(FaceResistance));
    const double TakeUp=.51*Arrest*FMath::SmoothStep(.99,2.38,Limit/R);
    // The energy in the stopped part of the strike drives recoil.
    // Recoil speed follows its square root. A yielding receiver leaves
    // less time to gather the elbow before the free recovery takes over.
    const double Release=ElbowRelease(Age)*TakeUp*(1.-Follow);
    return FMath::Lerp(ToPad.GetClampedToMaxSize(Limit),Strike*(R*.99),Release);
}

// The attacking tissue forms a single pressure-bearing lobe. The root
// follows the body, while the moving chain and swept tip set its length.
// Change the cross section under load and keep the nose at the contact.
// A taut line can cut a sill even when the bent arm clears it. For
// each band demand one plane outside the receiver for both edges at
// both ends of the step. That also clears every interpolated triangle.
bool FSkinStrip::SleeveAcross(const FCreature& G,V Root,const TArray<V>& SkinPoints,int Pitch,const FHitResult& Lip,V Grip)
{
    const auto* Old=G.Tendon->GetProcMeshSection(0);
    auto* Body=Lip.GetComponent()->GetBodyInstance(NAME_None,true,Lip.Item);
    if(!Body||!Old||Old->ProcVertexBuffer.Num()<SkinPoints.Num()) return false;
    const auto Previous=G.Tendon->GetComponentTransform();
    bool Tested=false,Clear=true;
    VisitContactHulls(*Body,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
        if(!Clear) return;
        Tested=true;
        FSkinPlane Planes[30];
        // The cooked vertices and box already enclose the outside of
        // the jamb. Chaos withdraws the support core by its margin.
        // Adding that distance again closes real gaps beside cut edges.
        int Count=FSkinPlane::Supports(Hull,MakeArrayView(Planes,24),0.);
        for(int d=0;d<3;++d) {
            V Axis=V::ZeroVector; Axis[d]=1.;
            Planes[Count++]={Axis,Bounds.Max[d]};
            Planes[Count++]={-Axis,-Bounds.Min[d]};
        }
        // A wide band can straddle two faces of a finite lip while
        // each sewn triangle travels outside it. Require a common
        // separator for all six endpoints of each such triangle.
        auto FreeBand=[&](int At,bool Palm=false) {
            if(At<Pitch) return false;
            auto FreeFace=[&](int A,int B,int C) {
                V Stroke[6];
                int n=0;
                for(int j:{A,B,C}) {
                    if(j==INDEX_NONE) {
                        Stroke[n++]=Frame.InverseTransformPosition(Grip);
                        continue;
                    }
                    Stroke[n++]=Frame.InverseTransformPosition(Previous.TransformPosition(Old->ProcVertexBuffer[j].Position));
                    Stroke[n++]=Frame.InverseTransformPosition(Root+SkinPoints[j]);
                }
                return ClearSleeveFace(MakeConstArrayView(Stroke,n),MakeConstArrayView(Planes,Count));
            };
            for(int j=0;j<Pitch;++j) {
                const int A=At-Pitch+j,B=At-Pitch+(j+1)%Pitch;
                if(Palm) {
                    if(!FreeFace(A+Pitch,B+Pitch,INDEX_NONE)) return false;
                } else if(!FreeFace(A,A+Pitch,B)||!FreeFace(B,A+Pitch,B+Pitch)) return false;
            }
            return true;
        };
        uint32 Last=(1u<<Count)-1;
        for(int At=0;At<SkinPoints.Num();At+=Pitch) {
            uint32 Row=(1u<<Count)-1;
            for(int j=At;j<At+Pitch&&Row;++j) {
                const V A=Frame.InverseTransformPosition(Previous.TransformPosition(Old->ProcVertexBuffer[j].Position));
                const V B=Frame.InverseTransformPosition(Root+SkinPoints[j]);
                for(int k=0;k<Count;++k) if((Row&(1u<<k))&&
                    FMath::Min(A|Planes[k].Normal,B|Planes[k].Normal)<Planes[k].Height) Row&=~(1u<<k);
            }
            if(!(Row&Last)&&!FreeBand(At)) {Clear=false;return;}
            // A wrist which collapsed against the near face cannot
            // keep holding material behind a full-height wall.
            if(At==FSkinStrip::Forearm*Pitch) {
                const V Seat=Frame.InverseTransformPosition(Grip);
                for(int k=0;k<Count;++k) if((Seat|Planes[k].Normal)<Planes[k].Height) Row&=~(1u<<k);
                // Around a corner no single wall plane may cover the
                // entire wrist. Require every swept wrist edge and
                // the held point to share an exterior half-space.
                if(!Row&&!FreeBand(At,true)) {Clear=false;return;}
            }
            Last=Row;
        }
    });
    return Tested&&Clear;
}

static V WindupOffset(const FStreet& Street,const FCreature& G,double Radius,double Gather)
{
    V Offset=G.Strike*(Radius*FCreature::WindupSpan(Gather))+Up*(Radius*.216*Gather);
    if(&G==&Street.Rival) {
        // Open the wrist beyond the collar before it can rise over the
        // loaded shoulder. The jab stays tucked, an ordinary draw half opens.
        const double Effort=G.DrivingStroke()?G.Power:Street.RivalDraw;
        const double Lift=FMath::SmoothStep(.56,1.,Effort)*FMath::SmoothStep(.0,.79,Gather)*(1.-G.Squeeze);
        Offset+=(G.Facing*.62+(Up^G.Facing)*.49+Up*.57)*(Radius*Lift);
    }
    return Offset;
}

static bool Contract(const FStreet& Street,FCreature& G,const FScan& Mantle,double RequestedVolume,V Tip,double Strain,double Crush,double Exposed,double Time,bool Gripping,float Dt,
    const FHitResult* GripLip=nullptr)
{
    const auto& Rim=Mantle.Rims[0];
    const V Root=G.Pos(),Shoulder=G.Socket(Rim);
    const auto& Frame=G.Hide->GetComponentTransform();
    const V First=Frame.TransformPosition(G.Pose[Rim[0]])-Shoulder;
    const V Forward=Frame.GetRotation().GetForwardVector();
    const double R=G.Radius();
    const double Power=G.Charge>0?FMath::Lerp(double(G.Charge),double(G.Power),G.Returning()):G.Power;
    // The distal knot forms during windup. Hold its bulk as the
    // exposed bridge unspools and wind it back in through the breast.
    const double Cocked=FMath::SmoothStep(.05,.81,double(G.Charge));
    const double Inflation=G.DrivingStroke()||Gripping?1.:
        .32+.68*FMath::Max(Cocked,FMath::SmoothStep(.05,.69,G.Returning()));
    // The unloaded hand closes into a fist only as its fingers fold.
    // The power of a previous punch has no bearing on the open palm.
    const double Palm=Gripping?1.:G.Flexor.Palm;
    V Area=V::ZeroVector;
    const V Local=Frame.InverseTransformPosition(Shoulder);
    for(int j=0;j<Rim.Num();++j)
        Area+=(G.Pose[Rim[j]]-Local)^(G.Pose[Rim[(j+1)%Rim.Num()]]-Local);
    const V Out=Frame.TransformVectorNoScale(Area).GetSafeNormal(1.e-6,Forward);
    const auto CollarRoom=[&](double Depth) {
        return FMath::Max(Cocked,FMath::SmoothStep(.16,.98,Depth/R));
    };
    V Barrier=Tip;
    const bool Reeling=!Palm&&G.Connected&&G.FaceResistance>0.f&&G.Charge<=0.f&&
        G.ElbowRelease(double(G.ContactTime-G.Swing))>0.;
    if(Reeling) {
        const V Seat=Root+(G.ContactPoint-Root).GetClampedToMaxSize(G.LoadedSpan);
        if(((Seat-Tip)|G.Strike)>0.) Barrier=Seat;
        if(!G.DrivingStroke()) {
            // Tucking the wrist under the collar shortens the flexor's
            // target. Subtracting that length from the solved wrist
            // instead instantly moves the mass and repeats next frame.
            const double Depth=FMath::Max(.081*R,(Tip-Shoulder)|Out);
            // Draw only the share already coiled into the chest. At
            // release an oblique wrist can rest on the lip far off
            // the seat axis and has no spring travel in that direction.
            Tip-=Out*((1.-CollarRoom(Depth))*Depth*.47*(1.-G.Returning()));
        }
    }
    Tip=G.Flexor.Withdraw(Tip,Barrier,G.StrokeRate(),Dt);
    double Pad=R*FMath::Lerp(G.StrikePad(Power)*Inflation,.23,Palm)*FMath::SmoothStep(0.,.71,Exposed);
    double KnuckleLift=0.;
    if(!G.StrikeSeat.Knuckle.IsZero()&&G.Connected&&G.DrivingStroke()&&!Gripping&&G.Receiver.IsValid()) {
        // The contacted material moves with the wound. In a short
        // stroke the folded pad is thinner than the sweep radius. Let
        // the wrist spend only the same forward travel as a loaded seat.
        if(const auto Face=G.StrikeSeat.Location()) {
            const V Span=*Face-Shoulder;
            const double Chord=Span.Size();
            const double Paid=G.StrikeSeat.WristSpan(Chord,Pad,R);
            // Keep the crown seated while tissue behind it rolls out.
            // A receding wound cannot keep swelling the wrist.
            KnuckleLift=G.StrikeSeat.UnrollPad(Chord,Pad*G.StrikeSeat.Bulge(Paid,R));
            Crush*=1.-KnuckleLift;
            const V Seat=Shoulder+Span.GetSafeNormal()*Paid;
            Tip+=(Seat-Tip).GetClampedToMaxSize(.82*R)*LoadedReach(G,double(G.ContactTime-G.Swing));
        }
    }
    // Material at the shoulder cannot retract through the rib cage.
    // The muscle folds at the elbow as the wrist returns to the socket.
    V Arm=Tip-Shoulder;
    const bool Missed=!G.Connected&&!G.DrivingStroke()&&G.Returning()>0.&&Palm<=0.;
    if(!Gripping) {
        // A pad can flatten against the shoulder, but its centre
        // cannot orbit behind the lip. Use the actual clearance along
        // the socket axis to limit transverse travel through a bend.
        const auto CapacityAt=[R](double Depth) {
            return FBearingPatch::WristWidth(Depth,R);
        };
        auto ClearLip=[&](V Target) {
            const double Depth=FMath::Max(R*.081,Target|Out);
            return Out*Depth+V::VectorPlaneProject(Target,Out).GetClampedToMaxSize(CapacityAt(Depth));
        };
        auto TurnWrist=[&](V Free) {
            // Turning the shoulder constrains the angle of the elbow. A
            // projection onto the aperture normal also chops off length
            // in proportion to angular speed, even at constant tension.
            // Find the limiting ray on this sphere of wrist travel.
            const double Length=FMath::Max(R*.081,Free.Size());
            double Depth=FMath::Clamp(Free|Out,R*.081,Length);
            const V Side=V::VectorPlaneProject(Free,Out);
            if(Side.SizeSquared()>FMath::Square(CapacityAt(Depth))) {
                double Hi=Length;
                for(int Step=0;Step<10;++Step) {
                    const double D=(Depth+Hi)*.5;
                    const double Width=CapacityAt(D);
                    if(D*D+Width*Width>=Length*Length) Hi=D;
                    else Depth=D;
                }
                Depth=Hi;
            }
            const double Width=FMath::Sqrt(FMath::Max(0.,Length*Length-Depth*Depth));
            return Out*Depth+Side.GetClampedToMaxSize(Width);
        };
        // A missed swing is free to turn at the shoulder. Keep its
        // paid-out length until the flexor actually draws it back.
        // On impact the contact surface still limits the stroke.
        Arm=Missed?TurnWrist(Arm):ClearLip(Arm);
        const double OpenDepth=Arm|Out;
        if(G.Connected&&G.DrivingStroke())
            Pad*=G.StrikeSeat.Bulge(OpenDepth,R);
        if(!G.DrivingStroke()) {
            // The striking mass travels back under the collar as the
            // wrist folds. Leave the knuckles defined while they still
            // have room beyond the pectoral fan.
            const double Unroll=CollarRoom(OpenDepth);
            const double Tucked=.23+.77*Unroll;
            Pad*=Reeling?FMath::Lerp(Tucked,G.StrikeSeat.Bulge(OpenDepth,R),G.Returning()):Tucked;
            if(!Reeling) {
                // A free stroke already draws the extended links back to the
                // windup. Only that short wrist can tuck under the collar.
                const double Pocket=Missed?FMath::Min(OpenDepth,
                    WindupOffset(Street,G,R,FCreature::GatherFor(G.Charge)).Size()):OpenDepth;
                Arm-=Out*((1.-Unroll)*Pocket*.47);
            }
        }
        if(Palm>0.&&G.Flexor.Active&&!G.DrivingStroke()) {
            // The hand is no longer constrained by the receiver. Carry
            // its velocity relative to the moving socket through release.
            // A critically damped return lets the elbow take the load as
            // the wrist changes direction, even on a short contact frame.
            constexpr int End=FTendon::Segments;
            const V Old=G.Flexor.P[End]-G.Flexor.P[0];
            // Measure motion against this step's socket. Subtracting
            // the prior root velocity also stopped the hand when
            // the chest collided with a bumper between solver steps.
            const V RootVelocity=(Shoulder-G.Flexor.P[0])/FMath::Max(.0001,double(Dt));
            const V Rate=(G.Flexor.Speed[End]-RootVelocity).GetClampedToMaxSize(R*12.);
            // An unpowered limb has no active lift. During a hard
            // arrest the flexor gives way before the wrist can push
            // the entire extension straight through the shoulder.
            const double Shock=FMath::SmoothStep(.04,.31,double(G.Stun))*
                FMath::SmoothStep(.04,.57,double(G.Load));
            // An open grip can still carry momentum after the other
            // fighter has gone. An injured shoulder no longer holds the
            // tip at guard height. Let gravity act through the return.
            const double Omega=FMath::Lerp(13.+12.*(1.-Palm),6.4,Shock);
            const double Fall=FMath::Lerp(.25,1.,Shock)*G.Body->GetWorld()->GetGravityZ();
            const V RestArm=Arm*(1.-.68*Shock)+Up*(Fall/(Omega*Omega));
            const V Error=Old-RestArm;
            const V Free=RestArm+(Error+(Rate+Error*Omega)*double(Dt))*FMath::Exp(-Omega*Dt);
            const V Carried=TurnWrist(Free);
            const V Seated=FMath::Lerp(Carried,ClearLip(Free),Shock);
            Crush=FMath::Max(Crush,Shock*FMath::Clamp((Old.Size()-Seated.Size())/(R*.31),.0,.81));
            Arm=FMath::Lerp(Arm,Seated,FMath::SmoothStep(.0,.28,Palm));
        }
    }
    const V Axis=Arm.GetSafeNormal(1.e-6,Out);
    // The grip loses its load before the fingers finish opening.
    // An opening hand still carries the component of the shield blow
    // along the arm. It cannot sag freely until the shoulder takes it.
    // The fold follows the shoulder's load pulse. A step at first
    // contact would straighten the elbow before the wrist decelerates.
    const double GuardBrace=&G==&Street.Player&&!Gripping&&Palm>0.&&Street.GripRecoil>0.f?
        Palm*FBearingPatch::BraceShare(Street.GuardImpulse,Arm,FCreature::ImpactDuration*GuardYield(Street.GripRecoil),Pad):0.;
    const double ReleaseRoll=FMath::SmoothStep(.0,.097,double(FCreature::ReturnTime-G.Recovery));
    const double Unloaded=Gripping?0.:Palm*(1.-GuardBrace)*ReleaseRoll;
    const double Stop=Gripping?0.:G.FaceResistance*Crush;
    // As the wrist pulls free, the shortening forearm can buckle.
    // Release the pressure line on the same stroke that takes up slack.
    const double Brace=G.Connected&&G.DrivingStroke()?
        FMath::Clamp(Stop*(1.-Palm),.0,1.)*(1.-G.ElbowRelease(double(G.ContactTime-G.Swing))):0.;
    G.Flexor.Advance(Shoulder,Shoulder+Arm,Out,R,Strain,Crush,Street.Tune.Gravity,Unloaded,Dt,
        FMath::Max(Brace,GuardBrace),Pad,G.ShoulderCoast(Arm.Size(),R),Missed&&G.Charge<=0.f);
    const V Extensor=(G.Flexor.At(.5)-(Shoulder+Arm*.5)).GetSafeNormal(1.e-6,-Up);
    constexpr int Neck=FSkinStrip::Forearm,Rows=FSkinStrip::ArmRows;
    const int Sides=Rim.Num(),Pitch=Sides;
    FSkinStrip SkinRows;
    auto& [P,N,UV,Grain,Pattern,Index,Tangent]=SkinRows;
    const bool New=G.Tendon->GetNumSections()==0;
    const int Capacity=Rows*(Pitch+Mantle.Insertions[0].Splits.Num());
    P.Reserve(Capacity);N.Reserve(Capacity);Tangent.Reserve(Capacity);
    UV.Reserve(Capacity);Grain.Reserve(Capacity);Pattern.Reserve(Capacity);
    // Each row has an independent section of the output. Publish the
    // finished buffers only after all neighbours have supplied positions.
    const int Vertices=Rows*Pitch;
    P.SetNumUninitialized(Vertices);N.SetNumUninitialized(Vertices);
    UV.SetNumUninitialized(Vertices);Grain.SetNumUninitialized(Vertices);
    Pattern.SetNumUninitialized(Vertices);Tangent.SetNum(Vertices);
    // Rotating a section through every change in link direction folds
    // the inside of a thick elbow back over itself. The tendon carries
    // a shearing stack of muscle sections between the two anchored ends.
    const V RootT=V::VectorPlaneProject(First,Out).GetSafeNormal(1.e-6,Up);
    const V RootB=Out^RootT;
    const FQuat Tilt=FQuat::FindBetweenNormals(Out,Axis);
    const double Distance=Arm.Size();
    const double HeldOpen=FMath::SmoothStep(.08,.52,Crush)*(Palm-Unloaded);
    constexpr double InsertionDepth=.17;
    const double Room=FMath::SmoothStep(InsertionDepth,1.33-.56*HeldOpen,Distance/R);
    // Tissue buried behind the socket has no free length to shorten.
    const double HeelTravel=Pad>0.?FMath::Min(Crush*FCreature::FFleshSeat::PadTravel,
        FMath::Max(.0,Distance-InsertionDepth*R)/Pad):0.;
    const V Elbow=V::VectorPlaneProject(G.Flexor.At(.5)-Shoulder,Axis).GetClampedToMaxSize(FMath::Min(.88*R,.49*Distance));
    const V Upper=V::VectorPlaneProject(G.Flexor.At(.25)-Shoulder,Axis);
    const V Lower=V::VectorPlaneProject(G.Flexor.At(.75)-Shoulder,Axis);
    const V Lead=(Upper*.71+Elbow*.16).GetClampedToMaxSize(.5*R);
    const V Follow=(Lower*.71+Elbow*.16).GetClampedToMaxSize(.5*R);
    const double Unfold=FMath::SmoothStep(.31-.13*HeldOpen,1.21-.48*HeldOpen,Distance/R);
    // Once pressure has left the checked hand its pad is carried by
    // the last exposed quarter of tendon. The wrist stays on the solved
    // point and the crown stays one pad radius from that pivot.
    const bool FreeCap=Reeling&&!G.DrivingStroke()&&ReleaseRoll>0.&&Unfold>0.&&Pad>0.;
    FQuat CapArc=FQuat::Identity;
    if(FreeCap) {
        const V TangentAtCuff=(Arm*.25-Lower).GetSafeNormal(1.e-6,Axis);
        const FQuat RollToLink=FQuat::FindBetweenNormals(Axis,TangentAtCuff);
        // Share the turn across the distal half. SmoothStep peaks at
        // 1.5 times the mean slope. Keep the inside arc within the
        // available length even when the wrist comes close to the elbow.
        const double CuffArc=RollToLink.GetAngle();
        if(CuffArc>1.e-6) {
            // Release starts only after the paid contact. One radius of
            // link spring travel gives a tip speed of Pad * sqrt(k).
            // Allow for the peak slope of the time ramp as well.
            const double CuffRoll=FMath::Min(CuffArc,Distance/(3.*Pad));
            const double CuffFreeAge=FMath::Max(.0,double(G.ContactTime-G.Swing-FCreature::ImpactDuration));
            const double CuffPaid=FMath::SmoothStep(.0,1.5*CuffRoll/FMath::Sqrt(FTendon::LinkSpring),CuffFreeAge);
            CapArc=FQuat::Slerp(FQuat::Identity,RollToLink,(CuffRoll/CuffArc)*CuffPaid*Unfold*Room);
        }
    }
    const V CapAxis=FreeCap?CapArc.RotateVector(Axis):Axis;
    const V ReachTip=Arm+CapAxis*Pad;
    const double FoldLoad=FMath::Clamp(Elbow.Size()/FMath::Max(.01,Distance)*2.,.0,1.);
    const V Hinge=Elbow.GetSafeNormal(1.e-6,Extensor);
    // Outer fibres wrap a larger radius and draw taut. Inner fibres
    // shorten and carry more section. Limit the strain as the wrist
    // disappears through the socket and the forearm becomes a dome.
    const double Curved=FoldLoad*Unfold;
    double RidgeHeight=0.;
    for(int Id:Rim) RidgeHeight=FMath::Max(RidgeHeight,(Frame.TransformPosition(G.Pose[Id])-Shoulder)|Out);
    const double CapHeight=RidgeHeight+R*.069;
    // On a compressed strike the last pad rows still have to span
    // the knuckles. Equal polar angles otherwise put the visible
    // wrist near the crown even when the tendon stops at the lip.
    const double SeatFraction=FCreature::FFleshSeat::PadTravel+.159*Stop;
    double FoldBias=0.;
    if(G.Connected&&!Gripping&&Distance>0.&&Pad>0.&&Unfold<1.) {
        const double WristDepth=Distance+Pad*Crush*SeatFraction;
        const double U0=(2./PI)*FMath::Asin(FMath::Min(1.,WristDepth/(Distance+Pad)));
        const double Hold=(G.DrivingStroke()?1.:G.Returning())*(1.-Palm);
        const double Clear=FMath::SmoothStep(.0,CapHeight,Arm|Out);
        FoldBias=FMath::Max(0.,Neck*(1.-U0)/((Rows-1-Neck)*U0)-1.)*Hold*Clear*(1.-Unfold);
    }
    const double Compression=(1.-Palm)*Crush*Room;
    const double ContactAge=FMath::Max(.0,double(G.ContactTime-G.Swing));
    // Once the load leaves the fist, keep the same deflected tendon
    // under both the extended skin and the short fold over the breast.
    // Fading it with pad pressure straightens a still contracting arm.
    // A miss still shortens the tendon. Draw the exposed sleeve onto
    // those links as the wrist turns back. The sleeve already blends
    // into the dome by reach. Keep the elbow in both shapes until
    // the next windup or the closing shoulder takes up the bend.
    const double Gather=(G.Connected&&!Gripping)?
        (1.-Palm)*FMath::Max(KnuckleLift,G.ElbowRelease(ContactAge)):
        Missed?ReleaseRoll*(1.-Cocked):0.;
    // A shortening flexor still pulls across the turning joint. As
    // the wrist comes in, let the bend carry the load released by
    // straight reach. Both decay as the arm closes into the socket.
    const double LongReach=FMath::SmoothStep(.92,2.64,Distance/R);
    // At full extension the free arm already turns through the
    // insertion in the link solve. Keep the sleeve over that bend
    // through the change of direction, before the wrist reels in.
    const double LinkDraw=!G.Connected&&Palm<=0.?
        FMath::Max(Gather,LongReach*(1.-Cocked)):Gather;
    // Both profiles pin the two ends and meet with zero slope at the
    // elbow. Each solved link can draw the exposed muscle inward from
    // the broad arch, at most to the same rounded hinge as a loaded grip.
    constexpr double JointRadius=.239;
    const double HingeSpan=FMath::Sqrt(1.+JointRadius*JointRadius);
    auto FlexAt=[&](double Fraction) {
        return (HingeSpan-FMath::Sqrt(FMath::Square(2.*Fraction-1.)+
            JointRadius*JointRadius))/(HingeSpan-JointRadius);
    };
    const double BendDepth=Elbow|Hinge;
    const double LinkRoom=FMath::Max(.001,(.75-FlexAt(.25))*BendDepth);
    // A bent arm can have plenty of muscle outside the shoulder even
    // as the wrist approaches it. Carry the solved link over that
    // same exposed length until the joint folds into the shoulder.
    const double Draw=FMath::Lerp(LongReach,1.,Curved*Gather);
    const double FreeMuscle=G.Connected&&!Gripping?Draw*FMath::Lerp(Compression,1.,Gather):0.;
    auto LinkShare=[&](V Link) {
        return FreeMuscle*FMath::Clamp((.75*BendDepth-(Link|Hinge))/LinkRoom,0.,1.);
    };
    const double UpperShare=LinkShare(Upper),LowerShare=LinkShare(Lower);
    const double TendonLoad=FMath::Lerp(Draw,.47+.26*Crush,Palm);
    // At long reach both muscle bellies act across the hinge. Let
    // a straight link lose its preferred plane before it can flip.
    const double TendonDraw=LongReach*(1.-Palm)*FMath::Max(.0,1.-Crush);
    const double Recruitment=TendonDraw*FMath::SmoothStep(.0,InsertionDepth*R,BendDepth);
    const double Exponent=FMath::Lerp(6.,1.61,FMath::SmoothStep(.0,.081,ContactAge));
    const double MantleLength=FMath::Min(1.,1.68*R/FMath::Max(1.,Distance));
    TArray<V> Flow;
    Flow.SetNumUninitialized(Vertices);
    ParallelFor(TEXT("StrikingMuscle"),Rows,5,[&](int i) {
        const double U=double(i)/(Rows-1),S=FMath::Min(1.,double(i)/Neck);
        const double Angle=.5*PI*FMath::Max(0.,double(i-Neck)/(Rows-1-Neck));
        const double Crown=FMath::Sin(Angle);
        // A monotone change of polar coordinate preserves the socket,
        // swept crown and dome profile as the wrist rolls back.
        const double Polar=PI*.5*U/(1.+FoldBias*(1.-U));
        const double Roll=FMath::Sin(Polar),Curve=FMath::Cos(Polar);
        // The knot has a material length in centimetres. Stretching
        // the connection must not stretch the knot into a long tube.
        const double Behind=Distance*(1.-S);
        const double Flare=FMath::Lerp(1.-FMath::SmoothStep(.012*R,.98*Pad+.131*R,Behind),
            FMath::SmoothStep(.804,.998,S),Palm);
        const double Load=Crush*Flare;
        // The entire cap can enter the wound. Carry its taut sheath
        // back along the closing wrist so the point stays legible.
        const double Sheath=G.Pierce?(1.-Palm)*FMath::SmoothStep(.61,.91,S):0.;
        // Transport the perimeter once from socket to pad. Use the
        // width of the limb to limit the rate of turn under compression.
        const double TurnIn=S*(2.-S);
        FQuat Course=FQuat::Slerp(FQuat::Identity,Tilt,S*TurnIn*Room);
        if(FreeCap&&S>.5)
            Course=FQuat::Slerp(FQuat::Identity,CapArc,FMath::SmoothStep(.5,1.,S))*Course;
        const V T=Course.RotateVector(RootT),B=Course.RotateVector(RootB);
        const double Belly=FMath::Sin(S*PI);
        const double Slack=(1.-Strain)*Belly;
        const double Curvature=FMath::Clamp((Out|Axis)*1.17,.23,1.);
        // Carry the actual knuckle of the flexor. The two bellies
        // turn about it as the wrist relaxes. Keep a rounded hinge.
        // A thick returning arm bends over an arc. Spread the change
        // in tangent across both bellies as the joint shortens. Keep
        // a single derivative across the hinge and the two ends fixed.
        const double Arch=4.*S*(1.-S);
        // In a loaded grip the outside of the joint draws taut. The
        // inside still folds, but a taut elbow cannot carry the unloaded
        // hinge all the way up to the wrist.
        const double Taut=(Palm-Unloaded)*FMath::SmoothStep(.4,1.34,Distance/R)*(.64+.36*Crush);
        // At arrest the wrist stops first. Let the moving elbow carry
        // the fold through the arm as the hand draws back into the chest.
        const double Yield=(1.-Palm)*FMath::SmoothStep(.76,1.63,Distance/R)+Unloaded;
        // The loaded hand stays at the intercept. Preserve the elbow
        // lever between the two lengths of muscle, rounding only the
        // hinge itself. The free forearm follows the tendon on release.
        const double Flex=FlexAt(S);
        const double ContourArc=FMath::Lerp(Arch,Flex,S<.5?UpperShare:LowerShare);
        const V Loose=ContourArc*(FMath::Lerp(Lead,Follow,S)*.31+Elbow*(.38+.47*Yield));
        // A closed fist carries thrust along the arm. Spread its bend
        // across the two bellies while the open grip keeps its hinge.
        const V Bend=Curvature*FMath::Lerp(Loose,Elbow*FMath::Lerp(Flex,Arch,Brace)*.86,FMath::Max(Taut,Stop));
        // The impact point arrests the tip. The following sections
        // close the remaining distance toward it, faster at the front
        // of the pad than at the narrow web behind it. The resulting
        // contact patch spreads into the transverse muscle bundles.
        // A blunt contact arrests the leading crown first. Trailing
        // folds close the remaining gap progressively, almost tangent
        // to the contact face at the centre, without reversing a row.
        // The free knuckle gains area in proportion to Ring squared.
        // Give that belly the same share of axial travel. This keeps
        // both ends fixed and the rows ordered (minimum slope 1-PadTravel).
        // Pressurize below balances the volume on the actual mesh.
        constexpr double PadTravel=FCreature::FFleshSeat::PadTravel;
        const double Ring=Crown*Crown;
        const double Setback=TendonDraw*PadTravel*Crown*(1.-Ring*Ring);
        const double Seating=Crown-Setback+Load*(1.-Crown)*(SeatFraction+(.481-.159*Stop)*Crown);
        // Once the pad meets resistance the forearm behind it still
        // advances. Feed the displaced tissue back along the loaded
        // arm. The shoulder, wrist and contact patch all stay fixed.
        // The derivative of the displacement is the local shortening.
        const double Feed=.54*Compression*FMath::Pow(S,Exponent);
        const double Axial=1.+Feed*(Exponent*(1.-S)/FMath::Max(.001,S)-1.);
        V Center=Shoulder-Root+Arm*(S+Feed*(1.-S))+CapAxis*(Pad*Seating);
        const double Wave=FMath::Sin(18.*Time-5.8*S)*Belly;
        // The released hinge already takes up the shortening chord.
        // Retire that share of the free bow as the solved joint takes
        // over. Keep the pressure displacement and muscle pulse.
        const double FreeBow=Slack*(1.-Gather);
        const V Shift=T*(.081*Crush*Belly+.047*FreeBow+.012*Wave)
            +B*(.097*Crush*Belly-.108*FreeBow+.016*Wave);
        // Leave the sculpt along the socket normal. Pulling the first
        // live ring toward a low target folded the inside of a staggered
        // lip before it had cleared the rim. Ease onto the wrist chord
        // while preserving its exact endpoint.
        const double Free=FMath::SmoothStep(.0,.37,S);
        const V ExitTurn=(Out*Distance-Arm)*(S*FMath::Square(1.-S)*Room*(1.-.63*FMath::Max(Taut,Brace)));
        Center+=ExitTurn;
        // At release distribute flexion along the upper arm. A narrow
        // ramp into a deep fold made the fibres double back just past
        // the collar. Keep the socket tangent and both endpoints fixed.
        const double Wrapped=1.-FMath::Square(1.-FMath::Min(1.,S/.5));
        const double Round=FMath::Lerp(Free,Wrapped,Curved*(1.-Palm)*(1.-Brace));
        // The flexor already turns out of the socket. Count that turn
        // once as the sleeve draws back along its moving links. Keep the
        // axial spacing and the lip tangent while following the elbow.
        V FoldBend=Elbow*(Curvature*ContourArc);
        if(LinkDraw>0.) FoldBend=FMath::Lerp(FoldBend,G.Flexor.At(S)-Shoulder-ExitTurn,Unfold);
        const V ReturningBend=FMath::Lerp(Bend*Room,FoldBend,LinkDraw);
        Center+=V::VectorPlaneProject(ReturningBend+R*Shift*(Room*(1.-.64*Taut)),Axis)*Round;
        // A sharp turn sweeps the inside edge over a shorter arc.
        // Match the narrow bundle sooner so the broadest fold cannot
        // overrun the next cross section inside that turn.
        const double Turn=1.-FMath::SmoothStep(.54,.96,Out|Axis);
        // The insertion occupies a fixed length of muscle. Stretching
        // the taper all the way along a long punch starves the elbow.
        const double Collar=FMath::SmoothStep(.0,(.353-.073*Turn+.082*Palm)*MantleLength,S);
        // Radial expansion compensates for shortening. Spiral seams divide
        // the fascicles without leaving gaps between independent cylinders.
        // The elbow carries a hard point on its outside. Two muscle
        // bellies on the inside narrow into cords before the striking
        // pad. Keep these landmarks as the outstretched arm straightens.
        constexpr double UpperRun=.356,LowerRun=.297,WristAt=.812;
        const double Biceps=FMath::Square(FMath::Max(0.,1.-FMath::Square((S-.248)/UpperRun)));
        const double Flexors=FMath::Square(FMath::Max(0.,1.-FMath::Square((S-.613)/LowerRun)));
        const double Joint=FMath::Square(FMath::Max(0.,1.-FMath::Square((S-.482)/.169)));
        const double Wrist=FMath::Square(FMath::Max(0.,1.-FMath::Square((S-WristAt)/.217)));
        // A signed bulge alone moves one side out and the other in.
        // Transfer that load to the two opposing bundles. Stretch in
        // the bending plane and narrow across it by the reciprocal.
        // Use the actual section normal so the area stays constant.
        const double Recruit=Recruitment*(1.-Joint)*(1.-Flare);
        const V MusclePlane=V::VectorPlaneProject(Hinge,Course.RotateVector(Out));
        const double MuscleGain=Recruit*(.146*Biceps+.161*Flexors);
        const double MuscleSpan=1.+MuscleGain*MusclePlane.SizeSquared();
        // A broad extensor crosses the elbow. Both forearm compartments
        // continue into the loaded pad instead of pinching off at it.
        // Carry the bridge across the elbow and into the heel of the
        // hand. The stroke still reaches the swept pad. Its width draws
        // on the same finite muscle volume as the upper arm.
        // A straightening limb puts the tendons under tension.
        // Narrow the elbow and carpus and return that muscle to the
        // upper belly and paired forearm flexors before solving volume.
        const double ElbowWidth=G.Form==2?.017:G.Form==1?.047:.033;
        // The soft sleeve crosses the joint. The recruited bellies
        // end at the elbow and wrist tendons. Shorten each profile
        // with reciprocal gain before the shared volume solve.
        const double HalfRun=S<.5?.25:(WristAt-.5)*.5;
        const double MidRun=S<.5?HalfRun:.5+HalfRun;
        // At full extension, share the same muscle profile between
        // the two taut sections. Split its integral on either side
        // of the elbow. The shorter forearm needs the higher crest.
        constexpr double BandStock=.07*UpperRun+.054*LowerRun;
        const double BandMass=.5*BandStock/HalfRun;
        const double AxialBand=BandMass*FMath::Square(FMath::Max(0.,1.-FMath::Square((S-MidRun)/HalfRun)));
        const double ThroatPull=FMath::Lerp(.07*Biceps+.054*Flexors,AxialBand,TendonDraw);
        const double Throat=R*(.183+.061*(1.-S)+Biceps*(.036+.029*Crush)+Flexors*.039
            +Joint*ElbowWidth+Wrist*(.016+.018*Crush)+.026*Slack+.008*Wave
            // The taut sleeve still crosses the two joints. As the
            // bellies draw apart, keep half the material that would
            // otherwise leave these two bands. Pressurize charges
            // the change to the same exposed volume.
            +TendonLoad*(1.-Brace)*(ThroatPull-(.084*Joint+.036*Wrist)*(1.-.5*TendonDraw)));
        // The muscle belly stops short of the loaded wrist. Leave
        // a narrowing where the cords pass between belly and palm.
        const double Heel=Throat*(1.+Palm*(.28*Flexors-.46*Wrist)+
            FoldLoad*Arch*(.122+.045*Palm));
        const double Packed=FMath::Max(Biceps,Flexors);
        const double Sleeve=Heel/FMath::Sqrt(Axial);
        // A stopped fist spreads against the contact. The tendons
        // transmitting its load stay narrow between the muscle bellies
        // and the pad. Both ends keep their seated contours. The whole
        // stroke shares the volume budget below.
        const double Bearing=Crush*(1.-Palm)*FMath::SmoothStep(.38,.93,Distance/R);
        // The narrow wrist is already in Throat. Bearing compresses
        // the arm lengthwise. Preserve the section carrying the pad.
        const double Contour=1.+Bearing*(.16*Biceps+.087*Flexors-.145*Joint);
        // Keep the wrist section as the pad gathers. Its unloaded
        // crown closes over a leading muscle belly. Under contact
        // that belly spreads back along the pad. For u = Crown^2
        // the section is weighted by 1-u. Mean u is 1/5 and mean
        // u^2 is 3/35 before axial transport.
        const double Closed=1.-PadTravel+PadTravel*Ring*(1.+28./3.*Ring);
        const double PressedArea=1.-PadTravel+5.*PadTravel*Ring;
        const double Section=FMath::Lerp(Closed,PressedArea,FMath::SmoothStep(.0,PadTravel,Crush));
        const double Taper=G.Pierce?FMath::Lerp(1.-.88*Crown,1.,Palm):1.;
        const double Fist=Taper*FMath::Sqrt(FMath::Lerp(1.,Section,TendonDraw));
        const double Girth=FMath::Lerp(Contour*Sleeve,Pad*Fist*FMath::Lerp(.672+.115*TendonLoad,1.09,Palm),Flare)*FMath::Max(.005,FMath::Cos(Angle))
            /FMath::Sqrt(1.-Load*FCreature::FFleshSeat::PadTravel);
        // The pad term above already spreads its share of a shortened
        // wrist. The rest of the same bundle can lie in the arm or in
        // the fold over the socket. Carry that shortening through both.
        const double HeelLoad=HeelTravel*(1.-Palm)*Wrist*(1.-Flare*Unfold);
        const double HeelSpread=1./FMath::Sqrt(1.-HeelLoad)-1.;
        for(int j=0;j<Sides;j++) {
            double A=2*PI*j/Sides;
            const double Phi=A+S*(.55+.28*Strain)+.154*FMath::Sin(8*S+A*3.)*Belly;
            const double Bundle=FMath::Cos(5*Phi+.92*FMath::Sin(2*A+4*U));
            // The slits between tendons close where bellies crowd
            // together. The narrowed wrist still shows separate cords.
            const double Groove=FMath::SmoothStep(.52,1.,Bundle)*(1.-Packed*(.58+.31*Compression));
            const double Band=FMath::Sin(17*U+4*A+FMath::Cos(2*A+7*U));
            const double Wrinkle=(.012+.071*Load+.019*Slack)*Band;
            const double Vein=FMath::SmoothStep(.96,1.,FMath::Cos(3*A+.66*FMath::Sin(14*U)-9*U));
            const double Spread=1+.135*FMath::Cos(3*Phi)+.099*FMath::Sin(2*A+7*S)
                +Wrinkle+.062*Vein-(.21+.11*Strain)*Groove;
            // A cleft down the distal pad splits the load into two
            // contracting lobes with a recessed line of fascia.
            double Cleft=Flare*FMath::SmoothStep(.43,.98,FMath::Abs(FMath::Sin(A+.41)));
            V Side=T*FMath::Cos(A)*(.94-.06*Load)+B*FMath::Sin(A)*(.97+.13*Load);
            const double Back=Side|Extensor;
            // Under a bend, adjacent bundles take up the load at
            // different distances from the shoulder. The inner fold
            // bunches and darkens. A broad crest stays on the outside.
            const double BandCentre=.473+.052*FMath::Sin(2.*A+.9);
            const double JointBand=Curved*FMath::Square(FMath::Max(.0,1.-FMath::Square((S-BandCentre)/.341)));
            const double Outside=Side|Hinge;
            const double FibreLength=1.+JointBand*Outside*.57;
            const double Bunch=FMath::Max(.0,1.-FibreLength);
            const double Pleats=FMath::Sin(41.*(S-BandCentre)+1.4*Bundle);
            const double Filling=(1.+Bunch*.18*Pleats)/FMath::Sqrt(FibreLength);
            const double Pull=FMath::Max(0.,-Back);
            const double Relief=Joint*((.172-.149*FoldLoad)*FMath::Max(0.,Back)-.053*Pull)
                +(.137+.146*TendonLoad)*Biceps*Pull-.035*Wrist*FMath::Abs(Back)
                +Flexors*((.136+.161*TendonLoad)*Back+.07*Bundle)
                +Recruit*(.5*.146*Biceps-.161*Flexors)*Back;
            if(MuscleSpan>1.) Side=(Side+MusclePlane*((Side|MusclePlane)*MuscleGain*(MuscleSpan+1.)))/MuscleSpan;
            V Vertex=Center+Side*Filling*(Girth*(Spread+Relief)*(1.-.212*Cleft));
            Vertex-=CapAxis*(Cleft*.17*Girth*FMath::Sin(Angle*2.)*(1.-Load*.964));
            // The first row uses the sculpt's exact perimeter, including
            // corners split by UV islands. At rest the cap folds onto it.
            const V Edge=Frame.TransformPosition(G.SocketVertex(Rim[j%Sides]))-Root;
            // A shallow convex closure recedes from the upper ridge
            // toward the lower lip. Keeping the pad in the plane of
            // the perimeter produced a circular flat face on return.
            const double RootDepth=(Edge+Root-Shoulder)|Out;
            const double RollOff=(CapHeight-RootDepth)*Roll*(1.+.14*(1.-Roll)*FMath::Cos(3.*A-.73));
            const V Rest=Edge+Out*RollOff-V::VectorPlaneProject(Edge+Root-Shoulder,Out)*(1.-Curve);
            // The stagger belongs to the insertion. Keep its exact depth
            // there, then blend it out before the elbow rotates down.
            const V Entry=Edge+Root-Shoulder;
            const double Straighten=Room*FMath::SmoothStep(.0,.29,S);
            const V Insertion=Course.RotateVector(Entry-Out*((Entry|Out)*Straighten));
            // Continue the slope of each yielding fold into the upper
            // arm. The dorsal and ventral ridges reach different parts
            // of the elbow and tighten as the extensor takes the load.
            const double ShoulderFold=FMath::Square(FMath::Sin(PI*FMath::Min(1.,S/.59)));
            const double Extent=.079+.137*FMath::Cos(A*3.-.73+S*.83)+.061*FMath::Cos(2*A+1.48-S*3.1);
            const double Slope=.08+.15*FMath::Sin(3.*A-.73);
            const V Draw=V::VectorPlaneProject(Insertion,Course.RotateVector(Out)).GetSafeNormal();
            const V Origin=Center+Insertion*(1.+Extent*ShoulderFold)
                -Draw*(Slope*Distance*S*(1.-FMath::SmoothStep(.0,.28,S)));
            // Under low reach the hand folds around the same lobes
            // as the aperture. The crest cannot disappear before the
            // wrist has enough length to straighten it.
            Vertex+=Out*((Insertion|Out)*(1.-Room)*(1.-Crown));
            // The buried rows recede through the socket in order.
            const double Visible=FMath::SmoothStep(.0,.71+.29*U,Exposed);
            // Once the forearm can no longer fit between shoulder and
            // hand, return it to a muscle dome. Keep the very same ring
            // and endpoint while the distinct elbow and wrist recede.
            const double Tuck=(1.-Unfold)*FMath::Square(Roll);
            const double Pleat=.089*FMath::Sin(3.*A+1.6*U)+.051*FMath::Sin(5.*A-1.1*U);
            const V LoadedKnot=Side*(R*(.145+.063*FMath::Cos(3.*A-U))*Tuck*Curve);
            // The fold still carries the elbow when the contact
            // leaves less room than a fully extended forearm. Keep
            // the socket and the striking crown on their supports.
            // Transfer its lateral deflection into the compressed
            // mantle as the shorter material rows roll back.
            const V Crease=Elbow*(FMath::Max(Crush,Gather)*Flex*Free*Curvature);
            const V Dome=Shoulder-Root+ReachTip*Roll+Crease+Insertion*Curve*(1.+Pleat*Tuck)
                +LoadedKnot*FMath::Max(Cocked,Room)
                +Out*((1.-Room)*((1.-Roll-Curve)*RootDepth+Roll*FMath::Max(0.,CapHeight-(ReachTip|Out))));

            const V Extended=FMath::Lerp(Origin,Vertex,Collar);
            const V Folded=FMath::Lerp(Dome,Extended,Unfold);
            const int At=i*Pitch+j;
            P[At]=FMath::Lerp(Rest,Folded,Visible);
            const V Spine=FMath::Lerp(Shoulder-Root+ReachTip*Roll,Center,Unfold);
            const V Transverse=V::VectorPlaneProject(P[At]-Spine,Course.RotateVector(Out));
            // Spend the displaced section before the volume solve. Only
            // the free radius remains available for pressure draw.
            P[At]+=Transverse*(Visible*HeelSpread);
            Flow[At]=Transverse
                // The shoulder fan has already shared its load with
                // the chest. Let pressure build only as the fibres clear
                // the insertion, instead of pinching its inner radius.
                // The dense pad takes less of the inward draw than
                // the soft forearm. Keep the impact surface loaded.
                *(Collar*(1.-(.095+.194*Stop)*Flare)*
                    (1.-.24*Compression*Flexors));
            // Join takes the transverse coordinates from the actual
            // shoulder. Only the longitudinal offset varies by row.
            UV[At]=FVector2D::ZeroVector;
            Grain[At]=FVector2D(0.,S*1.97+Crown*.39);
            const double Fascia=FMath::Max(Sheath*(1.-.35*Groove),
                FMath::Min(.88,.46*Vein+.37*Groove+.13*Flare)*(1.-.67*JointBand));
            Pattern[At]=FColor(255*(1.-.56*Crown*Load),255*(1.-Fascia),
                255*(1.-Load*.69)*(1.-Bunch*.93),255);
        }
    });
    if(G.Charge>0.f&&!Gripping&&Palm<=0.&&(&G==&Street.Player|| &G==&Street.Rival))
        G.StrikeSeat.Bear(Street,G,&G==&Street.Player?Street.Rival:Street.Player,Pitch,P,Flow);
    // Resolve the pad itself against the patch found by the sweep.
    // The outlet can turn the wrist away from a low animal. Bend the
    // free length of the arm while its root and tangent stay on the
    // shoulder. Pressure can hold the patch, never pull a departing
    // animal back onto the fist.
    const auto Patch=G.Connected&&G.DrivingStroke()&&G.Receiver.IsValid()&&!Gripping?
        G.StrikeSeat.Location():TOptional<V>();
    auto PadGap=[&](V Target) {
        V Delta=Target-P[Neck*Pitch];
        for(int i=Neck*Pitch+1;i<Rows*Pitch;++i) {
            const V Gap=Target-P[i];
            if(Gap.SizeSquared()<Delta.SizeSquared()) Delta=Gap;
        }
        return Delta;
    };
    double BeforeGap=0.;
    if(Patch) {
        const V Target=*Patch-Root;
        const V Delta=PadGap(Target);
        BeforeGap=Delta.Size();
        // The overlap test used a spherical pad on the pre-solve
        // strike. Admit residual shear as the real knuckles seat, then
        // unload them within the compressive part of the stroke.
        const double Hold=FMath::Max(LoadedReach(G,ContactAge),1.-FMath::SmoothStep(.014,.055,ContactAge));
        const double Reach=R*(G.FullReach()+G.StrikePad(Power));
        // A squeezed wrist can recover the thickness of the pad as
        // the panel recedes. Do not spend that travel on lateral slip.
        const V Demand=Target.GetClampedToMaxSize(Reach)-Target+Delta;
        const double Extra=FMath::Clamp(Demand|Axis,.0,Pad)*G.FaceResistance;
        const V Travel=Demand.GetClampedToMaxSize(FMath::Min(.68*R,.72*Distance+Extra))*Hold;
        for(int i=1;i<Rows;++i) {
            const double Blend=FMath::SmoothStep(.04,1.,double(i)/Neck);
            for(int j=0;j<Pitch;++j) {
                P[i*Pitch+j]+=Travel*Blend;
                Flow[i*Pitch+j]*=1.-Blend*Hold;
            }
        }
    }
    // A pin can hold the entire wrist under the collar. At zero
    // free travel, measure the closed section without expanding it.
    const bool Pressed=G.Trapped&&!Gripping&&Palm<=0.;
    if((Room>.01||Pressed)&&RequestedVolume>0.) {
        const double Full=G.FreeRadius();
        const double FreeRoom=Room>.01?Room:0.;
        FScan::Pressurize(P,Flow,Mantle.ArmFaces,Shoulder-Root,RequestedVolume*Full*Full*Full,
            // The slender sculpt has much less tissue per unit reach.
            // Let its free fibres draw down around the fixed insertion.
            FreeRoom*.816,FreeRoom*.31,Pressed?&G.Flexor.KnotLoss:nullptr);
    }
    if(Gripping&& &G==&Street.Rival&&Street.Counter.Turning()) {
        const FClasp Hand((Street.CounterWrist()-Street.Player.Pos()).GetSafeNormal(1.e-6,Street.Player.Facing));
        const double Depth=Hand.Squeeze(SkinRows,Pitch,Street.Counter.GripLoad);
        if(Street.CounterRun) UE_LOG(LogTemp,Display,TEXT("Wrist compression %.3f load %.3f indent %.2f cm"),
            Time,Street.Counter.GripLoad,Depth);
    }
    FSkinStrip::ClearArm(Street,Root,P,Pitch,R,Mantle.ArmFaces);
    const V GuardPress=SeatStroke(Street,G,Root,P,Pitch,Shoulder-Root,Out,Mantle.ArmFaces);
    if(!GuardPress.IsZero()) {
        // Return the lost section volume across the guard. Keep the
        // welded collar and axial depth of every knuckle fixed. Limit
        // transverse stretch as for a loaded clasp.
        const V Plane=GuardPress.GetSafeNormal();
        // The pad also shortens the tendon behind it. The links act in
        // series. Feed the spring load into the material at its root,
        // before the next tissue step, without spending the attack.
        const double Blocked=GuardPress.Size()*FMath::Max(.0,Arm|Out);
        if(Blocked>0.&&Dt>0.f) {
            const double Transfer=Blocked/R*(FTendon::LinkSpring/FTendon::Segments)*Dt;
            G.Tissue.Strike(Local,Frame.InverseTransformVectorNoScale(-Plane),Transfer);
        }
        const double Widen=FMath::Sqrt(FMath::Min(1.44,1./(1.-GuardPress.Size())))-1.;
        for(int i=1;i<Rows;++i) {
            V Middle=V::ZeroVector;
            for(int j=0;j<Pitch;++j) Middle+=P[i*Pitch+j];
            Middle/=Pitch;
            const double Spread=Widen*FMath::SmoothStep(.0,6.,double(i));
            for(int j=0;j<Pitch;++j) {
                V& Point=P[i*Pitch+j];
                Point+=V::VectorPlaneProject(Point-Middle,Plane)*Spread;
            }
        }
        // The wider knuckles can now reach a rim or a different body.
        FSkinStrip::ClearArm(Street,Root,P,Pitch,R,Mantle.ArmFaces);
        SeatStroke(Street,G,Root,P,Pitch,Shoulder-Root,Out,Mantle.ArmFaces);
    }
    if(GripLip&&!FSkinStrip::SleeveAcross(G,Root,P,Pitch,*GripLip,Street.Held->GetComponentTransform().TransformPosition(Street.GripPatch)))
        return false;
    if(Patch&&Street.Review) UE_LOG(LogTemp,Display,
        TEXT("Skin contact %.3f age %.3f approach %.2f actual %.2f cm force %.3f"),
        Time,ContactAge,BeforeGap,PadGap(*Patch-Root).Size(),Crush);
    if(Street.Review&&(G.Swing>0.||Gripping||Gather>0.)) {
        auto SliceCenter=[&](int Row) {
            V Middle=V::ZeroVector;
            for(int j=0;j<Pitch;j++) Middle+=P[Row*Pitch+j];
            return Middle/Pitch;
        };
        auto Diameter=[&](int Row) {
            const V Middle=SliceCenter(Row);
            double DistanceSum=0.;
            for(int j=0;j<Pitch;j++) DistanceSum+=V::VectorPlaneProject(P[Row*Pitch+j]-Middle,Axis).Size();
            return 2.*DistanceSum/Pitch;
        };
        const V MidPoint=SliceCenter(Neck/2)+Root-Shoulder;
        const V EndPoint=SliceCenter(Neck)+Root-Shoulder;
        const double BendSize=V::VectorPlaneProject(MidPoint,EndPoint.GetSafeNormal()).Size();
        UE_LOG(LogTemp,Display,TEXT("Stroke shape %.3f %s contact %d pressure %.2f length %.1f elbow %.1f upper %.1f joint %.1f lower %.1f wrist %.1f"),
            Time,*G.Anatomy,int(G.Connected),Crush,EndPoint.Size(),BendSize,Diameter(9),Diameter(16),Diameter(21),Diameter(27));
    }
    if(Street.Review&&Street.MasonryRun&& &G==&Street.Player&&G.Swing>0.) {
        V Wrist=V::ZeroVector;
        for(int j=0;j<Pitch;j++) Wrist+=P[Neck*Pitch+j];
        Wrist/=Pitch;
        UE_LOG(LogTemp,Display,TEXT("Strike arc %.3f loaded %d shoulder %s wrist %s contact %s arm %.3f pressure %.3f"),
            Time,int(G.Connected),*(Shoulder-Root).ToCompactString(),*Wrist.ToCompactString(),
            *(Tip-Root).ToCompactString(),G.ArmVolume/Mantle.RestVolume,Crush);
    }
    for(int i=0;i<Rows;i++) for(int j=0;j<Sides;j++) {
        const V Across=P[i*Pitch+(j+1)%Sides]-P[i*Pitch+(j+Sides-1)%Sides];
        const V Length=P[FMath::Min(i+1,Rows-1)*Pitch+j]-P[FMath::Max(i-1,0)*Pitch+j];
        const V SkinNormal=Frame.TransformVectorNoScale(G.Normals[Rim[j%Sides]]);
        const V Normal=(Across^Length).GetSafeNormal(1.e-6,Axis);
        N[i*Pitch+j]=FMath::Lerp(SkinNormal,Normal,FMath::SmoothStep(0.,6.,double(i))).GetSafeNormal();
        Tangent[i*Pitch+j]=FProcMeshTangent(Across.GetSafeNormal(1.e-6,RootT),false);
    }
    SkinRows.Join(G,Mantle,0,0,Rows,Neck,New);
    G.Tendon->SetWorldLocation(Root);
    if(New) G.Tendon->CreateMeshSection(0,P,Index,N,UV,Grain,{},{},Pattern,Tangent,false);
    else G.Tendon->UpdateMeshSection(0,P,N,UV,Grain,{},{},Pattern,Tangent);
    // Short, separately lit sheaths track the live surface and narrow
    // under tension. Joined roots avoid a floating band at the shoulder.
    TArray<V> Cords,Perp;
    TArray<FVector2D> CordUV;
    TArray<int32> CordFaces;
    constexpr int Threads=11,Cross=CordPitch;
    for(int f=0;f<Threads;f++) {
        const double Phase=f*2.399963;
        // Short aponeuroses fan from each belly into the longer
        // strands. Their ends merge into the live folded surface.
        const int Start=f%3==0?Neck/3+f%6:f%5;
        const int End=f%3==1?Neck-f%8:Rows-4-f%9;
        for(int i=Start;i<=End;i++) {
            double S=double(i-Start)/(End-Start);
            const double Sweep=FMath::Sin(Phase+S*3.)*(.46+.28*Curved);
            double At=(f+.06+S*.83+Sweep+.49*FMath::Cos(Phase+S*5.)*(1.-Strain*.53))*Sides/Threads;
            At=FMath::Fmod(At+Sides,double(Sides));
            const int A=FMath::FloorToInt(At),J=i*Pitch+A,Next=i*Pitch+(A+1)%Sides;
            V Vein=FMath::Lerp(P[J],P[Next],At-A);
            V OutNormal=FMath::Lerp(N[J],N[Next],At-A).GetSafeNormal();
            V Lateral=V(Tangent[J].TangentX);
            double Width=R*Exposed*FMath::Sin(S*PI)*(.029-.008*Strain+.018*FMath::Cos(S*13.+Phase));
            // A slack sheath merges into the bunched flexor rather
            // than drawing parallel cords across the compressed fold.
            const double FacingBend=FMath::Clamp(OutNormal|Hinge,-1.,1.);
            const double Inner=FMath::SmoothStep(-.18,.88,-FacingBend);
            const double Gathering=Curved*(.37+.63*Inner)*FMath::Square(FMath::Sin(PI*S));
            Width*=(1.-.94*Gathering)*(.54+.24*FMath::Cos(Phase+S*9.));
            const int Base=Cords.Num();
            for(int j=0;j<Cross;j++) {
                double Arch=PI*j/(Cross-1);
                V Normal=OutNormal*FMath::Sin(Arch)+Lateral*FMath::Cos(Arch);
                Cords.Add(Vein+Width*(Normal-OutNormal*CordInset));
                Perp.Add(Normal);
                CordUV.Emplace(double(j)/Cross,S*2+f*.23);
                if(i>Start&&j) {
                    int K=Base+j;
                    CordFaces.Append({K-Cross-1,K-Cross,K,K-Cross-1,K,K-1});
                }
            }
        }
    }
    SeatStroke(Street,G,Root,Cords,0,Shoulder-Root,Out,CordFaces);
    if(New) G.Tendon->CreateMeshSection(1,Cords,CordFaces,Perp,CordUV,{},{},false);
    else G.Tendon->UpdateMeshSection(1,Cords,Perp,CordUV,{},{});
    return true;
}


static bool GripBarrier(const FCreature& G,UPrimitiveComponent* Held,V Start,V End,FHitResult& Lip);

// The last ring has already closed to a point. Use it as the tip of
// the volume tetrahedra and close the fixed base with a triangle fan.
static double DigitStock(TConstArrayView<V> Pad)
{
    constexpr int Pitch=FTendon::FingerSides;
    const V Tip=Pad.Last();
    double Stock=0.;
    for(int i=0;i<Pad.Num()-Pitch;++i) {
        const int j=i%Pitch==Pitch-1?i+1-Pitch:i+1;
        const V A=Pad[i]-Tip,B=Pad[j]-Tip,C=Pad[i+Pitch]-Tip,D=Pad[j+Pitch]-Tip;
        Stock+=(A|(B^C))+(D|(C^B));
        if(i<Pitch) Stock+=(Pad[0]-Tip)|(B^A);
    }
    return Stock/6.;
}

static bool SeatFinger(TArrayView<V> Pad,V WallOut,double Level,V Bearing,double Width)
{
    constexpr int Rows=FTendon::FingerRows,Pitch=FTendon::FingerSides;
    const bool Braced=!Bearing.IsZero();
    // The pad can peel away from the held object, never back
    // through its face. In that case roll along the face.
    V Nudge=WallOut;
    if(Braced&&(Nudge|Bearing)<0.)
        Nudge=V::VectorPlaneProject(Nudge,Bearing).GetSafeNormal();
    const double Gain=Nudge|WallOut;
    if(Gain<=UE_SMALL_NUMBER) return false;
    double Lift[Rows]{};
    for(int i=Pitch;i<Pad.Num();++i)
        Lift[i/Pitch]=FMath::Max(Lift[i/Pitch],(Level-(Pad[i]|WallOut))/Gain);
    if(Braced&&Lift[Rows-1]>Width) return false;
    if(BendSleeve(Pad,Pitch,Nudge,Lift,.74)) return true;
    if(!Braced||(Bearing|WallOut)>=0.||Lift[Rows-1]>0.) return false;

    // Opposed faces can run out of sliding room. Flatten only the
    // tissue above the held face. The least ramp in material rows
    // that meets each pressure sample starts at zero on the wrist.
    const V Tip=Pad.Last(),Side=(Bearing^WallOut).GetSafeNormal();
    double Rate=0.,Peak=0.;
    for(int i=Pitch;i<Pad.Num()-Pitch;++i) {
        const double Cut=Level-(Pad[i]|WallOut);
        if(Cut<=0.) continue;
        const double Gap=(Pad[i]-Tip)|Bearing;
        if(Gap<=UE_SMALL_NUMBER) return false;
        const double Share=Cut/Gap;
        Rate=FMath::Max(Rate,Share/(i/Pitch));
        Peak=FMath::Max(Peak,Share);
    }
    if(Peak<=0.||1.+Peak*(Bearing|WallOut)<.01||Side.IsZero()) return false;
    V Pressed[Rows*Pitch],Trial[Rows*Pitch];
    for(int i=0;i<Rows;++i) {
        V Centre=V::ZeroVector;
        for(int j=0;j<Pitch;++j) Centre+=Pad[i*Pitch+j];
        Centre/=Pitch;
        const double Load=FMath::Min(Peak,i*Rate);
        const double S=double(i)/(Rows-1);
        const double Bulge=FMath::Sqrt(S*(1.-S));
        for(int j=0;j<Pitch;++j) {
            const int At=i*Pitch+j;
            const V P=Pad[At];
            if(i==0||i==Rows-1) { Trial[At]=Pressed[At]=P; continue; }
            Pressed[At]=P+WallOut*(Load*((P-Tip)|Bearing));
            Trial[At]=Pressed[At]+Side*(Bulge*((P-Centre)|Side));
        }
    }
    // A spread along the intersection changes neither clearance.
    // Every offset is parallel, so signed volume is affine in spread.
    const double Rest=DigitStock(Pad),Flat=DigitStock(Pressed),Change=DigitStock(Trial)-Flat;
    if(FMath::Abs(Change)<=UE_SMALL_NUMBER) return false;
    const double Restore=(Rest-Flat)/Change;
    if(Restore<0.||!FMath::IsFinite(Restore)) return false;
    for(int i=0;i<Pad.Num();++i) {
        Trial[i]=Pressed[i]+(Trial[i]-Pressed[i])*Restore;
        if(V::DistSquared(Trial[i],Pad[i])>Width*Width||
           (Trial[i]|WallOut)<Level-UE_KINDA_SMALL_NUMBER||
           ((Trial[i]-Tip)|Bearing)<-UE_KINDA_SMALL_NUMBER) return false;
    }
    double Prior=0.,After=0.;
    auto Check=[&](int A,int B,int C) {
        const V Before=(Pad[B]-Pad[A])^(Pad[C]-Pad[A]);
        const V Now=(Trial[B]-Trial[A])^(Trial[C]-Trial[A]);
        Prior=FMath::Max3(Prior,V::DistSquared(Pad[A],Pad[B]),V::DistSquared(Pad[A],Pad[C]));
        After=FMath::Max3(After,V::DistSquared(Trial[A],Trial[B]),V::DistSquared(Trial[A],Trial[C]));
        Prior=FMath::Max(Prior,V::DistSquared(Pad[B],Pad[C]));
        After=FMath::Max(After,V::DistSquared(Trial[B],Trial[C]));
        return (Before|Now)>=.01*Before.SizeSquared();
    };
    for(int i=0;i<Pad.Num()-Pitch;++i) {
        const int j=i%Pitch==Pitch-1?i+1-Pitch:i+1;
        if(!Check(i,j,i+Pitch)||!Check(j+Pitch,i+Pitch,j)) return false;
    }
    if(After>Prior||FMath::Abs(Rest-DigitStock(Trial))>UE_KINDA_SMALL_NUMBER) return false;
    for(int i=Pitch;i<Pad.Num()-Pitch;++i) Pad[i]=Trial[i];
    return true;
}

bool CheckFingerWedge()
{
    // An angled coach side bears against the back of a finger on a
    // shield. Both ends are clear. A rigid slide would pull the wrist.
    constexpr int Rows=FTendon::FingerRows,Pitch=FTendon::FingerSides;
    constexpr double Radius=88.,Width=Radius*.23*1.72;
    bool Passed=true;
    for(double Hand:{-1.,1.}) {
        V Free[Rows*Pitch],Pad[Rows*Pitch];
        for(int i=0;i<Rows;++i) {
            const double S=double(i)/(Rows-1);
            const double Thickness=Radius*FClasp::Widths[1]*(.108-.042*S+.023*FMath::Sin(5*PI*S)+.022*FMath::Sin(PI*S))*
                FMath::Sqrt(1.-FMath::Square(FMath::SmoothStep(.85,1.,S)));
            const double Spread=1.+.67*FMath::SmoothStep(.39,.89,S);
            for(int j=0;j<Pitch;++j) {
                const double Angle=2*PI*j/Pitch;
                Free[i*Pitch+j]=V(-Hand*i*3.,Thickness*FMath::Cos(Angle)/Spread,
                    Thickness*Spread*(1.+FMath::Sin(Angle)));
            }
        }
        const V Coach=V(Hand*.348,0.,-.938).GetSafeNormal();
        constexpr double Level=-22.;
        const double Volume=FMath::Abs(DigitStock(Free));
        auto Try=[&](double Room) {
            for(int i=0;i<Rows*Pitch;++i) Pad[i]=Free[i];
            return SeatFinger(Pad,Coach,Level,Up,Room);
        };
        bool Bounded=!Try(Width*.25);
        for(int i=0;i<Rows*Pitch;++i) Bounded&=Free[i]==Pad[i];
        const bool Solved=Try(Width);
        double Before=0.,After=0.,Seat=0.,Travel=0.,Weld=0.,Area=1.;
        for(int i=0;i<Rows*Pitch;++i) {
            Before=FMath::Max(Before,Level-(Free[i]|Coach));
            After=FMath::Max(After,Level-(Pad[i]|Coach));
            Seat=FMath::Max(Seat,-Pad[i].Z);
            const double Move=V::Distance(Free[i],Pad[i]);
            Travel=FMath::Max(Travel,Move);
            if(i<Pitch||i>=(Rows-1)*Pitch) Weld=FMath::Max(Weld,Move);
            if(i>=(Rows-1)*Pitch) continue;
            const int j=i%Pitch==Pitch-1?i+1-Pitch:i+1;
            auto CheckFace=[&](int A,int B,int C) {
                const V Prior=(Free[B]-Free[A])^(Free[C]-Free[A]);
                const V Now=(Pad[B]-Pad[A])^(Pad[C]-Pad[A]);
                if(Prior.SizeSquared()>1.e-8)
                    Area=FMath::Min(Area,(Prior|Now)/Prior.SizeSquared());
            };
            CheckFace(i,j,i+Pitch);
            CheckFace(j+Pitch,i+Pitch,j);
        }
        const double Error=FMath::Abs(FMath::Abs(DigitStock(Pad))-Volume);
        UE_LOG(LogTemp,Display,TEXT("Guard pinch %.0f cut %.3f -> %.5f held %.5f shift %.3f weld %.6f stock %.6f area %.4f limit %d"),
            Hand,Before,After,Seat,Travel,Weld,Error,Area,int(Bounded));
        Passed&=Solved&&Bounded&&Before>18.&&After<.001&&Seat<.001&&Weld==0.&&
            Travel<=Width&&Area>=.01&&Volume>1000.&&Error<.0001;
    }
    return Passed;
}

// Close five independently curved pads around the actual collision surface.
// The material follows the last section of the forelimb through a block.
static void Grasp(FCreature& G,const FScan& Mantle,UPrimitiveComponent* Item,V Near,double Knuckle=0.,double Pressure=0.,const FCreature* Caught=nullptr,int CatchRim=0,
                  V PanelNormal=V::ZeroVector)
{
    auto* Strands=G.Tendon;
    const double Age=FCreature::ReturnTime-G.Recovery;
    // A close parry can begin and connect in one step. The flexor
    // owns the hand even before the first finger mesh is submitted.
    const bool Opening=!Item&&Knuckle<=0.&&G.Flexor.Palm>0.&&Age<.31;
    const bool Pressed=Opening&&!PanelNormal.IsNearlyZero()&&G.Flexor.GripEnds.IsSet();
    const V Stop=Near;
    if(!Opening||(Age<=0.&&!Pressed)) G.Flexor.GripEnds.Reset();
    if(!Item&&Knuckle<=0.&&!Opening) {
        if(Strands->GetNumSections()>2) Strands->SetMeshSectionVisible(2,false);
        return;
    }
    const double Extension=Opening?1.-FMath::SmoothStep(.092,.31,Age):1.;
    const bool Fresh=Strands->GetNumSections()<3;
    const V Root=G.Pos();
    // A raised guard and a releasing hand both follow the seated
    // forearm. The intended intercept may be beyond a solid face.
    const bool FreeHand=!Item&&!Caught;
    if(FreeHand) {
        const auto& Surface=Strands->GetProcMeshSection(0)->ProcVertexBuffer;
        Near=Root+Surface[(FSkinStrip::ArmRows-1)*Mantle.Rims[0].Num()].Position;
    }
    if(Opening) {
        Knuckle=G.Radius()*.23;
        Pressure=1.-FMath::SmoothStep(.0,.105,Age);
    }
    const V Axis=(Near-Root).GetSafeNormal(1.e-6,G.Facing);
    const FClasp Hand(Axis);
    const double R=G.Radius();
    const bool Braced=Item&&!PanelNormal.IsNearlyZero();
    if(Braced) G.Flexor.GripEnds.Emplace();
    const double Span=Item?Item->Bounds.SphereRadius*.77:R*.59;
    // The projected muscle differs from the unconstrained flexor
    // when it is loaded. Root each finger inside the living wrist.
    const auto& WristBand=Strands->GetProcMeshSection(0)->ProcVertexBuffer;
    const int Rim=Mantle.Rims[0].Num();
    V Wrist=V::ZeroVector;
    for(int j=0;j<Rim;j++) Wrist+=V(WristBand[(FSkinStrip::Forearm-6)*Rim+j].Position);
    Wrist=Root+Wrist/Rim;
    double Inset[FClasp::Count];
    for(double& Reach:Inset) Reach=R*.13;
    if(FreeHand) {
        Near=FMath::Lerp(Wrist,Near,Extension);
        // Slice the projected wrist on the five finger axes. A falling
        // fragment can narrow one side or fold it across the old hub.
        // Keep the roots in material even when the centre is outside.
        struct FFingerEdge { double At; int Turn; };
        TArray<FFingerEdge,TInlineAllocator<8>> Cuts[FClasp::Count];
        V Radial[FClasp::Count],Side[FClasp::Count];
        for(int k=0;k<FClasp::Count;++k) {
            Radial[k]=Hand.Around(k);
            Side[k]=Axis^Radial[k];
        }
        const V RootHub=Wrist-Root;
        auto Chord=[&](V A,V B,V C,double X,double Y,double Z) {
            const V U=FMath::Lerp(A,B,X/(X-Y)),W=FMath::Lerp(A,C,X/(X-Z));
            for(int k=0;k<FClasp::Count;++k) {
                const double L=U|Side[k],H=W|Side[k];
                if((L<0.)!=(H<0.)) Cuts[k].Add(FFingerEdge{FMath::Lerp(U,W,L/(L-H))|Radial[k],L<0.?1:-1});
            }
        };
        auto Slice=[&](int a,int b,int c) {
            const V A=V(WristBand[a].Position)-RootHub;
            const V B=V(WristBand[b].Position)-RootHub;
            const V C=V(WristBand[c].Position)-RootHub;
            const double X=A|Axis,Y=B|Axis,Z=C|Axis;
            if((X<0.)==(Y<0.)) {
                if((X<0.)!=(Z<0.)) Chord(C,A,B,Z,X,Y);
            } else if((Y<0.)==(Z<0.)) Chord(A,B,C,X,Y,Z);
            else Chord(B,C,A,Y,Z,X);
        };
        const auto& Faces=Mantle.ArmFaces;
        for(int i=0;i<Faces.Num();i+=3) Slice(Faces[i],Faces[i+1],Faces[i+2]);
        const int EndRow=(FSkinStrip::ArmRows-1)*Rim;
        for(int j=1;j<Rim-1;++j) {Slice(0,j,j+1);Slice(EndRow,EndRow+j+1,EndRow+j);}
        for(int k=0;k<FClasp::Count;++k) {
            auto& Hits=Cuts[k];
            Hits.Sort([](const FFingerEdge& A,const FFingerEdge& B){return A.At<B.At;});
            int Inside=0;
            double Best=-DBL_MAX;
            for(int n=0;n+1<Hits.Num();++n) {
                Inside+=Hits[n].Turn;
                const double L=Hits[n].At,H=Hits[n+1].At;
                if(!Inside||L>=H||FMath::Min(-L,H)<=Best) continue;
                Best=FMath::Min(-L,H);
                Inset[k]=FMath::Clamp(R*.13,FMath::Lerp(L,H,.3),FMath::Lerp(L,H,.7));
            }
        }
        // Open only as wide as the palm that supplies the tendons.
        const int PalmRow=FSkinStrip::Forearm*Rim;
        V Centre=V::ZeroVector;
        for(int j=0;j<Rim;++j) Centre+=V(WristBand[PalmRow+j].Position);
        Centre/=Rim;
        double Area=0.;
        for(int j=0;j<Rim;++j)
            Area+=V::VectorPlaneProject(V(WristBand[PalmRow+j].Position)-Centre,Axis).SizeSquared();
        Knuckle=FMath::Min(Knuckle,FMath::Sqrt(Area/Rim));
    }
    const double FingerR=Opening?Knuckle/.23:R;
    const double Width=FMath::Min(Span,Item&&!Braced?R*.59:Knuckle*1.72);
    FSkinStrip Digits;
    auto& [P,N,UV,Grain,Pigment,Indices,Axes]=Digits;
    // Sample the hand after the other forearm has yielded to this
    // frame's pull. At an oblique catch the fingers have to follow
    // the opponent's wrist instead of closing into the palm centre.
    const auto* Opposed=Caught?Caught->Tendon->GetProcMeshSection(0):nullptr;
    auto CentreAt=[&](int Row) {
        V Sum=V::ZeroVector;
        for(int j=0;j<CatchRim;j++)
            Sum+=Opposed->ProcVertexBuffer[Row*CatchRim+j].Position;
        return Caught->Pos()+Sum/CatchRim;
    };
    constexpr int Neck=FSkinStrip::Forearm;
    const V Under=Opposed?CentreAt(Neck):Near;
    const V DownArm=Opposed?(CentreAt(Neck-6)-Under).GetSafeNormal(1.e-6,Axis):Axis;
    const FQuat Roll=FQuat::FindBetweenNormals(Axis,DownArm);
    constexpr int Sections=FTendon::FingerRows,Edges=FTendon::FingerSides;
    V PadNormals[FClasp::Count];
    for(int k=0;k<FClasp::Count;k++) {
        const double Phase=FClasp::Angles[k];
        const V Out=Hand.Around(k);
        const V Around=Axis^Out;
        // Pads travel over the sides of the incoming hand and curl
        // under its knuckles as the pressure rises.
        const double Grip=Opposed?FClasp::Closure(k,Pressure):FMath::SmoothStep(.0,1.,Pressure);
        V Contact=Near+(Out*(1.17-.52*Grip)+Axis*(.28+.57*Grip))*Knuckle;
        V Bearing=PanelNormal;
        if(Item) {
            // A broad shield seats on the same side as the wrist. The
            // finger can reach the fractured rim, but the object centre
            // is not a contact and can be behind the opposite face.
            const V Query=Braced?Near+V::VectorPlaneProject(Out,PanelNormal)*(Width*(1.-.27*Grip))+
                PanelNormal*(Width*.42):Near+Out*Width*1.27+Axis*Width*.42;
            double Gap=Item->GetClosestPointOnCollision(Query,Contact);
            if(Braced&&Gap>0.&&V::DistSquared(Contact,Near)>Width*Width) {
                // In a rack the next tray can be closer to the outstretched
                // finger than the one the palm caught. Project onto the
                // convex under the palm, within the actual finger span.
                Contact=Near;
                Gap=V::Distance(Query,Near);
                if(auto* Rigid=Item->GetBodyInstance()) VisitContactHulls(*Rigid,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
                    const V Patch=Frame.InverseTransformPosition(Near);
                    Chaos::FVec3 Side;
                    if(!Bounds.ExpandBy(.05).IsInside(Patch)||FMath::Abs(Hull.PhiWithNormal(Patch,Side))>.05) return;
                    const V Probe=Frame.InverseTransformPosition(Query);
                    const double Depth=Hull.PhiWithNormal(Probe,Side);
                    if(Depth<=0.||Depth>=Gap) return;
                    const V Seat=Frame.TransformPosition(Probe-Side*Depth);
                    if(V::DistSquared(Seat,Near)<=Width*Width) {Contact=Seat;Gap=Depth;}
                });
            }
            if(Braced) {
                if(Gap<=0.) Contact=Near;
                else if(((Contact-Near)|PanelNormal)<-.001)
                    Bearing=(Query-Contact).GetSafeNormal(1.e-6,PanelNormal);
            } else {
                if(Gap<=0.) Contact=Gap==0.?Query:Near;
                Contact=FMath::Lerp(Contact,Item->GetComponentLocation(),.14);
            }
        }
        const V Tendon=Wrist+Out*Inset[k];
        if(Braced) {
            G.Flexor.GripEnds->Tip[k]=Contact-Wrist;
            PadNormals[k]=Bearing;
        }
        if(Opening&&Pressure>0.&&G.Flexor.GripEnds&&!G.Flexor.GripSpan.IsNearlyZero()) {
            // A fracture removes the constraint immediately. The pads
            // must still open from their loaded spread, rather than grow
            // back from the cap of the hand. Carry the original offsets
            // through the actual wrist turn until the flexor relaxes.
            const V BeforeGrip=G.Flexor.GripSpan.GetSafeNormal();
            const V AfterGrip=(G.Flexor.At(1.)-G.Flexor.At(0.)).GetSafeNormal(1.e-6,BeforeGrip);
            const V Seat=FQuat::FindBetweenNormals(BeforeGrip,AfterGrip).RotateVector(G.Flexor.GripEnds->Tip[k]);
            Contact=FMath::Lerp(Contact,Wrist+Seat,Pressure);
            if(Pressed) {
                // Release on the palm's contact tangent. The pads can
                // spread along it, but cannot follow the slab through it.
                Contact+=Bearing*FMath::Max(.0,(Stop-Contact)|Bearing);
                G.Flexor.GripEnds->Tip[k]=Contact-Wrist;
            }
        }
        V Arch=Near+Out*(Width*(1.-.27*Grip))-Axis*(FingerR*(.39-.16*Grip));
        if(Opposed) {
            // Trace a radial line to the true edge of the loaded
            // cross section. Seat the pads on that edge and curl
            // behind the thickest part of the opposing knuckle.
            const int Row=FClasp::Seat(k);
            const V Hub=CentreAt(Row);
            const V Radial=Roll.RotateVector(Out);
            const V Across=DownArm^Radial;
            double Edge=0.,Clear=0.;
            auto Offset=[&](int Ring,int J) {
                return Caught->Pos()+Opposed->ProcVertexBuffer[Ring*CatchRim+J].Position-Hub;
            };
            V Previous=Offset(Row,CatchRim-1);
            for(int j=0;j<CatchRim;j++) {
                const V Next=Offset(Row,j);
                const double A=Previous|Across,C=Next|Across;
                if((A<0.)!=(C<0.))
                    Edge=FMath::Max(Edge,FMath::Lerp(Previous,Next,A/(A-C))|Radial);
                Clear=FMath::Max(Clear,Offset(Neck,j)|Radial);
                Previous=Next;
            }
            const V Seat=Hub+Radial*(Edge+.013*R);
            Contact=FMath::Lerp(Contact,Seat,Grip);
            const V Dorsal=(Radial+Out).GetSafeNormal(1.e-6,Out);
            Arch=FMath::Lerp(Arch,Under+Dorsal*(FMath::Max(Clear,Edge)*1.58+.165*R)-Axis*(.28*R),Grip);
        }
        if(Opening) {
            const double Straight=FMath::Sin(PI*FMath::SmoothStep(.0,.25,Age));
            Contact=FMath::Lerp(Tendon,Contact+(Out*.103+Axis*.138)*FingerR*Straight,Extension);
            Arch=FMath::Lerp(Tendon,Arch,Extension);
        }
        // The wrist can clear the lip before the fingers finish opening.
        // Check the remaining reach of each pad against the current edge.
        // A passing jamb must not hold the other fingers or the next pose.
        bool AtStop=Pressed||(FreeHand&&!Opening&&!PanelNormal.IsNearlyZero());
        V FingerStop=Stop;
        // A released guard opens along the same arc as a dropped
        // load, but has no retained grip tips. Both can meet a lip.
        if(Opening&&!Pressed) {
            FHitResult Edge;
            if(GripBarrier(G,nullptr,Tendon,Contact,Edge)) {
                AtStop=true;
                FingerStop=Edge.ImpactPoint;
                Bearing=Edge.ImpactNormal;
                Contact+=Bearing*FMath::Max(.0,(FingerStop-Contact)|Bearing);
            }
        }
        for(int i=0;i<Sections;i++) {
            double S=double(i)/(Sections-1);
            const V A=FMath::Lerp(Tendon,Arch,S),C=FMath::Lerp(Arch,Contact,S);
            // Roll over the receiver and hook under the far side.
            const double RollOver=FMath::SmoothStep(.25,.79,S);
            const double ArchHeight=FMath::Sin(PI*S);
            V Central=FMath::Lerp(A,C,S)+ArchHeight*Extension*
                (Around*(FingerR*.063*FMath::Sin(PI*S*2+Phase))+
                 Grip*(Arch-FMath::Lerp(Tendon,Contact,S))*(.11+.13*RollOver));
            const V Normal=(Around^(C-A)).GetSafeNormal(1.e-6,Out);
            const double End=FMath::Sqrt(1.-FMath::Square(FMath::SmoothStep(.85,1.,S)));
            const double Thickness=FMath::Min(R,Width*2.7)*FClasp::Widths[k]*
                (.108-.042*S+.023*FMath::Sin(5*PI*S)+.022*Grip*ArchHeight)*End*Extension;
            // Flatten the inner pad against the wrist. The displaced
            // tissue broadens the pad along the contact ellipse.
            const double Seat=Grip*FMath::SmoothStep(.39,.89,S);
            const double Spread=1.+.67*Seat;
            if(Braced||AtStop) {
                // Place the complete ellipse on the support. Moving one
                // vertex at a time would flatten or invert the loaded pad.
                const double Depth=Thickness*FMath::Sqrt(FMath::Square((Normal|Bearing)/Spread)+
                                                        FMath::Square((Around|Bearing)*Spread));
                Central+=Bearing*FMath::Max(.0,Depth-((Central-(AtStop?FingerStop:Contact))|Bearing));
            }
            for(int j=0;j<Edges;j++) {
                const double Phi=2*PI*j/Edges;
                const V Surface=Normal*(FMath::Cos(Phi)/Spread)+Around*(FMath::Sin(Phi)*Spread);
                P.Add(Central-Root+Surface*Thickness);
                N.Add((Normal*(FMath::Cos(Phi)*Spread)+Around*(FMath::Sin(Phi)/Spread)).GetSafeNormal());
                UV.Emplace(double(j)/Edges,S*1.46+k*.21);
                Grain.Emplace(.52*j/Edges+.26*k,.91*S-.127*k);
                const double PadSide=FMath::Max(0.,-FMath::Cos(Phi));
                Pigment.Emplace(255,255-39*PadSide,255-158*Seat*PadSide,251-181*ArchHeight);
                if(Fresh&&i) {
                    const int A0=P.Num()-Edges-1,A1=A0+(j+1==Edges?1-Edges:1);
                    Indices.Append({A0,A0+Edges,A1,A1,A0+Edges,A1+Edges});
                }
            }
        }
    }
    if(Item||FreeHand) {
        // Check the final ellipses as well. A loose shard can reach
        // across the guard even after the wrist has cleared.
        const FBox HandBox(P.GetData(),P.Num());
        FCollisionQueryParams Touch;
        Touch.AddIgnoredComponent(G.Body);
        if(Item) Touch.AddIgnoredComponent(Item);
        TArray<FOverlapResult> Hits;
        G.Body->GetWorld()->OverlapMultiByChannel(Hits,Root+HandBox.GetCenter(),FQuat::Identity,
            ECC_Visibility,FCollisionShape::MakeBox(HandBox.GetExtent()),Touch);
        TArray<FBodyInstance*,TInlineAllocator<4>> Bodies;
        for(const auto& Hit:Hits) {
            auto* Obstacle=Hit.GetComponent();
            if(!Hit.bBlockingHit||!Obstacle||!Obstacle->IsPhysicsCollisionEnabled()) continue;
            if(auto* Body=Obstacle->GetBodyInstance(NAME_None,true,Hit.GetItemIndex())) Bodies.AddUnique(Body);
        }
        constexpr int Count=Sections*Edges;
        // Opening over a second shard can bend a finger into a face
        // it cleared on the way in. Recheck only earlier bodies for
        // that finger, sliding along the last face it actually loaded.
        int Recheck=0,Last[FClasp::Count]{};
        for(int Pass=0;Pass<2;++Pass)
        for(int b=0;b<(Pass?Recheck:Bodies.Num());++b) VisitContactHulls(*Bodies[b],[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
            const FBox Box=Bounds.TransformBy(Frame).ShiftBy(-Root);
            if(!Box.Intersect(HandBox)) return;
            for(int k=0;k<FClasp::Count;++k) {
                if(Pass&&b>=Last[k]) continue;
                auto Pad=MakeArrayView(P.GetData()+k*Count,Count);
                double Deepest=0.;
                FSkinPlane Wall{};
                V Witness=V::ZeroVector;
                for(V Site:Pad) {
                    if(!Box.IsInsideOrOn(Site)) continue;
                    Chaos::FVec3 Face;
                    const double Gap=Hull.PhiWithNormal(Frame.InverseTransformPosition(Root+Site),Face);
                    if(Gap>=Deepest) continue;
                    Deepest=Gap;
                    Witness=Site;
                    Wall.Normal=Frame.TransformVectorNoScale(Face);
                    Wall.Height=(Site|Wall.Normal)-Gap;
                }
                // While the hand opens, the last strip can straddle a
                // thin edge with both rings clear. Use the same faces
                // the pad publishes, including the closing tip edge.
                if(Opening&&Deepest==0.&&Box.Intersect(FBox(Pad.GetData(),Count))) {
                    auto CheckPad=[&](const auto& Faces) {
                        constexpr int PerDigit=6*(Sections-1)*Edges;
                        for(int i=k*PerDigit;i<(k+1)*PerDigit;i+=3) {
                            const V A=P[Faces[i]],B=P[Faces[i+1]],C=P[Faces[i+2]];
                            const FBox Triangle(A.ComponentMin(B).ComponentMin(C),A.ComponentMax(B).ComponentMax(C));
                            if(!Box.Intersect(Triangle)) continue;
                            V Point;
                            const double Cut=ProbeTriangle(Hull,Frame.InverseTransformPosition(Root+A),
                                Frame.InverseTransformPosition(Root+B),Frame.InverseTransformPosition(Root+C),Point,-Deepest);
                            if(Cut<=-Deepest) continue;
                            Deepest=-Cut;
                            Witness=Frame.TransformPosition(Point)-Root;
                        }
                    };
                    if(Fresh) CheckPad(Indices);
                    else CheckPad(Strands->GetProcMeshSection(2)->ProcIndexBuffer);
                }
                if(Deepest>=0.) continue;
                if(Braced) {
                    // Try to keep the tip seated. The body of a finger can
                    // slide on the held face without paying for a release.
                    const V Slide=V::VectorPlaneProject(Wall.Normal,PadNormals[k]).GetSafeNormal();
                    const double Gain=Wall.Normal|Slide;
                    if(Gain>UE_SMALL_NUMBER) {
                        double Lift[Sections]{},Farthest=0.;
                        for(int i=0;i<Count;++i) {
                            double& Raise=Lift[i/Edges];
                            Raise=FMath::Max(Raise,(Wall.Height-(Pad[i]|Wall.Normal))/Gain);
                            Farthest=FMath::Max(Farthest,Raise);
                        }
                        if(Farthest<=Width&&Lift[0]==0.&&Lift[Sections-1]==0.&&
                           BendSleeve(Pad,Edges,Slide,Lift,.74,0.)) continue;
                    }
                }
                // During release, or when that purchase is lost, the tip
                // can move too. Choose the side supporting the whole root.
                // The nearest exit of a thin fragment may be its back.
                V Fixed[Edges],Moving[Edges];
                const V Target=Frame.InverseTransformPosition(Root+Witness);
                for(int j=0;j<Edges;++j) {
                    Fixed[j]=Frame.InverseTransformPosition(Root+Pad[j]);
                    Moving[j]=Target;
                }
                FSkinPlane Stop;
                if(!HoldSkinPatch(Hull,Bounds,MakeArrayView(Fixed),MakeArrayView(Moving),Stop,.02)) {
                    // A shelf can split the first ring itself. Let the
                    // free digit slide against the same face as its
                    // wrist. Spend at most half the ring thickness.
                    if(!Opening||Pressed||Pass) continue;
                    const V Hub=Frame.InverseTransformPosition(Wrist);
                    if(!HoldSkinPatch(Hull,Bounds,MakeArrayView(&Hub,1),MakeArrayView(&Target,1),Stop,.02)) continue;
                    const V Face=Frame.TransformVectorNoScale(Stop.Normal);
                    double Low=DBL_MAX,Mean=0.;
                    for(const V& Corner:Fixed) {
                        const double Height=Corner|Stop.Normal;
                        Low=FMath::Min(Low,Height);
                        Mean+=Height;
                    }
                    const double Lift=Stop.Height-Low;
                    if(Lift<=0.||Mean/Edges<Stop.Height) continue;
                    for(V& Point:Pad) Point+=Face*Lift;
                }
                const V WallOut=Frame.TransformVectorNoScale(Stop.Normal);
                const double Level=Stop.Height-(Frame.InverseTransformPosition(Root)|Stop.Normal);
                if(!SeatFinger(Pad,WallOut,Level,(Braced||Pass)?PadNormals[k]:V::ZeroVector,Width)) continue;
                if(b>0&&Opening&&!Pressed&&!Pass) {
                    Last[k]=b;
                    Recheck=FMath::Max(Recheck,b);
                    PadNormals[k]=WallOut;
                }
                if(Braced) G.Flexor.GripEnds->Tip[k]=Pad.Last()+Root-Wrist;
            }
        });
    }
    Digits.PublishBundle(Strands,2,Sections,Edges,Fresh);
    if(!Fresh) Strands->SetMeshSectionVisible(2,true);
}

// Probe the published triangles in the current cooked carton frame.
// For an advancing pair the caller first removes the carton's motion.
static double CartonCut(UPrimitiveComponent* Goods,const FProcMeshSection& Pads,const TArray<V>& Points)
{
    double Peak=-DBL_MAX;
    VisitContactHulls(*Goods->GetBodyInstance(),[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
        const auto& Faces=Pads.ProcIndexBuffer;
        Peak=FMath::Max(.0,Peak);
        for(int j=0;j<Faces.Num();j+=3) {
            V Tri[3],Point;
            for(int k=0;k<3;++k) Tri[k]=Frame.InverseTransformPosition(Points[Faces[j+k]]);
            if(Bounds.Intersect(FBox(Tri,3))&&((Tri[1]-Tri[0])^(Tri[2]-Tri[0])).SizeSquared()>1.e-20)
                Peak=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Peak);
        }
    });
    return Peak;
}

// A loose carton swings past the wrist after the forearm has seated.
// Use the real tray and published sleeve without advancing either spring.
static bool CheckHoldCarton(FStreet& Rig,const TArray<V>& Published,const FPart& Carton,V End,V Witness,
                            double& Before,double& After)
{
    auto* Case=Rig.Held;
    const FTransform Rack=Case->GetComponentTransform();
    const V Near=Rack.TransformPosition(Rig.GripPatch),Front=Rack.GetUnitAxis(EAxis::X);
    auto Hand=MakeUnique<FCreature>(Rig.Player);
    const auto* Sleeve=Hand->Tendon->GetProcMeshSection(0);
    if(!Sleeve) return false;
    Hand->Tendon=NewObject<Skin>(Rig.Pawn);
    Hand->Tendon->SetWorldTransform(Rig.Player.Tendon->GetComponentTransform());
    Hand->Tendon->SetProcMeshSection(0,*Sleeve);
    const auto& Mantle=Rig.LoadScan(Hand->Anatomy)[0];
    constexpr int Pitch=FTendon::FingerSides,Count=Pitch*FTendon::FingerRows;
    auto Reach=[&]() {
        Grasp(*Hand,Mantle,Case,Near,.23*Hand->Radius(),1.,nullptr,0,Front);
        const auto* SkinPad=Hand->Tendon->GetProcMeshSection(2);
        TArray<V> Pad;
        if(SkinPad&&SkinPad->bSectionVisible&&SkinPad->ProcVertexBuffer.Num()==Count*FTendon::Fingers)
            for(const auto& P:SkinPad->ProcVertexBuffer)
                Pad.Add(Hand->Tendon->GetComponentTransform().TransformPosition(P.Position));
        return Pad;
    };
    const auto Raw=Reach();
    if(Raw.Num()!=Published.Num()||!Hand->Flexor.GripEnds) return false;
    for(int i=0;i<Raw.Num();++i) if(!Raw[i].Equals(Published[i],.001)) return false;
    const V Out=Carton.Angle.Vector();
    auto* Goods=Rig.Add(Carton,Out*125.);
    const bool Free=Reach()==Raw&&Hand->Flexor.GripEnds.IsSet();
    Goods->SetWorldLocation(End,false,nullptr,ETeleportType::TeleportPhysics);
    Goods->SetPhysicsLinearVelocity(-Out*125.);
    VisitContactHulls(*Goods->GetBodyInstance(),[&](const auto& Hull,const FTransform& Frame,const FBox&) {
        Chaos::FVec3 N;
        Before=-double(Hull.PhiWithNormal(Frame.InverseTransformPosition(Witness),N));
    });
    const double Incoming=CartonCut(Goods,*Rig.Player.Tendon->GetProcMeshSection(2),Published);
    const auto Paid=Reach();
    const bool Whole=Paid.Num()==Raw.Num()&&Hand->Flexor.GripEnds.IsSet();
    if(Whole) After=CartonCut(Goods,*Hand->Tendon->GetProcMeshSection(2),Paid);
    bool Seated=Whole&&Rig.Held==Case&&Rack.Equals(Case->GetComponentTransform(),.001);
    for(int k=0;k<FTendon::Fingers&&Whole;++k) {
        const int Tip=(k+1)*Count-1;
        Seated&=Raw[Tip].Equals(Paid[Tip],.05);
        V Shift=V::ZeroVector;
        for(int j=0;j<Pitch;++j) Shift+=(Paid[k*Count+j]-Raw[k*Count+j])/Pitch;
        Seated&=Shift.IsNearlyZero(.05);
    }
    const auto& Wrist=Hand->Tendon->GetProcMeshSection(0)->ProcVertexBuffer;
    const int Rim=Mantle.Rims[0].Num();
    for(int j=0;j<Rim;++j) {
        const int i=(FSkinStrip::Forearm-6)*Rim+j;
        Seated&=Wrist[i].Position==Sleeve->ProcVertexBuffer[i].Position;
    }
    const bool Solid=Goods->IsSimulatingPhysics()&&FMath::IsNearlyEqual(Goods->GetMass(),.64f,.001f);
    Rig.Remove(Goods);
    UE_LOG(LogTemp,Display,TEXT("Held carton witness %.4f initial %.4f cut %.4f seated %d free %d solid %d"),
        Before,Incoming,After,int(Seated),int(Free),int(Solid));
    return Solid&&Free&&Seated&&Incoming>=0.&&Incoming>=Before-.01&&After>=0.&&After<=Incoming+.05;
}

// The same wrapper now starts clear. A free 24 Hz step would spend
// its gap and enter the hand by 2.85 cm. Test the actual pending impulse
// before Chaos moves either body, independently of the embedded-pose test.
bool CheckCartonPress(FStreet& Rig)
{
    auto* Case=Rig.Held;
    const auto& G=Rig.Player;
    const auto* Pads=G.Tendon->GetProcMeshSection(2);
    if(!Pads||Pads->ProcVertexBuffer.IsEmpty()||!G.Flexor.GripEnds) return false;
    const auto& Hand=G.Tendon->GetComponentTransform();
    const FTransform Rack=Case->GetComponentTransform();
    const V Near=Rack.TransformPosition(Rig.GripPatch),Front=Rack.GetUnitAxis(EAxis::X);
    const V Out=(Front+FClasp((Near-G.Pos()).GetSafeNormal()).Around(1)).GetSafeNormal();
    V Edge=Hand.TransformPosition(Pads->ProcVertexBuffer[0].Position);
    for(const auto& P:Pads->ProcVertexBuffer) {
        const V Site=Hand.TransformPosition(P.Position);
        if(((Site-Edge)|Out)>0.) Edge=Site;
    }
    constexpr float Dt=1.f/24;
    constexpr double Speed=125.,Gap=Speed*Dt-2.85;
    const V Contact=Edge+Out*Gap;
    FPart Carton;
    Carton.Kind=FPart::Loose;Carton.Finish=TEXT("stock0");
    Carton.Size=V(19.5,19.5,31.54);Carton.UV=FLinearColor(.24f,.63f,1.f,1.f);
    Carton.Angle=FRotationMatrix::MakeFromXZ(Out,Front).Rotator();
    Carton.Center=Contact+Out*(.5*Carton.Size.X);
    const double Aisle=((Carton.Center-Near)|Front)-.5*(Carton.Angle.UnrotateVector(Front).GetAbs()|Carton.Size);
    auto* Goods=Rig.Add(Carton,Out*Speed);
    auto Pending=[](UPrimitiveComponent* Body) {
        return V(Body->BodyInstance.GetPhysicsActor()->GetGameThreadAPI().LinearImpulseVelocity())*Body->GetMass();
    };
    extern void BraceGoods(FStreet&,float);
    const V Start=Pending(Case);
    BraceGoods(Rig,Dt);
    const bool Free=Pending(Case)==Start&&Pending(Goods).IsNearlyZero(.001);
    Goods->SetPhysicsLinearVelocity(-Out*Speed);
    const double A=FStreet::PointMass(Goods->BodyInstance,Contact,Out);
    const double B=FStreet::PointMass(Case->BodyInstance,Contact,Out);
    const double Expected=(2.85/Dt)*A*B/(A+B);
    BraceGoods(Rig,Dt);
    const V Paid=Pending(Goods),Balance=Paid+Pending(Case)-Start;
    const bool Fixed=Rig.Held==Case&&G.Flexor.GripEnds.IsSet()&&Rack.Equals(Case->GetComponentTransform(),.001)
        &&Goods->GetComponentLocation().Equals(Carton.Center,.001);
    Rig.Remove(Goods);
    UE_LOG(LogTemp,Display,TEXT("Carton pressure gap %.4f aisle %.4f expected %.4f paid %.4f residual %.5f free %d fixed %d"),
        Gap,Aisle,Expected,Paid|Out,Balance.Size(),int(Free),int(Fixed));
    return Free&&Fixed&&Aisle>0.&&Expected>0.&&Paid.Equals(Out*Expected,.01)&&Balance.IsNearlyZero(.01);
}

// Sweep the finite carton along the same path as the forced overlap.
// The first feature can be an edge of the pad between two samples.
bool CheckCartonEntry(FStreet& Rig)
{
    auto* Case=Rig.Held;
    const auto& G=Rig.Player;
    const auto* Pads=G.Tendon->GetProcMeshSection(2);
    constexpr int Pitch=FTendon::FingerSides,Count=Pitch*FTendon::FingerRows;
    if(!G.Flexor.GripEnds||!Pads||!Pads->bSectionVisible||
       Pads->ProcVertexBuffer.Num()!=Count*FTendon::Fingers) return false;
    const FTransform Hand=G.Tendon->GetComponentTransform(),Rack=Case->GetComponentTransform();
    const V Near=Rack.TransformPosition(Rig.GripPatch),Front=Rack.GetUnitAxis(EAxis::X);
    const V Out=V::VectorPlaneProject(FClasp((Near-G.Pos()).GetSafeNormal()).Around(1),Front).GetSafeNormal();
    TArray<V> Raw;
    for(const auto& P:Pads->ProcVertexBuffer) Raw.Add(Hand.TransformPosition(P.Position));
    int Edge=Count;
    for(int j=Count+1;j<Count+Pitch;++j) if(((Raw[j]-Raw[Edge])|Out)>0.) Edge=j;
    FPart Carton;
    Carton.Kind=FPart::Loose;Carton.Finish=TEXT("stock0");
    Carton.Size=V(19.5,19.5,31.54);Carton.UV=FLinearColor(.24f,.63f,1.f,1.f);
    Carton.Angle=FRotationMatrix::MakeFromXZ(Out,Front).Rotator();
    const V Half=.5*Carton.Size;
    const V End=Raw[Edge]+Out*(Half.X-2.85)+Front*FMath::Max(.0,Half.Z+.5-((Raw[Edge]-Near)|Front));
    const FTransform Path(Carton.Angle,End);
    double Back=0.;
    for(V P:Raw) Back=FMath::Max(Back,((P-End)|Out)+Half.X+.5);

    // In the box frame the leading face travels along -X. The highest
    // clipped X lies at a vertex, an edge crossing the finite footprint,
    // or a footprint corner in the triangle. Retain the common normal.
    const auto& Faces=Pads->ProcIndexBuffer;
    double First=0.,Vertex=0.;
    int Finger=INDEX_NONE;
    V Site=V::ZeroVector,Normal=V::ZeroVector;
    for(int i=0;i<Faces.Num();i+=3) {
        V Tri[3];
        for(int j=0;j<3;++j) Tri[j]=Path.InverseTransformPosition(Raw[Faces[i+j]]);
        const V Triangle=(Tri[1]-Tri[0])^(Tri[2]-Tri[0]);
        if(Triangle.SizeSquared()<=1.e-20) continue;
        auto Offer=[&](V P,V N) {
            if(P.X+Half.X<=First||FMath::Abs(P.Y)>Half.Y+.00001||FMath::Abs(P.Z)>Half.Z+.00001) return;
            First=P.X+Half.X;
            Finger=Faces[i]/Count;
            Site=Path.TransformPosition(P);
            Normal=Path.TransformVectorNoScale((N.X>0.?N:-N).GetSafeNormal());
        };
        for(int j=0;j<3;++j) {
            const V P=Tri[j],D=Tri[(j+1)%3]-P;
            if(FMath::Abs(P.Y)<=Half.Y&&FMath::Abs(P.Z)<=Half.Z)
                Vertex=FMath::Max(Vertex,P.X+Half.X);
            Offer(P,V::ForwardVector);
            for(int k:{1,2}) if(FMath::Abs(D[k])>1.e-8) for(double Sign:{-1.,1.}) {
                const double T=(Sign*Half[k]-P[k])/D[k];
                if(T<=0.||T>=1.) continue;
                V N=V::ForwardVector;
                N[k]=-D.X/D[k];
                Offer(P+D*T,N);
            }
        }
        for(double Y:{-Half.Y,Half.Y}) for(double Z:{-Half.Z,Half.Z}) {
            V Point,N;
            const V Corner(-Half.X,Y,Z);
            if(FMath::SegmentTriangleIntersection(Corner+V::ForwardVector*Back,Corner,
                Tri[0],Tri[1],Tri[2],Point,N)) Offer(Point,Triangle);
        }
    }
    constexpr float Dt=1.f/24;
    constexpr double Speed=125.,Gap=Speed*Dt-2.85;
    const double Gain=Normal|Out;
    const double Aisle=((End-Near)|Front)-Half.Z;
    if(First<=Vertex||First+Gap>Back||First<2.85||Gain<=0.||Aisle<=0.) {
        UE_LOG(LogTemp,Display,TEXT("Carton path back %.4f hit %.4f vertex %.4f gap %.4f aisle %.4f"),Back,First,Vertex,Gap,Aisle);
        return false;
    }
    // Same clear start, same grip. The teleport deliberately bypasses
    // the whole swept contact. Keep reporting its failed fit separately.
    Carton.Center=End+Out*Back;
    double Root=-DBL_MAX,Warp=-DBL_MAX,Touch=-DBL_MAX,Fit=-DBL_MAX;
    const bool Anchored=CheckHoldCarton(Rig,Raw,Carton,End,Raw[Edge],Root,Warp);
    const bool Seated=CheckHoldCarton(Rig,Raw,Carton,End+Out*First,Site,Touch,Fit);
    UE_LOG(LogTemp,Display,TEXT("Carton teleport %.4f past contact %.4f root %.4f cut %.4f failed fit %d contact %.4f cut %.4f"),
        Back,First,Root,Warp,int(Warp>=.05),Touch,Fit);
    Carton.Center=End+Out*(First+Gap);
    const V Contact=Site+Out*Gap;
    // The earlier pressure test left a real wrench on the cabinet.
    // Start in its moving frame and measure only this pair's change.
    auto Spin=[](UPrimitiveComponent* Body) {
        return Body->GetPhysicsAngularVelocityInRadians()+
            V(Body->BodyInstance.GetPhysicsActor()->GetGameThreadAPI().AngularImpulseVelocity());
    };
    auto Drift=[](UPrimitiveComponent* Body) {
        return Body->GetPhysicsLinearVelocity()+
            V(Body->BodyInstance.GetPhysicsActor()->GetGameThreadAPI().LinearImpulseVelocity());
    };
    auto Rate=[&](UPrimitiveComponent* Body,V At) {
        return Drift(Body)+(Spin(Body)^(At-Body->GetCenterOfMass()));
    };
    const V Coasting=Rate(Case,Carton.Center);
    auto* Goods=Rig.Add(Carton,Coasting+Out*Speed,Spin(Case));
    auto Closing=[&](){return (Rate(Case,Contact)-Rate(Goods,Contact))|Normal;};
    extern void BraceGoods(FStreet&,float);
    const V Base=Drift(Case),Before=Drift(Goods);
    const V RackSpin=Spin(Case),FreeSpin=Spin(Goods);
    const double Receding=Closing();
    BraceGoods(Rig,Dt);
    const bool Free=Goods->IsSimulatingPhysics()&&FMath::IsNearlyEqual(Goods->GetMass(),.64f,.001f)&&
        FMath::Abs(Receding+Speed*Gain)<.001&&Base.Equals(Drift(Case),.0001)&&
        Before.Equals(Drift(Goods),.0001)&&RackSpin.Equals(Spin(Case),.0001)&&FreeSpin.Equals(Spin(Goods),.0001);
    Goods->SetPhysicsLinearVelocity(Coasting-Out*Speed);
    const V Start=Drift(Goods);
    const double Incoming=Closing();
    const double A=FStreet::PointMass(Goods->BodyInstance,Contact,Normal);
    const double B=FStreet::PointMass(Case->BodyInstance,Contact,Normal);
    const double Expected=(2.85/Dt)*Gain*A*B/(A+B);
    // Advance the anchored skin with the cabinet, then undo the
    // packet's advance about its own COM. No live body is moved.
    auto Endpoint=[&](UPrimitiveComponent* Item,V ItemSpin) {
        const V C=Case->GetCenterOfMass(),P=Item->GetCenterOfMass();
        const FQuat Carry=FQuat::MakeFromRotationVector(Spin(Case)*Dt);
        const FQuat Undo=FQuat::MakeFromRotationVector(-ItemSpin*Dt);
        const V Delta=C-P+(Drift(Case)-Drift(Item))*Dt;
        TArray<V> Moved;
        Moved.Reserve(Raw.Num());
        for(V R:Raw) Moved.Add(P+Undo.RotateVector(Delta+Carry.RotateVector(R-C)));
        return CartonCut(Item,*Pads,Moved);
    };
    const double Initial=CartonCut(Goods,*Pads,Raw);
    const double Unbraked=Endpoint(Goods,Spin(Goods));
    BraceGoods(Rig,Dt);
    const double Corrected=Closing();
    const double Braked=Endpoint(Goods,Spin(Goods));
    UE_LOG(LogTemp,Display,TEXT("Carton endpoint start %.4f unbraked %.4f corrected %.4f"),Initial,Unbraked,Braked);
    const V Paid=(Drift(Goods)-Start)*Goods->GetMass();
    const V Balance=Paid+(Drift(Case)-Base)*Case->GetMass();
    bool Fixed=Rig.Held==Case&&G.Flexor.GripEnds.IsSet()&&Rack.Equals(Case->GetComponentTransform(),.001)&&
        Near.Equals(Rack.TransformPosition(Rig.GripPatch),.001)&&Goods->GetComponentLocation().Equals(Carton.Center,.001);
    for(int i=0;i<Raw.Num();++i)
        Fixed&=Raw[i].Equals(G.Tendon->GetComponentTransform().TransformPosition(Pads->ProcVertexBuffer[i].Position),.001);
    Rig.Remove(Goods);
    UE_LOG(LogTemp,Display,TEXT("Carton entry finger %d back %.4f hit %.4f vertex %.4f aisle %.4f gap %.4f gain %.5f before %.4f after %.4f target %.4f impulse %.4f paid %.4f balance %.5f free %d fixed %d"),
        Finger,Back,First,Vertex,Aisle,Gap,Gain,Incoming,Corrected,Gap*Gain/Dt,Expected,Paid|Normal,Balance.Size(),int(Free),int(Fixed));
    // Spin a carton past that same leading edge. Establish a separating
    // plane for the entire step before asking the production sweep.
    bool Misses=true;
    for(double Opening:{1.50,1.16}) for(double Away:{Speed,0.}) {
        Carton.Center=End+Out*First+Normal*Opening;
        const V C=Case->GetCenterOfMass(),DriftC=Drift(Case),SpinC=Spin(Case);
        const V Relative=Normal*Away-(Front^Normal)*72.;
        auto* Passing=Rig.Add(Carton,Rate(Case,Carton.Center)+Relative,SpinC-Front*4.8);
        const V P=Passing->GetCenterOfMass(),DriftP=Drift(Passing),SpinP=Spin(Passing);
        // Translate the plane with the carton. Every anchored triangle
        // is bounded by its vertices. Bound their displacement beyond
        // the initial tangent by half the centripetal acceleration
        // about the cabinet COM times Dt squared.
        double SkinLimit=-DBL_MAX;
        for(V R:Raw) {
            const double Travel=((DriftC-DriftP+(SpinC^(R-C)))|Normal)*Dt;
            const double Error=.5*(SpinC*Dt).SizeSquared()*(R-C).Size();
            SkinLimit=FMath::Max(SkinLimit,((R-Site)|Normal)+FMath::Max(.0,Travel)+Error);
        }
        // Each rotating corner projects to K + A cos(t) + B sin(t).
        // Check the endpoints and its possible interior minimum.
        const V Axis=SpinP.GetSafeNormal();
        const double Angle=SpinP.Size()*Dt;
        double StartGap=DBL_MAX,Limit=DBL_MAX;
        int Corners=0;
        VisitContactHulls(Passing->BodyInstance,[&](const auto&,const FTransform& Frame,const FBox& Bounds) {
            for(int j=0;j<8;++j) {
                const V R=Frame.TransformPosition(V((j&1)?Bounds.Max.X:Bounds.Min.X,
                    (j&2)?Bounds.Max.Y:Bounds.Min.Y,(j&4)?Bounds.Max.Z:Bounds.Min.Z))-P;
                const double FixedPart=(Axis|R)*(Axis|Normal);
                const double K=((P-Site)|Normal)+FixedPart;
                const double Cosine=(R|Normal)-FixedPart,Sine=(Axis^R)|Normal;
                StartGap=FMath::Min(StartGap,K+Cosine);
                double Low=FMath::Min(Cosine,Cosine*FMath::Cos(Angle)+Sine*FMath::Sin(Angle));
                const double Bottom=FMath::Atan2(-Sine,-Cosine);
                if(Bottom>=0.&&Bottom<=Angle) Low=-FMath::Sqrt(Cosine*Cosine+Sine*Sine);
                Limit=FMath::Min(Limit,K+Low);
                ++Corners;
            }
        });
        const double Clear=Limit-SkinLimit;
        const bool Apart=Passing->IsSimulatingPhysics()&&Corners==8&&Angle>0.&&Angle<PI&&
            FMath::Abs(StartGap-Opening)<.001&&Clear>.1&&
            (DriftP-Rate(Case,P)).Equals(Relative,.001)&&(SpinP-SpinC).Equals(-Front*4.8,.001);
        BraceGoods(Rig,Dt);
        const bool Quiet=DriftP.Equals(Drift(Passing),.0001)&&SpinP.Equals(Spin(Passing),.0001)&&
            DriftC.Equals(Drift(Case),.0001)&&SpinC.Equals(Spin(Case),.0001);
        UE_LOG(LogTemp,Display,TEXT("Carton turn gap %.4f away %.1f clear %.4f apart %d paid %.5f quiet %d"),
            StartGap,Away,Clear,int(Apart),(Drift(Passing)-DriftP).Size()*Passing->GetMass(),int(Quiet));
        Misses&=Apart&&Quiet&&Rig.Held==Case&&G.Flexor.GripEnds.IsSet()&&
            Rack.Equals(Case->GetComponentTransform(),.001)&&Passing->GetComponentLocation().Equals(Carton.Center,.001);
        Rig.Remove(Passing);
    }
    // Same spin as the misses. Cancel only the tangential motion of
    // the contacting corner so it reaches the crease by rotation alone.
    // Probe the cooked hull with the real rigid transforms on both paths.
    const V TangentCentre=End+Out*First;
    const V CornerArm=Site-TangentCentre;
    const V RelativeSpin=-Front*4.8;
    const V Swing=FQuat::MakeFromRotationVector(RelativeSpin*Dt).RotateVector(CornerArm)-CornerArm;
    const V AlongFace=-V::VectorPlaneProject(Swing,Normal)/Dt;
    Carton.Center=TangentCentre+Normal*.52;
    const V CaseStart=Drift(Case),CaseTurn=Spin(Case);
    auto* Turning=Rig.Add(Carton,Rate(Case,Carton.Center)+AlongFace,CaseTurn+RelativeSpin);
    const V TurnStart=Drift(Turning);
    const double OpeningCut=CartonCut(Turning,*Pads,Raw);
    const double CoMovingCut=Endpoint(Turning,CaseTurn);
    const double FreeCut=Endpoint(Turning,Spin(Turning));
    const bool Crossing=Turning->IsSimulatingPhysics()&&
        (TurnStart-Rate(Case,Turning->GetCenterOfMass())).Equals(AlongFace,.001)&&
        (Spin(Turning)-CaseTurn).Equals(RelativeSpin,.001)&&
        OpeningCut>=0.&&OpeningCut<.001&&CoMovingCut>=0.&&CoMovingCut<.001&&FreeCut>.1;
    BraceGoods(Rig,Dt);
    const V TurnPaid=(Drift(Turning)-TurnStart)*Turning->GetMass();
    const V Residual=TurnPaid+(Drift(Case)-CaseStart)*Case->GetMass();
    const double TurnCut=Endpoint(Turning,Spin(Turning));
    UE_LOG(LogTemp,Display,TEXT("Carton arc tangent %.3f start %.4f co-moving %.4f free %.4f corrected %.4f impulse %.4f balance %.5f crossing %d"),
        AlongFace.Size(),OpeningCut,CoMovingCut,FreeCut,TurnCut,TurnPaid|Normal,Residual.Size(),int(Crossing));
    const bool Stopped=Crossing&&(TurnPaid|Normal)>0.&&Residual.IsNearlyZero(.01)&&TurnCut>=0.&&TurnCut<.05&&
        Rig.Held==Case&&G.Flexor.GripEnds.IsSet()&&Rack.Equals(Case->GetComponentTransform(),.001)&&
        Turning->GetComponentLocation().Equals(Carton.Center,.001);
    Rig.Remove(Turning);
    return Stopped&&Misses&&Anchored&&FMath::Abs(Root-2.85)<.01&&Seated&&FMath::Abs(Touch)<.01&&Fit<.05&&
        Initial>=0.&&Initial<.05&&Unbraked>.05&&Braked>=0.&&Braked<.05&&
        Free&&Fixed&&FMath::Abs(Incoming-Speed*Gain)<.001&&FMath::Abs(Corrected-Gap*Gain/Dt)<.01&&
        Expected>0.&&Paid.Equals(Normal*Expected,.01)&&Balance.IsNearlyZero(.01);
}

// During pickup the open fingers lead the wrist. Pass a real tray
// corner through the last edge of the pad between two clear rings.
static bool CheckTrayFinger(FStreet& Rig)
{
    auto* Case=Rig.Held;
    const FStreet::FCaseLayout Layout(Rig.Parts.FindChecked(Case).Size);
    auto Hand=MakeUnique<FCreature>(Rig.Player);
    const auto* Sleeve=Hand->Tendon->GetProcMeshSection(0);
    if(!Sleeve) return false;
    Hand->Tendon=NewObject<Skin>(Rig.Pawn);
    Hand->Tendon->SetWorldTransform(Rig.Player.Tendon->GetComponentTransform());
    Hand->Tendon->SetProcMeshSection(0,*Sleeve);
    Hand->Recovery=FCreature::ReturnTime;
    Hand->Flexor.Palm=1.;
    const auto& Mantle=Rig.LoadScan(Hand->Anatomy)[0];
    constexpr int Pitch=FTendon::FingerSides,Count=Pitch*FTendon::FingerRows,First=2*Count;
    auto Reach=[&]() {
        Grasp(*Hand,Mantle,nullptr,V::ZeroVector);
        const auto* MeshPad=Hand->Tendon->GetProcMeshSection(2);
        TArray<V> Pad;
        if(MeshPad&&MeshPad->bSectionVisible&&MeshPad->ProcVertexBuffer.Num()>=First+Count)
            for(int j=0;j<Count;++j) Pad.Add(Hand->Tendon->GetComponentTransform().TransformPosition(
                MeshPad->ProcVertexBuffer[First+j].Position));
        return Pad;
    };
    Case->SetWorldLocation(Hand->Pos()+Up*800.,false,nullptr,ETeleportType::TeleportPhysics);
    const auto Raw=Reach();
    if(Raw.Num()!=Count) return false;
    const V Tip=Raw.Last(),A=Raw[Count-2*Pitch+2],Middle=.5*(A+Tip);
    V Wrist=V::ZeroVector;
    for(int j=0;j<Pitch;++j) Wrist+=Raw[j]/Pitch;
    const V Along=(A-Tip).GetSafeNormal();
    const V In=V::VectorPlaneProject(Wrist-Tip,Along).GetSafeNormal();
    if(In.IsZero()||Along.IsZero()) return false;
    const V Front=(In+Along).GetSafeNormal(),Top=(In-Along).GetSafeNormal();
    const FQuat Tilt=FRotationMatrix::MakeFromXZ(Front,Top).ToQuat();
    const V Corner=Layout.Tray(2)+.5*V(Layout.TraySize().X,0.,Layout.TraySize().Z);
    const V Origin=Middle+.4*(Front+Top)-Tilt.RotateVector(Corner);
    Case->SetWorldLocationAndRotation(Origin,Tilt,false,nullptr,ETeleportType::TeleportPhysics);
    const auto Seated=Reach();
    if(Seated.Num()!=Count) return false;
    const auto& Faces=Hand->Tendon->GetProcMeshSection(2)->ProcIndexBuffer;
    double Gap=DBL_MAX,Before=0.,After=0.,Retreat=0.;
    VisitContactHulls(*Case->GetBodyInstance(),[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
        for(V P:Raw) {
            Chaos::FVec3 N;
            Gap=FMath::Min(Gap,double(Hull.PhiWithNormal(Frame.InverseTransformPosition(P),N)));
            Retreat=FMath::Max(Retreat,Corner.X-Frame.InverseTransformPosition(P).X);
        }
        auto Measure=[&](const TArray<V>& Pad,double& Depth) {
            for(int j=0;j<Faces.Num();j+=3) {
                if(Faces[j]<First||Faces[j]>=First+Count) continue;
                V Tri[3],Point;
                for(int k=0;k<3;++k) Tri[k]=Frame.InverseTransformPosition(Pad[Faces[j+k]-First]);
                if(Bounds.Intersect(FBox(Tri,3))) Depth=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Depth);
            }
        };
        Measure(Raw,Before);
        Measure(Seated,After);
    });
    bool Fixed=true;
    for(int j=0;j<Pitch;++j) Fixed&=Raw[j]==Seated[j];
    Case->SetWorldLocation(Origin-Front*(Retreat+.5),false,nullptr,ETeleportType::TeleportPhysics);
    const bool Free=Reach()==Raw;
    UE_LOG(LogTemp,Display,TEXT("Tray fingertip gap %.4f cut %.4f seated %.4f fixed %d free %d"),
        Gap,Before,After,int(Fixed),int(Free));
    if(!(Gap>0.&&Before>.25&&After<.01&&Fixed&&Free)) return false;

    // The released pad initially clears one broken edge by half a
    // centimetre. Bending over its neighbour puts that edge in play.
    // Both contact planes support the wrist and the two plates are
    // disjoint. Check the published strip in both registration orders.
    Case->SetWorldLocation(Hand->Pos()+Up*800.,false,nullptr,ETeleportType::TeleportPhysics);
    const V Back=(Wrist-Tip).GetSafeNormal();
    const int EndRow=(FSkinStrip::ArmRows-1)*Mantle.Rims[0].Num();
    const V Axis=V(Sleeve->ProcVertexBuffer[EndRow].Position).GetSafeNormal();
    const V Across=(Back^FClasp(Axis).Around(2)).GetSafeNormal();
    if(Across.IsZero()) return false;
    bool Valid=true;
    for(int Lead:{0,1}) {
        UPrimitiveComponent* Pair[2];
        FSkinPlane Face[2];
        for(int k=0;k<2;++k) {
            const int Slot=Lead^k;
            const V Side=Slot?Across:-Across;
            const V Wall=.4*Back+FMath::Sqrt(.84)*Side;
            const V Rise=FMath::Sqrt(.84)*Back-.4*Side;
            double Floor=DBL_MAX;
            for(V P:Raw) Floor=FMath::Min(Floor,P|Wall);
            Face[Slot]={Wall,Floor+(Slot?4.:-.5)};
            const V EdgeStart=Tip-.6*Side;
            const V EdgePoint=EdgeStart+Back*((Face[Slot].Height-(EdgeStart|Wall))/.4);
            FPart Chip;
            Chip.Kind=FPart::Loose;
            Chip.Finish=TEXT("repair_closed");
            Chip.Size=V(12.,72.,60.);
            Chip.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
            Chip.Center=EdgePoint-6.*Wall+36.*Rise;
            Chip.Angle=FRotationMatrix::MakeFromXY(Wall,Rise).Rotator();
            Pair[Slot]=Rig.Add(Chip);
        }
        auto Witness=Raw;
        const double Width=Hand->Radius()*.23*1.72;
        const bool Fits=SeatFinger(Witness,Face[1].Normal,Face[1].Height+.02,V::ZeroVector,Width)&&
            SeatFinger(Witness,Face[0].Normal,Face[0].Height+.02,Face[1].Normal,Width);
        const auto Open=Reach();
        double Cut[2]{},Left[2]{},Draw=0.,Proof=0.;
        for(int k=0;k<2;++k) {
            VisitContactHulls(Pair[k]->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
                auto Check=[&](const TArray<V>& Pad,double& Depth) {
                    if(Pad.Num()!=Count) { Valid=false;return; }
                    const auto& Triangles=Hand->Tendon->GetProcMeshSection(2)->ProcIndexBuffer;
                    for(int t=0;t<Triangles.Num();t+=3) {
                        if(Triangles[t]<First||Triangles[t]>=First+Count) continue;
                        V Tri[3],Point;
                        for(int j=0;j<3;++j) Tri[j]=Frame.InverseTransformPosition(Pad[Triangles[t+j]-First]);
                        if(Bounds.Intersect(FBox(Tri,3))) Depth=ProbeTriangle(Hull,Tri[0],Tri[1],Tri[2],Point,Depth);
                    }
                };
                Check(Raw,Cut[k]);Check(Open,Left[k]);Check(Witness,Proof);
            });
            Rig.Remove(Pair[k]);
        }
        for(int j=0;j<Open.Num();++j) {
            if(j<Pitch) Valid&=Open[j]==Raw[j];
            Draw=FMath::Max(Draw,V::Dist(Open[j],Raw[j]));
        }
        UE_LOG(LogTemp,Display,TEXT("Split pad %d cut %.4f %.4f left %.4f %.4f fits %d proof %.4f draw %.4f"),
            Lead,Cut[0],Cut[1],Left[0],Left[1],int(Fits),Proof,Draw);
        Valid&=Cut[0]<.001&&Cut[1]>2.&&Fits&&Proof<.001&&Left[0]<.01&&Left[1]<.01&&Draw<=Width;
    }
    // Keep the mounted case in place through the guard and its return.
    // The dry aisle faces the incoming hand 19 degrees off square.
    {
        TGuardValue<UPrimitiveComponent*> Dropped(Rig.Held,nullptr);
        auto Guard=MakeUnique<FCreature>(Rig.Player);
        for(Skin** Layer:{&Guard->Hide,&Guard->Tendon,&Guard->Legs,&Guard->Ribbons,&Guard->Fibres}) {
            auto* Surface=NewObject<Skin>(Rig.Pawn);
            Surface->SetWorldTransform((*Layer)->GetComponentTransform());
            *Layer=Surface;
        }
        FPart Rack;
        Rack.Kind=FPart::Prop;
        Rack.Finish=TEXT("display");
        Rack.Size=Layout.S;
        Rack.Angle=Rot(0.,-161.,0.);
        Rack.Center=Guard->Pos()-Rack.Angle.RotateVector(V(161.35,83.58,-16.35));
        const FStreet::FDisplay Empty;
        auto* FixedRack=Rig.Add(Rack,V::ZeroVector,V::ZeroVector,&Empty);
        const float Dt=1.f/24;
        const float Window=Guard->ParryWindow(Rig.Tune.ParryTime);
        const int HoldBeats=FMath::CeilToInt(Window/Dt);
        for(int Beat=0;Beat<HoldBeats+6;++Beat) {
            Guard->Parry=FMath::Max(0.f,Window-Beat*Dt);
            Rig.Animate(*Guard,Dt);
            const auto* Print=Guard->Tendon->GetProcMeshSection(2);
            if(!Print||!Print->bSectionVisible||Print->ProcVertexBuffer.Num()!=Count*FTendon::Fingers) {
                Valid=false;break;
            }
            if(Beat+1<HoldBeats) continue;
            double BackCut=0.,TrayCut=0.,BaseCut=0.;
            const int Thumb=(FTendon::Fingers-1)*Count;
            VisitContactHulls(*FixedRack->GetBodyInstance(),[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
                const auto Local=Guard->Tendon->GetComponentTransform().GetRelativeTransform(Frame);
                for(int j=0;j<Count;++j) {
                    Chaos::FVec3 N;
                    const V Site=Local.TransformPosition(Print->ProcVertexBuffer[Thumb+j].Position);
                    const double Depth=-Hull.PhiWithNormal(Site,N);
                    if(j<Pitch) BaseCut=FMath::Max(BaseCut,Depth);
                    double& Load=Bounds.GetSize().Z>Layout.Step?BackCut:TrayCut;
                    Load=FMath::Max(Load,Depth);
                }
            });
            V Base=V::ZeroVector;
            for(int j=0;j<Pitch;++j) Base+=V(Print->ProcVertexBuffer[Thumb+j].Position)/Pitch;
            const auto& Pose=Guard->Tendon->GetComponentTransform();
            FHitResult Lip;
            const bool Blocked=GripBarrier(*Guard,nullptr,Pose.TransformPosition(Base),
                Pose.TransformPosition(Print->ProcVertexBuffer[Thumb+Count-1].Position),Lip)&&Lip.GetComponent()==FixedRack;
            UE_LOG(LogTemp,Display,TEXT("Guard return %d back %.4f tray %.4f base %.4f path %d ends %d"),
                Beat+1-HoldBeats,BackCut,TrayCut,BaseCut,int(Blocked),int(Guard->Flexor.GripEnds.IsSet()));
            Valid&=BackCut<.05&&TrayCut<.05;
        }
        Rig.Remove(FixedRack);
    }
    return Valid;
}

static void ReleaseReceiver(FCreature& G)
{
    G.Connected=false;
    G.Receiver=nullptr;
    G.FaceResistance=0.f;
    G.StruckVertex=INDEX_NONE;
}

// A loose neighbour can yield and must not hide a fixed edge behind it.
static bool GripBarrier(const FCreature& G,UPrimitiveComponent* Held,V Start,V End,FHitResult& Lip)
{
    FCollisionResponseParams RigidPath;
    RigidPath.CollisionResponse.SetResponse(ECC_PhysicsBody,ECR_Ignore);
    FCollisionQueryParams PathQuery;
    PathQuery.AddIgnoredComponent(G.Body);
    if(Held) PathQuery.AddIgnoredComponent(Held);
    G.Body->GetWorld()->LineTraceSingleByChannel(Lip,Start,End,ECC_Visibility,PathQuery,RigidPath);
    return Lip.IsValidBlockingHit()&&Lip.GetComponent()&&Lip.GetComponent()->IsPhysicsCollisionEnabled()&&
           !Lip.GetComponent()->IsSimulatingPhysics();
}

// The held object advances in Chaos after the actor tick. Build the palm
// once, against its solved transform, so that the pads follow that frame.
void FStreet::PlaceGrip(float Dt)
{
    if(!Held||
       Player.Mass<=0||Player.Charge>0||Player.Swing>0||!Player.Tendon->IsVisible()) return;
    // The grip owns the next return. Otherwise resetting Recovery
    // revives the previous punch and pushes the wrist away from the
    // far face of a loose chip, even after it clears the fingers.
    if(Player.Connected) {
        ReleaseReceiver(Player);
        Player.StrikeSeat={};
    }
    const V Root=Player.Pos();
    const double Radius=Player.Radius();
    const auto& Mantle=LoadScan(Player.Anatomy)[0];
    const V Start=Player.Socket(Mantle.Rims[0]);
    V Near=Held->GetComponentTransform().TransformPosition(GripPatch);
    FHitResult Face;
    FCollisionQueryParams Test;
    const double Knuckle=.23*Radius;
    const bool FaceHit=PalmContact(*Held,Start,Near,Knuckle,Parts.Find(Held),Face);
    if(FaceHit) {
        // Keep the original material patch while it faces the palm.
        // Roll the grip to the visible side if the load flips over it.
        Near=Face.ImpactPoint;
        GripPatch=Held->GetComponentTransform().InverseTransformPosition(Near);
    }
    const double Draw=FMath::SmoothStep(.0,PalmCloseSeconds,double(GripAge));
    // The plate and the shoulder both moved after pickup. If a fixed
    // edge now separates them, roll onto a finger's breadth of the same
    // face. A loose neighbour can still yield to the loaded arm.
    FHitResult Lip;
    bool Peel=false;
    if(GripBarrier(Player,Held,Start,FMath::Lerp(Start,Near,Draw),Lip)) {
        const FClasp Hand((Near-Root).GetSafeNormal(1.e-6,Player.Facing));
        Peel=true;
        for(int k=0;FaceHit&&k<FClasp::Count;++k) {
            const V Reach=Near+V::VectorPlaneProject(Hand.Around(k),Face.ImpactNormal)*Knuckle;
            FHitResult Seat;
            if(!Held->LineTraceComponent(Seat,Start,Reach+(Reach-Start).GetSafeNormal()*3.,Test)||
               Seat.bStartPenetrating||V::DistSquared(Near,Seat.ImpactPoint)>FMath::Square(Knuckle+UE_KINDA_SMALL_NUMBER)||
               Trace(Start,Seat.ImpactPoint,6.,Player.Body,Held).bBlockingHit) continue;
            Face=Seat;
            Near=Seat.ImpactPoint;
            GripPatch=Held->GetComponentTransform().InverseTransformPosition(Near);
            Peel=false;
            break;
        }
    }
    V Tip=FMath::Lerp(Start,Near+(Start-Near).GetSafeNormal()*(Radius*.078),Draw);
    Player.Flexor.Palm=1.;
    Player.Flexor.GripVolume=Player.ArmVolume/Mantle.RestVolume;
    const V BeforeGrip=Player.Flexor.PalmVelocity;
    auto Fit=[&](const FHitResult* CheckLip) {
        Player.Flexor.PalmVelocity=Held?Held->GetPhysicsLinearVelocityAtPoint(Near)-Player.Body->GetPhysicsLinearVelocity():
            V::VectorPlaneProject(BeforeGrip,Lip.Normal);
        Player.RetractFrom=Tip-Root;
        Player.Recovery=FCreature::ReturnTime;
        const double Stretch=FMath::Clamp(V::Distance(Tip,Root)/(3.6*Radius),0.,1.);
        return Contract(*this,Player,Mantle,Player.ArmVolume,Tip,Stretch,Player.Load,Draw,Time,true,Dt,CheckLip);
    };
    if(Peel&&Draw>.88&&FaceHit) {
        // The rejected fit has not published a mesh. Restore its
        // spring state so the releasing wrist advances just once.
        const FTendon Before=Player.Flexor;
        if(Fit(&Lip)) Peel=false;
        else Player.Flexor=Before;
    } else if(!Peel) Fit(nullptr);
    if(Peel) {
        // The wrist stays on this side of the solid while the fingers
        // open. No release impulse or change to the plate's momentum.
        const auto Stop=Trace(Start,Near,Knuckle,Player.Body,Held);
        const auto& Contact=Stop.bBlockingHit?Stop:Lip;
        Tip=Contact.Location;
        const V Incoming=Held->GetPhysicsLinearVelocityAtPoint(Near);
        GripLoss=EGripLoss::Blocked;
        PeeledLoad=Held;
        Held=nullptr;
        Dirty=true;
        Fit(nullptr);
        if(Player.Flexor.GripEnds&&Contact.IsValidBlockingHit()) {
            // Pulling the wrist back onto the near side is a position
            // correction, not a velocity. Keep the actual material speed
            // except for the component closing on the obstruction.
            const V N=Contact.ImpactNormal;
            auto* Receiver=Contact.GetComponent();
            const V AtLip=Receiver&&Receiver->IsSimulatingPhysics()?
                Receiver->GetPhysicsLinearVelocityAtPoint(Contact.ImpactPoint):V::ZeroVector;
            const V Exit=Incoming-N*FMath::Min(.0,(Incoming-AtLip)|N);
            Player.Flexor.Speed[FTendon::Segments]=Exit;
            Player.Flexor.PalmVelocity=Exit-Player.Body->GetPhysicsLinearVelocity();
            Grasp(Player,Mantle,nullptr,Contact.ImpactPoint,0.,0.,nullptr,0,N);
        } else Grasp(Player,Mantle,nullptr,V::ZeroVector);
    }
    Player.Flexor.GripSpan=Player.Flexor.At(1.)-Player.Flexor.At(0.);
    if(!Held) return;
    const FPart* Slab=Draw>.88&&FaceHit&&!Face.bStartPenetrating?Parts.Find(Held):nullptr;
    // Seat on the face reached by the wrist. Intact products have a
    // fitted hull. A folded wrapper only has an enclosing box.
    if(Slab&&Slab->Kind==FPart::Loose&&!Slab->HasWindows()&&
       (Slab->Outline.Num()>=3||Displays.Contains(Held)||Slab->Packed()))
        Grasp(Player,Mantle,Held,Near,.23*Radius,Draw,nullptr,0,Face.ImpactNormal);
    else Grasp(Player,Mantle,Draw>.88?Held:nullptr,Near);
}

static double OneHandShare(double Load,double Torso,double Radius)
{
    return (1.-FMath::SmoothStep(.13,.5,Load))*(1.-FMath::SmoothStep(.68*Torso,Torso,Radius));
}

// The root sphere can rotate independently of a skin fold. A driven
// point and the wound it tears must follow the same piece of tissue.
static V BarbSeat(const FCreature& Hand,const FCreature& Hit)
{
    if(const auto Site=Hand.StrikeSeat.Location()) return *Site;
    if(Hit.Hide&&Hit.Pose.IsValidIndex(Hand.StruckVertex))
        return Hit.Hide->GetComponentTransform().TransformPosition(Hit.Pose[Hand.StruckVertex]);
    return Hand.ContactPoint;
}

void FStreet::Animate(FCreature& G,float Dt,float ApproachTime)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_Animate);
    V P=G.Pos();
    if(G.Mass<=0) return;
    FormBody(G);
    V F=G.Facing,T=Up^F;
    const double R=G.Radius();
    const float Pulse=FMath::Sin(6*Time+G.Phase);
    const double StrideRadius=FMath::Lerp(R,double(G.FreeRadius()),double(G.Squeeze));
    const V CoreTravel=P-G.Previous;
    const V NetStride=G.StrokeTravel(Flat(CoreTravel),Dt);
    const double Motion=StrokeDistance(G,NetStride,Dt)/StrideRadius;
    // In a strong current a leg no longer cycles once per unit travelled.
    // The muscle can only complete a stroke against the water at a finite rate.
    const double Wade=G.Wading;
    G.Phase+=FMath::Lerp(Motion,FMath::Min(Motion*.74,Dt*3.1),Wade);
    G.Previous=P;
    const V Speed=G.Body->GetPhysicsLinearVelocity();
    const float After=Dt-ApproachTime;
    if(After>0.f) G.Tissue.Step(After);
    G.Compression=-(G.Tissue.Sample(G.ContactPatch)|G.CompressionAxis);
    G.Balance(After);
    if(CounterRun&& &G==&Rival&&Time-Counter.Released<.91) {
        UE_LOG(LogTemp,Display,TEXT("Throw rotation %.3f yaw %.1f rate %.2f lean %s pelvis %s twist %.1f"),
            Time,G.Facing.Rotation().Yaw,G.Body->GetPhysicsAngularVelocityInRadians().Z,*G.Lean.ToCompactString(),*G.HipShift.ToCompactString(),FMath::RadiansToDegrees(G.PelvicYaw));
        UE_LOG(LogTemp,Display,TEXT("Chest load %.3f local %s normal %s compression %.1f cm hip %.1f cm support %.3f"),
            Time,*G.ContactPatch.ToCompactString(),*G.CompressionAxis.ToCompactString(),
            G.Compression*R,R*(G.CompressionAxis|G.HipShift),G.Load);
        UE_LOG(LogTemp,Display,TEXT("Receiving stance %.3f z %.1f speed %.1f load %.3f bend %.3f feet %d"),
            Time,G.Pos().Z,G.Body->GetPhysicsLinearVelocity().Z,G.LandingLoad,G.LandingBend,G.Plants.Num());
    }
    G.LandingLoad=FMath::Max(0.f,G.LandingLoad-Dt);
    const bool HadPose=!G.Pose.IsEmpty();
    const uint16 PreviousStance=G.SupportMask;
    const auto LastPlants=G.Plants;
    V BeforeStep[10];
    for(int k=0;k<10;k++) BeforeStep[k]=G.Feet[k];
    const V Incoming=G.LastSpeed;
    G.SupportMask=0;
    G.Plants.Reset();
    // Inertia in the upper tissue lags a sudden change in velocity. Integrate
    // short substeps so the spring also settles at low display rates.
    auto RecoilFor=[&](double Seconds) {
        for(double Left=Seconds;Left>0.;Left-=.01) {
            double Step=FMath::Min(Left,.01);
            G.RecoilRate-=Step*(G.Recoil*237+G.RecoilRate*14);
            G.Recoil=(G.Recoil+G.RecoilRate*Step).GetClampedToMaxSize(R*.51);
        }
    };
    RecoilFor(ApproachTime);
    // The wing solver stores velocities relative to this core. A planted
    // paw can stop the chest in one physics step. The exposed fingers
    // carry their descent into the next spring solve and contact sweep.
    // Charge only the part stopped by the feet, never the rebound.
    if(&G==&Player&&Web.Opening>0.f&&G.UsesPads()&&Incoming.Z<0.&&Speed.Z>Incoming.Z) {
        double WingPressure=0.;
        for(const auto& Leg:LastPlants) if(Leg.Index>=6&&Leg.Index<10)
            WingPressure+=Leg.NormalForce*FMath::Max(.0,Leg.Normal.Z);
        if(WingPressure>0.) {
            const double StoppedFall=FMath::Min(FMath::Min(.0,Speed.Z)-Incoming.Z,WingPressure*Dt/G.Body->GetMass());
            for(int w=0;w<2;++w) {
                const double PerStep=StoppedFall*Web.Extension[w]/(FWeb::Steps-1);
                for(int i=0;i<FWeb::Ribs;++i) for(int j=1;j<FWeb::Steps;++j)
                    Web.Speed[(w*FWeb::Ribs+i)*FWeb::Steps+j].Z-=PerStep*j;
            }
        }
    }
    G.RecoilRate+=(G.LastSpeed-Speed).GetClampedToMaxSize(1300)*.81;
    G.LastSpeed=Speed;
    RecoilFor(After);
    double Stretching=G.Swing>0?G.ExtensionAt(G.Swing):0;
    const double ContactAge=G.ContactTime-G.Swing;
    const bool Checked=G.Receiver.IsValid()||G.FaceResistance>0.f;
    const double Contact=G.FaceResistance>0.f?FMath::SmoothStep(.043,.106,ContactAge):
        FMath::SmoothStep(Checked?.069:.048,Checked?.115:FMath::Max(.11,double(G.ContactTime)-.009),double(ContactAge));
    // The incoming speed has already compressed the leading fold on
    // the frame of contact. The rest of the knot catches up behind it.
    const double SeatLoad=G.Receiver.IsValid()?.68:.32+.51*G.FaceResistance;
    const double Crush=G.Connected&&G.Swing>0?(1.-Contact)*FMath::Lerp(SeatLoad,1.,FMath::SmoothStep(0.,.054,ContactAge)):0.;
    G.Load=FMath::Max(0.f,G.Load-Dt*2.9f);
    const double Returning=G.DrivingStroke()?0.:G.Returning();
    // The withdrawing wrist replaces the outward pull in the same fibres.
    // Summing both advances the socket again when the brace expires.
    const double FoldTension=G.Connected&&G.FaceResistance>0.f?
        FMath::Lerp(.21*Stretching,.16*(G.DrivingStroke()?1.:Returning),G.BraceRelease(ContactAge)):
        .21*Stretching+.16*Returning;
    const double Tension=G.Charge*.15+.19*Crush+FoldTension;
    const bool Stilt=G.Form==2;
    const double RestSize=G.FreeRadius();
    // The muscle keeps its rest size throughout compression. Only a
    // change in tissue mass changes the scale of the reference frame.
    V Origin=P-Up*(Stilt?.66:.97)*RestSize;
    if(Stilt) Origin-=Up*(R*.17*G.Feed);
    if(Wade>.01) {
        const double Stroke=FMath::Sin(G.Phase*2.35);
        // Buoyancy already raises the body. Under load the chest
        // settles over the planted side, then rocks with the free
        // stroke as the last contact leaves the flooded pavement.
        double Bearing=0.;
        for(const auto& Leg:LastPlants)
            if(Leg.Floor.IsValid()) Bearing+=FMath::Max(.0,Leg.Normal.Z);
        const double Braced=FMath::Min(1.,.5*Bearing)*(1.-Wade*Wade);
        Origin+=R*Wade*(Up*(-.088*Braced-(.038-.024*Braced)*Stroke)+
            T*(Stroke*(.106-.058*Braced)));
    }
    if(G.Severed&&G.UsesPads()) {
        const V Loss=G.MissingSupport();
        Origin-=(F*Loss.X+T*Loss.Y)*R*(.11-.18*G.Buckle);
    }
    FCreature& Predator=&G==&Player?Rival:Player;
    G.Enveloped=0;
    if(G.CarriesCore&&Predator.Capture>0&&!Predator.Ingest.IsZero()&&G.Open()) {
        G.Enveloped=FMath::SmoothStep(.11,.79,double(Predator.Capture));
        const V Direction=Dir(P-Predator.Pos());
        G.DrawTo=Predator.Pos()+(Direction*.61+Up*.02)*Predator.Radius();
    }
    Rot Attitude=F.Rotation();
    if(!G.Wounds.IsEmpty()) Attitude.Roll=G.Limp*FMath::Sign(G.Wounds.Last().Site.Y)*(9+5*Pulse);
    if(G.Capture>0) {
        double Effort=FMath::Sin(PI*FMath::Clamp(G.Capture/.8,0.,1.));
        Attitude.Pitch-=18.*Effort;
        Origin+=F*(R*.17*Effort);
    }
    if(&G==&Player&&Web.Opening>0) {
        const double Heave=Web.Stroke;
        // The sphere stops in one collision step. The mantle carries
        // its incoming momentum through the existing recoil spring.
        const double Through=MantleVelocity(G,Speed).Z;
        Attitude.Pitch+=7.*Heave+Web.Opening*FMath::Clamp(Through*.011,-14.,11.);
        const FQuat Level=Attitude.Quaternion();
        Attitude.Roll-=27.*Web.Bank;
        if(G.UsesPads()) Origin-=Up*(Heave*R*.13)+T*(Web.Bank*R*.43);
        else {
            // Both banks of a separate membrane meet on the driven
            // leading rib. Roll about that attachment. Turning about
            // the ground origin also slides the back across the seam.
            const V Seam=P+Web.Point[0];
            const V Arm=Origin-Up*(Heave*R*.13)-Seam;
            Origin=Seam+Attitude.Quaternion().RotateVector(Level.UnrotateVector(Arm));
        }
    }
    Attitude.Pitch-=15*(G.Recoil|F)/R;
    Attitude.Roll+=13*(G.Recoil|T)/R;
    Attitude.Pitch-=29*G.Lean.X;
    Attitude.Roll+=32*G.Lean.Y;
    if(G.Severed) {
        Attitude.Pitch*=.59;
        Attitude.Roll*=.61;
    }
    Attitude.Pitch*=1.-.91*G.Squeeze;
    Attitude.Roll*=1.-.91*G.Squeeze;
    Origin-=Up*(R*.17*G.Lean.SizeSquared());
    if(&G==&Player&&!Strand.Swing.IsNearlyZero()&&!G.Curl) {
        const auto Before=Attitude.Quaternion();
        const auto Turn=Rot(Strand.Swing.X,Strand.Swing.Z,Strand.Swing.Y).Quaternion();
        Attitude=(Before*Turn).Rotator();
        Origin+=(Before.GetUpVector()-Attitude.Quaternion().GetUpVector())*(Stilt?.66:.97)*RestSize;
    }
    if(&G==&Player) for(auto& Paw:Strand.Paws) {
        const double Pressure=FMath::Min(1.45,Paw.Reaction.Size());
        Paw.Strain+=(Pressure-Paw.Strain)*(1.-FMath::Exp(-Dt*(Pressure>Paw.Strain?19.:10.)));
        if(Paw.Strain<.002) Paw.Strain=0.;
    }
    if(&G==&Player&&Strand.Grip>0.&&!G.Curl) {
        // Rotate about the suspended centre of mass, never the ankle.
        double Transfer=0.,Diagonal=0.;
        for(int i=0;i<(G.UsesPads()?4:6);i++) {
            const auto& Paw=Strand.Paws[i];
            if(!Paw.Seated||!Paw.Base.IsValid()) continue;
            const double Side=(i%2?1.:-1.)*(i>=2?.46:1.);
            const double Press=FMath::Min(1.,Paw.Strain);
            Transfer+=Side*Press;
            Diagonal+=Side*(i>=4?-.24:i>=2?-1.:1.)*Press;
        }
        const double Stroke=FMath::Sin(Strand.ClimbPhase);
        const double Bearing=1.-Strand.ClimbNormal.Z;
        // The load fraction controls translation. Pitch follows the
        // actual angle of the supporting plane as it rolls upright.
        // Using its cosine as an angle flattened the chest while the
        // heels still had most of their recovery arc left.
        const double Incline=Strand.ClimbNormal.Z>0.?FMath::Acos(Strand.ClimbNormal.Z)*(2./PI):Bearing;
        const Rot Wall((82.+6.*FMath::Cos(Strand.ClimbPhase*2.))*Incline,
            (-Flat(Strand.ClimbNormal).GetSafeNormal(1.e-6,Strand.WallNormal)).Rotation().Yaw+
                (5.*Stroke+4.*Transfer)*Bearing,(-6.*Stroke-5.*Diagonal)*Bearing);
        // A planted heel turns the shoulder about the centre of
        // mass while still pushing. Carry the turn through the
        // wall pose as well as the airborne side of the blend.
        FQuat Braced=Wall.Quaternion();
        if(!Strand.LaunchVelocity.IsNearlyZero()) {
            const FQuat Heading=G.Facing.Rotation().Quaternion();
            const FQuat Twist=Rot(Strand.Swing.X,Strand.Swing.Z,Strand.Swing.Y).Quaternion();
            Braced=Heading*Twist*Heading.Inverse()*Braced;
        }
        // A loaded leap leaves the wall with the angular velocity
        // generated by the heels. Let active righting build up as
        // that constraint unloads instead of stepping the turn rate.
        const double Release=Strand.LaunchVelocity.IsNearlyZero()?Strand.Grip:
            FMath::SmoothStep(.0,1.,Strand.Grip);
        const FQuat Free=Attitude.Quaternion();
        FQuat Climb=FQuat::Slerp(Free,Braced,Release);
        // When the player turns away from the wall the shortest arc
        // changes sides at a half turn. Stay on the branch that carries
        // the last visible pose through the release.
        if(Release<1.&&!Strand.Climbing) {
            const double Dot=Free|Braced;
            if(FMath::Abs(Dot)<.70710678) {
                const FQuat Other=FQuat::SlerpFullPath(Free,Dot<0.?Braced:Braced*(-1.),Release);
                const FQuat Before=G.Hide->GetComponentQuat();
                if(FMath::Abs(Before|Other)>FMath::Abs(Before|Climb)) Climb=Other;
            }
        }
        const double Lever=(Stilt?.66:.97)*RestSize;
        const V Centre=Origin+Attitude.Quaternion().GetUpVector()*Lever;
        Origin=FMath::Lerp(Centre,P,Strand.Grip)-Climb.GetUpVector()*Lever;
        Origin+=Strand.Grip*Bearing*R*((Strand.ClimbNormal^Up)*(.104*Stroke+.085*Transfer)+
            Strand.ClimbNormal*(-.059+.062*FMath::Cos(Strand.ClimbPhase*2.)));
        Origin+=R*Strand.Grip*Bearing*((Strand.ClimbNormal^Up)*(.175*Strand.Balance.X)+
            Strand.ClimbNormal*(.148-.155*Strand.Balance.Z)+Up*(.14*Strand.Balance.Y));
        // A release unloads the socket. Do not lift the whole torso
        // away from planted feet just because the tip is retracting.
        Origin-=R*Strand.Grip*G.CrouchDepth()*(Up*.23+Strand.ClimbNormal*.104);
        Attitude=Climb.Rotator();
        if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Wall attitude %d pitch %.2f facing %.2f up %.3f grip %.3f"),
            Frame-48,Attitude.Pitch,Attitude.Yaw,Strand.ClimbNormal.Z,Strand.Grip);
    }
    const FTransform PriorFrame=G.Hide->GetComponentTransform();
    G.Hide->SetWorldTransform(G.Attitude(FTransform(Attitude,Origin,V(RestSize))));
    if(ControlRun&& &G==&Player)
        UE_LOG(LogTemp,Display,TEXT("Body turn %d degrees %.4f"),Frame-48,
            FMath::RadiansToDegrees(PriorFrame.GetRotation().AngularDistance(G.Hide->GetComponentQuat())));
    const auto& Mantle=LoadScan(G.Anatomy)[0];
    const bool Lifting=&G==&Player&&Held&&G.Charge<=0&&G.Swing<=0;
    const V ToGrip=Lifting?Held->GetComponentTransform().TransformPosition(GripPatch)-P:V::ZeroVector;
    if(Lifting) {
        // The carried load keeps Recovery live. Give the shoulder its
        // actual bearing before posing the chest, without reapplying
        // the effort or direction of the last punch each frame.
        G.Strike=ToGrip.GetSafeNormal(1.e-6,F);
        G.Power=0.f;
    }
    const bool Bound=Counter.Turning()&&(&G==&Player|| &G==&Rival);
    const bool Guarding=!Bound&&!Lifting&&G.Parry>0&&G.Charge<=0&&G.Swing<=0&&G.Stun<=0;
    const bool Reaching=Guarding||Bound;
    G.Tendon->SetVisibility(Reaching||Lifting||G.Charge>0||G.Swing>0||G.Recovery>Dt);
    V Tip=P+G.Strike*R*(.65+Stretching*(G.FullReach()-.65));
    if(G.DrivingStroke()&&G.Connected) {
        V ContactAt=G.ContactPoint;
        double Unloading=0.;
        if(auto* Receiver=G.Receiver.Get()) {
            ContactAt=Receiver->GetComponentTransform().TransformPosition(G.ContactLocal);
            // The broad contact hull can project beyond the flesh after
            // an amputation. Seat the striking pad on the loaded surface,
            // including the shift of the surviving sole under recoil.
            const FCreature& Hit=Receiver==Scout.Body?Scout:Predator;
            if(Receiver==Hit.Body&&Hit.Hide&&!Hit.Pose.IsEmpty()) {
                const FTransform& ContactFrame=Hit.Hide->GetComponentTransform();
                const bool Seat=!Hit.Pose.IsValidIndex(G.StruckVertex);
                if(Seat&&!G.StrikeSeat.Knuckle.IsZero()) {
                    // A loaded triangle may have left with a severed
                    // leg. In that case select the living side below.
                    const auto& Data=LoadScan(Hit.Anatomy)[0];
                    bool Live=G.StrikeSeat.Surface.Get()==Hit.Hide&&G.StrikeSeat.Location().IsSet();
                    int AnchorVertex=0;
                    for(int i=0;Live&&i<3;++i) {
                        const int Vertex=G.StrikeSeat.Vertices[i];
                        const int Leg=Hit.Severed&&Hit.UsesPads()?CutRegion(Data,Vertex):INDEX_NONE;
                        Live=Leg<0||!(Hit.Severed&(1<<Leg));
                        if(G.StrikeSeat.Weight[i]>G.StrikeSeat.Weight[AnchorVertex]) AnchorVertex=i;
                    }
                    if(Live) G.StruckVertex=G.StrikeSeat.Vertices[AnchorVertex];
                    else G.StrikeSeat={};
                }
                if(Seat&&!Hit.Pose.IsValidIndex(G.StruckVertex)) {
                    const auto& Data=LoadScan(Hit.Anatomy)[0];
                    const V Probe=ContactFrame.InverseTransformPosition(ContactAt);
                    const V Scale=ContactFrame.GetScale3D();
                    double Distance=DBL_MAX;
                    for(int i=0;i<Hit.Pose.Num();i++) {
                        const int Leg=Hit.Severed&&Hit.UsesPads()?CutRegion(Data,i):INDEX_NONE;
                        if(Leg>=0&&(Hit.Severed&(1<<Leg))) continue;
                        const double Gap=((Hit.Pose[i]-Probe)*Scale).SizeSquared();
                        if(Gap<Distance) {Distance=Gap;G.StruckVertex=i;}
                    }
                }
                // Follow one piece of living skin throughout the stroke.
                // Re-selecting the nearest point jumps between folds.
                if(Hit.Pose.IsValidIndex(G.StruckVertex)) {
                    const V SkinPoint=ContactFrame.TransformPosition(Hit.Pose[G.StruckVertex]);
                    const double Reach=R*G.StrikePad(G.Power);
                    const V Direction=(SkinPoint-P).GetSafeNormal(1.e-6,G.Strike);
                    // Tip denotes the centre of the undeformed pad.
                    // Contract gathers the following rows toward the
                    // crown, so seating this centre any deeper would
                    // push the entire knot through the struck animal.
                    const V Loaded=SkinPoint-Direction*(Reach*.947);
                    if(Seat) UE_LOG(LogTemp,Display,TEXT("Strike seated on %s vertex %d at %.3f"),
                        *Hit.Anatomy,G.StruckVertex,Time);
                    // When a limb tears away, the nearest surviving
                    // vertex can be on the rim of the pad. Keep the
                    // swept centre for the shear and depth limits.
                    if(Seat&&G.StrikeSeat.Location().IsSet()) G.ImpactSeat=Loaded;
                    ContactAt=Loaded;
                }
            }
            // Skin and loose rubble both press the wrist back. Neither
            // can tow it. Limit forward travel to the yielding layer
            // of flesh and allow the pad to shear across the surface.
            const V Slip=ContactAt-G.ImpactSeat;
            const double Width=R*G.StrikePad(G.Power);
            const double Advance=FMath::Min(Slip|G.Strike,Width*FCreature::FFleshSeat::PadTravel*Crush);
            ContactAt=G.ImpactSeat+G.Strike*Advance+
                V::VectorPlaneProject(Slip,G.Strike).GetClampedToMaxSize(Width*.39);
            // The original sweep happened before Chaos advanced both
            // bodies. Seat the leading pad on the same living triangle
            // at presentation time. Preserve its finite reach and the
            // shoulder's approach as the target moves away.
            if(const auto Patch=G.StrikeSeat.Location()) {
                const V Aim=(*Patch-P).GetSafeNormal(1.e-6,G.Strike);
                const V Seat=*Patch-Aim*(Width*.91);
                // The wrist can use the unspent part of the outward
                // stroke while pressure still passes into the chest.
                // A faster receding surface separates at full reach.
                Unloading=LoadedReach(G,ContactAge);
                const double FollowTime=FMath::Max(Unloading,1.-FMath::SmoothStep(.012,.061,double(ContactAge)));
                const V Follow=(Seat-G.ImpactSeat).GetClampedToMaxSize(R*.82);
                ContactAt=FMath::Lerp(ContactAt,G.ImpactSeat+Follow,FollowTime);
            }
            G.ContactPoint=ContactAt;
        }
        // Contact transfers pressure, never tension. A retreating
        // receiver cannot pull the wrist farther than a missed blow.
        // A wall cannot pull the falling attacker after the knuckles
        // have stopped. Retain the shortest loaded reach. As pressure
        // passes its crest the flexors pull the elbow under the hand.
        const double Free=R*G.FullReach();
        if(G.Barb.Damage>0.f) {
            const V Seat=BarbSeat(G,G.Receiver.Get()==Scout.Body?Scout:Predator);
            const double Depth=R*G.StrikePad(G.Power)*FMath::SmoothStep(.0,.06,double(G.Barb.Age));
            Tip=P+(Seat-P+G.Strike*Depth).GetClampedToMaxSize(Free);
        } else if(G.FaceResistance>0.f) Tip=P+G.CheckedArm(ContactAt-P,Free,R,ContactAge,Unloading);
        else {
            const double Release=Checked?FMath::SmoothStep(.061,.163,ContactAge):Contact;
            Tip=P+FMath::Lerp((ContactAt-P).GetClampedToMaxSize(Free),G.Strike*(R*.99),.32*Release);
        }
        Stretching=FMath::Max(0.,(V::Dist(P,Tip)/R-.65)/(G.FullReach()-.65));
    }
    // Do not restart the limb from a flat disk when a new charge
    // begins while the previous blow is still returning. The original
    // wrist must finish its travel into the newly loading socket.
    const bool Outbound=G.DrivingStroke();
    // The wrist draws the same mass out of the mantle that a successful
    // counter can sever. Use the actual arrest point for short punches.
    V Meeting=V::ZeroVector,GuardNormal=V::ZeroVector;
    const double Raise=Guarding?G.GuardRaise(Tune.ParryTime,Dt):1.;
    if(!Lifting&&(Bound||Outbound||G.Charge>0.f||!G.Flexor.Active||!G.Flexor.Palm||(Guarding&&Raise>=1.)))
        G.Flexor.GripSpan=V::ZeroVector;
    // The wrist, pad and reach are built in core radii. The torso
    // measures volume in free radii. Convert each new draw once.
    // Previously drawn tissue in a held grip is already in torso units.
    const double WristScale=FMath::Min(1.,R/RestSize);
    const double WristVolume=WristScale*WristScale*WristScale;
    constexpr double SupplyRate=21.;
    const bool OpenGuard=Guarding&&!G.Flexor.GripSpan.IsNearlyZero();
    auto GuardSpan=[&]() {
        if(!OpenGuard) return G.Strike*R*(.13+.92*Raise);
        // A dropped load leaves an open hand already outside the
        // shoulder. Sweep its measured span to the same guard target,
        // without restarting at the breast or crossing the elbow.
        const V From=G.Flexor.GripSpan.GetSafeNormal();
        const FQuat Arc=FQuat::FindBetweenNormals(From,G.Strike);
        const V Aim=FQuat::Slerp(FQuat::Identity,Arc,Raise).RotateVector(From);
        return Aim*FMath::Lerp(G.Flexor.GripSpan.Size(),R*1.05,Raise);
    };
    if(Reaching) {
        // The guard must already be unfolding when the other hand
        // arrives. Missing the window sends that same palm back home.
        Meeting=Bound?CounterWrist():P+R*(F*(1.12+.91*Raise)+Up*(.24+.29*Raise));
        const V Along=(Meeting-P).GetSafeNormal(1.e-6,F);
        const double Sink=Bound?Counter.GripLoad:0.;
        Tip=Meeting-Along*R*(Guarding?.27: &G==&Player?.42-.087*Sink:.114-.047*Sink);
        G.RetractFrom=Tip-P;
        G.Strike=Along;
        if(OpenGuard) G.RetractFrom=G.Socket(Mantle.Rims[0])+GuardSpan()-P;
        G.Recovery=FCreature::ReturnTime;
        G.Flexor.Palm=1.;
        G.Flexor.PalmVelocity=Bound?(Predator.Body->GetPhysicsLinearVelocity()-Speed)*.48:V::ZeroVector;
        const double Span=FMath::SmoothStep(1.11,2.38,V::Dist(P,Meeting)/R);
        // Keep material in the shoulder until the hand has drawn
        // enough length to carry it. A short grip used to pay out
        // the volume of a fully extended club into a single joint.
        const double Supply=WristVolume*((Guarding|| &G==&Player?.069:.074+.022*G.Power)+Span*.092);
        const double Previous=G.ArmVolume/Mantle.RestVolume;
        G.Flexor.GripVolume=FMath::Lerp(Previous,Supply,1.-FMath::Exp(-SupplyRate*Dt));
    } else if(!Outbound) {
        // Loss of active tension delays the draw back into the chest.
        const float Tone=1.f-.28f*FMath::SmoothStep(.02f,.27f,G.Stun);
        // A stopped strike stores tension along the exposed muscle.
        // A released grip carries its own tangential velocity instead.
        const bool Arrested=G.Connected&&(G.Receiver.IsValid()||G.FaceResistance>0.f)&&G.Flexor.Palm<=0.;
        const double Taut=Arrested?FMath::SmoothStep(.92,3.35,G.RetractFrom.Size()/R):0.;
        // A miss starts back at full extension. A stopped strike can
        // still be braced for part of this step. Convert the released
        // fraction of its stroke clock to seconds at the actual drive.
        float WristDt=Dt;
        if(G.Swing>0.f) {
            if(!G.Connected) WristDt=FMath::Min(Dt,.16f-G.Swing);
            else if(Checked) {
                const float StrokeDelta=G.AdvanceStroke(Dt);
                const float FreeAge=FMath::Max(0.f,G.ContactTime-G.Swing-FCreature::ImpactDuration);
                if(FreeAge<StrokeDelta) WristDt*=FreeAge/StrokeDelta;
            }
        }
        // The same exposed mass that slowed the outgoing stroke takes
        // the elastic recoil. RecoverWrist squares this coefficient,
        // so the extra draw varies inversely with the striking mass.
        G.RecoverWrist(WristDt*Tone,Taut>0.?Tune.WristReturn*Taut*G.StrokeRate():0.);
    }
    const double DrawDistance=Lifting?ToGrip.Size()/R:
        (Outbound?V::Distance(P,Tip)/R:G.RetractFrom.Size()/R);
    const double Wind=FCreature::GatherFor(G.Charge);
    // Return the displaced volume in phase with the wrist. Applying
    // the reach limit after shortening held a full knot on a short arm.
    constexpr double Undrawn=.96;
    const double Payout=FMath::SmoothStep(Undrawn,3.16,DrawDistance)*(Lifting||Outbound?1.:G.Returning());
    // The muscle which was already drawn into the shoulder is
    // still there as the stroke begins. A short strike against a
    // window should bulk up at arrest, not empty on button release.
    const double Store=G.Flexor.Palm>0.||Lifting?0.:
        FMath::SmoothStep(.05,.85,double(G.Power))*(Outbound?1.:G.Returning());
    const double Loaded=WristVolume*(.019+.128*FMath::Max(Wind,Store));
    // Keep the paid-out muscle in the arm at release. The decreasing
    // payout already returns its volume to the chest as the elbow folds.
    if(!Lifting) G.Flexor.Palm=Outbound?0.:FMath::Min(G.Flexor.Palm,G.Returning());
    // A material point on the load and the centre of a gripping pad
    // are different positions. Retain the last measured volume across
    // this change of coordinates, including when a shield fractures.
    double Paid=Lifting?FMath::Lerp(Loaded,WristVolume*.184,Payout):
        G.Flexor.Palm>0.?FMath::Lerp(Loaded,G.Flexor.GripVolume,G.Flexor.Palm):
        FMath::Lerp(Loaded,WristVolume*G.StrikingFraction(),Payout);
    if(Lifting&&GripAge<PalmCloseSeconds&&G.Flexor.Palm>0.&&G.ArmVolume>0.) {
        // An open hand can catch a new load before the old reach
        // has folded away. Feed the extra tissue over the remaining
        // hand closure. Keep the existing support for a heavy load.
        const double PriorShare=G.ArmVolume/Mantle.RestVolume;
        if(Paid>PriorShare) {
            const double Left=PalmCloseSeconds-GripAge;
            const double Remaining=FMath::SmoothStep(.0,PalmCloseSeconds,Left)/FMath::SmoothStep(.0,PalmCloseSeconds,Left+Dt);
            const float Kg=Held->GetMass();
            const double Share=OneHandShare(Kg/(G.PhysicalMass()+Kg),R,Held->Bounds.SphereRadius);
            Paid-=Share*(Paid-PriorShare)*Remaining;
        }
    }
    if(Lifting&&GripAge>=PalmCloseSeconds&&!G.Flexor.GripSpan.IsNearlyZero()&&G.Pose.Num()==Mantle.P.Num()) {
        // The socket follows the turn. Only the span outside it can
        // take up more sleeve as a light grip comes round the breast.
        const double Exposed=V::Distance(G.Socket(Mantle.Rims[0]),P+ToGrip)/R;
        if(Undrawn+Exposed<DrawDistance) {
            const float Kg=Held->GetMass();
            const double Share=OneHandShare(Kg/(G.PhysicalMass()+Kg),R,Held->Bounds.SphereRadius);
            const double Capacity=FMath::Lerp(Loaded,WristVolume*.184,FMath::SmoothStep(Undrawn,3.16,Undrawn+Exposed));
            const double Need=FMath::Lerp(Paid,Capacity,Share);
            // Return excess at the guard's transfer rate. A lengthening
            // grip still draws its full share on the current step.
            if(G.Flexor.GripVolume>Need)
                Paid=FMath::Lerp(FMath::Min(Paid,G.Flexor.GripVolume),Need,1.-FMath::Exp(-SupplyRate*Dt));
            else Paid=Need;
        }
    }
    // Only the exposed share leaves the mantle during a sustained pin.
    // Let the sleeve keep asking for the full knot so it can fill as
    // soon as the wrist opens. A free outbound stroke pays in full.
    const double RequestedVolume=G.Tendon->IsVisible()?Mantle.RestVolume*Paid:0.;
    const bool PinnedKnot=G.Trapped&&G.Flexor.Active&&!Reaching&&!Lifting&&G.Flexor.Palm<=0.&&(!Outbound||G.Connected);
    G.ArmVolume=RequestedVolume*(PinnedKnot?1.-G.Flexor.KnotLoss:1.);
    G.Flexor.KnotLoss=0.;
    if(Outbound&&!Reaching&&!Lifting) G.RetractFrom=Tip-P;
    const double StartPose=FPlatformTime::Seconds();
    const double EarlierSkin=Cost.Surface;
    PoseMuscle(*this,G,Mantle,Tension,Dt,After,PriorFrame,LastPlants,Incoming,CoreTravel);
    G.WadeCourse.Reset();
    if(Stress) Cost.PoseBones+=FPlatformTime::Seconds()-StartPose-(Cost.Surface-EarlierSkin);
    if(MasonryRun&&Review&& &G==&Player&&G.UsesPads()&&Mantle.P.Num()==G.Pose.Num()) {
        // Use the two bind sections from LoadScan. The length and
        // transverse spread must come from the published surface,
        // independently of the solved two-link bone lengths.
        for(int k=2;k<4;++k) if(!(G.Severed&(1<<k))) {
            const int Bone=(k+1)*3;
            auto Section=[&](const TArray<V>& Mesh) {
                V C[2]{};
                double Weight[2]{};
                for(int i=0;i<Mesh.Num();++i) if(Mantle.Bones[i].R==Bone) {
                    const double Z=Mantle.P[i].Z;
                    const int j=Z<.74?0:1;
                    const double W=(255-Mantle.Weights[i].A)*FMath::Max(.0,1.-FMath::Square((Z-(j?.966:.511))/.112));
                    C[j]+=Mesh[i]*W;
                    Weight[j]+=W;
                }
                for(int j=0;j<2;++j) C[j]/=FMath::Max(1.,Weight[j]);
                const V Axis=(C[1]-C[0]).GetSafeNormal();
                double Sum=0.,Area=0.;
                V Mean=V::ZeroVector;
                for(int i=0;i<Mesh.Num();++i) if(Mantle.Bones[i].R==Bone) {
                    const double W=(255-Mantle.Weights[i].A)*FMath::Max(.0,1.-FMath::Square((Mantle.P[i].Z-.713)/.069));
                    Area+=W;
                    const V Transverse=V::VectorPlaneProject(Mesh[i]-C[0],Axis);
                    Mean+=Transverse*W;
                    Sum+=W*Transverse.SizeSquared();
                }
                Area=FMath::Max(1.,Area);
                return FVector2D(V::Distance(C[1],C[0]),FMath::Sqrt(FMath::Max(.0,Sum/Area-(Mean/Area).SizeSquared())));
            };
            const auto Bind=Section(Mantle.P),Drawn=Section(G.Pose);
            UE_LOG(LogTemp,Display,TEXT("Thigh shape %d leg %d span %.4f spread %.4f"),
                Frame-48,k,Drawn.X/FMath::Max(.001,Bind.X),Drawn.Y/FMath::Max(.001,Bind.Y));
        }
    }
    if(ControlRun&& &G==&Player&&G.UsesPads()&&!G.Pose.IsEmpty()) {
        const auto& SkinFrame=G.Hide->GetComponentTransform();
        double Low=DBL_MAX,High=-DBL_MAX;
        V CentreHip=V::ZeroVector;
        double BackZ[2]{},BackCount[2]{};
        int Samples=0;
        for(int i=0;i<G.Pose.Num();i++) {
            const auto Node=SkinFrame.TransformPosition(G.Pose[i]);
            Low=FMath::Min(Low,Node.Z);High=FMath::Max(High,Node.Z);
            const auto& Site=Mantle.P[i];
            if(FMath::Abs(Site.X)>=.42&&Site.Z>=1.17&&Mantle.Weights[i].A>=215) {
                const int SideId=int(Site.X<0.);
                BackZ[SideId]+=G.Pose[i].Z-G.Rest[i].Z;
                BackCount[SideId]++;
            }
            if(Mantle.P[i].X<-.31&&Mantle.P[i].Z>.83) {
                CentreHip+=Node;
                ++Samples;
            }
        }
        CentreHip/=FMath::Max(1,Samples);
        if(BackCount[0]&&BackCount[1])
            UE_LOG(LogTemp,Display,TEXT("Landing back %d bend %.4f front %.4f rear %.4f"),
                Frame-48,G.LandingBend,BackZ[0]/BackCount[0],BackZ[1]/BackCount[1]);
        UE_LOG(LogTemp,Display,TEXT("Tissue pose %d hip %.2f %.2f %.2f low %.2f high %.2f bend %.3f angle %.2f"),
            Frame-48,CentreHip.X,CentreHip.Y,CentreHip.Z,Low,High,G.LandingBend,SkinFrame.Rotator().Pitch);
    }
    // Compare the rendered sternum, pelvis and socket with the actual
    // vehicle hull. Lattice displacement alone includes motion the pose
    // and clearance solvers can remove before the frame reaches the GPU.
    if(CounterRun&& &G==&Rival&&Time-Counter.Released<.74&&G.UsesPads()) {
        for(int i=0;i<4;i++) {
            const auto& Ankle=G.Feet[i+6];
            const V Travel=Ankle-BeforeStep[i+6];
            UE_LOG(LogTemp,Display,TEXT("Recoil foot %.3f leg %d from %d held %d at %.1f %.1f %.1f delta %.1f %.1f step %.3f"),
                Time,i,int((PreviousStance>>(6+i))&1),int((G.SupportMask>>(6+i))&1),
                Ankle.X,Ankle.Y,Ankle.Z,Travel.Size2D(),Travel.Z,G.Pads[i].StepTime);
        }
        V Near=V::ZeroVector;
        double Distance=R*4.;
        Skin* ClosestPanel=nullptr;
        for(auto& Vehicle:Coachwork) {
            V Point;
            const double Gap=Vehicle.Key->GetClosestPointOnCollision(P,Point);
            if(Gap>.0&&Gap<Distance) {Distance=Gap;Near=Point;ClosestPanel=CastChecked<Skin>(Vehicle.Key);}
        }
        if(Distance<R*4.) {
            const V Out=(P-Near)/Distance;
            const auto& SkinFrame=G.Hide->GetComponentTransform();
            double Chest=0.,Pelvis=0.,Clearance=DBL_MAX,Belly=DBL_MAX;
            double Tread=0.;
            V ShoulderTip=V::ZeroVector;
            int FootCount=0;
            int UpperCount=0,LowerCount=0,LoadedChest=0;
            for(int i=0;i<G.Pose.Num();i++) {
                const auto& Rest=Mantle.P[i];
                const double Depth=(SkinFrame.TransformPosition(G.Pose[i])-Near)|Out;
                if(Rest.Z>.95) {
                    Chest+=Depth;
                    if(Depth<.081*R) ++LoadedChest;
                    if(Depth<Clearance) {
                        Clearance=Depth;
                        ShoulderTip=SkinFrame.TransformPosition(G.Pose[i]);
                    }
                    ++UpperCount;
                } else if(Rest.Z>.51) {
                    Pelvis+=Depth;
                    Belly=FMath::Min(Belly,Depth);
                    ++LowerCount;
                } else if(Rest.Z<.17) {
                    const int Leg=CutRegion(Mantle,i);
                    if(Leg>=0&&(G.Severed&(1<<Leg))) continue;
                    Tread+=Depth;
                    ++FootCount;
                }
            }
            // A convex panel bridges recesses. Check the leading fold
            // against the current visible triangles, too. This is an
            // upper bound on the shortest skin-to-panel distance.
            if(UpperCount&&Distance<1.38*R)
                UE_LOG(LogTemp,Display,TEXT("Shoulder panel %.3f surface %.2f cm plane %.2f cm loading %d of %d"),
                    Time,FCoachwork::SurfaceGap(ClosestPanel,ShoulderTip),Clearance,LoadedChest,UpperCount);
            UE_LOG(LogTemp,Display,TEXT("Surface arrest %.3f core %.1f chest %.1f nearest %.1f pelvis %.1f socket %.1f recoil %.1f belly %.1f feet %.1f planted %d"),
                Time,Distance,Chest/FMath::Max(1,UpperCount),Clearance,Pelvis/FMath::Max(1,LowerCount),
                (G.Socket(Mantle.Rims[0])-Near)|Out,G.Recoil|Out,Belly,Tread/FMath::Max(1,FootCount),int(G.SupportMask>>6));
        }
    }
    double Exposed=1.;
    if(Reaching) {
        if(Guarding) {
            // Different forms carry the shoulder at different heights
            // and depths. An unopposed guard extends from this socket.
            const V GuardRoot=G.Socket(Mantle.Rims[0]);
            // Present the palm to the first reachable point of the
            // opposing stroke, without extending or speeding up the arm.
            const double Effort=Predator.Swing>.16f&&!Predator.Connected?Predator.Power:Predator.Charge;
            if(&G==&Player&&Predator.Body&&Effort>=.38&&G.Deflects(Predator.Strike)) {
                const V ToRoot=GuardRoot-Predator.Pos();
                const double OnLine=ToRoot|Predator.Strike;
                const double ReachToPad=R*(.40+.92*Raise)+Predator.Radius()*FCreature::PadScale(Effort);
                const double ChordSq=FMath::Square(ReachToPad)-(ToRoot-Predator.Strike*OnLine).SizeSquared();
                if(ChordSq>0.) {
                    const double Entry=FMath::Max(.65*Predator.Radius(),OnLine-FMath::Sqrt(ChordSq));
                    const V Intercept=Predator.Pos()+Predator.Strike*Entry;
                    const V GuardAxis=(Intercept-GuardRoot).GetSafeNormal();
                    if(Entry<=OnLine&&Entry<=Predator.Radius()*FCreature::ReachScale(Effort)&&
                        (GuardAxis|G.Facing)>.54&&!Trace(GuardRoot,Intercept,.17*R,G.Body,Predator.Body).bBlockingHit)
                        G.Strike=GuardAxis;
                }
            }
            const V GuardArm=GuardSpan();
            Tip=GuardRoot+GuardArm;
            const double GuardReach=.27*R;
            Meeting=Tip+(OpenGuard?GuardArm.GetSafeNormal():G.Strike)*GuardReach;
            // A dropped load or the shelf behind it can already be
            // inside the guard arc. Stop the palm on the near side
            // and let the fingers spread on the same contact plane.
            const auto Stop=Trace(P,Meeting,GuardReach,G.Body,Predator.Body);
            if(Stop.IsValidBlockingHit()&&Stop.GetComponent()&&Stop.GetComponent()->IsPhysicsCollisionEnabled()) {
                GuardNormal=Stop.Normal;
                Meeting=Stop.ImpactPoint;
                // The round palm can meet a tray corner. A tangent
                // around that corner can lead a lower finger into the
                // next shelf. The rims share a support on the aisle side.
                const auto* Barrier=Parts.Find(Stop.GetComponent());
                if(Barrier&&Barrier->Finish==TEXT("display")) {
                    const auto& Rack=Stop.GetComponent()->GetComponentTransform();
                    const double Lip=TrayFront(*Barrier);
                    if(Rack.InverseTransformPosition(P).X>Lip&&Rack.InverseTransformPosition(Meeting).X>=Lip-.01)
                        GuardNormal=Rack.GetUnitAxis(EAxis::X);
                }
                const double Press=((Meeting-Tip)|GuardNormal)+GuardReach;
                Tip+=GuardNormal*FMath::Clamp(Press,.0,FMath::Max(.0,(GuardRoot-Tip)|GuardNormal));
            }
            G.RetractFrom=Tip-P;
        }
        Exposed=OpenGuard?1.:Raise;
        Stretching=FMath::Clamp(V::Distance(Tip,P)/(3.6*R),0.,1.);
    } else if(Outbound) {
        G.Recovery=FCreature::ReturnTime;
        // Release clears Charge. Carry the loaded wrist on the moving
        // socket until the free stroke takes over. A hit owns its seat.
        if(&G==&Rival&&!G.Connected&&Stretching<.60) {
            const V LoadedWrist=G.Socket(Mantle.Rims[0])+WindupOffset(*this,G,R,FCreature::GatherFor(G.Power));
            Tip=FMath::Lerp(LoadedWrist,Tip,FMath::SmoothStep(.0,.60,Stretching));
        }
    } else {
        const V Socket=G.Socket(Mantle.Rims[0]);
        const V Windup=Socket+WindupOffset(*this,G,R,Wind);
        const double Reach=G.Returning();
        const double Age=FCreature::ReturnTime-G.Recovery;
        const V Carry=G.Flexor.ReleaseArc(Age,R)*G.Flexor.Palm;
        const V Residual=P+G.RetractFrom+Carry-Windup;
        const double LoadRatio=FMath::Clamp(Residual.Size()/(R*3.1),0.,1.);
        // As the wrist returns, the extensor swings outside the
        // foreleg. The hand settles below the shoulder on the last
        // part of the arc, clearing the fold at the top of the back.
        // The elbow takes the outer arc. The returning knuckle passes
        // inside it as the forearm folds across the breast.
        const double CurlBack=G.Connected&&Checked?1.-G.Flexor.Palm:0.;
        const V Bend=Up*(.29*Reach-.265+.14*CurlBack)+(Up^G.Facing)*(.39-.69*CurlBack);
        Tip=Windup+Residual*Reach+Bend*(R*LoadRatio*FMath::Sin(PI*Reach));
        Stretching=LoadRatio*Reach;
        Exposed=G.ShoulderOpen();
    }
    if(!G.Tendon->IsVisible()) G.Flexor.Active=false;
    else if(!Lifting) {
        const double StartArm=FPlatformTime::Seconds();
        double Compression=Crush;
        if(&G==&Player&&GripRecoil>0.f&&G.Swing<=0) {
            // The load can split within the collision step. The wrist
            // keeps the transmitted velocity while the shoulder takes
            // it up. The held case already follows the actual block.
            const double Age=GuardSeconds-GripRecoil;
            const double Sink=GuardSink(GripRecoil);
            const V Recoil=(GuardImpulse*(Age*Sink*4.4)).GetClampedToMaxSize(R*.69);
            Tip+=Recoil;
            Compression=FMath::Max(Compression,Recoil.Size()/R);
            Stretching=FMath::Clamp(V::Distance(Tip,P)/(3.6*R),0.,1.);
        }
        Contract(*this,G,Mantle,RequestedVolume,Tip,Stretching,Bound?.12+.75*Counter.GripLoad:Compression,Exposed,Time,Reaching,Dt);
        if(CounterRun&& &G==&Rival) {
            const V Base=G.Socket(Mantle.Rims[0]);
            const V Elbow=G.Flexor.At(.5),Palm=G.Flexor.At(1.);
            UE_LOG(LogTemp,Display,TEXT("Arm length %.3f swing %.4f charge %.3f recovery %.3f drive %d hit %d face %.3f receiver %s free %.2f root %.2f reach %.2f upper %.2f lower %.2f plants %d"),
                Time,G.Swing,G.Charge,G.Recovery,int(Outbound),int(G.Connected),G.FaceResistance,*GetNameSafe(G.Receiver.Get()),
                G.RetractFrom.Size(),V::Dist(P,Tip),V::Dist(Base,Tip),V::Dist(Base,Elbow),V::Dist(Elbow,Palm),G.Plants.Num());
        }
        if(Stress) Cost.Arm+=FPlatformTime::Seconds()-StartArm;
        if(Guarding||(Bound&& &G==&Player))
            Grasp(G,Mantle,nullptr,Meeting,Raise*.23*(Guarding?R:double(Rival.Radius())),
                Bound?Counter.GripLoad:0.,Bound?&Rival:nullptr,Bound?LoadScan(Rival.Anatomy)[0].Rims[0].Num():0,GuardNormal);
        else Grasp(G,Mantle,nullptr,V::ZeroVector);
    }
    Intake(G,Dt);
    Stride(G,Dt);
    G.RefreshPlants(true);
    if(&G==&Player) {Drape();DrawTendril();}
    // The parting toe drives water behind the body. The last bearing
    // point still belongs to the old tread, even after the leg swings.
    if(HadPose&&Wet>.27&&G.UsesPads()&&!G.Curl&&!G.Squeeze) {
        for(const auto& Leg:LastPlants) if(!(G.SupportMask&(1<<Leg.Index))) {
            const V StrideVelocity=V::VectorPlaneProject((Speed+Incoming)*.5,Leg.Normal);
            WetStep(Leg,StrideVelocity,R,G.PhysicalMass(),true);
        }
    }
    // A swinging ankle can break the surface well before it reaches
    // solid ground. The planted tread below handles the final impact.
    if(HadPose&&!Bursts.IsEmpty()&&G.UsesPads()&&!G.Curl&&!G.Squeeze&&Dt>0.f) {
        for(auto& Stream:Bursts) Stream.WadingStep(*this,G,G.SupportMask^PreviousStance,BeforeStep,Dt);
        const double PadRadius=.19*R;
        for(int i=0;i<4;i++) {
            if((G.Severed&(1<<i))||(G.SupportMask&(1<<(6+i)))) continue;
            const V End=G.Feet[i+6];
            const V Travel=End-BeforeStep[i+6];
            if(Travel.SizeSquared()>FMath::Square(2.*R)) continue;
            for(auto& Stream:Bursts) {
                if(Travel.Z>0.) Stream.ShedFilm(BeforeStep[i+6],End,PadRadius,Dt);
                else if(Travel.Z<0.) Stream.RimEntry(End+Up*(.5*PadRadius),Travel/Dt,Dir(Travel),PadRadius,Dt);
            }
        }
    }
    for(const auto& Leg:G.Plants) if(HadPose&&!(PreviousStance&(1<<Leg.Index))) {
        // The rigid body can already be rebounding. Use the incident
        // motion of the pad and core before the contact solver stopped it.
        const V Toe=(G.Feet[Leg.Index]-BeforeStep[Leg.Index])/FMath::Max(.001f,Dt);
        const V StrikeSpeed=Flat(Speed)*.63+Flat(Toe).GetClampedToMaxSize(910.)*.37+
            Up*FMath::Max(-1070.,FMath::Min3(Toe.Z,Incoming.Z,Speed.Z));
        for(auto& Stream:Bursts) Stream.Footprint(Leg.Point,StrikeSpeed,R*(Stilt?.19:.29)*(1.+.48*Wade));
        WetStep(Leg,StrikeSpeed,R,G.PhysicalMass());
    }
    if(HadPose&&(G.SupportMask&~PreviousStance)&&Time>=G.NextStep&&Speed.Size2D()>85&&!G.Plants.IsEmpty()) {
        auto& Plant=G.Plants.Last();
        Footfall(Plant.Point,Plant.Floor.Get(),false,FMath::Clamp(G.Mass/110.f,.22f,1.41f));
        G.NextStep=Time+.126f;
    }
    Tear(G,Dt);
}

// Keep the full stroke outside the obstructing surface. The normal
// part leaves the cut just clear. Turn the remaining travel along the
// plane until the entire piece can pass, including the opposite flank.
static bool PeelCut(const FStreet& Street,const FCreature& G,V& Centre,double Width,
                    const FHitResult& Stop,double Distance,V Ray,V Aim)
{
    const V From=G.Pos(),Plane=Stop.ImpactNormal;
    const double Reach=FMath::Clamp(((From-Stop.Location)|Plane)-2.,0.,Distance);
    const double Side=FMath::Sqrt(Distance*Distance-Reach*Reach);
    double Best=-DBL_MAX;
    for(double Yaw:{0.,-37.,37.,-73.,73.,-114.,114.,180.}) {
        const V Slip=Aim.RotateAngleAxis(Yaw,Plane);
        const V AtEdge=From-Plane*Reach+Slip*Side;
        if(Street.Trace(From,AtEdge,Width,G.Body).bBlockingHit) continue;
        const double Score=((AtEdge-From)|Ray)+.13*Distance*(Slip|Aim);
        if(Score<=Best) continue;
        Centre=AtEdge;
        Best=Score;
    }
    return Best>-DBL_MAX;
}

// A deliberate release can wait for room. Only spend the mass after
// the full rest shape has a swept path out of the donor.
static bool CutLane(FStreet& Street,const FCreature& G,FPart& Cut,double Offset)
{
    const V From=G.Pos();
    const double Distance=G.Radius()+Offset;
    Cut.Center=From+G.Facing*Distance;
    double Radius2=0.;
    const V Span=Cut.MorselScale();
    for(const V& Point:Street.LoadScan(TEXT("morsel"))[0].P)
        Radius2=FMath::Max(Radius2,(Point*Span).SizeSquared());
    const double Width=FMath::Sqrt(Radius2)+.25;
    const auto Stop=Street.Trace(From,Cut.Center,Width,G.Body);
    if(!Stop.bBlockingHit) return true;
    if(Stop.bStartPenetrating) return false;
    V Tangent=V::VectorPlaneProject(Up+G.Facing,Stop.ImpactNormal).GetSafeNormal();
    if(Tangent.IsNearlyZero()) Tangent=(Stop.ImpactNormal^G.Facing).GetSafeNormal();
    return PeelCut(Street,G,Cut.Center,Width,Stop,Distance,G.Facing,Tangent);
}

// Only the change from carried velocity to launch velocity pushes
// back on the donor. Transfer it over the same stroke as a held load.
static void LaunchCut(FStreet& Street,FCreature& G,FPart& Cut,float Cost,V Velocity,double Spin)
{
    const V Change=Velocity-G.Body->GetPhysicsLinearVelocity();
    Cut.Food=G.Cut(Cost);
    Street.Add(Cut,Velocity,Street.Random.VRand()*Spin);
    G.LoadImpact(-Change*(Cut.Food/G.PhysicalMass()));
    G.Tissue.Strike(V(.81,0,.98),V::ForwardVector,-18.);
    Street.Sound(TEXT("rip1"),G.Pos(),.66f);
    Street.Dirty=true;
}

void FStreet::Hurt(FCreature& G,float Amount,V Push,TOptional<V> At,bool Solved)
{
    if(G.Mass<=0||G.Stun>.24||G.WoundDelay>0.f) return;
    Amount*=Tune.Damage;
    if(G.Braced&&G.Energy>=12) {
        G.Energy-=12;Amount*=.37f;Push*=.39;
    }
    const float PreviousStun=G.Stun;
    // A small wound can open without arresting a moving body. Keep
    // the same interval between wounds, including during a charge.
    const bool StopsBody=!Solved||Amount>=Tune.SeverKg||
        Push.Size()>=FCreature::CoreStopSpeed(G.Plants.IsEmpty());
    if(StopsBody) {
        G.Capture=0;G.Feed=0; G.Charge=0; G.Swing=0;
        G.BluntDrive=V::ZeroVector;
    }
    // A flinch pauses charging without discarding the work already
    // stored. A solved partial cut shortens this beat below.
    G.Stun=.33f;
    G.Load=FMath::Max(G.Load,float(FMath::Min(.88,Push.Size()*.00058)));
    if(Review||ControlRun) UE_LOG(LogTemp,Display,TEXT("Wound %.3f push %s solved %d load %.1f"),Time,*Push.ToCompactString(),Solved,Amount);
    const V Change=Push*.49;
    if(!Solved) G.LoadImpact(Change);
    if(&G==&Rival&&Stake.Graft>0&&(Amount>=20||G.Mass-Amount<=Stake.Graft+8||
        (At.IsSet()&&Graft&&V::Dist(At.GetValue(),Graft->GetComponentLocation())<G.Radius()*.59)))
        Amount=FMath::Max(0.f,Amount-ShedGraft(Push));
    float LostMass=G.Cut(Amount);
    if(LostMass>0) {
        // A physics hit arrives after the body moved but before Animate
        // has published its new frame. Carry the last visible pose with
        // the core, preserving the muscle's orientation and local shift.
        FTransform SkinAtHit=G.Hide->GetComponentTransform();
        SkinAtHit.AddToTranslation(G.Pos()-G.Previous);
        V Local=SkinAtHit.InverseTransformVectorNoScale(-Push.GetSafeNormal());
        const V Mid(0,0,1.02);
        V ToHit=At.IsSet()?SkinAtHit.InverseTransformPosition(At.GetValue())-Mid:Local;
        const bool KnownSite=At.IsSet()&&ToHit.SizeSquared()>=.07;
        if(!KnownSite) ToHit=Local;
        G.CompressionAxis=Local;
        G.ContactPatch=Mid+ToHit.GetSafeNormal()*.94;
        // A sweep meets the physics hull. Project that point onto the
        // live pose and take the matching unposed vertex for the injury.
        int32 PatchVertex=INDEX_NONE;
        if(At.IsSet()&&!G.Pose.IsEmpty()) {
            double Best=DBL_MAX;
            const auto& Data=LoadScan(G.Anatomy)[0];
            for(int i=0;i<G.Pose.Num();i++) {
                double Dist=V::DistSquared(G.Pose[i],Mid+ToHit);
                if(Dist<Best) {Best=Dist;G.ContactPatch=Data.P[i];PatchVertex=i;}
            }
        }
        G.Compression=0;
        // A body stopped by Chaos has already lost the normal
        // velocity. The loose tissue retains some of that velocity
        // until it meets the actual surface in the clearance solve.
        // A direct blow accelerates an initially stationary patch in
        // the opposite direction, into the animal.
        // The lattice stores radii per second. Feed the same velocity
        // change as the muscle, in the wounded body's units.
        // A cut releases stored tension even at low speed. Combine
        // that opening energy with the impact instead of discarding
        // the smaller of the two when a limb tears free.
        constexpr double OpeningRate=3.;
        const double Pulse=FMath::Sqrt(FMath::Square(Change.Size()/G.FreeRadius())+OpeningRate*OpeningRate);
        const double Rate=Solved?-.46*Push.Size()/G.FreeRadius():FMath::Min(Pulse,22.);
        G.Tissue.Strike(G.ContactPatch,Local,Rate);
        FPart Lump; Lump.Kind=FPart::Meat; Lump.Finish=TEXT("cut"); Lump.Food=LostMass*.75;
        Lump.Size=V(1,.83,.72)*(23+Lump.Food*1.37);
        if(LostMass>=Tune.SeverKg&&G.UsesPads()) {
            const auto& D=LoadScan(G.Anatomy)[0];
            // A vertical arrest can land on either heel. Use the same
            // material boundary as the detached mesh for a direct hit.
            const int StruckLeg=PatchVertex!=INDEX_NONE?CutRegion(D,PatchVertex):INDEX_NONE;
            int ClosestLeg=StruckLeg;
            if(ClosestLeg<0) {
                // An oblique impact crosses the chest. Follow its material
                // site even above a missing leg. Only an unlocated blow
                // selects the nearest intact support by force direction.
                const bool Located=KnownSite&&PatchVertex!=INDEX_NONE;
                double Closest=DBL_MAX;
                for(int i=0;i<4;i++) if(Located||!(G.Severed&(1<<i))) {
                    const double Gap=V::DistSquared2D(D.Pads[i],Located?G.ContactPatch:Local);
                    if(Gap<Closest) {ClosestLeg=i;Closest=Gap;}
                }
            }
            if(ClosestLeg>=0&&ClosestLeg<4&&!(G.Severed&(1<<ClosestLeg))) Lump.Leg=ClosestLeg;
            // Charge the actual detached mass to this wound. A small
            // attacker can tear a piece away from a much heavier foe
            // without taking an entire load-bearing leg along with it.
            if(Lump.Leg>=0&&Lump.Food<D.LegShare[Lump.Leg]*(G.Mass+LostMass)) Lump.Leg=INDEX_NONE;
            if(Lump.Leg>=0) {
                if(CoverRun&& &G==&Player) {
                    const V WoundSeat=G.Pose.IsValidIndex(PatchVertex)?
                        SkinAtHit.TransformPosition(G.Pose[PatchVertex]):G.Pos();
                    UE_LOG(LogTemp,Display,TEXT("Split seat %d leg %d direct %d vertex %d patch %s pushAxis %s seat %s impact %s"),
                        Frame-48,Lump.Leg,StruckLeg,PatchVertex,*G.ContactPatch.ToCompactString(),*Local.ToCompactString(),
                        *WoundSeat.ToCompactString(),At.IsSet()?*At.GetValue().ToCompactString():TEXT("none"));
                }
                G.Severed|=1<<Lump.Leg;
                // Losing a support tips the body in proportion to the
                // load it carried. In flight there is no ground force
                // to lose. Let the moving hip and shoulder take the hit.
                if(const auto* Sole=G.Plants.FindByPredicate([&](const FCreature::FPlant& Foot) {
                    return Foot.Index==6+Lump.Leg;
                })) {
                    const double Weight=G.Support(*Sole,G.Body->GetPhysicsLinearVelocity());
                    const double LostLoad=FMath::SmoothStep(0.,double(Tune.Gravity)*.75,Weight);
                    G.LeanRate+=Dir(D.Pads[Lump.Leg])*(12.7*LostLoad);
                }
                G.Stun=.49f;
                G.Buckle=1;
                G.Load=1;
                G.RecoilRate-=Up*G.Radius()*1.19;
                Lump.Finish=G.Anatomy;
                // The reference skin carries the resting volume. A
                // compressed core used to shrink the detached leg at
                // release. Keep its actual dimensions and orientation
                // and let the angular impulse turn it after contact.
                FBox Bounds(ForceInit),Posed(ForceInit);
                for(int j=0;j<D.P.Num();++j) if(CutRegion(D,j)==Lump.Leg) {
                    Bounds+=D.P[j];
                    Posed+=G.Pose.IsValidIndex(j)?G.SocketVertex(j):D.P[j];
                }
                Lump.Angle=SkinAtHit.Rotator();
                Lump.Size=V(Bounds.GetSize().GetMax()*SkinAtHit.GetScale3D().X);
                Lump.Center=SkinAtHit.TransformPosition(Posed.GetCenter());
                UE_LOG(LogTemp,Display,TEXT("Separated leg %d from %s"),Lump.Leg,*G.Anatomy);
            }
        }
        if(&G==&Player) ReportInjury(Lump.Leg,LostMass);
        // The scar belongs to the material point. Its loose piece leaves
        // from the displaced surface, which can be a whole stride away.
        const bool Partial=Lump.Leg<0&&PatchVertex!=INDEX_NONE;
        const V OpenFace=SkinAtHit.TransformPosition(Partial?G.SocketVertex(PatchVertex):G.ContactPatch);
        const V Normal=(OpenFace-G.Pos()).GetSafeNormal();
        const double Width=Lump.Size.GetMax()*.5+1.;
        if(Lump.Leg>=0) G.Wounds.Add({G.ContactPatch,1.f});
        else {
            G.Wounds.Add(FCreature::FWound::Partial(G.ContactPatch,LostMass,G.Mass+LostMass,
                LoadScan(G.Anatomy)[0].RestVolume));
            if(Solved) {
                // A light fragment can cut the skin without stopping
                // the whole stride. Retain the same exclusion between
                // wounds even when the planted body recovers sooner.
                const double Arrest=Push.Size()/FCreature::CoreStopSpeed(G.Plants.IsEmpty());
                const double Severity=FMath::Clamp(Arrest,double(G.Wounds.Last().Width),1.);
                G.WoundDelay=G.Stun-.24f;
                G.Stun=FMath::Max(PreviousStun,FMath::Lerp(G.WoundDelay,G.Stun,float(Severity)));
            }
            Lump.Center=Partial?OpenFace+Normal*Width:G.Pos()+Normal*(G.Radius()+32)+Up*14;
            Lump.Angle=Normal.Rotation();
        }
        const V Tangent=V::VectorPlaneProject(Push,Normal);
        // A cut against a hard surface has to peel out sideways.
        // Placing the piece inside the bumper let depenetration launch
        // it over the shoulder. Sweep the entire path from the wound.
        const V CutOrigin=Lump.Center;
        V Depart=Normal*161+Tangent*.32+Up*147+G.Body->GetPhysicsLinearVelocity()*.34;
        {
            const V From=G.Pos();
            const double Distance=FMath::Max(V::Distance(From,Lump.Center),G.Radius()+Width+1.);
            const V Ray=(Lump.Center-From).GetSafeNormal(1.e-6,Normal);
            Lump.Center=From+Ray*Distance;
            const auto Stop=Trace(From,Lump.Center,Width,G.Body);
            if(Stop.bBlockingHit) {
                const V Plane=Stop.ImpactNormal;
                V TangentU,TangentV;
                Plane.FindBestAxisVectors(TangentU,TangentV);
                const V Slide=V::VectorPlaneProject(Ray+Depart*.002,Plane).GetSafeNormal(1.e-6,TangentU);
                const V Aim=Partial?V::VectorPlaneProject(Ray,Plane).GetSafeNormal(1.e-6,Slide):Slide;
                const bool ClearExit=PeelCut(*this,G,Lump.Center,Width,Stop,Distance,Ray,Aim);
                if(ClearExit) {
                    Depart-=Plane*FMath::Min(0.,Depart|Plane);
                    Depart+=V::VectorPlaneProject(Lump.Center-From,Plane).GetSafeNormal()*93.;
                }
                if(CounterRun) UE_LOG(LogTemp,Display,TEXT("Tissue exit %.3f radius %.1f blocked %.1f clear %d velocity %s"),
                    Time,Width,Distance-Stop.Distance,int(ClearExit),*Depart.ToCompactString());
            }
        }
        G.Torn=Add(Lump,Depart,Random.VRand()*7);
        if(Lump.Leg>=0) {
            V Fold=Up^Dir(Lump.Center-G.Pos());
            G.Torn->AddAngularImpulseInRadians(Fold*4.2,NAME_None,true);
        }
        G.TearTime=G.TensionPeak=0;
        G.CutCenter=INDEX_NONE;
        G.TearAt=G.ContactPatch;
        if(Lump.Leg>=0) BindWound(G,Lump.Leg,CutOrigin);
        else {
            G.TearLinks.Reset();
            // A bite has a real root but no matching severed limb mesh.
            if(Partial) G.TearLinks.Add({PatchVertex,INDEX_NONE});
        }
        Splatter(Partial?OpenFace:SkinAtHit.TransformPosition(G.TearAt),Push);
    }
    Sound(TEXT("rip1"),G.Pos()); Shake=.21f;Dirty=true;
}

// The outer portion of a loaded tendon can take a counterstrike before
// the knuckles reach the body. Compare the same swept segment with the
// length still exposed beyond the other organism's protected core.
static bool CutAcross(FCreature& Other,V From,V To,double Radius,const FHitResult& Obstacle,V& At)
{
    if(Other.Swing<=0||Other.Connected||Other.Power<.42||Other.Mass<=8) return false;
    if(!Other.DrivingStroke()) {
        // A missed wrist reels under its own load. The swing clock
        // still sets the counter window, but no longer sets its length.
        if(!Other.Flexor.Active||!Other.Tendon||!Other.Tendon->IsVisible()) return false;
        const double R=Other.Radius();
        const V Core=Other.Pos(),Shift=Core-Other.Tendon->GetComponentLocation();
        V Start=Other.Flexor.P[FTendon::Segments]+Shift;
        if(V::DistSquared(Core,Start)<FMath::Square(R*1.87)) return false;
        double First=Obstacle.bBlockingHit?FMath::Square(double(Obstacle.Distance)):DBL_MAX;
        bool Cut=false;
        for(int i=FTendon::Segments-1;i>=0;--i) {
            const V End=Other.Flexor.P[i]+Shift;
            V Pad,Touch;
            FMath::SegmentDistToSegmentSafe(From,To,Start,End,Pad,Touch);
            Start=End;
            const double Depth=V::DistSquared(From,Pad);
            if(Depth>First||V::DistSquared(Core,Touch)<FMath::Square(R*1.28)||
                V::DistSquared(Pad,Touch)>=FMath::Square(Radius+R*.21)) continue;
            First=Depth;At=Touch;Cut=true;
        }
        return Cut;
    }
    const double Stretch=Other.ExtensionAt(Other.Swing);
    double Length=Other.Radius()*(.65+Stretch*(Other.FullReach()-.65));
    if(Length<Other.Radius()*1.87) return false;
    V A=Other.Pos()+Other.Strike*Other.Radius()*1.28;
    V B=Other.Pos()+Other.Strike*Length;
    V Strike;
    FMath::SegmentDistToSegmentSafe(From,To,A,B,Strike,At);
    if(Obstacle.bBlockingHit&&V::DistSquared(From,Strike)>FMath::Square(Obstacle.Distance)) return false;
    return V::Dist(Strike,At)<Radius+Other.Radius()*.21;
}

// Sweep a heavy pad across the published distal forearm of a real miss.
// Test the same path behind a stop, past the tip and after the arm unlocks.
bool CheckOpenReturn(FCreature& Other,int Pitch,int Hz)
{
    const double R=Other.Radius();
    const auto& Rows=Other.Tendon->GetProcMeshSection(0)->ProcVertexBuffer;
    V Cuff=V::ZeroVector;
    constexpr int Row=FSkinStrip::Forearm*3/4;
    for(int j=0;j<Pitch;++j) Cuff+=Rows[Row*Pitch+j].Position;
    Cuff/=Pitch;
    const V Out=Cuff.GetSafeNormal(),Across=(Up^Out).GetSafeNormal();
    const V Centre=Other.Pos()+Cuff;
    const double Pad=R*FCreature::PadScale(.73);
    auto StrikeAt=[&](V Point,const FHitResult& Stop) {
        V At;
        return CutAcross(Other,Point-Across*(1.55*R),Point+Across*(1.55*R),Pad,Stop,At);
    };
    const bool Hit=StrikeAt(Centre,{});
    FHitResult Before;
    Before.bBlockingHit=true;
    Before.Distance=.08*R;
    const bool Behind=StrikeAt(Centre,Before);
    const bool Wide=StrikeAt(Other.Pos()+Out*R*(Other.FullReach()+1.),{});
    const bool Checked=[&] {
        TGuardValue<bool> Paid(Other.Connected,true);
        return StrikeAt(Centre,{});
    }();
    TGuardValue<float> Window(Other.Swing,0.f);
    const bool Late=StrikeAt(Centre,{});
    UE_LOG(LogTemp,Display,TEXT("Return cut %d Hz exposed %.3f hit %d blocked %d wide %d checked %d late %d"),
        Hz,Cuff.Size()/R,int(Hit),int(Behind),int(Wide),int(Checked),int(Late));
    return Cuff.Size()>R*1.87&&!Across.IsZero()&&Hit&&!Behind&&!Wide&&!Checked&&!Late;
}

void FStreet::CutAttack(FCreature& G,V Contact,V Kick)
{
    const float Loss=G.Cut(G.StrikingMass());
    if(Loss<=0) return;
    V Axis=G.Strike;
    G.Charge=G.Swing=G.Recovery=0;G.Cool=.38f;G.Stun=.26f;
    G.Connected=false;
    V Out=G.Hide->GetComponentTransform().InverseTransformVectorNoScale(Axis);
    G.TearAt=V(0,0,.98)+Out*.77;G.TearTime=G.TensionPeak=0;G.CutCenter=INDEX_NONE;
    G.TearLinks.Reset();
    G.Tissue.Strike(G.TearAt,Out,11.);
    G.Wounds.Add({G.TearAt,1.f});
    G.RecoilRate-=Axis*594;
    G.Body->AddImpulse(-Axis*173,NAME_None,true);
    FPart Tip;
    Tip.Kind=FPart::Meat;Tip.Finish=TEXT("cut");Tip.Angle=Axis.Rotation();
    Tip.Food=Loss*.75f;
    Tip.Center=Contact;
    Tip.Size=V(1,.65,.52)*FMath::Pow(Loss*19000.,1./3.);
    G.Torn=Add(Tip,Kick*.41+Up*131,Random.VRand()*9);
    Splatter(Contact,Kick);Sound(TEXT("rip2"),Contact);
    UE_LOG(LogTemp,Display,TEXT("Strike severed at %s"),*Contact.ToCompactString());
    Dirty=true;
}

// A sweep against the animal's simple collider is only a candidate.
// Advance the palm against the separating plane through each closest
// point. This also catches a small animal between two rendered poses.
static bool TouchPrey(FHitResult& Hit,V From,V To,double Radius,FCreature::FFleshSeat& Seat)
{
    auto* Body=Hit.GetComponent();
    if(!Body||!Body->GetNumChildrenComponents()) return false;
    auto* Coat=Cast<Skin>(Body->GetChildComponent(0));
    const auto* Mesh=Coat?Coat->GetProcMeshSection(0):nullptr;
    if(!Mesh) return false;
    const auto& Frame=Coat->GetComponentTransform();
    const auto& Tri=Mesh->ProcIndexBuffer;
    TArray<V> SkinPoints;
    SkinPoints.Reserve(Mesh->ProcVertexBuffer.Num());
    for(const auto& Vertex:Mesh->ProcVertexBuffer)
        SkinPoints.Add(Frame.TransformPosition(Vertex.Position));
    const V Travel=To-From;
    double First=DBL_MAX;
    for(int i=0;i<Tri.Num()&&First>0.;i+=3) {
        const V A=SkinPoints[Tri[i]],B=SkinPoints[Tri[i+1]],C=SkinPoints[Tri[i+2]];
        if(((B-A)^(C-A)).SizeSquared()<1.e-12) continue;
        double T=0.;
        for(int Iteration=0;Iteration<10&&T<=1.&&T<First;++Iteration) {
            const V Palm=From+Travel*T;
            const V Surface=FMath::ClosestPointOnTriangleToPoint(Palm,A,B,C);
            const V Delta=Palm-Surface;
            const double Gap=Delta.Size()-Radius;
            const V Out=Delta.GetSafeNormal(1.e-10,Hit.ImpactNormal);
            if(Gap<=.01) {
                Hit.Location=Palm;
                Hit.ImpactPoint=Surface;
                Hit.Normal=Hit.ImpactNormal=Out;
                Seat.Bind(Coat,0,i,FMath::ComputeBaryCentric2D(Surface,A,B,C));
                First=T;
                break;
            }
            const double Closing=-(Travel|Out);
            if(Closing<=0.) break;
            T+=Gap/Closing;
        }
    }
    if(First>1.) return false;
    Hit.Time=float(First);
    Hit.Distance=First*Travel.Size();
    Hit.bStartPenetrating=First==0.;
    return true;
}

// A free shard can graze the compressible rim without arresting the
// knuckles. Prove the whole centre path against that shard, even when
// this frame's short sweep only sees its leading corner.
static bool ClearsKnuckles(UPrimitiveComponent& Piece,V From,V To,double Radius)
{
    FHitResult Core;
    const double Width=Radius*(1.-FCreature::FFleshSeat::PadTravel);
    return !Piece.SweepComponent(Core,From,To,FQuat::Identity,FCollisionShape::MakeSphere(Width),false);
}

// Aim and release must agree on what stops the hand. The preview
// only reads the scene. The live stroke pays the first brush below.
static FHitResult PalmSweep(const FStreet& S,const FCreature& G,V From,V To,double Effort,
                            double Radius,FHitResult* Brush,UPrimitiveComponent* Evading=nullptr)
{
    auto H=S.Trace(From,To,Radius,G.Body,Brush?nullptr:S.Held,Evading);
    auto* Chip=H.GetComponent();
    const auto* Piece=S.Parts.Find(Chip);
    if(!Piece||Piece->Kind!=FPart::Loose||!Piece->Glazing()||Chip==S.Held||!Chip->IsSimulatingPhysics()||
       Chip->GetMass()>=G.Mass*FCreature::StrikingFraction(Effort)*G.WeightScale||
       !ClearsKnuckles(*Chip,From,Brush?G.StrokePoint(Effort,1.):To,Radius)) return H;
    if(Brush) *Brush=H;
    return S.Trace(From,To,Radius,G.Body,Chip,Evading);
}

// The sweep reports a distance fraction. Invert the outgoing stroke
// to get a contact time independent of the frame step.
static double OutwardPhase(double Extension)
{
    double Early=.16,Late=.32;
    for(int i=0;i<16;++i) {
        const double Mid=.5*(Early+Late);
        if(FCreature::ExtensionAt(Mid)>Extension) Early=Mid;
        else Late=Mid;
    }
    return (.32-.5*(Early+Late))/.16;
}

static bool BracedRise(const FCreature& G,V Speed)
{
    return !G.Trapped&&!G.Curl&&!G.Squeeze&&!G.Preload&&
        G.Plants.ContainsByPredicate([&](const FCreature::FPlant& Foot){return G.Support(Foot,Speed)>0.;});
}

FHitResult StreetLens::StrikeHit(const FStreet& S)
{
    const auto& P=S.Player;
    // Once the wrist leaves the shoulder the charge is spent. Follow
    // the remaining pad sweep, even after the player turns to look away.
    const bool Released=P.Charge<=0.f&&!P.Connected&&P.DrivingStroke();
    const float Effort=Released?P.Power:P.Charge;
    const V From=P.StrokePoint(Effort,Released?P.ExtensionAt(P.Swing):0.);
    const double Radius=P.Radius()*P.StrikePad(Effort);
    const auto Hit=PalmSweep(S,P,From,P.StrokePoint(Effort,1.),Effort,Radius,nullptr);
    if(P.Charge<=0.f||P.Strike.Z<=0.||S.Held||S.BurialClip>0.||S.Targeting()||!Hit.IsValidBlockingHit()) return Hit;
    auto Wall=[&](const FHitResult& Stop) {
        const auto* Block=S.Parts.Find(Stop.GetComponent());
        return Block&&Block->Kind==FPart::Wall&&!Stop.GetComponent()->IsSimulatingPhysics();
    };
    if(!Wall(Hit)) return Hit;
    const V Speed=P.Body->GetPhysicsLinearVelocity();
    const double Out=.16/P.StrokeRate(P.Charge);
    // At rest, the lunge is immediate in plan but the feet supply
    // StrikeLiftLeft over the outward stroke. Do not extrapolate a
    // moving stance beyond StrikePoint's face tolerance.
    if(Speed.SizeSquared()*Out*Out>.05*.05||!BracedRise(P,Speed)) return Hit;
    const double Phase=OutwardPhase(Hit.Time);
    V Travel=P.Strike*(P.LungeSpeed(P.Charge)*Out*Phase);
    Travel.Z*=.5*Phase;
    const auto Raised=PalmSweep(S,P,From,V(Hit.Location)+Travel,P.Charge,Radius,nullptr);
    // A neighbouring course can take the punch. Never transfer the
    // mark through a lip or round a corner to another face.
    if(!Raised.IsValidBlockingHit()||!Wall(Raised)||!Raised.ImpactNormal.Equals(Hit.ImpactNormal,.001)||
       FMath::Abs((Raised.ImpactPoint-Hit.ImpactPoint)|Hit.ImpactNormal)>.05) return Hit;
    return Raised;
}

const TCHAR* StreetLens::GlassOrder(const FStreet& S)
{
    const auto& P=S.Player;
    // At rest the shoulder unloads before the player leaves the glass.
    // Check the present chest contact independently of the camera.
    const V From=P.Pos(),Push=P.Facing.GetSafeNormal2D();
    const auto Stop=S.Trace(From,From+Push*(P.Radius()+2.),0.,P.Body);
    const auto* Pane=S.Parts.Find(Stop.GetComponent());
    if(!Stop.IsValidBlockingHit()||!Pane||Pane->Kind!=FPart::Wall||!Pane->Glazing()) return nullptr;
    const float Effort=P.ChargeLimit();
    const V Aim=S.WindupDirection(P,Effort,nullptr);
    const auto First=PalmSweep(S,P,P.StrokePoint(Effort,0.,Aim),P.StrokePoint(Effort,1.,Aim),Effort,
        P.Radius()*P.StrikePad(Effort),nullptr);
    return First.GetComponent()==Stop.GetComponent()?TEXT("GLASS    /    HOLD J AND RELEASE TO STRIKE"):
        TEXT("GLASS    /    AIM AT A CLEAR PART OF THE WINDOW");
}

static void SkimShard(FCreature& G,const FHitResult& H,double Radius,double Drive)
{
    auto* Piece=H.GetComponent();
    const V Into=-H.Normal;
    const V Touch=H.bStartPenetrating?H.Location+Into*(Radius-H.PenetrationDepth):V(H.ImpactPoint);
    const V Relative=G.Body->GetPhysicsLinearVelocity()-Piece->GetPhysicsLinearVelocityAtPoint(Touch);
    const double Closing=(G.Strike*Drive+Relative)|Into;
    if(Closing<=0.) return;
    const double Hand=G.StrikingMass()*G.WeightScale;
    const double Load=FStreet::PointMass(Piece->BodyInstance,Touch,Into);
    const V Impulse=Into*(Closing*Load*Hand/(Load+Hand));
    Piece->AddImpulseAtLocation(Impulse,Touch);
    G.LoadImpact(-Impulse/G.PhysicalMass());
}

// Hurt can reject a second blow or brace against part of it. Return
// only the new load, using the masses before the wound sheds tissue.
static V PairedHurt(FStreet& Street,FCreature& Receiver,FCreature& Striker,float Amount,V Push,V At)
{
    const V Before=Receiver.ImpulseLeft;
    const double Mass=Receiver.PhysicalMass(),OtherMass=Striker.PhysicalMass();
    Street.Hurt(Receiver,Amount,Push,At);
    const V Paid=Receiver.ImpulseLeft-Before;
    if(!Paid.IsZero()&&OtherMass>0.) Striker.LoadImpact(-Paid*(Mass/OtherMass));
    return Paid;
}

// Keep a paid puncture on the same patch. The bodies exchange equal
// impulses, so a light attacker cannot hold a heavier creature in space.
void FStreet::WorkBarb(FCreature& G,FCreature& Target,float Dt)
{
    auto& Pin=G.Barb;
    if(!G.Receiver.IsValid()||G.Receiver.Get()!=Target.Body||!Target.Hide||Target.Mass<=0.f) {
        Pin={};
        return;
    }
    Pin.Age+=Dt;
    const V Patch=BarbSeat(G,Target);
    const V Error=Target.Pos()-G.Pos()-Pin.Offset;
    const double Strength=FMath::Square(G.Power);
    const double Limit=.10+Strength*Tune.PinTime;
    const bool Reached=V::Distance(Patch,G.Pos())<=G.Radius()*(G.FullReach()+G.StrikePad(G.Power));
    if(G.Connected&&G.Swing>0.f&&!G.Stun&&Reached&&Error.Size()<G.Radius()*.86&&
        Pin.Age<Limit&&(Pin.Held||Pin.Age<.10f)) {
        const V Relative=Target.Body->GetPhysicsLinearVelocity()-G.Body->GetPhysicsLinearVelocity();
        const double A=G.PhysicalMass(),B=Target.PhysicalMass();
        // Dampen the relative motion without teleporting the target.
        // Overload breaks the grip instead of extending the arm.
        const V Speed=(Relative+Error*9.).GetClampedToMaxSize(680.);
        const V Impulse=Speed*((1.-FMath::Exp(-22.*Dt))*A*B/(A+B));
        Target.Body->AddImpulse(-Impulse);
        G.Body->AddImpulse(Impulse);
        G.Swing=G.ContactTime-FMath::Min(Pin.Age,.068f);
        Target.Stun=FMath::Max(Target.Stun,.115f);
        return;
    }
    // Pay once for the tissue pulled out. The original impulse already
    // drove the tip in. Only the smaller outward tug is left to apply.
    const int32 FirstDrop=Spray.Num(),PriorCuts=Target.Wounds.Num();
    const V Pull=(G.Pos()-Patch).GetSafeNormal(1.e-6,-G.Strike)*(76.+142.*Strength);
    const float Before=Target.Mass;
    PairedHurt(*this,Target,G,Pin.Damage,Pull,Patch);
    if(Target.Mass<Before) {
        if(!Target.TearLinks.IsEmpty())
            Target.Puncture={Target.TearLinks[0].Mantle,3.8f,.17f};
        // Draw a short stream from this tear's spray along the retreating
        // barb. Keep the existing drops, speeds, lifetimes and random draws.
        if(Target.Wounds.Num()>PriorCuts&&Target.TearLinks.Num()==1&&Target.TearLinks[0].Limb==INDEX_NONE) {
            Target.Wounds.Last().Barbed=true;
            for(int32 i=FirstDrop;i<FMath::Min(FirstDrop+7,Spray.Num());++i) {
                auto* Drop=Spray[i].Key;
                const V Flight=Drop->GetPhysicsLinearVelocity();
                Drop->SetPhysicsLinearVelocity((Pull+Flight*.11).GetSafeNormal()*Flight.Size());
            }
        }
        if(Review||ControlRun) UE_LOG(LogTemp,Display,TEXT("Barb withdrew %.3f held %.3f s lost %.2f kg at %s"),
            Time,Pin.Age,Before-Target.Mass,*Patch.ToCompactString());
    }
    Pin={};
}

// The two closed volumes stand in for all the courses in an
// unopened shop and its upper storeys. Repeat the same sweep on
// the new members. A recessed window can still be out of reach.
static bool OpenStrokeEnvelope(FStreet& Street,const FHitResult& Hit)
{
    const auto* Grouped=Street.Buildings.Find(Hit.GetComponent());
    const int32* Site=Grouped?Grouped->Find(Hit.Item):nullptr;
    if(!Site||Street.Sites[*Site].Open) return false;
    const auto& Building=Street.Sites[*Site];
    for(int32 i=0;i<Building.RoofBegin;++i) {
        const auto& Entry=Building.Instances[i];
        if(Entry.Key==Hit.GetComponent()&&Entry.Value==Hit.Item) {
            Street.OpenBuilding(*Site);
            return true;
        }
    }
    return false;
}

void FStreet::Attack(FCreature& G,FCreature& Target,float Dt)
{
    G.FreeStroke.Reset();
    if(G.Barb.Damage>0.f) {
        WorkBarb(G,Scout.Body&&G.Receiver.Get()==Scout.Body?Scout:Target,Dt);
        if(G.Barb.Damage>0.f) return;
    }
    if(G.Swing<=0) return;
    // A loaded heel can sustain pressure through the stroke. When
    // either contact lets go, the normal return resumes immediately.
    const float Advance=G.AdvanceStroke(Dt);
    float Before=G.Swing; G.Swing=FMath::Max(0.f,G.Swing-Advance);
    if(!G.Connected && Before>.16) {
        auto Reach=[&](double T){return G.StrokePoint(G.Power,G.ExtensionAt(T));};
        const V From=Reach(Before),To=Reach(FMath::Max(G.Swing,.16f));
        const auto Bearing=G.StrikeSeat;
        const double Radius=G.Radius()*G.StrikePad(G.Power);
        G.StrikeSeat={};
        FHitResult Graze;
        using EEvasion=FCreature::EEvasion;
        if(Before==FCreature::SwingDuration) G.Evaded=EEvasion::None;
        auto Sweep=[&]() {
            FHitResult Hit;
            do {
                Graze=FHitResult();
                Hit=PalmSweep(*this,G,From,To,G.Power,Radius,&Graze,G.Evaded==EEvasion::None?nullptr:Player.Body);
            } while(OpenStrokeEnvelope(*this,Hit));
            if(const auto* Animal=Parts.Find(Hit.GetComponent());Animal&&Animal->Kind==FPart::Prey)
                if(!TouchPrey(Hit,From,To,Radius,G.StrikeSeat)) return FHitResult();
            return Hit;
        };
        auto H=Sweep();
        V At;
        ReleaseReceiver(G);
        // The finger catch and the body sweep cover the same interval.
        // A missed swing leaves that interval for the scout this step.
        const float ClosingGuard=&Target==&Player&&Dt>0.f&&!Held&&Target.Charge<=0.f&&Target.Swing<=0.f?
            Counter.ClosingParry:0.f;
        if(G.Evaded==EEvasion::None&& &G==&Rival&& &Target==&Player&&TryCatch(From,To,Radius,H,Before,Dt)) return;
        const double GuardEnd=ClosingGuard>0.f?
            G.ExtensionAt(FMath::Max(double(.16f),Before-ClosingGuard*G.StrokeRate())):0.;
        auto ContactExtension=[&]() {
            return FMath::Lerp(G.ExtensionAt(Before),G.ExtensionAt(FMath::Max(G.Swing,.16f)),H.Time);
        };
        // Shift is paid before Attack advances the wrist. Clip protection
        // to the accelerating arc, including a partial final physics step.
        const double StepAge=Time-Counter.DodgeAt;
        const double Grace=&Target==&Player&&!Held&&Target.Stun<=0.f&&StepAge>=0.?
            FMath::Max(.0,Tune.DodgeGrace-StepAge):0.;
        const double DodgeEnd=Grace>0.?G.ExtensionAt(FMath::Max(double(.16f),Before-Grace*G.StrokeRate())):0.;
        if(Grace>0.&&H.bBlockingHit&&H.GetComponent()==Player.Body&&ContactExtension()<=DodgeEnd&&
           !Target.Deflects(G.Strike,ContactExtension()<=GuardEnd?ClosingGuard:0.f)) {
            // Time from the step to the swept contact, including the
            // part of this physics step before the palm touched.
            const double Flight=(double(FCreature::SwingDuration)-Before)/G.StrokeRate();
            const double Arrival=StepAge+(.16*OutwardPhase(ContactExtension())/G.StrokeRate()-Flight);
            // A point-blank blow can land in the same tick it launches.
            // Reward the final part of the window before actual contact,
            // independent of which tick first advanced the wrist.
            const bool Late=Arrival<=FMath::Min(.08,.5*Tune.DodgeGrace);
            G.Evaded=Late?EEvasion::Late:EEvasion::Step;
            if(Late) ImpactPause(.06f,.25f);
            if(Review||ControlRun) UE_LOG(LogTemp,Display,TEXT("Dodge %.3f arrival %.4f late %d"),Time,Arrival,int(Late));
            // The missed punch can still hit a wall or a passing object.
            H=Sweep();
        }
        if(G.Power>.42&&G.Evaded==EEvasion::None&&(Grace<=0.||ContactExtension()>DodgeEnd)) {
            const V Start=Grace>0.?G.StrokePoint(G.Power,DodgeEnd):From;
            auto Stop=H;
            if(Stop.bBlockingHit) Stop.Distance-=V::Dist(From,Start);
            if(CutAcross(Target,Start,To,Radius,Stop,At)) {
                G.Connected=true;G.ContactPoint=At;G.Swing=G.ContactTime=.16f;
                CutAttack(Target,At,G.Strike*(460+G.Power*1050));
                ImpactPause(.114f);Shake=.14f;
                return;
            }
            // The leg and chest share one closing guard.
            if(GuardEnd>DodgeEnd&&!Target.UsesPads()&&Target.GuardFaces(G.Strike)) {
                if(ContactExtension()>GuardEnd) {
                    const V Exposed=G.StrokePoint(G.Power,GuardEnd);
                    if(Stop.bBlockingHit) Stop.Distance=H.Distance-V::Dist(From,Exposed);
                    if(CutSupport(G,Target,Exposed,To,Radius,Stop)) return;
                }
            } else if(CutSupport(G,Target,Start,To,Radius,Stop)) return;
        }
        // A continuing overlap already took its impulse on entry.
        if(Graze.bBlockingHit&&(!Graze.bStartPenetrating||Before==FCreature::SwingDuration))
            SkimShard(G,Graze,Radius,(460.+G.Power*1050.)*Tune.Strike);
        // The contacted material determines both recoil and release.
        // Keep a broad contact on the storey until Impact has its
        // normal work. A point-sized sweep resolves the sash first.
        if(H.bBlockingHit) {
            const auto* Sheet=Parts.Find(H.GetComponent());
            const bool Broad=!G.Pierce&&G.StrikingMass()*G.WeightScale>=Tune.PanelMass&&Sheet&&Sheet->HasWindows();
            if(!Broad&&!ResolveBay(H,Radius)) return;
        }
        const bool Chassis=H.bBlockingHit&&H.GetComponent()!=Held&&Coachwork.Contains(H.GetComponent());
        V PanelSpeed=V::ZeroVector;
        if(Chassis) {
            // Sample the outgoing stroke at the sweep hit, not the
            // game frame's end. A rotating bumper can close on the
            // knuckles even when the axle is moving away.
            const double Phase=OutwardPhase(ContactExtension());
            const double Rate=FMath::CubicInterpDerivative(0.,.61,1.,0.,Phase)*G.StrokeRate()/.16;
            const V Palm=G.Body->GetPhysicsLinearVelocity()+(Reach(.16)-Reach(.32))*(Rate*Tune.Strike);
            const V Panel=H.GetComponent()->GetPhysicsLinearVelocityAtPoint(H.ImpactPoint);
            const double Approach=(Panel-Palm)|H.ImpactNormal;
            if(Approach<=0.) H=FHitResult();
            else {
                PanelSpeed=-H.ImpactNormal*Approach;
                // The convex sweep sets the impulse. Track the nearest
                // painted triangle through the subsequent dent. A tyre
                // or an open recess cannot tow a pad to a distant panel.
                if(FCoachwork::SurfaceGap(CastChecked<Skin>(H.GetComponent()),H.ImpactPoint,&G.StrikeSeat)>Radius*.5)
                    G.StrikeSeat={};
            }
        }
        if(H.bBlockingHit) {
            // The scout can intercept a blow at the rival or stay on
            // the street after that rival has been eaten. Use the body
            // reached by the pad, independent of the player's lock.
            FCreature& ContactFoe=(&G==&Player&&Scout.Body&&H.GetComponent()==Scout.Body)?Scout:Target;
            float AtGuard=0.f;
            if(ClosingGuard>0.f&&H.GetComponent()==Player.Body) {
                // Hit.Time measures distance along the accelerating stroke.
                // Compare that extension with the last defended point.
                if(ContactExtension()<=GuardEnd) AtGuard=ClosingGuard;
                Counter.ClosingParry=0.f;
            }
            if(H.GetComponent()==ContactFoe.Body&&!ContactFoe.Deflects(G.Strike,AtGuard)&&Before==FCreature::SwingDuration&&
               H.bStartPenetrating&&Bearing.Surface.Get()==ContactFoe.Hide&&Bearing.Location())
                G.StrikeSeat=Bearing;
            MeetStroke(G,ContactFoe,H,Radius,PanelSpeed,AtGuard);
        } else {
            G.FreeStroke=FCreature::FFreeStroke{G.Pos(),From,To,Radius,Before,G.Swing,Dt,Graze.Component};
            if(G.Swing<=.16f) {
                G.RetractFrom=To-G.Pos();
                G.Recovery=FCreature::ReturnTime;
            }
        }
    }
    if(G.Swing==0) {
        G.Cool=G.Connected?FMath::Max(FCreature::HitCooldown,.18f-FMath::Max(0.f,G.ContactTime-.184f)):.25f+.4f*G.Power;
        if(G.Evaded==FCreature::EEvasion::Late) G.Cool+=.28f;
        if(!G.Connected) G.Energy=FMath::Max(0.f,G.Energy-15*G.Power);
    }
}

static bool MountedStrikeFace(const FStreet& Street,const FPart* Part)
{
    return Part&&Part->Kind==FPart::Prop&&Part->ContactMass>0.&&
        !(Street.Sites.IsValidIndex(Part->Site)&&Street.Sites[Part->Site].Equipment(*Part));
}

void FStreet::FinishStroke(FCreature& G,FCreature& Target,float& ApproachTime)
{
    if(!G.FreeStroke) return;
    const auto Arc=*G.FreeStroke;
    G.FreeStroke.Reset();
    // CounterImpact may already have advanced the spring up to a
    // different contact. An interrupted punch cannot also spend it.
    if(ApproachTime>0.f||G.Mass<=0.f||G.Connected||G.Swing!=Arc.Timer||Arc.Step<=0.f) return;
    const double Rate=G.StrokeRate();
    const double Outward=FMath::Min(double(Arc.Step),(Arc.Before-.16f)/Rate);
    const V Solved=G.Pos()-Arc.Root;
    const V Travel=Solved*(Outward/Arc.Step);
    if(!Travel.IsNearlyZero()) {
        // Use the solved translation, never a predicted speed. Only fixed
        // material has the same contact plane at both ends of this step.
        // Body translation must not bring the knuckles into the
        // shard the rim brushed on the uncarried path.
        auto* Skim=Arc.Grazed.Get();
        if(Skim&&!ClearsKnuckles(*Skim,Arc.From,Arc.To+Travel,Arc.Radius)) Skim=nullptr;
        FHitResult H;
        do {
            H=Trace(Arc.From,Arc.To+Travel,Arc.Radius,G.Body,Skim,
                G.Evaded==FCreature::EEvasion::None?nullptr:Player.Body);
        } while(H.IsValidBlockingHit()&&(Travel|H.ImpactNormal)<0.&&
                (G.Strike|H.ImpactNormal)<0.&&OpenStrokeEnvelope(*this,H));
        auto* Face=H.GetComponent();
        const FPart* Backing=Parts.Find(Face);
        const bool Post=Face&&Face==LampMasts&&SignalParts.Contains({Face,H.Item});
        if(Post&&H.IsValidBlockingHit()) {
            // At a shaft edge the opposing facet can face straight
            // into a glancing blow. The sphere normal separates the pad.
            const V N=H.Normal;
            H.ImpactNormal=N;
            const V End=Arc.To+Travel;
            const double Press=(H.Location-End)|N;
            const V Turn=End+N*Press;
            // The uncarried stroke was clear. If the pad can bend
            // aside and fully unroll in this interval, only the body
            // carrying it into the post pays for that brush.
            if(Press>0.&&Press<FCreature::FFleshSeat::PadTravel*Arc.Radius&&
               !Trace(Arc.From,Turn,Arc.Radius,G.Body).bBlockingHit&&
               !Trace(Turn,End,Arc.Radius,G.Body).bBlockingHit) {
                const double Speed=FMath::Max(.0,FMath::Min(-(Solved|N)/Arc.Step,-(G.Body->GetPhysicsLinearVelocity()|N)));
                const double Full=(460.+1050.*G.Power)*Tune.Strike;
                if(Speed>0.&&Full>0.) {
                    const double Paid=FMath::Min(Speed,Full);
                    G.Body->AddImpulse(N*(Paid*G.StrikingFraction()),NAME_None,true);
                    Impact(H,-N*Paid,(.22+.92*G.Power)*Tune.Strike*FMath::Square(Paid/Full),G.StrikingMass()*G.WeightScale);
                }
                Face=nullptr;
            }
        }
        // A bolted fixture shares the fixed plane until the wrist
        // actually breaks its mounting. A loose one can already move.
        const bool Fixed=Post||(Backing&&Backing->LoadBearing())||MountedStrikeFace(*this,Backing);
        if(H.IsValidBlockingHit()&&Face&&!Face->IsSimulatingPhysics()&&
           Face->GetComponentVelocity().IsNearlyZero()&&
           (Travel|H.ImpactNormal)<0.&&(G.Strike|H.ImpactNormal)<0.&&
           (Fixed?((!G.Pierce&&Backing&&Backing->HasWindows()&&G.StrikingMass()*G.WeightScale>=Tune.PanelMass)||
                   ResolveBay(H,Arc.Radius)):ResolveTrim(H))) {
            // A sweep fraction measures distance. The wrist follows
            // ExtensionAt while the core translates through this step.
            // Both advance into this plane, so the crossing is unique.
            double Early=0.,Late=Outward;
            for(int i=0;i<16;++i) {
                const double Mid=.5*(Early+Late);
                const V At=G.StrokePoint(G.Power,G.ExtensionAt(Arc.Before-Mid*Rate))-Solved*(1.-Mid/Arc.Step);
                if(((At-H.Location)|H.ImpactNormal)>0.) Early=Mid;
                else Late=Mid;
            }
            ApproachTime=float(.5*(Early+Late));
            G.Balance(ApproachTime);
            G.Tissue.Step(ApproachTime);
            MeetStroke(G,Target,H,Arc.Radius,V::ZeroVector);
            return;
        }
    }
    if(G.Swing<=.16f) {
        G.FollowThrough(Tune.SpinInertia);
        if(CounterRun) for(int i=0;i<4;i++) if(!G.Pads[i].CatchShift.IsZero())
            UE_LOG(LogTemp,Display,TEXT("Miss step %.3f power %.3f foot %d travel %.2f duration %.3f lean %.3f"),
                Time,G.Power,i,G.Pads[i].CatchShift.Size(),G.Pads[i].StepTime,G.LeanRate.X);
    }
}

void FStreet::MeetStroke(FCreature& G,FCreature& Target,const FHitResult& H,double Radius,V PanelSpeed,float ClosingParry)
{
    const bool Chassis=!PanelSpeed.IsZero();
    const double Closing=FMath::Clamp(G.Body->GetPhysicsLinearVelocity()|G.Strike,0.,1680.);
    const bool Deflected=H.GetComponent()==Target.Body&&Target.Deflects(G.Strike,ClosingParry);
    const bool RunningBlow=Closing>0.&&G.StrikeRunIn>0.&&H.GetComponent()==Target.Body&&!G.Pierce;
    const double TargetSpeed=RunningBlow?(Target.Body->GetPhysicsLinearVelocity()|G.Strike):0.;
    const double Lunge=G.LungeSpeed(G.Power);
    // Keep the existing pre-lunge contribution to tissue loss and parry.
    const double RunIn=RunningBlow?FMath::Clamp(Closing-TargetSpeed-Lunge,.0,FMath::Min(Closing,G.StrikeRunIn)):0.;
    const double Momentum=G.Curl>0.f?G.Curl*Closing*.61:RunIn*.55;
    // The wrist extends relative to the running chest. Its paired impulse
    // also arrests the closing bodies. Bound our contribution by the speed
    // actually retained from the stride and lunge before subtracting the
    // other chest's velocity. Strike power scales only the active stroke.
    const double WristSpeed=460+G.Power*1050;
    const double BodyClosing=FMath::Max(0.,FMath::Min(Closing,G.StrikeRunIn+Lunge)-TargetSpeed);
    const V Kick=Chassis?PanelSpeed:RunningBlow&&!Deflected&&G.Curl<=0.f?
        G.Strike*(WristSpeed*Tune.Strike+BodyClosing):
        G.Strike*(WristSpeed+Momentum)*Tune.Strike;
    const auto* Wall=H.GetComponent()==Target.Body?nullptr:Parts.Find(H.GetComponent());
    const bool Prey=Wall&&(Wall->Kind==FPart::Prey||Wall->Kind==FPart::Bird);
    const bool RunningPrey=Prey&&Wall->Kind==FPart::Prey;
    const bool Blocked=&G!=&Player&&Held&&H.GetComponent()==Held;
    // A fallen joint is a moving point load, not the standing pedestrian.
    // The rolling share already enters the paired impulse through Kick.
    const bool JointHit=!Wall&&!Blocked&&!Chassis&&H.GetComponent()!=Target.Body&&
        H.GetComponent()->IsA<UCapsuleComponent>()&&H.GetComponent()->IsSimulatingPhysics()&&
        Crowd.ContainsByPredicate([&](const FPedestrian& Walker) {
            return Walker.Down&&Walker.Bones.Contains(H.GetComponent());
        });
    const bool BracedPlate=Blocked&& &Target==&Player&&(&G==&Rival||&G==&Scout)&&Wall&&
        Wall->Kind==FPart::Loose&&Wall->Masonry()&&!Wall->HasWindows()&&Wall->Outline.Num()>=3;
    const bool Attached=Wall&&Wall->AttachedSpan();
    const bool Falling=Wall&&Wall->Kind==FPart::FallingSpan;
    const bool LooseBeam=Wall&&H.GetComponent()!=Held&&Wall->LooseBeam();
    const bool MovingFace=Falling||LooseBeam||(Wall&&Wall->Kind==FPart::Loose&&H.GetComponent()!=Held&&
        BrickJoints.Contains(H.GetComponent()));
    V Transfer=Kick;
    if(BracedPlate||MovingFace||Attached) {
        // The pad meets a moving point, even when the centre is still.
        // Kick already carries the rolling share of the forward speed.
        const V Into=-H.ImpactNormal.GetSafeNormal(1.e-6,-G.Strike);
        const V Approach=Kick+G.Body->GetPhysicsLinearVelocity()-G.Strike*Momentum-
            (Attached?V::ZeroVector:H.GetComponent()->GetPhysicsLinearVelocityAtPoint(H.ImpactPoint));
        const double ClosingSpeed=Approach|Into;
        if(ClosingSpeed<=0.) return;
        Transfer=Into*ClosingSpeed;
    }
    G.Connected=true;G.ContactPoint=H.Location;
    G.Swing=FMath::Min(G.Swing,.16f);G.ContactTime=G.Swing;
    // A braced slab returns the entire reaction to the striker through Impact.
    if(Momentum>0.&&!Chassis&&!Prey&&!BracedPlate&&!MovingFace&&!Attached&&!JointHit&&H.GetComponent()!=Target.Body)
        G.Body->AddImpulse(-G.Strike*Momentum,NAME_None,true);
    V Socket=G.Hide->GetComponentQuat().UnrotateVector(G.Strike);
    if(H.GetComponent()==Target.Body) {
        const double Ratio=Target.PhysicalMass()/(double(G.PhysicalMass())+Target.PhysicalMass());
        if(Deflected) {
            // The palm arrests the incoming stride immediately. Split the
            // relative speed by mass, as for the delayed wrist reaction.
            if(Momentum>0.) {
                G.Body->AddImpulse(-G.Strike*(2.*Ratio*Momentum),NAME_None,true);
                Target.Body->AddImpulse(G.Strike*(2.*(1.-Ratio)*Momentum),NAME_None,true);
            }
            Target.Parry=0.f;
            // The guard turns the pad off the line of the blow.
            // Neither hand is bound. Carry both through the same
            // recoil used after a released catch, even on a parry
            // that starts and lands inside a single physics tick.
            const V Normal=H.ImpactNormal.GetSafeNormal(1.e-6,-G.Strike);
            const V Slip=V::VectorPlaneProject(Kick+G.Body->GetPhysicsLinearVelocity()-
                Target.Body->GetPhysicsLinearVelocity(),Normal);
            const V Skid=(Slip+V::VectorPlaneProject(Up,Normal)*(.38*Kick.Size())).GetSafeNormal();
            const double Palm=.23*Target.Radius();
            const V Seat=H.ImpactPoint+Skid*Palm;
            G.RetractFrom=Seat+Normal*Radius-G.Pos();
            G.Recovery=FCreature::ReturnTime;
            if(&Target!=&Player||!Held) {
                Target.RetractFrom=Seat-Target.Pos();
                Target.Strike=Target.RetractFrom.GetSafeNormal(1.e-6,Target.Facing);
                Target.Recovery=FCreature::ReturnTime;
                if(!Target.Flexor.Palm) Target.Flexor.GripVolume=.069;
                Target.Flexor.Palm=1.;
                Target.Flexor.PalmVelocity=(Skid*Kick.Size()-Slip)*.49;
                Target.Tissue.Strike(Up+Target.Hide->GetComponentQuat().UnrotateVector(Target.Strike)*.73,
                    Target.Hide->GetComponentQuat().UnrotateVector(G.Strike),7.*G.Power);
            }
            if(Review||ControlRun) UE_LOG(LogTemp,Display,TEXT("Palm deflection %.3f opening %.1f cm pad %.1f cm slip %.1f cm/s"),
                Time,V::Dist(G.Pos(),Target.Pos()),Radius,Slip.Size());
            // Recoil tears the skin at the palm contact. Carry
            // that seat through the existing posed wound solve.
            const float PriorMass=G.Mass;
            // The palm redirects the whole recoil. Only the normal
            // component tears the attacking wrist on a glancing blow.
            const double HeadOn=FMath::Clamp(-(Normal|G.Strike),0.,1.);
            // The stride has already rebounded against the planted guard.
            // Only the moving wrist remains to drive the pressure wave.
            const V Wrist=G.Strike*(WristSpeed*Tune.Strike);
            PairedHurt(*this,G,Target,float(13.*Tune.BluntTear*HeadOn),-Wrist*(2.*Ratio),Seat);
            // An open cut already took this impulse at the seat.
            // Only an intact arm still needs a pressure wave.
            if(G.Mass==PriorMass) G.Tissue.Strike(Up+Socket*.73,Socket,5.+6.*G.Power);
            ImpactPause(.076f);
            Sound(TEXT("metal1"),Seat);return;
        }
        G.Tissue.Strike(Up+Socket*.73,Socket,5.+6.*G.Power);
        G.Receiver=Target.Body;
        G.ImpactSeat=G.ContactPoint;
        G.ContactLocal=Target.Body->GetComponentTransform().InverseTransformPosition(G.ContactPoint);
        G.Swing=G.ContactTime=.297f;
        // The moving chest checks the same pad that delivered
        // the impulse. Reuse its reaction fraction for the elbow
        // and shoulder. A retreating victim cannot tow the fist.
        // Only the cross section driven through the target carries
        // the wound and the paired impulse. Keep the rest of the arm.
        const double Area=FMath::Square(G.TipRatio());
        G.FaceResistance=.98*Ratio*Area;
        G.LoadedSpan=V::Distance(G.ContactPoint,G.Pos());
        const double Work=.00005*G.PhysicalMass()*Ratio*Kick.SizeSquared()*Area;
        if(Review||ControlRun) UE_LOG(LogTemp,Display,TEXT("Stroke %.3f %s radius %.1f cm work %.1f J at %s by %s speed %.1f"),
            Time,G.Pierce?TEXT("pierce"):TEXT("blunt"),Radius,Work,*H.ImpactPoint.ToCompactString(),
            &G==&Player?TEXT("player"):TEXT("rival"),Kick.Size());
        const float PriorShake=Shake;
        const float Loss=float((12+20*G.Power+Momentum*.012)*Tune.Strike*Area);
        const V Drive=Kick*(2.*(1.-Ratio)*Area);
        if(G.Pierce&&Loss>0.f&&Target.Mass>8.f&&Target.Stun<=.24f&&Target.WoundDelay<=0.f&&!Target.Braced) {
            // The point enters now. Only withdrawal removes the plug.
            // Keep the tip on the material seat used for pressure and recoil.
            G.Barb.Damage=Loss;
            G.Barb.Age=0.f;
            G.Barb.Offset=Target.Pos()-G.Pos();
            Target.Charge=Target.Swing=Target.Feed=Target.Capture=0.f;
            Target.Stun=.16f;
            Target.BluntDrive=V::ZeroVector;
            Target.LoadImpact(Drive*.49);
            G.LoadImpact(-Kick*G.FaceResistance);
            const FTransform& SkinFrame=Target.Hide->GetComponentTransform();
            Target.Tissue.Strike(SkinFrame.InverseTransformPosition(H.ImpactPoint),
                SkinFrame.InverseTransformVectorNoScale(-G.Strike),7.+6.*G.Power);
            Target.CoatHide(H.ImpactPoint,Radius*1.35,-Tune.BloodPickup);
            Sound(TEXT("rip1"),H.ImpactPoint,.8f);
        } else {
            // A broad palm compresses much more tissue than it tears away.
            // Do not scale the impulse or the reciprocal wrist reaction
            // by the fraction of tissue that actually separates.
            const double TornFraction=G.Pierce?1.:FMath::Lerp(double(Tune.BluntTear),1.,
                FMath::SmoothStep(1.5,4.,G.PhysicalMass()/FMath::Max(1.,double(Target.PhysicalMass()))));
            const V Paid=PairedHurt(*this,Target,G,float(Loss*TornFraction),Drive,H.ImpactPoint);
            if(!G.Pierce&&!Paid.IsZero()) {
                Target.BluntDrive=Paid;
                ++Target.BluntStrike;
            }
        }
        // Reduced mass in kg and speed in cm/s give joules. A full
        // strike between two 100 kg creatures reaches the old 130 ms.
        const double SlamWeight=FMath::Sqrt(FMath::Min(1.,Work/5700.));
        ImpactPause(float(.035+.095*SlamWeight));
        Sound(TEXT("slam1"),H.ImpactPoint,float(.6+.8*SlamWeight));
        const double SlamStrength=SlamWeight*(&Target==&Player?1.3:1.);
        Shake=FMath::Max3(PriorShake,Shake,float(.08+.17*SlamStrength));
        LensKick=Kick.GetSafeNormal()*SlamStrength;
        LensKickAt=Time;
    } else {
        const bool WallHit=Wall&&Wall->Kind==FPart::Wall;
        auto* Face=H.GetComponent();
        // A bird releases a separate morsel. Only a running animal
        // keeps the original skin and can carry the wrist seat.
        if(RunningPrey) {
            // Carry the pressure patch into the falling pose.
            G.Receiver=Face;
            G.ImpactSeat=G.ContactPoint;
            G.ContactLocal=Face->GetComponentTransform().InverseTransformPosition(G.ContactPoint);
            if(ArrivalRun) UE_LOG(LogTemp,Display,TEXT("Prey strike %.3f %s surface gap %.3f cm"),
                Time,*Wall->Finish,V::Dist(H.Location,H.ImpactPoint)-Radius);
        }
        const bool LooseFace=JointHit||Chassis||Falling||(Wall&&Wall->Kind==FPart::Loose&&Face!=Held&&Face->IsSimulatingPhysics());
        // A stocked rack has a measured contact mass before unbolting.
        // Its base limits the departing impulse, not the striking mass.
        const bool Fixture=MountedStrikeFace(*this,Wall);
        // A window rail still loads the pad as a fixed wall. If its
        // bolts give, the same closing stroke drives the freed metal.
        const bool Fastened=Fixture||(Wall&&Wall->MountedRail());
        // An attached rail transmits the same narrow stroke to its
        // anchors as the exposed slab. An instance must not restore
        // the full mass of the fist behind a pointed tip.
        const auto* Elevation=Buildings.Find(Face);
        const bool BuildingHit=WallHit||(Elevation&&Elevation->Contains(H.Item));
        const double Area=BuildingHit?FMath::Square(G.TipRatio()):1.;
        const double Hand=G.StrikingMass()*G.WeightScale*Area;
        const bool PointHit=JointHit||MovingFace||(LooseFace&&!Chassis&&Wall->CabinetSkin());
        if(WallHit||LooseFace||Fixture) {
            // A fixed course is supported outside the patch.
            // A loose fragment loads the wrist with its own mass.
            const V DriveAxis=PointHit?-H.ImpactNormal:G.Strike;
            const double Load=PointHit?PointMass(*Face->GetBodyInstance(),H.ImpactPoint,DriveAxis):
                Fixture?Wall->ContactMass:LooseFace?Face->GetMass():
                Wall->Kilograms()*FMath::Min(1.,PI*Radius*Radius/Wall->Area());
            // The moving bed and chassis already use normal closure.
            const double Normal=MovingFace?Transfer.Size()/FMath::Max(1.,Kick.Size()):
                Chassis?1.:FMath::Abs(H.ImpactNormal|G.Strike);
            G.FaceResistance=Load/(Hand+Load)*Normal;
            // With a freed fixture both sides receive the same
            // impulse, including the loss for a glancing blow.
            if(Fastened) Transfer*=Normal;
            if(LooseFace) {
                if(!Chassis&&!MovingFace) {
                    const V SurfaceSpeed=Face->GetPhysicsLinearVelocityAtPoint(H.ImpactPoint);
                    const double Opening=FMath::Max(0.,(SurfaceSpeed-G.Body->GetPhysicsLinearVelocity())|DriveAxis);
                    if(PointHit) {
                        // Only the closing stroke normal to this moving point
                        // loads the wrist and drives the surface away.
                        Transfer=DriveAxis*FMath::Max(0.,(Kick|DriveAxis)-Opening);
                        G.FaceResistance=Load/(Hand+Load)*Transfer.Size()/FMath::Max(1.,Kick.Size());
                    } else G.FaceResistance*=FMath::Max(0.,1.-Opening/FMath::Max(1.,Kick.Size()));
                }
                if(H.bStartPenetrating) G.ContactPoint+=H.Normal*H.PenetrationDepth;
                if(!JointHit||!Transfer.IsZero()) {
                    G.Receiver=Face;
                    G.ImpactSeat=G.ContactPoint;
                    G.ContactLocal=Face->GetComponentTransform().InverseTransformPosition(G.ContactPoint);
                }
                if(Review&&Demolition) UE_LOG(LogTemp,Display,TEXT("Loaded pad %.2f mass %.2f kg resistance %.3f reach %.1f cm"),
                    Time,Load,G.FaceResistance,(G.ContactPoint-G.Pos())|G.Strike);
            }
            // Apply the impulse over the contact interval. The
            // same shoulder load drives the brace at the pelvis.
            const V Return=(PointHit?-DriveAxis*Kick.Size():-Kick)*(Hand/G.PhysicalMass())*G.FaceResistance;
            G.LoadImpact(Return);
            // The hand stops at the surface. The normal component
            // of the reaction turns the shoulder about the centre
            // of mass before TransferImpact reaches the haunches.
            // Lean uses forward and right tip, in half-radians.
            G.LoadedSpan=V::Distance(G.ContactPoint,G.Pos());
            const V Reaction=H.ImpactNormal*(H.ImpactNormal|Return);
            const V Moment=((H.ImpactPoint-G.Pos())^Reaction)/FMath::Square(G.FreeRadius());
            const V Roll=(Moment^Up).GetClampedToMaxSize(3.1);
            G.LeanRate+=V(Roll|G.Facing,Roll|(Up^G.Facing),0.)*1.52;
            // The wrist brakes first. The shoulder still travels
            // towards it while the contact load enters the torso.
            // Animate integrates the body's measured deceleration.
            // Applying a second blow to the breast here pulled it
            // away from the hand at the instant of compression.
            G.Tissue.Strike(Up+Socket*.72,Socket,-Return.Size()/G.FreeRadius());
            G.Load=FMath::Max(G.Load,.69f*G.FaceResistance);
            // Use the recoil actually sent back into the body.
            // A grazing scrape should not interrupt the next input.
            if(WallHit&& &G==&Player) {
                const float Weight=FMath::SmoothStep(123.f,302.f,float(Reaction.Size()));
                if(Weight>0.f) ImpactPause(.104f*Weight,1.f-.56f*Weight);
            }
        } else G.Tissue.Strike(Up+Socket*.73,Socket,5.+6.*G.Power);
        // A fixture can hit the wall a step after leaving the
        // wrist. Keep the shoulder view through that impact and
        // the descent, including a blow checked by an overhang.
        if(&G==&Player&&FMath::Max(H.Location.Z,H.ImpactPoint.Z)-G.Pos().Z>G.Radius()*.61) {
            BreachAt=Time;
            BreachPoint=H.ImpactPoint;
            if(MasonryRun) UE_LOG(LogTemp,Display,TEXT("Elevated blow %.3f surface %s resistance %.3f"),
                Time,Wall?*Wall->Finish:*GetNameSafe(Face),G.FaceResistance);
        }
        if((Breach||ControlRun)&& &G==&Player) UE_LOG(LogTemp,Display,TEXT("Shop strike %.3f surface %s fixture %d mass %.2f kg at %s normal %s stroke %s speed %.1f resistance %.3f"),
            Time,Wall?*Wall->Finish:*GetNameSafe(Face),int(Fixture),Wall?Wall->ContactMass:.0,
            *H.ImpactPoint.ToCompactString(),*H.ImpactNormal.ToCompactString(),*G.Strike.ToCompactString(),Transfer.Size(),G.FaceResistance);
        const double GuardRatio=Blocked?Held->GetMass()/(G.PhysicalMass()+Held->GetMass()):0.;
        if(Blocked) {
            GuardImpulse=BracedPlate?V::ZeroVector:Kick*GuardRatio*.39;
            if(!BracedPlate) G.LoadImpact(-Kick*GuardRatio);
            GripRecoil=float(GuardSeconds);
            if(Review) for(int i=0;i<4;i++) if(!Target.Pads[i].CatchShift.IsZero())
                UE_LOG(LogTemp,Display,TEXT("Guard step on pad %d reaching %.1f cm"),i,Target.Pads[i].CatchShift.Size());
            ImpactPause(.156f);
            UE_LOG(LogTemp,Display,TEXT("Cover held with %d points of support at %.0f cm/s"),Target.Plants.Num(),Target.Body->GetPhysicsLinearVelocity().Size2D());
            Eject(H.ImpactPoint-H.ImpactNormal*6,-Kick*.33+Up*129,17,Parts[Held].Spall());
            UE_LOG(LogTemp,Display,TEXT("Rival strike stopped by %.1f kg of raised cover at %.2f"),Held->GetMass(),Time);
        }
        // Resolve against the supporting surface before Impact can
        // remove it. Only inward palm speed rebounds from a fixed face.
        // Its tangential motion remains with the recovering arm.
        const bool FreeHit=!Blocked&&!WallHit&&!LooseFace&&!Fixture&&!Prey;
        const bool MobileHit=FreeHit&&Face->IsSimulatingPhysics();
        if(FreeHit&&!MobileHit) {
            const V Normal=H.Normal.GetSafeNormal(1.e-6,H.ImpactNormal);
            const V Return=Attached?-Transfer*G.StrikingFraction():Normal*(FMath::Max(0.,-(Kick|Normal))*G.StrikingFraction()*Area);
            if(!Return.IsZero()) {
                // A fixed surface stops the same paid-out mass as a
                // glancing mast. The wrist arrests first. Its moment
                // tips the shoulders while the pressure reaches the core.
                G.LoadImpact(Return);
                if(G.UsesPads()) G.TurnBody(((H.ImpactPoint-G.Pos())^Return)/
                    (FMath::Square(G.FreeRadius())*Tune.SpinInertia));
            }
        }
        // A buried player can strike loose masonry or an unbolted case.
        // Keep its name before Impact replaces it with the broken pieces.
        const TCHAR* BuriedFace=&G==&Player&&BurialClip>0.&&G.Squeeze>.05f&&
            LooseFace&&Wall&&Wall->Kind==FPart::Loose&&(Wall->Masonry()||Displays.Contains(Face))?
            StreetLens::PartLabel(*Wall):nullptr;
        // Scale the work ceiling of a powered stroke at its source.
        // Transfer below still limits the result to the paid normal work.
        double Effort=(.22+.92*G.Power+Momentum*.00044)*Tune.Strike*Area*
            FMath::Max(1.,double(G.PhysicalMass())/Tune.PanelMass);
        // Transfer already contains only the normal stroke. Charge the
        // bearing the same fraction of work that reached the steel.
        if((LooseBeam||(Wall&&Wall->GroundGirder()))&&Transfer.SizeSquared()<Kick.SizeSquared())
            Effort*=Transfer.SizeSquared()/Kick.SizeSquared();
        if(ControlRun&&WallHit)
            UE_LOG(LogTemp,Display,TEXT("Hand on wall %.3f %s radius %.1f cm effort %.2f at %s"),
                Time,G.Pierce?TEXT("pierce"):TEXT("blunt"),Radius,Effort,*H.ImpactPoint.ToCompactString());
        if(!PointHit||!Transfer.IsZero()) Impact(H,Transfer,Effort,
            Fastened||Prey||Chassis||PointHit||Attached||(WallHit&&Wall->Glazing())?Hand:G.PhysicalMass()*Area,Prey||BracedPlate||JointHit?G.Body:nullptr);
        if(Blocked) {
            if(!Held&&GripLoss==EGripLoss::Split) GripLoss=EGripLoss::ShieldBroken;
            // ReleasePieces has already resolved the fragments against
            // the palm. Their velocity change still governs the chest.
            const double Ratio=BracedPlate?FMath::Min(1.,GuardImpulse.Size()/FMath::Max(1.,Kick.Size())):GuardRatio;
            if(Ratio>0.) {
                Target.Load=FMath::Max(Target.Load,float(Ratio));
                Target.LeanRate.X-=Ratio*2.7;
                Target.LoadImpact(GuardImpulse,Ratio*29.);
                Target.LeanRate.Y+=(GuardImpulse|(Up^Target.Facing))*.009;
                Target.RecoilRate+=GuardImpulse*.59;
            } else GripRecoil=0.f;
        }
        if(G.Trapped&&G.Strike.Z>.8&&G.Power>FCreature::LiftThreshold) Heave(G);
        if(BuriedFace) {
            // Heave can move a different piece. Keep its live bearing
            // and the independent clearance check above this result.
            ShoulderContact.At=Time;
            ShoulderContact.StruckName=BuriedFace;
            ShoulderContact.Split=!Parts.Contains(Face);
        }
        if(MobileHit&&G.Power>.78) G.Body->AddImpulse(-Kick*.22,NAME_None,true);
        Sound(TEXT("slam1"),H.ImpactPoint);
        if(!RunningPrey) Shake=FMath::Max(Shake,.16f);
    }
}

V FStreet::WindupDirection(const FCreature& G,UPrimitiveComponent** SelectedPrey) const
{
    return WindupDirection(G,G.Charge,SelectedPrey);
}

V FStreet::WindupDirection(const FCreature& G,float Effort,UPrimitiveComponent** SelectedPrey) const
{
    if(SelectedPrey) *SelectedPrey=nullptr;
    if(G.Trapped) return Up;
    if(&G!=&Player) return G.Facing;
    FHitResult SightHit;
    const V Sight=Orbit()?SightAim(G.Pos(),&SightHit):G.Facing;
    if(Orbit()&&Targeting()) return Sight;
    V Aim=Sight;
    // The offset eye can pick out a distant roof during an empty swing.
    // Converge while a full charge can reach the point, including the
    // pad, closing motion and lunge up to peak extension.
    if(SightHit.IsValidBlockingHit()) {
        const double Span=G.Radius()*(G.ReachScale(1.)+G.StrikePad(1.));
        const double Range=V::Distance(G.Pos(),SightHit.ImpactPoint);
        if(Range>Span) {
            auto* Surface=SightHit.GetComponent();
            const V Speed=Surface&&Surface->IsSimulatingPhysics()?
                Surface->GetPhysicsLinearVelocityAtPoint(SightHit.ImpactPoint):V::ZeroVector;
            const V Travel=G.Body->GetPhysicsLinearVelocity();
            const double Closing=((Travel-Speed)|Sight)+G.LungeSpeed(1.f);
            const double Peak=.5*G.SwingDuration/G.StrokeRate(1.);
            const double Limit=Span+FMath::Max(0.,Closing)*Peak;
            if(Range>Limit) {
                Aim=View.Vector();
                // A tray can meet the closing palm while the back behind it
                // is just out of reach. Keep the sight line only when this
                // same fixed fixture stops the pad beside the selected point.
                const double Width=G.Radius()*G.StrikePad(1.);
                if(Sight.Z<0.&&View.Pitch>=-29.&&View.Pitch<=21.&&Range-Limit<=Width&&
                   Surface&&Parts.Contains(Surface)&&!Surface->IsSimulatingPhysics()) {
                    const V Tip=G.StrokePoint(1.,1.,Sight)+(Travel+Sight*G.LungeSpeed(1.f))*Peak;
                    const auto Lip=Trace(G.StrokePoint(1.,0.,Sight),Tip,Width,G.Body);
                    if(Lip.IsValidBlockingHit()&&Lip.GetComponent()==Surface&&
                       V::DistSquared(Lip.ImpactPoint,SightHit.ImpactPoint)<=Width*Width) Aim=Sight;
                }
            }
        }
    }
    if(View.Pitch<-29||View.Pitch>21) return Orbit()?Aim:View.Vector();
    // A sight ray can reach the lower shelf while the bottom of the
    // pad strikes the pavement. Keep the marked point inside the pad
    // and the same horizontal bearing. Never clear a post or substitute
    // another receiver for the surface the player selected.
    if(SightHit.IsValidBlockingHit()&&Aim==Sight&&Aim.Z<0.&&Effort>0.) {
        const double Radius=G.Radius();
        const double Reach=Radius*G.ReachScale(Effort);
        const double Pad=Radius*G.StrikePad(Effort);
        const double Grazing=(Pad-Radius)/Reach;
        if(Aim.Z<Grazing) {
            const V From=G.Pos();
            const V End=From+Aim*Reach;
            auto Strike=Trace(G.StrokePoint(Effort,0.,Aim),End,Pad,G.Body);
            if(!Strike.bBlockingHit) {
                // Leaving a sill, the arm can be clear now but bottom
                // out as the core drops during extension. Test only the
                // vertical clearance under the pad. The same marked
                // face still has to win the full sweep below.
                const double Out=.5*G.SwingDuration/G.StrokeRate(Effort);
                const double PalmRise=G.Body->GetPhysicsLinearVelocity().Z+Aim.Z*G.LungeSpeed(Effort);
                const double Drop=(.5*Tune.Gravity*Out-PalmRise)*Out;
                if(Drop>0.) Strike=Trace(End,End-Up*Drop,Pad,G.Body);
            }
            if(Strike.IsValidBlockingHit()&&Strike.GetComponent()!=SightHit.GetComponent()&&
               Strike.ImpactNormal.Z>.98&&SightHit.ImpactPoint.Z>Strike.ImpactPoint.Z) {
                const V Clear=Dir(Aim)*FMath::Sqrt(1.-Grazing*Grazing)+Up*Grazing;
                const V Mark=From+Clear*V::Dist(From,SightHit.ImpactPoint);
                if(V::DistSquared(Mark,SightHit.ImpactPoint)<Pad*Pad) {
                    const auto Seat=Trace(G.StrokePoint(Effort,0.,Clear),Mark,Pad,G.Body);
                    if(Seat.IsValidBlockingHit()&&Seat.GetComponent()==SightHit.GetComponent()) Aim=Clear;
                }
            }
        }
    }

    // The small prey in front of a growing creature can be entirely
    // below a horizontal swing. Follow its height, never its future path.
    const V Origin=G.Pos();
    double Closest=G.Radius()*5.32;
    for(const auto& [Body,Part]:Parts) {
        if(Part.Kind!=FPart::Prey&&Part.Kind!=FPart::Bird) continue;
        const V Focus=Body->GetComponentLocation()+Up*Part.Size.Z*(Part.Kind==FPart::Bird?0.:.17);
        const V Offset=Focus-Origin;
        double Dist=Offset.Size();
        if(Dist>=Closest||(Dir(Offset)|G.Facing)<.972) continue;
        // A small animal must also be under the cursor. Only bridge
        // parallax within the reach of the wrist, never a wide turn.
        if(Orbit()&&(Offset.GetSafeNormal()|Sight)<.974) continue;
        if(Trace(Origin,Focus,0,G.Body).GetComponent()!=Body) continue;
        Closest=Dist;
        Aim=Offset.GetSafeNormal();
        if(SelectedPrey) *SelectedPrey=Body;
    }
    return Aim;
}

bool FStreet::OverburdenAt(const FCreature& G,V At,double R,FHitResult* Seat) const
{
    // A beam may bridge one shoulder even when the head has clearance.
    // Probe the dome over both shoulders, keeping the previous ceiling
    // height. A light shard underneath cannot hide the load behind it.
    FCollisionQueryParams Query;
    Query.AddIgnoredComponent(G.Body);
    if(Held) Query.AddIgnoredComponent(Held);
    TArray<FOverlapResult> Caps;
    if(!World->OverlapMultiByChannel(Caps,At+Up*(.54*R+19.),FQuat::Identity,ECC_Visibility,
        FCollisionShape::MakeSphere(.79*R+19.),Query)) return false;
    for(const auto& Cap:Caps) {
        auto* M=Cap.GetComponent();
        if(!M||!Cap.bBlockingHit) continue;
        const auto* Piece=Parts.Find(M);
        const auto* Car=Coachwork.Find(M);
        if(!Car&&(!Piece||(Piece->Kind!=FPart::Loose&&Piece->Kind!=FPart::FallingSpan))) continue;
        if(!M->IsSimulatingPhysics()||M->GetMass()<=G.PhysicalMass()*.42) continue;
        V Contact;
        // A wall alongside the body also intersects the dome. Its
        // nearest point pushes sideways and supplies no downward load.
        if(ClosestBearing(M,Car,At,Contact)>0.&&Contact.Z-At.Z>.41*R) {
            if(ControlRun&& &G==&Player&&Piece) UE_LOG(LogTemp,Display,
                TEXT("Shoulder load %d %s %.1f kg size %s gap %.2f speed %.1f"),
                Frame-48,*Piece->Finish,M->GetMass(),*Piece->Size.ToCompactString(),V::Dist(At,Contact),M->GetPhysicsLinearVelocityAtPoint(Contact).Size());
            if(!Seat) return true;
            if(!Seat->GetComponent()||V::DistSquared(At,Contact)<V::DistSquared(At,Seat->ImpactPoint)) {
                Seat->Component=M;
                Seat->ImpactPoint=Contact;
            }
        }
    }
    return Seat&&Seat->GetComponent();
}

static double PadFriction(double Wetness)
{
    return FMath::Lerp(.97,.48,Wetness);
}

// A single leg past the centre cannot balance the whole animal.
static double TreadBalance(const FCreature& G,V Core,double Radius)
{
    return G.Plants.Num()==1?
        1.-.73*FMath::SmoothStep(.67,1.31,V::Dist2D(Core,G.Plants[0].Point)/Radius):1.;
}

double FStreet::TurnDrive()
{
    auto& G=Player;
    if(!G.UsesPads()||G.Plants.IsEmpty()) return Tune.Gravity;
    // The animation has replaced last frame's feet. Follow the actual
    // floor slots and measure their spring force at the current speed.
    G.RefreshPlants(false);
    const V Core=G.Pos(),Speed=G.Body->GetPhysicsLinearVelocity();
    double Torque=0.;
    const double Share=TreadBalance(G,Core,G.Radius())/FMath::Max(1,G.Plants.Num());
    for(const auto& Leg:G.Plants) {
        if(Leg.Index<6||Leg.Index>=10||!(G.SupportMask&(1<<Leg.Index))) continue;
        const double Load=G.Support(Leg,Speed)*G.PlantShare(Leg.Index);
        // Only shear in the plane of this tread can drive the turn.
        const V Tangent=Up^(Leg.Point-Core);
        Torque+=Load*V::VectorPlaneProject(Tangent,Leg.Normal).Size();
    }
    if(Torque<=0.) return Tune.Gravity;
    const double Drive=Torque*Share*PadFriction(Wet*Tune.WetSlip)/G.FreeRadius();
    return FMath::Min(double(Tune.Gravity),Drive);
}

// The floor, loose material and player share one owning actor. A UE
// component sweep drops the whole actor, including the slab above a
// grip and the road below a tread. Sweep each real hull and ignore
// only the two components that are already touching.
static void SweepLoad(UWorld* World,UPrimitiveComponent* Item,UPrimitiveComponent* Carrier,
    V Start,V End,TArray<FHitResult>& Contact,const FCollisionResponseParams* Filter=nullptr)
{
    FComponentQueryParams Query;
    const auto Response=Filter?*Filter:FCollisionResponseParams(Item->GetCollisionResponseToChannels());
    Query.AddIgnoredComponent(Item);
    Query.AddIgnoredComponent(Carrier);
    FPhysicsCommand::ExecuteRead(Item->BodyInstance.GetPhysicsActor(),[&](const FPhysicsActorHandle& Handle) {
        PhysicsInterfaceTypes::FInlineShapeArray Shapes;
        FPhysicsInterface::GetAllShapes_AssumedLocked(Handle,Shapes);
        TArray<FHitResult> Hits;
        for(const auto& Shape:Shapes) {
            if(!Shape.GetGeometry().IsConvex()) continue;
            const auto Hull=FPhysicsInterface::GetGeometryCollection(Shape);
            Hits.Reset();
            FPhysicsInterface::GeomSweepMulti(World,Hull,Item->GetComponentQuat(),Hits,
                Start,End,Item->GetCollisionObjectType(),Query,Response);
            Contact.Append(Hits);
        }
    });
}

void FStreet::Move(FCreature& G,const FInputFrame& Input,float Dt)
{
    // The incoming wrist will sweep the previous hand pose after Move
    // has advanced the guard clock and accepted this frame's buttons.
    if(&G==&Player) Counter.ClosingParry=G.Parry<=Dt&&G.Stun<=0.f?G.Parry:0.f;
    G.WadeCourse.Reset();
    if(G.Mass<=0) return;
    // HandleDebris can acquire a load in this same step. Cancel the
    // windup before releasing J can fire it. A missed reach stays free.
    FInputFrame I=Input;
    if(&G==&Player&&Held) {
        I.Strike=false;
        G.Charge=0.f;
    }
    if(MasonryRun&& &G==&Player) UE_LOG(LogTemp,Display,TEXT("Takeoff %.3f speed %.1f queued %.1f jump %d feet %d kg %.2f stunned %.3f"),
        Time,G.Body->GetPhysicsLinearVelocity().Z,G.ImpulseLeft.Z,I.Jump,G.Plants.Num(),G.Mass,G.Stun);
    G.RefreshPlants(false);
    // Opening the hand ends the lift. The shoulder still transmits
    // the opposite impulse until the last contact slice is paid.
    const bool CatchingLoad=G.SupportingLoad&&G.ContactLeft>0.f&&(G.ImpulseLeft|G.Facing)<0.;
    G.TransferImpact(Dt);
    G.WoundDelay=FMath::Max(0.f,G.WoundDelay-Dt);
    auto& Leak=G.Puncture;
    if(Leak.Remaining>0.f) {
        Leak.Remaining-=Dt;
        Leak.Next-=Dt;
        if(Leak.Next<=0.f&&G.Hide&&G.Pose.IsValidIndex(Leak.Vertex)) {
            const V At=G.Hide->GetComponentTransform().TransformPosition(G.Pose[Leak.Vertex]);
            const V Flow=G.Body->GetPhysicsLinearVelocity();
            const double Width=5.+3.*Leak.Remaining;
            Dirty|=G.CoatHide(At,Width*1.7,-Tune.BloodPickup);
            // Blood drains off the raised rim but pools in the bed.
            // Keep the wet sheen and any powder on top.
            for(int i:G.ExposedFascia) if(G.SkinFilm.IsValidIndex(i))
                G.SkinFilm[i].Y=FMath::Max(-.02,G.SkinFilm[i].Y);
            Dirty|=Bleed(At+Flat(Flow)*.09,Flow,Width*(1.+FMath::Min(1.,Flow.Size2D()/460.)),Width,.5f)!=nullptr;
            Leak.Next=.68f-.105f*Leak.Remaining;
        }
    }
    G.Stun=FMath::Max(0.f,G.Stun-Dt);
    if(G.Stun<=0.f) G.BluntDrive=V::ZeroVector;
    G.Cool=FMath::Max(0.f,G.Cool-Dt);G.Parry=FMath::Max(0.f,G.Parry-Dt);
    // E keeps the crawl while a directed strike clears the way.
    // Releasing E still braces the body for the overhead lift.
    // A neutral step between keys stops walking, not a low wind-up.
    // Keep its bearing only while that same charge and crawl continue.
    const bool HoldLow=I.Move.IsNearlyZero()&&G.Charge>0.f&&G.Strike.Z<.8;
    const bool Bore=I.Feed&&(HoldLow||!I.Move.IsNearlyZero())&&(G.Squeeze>0.||G.Trapped);
    const bool UnderLoad=G.Squeeze>0.f;
    if(G.HatchFold>0) {
        const float Fold=Stage==Landing||Stage==Feeding?G.FeedingFold():0.f;
        G.HatchFold=FMath::FInterpConstantTo(G.HatchFold,Fold,Dt,2.1f);
    }
    const auto Recovery=SqueezeThrough(G,I.Feed&&(!I.Strike||Bore),Dt,I.Move);
    float R=Recovery.Radius;
    if(FMath::Abs(R-G.Radius())>((UnderLoad||Recovery.Lift>0.)?.01f:.8f)||FMath::Abs(G.PhysicalMass()-G.Body->GetMass())>.1f) {
        G.Body->SetSphereRadius(R); G.Body->SetMassOverrideInKg(NAME_None,G.PhysicalMass(),true);
    }
    V P=G.Pos(), Speed=G.Body->GetPhysicsLinearVelocity();
    auto Ground=Trace(P,P-Up*(R+18),R*.19,G.Body);
    const bool Ready=G.ReadyToAct();
    auto LoadedStep=[&](const FCreature::FPlant& Foot) {
        return G.Support(Foot,Speed)>0;
    };
    bool Supported=Ground.bBlockingHit||G.Plants.ContainsByPredicate(LoadedStep);
    double Accel=G.Form==1?2800:G.Form==2?3150:1950;
    double Buoyant=0.,Deepest=0.;
    FFlood* SwimBank=nullptr;
    V SwimCurrent=V::ZeroVector;
    // The feet unload as the body floats. Do not let dry-ground braking
    // cancel the current when all support points are under water.
    for(auto& Flood:Bursts) {
        V Flow;
        const double Depth=Flood.ImmersionDepth(P,R,&Flow);
        if(Depth<=0.) continue;
        if(Depth>Deepest) {
            Deepest=Depth;
            SwimBank=&Flood;
            SwimCurrent=Flow;
        }
        Buoyant=FMath::Max(Buoyant,FMath::SmoothStep(.13,1.79,Depth/R));
        // Push exchanges both drag forces with the water. Submersion
        // still limits active propulsion separately from that impulse.
        Accel*=1.-.41*FMath::Clamp(Depth/(1.65*R),0.,1.);
    }
    // A heel extends against the floor while unfolding, even when the
    // rising body has unloaded its spring. Resolve this normal effort
    // before distributing the additional pressure of a loose roof.
    double RiseSupport=0.,RisePush=0.;
    const bool RecoveringCore=Recovery.Lift>0.&&Supported&&!G.Stun&&!I.Jump;
    if(RecoveringCore) {
        const double ThroughFeet=G.Plants.ContainsByPredicate([&](const FCreature::FPlant& Foot){
            return Foot.Floor.IsValid()&&Foot.Normal.Z>.45&&(P.Z-Foot.Point.Z)<R*1.44&&
                (P.Z-Foot.Point.Z)>.25*R;
        })?1.:0.;
        const double Gap=Ground.bBlockingHit&&!Ground.bStartPenetrating&&Ground.ImpactNormal.Z>.61?
            ((P-Ground.ImpactPoint)|Ground.ImpactNormal)/R:2.;
        RiseSupport=FMath::Max(ThroughFeet,1.-FMath::SmoothStep(1.005,1.08,Gap));
        RisePush=Recovery.Lift*RiseSupport*(1.-Buoyant);
    }
    const auto PileTread=G.Squeeze>0?PressAgainstPile(G,I.Move,Dt,Ground,RisePush):FCrawlBrace{};
    // Entering a landing with lateral momentum, the near feet brace
    // first. The trailing foot has to pass under the hip to arrest the
    // slide. Reuse the recovery step, with its ordinary tread checks.
    if(G.UsesPads()&&!G.Curl&&!G.Squeeze&&!G.Trapped&&!G.Pose.IsEmpty()&&
        !G.LandingLoad&&Ground.bBlockingHit&&!Ground.bStartPenetrating&&
        Ground.ImpactNormal.Z>.5) {
        V Arrival=Speed;
        if(auto* Floor=Ground.GetComponent();Floor&&Floor->IsSimulatingPhysics())
            Arrival-=Floor->GetPhysicsLinearVelocityAtPoint(Ground.ImpactPoint);
        const double ScaleSpeed=FMath::Sqrt(Tune.Gravity*R);
        if(Arrival.Z<-.61*ScaleSpeed&&Arrival.Size2D()>.57*ScaleSpeed) {
            const V Heading=Dir(Arrival);
            int Rear=INDEX_NONE;
            double Behind=.22*R;
            for(int i=0;i<4;i++) {
                if(G.Severed&(1<<i)) continue;
                if(G.Pads[i].StepTime>0.f) {Rear=INDEX_NONE;break;}
                if(G.Plants.ContainsByPredicate([&](const FCreature::FPlant& Foot) {
                    return Foot.Index==6+i&&G.Support(Foot,Speed)>0.;
                })) continue;
                const double Reach=(P-G.Feet[i+6])|Heading;
                if(Reach>Behind) {Rear=i;Behind=Reach;}
            }
            if(Rear!=INDEX_NONE) {
                auto& Heel=G.Pads[Rear];
                Heel.Release=G.Feet[Rear+6];
                Heel.CatchShift=(Flat(Arrival)*.243).GetClampedToMaxSize(.94*R);
                Heel.StartStep(Rear,Tune.Gravity);
                if(CounterRun) UE_LOG(LogTemp,Display,TEXT("Landing step %.3f pad %d distance %.1f cm swing %.3f"),
                    Time,Rear,Heel.CatchShift.Size(),Heel.StepTime);
            }
        }
    }
    if(Supported) G.Buckle=FMath::Max(0.f,G.Buckle-Dt*(.43f+.11f*G.Plants.Num()));
    FHitResult Overhead;
    bool Pinned=Supported&&OverburdenAt(G,P,G.Radius(),Ready&&I.Strike&&!Bore?&Overhead:nullptr);
    if(Pinned&&!G.Trapped&& &G==&Player) {
        UE_LOG(LogTemp,Display,TEXT("Trapped below loose rubble at %.2f"),Time);
    }
    G.Trapped=Pinned;
    G.Pressure=FMath::Max(0.f,G.Pressure-Dt*2.35f);
    G.Load=FMath::Max(G.Load,G.Pressure);
    G.Feeding=I.Feed&&Ready&&!I.Strike;
    // The guard and the striking arm are the same muscle. A timed
    // defence can abandon a windup, but cannot undo a released blow.
    if(I.Parry&&Ready&&G.Parry<=0.f) {
        G.Charge=0.f;
        G.Parry=G.ParryWindow(Tune.ParryTime);
    }
    G.Barb.Held=I.Pierce;
    if(G.Charge<=0.f&&G.Swing<=0.f&&G.Recovery<=0.f) G.Pierce=false;
    if(Ready&&G.Parry<=0.f&&I.Strike&&G.Energy>=10) {
        if(G.Charge<=0.f) G.Pierce=I.Pierce;
        UPrimitiveComponent* SelectedPrey=nullptr;
        V Aim=!Bore?WindupDirection(G,&SelectedPrey):HoldLow?G.Strike:(Dir(I.Move)+Up*.13).GetSafeNormal();
        if(&G==&Player&&Orbit()) HuntTarget=SelectedPrey;
        const float NextCharge=FMath::Min(G.ChargeLimit(),G.Charge+Dt/Tune.ChargeTime);
        if(Overhead.GetComponent()&&NextCharge>FCreature::LiftThreshold) {
            // A beam can pin one shoulder and leave clear sky over the
            // centre. Rest half a pad on that lip, only if the ordinary
            // upward stroke is empty and the same beam is first in reach.
            const V Offset=Overhead.ImpactPoint-P;
            const double Width=G.Radius()*G.StrikePad(NextCharge);
            if(Offset.SizeSquared2D()>Width*Width) {
                // At a low lip the outer part of the pad can still
                // catch the underside at the limit of an upward blow.
                // Stay just inside the 3:4 lifting cone and require the
                // actual sweep to meet the intended beam first.
                const double ReachAcross=FMath::Min(Offset.Size2D()-.5*Width,.749*Offset.Z);
                const V Tilt=(Up*Offset.Z+Dir(Offset)*ReachAcross).GetSafeNormal();
                auto SweepPad=[&](V Axis) {
                    return Trace(G.StrokePoint(NextCharge,0.,Axis),G.StrokePoint(NextCharge,1.,Axis),Width,G.Body);
                };
                if(Tilt.Z>.8&&!SweepPad(Up).bBlockingHit) {
                    const auto Seat=SweepPad(Tilt);
                    if(Seat.IsValidBlockingHit()&&Seat.GetComponent()==Overhead.GetComponent()) Aim=Tilt;
                }
            }
        }
        if(Bore&&!HoldLow&&G.UsesPads()) {
            // A low course can stop the belly while the raised wrist
            // misses it. Aim at that edge only if a real pad sweep can
            // reach it without first hitting the road or another piece.
            const V Heading=Dir(I.Move);
            const double Power=FMath::Min(1.,G.Charge+double(Dt)/Tune.ChargeTime);
            const double Width=R*G.StrikePad(Power);
            const double Reach=R*G.ReachScale(Power);
            const auto Stop=Trace(P,P+Heading*Reach,.91*R,G.Body,Held);
            const auto* Blocker=Parts.Find(Stop.GetComponent());
            const V Offset=Stop.ImpactPoint-P;
            const double Ahead=Offset|Heading;
            if(Blocker&&Blocker->Kind==FPart::Loose&&Stop.GetComponent()->IsSimulatingPhysics()&&
               !Stop.bStartPenetrating&&Ahead>.49*R&&Offset.Z<-.05*R&&
               Blocker->ContactMass>.21*G.PhysicalMass()) {
                auto Meets=[&](V Axis) {
                    const auto Path=Trace(P+Axis*(.65*R),P+Axis*Reach,Width,G.Body);
                    return Path.GetComponent()==Stop.GetComponent();
                };
                const V Lower=(Heading+Up*FMath::Max(-.36,(Offset.Z-.12*Width)/Ahead)).GetSafeNormal();
                if(!Meets(Aim)&&Meets(Lower)) {
                    Aim=Lower;
                    if(Review&&Demolition&& &G==&Player&&Frame%4==0)
                        UE_LOG(LogTemp,Display,TEXT("Lowered wrist %.2f against %s %.1f kg at %.1f cm pitch %.1f"),
                            Time,*Blocker->Finish,Blocker->ContactMass,Ahead,Aim.Rotation().Pitch);
                }
            }
        }
        if(G.Charge<=0.f) G.StrikeSeat={};
        if(G.Charge<=0||G.Trapped) G.Strike=Aim;
        else G.Strike=FMath::RInterpConstantTo(G.Strike.Rotation(),Aim.Rotation(),Dt,426.-321.*G.Charge).Vector();
        G.Charge=NextCharge;
    } else if(Ready&&G.Charge>0) {
        G.Power=G.Charge; G.Charge=0;G.Swing=FCreature::SwingDuration;G.Connected=false;
        if(Review&&Demolition&& &G==&Player&&G.Squeeze>0.&&G.Strike.Z<.8)
            UE_LOG(LogTemp,Display,TEXT("Crawl strike %.2f radius %.1f direction %s power %.2f"),Time,G.Radius(),*G.Strike.ToCompactString(),G.Power);
        G.Energy=FMath::Max(0.f,G.Energy-10-30*G.Power);
        Sound(TEXT("fold1"),P);
        // Sample the loaded stride before the lunge. A rolling release
        // can finish uncurling before the wrist reaches its target.
        G.StrikeRunIn=!G.Pierce&&!I.Dodge&&!I.Jump&&(I.Move|G.Strike)>.13&&BracedRise(G,Speed)?
            FMath::Max(.0,Flat(Speed)|G.Strike):0.;
        // Brace against the road when striking upwards from a pile.
        G.StrikeLiftLeft=0.;
        if(G.Trapped&&G.Strike.Z>.8) G.Body->AddImpulse(-Up*81,NAME_None,true);
        else {
            V ArmLunge=G.Strike*G.LungeSpeed(G.Power);
            if(ArmLunge.Z>0.&&!I.Jump&&BracedRise(G,Speed)) {
                G.StrikeLiftLeft=ArmLunge.Z;
                ArmLunge.Z=0.;
            }
            G.Body->AddImpulse(ArmLunge,NAME_None,true);
        }
    }
    bool Local=&G==&Player;
    G.SupportingLoad=Local&&((Held&&Supported&&(I.Move.IsNearlyZero()||ThrowTime>0.))||
        (CatchingLoad&&I.Move.IsNearlyZero()&&G.Plants.ContainsByPredicate(LoadedStep)));
    // At exhaustion the stance folds. Holding the key cannot recharge
    // it for another pulse of force while the player keeps pressing.
    const bool GuardHeld=Local&&I.Brace&&Ready&&Invasion.Learned(FInvasion::Guard);
    const bool BloomHeld=Local&&I.Bloom&&Ready&&Invasion.Learned(FInvasion::Bloom);
    G.Braced=GuardHeld&&G.Energy>0;
    const bool Bloom=BloomHeld&&G.Energy>0;
    G.Spread=FMath::Clamp(G.Spread+Dt*(Bloom?6.f:-5.f),0.f,1.f);
    // The spread touches each exposed body, independent of target lock.
    if(Bloom) for(auto* Foe:{&Rival,&Scout}) {
        if(!Foe->Body||Foe->Mass<=0.f) continue;
        const V Here=Foe->Pos();
        if(V::Dist(P,Here)<R*(1+1.6*G.Spread)+Foe->Radius()&&Trace(P,Here,0,G.Body).GetComponent()==Foe->Body)
            Foe->Body->AddForce(-Flat(Foe->Body->GetPhysicsLinearVelocity())*7,NAME_None,true);
    }
    // Both spring and sidestep need a loaded foot or the underside of
    // the core, including a lip outside the long steering probe. Release
    // the contact as soon as the core separates in the receiver's frame.
    auto LowerHull=[&](){return Trace(P,P-Up*(.16*R),.91*R,G.Body,Held);};
    UPrimitiveComponent* BellyDeck=nullptr;
    V BellyAt=V::ZeroVector,BellyOut=V::ZeroVector,BellySlip=V::ZeroVector;
    // Measure the purchase when the step is admitted, before a jump
    // or spring release can unload the same foot. Parallel impulses
    // on one deck act through a single centre of pressure.
    struct FStepDeck { UPrimitiveComponent* Floor; V Moment; double Load; };
    TArray<FStepDeck,TInlineAllocator<2>> StepDecks;
    double StepPressure=0.;
    auto StepSeat=[&](UPrimitiveComponent* Floor,V Point,double Load) {
        if(Load<=0.) return;
        StepPressure+=Load;
        if(!Floor->IsSimulatingPhysics()) return;
        for(auto& Deck:StepDecks) if(Deck.Floor==Floor) {
            Deck.Moment+=Point*Load;
            Deck.Load+=Load;
            return;
        }
        StepDecks.Add({Floor,Point*Load,Load});
    };
    auto CanStep=[&]() {
        if(G.Plants.ContainsByPredicate(LoadedStep)) {
            if(I.Dodge&&StepPressure<=0.) for(const auto& Leg:G.Plants)
                StepSeat(Leg.Floor.Get(),Leg.Point,G.Support(Leg,Speed)*G.PlantShare(Leg.Index));
            return true;
        }
        const auto Belly=LowerHull();
        auto* Surface=Belly.GetComponent();
        if(!Belly.IsValidBlockingHit()||!Surface||!Surface->IsPhysicsCollisionEnabled()||
           Belly.ImpactNormal.Z<=.5||V::Dist(P,Belly.ImpactPoint)>R+1.+UE_KINDA_SMALL_NUMBER) return false;
        V Relative=Speed;
        if(Surface->IsSimulatingPhysics()) {
            Relative-=Surface->GetPhysicsLinearVelocityAtPoint(Belly.ImpactPoint);
            BellyDeck=Surface;
            BellyAt=Belly.ImpactPoint;
            BellyOut=Belly.ImpactNormal;
            BellySlip=V::VectorPlaneProject(Relative,BellyOut);
        }
        return (Relative|Belly.ImpactNormal)<=UE_KINDA_SMALL_NUMBER;
    };
    if(Local&&I.Compress&&I.Sling) G.Spring=0.f;
    const bool HoldSpring=Local&&I.Compress&&!I.Sling&&Invasion.Learned(FInvasion::Spring);
    const bool TestSpring=Ready&&(HoldSpring||G.Spring>0.f);
    const bool SpringSeat=TestSpring&&CanStep();
    if(HoldSpring&&SpringSeat) {
        G.Spring=FMath::Min(1.f,G.Spring+Dt*1.35f);
    } else if(G.Spring>0) {
        if(SpringSeat&&G.Energy>=16) {
            G.Body->AddImpulse((Up*1240+G.Facing*510)*G.Spring*Tune.Jump,NAME_None,true);
            G.Energy-=16;
        }
        G.Spring=0;
    }
    if(Local&&I.Decoy&&Ready&&G.Mass>=21&&Invasion.Learned(FInvasion::Decoy)) {
        FPart Bait;
        Bait.Kind=FPart::Meat; Bait.Finish=TEXT("cut"); Bait.Size=V(65,49,42);
        Bait.MimicLife=6.f;
        if(CutLane(*this,G,Bait,44.)) {
            LaunchCut(*this,G,Bait,12.f,G.Facing*1240+Up*230,6.);
            UE_LOG(LogTemp,Display,TEXT("Shed %.2f kg of living bait"),Bait.Food);
        } else Announce(TEXT("NO ROOM TO SHED BAIT    /    STEP CLEAR"));
    }
    // Shift sends both a press and a hold on the first frame. Pay for
    // the step before continuous costs. Only a held key rolls onward.
    // A shoulder heave bears against the enclosing rubble instead.
    const bool Ram=G.Squeeze>0.f||G.Trapped;
    // The steering cast sees the road before touchdown. While Space
    // is held, share the dodge contact test between the cape and
    // roll so neither changes state until the feet or core bear.
    const bool StepReady=I.Dodge&&Ready&&G.Energy>=FCreature::DodgeCost;
    // A ram uses the key edge. While squeezed, the held key cannot
    // sustain a roll or keep the next shoulder stroke from recovering.
    const bool RollHeld=I.Roll&&!Ram;
    // With no feet down, the long steering cast can see the road a
    // whole hatchling radius early. Spend traction and rolling torque
    // only on the same physical contact that can take a sidestep.
    // The last fold can clear before any sole lands. A rising belly
    // already pressing the floor has paid its own extension stroke.
    // Both tripods can clear a ledge while it is still inside the
    // steering cast. A free belly cannot brake or turn against it.
    const bool CheckCore=G.Plants.IsEmpty()&&!Ram&&
        ((G.UsesPads()&&(G.Curl>0.f||RollHeld))||(Supported&&RisePush<=0.));
    const bool CheckBearing=CheckCore||(Local&&I.Glide)||(StepReady&&!Ram);
    const bool CanBear=CheckBearing&&(TestSpring?SpringSeat:CanStep());
    bool DriveContact=CheckCore?CanBear:Supported;
    const bool Dodging=StepReady&&(Ram||CanBear);
    if(Dodging) G.Energy-=FCreature::DodgeCost;
    if(GuardHeld||BloomHeld) G.Energy=FMath::Max(0.f,G.Energy-Dt*(BloomHeld?21:13));
    // TurnCounter owns the held wrist. Street routes no movement keys
    // here during a pivot, including the step that checks exhaustion.
    else if(!I.Strike&&!RollHeld&&!I.Dodge&&Ready&&!(Local&&Counter.Turning())&&
        !(Local&&I.Glide&&Invasion.Learned(FInvasion::Flight)))
        G.Energy=FMath::Min(100.f,G.Energy+Dt*Tune.Recovery);
    // A held roll must not keep drawing the toes into the mantle
    // through takeoff. Unfold them during the dip, while the two-link
    // solve can still find a real tread below a rising core.
    const float CoilBefore=G.Curl;
    const bool OpeningJump=G.UsesPads()&&(I.Jump||G.JumpBuffer>0.f||G.Preload>0.f);
    // The rolling core lifts its own pads. Keep that motion through
    // the transfer from toe to belly. Only contact supplies torque.
    const bool RollingOn=I.Roll&&!OpeningJump&&CoilBefore>G.HatchFold&&Supported;
    const bool Sharing=Local&&G.UsesPads()&&Web.Opening>0.f;
    // A takeoff has first claim on the shoulders. The feet must be
    // out before thrust. Otherwise share the return as well as the roll.
    // In free flight, extending the ribs opens the body in the
    // same direction. There is no return stroke to reserve yet.
    const bool Returning=!I.Glide||CanBear||RollingOn||(Supported&&G.LandingLoad>0.f);
    const float ReelTime=Sharing&&Returning&&!OpeningJump?Web.Opening/FWeb::ReelRate:0.f;
    const double RollGain=G.Roll(Dt,I.Move,RollHeld&&!OpeningJump&&!I.Dodge&&Local&&(CanBear||RollingOn||!I.Glide)&&!Held&&!G.Feeding&&!G.Braced&&
        G.Stun<=0&&G.Swing<=0&&!G.Spring,I.Glide?CanBear:DriveContact,Wet*Tune.WetSlip,Tune,ReelTime);
    const bool TurningWrist=Local&&Counter.Turning();
    const bool Pivot=TurningWrist&&Supported&&!G.Plants.IsEmpty();
    const bool OpenStride=G.UsesPads()&&!G.Curl&&!G.Squeeze&&!G.Trapped&&!G.Preload&&!I.Jump&&
        !G.Swing&&!Pivot&&Dt>0.f&&(!Local||(!Strand.Stuck&&!Strand.Climbing));
    const bool SwimStance=OpenStride&&Buoyant>0.&&SwimBank;
    // A falling tread can still carry the print after the spring unloads.
    // Let the water take the stroke only once both toe and belly are free.
    if(SwimStance&&DriveContact&&!G.Plants.IsEmpty()&&RisePush<=0.)
        // SpringSeat admitted the spring at its previous length. A cancelled
        // charge can put the heel back under load before this stroke.
        DriveContact=CheckBearing&&!TestSpring?CanBear:CanStep();
    const bool PendingSwim=SwimStance&&!DriveContact;
    G.Wading=FMath::FInterpTo(G.Wading,float(FMath::Sqrt(Buoyant)),Dt,8.f);
    V Want=I.Move*G.DriveSpeedLimit();
    if(G.Severed&&G.UsesPads()) {
        // During recovery a missing pad cannot push off. The remaining
        // working strokes pull the torso forward in separate surges.
        const int Remaining=4-FMath::CountBits64(uint64(G.Severed));
        const double Pull=.5-.5*FMath::Cos(G.Phase*2.83*FMath::Max(Remaining,1));
        const double Coverage=Remaining*.25;
        Want*=((.26+.73*Coverage)*(.58+.42*Pull))*(1.-G.Buckle*.49);
        if(G.Plants.IsEmpty()&&Supported&&!PendingSwim) Accel*=.24;
    }
    const double DriveCurl=FMath::Max(0.f,G.Curl-G.HatchFold);
    if(DriveCurl>0) {
        const double Scale=FMath::Clamp(FMath::Sqrt(100./G.Mass),.41,1.3);
        Want=FMath::Lerp(Want,I.Move*1680.,DriveCurl);
        Accel*=1.-DriveCurl*(1.-Scale*.57);
    }
    if(G.SupportingLoad) Accel*=1.34;
    if((G.Form==1&&I.Strike)||G.Spring>0||G.Braced||Bloom) Want=V::ZeroVector;
    if(&G==&Rival&&Stake.Graft>0) Want*=.88;
    Want*=(1.-G.Load*.58)*(1.-.59*G.Wading);
    const bool FoldPace=G.Squeeze>0&&!G.Stun&&!G.Braced;
    const bool CrawlStroke=FoldPace&&!G.Swing;
    if(FoldPace) {
        // Pull with the leading palm, then drive off the trailing heel.
        // A belly can still drag the creature through a narrow gap.
        // A slipping sole, airborne paw or moving chip buys less travel.
        double Pull=1.;
        if(G.UsesPads()) {
            double Front=0.,Rear=0.;
            const V Heading=I.Move.GetSafeNormal2D();
            for(const auto& Leg:G.Plants) {
                if(Leg.Index<6||Leg.Index>=10) continue;
                auto* Floor=Leg.Floor.Get();
                const bool Hand=Leg.Index<8;
                const double Reach=((Leg.Point-P)|Heading)*(Hand?1.:-1.)/G.FreeRadius();
                const double Load=G.Support(Leg,Speed)*G.PlantShare(Leg.Index);
                const double Stance=FMath::SmoothStep(.0,double(Tune.Gravity),Load);
                const double Purchase=Floor&&Floor->IsSimulatingPhysics()?
                    FMath::Min(1.,2.*Floor->GetMass()/G.PhysicalMass()):1.;
                double& End=Hand?Front:Rear;
                End=FMath::Max(End,Stance*Purchase*FMath::SmoothStep(-.16,.52,Reach));
            }
            Pull=.36+.39*Front+.25*Rear;
        }
        // The striking palm cannot buy a crawl stroke, but the hips
        // are still folded. Keep the lunge and the rear leg's impulse
        // separate from the speed requested by steering.
        const V CrawlTarget=I.Move*(420.*Pull);
        Want=FMath::Lerp(Want,CrawlStroke?CrawlTarget:Want.GetClampedToMaxSize(CrawlTarget.Size2D()),double(G.Squeeze));
        if(CrawlStroke) Accel+=G.Squeeze*2070.*Pull;
    }
    const double Gait=StridePace(G,Tune);
    // Resolve intent before scaling the gait. A full crawl at hatchling
    // pace is slower than the adult step threshold, even on dry stone.
    // Keep the effects of lost pads, grip and fatigue on each stroke.
    const bool PressingForward=Want.Size2D()>106.;
    Want*=Tune.RunSpeed*Gait;
    // The rolling rim and the linear drive share a ground speed,
    // including the first tuck and the pace gained with limb length.
    if(RollGain>0.) {
        const V TargetSpin=(Up^Want)/G.Radius();
        const V Spin=G.Body->GetPhysicsAngularVelocityInRadians();
        G.Body->AddTorqueInRadians((TargetSpin-Spin).GetClampedToMaxSize(18.)*RollGain,NAME_None,true);
    }
    // The catching foot arrests the sidestep. Do this through the same
    // ground reaction as locomotion, so a moving support takes the force.
    // In the air there is no plant to brake the body.
    double Response=G.SupportingLoad?7.1:FCreature::DriveResponse;
    // A broad stance lets the forward tripod catch a run. Keep
    // the same acceleration limit, surface grip and exchange with
    // moving supports. A trailing toe cannot do the same work.
    if(!G.UsesPads()&&Want.IsNearlyZero()&&Supported&&G.Plants.Num()>=2) {
        const V Forward=Dir(Speed);
        double Brace=0.;
        for(const auto& Leg:G.Plants)
            Brace=FMath::Max(Brace,((Leg.Point-P)|Forward)/R);
        Response+=7.2*FMath::SmoothStep(.18,1.08,Brace);
    }
    if(Pivot) {
        const double FeetDown=FMath::Min(1.,double(G.Plants.Num())*.5);
        const double LoadRatio=FMath::Min(1.7,Rival.PhysicalMass()/G.PhysicalMass());
        Response+=FeetDown*10.4;
        Accel*=1.+FeetDown*(.84+LoadRatio);
    }
    double Climb=0.,StepSpeed=0.;
    auto StepThrust=[&](double UpSpeed) {
        return FMath::Clamp((StepSpeed-UpSpeed)*12.,0.,2480.)*(1.-Buoyant);
    };
    if(Supported&&G.UsesPads()&&!G.Curl&&!G.Stun&&!I.Jump&&PressingForward) {
        const V Heading=Dir(Want);
        if((Speed|Heading)<314.) {
            const double Rise=StepRise(G,Heading);
            if(Rise>0.) {
                // Both the sole and the belly can push off a tread,
                // provided the upward sweep found room for the core.
                StepSpeed=FMath::Sqrt(2.*Tune.Gravity*Rise);
                // Wet paving limits shear in Drive. It cannot remove
                // the normal reaction that lifts a planted leg. Weight
                // transfer, slope and moving debris limit this push below.
                Climb=StepThrust(Speed.Z);
                if(Review&&Frame%6==0&&Climb>0.)
                    UE_LOG(LogTemp,Display,TEXT("Stepping over %.1f cm at %.2f with %d plants, %s %.2f kg at %.1f cm/s"),
                        Rise,Time,G.Plants.Num(),&G==&Player?TEXT("player"):TEXT("opponent"),G.Mass,Want.Size2D());
            }
        }
    }
    const double WalkRise=Climb;
    const bool Vault=G.Form==2;
    auto WithinStroke=[&](const FCreature::FPlant& Leg) {
        return Leg.Floor.IsValid()&&Leg.Normal.Z>=.45&&P.Z-Leg.Point.Z<=R*(Vault?2.35:1.55);
    };
    // A heel can still extend after the passive spring unloads. Resolve
    // this before choosing either the deck or the water for the stroke.
    const bool WetExtension=PendingSwim&&Climb>0.;
    auto FootStep=[&](const FCreature::FPlant& Foot) {
        if(!WetExtension) return Climb;
        const int Paw=Foot.Index-6;
        if(!WithinStroke(Foot)||Paw<0||Paw>=4||(G.Severed&(1<<Paw))||!(G.SupportMask&(1<<Foot.Index))) return 0.;
        const auto& Hold=G.Pads[Paw];
        if(Hold.StepTime>0.f||Hold.Support!=Foot.Floor||Hold.Instance!=Foot.Instance) return 0.;
        if(!Foot.Floor->IsSimulatingPhysics()) return Climb;
        const double DeckZ=Foot.Floor->GetPhysicsLinearVelocityAtPoint(Foot.Point).Z;
        return FMath::Min(Climb,StepThrust(Speed.Z-DeckZ));
    };
    if(WetExtension) DriveContact=G.Plants.ContainsByPredicate([&](const FCreature::FPlant& Foot) {
        return Foot.ExtensionLoad(FootStep(Foot),(P.Z-Foot.Point.Z)/R)>0.;
    });
    const bool FreeSwim=SwimStance&&!DriveContact;
    double Grip=DriveContact?G.SurfaceGrip(Wet*Tune.WetSlip):.22;
    Grip*=1.-.91*Buoyant;
    if(G.Form==1||G.Form==2) Grip*=.35+.65*FMath::Min(1.f,G.Plants.Num()/3.f);
    if(CrawlStroke) Grip=FMath::Max(Grip,double(G.Squeeze)*.81);
    // As the water takes the load, follow its frame at the same rate.
    // The first wet sliver must not impose the full stream velocity.
    const V SteeringTarget=FreeSwim?Want+SwimCurrent*Buoyant:Want;
    auto MotorResponse=[&](V Delta) {
        return (Delta*Response).GetClampedToMaxSize(Accel)*Grip*(1-.37*G.Limp)/Tune.MonsterInertia;
    };
    auto DriveAt=[&](V Velocity) { return MotorResponse(SteeringTarget-Flat(Velocity)); };
    const V RoadDrive=DriveAt(Speed);
    V Drive=RoadDrive;
    // A released swing carries its velocity through the apex. No
    // movement input in free flight is not a request for air braking.
    if(Local&&!DriveContact&&I.Move.IsNearlyZero()&&Buoyant<.01) Drive=V::ZeroVector;
    // A ground sweep extends below the feet. As the tendon lifts the
    // body, a hit can outlast the last loaded toe by several frames.
    // Use the same transverse input through the whole transition.
    const bool Swinging=Local&&Strand.Stuck&&!Strand.Climbing;
    V SwingDrive=Swinging?V::VectorPlaneProject(I.Move,Strand.PullAxis)*(615./Tune.MonsterInertia):V::ZeroVector;
    const double LineShare=Swinging&&Supported&&!G.Squeeze&&!G.Curl&&!G.Preload&&!I.Jump?
        Strand.SupportedWeight(G.Body->GetMass()*Tune.Gravity):0.;
    if(Local&&Strand.Climbing&&!DriveContact) Drive=V::ZeroVector; // wall contact drives the feet
    else if(Swinging&&!DriveContact) Drive=SwingDrive;
    double Ability=1.;
    if(G.InjuredStance()) {
        const double Loss=G.UsesPads()?.155*FMath::CountBits64(uint64(G.Severed)):.121*FMath::CountBits64(uint64(G.TendonCuts));
        double PushOff=(1.-Loss)*(.74+.26*FMath::Sin(G.Phase*2.35));
        // A missing plant reduces forward propulsion and pulls the step
        // toward the injured side until the other feet can arrest the fall.
        Ability=PushOff*(1.-.41*G.Lean.Size())*(1.-G.Buckle*.69);
        Drive*=Ability;
        SwingDrive*=Ability;
        if(DriveContact) Drive+=(Up^G.Facing)*(G.Lean.Y*FMath::Min(614.,Speed.Size2D()*1.25));
    }
    // The wrist supplies the pull. Only a loaded foot can oppose it.
    const bool Caught=Counter.Turning()&& &G==&Rival;
    if(Caught) Drive=V::ZeroVector;
    // Resolve traction along the surface. The leg transmits thrust to the hip,
    // with an opposing load at the foot. Applying thrust to the bottom of the
    // spherical belly instead makes it roll backwards against the road.
    const bool GrowthStroke=RecoveringCore&&!UnderLoad;
    if(RecoveringCore) {
        Climb=FMath::Max(Climb,RisePush);
        if(Review&&Demolition&& &G==&Player&&Frame%2==0)
            UE_LOG(LogTemp,Display,TEXT("Standing push %.3f radius %.1f contact %.2f drive %.1f speed %.1f"),
                Time,R,RiseSupport,Climb,Speed.Z);
    }
    // A plant can push hard against an immovable object even when
    // distance travelled (and therefore the running phase) is zero.
    V Bearing=V::ZeroVector;
    if(Supported&&G.UsesPads()&&!G.Curl&&!G.Squeeze&&!G.Stun&&
       PressingForward&&Speed.Size2D()<244.&&Climb==0.) {
        const V Direction=Dir(Want);
        const auto Contact=Trace(P,P+Direction*(R*.57),R*.71,G.Body);
        if(Contact.bBlockingHit&&FMath::Abs(Contact.ImpactNormal.Z)<.42) {
            const V Normal=Dir(Contact.ImpactNormal);
            const double Thrust=FMath::Max(0.,-(Drive|Normal));
            const double StallWeight=1.-FMath::SmoothStep(39.,244.,Speed.Size2D());
            Bearing=-Normal*(StallWeight*FMath::Min(1.,Thrust/1540.));
        }
    }
    // A trapped heave points overhead. The horizontal stick still
    // has to drive into the stance. Once the hand lets go it cannot
    // restart the shove on the remaining recovery time.
    const bool PressUp=G.Trapped&&G.Strike.Z>.8&&G.Connected&&G.Power>FCreature::LiftThreshold&&
        (G.Swing==G.ContactTime||G.Shove>0.f)&&(I.Move|G.Facing)>.13&&
        !I.Feed&&!I.Strike&&!I.Parry&&!I.Lift&&!I.Brace&&!I.Roll&&!I.Dodge;
    const double Balance=TreadBalance(G,P,R);
    const double TreadShare=G.Plants.IsEmpty()?0.:G.Body->GetMass()/G.Plants.Num()*Balance;
    const bool PressContact=Supported&&!G.Curl&&!I.Jump&&(PressUp||(I.Move|G.Strike)>.13);
    FVector2D PalmGrip=FVector2D::ZeroVector;
    if(PressContact&&G.Squeeze>0.&&G.UsesPads()&&G.Connected&&G.DrivingStroke()&&!PressUp) {
        // A leading palm pulls the chest towards the checked wrist.
        // Reserve steering first, using the same compression and tread
        // mass as the leg solve. Never spend the waterborne share.
        for(const auto& Leg:G.Plants) {
            const int Palm=Leg.Index-6;
            auto* Tread=Leg.Floor.Get();
            if(Palm<0||Palm>1||!Tread||!(G.SupportMask&(1<<Leg.Index))) continue;
            const auto& Pad=G.Pads[Palm];
            if(Pad.StepTime>0.f||Pad.Support.Get()!=Tread||Pad.Instance!=Leg.Instance) continue;
            const double Ahead=((Leg.Point-P)|Flat(G.Strike))/G.FreeRadius();
            if(Ahead<=0.) continue;
            const double Mass=Tread->IsSimulatingPhysics()?FMath::Min(TreadShare,double(Tread->GetMass())):TreadShare;
            const double Compression=G.Support(Leg,Speed)*(1.-Buoyant);
            const double Steering=V::VectorPlaneProject(Drive,Leg.Normal).Size();
            const double Spare=FMath::Max(.0,PadFriction(Wet*Tune.WetSlip)*Compression-Steering);
            PalmGrip[Palm]=Mass*Spare*G.Squeeze*FMath::SmoothStep(.0,.52,Ahead);
        }
    }
    G.Shove=PressContact?DriveThrough(G,Grip*(1.-Buoyant),Dt,PalmGrip):0.;
    // DriveThrough already paid the vertical reaction. Only horizontal
    // resistance can move a heel along the ground.
    if(G.Shove>0.f&&!PressUp) Bearing=G.Strike*G.Shove;
    const double ShoulderBlend=1.-FMath::Exp(-Dt*(Bearing.IsNearlyZero()?9.:14.));
    G.Resistance=FMath::Lerp(G.Resistance,Bearing,ShoulderBlend);
    const double Pressure=G.Resistance.Size();
    const double Transferred=G.HindLoad;
    G.HindLoad=0.;
    // Shoulder strain relaxes after the stick is released. Only live
    // thrust against the obstruction can keep loading the rear pads.
    const bool Bracing=Pressure>.24&&!Bearing.IsNearlyZero()&&G.UsesPads()&&G.Plants.Num()>=3;
    FTransform Rear[2];
    if(Bracing) {
        for(int k=2;k<4;++k) {
            auto& Pad=G.Pads[k];
            if(!AttachmentFrame(Pad.Support.Get(),Pad.Instance,Rear[k-2])) Pad.Support.Reset();
        }
        if(G.PadSlip>.23&&G.Pads[2].Support.IsValid()&&G.Pads[3].Support.IsValid()&&
           G.Pads[2].StepTime<=0.f&&G.Pads[3].StepTime<=0.f) {
            const auto& Scan=LoadScan(G.Anatomy)[0];
            auto Offset=[&](int k) {
                const auto& Foot=G.Pads[k];
                const V Plant=Rear[k-2].TransformPosition(Foot.Local);
                return Flat(G.Hide->GetComponentTransform().TransformPosition(Scan.Pads[k])-Plant);
            };
            const V A=Offset(2),B=Offset(3);
            const int Heel=Transferred>0.?2:Transferred<0.?3:(A|G.Resistance)>(B|G.Resistance)?2:3;
            // Roll weight onto the other haunch before toe-off. The
            // same split drives support forces and the pelvic spring.
            G.HindLoad=(Heel==2?1.:-1.)*FMath::SmoothStep(.23,.48,G.PadSlip);
            // The stance foot has to take the weight before its partner
            // can leave. A timer alone can pick up the loaded leg while
            // the haunch is still moving across from the previous step.
            const auto& Stance=G.Pads[5-Heel];
            const V Fixed=Rear[3-Heel].TransformPosition(Stance.Local);
            const double Width=((Fixed-P)|(Up^G.Facing))/R;
            const double Transfer=G.HipShift.Y*FMath::Sign(Width);
            if(G.PadSlip>.57&&Transfer>=FMath::Min(.19,.28*FMath::Abs(Width))) {
                auto& Pad=G.Pads[Heel];
                Pad.Release=Rear[Heel-2].TransformPosition(Pad.Local);
                Pad.CatchShift=((Heel==2?A:B)+G.Resistance*(R*.085)).GetClampedToMaxSize(.49*R);
                Pad.StartStep(Heel,Tune.Gravity);
                G.PadSlip=0.;
                if(SidewalkRun&& &G==&Player) UE_LOG(LogTemp,Display,
                    TEXT("Brace %.2f under %.2f load, heel %d regains %.1f cm, hip offset %.1f cm"),Time,Pressure,Heel,Pad.CatchShift.Size(),G.HipShift.Y*R);
            }
        }
    } else G.PadSlip=0.;
    if(Pivot&&G.UsesPads()&&(G.SupportMask&0x300)==0x300) {
        // The outside heel catches the slide. As the wrist crosses
        // the hips, roll the weight onto the opposite planted foot.
        const V Lateral=Up^G.Facing;
        const double Across=(G.Feet[9]-G.Feet[8])|Lateral;
        const double Side=FMath::Sign(Across)*Counter.PlantSide;
        const double Turn=FMath::SmoothStep(12.,73.,Counter.Arc);
        G.HindLoad=Side*FMath::Lerp(-.77,.68,Turn);
    }
    // On a neutral landing, let the body coast until the recovering
    // pads can take weight. Chaos already resists any belly contact.
    // A stunned animal cannot drive against a floor merely within
    // reach of the feeler. Chaos already accounts for belly friction.
    // As its feet come down, only the loaded pads can arrest the slide.
    const bool Stagger=G.Stun>0.f&&!G.Curl&&!G.Squeeze;
    // A wave can carry an idle body even while the floor probe still
    // sees the street. Only seated feet can brake relative to that floor.
    // Use the same command that produced Drive. No second thrust here.
    // The solved ankle feeds its actual velocity to FWaterLeg next tick.
    if(OpenStride&&Buoyant>0.) G.WadeCourse=Flat(Want);
    const bool WaterContact=!G.WaterImpulse.IsNearlyZero()&&OpenStride&&!Stagger;
    const bool WaterBrake=WaterContact&&I.Move.IsNearlyZero();
    const bool LandingBrake=Caught||WaterBrake||Stagger||((G.UsesPads()||G.Form==2)&&G.LandingLoad>0.&&I.Move.IsNearlyZero()&&
        !G.Swing&&!Pivot&&!G.Squeeze);
    const bool NeutralTread=OpenStride&&!LandingBrake&&I.Move.IsNearlyZero();
    const V WaterAxis=WaterContact?G.WaterImpulse.GetSafeNormal():V::ZeroVector;
    // Retain only the part of this step's driving force which the
    // passive sole could not transmit. A powered extension below can
    // spend it against a real launch impulse on the very same foot.
    V LaunchTangent[4]={V::ZeroVector,V::ZeroVector,V::ZeroVector,V::ZeroVector};
    G.BrakeBend=0.;
    double BrakePower=0.;
    double HeldShear=0.,TreadSlip=0.,TreadLoad=0.;
    // Lift against a loaded tread over the same outward travel as the
    // wrist. Lost purchase or a stopped wrist ends the push. Never bank
    // the fraction that a loose or oblique support cannot transmit.
    double StrikeRise=0.;
    if(G.StrikeLiftLeft>0.) {
        if(G.Swing<=.16f||G.Connected||G.Stun||G.Curl||G.Squeeze||G.Trapped||G.Preload||I.Jump||
           !G.Plants.ContainsByPredicate(LoadedStep)) G.StrikeLiftLeft=0.;
        else if(Dt>0.f) {
            const double OutTime=(G.Swing-.16f)/G.StrokeRate();
            const double StanceSlice=G.StrikeLiftLeft*FMath::Min(1.,Dt/OutTime);
            G.StrikeLiftLeft-=StanceSlice;
            StrikeRise=StanceSlice/Dt*(1.-Buoyant);
        }
    }
    const bool FeelCrawl=Local&&CrawlStroke&&I.Feed&&!I.Move.IsNearlyZero()&&!I.Strike&&!Dodging&&
        !I.Jump&&!G.Preload&&!G.Curl&&!Pivot&&!LandingBrake&&Supported&&!G.Plants.IsEmpty();
    V CrawlShear=V::ZeroVector;
    if(!Supported||G.Plants.IsEmpty()||FreeSwim) {
        // A heel can still have a print on a receding surface. This
        // movement paid no reaction through the previous support.
        for(auto& Leg:G.Plants) {
            Leg.NormalForce=0.;
            if(TurningWrist) Leg.TurnPressure=0.;
        }
        if(LandingBrake) Drive=V::ZeroVector;
        else if(LineShare>0.) Drive=FMath::Lerp(Drive,SwingDrive,LineShare);
        else if(G.UsesPads()&&!Caught&&DriveContact&&G.Plants.IsEmpty()) {
            // Before the first print the belly drives against the same
            // point used for braking, or the tread lifting a growing core.
            const bool Coasting=I.Move.IsNearlyZero();
            const bool RisingTread=!CheckCore&&!Coasting&&GrowthStroke&&RisePush>0.&&
                Ground.IsValidBlockingHit()&&Ground.ImpactNormal.Z>.61;
            auto* Deck=RisingTread?Ground.GetComponent():CheckCore&&CanBear?BellyDeck:nullptr;
            if(Deck&&Deck->IsSimulatingPhysics()) {
                const V At=RisingTread?V(Ground.ImpactPoint):BellyAt;
                const V Out=RisingTread?V(Ground.ImpactNormal):BellyOut;
                // Preserve world steering and any independent injury pull.
                // Only a released stick arrests slip in the tread frame.
                Drive-=RoadDrive*Ability;
                const V Request=V::VectorPlaneProject((Coasting?DriveAt(BellySlip):RoadDrive)*Ability,Out);
                if(!Request.IsNearlyZero()) {
                    const double Kg=G.Body->GetMass();
                    const double DeckKg=PointMass(Deck->BodyInstance,At,Request.GetSafeNormal());
                    const V Shear=Request*(Coasting?DeckKg/(Kg+DeckKg):FMath::Min(1.,DeckKg/Kg));
                    Drive+=Shear;
                    Deck->AddForceAtLocation(-Shear*Kg,At);
                }
            }
        }
        if((G.Squeeze>0||RecoveringCore)&&Climb>0.&&Ground.bBlockingHit&&Ground.ImpactNormal.Z>.61) {
            UPrimitiveComponent* Floor=Ground.GetComponent();
            const double Kg=G.Body->GetMass();
            V Standing=Up*(G.Squeeze>0?Climb:RisePush);
            if(Floor->IsSimulatingPhysics()) {
                const double FractionPaid=FMath::Min(1.,Floor->GetMass()/Kg);
                Standing=Standing*FractionPaid+PileTread.Backing(Standing,FractionPaid);
                Floor->AddForceAtLocation(-Standing*Kg,Ground.ImpactPoint);
            }
            Drive+=Standing;
        }
        if(FreeSwim) {
            if(!Want.IsNearlyZero()) SwimBank->Paddle(G,R,SteeringTarget,Drive,Dt);
        } else G.Body->AddForce(Drive,NAME_None,true);
    } else {
        const double Share=TreadShare;
        // A loaded rear leg extends against the street through the
        // outbound stroke. It cannot keep pushing after contact, while
        // airborne or once the body is already outrunning the stroke.
        const V Forward=Flat(G.Strike);
        const double Advance=Speed|Forward;
        const double Stroke=G.Swing>.16f&&!G.Connected?
            G.StrokeRate()*FMath::Sin(PI*(.32-double(G.Swing))/.16):0.;
        const double Push=FMath::Max(0.,Stroke)*G.Power*Grip*(1.-FMath::SmoothStep(230.,683.,Advance));
        double ArrestPower=0.;
        double StepLoad=0.,TreadMass=0.,HeelSlip=0.;
        const bool WetCrawl=Buoyant>0.&&G.Squeeze>0.&&G.UsesPads()&&!G.Curl;
        const bool Crawling=CrawlStroke&&G.UsesPads()&&!G.Curl&&!Pivot&&!LandingBrake&&!I.Move.IsNearlyZero();
        struct FGripReserve {const FCreature::FPlant* Foot; V Hip,Along; double SpareKg;};
        TArray<FGripReserve,TInlineAllocator<4>> Reserve;
        double UnloadedKg=0.,AvailableKg=0.;
        for(auto& Foot:G.Plants) {
            auto* SurfaceBody=Foot.Floor.Get();
            double WetCompression=0.;
            double Weight=G.Support(Foot,Speed,WetCrawl?&WetCompression:nullptr)*(1.-Buoyant);
            const double PlantHeight=(P.Z-Foot.Point.Z)/R;
            double Press=Foot.ExtensionLoad(Weight>0.?FMath::Max(Climb,StrikeRise):FootStep(Foot),PlantHeight);
            if(GrowthStroke) {
                // Free expansion already asks for gravity and a target
                // rise speed. Credit the spring without spending any
                // independent ledge or strike effort.
                const double LegRise=Weight>0.?FMath::Max(WalkRise,StrikeRise):WalkRise;
                Press=FMath::Max(Press-Weight,Foot.ExtensionLoad(LegRise,PlantHeight));
            }
            const double Behind=FMath::SmoothStep(.04,.64,((P-Foot.Point)|Forward)/R);
            const V LegDrive=Forward*(Push*Behind*FMath::Min(2.84*Weight,3890.));
            const bool Mobile=SurfaceBody->IsSimulatingPhysics();
            const V DeckV=Mobile?SurfaceBody->GetPhysicsLinearVelocityAtPoint(Foot.Point):V::ZeroVector;
            const V Hip=P+Flat(Foot.Point-P).GetClampedToMaxSize(R*.47);
            const bool Damping=Balance<1.&&Weight>0.&&Dt>0.f&&Foot.Index>=0&&Foot.Index<16&&
                (G.SupportMask&(1<<Foot.Index));
            const V HipV=Caught||Damping?G.Body->GetPhysicsLinearVelocityAtPoint(Hip):Speed;
            // Under a wrist pull the hip can slide backwards even as
            // the centre advances. Brake at the two points that take
            // the force, including downhill motion on a tilted tread.
            const V SlipV=LandingBrake?V::VectorPlaneProject((Caught?HipV:Speed)-DeckV,Foot.Normal):V::ZeroVector;
            const V FootDrive=Caught?MotorResponse(-SlipV)*Ability:
                NeutralTread&&Mobile?Drive+(DriveAt(Speed-DeckV)-RoadDrive)*Ability:Drive;
            // A planted pad can touch without taking load as the hips
            // rise. Fade its drive on the same pressure curve as crawl.
            // Landing already limits shear to the available friction.
            double Tread=FMath::Lerp(1.,FCreature::FPlant::Purchase(Weight+Press,Tune.Gravity),
                G.UsesPads()&&!LandingBrake?1.:double(G.Squeeze));
            const double Available=FMath::Max(.0,PadFriction(Wet*Tune.WetSlip)*(Weight+Press));
            // A glancing sole gets sliding friction. As most of the pad
            // seats, let the active grip take over. The counter already
            // computes its own sliding brace against the incoming load.
            if(G.UsesPads()&&!Pivot&&!LandingBrake&&Tread>0.&&Tread<1.) {
                const double TreadDemand=V::VectorPlaneProject(FootDrive,Foot.Normal).Size();
                if(TreadDemand*Tread>Available)
                    Tread=FMath::Lerp(Available/TreadDemand,Tread,FMath::SmoothStep(.5,1.,Tread));
            }
            // The dry fraction already paid for its share of spring
            // travel. Only the remaining compression can buy more
            // crawl traction. The strike keeps its original effort.
            if(WetCompression>0.) {
                const double Added=WetCompression*Buoyant;
                Weight+=Added;
                if(!G.Stun&&!I.Move.IsNearlyZero()&&Tread<1.) {
                    const double Demand=V::VectorPlaneProject(Drive,Foot.Normal).Size();
                    const double Limit=FMath::Max(.0,FMath::Min(double(Tune.WetGrip),PadFriction(Wet*Tune.WetSlip)));
                    if(Demand>0.) Tread=FMath::Min(1.,Tread+Limit*Added/Demand);
                }
            }
            // Apply the same force to both bodies, including loose or
            // moving supports. A passive catch can only oppose slip.
            V Shear=V::VectorPlaneProject(FootDrive*Tread+LegDrive,Foot.Normal);
            if(LandingBrake) {
                const V Along=SlipV.GetSafeNormal();
                Shear=-Along*FMath::Clamp(-(Shear|Along),.0,Available);
            }
            // Compare shear and static purchase per unit planted mass.
            // Weight transfer scales both together. Only the excess can
            // drag a print along its own tread. The stance heel stays put.
            if(Bracing&&Foot.Index>=8&&Foot.Index<=9&&Weight>0.) {
                const int Heel=Foot.Index-6;
                auto& Pad=G.Pads[Heel];
                const V Along=V::VectorPlaneProject(Bearing,Foot.Normal).GetSafeNormal();
                const double Thrust=Shear|Along;
                if(Thrust>Available&&Pad.StepTime<=0.f&&Pad.Support.IsValid()&&
                   Pad.Support==Foot.Floor&&Pad.Instance==Foot.Instance) {
                    // Time under sliding load drives the weight transfer.
                    // Excess shear determines how far the heel travels.
                    const double LoadedTime=Dt*Pressure/FMath::Max(.16,Grip);
                    HeelSlip=FMath::Max(HeelSlip,LoadedTime);
                    const double Slip=LoadedTime*(1.-Available/Thrust);
                    const V Slide=-Along*(R*.172*Slip*G.SlipShare(Heel));
                    Pad.Local+=Rear[Heel-2].InverseTransformVector(Slide);
                }
            }
            V Force=(Shear+Foot.Normal*(Weight+Press))*(Share*G.PlantShare(Foot.Index));
            // A lone outboard foot carries little static weight but
            // can still arrest the descending hip. Keep the balance
            // discount on steering, preload and the resting spring.
            if(Damping) {
                const double Closing=(DeckV-HipV)|Foot.Normal;
                if(Closing>0.) {
                    const double Rest=G.Support(Foot,DeckV)*(1.-Buoyant);
                    // A bent leg already carries its share through the
                    // stance spring. Only a leg reaching beyond that
                    // spring has to catch the falling hip on damping alone.
                    const double Damp=Rest>0.?0.:FMath::Min(Weight,G.Support(Foot,HipV)*(1.-Buoyant));
                    if(Damp>0.) {
                        double ContactKg=PointMass(G.Body->BodyInstance,Hip,Foot.Normal);
                        if(Mobile) {
                            const double DeckKg=PointMass(SurfaceBody->BodyInstance,Foot.Point,Foot.Normal);
                            ContactKg=DeckKg>0.?ContactKg*DeckKg/(ContactKg+DeckKg):0.;
                        }
                        // Stop at zero relative speed. A light receiver
                        // already spends its whole share below.
                        const double Spare=ContactKg*Closing/Dt-(Force|Foot.Normal);
                        const double Extra=FMath::Max(.0,FMath::Min(Spare,Damp*(ContactKg-Share)));
                        Force+=Foot.Normal*Extra;
                        ArrestPower+=Extra*Closing*FMath::Clamp((Weight-Tune.Gravity)/Damp,.0,1.);
                    }
                }
            }
            if(Force.Z>0.) LoadCanopy(SurfaceBody,Foot.Point,Force.Z);
            const double Purchase=Mobile?FMath::Min(1.,SurfaceBody->GetMass()/Share):1.;
            // A grounded vehicle can bear vertical load through its
            // wheels. The same wheels are still free to roll sideways.
            const double VerticalPurchase=LoadRoof(SurfaceBody,Foot.Point,Force.Z,Purchase,Dt);
            if(G.UsesPads()&&!LandingBrake&&Tread<1.&&Foot.Index>=6&&Foot.Index<10&&!I.Move.IsNearlyZero())
                LaunchTangent[Foot.Index-6]=V::VectorPlaneProject(Drive,Foot.Normal)*
                    ((1.-Tread)*Share*G.PlantShare(Foot.Index)*Purchase);
            Force*=V(Purchase,Purchase,VerticalPurchase);
            if(Mobile) SurfaceBody->AddForceAtLocation(-Force,Foot.Point);
            // The feet can brake the entire drop before the core ever
            // hits the ground. Measure power absorbed at the support,
            // after allowing a loose stone to slip out from under it.
            if(Weight>0.&&Force.Z>0.) {
                const V Closing=Speed-DeckV;
                if(WaterContact) {
                    const double NormalLoad=FMath::Max(.0,Force|Foot.Normal);
                    TreadLoad+=NormalLoad;
                    TreadSlip+=NormalLoad*(V::VectorPlaneProject(Closing,Foot.Normal)|WaterAxis);
                    HeldShear-=(V::VectorPlaneProject(Force,Foot.Normal)|WaterAxis);
                }
                if(G.UsesPads()&&!G.Curl&&!G.Squeeze&&!G.Preload&&!WaterContact&&!LandingBrake) {
                    // Measure work against actual travel on this tread.
                    // A turning stick, free pad or moving deck alone
                    // cannot load the legs. Count only delivered shear.
                    const V Slip=V::VectorPlaneProject(Closing,Foot.Normal);
                    BrakePower+=FMath::Max(.0,-(Force|Slip));
                }
                const double Descent=FMath::Max(0.,-(Closing|Foot.Normal));
                const double Overload=FMath::Max(0.,Weight-Tune.Gravity);
                ArrestPower+=Descent*Overload*FMath::Min(Share*G.PlantShare(Foot.Index),Force.Z/Weight);
            }
            // The belly supplies only what the loaded pads could not deliver.
            StepLoad+=(Press+(GrowthStroke?Weight:0.))*Foot.Normal.Z*Share*G.PlantShare(Foot.Index)*VerticalPurchase;
            TreadMass+=Share*G.PlantShare(Foot.Index)*Purchase*Tread;
            if(FeelCrawl) CrawlShear+=Shear*(Share*G.PlantShare(Foot.Index)*Purchase);
            G.Body->AddForceAtLocation(Force,Hip);
            Foot.NormalForce=FMath::Max(.0,Force|Foot.Normal);
            if(Crawling&&Foot.Index>=6&&Foot.Index<10&&(G.SupportMask&(1<<Foot.Index))) {
                // A retained ankle can be out of stroke. Transfer only
                // the part it could not deliver to a loaded neighbour.
                const double Assigned=Share*G.PlantShare(Foot.Index);
                // Match the share actually delivered to the tread above.
                // A light support can take only part of a full print.
                // Keep the immersed share and the slipping pad out of reserve.
                const double Delivered=Tread*Purchase;
                if(Delivered<1.) UnloadedKg+=Assigned*(1.-Delivered)*(1.-Buoyant);
                else {
                    const V Along=V::VectorPlaneProject(Drive,Foot.Normal);
                    const double PaidGrip=PadFriction(Wet*Tune.WetSlip)*Foot.NormalForce;
                    const double Spare=FMath::Min(Available*Assigned,PaidGrip)-V::VectorPlaneProject(Force,Foot.Normal).Size();
                    if(Spare>0.&&Weight>0.&&!Along.IsNearlyZero()) {
                        double KgLeft=Spare/Along.Size();
                        if(Mobile) KgLeft=FMath::Min(KgLeft,SurfaceBody->GetMass()-Assigned);
                        if(KgLeft>0.) {
                            Reserve.Add({&Foot,Hip,Along,KgLeft});
                            AvailableKg+=KgLeft;
                        }
                    }
                }
            }
            if(Pivot) Foot.TurnPressure=Foot.NormalForce;
            TreadAudit::Load(*this,G,Foot.Index>=6?Foot.Index-6:Foot.Index,false,SurfaceBody,Force|Foot.Normal);
            if(ControlRun&&LandingBrake&& &G==&Player) UE_LOG(LogTemp,Display,
                TEXT("Landing force %d leg %d normal %.2f N shear %.2f N at %s"),
                Frame-48,Foot.Index-6,(Force|Foot.Normal)*.01,
                V::VectorPlaneProject(Force,Foot.Normal).Size()*.01,*Foot.Point.ToCompactString());
            if(WingsRun&& &G==&Player) UE_LOG(LogTemp,Display,
                TEXT("Flight load %d leg %d down %.2f N up %.2f N at %s on %s loose %d"),
                Frame-48,Foot.Index,G.Body->GetMass()*Tune.Gravity*.01,Force.Z*.01,*Foot.Point.ToCompactString(),
                *GetNameSafe(SurfaceBody),int(SurfaceBody->IsSimulatingPhysics()));
            if(Pivot&&CounterRun) UE_LOG(LogTemp,Display,
                TEXT("Pivot foot %.3f pad %d leg N %s contact %s"),
                Time,Foot.Index,*(Force*.01).ToCompactString(),*Foot.Point.ToCompactString());
        }
        // Both heels take the same interval. Never count it twice.
        G.PadSlip+=HeelSlip;
        if(UnloadedKg>0.&&AvailableKg>0.) {
            // Share the remaining command in proportion to measured
            // friction. The belly and line receive only what is left.
            const double Transfer=FMath::Min(AvailableKg,UnloadedKg*G.Squeeze);
            for(const auto& GripPoint:Reserve) {
                const auto& Foot=*GripPoint.Foot;
                const V Extra=GripPoint.Along*(GripPoint.SpareKg*Transfer/AvailableKg);
                G.Body->AddForceAtLocation(Extra,GripPoint.Hip);
                if(FeelCrawl) CrawlShear+=Extra;
                if(Foot.Floor->IsSimulatingPhysics()) Foot.Floor->AddForceAtLocation(-Extra,Foot.Point);
                if(WaterContact) HeldShear-=(Extra|WaterAxis);
            }
            TreadMass+=Transfer;
        }
        // Express the arrest in body weights at a speed of one
        // radius per gravitational time scale.
        if(BrakePower>0.) {
            const double PowerScale=G.PhysicalMass()*Tune.Gravity*FMath::Sqrt(R*Tune.Gravity);
            G.BrakeBend=Tune.BrakeBend*FMath::SmoothStep(.0,1.42,BrakePower/FMath::Max(1.,PowerScale));
        }
        if(LineShare>0.&&!LandingBrake) {
            // A loaded tread already spent its fraction of the command.
            // Tangential air control acts only on the suspended remainder.
            const double Free=FMath::Clamp(1.-TreadMass/G.Body->GetMass(),.0,1.);
            G.Body->AddForce(SwingDrive*(Free*LineShare),NAME_None,true);
        }
        if(TreadLoad>0.) {
            // Walking into the current also loads the shoulders. Use
            // the actual opposing shear, including the loss at a moving
            // tread. A push against a wall can already represent some
            // of the same traction. Leave stepping to the active gait.
            const double WaterForce=G.WaterImpulse.Size()/Dt;
            const double HeldForce=FMath::Clamp(HeldShear,.0,WaterForce);
            const double Fraction=FMath::Min(1.,HeldForce/FMath::Max(1.,double(G.PhysicalMass())*Tune.Gravity));
            const double Unspent=FMath::Max(.0,Fraction-FMath::Max(.0,-(Bearing|WaterAxis)));
            if(Unspent>0.) G.Resistance=(G.Resistance-WaterAxis*(ShoulderBlend*Unspent)).GetClampedToMaxSize(1.);
            if(WaterBrake&&WaterForce>HeldForce&&TreadSlip>0.) G.CatchStep(WaterAxis*(TreadSlip/TreadLoad));
        }
        // A palm above the shoulder can guide the next stroke without
        // carrying the whole torso. A belly on a real tread can use the
        // part of the step that the outstretched legs could not deliver.
        if((G.Squeeze>0.||RecoveringCore)&&Ground.bBlockingHit&&!Ground.bStartPenetrating&&Ground.ImpactNormal.Z>.61) {
            const V Normal=Ground.ImpactNormal;
            const double Gap=((P-Ground.ImpactPoint)|Normal)/R;
            const double Contact=1.-FMath::SmoothStep(.97,1.12,Gap);
            const double Kg=G.Body->GetMass();
            const double Lift=FMath::Max(0.,Kg*(G.Squeeze>0?Climb:RisePush)-StepLoad);
            const double Missing=FMath::Max(.0,Kg-TreadMass);
            const V TreadDrive=V::VectorPlaneProject(Drive,Normal);
            V Traction=TreadDrive*(Missing*(1.-Buoyant));
            // A submerged sole unloads. Spend the unused part of the
            // same stroke only where rubble pins the belly to a tread.
            if(Buoyant>0.&&PileTread.WetReserve>0.)
                Traction+=(TreadDrive*(Missing*Buoyant)).GetClampedToMaxSize(PileTread.WetReserve);
            // Even the last centimetre of recovery needs a full
            // bearing reaction if the belly is still on the ground.
            const double Pressing=Recovery.Lift>0.?1.:double(G.Squeeze);
            V Reaction=(Traction*G.Squeeze+Normal*(Lift*Pressing))*Contact;
            double BellyShare=1.;
            auto* Floor=Ground.GetComponent();
            if(!Reaction.IsNearlyZero()&&Floor->IsSimulatingPhysics()) {
                const double FractionPaid=FMath::Min(1.,Floor->GetMass()/Kg);
                BellyShare=FractionPaid;
                Reaction=Reaction*FractionPaid+PileTread.Backing(Normal*(Lift*Pressing*Contact),FractionPaid);
                Floor->AddForceAtLocation(-Reaction,Ground.ImpactPoint);
            }
            G.Body->AddForce(Reaction);
            // A loose tread can carry vertical pressure through the pile
            // while taking only its own mass share of the horizontal stroke.
            if(FeelCrawl) CrawlShear+=Traction*(G.Squeeze*Contact*BellyShare);
            if(Review&&Demolition&& &G==&Player&&Frame%4==0) UE_LOG(LogTemp,Display,
                TEXT("Crawl drive %.3f loaded %.3f sole %.2f N ventral %.2f N requested %.2f N speed %.1f desired %.1f"),
                Time,TreadMass/Kg,TreadMass*.01*Drive.Size2D(),V::VectorPlaneProject(Reaction,Normal).Size()*.01,
                Kg*.01*Drive.Size2D(),Speed|Dir(Want),Want.Size2D());
            if(Review&&Demolition&& &G==&Player&&Frame%4==0&&Reaction.SizeSquared()>1.)
                UE_LOG(LogTemp,Display,TEXT("Belly tread %.2f bearing %.2f lift %.1f N leg %.1f N"),
                    Time,Contact,.01*Reaction.Z,.01*StepLoad);
        }
        // The pad that starts a roll is still carrying this landing.
        // Roll has already advanced the curl, but it does not erase
        // the work just absorbed before the belly takes the load.
        if(ArrestPower>0.&&!G.Squeeze&&(!G.Curl||(!CoilBefore&&RollHeld&&!G.HatchFold))) {
            const double Unit=G.Body->GetMass()*Tune.Gravity*FMath::Sqrt(Tune.Gravity*R);
            const double Absorbed=FMath::SmoothStep(.04,.76,ArrestPower/Unit);
            G.LandingLoad=FMath::Max(G.LandingLoad,float(.356*Absorbed));
        }
    }
    if(FeelCrawl) ShoulderContact.CrawlPush(Time,Dt,Want,Speed,Drive*G.Body->GetMass(),CrawlShear);
    else if(Local) ShoulderContact.TreadTime=0.;
    if(SurgeRun&&!ProfileRun&&Local&&Dt>0.f&&!G.WaterImpulse.IsNearlyZero()) UE_LOG(LogTemp,Display,
        TEXT("Wave grip %d stick %.3f passive %d feet %d current %.2f N normal %.2f N opposing %.2f N slip %.2f cm/s strain %.4f catch %.1f"),
        Frame-48,I.Move.Size2D(),int(WaterBrake),G.Plants.Num(),.01*G.WaterImpulse.Size()/Dt,.01*TreadLoad,
        .01*HeldShear,TreadLoad>0.?TreadSlip/TreadLoad:0.,G.Resistance.Size(),
        G.Pads[2].CatchShift.Size()+G.Pads[3].CatchShift.Size());
    // A leap stores work in the crouch. The long-legged vault has
    // the slowest cadence. A running animal can plant a free forefoot
    // during the dip, but loses the push if its footing gives way.
    if(G.Stun>0) G.Preload=0.f;
    // A held button only deploys the membrane. A fresh edge can be
    // caught just before touchdown, even between two running steps.
    const bool WallLaunch=Local&&Strand.AwaitRelease&&Strand.Grip>0.&&!Strand.OverRim;
    G.JumpBuffer=WallLaunch?0.f:I.Jump?Tune.JumpQueue:FMath::Max(0.f,G.JumpBuffer-Dt);
    const bool PressedJump=!WallLaunch&&(I.Jump||G.JumpBuffer>0.f);
    // A descending forepaw seats before the passive leg spring takes
    // weight. It can start the crouch. Only contacts still present
    // during the extension can deliver any impulse.
    const bool OpenPads=G.UsesPads()&&!G.Curl&&!G.Squeeze&&!G.Trapped;
    const bool CatchStep=PressedJump&&OpenPads&&!Supported&&G.Plants.ContainsByPredicate([&](const FCreature::FPlant& Leg) {
        if(!WithinStroke(Leg)||P.Z-Leg.Point.Z<.28*R) return false;
        V Closing=Speed;
        if(Leg.Floor->IsSimulatingPhysics()) Closing-=Leg.Floor->GetPhysicsLinearVelocityAtPoint(Leg.Point);
        return (Closing|Leg.Normal)<0.;
    });
    // The core can rest on the lip of a moving prop beyond the
    // centreline floor trace. If a tread leaves under an open body,
    // transfer work only to a surface touching its lower hemisphere.
    // The longer steering probe can see a curb within leg reach.
    // It does not by itself prove that the folded body touches it.
    bool JumpSeat=Supported;
    // A six-legged body can pass over a rail between both tripods.
    // Keep Space available for the web and the queued landing until
    // an actual tread or the underside of the body reaches support.
    if(PressedJump&&Supported&&!G.UsesPads()&&G.Plants.IsEmpty())
        JumpSeat=CheckBearing?CanBear:CanStep();
    FHitResult BaseHit;
    if((PressedJump||G.Preload>0.f)&&(G.Curl>0.f||OpenPads)&&!G.Plants.ContainsByPredicate(WithinStroke)) {
        const auto Belly=LowerHull();
        if(Belly.bBlockingHit&&Belly.ImpactNormal.Z>.5&&Belly.GetComponent()->IsPhysicsCollisionEnabled()&&
           !Belly.bStartPenetrating&&V::DistSquared(P,Belly.ImpactPoint)<=FMath::Square(1.005*R)) {
            BaseHit=Belly;
            Supported=true;
        }
        // A half-roll can unfold its ankles during the dip. If the
        // unroll would outlast the dip, leave Space to the web and
        // the landing queue until a pad or the belly can take it.
        const bool OpensInDip=DriveCurl>0.&&Supported&&
            G.NextPreload(CoilBefore/FCreature::UncurlRate,0.f)<=FCreature::ThrustBegin;
        JumpSeat=BaseHit.bBlockingHit||OpensInDip;
    }
    if(PressedJump&&(JumpSeat||CatchStep||(Local&&Strand.Climbing))&&G.Stun<=0&&G.Preload<=0.f) {
        G.JumpBuffer=0.f;
        // A rolling core is already coiled. Use that flexion for
        // the crouch phase only, never for the powered extension.
        // The launch still requires a real contact at each impulse.
        const bool Rolling=G.UsesPads()&&I.Roll&&BaseHit.bBlockingHit&&BaseHit.ImpactNormal.Z>.5&&
            G.Plants.IsEmpty()&&!(Local&&Strand.Climbing);
        G.Preload=Rolling?FMath::Max(KINDA_SMALL_NUMBER,FCreature::ThrustBegin*CoilBefore):KINDA_SMALL_NUMBER;
        G.Tissue.Strike(Up*1.72,Up,4.);
    }
    if(G.Preload>0.f) {
        const float Start=G.Preload;
        G.Preload=G.NextPreload(Dt,Local&&Strand.Climbing?Tune.WallStroke:0.f);
        const bool Released=G.Preload>=FCreature::ThrustEnd;
        double TakeoffSpeed=G.JumpSpeed(Tune.Jump);
        // The crouched torso stores one stroke of work. During a run
        // the supporting diagonal carries it. Redistribute the remaining
        // impulse at each step, never a departed foot's past impulse.
        auto Purchase=[&](const FCreature::FPlant& Leg) {
            if(!WithinStroke(Leg)) return 0.;
            const double Transfer=FMath::Clamp((Start+G.Preload)*.5-.205,-.05,.05)*14.;
            return G.UsesPads()?1.+(Leg.Index<8?-Transfer:Transfer):1.;
        };
        double Total=0.;
        for(const auto& Leg:G.Plants) Total+=Purchase(Leg);
        const double Work=Local&&Strand.Climbing?0.:FCreature::Extension(G.Preload)-FCreature::Extension(Start);
        // A pad and a curled core load the same support. Test the
        // actual hull during compression, then split the work between
        // launch, translation of the loose tread and its rotation.
        auto PushOff=[&](UPrimitiveComponent* Floor,V Point,V Normal,double Portion,bool Belly) {
            const V Stroke=Normal*(Portion*Work*TakeoffSpeed);
            if(Work<=0.) return Stroke;
            if(!Floor->IsSimulatingPhysics()) {
                // A fixed deck has zero compliance, like a braced
                // tread below. The curled core cannot leave an ankle
                // on it. Release once at separation, never in midair.
                if(Belly&&G.Curl>0.f) {
                    G.Preload=0.f;
                    return Normal*((1.-FCreature::Extension(Start))*Portion*TakeoffSpeed);
                }
                return Stroke;
            }
            const V PivotPoint=Floor->GetComponentLocation();
            TArray<FHitResult> Contact;
            // The lower support can come to rest during the stroke.
            // Sweep through its free fall plus the heel travel still
            // available while the core is pressing it down.
            const double Drop=FMath::Max(.0,-Floor->GetPhysicsLinearVelocity().Z*Dt+.5*Tune.Gravity*Dt*Dt);
            const double Compression=R*.17*Work;
            const double Travel=Drop+Compression;
            SweepLoad(World,Floor,G.Body,PivotPoint,PivotPoint-Up*Travel,Contact);
            const auto* Brace=Contact.FindByPredicate([](const FHitResult& Hit) {
                const auto* Under=Hit.GetComponent();
                return Hit.bBlockingHit&&Hit.ImpactNormal.Z>.8&&Under&&
                    !Under->IsSimulatingPhysics()&&Under->IsPhysicsCollisionEnabled();
            });
            if(ControlRun) {
                UE_LOG(LogTemp,Display,TEXT("Spring support %d mass %.1f pivot %s velocity %s bounds %s point %s normal %s"),
                    Frame-48,Floor->GetMass(),*PivotPoint.ToCompactString(),
                    *Floor->GetPhysicsLinearVelocity().ToCompactString(),*Floor->Bounds.GetBox().Min.ToCompactString(),
                    *Point.ToCompactString(),*Normal.ToCompactString());
                for(const auto& Item:Contact) UE_LOG(LogTemp,Display,TEXT("Below %d %s at %s normal %s"),
                    Frame-48,*GetNameSafe(Item.GetComponent()),*Item.ImpactPoint.ToCompactString(),*Item.ImpactNormal.ToCompactString());
            }
            const V Arm=Point-Floor->GetCenterOfMass();
            const auto WorldRotation=Floor->GetComponentQuat();
            const V Spin=WorldRotation.UnrotateVector(Arm^Normal);
            const V InvInertia=V(1.)/Floor->GetInertiaTensor().ComponentMax(V(.001));
            const double InverseMass=1./Floor->GetMass();
            const double Compliance=InverseMass+(Spin|(Spin*InvInertia));
            const double LoadMass=G.PhysicalMass()*Portion;
            V Result=Stroke/FMath::Sqrt(1.+LoadMass*Compliance);
            if(Brace) {
                // A firm reaction directly under a foot can cancel
                // recoil. A slab on its edge can still pivot around
                // the contact. Solve both normal impulses together.
                const V Below=Brace->ImpactNormal;
                const V PivotArm=Brace->ImpactPoint-Floor->GetCenterOfMass();
                const V Twist=WorldRotation.UnrotateVector(PivotArm^Below);
                const double Coupling=InverseMass*(Normal|Below)+(Spin|(Twist*InvInertia));
                const double Ratio=FMath::Max(.0,Coupling/(InverseMass+(Twist|(Twist*InvInertia))));
                const double Residual=FMath::Max(.0,Compliance-Coupling*Ratio);
                const double Spent=FMath::Max(0.,Brace->Distance-Drop)/(.17*R);
                const double Available=FMath::Max(0.,(Belly?1.-FCreature::Extension(Start):Work)-Spent);
                Result=Normal*(Available*Portion*TakeoffSpeed/FMath::Sqrt(1.+LoadMass*Residual));
                Floor->AddImpulseAtLocation(Below*(Ratio*G.PhysicalMass()*Result.Size()),Brace->ImpactPoint);
                if(Belly) G.Preload=0.;
            }
            Floor->AddImpulseAtLocation(-Result*G.PhysicalMass(),Point);
            if(ControlRun||MasonryRun) UE_LOG(LogTemp,Display,TEXT("Spring load %d %s grounded %d gap %.2f lift %.1f"),
                Frame-48,*GetNameSafe(Floor),int(Brace!=nullptr),Brace?Brace->Distance:-1.,Result.Z);
            return Result;
        };
        // A straight extension under the corner of a beam wastes
        // the stroke against its underside. While the toes still have
        // purchase, lean the thrust into the nearest clear path. The
        // next part of the same push can meet the flat underside
        // beyond that edge. Keep its direction available for that
        // stroke, never the impulse or the previous foot's purchase.
        const V LastLean=Start>FCreature::ThrustBegin?G.LaunchLean:V::ZeroVector;
        G.LaunchLean=V::ZeroVector;
        V LeanOut=V::ZeroVector;
        if(Work>0.&&Total>0.&&G.UsesPads()&&!G.Curl) {
            const double Remaining=TakeoffSpeed*(1.-FCreature::Extension(Start));
            const double Ahead=FMath::Min(.22,1.52*R/FMath::Max(1.,Remaining+Speed.Z));
            auto Clearance=[&](V Axis) {
                const V Path=Speed+Axis*Remaining-Up*(.5*Tune.Gravity*Ahead);
                return Trace(P,P+Path*Ahead,R-.35,G.Body,Held);
            };
            const auto Straight=Clearance(Up);
            // A jamb can intercept the second thrust before the lintel.
            // Keep the planted leg's escape direction only if it also
            // leads out of that face. Recheck the full path and grip.
            const bool AlongJamb=Straight.Normal.Z>=-.19&&Straight.Normal.Z<=KINDA_SMALL_NUMBER&&
                (LastLean|Straight.Normal)>0.;
            if(Straight.IsValidBlockingHit()&&(Straight.Normal.Z<-.19||AlongJamb)&&Straight.GetComponent()->IsPhysicsCollisionEnabled()) {
                V AcrossLip=!AlongJamb&&Straight.Normal.SizeSquared2D()>.07?Flat(Straight.Normal):LastLean;
                const bool HasEdge=!AcrossLip.IsZero();
                // A narrow hem can meet the crown squarely. A running
                // pad may continue an existing sideways drift, but only
                // if that stroke clears the entire checked path.
                if(!HasEdge&&(I.Move|Speed)>0.) {
                    const V SideRun=Up^Dir(I.Move);
                    AcrossLip=SideRun*(SideRun|Speed);
                }
                const V Outward=AcrossLip.GetSafeNormal();
                const double AvailableGrip=PadFriction(Wet*Tune.WetSlip);
                double Best=Straight.Time;
                FHitResult Ceiling;
                for(double Angle:{.18,.34,.51,.68,.97}) {
                    if(Outward.IsZero()) break;
                    const V Offset=Outward*FMath::Min(Angle,AvailableGrip);
                    const V Axis=(Up+Offset).GetSafeNormal();
                    auto Try=Clearance(Axis);
                    double ReachTime=Try.Time;
                    if(!Try.bBlockingHit) {
                        // A clear first chord can end just below the next
                        // lip. Follow the rising body through the turn.
                        const V Exit=Speed+Axis*Remaining;
                        const double Until=FMath::Min(2.*Ahead,Exit.Z/Tune.Gravity);
                        if(Until>Ahead) {
                            auto Arc=[&](double T){return P+(Exit-Up*(.5*Tune.Gravity*T))*T;};
                            Try=Trace(Arc(Ahead),Arc(Until),R,G.Body,Held);
                            ReachTime=1.+Try.Time*(Until/Ahead-1.);
                        }
                    }
                    // A clean path always wins. The five-percent
                    // margin only compares two blocked extensions.
                    if(!Try.bBlockingHit||(HasEdge&&ReachTime>Best+.05)) {LeanOut=Offset;Best=ReachTime;Ceiling=Try;}
                    if(!Try.bBlockingHit||Angle>=AvailableGrip) break;
                }
                if(!LeanOut.IsZero()) {
                    // When friction cannot clear the overhang, stop
                    // extending at the speed that places the apex just
                    // under it. Never brake momentum already in flight.
                    if(Ceiling.IsValidBlockingHit()&&Ceiling.Normal.Z<-.19) {
                        const double Rise=FMath::Max(.0,Ceiling.Location.Z-P.Z-.35);
                        const double Left=FMath::Max(.0,FMath::Sqrt(2.*Tune.Gravity*Rise)-Speed.Z);
                        TakeoffSpeed*=FMath::Min(1.,Left*(Up+LeanOut).Size()/Remaining);
                    }
                    if(!Released&&TakeoffSpeed>0.) G.LaunchLean=LeanOut;
                }
                if(ControlRun&&Local) UE_LOG(LogTemp,Display,TEXT("Jump path %d beam %s reach %.2f to %.2f lean %s"),
                    Frame-48,*GetNameSafe(Straight.GetComponent()),Straight.Time,Best,*LeanOut.ToCompactString());
            }
        }
        V LiftVelocity=V::ZeroVector,TurnImpulse=V::ZeroVector;
        for(auto& Leg:G.Plants) {
            auto* Floor=Leg.Floor.Get();
            const double Load=Purchase(Leg);
            if(Load<=0.||Work<=0.) continue;
            const double Portion=Load/Total;
            const V FootAxis=(Leg.Normal+V::VectorPlaneProject(LeanOut,Leg.Normal)).GetSafeNormal();
            const V Stroke=PushOff(Floor,Leg.Point,FootAxis,Portion,false);
            const bool DrivenPad=G.UsesPads()&&Leg.Index>=6&&Leg.Index<10;
            if(Dt>0.f&&(TurningWrist||DrivenPad)) {
                // Compression is over but a rising toe can still press
                // hard on the floor. A deflected jump spends some of
                // that friction along the beam before the run gets any.
                const double Friction=PadFriction(Wet*Tune.WetSlip);
                const double GripImpulse=Friction*(Stroke|Leg.Normal)-V::VectorPlaneProject(Stroke,Leg.Normal).Size();
                const double ShearLimit=FMath::Max(.0,GripImpulse)*G.PhysicalMass()/Dt;
                const V LaunchForce=DrivenPad?
                    LaunchTangent[Leg.Index-6].GetClampedToMaxSize(ShearLimit):V::ZeroVector;
                // Keep the passive pressure separate. Only unspent
                // grip from an actual extension can brace the turn.
                if(TurningWrist&&Friction>0.)
                    Leg.TurnPressure+=FMath::Max(0.,ShearLimit-LaunchForce.Size())/Friction;
                if(!LaunchForce.IsNearlyZero()) {
                    if(Floor->IsSimulatingPhysics()) Floor->AddForceAtLocation(-LaunchForce,Leg.Point);
                    G.Body->AddForceAtLocation(LaunchForce,P+Flat(Leg.Point-P).GetClampedToMaxSize(R*.47));
                }
            }
            if(DrivenPad) G.Pads[Leg.Index-6].DriveSpeed+=Stroke.Z/Portion;
            LiftVelocity+=Stroke;
            TurnImpulse+=(Leg.Point-P)^Stroke;
            if((ControlRun||MasonryRun)&&Local) UE_LOG(LogTemp,Display,TEXT("Launch reaction %d leg %d floor %s impulse %s at %s"),
                Frame-48,Leg.Index-6,*GetNameSafe(Floor),*Stroke.ToCompactString(),*Leg.Point.ToCompactString());
        }
        // The spherical core owns translation. The articulated mantle
        // takes the moment of each push about the centre. Opposing pads
        // cancel on level ground. A missed tread leaves a free roll.
        if(G.UsesPads()&&!TurnImpulse.IsNearlyZero()) {
            const V TurnRate=TurnImpulse/(FMath::Square(G.FreeRadius())*Tune.SpinInertia);
            const V LocalTip=G.TurnBody(TurnRate);
            if(MasonryRun) UE_LOG(LogTemp,Display,TEXT("Push moment %.3f pitch %.3f roll %.3f yaw %.3f"),Time,LocalTip.X,LocalTip.Y,TurnRate.Z);
        }
        // A core or a leg spends the stroke, never both.
        const bool BellyLaunch=G.UsesPads()&&Total<=0.&&BaseHit.bBlockingHit&&BaseHit.ImpactNormal.Z>.5;
        if(BellyLaunch) {
            LiftVelocity=PushOff(BaseHit.GetComponent(),BaseHit.ImpactPoint,BaseHit.ImpactNormal,1.,true);
        }
        if(LiftVelocity.Z>0.) {
            G.Body->AddImpulse(LiftVelocity,NAME_None,true);
            // A braced belly can spend its remaining extension in
            // PushOff before the leg clock ends. Load the side of
            // the rolled mantle that actually met the tread.
            if(Released||G.Preload==0.f) {
                const V LaunchSide=BellyLaunch&&G.Hide?G.Hide->GetComponentQuat().UnrotateVector(-BaseHit.ImpactNormal):-Up;
                G.Tissue.Strike(Up+LaunchSide*.76,LaunchSide,7.);
                Sound(TEXT("land1"),P);
                if(Vault) UE_LOG(LogTemp,Display,TEXT("Vault released from %d planted feet, %.0f cm/s before final %.0f cm/s"),G.Plants.Num(),Speed.Z,LiftVelocity.Z);
            }
        }
        if(MasonryRun) UE_LOG(LogTemp,Display,TEXT("Leg drive %.3f crouch %.3f mask %x vertical %.1f"),
            Time,G.CrouchDepth(),G.SupportMask,LiftVelocity.Z);
        if(Released) G.Preload=0.f;
    }
    if(Local) {
        // A brief rebound unloads the sole before the landing spring
        // unwinds. Finish taking up the web while still above that
        // tread. A fresh jump or leaving the edge frees it again.
        const bool Arresting=Supported&&Web.Opening>0.f&&G.LandingLoad>0.f&&!OpeningJump;
        const float Travel=G.Curl-CoilBefore;
        const float CurlTime=Sharing?FMath::Abs(Travel)/(Travel>0.f?FCreature::CurlRate:FCreature::UncurlRate):0.f;
        Membrane(I,Dt,(I.Glide?CanBear||RollingOn||Arresting:Supported)||WallLaunch||Strand.Climbing,CurlTime);
    }
    if(Dodging) {
        // A stationary ram follows the same horizontal heading as W.
        // A step chord still wins, and an ordinary dodge backs away.
        const V Dash=I.StepBearing(Local&&Ram?Rot(0.,View.Yaw,0.).Vector():-G.Facing);
        // A shoulder stroke has to move the same load that the upper
        // limbs are raising. Share the forward work with that load so
        // the core doesn't shoot ahead of its skin under a heavy slab.
        // A pinned step spends the extra stamina on clearing cover.
        // Partial reserves buy proportionally less work. The core itself
        // still has to accelerate the overlapping mass through Heave.
        const double Reserve=G.Trapped?FMath::Min(double(G.Energy),
            double(FCreature::DodgeCost)*(Tune.BurstWork-1.)):0.;
        const double Lifted=Ram?Heave(G,Dir(Dash),FMath::Sqrt(1.+Reserve/FCreature::DodgeCost)):0.;
        if(Lifted>0.) G.Energy-=float(Reserve);
        const double Kg=G.PhysicalMass();
        const double StepPace=Ram?1.:FMath::Min(1.,Gait);
        const double RamSpeed=Tune.Dodge*StepPace*FMath::Sqrt(Kg/(Kg+Lifted));
        if(Local) {
            // The same foot or belly contact that paid for the step
            // opens the catch. A narrow steering cast can miss a ledge.
            Counter.DodgeAt=!Ram&&!Held?Time:-10.f;
            Counter.DodgeOrigin=P;
            if(CounterRun) UE_LOG(LogTemp,Display,TEXT("Counter dodge %.3f grounded %d"),Time,int(CanBear));
        }
        V ImpulseSpeed=Dash*RamSpeed;
        if(!Ram) {
            if(BellyDeck&&StepPressure<=0.) StepSeat(BellyDeck,BellyAt,1.);
            // Use the same lateral purchase as steering. A light
            // deck cannot leave the foot faster than its stroke.
            const double BodyKg=G.Body->GetMass();
            for(const auto& Deck:StepDecks) {
                const V At=Deck.Moment/Deck.Load;
                const double Share=BodyKg*(Deck.Load/StepPressure);
                const double Paid=FMath::Min(Share,PointMass(Deck.Floor->BodyInstance,At,Dash.GetSafeNormal()));
                Deck.Floor->AddImpulseAtLocation(-Dash*(RamSpeed*Paid),At);
                ImpulseSpeed-=Dash*(RamSpeed*((Share-Paid)/BodyKg));
            }
        }
        G.Body->AddImpulse(ImpulseSpeed,NAME_None,true);
        if(Local&&!Ram&&!Held&&G.Hide&&!ImpulseSpeed.IsNearlyZero()) {
            // Positive pressure pushes tissue opposite the outgoing step.
            // A loose deck shares the impulse, so the flesh lags less.
            const V Axis=G.Hide->GetComponentQuat().UnrotateVector(ImpulseSpeed.GetSafeNormal());
            const double Share=FMath::Min(1.,ImpulseSpeed.Size()/Tune.Dodge);
            G.Tissue.Strike(Up+Axis*.35,Axis,10.*Share);
            Shake=FMath::Max(Shake,float(.06*Share));
        }
        if(Review&&Demolition&&Local) UE_LOG(LogTemp,Display,
            TEXT("Shoulder drive %.2f mass %.2f lifted %.1f speed %.1f"),Time,Kg,Lifted,RamSpeed);
    }
    // A released strike has already paid. Limit any remaining windup
    // to the reserve left after the step, stance, roll and flight.
    if(G.Charge>0.f) G.Charge=G.Energy>=10.f?FMath::Min(G.Charge,G.ChargeLimit()):0.f;
}

void FStreet::Eat(FCreature& G,FCreature& Target,float Dt,V Movement)
{
    G.Ingest=V::ZeroVector;
    // Each bite must reach the throat before the next closure.
    // Engulfing an entire opponent still has a longer recovery.
    const float SwallowTime=G.Grip.IsValid()?FCreature::SwallowTime:1.f/2.35f;
    G.Gulp=FMath::Max(0.f,G.Gulp-Dt/SwallowTime);
    if(G.Gulp<=0.f) G.MouthCut.Taken=0.f;
    G.Feed=FMath::Clamp(G.Feed+(G.Feeding&&G.Stun<=0?Dt:-Dt)*4.f,0.f,1.f);
    if(G.Feed<1||G.Stun>0) {G.Capture=G.Chew=0;G.Grip=nullptr;return;}
    // A confined animal cannot thread a full-width feeding fan
    // through the slab. Its free span follows the live mouth opening.
    float Range=G.FeedReach();
    // Feeding extends the stored fold at the mouth, without expanding
    // the whole collision sphere or bypassing pressure from a ceiling.
    // A meal can add tissue before the legs lift the core. The jaws
    // can use that tissue even while the floor pins the lower surface.
    // A deliberate squeeze still narrows both the fan and its reach.
    const double Mouth=G.OpenRadius()*(1.f-.59f*G.Squeeze);
    auto ReachFor=[&](V Goal) {
        G.Ingest=Goal;
        const V Offset=Goal-G.Pos();
        G.LastMouthful=FMath::VInterpConstantTo(G.LastMouthful,Offset,Dt,Mouth*11.3);
        return V::Dist(G.LastMouthful,Offset)<FCreature::LipGap*Mouth;
    };
    // Mix just the mass leaving the moving body. Chaos has already
    // converted impulses and forces into delta velocity and acceleration.
    // Both must follow the bite or the last pull kicks the eater alone.
    auto AbsorbMass=[&](UPrimitiveComponent* Donor,float BiteKg,double RemainderKg) {
        V BiteSpeed=V::ZeroVector,BiteAcceleration=V::ZeroVector;
        FPhysicsCommand::ExecuteRead(G.Body->BodyInstance.GetPhysicsActor(),Donor->BodyInstance.GetPhysicsActor(),
            [&](const FPhysicsActorHandle& EaterActor,const FPhysicsActorHandle& FoodActor) {
                if(!EaterActor||!FoodActor) return;
                const auto& A=EaterActor->GetGameThreadAPI();
                const auto& B=FoodActor->GetGameThreadAPI();
                const double EatenKg=FMath::Max(0.,double(B.M())-RemainderKg);
                const double Share=EatenKg/(A.M()+EatenKg);
                BiteSpeed=(B.V()-A.V()+B.LinearImpulseVelocity()-A.LinearImpulseVelocity())*Share;
                BiteAcceleration=(B.Acceleration()-A.Acceleration())*Share;
            });
        // MonsterWeight applies after capture. Loose food has its own mass.
        G.Mass+=BiteKg;
        G.Body->SetMassOverrideInKg(NAME_None,G.PhysicalMass(),true);
        G.Body->AddImpulse(BiteSpeed,NAME_None,true);
        G.Body->AddForce(BiteAcceleration,NAME_None,true);
    };
    if(G.CarriesCore&&Target.Mass>0&&Target.Open()&&V::Dist(Target.Pos(),G.Pos())<G.CaptureReach(Target)&&
        Trace(G.Pos(),Target.Pos(),0,G.Body).GetComponent()==Target.Body) {
        G.Grip=nullptr;G.Chew=0;
        // A visible heart can slip sideways faster than the mouth folds.
        // Keep reaching, but count and pull only while the lip is seated.
        // The hull can be visible through a gap while the actual heart
        // is screened. Trace up to the skin, ignoring both core bodies.
        const V Heart=Target.CorePosition(LoadScan(Target.Anatomy)[0]);
        if(Trace(G.Pos(),Heart,0,G.Body,Target.Body).bBlockingHit||!ReachFor(Heart)) {
            G.Capture=0;
            return;
        }
        if(G.Capture>.31f&&G.Capture<=.31f+Dt) {
            G.Throat=G.Hide->GetComponentQuat().UnrotateVector((G.Ingest-G.Pos()).GetSafeNormal());
            G.Gulp=1.f;G.MouthCut.Taken=0.f;
            const V Out=(Target.Pos()-G.Pos()).GetSafeNormal();
            G.Load=.45f;
            G.RecoilRate-=Out*G.Radius()*3.2;
            G.Tissue.Strike(V(0,0,.98)+G.Throat*.83,G.Throat,9.);
            Target.Tissue.Strike(V(0,0,1.31),Up,9.);
            Splatter(G.Ingest,Out*196+Up*166);
            Sound(TEXT("chew1"),G.Ingest,.63f);
        }
        G.Capture+=Dt;
        V Towards=(Target.Pos()-G.Pos()).GetSafeNormal();
        V Hold=Towards*Target.Body->GetMass()*(2810+2100*G.Capture);
        Target.Body->AddForce(-Hold);G.Body->AddForce(Hold);
        if(G.Capture<=Dt) {
            V Local=Target.Hide->GetComponentTransform().InverseTransformVectorNoScale(-Towards);
            Target.Tissue.Strike(V(0,0,1)+Local*.79,Local,14);
            Sound(TEXT("rip1"),Target.Pos());
        }
        if(G.Capture>=.8) {
            if(&G==&Player) Stake.Graft=0;
            UE_LOG(LogTemp,Display,TEXT("Core transfer %d. Consumed %.2f kg"),Invasion.Active,Target.Mass);
            G.Gulp=1;G.MouthCut.Taken=0.f;G.Throat=G.Hide->GetComponentTransform().InverseTransformVectorNoScale(Towards);
            G.Tissue.Strike(V(0,0,1)+G.Throat*.8,G.Throat,13);
            AbsorbMass(Target.Body,Target.Mass,0.);
            Target.Mass=0;
            Won=&G==&Player;Defeat=!Won;
            Sound(TEXT("gulp1"),Target.Pos());
            Target.Body->SetSimulatePhysics(false);
            Target.Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Target.Hide->SetVisibility(false);
            Target.Tendon->SetVisibility(false);Target.Ribbons->SetVisibility(false);
            Target.Fibres->SetVisibility(false);Target.Torn=nullptr;
            Target.Legs->SetVisibility(false);
            if(&Target==&Player) Web.Fold();
            if(Won) {
                Invasion.Consume(FInvasion::Player,Invasion.Active);
                HuntDelay=HuntRespite;Destination=V::ZeroVector;Locked=false;
                Announce(Invasion.Remaining()==1?TEXT("ONE REMAINS"):Invasion.Active==FInvasion::Saffron?
                    TEXT("SAFFRON ABSORBED     /     FASTER FEED + LONGER TENDON"):
                    FString::Printf(TEXT("%s ABSORBED     /     %d REMAINING"),*Opponent,Invasion.Remaining()));
            } else Announce(TEXT("DEVOURED     /     R   REMATCH"));
            Dirty=true;
        }
        return;
    }
    G.Capture=0;
    UPrimitiveComponent* Nearest=nullptr;
    // Keep the current strand taut even if another piece rolls closer.
    // Recheck the reach and line of sight every frame, including on an old grip.
    auto CanReach=[&](UPrimitiveComponent* M){
        const float D=V::Dist(G.Pos(),M->GetComponentLocation());
        if(D>=Range||Trace(G.Pos(),M->GetComponentLocation(),0,G.Body).GetComponent()!=M) return false;
        Nearest=M; Range=D;
        return true;
    };
    if(!G.Grip.IsValid()||!Parts.Contains(G.Grip.Get())||!CanReach(G.Grip.Get())) {
        // Holding feed also keeps the core folded. On a crawl, reach
        // into the requested stride instead of catching a cut behind
        // the hips. A bite already taken still follows its real grip.
        const V Along=G.Squeeze>0.f?Flat(Movement):V::ZeroVector;
        for(auto& [M,P]:Parts) if(P.Kind==FPart::Meat&&(G.CarriesCore||P.Finish!=TEXT("graft"))) {
            if((Along|(M->GetComponentLocation()-G.Pos()))<0.) continue;
            CanReach(M);
        }
    }
    if(!Nearest) {
        G.Grip=nullptr;
        // No loose meat in reach: feed on a body lying in the street.
        if(&G==&Player&&FeedOnRemains(G,Dt,Range,Mouth)) return;
        G.Chew=0;
        if(&G==&Player) MealOf=INDEX_NONE;
        return;
    }
    if(&G==&Player) MealOf=INDEX_NONE;
    auto& Part=Parts[Nearest];
    if(G.Grip.Get()!=Nearest) {
        G.Grip=Nearest;G.Chew=0;G.GripMass=Part.Food;G.GripReach=0.;
        // The cheek with the shorter reach closes over the piece.
        // A cut spanning both cheeks seats on the right. Keep the
        // same grip as the cut shrinks and the animal turns.
        const V FromJaw=Nearest->GetComponentLocation()-G.Pos();
        G.GripSide=(FromJaw|Dir(Up^G.Facing))<-.5*Part.Size.GetMin()?-1:1;
    }
    else {
        // A pulled piece may be moving back faster than the mouth
        // extends. Fold the slack as it arrives. Retargeting sideways
        // and reaching a different meal still take the full travel.
        const V Direction=(Nearest->GetComponentLocation()-G.Pos()).GetSafeNormal();
        const double Slack=(G.LastMouthful|Direction)-Range;
        if(Slack>0.) G.LastMouthful-=Direction*Slack;
    }
    // Approach the piece before pulling on it. If two meals are on
    // opposite sides, the old fan contracts before the new grip opens.
    const bool Reached=ReachFor(Nearest->GetComponentLocation());
    if(ArrivalRun&& &G==&Player) UE_LOG(LogTemp,Display,
        TEXT("Feeding %.3f radius %.1f mouth %.1f range %.1f length %.1f reached %d hold %.2f mass %.2f"),
        Time,G.Radius(),Mouth,Range,G.LastMouthful.Size(),int(Reached),G.Chew,G.Mass);
    if(!Reached) {G.Chew=0;G.GripReach=0.;return;}
    G.GripReach=FMath::Max(G.GripReach,double(Range));
    const V Out=(G.Ingest-G.Pos()).GetSafeNormal();
    V Relative=Nearest->GetPhysicsLinearVelocity()-G.Body->GetPhysicsLinearVelocity();
    double Reach=Mouth+Part.Size.GetMax()*.5;
    // Two bodies under tension. The strand can pull food through the
    // air, but cannot take a bite through a wall or out of reach.
    double Gap=Range-Reach;
    // Close around the meal, then roll it up the outside of the body.
    // Pulling only toward the centre pins a piece under the chest for
    // the whole chew. Apply the same load to the animal and the meal.
    const double Lift=FMath::SmoothStep(.04,.53,double(G.Chew))*(1.-G.Squeeze);
    const V Rise=V::VectorPlaneProject(Up,Out);
    // Once lifted, hold the remaining piece at the lip. Forcing it
    // up and down by a jaw width every stroke made it bob in place.
    const double Swallow=.23+.06*G.JawLoad();
    const double Raise=FMath::Clamp((Swallow-Out.Z)*62.*Mouth,-2110.,3510.)*Lift;
    const V Across=Dir(Up^Out);
    // Draw the cut over one corner of the lip for leverage. Shorten
    // the lever as the piece thins so the last bite rolls inward.
    const double Corner=G.GripSide*FMath::Min(.56,FCreature::LipGap+.5*Part.Size.GetMax()/Mouth);
    const V SeatAxis=G.Facing*FMath::Sqrt(1.-Corner*Corner)+Dir(Up^G.Facing)*Corner;
    const double Catch=FMath::SmoothStep(.0,double(FCreature::BiteStart*FCreature::BitePeriod),double(G.Chew));
    const V Guide=Across*((SeatAxis|Across)*Catch*(1.-G.Squeeze)*FMath::Min(2570.,Mouth*58.));
    // Close over a fraction of this cut. A constant inset could
    // pull an entire small meal through the chest. While the grip is
    // lifting, let the near cheek also bear against an incoming cut.
    const double Inset=Part.Size.GetMax()*(.11+.14*G.JawLoad());
    // The lip can lead the collision sphere by a whole mouthful.
    // Once the grip lifts, seat the cut on the live aperture along
    // this pull. The fan still has to reach it and close the same gap.
    double Front=Mouth;
    if(Lift>0.&&G.Hide&&!G.Pose.IsEmpty()) {
        const auto& SkinScan=LoadScan(G.Anatomy)[0];
        if(G.Pose.Num()==SkinScan.P.Num()&&SkinScan.Rims.IsValidIndex(0)&&!SkinScan.Rims[0].IsEmpty())
            Front=FMath::Max(Front,(G.Socket(SkinScan.Rims[0])-G.Pos())|Out);
    }
    const double Extension=Gap+Inset-(Front-Mouth)*Lift;
    const double Seating=Extension<0.?Extension*Lift:Extension;
    const V Draw=-Out*Seating*94.+Rise*Raise+Guide;
    V Force=(Draw-Relative*12.+Up*FMath::Lerp(650.,double(Tune.Gravity),Lift)).GetClampedToMaxSize(6800.)*Nearest->GetMass();
    Nearest->AddForce(Force);
    G.Body->AddForce(-Force);
    // The material at the aperture carries the tensile part of the
    // existing reaction. Express acceleration in radii per second
    // squared. A slack grip or a push cannot stretch this patch.
    const double Reaction=-(Force|Out);
    if(Reaction>0.) {
        const V Direction=G.Hide->GetComponentQuat().UnrotateVector(Out);
        const double Rate=Reaction/FMath::Max(1.,G.Body->GetMass()*Mouth);
        G.Tissue.Strike(Up+Direction*.81,Direction,-Dt*FMath::Min(87.,Rate)*(1.-G.Squeeze));
    }
    // The gripped end elongates under tension and folds on closure.
    V Lip=G.Ingest-Out*Part.Size.GetMax()*.48;
    LoadTissue(Nearest,Lip,-Out,-Dt*FMath::Clamp(62.+Gap,.0,135.));
    if(Gap>FCreature::BiteGap) {G.Chew=0;return;}
    const float Before=G.Chew;
    G.Chew+=Dt;
    constexpr float Period=FCreature::BitePeriod;
    // The upper and lower folds oppose one another. The tissue field
    // spreads material out to the sides of each loaded patch.
    const V Jaw=Rise.GetSafeNormal(1.e-6,G.Facing);
    const V Seat=G.Ingest-Out*(.18*Part.Size.GetMax());
    const double Pressure=G.JawLoad()*Dt*128.;
    if(Pressure>0.) for(double Sign:{-1.,1.})
        LoadTissue(Nearest,Seat+Jaw*(Sign*.37*Part.Size.GetMax()),Jaw*Sign,Pressure);
    float Rate=Tune.FeedRate*((&G==&Player&&Invasion.Learned(FInvasion::Intake))?1.6f:1.f);
    float Portion=FMath::Min(Part.Food,(FCreature::Mouthfuls(G.Chew)-FCreature::Mouthfuls(Before))*Rate*Period);
    if(Portion<=0) return;
    if(Part.Finish==TEXT("cut")&&Part.Facing==TEXT("bird")&&Part.Food>Portion) {
        // Only transferred mass opens the breast. Retain the current
        // compliant surface, its seated normals and its collision hull.
        auto* Breast=CastChecked<Skin>(Nearest);
        const auto& Exterior=Breast->GetProcMeshSection(0)->ProcVertexBuffer;
        // The lip catches one spot first. Neighbouring feathers at the
        // same depth can still be outside its grip around either flank.
        // Measure the spreading tear from that spot on the loaded skin.
        const V BiteAxis=Breast->GetComponentQuat().UnrotateVector(Out);
        double FirstEdge=DBL_MAX;
        V Snag=V::ZeroVector;
        TArray<V> BentBreast;
        TArray<FVector2D> WingUV;
        BentBreast.Reserve(Exterior.Num());
        WingUV.Reserve(Exterior.Num());
        for(const auto& Node:Exterior) {
            BentBreast.Add(Node.Position);
            WingUV.Add(Node.UV0);
            const double Along=Node.Position|BiteAxis;
            if(Along<FirstEdge) {FirstEdge=Along;Snag=Node.Position;}
        }
        // Rebase the same moving surface on the exposed cut. The
        // existing field keeps its pressure. Only the residual between
        // that loaded cut and the last visible pose enters the spring.
        if(!Offcuts.Contains(Nearest)) LoadTissue(Nearest,Seat,Jaw,0.);
        auto& BreastSkin=Offcuts.FindChecked(Nearest);
        const auto& OpenScan=LoadScan(TEXT("morsel"))[0];
        const V OpenSpan=Part.MorselScale();
        auto OpenTangent=OpenScan.Tangents;
        FBox OpenBounds(ForceInit);
        for(int i=0;i<BentBreast.Num();++i) {
            BreastSkin.Rest[i]=OpenScan.P[i]*OpenSpan;
            OpenBounds+=BreastSkin.Rest[i];
            BreastSkin.Normal[i]=(OpenScan.N[i]/OpenSpan).GetSafeNormal();
            OpenTangent[i].TangentX=(OpenTangent[i].TangentX*OpenSpan).GetSafeNormal();
        }
        BreastSkin.Center=OpenBounds.GetCenter();
        BreastSkin.Scale=OpenBounds.GetExtent().GetMax();
        BreastSkin.Release.SetNumUninitialized(BentBreast.Num());
        BreastSkin.Plumage.SetNumUninitialized(BentBreast.Num());
        double TearRadiusSq=1.e-6;
        for(const V& At:BentBreast) TearRadiusSq=FMath::Max(TearRadiusSq,V::DistSquared(At,Snag));
        for(int i=0;i<BentBreast.Num();++i) {
            BreastSkin.Plumage[i]=FVector2D(FMath::Sqrt(V::DistSquared(BentBreast[i],Snag)/TearRadiusSq),1.);
            const V FieldAt=Up+(BreastSkin.Rest[i]-BreastSkin.Center)/BreastSkin.Scale;
            BreastSkin.Release[i]=BentBreast[i]-BreastSkin.Rest[i]-BreastSkin.Field.Sample(FieldAt)*BreastSkin.Scale;
        }
        BreastSkin.ReleaseShift=V::ZeroVector;
        BreastSkin.Extension=1.;
        BreastSkin.Rate=0.;
        Breast->UpdateMeshSection(0,BentBreast,{},OpenScan.UV,{},WingUV,BreastSkin.Plumage,{},OpenTangent);
        Breast->SetMaterial(0,Surface(TEXT("cut")));
        Part.Facing.Reset();
        Part.UV=FLinearColor(1,1,0,0);
    }
    if(FMath::FloorToInt(G.Chew/Period-FCreature::BiteStart)!=FMath::FloorToInt(Before/Period-FCreature::BiteStart)) {
        const V Direction=G.Hide->GetComponentTransform().InverseTransformVectorNoScale(Out);
        G.Tissue.Strike(V(0,0,.91)+Direction*.81,Direction,8.9);
        LoadTissue(Nearest,Lip,-Out,-7.);
        G.RecoilRate-=Out*G.Radius()*3.2;
        G.Gulp=1.f;
        G.Throat=Direction;
        G.MouthCut.Taken=0.f;
        if(Part.Finish==TEXT("cut")) {
            const FQuat JawFrame=G.Hide->GetComponentQuat().Inverse();
            G.MouthCut.Turn=JawFrame*Nearest->GetComponentQuat();
            // Find the upper edge of the material caught between the
            // closing lips. Starting inside the meal hides the transfer.
            const V Size=Part.MorselScale();
            const V LipSide=(Rise-Out*.63).GetSafeNormal();
            const V LocalCut=Nearest->GetComponentQuat().UnrotateVector(LipSide);
            V Incision=V::ZeroVector;
            for(V Point:LoadScan(TEXT("morsel"))[0].P)
                if(((Point*Size-Incision)|LocalCut)>0.) Incision=Point*Size;
            G.MouthCut.Centre=JawFrame.RotateVector(G.Ingest-G.Pos())+G.MouthCut.Turn*(Incision*.88);
            G.MouthCut.Span=Size/FMath::Pow(double(Part.Food),1./3.);
        }
        Sound(TEXT("chew1"),G.Ingest);
        if(Part.Food>Portion&&(Force|Out)>0.) {
            const float WetCatch=G.CatchVolume(Before,Part.Food,-(Relative|Out),Mouth);
            if(WetCatch>0.f) Sound(TEXT("slap2"),Lip,WetCatch);
        }
        UE_LOG(LogTemp,Display,TEXT("Bite closed over %.2f kg at %.1f cm"),Part.Food,Range);
        if(Review) UE_LOG(LogTemp,Display,TEXT("Draw %.3f meal %s root %s direction %s lift %.2f"),
            Time,*G.Ingest.ToCompactString(),*G.Pos().ToCompactString(),*Out.ToCompactString(),Lift);
    }
    if(G.Gulp>0.f&&Part.Finish==TEXT("cut")) G.MouthCut.Taken+=Portion;
    const double Shrink=FMath::Pow(FMath::Max(.01f,1-Portion/Part.Food),1./3.);
    Part.Food-=Portion;
    Part.ContactMass=Part.Food>0.f?FMath::Max(Part.Food,.08f):0.f;
    AbsorbMass(Nearest,Portion,Part.ContactMass);
    Dirty=true;
    if(Part.Food<=0) {
        FString FoodKind=Part.Finish;
        Remove(Nearest);
        G.Grip=nullptr;
        if(&G==&Player&&Stage==Feeding&&FoodKind==TEXT("cut")) {
            if(Observer) {Observer->DestroyComponent();Observer=nullptr;}
            Stage=Hunting;StageTime=0;
            UE_LOG(LogTemp,Display,TEXT("Opening hunt at %.2f mass"),Player.Mass);
            FoodKind=TEXT("bird");
        }
        if(&G==&Player) NextAnimal(FoodKind);
        Sound(TEXT("gulp1"),G.Pos());
    } else {
        Part.Size*=Shrink;
        Nearest->SetWorldScale3D(Nearest->GetComponentScale()*Shrink);
        Nearest->SetMassOverrideInKg(NAME_None,Part.ContactMass,true);
        // The bite changed the convex before the physics step. Sweep
        // the surviving shape from here, as on a fresh fracture.
        CaptureRelease(MakeArrayView(&Nearest,1));
    }
}

// A remembered print can be unloading while the hand is still
// driving the load. Use the same spring as the next movement step.
static bool CarriesLoad(const FCreature& G,const FCreature::FPlant& Foot,UPrimitiveComponent* Item,V Velocity)
{
    return Foot.Floor.Get()!=Item&&Foot.Normal.Z>=.51&&G.Support(Foot,Velocity)>0.;
}

// The held object keeps its gravity. A taut muscle transmits the
// opposite load to the feet actually on the ground. A loose tread
// rolls under that pressure. In free fall use the reduced mass of the
// pair so pulling one end brings both together without lifting them.
static void CarryThroughFeet(FCreature& G,UPrimitiveComponent* Item,V& Acceleration,V Facing,V Velocity,double Tension,double Wetness,
    TFunctionRef<bool(double)> AllowPull)
{
    struct FSupport {UPrimitiveComponent* Base; V At; double Weight;};
    TArray<FSupport,TInlineAllocator<6>> Pads;
    const double Kg=Item->GetMass();
    const double R=G.Radius();
    const V Core=G.Pos();
    double Total=0.;
    const V Gravity=Up*Item->GetWorld()->GetGravityZ();
    for(const auto& Leg:G.Plants) {
        if(!CarriesLoad(G,Leg,Item,Velocity)) continue;
        auto* Base=Leg.Floor.Get();
        const double Height=(Core.Z-Leg.Point.Z)/R;
        const double Press=FMath::SmoothStep(.25,.68,Height)*(1.-FMath::SmoothStep(1.11,1.56,Height));
        const double Front=FMath::Clamp(((Leg.Point-Core)|Facing)/R,-1.,1.);
        const double Capacity=Base->IsSimulatingPhysics()?FMath::Min(1.,Base->GetMass()*2.2/Kg):1.;
        const double Weight=Press*Capacity*Leg.Normal.Z*(1.+Front*.58);
        if(Weight<=0.) continue;
        Pads.Add({Base,Leg.Point,Weight});
        Total+=Weight;
    }
    const double Footing=FMath::SmoothStep(.0,1.83,Total);
    // A free shoulder shares the stroke with the load. Only the
    // fraction delivered to the load can exhaust its clearance.
    const double Share=G.PhysicalMass()/(Kg+G.PhysicalMass());
    if(!AllowPull(Tension*(Footing+(1.-Footing)*Share))) return;
    const V Supported=(Acceleration-Gravity)*(Kg*Footing*Tension);
    const V FreePull=Acceleration*(Kg*G.PhysicalMass()/(Kg+G.PhysicalMass())*(1.-Footing)*Tension);
    // Resolve the part the planted feet can transmit. Once the shoe
    // slides, the remaining stroke separates two moving masses, just
    // as it does in the air. Their relative acceleration must not grow
    // when the hip gives way.
    const double Normal=FMath::Max(0.,Supported.Z-G.PhysicalMass()*Gravity.Z*Footing);
    const V Shear=Flat(Supported);
    const V Grip=Shear.GetClampedToMaxSize(PadFriction(Wetness)*Normal);
    const V Braced=Grip+Up*Supported.Z;
    const V Relative=FreePull+(Shear-Grip)*Share;
    Item->AddForce(Braced+Relative);
    G.Body->AddForce(-Relative);
    for(const auto& Foot:Pads) {
        if(Foot.Base->IsSimulatingPhysics())
            Foot.Base->AddForceAtLocation(-Braced*(Foot.Weight/Total),Foot.At);
    }
}

static constexpr double CastLift=229.;

// A release must fit both the speed available from the full stroke
// and the impulse still available to change the load's actual velocity.
// Find the first reachable flight time, or the least shortfall.
V FStreet::CastDirection(V Gap,V Speed,double LaunchSpeed,double Gravity,V Inherited,double WristLimit)
{
    const V Start=Inherited-Up*CastLift;
    const bool Limited=WristLimit<LaunchSpeed+Start.Size();
    auto Distance=[&](double T) {
        return Gap+Speed*T-Up*(CastLift*T+.5*Gravity*T*T);
    };
    auto Shortfall=[&](double T) {
        const V Path=Distance(T);
        const double Stroke=Path.Size()-LaunchSpeed*T;
        return Limited?FMath::Max(Stroke,(Path-Start*T).Size()-WristLimit*T):Stroke;
    };
    double BestT=0.,Miss=Gap.Size(),Last=0.;
    for(int k=1;k<=96;k++) {
        const double T=k/24.;
        const double Error=Shortfall(T);
        if(Error<=0.) {
            double High=T;
            for(int j=0;j<12;j++) {
                const double Mid=.5*(Last+High);
                if(Shortfall(Mid)>0.) Last=Mid;
                else High=Mid;
            }
            BestT=High;
            break;
        }
        if(Error<Miss) {BestT=T;Miss=Error;}
        Last=T;
    }
    const V Path=Distance(BestT);
    const V Change=Path-Start*BestT;
    if(Limited&&BestT>0.&&Change.Size()-WristLimit*BestT>Path.Size()-LaunchSpeed*BestT) {
        // The wrist clips the change, not the final velocity. Extend
        // the needed change to the full-speed sphere along its ray so
        // that clipping preserves both the elevation and lateral lead.
        const V Axis=Change.GetSafeNormal();
        const double Along=Start|Axis;
        const double Square=LaunchSpeed*LaunchSpeed-Start.SizeSquared()+Along*Along;
        if(Square>=0.) {
            const double Reach=FMath::Sqrt(Square)-Along;
            if(Reach>=WristLimit) return (Start+Axis*Reach).GetSafeNormal();
        }
    }
    return Path.GetSafeNormal(1.e-6,Gap.GetSafeNormal());
}

// The preview and F press must agree even if the pointed object is
// bolted down or a moving load will leave reach during finger closure.
FStreet::FGripChoice FStreet::ChooseLoad() const
{
    FGripChoice Choice;
    const V P=Player.Pos(),F=Player.Facing;
    // Compare in 3D so a chip underfoot and a panel ahead can
    // share a bearing without the chip owning both aim angles.
    FHitResult EyePick;
    const V PickDirection=Orbit()?SightAim(P,&EyePick):F;
    const auto PalmSight=Trace(P,P+PickDirection*PickupReach,0.,Player.Body);
    const V LifterSpeed=Player.Body->GetPhysicsLinearVelocity();
    const V PalmTravel=LifterSpeed*PalmCloseSeconds;
    // Explain this reach only. A case revealed later was not its target.
    Choice.Mount=Orbit()&&!Targeting()&&PalmSight.IsValidBlockingHit()&&
        Displays.Contains(PalmSight.GetComponent())?PalmSight.GetComponent():nullptr;
    double Best=DBL_MAX;
    for(auto& [M,Part]:Parts) if(Part.Kind==FPart::Loose) {
        if(M->Bounds.GetBox().ComputeSquaredDistanceToPoint(P)>FMath::Square(PickupReach)) continue;
        V Closest;
        double D=M->GetClosestPointOnCollision(P,Closest);
        if(D<0||D>PickupReach) continue;
        const double Kg=SettledPieces.Contains(M)?Part.ContactMass:M->GetMass();
        if(Kg>=1800) continue;
        // Keep a useful slab in reach selectable over a tiny chip at the feet.
        // Turning to face a piece gives it priority within the same pile.
        // A clipped panel presents only the area left by the cut.
        // Use the side of a square of that area for its grip value.
        // A long splinter cannot cover the full width of its box.
        const auto* Joined=BrickJoints.Find(M);
        double Area=Part.Outline.IsEmpty()?0.:Part.Area();
        if(Joined) for(const auto& Link:Joined->Links) Area+=Link.Other.Area();
        const double GripWidth=Part.Outline.IsEmpty()?Part.Size.GetMax():FMath::Sqrt(Area);
        const double Span=GripWidth+(Joined?Part.Size.X:Part.Size.GetMin());
        const V Pivot=M->GetComponentLocation();
        const V Center=Joined?M->Bounds.Origin:Pivot;
        const double MassBias=FMath::Min(89.,FMath::Sqrt(Kg)*9.);
        // A useful shield earns preference, but lifting a load many
        // times our own mass consumes most of the reach of a stroke.
        // Keep it selectable when it is the only accessible piece.
        const double Overload=FMath::Max(0.,Kg/FMath::Max(1.f,Player.PhysicalMass())-4.);
        const double Effort=Player.Radius()*.23*Overload;
        double Score=D+Effort-1.18*FMath::Min(Span,155.)-87*((Center-P).GetSafeNormal()|PickDirection)-MassBias;
        // The eye chooses the load. A chip on the converging arm ray
        // can block one grip without owning the cursor.
        bool Pointed=Orbit()&&!Targeting()&&Effort==0.&&EyePick.IsValidBlockingHit()&&EyePick.GetComponent()==M;
        if(!Pointed&&Score>=Best) continue;
        // A visible face can belong to a beam wedged beneath the
        // entire heap. Sweep its real hull before preferring it to
        // a lighter block that has space to rise.
        TArray<FHitResult> Caps;
        const double Height=FMath::Clamp(Player.Radius()*1.23,65.,136.);
        SweepLoad(World,M,Player.Body,Pivot,Pivot+Up*Height,Caps);
        if(!Caps.IsEmpty()) {
            double Penalty=0.;
            for(const auto& Cap:Caps) {
                const auto* Lid=Cap.GetComponent();
                if(!Lid||!Cap.bBlockingHit||Cap.Normal.Z>-.1) continue;
                const double Burden=Lid->IsSimulatingPhysics()?FMath::Min(1.,Lid->GetMass()/Player.PhysicalMass()):1.;
                // Only the normal component arrests the lift. The
                // reaction on a sloped chip also acts along that normal.
                Penalty=FMath::Max(Penalty,(1.-double(Cap.Time))*Burden*412.*FMath::Square(Cap.Normal.Z));
            }
            Score+=Penalty;
            if(Penalty>0.) Pointed=false;
            if(!Pointed&&Score>=Best) continue;
        }
        // Seek the exposed face first. The centre of a tipping rack
        // can be hidden behind its stock while its rim is in reach.
        const V Side=(Up^F)*Player.Radius()*.68,High=P+Up*Player.Radius()*.82;
        // Predict the rotation about the centre of mass during
        // closure. A tipping panel can lose the top edge while a
        // lower edge comes towards the hand. Query that patch in
        // the current hull and require a clear reach to it now too.
        const V Hub=M->GetCenterOfMass();
        const V Advance=(M->GetPhysicsLinearVelocity()-LifterSpeed)*PalmCloseSeconds;
        const V Spin=M->GetPhysicsAngularVelocityInRadians();
        const FQuat Roll=FQuat::MakeFromRotationVector(Spin*PalmCloseSeconds);
        const V AtClose=Hub+Roll.UnrotateVector(P-Hub-Advance);
        FCollisionQueryParams Path;
        Path.AddIgnoredComponent(M);
        Path.AddIgnoredComponent(Player.Body);
        FCollisionResponseParams Fixed;
        Fixed.CollisionResponse.SetResponse(ECC_PhysicsBody,ECR_Ignore);
        auto CloseOn=[&](V From,const FHitResult& H) {
            if(H.GetComponent()!=M||H.Distance>PickupReach) return false;
            if(From!=P&&Trace(P,From,6.,Player.Body,M).bBlockingHit) return false;
            const V Future=Hub+Roll.RotateVector(H.ImpactPoint-Hub)+Advance;
            if(V::DistSquared2D(Future,P)>FMath::Square(PickupReach)) return false;
            // Every grip needs the same room as the pointed reach.
            // A nearest-point ray can pass through a slot that just
            // stopped the hand, even when the load is stationary.
            if(Trace(From,H.ImpactPoint,6.,Player.Body,M).bBlockingHit) return false;
            // A moving edge may still be in reach but falling behind
            // the sill. Choose a patch with room for the closing hand.
            // Fixed obstacles see both endpoints move even when the
            // grip patch is stationary relative to the carrier.
            if(!Future.Equals(H.ImpactPoint,1.)||!PalmTravel.IsNearlyZero(1.)) {
                const auto Palm=FCollisionShape::MakeSphere(6.f);
                if(World->SweepTestByChannel(P+PalmTravel,Future+PalmTravel,FQuat::Identity,ECC_Visibility,Palm,Path,Fixed)) return false;
            }
            Best=Score;
            Choice.Item=M;
            Choice.Patch=M->GetComponentTransform().InverseTransformPosition(H.ImpactPoint);
            return true;
        };
        // Validate both the current hand width and where the
        // moving face will be when the fingers close.
        if(Pointed) CloseOn(P,PalmSight);
        // Choose the same nearest working grip on that object
        // as before, falling back to the exposed sighted end.
        // The compound pivot belongs to one member. Chasing it past a
        // contact on the other shifts the palm when the members swap.
        const V Samples[]={P,High,P+Side,P-Side,High+Side,High-Side,AtClose};
        for(int j=0;j<UE_ARRAY_COUNT(Samples);++j) {
            const bool Closing=j==UE_ARRAY_COUNT(Samples)-1;
            if(Closing&&Spin.IsNearlyZero()&&Advance.IsNearlyZero()) break;
            const V From=Closing?P:Samples[j];
            V Contact;
            const double Reach=M->GetClosestPointOnCollision(Samples[j],Contact);
            if(Reach<0||(!Closing&&Reach>PickupReach)) continue;
            const V Aim=Reach>.5?Contact+(Joined?Contact-From:Center-Contact).GetSafeNormal()*3.:Center;
            if(CloseOn(From,Trace(From,Aim,0,Player.Body))) break;
        }
        // The cursor selects a load. If the lip clips the fingers
        // along the ray, a clear grip on that same load still counts.
        if(Pointed&&Choice.Item==M) break;
        // A post can hide every closest point and leave the aimed
        // end exposed. The ray from the body must reach that face
        // now and the same patch must survive the closing stroke.
        if(!Pointed&&Choice.Item!=M&&PalmSight.IsValidBlockingHit()) CloseOn(P,PalmSight);
    }
    return Choice;
}

void FStreet::HandleDebris(const FInputFrame& I,float Dt)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_HandleDebris);
    // A hit can break the shield in the same step. The shoulder still
    // carries the impact through the next part of the stride.
    GripRecoil=FMath::Max(0.f,GripRecoil-Dt);
    V P=Player.Pos(),F=Player.Facing;
    // Only a spent, empty hand can retry without a separate release tick.
    const bool BeginGrip=!WasLift||(I.LiftAgain&&LiftConsumed&&!Held);
    if(BeginGrip||!I.Lift||I.Parry) {
        GripMount.Reset();
        PeeledLoad.Reset();
        // A parry dismisses a loss or break. If the wrist peeled,
        // dismiss the obstruction hint but keep the release instruction
        // until the player actually lets go of F.
        const bool Retry=GripLoss==EGripLoss::Blocked||GripLoss==EGripLoss::ReleaseOnly;
        GripLoss=Retry&&!BeginGrip&&I.Lift&&LiftConsumed&&!Held?EGripLoss::ReleaseOnly:EGripLoss::None;
    } else if(GripLoss==EGripLoss::Blocked&&!PeeledLoad.IsExplicitlyNull()) {
        // The hand is still empty. Stop asking for another step once
        // the same path that peeled it is open, or the load is gone.
        auto* DroppedLoad=PeeledLoad.Get();
        FHitResult RemainingLip;
        if(!DroppedLoad||!DroppedLoad->IsRegistered()||
           DroppedLoad->Bounds.GetBox().ComputeSquaredDistanceToPoint(P)>FMath::Square(PickupReach)||
           !GripBarrier(Player,DroppedLoad,Player.Socket(LoadScan(Player.Anatomy)[0].Rims[0]),
                        DroppedLoad->GetComponentTransform().TransformPosition(GripPatch),RemainingLip))
            GripLoss=EGripLoss::ReleaseOnly;
    }
    if(I.Parry) {
        // Opening the hand ends the drive before it acts. A struck
        // plate keeps its translation, spin and pending impulses.
        if(Held) {
            ReleaseView={Held,Held->GetComponentLocation(),F,float(Time)};
            ThrowTime=0.f;
            Held=nullptr;Dirty=true;
            UE_LOG(LogTemp,Display,TEXT("Debris released as cover"));
        }
        // A drop and a cancelled reach both spend this press, even
        // when both edges arrived before the same simulation step.
        if(WasLift||I.Lift) LiftConsumed=true;
    } else if(I.Lift&&BeginGrip&&!Held) {
        const FGripChoice Choice=ChooseLoad();
        GripMount=Choice.Mount;
        Held=Choice.Item;
        if(Held) {
            ThawDebris(Held);
            GripPatch=Choice.Patch;
        }
        LiftConsumed=Held!=nullptr;
        if(Held) {
            if(Held==LaunchedDebris.Get()) LaunchedDebris.Reset();
            GripAge=GripRecoil=ThrowTime=0;
            Player.Flexor.GripEnds.Reset();
            // Commit the carrying side on pickup. Moving the mouse past
            // the spine afterwards must not swap a loaded wrist.
            const double FromSide=(Camera-P)|(Up^F);
            LiftSide=Orbit()&&FMath::Abs(FromSide)>1.?(FromSide<0.?-1:1):CameraMount;
            UE_LOG(LogTemp,Display,TEXT("Raised %.1f kg of debris (%s)"),Held->GetMass(),*Parts[Held].Finish);
        }
    }
    if(Held) {
        // A release spends the loaded grip even if F is already down
        // again. Only an empty hand can use that press to start a grip.
        const bool CarryHeld=I.Lift&&!ThrowTime&&(BeginGrip||!I.LiftAgain);
        // Carry the piece around the body. A direct pull from behind would
        // drive it into the creature and turn the held stone into a motor.
        // Steer the whole pair by its bounds, independently of which brick
        // owns the pivot. Shape sweeps still start at the component origin.
        const bool Joined=BrickJoints.Contains(Held);
        const V CarryAt=Joined?Held->Bounds.Origin:Held->GetComponentLocation();
        const V ToPivot=Held->GetComponentLocation()-CarryAt;
        const V Offset=CarryAt-P;
        // A locked camera can swing out to see around a post. The
        // hand guards the opponent's bearing, independent of that pan.
        const V ThreatOffset=Targeting()?TrackedPosition()-P:V::ZeroVector;
        // Lower the load over the same distance the hand has to
        // travel. Keep full guard at close range. A rival moving
        // across the boundary cannot flip the entire lift in one tick.
        constexpr double GuardHeight=19.,GuardRange=1000.;
        const double Radius=Held->Bounds.SphereRadius;
        const double Drop=74.+FMath::Clamp(Radius*.43,0.,65.)-GuardHeight;
        const double CarryShare=Targeting()?FMath::SmoothStep(GuardRange,GuardRange+Drop,ThreatOffset.Size()):1.;
        const V GuardAxis=Flat(ThreatOffset).GetSafeNormal(1.e-6,F);
        V Bearing=CarryShare>=1.?F:CarryShare<=0.?GuardAxis:
            GuardAxis.RotateAngleAxis(CarryShare*FMath::FindDeltaAngleDegrees(GuardAxis.Rotation().Yaw,F.Rotation().Yaw),Up);
        TArray<FHitResult> LiftHits;
        FCollisionResponseParams Fixed(Held->GetCollisionResponseToChannels());
        Fixed.CollisionResponse.SetResponse(ECC_PhysicsBody,ECR_Ignore);
        auto Blocked=[&](V From,V Step) {
            LiftHits.Reset();
            // A sweep stops at the first blocker. A loose chip
            // in front of the sill must not hide that course when
            // planning the lift. Chaos still handles both contacts.
            SweepLoad(World,Held,Player.Body,From,From+Step,LiftHits,&Fixed);
            for(const auto& Face:LiftHits) {
                auto* Stop=Face.GetComponent();
                if(Face.bBlockingHit&&Stop&&!Stop->IsSimulatingPhysics()&&
                    Stop->IsPhysicsCollisionEnabled()&&(Step|Face.Normal)<-.01) return true;
            }
            return false;
        };
        // A hand-sized piece rides on the side where the fingers
        // closed. Wider or heavier loads settle over the stance. Turn
        // through the existing lift arc, leaving the full wall sweep
        // and the wrist's collision and acceleration limits in force.
        const double Load=Held->GetMass()/(Player.PhysicalMass()+Held->GetMass());
        const double Torso=Player.Radius();
        const double OneHand=OneHandShare(Load,Torso,Radius);
        const double LiftTime=.35+.42*Load;
        const double Gather=Targeting()?0.:FMath::SmoothStep(LiftTime,LiftTime+PalmCloseSeconds,double(GripAge));
        if(!Targeting()&&OneHand>0.&&GripAge>0.f) {
            // Even a pebble needs the elbow room in ExtentFor below.
            // Project the offset from that same lever. Using the full
            // bounding sphere alone oversteers a small load at a post.
            const double ReachAtLift=Torso+42.+FMath::Max(.5*Torso,Radius);
            // Once the load is out of the pile, let the hand come
            // outside the shoulder. A narrow load needs room for the
            // knuckles. Broader pieces already span that distance.
            const double Spread=FMath::Max(.68*Torso,1.23*Torso-Radius);
            // Until the elbow is beyond the chest, keep drawing the
            // wrist forward. Swinging it wide inside that arc drives
            // the knuckles into the nearest jamb.
            const double Outside=FMath::SmoothStep(Torso+42.,ReachAtLift,Offset.Size2D());
            const double Across=FMath::Lerp(.68*Torso,Spread,Gather*Outside)*LiftSide*OneHand*
                FMath::SmoothStep(.0,PalmCloseSeconds,double(GripAge));
            const V Beside=Bearing.RotateAngleAxis(FMath::RadiansToDegrees(FMath::Asin(Across/ReachAtLift)),Up);
            const V ToSide=Beside*ReachAtLift+Up*(GuardHeight+Drop)-Offset;
            if(!Blocked(P+Offset+ToPivot,ToSide)) Bearing=Beside;
        }
        const double Turn=FMath::FindDeltaAngleDegrees(Offset.Rotation().Yaw,Bearing.Rotation().Yaw);
        // For a half turn either shoulder can lead. Check a short arc
        // at the actual carrying height before feeding a panel behind
        // a post. These sweeps choose the direction of effort only.
        // The elbow, grip, and rigid body still resolve every contact.
        double Stroke=FMath::Clamp(Turn,-32.,32.);
        if(CarryHeld&&FMath::Abs(Turn)>=120.&&
           Offset.SizeSquared2D()<=FMath::Square(Player.Radius()+42.+Radius)) {
            auto ClearArc=[&](double Degrees) {
                V From=Held->GetComponentLocation();
                const int Steps=FMath::CeilToInt(FMath::Abs(Degrees)/40.);
                for(int Step=1;Step<=Steps;++Step) {
                    const V To=P+Offset.RotateAngleAxis(Degrees*Step/Steps,Up)+ToPivot;
                    if(Blocked(From,To-From)) return false;
                    From=To;
                }
                return true;
            };
            if(!ClearArc(Turn)&&ClearArc(Turn-FMath::Sign(Turn)*360.)) Stroke=-Stroke;
        }
        V Reach=Bearing.RotateAngleAxis(Stroke-Turn,Up);
        if(!CarryHeld) {
            if(!ThrowTime) ThrowAim=Orbit()?SightAim(CarryAt):View.Vector();
            ThrowTime+=Dt;
        }
        const double Cast=FMath::Min(1.,ThrowTime/(.151+.48*Load));
        // Take the mass back over the supporting feet before the shoulder
        // drives forward. Gravity and collisions still act on the throw.
        const double Back=FMath::SmoothStep(.0,.34,Cast)*(1.-FMath::SmoothStep(.45,.88,Cast));
        const double Extend=FMath::SmoothStep(.49,.975,Cast);
        // Keep the outside edge clear of the shoulder as the hand
        // draws a heavy load back. The push begins from a planted stance.
        V Wind=Reach.RotateAngleAxis(49.*Load*Back,Up);
        // A shelf can be several metres wide and only a handspan
        // deep. After clearing the pile, bend the elbow according to
        // the actual near face in the direction of the loaded wrist.
        // Leave the bounding sphere available while extracting it.
        auto ExtentFor=[&](V Along,double Bend) {
            const double ShoulderRoom=Player.Radius()+42.;
            if(Bend<=0.) return ShoulderRoom+Radius;
            const auto& LoadFrame=Held->GetComponentTransform();
            const auto Relative=Held->CalcBounds(FTransform(Along.Rotation().Quaternion().Inverse()*LoadFrame.GetRotation(),
                V::ZeroVector,LoadFrame.GetScale3D()));
            const double Depth=FMath::Max(Player.Radius()*.5,Relative.BoxExtent.X-(Joined?0.:Relative.Origin.X));
            return ShoulderRoom+FMath::Lerp(Radius,Depth,Bend);
        };
        double Extent=ExtentFor(Wind,Gather);
        double Level=GuardHeight+Drop*CarryShare;
        // A wide guard may already be inside its full carry radius.
        // If the near face still leaves elbow room, draw it through
        // the opening before driving the wrist into a fixed edge.
        if(CarryHeld) {
            const V Radial=Dir(Offset);
            if(!Wind.Equals(Radial,.0001)&&(Offset.SizeSquared2D()>Extent*Extent||
                Offset.SizeSquared2D()>FMath::Square(ExtentFor(Radial,1.)))) {
                const V At=Held->GetComponentLocation();
                const V SwingTo=P+Wind*Extent+Up*Level+ToPivot;
                TArray<FHitResult> Turns;
                // A loose sliver must not hide the fixed jamb behind
                // it when choosing the draw. Keep the force sweep intact.
                SweepLoad(World,Held,Player.Body,At,SwingTo,Turns,&Fixed);
                for(const auto& Face:Turns) {
                    const auto* Stop=Face.GetComponent();
                    if(!Face.bBlockingHit||!Stop||Stop->IsSimulatingPhysics()||!Stop->IsPhysicsCollisionEnabled()) continue;
                    if(((SwingTo-At)|Face.Normal)>=0.) continue;
                    Reach=Wind=Radial;
                    // Pull through the opening at guard height. Lifting
                    // overhead while still in the jamb seats the top
                    // of a broad plate against the lintel.
                    Level=GuardHeight;
                    Extent=ExtentFor(Wind,1.);
                    break;
                }
            }
        }
        V Target=P+Wind*Extent+Up*(Level+88.*Back*Load)+ThrowAim*(Extend*114.);
        const double ThrowSpeed=Tune.ThrowSpeed*FMath::Clamp(2140.*FMath::Sqrt(Player.PhysicalMass()/FMath::Max(1.f,Held->GetMass())),640.,2230.);
        const V Before=Held->GetPhysicsLinearVelocity();
        const double WristLimit=ThrowSpeed*(1.09-.71*Load);
        if(Cast>0.&&Locked&&(!Won||Scout.Body)) {
            const FCreature& OpponentBody=WatchingScout()?Scout:Rival;
            const V Gap=TrackedPosition()-Held->GetCenterOfMass();
            if((Gap|F)>OpponentBody.Radius()*.5) {
                const V Aim=CastDirection(Gap,TrackedMotion(),
                    ThrowSpeed,World->GetGravityZ(),Before,WristLimit);
                ThrowAim=FMath::RInterpConstantTo(ThrowAim.Rotation(),Aim.Rotation(),Dt,144.).Vector();
            }
        }
        V ThrowVelocity=ThrowAim*ThrowSpeed+Up*CastLift;
        // The hand adds a little loft to an unaided throw. Spend only
        // the headroom above the actual top of the load. The player
        // can still aim directly at a beam, and a locked interception
        // has already solved for gravity and the wrist's full stroke.
        if(Cast>0.&&!Locked&&ThrowVelocity.Z>0.) {
            const V Centre=Held->Bounds.Origin;
            const double Top=Centre.Z+Held->Bounds.BoxExtent.Z;
            const double Gravity=FMath::Max(0.,-double(World->GetGravityZ()));
            const double Rise=FMath::Square(ThrowVelocity.Z)/(2.*FMath::Max(1.,Gravity));
            const V Above(Centre.X,Centre.Y,Top+Rise+2.);
            const auto Roof=Trace(Centre,Above,0.,Player.Body,Held);
            if(Roof.IsValidBlockingHit()&&Roof.ImpactNormal.Z<-.65) {
                const double Available=FMath::Max(0.,Roof.ImpactPoint.Z-Top-2.);
                const double Vertical=FMath::Sqrt(2.*Gravity*Available);
                ThrowVelocity.Z=FMath::Clamp(Vertical,ThrowAim.Z*ThrowSpeed,ThrowVelocity.Z);
            }
        }
        // Reserve headroom for the rotated load through the wind-up.
        // Pulling the rack through the ceiling wedges it in the slab.
        if(Radius>58.) {
            const V Below(Target.X,Target.Y,P.Z);
            auto Ceiling=Trace(Below,Below+Up*(Radius+278.),9.,Player.Body,Held);
            if(Ceiling.bBlockingHit&&Ceiling.ImpactNormal.Z<-.65)
                Target.Z=FMath::Min(Target.Z,Ceiling.Location.Z-Held->Bounds.BoxExtent.Z-11.);
        }
        // First lift out of the pile. A diagonal pull against the
        // adjoining rubble can jam the face below a neighbouring slab.
        if(CarryShare>0.&&Cast<.4) {
            const double Extract=CarryShare*(1.-FMath::SmoothStep(.11,LiftTime,double(GripAge)))
                *FMath::SmoothStep(17.,92.,Target.Z-CarryAt.Z);
            Target-=Flat(Target-CarryAt)*Extract;
            // A hand at full reach needs to draw the weight in before
            // turning or lifting it to the shoulder. Keep an outlying
            // grip low and radial until the elbow can bend under it.
            const double Far=FMath::SmoothStep(.25,1.05,(Offset.Size2D()-Extent)/Player.Radius());
            const V Draw=P+Dir(Offset)*Extent;
            Target=FMath::Lerp(Target,Draw,Extract*Far);
        }
        // From here the target translates the actual hull and wrist patch.
        Target+=ToPivot;
        // A slab can have a clear grip but still be too low to draw
        // through a breach. Lift before pulling against the sill. Use
        // the actual rotated hull on both legs of that route. A loose
        // obstacle is free to move under the original pull.
        if(CarryHeld&&Offset.SizeSquared2D()>Extent*Extent) {
            const V At=Held->GetComponentLocation();
            const V Draw=Flat(Target-At);
            const double Headroom=P.Z+GuardHeight+Drop-CarryAt.Z;
            if(Headroom>0.&&Draw.SizeSquared()>1.) {
                if(Blocked(At,Draw)) {
                    const double Step=FMath::Max(.4*Player.Radius(),Headroom*.25);
                    const V Side=Up^Dir(Draw);
                    // A turning fragment can span a jamb as well as a
                    // sill. Fit the hull over the sill first, then try
                    // a shoulder-width shift either way. Both strokes
                    // must clear the actual aperture at this angle.
                    bool Found=false;
                    for(double Across:{0.,.77,-.77}) {
                        const V Shift=Side*(Player.Radius()*Across);
                        for(double Lift=FMath::Min(Step,Headroom);;Lift=FMath::Min(Headroom,Lift+Step)) {
                            const V Bend=Shift+Up*Lift;
                            if(!Blocked(At,Bend)&&!Blocked(At+Bend,Draw)) {
                                Target=At+Bend;
                                Found=true;
                                break;
                            }
                            if(Lift>=Headroom) break;
                        }
                        if(Found) break;
                    }
                }
            }
        }
        GripAge+=Dt;
        // Plant against the load first. Reach speed is relative to the
        // carrier so a heavy chunk can still travel with a running body.
        const double Taut=FMath::SmoothStep(.137,.234+.24*Load,double(GripAge));
        const double Sink=FMath::Sin(PI*FMath::Min(1.,GripAge/(.23+.46*Load)));
        const double Yield=GuardYield(GripRecoil);
        const double Compliance=Yield*Load;
        Target-=Reach*(Compliance*96.)+Up*(Compliance*31.);
        // A small load can clear an upright while the forearm would
        // cross it. Keep the seized face on this side and slide along
        // the edge. Leave an existing reach over a sill to the elbow.
        if(CarryHeld&&GripAge>=PalmCloseSeconds&&!Player.Flexor.GripSpan.IsNearlyZero()) {
            const V At=Held->GetComponentLocation();
            const V AtGrip=Held->GetComponentTransform().TransformPosition(GripPatch);
            const V GoalGrip=AtGrip+(Target-At);
            FHitResult Lip;
            if(GripBarrier(Player,Held,Player.Socket(LoadScan(Player.Anatomy)[0].Rims[0]),GoalGrip,Lip)) {
                const double Room=(AtGrip-Lip.ImpactPoint)|Lip.ImpactNormal;
                const double Depth=(Lip.ImpactPoint-GoalGrip)|Lip.ImpactNormal;
                if(Room>0.&&Depth>0.) {
                    const V Along=Target+Lip.ImpactNormal*(Depth+FMath::Min(Room,.23*Player.Radius()));
                    if(!Blocked(At,Along-At)) Target=Along;
                }
            }
        }
        const V Delta=Target-Held->GetComponentLocation();
        const double Speed=FMath::Clamp(589.*FMath::Sqrt(Player.PhysicalMass()/Held->GetMass()),278.,1540.)*(1.+Back*.42+Extend*1.6);
        // Accelerate through the last part of the arc, leaving only
        // residual momentum for the final impulse at the fingers.
        const V CarrierV=Player.Body->GetPhysicsLinearVelocity();
        const V CarryVelocity=(Delta*10.).GetClampedToMaxSize(Speed)*Taut+CarrierV;
        const V Desired=FMath::Lerp(CarryVelocity,ThrowVelocity,FMath::SmoothStep(.65,.94,Cast));
        const double Stiffness=15.-Compliance*10.;
        V Acceleration=((Desired-Before)*Stiffness).GetClampedToMaxSize(Speed*9.);
        bool Slipped=false;
        auto AllowPull=[&](double Transfer) {
            if(!CarryHeld||Transfer<=0.||Acceleration.IsNearlyZero()) return true;
            // A held slab can seat against the far face of a breached
            // wall. Pay only the extra acceleration that fits in the
            // remaining gap. Existing velocity, spin and the collision
            // impulse still belong to Chaos.
            const V At=Held->GetComponentLocation();
            TArray<FHitResult> Loads;
            // A loose corner can touch before the opposite corner hits
            // a wall. Only the fixed stop limits hand work here.
            SweepLoad(World,Held,Player.Body,At,At+Acceleration*(.5*Dt*Dt*Transfer),Loads,&Fixed);
            for(const auto& Face:Loads) {
                const auto* Stop=Face.GetComponent();
                if(!Face.bBlockingHit||!Stop||Stop->IsSimulatingPhysics()||
                   !Stop->IsPhysicsCollisionEnabled()) continue;
                const double Push=-(Acceleration|Face.Normal);
                if(Push<=0.) continue;
                Acceleration+=Face.Normal*(Push*(1.-Face.Time));
                if(Face.Time>0.f) continue;
                // Backing past the reach of both pickup and arm payout
                // peels the palm. Use the actual seized point on a turning
                // load, never its centre or a camera ray.
                const V Patch=Held->GetComponentTransform().TransformPosition(GripPatch);
                const V Apart=P-Patch;
                if((I.Move|Apart)>0.&&Apart.Size()>FMath::Max(330.,3.6*Player.Radius())&&
                   ((Player.Body->GetPhysicsLinearVelocity()-Held->GetPhysicsLinearVelocityAtPoint(Patch))|Apart)>0.) {
                    Slipped=true;
                    Acceleration=V::ZeroVector;
                    return false;
                }
            }
            return true;
        };
        // HandleDebris runs before Move follows a moving tread.
        Player.RefreshPlants(false);
        if(Cast<1.) CarryThroughFeet(Player,Held,Acceleration,Reach,CarrierV,Taut,Wet*Tune.WetSlip,AllowPull);
        // Prepare the stance during the reach, but only while
        // the grip is still possible.
        if(!Slipped) {
            const double Effort=FMath::Min(.96,Load*(.67*Sink+.28+.28*Taut+1.12*Yield+.64*Back));
            Player.Load=FMath::Max(Player.Load,float(Effort));
            Player.LeanRate.X+=(Sink*9.-Yield*24.-Back*31.+Extend*47.)*Load*Dt;
            Player.LeanRate.Y+=(Back*12.-Extend*26.)*Load*Dt;
        }
        // Turn a broad, flat face outward so that released cover can screen
        // the creature. Keep existing spin when a falling block is caught.
        const V Size=Joined?Held->CalcBounds(FTransform::Identity).BoxExtent*2.:Parts[Held].Size;
        const int Short=Size.X<Size.Y?(Size.X<Size.Z?0:2):(Size.Y<Size.Z?1:2);
        V Axis=Held->GetComponentQuat().RotateVector(Short==0?V::ForwardVector:Short==1?V::RightVector:Up);
        if((Axis|Reach)<0) Axis=-Axis;
        const V Spin=Held->GetPhysicsAngularVelocityInRadians();
        const V Tilt=(Axis^Wind)*5.3-(Reach^Up)*(Compliance*11.2+Back*1.72)-Up*(Extend*(3.74-2.37*Load));
        // A broad lintel resists being turned faster than a loose brick.
        // Leave the spin imparted by contact in the solver.
        const double Response=FMath::Lerp(15.,6.1,Load);
        const double Limit=FMath::Clamp(2350./FMath::Max(1.,Radius),6.,43.);
        if(!Slipped&&Cast<1.&&Taut>0.) {
            // The release has its own wrist impulse. Only a sustained
            // pull contributes a weight and recoil over this step.
            Player.RecoilRate-=Acceleration*(Load*Dt*.137*Taut);
            Player.LeanRate.X+=Load*Dt*4.2*Taut;
            Held->AddTorqueInRadians(((Tilt-Spin)*Response).GetClampedToMaxSize(Limit)*Taut,NAME_None,true);
        }
        if(Slipped) {
            GripLoss=EGripLoss::OutOfReach;
            Player.Recovery=FCreature::ReturnTime;
            Held=nullptr;
            Dirty=true;
        } else if(Cast>=1.) {
            ReleaseView={Held,Held->GetComponentLocation(),ThrowAim,float(Time)};
            LaunchedDebris=Held;LaunchPoint=ReleaseView.Origin;
            // The wind-up does work on the block. When the pile has
            // absorbed that work the wrist cannot replace the whole
            // throw in the last simulation step.
            const V Finish=(ThrowVelocity-Before).GetClampedToMaxSize(WristLimit);
            V FreeDrift=Before;
            if(Displays.Contains(Held)) {
                // A rack pulled away from its open row cannot accelerate
                // loose goods through the back. Let them keep tray motion
                // before paying the wrist impulse on the remaining load.
                const int Shaken=FDisplay::ShockCount(-(Finish|Held->GetForwardVector()),Tune.ShelfShock);
                if(Shaken) {
                    DropProducts(Held,{},Shaken);
                    FreeDrift=Held->GetPhysicsLinearVelocity();
                }
            }
            const V Impulse=Finish*Held->GetMass();
            // Start free flight with the selected release velocity.
            // Apply the opposite momentum through the shoulder over time.
            UE_LOG(LogTemp,Display,TEXT("Casting %.1f kg at %s from velocity %s into %s"),
                Held->GetMass(),*LaunchPoint.ToCompactString(),*FreeDrift.ToCompactString(),*(FreeDrift+Finish).ToCompactString());
            // The load stops being held in this tick. Publish the
            // release velocity before contacts and saves sample it.
            Held->SetPhysicsLinearVelocity(Impulse/Held->GetMass(),true);
            // The wind-up shares load with the stance. Once the last
            // pad has left the ground, only the thrower takes recoil.
            int ReleasePads=0;
            for(const auto& Foot:Player.Plants)
                if(CarriesLoad(Player,Foot,Held,CarrierV)) ++ReleasePads;
            const double Reaction=ReleasePads==0?1.:ReleasePads>=2?.087:.31;
            Player.LoadImpact(-Impulse*(Reaction/Player.PhysicalMass()));
            Player.RecoilRate+=ThrowAim*(571.*Load);
            // The load is gone. Recover from the last solved grip
            // without adding the projectile impulse to the wrist.
            Player.Recovery=FCreature::ReturnTime;
            Player.LeanRate.X+=Load*3.1;
            Player.LeanRate.Y-=Load*2.3;
            Player.Tissue.Strike(V(.94,0,1.08),-V::ForwardVector,13.*Load);
            Shake=FMath::Max(Shake,float(.11*Load));
            UE_LOG(LogTemp,Display,TEXT("Debris released as projectile"));
            Held=nullptr;Dirty=true;
        }
    } else if(const float Price=MeatThrowCost();!I.Lift&&Price>0.f) {
        FPart Lump;
        Lump.Kind=FPart::Meat; Lump.Finish=TEXT("cut"); Lump.Size=V(46,38,33);
        if(CutLane(*this,Player,Lump,35.)) {
            // Aim from the actual exit so the release still converges
            // on the sight even when the cut leaves over a shoulder.
            const V CutAim=Orbit()?SightAim(Lump.Center):View.Vector();
            LaunchCut(*this,Player,Lump,Price,CutAim*2000+Up*205,8.);
        } else Announce(TEXT("NO ROOM TO THROW    /    STEP CLEAR"));
    }
    WasLift=I.Lift;
    Tendril(I,Dt);
}
