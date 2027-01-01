#include "Simulation.h"
#include "Misc/FileHelper.h"
#include "Engine/OverlapResult.h"
#include "Engine/LocalPlayer.h"
#include "SkinProbe.h"
#include "StreetLens.h"
#include "PhysicsEngine/BodySetup.h"

// With the tetrahedra based at the moving socket, the implicit
// caps of the two sections cancel. This measures the closed skin
// including the wrist, independent of the direction of the blow.
FCreature::FBulk FCreature::MeasureBulk(const FScan& D) const
{
    TArray<V> Projected;
    const double R=FreeRadius();
    const V JointOrigin=Socket(D.Rims[0]);
    const V Offset=(JointOrigin-Pos())/R;
    V Moment=V::ZeroVector;
    auto Volume=[&](Skin* Mesh) {
        double Six=0;
        const auto* Section=Mesh->GetProcMeshSection(0);
        if(!Section||!Mesh->IsVisible()) return Six;
        const auto& X=Mesh->GetComponentTransform();
        Projected.Reset(Section->ProcVertexBuffer.Num());
        for(auto& Pt:Section->ProcVertexBuffer) Projected.Add((X.TransformPosition(Pt.Position)-JointOrigin)/R);
        const auto& Index=Section->ProcIndexBuffer;
        for(int i=0;i<Index.Num();i+=3) {
            const auto& A=Projected[Index[i]];
            const auto& B=Projected[Index[i+1]];
            const auto& C=Projected[Index[i+2]];
            const double Triple=A|(B^C);
            Six+=Triple;
            Moment+=(A+B+C)*Triple;
        }
        return Six/6.;
    };
    const double Trunk=Volume(Hide),Arm=Volume(Tendon);
    const double Total=Trunk+Arm;
    const V Centre=FMath::Abs(Total)>1.e-6?Offset+Moment/(24.*Total):Offset;
    return {-Total,-Arm,Centre};
}

static bool SkinTrianglesCross(const V& U,const V& W,const V& K,const V& X,const V& Y,const V& Z,V& At)
{
    V Perp;
    return FMath::SegmentTriangleIntersection(U,W,X,Y,Z,At,Perp)||
        FMath::SegmentTriangleIntersection(W,K,X,Y,Z,At,Perp)||
        FMath::SegmentTriangleIntersection(K,U,X,Y,Z,At,Perp)||
        FMath::SegmentTriangleIntersection(X,Y,U,W,K,At,Perp)||
        FMath::SegmentTriangleIntersection(Y,Z,U,W,K,At,Perp)||
        FMath::SegmentTriangleIntersection(Z,X,U,W,K,At,Perp);
}

// Wheels move on the suspension and have no collision on the child
// mesh. A body overlap cannot certify tread or hub clearance. Use the
// live wheel frame, then confirm candidates against the rendered faces.
static void AuditWheels(FStreet& Street,const FProcMeshSection& Section,const FTransform& SkinFrame,
    const FBox& Box,const TCHAR* Label,int Layer)
{
    TArray<V> SkinPoints;
    for(Skin* Hull:Street.Vehicles) {
        const auto& Car=Street.Coachwork.FindChecked(Hull);
        for(int i=0;i<UE_ARRAY_COUNT(Car.Wheels);++i) {
            Skin* Wheel=Car.Wheels[i].MeshPart.Get();
            if(!Wheel||!Wheel->IsVisible()||!Wheel->Bounds.GetBox().ExpandBy(15.).Intersect(Box)) continue;
            const auto& Basis=Wheel->GetComponentTransform();
            const auto Relative=SkinFrame.GetRelativeTransform(Basis);
            SkinPoints.Reset(Section.ProcVertexBuffer.Num());
            for(const auto& Vertex:Section.ProcVertexBuffer) SkinPoints.Add(Relative.TransformPosition(Vertex.Position));
            for(int j=0;j<Wheel->GetNumSections();++j) {
                const auto* Part=Wheel->GetProcMeshSection(j);
                if(!Part||!Part->bSectionVisible||Part->ProcIndexBuffer.IsEmpty()) continue;
                // The rim and bolts extend outboard of the rubber. Give
                // each section its own finite cylinder on the axle.
                const auto& Bounds=Part->SectionLocalBox;
                const auto& Vertices=Part->ProcVertexBuffer;
                double Square=0.;
                for(const auto& Vertex:Vertices) {
                    const V P=Vertex.Position;
                    Square=FMath::Max(Square,P.X*P.X+P.Z*P.Z);
                }
                const double Radius=FMath::Sqrt(Square);
                const double Width=Bounds.GetExtent().Y,Mid=Bounds.GetCenter().Y;
                double Gap=DBL_MAX;
                for(const V& P:SkinPoints) {
                    const double End=FMath::Abs(P.Y-Mid)-Width;
                    const double Wall=FMath::Sqrt(P.X*P.X+P.Z*P.Z)-Radius;
                    const double Distance=End>0.&&Wall>0.?FMath::Sqrt(End*End+Wall*Wall):FMath::Max(End,Wall);
                    Gap=FMath::Min(Gap,Distance);
                }
                if(Gap<=15.) UE_LOG(LogTemp,Display,
                    TEXT("Wheel proximity %d %s layer %d %s wheel %d part %d radius %.2f cylinder vertex gap %.2f centre %s"),
                    Street.Frame-48,Label,Layer,*Car.Model,i,j,Radius,Gap,*Basis.GetLocation().ToCompactString());
                if(!Section.SectionLocalBox.TransformBy(Relative).Intersect(Bounds)) continue;
                // An edge can cross a spoke while all vertices are outside
                // the wheel. Only cull disjoint bounds before the face test.
                const auto& Indices=Section.ProcIndexBuffer;
                const auto& Faces=Part->ProcIndexBuffer;
                bool Found=false;
                for(int a=0;a<Indices.Num()&&!Found;a+=3) {
                    const V A=SkinPoints[Indices[a]],B=SkinPoints[Indices[a+1]],C=SkinPoints[Indices[a+2]];
                    const FBox Face(A.ComponentMin(B).ComponentMin(C),A.ComponentMax(B).ComponentMax(C));
                    if(!Face.Intersect(Bounds)) continue;
                    V Point=V::ZeroVector;
                    for(int b=0;b<Faces.Num();b+=3) {
                        const V X=Vertices[Faces[b]].Position,Y=Vertices[Faces[b+1]].Position,Z=Vertices[Faces[b+2]].Position;
                        if(!Face.Intersect(FBox(X.ComponentMin(Y).ComponentMin(Z),X.ComponentMax(Y).ComponentMax(Z)))) continue;
                        if(!SkinTrianglesCross(A,B,C,X,Y,Z,Point)) continue;
                        UE_LOG(LogTemp,Display,
                            TEXT("Wheel crossing %d %s layer %d %s wheel %d part %d faces %d %d at %s"),
                            Street.Frame-48,Label,Layer,*Car.Model,i,j,a/3,b/3,*Basis.TransformPosition(Point).ToCompactString());
                        Found=true;
                        break;
                    }
                }
            }
        }
    }
}

// Compare the final mesh with each individual collision shape, including
// the bars of a composite fire escape and the exact instance of a sill.
// An ordinary closest-point query reports zero everywhere inside a solid.
static constexpr int AuditBlockSize=48;
static void AuditSection(FStreet& Street,Skin* Surface,const TCHAR* Label,int Layer)
{
    const auto* Section=Surface->GetProcMeshSection(Layer);
    if(!Section||!Section->bSectionVisible||Section->ProcVertexBuffer.IsEmpty()) return;
    const FTransform& SkinFrame=Surface->GetComponentTransform();
    const auto Box=Section->SectionLocalBox.TransformBy(SkinFrame);
    AuditWheels(Street,*Section,SkinFrame,Box,Label,Layer);
    const auto& Vertices=Section->ProcVertexBuffer;
    TArray<FOverlapResult> Surfaces;
    FCollisionQueryParams Query;
    Query.AddIgnoredComponent(Street.Player.Body);
    if(!Street.World->OverlapMultiByChannel(Surfaces,Box.GetCenter(),FQuat::Identity,ECC_Visibility,
        FCollisionShape::MakeBox(Box.GetExtent()+V(.2)),Query)) return;
    // Keep the original iteration order, ties and per-triangle tests.
    // In a street full of debris most hulls only reach a small patch.
    // Bound blocks once in section space. Include every corner in a
    // face block, even when its own vertex block lies outside the hull.
    const auto& Indices=Section->ProcIndexBuffer;
    TArray<FBox> Points,Faces;
    Points.Init(FBox(ForceInit),FMath::DivideAndRoundUp(Vertices.Num(),AuditBlockSize));
    Faces.Init(FBox(ForceInit),FMath::DivideAndRoundUp(Indices.Num()/3,AuditBlockSize));
    for(int i=0;i<Vertices.Num();++i) Points[i/AuditBlockSize]+=Vertices[i].Position;
    for(int i=0;i<Indices.Num();++i) Faces[i/(3*AuditBlockSize)]+=Vertices[Indices[i]].Position;
    for(const auto& Hit:Surfaces) {
        auto* Object=Hit.GetComponent();
        if(!Object||!Hit.bBlockingHit||!Object->IsPhysicsCollisionEnabled()) continue;
        auto* Part=Street.Parts.Find(Object);
        if(Part&&(Part->Kind==FPart::Meat||Part->Kind==FPart::Prey||Part->Kind==FPart::Bird)) continue;
        if(Object==Street.Rival.Body||Object==Street.Scout.Body) continue;
        auto* Rigid=Object->GetBodyInstance(NAME_None,true,Hit.GetItemIndex());
        if(!Rigid) continue;
        int Worst=INDEX_NONE,Count=0,InsideVertices=0;
        double Depth=.25;
        V Centre=V::ZeroVector,DeepPoint=V::ZeroVector;
        int Face=INDEX_NONE;
        VisitContactHulls(*Rigid,[&](const auto& Hull,const FTransform& BodyFrame,const FBox& Solid) {
            const FTransform Local=SkinFrame.GetRelativeTransform(BodyFrame);
            if(!Section->SectionLocalBox.TransformBy(Local).Intersect(Solid)) return;
            Centre=BodyFrame.GetLocation();
            auto Nearby=[&](const TArray<FBox>& Bounds,int Length,auto&& Visit) {
                for(int k=0;k<Bounds.Num();++k) {
                    if(!Bounds[k].TransformBy(Local).Intersect(Solid)) continue;
                    const int Last=FMath::Min(Length,(k+1)*AuditBlockSize);
                    for(int i=k*AuditBlockSize;i<Last;++i) Visit(i);
                }
            };
            Nearby(Points,Vertices.Num(),[&](int i) {
                const V P=Local.TransformPosition(Vertices[i].Position);
                if(!Solid.IsInside(P)) return;
                Chaos::FVec3 Normal;
                const double Gap=Hull.PhiWithNormal(P,Normal);
                if(Gap<-.25) {++Count;++InsideVertices;}
                if(-Gap>Depth) {Worst=i;Depth=-Gap;Face=INDEX_NONE;DeepPoint=BodyFrame.TransformPosition(P);}
            });
            Nearby(Faces,Indices.Num()/3,[&](int Triangle) {
                const int j=Triangle*3;
                const V A=Local.TransformPosition(Vertices[Indices[j]].Position);
                const V B=Local.TransformPosition(Vertices[Indices[j+1]].Position);
                const V C=Local.TransformPosition(Vertices[Indices[j+2]].Position);
                if(!Solid.Intersect(FBox(A.ComponentMin(B).ComponentMin(C),A.ComponentMax(B).ComponentMax(C)))) return;
                V P=V::ZeroVector;
                const double Inside=ProbeTriangle(Hull,A,B,C,P);
                if(Inside<=.25) return;
                ++Count;
                if(Inside>Depth) {
                    Worst=Indices[j];Face=j/3;Depth=Inside;
                    DeepPoint=BodyFrame.TransformPosition(P);
                }
            });
        });
        if(Worst<0) continue;
        if(Surface==Street.Player.Hide&&Layer==0) {
            const auto& Data=Street.LoadScan(Street.Player.Anatomy)[0];
            if(Data.Bones.IsValidIndex(Worst)) {
                const V Sent=SkinFrame.TransformPosition(Vertices[Worst].Position);
                UE_LOG(LogTemp,Display,TEXT("Body witness %d bone %d vertices %d faces %d position %s"),
                    Street.Frame-48,int(Data.Bones[Worst].R),InsideVertices,Count-InsideVertices,*Sent.ToCompactString());
            }
        }
        const auto* Static=Cast<Mesh>(Object);
        const FString Name=Part?Part->Finish:Static?GetNameSafe(Static->GetStaticMesh()):GetNameSafe(Object);
        UE_LOG(LogTemp,Display,TEXT("Skin intrusion %d %s depth %.2f count %d point %d at %s object %s %s slot %d centre %s layer %d face %d"),
            Street.Frame-48,Label,Depth,Count,Worst,*DeepPoint.ToCompactString(),
            *Name,*GetNameSafe(Object),Hit.GetItemIndex(),*Centre.ToCompactString(),Layer,Face);
    }
}

static void AuditSkin(FStreet& Street,Skin* Surface,const TCHAR* Label)
{
    if(!Surface||!Surface->IsVisible()) return;
    for(int Layer=0;Layer<Surface->GetNumSections();++Layer) AuditSection(Street,Surface,Label,Layer);
}

// Inspect the published surfaces after the contact corrections. Each
// triangle belongs to exactly one leg. Never compare a leg to itself,
// its own tendons or the blended rows of the shared torso sockets.
static void AuditStriderLegs(const FCreature& G,const FScan& Scan,int Frame)
{
    if(!G.Legs||!G.Legs->IsVisible()||G.Legs->GetNumSections()<2) return;
    const FProcMeshSection* Sections[]={G.Legs->GetProcMeshSection(0),G.Legs->GetProcMeshSection(1)};
    // FSkinStrip::Join writes complete rings in limb order, including
    // UV splits. FFootDetails writes three toes per leg.
    constexpr int Rows=FCreature::LegRows-1,ToeSteps=9,DetailPitch=8*6;
    constexpr int DetailsPerLeg=3*ToeSteps*DetailPitch;
    int Expected=0;
    if(Scan.Insertions.Num()>=7) for(int i=1;i<=6;++i) Expected+=Rows*6*Scan.Insertions[i].Strip.Num();
    if(!Sections[0]||!Sections[1]||!Expected||Sections[0]->ProcIndexBuffer.Num()!=Expected||
       Sections[1]->ProcIndexBuffer.Num()!=6*DetailsPerLeg) {
        UE_LOG(LogTemp,Error,TEXT("Strider skin %d cannot classify the published leg topology"),Frame);
        return;
    }
    struct FBand {
        FBox Box{ForceInit};
        const FProcMeshSection* Mesh;
        int Layer,Begin,End;
        V Point(int i) const {return Mesh->ProcVertexBuffer[Mesh->ProcIndexBuffer[i]].Position;}
    };
    struct FLeg {
        FBox Box{ForceInit};
        TArray<FBand,TInlineAllocator<96>> Bands;
    } Legs[6];
    int Base=0,Triangles=0;
    for(int i=0;i<6;++i) {
        auto& Leg=Legs[i];
        auto AddBand=[&](int Layer,int Start,int Pitch) {
            if(!Sections[Layer]->bSectionVisible) return;
            auto& Band=Leg.Bands.AddDefaulted_GetRef();
            Band.Mesh=Sections[Layer];
            Band.Layer=Layer;
            Band.Begin=Start;
            Band.End=Start+Pitch;
            for(int j=Band.Begin;j<Band.End;++j) Band.Box+=Band.Point(j);
            Leg.Box+=Band.Box;
            Triangles+=Pitch/3;
        };
        // Stride blends the first 28 percent of the centreline.
        // The narrow cords run from .081 to .905 of that same line.
        const int Pitch=6*Scan.Insertions[i+1].Strip.Num();
        for(int k=0;k<Rows;++k) if(double(k)/Rows>=.28) AddBand(0,Base+k*Pitch,Pitch);
        Base+=Rows*Pitch;
        int Start=i*DetailsPerLeg;
        for(int k=0;k<3*ToeSteps;++k,Start+=DetailPitch) AddBand(1,Start,DetailPitch);
    }
    int Pairs=0;
    for(int i=0;i<6;++i) for(int j=0;j<i;++j) {
        if(!Legs[i].Box.Intersect(Legs[j].Box)) continue;
        int Count=0,LayerA=0,LayerB=0,FaceA=0,FaceB=0;
        V Sample=V::ZeroVector;
        for(const auto& A:Legs[j].Bands) {
            if(!A.Box.Intersect(Legs[i].Box)) continue;
            for(const auto& B:Legs[i].Bands) {
                if(!A.Box.Intersect(B.Box)) continue;
                for(int a=A.Begin;a<A.End;a+=3) {
                    const V U=A.Point(a),W=A.Point(a+1),K=A.Point(a+2);
                    const FBox Face(U.ComponentMin(W).ComponentMin(K),U.ComponentMax(W).ComponentMax(K));
                    if(!Face.Intersect(B.Box)) continue;
                    for(int b=B.Begin;b<B.End;b+=3) {
                        const V X=B.Point(b),Y=B.Point(b+1),Z=B.Point(b+2);
                        if(!Face.Intersect(FBox(X.ComponentMin(Y).ComponentMin(Z),X.ComponentMax(Y).ComponentMax(Z)))) continue;
                        V At;
                        if(!SkinTrianglesCross(U,W,K,X,Y,Z,At)) continue;
                        if(!Count) {
                            LayerA=A.Layer;LayerB=B.Layer;FaceA=a/3;FaceB=b/3;
                            Sample=G.Legs->GetComponentTransform().TransformPosition(At);
                        }
                        ++Count;
                    }
                }
            }
        }
        if(!Count) continue;
        ++Pairs;
        UE_LOG(LogTemp,Display,TEXT("Strider crossing %d legs %d %d count %d sections %d %d faces %d %d point %s"),
            Frame,j,i,Count,LayerA,LayerB,FaceA,FaceB,*Sample.ToCompactString());
    }
    UE_LOG(LogTemp,Display,TEXT("Strider skin %d triangles %d crossing pairs %d"),Frame,Triangles,Pairs);
}

// Match the gate selected by ULocalPlayer. UE may preserve the
// vertical angle instead of the horizontal angle on a wide viewport.
struct FReplayGate {double Focal;bool FixedHeight;};
static FReplayGate ReplayProjection(const APlayerController* Controller,const FMinimalViewInfo& Eye,int Width,int Height)
{
    const auto* LocalView=Controller?Controller->GetLocalPlayer():nullptr;
    if(!LocalView) LocalView=GetDefault<ULocalPlayer>();
    const bool FixedHeight=Eye.AspectRatioAxisConstraint.Get(LocalView->AspectRatioAxisConstraint)==AspectRatio_MaintainYFOV;
    const double Sensor=FixedHeight?Height*Eye.AspectRatio:double(Width);
    return {Sensor*.5/FMath::Tan(FMath::DegreesToRadians(Eye.FOV*.5)),FixedHeight};
}

static auto ReplayScreen(const APlayerController* Controller,const FMinimalViewInfo& Eye)
{
    int Width=0,Height=0;
    if(Controller) Controller->GetViewportSize(Width,Height);
    if(Width<=0||Height<=0) { Width=16;Height=9; }
    const double Focal=ReplayProjection(Controller,Eye,Width,Height).Focal;
    const FTransform ViewPlane(Eye.Rotation,Eye.Location);
    return [=](V At) {
        const V Ray=ViewPlane.InverseTransformPosition(At);
        const double Scale=Focal/FMath::Max(1.,Ray.X);
        return V(Ray.X,.5+Scale*Ray.Y/Width,.5-Scale*Ray.Z/Height);
    };
}

// The collision sphere is invisible. Test the submitted triangles.
// For a strike also measure the nearest layer in front of the contact.
const TCHAR* SkinBlocker(const FCreature& Player,V Eye,V At,double* CoverCm=nullptr)
{
    const TCHAR* Front=nullptr;
    for(auto* Body:{Player.Hide,Player.Tendon,Player.Legs,Player.Ribbons,Player.Fibres}) {
        if(!Body||!Body->IsVisible()) continue;
        const auto& X=Body->GetComponentTransform();
        const V A=X.InverseTransformPosition(Eye),B=X.InverseTransformPosition(At);
        for(int j=0;j<Body->GetNumSections();++j) {
            const auto* MeshData=Body->GetProcMeshSection(j);
            if(!MeshData||!MeshData->bSectionVisible||MeshData->ProcIndexBuffer.IsEmpty()||
                !FMath::LineBoxIntersection(MeshData->SectionLocalBox,A,B,B-A)) continue;
            const auto& Id=MeshData->ProcIndexBuffer;
            const auto& SkinPoints=MeshData->ProcVertexBuffer;
            V HitPoint,Normal;
            for(int k=0;k+2<Id.Num();k+=3)
                if(FMath::SegmentTriangleIntersection(A,B,SkinPoints[Id[k]].Position,SkinPoints[Id[k+1]].Position,
                    SkinPoints[Id[k+2]].Position,HitPoint,Normal)) {
                    const TCHAR* Layer=Body==Player.Hide?TEXT("skin"):TEXT("limb");
                    if(!CoverCm) return Layer;
                    const double Gap=V::Dist(At,X.TransformPosition(HitPoint));
                    if(Gap>*CoverCm) { *CoverCm=Gap;Front=Layer; }
                }
        }
    }
    return Front;
}

TOptional<FVector> StreetLens::StrikePoint(const FStreet& Street,const FHitResult& Hit,bool Loaded,const FMinimalViewInfo* Eye)
{
    if(!Eye||!Hit.IsValidBlockingHit()||!Hit.GetComponent()) return {};
    const auto& P=Street.Player;
    if(Street.BurialClip>0.) {
        if(!Loaded||Eye->PerspectiveNearClipPlane<=0.||(P.Trapped&&P.Strike.Z>.8)||Street.Held) return {};
    } else if(!Street.Orbit()) return {};
    const double Near=Eye->GetFinalPerspectiveNearClipPlane();
    const V At=Hit.ImpactPoint,N=Hit.ImpactNormal;
    if(((Eye->Location-At)|N)<=0.) return {};
    const auto Screen=ReplayScreen(Street.World->GetFirstPlayerController(),*Eye);
    auto Face=[&](V Start,V Target) {
        const auto Entry=Street.Trace(Start,Target+(Target-Start).GetSafeNormal(),0.,P.Body);
        return Entry.IsValidBlockingHit()&&Entry.GetComponent()==Hit.GetComponent()&&Entry.Item==Hit.Item&&
            Entry.ImpactPoint.Equals(Target,.05)&&(Entry.ImpactNormal|N)>0.;
    };
    // Test the actual hit first. A thin rail can mask just the centre.
    // An exposed lip must be on the same face within the charged sweep
    // and reachable directly from the stopped pad, never a nearby wall.
    const double Radius=P.Radius()*P.PadScale(P.Charge>0.f?P.Charge:P.Power);
    const V Across=(Up^N).GetSafeNormal(1.e-6,V::RightVector)*(Radius*.36);
    const V Rise=N^Across;
    for(V Offset:{V::ZeroVector,Rise,-Rise,Across,-Across}) {
        const V Target=At+Offset;
        const V Clip=Screen(Target);
        if(Clip.X<=Near||Clip.Y<.02||Clip.Y>.98||Clip.Z<.14||Clip.Z>.94) continue;
        const V Start=FMath::Lerp(Eye->Location,Target,Near/Clip.X);
        if(!Face(Start,Target)) continue;
        if(!Offset.IsZero()&&(FMath::PointDistToSegmentSquared(Target,Hit.TraceStart,Hit.TraceEnd)>Radius*Radius||!Face(Hit.Location,Target))) continue;
        // Only one submitted-skin query after the camera, clip, world
        // and reach checks. A hidden patch never gets a through-body cue.
        if(SkinBlocker(P,Start,Target)) return {};
        return Target;
    }
    return {};
}

// A display can be visible at its centre and still hit a lintel
// outside the frame. Project real panel corners after shake, then
// test sight to the extreme four, the centre and the first impact.
void FStreet::MeasureThrow(const FMinimalViewInfo& Eye)
{
    // The other hand can acquire a new load before the last one lands.
    // Finish watching that flight even when the camera changes subject.
    auto* Prop=ReleaseView.Follow(Time);
    if(!Prop) Prop=Held;
    if(!Prop) return;
    const auto* Part=Parts.Find(Prop);
    const bool Panel=Prop==ReleaseView.TornPanel.Get()&&ReleaseView.Rebound(Time)>0.;
    if(!Part||(!Panel&&Part->Finish!=TEXT("display"))) return;
    const auto* Setup=Prop->GetBodySetup();
    if(!Setup||(!Panel&&Setup->AggGeom.BoxElems.IsEmpty())) return;
    const auto Project=ReplayScreen(Cast<APlayerController>(Pawn->GetController()),Eye);
    double Edge[4]={DBL_MAX,DBL_MAX,DBL_MAX,DBL_MAX};
    V Rim[4]{};
    const auto& Pose=Prop->GetComponentTransform();
    auto Extend=[&](V At) {
        const V Clip=Project(At);
        const double Gap[4]={Clip.Y,1.-Clip.Y,Clip.Z,1.-Clip.Z};
        for(int j=0;j<4;j++) if(Gap[j]<Edge[j]) { Edge[j]=Gap[j]; Rim[j]=At; }
    };
    for(const auto& Box:Setup->AggGeom.BoxElems) {
        for(int i=0;i<8;i++) {
            const V Corner(i&1?Box.X:-Box.X,i&2?Box.Y:-Box.Y,i&4?Box.Z:-Box.Z);
            Extend(Pose.TransformPosition(Box.Center+Box.Rotation.RotateVector(Corner*.5)));
        }
    }
    if(Panel) for(const auto& Cut:Setup->AggGeom.ConvexElems)
        for(const auto& Vertex:Cut.VertexData) Extend(Pose.TransformPosition(Cut.GetTransform().TransformPosition(Vertex)));
    if(Edge[0]==DBL_MAX) return;
    auto Visible=[&](V At,const TCHAR* Sample=nullptr) {
        auto Blocked=[&](const TCHAR* By) {
            if(Sample) UE_LOG(LogTemp,Display,TEXT("Display occlusion %d %s by %s eye %s ray %s"),Frame,Sample,By,
                *Eye.Rotation.UnrotateVector(Eye.Location-Player.Pos()).ToCompactString(),
                *Eye.Rotation.UnrotateVector(At-Player.Pos()).ToCompactString());
            return 0;
        };
        const V Clip=Project(At);
        if(Clip.X<=0.||Clip.Y<0.||Clip.Y>1.||Clip.Z<0.||Clip.Z>1.) return Blocked(TEXT("framing"));
        const auto Obstruction=Trace(Eye.Location,At,0,Player.Body,Prop);
        if(Obstruction.bBlockingHit&&V::DistSquared(Obstruction.ImpactPoint,At)>=1.)
            return Sample?Blocked(*GetNameSafe(Obstruction.GetComponent())):0;
        if(const auto* By=SkinBlocker(Player,Eye.Location,At)) return Blocked(By);
        return 1;
    };
    // Chaos has queued this frame's collisions. ProcessContacts will
    // decide which one spent the throw before the next simulation step.
    if(Prop!=Held&&Prop==LaunchedDebris.Get()) for(const FContact& Contact:Contacts) {
        if(Contact.Object!=Prop) continue;
        const auto& Hit=Contact.Hit;
        const V TouchScreen=Project(Hit.ImpactPoint);
        UE_LOG(LogTemp,Display,TEXT("Display touch %d receiver %u point %.4f %.4f %.4f clear %d screen %.6f %.6f depth %.2f"),
            Frame,Hit.GetComponent()?Hit.GetComponent()->GetUniqueID():0u,
            Hit.ImpactPoint.X,Hit.ImpactPoint.Y,Hit.ImpactPoint.Z,Visible(Hit.ImpactPoint,TEXT("contact")),
            TouchScreen.Y,TouchScreen.Z,TouchScreen.X);
    }
    if(ReleaseView.Rebound(Time)>0.) {
        const V From=StreetLens::Shoulder(Player.Pos(),Player.Radius());
        const V To=ReleaseView.Contact;
        const double Gap=FMath::PointDistToSegment(From,Eye.Location,To);
        // A torn panel and the carrier may cover the same blow. Record
        // both independently of which one is nearer the camera.
        const auto Screen=Trace(Eye.Location,To,0.,Player.Body,Prop);
        const auto* Block=Screen.bBlockingHit?Parts.Find(Screen.GetComponent()):nullptr;
        const auto* BodyCover=SkinBlocker(Player,Eye.Location,To);
        UE_LOG(LogTemp,Display,TEXT("Rebound ray %d body %s core %.2f of %.2f world %s finish %s remaining %.2f cm"),
            Frame,BodyCover?BodyCover:TEXT("clear"),FMath::PointDistToSegment(Player.Pos(),Eye.Location,To),
            Player.Radius(),*GetNameSafe(Screen.GetComponent()),Block?*Block->Finish:TEXT("none"),
            Screen.bBlockingHit?V::Distance(Screen.ImpactPoint,To):0.);
        UE_LOG(LogTemp,Display,TEXT("Display rebound %d gap %.2f room %.2f clear %d eye %s contact %s centre %s"),
            Frame,Gap,Gap/Player.Radius(),Visible(To,TEXT("rebound")),*Eye.Rotation.UnrotateVector(Eye.Location-Player.Pos()).ToCompactString(),
            *Eye.Rotation.UnrotateVector(To-Player.Pos()).ToCompactString(),
            *Eye.Rotation.UnrotateVector(Prop->Bounds.Origin-Player.Pos()).ToCompactString());
    }
    UE_LOG(LogTemp,Display,TEXT("Display view %d at %.3f held %d centre %d rim %d%d%d%d margins %.4f %.4f %.4f %.4f"),
        Frame,Time,int(Held==Prop),Visible(Prop->Bounds.Origin,TEXT("centre")),
        Visible(Rim[0],TEXT("left")),Visible(Rim[1],TEXT("right")),Visible(Rim[2],TEXT("top")),Visible(Rim[3],TEXT("bottom")),
        Edge[0],Edge[1],Edge[2],Edge[3]);
}

// Review-only auxiliary pass. A contact can cover a knee, the severed
// foot, and a strand at once. Keep the nearest actual triangle, its skin
// region, and how much longer its edges have become, beside each frame.
// Samples are six pixels apart in the 1440 x 810 reference recording.
void FStreet::SurfaceMap(const FMinimalViewInfo& Eye)
{
    constexpr int Width=240,Height=135;
    // CalcCamera leaves the gate unspecified on the open street.
    // Match ULocalPlayer's projection before testing either skin or
    // water. Assuming a horizontal gate misses the visible hit point.
    const auto* Controller=Cast<APlayerController>(Pawn->GetController());
    if(TitanRun&&ShoulderSight.Step==Frame) {
        const V At=ShoulderSight.Point;
        const V Clip=ReplayScreen(Controller,Eye)(At);
        const bool Framed=Clip.X>0.&&Clip.Y>=0.&&Clip.Y<=1.&&Clip.Z>=0.&&Clip.Z<=1.;
        const auto Obstruction=Trace(Eye.Location,At,0,Player.Body);
        const double WorldCm=Obstruction.bBlockingHit?V::Dist(At,Obstruction.ImpactPoint):0.;
        double SkinCm=0.;
        const auto* Cover=SkinBlocker(Player,Eye.Location,At,&SkinCm);
        const bool Clear=Framed&&FMath::Max(WorldCm,SkinCm)<=UE_KINDA_SMALL_NUMBER;
        UE_LOG(LogTemp,Display,TEXT("Shoulder sight %d point %s eye %s screen %.5f %.5f in %d world %s cm %.4f body %s cm %.4f reveal %.5f clear %d"),
            Frame-48,*At.ToCompactString(),*Eye.Location.ToCompactString(),Clip.Y,Clip.Z,int(Framed),
            *GetNameSafe(Obstruction.GetComponent()),WorldCm,Cover?Cover:TEXT("None"),SkinCm,
            (Eye.Location-At).GetSafeNormal()|ShoulderSight.Normal,int(Clear));
        // Keep the exact contact ray above. A second ray to the outer
        // skin of the contact distinguishes a shallow bite from a roof.
        const V Patch=At+ShoulderSight.Normal*2.;
        const FHitResult Front=Trace(Eye.Location,Patch,0,Player.Body);
        const V Normal=ShoulderSight.Normal;
        const double Reveal=(Eye.Location-At).GetSafeNormal()|Normal;
        const auto* Occluder=SkinBlocker(Player,Eye.Location,Patch);
        UE_LOG(LogTemp,Display,TEXT("Shoulder patch %d normal %s world %s cm %.4f body %s exposed %d"),
            Frame-48,*Normal.ToCompactString(),*GetNameSafe(Front.GetComponent()),
            Front.bBlockingHit?V::Distance(Patch,Front.ImpactPoint):0.,Occluder?Occluder:TEXT("None"),
            int(Framed&&Reveal>=.10&&!Front.bBlockingHit&&!Occluder));
    }
    if(TitanRun&&!ProfileRun) {
        // Review the original site for 6 frames or until the next event of that kind.
        // Centre, -tangent, +tangent, -rise, +rise. This does not track a moving shard.
        const auto ProjectSite=ReplayScreen(Controller,Eye);
        const auto Site=[&](const FShoulderSight& Event,const TCHAR* Kind) {
            if(Event.Step==INDEX_NONE||Frame<Event.Step||Frame-Event.Step>6) return;
            const double Band=.20*Player.Radius();
            const V Side=(V::UpVector^Event.Normal).GetSafeNormal(UE_SMALL_NUMBER,V::ForwardVector);
            const V Rise=Event.Normal^Side;
            const auto Mark=[&](V At)->TCHAR {
                const V Clip=ProjectSite(At);
                if(Clip.X<=0.||Clip.Y<0.||Clip.Y>1.||Clip.Z<0.||Clip.Z>1.) return 'X';
                const V End=At+(At-Eye.Location).GetSafeNormal()*Band;
                const auto Hit=Trace(Eye.Location,End,0,Player.Body);
                // B body in front of first surface, G gap, W intervening world.
                if(SkinBlocker(Player,Eye.Location,Hit.bBlockingHit?V(Hit.ImpactPoint):End)) return 'B';
                if(!Hit.bBlockingHit) return 'G';
                if(V::Dist(Hit.ImpactPoint,At)>Band) return 'W';
                // After fracture the old slot can disappear or be reassigned.
                // F loose piece from that site, S same site, N another
                // nearby surface. A shared site does not prove parentage.
                auto* Object=Hit.GetComponent();
                const bool Original=Event.Receiver.IsValid()&&Object==Event.Receiver.Get()&&Hit.Item==Event.Slot;
                if(Event.Building==INDEX_NONE) return Original?'R':'N';
                if(const auto* Part=Parts.Find(Object)) {
                    if(Part->Site!=Event.Building) return 'N';
                    if(Part->Kind==FPart::Loose||Part->Kind==FPart::FallingSpan) return 'F';
                } else {
                    const auto* Group=Buildings.Find(Object);
                    const int* Index=Group?Group->Find(Hit.Item):nullptr;
                    if(!Index||*Index!=Event.Building) return 'N';
                }
                return Original?'R':'S';
            };
            FString Rays;
            for(const V& Shift:{V::ZeroVector,-Side,Side,-Rise,Rise})
                Rays.AppendChar(Mark(Event.Point+Shift*Band));
            const V Centre=ProjectSite(Event.Point);
            UE_LOG(LogTemp,Display,TEXT("Giant site %d %s age %d point %s screen %.4f %.4f band %.1f rays %s"),
                Frame-48,Kind,Frame-Event.Step,*Event.Point.ToCompactString(),Centre.Y,Centre.Z,Band,*Rays);
        };
        Site(ShoulderSight,TEXT("structure"));
        Site(CompressorSight,TEXT("compressor"));
    }
    const auto Gate=ReplayProjection(Controller,Eye,Width,Height);
    const double Focal=Gate.Focal;
    const FTransform ViewPlane(Eye.Rotation,Eye.Location);
    TArray<float> Depth;
    TArray<uint8> Samples;
    Depth.Init(0.f,Width*Height);
    Samples.Init(0,3*Width*Height);
    TArray<V> Projected;
    // The projected primary attributes distinguish a paint transition
    // from a geometric crease or a fold crossing in front of the joint.
    constexpr int Channels=14;
    TArray<float> SurfaceData;
    const bool MeasureTread=(ControlRun||WingsRun||SurgeRun||TitanRun||((Breach||CoverRun)&&InspectLimbTravel()))&&!FParse::Param(FCommandLine::Get(),TEXT("StreetFilm"));
    if(!MeasureTread&&!Demolition&&Player.Tendon->IsVisible()) SurfaceData.AddZeroed(Channels*Width*Height);
    // Water is translucent. Read all crossings separately without
    // changing the opaque depth map or the body and pad measurements.
    constexpr int SheetId=0;
    const bool UnderTimber=Frame>=178&&Frame<=181;
    const bool UnderGate=Frame>=96&&Frame<=104;
    // The usual probes omit everything below one alpha unit.
    // Front-layer reflections can change at any positive coverage.
    constexpr int FilmX=109,FilmY=19,FilmW=50,FilmH=31;
    const bool UnderShutter=Frame==90||Frame==93||Frame==109||Frame==113;
    constexpr int BankX=176,BankColumns=(Width-BankX)/2,BankRows=86;
    struct FBankSample {
        const FFlood* Flood=nullptr;
        V Local=V::ZeroVector;
        double InvZ=0.,Ink=0.;
        int Layer=0,Face=0;
    };
    TArray<FBankSample> Bank;
    const FFlood* FlowField=nullptr;
    struct FFilmSample {double Bulk=0.,Lip=0.,Dry=0.,Opacity=0.; int Layer=0;};
    TArray<FFilmSample> FilmSamples;
    auto GatePixel=[UnderGate](int x,int y) {
        return UnderGate&&x>=148&&x<=166&&x%2==0&&(y==8||y==16||y==24||y==32);
    };
    auto ProbePixel=[UnderTimber,GatePixel](int x,int y) {
        if(UnderTimber) return x>=170&&x<=188&&x%2==0&&y>=101&&y<=113&&y%2==1;
        return GatePixel(x,y)||(x>=105&&x<=145&&x%5==0&&(y==16||y==25||y==33));
    };
    auto Draw=[&](Skin* Surface,int Id,const FScan* Scan=nullptr) {
        if(!Surface||!Surface->IsVisible()) return;
        const FTransform& SkinFrame=Surface->GetComponentTransform();
        for(int s=0;s<Surface->GetNumSections();s++) {
            const auto* Section=Surface->GetProcMeshSection(s);
            if(!Section||!Section->bSectionVisible) continue;
            const auto& P=Section->ProcVertexBuffer;
            const auto& Indices=Section->ProcIndexBuffer;
            Projected.Reset(P.Num());
            for(auto& Pt:P) {
                const V D=ViewPlane.InverseTransformPosition(SkinFrame.TransformPosition(Pt.Position));
                const double Z=D.X>1.?1./D.X:0.;
                Projected.Emplace(Width*.5+Focal*D.Y*Z-.5,Height*.5-Focal*D.Z*Z-.5,Z);
            }
            for(int i=0;i<Indices.Num();i+=3) {
                const int a=Indices[i],b=Indices[i+1],c=Indices[i+2];
                const V A=Projected[a],B=Projected[b],C=Projected[c];
                if(A.Z*B.Z*C.Z==0.) continue;
                const int x0=FMath::Max(0,FMath::CeilToInt(FMath::Min3(A.X,B.X,C.X)));
                const int x1=FMath::Min(Width-1,FMath::FloorToInt(FMath::Max3(A.X,B.X,C.X)));
                const int y0=FMath::Max(0,FMath::CeilToInt(FMath::Min3(A.Y,B.Y,C.Y)));
                const int y1=FMath::Min(Height-1,FMath::FloorToInt(FMath::Max3(A.Y,B.Y,C.Y)));
                if(x0>x1||y0>y1) continue;
                const V U=B-A,W=C-A;
                const double Area=(U^W).Z;
                if(FMath::Abs(Area)<1.e-7) continue;
                int Region=s,Strain=0;
                if(Scan&&s==0&&Scan->P.Num()==P.Num()) {
                    Region=Scan->Bones[a].R;
                    if(MeasureTread&&Region>0&&Region<=12) {
                        const int Leg=(Region-1)/3;
                        Region=Leg*3+(Scan->P[a].Z<.22?3:Scan->P[a].Z<Scan->Knees[Leg].Z?2:1);
                    }
                    auto Stretch=[&](int j,int k) {
                        return V::Dist(P[j].Position,P[k].Position)/FMath::Max(.012,V::Dist(Scan->P[j],Scan->P[k]));
                    };
                    Strain=FMath::Min(255,FMath::RoundToInt(10.*FMath::Max3(Stretch(a,b),Stretch(b,c),Stretch(c,a))));
                }
                for(int y=y0;y<=y1;y++) for(int x=x0;x<=x1;x++) {
                    const V R=V(x,y,0)-A;
                    const double X=(R^W).Z/Area,Y=(U^R).Z/Area;
                    if(X<0.||Y<0.||X+Y>1.) continue;
                    const double Z=A.Z+X*U.Z+Y*W.Z;
                    auto Attribute=[&](auto Value) {
                        return (Value(P[a])*(A.Z*(1.-X-Y))+Value(P[b])*(B.Z*X)+Value(P[c])*(C.Z*Y))/Z;
                    };
                    if(Id==SheetId) {
                        if(!Bank.IsEmpty()&&x>=BankX&&x%2==0&&y<BankRows) {
                            auto& Sample=Bank[(x-BankX)/2*BankRows+y];
                            if(Z>Sample.InvZ) {
                                const double Coverage=Attribute([](const auto& Pt){return double(Pt.Color.A);});
                                if(Coverage>=16.) Sample={FlowField,Attribute([](const auto& Pt){return V(Pt.Position);}),
                                    Z,Coverage,s,i/3};
                            }
                        }
                        if(!FilmSamples.IsEmpty()&&x>=FilmX&&x<FilmX+FilmW&&y>=FilmY&&y<FilmY+FilmH) {
                            auto& Sample=FilmSamples[(y-FilmY)*FilmW+x-FilmX];
                            if(s==0) Sample.Bulk=FMath::Max(Sample.Bulk,Z);
                            else if(s>=2) {
                                const double Coverage=Attribute([](const auto& Pt){return double(Pt.Color.A);});
                                if(Coverage<=0.) Sample.Dry=FMath::Max(Sample.Dry,Z);
                                else if(Z>Sample.Lip) {Sample.Layer=s;Sample.Lip=Z;Sample.Opacity=Coverage;}
                            }
                        }
                        if(ProbePixel(x,y)) {
                            const double Opacity=Attribute([](const auto& Pt){return double(Pt.Color.A);});
                            const double Foam=Attribute([](const auto& Pt){return double(Pt.Color.R);});
                            const double NormalZ=Attribute([](const auto& Pt){return double(Pt.Normal.Z);});
                            const double Thickness=Attribute([](const auto& Pt){return double(Pt.UV2.X);});
                            if(Opacity>=1.&&GatePixel(x,y)) {
                                const V Point=Attribute([](const auto& Pt){return V(Pt.Position);});
                                UE_LOG(LogTemp,Display,TEXT("Water side %d at %d %d sheet %d local %.2f %.2f %.2f"),
                                    Frame-48,x*6+3,y*6+3,s,Point.X,Point.Y,Point.Z);
                            }
                            if(Opacity>=1.) UE_LOG(LogTemp,Display,
                                TEXT("Water ray %d at %d %d sheet %d tri %d z %.2f alpha %.0f foam %.0f normal %.2f thickness %.3f"),
                                Frame-48,x*6+3,y*6+3,s,i/3,1./Z,Opacity,Foam,NormalZ,Thickness);
                        }
                        continue;
                    }
                    const int Key=y*Width+x;
                    if(Z<=Depth[Key]) continue;
                    Depth[Key]=Z;
                    Samples[3*Key]=Id;
                    Samples[3*Key+1]=Region;
                    Samples[3*Key+2]=Strain;
                    if(!SurfaceData.IsEmpty()&&Id<=2&&s==0) {
                        float* Out=SurfaceData.GetData()+Key*Channels;
                        const V N=SkinFrame.TransformVectorNoScale(Attribute([](const auto& Pt){return V(Pt.Normal);})).GetSafeNormal();
                        const V Tangent=SkinFrame.TransformVectorNoScale(Attribute([](const auto& Pt){return V(Pt.Tangent.TangentX);})).GetSafeNormal();
                        const FVector2D Fibres=Attribute([](const auto& Pt){return FVector2D(Pt.UV1);});
                        const V Face=SkinFrame.TransformVectorNoScale(((P[b].Position-P[a].Position)^(P[c].Position-P[a].Position)).GetSafeNormal());
                        Out[0]=1./Z;
                        for(int k=0;k<3;k++) {
                            Out[1+k]=N[k];Out[4+k]=Tangent[k];Out[7+k]=Face[k];
                        }
                        Out[10]=Fibres.X; Out[11]=Fibres.Y;
                        Out[12]=Attribute([](const auto& Pt){return double(Pt.Color.A);});
                        Out[13]=a;
                    }
                }
            }
        }
    };
    if(SurgeRun&&!ProfileRun&&(Frame==84||Frame==88||Frame==92||Frame==96||Frame==100||Frame==104||UnderTimber||UnderShutter)&&
        FParse::Param(FCommandLine::Get(),TEXT("WaterSight"))) {
        UE_LOG(LogTemp,Display,TEXT("Water gate %d focal %.2f aspect %.5f vertical %d fov %.3f"),
            Frame-48,Focal*6.,double(Eye.AspectRatio),int(Gate.FixedHeight),double(Eye.FOV));
        for(int y=0;y<Height;++y) for(int x=0;x<Width;++x) if(ProbePixel(x,y)) {
            const V Ray=Eye.Rotation.RotateVector(V(1.,(x+.5-Width*.5)/Focal,(Height*.5-y-.5)/Focal));
            const FHitResult Hit=Trace(Eye.Location,Eye.Location+Ray*3000.);
            const auto* Substrate=Parts.Find(Hit.GetComponent());
            UE_LOG(LogTemp,Display,TEXT("Water ray %d at %d %d opaque %.2f %s"),
                Frame-48,x*6+3,y*6+3,3000.*Hit.Time,Substrate?*Substrate->Finish:*GetNameSafe(Hit.GetComponent()));
        }
        if(UnderGate) FilmSamples.SetNum(FilmW*FilmH);
        if(UnderShutter) Bank.SetNum(BankRows*BankColumns);
        for(const auto& BurstItem:Bursts) {
            FlowField=&BurstItem;
            Draw(BurstItem.Sheet,SheetId);
        }
        // Separate a tall fluid column from an unsupported lip at the
        // shutter. Ignore triangles hidden behind the surviving plates.
        for(int col=0;col<BankColumns&&!Bank.IsEmpty();++col) for(int y=0;y<BankRows;++y) {
            const auto& Sample=Bank[col*BankRows+y];
            if(!Sample.Flood) continue;
            const auto& Pool=*Sample.Flood;
            const V At=Pool.Origin+Sample.Local;
            const int k=Pool.CellAt(At);
            if(k<0||Trace(Eye.Location,At).bBlockingHit) continue;
            const int x=BankX+2*col;
            auto LevelAt=[&](int i) {
                if(i<0||i>=FFlood::Cells||FMath::Abs(i%FFlood::N-k%FFlood::N)>1) return -1.f;
                return Pool.Bed[i]+Pool.H[i];
            };
            const double SurfaceCm=Pool.SurfaceZ(Sample.Local,k);
            UE_LOG(LogTemp,Display,TEXT("Water shutter %d at %d %d sheet %d tri %d alpha %.0f local %.1f %.1f %.1f surface %.1f cell %d %d bed %.1f depth %.1f levels %.1f %.1f %.1f %.1f"),
                Frame-48,x*6+3,y*6+3,Sample.Layer,Sample.Face,Sample.Ink,Sample.Local.X,Sample.Local.Y,Sample.Local.Z,SurfaceCm,
                k%FFlood::N-FFlood::N/2,k/FFlood::N-FFlood::N/2,Pool.Bed[k],Pool.H[k],
                LevelAt(k-1),LevelAt(k+1),LevelAt(k-FFlood::N),LevelAt(k+FFlood::N));
            break;
        }
        if(!FilmSamples.IsEmpty()) for(int y=0;y<FilmH;++y) {
            FString FilmRow;
            for(int x=0;x<FilmW;++x) {
                const auto& Sample=FilmSamples[y*FilmW+x];
                TCHAR Mark=Sample.Dry>Sample.Bulk?'-':'.';
                if(Sample.Lip>Sample.Bulk) Mark=Sample.Layer==2?
                    (Sample.Opacity<1.?'l':Sample.Opacity<16.?'s':'S'):TCHAR('0'+Sample.Layer);
                FilmRow.AppendChar(Mark);
            }
            UE_LOG(LogTemp,Display,TEXT("Water layer %d y %d x %d %s"),Frame-48,(FilmY+y)*6+3,FilmX*6+3,*FilmRow);
        }
    }
    if(MeasureTread) {
        if(ControlRun&&FParse::Param(FCommandLine::Get(),TEXT("StreetCorner"))) {
            UE_LOG(LogTemp,Display,TEXT("Corner recovery %d curl %.6f squeeze %.6f"),
                Frame-48,double(Player.Curl),double(Player.Squeeze));
        }
        const auto* HullSkin=Player.Hide?Player.Hide->GetProcMeshSection(0):nullptr;
        UE_LOG(LogTemp,Display,TEXT("Contact audit %d body %d limbs %d"),Frame-48,
            HullSkin&&Player.Hide->IsVisible()?HullSkin->ProcVertexBuffer.Num():0,
            int(Player.Legs&&Player.Legs->IsVisible()&&(Player.Form==1||Player.Form==2)));
        if(TitanRun&&HullSkin&&Player.UsesPads()&&Player.Feet.Num()>=10) {
            const auto& Data=LoadScan(Player.Anatomy)[0];
            const auto& Pose=Player.Hide->GetComponentTransform();
            for(int Leg=0;Leg<4;Leg++) {
                if(Player.Severed&(1<<Leg)) continue;
                V Print=V::ZeroVector;
                double Bottom=DBL_MAX;
                int Count=0;
                for(int Id:Data.Soles[Leg]) {
                    const V At=Pose.TransformPosition(HullSkin->ProcVertexBuffer[Id].Position);
                    Bottom=FMath::Min(Bottom,At.Z);
                    Print+=At;
                    ++Count;
                }
                if(Count) UE_LOG(LogTemp,Display,TEXT("Tread print %d leg %d ankle %.2f lowest %.2f centre %s"),
                    Frame-48,Leg,Player.Feet[Leg+6].Z,Bottom,*(Print/Count).ToCompactString());
            }
        }
        // Track the actual silhouette on each side. The loaded fingers
        // and projected area can still be large inside a closed back.
        if(HullSkin&&Player.UsesPads()&&Web.Opening>0.f&&ControlRun) {
            double Port=0.,Starboard=0.;
            const V Across=Up^Player.Facing;
            const FTransform& SkinFrame=Player.Hide->GetComponentTransform();
            const V Axis=SkinFrame.InverseTransformVectorNoScale(Across)*SkinFrame.GetScale3D();
            const double Shift=(SkinFrame.GetLocation()-Player.Pos())|Across;
            for(const auto& P:HullSkin->ProcVertexBuffer) {
                const double Reach=(V(P.Position)|Axis)+Shift;
                Port=FMath::Max(Port,-Reach);
                Starboard=FMath::Max(Starboard,Reach);
            }
            UE_LOG(LogTemp,Display,TEXT("Dorsal span %d port %.2f starboard %.2f open %.3f radius %.2f"),
                Frame-48,Port,Starboard,double(Web.Opening),Player.Radius());
        }
        AuditSkin(*this,Player.Hide,TEXT("body"));
        AuditSkin(*this,Player.Tendon,TEXT("arm"));
        AuditSkin(*this,Player.Legs,TEXT("legs"));
        AuditSkin(*this,Player.Fibres,TEXT("fibres"));
        AuditSkin(*this,Player.Ribbons,TEXT("ribbons"));
        // Traffic and falling masonry can pass behind the player and
        // strike another creature. Check what is actually on screen,
        // including a rival's unweighted arm during a feed.
        if(Rival.Mass>0.) {
            AuditSkin(*this,Rival.Hide,TEXT("rival"));
            AuditSkin(*this,Rival.Tendon,TEXT("rivalArm"));
            AuditSkin(*this,Rival.Legs,TEXT("rivalLegs"));
        }
        if(Scout.Mass>0.) {
            AuditSkin(*this,Scout.Hide,TEXT("scout"));
            AuditSkin(*this,Scout.Tendon,TEXT("scoutArm"));
            AuditSkin(*this,Scout.Legs,TEXT("scoutLegs"));
        }
        if((ControlRun||WingsRun)&&Player.Form==2) AuditStriderLegs(Player,LoadScan(Player.Anatomy)[0],Frame-48);
        AuditSkin(*this,Web.Panels,TEXT("web"));
        AuditSkin(*this,Strand.SkinMesh,TEXT("strand"));
        if(Strand.Grip<=0.) return;
        if(!Player.UsesPads()) {
            // Check the view of the actual contact patch. A clear ray
            // to the wall alone misses occlusion by our own body.
            Draw(Player.Hide,1);
            Draw(Player.Tendon,2);
            Draw(Player.Legs,3);
            Draw(Strand.SkinMesh,4);
            Draw(Web.Panels,5);
            const double WidthCm=Player.ShaftRadius()*1.23;
            for(int j=0;j<6;++j) {
                const auto& Paw=Strand.Paws[j];
                if(!Paw.Seated||!Paw.Base.IsValid()) continue;
                const V D=ViewPlane.InverseTransformPosition(Paw.Ankle);
                if(D.X<=WidthCm) continue;
                const double X=Width*.5+Focal*D.Y/D.X-.5;
                const double Y=Height*.5-Focal*D.Z/D.X-.5;
                const double Span=Focal*WidthCm*(1.+D.Size2D()/D.X)/(D.X-WidthCm);
                int Pixels=0,Open=0;
                for(int y=FMath::Max(0,FMath::CeilToInt(Y-Span));y<=FMath::Min(Height-1,FMath::FloorToInt(Y+Span));++y)
                for(int x=FMath::Max(0,FMath::CeilToInt(X-Span));x<=FMath::Min(Width-1,FMath::FloorToInt(X+Span));++x) {
                    const int Key=y*Width+x;
                    if(Samples[3*Key]!=3||Depth[Key]<=0.f) continue;
                    const V Here=V(1.,(x+.5-Width*.5)/Focal,(Height*.5-y-.5)/Focal)/Depth[Key];
                    if(V::DistSquared(Here,D)>WidthCm*WidthCm) continue;
                    ++Pixels;
                    const V At=ViewPlane.TransformPosition(Here-Here.GetSafeNormal()*.15);
                    if(!Trace(Eye.Location,At,0.,Player.Body).bBlockingHit) ++Open;
                }
                UE_LOG(LogTemp,Display,TEXT("Visible sole %d leg %d exposed %d open %d"),
                    Frame-48,FTether::LegForPad[j],Pixels,Open);
            }
            return;
        }
        // Count exposed patches of the actual weighted skin. A fixed
        // contact can still disappear behind a thigh or the abdomen.
        Draw(Player.Hide,1,&LoadScan(Player.Anatomy)[0]);
        Draw(Player.Tendon,2);
        Draw(Player.Legs,3);
        int Regions[13]={};
        for(int i=0;i<Width*Height;++i)
            if(Samples[3*i]==1&&Samples[3*i+1]<13) ++Regions[Samples[3*i+1]];
        UE_LOG(LogTemp,Display,TEXT("Exposed tread %d rear %d %d %d %d %d %d front %d %d %d %d %d %d"),
            Frame-48,Regions[7],Regions[8],Regions[9],Regions[10],Regions[11],Regions[12],
            Regions[1],Regions[2],Regions[3],Regions[4],Regions[5],Regions[6]);
        return;
    }
    if(Demolition) {
        // Sample the projected skin, including the thin regions outside
        // the five centre rays. Test only the space between the actual
        // near plane and the first visible triangle. Never count rubble
        // behind a shoulder as a blocked view of the shoulder itself.
        // Use the published mesh, including its cut edges. A centre
        // line crossing a visible triangle is an unambiguous puncture.
        // Also compare the triangles of the bent steel with the final
        // skin. An exposed edge can enter a wound without its centre
        // line ever crossing the animal. Count each segment once per
        // surface and keep that count separate from axis crossings.
        if(Frame%4==0&&!Reinforcement.IsEmpty()) {
            int Tested=0,CrossingsFound=0,SteelFaces=0;
            for(auto* Body:{Player.Hide,Player.Tendon,Player.Legs}) {
                if(!Body||!Body->IsVisible()) continue;
                struct FSegment {
                    V A,B;
                    FBox Bounds;
                    bool Hit=false,SurfaceHit=false;
                    V Strip[2*FExposedBar::Sides];
                    bool Crosses(V X,V Y,V Z,V& At) const {
                        auto Cuts=[&](V U,V W,V K) {
                            return SkinTrianglesCross(U,W,K,X,Y,Z,At);
                        };
                        constexpr int Count=FExposedBar::Sides;
                        for(int k=0;k<Count;k++) {
                            const int Next=(k+1)%Count;
                            if(Cuts(Strip[k],Strip[k+Count],Strip[Next])||
                               Cuts(Strip[Next],Strip[k+Count],Strip[Next+Count])) return true;
                        }
                        return false;
                    }
                };
                TArray<FSegment,TInlineAllocator<128>> Segments;
                const auto& BodyFrame=Body->GetComponentTransform();
                const auto Box=Body->Bounds.GetBox().ExpandBy(FExposedBar::Radius);
                for(const auto& Row:Reinforcement) {
                    if(!Box.Intersect(Row.Key->Bounds.GetBox())) continue;
                    const auto& Steel=Row.Key->GetComponentTransform();
                    const auto* SteelMesh=CastChecked<Skin>(Row.Key)->GetProcMeshSection(Row.Value.Section);
                    check(SteelMesh);
                    for(int Index=0;Index<Row.Value.Bars.Num();Index++) {
                        const auto& Bar=Row.Value.Bars[Index];
                        V A=Steel.TransformPosition(Bar.At(0));
                        for(int j=1;j<FExposedBar::Rings;j++) {
                            const V B=Steel.TransformPosition(Bar.At(j));
                            if(Box.Intersect(FBox(A.ComponentMin(B),A.ComponentMax(B)))) {
                                const V From=BodyFrame.InverseTransformPosition(A);
                                const V To=BodyFrame.InverseTransformPosition(B);
                                auto& Segment=Segments.AddDefaulted_GetRef();
                                Segment.A=From;
                                Segment.B=To;
                                Segment.Bounds=FBox(From.ComponentMin(To),From.ComponentMax(To));
                                int Corner=(Index*FExposedBar::Rings+j-1)*FExposedBar::Sides;
                                for(auto& Node:Segment.Strip) {
                                    const V Source=SteelMesh->ProcVertexBuffer[Corner++].Position;
                                    Node=BodyFrame.InverseTransformPosition(Steel.TransformPosition(Source));
                                    Segment.Bounds+=Node;
                                }
                            }
                            A=B;
                        }
                    }
                }
                if(Segments.IsEmpty()) continue;
                Tested+=Segments.Num();
                for(int s=0;s<Body->GetNumSections();s++) {
                    const auto* Section=Body->GetProcMeshSection(s);
                    if(!Section||!Section->bSectionVisible) continue;
                    const auto& Indices=Section->ProcIndexBuffer;
                    const auto& Vertices=Section->ProcVertexBuffer;
                    for(int i=0;i<Indices.Num();i+=3) {
                        const V A=Vertices[Indices[i]].Position;
                        const V B=Vertices[Indices[i+1]].Position;
                        const V C=Vertices[Indices[i+2]].Position;
                        const FBox Face(A.ComponentMin(B).ComponentMin(C),A.ComponentMax(B).ComponentMax(C));
                        for(auto& Rod:Segments) if(!(Rod.Hit&&Rod.SurfaceHit)&&Face.Intersect(Rod.Bounds)) {
                            V Point,Normal;
                            if(!Rod.SurfaceHit&&Rod.Crosses(A,B,C,Point)) {
                                Rod.SurfaceHit=true;
                                ++SteelFaces;
                                UE_LOG(LogTemp,Display,TEXT("Steel surface %.2f %s section %d vertex %d at %s"),
                                    Time,Body==Player.Hide?TEXT("mantle"):Body==Player.Tendon?TEXT("arm"):TEXT("legs"),
                                    s,int(Indices[i]),*BodyFrame.TransformPosition(Point).ToCompactString());
                            }
                            if(Rod.Hit||!FMath::SegmentTriangleIntersection(Rod.A,Rod.B,A,B,C,Point,Normal)) continue;
                            Rod.Hit=true;
                            CrossingsFound++;
                            UE_LOG(LogTemp,Display,TEXT("Steel crosses %.2f %s section %d vertex %d at %s"),
                                Time,Body==Player.Hide?TEXT("mantle"):Body==Player.Tendon?TEXT("arm"):TEXT("legs"),
                                s,int(Indices[i]),*BodyFrame.TransformPosition(Point).ToCompactString());
                        }
                    }
                }
            }
            UE_LOG(LogTemp,Display,TEXT("Bar test %.2f segments %d crossings %d surface %d"),Time,Tested,CrossingsFound,SteelFaces);
        }
        Draw(Player.Hide,1);
        Draw(Player.Tendon,2);
        Draw(Player.Legs,3);
        int Total=0,Obscured=0,Clipped=0;
        TMap<UPrimitiveComponent*,int,TInlineSetAllocator<16>> InFront;
        UPrimitiveComponent* NearestCover=nullptr;
        int MostHidden=0;
        // A visible limb can hide the loss of the central mass from
        // a silhouette count. Sample the inner collision sphere too.
        // Separate missing flesh from the near cut and foreground debris.
        const V CentreRay=ViewPlane.InverseTransformPosition(Player.Pos());
        const double Inner2=FMath::Square(.7*Player.Radius());
        int Inside=0,Vacant=0,Trimmed=0,Covered=0;
        const double Cut=Eye.PerspectiveNearClipPlane;
        // A clear route for the compressed core can project onto the
        // player's back. Inspect the same world point as the guide,
        // starting at the actual near plane inside the wreckage.
        if(Player.Squeeze>.05f&&BurialClip>0.) {
            if(const auto Opening=StreetLens::CrawlPoint(*this)) {
                const V At=*Opening;
                const V Clip=ReplayScreen(Controller,Eye)(At);
                const bool InFrame=Clip.X>Cut&&Clip.Y>=0.&&Clip.Y<=1.&&Clip.Z>=0.&&Clip.Z<=1.;
                const V Start=InFrame?FMath::Lerp(Eye.Location,At,Cut/Clip.X):At;
                const bool Blocked=InFrame&&Trace(Start,At,0.,Player.Body,Held).bBlockingHit;
                const auto* Hidden=InFrame?SkinBlocker(Player,Start,At):nullptr;
                UE_LOG(LogTemp,Display,TEXT("Crawl sight %d in %d world %d body %s clear %d ahead %d turn %d"),
                    Frame-48,int(InFrame),int(Blocked),Hidden?Hidden:TEXT("None"),int(InFrame&&!Blocked&&!Hidden),
                    int(Passage.RoomAhead),int(!Passage.CrawlTurn.IsZero()));
            }
        }
        for(int y=1;y<Height;y+=3) for(int x=1;x<Width;x+=3) {
            const V Local(1.,(x+.5-Width*.5)/Focal,(Height*.5-y-.5)/Focal);
            const double Along=(CentreRay|Local)/Local.SizeSquared();
            const bool CoreRay=Along>0.&&V::DistSquared(Local*Along,CentreRay)<Inner2;
            Inside+=CoreRay;
            const double Inverse=Depth[y*Width+x];
            if(CoreRay&&(Inverse<=0.||Along*Inverse<1.)) ++Vacant;
            if(Inverse<=0.) continue;
            const double Face=1./Inverse;
            Total++;
            const bool SkinHere=CoreRay&&Face<=Along;
            if(Face<=Cut) {Clipped++;Trimmed+=SkinHere;continue;}
            const V Ray=Eye.Rotation.RotateVector(Local);
            const V End=Eye.Location+Ray*(Face-.15);
            const V Start=Eye.Location+Ray*Cut;
            if(Face<=Cut+.15) continue;
            const auto BarrierHit=Trace(Start,End,0.,Player.Body,Held);
            if(BarrierHit.bBlockingHit) {
                if(auto* Object=BarrierHit.GetComponent()) {
                    const int Count=++InFront.FindOrAdd(Object);
                    if(Count>MostHidden) {
                        MostHidden=Count;
                        NearestCover=Object;
                    }
                }
                ++Obscured;
                Covered+=SkinHere;
            }
        }
        if(NearestCover&&MostHidden*10>Total) {
            const auto* Stone=Parts.Find(NearestCover);
            UE_LOG(LogTemp,Display,TEXT("Screen load %.2f front %s finish %s covers %d of %d relative %s"),
                Time,*GetNameSafe(NearestCover),Stone?*Stone->Finish:TEXT("other"),MostHidden,Total,
                *(NearestCover->GetComponentLocation()-Player.Pos()).ToCompactString());
        }
        UE_LOG(LogTemp,Display,TEXT("Core view %d rays %d empty %d cut %d behind %d"),
            Frame-48,Inside,Vacant,Trimmed,Covered);
        UE_LOG(LogTemp,Display,TEXT("Skin coverage %.2f visible %d obscured %d clipped %d total %d"),
            Time,Total-Obscured-Clipped,Obscured,Clipped,Total);
        return;
    }
    if(Player.Mass>0&&Player.UsesPads()) {
        const auto& Data=LoadScan(Player.Anatomy)[0];
        const auto [Total,Arm,Centre]=Player.MeasureBulk(Data);
        if(Player.Receiver.Get()==Rival.Body&&Rival.Hide&&Rival.Pose.IsValidIndex(Player.StruckVertex)&&
            Player.Tendon->IsVisible()&&Player.DrivingStroke()) {
            const V Patch=Rival.Hide->GetComponentTransform().TransformPosition(Rival.Pose[Player.StruckVertex]);
            const auto& Knot=Player.Tendon->GetProcMeshSection(0)->ProcVertexBuffer;
            const auto& FrameOf=Player.Tendon->GetComponentTransform();
            double Lead=-DBL_MAX,Near=DBL_MAX;
            int Witnesses=0;
            const int Pitch=Data.Rims[0].Num();
            for(int j=FSkinStrip::Forearm*Pitch;j<FSkinStrip::ArmRows*Pitch;j++) {
                const V D=FrameOf.TransformPosition(Knot[j].Position)-Patch;
                Near=FMath::Min(Near,D.Size());
                Lead=FMath::Max(Lead,D|Player.Strike);
                if(D.SizeSquared()<144.) ++Witnesses;
            }
            UE_LOG(LogTemp,Display,TEXT("Seat %d nearest %.1f beyond %.1f close %d"),
                Frame-48,Near,Lead,Witnesses);
        }
        // Follow fixed patches of the sculpt through the entire blow.
        // Changes are relative to the skin frame, independent of the
        // travel, heading and pitch of the collision body.
        V Saddle=V::ZeroVector,Rear=V::ZeroVector,Breast=V::ZeroVector;
        int BackN=0,RearN=0,FrontN=0;
        for(int i=0;i<Player.Pose.Num();i++) {
            const V X=Data.P[i];
            const V Delta=Player.Pose[i]-X;
            if(X.Z>1.65&&FMath::Abs(X.X-.16)<.29&&FMath::Abs(X.Y)>.18) {Saddle+=Delta;BackN++;}
            if(X.Z>1.04&&X.X<-.54) {Rear+=Delta;RearN++;}
            if(X.Z>.96&&X.Z<1.46&&X.X>.46) {Breast+=Delta;FrontN++;}
        }
        if(BackN&&RearN&&FrontN) UE_LOG(LogTemp,Display,TEXT("Folds %d %.3f %.3f %.3f %.3f %.3f %.3f"),
            Frame-48,Saddle.X/BackN,Saddle.Z/BackN,Rear.X/RearN,Rear.Z/RearN,Breast.X/FrontN,Breast.Z/FrontN);
        const V Offset=(Player.Socket(LoadScan(Player.Anatomy)[0].Rims[0])-Player.Pos())/Player.FreeRadius();
        UE_LOG(LogTemp,Display,TEXT("Anatomy %d %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f"),
            Frame-48,Total,Arm,Centre|Player.Strike,Centre.Z,Offset|Player.Strike,Player.Charge,
            Player.Swing,Player.Recovery,Player.StrokeLoad(),Player.Power,Player.Mass);
    }
    int Id=1;
    for(auto* Fighter:{&Player,&Rival}) {
        if(Fighter->Mass>0.) {
            Draw(Fighter->Hide,Id,&LoadScan(Fighter->Anatomy)[0]);
            Draw(Fighter->Tendon,Id+1);
            Draw(Fighter->Ribbons,Id+2);
            Draw(Fighter->Fibres,Id+3);
        }
        Id+=4;
    }
    for(const auto& [Piece,Part]:Parts) if(Part.Kind==FPart::Meat) Draw(Cast<Skin>(Piece),9);
    const FString Folder=ReviewFolder()/TEXT("Surfaces");
    IFileManager::Get().MakeDirectory(*Folder,true);
    if(!SurfaceData.IsEmpty())
        FFileHelper::SaveArrayToFile(MakeArrayView(reinterpret_cast<const uint8*>(SurfaceData.GetData()),
            int32(SurfaceData.Num()*sizeof(float))),*(Folder/FString::Printf(TEXT("%04d.skin"),Frame-48)));
    FFileHelper::SaveArrayToFile(Samples,*(Folder/FString::Printf(TEXT("%04d.raw"),Frame-48)));
}
