#include "Simulation.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "Async/ParallelFor.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

namespace
{
FTransform ChipPose(const FStreet::FChip& C,V Bounds)
{
    return FTransform(C.Turn,C.P,C.Dimensions()/Bounds);
}
FTransform Pose(const FStreet::FChip& C,const Batch* Pool)
{
    return ChipPose(C,Pool->GetStaticMesh()->GetBoundingBox().GetSize());
}

// Airborne IDs run backwards through each freshly emitted row. Flush
// at a sleeping slot or swap, never touching the gaps between live IDs.
struct FChipRow {
    Batch* Pool=nullptr;
    V Bounds;
    bool WorldSpace=false;
    static constexpr int Capacity=8;
    FTransform Pending[Capacity];
    int First=0,Count=0;
    void Flush() {
        if(!Count) return;
        Pool->BatchUpdateInstancesTransforms(First,TArrayView<const FTransform>(Pending+Capacity-Count,Count),
            WorldSpace,false,true);
        Count=0;
    }
    void Push(const FStreet::FChip& C,Batch* Target) {
        if(!Pool) {
            Pool=Target;
            Bounds=Pool->GetStaticMesh()->GetBoundingBox().GetSize();
            WorldSpace=!Pool->GetComponentTransform().Equals(FTransform::Identity,0.);
        }
        if(Count==Capacity||C.Instance+1!=First) Flush();
        First=C.Instance;
        Pending[Capacity-++Count]=ChipPose(C,Bounds);
    }
};
FIntVector Cell(V At)
{
    return FIntVector(FMath::FloorToInt(At.X/252.),FMath::FloorToInt(At.Y/252.),FMath::FloorToInt(At.Z/252.));
}
}

// Resting chips have no velocity. Keep them indexed at their final
// contact position until the support or the chip itself moves.
void FStreet::BedChip(int32 Id)
{
    FChip& C=Chips[Id];
    C.Asleep=true;
    Resting.FindOrAdd(Cell(C.P)).Add(Id);
    RestReach=FMath::Max(RestReach,C.Reach());
}

void FStreet::WakeChip(int32 Id,V Before)
{
    const FIntVector Key=Cell(Before);
    auto& Group=Resting.FindChecked(Key);
    const int Removed=Group.RemoveSingleSwap(Id,EAllowShrinking::No);
    check(Removed==1);
    if(Group.IsEmpty()) Resting.Remove(Key);
    FChip& C=Chips[Id];
    C.Asleep=false;
    C.Age=0;
    Airborne.Add(Id);
}

static double GritSlip(const FStreet::FChip& C,float Wet)
{
    return (C.IsGlass()||C.IsClay()?.525:C.Kind==FStreet::FChip::SlabFace?.59:.73)+.164*Wet;
}

// A lifted slab can travel past the stones it carries before the next
// resting sweep. Release those already seated on its rising face. Take
// the point motion pending in Chaos, including rotation about the COM.
void FStreet::LiftGrit(V At,double Reach,TFunctionRef<bool(UPrimitiveComponent*)> Lifted)
{
    const V Extent(Reach+RestReach);
    const FIntVector A=Cell(At-Extent),B=Cell(At+Extent);
    int NearbyGrains=0,OnLoad=0;
    double GrainPeak=0.;
    TArray<int,TInlineAllocator<32>> Ready;
    for(int x=A.X;x<=B.X;++x) for(int y=A.Y;y<=B.Y;++y) for(int z=A.Z;z<=B.Z;++z) {
        const auto* Group=Resting.Find(FIntVector(x,y,z));
        if(!Group) continue;
        for(int Id:*Group) {
            FChip& C=Chips[Id];
            if(V::DistSquared(C.P,At)>FMath::Square(Reach+C.Reach())) continue;
            ++NearbyGrains;
            const V Down=-C.Turn.GetAxisZ();
            const auto Hit=Trace(C.P,C.P+Down*(C.Height()+.42));
            auto* Base=Hit.GetComponent();
            if(!Hit.IsValidBlockingHit()||!Base||!Lifted(Base)) continue;
            const V N=Hit.ImpactNormal;
            if(N.Z<=.37||(N|Down)>=0.) continue;
            ++OnLoad;
            const V Arm=Hit.ImpactPoint-Base->GetCenterOfMass();
            V Surface=V::ZeroVector;
            FPhysicsCommand::ExecuteRead(Base->BodyInstance.GetPhysicsActor(),[&](const FPhysicsActorHandle& Handle) {
                if(!Handle) return;
                const auto& Rigid=Handle->GetGameThreadAPI();
                Surface=V(Rigid.V()+Rigid.LinearImpulseVelocity())+(V(Rigid.W()+Rigid.AngularImpulseVelocity())^Arm);
            });
            if((Surface|N)<=0.||Surface.SizeSquared()<2500.) continue;
            // Initially at rest. The normal component travels with the
            // face and only the frictional share follows its lateral slip.
            C.Velocity=(Surface-V::VectorPlaneProject(Surface,N)*GritSlip(C,Wet)).GetClampedToMaxSize(1390.);
            Ready.Add(Id);
        }
    }
    // WakeChip removes a member and can retire the entire spatial bin.
    for(int Id:Ready) WakeChip(Id,Chips[Id].P);
    if(Review&&Demolition) {
        for(int Id:Ready) GrainPeak=FMath::Max(GrainPeak,Chips[Id].Velocity.Size());
        UE_LOG(LogTemp,Display,TEXT("Lift grit f=%d time=%.3f near=%d on=%d released=%d peak=%.2f cm/s"),
            Frame,Time,NearbyGrains,OnLoad,Ready.Num(),GrainPeak);
    }
}

void FStreet::RegisterChip(int32 Id)
{
    FChip& C=Chips[Id];
    Batch*& Pool=ChipPools[C.Kind];
    if(!Pool) {
        const TCHAR* SurfaceId=C.IsGlass()?TEXT("glassChip"):C.IsClay()?TEXT("ph_brickgrit"):
            C.Kind==FChip::SlabFace?TEXT("ph_slab"):C.Kind==FChip::Mortar?TEXT("ph_edge"):TEXT("ph_aggregate");
        Pool=Component<Batch>();
        // Spall6 and Spall7 have Nanite data, but the translucent
        // chip material needs their ordinary instanced triangles.
        if(C.IsGlass()) Pool->SetForceDisableNanite(true);
        Pool->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Pool->SetStaticMesh(Asset<UStaticMesh>(FString::Printf(TEXT("/Game/Street/%s%d"),C.IsGlass()?TEXT("Spall"):TEXT("Rubble"),C.Shape())));
        Pool->SetMaterial(0,Surface(SurfaceId));
        Pool->SetAffectDistanceFieldLighting(false);
        Pool->SetCullDistances(5100,7100);
        Pool->SetCastShadow(!C.IsGlass());
    }
    C.Instance=Pool->AddInstance(Pose(C,Pool),true);
    if(C.Asleep) BedChip(Id);
    else Airborne.Add(Id);
}

// A cracked bed drops two fragments of the facing and some mortar.
// Clear the moving face by each stone's actual depth. The rim carries
// its spin into the fall. Only the local slip separates the pieces.
void FStreet::ShedBed(V Joint,FQuat BedFrame,V Flow,double Separation,int Beds,double Span,V Spin)
{
    const V Out=BedFrame.GetAxisX();
    for(int k=0;k<3*Beds&&Airborne.Num()<4200;++k) {
        FChip C;
        C.Kind=k%3==2?uint8(FChip::Mortar):uint8(4+k%3);
        C.Size=C.IsClay()?GritNoise.FRandRange(12.f,24.f):GritNoise.FRandRange(3.f,10.f);
        // Keep both facing chips on the new bed, even for a short
        // return. Each centre lies .52 widths from the midpoint.
        C.Size=FMath::Min(C.Size,float(FMath::Min(24.,Span/2.5)));
        C.Turn=BedFrame*Rot(GritNoise.FRandRange(-24.,24.),GritNoise.FRandRange(-28.,28.),0.).Quaternion();
        const V Tangent=BedFrame.GetAxisY()*(k%3-1.)+BedFrame.GetAxisZ()*(k/3-.5*(Beds-1));
        C.P=Joint+Out*C.Depth(Out)+Tangent*(.52*C.Size);
        C.Velocity=Flow+(Spin^(C.P-Joint))+(Out*GritNoise.FRandRange(.18,.58)+Tangent*.3)*Separation;
        RegisterChip(Chips.Add(C));
    }
}

void FStreet::Eject(V At,V Impulse,int Count,ESpall Material,V HalfSheet,double GlassArea)
{
    // One-way contacts for grit. Cover, projectiles and blocks use full Chaos bodies.
    const bool Glass=Material==ESpall::Glass;
    const double Gauge=Glass&&GlassArea<DBL_MAX?2.*HalfSheet.Size():0.;
    constexpr uint8 Aggregate[]={0,2,3,FChip::SlabFace,FChip::SlabFace,FChip::Splinter,FChip::Splinter};
    constexpr uint8 Fired[]={4,5,4,5,FChip::Mortar};
    for(int i=0;i<Count&&GlassArea>0.&&Airborne.Num()<4200;i++) {
        FChip C;
        C.Kind=Glass?GritNoise.RandRange(6,7):Material==ESpall::Brick?
            Fired[GritNoise.RandRange(0,UE_ARRAY_COUNT(Fired)-1)]:
            Aggregate[GritNoise.RandRange(0,UE_ARRAY_COUNT(Aggregate)-1)];
        const float Grain=GritNoise.FRand();
        C.Size=Glass?(Gauge>0.?19.f:3+16*Grain):C.IsClay()?5+19*Grain:C.Kind==FChip::Mortar?2+14*Grain:
            C.Kind==FChip::SlabFace?5+22*Grain:3+24*Grain*Grain;
        if(Glass&&GlassArea<DBL_MAX) {
            // The broad face of both Spall6 and Spall7 occupies this
            // fraction of their XY bounds. Cut the last flake to fit.
            const V Bounds=C.Dimensions();
            const double Face=.520685574*Bounds.X*Bounds.Y;
            if(Gauge>0.) {
                // A measured cut already assigned this flake its share.
                // Fit the existing prism within both the opening and the
                // available glass. Area scales as length squared, volume
                // as length cubed. Leave any unrepresented fines behind.
                const double Share=GlassArea/(Count-i);
                const double Ratio=Share/Face;
                C.Size*=float(FMath::Min3(1.,FMath::Sqrt(Ratio),FMath::Pow(Ratio*Gauge/Bounds.Z,1./3.)));
                GlassArea-=Share;
            } else {
                if(Face>GlassArea) C.Size*=float(FMath::Sqrt(GlassArea/Face));
                GlassArea-=Face;
            }
            if(C.Size<3.f) break;
        }
        C.P=At+GritNoise.VRand()*C.Size*.53;
        C.Velocity=Impulse+GritNoise.VRand()*GritNoise.FRandRange(135,Glass?856:611)+Up*GritNoise.FRandRange(71,435);
        C.Turn=GritNoise.VRand().Rotation().Quaternion();
        if(!HalfSheet.IsZero()) {
            // Start flat against the departing face. The velocity relative
            // to the rotating lip picks which side of the sheet releases.
            const V Out=((C.Velocity-Impulse)|HalfSheet)>=0.?HalfSheet:-HalfSheet;
            const V N=Out.GetSafeNormal();
            C.Turn=FRotationMatrix::MakeFromZX(N,C.Turn.GetAxisX()).ToQuat();
            C.P=At+Out+N*C.Height();
        }
        RegisterChip(Chips.Add(C));
    }
}


// Fit moving convex envelopes to the solved skin, separately for the torso,
// each leg and successive parts of the striking arm. The body sphere alone
// cannot push a resting stone out of the side of a crawling shoulder.
namespace {
struct FEnvelope {
    static constexpr int Count=13;
    static const V Directions[Count];
    double High[Count],Low[Count];
    FEnvelope() {
        for(int i=0;i<Count;i++) {High[i]=-DBL_MAX;Low[i]=DBL_MAX;}
    }
    void Include(V Point) {
        for(int i=0;i<Count;i++) {
            const double D=Directions[i]|Point;
            High[i]=FMath::Max(High[i],D);
            Low[i]=FMath::Min(Low[i],D);
        }
    }
    bool Contact(const FStreet::FChip& C,V Origin,V& Normal,double& Depth) const {
        const V Offset=C.P-Origin;
        double Least=DBL_MAX;
        V Face=V::ZeroVector;
        for(int i=0;i<Count;i++) {
            const double D=Offset|Directions[i];
            const double Top=High[i]-D,Bottom=D-Low[i];
            const double Inside=FMath::Min(Top,Bottom);
            if(Inside<-C.Size*.85-.42) return false;
            const double Entry=Inside+C.Depth(Directions[i]);
            if(Entry<=.03) return false;
            if(Entry<Least) {
                Least=Entry;
                Face=Top<Bottom?Directions[i]:-Directions[i];
            }
        }
        Normal=Face;
        Depth=Least;
        return true;
    }
};
const V FEnvelope::Directions[]={
    V(1,0,0),V(0,1,0),Up,
    Dir(V(1,1,0)),Dir(V(1,-1,0)),
    V(1,0,1).GetSafeNormal(),V(1,0,-1).GetSafeNormal(),
    V(0,1,1).GetSafeNormal(),V(0,1,-1).GetSafeNormal(),
    V(1,1,1).GetSafeNormal(),V(1,1,-1).GetSafeNormal(),
    V(1,-1,1).GetSafeNormal(),V(1,-1,-1).GetSafeNormal()
};
}

void FStreet::BrushPast(FCreature& G)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_BrushPast);
    G.TrappedChips.Reset();
    if(Chips.IsEmpty()||G.Mass<=0||!G.Hide||!G.Hide->IsVisible()||G.Pose.IsEmpty()) return;
    FBox Zone=G.Hide->Bounds.GetBox();
    auto* Arm=G.Tendon&&G.Tendon->IsVisible()?G.Tendon->GetProcMeshSection(0):nullptr;
    if(Arm) Zone+=G.Tendon->Bounds.GetBox();
    TArray<int,TInlineAllocator<96>> Nearby;
    auto Include=[&](int i) {
        const FChip& C=Chips[i];
        if(Zone.ComputeSquaredDistanceToPoint(C.P)<FMath::Square(C.Reach())) Nearby.Add(i);
    };
    for(int i:Airborne) Include(i);
    const FBox Search=Zone.ExpandBy(RestReach);
    const FIntVector A=Cell(Search.Min),B=Cell(Search.Max);
    for(int x=A.X;x<=B.X;x++) for(int y=A.Y;y<=B.Y;y++) for(int z=A.Z;z<=B.Z;z++)
        if(const auto* Group=Resting.Find(FIntVector(x,y,z)))
            for(int i:*Group) Include(i);
    if(!Nearby.Num()) return;
    const auto& Data=LoadScan(G.Anatomy)[0];
    const V Origin=G.Pos();
    const auto& MantleFrame=G.Hide->GetComponentTransform();
    // Each batch reduces the same solved vertices to independent
    // extrema. Merge the extrema before testing any moving chip.
    FEnvelope Pieces[10];
    struct alignas(64) FBounds { FEnvelope Muscle[5]; };
    TArray<FBounds> Partial;
    constexpr int BatchSize=3584;
    Partial.SetNum(FMath::DivideAndRoundUp(G.Pose.Num(),BatchSize));
    const bool Feet=G.UsesPads();
    ParallelFor(TEXT("SkinEnvelopes"),Partial.Num(),1,[&](int k) {
        auto& Local=Partial[k];
        const int End=FMath::Min(G.Pose.Num(),(k+1)*BatchSize);
        for(int i=k*BatchSize;i<End;i++) {
            const int Bone=Data.Bones[i].R;
            const int Id=Feet&&Bone&&Bone<=12&&Data.Weights[i].A<144?1+(Bone-1)/3:0;
            Local.Muscle[Id].Include(MantleFrame.TransformPosition(G.Pose[i])-Origin);
        }
    });
    for(const auto& Local:Partial) for(int j=0;j<5;j++) {
        for(int i=0;i<FEnvelope::Count;i++) {
            Pieces[j].High[i]=FMath::Max(Pieces[j].High[i],Local.Muscle[j].High[i]);
            Pieces[j].Low[i]=FMath::Min(Pieces[j].Low[i],Local.Muscle[j].Low[i]);
        }
    }
    if(Arm) {
        const int Pitch=Data.Rims[0].Num();
        const int Count=FSkinStrip::ArmRows*Pitch;
        for(int i=0;i<FMath::Min(Count,Arm->ProcVertexBuffer.Num());i++)
            Pieces[5+5*i/Count].Include(Arm->ProcVertexBuffer[i].Position);
    }
    const V Speed=G.Body->GetPhysicsLinearVelocity();
    bool Changed[FChip::Kinds]={};
    TArray<int> Rendered;
    if(Review&&Demolition&& &G==&Player) {
        TBitArray<> Seen(false,G.Pose.Num());
        for(uint32 Vertex:G.Hide->GetProcMeshSection(0)->ProcIndexBuffer)
            if(!Seen[Vertex]) {Seen[Vertex]=true;Rendered.Add(Vertex);}
    }
    FCollisionQueryParams Query;
    Query.AddIgnoredComponent(G.Body);
    for(int Id:Nearby) {
        FChip& C=Chips[Id];
        const V Before=C.P;
        const auto Box=FCollisionShape::MakeBox(C.Dimensions()*.5);
        auto Displace=[&](V N,double Travel) {
            C.P+=N*Travel;
            const V Relative=C.Velocity-Speed;
            const double Approach=FMath::Max(0.,-(Relative|N));
            // A departing fragment can still overlap the moving skin.
            // Clear it geometrically. Only a closing contact pays slip.
            if(Approach>0.) C.Velocity+=N*(1.17*Approach)-V::VectorPlaneProject(Relative,N)*.27;
        };
        int ContactsMade=0;
        bool Constrained=false;
        for(const auto& Piece:Pieces) {
            V N;
            double Depth;
            if(!Piece.Contact(C,Origin,N,Depth)) continue;
            ++ContactsMade;
            // The hull can already overlap a floor after the fragment
            // rotates, or after a slab settles during the solver step.
            // Recover on the near side of that solid before trying a
            // lateral exit. A blocked sweep from inside rejects all exits.
            for(int Pass=0;Pass<4;Pass++) {
                const V Target=C.P+N*(Depth+.19);
                FHitResult Stop;
                if(!World->SweepSingleByChannel(Stop,C.P,Target,C.Turn,ECC_Visibility,Box,Query)) {
                    Displace(N,Depth+.19);
                    break;
                }
                Constrained=true;
                if(!Stop.bStartPenetrating) {
                    if(Stop.Distance>.06) Displace(N,Stop.Distance-.04);
                    break;
                }
                const V Out=Stop.Normal.GetSafeNormal();
                if(Out.IsZero()) break;
                const double Lift=FMath::Min(C.Depth(Out),Stop.PenetrationDepth+.08);
                C.P+=Out*Lift;
                V Ground=V::ZeroVector;
                if(auto* Support=Stop.GetComponent();Support&&Support->IsSimulatingPhysics())
                    Ground=Support->GetPhysicsLinearVelocityAtPoint(C.P);
                C.Velocity+=Out*FMath::Max(0.,(Ground-C.Velocity)|Out);
                if(!Piece.Contact(C,Origin,N,Depth)) break;
            }
        }
        // At the sole the closest exit is usually through the road.
        // Test the other supporting planes from the present location.
        // A valid escape must leave every overlapping part of the animal
        // and the entire oriented piece must fit through the gap.
        // A free displacement away from one leg may have returned
        // the chip to a previously tested surface of the torso.
        if(Constrained||ContactsMade>1) {
            struct FExit { V Axis; double Length; };
            TArray<FExit,TInlineAllocator<26>> Options;
            const V At=C.P-Origin;
            for(const auto& Piece:Pieces) {
                V Axis;
                double Depth;
                if(!Piece.Contact(C,Origin,Axis,Depth)) continue;
                for(int j=0;j<FEnvelope::Count;j++) {
                    const V N=FEnvelope::Directions[j];
                    const double D=At|N;
                    const double Margin=C.Depth(N)+.19;
                    Options.Add({N,Piece.High[j]-D+Margin});
                    Options.Add({-N,D-Piece.Low[j]+Margin});
                }
                // Any admissible position must clear this piece.
                break;
            }
            if(!Options.IsEmpty()) {
                Options.Sort([](const FExit& A,const FExit& B){return A.Length<B.Length;});
                // The torso and a leg can overlap as they compress.
                // An exit from the first envelope may still be inside
                // the second. Extend along the same ray until both clear.
                double Best=DBL_MAX;
                V Escape=V::ZeroVector;
                TArray<FHitResult> Touches;
                V Support=V::ZeroVector;
                // A shoulder can pin a chip behind a lip. Remember the
                // clear first leg to each distinct face, so it can roll
                // around that lip without ever crossing the solid.
                struct FSlide { V Run,Normal; };
                TArray<FSlide,TInlineAllocator<6>> Slides;
                V Approach=V::ZeroVector;
                auto TryExit=[&](V N,double Travel,V First=V::ZeroVector) {
                    const V Start=C.P+First;
                    const double Used=First.Size();
                    FChip Test=C;
                    bool Clear=false;
                    for(int Step=0;Step<=UE_ARRAY_COUNT(Pieces)&&Used+Travel<Best;++Step) {
                        Test.P=Start+N*Travel;
                        double Advance=0.;
                        for(const auto& Other:Pieces) {
                            V Face;
                            double Sink;
                            if(!Other.Contact(Test,Origin,Face,Sink)) continue;
                            double Exit=DBL_MAX;
                            for(int j=0;j<FEnvelope::Count;j++) {
                                const V Axis=FEnvelope::Directions[j];
                                const double Along=N|Axis;
                                if(FMath::Abs(Along)<.001) continue;
                                const double D=(Test.P-Origin)|Axis;
                                const double Rim=Along>0.?Other.High[j]-D:D-Other.Low[j];
                                Exit=FMath::Min(Exit,(Rim+C.Depth(Axis)+.19)/FMath::Abs(Along));
                            }
                            Advance=FMath::Max(Advance,Exit);
                        }
                        if(Advance<=0.) {Clear=true;break;}
                        Travel+=Advance;
                    }
                    if(!Clear) return;
                    FHitResult H;
                    if(World->SweepSingleByChannel(H,Start,Test.P,C.Turn,ECC_Visibility,Box,Query)) {
                        Support+=H.Normal;
                        if(Used==0.&&!H.bStartPenetrating&&H.Distance>1.&&Slides.Num()<6) {
                            const V Run=N*(H.Distance-.12);
                            const V Surface=H.Normal;
                            if(!Slides.ContainsByPredicate([&](const FSlide& S) {
                                return (Surface|S.Normal)>.971&&V::DistSquared(S.Run,Run)<C.Size*C.Size*.21;
                            })) Slides.Add({Run,Surface});
                        }
                        if(!H.bStartPenetrating||(H.Normal|N)<=0.) return;
                        // A slab can settle onto a chip from above. Permit
                        // motion out of initial contact only if the sweep
                        // opens every contact and ends in clear space.
                        World->SweepMultiByChannel(Touches,Start,Test.P,C.Turn,ECC_Visibility,Box,Query);
                        if(Touches.ContainsByPredicate([&](const FHitResult& Obstacle) {
                            return Obstacle.bBlockingHit&&(!Obstacle.bStartPenetrating||(Obstacle.Normal|N)<=0.);
                        })) return;
                        if(World->OverlapBlockingTestByChannel(Test.P,C.Turn,ECC_Visibility,Box,Query)) return;
                    }
                    Best=Used+Travel;
                    Escape=N;
                    Approach=First;
                };
                for(const auto& Option:Options) {
                    if(Option.Length>=Best) break;
                    TryExit(Option.Axis,Option.Length);
                }
                // A flat stone beneath a moving sole can only escape
                // parallel to its support. The world axes rarely lie
                // along the tilted face of a real fragment. Test a fan
                // on that face with the same full box and swept path.
                if(Best==DBL_MAX&&!Support.IsNearlyZero()) {
                    const V Out=Support.GetSafeNormal();
                    V U,W;
                    Out.FindBestAxisVectors(U,W);
                    for(int j=0;j<12;++j) {
                        const double Angle=j*PI/6.;
                        const V Tangent=U*FMath::Cos(Angle)+W*FMath::Sin(Angle);
                        TryExit((Tangent+Out*.04).GetSafeNormal(),0.);
                    }
                }
                if(Best==DBL_MAX) for(const FSlide& Option:Slides) {
                    const V Across=V::VectorPlaneProject(Option.Run,Option.Normal);
                    V U=Across.GetSafeNormal(),W;
                    if(U.IsZero()) Option.Normal.FindBestAxisVectors(U,W);
                    else W=Option.Normal^U;
                    for(const V& Lateral:{U,W,-W,-U})
                        TryExit((Lateral+Option.Normal*.035).GetSafeNormal(),0.,Option.Run);
                }
                if(Best<DBL_MAX) {
                    if(!Approach.IsZero()) Displace(Approach.GetSafeNormal(),Approach.Size());
                    Displace(Escape,Best-Approach.Size());
                } else {
                    // When a chip is wedged against a rigid face the
                    // soft pad, rather than the floor, must yield next.
                    // Test the actual pose, since an empty space between
                    // the toes can be inside the broad envelope.
                    const V Centre=MantleFrame.InverseTransformPosition(C.P);
                    const V Half=C.Dimensions()*.5+V(.74);
                    const double Radius2=Half.SizeSquared()/FMath::Square(MantleFrame.GetScale3D().X);
                    if(G.Pose.ContainsByPredicate([&](const V& Point) {
                        if(V::DistSquared(Point,Centre)>Radius2) return false;
                        const V Inside=C.Turn.UnrotateVector(MantleFrame.TransformPosition(Point)-C.P);
                        return (Half-Inside.GetAbs()).GetMin()>=0.;
                    })) G.TrappedChips.Add(Id);
                }
            }
        }
        if(Before==C.P) continue;
        if(C.Asleep) WakeChip(Id,Before);
        Batch* Pool=ChipPools[C.Kind];
        Pool->UpdateInstanceTransform(C.Instance,Pose(C,Pool),true,false,true);
        Changed[C.Kind]=true;
    }
    for(int i=0;i<FChip::Kinds;i++) if(Changed[i]) ChipPools[i]->MarkRenderInstancesDirty();

    // A fragment with no swept exit cannot wait a frame for the next
    // mantle solve. Seat the contacting patch now. Keep the lodged
    // fragment in TrappedChips so it also bears the next pressure load.
    if(!G.TrappedChips.IsEmpty()) {
        TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_LodgedSpall);
        const double Scale=MantleFrame.GetScale3D().X;
        TBitArray<> Socket;
        if(Arm||!Feet) {
            Socket.Init(false,G.Pose.Num());
            for(int j=Arm?0:1;j<Data.Rims.Num();j++) {
                if(j&&Feet) break;
                for(int v:Data.Rims[j]) Socket[v]=true;
                for(auto Corner:Data.Insertions[j].Splits) Socket[Corner.Y]=true;
            }
        }
        bool Pressed=false;
        for(int Id:G.TrappedChips) {
            const FChip& C=Chips[Id];
            const V Half=C.Dimensions()*.5;
            const V Centre=MantleFrame.InverseTransformPosition(C.P);
            const FQuat Rotation=MantleFrame.GetRotation().Inverse()*C.Turn;
            const double Band=FMath::Max(.8,C.Size*.39);
            const double Radius2=FMath::Square((Half.Size()+Band)/Scale);
            // Pick one face for the whole impression. Projecting each
            // vertex onto its closest face can split the skin on an edge.
            const V ToBody=C.Turn.UnrotateVector(Origin-C.P);
            const V Score=ToBody.GetAbs()-Half;
            const int Axis=Score.X>Score.Y?(Score.X>Score.Z?0:2):(Score.Y>Score.Z?1:2);
            const int U=(Axis+1)%3,W=(Axis+2)%3;
            const double Sign=ToBody[Axis]<0.?-1.:1.;
            const double Softness=FMath::Min(1.7,.16*C.Size);
            // The impression of one stone can end inside the next.
            // Trace the proposed displacement along the load direction
            // to the end of the connected interval of solid material.
            // Use one direction for the patch, including on tilted chips.
            struct FNeighbour {
                V Origin,Half,Direction;
                FQuat FromChip;
                double Exit(V Point) const {
                    const V Local=FromChip.RotateVector(Point-Origin);
                    if((Half-Local.GetAbs()).GetMin()<=0.) return 0.;
                    double Depth=DBL_MAX;
                    for(int j=0;j<3;j++) if(FMath::Abs(Direction[j])>1.e-7)
                        Depth=FMath::Min(Depth,(Half[j]*FMath::Sign(Direction[j])-Local[j])/Direction[j]);
                    return Depth;
                }
            };
            V Press=V::ZeroVector;
            Press[Axis]=Sign;
            TArray<FNeighbour,TInlineAllocator<12>> Bed;
            for(int Other:Nearby) {
                const FChip& Neighbour=Chips[Other];
                if(V::DistSquared(C.P,Neighbour.P)>FMath::Square(C.Reach()+Neighbour.Reach()+Band)) continue;
                const FQuat Relative=Neighbour.Turn.Inverse()*C.Turn;
                Bed.Add({C.Turn.UnrotateVector(Neighbour.P-C.P),Neighbour.Dimensions()*.5+V(.12),
                    Relative.RotateVector(Press),Relative});
            }
            int Moved=0,Extended=0;
            double Worst=0.;
            for(int i=0;i<G.Pose.Num();i++) {
                V& Point=G.Pose[i];
                if(V::DistSquared(Centre,Point)>Radius2||(!Socket.IsEmpty()&&Socket[i])) continue;
                V P=Rotation.UnrotateVector((Point-Centre)*Scale);
                const double Height=P[Axis]*Sign;
                const double Depth=Half[Axis]+.26-Height;
                if(Depth<=-Softness||Height<=-Half[Axis]-Band) continue;
                const double Edge=FMath::Max(FMath::Abs(P[U])-Half[U],FMath::Abs(P[W])-Half[W]);
                if(Edge>=Band) continue;
                const double Smooth=(1.-FMath::SmoothStep(.0,Band,Edge))*
                    FMath::SmoothStep(-Half[Axis]-Band,-Half[Axis],Height);
                double Yield=Smooth*(Depth+Softness*Softness/(Depth+2.*Softness));
                P[Axis]+=Sign*Yield;
                for(int Step=0;Step<Bed.Num();Step++) {
                    double Extra=0.;
                    for(const auto& Stone:Bed) Extra=FMath::Max(Extra,Stone.Exit(P));
                    if(Extra<=0.) break;
                    if(!Step) ++Extended;
                    Yield+=Extra+.02;
                    P[Axis]+=Sign*(Extra+.02);
                }
                Point=Centre+Rotation.RotateVector(P)/Scale;
                Worst=FMath::Max(Worst,Yield);
                ++Moved;
            }
            if(Moved) {
                Pressed=true;
                if(Review&&Demolition&& &G==&Player)
                    UE_LOG(LogTemp,Display,TEXT("Trapped fragment %.2f id %d vertices %d yielded %.2f cm compound %d"),
                        Time,Id,Moved,Worst,Extended);
            }
        }
        if(Pressed) G.PublishSkin(Data,true);
    }
    if(!Rendered.IsEmpty()) {
        // Body coverage alone cannot tell an airborne fragment in
        // front of a wound from a fragment entering that wound. Test
        // solved skin vertices in the actual oriented instance bounds.
        // Count deep entries separately from bevel and edge contacts.
        for(int Id:Nearby) {
            const FChip& C=Chips[Id];
            double Furthest=-DBL_MAX;
            int Inside=0;
            const V Half=C.Dimensions()*.5;
            const V Centre=MantleFrame.InverseTransformPosition(C.P);
            const double Width=Half.SizeSquared()/FMath::Square(MantleFrame.GetScale3D().X);
            for(int Vertex:Rendered) {
                const V& Local=G.Pose[Vertex];
                if(V::DistSquared(Local,Centre)>Width) continue;
                V At=MantleFrame.TransformPosition(Local);
                const V D=Half-C.Turn.UnrotateVector(At-C.P).GetAbs();
                if(D.GetMin()>0.) {
                    Inside++;
                    Furthest=FMath::Max(Furthest,D.GetMin());
                }
            }
            if(Inside) UE_LOG(LogTemp,Display,TEXT("Spall bounds %.2f id %d vertices %d depth %.2f thickness %.2f world %s material %d"),
                Time,Id,Inside,Furthest,Half.Z*2.,*C.P.ToCompactString(),int(C.Kind));
        }
    }
}

// Repeat the real crown overlap with the same sideways motion and
// opposite normal speeds. Keep this pair out of the street's grit list.
bool CheckDepartingChip(FStreet& Rig,const FStreet::FChip& AtRest,V Clear)
{
    const V Face=(Clear-AtRest.P).GetSafeNormal();
    if(Face.IsZero()) return false;
    V Along,Across;
    Face.FindBestAxisVectors(Along,Across);
    auto Trial=MakeUnique<FStreet>(Rig.Pawn);
    Trial->Materials=Rig.Materials;
    auto& Creature=Rig.Player;
    TGuardValue<decltype(Creature.TrappedChips)> Keep(Creature.TrappedChips,{});
    const V Drift=Creature.Body->GetPhysicsLinearVelocity();
    for(double Speed:{144.,-144.}) {
        FStreet::FChip Grain=AtRest;
        Grain.Asleep=false;
        Grain.Velocity=Drift+Along*331.+Face*Speed;
        Trial->RegisterChip(Trial->Chips.Add(Grain));
    }
    Trial->BrushPast(Creature);
    bool Valid=true;
    for(int i=0;i<2;++i) {
        const auto& Grain=Trial->Chips[i];
        const V Relative=Grain.Velocity-Drift;
        const V Expected=Along*(i?331.*.73:331.)+Face*(i?144.*.17:144.);
        UE_LOG(LogTemp,Display,TEXT("Departing chip closing %d normal %.4f tangent %.4f gap %.5f cm"),
            i,Relative|Face,Relative|Along,V::Dist(Grain.P,Clear));
        Valid&=!Grain.Asleep&&Grain.P.Equals(Clear,.001)&&Relative.Equals(Expected,.001);
    }
    for(auto* Pool:Trial->ChipPools) if(Pool) Pool->DestroyComponent();
    return Valid;
}

void FStreet::ScatterStep(float Dt)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_ScatterStep);
    // An instance can lose its support when the player lifts a piece or
    // opens a hole in the road. Sweep a bounded slice of the resting set.
    const V Near=Player.Pos();
    int Checked=0;
    for(int i=0;i<FMath::Min(384,Chips.Num())&&Checked<72;++i) {
        if(NextRestingChip>=Chips.Num()) NextRestingChip=0;
        const int Id=NextRestingChip++;
        FChip& C=Chips[Id];
        if(!C.Asleep||C.P.Z<-1800||V::DistSquared(C.P,Near)>7600.*7600.) continue;
        ++Checked;
        const V N=C.Turn.GetAxisZ();
        auto Floor=Trace(C.P+N*1.6,C.P-N*(C.Height()+1.6));
        V Motion=V::ZeroVector;
        if(auto* Base=Floor.GetComponent();Base&&Base->IsSimulatingPhysics())
            Motion=Base->GetPhysicsLinearVelocityAtPoint(C.P);
        for(auto& Stream:Bursts) {
            const int Cell=Stream.CellAt(C.P);
            if(Cell<0||Stream.H[Cell]<2||Stream.H[Cell]+Stream.Bed[Cell]<C.P.Z) continue;
            V Current=V(Stream.Qx[Cell],Stream.Qy[Cell],0)/Stream.H[Cell];
            if(Current.Size2D()>148+C.Size*2.7) Motion+=Current*.43+Up*(71+.11*Current.Size());
        }
        if(Floor.bBlockingHit&&Motion.SizeSquared()<2500) continue;
        WakeChip(Id,C.P);
        C.Velocity=Motion.GetClampedToMaxSize(1390.);
    }
    if(!Airborne.Num()) return;
    // Query the same physics scene for each independent flight segment.
    // Wait for all reads before touching components or removing indices.
    ChipHits.SetNum(Airborne.Num(),EAllowShrinking::No);
    ParallelFor(TEXT("AirborneFragments"),Airborne.Num(),64,[this,Dt](int k){
        FChip& C=Chips[Airborne[k]];
        C.Velocity.Z-=Tune.Gravity*Dt;
        for(const auto& Wave:Bursts) {
            const int Cell=Wave.CellAt(C.P);
            if(Cell<0||Wave.H[Cell]<2||Wave.H[Cell]+Wave.Bed[Cell]<C.P.Z) continue;
            V Flow=V(Wave.Qx[Cell],Wave.Qy[Cell],0)/Wave.H[Cell];
            const double Drag=1.-FMath::Exp(-52.*Dt/FMath::Max(5.f,C.Size));
            C.Velocity+=(Flow-C.Velocity)*Drag+Up*Dt*334;
        }
        // Use the short dimension for the continuous sweep. The final
        // contact below resolves the actual orientation against the face.
        ChipHits[k]=Trace(C.P,C.P+C.Velocity*Dt,C.Height()-.42);
    });
    FChipRow Rows[FChip::Kinds];
    for(int k=Airborne.Num()-1;k>=0;k--) {
        FChip& C=Chips[Airborne[k]];
        C.Age+=Dt;
        V Next=C.P+C.Velocity*Dt;
        // Segments testing the scene cannot tunnel across a thin sill in one step.
        const auto& Hit=ChipHits[k];
        if(Hit.bBlockingHit) {
            const V N=Hit.bStartPenetrating?Hit.Normal.GetSafeNormal(1.e-6,Up):V(Hit.ImpactNormal);
            const double Bounce=C.IsGlass()?.38:C.IsClay()?.19:C.Kind==FChip::SlabFace?.11:C.Kind==FChip::Mortar?.14:.31;
            V Relative=C.Velocity;
            V Support=V::ZeroVector;
            if(auto* M=Hit.GetComponent();M&&M->IsSimulatingPhysics())
                Support=M->GetPhysicsLinearVelocityAtPoint(Hit.ImpactPoint).GetClampedToMaxSize(1600);
            Relative-=Support;
            const V Slip=V::VectorPlaneProject(Relative,N);
            const double NormalSpeed=Relative|N;
            const double Depart=NormalSpeed<0.?-NormalSpeed*Bounce:NormalSpeed;
            const double Friction=GritSlip(C,Wet);
            C.Velocity=Support+Slip*Friction+N*Depart;
            const V Axis=N^Slip;
            const double Speed=Axis.Size();
            if(Speed>.001) {
                const double Roll=FMath::Min(26.,Speed/(C.Size*.46));
                C.Turn=(FQuat(Axis/Speed,Roll*Dt)*C.Turn).GetNormalized();
            }
            const V Face=Hit.bStartPenetrating?C.P+N*(Hit.PenetrationDepth-C.Height()+.42):V(Hit.ImpactPoint);
            const double Left=Dt*(1.-Hit.Time);
            Next=Face+N*(C.Depth(N)+Depart*Left);
            if(N.Z>.37&&Support.SizeSquared()<2500&&(C.Velocity.SizeSquared()<3600||C.Age>5.f)) {
                C.Asleep=true;
                C.Velocity=V::ZeroVector;
                Next=Face+N*C.Height();
                C.Turn=FRotationMatrix::MakeFromZX(N,C.Turn.GetAxisX()).ToQuat();
            }
            // Preserve tangential motion during the rest of the step.
            if(!C.Asleep) Next+=(Slip*Friction+Support)*Left;
        } else {
            const V Axis=(Up^C.Velocity).GetSafeNormal(1.e-6,C.Turn.GetAxisY());
            C.Turn=(FQuat(Axis,Dt*FMath::Min(23.,3.+C.Velocity.Size2D()/C.Size*.57))*C.Turn).GetNormalized();
        }
        C.P=Next;
        // A crater floor lies below street level. Let spalls fall all
        // the way to it. Only stop off the island, below the seabed.
        if(C.P.Z<-1800) {
            C.Asleep=true;
            C.Velocity=V::ZeroVector;
        }
        if(C.Asleep) {
            BedChip(Airborne[k]);
            Airborne.RemoveAtSwap(k);
        }
        Rows[C.Kind].Push(C,ChipPools[C.Kind]);
    }
    for(auto& Row:Rows) if(Row.Pool) {
        Row.Flush();
        Row.Pool->MarkRenderInstancesDirty();
    }
}
