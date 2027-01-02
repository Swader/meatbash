#include "Simulation.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "PhysicsSolver.h"
#include "EventsData.h"
#include "EventManager.h"
#include "Chaos/SimCallbackObject.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

namespace {
struct FThrowKey : Chaos::FSimCallbackInput {
    Chaos::FUniqueIdx Index;
    const IPhysicsProxyBase* Owner=nullptr;
    void Reset() { Owner=nullptr; }
};
struct FThrowSample : Chaos::FSimCallbackOutput {
    FStreet::FThrowStep Step;
    void Reset() { Step.Owner=nullptr; }
};
}

// Chaos publishes the change in linear velocity but only the final
// spin. Read just the released body before Integrate stores PreV/PreW.
// Collision data and callback output are published for the same solver
// time. Neither a game-thread transform nor a previous tick can stand in.
struct FStreet::FThrowClock final : Chaos::TSimCallbackObject<FThrowKey,FThrowSample,
    Chaos::ESimCallbackOptions::PreIntegrate> {
    FName GetFNameForStatId() const override { return TEXT("StreetThrow"); }
    void OnPreSimulate_Internal() override {}
    void OnPreIntegrate_Internal() override {
        const auto* Key=GetConsumerInput_Internal();
        if(!Key||!Key->Owner||!Key->Index.IsValid()) return;
        auto* FlightSolver=static_cast<Chaos::FPhysicsSolver*>(GetSolver());
        const auto* Proxy=FlightSolver->GetParticleProxy_PT(Key->Index);
        if(Proxy!=Key->Owner) return;
        const auto* Particle=Proxy->GetHandle_LowLevel();
        const auto* Rigid=Particle?Particle->CastToRigidParticle():nullptr;
        if(!Rigid||Rigid->ObjectState()!=Chaos::EObjectStateType::Dynamic) return;
        const V Centre=Rigid->GetX()+Rigid->GetR().RotateVector(Rigid->CenterOfMass());
        GetProducerOutputData_Internal().Step={Proxy,FlightSolver->GetSolverTime(),Centre,Rigid->GetV(),Rigid->GetW()};
    }
};

void FStreet::SampleThrow()
{
    auto* Body=LaunchedDebris.Get();
    const auto* Proxy=Body?Body->BodyInstance.GetPhysicsActor():nullptr;
    if(!Proxy) return;
    if(!ThrowClock) ThrowClock=World->GetPhysicsScene()->GetSolver()->CreateAndRegisterSimCallbackObject_External<FThrowClock>();
    // Empty frames need not dispatch a collision event. Retire completed
    // free-flight output before supplying the next street input.
    while(auto Old=ThrowClock->PopOutputData_External()) {}
    auto* Key=ThrowClock->GetProducerInputData_External();
    Key->Index=Proxy->GetGameThreadAPI().UniqueIdx();
    Key->Owner=Proxy;
}

// A loaded slab may carry the weight of an entire pile. That reaction
// remains in Chaos. Only the closing speed and rebound at contact can
// contribute a new impact to the fracture model.
static constexpr double ImpactBound(double Approach,double Mass,double Bounce)
{
    return Approach*Mass*(1.+(Bounce>.35?Bounce:.35));
}
static_assert(ImpactBound(0.,2500.,.065)==0.);
static_assert(ImpactBound(3.,90.,.065)<4.1*90.);
static_assert(ImpactBound(400.,90.,.65)>=650.*90.);

// The corner of a rotating panel can stop hard while its centre keeps
// moving. Invert ImpactWorkSpeed at the largest measured approach for
// the cheap impulse rejection, then test the actual speed at the hit.
static constexpr double MaxApproach=2500.;
static constexpr double MinimumArrest(double Limit)
{
    return Limit>=MaxApproach?Limit:Limit*Limit/MaxApproach;
}
static_assert(MinimumArrest(250.)==25.);
static_assert(MinimumArrest(DBL_MAX)==DBL_MAX);
// Damage needs only a normal impulse and the strongest point per body pair
// per solver step. Filtering the raw frame avoids constructing tens of
// thousands of actor notifications for supports and settled rubble.
void FStreet::StartContacts()
{
    auto* Manager=World->GetPhysicsScene()->GetSolver()->GetEventManager();
    Manager->RegisterHandler<Chaos::FCollisionEventData>(Chaos::EEventType::Collision,this,&FStreet::CollectContacts);
}

void FStreet::StopContacts()
{
    if(auto* Scene=World->GetPhysicsScene()) if(auto* Solver=Scene->GetSolver()) {
        if(ThrowClock) Solver->UnregisterAndFreeSimCallbackObject_External(ThrowClock);
        Solver->GetEventManager()->UnregisterHandler(Chaos::EEventType::Collision,this);
    }
    ThrowClock=nullptr;
}

// Opposite knocks in different substeps cannot squeeze a wrapper.
// Each side contributes at most its deepest loaded contact.
void FStreet::FFoldBearing::Add(double StepTime,double AxialImpulse,double Depth)
{
    // A swept report can outlive contact. A face touching at zero
    // depth can still support pressure from the other side.
    if(AxialImpulse==0.||Depth<0.) return;
    auto* Step=Steps.FindByPredicate([&](const FStep& Entry){return Entry.Time==StepTime;});
    if(!Step) Step=&Steps.Add_GetRef(FStep{StepTime});
    const int Side=AxialImpulse>0.;
    Step->Push[Side]+=FMath::Abs(AxialImpulse);
    Step->Depth[Side]=FMath::Max(Step->Depth[Side],Depth);
}

void FStreet::FFoldBearing::Face(double StepTime,const FQuat& Basis,V Arm,V Normal,V Impulse,double Depth)
{
    // Both rails protrude beyond the ends of the tube housing.
    if(FMath::Abs(Arm|Basis.GetForwardVector())>.5*FSite::FSign::HousingLength) return;
    const V Across=Basis.GetRightVector();
    const double Projection=Normal|Across;
    // Pressure must act inwards on the broad face. Edge blows and
    // shear along one cheek do not load both sides of the cabinet.
    if(FMath::Square(Projection)>.5&&Projection*(Arm|Across)<0.)
        Add(StepTime,Projection*FMath::Abs(Impulse|Normal),FMath::Abs(Projection)*Depth);
}

double FStreet::FFoldBearing::Work(double Travel,double StepDt) const
{
    if(Travel<=0.||StepDt<=0.) return 0.;
    // Depth is absolute. Repeated pressure on the same indentation
    // cannot spend that travel again on each substep.
    double Joules=0.;
    for(const auto& Step:Steps) {
        const double Closing=FMath::Min(Travel,Step.Depth[0]+Step.Depth[1]);
        Joules=FMath::Max(Joules,FMath::Min(Step.Push[0],Step.Push[1])*Closing*.0001/StepDt);
    }
    return Joules;
}

// Positive force closes a free sheet along one of its two in-plane
// axes. Opposed faces must bear at the same instant, on opposite edges.
void FStreet::FFoldBearing::PaneEdge(double Time,double Offset,double Dot,double NormalImpulse,double Depth)
{
    if(Dot*Dot>.5&&Dot*Offset<0.) Add(Time,Dot*NormalImpulse,Depth);
}

double FStreet::FFoldBearing::BucklingLoad(const FPart& Piece,int Axis,double StiffnessGPa,double StepDt) const
{
    if(StepDt<=0.||Steps.IsEmpty()) return 0.;
    double Reaction=0.;
    for(const auto& Step:Steps) Reaction=FMath::Max(Reaction,FMath::Min(Step.Push[0],Step.Push[1]));
    if(Reaction<=0.) return 0.;
    // Approximate the unsupported laminate by a pin-ended strip of
    // equal area. I = b t³ / 12. Dimensions in cm, modulus in N/cm².
    const double Span=Piece.Size[Axis];
    if(Span<=0.) return 0.;
    const double Gauge=FMath::Min(Piece.Size.X,FPart::LaminateCm);
    const double Inertia=Piece.Area()/Span*Gauge*Gauge*Gauge/12.;
    const double Critical=FMath::Square(UE_DOUBLE_PI/Span)*StiffnessGPa*1.e5*Inertia;
    const double Force=Reaction*.01/StepDt;
    return Force>Critical?Force:0.;
}

void FStreet::CollectContacts(const Chaos::FCollisionEventData& Event)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_CollectContacts);
    if(Event.CollisionData.TimeCreated<=LastContactTime) return;
    ThrowSteps.RemoveAllSwap([this](const FThrowStep& S){return S.Stamp<=LastContactTime;},EAllowShrinking::No);
    if(ThrowClock) while(auto Sampled=ThrowClock->PopFutureOutputData_External())
        ThrowSteps.Add(Sampled->Step);
    LastContactTime=Event.CollisionData.TimeCreated;
    const auto& Data=Event.CollisionData.AllCollisionsArray;
    // Read solver shape IDs before any directional grouping or damage filter.
    if(ClayFlight) {
        auto& FlightCheck=*ClayFlight;
        // Keep the isolated wall's actual part and joint registration for
        // the damage filters. It has no event registration of its own.
        if(FlightCheck.FreeRoom) FlightCheck.FreeRoom->CollectContacts(Event);
        if(auto* Actor=FlightCheck.Hull.Get()) for(const auto& P:Data) {
            const auto* Key=Actor->BodyInstance.GetPhysicsActor();
            if(P.Proxy1!=Key&&P.Proxy2!=Key) continue;
            const bool First=P.Proxy1==Key;
            const auto* Other=First?P.Proxy2:P.Proxy1;
            for(int i=0;i<3;++i) if(const auto* Stop=FlightCheck.Stop[i].Get()) {
                if(Stop->BodyInstance.GetPhysicsActor()!=Other||P.bProbe||P.AccumulatedImpulse.IsNearlyZero()) continue;
                ++FlightCheck.Rows[i];
                if(i==2) continue;
                FlightCheck.Raw[i]=First?P.ShapeIndex1:P.ShapeIndex2;
                FlightCheck.Known&=FlightCheck.Raw[i]==FlightCheck.Id[i]&&((First?-P.Normal:P.Normal)|FlightCheck.Axis)>.995;
            }
        }
    }
    if(Stress) {
        Cost.RawPoints+=Data.Num();
        Cost.TouchingProxies+=Event.PhysicsProxyToCollisionIndices.PhysicsProxyToIndicesMap.Num();
    }
    auto* Scene=World->GetPhysicsScene();
    // Chaos divides a synchronous frame into equal steps. Use that
    // duration even on a short frame or when the substep cap binds.
    const auto* Solver=Scene?Scene->GetSolver():nullptr;
    const double StepDt=Solver?(Solver->IsUsingAsyncResults()?Solver->GetAsyncDeltaTime():Solver->GetLastDt()):0.;
    struct FPair {
        IPhysicsProxyBase* Against;
        int Point,Shape;
        bool Reverse;
        int Next;
        V Impulse;
        int Extra=INDEX_NONE;
    };
    TArray<FPair,TInlineAllocator<36>> Pairs;
    // Keep indices until a contact survives the damage thresholds. An
    // extra point is a load on the same pair, never another impact.
    struct FExtraPoint { int Encoded,Next; };
    TArray<FExtraPoint,TInlineAllocator<24>> Extras;
    auto NormalReaction=[](const auto& Pulse,bool Reverse) {
        const V N=Pulse.Normal;
        return (Reverse?-N:N)*FMath::Abs(V(Pulse.AccumulatedImpulse)|N);
    };
    // Sample before gameplay filtering. A pair with two goods contributes
    // one directed reaction to each, just like Cost.Notifications.
    static const bool AuditShelf=FParse::Param(FCommandLine::Get(),TEXT("ShelfFooting"));
    const bool Sample=Stress&&Frame>=228&&Frame%15==0;
    struct FLoad {
        int32 Bodies=0,Still=0,Slow=0,Calls=0,Goods=0,Steel=0,Fixed=0,Deep=0;
        double Peak=0.;
        FString Worst;
    };
    FLoad Loads[6];
    int32 Total=0;
    const double Begin=FPlatformTime::Seconds();
    // Chaos can report the same two bodies in each substep. This
    // callback only appends hits. The body and part maps cannot change
    // until it returns. Keep weak object serials and the full proxy key
    // so a collision in the table always falls back to the scene.
    struct FRead {
        const IPhysicsProxyBase* Proxy=nullptr;
        TWeakObjectPtr<UPrimitiveComponent> Body;
        const FPart* Part=nullptr;
        TOptional<V> Centre;
    };
    FRead Reads[128];
    auto Slot=[&](const IPhysicsProxyBase* Key)->FRead& {return Reads[PointerHash(Key)&(UE_ARRAY_COUNT(Reads)-1)];};
    auto Resolve=[&](const IPhysicsProxyBase* Key)->TPair<UPrimitiveComponent*,const FPart*> {
        auto& Read=Slot(Key);
        if(Read.Proxy==Key) if(auto* Body=Read.Body.Get()) return {Body,Read.Part};
        auto* Body=Scene->GetOwningComponent<UPrimitiveComponent>(Key);
        Read.Proxy=Key;
        Read.Body=Body;
        Read.Part=Body?Parts.Find(Body):nullptr;
        Read.Centre.Reset();
        return {Body,Read.Part};
    };
    for(const auto& Entry:Event.PhysicsProxyToCollisionIndices.PhysicsProxyToIndicesMap) {
#if PLATFORM_CPU_X86_FAMILY
        // The proxy index list scatters reads across the solver batch.
        // Bring in just the grouping fields while resolving the owner.
        // Proxy addresses remain opaque keys, never dereferenced.
        for(int Encoded:Entry.Value) {
            bool Reverse;
            const int Index=Chaos::FEventManager::DecodeCollisionIndex(Encoded,Reverse);
            if(!Data.IsValidIndex(Index)) continue;
            const auto& Pulse=Data[Index];
            FPlatformMisc::Prefetch(&Pulse.AccumulatedImpulse);
            FPlatformMisc::Prefetch(&Pulse.Normal.Z);
            FPlatformMisc::Prefetch(&Pulse.Proxy1);
            FPlatformMisc::Prefetch(&Pulse.SolverTime);
        }
#endif
        const auto OwnerRead=Resolve(Entry.Key);
        auto* Self=OwnerRead.Key;
        if(!Self||Self->GetOwner()!=Pawn||!Self->BodyInstance.bNotifyRigidBodyCollision) continue;
        Pairs.Reset();
        Extras.Reset();
        // Keep the first matching point at each solver time and the
        // original summation order. A busy slab can have hundreds of
        // neighbours. Search only contacts in this proxy's hash chain.
        int Heads[32]={};
        int StepPrefix=0;
        Chaos::FReal PreviousStamp=-TNumericLimits<Chaos::FReal>::Max();
        for(int Encoded:Entry.Value) {
            bool Reverse;
            int k=Chaos::FEventManager::DecodeCollisionIndex(Encoded,Reverse);
            const auto& Item=Data[k];
            auto* Other=Reverse?Item.Proxy1:Item.Proxy2;
            if(!Other) continue;
            const V Impulse=NormalReaction(Item,Reverse);
            auto SameStep=[&](const FPair& Pair){
                return Pair.Against==Other&&FMath::IsNearlyEqual(Data[Pair.Point].SolverTime,Item.SolverTime);
            };
            int* Link=&Heads[PointerHash(Other)&31u];
            FPair* Prev=nullptr;
            // A gap larger than the original tolerance excludes every
            // earlier leader in an ordered stream. Keep near chains intact
            // since a stronger point can move the representative time.
            const auto Stamp=Item.SolverTime;
            if(!FMath::IsFinite(Stamp)||Stamp<PreviousStamp) StepPrefix=INDEX_NONE;
            else if(StepPrefix>=0&&!FMath::IsNearlyEqual(PreviousStamp,Stamp)) StepPrefix=Pairs.Num();
            PreviousStamp=Stamp;
            // The one-based bucket links may have skipped old groups.
            // On a clock reversal use the complete list from here on.
            if(StepPrefix<0) Prev=Pairs.FindByPredicate(SameStep);
            else while(*Link>StepPrefix) {
                auto& Pair=Pairs[*Link-1];
                if(SameStep(Pair)) {Prev=&Pair;break;}
                Link=&Pair.Next;
            }
            if(Sample) checkf(Prev==Pairs.FindByPredicate(SameStep),TEXT("Collision grouping changed the first contact"));
            if(Prev) {
                const auto& Lead=Data[Prev->Point];
                int Extra=Encoded;
                if(Impulse.SizeSquared()>FMath::Square(V(Lead.AccumulatedImpulse)|V(Lead.Normal))) {
                    Extra=Chaos::FEventManager::EncodeCollisionIndex(Prev->Point,Prev->Reverse);
                    Prev->Point=k;
                    Prev->Shape=Reverse?Item.ShapeIndex1:Item.ShapeIndex2;
                    Prev->Reverse=Reverse;
                }
                Prev->Extra=Extras.Add({Extra,Prev->Extra});
                Prev->Impulse+=Impulse;
            }
            else {
                // Link before Add can reallocate the pair array. The
                // index is one-based, leaving zero as the empty link.
                *Link=Pairs.Num()+1;
                Pairs.Add({Other,k,Reverse?Item.ShapeIndex1:Item.ShapeIndex2,Reverse,0,Impulse});
            }
        }
        const auto* Part=OwnerRead.Value;
        // A heavy or fast striker reports its contact even when the
        // resting fragment has no notifications. Thaw after the event
        // batch, never mutate an actor while iterating solver proxies.
        if(!SettledPieces.IsEmpty()) for(const auto& Pair:Pairs) {
            const auto& Point=Data[Pair.Point];
            const V Relative=V(Point.Velocity1-Point.DeltaVelocity1)-V(Point.Velocity2-Point.DeltaVelocity2);
            if(-(Relative|V(Point.Normal))<=Tune.DebrisSpeed*.5||Pair.Impulse.IsNearlyZero()) continue;
            if(auto* Seat=SettledPieces.Find(Resolve(Pair.Against).Key)) Seat->Hit=true;
        }
        // Static canvas needs the sum over all points and substeps.
        // No individual bolt reaction need exceed a fracture threshold.
        // The centre of pressure preserves the total bracket moment.
        if(Part&&Part->Kind==FPart::Prop&&Part->CanopyFitting()) {
            // Store each reaction with its own striker. The bracket sees
            // the sum, but only that striker receives its refund on failure.
            for(const auto& Pair:Pairs) {
                const auto& Point=Data[Pair.Point];
                FHitResult Hit;
                Hit.Component=Resolve(Pair.Against).Key;
                Hit.Normal=Hit.ImpactNormal=Pair.Reverse?-Point.Normal:Point.Normal;
                Hit.Location=Hit.ImpactPoint=Point.Location;
                Hit.bBlockingHit=true;
                const V Reaction=(Pair.Impulse|Hit.Normal)<0.?-Pair.Impulse:Pair.Impulse;
                double Closing=0.;
                if(Part->FabricCanopy()) {
                    auto* Striker=Hit.GetComponent();
                    if(Striker&&Striker->IsSimulatingPhysics()) {
                        const V Prior=Pair.Reverse?Point.Velocity1-Point.DeltaVelocity1:Point.Velocity2-Point.DeltaVelocity2;
                        const V Spin=Pair.Reverse?Point.AngularVelocity1:Point.AngularVelocity2;
                        const V Press=Prior+(Spin^(Hit.ImpactPoint-Striker->GetCenterOfMass()));
                        Closing=FMath::Clamp(Press|Hit.Normal,0.,MaxApproach);
                    }
                }
                Contacts.Add({Self,Hit,Reaction,Closing});
            }
            continue;
        }
        bool Rubble=Part&&Part->Kind==FPart::Loose;
        const bool Launched=LaunchedDebris.Get()==Self;
        if(Stress&&AuditShelf&&Rubble&&(Part->Product()||Displays.Contains(Self))) {
            double Worst=0.,RoadDepth=0.,RoadNormal=0.,Lift=0.,Press=0.,PeakDown=0.;
            UPrimitiveComponent* Overhead=nullptr;
            // Read individual substep points. Opposing loads on a single
            // tray can cancel inside the grouped fracture impulse.
            for(int Encoded:Entry.Value) {
                bool Reverse;
                const auto& Point=Data[Chaos::FEventManager::DecodeCollisionIndex(Encoded,Reverse)];
                auto* Obstacle=Reverse?Point.Proxy1:Point.Proxy2;
                if(!Obstacle) continue;
                auto* Against=Resolve(Obstacle).Key;
                const double Depth=-double(Point.PenetrationDepth);
                const double Vertical=Reverse?-Point.Normal.Z:Point.Normal.Z;
                Worst=FMath::Max(Worst,Depth);
                if(IsPavement(Against)&&Depth>RoadDepth) {
                    RoadDepth=Depth;
                    RoadNormal=Vertical;
                }
                const double Applied=Vertical*FMath::Abs(V(Point.AccumulatedImpulse)|V(Point.Normal))*.01;
                if(Applied>0.) Lift+=Applied;
                else {
                    Press-=Applied;
                    if(-Applied>PeakDown) {
                        PeakDown=-Applied;
                        Overhead=Against;
                    }
                }
            }
            const double Height=Self->GetComponentLocation().Z;
            if(Worst>.5||Height<0.) {
                const auto* Upper=Parts.Find(Overhead);
                UE_LOG(LogTemp,Display,TEXT("Shelf load f=%d id=%u kind=%s z=%.3f road=%.3f nz=%.3f peak=%.3f lift=%.3f press=%.3f above=%u name=%s"),
                    Frame,Self->GetUniqueID(),*Part->Finish,Height,RoadDepth,RoadNormal,Worst,Lift,Press,
                    Overhead?Overhead->GetUniqueID():0u,Upper?*Upper->Finish:Overhead==Asphalt?TEXT("road"):TEXT("other"));
            }
        }
        // A free pane under a lintel can carry a large load with
        // almost no closing speed. Resolve compression before the
        // arrest filter discards those static reactions.
        if(Rubble&&!Launched&&Self!=Held&&Part->Glazing()&&Part->ContactMass>=FPart::MinSplitMass&&
           Pairs.Num()>1&&Part->Outline.Num()>=3) {
            FFoldBearing Edges[2];
            const auto& Pose=Self->GetComponentTransform();
            for(int Encoded:Entry.Value) {
                bool Reverse;
                const auto& Point=Data[Chaos::FEventManager::DecodeCollisionIndex(Encoded,Reverse)];
                if(!(Reverse?Point.Proxy1:Point.Proxy2)) continue;
                const V N=Reverse?-V(Point.Normal):V(Point.Normal);
                const V Offset=Pose.InverseTransformPosition(Point.Location);
                const V Axis=Pose.InverseTransformVectorNoScale(N);
                const double Push=FMath::Abs(V(Point.AccumulatedImpulse)|N);
                for(int i=1;i<=2;++i)
                    Edges[i-1].PaneEdge(Point.SolverTime,Offset[i],Axis[i],Push,-Point.PenetrationDepth);
            }
            const double EdgeY=Edges[0].BucklingLoad(*Part,1,Tune.PaneStiffness,StepDt);
            const double EdgeZ=Edges[1].BucklingLoad(*Part,2,Tune.PaneStiffness,StepDt);
            if(EdgeY>0.||EdgeZ>0.) {
                FHitResult Fold;
                Fold.ImpactNormal=Pose.GetUnitAxis(EdgeY>EdgeZ?EAxis::Y:EAxis::Z);
                Fold.ImpactPoint=Self->GetCenterOfMass();
                auto& Report=Contacts.Add_GetRef({Self,Fold,V::ZeroVector});
                Report.Load.BuckleN=FMath::Max(EdgeY,EdgeZ);
            }
        }
        // A carton can cave under a pair of opposed loads without
        // the centre accelerating. Sum each side separately in the
        // wrapper frame. A single knock can instead spend the energy
        // lost by the light body on impact. Ordinary resting weight
        // and a one-sided shove cannot be counted as compression.
        const bool Coil=Rubble&&Part->CrushableCoil();
        if(Rubble&&!Launched&&Self!=Held&&Pairs.Num()>1&&
           (Coil||(Part->ShopSign()&&Part->Size.Y>FSite::FSign::ShellWidth))) {
            // A detached casing can stay wedged against its old wall.
            // Opposing loads must act during the same physics substep.
            FFoldBearing Blade;
            const V Across=Coil?Self->GetForwardVector():Self->GetRightVector(),Centre=Self->GetComponentLocation();
            for(const auto& Pair:Pairs) {
                const auto& Point=Data[Pair.Point];
                const V N=Pair.Reverse?-V(Point.Normal):V(Point.Normal);
                if(Coil) {
                    const double Dot=N|Across;
                    if(Dot*Dot>.5&&Dot*((V(Point.Location)-Centre)|Across)<0.)
                        Blade.Add(Point.SolverTime,Dot*FMath::Abs(Pair.Impulse|N),-Point.PenetrationDepth*FMath::Abs(Dot));
                } else Blade.Face(Point.SolverTime,Self->GetComponentQuat(),V(Point.Location)-Centre,
                    N,Pair.Impulse,-Point.PenetrationDepth);
            }
            const double Gap=Coil?Part->Size.X-FPart::CoilDepth:Part->Size.Y-FSite::FSign::ShellWidth;
            const double Work=Blade.Work(Gap,StepDt);
            if(Work>=Part->CrushWork(Tune)) {
                FHitResult Contact;
                Contact.ImpactNormal=Across;
                Contacts.Add({Self,Contact,V::ZeroVector,0.,Work});
            }
        } else if(Rubble&&Part->Packed()&&!Launched) {
            double Peak=0.,TotalPush=0.;
            V Direction=Up;
            for(const auto& Pair:Pairs) {
                const auto& Point=Data[Pair.Point];
                const double Push=Pair.Impulse.Size();
                if(Push>0.&&Point.PenetrationDepth<=0.) TotalPush+=Push;
                const V Relative=V(Point.Velocity1-Point.DeltaVelocity1)-V(Point.Velocity2-Point.DeltaVelocity2);
                const double Closing=FMath::Max(.0,-(Relative|V(Point.Normal)));
                const double Work=.00005*FMath::Min(Push,Closing*Part->ContactMass)*Closing;
                if(Work>Peak) {Peak=Work;Direction=Pair.Reverse?-Point.Normal:Point.Normal;}
            }
            // Opposing pressure on any axis can use at most half the
            // summed impulse. Grant all of it on the longest side before
            // ruling out a crease. Direct impacts above are independent.
            const double Scale=.0001*.62/FMath::Max(.001,double(World->GetDeltaSeconds()));
            const double Limit=Part->CrushWork(Tune);
            if(Pairs.Num()>1&&TotalPush*Part->Size.GetMax()*Scale>=Limit) {
                struct FPackStep {double Time;V Positive=V::ZeroVector,Negative=V::ZeroVector;};
                TArray<FPackStep,TInlineAllocator<5>> Bearings;
                const auto Orientation=Self->GetComponentQuat();
                for(const auto& Pair:Pairs) {
                    const auto& Point=Data[Pair.Point];
                    const double Push=Pair.Impulse.Size();
                    if(!(Push>0.&&Point.PenetrationDepth<=0.)) continue;
                    auto* Seat=Bearings.FindByPredicate([&](const FPackStep& S){return S.Time==Point.SolverTime;});
                    if(!Seat) Seat=&Bearings.Add_GetRef(FPackStep{Point.SolverTime});
                    const V Normal=Pair.Reverse?-Point.Normal:Point.Normal;
                    const V Load=Orientation.UnrotateVector(Normal)*Push;
                    Seat->Positive+=Load.ComponentMax(V::ZeroVector);
                    Seat->Negative-=Load.ComponentMin(V::ZeroVector);
                }
                // A rebound cannot back a later hit.
                V Opposed=V::ZeroVector;
                for(const auto& Seat:Bearings) Opposed+=Seat.Positive.ComponentMin(Seat.Negative);
                const V Compression=Opposed*Part->Size*Scale;
                for(int i=0;i<3;i++) if(Compression[i]>Peak) {
                    Peak=Compression[i];
                    Direction=Orientation.RotateVector(i==0?V::ForwardVector:i==1?V::RightVector:Up);
                }
            }
            if(Peak>=Limit) {
                FHitResult Contact;
                Contact.ImpactNormal=Direction;
                Contacts.Add({Self,Contact,V::ZeroVector,0.,Peak});
            }
        } else if(Rubble&&!Launched&&Part->Product()&&Pairs.Num()>1) {
            // A folded carton wedged between two slabs can flatten
            // further along the original crease. Count only normal
            // work over real overlap, up to the remaining thickness.
            const int Axis=FPart::FoldAxis(Part->Size);
            const double Travel=Part->Size[Axis]-FPart::FoldLimit;
            if(Travel>0.) {
                const V Across=Self->GetComponentQuat().RotateVector(Axis==0?V::ForwardVector:Axis==1?V::RightVector:Up);
                FFoldBearing Bearing;
                for(const auto& Pair:Pairs) {
                    const auto& Point=Data[Pair.Point];
                    const double Dot=(Pair.Reverse?-1.:1.)*(Across|V(Point.Normal));
                    Bearing.Add(Point.SolverTime,FMath::Abs(Pair.Impulse|V(Point.Normal))*Dot,
                        -Point.PenetrationDepth*FMath::Abs(Dot));
                }
                const double Work=Bearing.Work(Travel,StepDt);
                if(Work>=Part->CrushWork(Tune))
                    Contacts.Add({Self,FHitResult(),V::ZeroVector,0.,Work,true});
            }
        }
        // A newly detached surround may still hold a pane. A lesser
        // contact can break it without bending the masonry a second time.
        const auto* Shelf=Rubble?Displays.Find(Self):nullptr;
        // Empty shelves can still lose their seams. Bound the smallest
        // tearing impulse by the maximum approach used for contact work.
        const double Crush=Shelf?Tune.CaseCrush*20000./(MaxApproach*FMath::Max(.01,double(Part->ContactMass))):DBL_MAX;
        const double CaseLimit=Shelf&&!Shelf->Items.IsEmpty()?FMath::Min(Crush,double(Tune.ShelfShock)):Crush;
        const bool Panel=Rubble&&Part->HasWindows();
        const bool Fabric=Rubble&&Part->FabricCanopy();
        const bool Jointed=Rubble&&!BrickJoints.IsEmpty()&&BrickJoints.Contains(Self);
        // The frame has already received the rigid response. Keep each
        // normal push between the rollers for the loose weave, including
        // those too small to pay for a tear. A second contact can be
        // on the other side of the same sheet in the same substep.
        if(Fabric&&!Pairs.IsEmpty()) if(auto* Sheet=CanvasMotion.Find(Self)) {
            const auto& Pose=Self->GetComponentTransform();
            const V Across=Pose.GetUnitAxis(EAxis::Z);
            for(int Encoded:Entry.Value) {
                bool Reverse;
                const auto& Touch=Data[Chaos::FEventManager::DecodeCollisionIndex(Encoded,Reverse)];
                if(!(Reverse?Touch.Proxy1:Touch.Proxy2)) continue;
                const V N=Reverse?-V(Touch.Normal):V(Touch.Normal);
                const V Local=Pose.InverseTransformPosition(Touch.Location);
                Sheet->PressAt(Local,Across,Part->Size.Z,N,FMath::Abs(V(Touch.AccumulatedImpulse)|N));
            }
        }
        const double Threshold=Jointed?0.:Fabric?FMath::Sqrt(Tune.CanvasTear*20000./FMath::Max(.01,double(Part->ContactMass))):Shelf?CaseLimit:Rubble?(Part->GlazedBays&&Part->HasWindows()?FMath::Min(double(Tune.GlassShock),Part->Endurance()):Part->Endurance()):0.;
        const bool Flexible=Rubble&&(Jointed||Part->BendLimit!=DBL_MAX);
        const bool LooseGlass=Flexible&&!Launched&&Part->Glazing();
        const double Earliest=(Fabric||(Rubble&&Part->GlazedBays&&Part->HasWindows()))?MinimumArrest(Threshold):
            Flexible?FMath::Min(Threshold,MinimumArrest(Part->Endurance())):Threshold;
        const double Minimum=Rubble?FMath::Square(Part->ContactMass*FMath::Min(295.,Earliest)):0.;
        if(Stress) {
            Cost.Notifications+=Pairs.Num();
            if(Rubble) Cost.LooseCalls+=Pairs.Num();
            if(Sample) {
                Total+=Pairs.Num();
                if(Rubble&&Part->Product()&&!Pairs.IsEmpty()) {
                    auto& Load=Loads[(Part->Packed()?0:3)+FMath::Clamp(FCString::Atoi(*Part->Finish.Right(1)),0,2)];
                    Load.Bodies++;
                    const auto& Last=Pairs.Last();
                    const auto& State=Data[Last.Point];
                    const double Speed=(Last.Reverse?State.Velocity2:State.Velocity1).SizeSquared();
                    const double Spin=(Last.Reverse?State.AngularVelocity2:State.AngularVelocity1).SizeSquared();
                    Load.Still+=Speed<FMath::Square(Tune.StockRest)&&Spin<FMath::Square(Tune.StockTurn);
                    Load.Slow+=Speed<100.&&Spin<.04;
                    for(const auto& Pair:Pairs) {
                        const auto TargetRead=Resolve(Pair.Against);
                        auto* OtherBody=TargetRead.Key;
                        const auto* Target=TargetRead.Value;
                        if(Target&&Target->Product()) Load.Goods++;
                        else if(Target&&(Target->Finish==TEXT("display")||Target->Finish==TEXT("enamel")||
                            Target->Finish==TEXT("iron"))) Load.Steel++;
                        else if(OtherBody&&!OtherBody->IsSimulatingPhysics()) Load.Fixed++;
                        const double Depth=-double(Data[Pair.Point].PenetrationDepth);
                        Load.Calls++;
                        Load.Deep+=Depth>.5;
                        if(Depth>5.&&Depth>Load.Peak&&OtherBody) {
                            const auto& Point=Data[Pair.Point];
                            Load.Worst=FString::Printf(
                                TEXT("%s %u %s at %s vs %s %u %s at %s, point %s normal %s impulse %.3f Ns"),
                                *Part->Finish,Self->GetUniqueID(),*Part->Size.ToCompactString(),
                                *Self->GetComponentLocation().ToCompactString(),Target?*Target->Finish:*OtherBody->GetName(),
                                OtherBody->GetUniqueID(),*(Target?Target->Size:OtherBody->Bounds.BoxExtent*2.).ToCompactString(),
                                *OtherBody->GetComponentLocation().ToCompactString(),*V(Point.Location).ToCompactString(),
                                *V(Pair.Reverse?-Point.Normal:Point.Normal).ToCompactString(),Pair.Impulse.Size()*.01);
                        }
                        Load.Peak=FMath::Max(Load.Peak,Depth);
                    }
                }
            }
        }
        for(const auto& Pair:Pairs) {
            double Size=Pair.Impulse.SizeSquared();
            // The impulse that topples a walker can be far below
            // the minimum needed to crack a multi-tonne surround.
            if(!Launched&&Size<Minimum&&!Panel) {if(Stress) Cost.SmallCalls++;continue;}
            // A 5 kg pane can shatter below 25 N s. Its own arrest
            // and closing speed bound fracture, just as on a throw.
            if(!Launched&&!Fabric&&!LooseGlass&&!Jointed&&Size<=2500.*2500.) continue;
            const auto OtherRead=Resolve(Pair.Against);
            auto* Victim=OtherRead.Key;
            if(!Victim) continue;
            const auto* Other=OtherRead.Value;
            if(Rubble&&!Launched) {
                if(Other&&(Other->Kind==FPart::Loose||Other->Kind==FPart::FallingSpan||Other->Kind==FPart::Meat)) {
                    if(!Shelf&&Part->Finish!=TEXT("roofTank")) {
                        if((!Fabric&&!Flexible&&!Part->GlazedBays)||Other->Kind==FPart::Meat||Size<FMath::Square(Part->ContactMass*Earliest)) continue;
                    }
                }
            }
            const auto& Point=Data[Pair.Point];
            const V Normal=Pair.Reverse?-Point.Normal:Point.Normal;
            V Impulse=Pair.Impulse;
            double Approach=0.;
            const bool SpanImpact=Part&&Part->Kind==FPart::FallingSpan;
            const bool Supported=Rubble&&(IsPavement(Victim)||(Other&&
                (Other->Kind==FPart::Loose||Other->Kind==FPart::FallingSpan)));
            const bool Living=Victim==Player.Body||Victim==Rival.Body||Victim==Scout.Body;
            const bool HumanLimb=!Part&&Self->IsA<UCapsuleComponent>();
            const bool Vehicle=Coachwork.Contains(Self);
            // A trapped core can push against a stationary pier for
            // many steps. Only an approach into its face can chip it.
            // The same incoming motion distinguishes a shoulder stop
            // from sustained pressure on a fixed wall at toe-off.
            const auto* Core=Self==Player.Body?&Player:Self==Rival.Body?&Rival:Self==Scout.Body?&Scout:nullptr;
            const bool IntoWall=Core&&
                ((Other&&(Other->Kind==FPart::Pier||Other->Kind==FPart::Column))||
                 (FMath::Abs(Normal.Z)<.46&&(Other||Buildings.Contains(Victim))&&!Victim->IsSimulatingPhysics()));
            const bool ThrownSide=Core==&Rival&&Counter.CanLand(Time)&&FMath::Abs(Normal.Z)<=.5&&
                (Other||Buildings.Contains(Victim)||Coachwork.Contains(Victim));
            const bool Landing=Core&&Normal.Z>=.51;
            const bool Leverage=Landing||IntoWall||ThrownSide||Living||HumanLimb||Flexible||Shelf||Fabric||Vehicle||Victim==StockLenses||
                ((Core||Rubble)&&Other&&Other->AttachedSpan())||
                (Other&&Other->Kind==FPart::Prop&&Other->Finish==TEXT("register"))||
                (Part&&(Rubble||Part->Kind==FPart::FallingSpan)&&Part->HasWindows());
            const bool DeckLanding=SpanImpact&&Part->Deck();
            const bool Walker=(SpanImpact||Vehicle||Core||Panel)&&Victim->IsA<UCapsuleComponent>()&&!Victim->IsSimulatingPhysics()&&
                Crowd.ContainsByPredicate([Victim](const FPedestrian& P){return P.Body==Victim&&!P.Down&&!P.Escaped;});
            if(!Launched&&Size<Minimum&&!Walker) {if(Stress) Cost.SmallCalls++;continue;}
            if(Leverage||Supported||SpanImpact||Walker) {
                // In a corner strike the centre of mass can keep moving
                // while the rim stops against another slab or a fixed wall.
                const V Prior1=Point.Velocity1-Point.DeltaVelocity1;
                const V Prior2=Point.Velocity2-Point.DeltaVelocity2;
                const V Spin=Pair.Reverse?Point.AngularVelocity2:Point.AngularVelocity1;
                const V OtherSpin=Pair.Reverse?Point.AngularVelocity1:Point.AngularVelocity2;
                // Event velocity is measured at the centre of mass.
                // A clipped slab's authoring pivot can be on the
                // opposite side of the impact from its mass centre.
                // Use the synchronized bodies for both reaction arms.
                auto Arm=[&](const IPhysicsProxyBase* Key,UPrimitiveComponent* Body,const FPart* Piece) {
                    // A turning bumper can arrive even with its chassis at rest.
                    if(ThrownSide&&Body==Victim&&Body->IsSimulatingPhysics())
                        return V(Point.Location)-Body->BodyInstance.GetCOMPosition();
                    auto& Read=Slot(Key);
                    const bool Same=Read.Proxy==Key&&Read.Body.Get()==Body;
                    if(Same&&Read.Centre.IsSet()) return V(Point.Location)-Read.Centre.GetValue();
                    const bool Offset=Piece&&(Piece->Kind==FPart::Loose||Piece->Kind==FPart::FallingSpan)&&
                        (Piece->Masonry()||Piece->FabricCanopy()||Piece->Glazing());
                    const V Pivot=Offset?Body->BodyInstance.GetCOMPosition():Body->GetComponentLocation();
                    if(Same) Read.Centre=Pivot;
                    return V(Point.Location)-Pivot;
                };
                // Use the same incoming rim velocity on both sides of
                // the event. Reject a stale proxy, solver step or speed.
                auto RimVelocity=[&](const IPhysicsProxyBase* Key,UPrimitiveComponent* Body,const FPart* Piece,V Linear,V FinalSpin) {
                    if(!ThrowSteps.IsEmpty()&&LaunchedDebris.Get()==Body)
                        for(const auto& S:ThrowSteps)
                            if(S.Owner==Key&&S.Stamp==Point.SolverTime&&S.Linear.Equals(Linear,UE_DOUBLE_SMALL_NUMBER))
                                return S.Angular^(V(Point.Location)-S.Centre);
                    return FinalSpin^Arm(Key,Body,Piece);
                };
                const V PriorMotion=Pair.Reverse?Prior2-Prior1:Prior1-Prior2;
                const V Relative=PriorMotion+RimVelocity(Entry.Key,Self,Part,Pair.Reverse?Prior2:Prior1,Spin)
                    -RimVelocity(Pair.Against,Victim,Other,Pair.Reverse?Prior1:Prior2,OtherSpin);
                const double Closing=FMath::Max(0.,-(Relative|Normal));
                if((Vehicle||Core||Panel)&&Walker) {
                    // The handoff subtracts the actual walk step once.
                    const V Incoming=(Pair.Reverse?Prior2:Prior1)+(Spin^(V(Point.Location)-Self->GetCenterOfMass()));
                    Approach=FMath::Clamp(-(Incoming|Normal),0.,MaxApproach);
                } else if(Landing) Approach=Closing;
                else if(Leverage||DeckLanding||Walker) Approach=FMath::Min(Closing,MaxApproach);
                // A loose panel wedged against retained masonry can carry
                // the same sustained load as one resting on pavement.
                const bool FixedBearing=Flexible&&!Supported&&!Launched&&!LooseGlass&&
                    ((Other&&Other->LoadBearing())||Buildings.Contains(Victim));
                if(Supported||LooseGlass||SpanImpact||FixedBearing) {
                    // A span can transmit the full storey's weight through a
                    // separating joint. Keep that reaction in Chaos. For new
                    // damage, preserve both a strike by the rotating tip and
                    // a centre impact whose rebound has already turned it.
                    // The event records pre-solve translation but only final spin.
                    const double ArrestSpeed=(SpanImpact||FixedBearing)?FMath::Max(Closing,-(PriorMotion|Normal)):Closing;
                    if(SpanImpact&&ArrestSpeed<=0.) continue;
                    Impulse=Impulse.GetClampedToMaxSize(ImpactBound(ArrestSpeed,Part->ContactMass,Tune.RubbleBounce));
                    if(!Launched&&Impulse.SizeSquared()<Minimum) continue;
                }
            }
            // A glancing catch on a rotating tube can tear the cloth
            // below the generic debris notification floor. Resting
            // weight and separating contacts spend no seam work.
            if(Fabric&&!Launched&&Size<=2500.*2500.&&.00005*FMath::Abs(Impulse|Normal)*Approach<=Tune.CanvasTear) continue;
            if(Flexible&&!Launched&&!Walker) {
                const double Stop=Impulse.Size()/FMath::Max(LooseGlass?.08:1.,double(Part->ContactMass));
                if(Stop<FMath::Min(Threshold,295.)&&FPart::ImpactWorkSpeed(Stop,Approach)<Part->Endurance()) continue;
            }
            // Resolve the instance only after all rejection tests pass.
            FHitResult Hit;
            Hit.bBlockingHit=true;
            Hit.Component=Victim;
            if(auto* Body=Scene->GetBodyInstanceFromProxyAndShape(Pair.Against,Pair.Shape)) Hit.Item=Body->InstanceBodyIndex;
            if(Pair.Shape>=0&&Pair.Shape<=MAX_uint8) Hit.ElementIndex=uint8(Pair.Shape);
            Hit.Location=Hit.ImpactPoint=Point.Location;
            Hit.Normal=Hit.ImpactNormal=Normal;
            Hit.PenetrationDepth=Point.PenetrationDepth;
            FContact& Report=Contacts.Add_GetRef({Self,Hit,Impulse,Approach});
            auto& Load=Report.Load;
            // Capture the cause with the solved pair. Another punch may
            // arrive before ProcessContacts consumes this step's reports.
            if(IntoWall&&!ThrownSide&&Core->Stun>0.f&&!Core->BluntDrive.IsZero()&&
               (Other?Other->Kind==FPart::Wall&&(Other->Masonry()||Other->Glazing()):Buildings.Contains(Victim))) {
                const double Paid=1.-FMath::SmoothStep(0.f,FCreature::ImpactDuration,Core->ContactLeft);
                Load.BluntSpeed=Paid*FMath::Max(.0,-(Core->BluntDrive|Normal));
                Load.BluntPaid=Paid;
                Load.BluntStrike=Core->BluntStrike;
            }
            Load.Shape=Pair.Reverse?Point.ShapeIndex2:Point.ShapeIndex1;
            Load.Against=Pair.Shape;
            if(Pair.Extra!=INDEX_NONE&&Size>0.&&!BrickJoints.IsEmpty()&&
                (BrickJoints.Contains(Self)||BrickJoints.Contains(Victim))) {
                // All arms share the same upper bound on the body's
                // arrest. Applying the clamp per point would spend it twice.
                const double Scale=FMath::Sqrt(Impulse.SizeSquared()/Size);
                auto KeepPoint=[&](const auto& Pulse,bool Flip) {
                    Load.Points.Add({Pulse.Location,NormalReaction(Pulse,Flip)*Scale,
                        Flip?Pulse.ShapeIndex2:Pulse.ShapeIndex1,Flip?Pulse.ShapeIndex1:Pulse.ShapeIndex2});
                };
                KeepPoint(Point,Pair.Reverse);
                for(int i=Pair.Extra;i!=INDEX_NONE;i=Extras[i].Next) {
                    bool Flip;
                    const int Index=Chaos::FEventManager::DecodeCollisionIndex(Extras[i].Encoded,Flip);
                    KeepPoint(Data[Index],Flip);
                }
            }
            // Only the feet already down when the underside hit can
            // brace that impulse. Posing may plant or lift one before
            // the next contact pass.
            if(Core&&Core->UsesPads()&&Normal.Z>=.51) {
                uint16 PadsDown=0;
                for(const auto& Leg:Core->Plants)
                    if(Leg.Index>=6&&Leg.Index<10) PadsDown|=1<<Leg.Index;
                Report.LandingPads=PadsDown;
                // Read the same solver step as the impulse. A moving or
                // yielding receiver can supply work of its own.
                const V FloorSpeed=Pair.Reverse?Point.Velocity1:Point.Velocity2;
                if(FloorSpeed.IsNearlyZero()&&!Victim->IsSimulatingPhysics()) {
                    const V Solved=Pair.Reverse?Point.Velocity2:Point.Velocity1;
                    const V Prior=Solved-V(Pair.Reverse?Point.DeltaVelocity2:Point.DeltaVelocity1);
                    if((Prior|Normal)<0.) Report.Descent={float(Prior.Z),float(Solved.Z),FVector2f(float(Prior.X),float(Prior.Y))};
                }
            }
        }
    }
    if(Stress) Cost.Collection+=FPlatformTime::Seconds()-Begin;
    if(Sample) for(int i=0;i<6;i++) {
        const auto& L=Loads[i];
        if(!L.Worst.IsEmpty()) UE_LOG(LogTemp,Display,TEXT("Stock depth %d %.2f cm %s"),Frame,L.Peak,*L.Worst);
        if(L.Bodies) UE_LOG(LogTemp,Display,TEXT("Stock contacts %d %s%d bodies %d still %d slow %d calls %d/%d goods %d steel %d fixed %d deep %d peak %.2f cm"),
            Frame,i<3?TEXT("stock"):TEXT("fold"),i%3,L.Bodies,L.Still,L.Slow,L.Calls,Total,L.Goods,L.Steel,L.Fixed,L.Deep,L.Peak);
    }
}
