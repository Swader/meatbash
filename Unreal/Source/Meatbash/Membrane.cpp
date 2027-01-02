#include "Simulation.h"
#include "SkinProbe.h"
#include "Engine/OverlapResult.h"
#include "Async/ParallelFor.h"

namespace {
// Advance against the separating plane of a convex hull. Recompute the
// plane at each crossing to follow bevels. A thin rail can lie entirely
// between the old and new points even if both endpoints are in free air.
V WebContact(const Chaos::FImplicitObject& Hull,const FBox& Bounds,V From,V To,double Margin)
{
    const V Travel=To-From;
    const V Mid=(From+To)*.5;
    if(Bounds.ComputeSquaredDistanceToPoint(Mid)>FMath::Square(Margin+.5*Travel.Size()))
        return V::ZeroVector;
    V At=From;
    for(int pass=0;pass<6;++pass) {
        Chaos::FVec3 Normal;
        const double Gap=Hull.PhiWithNormal(At,Normal)-Margin;
        const double Approach=(At-To)|Normal;
        if(Approach<=Gap) return V::ZeroVector;
        if(Gap<=.01) return V(Normal)*(Approach-Gap);
        At+=(To-At)*(Gap/Approach);
    }
    return V::ZeroVector;
}

// One broad-phase query for the entire sheet. Keep each bar of a railing
// and each signal wire separate even when they share an instanced mesh.
template<class Visitor>
void VisitWebBodies(const FCreature& G,UPrimitiveComponent* Skip,const FBox& Envelope,Visitor&& Visit,
    const FStreet* Forecast=nullptr,double Dt=0.)
{
    TArray<FOverlapResult> Surfaces;
    FCollisionQueryParams Query;
    Query.AddIgnoredComponent(G.Body);
    if(Skip) Query.AddIgnoredComponent(Skip);
    G.Body->GetWorld()->OverlapMultiByChannel(Surfaces,Envelope.GetCenter(),FQuat::Identity,
        ECC_Visibility,FCollisionShape::MakeBox(Envelope.GetExtent()),Query);
    // This force solve precedes Chaos. Use current velocity, including
    // the first step of a loose panel, rather than its last frame of travel.
    TArray<UPrimitiveComponent*,TInlineAllocator<8>> Entering;
    if(Forecast&&!Forecast->RigidReceivers.IsEmpty()) {
        const V Mid=Envelope.GetCenter();
        const double Radius=Envelope.GetExtent().Size();
        FPhysicsCommand::ExecuteRead(Forecast->World->GetPhysicsScene(),[&]() {
            for(const auto& Pair:Forecast->RigidReceivers) {
                auto* Piece=Pair.Key.Get();
                if(!Piece||Piece==G.Body||Piece==Skip||!Piece->IsRegistered()||
                   !Piece->IsPhysicsCollisionEnabled()||!Piece->IsQueryCollisionEnabled()||
                   Piece->GetCollisionResponseToChannel(ECC_Visibility)!=ECR_Block||
                   !Piece->BodyInstance.IsInstanceSimulatingPhysics()) continue;
                const auto& Actor=Piece->BodyInstance.GetPhysicsActor();
                V Shift=FPhysicsInterface::GetLinearVelocity_AssumesLocked(Actor)*Dt;
                const V Turn=FPhysicsInterface::GetAngularVelocity_AssumesLocked(Actor)*Dt;
                if(Shift.IsZero()&&Turn.IsZero()) continue;
                const FBox Box=FPhysicsInterface::GetBounds_AssumesLocked(Actor);
                // SweepWeb evaluates angular velocity at the old rib.
                // Its difference from motion at Mid is bounded by
                // |Turn| times the radius of the whole rib envelope.
                if(!Turn.IsZero()) Shift+=Turn^(Mid-FPhysicsInterface::GetComTransform_AssumesLocked(Actor).GetLocation());
                if(!Envelope.Intersect(Box+Box.ShiftBy(Shift).ExpandBy(Turn.Size()*Radius))) continue;
                if(!Surfaces.ContainsByPredicate([&](const FOverlapResult& H){return H.bBlockingHit&&H.GetComponent()==Piece;}))
                    Entering.Add(Piece);
            }
        });
    }
    for(const auto& Hit:Surfaces) {
        auto* Piece=Hit.GetComponent();
        if(!Hit.bBlockingHit||!Piece||!Piece->IsPhysicsCollisionEnabled()) continue;
        const int Slot=Hit.GetItemIndex();
        if(auto* Rigid=Piece->GetBodyInstance(NAME_None,true,Slot)) Visit(Piece,Slot,*Rigid);
    }
    for(auto* Piece:Entering) if(auto* Rigid=Piece->GetBodyInstance()) Visit(Piece,INDEX_NONE,*Rigid);
}

// The last section still contains the previous published vertices. Test
// those against the new drape, including movement of the trunk this tick.
// Use only stationary scenery here. A moving receiver needs its old pose.
void CheckWebTravel(FStreet& Street,const FProcMeshSection& Last,const V& Before,const TArray<V>& Current)
{
    const V Root=Street.Player.Pos();
    FBox Sweep(ForceInit);
    for(const auto& P:Last.ProcVertexBuffer) Sweep+=Before+P.Position;
    for(const V& P:Current) Sweep+=Root+P;
    double Across=0.,Along=0.,Stretch=0.,Separation=0.;
    const int Steps=FStreet::FWeb::Steps,Bank=FStreet::FWeb::Total/2;
    for(int k=0;k<Current.Num();++k) {
        const auto Joint=[&](int j,double& Reach) {
            const double Gap=V::Distance(Current[j],Current[k]);
            const double OldGap=V::Distance(Last.ProcVertexBuffer[j].Position,Last.ProcVertexBuffer[k].Position);
            Reach=FMath::Max(Reach,Gap);
            Stretch=FMath::Max(Stretch,Gap-OldGap);
        };
        if(k%Steps) Joint(k-1,Across);
        if(k%Bank>=Steps) Joint(k-Steps,Along);
        Separation=FMath::Max(Separation,V::Distance(Current[k],Last.ProcVertexBuffer[k].Position));
    }
    UE_LOG(LogTemp,Display,TEXT("Web travel %d span %.2f chord %.2f stretch %.2f travel %.2f"),
        Street.Frame-48,Across,Along,Stretch,Separation);
    const auto& Faces=Last.ProcIndexBuffer;
    TArray<V> From,To;
    int Candidates=0,Interiors=0;
    VisitWebBodies(Street.Player,Street.Held,Sweep,[&](UPrimitiveComponent* Surface,int Slot,FBodyInstance& Body) {
        if(Surface->IsSimulatingPhysics()) return;
        From.Reset(Current.Num());To.Reset(Current.Num());
        double Peak=.25,When=0.;
        int Face=INDEX_NONE;
        V Where=V::ZeroVector;
        VisitContactHulls(Body,[&](const auto& Hull,const FTransform& Basis,const FBox& Bounds) {
            if(!Sweep.TransformBy(Basis.Inverse()).Intersect(Bounds)) return;
            if(From.IsEmpty()) for(int k=0;k<Current.Num();++k) {
                From.Add(Basis.InverseTransformPosition(Before+Last.ProcVertexBuffer[k].Position));
                To.Add(Basis.InverseTransformPosition(Root+Current[k]));
            }
            for(int j=0;j<Faces.Num();j+=3) {
                const int A=Faces[j],B=Faces[j+1],C=Faces[j+2];
                FBox Patch(ForceInit);
                double Distance=0.;
                for(int k:{A,B,C}) {
                    Patch+=From[k]; Patch+=To[k];
                    Distance=FMath::Max(Distance,V::DistSquared(From[k],To[k]));
                }
                if(!Patch.Intersect(Bounds)) continue;
                // Reject the whole swept prism on one separating plane.
                // Remaining intervals are small enough that no material
                // point travels more than 2 mm between interior samples.
                Chaos::FVec3 Axis;
                const V Mid=Patch.GetCenter();
                const double Gap=Hull.PhiWithNormal(Mid,Axis);
                const double Level=(Mid|Axis)-Gap;
                bool Outside=true;
                for(int k:{A,B,C}) if(FMath::Min(From[k]|Axis,To[k]|Axis)<Level-Peak) Outside=false;
                if(Outside) continue;
                ++Candidates;
                const int Steps=FMath::Max(2,FMath::CeilToInt(FMath::Sqrt(Distance)*5.));
                for(int i=1;i<Steps;++i) {
                    const double At=double(i)/Steps;
                    auto Vertex=[&](int k) {return FMath::Lerp(From[k],To[k],At);};
                    const V P=Vertex(A),Q=Vertex(B),R=Vertex(C);
                    if(!Bounds.Intersect(FBox(P.ComponentMin(Q).ComponentMin(R),P.ComponentMax(Q).ComponentMax(R)))) continue;
                    ++Interiors;
                    V Point=V::ZeroVector;
                    const double Depth=ProbeTriangle(Hull,P,Q,R,Point);
                    if(Depth<=Peak) continue;
                    Peak=Depth;When=At;Face=j/3;Where=Basis.TransformPosition(Point);
                }
            }
        });
        if(Face!=INDEX_NONE) {
            const auto* Static=Cast<Mesh>(Surface);
            for(int k=0;k<3;++k) {
                const int n=Faces[Face*3+k];
                UE_LOG(LogTemp,Display,TEXT("Web path %d point %d from %s to %s"),
                    Street.Frame-48,n,*(Before+Last.ProcVertexBuffer[n].Position).ToCompactString(),*(Root+Current[n]).ToCompactString());
            }
            UE_LOG(LogTemp,Display,TEXT("Web transit %d depth %.3f phase %.4f face %d object %s %s slot %d at %s"),
                Street.Frame-48,Peak,When,Face,Static?*GetNameSafe(Static->GetStaticMesh()):TEXT("solid"),
                *GetNameSafe(Surface),Slot,*Where.ToCompactString());
        }
    });
    UE_LOG(LogTemp,Display,TEXT("Web sweep %d faces %d candidates %d samples %d"),
        Street.Frame-48,Faces.Num()/3,Candidates,Interiors);
}

// Moment of inertia about the loaded axis including the deployed
// tissue. Both a rail strike and uneven lift act on this same mass.
double SailMoment(const FStreet& Street,V Axis,double TissueKg)
{
    const auto& G=Street.Player;
    double Spread=0.;
    for(const V& Node:Street.Web.Point) Spread+=(Node^Axis).SizeSquared();
    return Street.Tune.SpinInertia*((G.PhysicalMass()-TissueKg)*FMath::Square(G.FreeRadius())+
        TissueKg*Spread/FStreet::FWeb::Total);
}

// The same strip of membrane carries tension and catches air.
double RibInterval(double Radius) { return Radius*FStreet::FWeb::RibLength/(FStreet::FWeb::Steps-1); }
double RowInterval(double Radius) { return Radius*8.4/(FStreet::FWeb::Ribs-1); }

}

// Cast every moving rib node relative to the receiver. Resolve before
// measuring projected area so a crushed bank stops supporting the trunk.
void SweepWeb(FStreet& Street,const V* Previous,double Dt)
{
    if(Dt<=0.) return;
    auto& G=Street.Player;
    auto& Cloth=Street.Web;
    constexpr int Total=FStreet::FWeb::Total,Steps=FStreet::FWeb::Steps,Bank=Total/2;
    const V Root=G.Pos(),Velocity=G.Body->GetPhysicsLinearVelocity();
    const double Thickness=FMath::Clamp(.046*G.Radius(),.65,7.);
    const double TissueKg=.12*G.PhysicalMass()*Cloth.Opening;
    // The free edge sticks under pressure, then slips along wet steel.
    const double Friction=Street.Tune.SailGrip*(1.-.39*FMath::Clamp(Street.Wet*Street.Tune.WetSlip,0.f,1.f));
    FBox Envelope(ForceInit);
    for(int k=0;k<Total;++k) {
        Envelope+=Root+Previous[k];
        Envelope+=Root+Velocity*Dt+Cloth.Point[k];
    }
    V Transferred=V::ZeroVector,AngularImpulse=V::ZeroVector;
    double Arrest[2]{};
    double Sticking[2]{};
    const V PredictedRoot=Root+Velocity*Dt;
    TMap<int,FSkinPlane> Barriers;
    // The wrist draws the fingers in after the last contact solve.
    // Keep that extra stroke tangent to every loaded face, including
    // one caught between the nodes or on a moving receiver.
    const V Inward[2]={Up^G.Facing,G.Facing^Up};
    struct FDraw {
        FSkinPlanes Seats;
        V Direction;
    };
    TMap<int,FDraw> Guides;
    int StaticShapes=0;
    bool Refine=false;
    // Once a panel pays out all its slack, the heaviest snag arrests
    // the trunk through the shoulder. Count that body momentum once,
    // even when a wire contacts both faces and several adjacent ribs.
    int CatchSlot=INDEX_NONE;
    UPrimitiveComponent* CatchBody=nullptr;
    V CatchLoad=V::ZeroVector,CatchLever=V::ZeroVector;
    const double RibLimit=RibInterval(G.Radius()),RowLimit=RowInterval(G.Radius());
    auto Resolve=[&](UPrimitiveComponent* Surface,int Slot,FBodyInstance& Body) {
        const bool Mobile=Surface->IsSimulatingPhysics();
        if(Refine&&Mobile) return;
        V Receiver=Mobile?Surface->GetPhysicsLinearVelocity():V::ZeroVector;
        // A live cable can yield before its supports tear. The mode
        // weight maps local force to the span and motion back to the
        // same point, so inverse mass contains its square.
        V SpanAxis=V::ZeroVector;
        double LineMobility=0.;
        if(const auto* Id=Street.SignalParts.Find({Surface,Slot})) {
            const auto& Pole=Street.Crossings[*Id];
            const int Segment=Pole.CableIndex(Surface,Slot);
            if(Segment!=INDEX_NONE) {
                SpanAxis=Pole.Outward;
                LineMobility=Pole.CableMobility(Segment,Receiver,Dt);
            }
        }
        const V Spin=Mobile?Surface->GetPhysicsAngularVelocityInRadians():V::ZeroVector;
        const auto Axes=Mobile?Body.GetMassSpaceToWorldSpace():FTransform::Identity;
        const V Inertia=Mobile?Body.GetBodyInertiaTensor().ComponentMax(V(.001)):V::OneVector;
        const double InvMass=Mobile?1./FMath::Max(.001f,Surface->GetMass()):0.;
        int Hits[2]{};
        V Impulse=V::ZeroVector,Torque=V::ZeroVector;
        double ShearImpulse=0.,GripDistance=0.;
        // Transform the moving net once per rigid body. Each convex
        // shape of a tree or ladder then sees the same corrected nodes.
        V From[Total],To[Total];
        bool Sampled=false;
        V PeakImpulse=V::ZeroVector,PeakPoint=V::ZeroVector;
        VisitContactHulls(Body,[&](const Chaos::FImplicitObject& Hull,const FTransform& Basis,const FBox& Bounds) {
            if(!Mobile) ++StaticShapes;
            if(!Sampled) {
                for(int k=0;k<Total;++k) {
                    const V Arm=Root+Previous[k]-Axes.GetLocation();
                    const V Relative=Velocity-Receiver-(Spin^Arm);
                    From[k]=Basis.InverseTransformPosition(Root+Previous[k]);
                    To[k]=Basis.InverseTransformPosition(Root+Cloth.Point[k]+Relative*Dt);
                }
                Sampled=true;
            }
            V Load=V::ZeroVector,Centre=V::ZeroVector;
            double Weight=0.;
            auto Press=[&](int a,int b,int c,double U,double W,const V& Correction) {
                if(Correction.IsNearlyZero(.0001)) return;
                // Distribute one impact by its barycentric weights. The
                // loaded point moves once, even in the middle of a panel.
                const double A=1.-U-W,Scale=1./(A*A+U*U+W*W);
                const V Shift=Basis.TransformVectorNoScale(Correction);
                const V Normal=Shift.GetSafeNormal();
                ++Hits[b/Bank];
                const V At=Basis.TransformPosition(To[a]*A+To[b]*U+To[c]*W+Correction)-Normal*Thickness;
                const V Arm=At-Axes.GetLocation();
                const V Relative=Velocity-Receiver-(Spin^Arm)+Cloth.Speed[a]*A+Cloth.Speed[b]*U+Cloth.Speed[c]*W;
                const double Stop=FMath::Max(.0,-(Relative|Normal));
                // Remove only tangential travel after first touch. Limiting
                // the correction by normal pressure lets a glancing wing
                // part from the rail, while a folded edge draws taut.
                const V Travel=Basis.TransformVectorNoScale((To[a]-From[a])*A+(To[b]-From[b])*U+(To[c]-From[c])*W);
                const double Depth=Shift.Size();
                const double FractionHeld=Depth/FMath::Max(Depth,-(Travel|Normal));
                const V Stuck=(V::VectorPlaneProject(Travel,Normal)*FractionHeld).GetClampedToMaxSize(Friction*Depth);
                const V Shear=V::VectorPlaneProject(Relative,Normal).GetClampedToMaxSize(Friction*Stop);
                const V Braking=Normal*Stop-Shear;
                GripDistance=FMath::Max(GripDistance,Stuck.Size());
                // A fibre can close unevenly. Do not rewind a slow end
                // past its start while its neighbour is still closing.
                // Share the remaining normal stop among the moving ends.
                // Only an overlap at entry needs additional separation.
                V Rebalance=V::ZeroVector;
                const double ClosingDepth=FMath::Clamp(-(Travel|Normal),.0,Depth);
                if(a!=b&&ClosingDepth>0.) {
                    const V AxisInBody=Basis.InverseTransformVectorNoScale(Normal);
                    const V Incoming=V((From[a]-To[a])|AxisInBody,(From[b]-To[b])|AxisInBody,
                        (From[c]-To[c])|AxisInBody).ComponentMax(V::ZeroVector);
                    const V Weights(A,U,W),Even=Weights*(ClosingDepth*Scale);
                    V Active=Weights,Paid=Even;
                    for(int pass=0;pass<3;++pass) {
                        double Left=0.;
                        for(int q=0;q<3;++q) if(Active[q]>0.&&Paid[q]>Incoming[q]) {
                            Left+=Active[q]*(Paid[q]-Incoming[q]);
                            Paid[q]=Incoming[q];
                            Active[q]=0.;
                        }
                        if(Left<=0.) break;
                        const double Spare=Active.SizeSquared();
                        if(Spare<=0.) {Paid+=Weights*(Left*Scale);break;}
                        Paid+=Active*(Left/Spare);
                    }
                    Rebalance=Paid-Even;
                }
                auto Apply=[&](int k,double Fraction,double NormalShift) {
                    if(k%Steps) {
                        auto& Guide=Guides.FindOrAdd(k);
                        if(Guide.Seats.IsEmpty()) Guide.Direction=Inward[k/Bank];
                        HoldSkinPoint(Guide.Seats,V::ZeroVector,Guide.Direction,Normal,0.);
                    }
                    V Delta=(Shift-Stuck)*(Fraction*Scale)+Normal*NormalShift;
                    V Change=Braking*(Fraction*Scale);
                    if(const auto* First=Barriers.Find(k)) {
                        const V Travel=Cloth.Point[k]+Velocity*Dt-Previous[k];
                        Delta+=First->Restore(Cloth.Point[k]+Delta,Normal,First->Height,Travel.SizeSquared()+Delta.SizeSquared());
                        // A fixed corner arrests both incoming normal
                        // components. Preserve motion along its edge.
                        if(!Mobile) {
                            const V Speed=Velocity+Cloth.Speed[k];
                            const V Reaction=First->Restore(Speed+Change,Normal,0.,Speed.SizeSquared());
                            Change+=Reaction;
                            const V Extra=Reaction*(TissueKg/Total);
                            Transferred+=Extra;
                            AngularImpulse+=(Cloth.Point[k]+Delta)^Extra;
                        }
                    }
                    To[k]+=Basis.InverseTransformVectorNoScale(Delta);
                    Cloth.Point[k]+=Delta;
                    Cloth.Speed[k]+=Change;
                };
                if(A>0.) Apply(a,A,Rebalance.X);
                if(U>0.) Apply(b,U,Rebalance.Y);
                if(W>0.) Apply(c,W,Rebalance.Z);
                // The tight rib supplies the pull. The surface it caught
                // supplies the lever for both effective mass and torque.
                // Measure both after seating the whole triangle, so the
                // result does not depend on which vertex moved first.
                const V Offset=Cloth.Point[a]*A+Cloth.Point[b]*U+Cloth.Point[c]*W-Normal*Thickness;
                const double Closing=(Receiver-Velocity)|Normal;
                if(!Mobile&&Closing>0.) {
                    double Draw=0.;
                    auto Tension=[&](int k) {
                        if(!(k%Steps)) return;
                        // A fold pressed back against a wall is in
                        // compression. It cannot suspend the animal
                        // unless the loaded rib passes its root.
                        const V Spoke=Cloth.Point[k]-Cloth.Point[k-k%Steps];
                        const double Outward=Spoke|Normal;
                        const double Available=RibLimit*(k%Steps);
                        if(Outward<=0.||Spoke.SizeSquared()<=Available*Available) return;
                        // The anchored end can transmit only a pull.
                        // A neighbour on the same side of the contact
                        // or a slack fold cannot lift the shoulder.
                        double TakeUp=0.;
                        auto Join=[&](int Other,double Limit) {
                            const V Edge=Cloth.Point[k]-Cloth.Point[Other];
                            const double Along=Edge|Normal;
                            if(Along<=0.||Edge.SizeSquared()<=Limit*Limit) return;
                            TakeUp=FMath::Max(TakeUp,Along*(1.-Limit/Edge.Size()));
                        };
                        Join(k-1,RibLimit);
                        if(k%Steps+1<Steps) Join(k+1,RibLimit);
                        if(k%Bank>=Steps) Join(k-Steps,RowLimit);
                        if(k%Bank+Steps<Bank) Join(k+Steps,RowLimit);
                        // A single tight link can straighten its slack neighbours.
                        // Only the normal component of the remaining overdraw
                        // pulls the spine. The skin contact still carries tissue.
                        TakeUp=FMath::Min(TakeUp,Outward*(1.-Available/Spoke.Size()));
                        Draw=FMath::Max(Draw,TakeUp);
                    };
                    if(A>0.) Tension(a);
                    if(U>0.) Tension(b);
                    if(W>0.) Tension(c);
                    const double Speed=FMath::Min(Closing,Draw/Dt);
                    if(FMath::Square(G.PhysicalMass()*Speed)>CatchLoad.SizeSquared()) {
                        const V Lever=Offset^Normal;
                        const double LineYield=LineMobility*V::VectorPlaneProject(Normal,SpanAxis).SizeSquared();
                        const double WeightAtHand=1./(1./G.PhysicalMass()+LineYield+
                            Lever.SizeSquared()/SailMoment(Street,Lever.GetSafeNormal(),TissueKg));
                        const double Pull=WeightAtHand*Speed;
                        if(Pull*Pull>CatchLoad.SizeSquared()) {
                            CatchLoad=Normal*Pull;
                            CatchLever=Offset;
                            CatchBody=Surface;
                            CatchSlot=Slot;
                        }
                    }
                }
                if(!Mobile&&a==b) Barriers.Add(b,FSkinPlane{Normal,Cloth.Point[b]|Normal});
                if(!Stop) return;
                const V Direction=Braking.GetSafeNormal();
                const V Lever=Arm^Direction;
                const V Turn=Axes.InverseTransformVectorNoScale(Lever);
                const double Mobility=Mobile?InvMass+(Turn|(Turn/Inertia)):0.;
                const double Effective=Scale*TissueKg/(Total*(1.+TissueKg*Mobility));
                const double Share=Braking.Size()*Effective;
                Arrest[b/Bank]+=Stop*Effective;
                // The receiver already got its reaction. Only the part
                // of friction opposing the draw loads the returning rib.
                const V Radial=(At-PredictedRoot-Cloth.Point[b-b%Steps]).GetSafeNormal();
                Sticking[b/Bank]+=Effective*FMath::Max(0.,-(Shear|Radial));
                Load+=Braking*Effective;
                AngularImpulse+=Offset^(Braking*Effective);
                ShearImpulse+=Shear.Size()*Effective;
                Torque+=Lever*Share;
                Centre+=At*Share;
                Weight+=Share;
            };
            const FBox Region=Bounds.ExpandBy(Thickness);
            auto Fibre=[&](int a,int b) {
                FBox Swept(ForceInit);
                Swept+=From[a];Swept+=To[a];Swept+=From[b];Swept+=To[b];
                if(!Swept.Intersect(Region)) return;
                // A wire can cross the interior of a moving link between
                // two ticks, missing the nodes and both end-frame edges.
                // Keep neighbouring swept samples inside a common skin.
                // Use the entry side of the swept fibre itself. Casting
                // along a stationary link would otherwise pull one end
                // all the way back to a wire near the opposite end.
                const double Length=FMath::Max(V::Distance(From[a],From[b]),V::Distance(To[a],To[b]));
                const int Parts=FMath::CeilToInt(Length/(1.65*Thickness));
                for(int i=1;i<Parts;++i) {
                    const double U=double(i)/Parts;
                    Press(a,b,b,U,0.,WebContact(Hull,Bounds,FMath::Lerp(From[a],From[b],U),
                        FMath::Lerp(To[a],To[b],U),Thickness));
                }
            };
            // A severed wire can enter through a panel without crossing
            // any rib. Sweep the interior on chords parallel to its long
            // edge. Use the skin radius to space the rows and columns.
            auto Panel=[&](int a,int b,int c) {
                FBox Swept(ForceInit);
                for(int n:{a,b,c}) {Swept+=From[n];Swept+=To[n];}
                if(!Swept.Intersect(Region)) return;
                auto Reach=[&](int p,int q) {
                    return FMath::Max(V::Distance(From[p],From[q]),V::Distance(To[p],To[q]));
                };
                if(Reach(a,b)>Reach(a,c)) Swap(b,c);
                if(Reach(a,b)>Reach(b,c)) Swap(a,c);
                if(Reach(a,c)<Reach(b,c)) Swap(a,b);
                const int Rows=FMath::CeilToInt(Reach(a,b)/Thickness);
                const double Span=Reach(a,c)/Thickness;
                for(int i=1;i<Rows;++i) {
                    const double U=double(i)/Rows;
                    const int Columns=FMath::CeilToInt((1.-U)*Span);
                    for(int j=1;j<Columns;++j) {
                        const double W=(1.-U)*j/Columns,A=1.-U-W;
                        Press(a,b,c,U,W,WebContact(Hull,Bounds,From[a]*A+From[b]*U+From[c]*W,
                            To[a]*A+To[b]*U+To[c]*W,Thickness));
                    }
                }
            };
            for(int k=0;k<Total;++k) {
                if(Refine&&!Barriers.Contains(k)) continue;
                Press(k,k,k,1.,0.,WebContact(Hull,Bounds,From[k],To[k],Thickness));
                if(Refine) continue;
                if(k%Steps) Fibre(k-1,k);
                if(k%Bank>=Steps) Fibre(k-Steps,k);
                if(k%Steps&&k%Bank>=Steps) {
                    Fibre(k-Steps-1,k);
                    Panel(k-Steps-1,k-Steps,k);
                    Panel(k-Steps-1,k-1,k);
                }
            }
            Impulse+=Load;
            // Do not combine loads on different branches into a blow
            // against a non-existent limb midway between them.
            if(Load.SizeSquared()>PeakImpulse.SizeSquared()) {
                PeakImpulse=Load;
                PeakPoint=Centre/Weight;
            }
        });
        if(!Hits[0]&&!Hits[1]) return;
        if(Street.ControlRun||Street.WingsRun)
            UE_LOG(LogTemp,Display,TEXT("Sail contact %d port %d starboard %d receiver %s slot %d kN %.3f shearNs %.2f heldCm %.2f"),
                Street.Frame-48,Hits[0],Hits[1],*GetNameSafe(Surface),Slot,Impulse.Size()*.00001/Dt,
                ShearImpulse*.01,GripDistance);
        if(Mobile) {
            Surface->AddForce(-Impulse/Dt);
            Surface->AddTorqueInRadians(-Torque/Dt);
        } else if(!PeakImpulse.IsZero()) {
            // The strongest contact can break a single fork. Its root
            // supports the rated load during the tear. Only the excess
            // can accelerate the newly released timber.
            double HeldFraction=0.;
            auto* Loose=Street.SnapFork(Surface,PeakPoint,-PeakImpulse/Dt,&HeldFraction);
            V FreeLoad=PeakImpulse*(1.-HeldFraction);
            if(!Loose&&Street.LoadCanopy(Surface,PeakPoint,Impulse.Z/Dt)) {
                Loose=Surface;
                FreeLoad=Impulse;
            }
            if(Loose) {
                if(auto* Released=Loose->GetBodyInstance()) {
                    const auto Pose=Released->GetMassSpaceToWorldSpace();
                    const V Arm=PeakPoint-Pose.GetLocation();
                    const V TorqueAxis=Pose.InverseTransformVectorNoScale(Arm^FreeLoad.GetSafeNormal());
                    const V Moment=Released->GetBodyInertiaTensor().ComponentMax(V(.001));
                    const double Mobility=1./FMath::Max(.001f,Loose->GetMass())+(TorqueAxis|(TorqueAxis/Moment));
                    const V Delivered=FreeLoad/(1.+TissueKg*Mobility);
                    Loose->AddForceAtLocation(-Delivered/Dt,PeakPoint);
                    Impulse+=Delivered-FreeLoad;
                    AngularImpulse+=(PeakPoint-PredictedRoot)^(Delivered-FreeLoad);
                }
            } else if(Street.PullWire(Surface,Slot,-Impulse/Dt)&&CatchBody==Surface&&CatchSlot==Slot) CatchBody=nullptr;
        }
        Transferred+=Impulse;
    };
    VisitWebBodies(G,Street.Held,Envelope.ExpandBy(Thickness),Resolve,&Street,Dt);
    // A vertex that first cleared one plane can be pressed back
    // through it by the second. Revisit only the seated nodes.
    if(StaticShapes>1&&!Barriers.IsEmpty()) {
        Refine=true;
        VisitWebBodies(G,Street.Held,Envelope.ExpandBy(Thickness),Resolve);
    }
    if(CatchBody) {
        const V Direction=CatchLoad.GetSafeNormal();
        const double More=CatchLoad.Size()-FMath::Max(.0,Transferred|Direction);
        if(More>0.) {
            const bool Parted=Street.PullWire(CatchBody,CatchSlot,-Direction*(More/Dt));
            const V Added=Direction*(Parted?FMath::Min(More,Street.Tune.CableLimit*100000.*Dt):More);
            Transferred+=Added;
            AngularImpulse+=CatchLever^Added;
            if(Street.ControlRun) UE_LOG(LogTemp,Display,TEXT("Sail catch %d on %s slot %d added %.2f Ns needed %.2f kN released %d"),
                Street.Frame-48,*GetNameSafe(CatchBody),CatchSlot,Added.Size()*.01,More*.00001/Dt,int(Parted));
        }
    }
    // A loaded leading edge pulls the outer fingers in at the wrist.
    // Spread the impulse across the bank, leaving the shoulder and
    // medial seam in place. The existing springs reopen it on release.
    for(int w=0;w<2;++w) if(Arrest[w]>0.&&TissueKg>0.) {
        const V Pull=Inward[w];
        const double Rate=FMath::Min(15.*G.Radius(),Arrest[w]/(.18*TissueKg));
        V Returning=V::ZeroVector;
        for(int k=w*Bank;k<(w+1)*Bank;++k) {
            const double Width=FMath::Max(.0,-(Cloth.Point[k]|Pull));
            const double Distal=FMath::SmoothStep(.0,.68,double(k%Steps)/(Steps-1));
            const double Draw=FMath::Min3(Rate*Distal,Width*.58/Dt,
                FMath::Max(.0,Rate*Distal-(Cloth.Speed[k]|Pull)));
            // Account once for the movement actually delivered. A
            // blocked finger cannot fire the body in the other direction.
            const auto* Guide=Guides.Find(k);
            const V Shift=(Guide?Guide->Direction:Pull)*Draw;
            Cloth.Point[k]+=Shift*Dt;
            Cloth.Speed[k]+=Shift;
            Returning+=Shift*(TissueKg/Total);
            AngularImpulse-=Cloth.Point[k]^(Shift*(TissueKg/Total));
        }
        Transferred-=Returning;
    }
    if(!Guides.IsEmpty()) {
        // A caught panel loads the adjacent ribs before they generate
        // lift. Keep both sides of each correction tangent to the faces
        // that arrested them. The root follows the shoulder.
        V Seat[Total];
        for(const auto& Pair:Guides) Seat[Pair.Key]=Cloth.Point[Pair.Key];
        for(int Iter=0;Iter<7;++Iter) {
            double MaxDraw=0.;
            auto Shift=[&](int k,V Delta) {
                const V Start=Cloth.Point[k];
                if(auto* Guide=Guides.Find(k)) {
                    V Stroke=Start+Delta-Seat[k];
                    FitSkinPlanes(Guide->Seats,V::ZeroVector,Stroke);
                    Delta=Seat[k]+Stroke-Start;
                }
                Cloth.Point[k]=Start+Delta;
                MaxDraw=FMath::Max(MaxDraw,Delta.SizeSquared());
            };
            auto Link=[&](int a,int b,double Limit) {
                const V D=Cloth.Point[b]-Cloth.Point[a];
                const double Length=D.Size();
                if(Length<=Limit) return;
                const V Pull=D*((Length-Limit)/Length);
                if(a%Steps) Shift(a,Pull*.5);
                Shift(b,a%Steps?-Pull*.5:-Pull);
            };
            for(int k=1;k<Total;++k) if(k%Steps) {
                Link(k-1,k,RibLimit);
                if(k%Bank>=Steps) Link(k-Steps,k,RowLimit);
            }
            if(MaxDraw<.0001) break;
        }
    }
    const double WeightStep=FMath::Max(1.e-6,TissueKg*Street.Tune.Gravity*Dt);
    for(int w=0;w<2;++w) Cloth.ReelLoad[w]=FMath::Min(1.,Sticking[w]/WeightStep);
    // A couple can remain even when opposing hits cancel translation.
    // Excite the existing shoulder and hip springs, without another
    // force on the core. Include the deployed tissue in axis inertia.
    if(!AngularImpulse.IsNearlyZero()) {
        const V Axis=AngularImpulse.GetSafeNormal();
        const double Moment=SailMoment(Street,Axis,TissueKg);
        const V TurnRate=AngularImpulse/Moment;
        G.TurnBody(TurnRate);
        if(Street.ControlRun||Street.WingsRun)
            UE_LOG(LogTemp,Display,TEXT("Sail reaction %d Ns %s Nms %s radPerS %s"),
                Street.Frame-48,*(Transferred*.01).ToCompactString(),*(AngularImpulse*.0001).ToCompactString(),
                *TurnRate.ToCompactString());
    }
    if(!Transferred.IsZero()) {
        G.Body->AddForce(Transferred/Dt);
        // Speeds are trunk-relative. Do not apply a second change to
        // every node when the trunk receives the contact momentum.
        const V Change=Transferred/G.PhysicalMass();
        for(auto& Speed:Cloth.Speed) Speed-=Change;
    }
}

namespace {
// A wire can lie between the corners of a panel, especially after the
// knuckles raise the sheet. The triangles on either side of the
// diagonal share both endpoints. Seat them on a common plane so
// they cannot wrap the same diagonal round opposite sides of a bar.
bool SeatPanel(const Chaos::FImplicitObject& Hull,const FBox& Bounds,V A,V B,V C,V Corner,FSkinPlane& Seat)
{
    const FBox Patch(A.ComponentMin(B).ComponentMin(C).ComponentMin(Corner),
        A.ComponentMax(B).ComponentMax(C).ComponentMax(Corner));
    if(!Patch.Intersect(Bounds)) return false;
    constexpr double SkinGap=.25;
    double Least=DBL_MAX;
    auto Sample=[&](V At,FSkinPlane& Plane) {
        Chaos::FVec3 Axis;
        const double Gap=Hull.PhiWithNormal(At,Axis);
        Plane={V(Axis),(At|Axis)+SkinGap-Gap};
        auto Work=[&](V P){return FMath::Square(FMath::Max(0.,Plane.Height-(P|Axis)));};
        const double Cost=Work(A)+Work(B)+Work(C)+Work(Corner);
        if(Cost<Least) {Least=Cost;Seat=Plane;}
        return Gap;
    };
    // Clip away the part already separated at each sample. The next
    // sample converges on a thin contact even at a glancing angle.
    TArray<V,TInlineAllocator<16>> Active{A,B,C},Rest;
    FSkinPlane Plane{};
    for(int pass=0;pass<10&&!Active.IsEmpty();++pass) {
        V At=V::ZeroVector;
        for(V P:Active) At+=P;
        At/=Active.Num();
        const double Gap=Sample(At,Plane);
        if(Least<1.e-8) return false;
        if(Gap<SkinGap) {
            // A sample deep inside a round cable can return either
            // normal. Also try seating against both faces of the sheet.
            const V Rise=((C-A)^(B-Corner)).GetSafeNormal()*Patch.GetExtent().Size();
            Sample(At+Rise,Plane);
            Sample(At-Rise,Plane);
            return Least>1.e-8;
        }
        Rest.Reset();
        V P=Active.Last();
        double D=(P|Plane.Normal)-Plane.Height;
        for(V Q:Active) {
            const double E=(Q|Plane.Normal)-Plane.Height;
            if((D<0.)!=(E<0.)) Rest.Add(P+(Q-P)*(D/(D-E)));
            if(E<0.) Rest.Add(Q);
            P=Q; D=E;
        }
        Swap(Active,Rest);
    }
    return false;
}

// Use the same contact hulls again after Chaos moves the trunk. Only the
// tissue outside the loaded ribs and the rise over a knuckle are new here.
// The spring solve already transferred the contact impulse.
void FitWebSkin(const FCreature& G,TArray<V>& SkinPoints,const FTransform& ToWorld,const FScan* Scan,
    FStreet::FWeb* Cloth=nullptr)
{
    // The scan walks contiguous bands around the body. Cull whole bands
    // before visiting individual vertices for each stem or railing bar.
    constexpr int Band=64;
    TArray<FBox,TInlineAllocator<520>> Patches;
    FBox Envelope(ForceInit);
    for(int first=0;first<SkinPoints.Num();first+=Band) {
        auto& Patch=Patches.Emplace_GetRef(ForceInit);
        const int End=FMath::Min(first+Band,SkinPoints.Num());
        for(int i=first;i<End;++i)
            if(!Scan||(Scan->P[i].Z>.91&&Scan->P[i].X<1.)) Patch+=SkinPoints[i];
        if(Patch.IsValid) Envelope+=Patch;
    }
    if(!Envelope.IsValid) return;
    const auto* Last=Cloth&&Cloth->Panels&&Cloth->Panels->IsVisible()?Cloth->Panels->GetProcMeshSection(0):nullptr;
    TArray<V> Prior;
    if(Last&&Last->ProcVertexBuffer.Num()==SkinPoints.Num()) {
        const V Offset=ToWorld.InverseTransformPosition(Cloth->Panels->GetComponentLocation());
        Prior.Reserve(SkinPoints.Num());
        for(const auto& P:Last->ProcVertexBuffer) {
            Prior.Add(Offset+P.Position);
            Envelope+=Prior.Last();
        }
    }
    // A rib may bear on several pieces at once. Keep all faces already
    // met by a node for this stroke. A new constraint cannot erase the
    // support of the previous one at a welded corner.
    TMap<int,FSkinPlanes> Contacts;
    bool ClearEnvelope=false;
    auto Fit=[&]() {
        bool Moved=false;
        ClearEnvelope=true;
        const FBox WorldBox=Envelope.TransformBy(ToWorld).ExpandBy(.25);
        VisitWebBodies(G,nullptr,WorldBox,[&](UPrimitiveComponent* Receiver,int,FBodyInstance& Body) {
            const bool Moving=Receiver->IsSimulatingPhysics();
            VisitContactHulls(Body,[&](const Chaos::FImplicitObject& Hull,const FTransform& Basis,const FBox& Bounds) {
                const FTransform Local=ToWorld.GetRelativeTransform(Basis);
                const FBox Region=Bounds.ExpandBy(.25).TransformBy(Basis.GetRelativeTransform(ToWorld));
                if(!Envelope.Intersect(Region)) return;
                ClearEnvelope=false;
                if(Cloth) {
                    constexpr int Steps=FStreet::FWeb::Steps,Bank=FStreet::FWeb::Total/2;
                    const FBox Expanded=Bounds.ExpandBy(.25);
                    // The shared edge between two panels cannot sit on
                    // opposite sides of the same wire. Take the support
                    // plane from the inside of the sheet, where the live
                    // ribs are attached. Test the actual triangles. A
                    // folded quad is not a single convex polygon.
                    Chaos::FVec3 Axis;
                    const V Origin=Local.GetTranslation();
                    const double Gap=Hull.PhiWithNormal(Origin,Axis);
                    const FSkinPlane Support{V(Axis),(Origin|Axis)+.25-Gap};
                    for(int k=Steps+1;k<SkinPoints.Num();++k) if(k%Steps&&k%Bank>=Steps) {
                        auto At=[&](int i) {return Local.TransformPosition(SkinPoints[i]);};
                        const int a=k-Steps-1,b=k-Steps,d=k-1;
                        auto Was=[&](int i) {return Local.TransformPosition(Prior[i]);};
                        for(int n:{b,d}) {
                            FSkinPlane Seat{};
                            const bool Sweep=!Moving&&!Prior.IsEmpty();
                            bool Caught=false;
                            if(Sweep) {
                                const V Start[]={Was(a),Was(n),Was(k)};
                                const V Finish[]={At(a),At(n),At(k)};
                                Caught=HoldSkinPatch(Hull,Bounds,Start,Finish,Seat);
                            }
                            if(!Caught) {
                                if(!SeatPanel(Hull,Expanded,At(a),At(n),At(k),At(n==b?d:b),Seat)) continue;
                                if(Gap>.25&&!Sweep) Seat=Support;
                            }
                            for(int i:{a,n,k}) {
                                const double Need=Seat.Height-(At(i)|Seat.Normal);
                                if(Need<=.0001) continue;
                                const V Normal=Local.InverseTransformVectorNoScale(Seat.Normal);
                                const int Node=i>=Bank&&!(i%Steps)?i-Bank:i;
                                V& P=SkinPoints[Node];
                                const V Old=P;
                                if(Caught) HoldSkinPoint(Contacts.FindOrAdd(Node),Prior[Node],P,Normal,Seat.Height-(Origin|Seat.Normal));
                                else P+=Normal*Need;
                                if(P.Equals(Old,.0001)) continue;
                                if(Caught) {
                                    const V Relative=Cloth->Speed[Node]+G.LastSpeed;
                                    Cloth->Speed[Node]-=Normal*FMath::Min(.0,Relative|Normal);
                                }
                                Cloth->Point[Node]=P;
                                Envelope+=P;
                                if(!(Node%Steps)) Cloth->Point[Node+Bank]=SkinPoints[Node+Bank]=P;
                                Moved=true;
                            }
                        }
                    }
                    return;
                }
                for(int j=0;j<Patches.Num();++j) {
                    auto& Patch=Patches[j];
                    if(!Patch.IsValid||!Patch.Intersect(Region)) continue;
                    const int End=FMath::Min((j+1)*Band,SkinPoints.Num());
                    for(int i=j*Band;i<End;++i) {
                        if(Scan&&(Scan->P[i].Z<=.91||Scan->P[i].X>=1.)) continue;
                        if(!Region.IsInsideOrOn(SkinPoints[i])) continue;
                        const V At=Local.TransformPosition(SkinPoints[i]);
                        if(Bounds.ComputeSquaredDistanceToPoint(At)>.25*.25) continue;
                        Chaos::FVec3 Normal;
                        const double Gap=Hull.PhiWithNormal(At,Normal);
                        if(Gap>=.25) continue;
                        SkinPoints[i]+=Local.InverseTransformVector(V(Normal)*(.25-Gap));
                        Patch+=SkinPoints[i];
                        Envelope+=SkinPoints[i];
                    }
                }
            });
        });
        return Moved;
    };
    // A leading-edge impact can leave a single corner pinned while the
    // shoulder sweeps past it. Spread the resulting tension along the
    // ribs and across the chords. Neither side of a joint can discard a
    // contact already carrying weight. A taut edge can still slide.
    auto TakeUp=[&]() {
        constexpr int Steps=FStreet::FWeb::Steps,Bank=FStreet::FWeb::Total/2;
        bool Taut=false;
        const double R=G.Radius();
        auto Join=[&](int a,int b,double Limit) {
            if(a>=Bank&&!(a%Steps)) a-=Bank;
            if(b>=Bank&&!(b%Steps)) b-=Bank;
            const V D=SkinPoints[b]-SkinPoints[a];
            const double Gap=D.Size();
            if(Gap<=Limit) return;
            if(Gap>Limit+.25) Taut=true;
            const V Pull=D*((Gap-Limit)/Gap);
            auto Shift=[&](int n,V Delta) {
                if(!(n%Steps)) return;
                V At=SkinPoints[n]+Delta;
                if(auto* Planes=Contacts.Find(n)) {
                    for(int i=0;i<3;++i) for(const auto& P:*Planes)
                        At+=P.Normal*FMath::Max(.0,P.Height-(At|P.Normal));
                }
                SkinPoints[n]=Cloth->Point[n]=At;
                Envelope+=At;
            };
            Shift(b,-Pull*(a%Steps?.57:1.));
            Shift(a,Pull*.43);
        };
        for(int k=1;k<SkinPoints.Num();++k) if(k%Steps) {
            Join(k-1,k,R*(4.4/(Steps-1)));
            if(k%Bank>=Steps) Join(k-Steps,k,R*(8.4/(FStreet::FWeb::Ribs-1)));
        }
        return Taut;
    };
    // A landing and its ladder are different bodies. Revisit both
    // after either moves the web, including any newly exposed bars.
    for(int Pass=0;Pass<(Prior.IsEmpty()?4:10);++Pass) {
        // Taking up the outer edge can stretch its inboard neighbour.
        // Settle that tension even when the last bar is clear. With
        // no receiver or seats, every shift stays between two points
        // inside the same empty envelope, so no new query is needed.
        const bool Taut=!Prior.IsEmpty()&&Pass<7&&TakeUp();
        if((!ClearEnvelope||!Contacts.IsEmpty())&&Fit()) continue;
        if(!Taut&&(Contacts.IsEmpty()||Pass>=7)) break;
    }
}
}

// The control net carries air pressure and inertia. On the quadruped
// there is no separate render surface. Stretch the actual mid-back,
// leaving the ventral side, limbs, and the striking socket in place.
void FStreet::FWeb::Spread(FCreature& G,const FScan& Scan) const
{
    const FTransform& Basis=G.Hide->GetComponentTransform();
    const V Root=G.Pos();
    const double Radius=G.Radius();
    const V Forward=G.Facing,Across=Up^Forward;
    const bool Tall=G.Form==3;
    // Share the offset direction at a rib. The four incident patches
    // can bend independently, but the sleeve cannot split at their edge.
    // Sum their unsigned areas separately so a fold cannot hide stretch.
    TArray<FVector4> Corners;
    Corners.Init(FVector4(0.,0.,0.,0.),Total);
    for(int k=0;k<Total;++k) {
        if(k%Steps==Steps-1||(k/Steps)%Ribs==Ribs-1) continue;
        const V Front=Point[k+1]-Point[k],Rear=Point[k+Steps+1]-Point[k+Steps];
        const V Inner=Point[k+Steps]-Point[k],Outer=Point[k+Steps+1]-Point[k+1];
        auto Share=[&](int At,V Cross) {
            Corners[At]+=FVector4(Cross,Cross.Size());
        };
        Share(k,Front^Inner);
        Share(k+1,Front^Outer);
        Share(k+Steps,Rear^Inner);
        Share(k+Steps+1,Rear^Outer);
    }
    for(int k=0;k<Total;++k) {
        const int i=(k/Steps)%Ribs,j=k%Steps;
        const int Count=(i&&i<Ribs-1?2:1)*(j&&j<Steps-1?2:1);
        Corners[k]=Corners[k]*(1./Count);
    }
    // The fold wraps around an already posed shoulder. Measure its
    // resting flank in material coordinates so a bank or a rising chest
    // cannot turn the return stroke into a pull through the body.
    const double SpineSeat=Basis.InverseTransformPosition(Root).Z;
    // The free sleeve may already be above the shoulder. Only the
    // resting back can support it. Follow the same loaded sockets as
    // the ribs, taking up any sink already present in the body pose.
    const double Sink=Basis.InverseTransformVector(Up*RibDrop).Z;
    struct FFoldPoint {
        int Id;
        double Flank,Top;
        void Seat(V& At,double Side,double Spine) const {
            if((At.Y-Flank)*Side<0.) At.Y=Flank;
            // A short rib can retract inside the shoulder. Slide the
            // sleeve over the tangent of its posed cross-section. The
            // free hem can drape down while it still has lateral draw.
            const double Height=Top-Spine;
            if(Height>0.&&At.Z<Top) {
                const double Draw=FMath::Max(0.,(At.Y-Flank)*Flank);
                if(Draw<Height*(Top-At.Z)) At.Z=Top-Draw/Height;
            }
        }
    };
    TArray<FFoldPoint> SleeveNodes;
    SleeveNodes.Reserve(Scan.P.Num()/4);
    for(int i=0;i<Scan.P.Num();++i)
        if(Scan.P[i].Z>.91&&Scan.P[i].X<1.)
            SleeveNodes.Add({i,G.Pose[i].Y,FMath::Min(G.Pose[i].Z,Scan.P[i].Z-Sink)});
    ParallelFor(TEXT("DorsalSail"),SleeveNodes.Num(),512,[&](int n) {
        const int i=SleeveNodes[n].Id;
        const V Bind=Scan.P[i];
        const double X=(Bind.X-.085)/(Tall?.57:.95);
        const double Y=Bind.Y/(Tall?.82:.7);
        // The free dorsal fold can recruit a broader strip of tissue.
        // Taper that draw to zero before the striking arm's sewn rim.
        const double Dorsal=1.-FMath::SmoothStep(.16,.69,Bind.X);
        const double Back=FMath::SmoothStep(.91,1.14+.04*Dorsal,Bind.Z)*
            (1.-FMath::SmoothStep(.52,1.,Bind.X));
        if(Back<=0.) return;
        // Interpolate the loaded chord and rib. The dorsal and ventral
        // folds share a ray but retain their depth and original UVs.
        // Unroll the upper hide along the rib and return along its
        // underside. Blending a stretched upper edge directly back
        // to the body filled the entire pocket with solid flesh.
        const double Aft=FMath::SmoothStep(.0,.63,-X);
        const double Fold=FMath::SmoothStep(.94-.02*Dorsal,1.34+.10*Dorsal,Bind.Z);
        // Roll the outer skin over the last rib. Clamping both
        // coordinates at the same corner collapsed a whole patch of
        // the scanned flank onto one point in a fast bank.
        auto Rim=[](double T) {
            const double D=FMath::Max(.0,T-.82);
            return FMath::Min(.82,T)+.18*(1.-FMath::Exp(-D/.18));
        };
        const double AcrossSpan=Rim(FMath::Abs(Y)*(1.+.09*Aft)*Fold);
        const double Chord=X<0.?Rim(.48-(.56+.067*Aft)*X):1.-Rim(.52+.54*X);
        // Return each lower fold to the same section of the spine.
        // Pulling all the lower skin toward the middle rib stretched
        // the underside across the pocket and hid the legs.
        const double Row=FMath::Lerp(.46,Chord,.78+.22*FMath::SmoothStep(.0,.42,AcrossSpan))*(Ribs-1);
        const double Span=AcrossSpan*(Steps-1);
        const int a=FMath::Min(int(Row),Ribs-2),b=FMath::Min(int(Span),Steps-2);
        const int k=(Y>0.?Ribs*Steps:0)+a*Steps+b;
        const V Loaded=FMath::Lerp(FMath::Lerp(Point[k],Point[k+1],Span-b),
            FMath::Lerp(Point[k+Steps],Point[k+Steps+1],Span-b),Row-a);
        V& P=G.Pose[i];
        const V Current=Basis.TransformPosition(P)-Root;
        const V Central=Forward*(Current|Forward)+Across*(Current|Across);
        const double PayOut=FMath::SmoothStep(.0,.55,AcrossSpan+.25*FMath::Max(.0,-X));
        const FVector4 FoldFrame=FMath::BiLerp(Corners[k],Corners[k+1],Corners[k+Steps],Corners[k+Steps+1],Span-b,Row-a);
        const V Panel(FoldFrame.X,FoldFrame.Y,FoldFrame.Z);
        const double AreaRatio=FoldFrame.W*(Steps-1)*(Ribs-1)/(Radius*Radius);
        // A stretched patch loses thickness normal to the loaded face.
        // Separating the folds vertically made every tilted edge blunt.
        const V Normal=(Y>0.?Panel:-Panel).GetSafeNormal(1.e-6,Up);
        // The two banks meet with one normal at the spine, including
        // the trailing root where the web already has aft tension.
        const double Turn=FMath::Lerp(PayOut,FMath::SmoothStep(.0,.43,AcrossSpan),Dorsal);
        const V Rise=FMath::Lerp(Up,Normal,Turn);
        const double Depth=FMath::Lerp(.41-.16*Dorsal,.088/(1.+.54*AreaRatio),PayOut);
        const double Relief=(Current.Z-.43*Radius)*Depth;
        const double ReachShare=.44+.56*PayOut;
        const V Goal=FMath::Lerp(Central,Flat(Loaded),ReachShare)+
            Up*(Loaded.Z*(.64+.32*PayOut)+Radius*(.081-.059*PayOut))+Rise*Relief;
        // The ribs already retract under spring load. The hide stays
        // wrapped around the loaded fingers until each one reaches
        // the flank. The short trailing edge gathers before the wrist.
        const double Drawn=FMath::Abs(Loaded|Across)/Radius;
        const double Windward=FMath::Clamp(Bank*FMath::Sign(Y),-.45,.45);
        const double Tuck=FMath::Lerp(.32,.68,Aft)-.16*Windward;
        // The banks share the spine, but the outer skin stays on its
        // own loaded finger until that finger has actually reeled in.
        const double Paid=FMath::Lerp(double(Opening),Extension[Y>0.?1:0],Turn);
        // The finger has already moved inward. Keep its sleeve on
        // the solved surface until the finger passes inside the flank.
        // Taper this at the spine where both sides share one root.
        const double Wrap=FMath::SmoothStep(.38,.93,Drawn);
        const double Deploy=FMath::Lerp(FMath::SmoothStep(.0,Tuck,Paid),1.,Turn*Wrap)*
            FMath::Lerp(1.,.86+.14*Wrap,1.-Paid);
        // The finger carries the full span. Its sleeve can slide back
        // over the shoulder as the rib and chord gather. Let that shear
        // come off through the whole stroke, with zero rate at full draw,
        // instead of unloading the entire crease at the flank.
        const double Shear=FMath::Min(Deploy,1.-FMath::Square(1.-Paid));
        const V Pull=Goal-Current;
        const V SpanPull=Across*(Pull|Across);
        // A post can keep a distal node well outside the flank after
        // the tendon has drawn its sleeve back along the rib. Only the
        // length still paid to this station can pull skin sideways.
        const double PaidLength=RibLength*Radius*Paid*AcrossSpan;
        V SpanDraw=SpanPull*Deploy;
        V Shift=(Pull-SpanPull)*Shear;
        // A sleeve sliding along a rib still rides up with the rib.
        if(Pull.Z>0.&&Loaded.Z>Current.Z)
            Shift.Z=FMath::Max(Shift.Z,FMath::Min(Pull.Z,Loaded.Z-Current.Z));
        // The finger can sweep aft as well as across the shoulder.
        // Count that run from its moving root. Common motion along
        // the spine takes no length out of the closing fold.
        const V RibRoot=FMath::Lerp(Point[k-b],Point[k-b+Steps],Row-a);
        const V Sweep=Forward*(((Loaded-RibRoot)|Forward)*ReachShare*Shear);
        SpanDraw+=Sweep;
        Shift-=Sweep;
        // Unfold the two runs over the crest. Their combined rise
        // and horizontal draw share one length. Preserve the bend angle.
        if(Shift.Z>0.) {
            const double DrawSquared=SpanDraw.SizeSquared()+4.*Shift.Z*Shift.Z;
            if(DrawSquared>PaidLength*PaidLength) {
                const double DrawRatio=PaidLength/FMath::Sqrt(DrawSquared);
                SpanDraw*=DrawRatio;
                Shift.Z*=DrawRatio;
            }
        } else {
            SpanDraw=SpanDraw.GetClampedToMaxSize(PaidLength);
            Shift.Z=FMath::Max(Shift.Z,-.5*PaidLength);
        }
        P+=Basis.InverseTransformVector((SpanDraw+Shift)*Back);
        SleeveNodes[n].Seat(P,Bind.Y,SpineSeat);
    });
    // Opening the ribs draws on the whole fold. A large change of
    // span over a short piece of flank cannot all be paid for by a
    // single triangle. Share its tension with adjacent material along
    // the sewn edges. Resolve the world contacts after this relaxation.
    const bool OpenSocket=G.Tendon->IsVisible();
    TArray<V> Next;
    Next.SetNumUninitialized(SleeveNodes.Num());
    // A snag can hold one bank back while the chest travels a full
    // rib interval. Keep sharing that load while an edge still owes
    // more than one such interval. Bound the work to two traversals
    // of a rib even if opposite sides remain pinned.
    const double Interval2=FMath::Square(Radius*RibLength/((Steps-1)*Basis.GetScale3D().X));
    for(int Pass=0;Pass<2*Steps;++Pass) {
        double Worst=0.,Overdraw2=0.;
        for(int n=0;n<SleeveNodes.Num();++n) {
            const int Id=SleeveNodes[n].Id;
            const V P=G.Pose[Id];
            V Sum=V::ZeroVector;
            double Weight=0.;
            for(int j=Scan.StretchOffset[Id];j<Scan.StretchOffset[Id+1];++j) {
                const auto& Link=Scan.StretchEdges[j];
                if(OpenSocket&&!Link.Open) continue;
                const V D=G.Pose[Link.Vertex]-P;
                const double Length2=D.SizeSquared();
                // Give a fold the span of a fully deployed rib. Very
                // short edges retain room for the original skin relief.
                const double Limit2=SpanLimit2(Link.RestSquared);
                if(Length2<=Limit2) continue;
                const double Excess=1.-FMath::Sqrt(Limit2/Length2);
                if(Pass>=5) Overdraw2=FMath::Max(Overdraw2,Length2*Excess*Excess);
                const double W=Excess*(OpenSocket?Link.Open:Link.Closed);
                Sum+=D*(Excess*W);
                Weight+=W;
            }
            const V Draw=Weight>0.?Sum*(.48/Weight):V::ZeroVector;
            Next[n]=P+Draw;
            SleeveNodes[n].Seat(Next[n],Scan.P[Id].Y,SpineSeat);
            Worst=FMath::Max(Worst,V::DistSquared(P,Next[n]));
        }
        if(Worst<1.e-6) break;
        // A shared UV boundary must receive the same correction on
        // both sides. Read every neighbour before moving any of them.
        for(int n=0;n<SleeveNodes.Num();++n) G.Pose[SleeveNodes[n].Id]=Next[n];
        if(Pass>=5&&Overdraw2<=Interval2) break;
    }
    FitWebSkin(G,G.Pose,Basis,&Scan);
}

V FStreet::WindAtStreet() const
{
    const V Gust(79*FMath::Sin(Time*.74),78*FMath::Cos(Time*.53),0.);
    const V Breeze=(V::RightVector*210.+Gust*Tune.GustScale)*(double(Tune.WindSpeed)/210.);
    return Breeze.RotateAngleAxis(Tune.WindYaw,Up);
}

// A continuous mantle with two banks of ribs. Each load point is pulled
// toward a rib, exchanges tension with its neighbours and catches air.
// Integrate relative to the mantle so a camera turn cannot launch a vertex.
void FStreet::Membrane(const FInputFrame& I,float Dt,bool OnGround,float CurlTime)
{
    auto& G=Player;
    const double R=G.Radius();
    const V Velocity=G.Body->GetPhysicsLinearVelocity();
    const bool Powered=Invasion.Learned(FInvasion::Flight)&&G.Energy>3;
    // A glide that touches down folds once. Powered flight may open the
    // web on the ground, but not from the same held input that landed;
    // leaving the ground again (a ledge) or a fresh press reopens it.
    if(!I.Glide||!OnGround) Web.HeldShut=false;
    if(!I.Glide) Web.AirOpened=false;
    else if(OnGround&&Web.AirOpened) {
        Web.HeldShut=true;Web.AirOpened=false;
        if(WingsRun) UE_LOG(LogTemp,Display,TEXT("Glide touchdown folds the web at %d"),Frame-48);
    }
    const bool Open=I.Glide&&!G.Preload&&G.Stun<=0&&G.Squeeze<=0&&
        G.Wading<.7&&(OnGround?Powered&&!Web.HeldShut:true);
    if(Open&&!OnGround) Web.AirOpened=true;
    if(!Open&&!Web.Opening) return;
    if(!G.UsesPads()) {
        if(!Web.Panels) {
            Web.Panels=Component<Skin>();
            Web.Panels->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        }
        if(Web.Panels->GetMaterial(0)!=G.Hide->GetMaterial(0))
            Web.Panels->SetMaterial(0,G.Hide->GetMaterial(0));
    }
    const bool Reset=Web.Opening==0;
    const V Forward=G.Facing;
    const V Right=Up^Forward;
    const V Relative=WindAtStreet()-Velocity;
    const double Crossflow=Relative.Size2D();
    const V IntoFlow=Dir(Relative);
    // Air density 1.225 kg/m³. Velocities and accelerations use cm/s.
    // Resolve the original pressure once along the sheet normal. This
    // trades glide speed for lift while dissipating air-relative energy.
    auto AirLoad=[&](double Slope) {
        const V Normal=(Up+IntoFlow*Slope).GetSafeNormal();
        const double Head=Relative|Normal;
        const double Load=.006125*Web.Area/G.PhysicalMass();
        return Normal*(Head*FMath::Abs(Head)*Load*1.83)+Flat(Relative)*Crossflow*Load*.18;
    };
    // The leg and dorsal tendons share the shoulder and hip. A loaded
    // pad takes up part of the closing stroke while the foot brakes.
    // Normalize by at least the body weight so a brushing toe cannot
    // hold the whole fold open, or a wall contact masquerade as a tread.
    const double Bend=Strand.Grip>0.?0.:G.BearingShare()*FMath::Clamp(G.LandingBend,.0,1.);
    double Bearing[2]{};
    Web.RibDrop=0.;
    if(!Open&&OnGround&&G.UsesPads()&&(G.LandingLoad>0.f||Bend>0.)&&!G.Preload) {
        for(const auto& Leg:G.Plants) if(Leg.Index>=6&&Leg.Index<10)
            Bearing[Leg.Index&1]+=Leg.NormalForce*FMath::Max(.0,Leg.Normal.Z);
        const double Support=FMath::Max(Bearing[0]+Bearing[1],double(G.Body->GetMass())*Tune.Gravity);
        // Only a loaded tread lowers the returning roots. The leg
        // spring can still be unwinding in flight. Crosswind below
        // can hold a rib open without compressing the shoulder.
        const double LoadedShare=(Bearing[0]+Bearing[1])/FMath::Max(1.,Support);
        Web.RibDrop=G.FreeRadius()*G.PadSink(G.PadSettle*Bend*LoadedShare);
        // The socket can still be bent under load after the impact
        // pulse fades. Both describe the same compression.
        // A planted shoulder still carries the returning torso while
        // the spring straightens. Convert its kinetic energy to the
        // equivalent spring stroke (k/m = omega squared). Only the
        // reel shares this work. Socket height follows displacement.
        double ReelBend=Bend;
        if(Bend>0.&&G.LandingRate<0.) {
            const double Motion=G.BearingShare()*G.LandingRate/FCreature::PadRecovery;
            ReelBend=FMath::Min(G.BearingShare(),FMath::Sqrt(Bend*Bend+Motion*Motion));
        }
        const double Brace=FMath::Max(ReelBend,FMath::SmoothStep(.0,.37,double(G.LandingLoad)))/FMath::Max(1.,Support);
        for(double& Reaction:Bearing) Reaction*=Brace;
    }
    // Air, collisions and tip inertia still run for the whole step.
    const float ReelDt=FMath::Max(0.f,Dt-CurlTime);
    constexpr double HoldShare=.33;
    // A planted shoulder must lift its share through a shorter lever
    // as the exposed rib winds in. The torso itself gives the tendon
    // a minimum turning radius. An unloaded wrist reels at full speed.
    const double Lever=FMath::Max(1./FWeb::RibLength,double(Web.Opening));
    // The loaded tendon slides over more of the shoulder as the rib
    // shortens. Use the tangent angle from the paid tip to the socket.
    // Only resistance on a bearing pad is amplified by the wrap.
    const double WrapAngle=FMath::Asin(1./(FWeb::RibLength*Lever));
    const double WrapGain=FMath::Exp(.61*WrapAngle);
    const double ReelDrag=(Bearing[0]+Bearing[1])*WrapGain;
    const float TakeUpRate=FWeb::ReelRate/(1.f+2.f*float(ReelDrag/Lever));
    const float BeforeReel=Web.Opening;
    Web.Opening=FMath::FInterpConstantTo(Web.Opening,Open?1.f:0.f,Open?Dt:ReelDt,Open?3.7f:TakeUpRate);
    if(!Open) {
        // A bank folded against a post can have slack while the other
        // is spread. The shared reel takes up that slack at full speed.
        // Spend the rest of the stroke against the last measured shear.
        // Include unused travel beyond the end stop so a held tip
        // can still finish the last fraction of its stroke.
        const double Free=double(BeforeReel)-TakeUpRate*ReelDt;
        for(int w=0;w<2;++w) {
            const double Taut=FMath::Min(double(BeforeReel),Web.Extension[w]);
            const double Load=Web.ReelLoad[w];
            if(Taut>Free&&Load>0.)
                Web.Opening=FMath::Max(Web.Opening,float(Free+(Taut-Free)*Load/(1.+Load)));
        }
    }
    // A landing can leave one rib paid out farther than the shared
    // opening. Losing its tread does not wind that length in for free.
    // Keep room for the returning rib, using only the hold available
    // throughout this step. The hold curve is concave in opening.
    const double ReelBudget=FWeb::ReelRate*ReelDt;
    if(!Open) {
        // Split the fraction of free speed lost to the loaded sockets.
        // Their shares sum to 1 - TakeUpRate/ReelRate. Wind acts on
        // the exposed sheet after the tendon turns over the shoulder.
        const double RibShare=2.*WrapGain/(Lever+2.*ReelDrag);
        for(double& Reaction:Bearing) Reaction*=RibShare;
        // The wrist already supports the weight of the exposed sheet.
        // A breeze below that preload bends the fabric but cannot stall
        // the tendon. Stronger crossflow spends the remaining slack on
        // the downwind side. Apply the drag to the body only once.
        const double Pull=AirLoad(0.).GetClampedToMaxSize(2900.)|Right;
        const double WebWeight=.12*BeforeReel*Tune.Gravity;
        if(FMath::Abs(Pull)>WebWeight) {
            double& Loaded=Bearing[Pull>0.?1:0];
            Loaded+=(1.-Loaded)*(1.-WebWeight/FMath::Abs(Pull));
        }
        const double HoldRoom=HoldShare*FMath::Min(BeforeReel*(1.-BeforeReel),Web.Opening*(1.-Web.Opening));
        for(int w=0;w<2;++w) {
            const double Remaining=Web.Extension[w]-ReelBudget-Bearing[w]*HoldRoom;
            Web.Opening=FMath::Clamp(float(Remaining),Web.Opening,BeforeReel);
        }
    }
    if(Web.Panels&&(Reset||!Web.Opening||G.UsesPads())) Web.Panels->SetVisibility(false);
    if(!Web.Opening) {Web.Area=0;return;}
    // Sweep the finger tips at a steady rate. Aerodynamic lift
    // already falls with projected area as the fingers close.
    const double OpenArea=Web.Opening;
    const double Catch=FMath::Clamp(Relative.Z/650.,-.81,1.31);
    // The tips roll over the shoulder under muscle tension. The
    // pocket between them can only stay inflated under ram pressure.
    const double ArchLoad=FMath::Square(FMath::Clamp(Catch,.0,1.));
    // Reach for a landing only when the projected tread finds a real
    // support. A wall alongside the descent cannot trigger a flare.
    // The feet use a shorter cast for the final load transfer.
    double Flare=0.;
    if(Open&&!Powered&&!OnGround&&Relative.Z>0.&&Crossflow>0.) {
        constexpr double Horizon=.55;
        const V Sole=G.Pos()-Up*(.76*R);
        const FHitResult Floor=Trace(Sole,Sole+Velocity*Horizon,.24*R,G.Body);
        auto* Support=Floor.GetComponent();
        if(Floor.IsValidBlockingHit()&&Floor.ImpactNormal.Z>.55&&Support&&Support->IsPhysicsCollisionEnabled()) {
            V Approach=-Velocity;
            if(Support->IsSimulatingPhysics())
                Approach+=Support->GetPhysicsLinearVelocityAtPoint(Floor.ImpactPoint);
            const double Closing=Approach|Floor.ImpactNormal;
            if(Closing>0.) {
                const double Gap=(Sole-Floor.Location)|Floor.ImpactNormal;
                Flare=OpenArea*(1.-FMath::SmoothStep(.37,1.,Gap/(Closing*Horizon)));
            }
        }
    }
    // Pitch into the relative flow. Maximising vertical pressure gives
    // U*t^2 + 3*W*t = 2*U, with t the slope, U crossflow and W descent.
    // The shoulder limits the sweep. The net below determines how much
    // pitch the fingers actually achieve after inertia and contact.
    const double Tilt=Flare>0.?Flare*FMath::Min(.43,4.*Crossflow/
        (3.*Relative.Z+FMath::Sqrt(9.*FMath::Square(Relative.Z)+8.*FMath::Square(Crossflow)))):0.;
    const double Bank=(1.-Flare)*FMath::Clamp((Relative|Right)*.00054,-.48,.48);
    const double Phase=Time*12.3;
    Web.Stroke=Powered?OpenArea*FMath::Sin(Phase):0.;
    Web.Bank=OpenArea*Bank;
    // The points move relative to the falling body. Both share
    // gravity. Only the deceleration of the trunk leaves a load
    // on the trailing tissue, until the feet take the weight.
    const double Braking=AirLoad(Tilt).Z;
    const double Weight=OnGround||Powered?Tune.Gravity:FMath::Clamp(Braking,-2900.,2900.);
    constexpr int Ribs=FWeb::Ribs,Steps=FWeb::Steps;
    V Previous[FWeb::Total];
    // Draw the roots of the long fingers with the solved limb
    // displacements. A missing ankle cannot pull its side of the web.
    V Draw[4]{V::ZeroVector,V::ZeroVector,V::ZeroVector,V::ZeroVector};
    if(G.UsesPads()) {
        const auto& Data=LoadScan(G.Anatomy)[0];
        const auto& SkinFrame=G.Hide->GetComponentTransform();
        for(int i=0;i<4;++i) {
            if(G.Severed&(1<<i)) continue;
            const V Home=Data.Pads[i];
            const V Joint=G.Pads[i].Joint.TransformPositionNoScale(Home);
            Draw[i]=SkinFrame.TransformVector(Joint-Home).GetClampedToMaxSize(.64*R);
        }
    }
    // The deployed membrane replaces the back's surface. Carry the
    // same landing pitch and twist through the two rows of sockets.
    // The fingers respond through their own inertia and spring loads.
    const FQuat RibPitch(Right,G.PadPitch*Bend*G.LandingMoment);
    const V Sternum=-Up*(.19*R);
    Web.Area=0.;
    for(int w=0;w<2;w++) {
        const int Side=w?1:-1;
        // A folded Strider carries the shin outside the shoulder.
        // Leave the distal finger clear of that wider bank. The same
        // reach sets the obstacle probe and the retraction time.
        const double Span=G.Form==1?2.36:G.Form==2?2.72:2.08;
        const V Lateral=Right*Side;
        // Carry the shoulders, fingers and trailing edge through one
        // stroke of travel. Their positions stay in the animal's frame
        // even while it drifts sideways or flies backwards. Check the
        // space behind as well until the long trailing digits clear it.
        const double Limit=Span+.46;
        double ReachLimit=Limit;
        // The gliding fingers draw in at twelve radii per second.
        // Look one return stroke down their flight path. A rail can
        // run parallel to that path and pass through the middle of
        // the bank without ever touching the outer finger.
        // A moving bank can reach a post before the top of a jump.
        // Within the probe radius, opening in place is a pressure
        // contact. A moving panel must still take the rib reaction.
        const double Horizon=Span/12.;
        const double Margin=.23*R;
        const bool CrossingLip=!OnGround&&Velocity.SizeSquared2D()*Horizon*Horizon>Margin*Margin;
        if(G.UsesPads()&&Open&&OpenArea>.18&&(Velocity.Z<0.||CrossingLip)) {
            const V Fall=Velocity*Horizon-Up*(.5*Tune.Gravity*Horizon*Horizon);
            const auto ReachProbe=FCollisionShape::MakeCapsule(Margin,.5*Fall.Size()+Margin);
            const FQuat Axis=FQuat::FindBetweenNormals(Up,-Fall.GetSafeNormal());
            FCollisionQueryParams Feel;
            Feel.AddIgnoredComponent(G.Body);
            if(Held) Feel.AddIgnoredComponent(Held);
            for(int j=-3;j<=3;++j) {
                const V From=G.Pos()+Fall*.5+Forward*(.42*R*j);
                FHitResult Hit;
                World->SweepSingleByChannel(Hit,From,From+Lateral*(ReachLimit*R),Axis,
                    ECC_Visibility,ReachProbe,Feel);
                // The distal cap can already overlap a landing. Sweep
                // the part of the flight path above that plane once more
                // so the deck cannot hide an upright in the wrist's way.
                if(Hit.bStartPenetrating&&Hit.Normal.Z>.55) {
                    const double IntoDeck=-(Fall|Hit.Normal);
                    const double Buried=Hit.PenetrationDepth+.15;
                    if(IntoDeck>Buried) {
                        const V ShortFall=Fall*(1.-Buried/IntoDeck);
                        const V HighFrom=From+.5*(ShortFall-Fall);
                        const auto AboveDeck=FCollisionShape::MakeCapsule(Margin,.5*ShortFall.Size()+Margin);
                        World->SweepSingleByChannel(Hit,HighFrom,HighFrom+Lateral*(ReachLimit*R),Axis,
                            ECC_Visibility,AboveDeck,Feel);
                    }
                }
                // Only a clear inboard lane admits a return stroke.
                // A broad landing under both wrists retains its flare.
                if(!Hit.IsValidBlockingHit()||(Hit.ImpactNormal|Lateral)>-.25) continue;
                ReachLimit=FMath::Max(.46,Hit.Distance/R);
                if(ReachLimit<=.46) break;
            }
        }
        if(!G.UsesPads()&&Open&&OpenArea>.18) {
            const V Run=Flat(Velocity*.155).GetClampedToMaxSize(3.1*R);
            FCollisionQueryParams Feel;
            Feel.AddIgnoredComponent(G.Body);
            if(Held) Feel.AddIgnoredComponent(Held);
            const auto ReachProbe=FCollisionShape::MakeCapsule(.31*R,1.34*R);
            for(double Width=.83;Width<Limit+.2;Width+=.49) {
                const double Reach=FMath::Min(Width,Limit);
                // The long fingers fan out of the shoulder. The shorter
                // ribs above the haunch cannot touch the outer corner.
                const double Tail=FMath::Lerp(-1.38,-.16,FMath::SmoothStep(.95,Limit,Reach));
                for(int j=0;j<=4;++j) {
                    const double X=FMath::Lerp(Tail,1.04,double(j)*.25);
                    const V Probe=G.Pos()+R*(Forward*X+Lateral*Reach+Up*.86);
                    FHitResult Hit;
                    World->SweepSingleByChannel(Hit,Probe-Run*.6,Probe+Run,FQuat::Identity,
                        ECC_Visibility,ReachProbe,Feel);
                    if(!Hit.bBlockingHit||FMath::Abs(Hit.ImpactNormal.Z)>.9) continue;
                    ReachLimit=FMath::Max(.72,Reach-.24);
                    break;
                }
                if(ReachLimit<Limit) break;
            }
        }
        // Drive the finger muscles from their own stroke, independent
        // of the wind. A strong crosswind can keep a relaxed bank
        // folded indefinitely if its sag is used as the next target.
        double& Stroke=Web.Extension[w];
        if(Reset) Stroke=0.;
        const double Clear=FMath::Clamp((ReachLimit-.46)/Span,.18,1.);
        // The forearm retracts at the same speed as its distal digits.
        // Do not collapse the target for an entire bank in one frame.
        // A planted hindfoot keeps that side's ribs in tension as the
        // other wrist folds. Allow the tendon to yield, never pay out
        // new length on impact. The allowance vanishes at full tuck.
        const double Room=HoldShare*OpenArea*(1.-OpenArea);
        double Hold=FMath::Min(FMath::Max(.0,Stroke-OpenArea),Room*Bearing[w]);
        // A compressed shoulder slows the common root. A wrist on
        // the other side can still gather its own share of the fold.
        // Equal pressures cancel and neither side can overrun its reel.
        const double LeadShare=FMath::Max(.0,Bearing[1-w]-Bearing[w]);
        double Lead=Room*LeadShare;
        if(ReelDrag>0.) {
            // Start from the offset already wound onto this rib. Transfer
            // only its share of the stroke actually taken in this step.
            const double Gathered=BeforeReel-OpenArea;
            const double OffsetDraw=Stroke-BeforeReel;
            Hold=FMath::Min(Hold,FMath::Max(.0,OffsetDraw+Gathered*Bearing[w]));
            Lead=FMath::Min(Lead,FMath::Max(.0,Gathered*LeadShare-OffsetDraw));
        }
        // At short time steps a lifted wrist can still overhang the
        // previous opening. Take up its slack without reopening the back.
        const double Paid=Open?OpenArea:FMath::Max(OpenArea+Hold-Lead,Stroke-ReelBudget);
        // When an obstruction clears during the return, the common
        // opening can still exceed the length left on this side.
        Stroke=FMath::Min(Paid,Open?FMath::Clamp(Clear,Stroke-Dt*12./Span,Stroke+Dt*3.7):Stroke);
        const double BankArea=Stroke;
        if(WingsRun&&BankArea<OpenArea)
            UE_LOG(LogTemp,Display,TEXT("Sail fold %d bank %d run %.2f room %.2f opening %.3f lateral %s"),Frame-48,w,Velocity.Size()*Dt,ReachLimit*R,BankArea,*Lateral.ToCompactString());
        // An arched leading edge carries the load through the shoulder.
        // The soft trailing edge streams back. Uneven ray lengths scallop
        // the margin and keep the sheet continuous between the fingers.
        constexpr int Count=Ribs*Steps;
        V Goal[Count],Load[Count];
        double Tension[Count];
        for(int i=0;i<Ribs;i++) {
            const double U=double(i)/(Ribs-1);
            const double Curve=FMath::Sin(PI*U);
            const double Finger=PI*(U*4.+.122*FMath::Sin(U*PI*2.)-.071*Curve);
            const double Furrow=FMath::Square(FMath::Sin(Finger));
            const double Vein=FMath::Pow(1.-Furrow,3.);
            // Longer fingers on the leading shoulder, short compliant
            // rays aft. The spaces between them retreat under tension.
            const double Tail=FMath::SmoothStep(.22,1.,U);
            const double Length=(.786+.35*Curve-.32*U-.212*Tail-.159*Furrow)*Span;
            const V Strap=FMath::Lerp(Draw[w],Draw[w+2],U);
            const double RollLoad=FMath::Lerp(G.WristMoment,G.HeelMoment,FMath::SmoothStep(.2,.8,U));
            const FQuat RibRoll(Forward,G.PadRoll*Bend*RollLoad);
            for(int j=0;j<Steps;j++) {
                const double Reach=double(j)/(Steps-1);
                // The leeward bank spills pressure before the windward
                // one. Both endpoints still reach full span and full tuck.
                // The free edge vents first when the fingers release.
                // Its crosswind moment falls with the remaining span.
                // The inner pocket still carries load into the shoulder.
                const double PressureArm=Open?1.:FMath::Lerp(1.,BankArea,Reach);
                const double Fill=BankArea+BankArea*(1.-BankArea)*Side*Bank*PressureArm*(1.71+.52*U);
                const double Sail=Reach*Fill;
                const double Arch=FMath::Sin(Reach*PI);
                const double Pocket=Arch*Furrow;
                // The windward bank fills first. Pressure travels aft
                // along the web and spills at its unsupported edge.
                const double Slip=FMath::Clamp((Relative|Lateral)/490.,-.86,.86);
                const double Wake=FMath::Clamp(Relative.Size()/715.,.0,1.42);
                const double Flutter=Wake*FMath::Sin(16.*Time-4.*Reach-7.5*U+Side*.82+Slip)*
                    (.64+.37*FMath::Sin(Time*9.5+3.1*Reach-Side*1.35));
                // The ribs sweep aft as they stow. Keep the outer web
                // clear of the trunk until its leading fingers fold over.
                // The fan closes from its trailing edge. Let each finger
                // curl individually toward its shoulder instead of forming a
                // rigid triangle at half span.
                const double FoldProgress=1.-BankArea;
                // The long fingers draw in at different times. Fold
                // the trailing membrane first so that airflow cannot
                // keep its entire chord straight until the final frame.
                const double Tuck=2.15*OpenArea*FoldProgress*Reach*(.42+.58*Curve);
                const double Pleat=FMath::Sin(2.*Finger+Reach*.83+Side*.12)*Reach;
                // A short rib above the haunch cannot carry the long
                // leading arch. Ease its forward bow and aft sweep
                // together so it runs from the pelvis to the hem.
                const double Haunch=FMath::SmoothStep(.59,1.,U);
                const double Sweep=.428+.314*Tail-.128*Furrow-.46*Haunch;
                const double X=(.57-1.11*U)*(.85+1.48*Sail)+(.58-.48*Haunch)*Arch*OpenArea-Sweep*Sail*Sail
                    -Tuck*(.37+.21*U)+Sail*(.097*Furrow+.047*Flutter*U);
                const double Hem=U*U*Reach;
                constexpr double OpenRoot=.31,FoldRoot=.21;
                const double Y=FMath::Min(Limit,OpenRoot+.19*Reach+Sail*(Length+
                    Hem*(.29*Slip+.11*Flutter)));
                // The leading arch braces the shoulder. The next fingers
                // sweep aft and flatten as lift shifts to the forelimbs.
                // The pockets between them billow under local pressure.
                const double Surge=FMath::Clamp(Catch,.0,1.3);
                const double Crest=FMath::Sin(Reach*PI+.49*Surge*Reach+.34*Pocket);
                const double Lift=(.34+.87*Surge)*Crest*(1.-U*.61);
                const double Beat=Powered?1.18*FMath::Sin(Phase-Reach*1.14-U*.84+Side*.16):.0;
                // Exposed edges flutter, the tendons damp the travelling
                // waves. Neither receives a free stroke in still air.
                const double Fringe=FMath::SmoothStep(.47,1.,Reach)*(.43+.57*Furrow);
                const double Z=.26+Tuck*(.32+.181*Vein)+(Beat+Side*Bank*(1.36-.4*U)-.11+Catch*.53-.12*U)*Sail
                    +OpenArea*(Lift+.15*Curve+(.034+.116*Surge)*Pocket+.057*Pleat)
                    +(.074+.27*U*U+.29*Fringe)*Sail*Flutter*(1.-.36*Surge)
                    +Hem*Sail*(.21*Slip-.12*Wake);
                const int m=i*Steps+j,k=w*Count+m;
                // The distal half of the rib rotates up and over its
                // elbow. Shortening only its horizontal span pulled the
                // web through the shoulders while the thighs rose.
                // The knuckle turns with the shoulder before the socket
                // gathers. Its tendon pays out the horizontal projection
                // of a circle. The air pocket follows the socket gather.
                const double LiftOff=FMath::Square(FMath::Sin(PI*FoldProgress));
                const double Gather=FMath::SmoothStep(.71-.11*U,1.,FoldProgress);
                const double HingeRise=FMath::Sqrt(FMath::Max(.0,4.*FoldProgress*BankArea));
                const double Roll=FMath::SmoothStep(.23-.18*U,.973,FoldProgress);
                const double Knuckle=FMath::Lerp(LiftOff,HingeRise,Roll);
                const double BowHeight=FMath::Lerp(LiftOff,HingeRise,Gather);
                const double FingerJoint=.49+.11*U;
                const double Fan=FMath::SmoothStep(.0,FingerJoint,Reach);
                const double Curl=FMath::SmoothStep(FingerJoint,1.,Reach);
                // During payout the free end follows the full bow. On
                // return, the length up to the knuckle is already rolled
                // onto the shoulder. Only the rest curls to the socket.
                const double Supported=Open?0.:FingerJoint*Roll;
                const double FingerHeight=FMath::Lerp(Knuckle,BowHeight,Curl*(1.-Supported));
                const double High=(.57*Fan*FingerHeight+.36*ArchLoad*(Fan-Curl)*BowHeight)*(1.-.29*U);
                const V Spread=Lateral*Y+Up*(Z+High)+Forward*X;
                const V Socket=Lateral*(FoldRoot+.095*Reach)+Up*(.217+.086*Curve)
                    +Forward*(.32-.68*U-.19*Reach);
                // Leave span to the moving rib tips.
                const V Crease=Forward*((Socket-Spread)|Forward)+Up*(.172*Pleat+.117*Vein*Reach);
                // The lateral sweep already paid out the span. Only
                // gather the socket margin on this axis, or the
                // closing tips lose their length twice in one frame.
                const V Rest=Lateral*(OpenRoot+.19*Reach);
                // Gather the base of the finger, keeping its arc above
                // that base. Winding the arc into the socket a second
                // time folded the last quarter through the shoulders.
                // As the tip curls, the length supported by the knuckle
                // takes up its share of the lateral margin. The socket
                // blend gathers only what remains.
                const double RolledMargin=((Rest-Socket)|Lateral)*Curl*Supported;
                const V Folded=Spread+Crease*Roll-Forward*(Curl*.41*LiftOff)-Lateral*RolledMargin;
                Goal[m]=R*(FMath::Lerp(Folded,Socket+Up*High,Gather)
                    +Lateral*(((Spread-Rest)|Lateral)*Gather));
                // The two rib banks share the same midline from the
                // shoulder to the tail. Air fills a single pocket over
                // the spine and trails the middle behind the hind legs.
                const double Mid=1.-FMath::SmoothStep(.0,.98,Reach);
                const double Bow=.31+.23*Curve+.06*U+.085*Catch;
                // Subtract the root of the current blend. Subtracting
                // the open socket pulls the first spokes through the seam.
                const double SocketSpan=FMath::Lerp(OpenRoot,FoldRoot,Gather);
                Goal[m]-=Lateral*(R*SocketSpan*(1.-Reach));
                // The spine ends above the pelvis. The free ends sweep
                // aft of it and lift as ram pressure takes the weight.
                Goal[m]+=R*Mid*OpenArea*(Up*(Bow-.65*Lift)-Forward*(.52*U*U));
                // The long fingers take less air aft of the shoulder.
                const double Flute=Reach*Reach*Furrow*(.15-.069*Surge);
                Goal[m].Z+=R*OpenArea*(.084*Vein*Arch-Flute-.21*Tail*Lift-U*(Lift*.29+.08*Pocket));
                Goal[m]+=Strap*(Arch*OpenArea*(.2+.22*Vein));
                Goal[m].Z-=Tilt*(Goal[m]|IntoFlow)*FMath::SmoothStep(.0,.48,Reach);
                if(Bend>0.) {
                    const V Arm=Lateral*(Goal[m]|Lateral);
                    const V ReachFromChest=Goal[m]-Sternum;
                    // Apply only the change in each lever. With no
                    // moment this leaves the flight goal exactly intact.
                    Goal[m]+=(RibPitch.RotateVector(ReachFromChest)-ReachFromChest)+(RibRoll.RotateVector(Arm)-Arm);
                    // Equal reactions lower both roots even when they
                    // produce no pitch or roll. The free ends trail on
                    // their own springs. Sweep the new goals as usual.
                    Goal[m].Z-=Mid*Web.RibDrop;
                }
                if(!j) Goal[m]-=Lateral*(Goal[m]|Lateral);
                Tension[m]=331.+Vein*268.-111.*Furrow-74.*U*Reach;
                // The spine is rigid only where the mantle grows
                // out of the thorax. Its tail can lift and stream aft.
                Previous[k]=Reset?Socket*R:Web.Point[k];
                if(Reset||(!j&&i<=Ribs/2)) {Web.Point[k]=Goal[m]; Web.Speed[k]=V::ZeroVector;}
            }
        }
        const double RibSpeed=R*19.;
        // Equal and opposite spring loads between neighbours. Take every
        // force from the same time sample before moving any of the nodes.
        for(float Left=Dt;Left>0;Left-=.008f) {
            double H=FMath::Min(Left,.008f);
            for(int m=0;m<Count;m++) {
                int k=w*Count+m;
                const V FlowVelocity=(Relative-Web.Speed[k]).GetClampedToMaxSize(1260.);
                const double Softness=FMath::Clamp((516.-Tension[m])/346.,.0,1.);
                // Resolve flow against the current panel normal.
                // A fold turned edge-on sheds its load and trails the
                // taut rib. The ribs carry more damping than the hem.
                const int Rib=m/Steps,Chord=m%Steps;
                const V Across=Web.Point[k+(Chord<Steps-1)]-Web.Point[k-(Chord>0)];
                const V Aft=Web.Point[k+(Rib<Ribs-1?Steps:0)]-Web.Point[k-(Rib>0?Steps:0)];
                const V Face=(Across^Aft).GetSafeNormal(1.e-6,Up);
                const double Head=FlowVelocity|Face;
                const double Tail=FMath::SmoothStep(.46,1.,double(Rib)/(Ribs-1));
                const double FreeEdge=FMath::SmoothStep(.0,.68,double(Chord)/(Steps-1));
                const double Loose=OpenArea*Tail*(.19+.81*FreeEdge)*(.78+.22*Softness);
                const V Pressure=Face*(Head*FMath::Abs(Head)*.0081)+FlowVelocity*(FlowVelocity.Size()*.0012);
                // Pressure and tissue weight compete as the mantle
                // loses speed. The unbraced hem carries its momentum
                // through a bank, even along the centre seam.
                const V WindLoad=Pressure*(OpenArea*FMath::Lerp(Softness,1.,Tail)*(.13+.87*FreeEdge));
                const double Taut=FMath::SmoothStep(.16,.88,Catch)*Tail;
                Load[m]=(Goal[m]-Web.Point[k])*(Tension[m]*(1.-(.72-.39*Taut)*Loose))-Web.Speed[k]*(23.-(15.-6.*Taut)*Loose)
                    +WindLoad-Up*(Weight*Loose);
            }
            auto Join=[&](int p,int q,double Stiffness) {
                const V D=Web.Point[w*Count+p]-Web.Point[w*Count+q];
                const double Rest=V::Distance(Goal[p],Goal[q]);
                const V Pull=D.GetSafeNormal()*(FMath::Max(0.,D.Size()-Rest)*Stiffness);
                Load[p]-=Pull; Load[q]+=Pull;
            };
            for(int m=0;m<Count;m++) {
                if(m%Steps) Join(m,m-1,1806.);
                if(m>=Steps) Join(m,m-Steps,1806.);
                // Cross-fibres resist shear when an edge catches. Leave
                // them compliant enough for an unloaded fold to wrinkle.
                if(m>=Steps&&m%Steps) {
                    Join(m,m-Steps-1,325.);
                    Join(m-1,m-Steps,325.);
                }
            }
            for(int m=0;m<Count;m++) if(m%Steps||m/Steps>Ribs/2) {
                const int k=w*Count+m;
                Web.Speed[k]=(Web.Speed[k]+H*Load[m]).GetClampedToMaxSize(RibSpeed);
                Web.Point[k]+=H*Web.Speed[k];
                // Active draw is limited by the speed at which the digit
                // can fold. Keep incoming shoulder inertia in the sweep.
                const double Want=(Web.Point[k]|Lateral)-ReachLimit*R;
                if(Want>0.&&ReachLimit<Limit) {
                    const double Speed=FMath::Clamp(Want/FMath::Max(.0001,H),.0,12.*R);
                    const double Extra=FMath::Max(.0,Speed+(Web.Speed[k]|Lateral));
                    Web.Point[k]-=Lateral*(Extra*H);
                    Web.Speed[k]-=Lateral*Extra;
                }
                const double Excess=(Web.Point[k]|Lateral)-Limit*R;
                if(Excess>0) {
                    Web.Point[k]-=Excess*Lateral;
                    Web.Speed[k]-=Lateral*FMath::Max(.0,Web.Speed[k]|Lateral);
                }
            }
        }
        for(int i=0;i<Ribs;i++) {
            for(int j=0;j<Steps;j++) {
                const int k=w*Count+i*Steps+j;
                // Incoming air still loads the free web. The fold moves
                // inward along the ribs and captures the last loose edge
                // before it is hidden. Constrain velocity at capture too.
                if(!Open) {
                    const double Outer=double(j)/(Steps-1);
                    // Tendons take up the load on each spoke as it
                    // folds. Bound only radial slack. The loose skin
                    // keeps its tangential speed and can drape aft.
                    const V Target=Goal[i*Steps+j];
                    const double Slack=R*Outer*.101*OpenArea;
                    double Over=((Web.Point[k]-Target)|Lateral)-Slack;
                    if(Over>0.) {
                        Web.Point[k]-=Over*Lateral;
                        Web.Speed[k]-=FMath::Max(0.,Web.Speed[k]|Lateral)*Lateral;
                    }
                    // Reeling shortens the available distance on each
                    // spoke. A radial limit alone lets the wind carry a
                    // long loose sheet aft even after the elbow closes.
                    const V Offset=Web.Point[k]-Target;
                    const double Tether=R*Outer*OpenArea*(.25+.94*OpenArea);
                    if(Offset.SizeSquared()>FMath::Square(Tether)) {
                        const V Along=Offset.GetSafeNormal();
                        Web.Point[k]=Target+Along*Tether;
                        Web.Speed[k]-=Along*FMath::Max(0.,Web.Speed[k]|Along);
                    }
                    // A loaded rib can be far outside the new tether.
                    // Its reel shares the spring's stroke. Move toward
                    // that target before sweeping the full contact path.
                    const V ReelStroke=Web.Point[k]-Previous[k];
                    if(j&&ReelStroke.SizeSquared()>FMath::Square(RibSpeed*Dt))
                        Web.Point[k]=Previous[k]+ReelStroke.GetClampedToMaxSize(RibSpeed*Dt);
                }

            }
        }
    }

    // Both banks share one trailing seam. Averaging equal nodal
    // masses retains their combined momentum.
    for(int i=Ribs/2+1;i<Ribs;i++) {
        const int A=i*Steps,B=A+Ribs*Steps;
        Web.Point[A]=Web.Point[B]=(Web.Point[A]+Web.Point[B])*.5;
        Web.Speed[A]=Web.Speed[B]=(Web.Speed[A]+Web.Speed[B])*.5;
    }
    SweepWeb(*this,Previous,Dt);
    double PitchArea=0.,LateralMoment=0.;
    const double ClothArea=RibInterval(R)*RowInterval(R)*.0001;
    for(int w=0;w<2;++w) for(int i=1;i<Ribs;++i) for(int j=1;j<Steps;++j) {
        const int k=(w*Ribs+i)*Steps+j;
        // A trapped control point can stay on a rail as the sleeve
        // reels in. Its geometric triangle cannot catch more air than
        // the exposed cloth. Use the same area for lift, pitch and roll.
        const V Sheet=((Web.Point[k]-Web.Point[k-Steps-1])^
            (Web.Point[k-1]-Web.Point[k-Steps]))*.00005;
        const V Panel=Sheet.GetClampedToMaxSize(ClothArea*Web.Extension[w]);
        Web.Area+=FMath::Abs(Panel.Z);
        const V Mid=(Web.Point[k]+Web.Point[k-Steps-1]+Web.Point[k-1]+Web.Point[k-Steps])*.25;
        LateralMoment+=FMath::Abs(Panel.Z)*(Mid|Right);
        PitchArea+=FMath::Sign(Panel.Z)*(Panel|IntoFlow);
    }
    if(ControlRun&&Open&&G.UsesPads()&&Frame%4==0) {
        for(int w=0;w<2;++w) {
            const int Edge=(w*Ribs+Ribs-1)*Steps;
            auto LocalPoint=[&](int k) {
                const V D=Web.Point[k]/R;
                return V(D|Forward,D|Right,D.Z);
            };
            UE_LOG(LogTemp,Display,TEXT("Sail hem %d side %d area %.2f root %s mid %s end %s"),
                Frame-48,w,Web.Area,*LocalPoint(Edge).ToCompactString(),*LocalPoint(Edge+Steps/2).ToCompactString(),
                *LocalPoint(Edge+Steps-1).ToCompactString());
        }
    }
    const double Pitch=Web.Area>1.e-6?FMath::Clamp(PitchArea/Web.Area,.0,Tilt):0.;
    const V Drag=AirLoad(Pitch);
    if(ControlRun&&Tilt>0.)
        UE_LOG(LogTemp,Display,TEXT("Sail flare %d target %.3f loaded %.3f vertical %.1f brake %.1f"),
            Frame-48,Tilt,Pitch,Drag.Z,Drag|IntoFlow);
    const V Resistance=Drag.GetClampedToMaxSize(2900.);
    G.Body->AddForce(Resistance,NAME_None,true);
    double Lift=Resistance.Z;
    if(Open&&Powered) {
        const double Power=FMath::Clamp(Web.Area/FMath::Square(R*.01)/7.6,0.,1.);
        // The downstroke carries most of the lift. The body heaves
        // upward and banks against the relative wind as the sheet loads.
        const double Thrust=1.-.53*FMath::Cos(Phase-.91);
        const V StrokeLoad=(Up*(Tune.Gravity+(890-Velocity.Z)*3.1)+I.Move*1720)*Power*Thrust*Tune.FlightThrust;
        G.Body->AddForce(StrokeLoad,NAME_None,true);
        Lift+=StrokeLoad.Z;
        G.Energy=FMath::Max(0.f,G.Energy-22.f*Dt);
    }
    if(!OnGround&&Web.Area>1.e-6) {
        // The supported bank rises about the spine. Use the same
        // projected area and force that accelerated the trunk once.
        const double Centre=LateralMoment/Web.Area;
        const double Mass=G.PhysicalMass();
        const double Delta=Centre*Lift*Mass*Dt/SailMoment(*this,Forward,.12*Mass*Web.Opening);
        G.TurnBody(Forward*Delta);
        if(WingsRun)
            UE_LOG(LogTemp,Display,TEXT("Sail roll %d centre %.2f load %.2f rate %.4f"),
                Frame-48,Centre,Lift,Delta);
    }
    if((FormsRun||WingsRun)&&Frame%6==0)
        UE_LOG(LogTemp,Display,TEXT("Membrane %.2f m2, vertical air resistance %.0f cm/s2, velocity %.0f"),Web.Area,Drag.Z,Velocity.Z);
}

// Apply contact in the solved body frame. The pre-physics positions can
// differ by half a radius on a descending animal. Resolving earlier leaves
// a knee outside the web for one frame even when its local shape is right.
void FStreet::Drape()
{
    if(!Web.Opening) {
        if(Web.Sheet) Web.Sheet->SetVisibility(false);
        Web.Rest.Reset();
        return;
    }
    if(Player.UsesPads()) {DrawMembrane(Web.Point);return;}
    if(!Web.Panels) return;
    const auto& G=Player;
    const V Root=G.Pos();
    const double R=G.Radius();
    const V Before=Web.Panels->GetComponentLocation();
    constexpr int Ribs=FWeb::Ribs,Steps=FWeb::Steps,Total=FWeb::Total;
    TArray<V> P,N;
    P.Append(Web.Point,Total);
    N.Init(V::ZeroVector,Total);
    if(G.Legs&&G.Legs->IsVisible()&&G.LimbState.Num()==6) {
        const auto* Legs=G.Legs->GetProcMeshSection(0);
        const auto& Rings=LoadScan(G.Anatomy)[0].Rims;
        // Walk each rendered cross section, including the flared
        // attachment, and form a rounded support under the sheet.
        int Base=0;
        for(int i=0;i<6;i++) {
            const int Count=Rings[i+1].Num();
            if(!(G.TendonCuts&(1<<i))) for(int row=1;row<=FCreature::LegRows*2/3;row+=2) {
                const int Index=Base+row*Count;
                V Hub=V::ZeroVector;
                for(int k=0;k<Count;k++) Hub+=V(Legs->ProcVertexBuffer[Index+k].Position);
                Hub/=Count;
                double Square=0.;
                for(int k=0;k<Count;k++)
                    Square=FMath::Max(Square,V::DistSquared(Hub,V(Legs->ProcVertexBuffer[Index+k].Position)));
                const double Width=FMath::Sqrt(Square)+R*.112;
                const double Zone=Width*Width;
                for(int j=0;j<Total;j++) {
                    if(!(j%Steps)) continue;
                    const double Gap=V::DistSquared2D(P[j],Hub);
                    if(Gap>=Zone) continue;
                    // Ease into contact over the margin. A hard cylinder
                    // edge leaves a vertical step in the trailing surface.
                    const double Crown=Hub.Z+FMath::Sqrt(Zone-Gap);
                    const double Weight=1.-FMath::SmoothStep(.54,1.,Gap/Zone);
                    P[j].Z+=FMath::Max(0.,Crown-P[j].Z)*Weight;
                }
            }
            Base+=FCreature::LegRows*Count;
        }
        // The returning fingers cross the mantle between the limb
        // rings. Sample its current upper surface once in the same
        // frame as the knuckles. Only raise the sheet. The existing
        // rib and receiver constraints below limit the resulting arch.
        if(Web.Opening<1.f) if(const auto* CoatSection=G.Hide->GetProcMeshSection(0)) {
            constexpr int SideCells=FWeb::Ribs;
            double BackHeight[SideCells][SideCells];
            for(auto& Row:BackHeight) for(double& Z:Row) Z=-DBL_MAX;
            const auto& HideToWorld=G.Hide->GetComponentTransform();
            const V BackHub=G.Hide->Bounds.Origin-Root;
            const V BackHalf=G.Hide->Bounds.BoxExtent;
            const double Margin=.112*R;
            const double Pitch=FMath::Max(Margin,2.*FMath::Max(BackHalf.X,BackHalf.Y)/(SideCells-3));
            const V Offset=BackHub-V(1.,1.,0.)*(.5*(SideCells-1)*Pitch);
            for(const auto& Vertex:CoatSection->ProcVertexBuffer) {
                const V Site=HideToWorld.TransformPosition(Vertex.Position)-Root;
                if(Site.Z<BackHub.Z) continue;
                const int x=FMath::RoundToInt((Site.X-Offset.X)/Pitch);
                const int y=FMath::RoundToInt((Site.Y-Offset.Y)/Pitch);
                if(x>=0&&x<SideCells&&y>=0&&y<SideCells)
                    BackHeight[x][y]=FMath::Max(BackHeight[x][y],Site.Z);
            }
            for(int k=0;k<Total;++k) if(k%Steps) {
                const double RibDraw=Web.Extension[k/(Ribs*Steps)];
                // The socket takes the last radius of the stroke.
                // Pay out and gather the distal edge continuously.
                const double Free=FMath::Min(RibDraw,1.-RibDraw)*FWeb::RibLength*(k%Steps)/(Steps-1);
                const double X=(P[k].X-Offset.X)/Pitch,Y=(P[k].Y-Offset.Y)/Pitch;
                const int x=FMath::FloorToInt(X),y=FMath::FloorToInt(Y);
                if(x<0||x+1>=SideCells||y<0||y+1>=SideCells) continue;
                auto Seat=[&](int a,int b) {return FMath::Max(.0,BackHeight[a][b]+Margin-P[k].Z);};
                const double Rise=FMath::Lerp(FMath::Lerp(Seat(x,y),Seat(x+1,y),X-x),
                    FMath::Lerp(Seat(x,y+1),Seat(x+1,y+1),X-x),Y-y);
                P[k].Z+=Rise*FMath::SmoothStep(.0,1.,Free);
            }
        }
        // Carry the membrane across adjacent knuckles. Only raise a
        // valley, never smooth an existing contact back into the leg.
        for(int pass=0;pass<3;pass++) {
            for(int k=0;k<Total;k++) {
                const int row=(k/Steps)%Ribs;
                if(k%Steps==0) continue;
                double H=P[k].Z;
                if(row&&row+1<Ribs) H=FMath::Max(H,(P[k+Steps].Z+P[k-Steps].Z)*.5);
                if(k%Steps<Steps-1) H=FMath::Max(H,(P[k+1].Z+P[k-1].Z)*.5);
                P[k].Z+=.72*(H-P[k].Z);
            }
        }
        for(int k=0;k<Total;k++) if(P[k].Z>Web.Point[k].Z) {
            Web.Point[k].Z=P[k].Z;
            Web.Speed[k].Z=FMath::Max(0.,Web.Speed[k].Z);
        }
    }
    // Each side pays out from the same medial fold. Fuse the rows
    // after contact so that a rising knuckle cannot split the mantle.
    constexpr int Bank=Ribs*Steps;
    for(int row=0;row<Ribs;row++) {
        const int a=row*Steps,b=a+Bank;
        V Mid=(P[a]+P[b])*.5;
        const double Tail=FMath::SmoothStep(.11,.74,double(row)/(Ribs-1));
        const double Cover=Web.Opening*Tail;
        // A single loaded crown spans both banks. Carry the rise to
        // the adjacent rib nodes so there is no sharp central fold.
        double Rise=0.;
        for(int j=1;j<=Steps/2;j++) {
            const double Height=.5*(P[a+j].Z+P[b+j].Z);
            Rise=FMath::Max(Rise,Height-Mid.Z+R*.053*j);
        }
        Mid.Z+=Rise*Cover;
        for(int base:{a,b}) for(int j=1;j<Steps-1;j++) {
            const double U=double(j)/(Steps-1);
            const double Height=FMath::Lerp(Mid.Z,P[base+Steps-1].Z,U*U);
            const double Support=1.-FMath::SmoothStep(.27,.96,U);
            P[base+j].Z=FMath::Lerp(P[base+j].Z,Height,Cover*.77*Support);
        }
        P[a]=P[b]=Mid;
        Web.Point[a]=Web.Point[b]=Mid;
    }
    FitWebSkin(G,P,FTransform(Root),nullptr,&Web);
    if(FormsRun) {
        double Edge=0.,Trail=0.,Height=0.;
        for(const V& Node:P) {
            Edge=FMath::Max(Edge,FMath::Abs(Node|(Up^G.Facing)));
            Trail=FMath::Max(Trail,-(Node|G.Facing));
            Height=FMath::Max(Height,Node.Z);
        }
        UE_LOG(LogTemp,Display,TEXT("Web extent frame %d spread %.3f width %.1f tail %.1f crown %.1f"),
            Frame-48,Web.Opening,Edge,Trail,Height);
    }
    const bool Init=Web.Panels->GetNumSections()==0;
    const V Right=Up^G.Facing;
    TArray<FColor> Pigment;
    TArray<FVector2D> UV,Grain;
    TArray<FProcMeshTangent> T;
    TArray<int32> Edges;
    for(int k=0;k<Total;k++) {
        const int i=(k/Steps)%Ribs,j=k%Steps;
        if(Init) {
            const double U=double(i)/(Ribs-1),Reach=double(j)/(Steps-1);
            const double Curve=FMath::Sin(PI*U);
            const double Finger=PI*(U*4.+.122*FMath::Sin(U*PI*2.)-.071*Curve);
            const double Furrow=FMath::Square(FMath::Sin(Finger));
            const double Vein=FMath::Pow(1.-Furrow,3.);
            const double Pocket=FMath::Sin(Reach*PI)*Furrow;
            UV.Emplace(U*1.13,Reach*1.06);
            Grain.Emplace(Reach*1.93,U*2.7+.033*FMath::Sin(Reach*26.+3*U));
            Pigment.Emplace(253-91*Pocket,249-214*Vein,230-86*Furrow,255);
        }
        if(!i||!j) continue;
        V Cross=((P[k]-P[k-Steps-1])^(P[k-1]-P[k-Steps]))*.5;
        // Keep the dorsal face as the front even when the finger
        // folds under. The two-sided shader flips the back once.
        if(k<Bank) Cross=-Cross;
        N[k]+=Cross;N[k-1]+=Cross;N[k-Steps]+=Cross;N[k-Steps-1]+=Cross;
        if(Init) {
            const int a=k-Steps-1,b=k-Steps,c=k-1;
            // The flesh material is two-sided. Reversed duplicate
            // triangles fight at equal depth and darken half the cape.
            if(k<Bank) Edges.Append({a,b,k,a,k,c});
            else Edges.Append({a,k,b,a,c,k});
        }
    }
    for(int i=0;i<Bank;i+=Steps) N[i]=N[i+Bank]=N[i]+N[i+Bank];
    T.Reserve(Total);
    for(int k=0;k<Total;++k) {
        V& Normal=N[k];
        Normal=Normal.GetSafeNormal(1.e-6,Up);
        // U follows the loaded chord. V runs away from the spine
        // on both sides, so only the right bank reverses tangent Y.
        const int Row=(k/Steps)%Ribs;
        V Chord=P[Row+1<Ribs?k+Steps:k]-P[Row?k-Steps:k];
        Chord-=Normal*(Normal|Chord);
        if(!Chord.Normalize(1.e-6)) Chord=(Normal^Right).GetSafeNormal(1.e-6,-G.Facing);
        T.Emplace(Chord,k>=Bank);
    }
    if((WingsRun||ControlRun)&&!Init&&Web.Panels->IsVisible())
        CheckWebTravel(*this,*Web.Panels->GetProcMeshSection(0),Before,P);
    Web.Panels->SetWorldLocation(Root);
    if(Init) Web.Panels->CreateMeshSection(0,P,Edges,N,UV,Grain,{},{},Pigment,T,false);
    else Web.Panels->UpdateMeshSection(0,P,N,UV,Grain,{},{},Pigment,T);
    Web.Panels->SetVisibility(true);
    // The control surface stays available for contact and its checks.
    // The refined membrane below is what the player sees. A test-only
    // flag keeps the old surface to measure the cost of the new one.
    static const bool Plain=FParse::Param(FCommandLine::Get(),TEXT("StreetWingPlain"));
    if(Plain) return;
    Web.Panels->SetMeshSectionVisible(0,false);
    const double Start=FPlatformTime::Seconds();
    DrawMembrane(P.GetData());
    if(WingsRun) UE_LOG(LogTemp,Display,TEXT("Membrane draw %d %.3f ms"),Frame-48,(FPlatformTime::Seconds()-Start)*1000.);
}

namespace {
V CatmullRom(const V& A,const V& B,const V& C,const V& D,double T)
{
    const double T2=T*T,T3=T2*T;
    return .5*(2.*B+(C-A)*T+(2.*A-5.*B+4.*C-D)*T2+(3.*(B-C)+D-A)*T3);
}
}

// Draw the deployed web as living skin. The control net is too coarse to
// billow and carries the body's pigment, so refine it with a bicubic
// patch, lay its texture in rest metres, and add a fleshy leading edge and
// finger ridges. Vertex colour: R thickness, G bone line, B wet film,
// A slack. The membrane material reads these (Tools/Membrane.py).
void FStreet::DrawMembrane(const V* Nodes)
{
    auto& G=Player;
    constexpr int Ribs=FWeb::Ribs,Steps=FWeb::Steps;
    constexpr int CI=2,CJ=3;
    constexpr int NI=(Ribs-1)*CI+1,NJ=(Steps-1)*CJ+1,Bank=NI*NJ;
    const double R=G.Radius();
    const V Root=G.Pos();
    if(!Web.Sheet) {
        Web.Sheet=Component<Skin>();
        Web.Sheet->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Web.Sheet->SetCastShadow(true);
        UMaterialInterface* Look=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Street/Membrane"));
        if(Look) {
            Pawn->Assets.AddUnique(Look);
            Web.SheetSkin=Mat::Create(Look,Pawn);
        } else UE_LOG(LogTemp,Warning,TEXT("Membrane material missing. Run Tools/Art.ps1. Using the body material."));
        Web.Sheet->SetMaterial(0,Web.SheetSkin?static_cast<UMaterialInterface*>(Web.SheetSkin):G.Hide->GetMaterial(0));
        Web.Sheet->SetMaterial(1,Web.SheetSkin?static_cast<UMaterialInterface*>(Web.SheetSkin):G.Hide->GetMaterial(0));
    }
    auto Node=[&](int w,int i,int j) {
        return Nodes[(w*Ribs+FMath::Clamp(i,0,Ribs-1))*Steps+FMath::Clamp(j,0,Steps-1)];
    };
    // Reused between frames: the membrane is redrawn every glide frame.
    static TArray<V> P,N,Lane,CP,CN;
    static TArray<float> Slack,Soft,ChordRun;
    static TArray<FVector2D> UV0,UV1,CU0,CU1;
    static TArray<FColor> Tag,CTag;
    static TArray<FProcMeshTangent> T,CT;
    static TArray<int32> Faces,CFaces;
    // Separable bicubic refinement: first along the span of every control
    // rib, then across the chord. Ends are clamped.
    Lane.SetNumUninitialized(2*Ribs*NJ);
    for(int w=0;w<2;++w) for(int ii=0;ii<Ribs;++ii) for(int j=0;j<NJ;++j) {
        const double FJ=double(j)/CJ;
        const int jj=FMath::Min(int(FJ),Steps-2);
        Lane[(w*Ribs+ii)*NJ+j]=CatmullRom(Node(w,ii,jj-1),Node(w,ii,jj),Node(w,ii,jj+1),Node(w,ii,jj+2),FJ-jj);
    }
    auto LaneAt=[&](int w,int ii,int j){return Lane[(w*Ribs+FMath::Clamp(ii,0,Ribs-1))*NJ+j];};
    P.SetNumUninitialized(2*Bank);
    for(int w=0;w<2;++w) for(int i=0;i<NI;++i) {
        const double FI=double(i)/CI;
        const int ii=FMath::Min(int(FI),Ribs-2);
        const double TI=FI-ii;
        for(int j=0;j<NJ;++j)
            P[w*Bank+i*NJ+j]=CatmullRom(LaneAt(w,ii-1,j),LaneAt(w,ii,j),LaneAt(w,ii+1,j),LaneAt(w,ii+2,j),TI);
    }
    // Both banks share the seam along the spine.
    for(int i=0;i<NI;++i) P[i*NJ]=P[Bank+i*NJ]=(P[i*NJ]+P[Bank+i*NJ])*.5;
    // Finger geometry from the same parametrisation as the rib loads.
    auto Vein=[](double U) {
        const double Curve=FMath::Sin(PI*U);
        const double Finger=PI*(U*4.+.122*FMath::Sin(U*PI*2.)-.071*Curve);
        return FMath::Pow(1.-FMath::Square(FMath::Sin(Finger)),3.);
    };
    const double Growth=FMath::Clamp(double(Web.Opening),0.,1.);
    // Struts: the leading edge, three fingers and the trailing flank.
    int Struts[5]={0,0,0,0,NI-1};
    for(int f=1;f<4;++f) {
        double Best=-1.;
        for(int i=0;i<NI;++i) {
            const double U=double(i)/(NI-1);
            if(FMath::Abs(U-.25*f)>.08) continue;
            const double Score=Vein(U);
            if(Score>Best) {Best=Score;Struts[f]=i;}
        }
    }
    // The solved net pleats between its rays to carry load; drawn as is
    // the pleats stack like petals. Stretch each panel taut between its two
    // struts instead: a ruled sheet that billows slightly, whose free edge
    // is one catenary per span, drawn in toward the body between the tips.
    for(int w=0;w<2;++w) for(int s=0;s<4;++s) {
        const int I0=Struts[s],I1=Struts[s+1];
        if(I1-I0<2) continue;
        for(int j=1;j<NJ;++j) {
            const double Reach=double(j)/(NJ-1);
            const V& A=P[w*Bank+I0*NJ+j];
            const V& B=P[w*Bank+I1*NJ+j];
            const V RootMid=(P[w*Bank+I0*NJ]+P[w*Bank+I1*NJ])*.5;
            const double Width=V::Dist(A,B);
            const V Across=(B-A).GetSafeNormal(1.e-6,G.Facing);
            const V Along=(P[w*Bank+((I0+I1)/2)*NJ+j]-P[w*Bank+((I0+I1)/2)*NJ+j-1]).GetSafeNormal(1.e-6,Up);
            const V Dorsal=((Across^Along)*(w?-1.:1.)).GetSafeNormal(1.e-6,Up);
            const double Taut=.9*FMath::SmoothStep(.0,.35,Reach);
            for(int i=I0+1;i<I1;++i) {
                const double t=double(i-I0)/(I1-I0),Bow=4.*t*(1.-t);
                const V Base=FMath::Lerp(A,B,t);
                const V Inward=(RootMid-Base).GetSafeNormal(1.e-6,-Along);
                const V Ruled=Base+Inward*(Width*.24*Bow*Reach*Reach*Reach)
                    -Dorsal*(Width*.05*Bow*FMath::Sin(PI*Reach)*Growth);
                V& At=P[w*Bank+i*NJ+j];
                At=FMath::Lerp(At,Ruled,Taut);
            }
        }
    }
    // Sew the root of the sheet onto the back. The solved net's roots can
    // ride above the hide, most of all while the fingers fold, which left
    // daylight between the folded web and the body. Move each chord row so
    // its root sits on the nearest hide point; near the body, and for the
    // whole row as the web folds away, the sheet follows its root.
    if(const FProcMeshSection* HideMesh=G.Hide?G.Hide->GetProcMeshSection(0):nullptr) {
        static TArray<V> DorsalPoints;
        DorsalPoints.Reset();
        const FTransform Placed=G.Hide->GetComponentTransform();
        const int Skip=FMath::Max(1,HideMesh->ProcVertexBuffer.Num()/500);
        for(int v=0;v<HideMesh->ProcVertexBuffer.Num();v+=Skip) {
            const V At=Placed.TransformPosition(HideMesh->ProcVertexBuffer[v].Position)-Root;
            if((At|Up)>-.2*R) DorsalPoints.Add(At);
        }
        if(DorsalPoints.Num()) for(int w=0;w<2;++w) for(int i=0;i<NI;++i) {
            const V& Seat=P[w*Bank+i*NJ];
            double Best=DBL_MAX;
            V Closest=Seat;
            for(const V& At:DorsalPoints) {
                const double D=V::DistSquared(At,Seat);
                if(D<Best) {Best=D;Closest=At;}
            }
            // Tuck the seam just under the hide surface so no sky shows.
            const V Shift=Closest-Closest.GetSafeNormal(1.e-6,Up)*(.03*R)-Seat;
            const double Folded=FMath::Square(1.-Growth);
            for(int j=0;j<NJ;++j) {
                const double Reach=double(j)/(NJ-1);
                const double Follow=FMath::Lerp(1.-FMath::SmoothStep(.0,.45,Reach),1.,Folded);
                P[w*Bank+i*NJ+j]+=Shift*Follow;
            }
        }
        // The two banks were moved separately; share the spine again.
        for(int i=0;i<NI;++i) P[i*NJ]=P[Bank+i*NJ]=(P[i*NJ]+P[Bank+i*NJ])*.5;
    }
    // Rest coordinates: arc length from the leading edge (chord) and
    // from the body (span), in metres. Keep the largest seen this glide.
    const bool FirstFrame=Web.Rest.Num()!=2*Bank;
    if(FirstFrame) Web.Rest.Init(FVector2f(0.f,0.f),2*Bank);
    Slack.Init(0.f,2*Bank);
    for(int w=0;w<2;++w) {
        ChordRun.Init(0.f,NJ);
        for(int i=0;i<NI;++i) {
            double Span=0.;
            for(int j=0;j<NJ;++j) {
                const int k=w*Bank+i*NJ+j;
                double SpanStep=0.,ChordStep=0.;
                if(j) {SpanStep=V::Dist(P[k],P[k-1])*.01;Span+=SpanStep;}
                if(i) {ChordStep=V::Dist(P[k],P[k-NJ])*.01;ChordRun[j]+=ChordStep;}
                FVector2f& Seat=Web.Rest[k];
                const FVector2f Now(ChordRun[j],float(Span));
                // Gathered tissue: the local step is shorter than it was
                // when this patch was fully drawn.
                if(!FirstFrame) {
                    const float RestSpan=j?Seat.Y-Web.Rest[k-1].Y:0.f;
                    const float RestChord=i?Seat.X-Web.Rest[k-NJ].X:0.f;
                    float Gather=0.f;
                    if(RestSpan>1.e-4f) Gather=FMath::Max(Gather,1.f-float(SpanStep)/RestSpan);
                    if(RestChord>1.e-4f) Gather=FMath::Max(Gather,1.f-float(ChordStep)/RestChord);
                    Slack[k]=FMath::Clamp(Gather*2.2f,0.f,1.f);
                }
                Seat=FVector2f(FMath::Max(Seat.X,Now.X),FMath::Max(Seat.Y,Now.Y));
            }
        }
    }
    // Slack spreads over a few cells so the wrinkles read as folds.
    Soft=Slack;
    for(int w=0;w<2;++w) for(int i=1;i<NI-1;++i) for(int j=1;j<NJ-1;++j) {
        const int k=w*Bank+i*NJ+j;
        Soft[k]=.4f*Slack[k]+.15f*(Slack[k-1]+Slack[k+1]+Slack[k-NJ]+Slack[k+NJ]);
    }
    Swap(Slack,Soft);
    N.Init(V::ZeroVector,2*Bank);
    const bool Init=Web.Sheet->GetNumSections()==0;
    if(Init) {Faces.Reset();CFaces.Reset();}
    for(int w=0;w<2;++w) for(int i=1;i<NI;++i) for(int j=1;j<NJ;++j) {
        const int k=w*Bank+i*NJ+j,a=k-NJ-1,b=k-NJ,c=k-1;
        V Cross=((P[k]-P[a])^(P[c]-P[b]))*.5;
        if(!w) Cross=-Cross;
        N[k]+=Cross;N[a]+=Cross;N[b]+=Cross;N[c]+=Cross;
        if(Init) {
            if(!w) Faces.Append({a,b,k,a,k,c});
            else Faces.Append({a,k,b,a,c,k});
        }
    }
    for(int i=0;i<NI;++i) N[i*NJ]=N[Bank+i*NJ]=N[i*NJ]+N[Bank+i*NJ];
    // Occlusion where the sheet is sewn to the body and tucked against
    // each strut, so it reads as attached rather than laid on top.
    int StrutOf[NI];
    for(int i=0,s=0;i<NI;++i) {
        while(s<3&&i>Struts[s+1]) ++s;
        StrutOf[i]=s;
    }
    UV0.SetNumUninitialized(2*Bank);UV1.SetNumUninitialized(2*Bank);
    Tag.SetNumUninitialized(2*Bank);T.SetNumUninitialized(2*Bank);
    const V Right=Up^G.Facing;
    for(int w=0;w<2;++w) for(int i=0;i<NI;++i) for(int j=0;j<NJ;++j) {
        const int k=w*Bank+i*NJ+j;
        V& Normal=N[k];
        Normal=Normal.GetSafeNormal(1.e-6,Up);
        V Chord=P[w*Bank+FMath::Min(i+1,NI-1)*NJ+j]-P[w*Bank+FMath::Max(i-1,0)*NJ+j];
        Chord-=Normal*(Normal|Chord);
        if(!Chord.Normalize(1.e-6)) Chord=(Normal^Right).GetSafeNormal(1.e-6,-G.Facing);
        const V SpanDir=P[w*Bank+i*NJ+FMath::Min(j+1,NJ-1)]-P[w*Bank+i*NJ+FMath::Max(j-1,0)];
        T[k]=FProcMeshTangent(Chord,((Normal^Chord)|SpanDir)<0.);
        const double U=double(i)/(NI-1),Reach=double(j)/(NJ-1);
        UV0[k]=FVector2D(Web.Rest[k].X,Web.Rest[k].Y);
        UV1[k]=FVector2D(Reach,U);
        const double Bone=FMath::Pow(Vein(U),14.)*(1.-.45*Reach)*(U>.04&&U<.96?1.:0.);
        // Dense flesh at the body and along the leading edge, thinning to
        // a translucent film toward the trailing edge and the tips.
        const double Lead=1.-FMath::SmoothStep(.0,.1,U);
        const double Seam=1.-FMath::SmoothStep(.0,.16,Reach);
        const double Flank=(1.-FMath::SmoothStep(.05,.55,Reach))*(1.-.5*U);
        const double Hem=FMath::Max(.42*FMath::SmoothStep(.94,1.,U),.3*FMath::SmoothStep(.93,1.,Reach));
        const double Thick=FMath::Max(FMath::Max(Lead,.9*Seam),FMath::Max(FMath::Max(.85*Bone,.75*Flank),Hem));
        const int S0=Struts[StrutOf[i]],S1=Struts[StrutOf[i]+1];
        const double Gap=FMath::Min(i-S0,S1-i)/FMath::Max(1.,.5*(S1-S0));
        const double Tuck=1.-.62*(1.-FMath::SmoothStep(.0,.14,Reach))-.22*(1.-FMath::SmoothStep(.0,.35,Gap))*(1.-Reach*.5);
        Tag[k]=FColor(uint8(255*FMath::Clamp(Thick+.35*(1.-Growth),0.,1.)),uint8(255*Bone),uint8(255*FMath::Clamp(Tuck,0.,1.)),
            uint8(255*FMath::Clamp(Slack[k]+.6*(1.-Growth),0.f,1.f)));
    }
    Web.Sheet->SetWorldLocation(Root);
    if(Init) Web.Sheet->CreateMeshSection(0,P,Faces,N,UV0,UV1,{},{},Tag,T,false);
    else Web.Sheet->UpdateMeshSection(0,P,N,UV0,UV1,{},{},Tag,T);
    // Fleshy cords: the leading edge and the three inner fingers. Each
    // is a tapered tube riding on its row of the sheet.
    constexpr int Sides=8;
    CP.Reset();CN.Reset();CU0.Reset();CU1.Reset();CTag.Reset();CT.Reset();
    TArray<int,TInlineAllocator<8*NJ>> Spines;
    for(int w=0;w<2;++w) for(int f=0;f<4;++f) {
        const int i=Struts[f];
        const double Base=f?.13:.24,Tip=f?.03:.06;
        const int First=CP.Num();
        for(int j=0;j<NJ;++j) {
            const int k=w*Bank+i*NJ+j;
            const double Reach=double(j)/(NJ-1);
            const V Along=(P[w*Bank+i*NJ+FMath::Min(j+1,NJ-1)]-P[w*Bank+i*NJ+FMath::Max(j-1,0)]).GetSafeNormal(1.e-6,Right);
            const V Lift=(N[k]-Along*(N[k]|Along)).GetSafeNormal(1.e-6,Up);
            const V Side=(Along^Lift).GetSafeNormal(1.e-6,G.Facing);
            Spines.Add(k);
            // Taper from the body, flattened a little against the sheet.
            const double Radius=R*FMath::Lerp(Base,Tip,FMath::Pow(Reach,.8))*(.35+.65*Growth);
            for(int s=0;s<=Sides;++s) {
                const double A=2.*PI*s/Sides;
                const V Out=Lift*(FMath::Cos(A)*.78)+Side*FMath::Sin(A);
                // The strut rides proud of the sheet that is slung from it.
                CP.Add(P[k]+Lift*(.35*Radius)+Out*Radius);
                CN.Add(Out.GetSafeNormal());
                CU0.Add(FVector2D(A*Radius*.01,Web.Rest[k].Y));
                CU1.Add(FVector2D(Reach,double(i)/(NI-1)));
                CTag.Add(FColor(255,f?255:120,uint8(255*(.55+.45*FMath::SmoothStep(.0,.15,Reach))),0));
                CT.Add(FProcMeshTangent(Side,false));
                if(j&&s<Sides) {
                    const int a=First+(j-1)*(Sides+1)+s,b=a+1,c=a+Sides+1,d=c+1;
                    if(Init) CFaces.Append({a,c,b,b,c,d});
                }
            }
        }
    }
    // A ridge can span a thin plate even when both its spine and
    // outer surface are clear. Press from the solved sheet outwards.
    const FBox RidgeBox(CP.GetData(),CP.Num());
    VisitWebBodies(G,Held,RidgeBox.ShiftBy(Root).ExpandBy(.25),[&](UPrimitiveComponent*,int,FBodyInstance& Body) {
        VisitContactHulls(Body,[&](const auto& Hull,const FTransform& Basis,const FBox& Bounds) {
            const FBox Region=Bounds.ExpandBy(.25).TransformBy(Basis).ShiftBy(-Root);
            if(!RidgeBox.Intersect(Region)) return;
            for(int r=0;r<Spines.Num();++r) {
                V* Ring=CP.GetData()+r*(Sides+1);
                if(!Region.Intersect(FBox(Ring,Sides+1))) continue;
                const V From=Basis.InverseTransformPosition(Root+P[Spines[r]]);
                for(int s=0;s<=Sides;++s) {
                    const V To=Basis.InverseTransformPosition(Root+Ring[s]);
                    Ring[s]+=Basis.TransformVectorNoScale(WebContact(Hull,Bounds,From,To,.25));
                }
            }
        });
    });
    if(Init) Web.Sheet->CreateMeshSection(1,CP,CFaces,CN,CU0,CU1,{},{},CTag,CT,false);
    else Web.Sheet->UpdateMeshSection(1,CP,CN,CU0,CU1,{},{},CTag,CT);
    if(Web.SheetSkin) {
        const V Relative=WindAtStreet()-G.Body->GetPhysicsLinearVelocity();
        Web.SheetSkin->SetScalarParameterValue(TEXT("Airflow"),float(FMath::Clamp(Relative.Size()/1400.,0.,1.)*Growth));
    }
    Web.Sheet->SetVisibility(true);
}

