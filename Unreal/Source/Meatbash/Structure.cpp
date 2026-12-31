#include "Simulation.h"
#include "SupportPolygon.h"
#include "FractureBond.h"
#include "Components/PointLightComponent.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"

void FStreet::BuildFrame(int Index,int Storeys,double Rise)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_BuildFrame);
    // Posts sit just inside the facade. Floor plates stop at the column
    // joints. A post's site, corner and elevation determine its load path.
    const FSite& Building=Sites[Index];
    FPart Steel;
    Steel.Kind=FPart::Post;Steel.Finish=TEXT("oxidized");Steel.Site=Index;
    for(int Corner=0;Corner<4;Corner++) {
        Steel.Angle=Rot(0,90*Corner,0);
        V Axis=Steel.Angle.Vector(),Side=Up^Axis;
        for(int Floor=0;Floor<Storeys;Floor++) {
            double Base=410+Floor*Rise;
            Steel.Size=V(27,27,Rise-26);
            Steel.Center=Building.Center+(Axis+Side)*611+Up*(Base+Rise*.5);
            Add(Steel);
            Steel.Size=V(1188,23,26);
            Steel.Center=Building.Center+Side*611+Up*(Base+Rise-26);
            Add(Steel);
        }
    }
}

void FStreet::Redistribute(int Index)
{
    TArray<V,TInlineAllocator<4>> Seats;
    TArray<UPrimitiveComponent*> Beams;
    for(auto& [M,P]:Parts) if(P.Site==Index) {
        if(P.Kind==FPart::Column||P.Kind==FPart::Pier) Seats.Add(P.Center);
        if(P.Kind==FPart::Post) Beams.Add(M);
    }
    // Process from the foundation upwards. A post needs a seat immediately
    // below it. A lintel needs both end connections at its own elevation.
    Beams.Sort([&](const UPrimitiveComponent& A,const UPrimitiveComponent& B){
        return A.GetComponentLocation().Z<B.GetComponentLocation().Z;
    });
    TArray<V> Joints;
    for(auto* M:Beams) {
        auto& Beam=Parts[M];
        bool Vertical=Beam.Size.Z>Beam.Size.X;
        auto Supports=[&](V At){
            for(const V& Joint:Joints)
                if(FMath::Abs(Joint.Z-At.Z)<55&&V::DistSquared2D(Joint,At)<45*45) return true;
            return false;
        };
        bool Standing;
        if(Vertical) {
            V Base=Beam.Center-Up*Beam.Size.Z*.5;
            Standing=Supports(Base);
            if(Base.Z-Sites[Index].Center.Z<455)
                for(V Seat:Seats) if(V::DistSquared2D(Base,Seat)<44*44) Standing=true;
        } else {
            V D=Beam.Angle.Vector()*611;
            Standing=Supports(Beam.Center+D)&&Supports(Beam.Center-D);
        }
        if(Standing) {
            if(Vertical) Joints.Add(Beam.Center+Up*Beam.Size.Z*.5);
            continue;
        }
        // Removing a bearing supplies no angular impulse. The upper
        // deck can still be in place, only 1.5 cm from this girder.
        // Let gravity, the surviving seat and actual impacts turn it.
        ReleaseMember(M,Beam);
    }
    for(auto& [M,P]:Parts) if(P.Site==Index&&P.Kind==FPart::Retained) {
        bool Supported=false;
        for(auto* Beam:Beams) {
            auto& Post=Parts[Beam];
            if(Post.Kind==FPart::Post&&Post.Size.Z>Post.Size.X&&FMath::Abs(Post.Center.Z-P.Center.Z)<60&&
                V::Dist2D(Post.Center,P.Center)<405) {Supported=true;break;}
        }
        if(!Supported) LoseBearing(M,Seats);
    }
}

bool FSite::IsRoof(const FPart& Piece) const
{
    return Piece.Deck()&&
        FMath::Abs(Piece.Center.Z-Center.Z-Size.Z)<1.;
}

// Both a live hit and a checkpoint replace the same coarse bodies.
void FSite::Resolve()
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_ResolveSite);
    Open=true;
    for(Skin* Curtain:Curtains) Curtain->DestroyComponent();
    Curtains.Reset();
    for(int i=0;i<Instances.Num();i++) {
        auto& Pair=Instances[i];
        if(i==RoofBegin||(i<RoofBegin&&Pair.Key->IsCollisionEnabled())||FittingSlots.Contains(i))
            Pair.Key->UpdateInstanceTransform(Pair.Value,FTransform(FQuat::Identity,Center,V::ZeroVector),true,true,true);
    }
}

// Ground-floor damage leaves the equipment instanced. A roof impact
// or the loss of its supports is what calls for individual bodies.
void FSite::UnbatchRoof()
{
    RoofResolved=true;
    for(int i=HardwareBegin;i<RoofEnd;i++) {
        auto& Pair=Instances[i];
        Pair.Key->UpdateInstanceTransform(Pair.Value,FTransform(FQuat::Identity,Center,V::ZeroVector),true,true,true);
    }
}

bool FSite::Equipment(const FPart& Piece) const
{
    return Piece.Kind==FPart::Prop&&Piece.Center.Z>Center.Z+Size.Z;
}

// The site owns the stable index. The citywide instance number can
// change when a different block is populated first on reload.
bool FSite::RetireTrim(Batch* Concrete,Batch* Lenses,int32 Slot)
{
    if(Slot<RoofEnd||!Instances.IsValidIndex(Slot)||RetiredTrim.Contains(Slot)) return false;
    auto* Pool=Instances[Slot].Key;
    const bool Lens=Slot==StockLensSlot[0]||Slot==StockLensSlot[1];
    if(!Pool||(Lens?(!StockLight||Pool!=Lenses):Pool!=Concrete&&!DoorFitting(Slot)&&!WindowRails.Contains(Slot))) return false;
    if(!Pool->UpdateInstanceTransform(Instances[Slot].Value,
        FTransform(FQuat::Identity,Center,V::ZeroVector),true,true,true)) return false;
    if(Lens) {
        // Two banks share this one light. A second failure cannot
        // switch a dead circuit or either street light back on.
        const int32 OtherLens=StockLensSlot[Slot==StockLensSlot[0]?1:0];
        const bool Last=RetiredTrim.Contains(OtherLens);
        StockLight->SetIntensity(Last?0.f:.5f*StockLight->Intensity);
        if(Last) StockLight->SetVisibility(false);
        else if(Instances.IsValidIndex(OtherLens)&&Instances[OtherLens].Key==Lenses) {
            // Centre the shared source on the surviving panel. Its capsule
            // spans the diffuser and clears the glass by one centimetre.
            FTransform Panel;
            if(Lenses->GetInstanceTransform(Instances[OtherLens].Value,Panel,true)&&Panel.GetScale3D().GetMin()>.001) {
                const V Extent=Panel.GetScale3D()*50.;
                const V Below=Panel.GetLocation()-Panel.GetUnitAxis(EAxis::Z)*(Extent.Z+Extent.X+1.);
                StockLight->SetWorldLocationAndRotation(Below,FRotationMatrix::MakeFromZ(Panel.GetUnitAxis(EAxis::Y)).Rotator());
                StockLight->SetSourceRadius(float(Extent.X));
                StockLight->SetSourceLength(float(2.*(Extent.Y-Extent.X)));
            }
        }
    }
    RetiredTrim.Add(Slot);
    return true;
}

void FSite::ClearTrim(bool RoofOnly)
{
    for(int i=0;i<Instances.Num();i++) {
        if((i>=RoofBegin&&i<RoofEnd)!=RoofOnly) continue;
        auto& Pair=Instances[i];
        // All facade detail follows the bearing structure, including
        // solid rails and mullions. Never revive or remove a coarse body here.
        if(i>=RoofEnd||!Pair.Key->IsPhysicsCollisionEnabled())
            Pair.Key->UpdateInstanceTransform(Pair.Value,FTransform(FQuat::Identity,Center,V::ZeroVector),true,true,true);
    }
    if(RoofOnly) Roof.Reset();
}

// Until the top plate loses its bearing, the roof equipment remains bolted
// down. The load then inherits the linear and angular motion of the plate.
void FStreet::UnseatRoof(int Index,V Velocity,V Spin,const FPart* Struck,double StrikerKg,UPrimitiveComponent* Striker)
{
    auto& Site=Sites[Index];
    const FFractureBond FixtureBond(*this,Anchor);
    TArray<FPart> Release;
    if(!Site.RoofResolved) {
        Site.UnbatchRoof();
        Release=MoveTemp(Site.Roof);
    }
    TArray<UPrimitiveComponent*,TInlineAllocator<12>> Bolted;
    // The four coping runs are axis aligned in the street, but two
    // are quarter turns of the same long, narrow section.
    auto Bounds=[](const FPart& Piece) {
        const V Half=Piece.Size*.5;
        return FBox(-Half,Half).TransformBy(FTransform(Piece.Angle,Piece.Center));
    };
    const FBox Contact=Struck?Bounds(*Struck).ExpandBy(4.):FBox(ForceInit);
    for(auto& [M,Part]:Parts) {
        if(Part.Site!=Index||!Site.Equipment(Part)) continue;
        // A direct blow to the housing also frees its lid and door.
        // On loss of the deck all the remaining fixtures come down.
        if(Struck&&!Contact.Intersect(Bounds(Part))) continue;
        Bolted.Add(M);
    }
    for(auto* Body:Bolted) {
        Release.Add(Parts[Body]);
        Remove(Body);
    }
    if(!Struck) Site.ClearTrim(true);
    if(Release.IsEmpty()) return;
    TArray<FPart> Pieces;
    for(auto& Detail:Release) {
        Detail.Kind=FPart::Loose;
        if(Detail.Finish!=TEXT("cement")) {
            Pieces.Add(Detail);
            continue;
        }
        Detail.Outline={{0,0},{1,0},{1,1},{0,1}};
        // A solid coping separates at the joints between courses.
        // A hollow stair enclosure has four 28 cm walls instead.
        constexpr double Wall=28.;
        if(FMath::Min(Detail.Size.X,Detail.Size.Y)<=2.*Wall+1.) {
            const int Runs=FMath::CeilToInt(Detail.Size.Y/(6.*Detail.Size.X));
            Pieces.Append(Detail.Shear(Runs,Scatter));
            continue;
        }
        for(int Side=0;Side<4;Side++) {
            FPart Shell=Detail;
            Shell.Angle.Yaw+=90.*Side;
            Shell.Size.X=Wall;
            Shell.Size.Y=Side%2?Detail.Size.X-2.*Wall-1.:Detail.Size.Y;
            Shell.Center+=Shell.Angle.Vector()*((Side%2?Detail.Size.Y:Detail.Size.X)-Wall)*.5;
            Pieces.Append(Shell.Divide(2,2,Scatter));
        }
    }
    if(Struck&&StrikerKg>0.) {
        double Mass=0.;
        for(const auto& Piece:Pieces) Mass+=Piece.Kilograms();
        Velocity*=StrikerKg/(StrikerKg+Mass);
        // Chaos stopped the normal motion against a fixed base. After
        // bolt failure both bodies retain a common normal velocity.
        if(Striker) {
            Striker->AddImpulse(Velocity,NAME_None,true);
            UE_LOG(LogTemp,Display,TEXT("Fixture yield %.1f kg, striker %.1f kg, retained %s cm/s"),
                Mass,StrikerKg,*Velocity.ToCompactString());
        }
    }
    UE_LOG(LogTemp,Display,TEXT("Roof equipment unseated at site %d at %.3f"),Index,Time);
    const V Pivot=Site.Center+Up*Site.Size.Z;
    // Cook each run of cut coping or stairwell walls before registering
    // it. Interleaved flashings and other fittings keep their own slots.
    for(int First=0;First<Pieces.Num();) {
        int Stop=First+1;
        if(!Pieces[First].Outline.IsEmpty())
            while(Stop<Pieces.Num()&&!Pieces[Stop].Outline.IsEmpty()) ++Stop;
        const auto Faces=PrepareWalls(MakeArrayView(Pieces.GetData()+First,Stop-First));
        for(int i=First;i<Stop;++i) {
            const auto& Piece=Pieces[i];
            Add(Piece,Velocity+(Spin^(Piece.Center-Pivot)),Spin,nullptr,nullptr,Faces.IsEmpty()?nullptr:Faces[i-First]);
        }
        First=Stop;
    }
    FixtureBond.TransferRetired(*this,[&](const FPart& Piece) {
        return Piece.Site==Index&&Piece.Kind==FPart::Loose;
    });
}

void FStreet::LoseBearing(UPrimitiveComponent* M,TConstArrayView<V> Seats)
{
    auto& Part=Parts[M];
    Part.Kind=FPart::FallingSpan;
    Part.Wear=0;
    Part.BendLimit=Tune.BreakingSpeed(Part);
    if(Part.Masonry()) M->SetPhysMaterialOverride(RubbleContact);
    Solid(M,true,Part.Kilograms());
    Part.ContactMass=M->GetMass();
    // The last pier or pair of piers carries the inner edge. Gravity
    // turns a released course about the closest point on its lower bed.
    // The bearing cannot pull it sideways if the last pier is gone.
    V Spin=V::ZeroVector,Velocity=V::ZeroVector;
    if(!Seats.IsEmpty()&&Tune.BearingSlip>0) {
        const auto Basis=M->BodyInstance.GetMassSpaceToWorldSpace();
        const V Mass=Basis.GetLocation();
        const V Bearing=Seats.Num()==1?Flat(Seats[0]):FMath::ClosestPointOnSegment(Flat(Mass),Flat(Seats[0]),Flat(Seats[1]));
        V Pivot=Bearing+Up*(Mass.Z-.5*Part.Size.Z);
        if(Part.HasWindows()) {
            // The edge may slope. Exclude the cut sides and upper bed.
            double Best=DBL_MAX;
            for(int i=0;i<Part.Outline.Num();i++) {
                const auto A=Part.Outline[i],B=Part.Outline[(i+1)%Part.Outline.Num()];
                if(A.Y>.45||B.Y>.45) continue;
                auto Toe=[&](FVector2D Q) {
                    return Part.Center+Part.Angle.RotateVector(V(-.5,Q.X-.5,Q.Y-.5)*Part.Size);
                };
                const V Start=Toe(A),End=Toe(B);
                const V At=FMath::ClosestPointOnSegment(Flat(Start),Flat(End),Bearing);
                const double D=V::DistSquared2D(At,Bearing);
                if(D>=Best) continue;
                Pivot=FMath::Lerp(Start,End,V::Dist2D(Start,At)/FMath::Max(.01,V::Dist2D(Start,End)));
                Best=D;
            }
        }
        // Parallel-axis theorem, using the solver's actual compound inertia.
        const V Arm=Mass-Pivot;
        const V Axis=Up^Dir(Arm);
        // A clipped bay's principal axes can turn within the wall.
        const V LocalAxis=Basis.InverseTransformVectorNoScale(Axis);
        const double Radius2=Arm.SizeSquared()+(LocalAxis|(M->BodyInstance.GetBodyInertiaTensor()*LocalAxis))/Part.ContactMass;
        const double FreeSpeed=FMath::Sqrt(2.*Tune.Gravity*Tune.BearingSlip);
        Spin=Axis*(FreeSpeed*Arm.Size2D()/FMath::Max(1.,Radius2));
        Velocity=Spin^Arm;
    }
    M->SetPhysicsAngularVelocityInRadians(Spin);
    SetDebrisDrag(M,Part);
    M->SetPhysicsLinearVelocity(Velocity);
    if(Sites[Part.Site].IsRoof(Part)) UnseatRoof(Part.Site,Velocity,Spin);
}

namespace {
using FWallMembers=TArray<UPrimitiveComponent*,TInlineAllocator<16>>;

// SharedCut works in the YZ plane. Separate planes, returns and panes
// cannot transmit a reaction through coincident projected edges.
bool SameCourse(const FPart& A,const FPart& B)
{
    return A.Angle.Equals(B.Angle,.0001)&&
        FMath::Abs((B.Center-A.Center)|A.Angle.Vector())<.5*(A.Size.X+B.Size.X);
}

void FollowCuts(const FStreet& Street,FWallMembers& Reached,FWallMembers& Remaining)
{
    for(int i=0;i<Reached.Num()&&!Remaining.IsEmpty();++i) {
        const FPart& At=Street.Parts.FindChecked(Reached[i]);
        for(int j=Remaining.Num()-1;j>=0;--j) {
            const FPart& Next=Street.Parts.FindChecked(Remaining[j]);
            V Joint=Next.Center;
            if(At.Outline.IsEmpty()||Next.Outline.IsEmpty()||
               !SameCourse(At,Next)||FPart::SharedCut(At,Next,0.,Joint)<=0.) continue;
            Reached.Add(Remaining[j]);
            Remaining.RemoveAtSwap(j);
        }
    }
}

double JointDepth(const FPart& A,const FPart& B)
{
    const double Offset=FMath::Abs((A.Center-B.Center)|A.Angle.Vector());
    return FMath::Min(FMath::Min(A.Size.X,B.Size.X),.5*(A.Size.X+B.Size.X)-Offset);
}

// The same level bed can fail between courses or under the lowest
// course. The resisting moment uses only the actual strips of mortar.
struct FLevelBed {
    double Low=DBL_MAX,High=-DBL_MAX,Area=0.,FirstMoment=0.;
    void Add(double A,double B,double Face) {
        Low=FMath::Min(Low,FMath::Min(A,B));
        High=FMath::Max(High,FMath::Max(A,B));
        Area+=Face;
        FirstMoment+=.5*(A+B)*Face;
    }
    bool Holds(double Mass,double Moment,double Gravity,double Pull) const {
        if(Area<=0.) return false;
        const double Line=Moment/Mass;
        if(Line>=Low&&Line<=High) return true;
        const double Toe=Line<Low?Low:High;
        return FMath::Abs(Moment-Mass*Toe)*Gravity<=Pull*FMath::Abs(FirstMoment-Area*Toe);
    }
};

// First check the whole section about its remaining feet. If those
// hold, a narrow return can still be carrying an entire side by itself.
// Leave the failed branch in Upper and check the rest again without it.
bool HoldsBrickwork(const FStreet& Street,const FWallMembers& Footings,FWallMembers& Upper,FWallMembers& Pending,double Pull)
{
    if(Footings.IsEmpty()) return false;
    const auto& First=Street.Parts.FindChecked(Upper[0]);
    const V Across=Up^First.Angle.Vector();
    auto Along=[&](V P){return (P-First.Center)|Across;};
    struct FLoad {
        int Parent=-1,Begin=-1,Low=MAX_int32,Next=0;
        double Kg=0.,Moment=0.;
        TPair<V,V> Edge;
    };
    TArray<FLoad,TInlineAllocator<16>> Nodes;
    Nodes.SetNum(Upper.Num());
    // The signed normal load can shift half the span before mortar
    // on the far edge must take tension. A hanging joint has to
    // carry that normal load in tension even with no bending.
    auto Stress=[&](const FPart& Cell,const FPart& Base,const TPair<V,V>& Edge,double Kg,double FirstKg) {
        const V Mid=(Edge.Key+Edge.Value)*.5;
        const V Seam=Edge.Value-Edge.Key;
        const double Length=Seam.Size();
        V Normal=(Cell.Angle.Vector()^Seam)/Length;
        if(((Cell.MassCenter()-Mid)|Normal)<0.) Normal=-Normal;
        const double Torque=FMath::Abs(FirstKg-Kg*Along(Mid))*Street.Tune.Gravity;
        const double Force=Kg*Street.Tune.Gravity*Normal.Z;
        return (2.*Torque/Length-Force)/(Length*JointDepth(Cell,Base));
    };
    int Root=-1,Seats=0;
    const FPart* Support=nullptr;
    TPair<V,V> Seat;
    bool Level=true;
    double Mass=0.,Moment=0.;
    FLevelBed Bed;
    for(int i=0;i<Upper.Num();++i) {
        const auto& Cell=Street.Parts.FindChecked(Upper[i]);
        const V Centre=Cell.MassCenter();
        auto& Node=Nodes[i];
        Node.Kg=Cell.Kilograms();
        Node.Moment=Node.Kg*Along(Centre);
        Mass+=Node.Kg;
        Moment+=Node.Moment;
        for(auto* Base:Footings) {
            const auto& Pier=Street.Parts.FindChecked(Base);
            if(!SameCourse(Pier,Cell)) continue;
            TPair<V,V> Edge;
            V At=Cell.Center;
            const double Width=FPart::SharedCut(Pier,Cell,0.,At,&Edge);
            if(Width<=0.) continue;
            Root=i;
            ++Seats;
            Seat=Edge;
            Support=&Pier;
            Node.Low=-1; // Independent route into a footing.
            Level&=FMath::Abs(Edge.Key.Z-Edge.Value.Z)<=.001&&At.Z<Centre.Z&&At.Z>Pier.MassCenter().Z;
            Bed.Add(Along(Edge.Key),Along(Edge.Value),Width*JointDepth(Pier,Cell));
        }
    }
    if(Root<0) return false;
    if(Seats==1) {
        if(Stress(Street.Parts.FindChecked(Upper[Root]),*Support,Seat,Mass,Moment)>Pull) return false;
    } else if(Level&&!Bed.Holds(Mass,Moment,Street.Tune.Gravity,Pull)) return false;
    if(Upper.Num()==1) return true;

    // Depth-first order makes each branch contiguous. Low is the
    // earliest visit reachable without going back over its parent
    // joint. Only a bridge with no other footing carries the full load.
    TArray<int,TInlineAllocator<16>> Order;
    Nodes[Root].Begin=Order.Add(Root);
    int Begin=-1,End=-1;
    double Worst=Pull;
    for(int i=Root;i>=0;) {
        auto& Node=Nodes[i];
        const auto& Cell=Street.Parts.FindChecked(Upper[i]);
        if(Node.Next<Upper.Num()) {
            const int j=Node.Next++;
            auto& Next=Nodes[j];
            if(j==i||j==Node.Parent||Next.Begin>Node.Begin) continue;
            const auto& Other=Street.Parts.FindChecked(Upper[j]);
            V At=Cell.Center;
            TPair<V,V> Edge;
            if(!SameCourse(Cell,Other)||FPart::SharedCut(Cell,Other,0.,At,&Edge)<=0.) continue;
            if(Next.Begin>=0) {
                Node.Low=FMath::Min(Node.Low,Next.Begin);
                continue;
            }
            Next.Parent=i;
            Next.Begin=Order.Add(j);
            Next.Edge=Edge;
            i=j;
            continue;
        }
        i=Node.Parent;
        if(i<0) break;
        auto& Parent=Nodes[i];
        Parent.Kg+=Node.Kg;
        Parent.Moment+=Node.Moment;
        Parent.Low=FMath::Min(Parent.Low,Node.Low);
        if(Node.Low<=Parent.Begin) continue;

        const double Required=Stress(Cell,Street.Parts.FindChecked(Upper[i]),Node.Edge,Node.Kg,Node.Moment);
        if(Required>Worst) {
            Worst=Required;
            Begin=Node.Begin;
            End=Order.Num();
        }
    }
    if(Begin<0) return true;
    FWallMembers Broken;
    for(int i=0;i<Order.Num();++i)
        (i>=Begin&&i<End?Broken:Pending).Add(Upper[Order[i]]);
    Upper=MoveTemp(Broken);
    return false;
}

// Test a floor remnant against the actual lengths of the surviving
// perimeter seats. The authored slab stops 2 cm inside the masonry.
// Only a matching outer edge can bear there, never the rim of a hole.
using FReactions=TArray<V,TInlineAllocator<24>>;
void FloorSeats(const FPart& Plate,const FPart& Wall,FReactions& Seats)
{
    const V Across=Up^Wall.Angle.Vector();
    const V Offset=Plate.Center-Wall.Center;
    auto ToWall=[&](FVector2D P) {
        return Wall.Angle.UnrotateVector(Offset+
            Plate.Angle.RotateVector(V(0.,P.X-.5,P.Y-.5)*Plate.Size));
    };
    V A=ToWall(Plate.Outline.Last());
    for(auto Corner:Plate.Outline) {
        const V B=ToWall(Corner);
        if(FMath::Max(FMath::Abs(A.X),FMath::Abs(B.X))<=.5*Wall.Size.X+2.01) {
            const double Low=FMath::Max(-.5*Wall.Size.Y,FMath::Min(A.Y,B.Y));
            const double High=FMath::Min(.5*Wall.Size.Y,FMath::Max(A.Y,B.Y));
            if(High-Low>.001) {
                Seats.Add(Wall.Center+Across*Low);
                Seats.Add(Wall.Center+Across*High);
            }
        }
        A=B;
    }
}
}

// Resolve the connected wall before releasing any of it. Only a
// finite bed counts. A corner resting on a point is not a bond.
void FStreet::CheckWallSupport(const FPart& Cut)
{
    if(!Sites.IsValidIndex(Cut.Site)||Cut.Outline.IsEmpty()||!Cut.Facing.IsEmpty()||
       FMath::Abs(Cut.Angle.Quaternion().GetAxisZ().Z-1.)>.0001) return;
    const auto& Site=Sites[Cut.Site];
    FWallMembers Candidates,Footings;
    for(const auto& [Body,Piece]:Parts) {
        if(Piece.Site!=Cut.Site) continue;
        if(Piece.Kind==FPart::Floor&&Piece.Outline.IsEmpty()&&Piece.Finish==TEXT("cement"))
            Footings.Add(Body);
        if(Piece.Kind==FPart::Wall&&Piece.Finish==Cut.Finish&&Piece.Facing.IsEmpty()&&
           Piece.Masonry()&&!Piece.Outline.IsEmpty()&&SameCourse(Cut,Piece)) Candidates.Add(Body);
    }
    if(Candidates.IsEmpty()) return;
    const V Across=Up^Cut.Angle.Vector();
    auto Along=[&](V P){return (P-Cut.Center)|Across;};
    // At the foundation, measure the pavement joint instead of assuming
    // it holds. A separate intact floor still supplies its own support.
    auto Grounded=[&](const FPart& Piece,FLevelBed* Foundation=nullptr) {
        auto Bed=[&](FVector2D Corner) {
            return Piece.Center+Piece.Angle.RotateVector(V(0.,Corner.X-.5,Corner.Y-.5)*Piece.Size);
        };
        V A=Bed(Piece.Outline.Last());
        for(auto Corner:Piece.Outline) {
            const V B=Bed(Corner);
            if(FMath::Abs(A.Z-B.Z)<.001&&((B-A)|(Up^Piece.Angle.Vector()))>.001) {
                if(Site.Open&&FMath::Abs(A.Z-Site.Center.Z)<.01) {
                    if(!Foundation) return true;
                    Foundation->Add(Along(A),Along(B),V::Dist(A,B)*Piece.Size.X);
                } else for(auto* Member:Footings) {
                    const auto& Base=Parts[Member];
                    if(FMath::Abs(A.Z-Base.Center.Z-.5*Base.Size.Z)>.01) continue;
                    const V Mid=Base.Angle.UnrotateVector(.5*(A+B)-Base.Center);
                    if(FMath::Abs(Mid.X)<.5*Base.Size.X&&FMath::Abs(Mid.Y)<.5*Base.Size.Y) return true;
                }
            }
            A=B;
        }
        return false;
    };
    // Trace only the course that just lost material. A separate sill
    // mounted to a jamb has its own bearing into the wall behind it.
    FWallMembers Affected;
    for(int j=Candidates.Num()-1;j>=0;--j) {
        const FPart& Piece=Parts[Candidates[j]];
        V Point=Cut.Center;
        if(FPart::SharedCut(Cut,Piece,0.,Point)<=0.&&FPart::MortarContact(Cut,Piece,Point)<=0.) continue;
        Affected.Add(Candidates[j]);
        Candidates.RemoveAtSwap(j);
    }
    FollowCuts(*this,Affected,Candidates);
    FWallMembers Seated,Free;
    for(auto* Member:Affected) (Grounded(Parts[Member])?Seated:Free).Add(Member);
    if(Seated.IsEmpty()&&!Grounded(Cut)) return;
    if(Cut.Finish!=TEXT("brick")) {
        FollowCuts(*this,Seated,Free);
        for(auto* Member:Free) ReleaseMember(Member,Parts[Member]);
        return;
    }
    // 1 MPa = 10,000 kg/(cm s^2). Check the ground joint only after
    // weaker branches have shed their weight from the surviving wall.
    const double Pull=10000.*Tune.BedTension*Tune.BendScale(Cut);
    auto HoldsBase=[&](const FWallMembers& Group) {
        FLevelBed Foundation;
        double Mass=0.,Moment=0.;
        for(auto* Member:Group) {
            const auto& Cell=Parts.FindChecked(Member);
            if(Grounded(Cell,&Foundation)) return true;
            const double Kg=Cell.Kilograms();
            Mass+=Kg;
            Moment+=Kg*Along(Cell.MassCenter());
        }
        return Foundation.Holds(Mass,Moment,Tune.Gravity,Pull);
    };
    FWallMembers Standing=Seated;
    // Discover the whole connected piece before replacing either of
    // its faces. Two isolated islands on the same footing must never
    // pick up a new connection just because they fell together.
    while(!Free.IsEmpty()||!Standing.IsEmpty()) {
        const bool Base=Free.IsEmpty();
        auto& Remaining=Base?Standing:Free;
        FWallMembers Island;
        Island.Add(Remaining.Pop(EAllowShrinking::No));
        FollowCuts(*this,Island,Remaining);
        if(Base) {
            if(HoldsBase(Island)) continue;
        } else if(HoldsBrickwork(*this,Seated,Island,Free,Pull)) {
            Standing.Append(Island);
            continue;
        }
        if(Island.Num()>=2&&Island.Num()<=255) {
            FPart First=Parts.FindChecked(Island[0]);
            First.Kind=FPart::Loose;
            FBrickJoint Bed;
            Bed.Seat=FTransform(First.Angle,First.Center);
            // A corner can have both a head joint and a bed joint.
            // Retain every shared edge, including the return path.
            for(int i=1;i<Island.Num();++i) {
                auto& Link=Bed.Links.AddDefaulted_GetRef();
                Link.Other=Parts.FindChecked(Island[i]);
                Link.Other.Kind=FPart::Loose;
                const V Gap=Bed.Seat.InverseTransformPosition(Link.Other.Center);
                Link.Offset=FVector2D(Gap.Y,Gap.Z);
                V At=Link.Other.Center;
                for(int j=0;j<i;++j) if(FPart::SharedCut(Bed.Cell(First,j),Link.Other,0.,At)>.001)
                    Link.Beds.Add({j,0.f});
            }
            if(auto* Pair=Add(First,V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&Bed)) {
                const FFractureBond Hooked(*this,Island.Contains(Anchor)?Anchor:nullptr);
                for(auto* Member:Island) {
                    TArray<USceneComponent*> Children;
                    Member->GetChildrenComponents(false,Children);
                    for(auto* Child:Children) {
                        auto* Surface=Cast<UPrimitiveComponent>(Child);
                        const auto* Stain=Surface?Parts.Find(Surface):nullptr;
                        if(Stain&&Stain->Kind==FPart::Stain)
                            Child->AttachToComponent(Pair,FAttachmentTransformRules::KeepWorldTransform);
                    }
                    Remove(Member);
                }
                Hooked.TransferRetired(*this,[&](const FPart& Piece){return &Piece==Parts.Find(Pair);});
                CaptureRelease(MakeArrayView(&Pair,1));
                continue;
            }
        }
        for(auto* Member:Island) ReleaseMember(Member,Parts[Member]);
    }
}

// Project only the head and sill edges of the cut polygons. Their
// bounding boxes can overlap even when the masonry at the joint does not.
static bool BedsOverlap(const FPart& Upper,const FPart& Lower)
{
    const V Offset=Upper.Angle.UnrotateVector(Lower.Center-Upper.Center);
    if(FMath::Abs(Offset.Y)>=.5*(Upper.Size.Y+Lower.Size.Y)) return false;
    auto Edge=[](const FPart& Panel,FVector2D A) {
        return FVector2D((A.X-.5)*Panel.Size.Y,(A.Y-.5)*Panel.Size.Z);
    };
    auto A=Edge(Upper,Upper.Outline.Last());
    for(auto Corner:Upper.Outline) {
        auto B=Edge(Upper,Corner);
        // Wall outlines are counterclockwise. The sill runs to the
        // right and the head to the left. Skip the steep cut sides.
        if(B.X-A.X>FMath::Abs(B.Y-A.Y)) {
            const FVector2D Shift(Offset.Y,Offset.Z);
            auto C=Shift+Edge(Lower,Lower.Outline.Last());
            for(auto Point:Lower.Outline) {
                const auto D=Shift+Edge(Lower,Point);
                const double Start=FMath::Max(A.X,D.X),End=FMath::Min(B.X,C.X);
                if(C.X-D.X>FMath::Abs(C.Y-D.Y)&&End-Start>.001) {
                    const double At=.5*(Start+End);
                    const double Sill=FMath::Lerp(A.Y,B.Y,(At-A.X)/(B.X-A.X));
                    const double Head=FMath::Lerp(D.Y,C.Y,(At-D.X)/(C.X-D.X));
                    if(FMath::Abs(Sill-Head)<42.) return true;
                }
                C=D;
            }
        }
        A=B;
    }
    return false;
}

void FStreet::FailureFront()
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_FailureFront);
    if(Failing.IsEmpty()) return;
    for(auto It=Failing.CreateIterator();It;++It) {
        const int SiteId=*It;
        const FSite& Building=Sites[SiteId];
        const V Base=Building.Center;
        TArray<V,TInlineAllocator<4>> Seats;
        TArray<UPrimitiveComponent*> Hanging;
        TArray<UPrimitiveComponent*> Transferring;
        V Tip=V::ZeroVector;
        double Lowest=DBL_MAX,LowestDeck=DBL_MAX;
        FBox BearingBounds(ForceInit);
        auto Storey=[&](const FPart& Piece) {
            if(Piece.HasWindows()) {
                const int Levels=FMath::RoundToInt((Building.Size.Z-410)/313.333333);
                return Levels-1-FMath::FloorToInt((Piece.UV.A+.5*Piece.UV.G)*Levels);
            }
            double Bottom=Piece.Center.Z-Base.Z-(!Piece.Deck()&&Piece.Size.Z>80?Piece.Size.Z*.5:0.);
            return FMath::RoundToInt((Bottom-410)/313.333333);
        };
        for(auto& [M,Part]:Parts) if(Part.Site==SiteId) {
            if(Part.Kind==FPart::Pier||Part.Kind==FPart::Retained||
               (Part.Kind==FPart::Post&&Part.Size.Z>Part.Size.X))
                BearingBounds+=M->Bounds.GetBox();
            if(Part.Kind==FPart::Pier) {Seats.Add(Part.Center);Tip-=Flat(Part.Center-Base);}
            if(Part.Kind==FPart::Hanging) {
                Hanging.Add(M);
                const double Level=Storey(Part);
                Lowest=FMath::Min(Lowest,Level);
                if(Part.Outline.IsEmpty()&&Part.Deck()) LowestDeck=FMath::Min(LowestDeck,Level);
            } else if(Part.Kind==FPart::FallingSpan) Transferring.Add(M);
        }
        if(Hanging.IsEmpty()) {It.RemoveCurrent();continue;}
        Tip=Tip.IsNearlyZero()?Dir(Player.Pos()-Base):Dir(Tip);
        // Fractured pieces no longer carry load. Unbroken pieces must slip
        // or rotate before the next level can follow them down.
        TArray<const FPart*,TInlineAllocator<24>> Bearings;
        for(auto* M:Transferring) {
            const FPart& Piece=Parts[M];
            if(!Piece.BearingKnown||Storey(Piece)!=Lowest-1||Piece.Size.Z<80||Piece.Deck()) continue;
            const V Gap=Piece.Center-M->GetComponentLocation();
            if(Gap.Z<42&&Gap.Size2D()<55&&M->GetPhysicsLinearVelocity().Z>-190&&Piece.Wear<.24) {
                BearingBounds+=M->Bounds.GetBox();
                Bearings.Add(&Piece);
            }
        }
        // As at the foundation, a full slab needs a reaction on
        // both sides of its centre. Even the combined outer bounds
        // of the surviving seats cannot bear a load beyond them.
        FWallMembers HeldRow;
        if(Bearings.Num()>=3) {
            if(LowestDeck==Lowest) {
                if(BearingBounds.IsInsideOrOnXY(Base)) continue;
            } else {
                // With no continuous slab a reaction must reach this
                // particular wall. Start at its original bearing strips,
                // using the same allowed slip and wear as above.
                FWallMembers Free,Plates;
                for(auto* M:Hanging) {
                    const auto& Upper=Parts[M];
                    if(Storey(Upper)!=Lowest) continue;
                    if(Upper.Deck()) {Plates.Add(M);continue;}
                    const bool Seated=Upper.HasWindows()&&Bearings.ContainsByPredicate([&](const FPart* Lower) {
                        return Lower->HasWindows()&&SameCourse(Upper,*Lower)&&BedsOverlap(Upper,*Lower);
                    });
                    if(Seated) HeldRow.Add(M);
                    else Free.Add(M);
                }
                FollowCuts(*this,HeldRow,Free);
                // Punching a floor removes the plug, not the load path
                // around it. Each disconnected island needs reactions on
                // both sides of its own centre of mass.
                while(!Plates.IsEmpty()) {
                    FWallMembers Ring;
                    Ring.Add(Plates.Pop(EAllowShrinking::No));
                    FollowCuts(*this,Ring,Plates);
                    FReactions Reaction;
                    double Kg=0.;
                    V Moment=V::ZeroVector;
                    for(auto* Body:Ring) {
                        const FPart& Piece=Parts[Body];
                        const double Mass=Piece.Kilograms();
                        Moment+=Mass*Piece.MassCenter();
                        Kg+=Mass;
                        for(auto* Lower:Bearings) if(Lower->HasWindows()) FloorSeats(Piece,*Lower,Reaction);
                    }
                    if(Kg>0.) for(auto& Point:Reaction) Point-=Moment/Kg;
                    if(Kg<=0.||!SupportsGravity(Reaction)) Free.Append(Ring);
                }
                Hanging.Reset();
                Hanging.Append(Free);
            }
        }
        // Only the storey losing its support needs individual hulls.
        // A skew load opens the slimmest sections above and below a
        // window. Its glass cannot hold the separating head and sill.
        for(int k=Hanging.Num()-1;k>=0;k--) {
            const FPart& Course=Parts[Hanging[k]];
            if(Storey(Course)!=Lowest) continue;
            TArray<FPart> LostPanes;
            TArray<V> OpenBeds;
            auto Sections=Course.SplitBays(Tune,Tip,&LostPanes,Seats,&OpenBeds);
            if(Sections.IsEmpty()) continue;
            // The first grit comes off before the panel lands. Leave
            // the rest of the same fragment budget for the broken sash.
            const V Out=Course.Angle.Vector();
            const double SlipSpeed=FMath::Sqrt(2.*Tune.Gravity*Tune.BearingSlip);
            for(const V& Joint:OpenBeds) {
                if(Course.Spall()==ESpall::Brick) ShedBed(Joint,Course.Angle.Quaternion(),V::ZeroVector,SlipSpeed,1);
                else Eject(Joint,(Tip+Out-Up)*(.5*SlipSpeed),3,Course.Spall());
            }
            for(const auto& Pane:LostPanes)
                Eject(Pane.Center,Tip*127.+Out*83.-Up*51.,6,ESpall::Glass);
            Remove(Hanging[k]);
            Hanging.RemoveAtSwap(k);
            // Finish this row before releasing its bearings. Keep the
            // same actor and material order through registration.
            const auto BayFaces=PrepareWalls(Sections);
            for(int i=0;i<Sections.Num();++i)
                Hanging.Add(Add(Sections[i],V::ZeroVector,V::ZeroVector,nullptr,nullptr,BayFaces[i]));
        }
        // A fire escape remains at its windows until the anchors on
        // that level pull out. Do not release upper floors in advance.
        for(auto& [M,Fixture]:Parts) {
            if(Fixture.Site!=SiteId||Fixture.Kind!=FPart::Prop||!Fixture.FireEscape()) continue;
            const int Level=FMath::FloorToInt((Fixture.Center.Z-Base.Z-410.)/(940./3.));
            if(Level!=Lowest) continue;
            const bool Supported=HeldRow.ContainsByPredicate([&](UPrimitiveComponent* Bay) {
                const auto& Panel=Parts[Bay];
                if(!Panel.Angle.Vector().Equals(Fixture.Angle.Vector(),.0001)) return false;
                const double Along=Panel.Angle.UnrotateVector(Fixture.Center-Panel.Center).Y;
                return FMath::Abs(Along)<.5*(Fixture.Size.Y+Panel.Size.Y);
            });
            if(!Supported) Unbolt(M,Fixture);
        }
        if(Hanging.IsEmpty()) continue;
        int Released=0;
        for(auto* M:Hanging) {
            auto& Piece=Parts[M];
            if(Storey(Piece)!=Lowest) continue;
            bool Attached=false;
            if(!Piece.Deck()&&Piece.Size.Z>80) {
                for(V Seat:Seats) if(V::Dist2D(Piece.Center,Seat)<405) {
                    // A pier only supports the wall if its upright still exists.
                    for(const auto& Pair:Parts) {
                        auto& Post=Pair.Value;
                        if(Post.Site==SiteId&&Post.Kind==FPart::Post&&Post.Size.Z>Post.Size.X&&
                            V::Dist2D(Post.Center,Seat)<40&&FMath::Abs(Piece.Center.Z-Post.Center.Z)<60) {Attached=true;break;}
                    }
                    if(Attached) break;
                }
            }
            if(Attached) {Piece.Kind=FPart::Retained;continue;}
            LoseBearing(M,Seats);Released++;
        }
        UE_LOG(LogTemp,Display,TEXT("Loss of bearing at site %d level %d freed %d members"),SiteId,int(Lowest),Released);
        Dirty=true;
    }
}

