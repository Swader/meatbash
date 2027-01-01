#include "Simulation.h"
#include "SupportPolygon.h"
#include "FractureBond.h"
#include "Misc/ScopeExit.h"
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
    // Store just the crown in the existing retirement list. Its
    // pickets are welded to it and must disappear on reload as well.
    const auto* Rail=Balconies.FindByPredicate([Slot](FIntPoint Pair){return Pair.Y==Slot;});
    if(!Pool||(Lens?(!StockLight||Pool!=Lenses):Pool!=Concrete&&!DoorFitting(Slot)&&!WindowRails.Contains(Slot)&&!Rail)) return false;
    if(Rail) for(int i=Rail->X+1;i<Slot;++i)
        if(Instances[i].Key!=Pool||!Pool->UpdateInstanceTransform(Instances[i].Value,
            FTransform(FQuat::Identity,Center,V::ZeroVector),true,false,true)) return false;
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

static void BearingMotion(const FStreetTuning& Tune,UPrimitiveComponent* M,const FPart& Part,
    TConstArrayView<V> Seats,V& Spin,V& Velocity,const FStreet::FBrickJoint* Joint=nullptr)
{
    // The last pier or pair of piers carries the inner edge. Gravity
    // turns a released course about the closest point on its lower bed.
    // The bearing cannot pull it sideways if the last pier is gone.
    if(!Seats.IsEmpty()&&Tune.BearingSlip>0) {
        const auto Basis=M->BodyInstance.GetMassSpaceToWorldSpace();
        const V Mass=Basis.GetLocation();
        const V Bearing=Seats.Num()==1?Flat(Seats[0]):FMath::ClosestPointOnSegment(Flat(Mass),Flat(Seats[0]),Flat(Seats[1]));
        // PunchPlate puts the slab's thickness on local X.
        const double Bed=Part.Deck()&&!Part.Outline.IsEmpty()?Part.Center.Z-.5*Part.Size.X:Mass.Z-.5*Part.Size.Z;
        V Pivot=Bearing+Up*Bed;
        if(Part.HasWindows()||Joint) {
            // Search the lower bed of the entire section. A jamb and
            // the header can share a projection with the sill below.
            const int Count=Joint?Joint->Links.Num()+1:1;
            double Bottom=Part.Center.Z-.5*Part.Size.Z;
            if(Joint) for(const auto& Link:Joint->Links)
                Bottom=FMath::Min(Bottom,Link.Other.Center.Z-.5*Link.Other.Size.Z);
            double Best=DBL_MAX;
            for(int k=0;k<Count;++k) {
                const auto& Cell=Joint?Joint->Cell(Part,k):Part;
                auto Toe=[&](FVector2D Q) {
                    return Cell.Center+Cell.Angle.RotateVector(V(-.5,Q.X-.5,Q.Y-.5)*Cell.Size);
                };
                for(int i=0;i<Cell.Outline.Num();i++) {
                    const auto A=Cell.Outline[i],B=Cell.Outline[(i+1)%Cell.Outline.Num()];
                    if(Joint?A.X>=B.X:A.Y>.45||B.Y>.45) continue;
                    const V Start=Toe(A),End=Toe(B);
                    const V At=FMath::ClosestPointOnSegment(Bearing,Flat(Start),Flat(End));
                    const V Contact=FMath::Lerp(Start,End,V::Dist2D(Start,At)/FMath::Max(.01,V::Dist2D(Start,End)));
                    const double D=V::DistSquared2D(At,Bearing)+(Joint?FMath::Square(Contact.Z-Bottom):0.);
                    if(D>=Best) continue;
                    Pivot=Contact;
                    Best=D;
                }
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
}

void FStreet::LoseBearing(UPrimitiveComponent* M,TConstArrayView<V> Seats)
{
    auto& Part=Parts[M];
    Part.Kind=FPart::FallingSpan;
    Part.Wear=0;
    Part.BendLimit=Tune.BreakingSpeed(Part);
    if(Part.Masonry()) M->SetPhysMaterialOverride(RubbleContact.Loose);
    Solid(M,true,Part.Kilograms());
    Part.ContactMass=M->GetMass();
    V Spin=V::ZeroVector,Velocity=V::ZeroVector;
    BearingMotion(Tune,M,Part,Seats,Spin,Velocity);
    M->SetPhysicsAngularVelocityInRadians(Spin);
    SetDebrisDrag(M,Part);
    M->SetPhysicsLinearVelocity(Velocity);
    if(Sites[Part.Site].IsRoof(Part)) UnseatRoof(Part.Site,Velocity,Spin);
}

namespace {
using FWallMembers=TArray<UPrimitiveComponent*,TInlineAllocator<16>>;
using FIntactBays=TMap<UPrimitiveComponent*,TArray<FPart>>;

// SharedCut works in the YZ plane. Separate planes, returns and panes
// cannot transmit a reaction through coincident projected edges.
bool SameCourse(const FPart& A,const FPart& B)
{
    return A.Angle.Equals(B.Angle,.0001)&&
        FMath::Abs((B.Center-A.Center)|A.Angle.Vector())<.5*(A.Size.X+B.Size.X);
}

bool SlabHolds(const FPart& Plate,const FPart& Wall);

void FollowCuts(const FStreet& Street,FWallMembers& Reached,FWallMembers& Remaining)
{
    for(int i=0;i<Reached.Num()&&!Remaining.IsEmpty();++i) {
        const FPart& At=Street.Parts.FindChecked(Reached[i]);
        // A sill can retain its pane. The pane cannot carry the lintel.
        if(At.Glazing()) continue;
        for(int j=Remaining.Num()-1;j>=0;--j) {
            const FPart& Next=Street.Parts.FindChecked(Remaining[j]);
            if(At.Deck()!=Next.Deck()) {
                const FPart& Wall=At.Deck()?Next:At;
                if(Wall.Outline.IsEmpty()||!Wall.Masonry()||!SlabHolds(At.Deck()?At:Next,Wall)) continue;
            } else {
                V Joint=Next.Center;
                if(At.Outline.IsEmpty()||Next.Outline.IsEmpty()||
                   !SameCourse(At,Next)||FPart::SharedCut(At,Next,0.,Joint)<=0.) continue;
            }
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
    double Low=DBL_MAX,High=-DBL_MAX,Area=0.,FirstMoment=0.,Elevation=0.;
    double Outer=-DBL_MAX,TieSection=0.;
    // A slab centre can be above or below the transom while the slab
    // edge still spans that bed. Intersect all seats in any visit order.
    double Bottom=-DBL_MAX,Top=DBL_MAX;
    bool SameLevel(double Z,double Half=0.) {
        Bottom=FMath::Max(Bottom,Z-Half);
        Top=FMath::Min(Top,Z+Half);
        if(Bottom>Top+.01) return false;
        Elevation=.5*(Bottom+Top);
        return true;
    }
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

struct FWallLoad {
    int Parent=-1,Begin=-1,Low=MAX_int32,Next=0,Feet=0;
    double Kg=0.,Moment=0.;
    TPair<V,V> Edge;
};
using FWallLoads=TArray<FWallLoad,TInlineAllocator<16>>;
struct FWallDemand {
    double Stress=0.;
    bool DropBranch=true;
};
using FWallStress=TFunctionRef<FWallDemand(const FPart&,const FPart&,const FWallLoad&)>;
bool HoldsBridges(const FStreet& Street,FWallMembers& Upper,FWallMembers& Pending,FWallLoads& Nodes,
                  int Root,double Pull,FWallStress Stress);

// First check the whole section about its remaining feet. If those
// hold, a narrow return can still be carrying an entire side by itself.
// Leave the failed branch in Upper and check the rest again without it.
bool HoldsBrickwork(const FStreet& Street,const FWallMembers& Footings,FWallMembers& Upper,FWallMembers& Pending,double Pull)
{
    if(Footings.IsEmpty()) return false;
    const auto& First=Street.Parts.FindChecked(Upper[0]);
    const V Across=Up^First.Angle.Vector();
    auto Along=[&](V P){return (P-First.Center)|Across;};
    FWallLoads Nodes;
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
    return HoldsBridges(Street,Upper,Pending,Nodes,Root,Pull,
        [&](const FPart& Cell,const FPart& Base,const FWallLoad& Load) {
            return FWallDemand{Stress(Cell,Base,Load.Edge,Load.Kg,Load.Moment)};
        });
}

bool HoldsBridges(const FStreet& Street,FWallMembers& Upper,FWallMembers& Pending,FWallLoads& Nodes,
                  int Root,double Pull,FWallStress Stress)
{
    // Depth-first order makes each branch contiguous. Low is the
    // earliest visit reachable without going back over its parent joint.
    TArray<int,TInlineAllocator<16>> Order;
    Nodes[Root].Begin=Order.Add(Root);
    int Begin=-1,End=-1;
    FWallDemand Worst{Pull};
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
        Parent.Feet+=Node.Feet;
        Parent.Low=FMath::Min(Parent.Low,Node.Low);
        if(Node.Low<=Parent.Begin) continue;

        const auto Required=Stress(Cell,Street.Parts.FindChecked(Upper[i]),Node);
        if(Required.Stress>Worst.Stress) {
            Worst=Required;
            Begin=Node.Begin;
            End=Order.Num();
        }
    }
    if(Begin<0) return true;
    FWallMembers Broken;
    for(int i=0;i<Order.Num();++i)
        ((i>=Begin&&i<End)==Worst.DropBranch?Broken:Pending).Add(Upper[Order[i]]);
    Upper=MoveTemp(Broken);
    return false;
}

// Test a floor remnant against the actual lengths of the surviving
// perimeter seats. The authored slab stops 2 cm inside the masonry.
// Only a matching outer edge can bear there, never the rim of a hole.
using FReactions=TArray<V,TInlineAllocator<24>>;
template<typename F>
bool FloorEdges(const FPart& Plate,const FPart& Wall,F Edge)
{
    const V Offset=Plate.Center-Wall.Center;
    const bool Whole=Plate.Outline.IsEmpty();
    const FVector2D Rectangle[]={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
    const TConstArrayView<FVector2D> Rim=Whole?MakeArrayView(Rectangle):MakeArrayView(Plate.Outline);
    auto ToWall=[&](FVector2D P) {
        const V Q=Whole?V(P.X-.5,P.Y-.5,0.):V(0.,P.X-.5,P.Y-.5);
        return Wall.Angle.UnrotateVector(Offset+Plate.Angle.RotateVector(Q*Plate.Size));
    };
    V A=ToWall(Rim.Last());
    for(auto Corner:Rim) {
        const V B=ToWall(Corner);
        if(Edge(A,B)) return true;
        A=B;
    }
    return false;
}

void FloorSeats(const FPart& Plate,const FPart& Wall,FReactions& Seats)
{
    const V Across=Up^Wall.Angle.Vector();
    FloorEdges(Plate,Wall,[&](V A,V B) {
        if(FMath::Max(FMath::Abs(A.X),FMath::Abs(B.X))<=.5*Wall.Size.X+2.01) {
            const double Low=FMath::Max(-.5*Wall.Size.Y,FMath::Min(A.Y,B.Y));
            const double High=FMath::Min(.5*Wall.Size.Y,FMath::Max(A.Y,B.Y));
            if(High-Low>.001) {
                Seats.Add(Wall.Center+Across*Low);
                Seats.Add(Wall.Center+Across*High);
            }
        }
        return false;
    });
}

// A storey joint can slope through a slab. Clip the masonry to the
// slab's height before comparing its span with a remaining outside
// edge. A hole rim or a point at the very end cannot carry the wall.
template<typename F>
bool SlabEdges(const FPart& Plate,const FPart& Wall,F Visit)
{
    const double Half=.5*(Plate.Outline.IsEmpty()?Plate.Size.Z:Plate.Size.X);
    const double Level=Plate.Center.Z-Wall.Center.Z;
    if(FMath::Abs(Level)>Half+.5*Wall.Size.Z+.001) return false;
    auto Local=[&](FVector2D Q) {
        return FVector2D((Q.X-.5)*Wall.Size.Y,(Q.Y-.5)*Wall.Size.Z-Level);
    };
    double Lo=DBL_MAX,Hi=-DBL_MAX;
    auto Include=[&](double X){Lo=FMath::Min(Lo,X);Hi=FMath::Max(Hi,X);};
    auto A=Local(Wall.Outline.Last());
    for(auto Corner:Wall.Outline) {
        const auto B=Local(Corner);
        if(FMath::Abs(B.Y)<=Half+.001) Include(B.X);
        for(double Z:{-Half,Half})
            if((A.Y-Z)*(B.Y-Z)<0.) Include(FMath::Lerp(A.X,B.X,(Z-A.Y)/(B.Y-A.Y)));
        A=B;
    }
    if(Hi<=Lo+.001) return false;
    const double Edge=-.5*Wall.Size.X-2.;
    return FloorEdges(Plate,Wall,[&](V From,V To) {
        if(FMath::Abs(From.X-Edge)>=.01||FMath::Abs(To.X-Edge)>=.01) return false;
        const double A0=FMath::Max(Lo,FMath::Min(From.Y,To.Y));
        const double A1=FMath::Min(Hi,FMath::Max(From.Y,To.Y));
        return A1-A0>.001&&Visit(A0,A1);
    });
}

bool SlabHolds(const FPart& Plate,const FPart& Wall)
{
    return SlabEdges(Plate,Wall,[](double,double){return true;});
}
}

// Losing the last support under a window does not sever its mortar.
// Both a direct cut and a falling storey can free the same set of cells.
static bool ReleaseBrickwork(FStreet& Street,const FWallMembers& Island,TConstArrayView<V> Seats={},
    TConstArrayView<UPrimitiveComponent*> Retained={},const FIntactBays* Bays=nullptr)
{
    // Cook the actual frame once, directly into the moving body. The
    // old wall and its attachments survive until registration succeeds.
    TArray<const FPart*,TInlineAllocator<16>> Cells;
    TArray<const FPart*,TInlineAllocator<4>> Panes;
    for(auto* Member:Island) {
        const auto* Bay=Bays?Bays->Find(Member):nullptr;
        if(!Bay) Cells.Add(&Street.Parts.FindChecked(Member));
        else for(const auto& Cell:*Bay) {
            if(Cell.Glazing()) Panes.Add(&Cell);
            else Cells.Add(&Cell);
        }
    }
    if(Cells.Num()<2||Cells.Num()>255) return false;
    FPart First=*Cells[0];
    First.Kind=FPart::Loose;
    FStreet::FBrickJoint Bed;
    Bed.Seat=FTransform(First.Angle,First.Center);
    // A corner can have both a head joint and a bed joint.
    // Retain every shared edge, including the return path.
    for(int i=1;i<Cells.Num();++i) {
        auto& Link=Bed.Links.AddDefaulted_GetRef();
        Link.Other=*Cells[i];
        Link.Other.Kind=FPart::Loose;
        const V Gap=Bed.Seat.InverseTransformPosition(Link.Other.Center);
        Link.Offset=FVector2D(Gap.Y,Gap.Z);
        V At=Link.Other.Center;
        for(int j=0;j<i;++j) if(FPart::SharedCut(Bed.Cell(First,j),Link.Other,0.,At)>.001)
            Link.Beds.Add({j,0.f});
    }
    auto* Pair=Street.Add(First,V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&Bed);
    if(!Pair) return false;
    if(!Seats.IsEmpty()) {
        V Spin=V::ZeroVector,Velocity=V::ZeroVector;
        BearingMotion(Street.Tune,Pair,Street.Parts.FindChecked(Pair),Seats,Spin,Velocity,&Bed);
        if(!Retained.IsEmpty()&&!Spin.IsNearlyZero()) {
            const V Hub=Pair->GetCenterOfMass(),Face=First.Angle.Vector();
            auto Blocks=[&](const FPart& Base) {
                for(int i=0;i<=Bed.Links.Num();++i) {
                    const auto& Cell=Bed.Cell(First,i);
                    V Point=Cell.Center;
                    TPair<V,V> Edge;
                    if(FPart::SharedCut(Cell,Base,0.,Point,&Edge)<=.001) continue;
                    V In=(Face^(Edge.Value-Edge.Key)).GetSafeNormal();
                    if(((Cell.MassCenter()-Point)|In)<0.) In=-In;
                    if(In.Z<=UE_SMALL_NUMBER) continue;
                    const double Offset=(Base.Center-Cell.Center)|Face;
                    const double Low=FMath::Max(-.5*Cell.Size.X,Offset-.5*Base.Size.X);
                    const double High=FMath::Min(.5*Cell.Size.X,Offset+.5*Base.Size.X);
                    if(Low>=High) continue;
                    // Normal velocity is affine over the shared bed.
                    // Test its corners, including the two depth limits.
                    for(V End:{Edge.Key,Edge.Value}) for(double D:{Low,High})
                        if(((Velocity+(Spin^(End+D*Face-Hub)))|In)<-.001) return true;
                }
                return false;
            };
            for(auto* Body:Retained) {
                const FPart& Lower=Street.Parts.FindChecked(Body);
                if(!SameCourse(First,Lower)) continue;
                if(Lower.HasWindows()?Lower.WindowFrame().ContainsByPredicate(Blocks):Blocks(Lower)) {
                    // This single hinge mode closes into fixed masonry.
                    // Release at rest and let contact resolve the load.
                    Spin=Velocity=V::ZeroVector;
                    break;
                }
            }
        }
        Pair->SetPhysicsAngularVelocityInRadians(Spin);
        Pair->SetPhysicsLinearVelocity(Velocity);
    }
    TArray<UPrimitiveComponent*,TInlineAllocator<4>> Released;
    Released.Add(Pair);
    for(const auto* Source:Panes) {
        auto Pane=*Source;
        Pane.GlazedBays=0;
        Pane.Kind=FPart::FallingSpan;
        Released.Add(Street.Add(MoveTemp(Pane)));
    }
    const FFractureBond Hooked(Street,Island.Contains(Street.Anchor)?Street.Anchor:nullptr);
    for(auto* Member:Island) {
        TArray<USceneComponent*> Children;
        Member->GetChildrenComponents(false,Children);
        for(auto* Child:Children) {
            auto* Surface=Cast<UPrimitiveComponent>(Child);
            const auto* Stain=Surface?Street.Parts.Find(Surface):nullptr;
            if(Stain&&Stain->Kind==FPart::Stain) {
                const V At=Child->GetComponentLocation();
                auto* Body=Pair;
                for(int i=0;i<Panes.Num();++i)
                    if(Panes[i]->ClosestOnPrism(At).Equals(At,.5)) {Body=Released[i+1];break;}
                Child->AttachToComponent(Body,FAttachmentTransformRules::KeepWorldTransform);
            }
        }
        Street.Remove(Member);
    }
    Hooked.TransferRetired(Street,[&](const FPart& Piece) {
        return Released.ContainsByPredicate([&](auto* Body){return &Piece==Street.Parts.Find(Body);});
    });
    Street.CaptureRelease(Released);
    return true;
}

// Resolve the connected wall before releasing any of it. Only a
// finite bed counts. A corner resting on a point is not a bond.
void FStreet::CheckWallSupport(const FPart& Cut)
{
    if(!Sites.IsValidIndex(Cut.Site)) return;
    auto Transom=[&](const FPart& Base) {
        return Base.Kind==FPart::Wall&&Base.Facing.IsEmpty()&&Base.Masonry()&&!Base.HasWindows()&&
            !Base.Outline.IsEmpty()&&FMath::Abs(Base.Center.Z+.5*Base.Size.Z-Sites[Cut.Site].Center.Z-410.)<.001;
    };
    auto BearsSill=[](const FPart& Base,const FPart& Panel,TPair<V,V>* Edge=nullptr) {
        if(!SameCourse(Base,Panel)||FMath::Abs(Base.Center.Z+.5*Base.Size.Z-Panel.Center.Z+.5*Panel.Size.Z)>.001) return false;
        V Point=Panel.Center;
        return FPart::SharedCut(Panel,Base,0.,Point,Edge)>.001;
    };
    // Finish the ground graph before rechecking the windows above a
    // lost transom. A slab cut can remove the other load path first.
    FWallMembers Changed;
    auto Revisit=[&](const FPart& Base) {
        const bool Deck=Base.Kind==FPart::Floor&&Base.Deck();
        if(!Deck&&!Transom(Base)) return;
        for(const auto& [Body,Piece]:Parts) {
            if(Piece.Site!=Base.Site||Piece.Kind!=FPart::Wall||Piece.Facing.IsEmpty()||
               Piece.Outline.IsEmpty()||!Piece.Masonry()) continue;
            if(Deck?SlabHolds(Base,Piece):BearsSill(Base,Piece)) Changed.AddUnique(Body);
        }
    };
    ON_SCOPE_EXIT {
        for(auto* Member:Changed) if(const auto* Still=Parts.Find(Member);Still&&Still->Kind==FPart::Wall) {
            const FPart Panel=*Still;
            CheckWallSupport(Panel);
        }
    };
    Revisit(Cut);
    if(Cut.Kind==FPart::Floor&&Cut.Deck()) return;
    if(Cut.Outline.IsEmpty()||FMath::Abs(Cut.Angle.Quaternion().GetAxisZ().Z-1.)>.0001) return;
    const auto& Site=Sites[Cut.Site];
    const bool Facade=!Cut.Facing.IsEmpty();
    if(Facade&&(!Cut.Masonry()||Cut.Facing!=Site.Top)) return;
    FWallMembers Candidates,Footings,Bays,Fittings,Plinths;
    for(const auto& [Body,Piece]:Parts) {
        if(Piece.Site!=Cut.Site) continue;
        if(Facade&&Transom(Piece)&&SameCourse(Cut,Piece)) Plinths.Add(Body);
        if(Piece.Kind==FPart::Floor&&Piece.Finish==TEXT("cement")&&
           (Facade?Piece.Deck():Piece.Outline.IsEmpty())) Footings.Add(Body);
        if(Facade&&Piece.Kind==FPart::Wall&&Piece.Finish==Cut.Facing&&
           Piece.HasWindows()&&SameCourse(Cut,Piece)) Bays.Add(Body);
        if(Facade&&Piece.Kind==FPart::Wall&&Piece.Facing==Cut.Facing&&!Piece.Outline.IsEmpty()&&
           (Piece.Finish==TEXT("sash")||Piece.Finish==TEXT("wroughtIron"))&&SameCourse(Cut,Piece)) Fittings.Add(Body);
        if(Piece.Kind==FPart::Wall&&Piece.Finish==Cut.Finish&&Piece.Facing==Cut.Facing&&
           Piece.Masonry()&&!Piece.Outline.IsEmpty()&&SameCourse(Cut,Piece)) Candidates.Add(Body);
    }
    if(Candidates.IsEmpty()&&Fittings.IsEmpty()) return;
    auto TouchesBay=[&](const FPart& Piece) {
        // An unstruck bay is still one fixed component. Only its
        // actual head, sill and jambs can support a broken neighbour.
        for(auto* Member:Bays) {
            const auto& Bay=Parts[Member];
            V Point=Piece.Center;
            if(FPart::SharedCut(Bay,Piece,0.,Point)<=0.) continue;
            for(const auto& Frame:Bay.WindowFrame())
                if(FPart::SharedCut(Frame,Piece,0.,Point)>0.) return true;
        }
        return false;
    };
    const V Normal=Cut.Angle.Vector(),Across=Up^Normal;
    auto Along=[&](V P){return (P-Cut.Center)|Across;};
    // First find members with a seat. When testing the whole section,
    // integrate the remaining bed about the outermost surviving toe.
    auto Grounded=[&](const FPart& Piece,FLevelBed* Foundation=nullptr) {
        if(Facade) {
            const double Face=(Piece.Center-Cut.Center)|Normal;
            for(auto* Member:Plinths) {
                const auto& Base=Parts[Member];
                TPair<V,V> Edge;
                if(!BearsSill(Base,Piece,&Edge)) continue;
                if(!Foundation) return true;
                if(!Foundation->SameLevel(Edge.Key.Z)) return true;
                const double A=Along(Edge.Key),B=Along(Edge.Value);
                Foundation->Add(A,B,FMath::Abs(B-A)*JointDepth(Piece,Base));
                const double Front=((Base.Center-Cut.Center)|Normal)+.5*Base.Size.X;
                Foundation->Outer=FMath::Max(Foundation->Outer,FMath::Min(Front,Face+.5*Piece.Size.X));
            }
            for(auto* Member:Footings) {
                const auto& Plate=Parts[Member];
                if(SlabEdges(Plate,Piece,[&](double A,double B) {
                    // A ceiling tie is a second load path. A sill resting
                    // on a broken floor can overturn just like a plinth.
                    if(!Foundation||Plate.Center.Z>=Piece.MassCenter().Z) return true;
                    const double Depth=Plate.Outline.IsEmpty()?Plate.Size.Z:Plate.Size.X;
                    if(!Foundation->SameLevel(Plate.Center.Z,.5*Depth)) return true;
                    const double Offset=Along(Piece.Center);
                    const double Area=(B-A)*Piece.Size.X;
                    Foundation->Add(Offset+A,Offset+B,Area);
                    Foundation->Outer=FMath::Max(Foundation->Outer,Face-.5*Piece.Size.X);
                    Foundation->TieSection+=Area*Depth;
                    return false;
                })) return true;
            }
            return TouchesBay(Piece);
        }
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
    if(!Facade&&Seated.IsEmpty()&&!Grounded(Cut)) return;
    if(!Facade&&Cut.Finish!=TEXT("brick")) {
        FollowCuts(*this,Seated,Free);
        for(auto* Member:Free) ReleaseMember(Member,Parts[Member]);
        return;
    }
    // 1 MPa = 10,000 kg/(cm s^2). Check the ground joint only after
    // weaker branches have shed their weight from the surviving wall.
    const double Pull=10000.*Tune.BedTension*Tune.BendScale(Cut);
    auto HoldsBase=[&](FWallMembers& Group,FWallMembers& Pending) {
        FLevelBed Foundation;
        Foundation.Elevation=Site.Center.Z;
        double Mass=0.,Moment=0.,Outward=0.,Left=DBL_MAX,Right=-DBL_MAX;
        int Feet=0;
        FWallLoads Nodes;
        const double Assist=Tune.Gravity>0.?Pull/Tune.Gravity:0.;
        for(auto* Member:Group) {
            const auto& Cell=Parts.FindChecked(Member);
            const auto Before=Foundation;
            if(Grounded(Cell,&Foundation)) return true;
            const V Hub=Cell.MassCenter();
            const double Kg=Cell.Kilograms(),Centre=Along(Hub);
            if(Facade) Outward+=Kg*((Hub-Cut.Center)|Normal);
            Mass+=Kg;
            Moment+=Kg*Centre;
            Left=FMath::Min(Left,Centre);
            Right=FMath::Max(Right,Centre);
            // Give each side the entire downward pull of its ground
            // strips as equivalent mass at their actual centroids.
            auto& Node=Nodes.AddDefaulted_GetRef();
            Node.Kg=Kg+Assist*(Foundation.Area-Before.Area);
            Node.Moment=Kg*Centre+Assist*(Foundation.FirstMoment-Before.FirstMoment);
            Node.Feet=int(Foundation.Area>Before.Area);
            Feet+=Node.Feet;
        }
        if(!Foundation.Holds(Mass,Moment,Tune.Gravity,Pull)) return false;
        // With only a side tie the weight turns about the inside face.
        // Fail only if even the nominal bed pull acting over the entire
        // slab depth cannot balance it. A transom moves the toe outward.
        if(Facade) {
            // The wall-to-floor connection resists peeling. BedTension
            // describes the horizontal joints between masonry courses.
            const double TiePull=10000.*Tune.FacadeTie*Tune.BendScale(Cut);
            if((Outward-Mass*Foundation.Outer)*Tune.Gravity>TiePull*Foundation.TieSection) return false;
        }
        if(Feet<2||Tune.Gravity<=0.||(Left>=Foundation.Low&&Right<=Foundation.High)) return true;
        Mass+=Assist*Foundation.Area;
        Moment+=Assist*Foundation.FirstMoment;
        return HoldsBridges(*this,Group,Pending,Nodes,0,Pull,
            [&](const FPart& Cell,const FPart& Base,const FWallLoad& Load)->FWallDemand {
                if(!Load.Feet||Load.Feet==Feet) return {};
                const V A=Load.Edge.Key,B=Load.Edge.Value,Mid=(A+B)*.5;
                const double Rise=FMath::Abs(B.Z-A.Z);
                if(Rise<.001) return {};
                // Project the seam to the supporting level. Opposite rotations about
                // the outer toes, weighted by these lever arms, allow no
                // relative motion along the seam. Shear cannot help.
                const double Slope=((B-A)|Across)/(B.Z-A.Z);
                auto Intercept=[&](V P){return Along(P)-(P.Z-Foundation.Elevation)*Slope;};
                const double Axis=Intercept(Mid);
                const double Side=FMath::Sign(Intercept(Cell.MassCenter())-Axis);
                if(Side*(Intercept(Base.MassCenter())-Axis)>=0.) return {};
                const double Toe=Side>0.?Foundation.High:Foundation.Low;
                const double Other=Side>0.?Foundation.Low:Foundation.High;
                const double Share=(Axis-Other)/(Toe-Other);
                if(Share<=0.||Share>=1.) return {};
                const double Here=Side*(Load.Moment-Toe*Load.Kg);
                const double There=Side*(Other*(Mass-Load.Kg)-(Moment-Load.Moment));
                const double Need=FMath::Lerp(There,Here,Share)*Tune.Gravity;
                if(Need<=0.) return {};
                // SharedCut returns the first matching interval. A split
                // collinear edge can extend the bearing on either side.
                const double Incline=FMath::Sqrt(1.+Slope*Slope);
                auto Extent=[&](const FPart& Piece) {
                    FVector2D Ends(FMath::Min(A.Z,B.Z),FMath::Max(A.Z,B.Z));
                    for(auto Q:Piece.Outline) {
                        const V P=Piece.Center+Piece.Angle.RotateVector(V(0.,Q.X-.5,Q.Y-.5)*Piece.Size);
                        if(FMath::Abs(Intercept(P)-Axis)>.001*Incline) continue;
                        Ends.X=FMath::Min(Ends.X,P.Z);
                        Ends.Y=FMath::Max(Ends.Y,P.Z);
                    }
                    return Ends;
                };
                const auto One=Extent(Cell),Two=Extent(Base);
                const double Low=FMath::Max(One.X,Two.X)-Foundation.Elevation;
                const double High=FMath::Min(One.Y,Two.Y)-Foundation.Elevation;
                if(Low<-.000001) return {};
                // Compression opens this joint. Integrate tension over
                // its full face at the inclined distance from the axis.
                const double Section=.5*JointDepth(Cell,Base)*(High-Low)*(High+Low)*Incline*Incline;
                return {Need/Section,Here>0.};
            });
    };
    TArray<FPart> Released;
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
            FWallMembers Retained;
            if(HoldsBase(Island,Retained)) continue;
            // A strip carried from both sides can now be a cantilever.
            // Recheck the surviving side against its own feet before
            // testing their combined footing. The other feet go loose.
            if(!Retained.IsEmpty()) {
                Seated.Reset();
                for(auto* Member:Retained)
                    (Grounded(Parts.FindChecked(Member))?Seated:Free).Add(Member);
                Standing.Append(Seated);
            }
        } else if(HoldsBrickwork(*this,Seated,Island,Free,Pull)) {
            Standing.Append(Island);
            continue;
        }
        if(Facade) for(auto* Member:Island)
            Released.Add_GetRef(Parts.FindChecked(Member)).Kind=FPart::Loose;
        else for(auto* Member:Island) Revisit(Parts.FindChecked(Member));
        // Stone shares the bearing test but keeps its individual hulls.
        if(Cut.Finish==TEXT("brick")&&ReleaseBrickwork(*this,Island)) continue;
        for(auto* Member:Island) ReleaseMember(Member,Parts[Member]);
    }
    // Finish the graph walk before splitting any of its shared edges.
    ExposeWallCuts(*this,Released);
    for(const auto& Piece:Released) DropUnsupportedSign(*this,Piece);
    // The pane can stay on a surviving sill. Its own weight cannot
    // hold the bricks up, and a loose brick cannot hold the pane.
    for(auto* Member:Fittings) {
        auto& Fixture=Parts.FindChecked(Member);
        auto Touches=[&](const FPart& Stone) {
            V Point=Fixture.Center;
            return SameCourse(Fixture,Stone)&&FPart::SharedCut(Fixture,Stone,0.,Point)>0.;
        };
        if(!Touches(Cut)&&!Released.ContainsByPredicate(Touches)) continue;
        if(TouchesBay(Fixture)) continue;
        auto Supports=[&](UPrimitiveComponent* Body) {
            const auto* Stone=Parts.Find(Body);
            return Stone&&Stone->Kind==FPart::Wall&&Touches(*Stone);
        };
        if(!Affected.ContainsByPredicate(Supports)&&!Candidates.ContainsByPredicate(Supports))
            ReleaseMember(Member,Fixture);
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
                    auto Gap=[&](double At) {
                        const double Sill=FMath::Lerp(A.Y,B.Y,(At-A.X)/(B.X-A.X));
                        const double Head=FMath::Lerp(D.Y,C.Y,(At-D.X)/(C.X-D.X));
                        return FMath::Abs(Sill-Head);
                    };
                    // A resolved sill needs a real shared bed in the original
                    // seat. Two sloping cuts can meet at just their midpoint.
                    if(Upper.HasWindows()?Gap(.5*(Start+End))<42.:
                       Gap(Start)<=.001&&Gap(End)<=.001) return true;
                }
                C=D;
            }
        }
        A=B;
    }
    return false;
}

// A window web must reach both beds. Only members of the same
// bonded frame can supply different ends of that load path.
template<typename F>
static bool WindowBearing(const FPart& First,const FStreet::FBrickJoint* Frame,
    const FTransform& Pose,double Below,double Above,F InRow,TArray<FPart>* Heads=nullptr)
{
    const FTransform Seat=Frame?Frame->Seat:FTransform(First.Angle,First.Center);
    const int Count=Frame?Frame->Links.Num()+1:1;
    bool Sill=false,Head=false;
    const int Start=Heads?Heads->Num():0;
    for(int i=0;i<Count;++i) {
        const FPart& Cell=Frame?Frame->Cell(First,i):First;
        if(Cell.Wear>=.24||!InRow(Cell)) continue;
        const FVector2D Offset=Frame&&i?Frame->Links[i-1].Offset:FVector2D::ZeroVector;
        const V Local(0.,Offset.X,Offset.Y);
        const V Toe=Local-Up*(.5*Cell.Size.Z),Crown=Local+Up*(.5*Cell.Size.Z);
        auto Touches=[&](V Point,double Height) {
            const V Rest=Seat.TransformPosition(Point);
            const V Current=Pose.TransformPosition(Point);
            const V Gap=Rest-Current;
            // The bed of an authored bay can slope across its width.
            // Test the span against the storey, then measure slip from
            // that bed. Do not spend its initial slope as extra travel.
            const double Target=Cell.HasWindows()?Rest.Z:Height;
            return FMath::Abs(Rest.Z-Height)<42.&&FMath::Abs(Current.Z-Target)<42.&&
                Gap.Z<42.&&Gap.Size2D()<55.;
        };
        Sill|=Touches(Toe,Below);
        if(!Touches(Crown,Above)) continue;
        Head=true;
        if(Heads) {
            auto& Strip=Heads->Add_GetRef(Cell);
            Strip.Center=Seat.TransformPosition(Local);
            Strip.Angle=Seat.Rotator();
        }
    }
    if(Heads&&!Sill) Heads->SetNum(Start,EAllowShrinking::No);
    return Sill&&Head;
}

static bool ReachesDeck(const FPart& Plate,const FPart& Post)
{
    const double Thickness=Plate.Outline.IsEmpty()?Plate.Size.Z:Plate.Size.X;
    const double Gap=Plate.Center.Z-.5*Thickness-Post.Center.Z-.5*Post.Size.Z;
    // OpenBuilding leaves .5 cm above a column. BuildFrame leaves
    // 1.5 cm below upper decks and 2 cm below the roof.
    return Gap>=-.001&&Gap<=2.001;
}

// Full decks and frame posts use quarter turns in plan.
static bool WholeSeat(const FPart& Plate,const FBox& Extent,const FPart& Post,FBox End,FBox* Bed=nullptr)
{
    if(!ReachesDeck(Plate,Post)) return false;
    End.Min.X=FMath::Max(End.Min.X,Extent.Min.X);
    End.Max.X=FMath::Min(End.Max.X,Extent.Max.X);
    End.Min.Y=FMath::Max(End.Min.Y,Extent.Min.Y);
    End.Max.Y=FMath::Min(End.Max.Y,Extent.Max.Y);
    if(End.Min.X>=End.Max.X||End.Min.Y>=End.Max.Y) return false;
    if(Bed) *Bed=End;
    return true;
}

// A cut plate can miss one or both remaining piers. Project the post
// end into the slab face and take the centroid of the finite overlap.
static bool DeckSeat(const FPart& Plate,const FPart& Post,V& Contact)
{
    if(!ReachesDeck(Plate,Post)) return false;
    const V Crown=Post.Center+Up*(.5*Post.Size.Z);
    const double Span=Post.Size.Size2D();
    const V Local=Plate.Angle.UnrotateVector(Crown-Plate.Center);
    if(Span<=0.||2.*FMath::Abs(Local.Y)>=Plate.Size.Y+Span||2.*FMath::Abs(Local.Z)>=Plate.Size.Z+Span) return false;
    FPart End;
    End.Center=Crown; End.Angle=Plate.Angle;
    End.Size=V(Post.Size.Z,Span,Span);
    for(V Q:{V(-.5,-.5,0.),V(.5,-.5,0.),V(.5,.5,0.),V(-.5,.5,0.)}) {
        const V Corner=Plate.Angle.UnrotateVector(Post.Angle.RotateVector(Q*Post.Size));
        End.Outline.Emplace(.5+Corner.Y/Span,.5+Corner.Z/Span);
    }
    return FPart::MortarContact(Plate,End,Contact)>0.;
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
        FWallMembers Uprights,Fixed;
        TArray<UPrimitiveComponent*> Hanging;
        TArray<UPrimitiveComponent*> Transferring;
        V Tip=V::ZeroVector;
        double Lowest=DBL_MAX,LowestDeck=DBL_MAX;
        UPrimitiveComponent* Whole=nullptr;
        FBox BearingBounds(ForceInit);
        FReactions Footprint;
        auto Bearing=[&](const FBox& Box) {
            BearingBounds+=Box;
            // Keep individual footprints. The empty corners of their
            // combined box supply no reaction across a diagonal cut.
            for(double X:{Box.Min.X,Box.Max.X}) for(double Y:{Box.Min.Y,Box.Max.Y})
                Footprint.AddUnique(V(X-Base.X,Y-Base.Y,0.));
        };
        auto Storey=[&](const FPart& Piece) {
            // The lintel keeps its storey when the window is resolved.
            // Its centre can be nearer the floor above than its own.
            if(Piece.HasWindows()||(!Piece.Facing.IsEmpty()&&!Piece.Outline.IsEmpty())) {
                const int Levels=FMath::RoundToInt((Building.Size.Z-410)/313.333333);
                return Levels-1-FMath::FloorToInt((Piece.UV.A+.5*Piece.UV.G)*Levels);
            }
            double Bottom=Piece.Center.Z-Base.Z-(!Piece.Deck()&&Piece.Size.Z>80?Piece.Size.Z*.5:0.);
            return FMath::RoundToInt((Bottom-410)/313.333333);
        };
        for(auto& [M,Part]:Parts) if(Part.Site==SiteId) {
            const bool Upright=Part.Kind==FPart::Pier||(Part.Kind==FPart::Post&&Part.Size.Z>Part.Size.X);
            if(Upright) Uprights.Add(M);
            if(Part.Kind==FPart::Retained&&Part.Masonry()&&!Part.Outline.IsEmpty()) Fixed.Add(M);
            if(Part.Kind==FPart::Pier) {Seats.Add(Part.Center);Tip-=Flat(Part.Center-Base);}
            if(Part.Kind==FPart::Hanging) {
                Hanging.Add(M);
                const double Level=Storey(Part);
                Lowest=FMath::Min(Lowest,Level);
                if(Part.Outline.IsEmpty()&&Part.Deck()&&Level<LowestDeck) {LowestDeck=Level;Whole=M;}
            } else if(Part.Kind==FPart::FallingSpan) Transferring.Add(M);
        }
        if(Hanging.IsEmpty()) {It.RemoveCurrent();continue;}
        Tip=Tip.IsNearlyZero()?Dir(Player.Pos()-Base):Dir(Tip);
        // Fractured pieces no longer carry load. Unbroken pieces must slip
        // or rotate before the next level can follow them down.
        TArray<const FPart*,TInlineAllocator<24>> Bearings;
        const double Above=Base.Z+410.+Lowest*(940./3.),Below=Above-940./3.;
        auto InRow=[&](const FPart& Cell){return Storey(Cell)==Lowest-1;};
        for(auto* M:Transferring) {
            const FPart& Piece=Parts[M];
            if(!Piece.BearingKnown||Storey(Piece)!=Lowest-1||Piece.Size.Z<80||Piece.Deck()||Piece.Glazing()) continue;
            const V Gap=Piece.Center-M->GetComponentLocation();
            if(Gap.Z<42&&Gap.Size2D()<55&&M->GetPhysicsLinearVelocity().Z>-190&&Piece.Wear<.24) {
                // A racking cut can shear a bay before its panes are
                // resolved. Neither short half can bridge the storey.
                if((Piece.HasWindows()||!Piece.Facing.IsEmpty())&&!Piece.Outline.IsEmpty()&&
                   !WindowBearing(Piece,nullptr,M->GetComponentTransform(),Below,Above,InRow)) continue;
                Bearing(M->Bounds.GetBox());
                Bearings.Add(&Piece);
            }
        }
        int Reactions=Bearings.Num();
        TArray<FPart> Heads;
        for(const auto& [M,Surround]:BrickJoints) {
            const FPart& Piece=Parts.FindChecked(M);
            if(Piece.Site!=SiteId||Piece.Facing.IsEmpty()||M->GetPhysicsLinearVelocity().Z<=-190.) continue;
            const int Start=Heads.Num();
            const auto& Pose=M->GetComponentTransform();
            if(!WindowBearing(Piece,&Surround,Pose,Below,Above,InRow,&Heads)) continue;
            ++Reactions;
            // Shape zero can belong to either storey after a split.
            // A wider lower return adds no bearing to the slab above.
            if(InRow(Piece)&&!Surround.Links.ContainsByPredicate([&](const auto& Link){return !InRow(Link.Other);})) {
                Bearing(M->Bounds.GetBox());
            } else for(int i=Start;i<Heads.Num();++i) {
                const auto& Cell=Heads[i];
                const V Local=Surround.Seat.InverseTransformPosition(Cell.Center);
                FBox Crown(ForceInit);
                for(auto Q:Cell.Outline) if((1.-Q.Y)*Cell.Size.Z<.001)
                    for(double Side:{-.5,.5}) Crown+=Pose.TransformPosition(Local+V(Side,Q.X-.5,Q.Y-.5)*Cell.Size);
                if(Crown.IsValid) Bearing(Crown);
            }
        }
        for(const auto& Head:Heads) Bearings.Add(&Head);
        // As at the foundation, a full slab needs a reaction on
        // both sides of its centre. Even the combined outer bounds
        // of the surviving seats cannot bear a load beyond them.
        auto OnBed=[&](const FPart& Upper) {
            const bool Resolved=!Upper.Facing.IsEmpty()&&!Upper.Outline.IsEmpty()&&Upper.Masonry();
            return (Upper.HasWindows()||Resolved)&&Bearings.ContainsByPredicate([&](const FPart* Lower) {
                return (Lower->HasWindows()||Lower->Kind==FPart::Loose)&&
                    SameCourse(Upper,*Lower)&&BedsOverlap(Upper,*Lower);
            });
        };
        FWallMembers HeldRow;
        // A seated lower row can remain here indefinitely. Find separate
        // islands above it through actual shared cuts and floor ties before
        // leaving this site. Release only the first disconnected storey.
        auto DetachedRow=[&]() {
            FWallMembers Reached=Fixed,Pending;
            for(auto* M:Hanging) {
                const auto& Part=Parts.FindChecked(M);
                // A balanced deck can carry a sill or a wall tied to
                // its edge. It cannot reach a jamb across open air.
                if(Storey(Part)==Lowest&&(LowestDeck!=Lowest||M==Whole||OnBed(Part))) {
                    Reached.Add(M);
                    continue;
                }
                const bool OnPost=Part.Deck()&&Uprights.ContainsByPredicate([&](UPrimitiveComponent* Support) {
                    const auto& Post=Parts.FindChecked(Support);
                    if(!Part.Outline.IsEmpty()) {
                        V Point;
                        return DeckSeat(Part,Post,Point);
                    }
                    return WholeSeat(Part,M->Bounds.GetBox(),Post,Support->Bounds.GetBox());
                });
                (OnPost?Reached:Pending).Add(M);
            }
            FollowCuts(*this,Reached,Pending);
            if(Pending.IsEmpty()) return false;
            Lowest=DBL_MAX;
            for(auto* M:Pending) Lowest=FMath::Min(Lowest,double(Storey(Parts.FindChecked(M))));
            HeldRow.Reset();
            for(auto* M:Reached) {
                const auto& Part=Parts.FindChecked(M);
                if(!Part.Deck()&&Storey(Part)==Lowest) HeldRow.Add(M);
            }
            // No contact reaches the piers. Gravity supplies the launch.
            Seats.Reset();
            Hanging.Reset();
            Hanging.Append(Pending);
            return true;
        };
        if(Reactions>=3) {
            if(LowestDeck==Lowest) {
                // A ground pier cannot steady a plate above a missing post.
                const auto& Plate=Parts.FindChecked(Whole);
                const FBox Extent=Whole->Bounds.GetBox();
                for(auto* M:Uprights) {
                    FBox End;
                    if(WholeSeat(Plate,Extent,Parts.FindChecked(M),M->Bounds.GetBox(),&End)) Bearing(End);
                }
                for(auto* M:Fixed) {
                    const auto& Lower=Parts.FindChecked(M);
                    if(Storey(Lower)==Lowest-1&&SlabHolds(Plate,Lower)) Bearing(M->Bounds.GetBox());
                }
                if(BearingBounds.IsInsideOrOnXY(Base)&&SupportsGravity(Footprint)&&!DetachedRow()) continue;
            } else {
                // With no continuous slab a reaction must reach this
                // particular wall. Start at its original bearing strips,
                // using the same allowed slip and wear as above.
                FWallMembers Free,Plates;
                for(auto* M:Hanging) {
                    const auto& Upper=Parts[M];
                    if(Storey(Upper)!=Lowest) continue;
                    if(Upper.Deck()) {Plates.Add(M);continue;}
                    if(OnBed(Upper)) HeldRow.Add(M);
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
                        for(auto* Lower:Bearings) if(Lower->HasWindows()||Lower->Kind==FPart::Loose)
                            FloorSeats(Piece,*Lower,Reaction);
                    }
                    if(Kg>0.) for(auto& Point:Reaction) Point-=Moment/Kg;
                    if(Kg<=0.||!SupportsGravity(Reaction)) Free.Append(Ring);
                }
                if(!Free.IsEmpty()||!DetachedRow()) {
                    Hanging.Reset();
                    Hanging.Append(Free);
                }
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
        auto OnPier=[&](const FPart& Piece) {
            if(Piece.Deck()||Piece.Size.Z<=80.) return false;
            for(V Seat:Seats) if(V::Dist2D(Piece.Center,Seat)<405.) {
                for(auto* Support:Uprights) {
                    const auto& Post=Parts.FindChecked(Support);
                    if(Post.Kind==FPart::Post&&V::Dist2D(Post.Center,Seat)<40.&&
                       FMath::Abs(Piece.Center.Z-Post.Center.Z)<60.) return true;
                }
            }
            return false;
        };
        auto FrameCell=[](const FPart& Piece) {
            return Piece.Finish==TEXT("brick")&&!Piece.Facing.IsEmpty()&&!Piece.Outline.IsEmpty();
        };
        FWallMembers Bricks,Separate;
        for(auto* M:Hanging) {
            auto& Piece=Parts.FindChecked(M);
            if(Storey(Piece)!=Lowest) continue;
            if(OnPier(Piece)) {Piece.Kind=FPart::Retained;continue;}
            (FrameCell(Piece)?Bricks:Separate).Add(M);
        }
        // A bed between storeys is still bonded. Only take masonry
        // whose sole remaining path is through this falling row.
        FIntactBays Bays;
        TArray<int,TInlineAllocator<4>> JoinedRows;
        if(!Bricks.IsEmpty()) {
            // An unopened bay can stand in for its frame during the two
            // support walks only when every outer edge is masonry.
            auto IntactBay=[&](UPrimitiveComponent* M,const FPart& Piece) {
                if(!Piece.HasWindows()||Piece.UV.R>=.999f||!Piece.GlazedBays||
                   !Piece.TornEdges.IsEmpty()||Piece.Finish!=Building.Top) return false;
                TArray<FPart> Glass;
                auto Cells=Piece.WindowFrame(&Glass);
                if(Cells.IsEmpty()||Cells[0].Finish!=TEXT("brick")||Glass.IsEmpty()) return false;
                for(const auto& Pane:Glass) {
                    V At=Pane.Center;
                    if(!(Pane.GlazedBays&Piece.GlazedBays)||FPart::SharedCut(Piece,Pane,0.,At)>0.) return false;
                }
                Cells.Append(MoveTemp(Glass));
                Bays.Add(M,MoveTemp(Cells));
                return true;
            };
            FWallMembers Backed,Upper;
            for(const auto& [M,Piece]:Parts) {
                if(Piece.Site!=SiteId) continue;
                if(Piece.Kind==FPart::Retained) {
                    if(Piece.Masonry()) Backed.Add(M);
                } else if(Piece.Kind==FPart::Hanging&&!Bricks.Contains(M)&&!Separate.Contains(M)) {
                    if(Storey(Piece)>Lowest&&(FrameCell(Piece)||Piece.Glazing()||IntactBay(M,Piece))&&!OnPier(Piece)) Upper.Add(M);
                    else if(Piece.Masonry()) Backed.Add(M);
                }
            }
            FollowCuts(*this,Backed,Upper);
            const int First=Bricks.Num();
            FollowCuts(*this,Bricks,Upper);
            // The persistent joint uses byte-sized cell indices.
            int Count=Bricks.Num();
            for(int i=First;i<Bricks.Num();++i)
                if(const auto* Bay=Bays.Find(Bricks[i])) Count+=Bay->Num()-1;
            if(Count>255) Bricks.SetNum(First,EAllowShrinking::No);
            for(int i=Bricks.Num()-1;i>=First;--i) {
                const auto& Part=Parts.FindChecked(Bricks[i]);
                JoinedRows.AddUnique(Storey(Part));
                if(Part.Glazing()) {
                    Separate.Add(Bricks[i]);
                    Bricks.RemoveAtSwap(i,EAllowShrinking::No);
                }
            }
            if(!JoinedRows.IsEmpty()) {
                HeldRow.Append(Backed);
                HeldRow.Append(Upper);
            }
        }
        // A fire escape remains at its windows until the anchors on
        // that level pull out. Do not release upper floors in advance.
        for(auto& [M,Fixture]:Parts) {
            if(Fixture.Site!=SiteId||Fixture.Kind!=FPart::Prop||!Fixture.FireEscape()) continue;
            const int Level=FMath::FloorToInt((Fixture.Center.Z-Base.Z-410.)/(940./3.));
            if(Level!=Lowest&&!JoinedRows.Contains(Level)) continue;
            const bool Supported=HeldRow.ContainsByPredicate([&](UPrimitiveComponent* Bay) {
                const auto& Panel=Parts[Bay];
                if(Panel.Deck()||!Panel.Masonry()||Panel.Outline.Num()<3||
                   Storey(Panel)!=Level||!Panel.Angle.Vector().Equals(Fixture.Angle.Vector(),.0001)) return false;
                const double Along=Panel.Angle.UnrotateVector(Fixture.Center-Panel.Center).Y;
                if(FMath::Abs(Along)>=.5*(Fixture.Size.Y+Panel.Size.Y)) return false;
                if(Fixture.Finish!=TEXT("EscapeLanding")) return true;
                // StreetDetail's five plates have two bolt rows. Test each
                // pin at the facade face, 66 cm behind the landing origin
                // (946 - 880). Glass cannot keep a fastener in its socket.
                const FTransform GratePose(Fixture.Angle,Fixture.Center);
                auto BacksBolt=[&](const FPart& Solid) {
                    for(int i=-2;i<=2;++i) for(double Z:{-37.,-73.}) {
                        const V Pin=GratePose.TransformPosition(V(-66.,113.6*i,Z));
                        if(Solid.ClosestOnPrism(Pin).Equals(Pin,.001)) return true;
                    }
                    return false;
                };
                return Panel.HasWindows()?Panel.WindowFrame().ContainsByPredicate(BacksBolt):BacksBolt(Panel);
            });
            if(!Supported) Unbolt(M,Fixture);
        }
        if(Hanging.IsEmpty()) continue;
        const int Released=Bricks.Num()+Separate.Num();
        for(auto* M:Separate) {
            const auto& Piece=Parts.FindChecked(M);
            if(Piece.Deck()&&!Piece.Outline.IsEmpty()&&!Seats.IsEmpty()) {
                TArray<V,TInlineAllocator<2>> Local;
                for(auto* Support:Uprights) {
                    V Point;
                    if(DeckSeat(Piece,Parts.FindChecked(Support),Point)) Local.Add(Point);
                }
                LoseBearing(M,Local);
            } else if(Storey(Piece)!=Lowest) LoseBearing(M,{});
            else LoseBearing(M,Seats);
        }
        while(!Bricks.IsEmpty()) {
            FWallMembers Island;
            Island.Add(Bricks.Pop(EAllowShrinking::No));
            FollowCuts(*this,Island,Bricks);
            if(!ReleaseBrickwork(*this,Island,Seats,Fixed,&Bays))
                for(auto* Member:Island) LoseBearing(Member,Seats);
        }
        UE_LOG(LogTemp,Display,TEXT("Loss of bearing at site %d level %d freed %d members"),SiteId,int(Lowest),Released);
        Dirty=true;
    }
}

