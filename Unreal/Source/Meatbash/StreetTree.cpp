#include "Simulation.h"
#include "FractureBond.h"
#include "TendonLoad.h"
#include "BracketLoad.h"

namespace {
struct FStreetWood {
    struct FStem {V A,B; double Bottom,Top; int Fork; bool Solid;};
    TArray<FStem,TInlineAllocator<112>> Stems;
    V Tips[16],Base[8];
    int ShaftCount;
    double BarkPhase;
    FRandomStream Twist;
    explicit FStreetWood(const FPart& Piece):Twist(27049+Piece.Site*31) {
        int Fork=INDEX_NONE;
        const bool Stump=Piece.Kind==FPart::Timber&&Piece.Finish==TEXT("log");
        const double Cut=Piece.Size.Z*.5;
        auto Branch=[&](V A,V B,double Bottom,double Top,bool Solid) {
            // Preserve the original flare and bark taper below the cut.
            // The rooted log keeps its existing save identity.
            if(Stump&&A.Z>=Cut) return;
            if(Stump&&B.Z>Cut) {
                const double T=(Cut-A.Z)/(B.Z-A.Z);
                B=FMath::Lerp(A,B,T);
                Top=FMath::Lerp(Bottom,Top,T);
            }
            Stems.Add(FStem{A,B,Bottom,Top,Fork,Solid});
        };
        const double Height=Stump||Piece.Finish==TEXT("bough")?490.:Piece.Size.Z,Radius=Piece.Size.X*.5;
        const V Root=-Up*(Stump?Cut:Height*.5),Peak=Root+Up*Height;
        const bool Rooted=Piece.Kind==FPart::Timber;
        const V Bend=V(Twist.FRandRange(-4,4),Twist.FRandRange(-3,3),0);
        const V Foot=Root+Up*FMath::Min(47.,Height*.16);
        const V Waist=Root+Up*Height*.58+Bend;
        BarkPhase=Radius*1.49;
        Branch(Root,Foot,Rooted?BarkPhase:Radius,Radius,true);
        Branch(Foot,Waist,Radius,Radius*.91,true);
        Branch(Waist,Peak,Radius*.91,Radius*.49,true);
        ShaftCount=Stems.Num();
        const double TowardRoad=(FMath::Abs(Piece.Site)%2)?-1.:1.;
        // Consume every seed even when the windfall has lost its root
        // flares or neighbouring forks. Its twigs keep their old shape.
        for(int k=0;k<6;k++) {
            const V Direction=V::ForwardVector.RotateAngleAxis(k*60+Twist.FRandRange(-12,12),Up);
            const V Toe=Root+Direction*Twist.FRandRange(25,41)-Up*2.;
            // The six root flares share one static body with the
            // trunk. Keep the gaps between them open at pavement level.
            if(Rooted) Branch(Root+Up*7.,Toe,13.,2.3,true);
        }
        if(Stump) return;
        for(int k=0;k<8;k++) {
            Fork=k;
            const double Angle=k*2.39996+Piece.Site*.48;
            V Axis(FMath::Cos(Angle),TowardRoad*FMath::Sin(Angle),0);
            const V Reach(Axis.X*168.,Axis.Y*103.+TowardRoad*52.,0);
            const V Join=Peak-Up*FMath::Min(Height*.74,149.-k*17.);
            Base[k]=Join;
            const V Elbow=Join+Reach*.44+Up*Twist.FRandRange(71.,111.);
            const V Head=Peak+Reach+Up*(29.+k*21.+Twist.FRandRange(-23.,19.));
            Branch(Join,Elbow,10.6,6.9,true);
            Branch(Elbow,Head,7.2,3.8,true);
            for(int Side:{-1,1}) {
                const V Twig=Head+(Up^Axis)*(47.*Side)+Up*Twist.FRandRange(-19,66);
                const V Cross=FMath::Lerp(Elbow,Head,Side<0?.42:.75);
                Branch(Cross,Twig,4.2,1.5,true);
                Tips[2*k+(Side>0)]=Twig;
                for(int j=0;j<4;j++) {
                    const V D=Twist.VRand();
                    Branch(FMath::Lerp(Cross,Twig,.35+j*.21),Twig+D*49.+Up*27.,1.35,.27,false);
                }
            }
        }
    }
    V Origin(int Fork) const {return (Base[Fork]+.5*(Tips[2*Fork]+Tips[2*Fork+1]))*.5;}
};
}

// The tree and a loose fork select from the same wood, collision
// hulls and leaf sprays, including after a checkpoint restore.
Skin* FStreet::StreetTree(const FPart& Piece)
{
    auto* Wood=NewObject<Skin>(Pawn);
    Wood->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Wood->bUseComplexAsSimpleCollision=false;
    Wood->SetWorldLocationAndRotation(Piece.Center,Piece.Angle);
    TArray<V> P,N;
    TArray<int32> I;
    TArray<FVector2D> UV;
    TArray<FProcMeshTangent> Axes;
    TArray<TArray<V>> Hulls;
    FStreetWood TimberShape(Piece);
    auto& Twist=TimberShape.Twist;
    const bool Broken=Piece.Finish==TEXT("bough");
    auto Visible=[&](int Fork) {
        return Fork==INDEX_NONE?!Broken:bool(Piece.TreeForks&(1<<Fork));
    };
    const V Origin=Broken?TimberShape.Origin(FMath::CountTrailingZeros(uint32(Piece.TreeForks))):V::ZeroVector;
    constexpr int Sides=11;
    double AlongWood=0.;
    for(int s=0;s<TimberShape.Stems.Num();++s) {
        const auto& Stem=TimberShape.Stems[s];
        if(!Visible(Stem.Fork)) continue;
        const V A=Stem.A-Origin,B=Stem.B-Origin;
        const double Bottom=Stem.Bottom,Top=Stem.Top;
        // The bent shaft passes through horizontal rings. Adjacent spans
        // share one bark profile, including when a cut shortens the last.
        const bool Shaft=s<TimberShape.ShaftCount;
        const V Tangent=Shaft?Up:(B-A).GetSafeNormal();
        const double Phase=Shaft?TimberShape.BarkPhase:Bottom;
        const double Lower=Shaft?AlongWood:0.,Upper=Lower+V::Dist(A,B)/(Bottom*5.2);
        if(Shaft) AlongWood=Upper;
        V X,Y;
        Tangent.FindBestAxisVectors(X,Y);
        Y=-Y;
        const int Base=P.Num();
        TArray<V> Hull;
        for(int k=0;k<=Sides;k++) {
            double Angle=2*PI*k/Sides;
            const V Out=X*FMath::Cos(Angle)+Y*FMath::Sin(Angle);
            const double Bark=1.+.09*FMath::Cos(3.*Angle+Phase)+.053*FMath::Sin(5.*Angle);
            const V Start=A+Out*(Bottom*Bark),Finish=B+Out*(Top*Bark);
            P.Append({Start,Finish});
            N.Append({Out,Out});
            const FProcMeshTangent Across(Tangent^Out,false);
            Axes.Append({Across,Across});
            UV.Emplace(double(k)/Sides,Lower);
            UV.Emplace(double(k)/Sides,Upper);
            if(k==Sides) continue;
            if(Stem.Solid) Hull.Append({Start,Finish});
            const int a=Base+k*2;
            I.Append({a,a+1,a+2,a+1,a+3,a+2});
            if(k>0&&k<Sides-1) {
                if(!Shaft||s==0) I.Append({Base,a,a+2});
                if(!Shaft||s+1==TimberShape.ShaftCount) I.Append({Base+1,a+3,a+1});
            }
        }
        if(Stem.Solid) Hulls.Add(MoveTemp(Hull));
    }
    // The four cut members carry the loose fork. Cooking the render
    // triangles as well extends its collision bounds to decorative twigs,
    // even though those triangles never participate in the solve.
    Wood->CreateMeshSection(0,P,I,N,UV,{},Axes,!Broken);
    Wood->SetMaterial(0,Surface(TEXT("bark")));
    Wood->SetCollisionConvexMeshes(Hulls);
    if(Piece.Finish==TEXT("log")) return Wood;
    for(int k=0;k<16;k++) {
        const int Variant=Twist.RandRange(0,2);
        const float Tone=Twist.FRand();
        const FTransform Placement(Rot(Twist.FRandRange(-24,21),Twist.FRandRange(-179,179),Twist.FRandRange(-18,20)),
            TimberShape.Tips[k]-Origin,V(Twist.FRandRange(.691,1.13)));
        if(!Visible(k/2)) continue;
        auto* Leaves=Component<Mesh>();
        Leaves->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        auto* Cluster=Asset<UStaticMesh>(FString::Printf(TEXT("/Game/Street/LeafSpray%d"),Variant));
        Leaves->SetStaticMesh(Cluster);
        const bool Turning=Piece.Site%3==0;
        Leaves->SetMaterial(0,Surface(Turning&&Tone>.32f?TEXT("leafOchre"):Tone>.67f?TEXT("leafLime"):TEXT("leafElm")));
        Leaves->AttachToComponent(Wood,FAttachmentTransformRules::KeepRelativeTransform);
        Leaves->SetRelativeTransform(Placement);
    }
    return Wood;
}



namespace {
bool RootedForks(const FPart* Found) {
    return Found&&Found->Kind==FPart::Timber&&Found->Finish==TEXT("bark")&&Found->TreeForks!=0;
}

// A contact can load either the trunk or one of its remaining forks.
int LoadedFork(const FPart& Piece,const FStreetWood& TimberShape,V Point,V& Arm) {
    const V At=Piece.Angle.UnrotateVector(Point-Piece.Center);
    if(At.Z<Piece.Size.Z*.5-162.) return INDEX_NONE;
    double Best=8.;
    int Fork=INDEX_NONE;
    for(const auto& Stem:TimberShape.Stems) {
        if(!Stem.Solid||(Stem.Fork!=INDEX_NONE&&!(Piece.TreeForks&(1<<Stem.Fork)))) continue;
        const V Run=Stem.B-Stem.A;
        const double Along=FMath::Clamp(((At-Stem.A)|Run)/Run.SizeSquared(),0.,1.);
        const double Distance=(At-Stem.A-Run*Along).Size()-FMath::Lerp(Stem.Bottom,Stem.Top,Along);
        if(Distance<Best) {Best=Distance;Fork=Stem.Fork;}
    }
    if(Fork==INDEX_NONE) return INDEX_NONE;
    Arm=Piece.Angle.RotateVector(At-TimberShape.Base[Fork]);
    return Fork;
}

// kg cm²/s² to kNm. A blow along the grain has little leverage.
double BreakingLoad(const FStreetTuning& Tune,V Torque) {
    const double Rate=Torque.Size()*1.e-7;
    return Rate>0.?Tune.ForkMoment/Rate:DBL_MAX;
}

UPrimitiveComponent* DropFork(FStreet& Street,UPrimitiveComponent* Tree,int Fork,double Moment) {
    FPart Trunk=Street.Parts.FindChecked(Tree);
    const FStreetWood TimberShape(Trunk);
    Trunk.TreeForks&=~(1<<Fork);
    FPart Branch;
    Branch.Site=Trunk.Site;
    Branch.Kind=FPart::Loose;
    Branch.Finish=TEXT("bough");
    Branch.TreeForks=1<<Fork;
    Branch.Angle=Trunk.Angle;
    Branch.Center=Trunk.Center+Trunk.Angle.RotateVector(TimberShape.Origin(Fork));
    FBox Extent(ForceInit);
    double Volume=0.;
    for(const auto& Stem:TimberShape.Stems) if(Stem.Fork==Fork) {
        Extent+=Stem.A;
        Extent+=Stem.B;
        Volume+=PI/3.*V::Distance(Stem.A,Stem.B)*
            (Stem.Bottom*Stem.Bottom+Stem.Top*Stem.Top+Stem.Top*Stem.Bottom);
    }
    Branch.Size=Extent.GetSize();
    Branch.BulkDensity=FPart::GreenWoodDensity*Volume/(Branch.Size.X*Branch.Area());
    // The branch can break under the hook, at a bend in the line,
    // or from a different body. Keep the actual surface under the
    // hook in all three cases, including a different, intact fork.
    const FFractureBond CrownBond(Street,Tree);
    const TWeakObjectPtr<UPrimitiveComponent> Former(Tree);
    Street.Remove(Tree);
    auto* Standing=Street.Add(Trunk);
    auto* Loose=Street.Add(Branch);
    CrownBond.TransferRetired(Street,[&](const FPart& Piece) {
        return Piece.Site==Trunk.Site&&((Piece.Kind==FPart::Timber&&Piece.TreeForks==Trunk.TreeForks)||
            (Piece.Finish==Branch.Finish&&Piece.TreeForks==Branch.TreeForks));
    });
    // The line may wrap this tree more than once. The fork can
    // give way while earlier bends are applying their reactions.
    // Keep each remaining force at the original point on its own
    // piece of wood. Never redirect all the bends to the loose tip.
    for(auto& Guide:Street.Strand.Guides) if(Guide.Body.HasSameIndexAndSerialNumber(Former)) {
        V Closest;
        const double FixedGap=Standing->GetClosestPointOnCollision(Guide.Point,Closest);
        const double FreeGap=Loose->GetClosestPointOnCollision(Guide.Point,Closest);
        if(FreeGap>=0.&&FreeGap<=.35&&(FixedGap<0.||FreeGap<FixedGap)) Guide.Body=Loose;
        else if(FixedGap>=0.&&FixedGap<=.35) Guide.Body=Standing;
        else Guide.Body.Reset();
    }
    Street.Sound(TEXT("buckle1"),Trunk.Center+Trunk.Angle.RotateVector(TimberShape.Base[Fork]));
    if(Street.ControlRun||Street.Review) UE_LOG(LogTemp,Display,TEXT("Broken fork %d site %d limb %d moment %.2f kNm mass %.2f kg remaining %d"),
        Street.Frame-48,Trunk.Site,Fork,Moment,Loose->GetMass(),int(Trunk.TreeForks));
    return Loose;
}
}

UPrimitiveComponent* FStreet::SnapFork(UPrimitiveComponent* Tree,V Point,V Force,double* HeldFraction)
{
    const FPart* Found=Parts.Find(Tree);
    if(!RootedForks(Found)||Force.Size()*440.<Tune.ForkMoment*1.e7) return nullptr;
    V Arm;
    const int Fork=LoadedFork(*Found,FStreetWood(*Found),Point,Arm);
    if(Fork==INDEX_NONE) return nullptr;
    const double YieldFraction=BreakingLoad(Tune,Arm^Force);
    if(YieldFraction>1.) return nullptr;
    // The branch carries the load as the fibres tear. Only the
    // impulse above the bending limit belongs to the free collision.
    if(HeldFraction) *HeldFraction=YieldFraction;
    return DropFork(*this,Tree,Fork,(Arm^Force).Size()*1.e-7);
}

// Return the impulse absorbed at this contact, including the part
// carried by the standing fibres before the free piece starts moving.
V FStreet::ImpactAnchored(UPrimitiveComponent* Object,V At,V Velocity,float Force,double StrikerKg,float WearLimit)
{
    auto* Found=Parts.Find(Object);
    if(!Found||(!Found->MountedRail()&&Found->Kind!=FPart::Timber)||Force<=0.f) return V::ZeroVector;
    const V Axis=Velocity.GetSafeNormal();
    const V Arrest=Velocity*StrikerKg;
    // Limit damage per strike. The work spent breaking a fibre
    // comes out of the entire stroke, even when wear is capped.
    const float Damage=FMath::Min(Force,WearLimit);
    const double Stroke=.00005*StrikerKg*Velocity.SizeSquared();
    const double Work=FMath::Min(38000.*Damage,Stroke);
    auto Release=[&](UPrimitiveComponent* Piece,double Spent) {
        // Work is quadratic in the approach speed. Only the remaining
        // motion reaches the released mass at this lever arm.
        const V Free=Velocity*FMath::Sqrt(FMath::Clamp(1.-Spent,0.,1.));
        const double Kg=PointMass(Piece->BodyInstance,At,Axis);
        const V Transfer=Free*(Kg*StrikerKg/FMath::Max(.001,Kg+StrikerKg));
        Piece->AddImpulseAtLocation(Transfer,At);
        return (Velocity-Free)*StrikerKg+Transfer;
    };
    if(RootedForks(Found)&&At.Z>=Found->Center.Z+Found->Size.Z*.5-162.) {
        V Arm;
        if(LoadedFork(*Found,FStreetWood(*Found),At,Arm)!=INDEX_NONE) {
            double Spent=1.;
            if(auto* Branch=SnapFork(Object,At,Axis*(Work*10000./22.),&Spent))
                return Release(Branch,Spent*Work/Stroke);
            return Arrest;
        }
    }
    const float Threshold=Tune.Threshold(*Found);
    const double Remaining=Threshold-Found->Wear;
    Found->Wear+=Damage;
    Dirty=true;
    if(Found->MountedRail()) {
        if(Found->Wear<Threshold) return Arrest;
        Unbolt(Object,*Found);
        Sound(TEXT("buckle1"),At);
        return Release(Object,Remaining/Force);
    }
    Sound(TEXT("spall1"),At);
    if(Found->Wear<Threshold) {
        if(Damage<=Tune.ChipThreshold(*Found)) return Arrest;
        FPart Stem=*Found;
        const FFractureBond StemBond(*this,Object);
        Remove(Object);
        const double Scale=1.-FMath::Min(.009f,Damage*.023f);
        FPart Splinter=Stem; Splinter.Kind=FPart::Loose;Splinter.Finish=TEXT("log");
        Splinter.Size=V(Stem.Size.X*.34,Stem.Size.Y*.34,Stem.Size.Z*(1-Scale*Scale)/.1156);
        Splinter.Center=At-Axis*17;
        Stem.Size.X*=Scale; Stem.Size.Y*=Scale;
        Add(Stem);
        StemBond.Transfer(*this,Stem);
        const V Ahead=-Velocity*.17+Up*213,Spin=Random.VRand()*6.;
        const double Limit=.00005*Splinter.Kilograms()*(Ahead.SizeSquared()+.25*Spin.SizeSquared()*Splinter.Size.SizeSquared());
        const double Share=FMath::Sqrt(FMath::Min(1.,Work/FMath::Max(.001,Limit)));
        Add(Splinter,Ahead*Share,Spin*Share);
        return Arrest;
    }
    FPart Stem=*Found;
    const FFractureBond TreeBond(*this,Object);
    Remove(Object);
    UPrimitiveComponent* Root=nullptr;
    const V Base=Stem.Center-Up*(Stem.Size.Z*.5);
    if(Stem.Size.Z>=48) {
        FPart Stump=Stem;
        Stump.Size.Z=FMath::Clamp(At.Z-Base.Z,14.,Stem.Size.Z-27.);
        Stump.Center=Base+Up*(Stump.Size.Z*.5);
        Stump.Finish=TEXT("log");
        Stump.Wear=0;
        Root=Add(Stump);
        Stem.Size.Z-=Stump.Size.Z;
        Stem.Center+=Up*(Stump.Size.Z*.5+1);
    }
    Stem.Wear=0;Stem.Kind=FPart::Loose;
    auto* Crown=Add(Stem);
    TreeBond.TransferRetired(*this,[&](const FPart& Piece) {
        return Parts.Find(Crown)==&Piece||(Root&&Parts.Find(Root)==&Piece);
    });
    Sound(TEXT("buckle1"),At);
    return Release(Crown,Remaining/Force);
}

void FStreet::FHeelStrike::Strike(FStreet& Street,FCreature& G,int Leg,double Dt) const
{
    if(!IsValid(Surface)||Dt<=0.||Depth<=0.||G.Pads[Leg].Support.IsValid()) return;
    // A broad patch can straddle two forks or reach through another
    // object. Check the first hit again before retiring an instance.
    FCollisionQueryParams Probe;
    Probe.AddIgnoredComponent(G.Body);
    FHitResult Hit;
    if(!Street.World->LineTraceSingleByChannel(Hit,SkinStart,Goal,ECC_Visibility,Probe)||
        Hit.bStartPenetrating||Hit.GetComponent()!=Surface) return;
    const V Into=-Hit.ImpactNormal;
    const double Advance=FMath::Min((Goal-SkinStart)|Into,(Goal-PadStart)|Into);
    if(Advance<=0.) return;
    // A changed pose can shorten a whole leg in one frame. It cannot
    // deliver more normal speed than the body and its active stroke.
    const double ApproachRate=G.Body->GetPhysicsLinearVelocityAtPoint(Hit.ImpactPoint)|Into;
    const double Speed=FMath::Min(Advance/Dt,ApproachRate+G.PadSpeedLimit());
    if(Speed<=0.) return;
    const double Kg=FMath::Min(.25*G.PhysicalMass(),FStreet::PointMass(G.Body->BodyInstance,Hit.ImpactPoint,Into));
    const double Work=.00005*Kg*Speed*Speed;
    // Match the static shoulder fracture scale. Exclude tangent travel
    // and apply the actual impulse left after branch or trunk failure.
    V Resist;
    if(const auto* Id=Street.SignalParts.Find({Surface,Hit.Item})) {
        const auto& Pole=Street.Crossings[*Id];
        const int Segment=Pole.CableIndex(Surface,Hit.Item);
        if(Segment==INDEX_NONE) return;
        V LineSpeed;
        const double Mobility=Pole.CableMobility(Segment,LineSpeed)*V::VectorPlaneProject(Into,Pole.Outward).SizeSquared();
        const double Relative=Speed-(LineSpeed|Into);
        if(Relative<=0.) return;
        Resist=Into*(Relative*Kg/(1.+Mobility*Kg));
        if(Street.PullWire(Surface,Hit.Item,Resist/Dt))
            Resist=Resist.GetClampedToMaxSize(Street.Tune.CableLimit*100000.*Dt);
        if(Street.ControlRun) UE_LOG(LogTemp,Display,TEXT("Pad wire %d leg %d return %.2f Ns"),
            Street.Frame-48,Leg,Resist.Size()*.01);
    } else {
        if(Surface==Street.FrameTrim&&(Instance!=Hit.Item||!Street.ResolveTrim(Hit))) return;
        Resist=Street.ImpactAnchored(Hit.GetComponent(),Hit.ImpactPoint,Into*Speed,Work/20400.,Kg,1.54f);
    }
    G.Body->AddImpulseAtLocation(-Resist,Hit.ImpactPoint);
    G.LoadImpact(-Resist/G.PhysicalMass());
    if(Street.TitanRun||Street.SidewalkRun) {
        const auto* Part=Street.Parts.Find(Hit.GetComponent());
        const TCHAR* Material=Part&&Part->Finish==TEXT("wroughtIron")?TEXT("rail"):
            Street.SignalParts.Contains({Surface,Hit.Item})?TEXT("wire"):TEXT("timber");
        UE_LOG(LogTemp,Display,TEXT("Pad %s %d leg %d work %.2f J return %.2f Ns at %s"),
            Material,Street.Frame-48,Leg,Work,Resist.Size()*.01,*Hit.ImpactPoint.ToCompactString());
    }
}

void FTendonRelease::Resolve(FStreet& Street,double MovingGain)
{
    auto& Cord=Street.Strand;
    while(Cord.Tension>0.) {
        // Find the first joint to reach its bending limit without
        // destroying any of the stronger receivers in the process.
        TArray<UPrimitiveComponent*,TInlineAllocator<4>> Receivers;
        auto Visit=[&](UPrimitiveComponent* Body) {
            const auto* Piece=Body?Street.Parts.Find(Body):nullptr;
            if(Piece&&(RootedForks(Piece)||FBracketLoad::Supported(*Piece))) Receivers.AddUnique(Body);
        };
        Visit(Street.Anchor);
        for(const auto& Guide:Cord.Guides) Visit(Guide.Body.Get());

        UPrimitiveComponent* Next=nullptr;
        int NextFork=INDEX_NONE;
        double Weakest=DBL_MAX;
        FBracketLoad YieldingBracket;
        for(auto* Receiver:Receivers) {
            const FPart& Piece=Street.Parts.FindChecked(Receiver);
            auto Each=[&](auto Include) {
                if(Street.Anchor==Receiver) Include(Cord.Handhold,-Cord.TerminalAxis);
                for(const auto& Guide:Cord.Guides)
                    if(Guide.Body.Get()==Receiver) Include(Guide.Point,Guide.Turn);
            };
            if(FBracketLoad::Supported(Piece)) {
                FBracketLoad Bracket;
                Each([&](V Point,V Turn) {Bracket.Add(Piece,Point,-Turn.Z);});
                const double Threshold=Bracket.Threshold(Piece,Street.Tune);
                if(Threshold>=Cord.Tension||Threshold>=Weakest) continue;
                Weakest=Threshold;
                Next=Receiver;
                NextFork=INDEX_NONE;
                YieldingBracket=Bracket;
                continue;
            }
            double Weight=0.;
            Each([&](V,V Turn) {Weight+=Turn.Size();});
            if(Cord.Tension*Weight*440.<Street.Tune.ForkMoment*1.e7) continue;
            const FStreetWood TimberShape(Piece);
            V Torque[UE_ARRAY_COUNT(TimberShape.Base)];
            for(V& Sum:Torque) Sum=V::ZeroVector;
            Each([&](V Point,V Turn) {
                V Arm;
                const int Fork=LoadedFork(Piece,TimberShape,Point,Arm);
                if(Fork!=INDEX_NONE) Torque[Fork]+=Arm^Turn;
            });
            for(int Fork=0;Fork<UE_ARRAY_COUNT(Torque);++Fork) {
                const double Threshold=BreakingLoad(Street.Tune,Torque[Fork]);
                if(Threshold>Cord.Tension||Threshold>=Weakest) continue;
                Weakest=Threshold;
                Next=Receiver;
                NextFork=Fork;
            }
        }
        if(!Next) break;
        // Transfer all the contacts before solving the common line
        // tension again. Only excess load accelerates the released body.
        if(NextFork==INDEX_NONE) YieldingBracket.Release(Street,Next,Cord.Tension);
        else Next=DropFork(Street,Next,NextFork,Street.Tune.ForkMoment*Cord.Tension/Weakest);
        auto& Fresh=Broken.Emplace_GetRef(Next);
        Fresh.Threshold=Weakest;
        if(Street.Anchor==Next) Fresh.Add(Cord.Handhold,-Cord.TerminalAxis);
        for(const auto& Guide:Cord.Guides) if(Guide.Body.Get()==Next)
            Fresh.Add(Guide.Point,Guide.Turn);
        if(Fresh.Points==0) {Cord.Tension=Weakest;break;}
        const double Added=Fresh.InverseMass();
        Cord.Tension=Weakest+(Cord.Tension-Weakest)*MovingGain/(MovingGain+Added);
        MovingGain+=Added;
    }
}

