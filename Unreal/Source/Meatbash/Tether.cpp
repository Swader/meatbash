#include "Simulation.h"
#include "ContactHull.h"
#include "TendonStrip.h"
#include "FractureBond.h"
#include "TendonLoad.h"
#include "Engine/OverlapResult.h"

bool FStreet::FTether::FPaw::Adhesion(V& At,V& Face) const
{
    FTransform Basis;
    if(Strain<.03||!AttachmentFrame(SkinBase.Get(),SkinInstance,Basis)) return false;
    At=Basis.TransformPosition(SkinPoint);
    Face=Basis.TransformVectorNoScale(SkinNormal);
    return true;
}

bool FStreet::PullWire(UPrimitiveComponent* Object,int Slot,V Force)
{
    const auto* Id=SignalParts.Find({Object,Slot});
    if(!Id) return false;
    auto& Pole=Crossings[*Id];
    const int Section=Pole.CableIndex(Object,Slot);
    if(Section==INDEX_NONE) return false;
    check(Pole.Cables.Num()==UE_ARRAY_COUNT(Pole.Runs)*14);
    const double U=(Section%14+.5)/14.;
    auto& Run=Pole.Runs[Section/14];
    const V Across=V::VectorPlaneProject(Force,Pole.Outward);
    if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Wire load %d slot %d kN %.3f bend %.2f"),Frame-48,Slot,Force.Size()*.00001,Run.Bend(U).Size());
    if(Force.Size()<=Tune.CableLimit*100000.) {
        if(Across.SizeSquared()>1.) {
            Run.Active=true;
            for(int k=0;k<2;k++) Run.Load[k]+=Across*FMath::Sin((k+1)*PI*U);
        }
        return false;
    }
    DisconnectSignal(Pole,false,true,Dir(Force),false);
    Dirty=true;
    return true;
}

// The cantilever and both lights move as a single damped mode.
// Return the portion of a rigid collision which the moving arm
// cannot transmit. Use the same deflection for rendering and Chaos.
FStreet::FCrossing::FArmStop FStreet::FCrossing::StrikeArm(V At,V Impulse,double Kg)
{
    if(ArmBegin==INDEX_NONE||!Slots.IsValidIndex(ArmBegin)||Kg<=0.) return {};
    const V Lever=At-ArmPivot();
    const V Span=FQuat::MakeFromRotationVector(Flex).RotateVector(-(Up^Outward));
    const double Distance=Lever|Span;
    if(Distance<26.||Impulse.SizeSquared()<250.*250.) return {};
    if(Unloaded.IsEmpty()) {
        for(int i=ArmBegin;i<Slots.Num();++i) {
            FTransform Rest;
            if(!Slots[i].Key->GetInstanceTransform(Slots[i].Value,Rest,true)) {
                Unloaded.Reset();
                return {};
            }
            Unloaded.Add(Rest);
        }
    }
    // Hollow steel tube and two signal heads. Mass in kg, length in cm.
    constexpr double Inertia=83.*1020.*1020./3.+24.*(473.*473.+941.*941.);
    // The arm yields only across its span, but the reaction still
    // follows the contact normal. Resolve the arm's inverse mass in
    // that direction so the two contact speeds agree after the hit.
    const double Arrest=Impulse.Size();
    const V Normal=Impulse/Arrest;
    const V Moment=(Span*Distance)^Normal;
    // The rigid report stopped the striker at a fixed instance.
    // Subtract the speed already carried by this point on the arm.
    const double Closing=Arrest/Kg-(Moment|AngularRate);
    if(Closing<=0.) return {Impulse,0.};
    const double Shared=Closing/(1./Kg+Moment.SizeSquared()/Inertia);
    AngularRate+=Moment*(Shared/Inertia);
    return {Impulse-Normal*Shared,.00005*Closing*Shared};
}

void FStreet::FCrossing::StepArm(double Dt,double Frequency)
{
    if(Unloaded.IsEmpty()) return;
    if(Slots.IsEmpty()) {Unloaded.Reset();return;}
    const double Omega=2.*PI*Frequency;
    for(double Left=Dt;Left>0.;Left-=.005) {
        const double H=FMath::Min(.005,Left);
        AngularRate-=H*(Flex*Omega*Omega+AngularRate*(.39*Omega));
        Flex=(Flex+AngularRate*H).GetClampedToMaxSize(.29);
    }
    const bool Settled=Flex.SizeSquared()+AngularRate.SizeSquared()/(Omega*Omega)<1.e-8;
    if(Settled) Flex=AngularRate=V::ZeroVector;
    const FQuat Rotation=FQuat::MakeFromRotationVector(Flex);
    const V Pivot=ArmPivot();
    for(int k=0;k<Unloaded.Num();k++) {
        const auto& Slot=Slots[ArmBegin+k];
        const auto& Rest=Unloaded[k];
        FTransform Pose=Rest;
        Pose.SetRotation(Rotation*Rest.GetRotation());
        Pose.SetLocation(Pivot+Rotation.RotateVector(Rest.GetLocation()-Pivot));
        if(k==1) {
            // The stay is pinned to the post above the moving arm.
            const V A=Pivot+Up*122.;
            const V B=Pivot+Rotation.RotateVector(-(Up^Outward)*838.);
            Pose=FTransform(FRotationMatrix::MakeFromZ(B-A).ToQuat(),(A+B)*.5,V(.05,.05,V::Dist(A,B)*.01));
        }
        Slot.Key->UpdateInstanceTransform(Slot.Value,Pose,true,true,true);
    }
    if(Settled) Unloaded.Reset();
}

void FStreet::StepCables(float Dt)
{
    SignalPrior.Reset();
    SignalStep=Frame;
    auto Remember=[&](const TPair<Batch*,int32>& Slot) {
        if(!SignalParts.Contains({Slot.Key,Slot.Value})||
           Slot.Key->GetCollisionResponseToChannel(ECC_Visibility)!=ECR_Block) return;
        FTransform Basis;
        if(AttachmentFrame(Slot.Key,Slot.Value,Basis)) SignalPrior.Add({Slot.Key,Slot.Value},Basis);
        else if(ControlRun) UE_LOG(LogTemp,Warning,TEXT("Limb receiver %d missing prior %s slot %d"),
            Frame-48,*GetNameSafe(Slot.Key),Slot.Value);
    };
    for(auto& Pole:Crossings) {
        if(!Pole.Unloaded.IsEmpty()) {
            if(Pole.Slots.IsValidIndex(Pole.ArmBegin))
                for(int k=Pole.ArmBegin;k<Pole.Slots.Num();++k) Remember(Pole.Slots[k]);
            Pole.StepArm(Dt,Tune.SignalFrequency);
            if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Signal flex %d tip %.2f cm"),
                Frame-48,1020.*FMath::Sin(Pole.Flex.Size()));
        }
        if(Pole.Cables.IsEmpty()) continue;
        for(int Row=0;Row<2;Row++) {
            auto& Run=Pole.Runs[Row];
            if(!Run.Active) continue;
            // Short steps keep frame hitches from exciting the wire.
            double Activity=0.;
            for(int k=0;k<2;k++) {
                const double Omega=(k+1)*20.;
                V& X=Run.Offset[k];
                V& Velo=Run.Rate[k];
                Run.Advance(k,Dt,X,Velo,Run.Load[k]);
                Run.Load[k]=V::ZeroVector;
                Activity+=X.SizeSquared()+Velo.SizeSquared()/(Omega*Omega);
            }
            if(Activity<.0004) Run=FCrossing::FRun{};
            for(int k=0;k<14;k++) {
                const auto& Section=Pole.Cables[Row*14+k];
                Remember(Section);
                const V A=Pole.CablePoint(Row,k/14.),B=Pole.CablePoint(Row,(k+1)/14.);
                const auto Axis=FRotationMatrix::MakeFromZ(B-A).ToQuat();
                const FTransform Pose(Axis,(A+B)*.5,V(.023,.023,V::Distance(A,B)*.01));
                Section.Key->UpdateInstanceTransform(Section.Value,Pose,true,k==13,true);
            }
        }
    }
}

// Position-based tendon with a unilateral stretch constraint. Move the
// interior mass with the endpoints, then let gravity and inertia bow it.
// Swept particles keep a fast sideways swing on the near side of a wire.
double FStreet::FTether::Route(FStreet& Street,V Start,V End,float Dt)
{
    const V Span=End-Start;
    const double Distance=Span.Size();
    const V Axis=Span.GetSafeNormal();
    const double Thickness=FMath::Min3(14.,.132*Street.Player.Radius(),Distance*.073);
    const double Step=FMath::Max(.0001,double(Dt));
    const double Link=FMath::Max(Distance,Rest)/Links;
    V Was[Links+1];
    if(!Routed) {
        for(int i=0;i<=Links;i++) {
            Line[i]=Start+Span*(double(i)/Links);
            Velocity[i]=V::ZeroVector;
        }
    }
    const V StartShift=Start-Line[0],EndShift=End-Line[Links];
    // Tension from the preceding step is zero just before the rope
    // catches a falling body. Estimate when the available slack will
    // run out over this step so the free spans straighten on the
    // catch. Only the measured routed extension can pull the player.
    const double Opening=FMath::Max(.0,(EndShift-StartShift)|Axis);
    const double TakeUp=Opening>0.&&Distance-Opening<Rest&&LastLoad==0.?FMath::Max(.0,Distance+Opening-Rest):0.;
    const double LineLoad=FMath::Max(LastLoad,Street.Player.PhysicalMass()*164.*TakeUp);
    for(int i=0;i<=Links;i++) Was[i]=Line[i];
    Line[0]=Start;
    Line[Links]=End;
    V Normal[Links+1]{},Contact[Links+1]{};
    UPrimitiveComponent* Touch[Links+1]{};
    int Slots[Links+1]{};
    for(int i=1;i<Links;i++) {
        const double U=double(i)/Links;
        const V Shift=FMath::Lerp(StartShift,EndShift,U);
        const V Drift=Velocity[i]*FMath::Exp(-Step*4.3)-Up*(Street.Tune.Gravity*Step);
        Line[i]+=FMath::Lerp(Drift*Step,Shift,.34+.43*FMath::Square(2.*U-1.));
    }
    for(int Pass=0;Pass<10;Pass++) {
        for(int j=0;j<Links;j++) {
            const int a=Pass%2?Links-1-j:j,b=a+1;
            const V D=Line[b]-Line[a];
            const double Gap=D.Size();
            if(Gap<=Link) continue;
            const V Fix=D*((Gap-Link)/Gap);
            if(a) Line[a]+=Fix*(b==Links?1.:.5);
            if(b!=Links) Line[b]-=Fix*(a?.5:1.);
        }
        // A tensioned free span settles to the chord between its two
        // latest bearing points. Keep the weight of the strand itself.
        // Do this before the final point sweeps and the rail sweeps.
        if(Pass==8&&LineLoad>0.) {
            const double BodyWeight=Street.Player.PhysicalMass()*Street.Tune.Gravity;
            const double Relax=1.-FMath::Exp(-Step*36.*FMath::Min(1.,LineLoad/FMath::Max(1.,.32*BodyWeight)));
            int StartLink=0;
            for(int EndLink=1;EndLink<=Links;EndLink++) {
                if(EndLink<Links&&!Touch[EndLink]) continue;
                const double Width=V::Distance(Line[StartLink],Line[EndLink]);
                const double Sag=FMath::Min(.08*Width,.042*BodyWeight*Width*Width/
                    (8.*FMath::Max(1.,Distance)*LineLoad));
                for(int k=StartLink+1;k<EndLink;k++) {
                    const double U=double(k-StartLink)/(EndLink-StartLink);
                    const V Target=FMath::Lerp(Line[StartLink],Line[EndLink],U)-Up*(4.*U*(1.-U)*Sag);
                    Line[k]=FMath::Lerp(Line[k],Target,Relax);
                }
                StartLink=EndLink;
            }
        }
        // Spread local kinks along the fascicles, without pulling the
        // ends off the body or the adhesive pad.
        for(int i=1;i<Links;i++) {
            Line[i]+=(Line[i-1]+Line[i+1]-Line[i]*2.)*.13;
            if(Pass!=3&&Pass!=9) continue;
            const auto Hit=Street.Trace(Was[i],Line[i],Thickness,Street.Player.Body,Street.Held);
            if(!Hit.bBlockingHit||!Hit.GetComponent()->IsPhysicsCollisionEnabled()) continue;
            const V N=Hit.Normal.GetSafeNormal(1.e-6,Hit.ImpactNormal);
            const V Centre=Hit.bStartPenetrating?Was[i]+N*Hit.PenetrationDepth:V(Hit.Location);
            Line[i]+=N*FMath::Max(0.,((Centre-Line[i])|N)+.22);
            Normal[i]=N;
            Contact[i]=Centre-N*Thickness;
            Touch[i]=Hit.GetComponent();Slots[i]=Hit.Item;
        }
    }
    // A rail can fit between two particles. Sweep the entire link and
    // resolve its nearest point, weighting the endpoints by leverage.
    for(int j=0;j<Links;j++) {
        const V Delta=Line[j+1]-Line[j];
        const double Square=Delta.SizeSquared();
        if(Square<1.) continue;
        // Sweeping each joint misses a wire crossing the middle of
        // a long link between frames. Sample the swept span from the
        // incoming side, only subdividing fast transverse motion.
        const V Direction=Delta/FMath::Sqrt(Square);
        const double Travel=FMath::Max(V::VectorPlaneProject(Line[j]-Was[j],Direction).Size(),
            V::VectorPlaneProject(Line[j+1]-Was[j+1],Direction).Size());
        const int Steps=FMath::Max(1,FMath::CeilToInt(Travel/FMath::Max(.1,Thickness)));
        for(int k=1;k<=Steps;++k) {
            const double T=double(k)/Steps;
            const V From=FMath::Lerp(Was[j],Line[j],T),To=FMath::Lerp(Was[j+1],Line[j+1],T);
            const auto Hit=Street.Trace(From,To,Thickness,Street.Player.Body,Street.Held);
            if(!Hit.bBlockingHit||Hit.bStartPenetrating||!Hit.GetComponent()->IsPhysicsCollisionEnabled()) continue;
            if(Hit.GetComponent()==Street.Anchor&&Hit.Item==Instance&&
               V::DistSquared(Hit.ImpactPoint,FMath::Lerp(Was[Links],End,T))<FMath::Square(Thickness*2.7)) continue;
            const double U=FMath::Clamp(((Hit.ImpactPoint-From)|(To-From))/FMath::Max(1.,(To-From).SizeSquared()),0.,1.);
            const V Radial=V::VectorPlaneProject(Hit.Normal,(To-From).GetSafeNormal()).GetSafeNormal();
            if(Radial.IsNearlyZero()) continue;
            const double Depth=Thickness-((Line[j]+Delta*U-Hit.ImpactPoint)|Radial);
            if(Depth<=0.) continue;
            const double A=j?1.-U:0.,B=j+1<Links?U:0.;
            const V Push=Radial*(Depth/FMath::Max(.35,A*A+B*B));
            Line[j]+=Push*A;
            Line[j+1]+=Push*B;
            const int Closer=A>B?j:j+1;
            if(Closer>0&&Closer<Links) {
                Touch[Closer]=Hit.GetComponent();
                Slots[Closer]=Hit.Item;
                Normal[Closer]=Radial;
                Contact[Closer]=Hit.ImpactPoint;
            }
            break;
        }
    }
    // The following link can push a shared knot through a narrow
    // upright after the first sweep. Only a cut through the core
    // needs another solve. Keep the incoming side of each affected
    // convex member, including the rung beside the upright.
    if(Routed) for(int j=1;j+1<Links;++j) {
        if(!Touch[j]&&!Touch[j+1]) continue;
        auto Cut=Street.Trace(Line[j],Line[j+1],0.,Street.Player.Body,Street.Held);
        if(Cut.bStartPenetrating)
            Cut=Street.Trace(Line[j+1],Line[j],0.,Street.Player.Body,Street.Held);
        auto* Piece=Cut.GetComponent();
        if(!Cut.IsValidBlockingHit()||!Piece||!Piece->IsPhysicsCollisionEnabled()) continue;
        if(Piece==Street.Anchor&&Cut.Item==Instance&&V::DistSquared(Cut.ImpactPoint,End)<FMath::Square(2.7*Thickness)) continue;
        auto* Body=Piece->GetBodyInstance(NAME_None,true,Cut.Item);
        if(!Body) continue;
        const V Before=FMath::ClosestPointOnSegment(Cut.ImpactPoint,Was[j],Was[j+1]);
        VisitContactHulls(*Body,[&](const Chaos::FImplicitObject& Hull,const FTransform& Frame,const FBox& Bounds) {
            if(Bounds.ComputeSquaredDistanceToPoint(Frame.InverseTransformPosition(Cut.ImpactPoint))>
               FMath::Square(Thickness)) return;
            Chaos::FVec3 LocalNormal;
            const double Gap=Hull.PhiWithNormal(Frame.InverseTransformPosition(Before),LocalNormal);
            if(Gap<=0.) return;
            const V Away=Frame.TransformVectorNoScale(LocalNormal);
            const V At=Before-Away*Gap;
            // Never push the line farther out than it arrived. A
            // glancing impact retains all travel along the surface.
            const double Limit=FMath::Min3(Thickness,(Was[j]-At)|Away,(Was[j+1]-At)|Away);
            if(Limit<=0.) return;
            for(int k=j;k<=j+1;++k) {
                const double Push=Limit-((Line[k]-At)|Away);
                if(Push<=0.) continue;
                Line[k]+=Away*Push;
                Touch[k]=Piece;
                Slots[k]=Cut.Item;
                Normal[k]=Away;
                Contact[k]=At;
                if(Street.ControlRun) UE_LOG(LogTemp,Display,
                    TEXT("Tendon corner %d node %d push %.2f normal %s at %s"),
                    Street.Frame-48,k,Push,*Away.ToCompactString(),*At.ToCompactString());
            }
        });
    }
    double Arc=0.;
    int RoutedContacts=0;
    Guides.Reset();
    FirstGuide=Links;
    LastGuide=0;
    for(int i=1;i<=Links;i++) {
        Arc+=V::Distance(Line[i],Line[i-1]);
        if(i==Links) break;
        Velocity[i]=((Line[i]-Was[i])/Step).GetClampedToMaxSize(2600.);
        if(!Touch[i]) continue;
        // A later bend can draw a neighbouring span away from its
        // original hit. Never transfer load across the remaining gap.
        const double Gap=FMath::Min(FMath::PointDistToSegment(Contact[i],Line[i-1],Line[i]),
            FMath::PointDistToSegment(Contact[i],Line[i],Line[i+1]));
        if(Gap>Thickness+.35) continue;
        ++RoutedContacts;
        FirstGuide=FMath::Min(FirstGuide,i);
        LastGuide=i;
        Velocity[i]=V::VectorPlaneProject(Velocity[i],Normal[i])*.81;
        const V Turn=(Line[i-1]-Line[i]).GetSafeNormal()+(Line[i+1]-Line[i]).GetSafeNormal();
        // A guide can resist a bend but cannot pull a departing
        // strand back onto it. Defer the reaction until this step's
        // extension and tension have actually been solved.
        const double Bend=Turn|Normal[i];
        if(Bend<-.00001) Guides.Add({Touch[i],Contact[i],Normal[i]*Bend,Slots[i]});
    }
    PullAxis=(Line[1]-Start).GetSafeNormal(1.e-6,Axis);
    TerminalAxis=(End-Line[Links-1]).GetSafeNormal(1.e-6,Axis);
    Routed=true;
    if(Street.ControlRun) UE_LOG(LogTemp,Display,TEXT("Tendon route %d arc %.2f chord %.2f contacts %d pitch %.2f yaw %.2f"),
        Street.Frame-48,Arc,Distance,RoutedContacts,Swing.X,Swing.Z);
    return Arc;
}

void FStreet::FTether::Rotate(const FCreature& G,V Speed,float Dt)
{
    if(!Stuck&&Swing.IsZero()&&TurnRate.IsZero()) return;
    const V Right=Up^G.Facing;
    V Goal=V::ZeroVector;
    // A slack tendon cannot apply a righting moment, even when
    // both ends are moving quickly. Blend into the angular response
    // as the strand approaches one body weight of tension.
    const double Gravity=FMath::Max(1.,double(-G.Body->GetWorld()->GetGravityZ()));
    const double Bearing=SupportedWeight(Gravity*G.PhysicalMass());
    if(Bearing>0.) {
        const V Tangent=V::VectorPlaneProject(Speed,PullAxis);
        const double Hang=Bearing*(1.-Grip);
        const double Pitch=FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(PullAxis.Z,-1.,1.)));
        // Torque at an off-centre shoulder. The forequarters follow
        // the loaded segment and the pelvis trails the tangential motion.
        const V Forward=G.Facing;
        const double Side=FMath::Tanh((Tangent|Right)/620.);
        const V Joint=Rot(Swing.X,Swing.Z,Swing.Y).RotateVector(V(.57,.21,.31));
        const V Moment=Joint^V(PullAxis|Forward,PullAxis|Right,PullAxis.Z);
        const double Lift=FMath::Clamp(Pull,.0,1.);
        const double Arc=FMath::Tanh((Tangent|Forward)/610.);
        Goal=V(.61*Pitch+14.*FMath::Tanh(Speed.Z/410.)-19.*Arc,
            Side*41.+(PullAxis|Right)*17.,(PullAxis|Right)*41.-Side*27.)*Hang;
        Goal+=V(-Moment.Y,-Moment.X,Moment.Z)*(Lift*49.*(1.-Grip));
    }
    // A probing toe can brush falling wood without supporting the
    // torso. Recover in proportion to the load at the moving contact.
    // The leg finishing a wall thrust already supplied its moment.
    double Support=(Climbing||Grip>0.)&&LaunchVelocity.IsNearlyZero()?1.:0.;
    if(Support==0.&&!G.Plants.IsEmpty()) {
        const double Share=G.PhysicalMass()/G.Plants.Num();
        for(const auto& Foot:G.Plants) {
            double Load=G.Support(Foot,Speed)*G.PlantShare(Foot.Index);
            if(Load<=0.) continue;
            if(auto* Floor=Foot.Floor.Get();Floor&&Floor->IsSimulatingPhysics())
                Load*=FMath::Min(1.,Floor->GetMass()/Share);
            Support+=Load*Foot.Normal.Z/(Gravity*G.Plants.Num());
        }
        Support=FMath::Min(1.,Support);
    }
    // Line tension can pitch the chest but cannot arrest rotation
    // about the line itself. Keep that part of any impact until the
    // feet can take weight. TurnRate is pitch, roll, yaw in degrees.
    const double Base=FMath::Clamp(14.*FMath::Sqrt(100./G.PhysicalMass()),6.,19.);
    const double Free=Base*FMath::Lerp(.21,1.,Support);
    const double Freq=FMath::Lerp(Free,Base,Bearing);
    const V Twist(-(PullAxis|Right),-(PullAxis|G.Facing),PullAxis.Z);
    for(double Left=Dt;Left>0.;Left-=.008) {
        const double H=FMath::Min(.008,Left);
        V Accel=(Goal-Swing)*Freq*Freq-TurnRate*(1.34*Freq);
        if(Freq>Free) {
            const V Recovery=-Swing*Free*Free-TurnRate*(1.34*Free);
            Accel+=Twist*((Recovery-Accel)|Twist);
        }
        TurnRate+=Accel*H;
        Swing+=TurnRate*H;
    }
    if(Goal.IsZero()&&Swing.SizeSquared()+TurnRate.SizeSquared()<.00001) Swing=TurnRate=V::ZeroVector;
}

double FStreet::TendonReach() const
{
    const double Grown=FMath::Clamp(FMath::Pow(Player.Mass*.01,.36),.37,1.);
    return Tune.TendonReach*Grown*(Invasion.Learned(FInvasion::Intake)?Tune.TendonGain:1.);
}

// Before adhesion the distal pad advances along a straight span. Carry
// the paid length with the socket and the receiver before paying out more.
// Keep the two previous endpoints in Line until Route takes over.
static FHitResult CastBlock(const FStreet& Street,V Root,V End,V Tip,bool& AtTip)
{
    const auto& S=Street.Strand;
    const V Before=S.Line[0],OldTip=S.Line[FStreet::FTether::Links];
    const V Carried=Root+(Tip-Root).GetClampedToMaxSize(V::Dist(Before,OldTip));
    const double Gauge=S.CastRadius;
    auto Probe=[&](V From,V To) {
        const auto Hit=Street.Trace(From,To,Gauge,Street.Player.Body,Street.Held);
        // Keep the intended patch, including its local normal on a
        // rotating body. A different face of the same mesh can block.
        if(Hit.IsValidBlockingHit()&&Hit.GetComponent()==Street.Anchor&&Hit.Item==S.Instance&&
           (Hit.ImpactNormal|S.TipNormal)>.98&&
           V::DistSquared(Hit.ImpactPoint,End)<=FMath::Square(2.*Gauge)) return FHitResult();
        return Hit;
    };
    AtTip=false;
    if(!OldTip.Equals(Before)) {
        const auto Front=OldTip.Equals(Carried)?FHitResult():Probe(OldTip,Carried);
        const double Travel=FMath::Max(V::Dist(Before,Root),V::Dist(OldTip,Carried));
        const int Steps=FMath::Max(1,FMath::CeilToInt(Travel/Gauge));
        for(int i=1;i<=Steps;++i) {
            const double T=double(i)/Steps;
            if(Front.bBlockingHit&&Front.Time<=T) {
                AtTip=true;
                return Front;
            }
            const auto Side=Probe(FMath::Lerp(Before,Root,T),FMath::Lerp(OldTip,Carried,T));
            if(Side.bBlockingHit) return Side;
        }
    }
    AtTip=true;
    return Carried.Equals(Tip)?FHitResult():Probe(Carried,Tip);
}

void FStreet::Tendril(const FInputFrame& I,float Dt)
{
    StepCables(Dt);
    auto& S=Strand;
    const V Root=Player.Pos();
    const double Radius=Player.Radius();
    const double Kg=Player.PhysicalMass();
    const V Speed=Player.Body->GetPhysicsLinearVelocity();
    FTransform Basis;
    auto SetCastReceiver=[&](const FHitResult& Hit) {
        if(!Hit.bBlockingHit||Hit.bStartPenetrating||!AttachmentFrame(Hit.GetComponent(),Hit.Item,Basis)) return false;
        Anchor=Hit.GetComponent();
        S.Instance=Hit.Item;
        Hook=Basis.InverseTransformPosition(Hit.ImpactPoint);
        S.ContactNormal=Basis.InverseTransformVectorNoScale(Hit.ImpactNormal);
        return true;
    };
    auto Bind=[&](const FHitResult& Hit,double Gauge) {
        if(!SetCastReceiver(Hit)) return false;
        S.CastRadius=Gauge;
        S.Line[0]=S.Line[FTether::Links]=Root;
        S.Travelled=Radius*.55;
        S.Stuck=S.Routed=false;
        S.CastAt=Time;
        S.Peel=1.;
        return true;
    };
    const bool Extending=Player.Preload>0.&&!S.LaunchVelocity.IsNearlyZero();
    const bool Pressing=I.Sling&&!Counter.Turning()&&Player.Stun<=0.f;
    // Both a close climb and an approach underneath a ledge need
    // a reachable upright. Only a planted pad can exert force.
    auto CloseWall=[&]() {
        const auto Face=Trace(Root,Root+Dir(I.Move)*Radius*1.29,.061*Radius,Player.Body);
        return Face.IsValidBlockingHit()&&FMath::Abs(Face.ImpactNormal.Z)<.4&&
            Face.GetComponent()->IsPhysicsCollisionEnabled()&&!Face.GetComponent()->IsSimulatingPhysics()
            ?Face:FHitResult();
    };
    const bool CanReach=Player.Squeeze<.12f&&I.Move.SizeSquared()>.1&&!Player.Grip.IsValid()&&!Held;
    bool Scrambling=false;
    if(I.Feed&&!I.Sling&&!Counter.Turning()&&Player.Stun<=0.f&&CanReach) {
        const auto Face=CloseWall();
        if(Face.bBlockingHit) {
            if(S.Grip<=0.) S.WallNormal=Face.ImpactNormal;
            Scrambling=true;
        } else Scrambling=S.Climbing&&S.Grip>.45;
    }
    if(!Pressing) Anchor=nullptr;
    else if(Anchor&&!AttachmentFrame(Anchor,S.Instance,Basis)) FFractureBond::Release(*this);
    if(!I.Sling) S.AwaitRelease=false;
    // Planted paws can finish the transfer after the line has
    // recoiled. Losing the final foothold ends that support.
    // A fast approach can carry the last toe past a rail while the
    // hands are still reaching. Keep probing during the short unweighted
    // interval. The contact solve below remains the sole source of grip.
    // Forward input can finish a stride on the remaining adhesive
    // pads after the tether hand opens, or finish a reach in flight.
    // A snag during transfer stops the cast. It must not also
    // release an independent loaded heel. Keep climbing only if
    // forward input and a real purchase still support that stroke.
    if(!I.Feed&&S.Grip>.45&&!S.OverRim&&S.LaunchVelocity.IsNearlyZero()&&
       !Counter.Turning()&&Player.Stun<=0.f&&!Player.Grip.IsValid()&&!Held&&
       (I.Move|Dir(View.Vector()))>.25) {
        for(const auto& Paw:S.Paws) {
            if(!Paw.Base.IsValid()) continue;
            const bool BearingLoad=Paw.Seated&&!Paw.Reaction.IsNearlyZero();
            // The rope can deliver us to a cap just before the wrist
            // closes. Finish reaching while momentum brings it closer.
            // Only a solved pad can supply force on the next step.
            const bool Closing=(Speed|Paw.Normal)<0.&&Paw.Load>.45&&
                V::DistSquared(Paw.Point,Root)<FMath::Square(Radius*2.);
            if(BearingLoad||Closing) {Scrambling=true;break;}
        }
    }
    // On a voluntary drop keep only the stronger upper contact
    // while body weight peels the wrist. A jump or a broken
    // support releases immediately.
    int LastHand=INDEX_NONE;
    if(!I.Sling&&!I.Feed&&!Scrambling&&S.Climbing&&S.Grip>.58&&!S.AwaitRelease&&
       !Extending&&Player.Stun<=0.f&&!Counter.Turning()) {
        for(int i=0;i<2;++i) {
            const auto& Paw=S.Paws[i];
            if(!Paw.Seated||!Paw.Base.IsValid()||Paw.Normal.Z>.7) continue;
            if(LastHand==INDEX_NONE||Paw.Reaction.Z>S.Paws[LastHand].Reaction.Z) LastHand=i;
        }
    }
    const bool Dropping=LastHand!=INDEX_NONE;
    const bool Traversing=Pressing&&!Anchor&&S.Grip>.45&&!S.AwaitRelease;
    if(Pressing&&!Anchor&&!S.AwaitRelease&&!Traversing&&S.Grip<=.05) {
        const V Ray=Orbit()?SightAim(Root):View.Vector();
        const double Gauge=FMath::Clamp(Radius*.065,2.,9.);
        Bind(Trace(Root,Root+Ray*TendonReach(),Gauge,Player.Body,Held),Gauge);
    }
    if(Anchor&&!S.Stuck) {
        // The airborne shot is loaded before launch. A climbing
        // transfer starts with the muscle folded inside the shoulder.
        // Accelerate the distal mass from there while a heel or hand
        // carries the torso. It cannot pull until it reaches the face.
        const double Paid=FMath::Max(.0,S.Travelled-.55*Radius);
        const double Accel=980.*Tune.TetherForce/(Tune.CastFraction*Tune.MonsterInertia);
        // A transfer pays out tissue at the rate the muscle can
        // move it. Only a preloaded shot can exceed this velocity.
        const double Limit=FMath::Lerp(double(Tune.CastSpeed),
            FMath::Min(double(Tune.CastSpeed),.78*Tune.ReelSpeed),S.Grip);
        const double Initial=Limit*(1.-S.Grip);
        const double FrontSpeed=FMath::Min(Limit,FMath::Sqrt(Initial*Initial+2.*Accel*Paid));
        const double Step=FMath::Min(double(Dt),(Limit-FrontSpeed)/Accel);
        S.Travelled+=Step*(FrontSpeed+.5*Accel*Step)+Limit*(Dt-Step);
        const V End=Basis.TransformPosition(Hook);
        S.TipNormal=Basis.TransformVectorNoScale(S.ContactNormal);
        const V Tip=Root+(End-Root).GetClampedToMaxSize(S.Travelled);
        bool AtTip;
        const auto Hit=CastBlock(*this,Root,End,Tip,AtTip);
        if(Hit.bBlockingHit) {
            // Only a distal strike can attach. A swept side snag
            // interrupts this cast, even with the trigger held down.
            if(!AtTip||!SetCastReceiver(Hit)) {
                if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Cast stopped %d tip %d retaining %d object %s slot %d"),
                    Frame-48,int(AtTip),int(Scrambling),*GetNameSafe(Hit.GetComponent()),Hit.Item);
                S.LastTip=Hit.Location;
                FFractureBond::Release(*this);
            }
        }
        S.Line[0]=Root;
        S.Line[FTether::Links]=Hit.bBlockingHit?V(Hit.Location):Tip;
    }
    const bool HadPurchase=S.Climbing;
    const V LoadedAxis=S.PullAxis;
    S.LastLoad=S.Tension;
    for(auto& Paw:S.Paws) Paw.Reaction=V::ZeroVector;
    S.Balance*=FMath::Exp(-11.*Dt);
    S.Tension=0.;
    S.Climbing=false;
    S.Pull=0.;
    if(!Anchor&&!Traversing&&!Scrambling&&!Dropping) {
        if(Extending) {
            S.AwaitRelease=I.Sling;
            Player.Preload=0.f;
        }
        if(S.Stuck&&S.Peel>0.) Sound(TEXT("rip1"),S.LastTip,.39f);
        S.Stuck=false;
        S.Rotate(Player,Speed,Dt);
        S.Peel=FMath::Max(0.,S.Peel-3.05*Dt);
        if(!S.Peel) S.Routed=false;
        // A wall push can end on a horizontal lip. The same seated
        // toe now acts as a walking contact. Transfer only confirmed
        // treads and let the next pose recheck skin pressure there.
        if(S.OverRim&&HadPurchase&&Player.Form==2&&!Extending&&!I.Jump) {
            for(int i=0;i<2;++i) {
                const auto& Paw=S.Paws[i];
                const int Index=FTether::LegForPad[i];
                if(!Paw.Seated||Paw.Load<=.45||Paw.Normal.Z<.8||!Paw.Base.IsValid()||
                   !Player.LimbState.IsValidIndex(Index)||!Player.Feet.IsValidIndex(Index)||
                   (Player.TendonCuts&(1<<Index))||!Paw.Base->IsPhysicsCollisionEnabled()) continue;
                auto& Leg=Player.LimbState[Index];
                const V Ankle=Player.Feet[Index];
                if(!Leg.Seat(Paw.Base.Get(),Paw.Instance,Ankle,Paw.Normal,Ankle-Player.Pos())) continue;
                if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Roof transfer %d leg %d from %s"),
                    Frame-48,Index,*Player.Feet[Index].ToCompactString());
            }
        }
        // The foot releases immediately. Rolling from the vertical
        // wall pose into flight takes a body length of travel. Avoid
        // turning the pelvis through a right angle in four frames.
        // Keep the drop rate through the last finger peeling off. A
        // change to the much faster standing recovery in midair swept
        // the dangling legs through the landing during a turn. A level
        // roof already carries the body, so it only needs to unbrace.
        const double Level=FMath::Clamp(S.ClimbNormal.Z,0.,1.);
        const double ReturnRate=S.LaunchVelocity.IsNearlyZero()?FMath::Lerp(3.18,6.1,Level):
            FMath::Clamp(.26*S.LaunchVelocity.Size()/Radius,2.05,3.55);
        S.Grip=FMath::Max(0.,S.Grip-ReturnRate*Dt);
        if(!S.Grip) S.LaunchVelocity=V::ZeroVector;
        for(auto& Paw:S.Paws) {
            Paw.Base.Reset();
            Paw.Seated=false;
            Paw.Load=0.;
        }
        return;
    }
    if(!Anchor) {
        S.Stuck=false;
        S.Peel=FMath::Max(0.,S.Peel-Dt*3.05);
        if(!S.Peel) S.Routed=false;
    }
    if(Anchor) {
        S.Handhold=Basis.TransformPosition(Hook);
        S.TipNormal=Basis.TransformVectorNoScale(S.ContactNormal);
    }
    const V Span=Anchor?S.Handhold-Root:V::ZeroVector;
    double Length=Span.Size();
    V Axis=Span.GetSafeNormal();
    if(Anchor&&(Length>1.17*TendonReach()||Length<.28*Radius)) {Anchor=nullptr;return;}
    if(Anchor&&!S.Stuck) {
        if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Casting %d reach %.2f of %.2f grip %.2f"),
            Frame-48,S.Travelled,Length,S.Grip);
    }
    if(Anchor) S.LastTip=Root+Axis*FMath::Min(Length,S.Travelled);
    // Keep the distal mass in flight until it reaches the actual moving face.
    if(Anchor&&!S.Stuck&&S.Travelled>=Length) {
        S.Rest=Length;
        S.Stuck=true;
        S.ContactAt=Time;
        S.WallNormal=S.TipNormal;
        const V Local=Player.Hide->GetComponentQuat().UnrotateVector(Axis);
        Player.Tissue.Strike(Up+.68*Local,Local,6.);
        Sound(TEXT("chew1"),S.Handhold,.72f);
        if(S.Grip<.15) Splatter(S.Handhold+S.TipNormal*4.,S.TipNormal*295.);
    }
    if(S.Stuck) {
        Length=S.Route(*this,Root,S.Handhold,Dt);
        Axis=S.PullAxis;
    } else S.PullAxis=S.TerminalAxis=Axis;
    const bool Free=Anchor&&Anchor->IsSimulatingPhysics();
    // A hook in the soffit stays there. As the chest reaches a
    // different face, let the paws seek that surface independently.
    // Looking past it or holding the swing input leaves the line free.
    if(Pressing&&S.Stuck&&!Free&&!HadPurchase&&S.TipNormal.Z<=-.44) {
        // Grip also describes the reaching pose. It can be high
        // after a failed grab, many metres from the first rung.
        // Follow the current face until a pad actually seats.
        bool Seated=false;
        for(const auto& Paw:S.Paws) Seated|=Paw.Seated&&Paw.Base.IsValid();
        if(!Seated) S.WallNormal=S.TipNormal;
        if(!Seated&&CanReach&&!I.Compress&&!I.Jump&&!Player.Preload&&(I.Move|Dir(View.Vector()))>.25) {
            const auto Face=CloseWall();
            if(Face.bBlockingHit&&(Dir(I.Move)|Face.ImpactNormal)<-.4) {
                S.WallNormal=Face.ImpactNormal;
                if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Underhook reach %d normal %s at %s slot %d"),
                    Frame-48,*S.WallNormal.ToCompactString(),*Face.ImpactPoint.ToCompactString(),Face.Item);
            }
        }
    }
    const double Capacity=Player.Mass*980.*Tune.TetherForce/Tune.MonsterInertia;
    // Only solid, nearly vertical surfaces can take successive footfalls.
    // Probe the lower feet separately so the last push can clear the lip.
    const V Out=Dir(S.WallNormal);
    const V Across=Out^Up;
    // Once the feet take the load, map forward and strafe to the
    // wall. Looking around a corner must not pull the climber off
    // it. Keep the world-space approach while on the free swing.
    const V Heading=Dir(View.Vector());
    const double OnFace=FMath::SmoothStep(.25,.91,S.Grip);
    const double DriveUp=FMath::Lerp(-(I.Move|Out),I.Move|Heading,OnFace);
    const double DriveSide=FMath::Lerp(I.Move|Across,I.Move|(Up^Heading),OnFace);
    // During the crouch the stick steers the coming thrust.
    // Reaching for the next cap here would peel both rear legs off.
    const bool Coiling=I.Jump||Player.Preload>0.;
    const double Advance=Coiling?0.:DriveUp;
    const double Strafe=Coiling?0.:DriveSide;
    int Bearing=0;
    V ReactionCentre=V::ZeroVector;
    const auto* BindPose=Player.UsesPads()?&LoadScan(Player.Anatomy)[0]:nullptr;
    const int Feet=BindPose?4:6;
    auto Missing=[&](int i) {
        return BindPose?(Player.Severed&(1<<i))!=0:
            (Player.TendonCuts&(1<<FTether::LegForPad[i]))!=0;
    };
    auto RestPad=[&](int i) {
        if(BindPose) return V(BindPose->Pads[i]);
        const double Width=i>=4?1.26:.81;
        return V(i<2?.83:i<4?-.74:.045,i%2?Width:-Width,.08);
    };
    // Two diagonals for a quadruped. The six-legged forms walk on
    // alternating triangles. Opposite middle legs brace each pair.
    auto FirstGroup=[&](int i) {
        return BindPose?(i==0||i==3):(FTether::LegForPad[i]%2!=0);
    };
    // The middle pair can reach the same corner as a fore or hind
    // leg. Reserve space for both wrists before assigning a new hold,
    // including contacts on different faces of a narrow member.
    auto RoomForPad=[&](int i,const V& Point) {
        if(Player.Form!=2) return true;
        const double Span=2.*Player.ShaftRadius();
        // An exposed patch under the trunk can be on the far side of
        // a bar from this elbow. Reject the reach while the hand can
        // still choose the next patch, before a finger hooks the bar.
        if(Player.LimbState.Num()==Feet) {
            const auto& Arm=Player.LimbState[FTether::LegForPad[i]];
            const double Width=Player.ShaftRadius()*Arm.Width(.75);
            const V Reach=(Point-Arm.Hinge).GetSafeNormal();
            if(V::DistSquared(Arm.Hinge,Point)>FMath::Square(Width)) {
                const auto Block=Trace(Arm.Hinge,Point-Reach*Width,Width,Player.Body);
                if(Block.IsValidBlockingHit()&&Block.GetComponent()&&
                   Block.GetComponent()->IsPhysicsCollisionEnabled()&&
                   V::DistSquared(Block.ImpactPoint,Point)>FMath::Square(Width)) return false;
            }
        }
        for(int j=0;j<Feet;++j) {
            if(i==j||Missing(j)) continue;
            const auto& Other=S.Paws[j];
            // Earlier pads have a fresh destination even during swing.
            // Only a seated foot can reserve last frame's destination.
            if(!Other.Base.IsValid()||(j>i&&(!Other.Seated||Other.Load<=.45))) continue;
            const V Wrists=Other.Point-Point;
            if(Wrists.SizeSquared()<Span*Span) return false;
            // Opposite shoulders can reach across one another at
            // an outside corner. Test each forearm against both sides.
            if(Player.LimbState.Num()!=Feet) continue;
            // One forearm can meet the other at a different fraction
            // of its reach. A shorter arm and a straighter long arm
            // can cross even when both wrists and both hips are clear.
            const V Hip=Player.LimbState[FTether::LegForPad[i]].Hip;
            const V OtherHip=Player.LimbState[FTether::LegForPad[j]].Hip;
            V Near,Far;
            FMath::SegmentDistToSegmentSafe(Hip,Point,OtherHip,Other.Point,Near,Far);
            if(V::DistSquared(Near,Far)<Span*Span) return false;
        }
        return true;
    };
    const bool Swinging=I.Sling&&I.Compress&&S.Stuck&&!Free&&S.Grip<.25;
    const bool Walking=Dropping||(!Swinging&&(S.Stuck||Scrambling||S.Grip>0.)&&!Free&&
        FMath::Abs(S.WallNormal.Z)<.44&&(Advance>-.28||OnFace>.41||I.Jump||Player.Preload>0.));
    // Sweep the chest ahead of an ascent. The animal has to push
    // out with the old feet before it can pull on the edge above it.
    const auto Above=Walking&&Advance>.25&&S.Grip>.45?
        Trace(Root,Root+Up*Radius*1.52,.93*Radius,Player.Body):FHitResult();
    const bool Overhang=Above.bBlockingHit&&!Above.bStartPenetrating&&Above.Normal.Z<-.47;
    const double Headroom=Overhang?(Above.ImpactPoint.Z-Root.Z)/Radius:DBL_MAX;
    constexpr double WallReach=1.54;
    if(Walking) {
        const double StepRate=Speed.Z/Radius;
        // Move the trunk past the stance paw. Only the free diagonal
        // recovers. At rest leave all four feet bearing where they are.
        // Advance the stance once along the actual path. Summing
        // horizontal and vertical speeds double-stepped a diagonal
        // climb and made the free hand flick past the sill.
        const double Traverse=(Speed|Across)/Radius;
        if(!I.Jump&&!Player.Preload) S.ClimbPhase+=Dt*2.91*FMath::Sqrt(StepRate*StepRate+.69*Traverse*Traverse);
        // Reverse the reach on descent. A sideways traverse also
        // needs a free leg to lift, even with no vertical travel.
        const double Reach=FMath::Min(1.,.48*FMath::Sqrt(StepRate*StepRate+Traverse*Traverse));
        for(int i=0;i<Feet;i++) {
            auto& Paw=S.Paws[i];
            const V Home=RestPad(i);
            // The core swings out under a balcony while the hips
            // stay back. Include that offset in the search from the
            // core. A hit still has to seat the actual pad and skin.
            const double Hinge=i>=2&&Overhang?FMath::Max(.0,-S.ClimbNormal.Z):0.;
            const double BackReach=WallReach+1.41*Hinge;
            // A long leg can span the setback between a balcony and
            // the next facade. Start the new reach while the last
            // tripod is loaded. Each foot must still reach a real
            // surface with its swept ankle and deformed sole.
            const bool Spanning=Player.Form==2&&Advance>.1&&(HadPurchase||S.Stuck)&&
                S.Grip>.28&&!Missing(i);
            // A vertical ascent needs continuous leverage. A forefoot
            // catches first, the diagonal side leg follows and the
            // pushing heel clears last. Keep opposing feet half a
            // cycle apart, including the stagger within each tripod.
            const double PhaseLead=Player.Form==2?(i<2?.61:i<4?-.61:0.):0.;
            const double Phi=FMath::Fmod(S.ClimbPhase+2.*PI+PhaseLead+(FirstGroup(i)?PI:0.),2.*PI)/(2.*PI);
            const double Swing=(I.Jump||Player.Preload||I.Move.IsNearlyZero())?0.:FMath::Clamp((Phi-.65)/.35,0.,1.);
            const double Lift=FMath::Square(FMath::Sin(PI*Swing))*Reach;
            const double Forward=(Swing>0.?FMath::SmoothStep(.0,1.,Swing):1.-Phi/.65)-.5;
            const V Step=Up*(.93*Home.X-.079)+Across*(.88*Home.Y);
            const V Centre=Root+Radius*Step;
            const V Travel=Up*FMath::Clamp(StepRate*.48,-1.,1.)+Across*FMath::Clamp(Traverse*.25,-.71,.71);
            const V Target=I.Jump||Player.Preload?Centre+Up*(Radius*(i<2?.13:.04)):
                Centre+Radius*Travel*(1.12*Forward);
            FTransform FrameAt;
            // After extension begins an ankle can only push off the
            // original support. A free leg has no time to reach again.
            if(Extending||Dropping||(Coiling&&Paw.Seated&&Paw.Load>.45)) {
                if((!Dropping||i==LastHand)&&Paw.Seated&&Paw.Load>.45&&!Missing(i)&&
                   AttachmentFrame(Paw.Base.Get(),Paw.Instance,FrameAt)) {
                    Paw.Point=FrameAt.TransformPosition(Paw.Local);
                } else {
                    Paw.Base.Reset();
                    Paw.Seated=false;
                    Paw.Load=0.;
                }
                continue;
            }
            // Keep the entire contact point in the frame of the actual
            // wall instance. A neighbouring railing cannot steal a foot
            // at mid-stance, and dismantling the wall releases the hold.
            if(!Missing(i)&&Paw.Load>.45&&Paw.Normal.Z>.8&&
                AttachmentFrame(Paw.Base.Get(),Paw.Instance,FrameAt)) {
                const V Cap=FrameAt.TransformPosition(Paw.Local);
                if((Paw.Seated||RoomForPad(i,Cap))&&
                   V::DistSquared2D(Cap,Root)<FMath::Square(Radius*1.72)&&
                   FMath::Abs(Cap.Z-Root.Z)<Radius*(i>=2&&Paw.Seated?1.64:1.08)) {
                    Paw.Point=Cap;
                    continue;
                }
            }
            // Finish the supporting stroke when the opposite foot is
            // still reaching. A rigid diagonal clock can otherwise
            // release both hands on the same narrow corner.
            // A palm can catch the outer edge of a projecting slab
            // while the rear legs are still pushing on the wall. Find
            // the exposed return, not an imaginary point in the slab.
            // Keep the first skin contact until the shoulder passes it.
            if(i<2&&Overhang&&Headroom<1.68&&!Missing(i)) {
                if(Paw.Seated&&Paw.Base.Get()==Above.GetComponent()&&Paw.Instance==Above.Item&&
                   AttachmentFrame(Paw.Base.Get(),Paw.Instance,FrameAt)) {
                    Paw.Point=FrameAt.TransformPosition(Paw.Local);
                    Paw.Load=1.;
                    continue;
                }
                const V High=Root+Across*(Radius*Home.Y*.64)+Up*(Headroom*Radius+3.);
                const auto Edge=Trace(High+Out*(2.08*Radius),High-Out*(1.46*Radius),2.,Player.Body);
                if(Edge.bBlockingHit&&!Edge.bStartPenetrating&&Edge.GetComponent()==Above.GetComponent()&&
                   Edge.Item==Above.Item&&(Edge.ImpactNormal|Out)>.84&&
                   FMath::Abs((Edge.ImpactPoint-Root)|Out)<1.17*Radius&&
                   RoomForPad(i,Edge.ImpactPoint)&&!Edge.GetComponent()->IsSimulatingPhysics()&&
                   AttachmentFrame(Edge.GetComponent(),Edge.Item,FrameAt)) {
                    Paw.Base=Edge.GetComponent();
                    Paw.Instance=Edge.Item;
                    Paw.Local=FrameAt.InverseTransformPosition(Edge.ImpactPoint);
                    Paw.Normal=Edge.ImpactNormal;
                    Paw.Point=Edge.ImpactPoint;
                    Paw.Load=1.;
                    continue;
                }
            }
            const auto& Partner=S.Paws[i^1];
            const bool Ready=Partner.Seated&&Partner.Load>.45&&Partner.Base.IsValid();
            const bool Stand=!Swing||(Paw.Seated&&!(Player.Form==2?Ready:Partner.Seated));
            if(!Missing(i)&&Stand&&Paw.Load>.45&&Paw.Normal.Z<.5&&
                AttachmentFrame(Paw.Base.Get(),Paw.Instance,FrameAt)) {
                const V Fixed=FrameAt.TransformPosition(Paw.Local);
                const V Miss=Centre-Fixed;
                const double ReachAcross=FMath::Abs(Miss|Across);
                // At a corner the face normal of the supporting brace
                // can aim the wrist through the deck. Roll a free palm
                // onto that edge using the sphere's separation normal.
                // Only the joint and skin solves can give it load.
                if(BindPose&&i<2&&!Paw.Seated&&Paw.Recover>0.&&S.Grip>.95) {
                    const double Depth=Home.Z*Player.FreeRadius();
                    const V Goal=Fixed+Paw.Normal*Depth;
                    const double Gap=V::DistSquared(Paw.Ankle,Goal);
                    if(Gap>1.&&Gap<FMath::Square(Depth)) {
                        const double Gauge=FMath::Clamp(.81*Home.Z,.054,.143)*Player.FreeRadius();
                        const auto Stop=Trace(Paw.Ankle,Goal,Gauge,Player.Body);
                        if(Stop.IsValidBlockingHit()&&FMath::Abs(Stop.Normal|Paw.Normal)<.67) {
                            const V Face=V::VectorPlaneProject(Paw.Normal,Stop.Normal).GetSafeNormal();
                            const auto Rest=Trace(Paw.Ankle,Paw.Ankle-Face*(2.*Depth),Gauge,Player.Body);
                            if(Rest.IsValidBlockingHit()&&Rest.GetComponent()==Paw.Base.Get()&&Rest.Item==Paw.Instance&&
                               (Rest.Normal|Face)>.8&&V::DistSquared(Rest.ImpactPoint,Fixed)<FMath::Square(Depth)&&
                               !Rest.GetComponent()->IsSimulatingPhysics()&&
                               !Trace(Paw.Ankle,Rest.ImpactPoint+Rest.Normal*Depth,Gauge,Player.Body).bBlockingHit) {
                                Paw.Point=Rest.ImpactPoint;
                                Paw.Local=FrameAt.InverseTransformPosition(Paw.Point);
                                Paw.Normal=Rest.Normal;
                                if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Wrist slide %d id %d from %s to %s normal %s"),
                                    Frame-48,i,*Fixed.ToCompactString(),*Paw.Point.ToCompactString(),*Paw.Normal.ToCompactString());
                                continue;
                            }
                        }
                    }
                }
                const bool LoadingHeel=(i==2||i==3)&&(I.Jump||Player.Preload>0.);
                // After a catch, a heel left at full extension has
                // no stroke left for the next jump. If its partner
                // can support us, bring it back under the hip at rest.
                const bool Restep=(i==2||i==3)&&Partner.Seated&&I.Move.IsNearlyZero()&&
                    !LoadingHeel&&Speed.Size()<Radius*.49&&Root.Z-Fixed.Z>1.17*Radius;
                const bool UnderHip=!Restep&&(!LoadingHeel||Miss.Z<.58*Radius);
                // The widely spaced middle feet can fold in towards
                // the rib cage. Measure the lateral reach from there
                // when a convex corner takes the outside stance.
                const double Width=FMath::Max(.0,FMath::Abs(Home.Y)-.81);
                const bool Around=FMath::Abs(Paw.Normal|Across)>.72;
                // The old hold is behind us while we clear an
                // overhang. Let a planted long leg extend until the
                // real joint solve loses contact or its stroke ends.
                // The last palm or heel cannot step off merely
                // because the preferred stride length has elapsed.
                // Keep it until the next pad seats or the physical
                // two-link reach runs out under load.
                const bool LastGrip=Paw.Seated&&Paw.Load>.45&&!Partner.Seated&&
                    Paw.Strain>.02;
                const bool Bridge=(!BindPose||LastGrip)&&Paw.Seated;
                const double ReachOut=Bridge?2.45:FMath::Max(BackReach,Around?1.64:1.55);
                // Once the belly has cleared the rail, the last loaded
                // heel can pivot underneath it. Keep the same swept
                // joint and sole tests, and release at the contact plane.
                const bool Pivot=BindPose&&LastGrip&&i>=2&&Advance>.1&&!Overhang&&
                    Root.Z-Fixed.Z>Radius&&(Paw.Normal|Out)>.72;
                if(UnderHip&&(Miss|Out)<ReachOut*Radius&&(Miss|Out)>(Pivot?0.:.43*Radius)&&
                   (Paw.Seated||RoomForPad(i,Fixed))&&
                   ReachAcross<Radius*(Around?1.39:.92+.88*Width)&&
                   FMath::Abs(Miss.Z)<(LastGrip?(Spanning?1.57:1.22):.79)*Radius) {
                    Paw.Point=Fixed;
                    Paw.Load=1.;
                    continue;
                }
            }
            // If the upper balcony takes the hands, look below its
            // outside edge for the tread left behind by the ascent.
            // A horizontal probe misses the top of a narrow railing.
            if(i>=2&&!Missing(i)&&Overhang&&Advance>.1&&Headroom<1.68) {
                const auto& Hand=S.Paws[S.Paws[0].Seated&&S.Paws[0].Base.Get()==Above.GetComponent()&&
                    S.Paws[0].Instance==Above.Item?0:1];
                if(Hand.Seated&&Hand.Base.Get()==Above.GetComponent()&&Hand.Instance==Above.Item) {
                    const double Gap=(Root-Hand.Point)|Out;
                    const V Start=Root+Across*(Radius*.68*Home.Y)-Out*(Gap+.085*Radius)-Up*(.39*Radius);
                    const auto Tread=Trace(Start,Start-Up*(1.25*Radius),.079*Radius,Player.Body);
                    if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Tread search %d leg %d from %s hit %d slot %d at %s"),
                        Frame-48,i,*Start.ToCompactString(),int(Tread.bBlockingHit),Tread.Item,*Tread.ImpactPoint.ToCompactString());
                    if(Tread.bBlockingHit&&!Tread.bStartPenetrating&&Tread.ImpactNormal.Z>.81&&
                        !Tread.GetComponent()->IsSimulatingPhysics()&&
                        AttachmentFrame(Tread.GetComponent(),Tread.Item,FrameAt)) {
                        const V Contact=Tread.ImpactPoint;
                        const auto Path=Trace(Root,Contact+Up*(.09*Radius),.046*Radius,Player.Body);
                        if(!Path.bBlockingHit&&RoomForPad(i,Contact)) {
                            Paw.Base=Tread.GetComponent();
                            Paw.Instance=Tread.Item;
                            Paw.Local=FrameAt.InverseTransformPosition(Contact);
                            Paw.Point=Contact;
                            Paw.Normal=Tread.ImpactNormal;
                            Paw.Load=1.;
                            Paw.Seated=false;
                            continue;
                        }
                    }
                }
            }
            auto Wall=Trace(Target,Target-Out*Radius*BackReach,Radius*.063,Player.Body);
            auto Adheres=[&]() {
                return Wall.bBlockingHit&&!Wall.bStartPenetrating&&(Wall.ImpactNormal|Out)>.72&&
                    RoomForPad(i,Wall.ImpactPoint)&&
                    !Wall.GetComponent()->IsSimulatingPhysics()&&AttachmentFrame(Wall.GetComponent(),Wall.Item,FrameAt);
            };
            // Search nearby solid masonry around openings and railings.
            // Keep the same side of the spine so opposing feet cannot cross.
            if(!Adheres()) for(const V& Offset:{Across*(-Home.Y*.41),Up*.27,-Up*.27,Across*(-Home.Y*.68)}) {
                const V Nearby=Target+Radius*Offset;
                Wall=Trace(Nearby,Nearby-Out*Radius*BackReach,Radius*.061,Player.Body);
                if(Adheres()) break;
            }
            if(!Adheres()) {
                // Reach diagonally to the corner itself when the
                // straight return would put this foot beyond the edge.
                Wall=Trace(Target,Target-Radius*(1.55*Out+Across*Home.Y),Radius*.087,Player.Body);
            }
            // A projecting fire escape can be alongside the palm
            // rather than behind it. Sweep from the shoulder to
            // the exposed return, and plant only on the near side.
            bool SideGrip=false;
            // The outside reach needs a braced shoulder. On initial
            // approach a pole beside the animal must not steal the
            // wall it is facing before even one palm has landed.
            if(!Adheres()&&!Missing(i)&&HadPurchase&&S.Grip>.9) {
                // Reach round an outside corner. The elbow stays
                // outboard and the pad finds the perpendicular face.
                // Reject an approach through solid masonry.
                const V Side=Across*FMath::Sign(Home.Y);
                for(double Depth:{1.23,1.42,1.04,1.58}) {
                    const V Elbow=Target-Out*(Depth*Radius);
                    if(Trace(Target,Elbow,Radius*.082,Player.Body).bBlockingHit||
                       Trace(Root,Target,Radius*.082,Player.Body).bBlockingHit) continue;
                    auto Return=Trace(Elbow,Elbow-Side*(1.39*Radius),Radius*.067,Player.Body);
                    if(!Return.bBlockingHit||Return.bStartPenetrating||(Return.ImpactNormal|Side)<.74||
                       Return.GetComponent()->IsSimulatingPhysics()||!Return.GetComponent()->IsPhysicsCollisionEnabled()||
                       !RoomForPad(i,Return.ImpactPoint)||!AttachmentFrame(Return.GetComponent(),Return.Item,FrameAt)) continue;
                    Wall=Return;
                    SideGrip=true;
                    break;
                }
            }
            if(Spanning&&!SideGrip&&!Adheres()&&BackReach<2.45) {
                // The outside pair sometimes reaches past the jamb
                // of a window. Search toward the socket as well as
                // above and below, with the same two swept links.
                const V Inboard=Across*(-Home.Y*.43);
                for(const V& Shift:{V::ZeroVector,Up*.39,-Up*.39,Inboard,
                                    Inboard+Up*.39,Inboard-Up*.39,Inboard*1.7,
                                    Inboard*1.7+Up*.57,Inboard*1.7-Up*.57}) {
                    const V From=Target+Shift*Radius;
                    Wall=Trace(From,From-Out*(2.45*Radius),Radius*.064,Player.Body);
                    if(!Adheres()||!Wall.GetComponent()->IsPhysicsCollisionEnabled()) continue;
                    // Do not reach through the previous rail or try
                    // to force the knee through a projecting sill.
                    const V Elbow=From-Out*(.48*Wall.Distance);
                    if(Trace(Root,Elbow,Radius*.112,Player.Body).bBlockingHit) continue;
                    const V Ankle=Wall.ImpactPoint+Wall.ImpactNormal*(.095*Radius);
                    if(Trace(Elbow,Ankle,Radius*.064,Player.Body).bBlockingHit) continue;
                    SideGrip=true;
                    if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Spanning hold %d id %d depth %.2f point %s"),
                        Frame-48,i,Wall.Distance,*Wall.ImpactPoint.ToCompactString());
                    break;
                }
                if(!SideGrip) Wall=FHitResult();
            }
            if(!SideGrip&&!Adheres()&&FMath::Abs(Strafe)>.25) {
                const V Hand=Root+Up*(Radius*Step.Z);
                const V Lead=Across*(FMath::Sign(Strafe)*Radius);
                Wall=Trace(Hand,Hand+Lead*1.41-Out*(Radius*.51),.064*Radius,Player.Body);
                SideGrip=Wall.bBlockingHit&&!Wall.bStartPenetrating&&
                    (Wall.ImpactNormal|Lead)<-.47*Radius&&RoomForPad(i,Wall.ImpactPoint)&&
                    !Wall.GetComponent()->IsSimulatingPhysics()&&
                    AttachmentFrame(Wall.GetComponent(),Wall.Item,FrameAt);
            }
            if((!SideGrip&&!Adheres())||Missing(i)) {
                Paw.Base.Reset();Paw.Seated=false;Paw.Load=0.;
                continue;
            }
            // On a narrow return the recovering heel can find the
            // same rung as the loaded wrist. Leave both sole patches
            // room to bear. Move only the free target along the face,
            // and only if a fresh probe finds the same solid member.
            if(BindPose&&i>=2&&!Paw.Seated&&Advance>.1) {
                const auto& Hand=S.Paws[i-2];
                const double Space=2.*.154*Radius;
                const V Gap=Hand.Point-Wall.ImpactPoint;
                if(Hand.Seated&&Hand.Load>.45&&Hand.Base.Get()==Wall.GetComponent()&&
                   Hand.Instance==Wall.Item&&(Hand.Normal|Wall.ImpactNormal)>.8&&
                   Gap.Z>=0.&&Gap.SizeSquared()<Space*Space) {
                    const V Rise=V::VectorPlaneProject(Up,Wall.ImpactNormal).GetSafeNormal();
                    const V Below=Wall.ImpactPoint-Rise*(Space-(Gap|Rise));
                    const V AcrossFace=Wall.ImpactNormal*(Radius*.18);
                    const auto Lower=Trace(Below+AcrossFace,Below-AcrossFace,Radius*.063,Player.Body);
                    if(Lower.IsValidBlockingHit()&&Lower.GetComponent()==Wall.GetComponent()&&
                       Lower.Item==Wall.Item&&(Lower.ImpactNormal|Wall.ImpactNormal)>.8&&
                       V::DistSquared(Hand.Point,Lower.ImpactPoint)>=FMath::Square(Space-.15)) {
                        if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Rung spacing %d heel %d from %.2f to %.2f"),
                            Frame-48,i,Gap.Size(),V::Dist(Hand.Point,Lower.ImpactPoint));
                        Wall=Lower;
                    }
                }
            }
            Paw.Base=Wall.GetComponent();
            Paw.Instance=Wall.Item;
            Paw.Local=FrameAt.InverseTransformPosition(Wall.ImpactPoint);
            Paw.Load=1.-FMath::SmoothStep(.0,.47,Lift);
            Paw.Normal=Wall.ImpactNormal;
            Paw.Point=Wall.ImpactPoint+Paw.Normal*Lift*.32*Radius;
            
        }
    } else for(auto& Paw:S.Paws) {Paw.Load=0.;Paw.Seated=false;Paw.Base.Reset();}
    // Once a front paw can reach the cap, transfer its load to the
    // top face. The hind pair stay on the wall for their last push.
    double Crest=0.;
    double LiftOver=-DBL_MAX;
    bool HigherWall=false;
    if(Walking&&!Dropping&&!Extending&&S.Grip>0.&&Advance>.1) {
        bool MovedHand=false;
        for(int i=0;i<2;++i) {
            if(Missing(i)) continue;
            // The next probe may now be over the lower roof behind
            // the parapet. The planted hand is still on the high cap.
            // Transfer over that contact before probing a new one.
            const auto& Top=S.Paws[i];
            if(Top.Base.IsValid()&&Top.Seated&&Top.Load>.45&&Top.Normal.Z>.8&&
                !Top.Base->IsSimulatingPhysics()) {
                // The stone ledge and metal flashing can be different
                // heights. A launch from the first would hit the second.
                // Keep one paw fixed while the other hooks the higher lip.
                const V Behind=Top.Point-Out*(.38*Radius);
                const auto Cap=Trace(Behind+Up*(.87*Radius),Behind,2.,Player.Body);
                const bool Step=Cap.bBlockingHit&&!Cap.bStartPenetrating&&Cap.ImpactNormal.Z>.8&&
                    Cap.ImpactPoint.Z>Top.Point.Z+3.&&Cap.GetComponent()->IsPhysicsCollisionEnabled()&&
                    !Cap.GetComponent()->IsSimulatingPhysics();
                const double Lifted=(Root.Z-(Step?Cap.ImpactPoint.Z:Top.Point.Z))/Radius;
                if(Step&&!MovedHand&&S.Paws[1-i].Seated&&Lifted>-.42) {
                    FTransform Seat;
                    if(AttachmentFrame(Cap.GetComponent(),Cap.Item,Seat)) {
                        auto& Reach=S.Paws[i];
                        Reach.Base=Cap.GetComponent();
                        Reach.Instance=Cap.Item;
                        Reach.Local=Seat.InverseTransformPosition(Cap.ImpactPoint);
                        Reach.Point=Cap.ImpactPoint;
                        Reach.Normal=Cap.ImpactNormal;
                        Reach.Seated=false;
                        MovedHand=true;
                    }
                }
                LiftOver=FMath::Max(LiftOver,Lifted);
                Crest=FMath::Max(Crest,FMath::SmoothStep(-.56,1.08,Lifted));
                continue;
            }
            const double PadRadius=Radius*.091;
            auto ReachTop=[&](V Over) {
                auto Rim=Trace(Over+Up*Radius*1.17,Over-Up*Radius*1.28,PadRadius,Player.Body);
                if(!Rim.bBlockingHit||Rim.bStartPenetrating||Rim.ImpactNormal.Z<.8||
                    Rim.GetComponent()->IsSimulatingPhysics()||!Rim.GetComponent()->IsPhysicsCollisionEnabled()) return false;
                const double Height=(Root.Z-Rim.ImpactPoint.Z)/Radius;
                if(Height>1.12||Height<-.73||!RoomForPad(i,Rim.ImpactPoint)) return false;
                // Do not mistake a low shelf under a continuous wall for a roof.
                const auto Stop=Trace(Root+Up*(Radius*1.25),Over+Up*(Radius*1.25),Radius*.1,Player.Body);
                if(Stop.bBlockingHit) return false;
                // A balcony deck is visible from above through its open
                // well even when a rail blocks the wrist. Only hook a lip
                // with a clear approach at the actual height of the palm.
                const V Wrist=Rim.ImpactPoint+Rim.ImpactNormal*(.21*Radius);
                const V Approach=Wrist+Out*FMath::Max(.0,(Root-Wrist)|Out);
                if(Trace(Approach,Wrist,.095*Radius,Player.Body).bBlockingHit) return false;
                auto& Paw=S.Paws[i];
                FTransform RimFrame;
                if(!AttachmentFrame(Rim.GetComponent(),Rim.Item,RimFrame)) return false;
                const V Fixed=RimFrame.TransformPosition(Paw.Local);
                if(Paw.Base.Get()!=Rim.GetComponent()||Paw.Instance!=Rim.Item||Paw.Normal.Z<.8||
                   V::DistSquared(Fixed,Rim.ImpactPoint)>FMath::Square(Radius*.51)) {
                    Paw.Local=RimFrame.InverseTransformPosition(Rim.ImpactPoint);
                    Paw.Seated=false;
                }
                Paw.Base=Rim.GetComponent();
                Paw.Instance=Rim.Item;
                Paw.Point=RimFrame.TransformPosition(Paw.Local);
                Paw.Normal=Rim.ImpactNormal;
                Paw.Load=1.;
                Crest=FMath::Max(Crest,FMath::SmoothStep(-.56,1.08,Height));
                return true;
            };
            const V Over=Root+Radius*(Across*(i?.54:-.54)-Out*1.29);
            if(ReachTop(Over)) continue;
            // A shallow forearm can meet the front of the cap before
            // reaching the requested patch. Try the near edge of the
            // same swept pad before relying on an already planted mate.
            if(Player.Form==2&&(ReachTop(Over+Out*PadRadius)||ReachTop(Over+Out*(2.*PadRadius)))) continue;
            // As the chest passes the parapet the forward probe can
            // already be over the lower slab behind it. Sweep back
            // along the exposed cap beside the hand taking the load.
            // Keep clearance for both forearms at the new reach.
            const auto& Mate=S.Paws[1-i];
            if(!Mate.Base.IsValid()||!Mate.Seated||Mate.Load<=.45||Mate.Normal.Z<.8||
               Root.Z<Mate.Point.Z-.42*Radius) continue;
            const V Along=(i?Across:-Across)*Radius;
            const V Edge(Mate.Point.X,Mate.Point.Y,Root.Z);
            for(double Width:{1.08,.82,.59}) {
                const V Near=Edge+Along*Width;
                if(V::DistSquared2D(Near,Root)>FMath::Square(Radius*WallReach)) continue;
                if(ReachTop(Near)) break;
            }
        }
    }
    // A landing rail can receive the hands before the body is
    // high enough to go over. Look a body width beyond the hand
    // for the next wall before declaring the roof reached.
    if(Crest>0.) {
        const V Look=Root+Up*Radius*1.36;
        const auto Ahead=Trace(Look,Look-Out*Radius*3.25,.17*Radius,Player.Body);
        HigherWall=Ahead.bBlockingHit&&Ahead.GetComponent()->IsPhysicsCollisionEnabled();
        if(!HigherWall) {
            // At a grated balcony the first probe can pass between
            // bars. A second shoulder-height sweep tests the opening.
            const V Higher=Look+Up*(.57*Radius);
            const auto Upper=Trace(Higher,Higher-Out*Radius*3.25,.25*Radius,Player.Body);
            HigherWall=Upper.bBlockingHit&&Upper.GetComponent()->IsPhysicsCollisionEnabled();
        }
        if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Mantle %d phase %.3f clearance %.3f next %d"),
            Frame-48,Crest,FMath::Max(-2.,LiftOver),int(HigherWall));
    }
    // Touch first, then pull. A swept hold can be outside the
    // shoulder's arc even when the probe reaches it. Plant against
    // the previous solved sole before applying a reaction to the body.
    double StrokeWeight[6]{};
    double Purchase=0.;
    bool Reaching=false;
    for(int i=0;i<Feet;i++) {
        auto& Paw=S.Paws[i];
        if(Paw.Base.IsValid()&&Paw.Base->IsSimulatingPhysics()) {
            Paw.Base.Reset();
            Paw.Seated=false;
            Paw.Load=0.;
        }
        if(!Paw.Base.IsValid()||Paw.Load<=.45) continue;
        // A railing part way up the wall is a step. Only a
        // clear mantle turns the whole pelvis onto the upper face.
        // On the intermediate lip the planted heels still push.
        if(i>=2&&Crest>.42&&!HigherWall) {
            Paw.Load=0.;Paw.Seated=false;Paw.Base.Reset();
            continue;
        }
        Reaching=true;
        if(Paw.Seated&&V::DistSquared(Paw.Point,Paw.Sole)<=FMath::Square(2.)) {
            // A joint may reach through a corner before contact
            // deformation pushes the skin away. Test the final pad
            // and the precise instance, even at the edge of a sill.
            if(BindPose) {
                const FTransform& SkinFrame=Player.Hide->GetComponentTransform();
                const V Local=SkinFrame.InverseTransformPosition(Paw.Point);
                const V LocalNormal=SkinFrame.InverseTransformVectorNoScale(Paw.Normal);
                const double Scale=SkinFrame.GetScale3D().X;
                const double Disc=FMath::Square(.26*Radius/Scale);
                double Closest=DBL_MAX;
                int Best=INDEX_NONE;
                for(int Vertex:BindPose->Soles[i]) {
                    if(!Player.Pose.IsValidIndex(Vertex)) continue;
                    const V D=Player.Pose[Vertex]-Local;
                    const double Error=D.SizeSquared();
                    if(Error>=Disc) continue;
                    const double Miss=FMath::Abs(D|LocalNormal)+.04*FMath::Sqrt(Error);
                    if(Miss<Closest) {Closest=Miss;Best=Vertex;}
                }
                double Gap=DBL_MAX;
                auto ContactGap=[&](int Vertex) {
                    const V SkinPoint=SkinFrame.TransformPosition(Player.Pose[Vertex]);
                    const auto Touch=Trace(SkinPoint+Paw.Normal*6.,SkinPoint-Paw.Normal*6.,0.,Player.Body,Held);
                    if(Touch.GetComponent()==Paw.Base.Get()&&Touch.Item==Paw.Instance&&!Touch.bStartPenetrating)
                        Gap=FMath::Min(Gap,V::Dist(SkinPoint,Touch.ImpactPoint));
                };
                if(Best!=INDEX_NONE) {
                    ContactGap(Best);
                    // The front toe may overhang a narrow rail while
                    // the rear of the same palm still bears on it.
                    if(Gap>3.1) for(int Vertex:BindPose->Soles[i]) {
                        if(Vertex==Best||!Player.Pose.IsValidIndex(Vertex)) continue;
                        const V D=Player.Pose[Vertex]-Local;
                        if(D.SizeSquared()>Disc||FMath::Abs(D|LocalNormal)*Scale>3.1) continue;
                        ContactGap(Vertex);
                        if(Gap<=3.1) break;
                    }
                }
                if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Skin plant %d id %d gap %.3f surface %.2f"),
                    Frame-48,i,FMath::Min(999.,Gap),FMath::Min(999.,Closest*Scale));
                if(Gap>3.1) {Paw.Seated=false;continue;}
            } else {
                // Stride records the bearing patch directly from the
                // last row of the live leg. Revalidate it against the
                // specific instance, which may have broken away.
                const V SkinPoint=Paw.Ankle;
                const auto Touch=Trace(SkinPoint+Paw.Normal*6.,SkinPoint-Paw.Normal*6.,0.,Player.Body,Held);
                const bool Same=Touch.bBlockingHit&&!Touch.bStartPenetrating&&Touch.GetComponent()==Paw.Base.Get()&&
                    Touch.Item==Paw.Instance;
                const double Gap=Same?V::Distance(SkinPoint,Touch.ImpactPoint):999.;
                if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Skin plant %d id %d gap %.3f surface %.2f"),
                    Frame-48,i,Gap,Gap);
                if(Gap>3.1) {Paw.Seated=false;continue;}
            }
            // The strongest part of a stroke is between the reach
            // and the fully flexed position. Hind feet supply the
            // upward thrust while the opposite shoulder is pulling.
            const double SocketHeight=RestPad(i).X;
            const double Stride=(Paw.Point.Z-Root.Z)/Radius-(.93*SocketHeight-.079);
            const double Middle=1.-FMath::SmoothStep(.11,.71,FMath::Abs(Stride+(i<2?-.07:.08)));
            // Shift weight between diagonals while suspended, so the
            // off-side shoulder can recover without losing the grip.
            const double Pause=I.Move.IsNearlyZero()?1.-FMath::SmoothStep(.1,.76,Speed.Size()/Radius):0.;
            const double Relief=Pause*FMath::Sin(3.21*Time)*(FirstGroup(i)?.66:-.66);
            StrokeWeight[i]=Paw.Load*(.29+.71*Middle)*(1.+Relief);
            Purchase+=StrokeWeight[i];
            // Store only verified contact. A reaching hand does not
            // leave strands in the air or acquire load during recovery.
            FTransform ContactFrame;
            if(AttachmentFrame(Paw.Base.Get(),Paw.Instance,ContactFrame)) {
                Paw.SkinBase=Paw.Base;
                Paw.SkinInstance=Paw.Instance;
                Paw.SkinPoint=Paw.Local;
                Paw.SkinNormal=ContactFrame.InverseTransformVectorNoScale(Paw.Normal);
            }
            ReactionCentre+=Paw.Point;
            ++Bearing;
            if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Bearing pad %d id %d drift %.3f"),
                Frame-48,i,V::Distance(Paw.Point,Paw.Sole));
        }
    }
    S.Climbing=Bearing>0;
    if(Extending&&!Bearing) {
        S.AwaitRelease=I.Sling;
        Player.Preload=0.f;
        return;
    }
    // The same spring powers ground and wall takeoff. Spend a fraction
    // of its stroke at each solver step. A lost contact cannot contribute
    // the remaining impulse, or redirect the kick after separation.
    if(Player.Preload<=0.f) S.LaunchVelocity=V::ZeroVector;
    const float PhaseEnd=Player.NextPreload(Dt,Tune.WallStroke);
    const double StrokeWork=FCreature::Extension(PhaseEnd)-FCreature::Extension(Player.Preload);
    if(Bearing&&Player.Preload>0.f&&StrokeWork>0.&&Crest<.72) {
        const double Side=DriveSide;
        const double Strength=FMath::Min(1.,.63+.21*Bearing);
        const double LaunchSpeed=(Player.Form==2?1090.:Player.UsesPads()?769.:485.)*
            Tune.Jump*Strength*FMath::Min(1.,Player.Mass/Kg);
        double Sum=0.;
        double Drive[6]{};
        // The hands start the push. As soon as a rear foot drives,
        // reach forward with the arms for the next catch. If the
        // heels have already slipped, the arms finish their push.
        bool DrivingHeel=false;
        for(int i=Feet-1;i>=0;--i) {
            // A pad hooked behind an edge can steady the crouch but
            // can't push its pelvis through the corner. Uncurl it
            // when the centre of mass crosses the contact plane.
            const auto& Pad=S.Paws[i];
            if(Extending&&DrivingHeel&&i<2) continue;
            // A corner can pass beside the belly while the socket
            // above the loaded foot still has room to extend. Fade
            // that drive to zero as the core passes the return face.
            const double Clearance=(Root-Pad.Point)|Pad.Normal;
            const V Socket=BindPose?Player.Hide->GetComponentTransform().TransformPosition(BindPose->Hips[i]):Root;
            const double Alignment=FMath::SmoothStep(.0,.19*Radius,Clearance)*
                FMath::SmoothStep(.0,.55*Radius,(Socket-Pad.Point)|Pad.Normal);
            // A straight elbow or knee can brace the trunk, but it
            // cannot do further work in an extension stroke.
            const double Travel=BindPose?FMath::SmoothStep(.075,.144,1.-Pad.Extension):1.;
            Drive[i]=StrokeWeight[i]*Alignment*Travel*(i>=4?1.45:i>=2?2.54:.66);
            DrivingHeel|=i>=2&&Drive[i]>.01;
            Sum+=Drive[i];
        }
        if(Sum<=.001) {
            Player.Preload=0.f;
            S.LaunchVelocity=V::ZeroVector;
            return;
        }
        // A planted leg supports weight until the instant it
        // releases. Account for the part of this tick still spent
        // on the wall. Gravity acts alone after separation.
        const double OnWall=PhaseEnd<=FCreature::ThrustEnd?Dt:Dt*FMath::Clamp(
            (FCreature::ThrustEnd-Player.Preload)/(PhaseEnd-Player.Preload),0.f,1.f);
        const V Stand=Up*(Tune.Gravity*OnWall);
        V Impulse=V::ZeroVector,Angular=V::ZeroVector;
        for(int i=0;i<Feet;++i) {
            auto& Paw=S.Paws[i];
            if(Drive[i]<=0.) {
                Paw.Seated=false;
                Paw.Base.Reset();
                Paw.Load=0.;
                continue;
            }
            // Push along the loaded limb. Toes well below the hips
            // drive upward while the hands push the chest clear.
            const V Lever=Root-Paw.Point;
            const double Height=(Lever|Up)/FMath::Max(.72*Radius,Lever|Paw.Normal);
            const double Pitch=i>=2?FMath::Clamp(Height,.62,1.31):.58;
            // A bent heel on a return face drives partly along the
            // wall towards the hips, with limited tangential traction.
            const V Shear=V::VectorPlaneProject(Out,Paw.Normal)*FMath::Clamp((Lever|Out)/Radius,.0,.61);
            const V Kick=(Paw.Normal+Shear+Up*(Pitch+.44*DriveUp)+Across*Side*.62).GetSafeNormal();
            const V Delta=(Kick*(LaunchSpeed*StrokeWork)+Stand)*(Drive[i]/Sum);
            Impulse+=Delta;
            Angular+=(Paw.Point-Root)^Delta;
            Paw.Reaction=Delta/FMath::Max(1.,double(Dt)*Tune.Gravity);
            TreadAudit::Load(*this,Player,BindPose?i:FTether::LegForPad[i],true,Paw.Base.Get(),
                Delta.Size()*Kg/FMath::Max(.0001,double(Dt)));
            if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Push pad %d id %d delta %.2f contact %s"),
                Frame-48,i,Delta.Size(),*Paw.Point.ToCompactString());
        }
        const V Moment=Angular/(Radius*Radius*Tune.SpinInertia);
        Player.Body->AddImpulse(Impulse,NAME_None,true);
        S.LaunchVelocity+=Impulse;
        S.TurnRate+=V(-(Moment|(Up^Player.Facing)),-(Moment|Player.Facing),Moment.Z)*23.;
        S.Rotate(Player,Speed,Dt);
        S.Stuck=S.Routed=false;
        S.Peel=FMath::Max(0.,S.Peel-Dt*4.);
        Anchor=nullptr;
        if(PhaseEnd>=FCreature::ThrustEnd) {
            Player.Preload=0.;
            Player.Tissue.Strike(Up-Out,-Up,7.);
            S.Climbing=false;
            S.AwaitRelease=true;
            if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Wall jump %d feet %d launch %.2f %.2f %.2f"),
                Frame-48,Bearing,S.LaunchVelocity.X,S.LaunchVelocity.Y,S.LaunchVelocity.Z);
        }
        return;
    }
    // A lost foothold releases its force immediately. Keep the
    // shoulders turned towards the wall through a short gap instead
    // of rolling the body over and back during one missed step.
    // The released muscle shortens at the reel speed over the routed
    // length. Bound the recoil time at both ends of the reach range.
    const double Recoil=FMath::Clamp(Tune.ReelSpeed/FMath::Max(Radius,Length),2.95,6.1);
    S.Grip=FMath::Clamp(S.Grip+(Dropping?-3.18:Reaching?5.4:S.Stuck?-1.27:-5.2)*Dt,0.,1.);
    V Demand=V::ZeroVector;
    auto PushFromPaws=[&]() {
        if(!Bearing||Purchase<=0.) return;
        const double Weight=Kg*Tune.Gravity;
        const V Needed=Demand-S.PullAxis*S.Tension;
        V Centre=V::ZeroVector;
        double Total=0.;
        for(int i=0;i<Feet;i++) {
            if(StrokeWeight[i]<=0.) continue;
            auto& Paw=S.Paws[i];
            const double Reserve=Capacity*(.33+.25*StrokeWeight[i])*(4./Feet);
            V Force=(Needed*(StrokeWeight[i]/Purchase)).GetClampedToMaxSize(Reserve)*S.Grip;
            if(BindPose&&i<2&&Force.Z>0.) {
                // A wrist can hang from its adhesive contact. Hauling
                // the body up with one arm also needs elbow torque.
                // A straight arm has less remaining shortening than
                // one drawn through the middle of the stroke.
                const double Flex=FMath::SmoothStep(.04,.31,1.-Paw.Extension);
                // As the chest swings underneath a lip, lifting it
                // also has to counter the outward pitching moment.
                // Upright, the hand can use the full shear reserve.
                const double Overhead=FMath::SmoothStep(.0,.14,-S.ClimbNormal.Z);
                const double PullUp=FMath::Lerp(Reserve,Capacity*(.285+.059*Flex),Overhead);
                Force.Z=FMath::Min(Force.Z,PullUp*S.Grip);
            }
            Player.Body->AddForce(Force);
            Paw.Reaction=Force/FMath::Max(1.,Weight);
            TreadAudit::Load(*this,Player,BindPose?i:FTether::LegForPad[i],true,Paw.Base.Get(),Force.Size());
            // Shift the thorax over the live support polygon. Force
            // is removed immediately on release. The pelvis follows
            // with inertia, even through a missed step.
            const double Press=FMath::Max(0.,Paw.Reaction.Z);
            Centre+=(Paw.Point-Root)*Press;
            Total+=Press;
            if(ControlRun&&i>=2&&Paw.Normal.Z>.81&&Press>.05)
                UE_LOG(LogTemp,Display,TEXT("Heel on cap %d id %d weight %.3f point %s slot %d"),
                    Frame-48,i,Press,*Paw.Point.ToCompactString(),Paw.Instance);
            if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Wall force %d id %d weight %.3f point %s"),
                Frame-48,i,Paw.Reaction.Z,*Paw.Point.ToCompactString());
        }
        if(Total>.02) {
            const V Pressure=Centre/(Total*Radius);
            const V Goal(Pressure|Across,Pressure.Z,FMath::Min(1.5,Total));
            S.Balance+=Goal*(1.-FMath::Exp(-11.*Dt));
        }
    };
    if(Dropping) {
        if(Bearing) {
            const V ToWrist=ReactionCentre-Root;
            const double Load=FMath::SmoothStep(.48,.97,S.Grip);
            Demand=Kg*Tune.Gravity*Load*(Up+.32*Flat(ToWrist).GetSafeNormal());
            PushFromPaws();
        }
        S.Rotate(Player,Speed,Dt);
        return;
    }
    if(Reaching) {
        // Keep the rear pads against the vertical plane until they
        // peel. A hand on the top already has the roof's own normal.
        // At an outside corner a pair of paws can share only a
        // narrow patch of wall. Rotate the shoulder girdle to face
        // that patch so the outside legs can come around the edge.
        double Offset=0.,Weight=0.;
        // Project the patch of actual supports on the wall's
        // horizontal axis. Two opposite feet on one rung need not
        // straddle the centre of mass. Ignore arms still reaching.
        double Low=DBL_MAX,High=-DBL_MAX;
        bool Left=false,Right=false;
        for(int i=0;i<Feet;i++) {
            const auto& Paw=S.Paws[i];
            if(StrokeWeight[i]>0.) {
                const double Lateral=(Paw.Point-Root)|Across;
                Low=FMath::Min(Low,Lateral);
                High=FMath::Max(High,Lateral);
            }
            if(!Paw.Base.IsValid()||Paw.Normal.Z>.7||Paw.Base->IsSimulatingPhysics()) continue;
            const double Width=RestPad(i).Y;
            if(Width<0.) Left=true;
            else Right=true;
            Offset+=((Paw.Point-Root)|Across)/Radius-.88*Width;
            Weight++;
        }
        const V Toward=Dir(Out-Across*FMath::Clamp(Offset*1.46/FMath::Max(1.,Weight),-.69,.69));
        // A sill can take a hand without taking the entire belly.
        // On a thin balcony keep facing the wall behind the rail.
        // Only a clear roof allows a full rotation onto all feet.
        // Press the chest over a roof only when the path is clear.
        // Tipping forward over an intermediate rail sweeps the hips
        // out and can lift both rear feet off the ladder at once.
        const double RollOver=HigherWall?0.:Bearing?Crest:.22*Crest;
        // As the hands catch a projecting edge the shoulders swing
        // out first. Keep the pelvis towards the wall until the chest
        // comes out from under the slab. Use the actual edge and hand
        // separation, never a presumed balcony depth.
        double Under=0.;
        if(Overhang&&Advance>.1) for(int i=0;i<2;++i) {
            const auto& Hand=S.Paws[i];
            if(Hand.Base.Get()!=Above.GetComponent()||Hand.Instance!=Above.Item) continue;
            const double Gap=((Root-Hand.Point)|Out)/Radius;
            Under=FMath::Max(Under,(1.-FMath::SmoothStep(.04,1.02,Gap))*Hand.Load);
        }
        const V BearingAxis=(FMath::Lerp(Toward,Up,RollOver)-Up*(.46*Under)).GetSafeNormal();
        const double Turn=FMath::Min(1.,Dt*(Crest>0.?14.:7.));
        const double Pace=Tune.WallSpeed*FMath::Sqrt(Radius/88.);
        V NextAxis=FMath::Lerp(S.ClimbNormal,BearingAxis,Turn).GetSafeNormal(1.e-6,Out);
        if(Crest>0.&&!HigherWall&&Advance>.1&&!Coiling&&!S.ClimbNormal.IsNearlyZero()) {
            // Passing the lip, the shoulders can roll only as far
            // around the core as the climbing stroke carries them.
            // An unweighted frame cannot pull them back to the wall
            // while momentum is still carrying the belly upward.
            if(!Bearing&&Speed.Z>0.&&NextAxis.Z<S.ClimbNormal.Z)
                NextAxis=S.ClimbNormal;
            const FQuat Tilt=FQuat::FindBetweenNormals(S.ClimbNormal,NextAxis);
            const double Arc=Dt*FMath::Max(Pace,Speed.Size())/Radius;
            const double Angle=Tilt.GetAngle();
            if(Angle>Arc) NextAxis=FQuat::Slerp(FQuat::Identity,Tilt,Arc/Angle).RotateVector(S.ClimbNormal);
        }
        S.ClimbNormal=NextAxis;
        // A planted forearm pulls through the middle of its stroke.
        // Shift over the next diagonal before loading it fully.
        const double Push=FMath::Clamp(Purchase/FMath::Max(1,Bearing),0.,1.);
        const double Stroke=FMath::Lerp(.445+.72*Push-.36*FMath::Cos(2.*S.ClimbPhase),.83,Crest);
        // Descend hand over hand. Do not accelerate past the speed
        // a single remaining pad could arrest in the next downstroke.
        double Rate=(I.Jump||Player.Preload)?0.:Pace*FMath::Clamp(Advance*1.26,-.64,1.)*Stroke;
        if(Rate<0.&&Bearing>0) {
            const double Reserve=Capacity*(.33*Bearing+.25*Purchase)*(4./Feet)*S.Grip;
            const double Braking=FMath::Max(.0,Reserve/Kg-Tune.Gravity);
            Rate=FMath::Max(Rate,-FMath::Sqrt(2.*Braking*.076*Radius));
        }
        // A hand on a railing must still press down to clear it.
        // Transfer the drive inward only as the belly clears the lip.
        const double AcrossLip=HigherWall?0.:FMath::SmoothStep(.21,1.08,LiftOver);
        // A railing below another balcony is a step. Keep the
        // chest outside it until the path in front of the head opens.
        const V Target=Up*Rate*(1.-.84*AcrossLip)-Out*Rate*(HigherWall?0.:Crest)+Across*(Strafe*Pace);
        // Friction at live contacts carries body weight. Preserve the
        // incoming momentum, then transfer it over several strides.
        // A constant inward shove rolls a sphere around an outside
        // corner. Brace at the working length of the limbs and draw
        // the hips over their actual contacts when input stops.
        V Brace=V::ZeroVector;
        if(Bearing) {
            const V Patch=ReactionCentre/Bearing-Root;
            const double Gap=-(Patch|Out);
            const double Open=Radius*(1.08-.105*Player.CrouchDepth());
            const double Flex=FMath::Clamp((Open-Gap)*6.,-1.6*Radius,1.6*Radius);
            const double Idle=1.-FMath::SmoothStep(.0,.4,I.Move.Size());
            // If all holds are on one side, let the body swing
            // under the loaded grips. A vertical stroke alone would
            // keep the free shoulder permanently outside the ladder.
            // A lateral command can still take us away from the rung.
            const double Outside=FMath::Max(0.,FMath::Max(Low,-High))/Radius;
            // The rope controls the approach. Once we are climbing
            // hand over hand, draw the hips back under the real grip
            // even with a reaching arm on the other side.
            const double Balance=Advance>.1&&!S.Stuck?FMath::SmoothStep(.0,.47,Outside):0.;
            const double Unbalanced=(Left!=Right?1.:Balance)*
                (1.-FMath::SmoothStep(.04,.77,FMath::Abs(Strafe)));
            // Keep the remaining grip for braking before spending it
            // on a sideways correction at the bottom of a descent.
            const double Arresting=Idle*FMath::SmoothStep(.36,1.12,-Speed.Z/Radius);
            const double Shift=FMath::Max(Idle,Unbalanced)*(1.-Arresting);
            const double PaceLimit=Radius*(1.+.64*Unbalanced);
            const double Settle=FMath::Clamp((Patch|Across)*(2.1+1.2*Unbalanced),-PaceLimit,PaceLimit)*Shift;
            Brace=(Out*Flex+Across*Settle)*(1.-RollOver);
            // An outstretched arm cannot keep hauling at full speed
            // while pulling the hips back under the grip. Let that
            // reach arrest the ascent before the next hind-leg drive.
            const double Cantilever=FMath::SmoothStep(.34,.96,Outside)*Balance*Unbalanced;
            const double Slow=FMath::Max(.0,Target.Z)*Cantilever*(1.-RollOver);
            Brace-=Up*Slow*(StrokeWeight[2]+StrokeWeight[3]>.0?.23:.67);
            // A pair of holds on one narrow upright has almost no
            // leverage to arrest a roll. Spend more of the stroke
            // drawing the pelvis over that support before the arms
            // let go. A second purchase across the chest or a secure
            // line lets the climber maintain the full cadence.
            if(!S.Stuck&&Advance>.1&&Rate>0.) {
                const double Width=(High-Low)/Radius;
                const double Narrow=1.-FMath::SmoothStep(.16,.94,Width);
                const double ClimbShare=1.-FMath::SmoothStep(.04,.77,FMath::Abs(Strafe));
                const double UnbracedRise=FMath::Max(.0,Target.Z+Brace.Z);
                Brace-=Up*(UnbracedRise*Narrow*ClimbShare*(1.-RollOver)*.44);
                // A heel on a projecting rail can hold the belly a full
                // body width outside the facade. When the rail is below
                // us and both hands are reaching, spend the remaining
                // push closing that gap. Sweep the entire belly towards
                // a real wall. Any nearer obstacle still stops the turn.
                if(BindPose&&!Overhang&&RollOver==0.&&Patch.Z<-Radius&&
                   StrokeWeight[0]+StrokeWeight[1]<=0.&&Gap>0.) {
                    const auto Riser=Trace(Root,Root-Out*(Gap+WallReach*Radius),Radius,Player.Body);
                    if(Riser.IsValidBlockingHit()&&(Riser.ImpactNormal|Out)>.72&&
                       Riser.GetComponent()->IsPhysicsCollisionEnabled()&&!Riser.GetComponent()->IsSimulatingPhysics()) {
                        const double Depth=(Root-Riser.ImpactPoint)|Out;
                        if(Depth-Gap>.43*Radius&&Depth-Gap<=WallReach*Radius) {
                            const double Travel=FMath::Clamp(Depth-Open,.0,double(Riser.Distance));
                            const double Rise=FMath::Max(.0,Target.Z+Brace.Z);
                            const double Inward=FMath::Min(Rise,6.*Travel);
                            Brace-=Out*(Flex+Inward)+Up*(Rise-FMath::Sqrt(FMath::Max(.0,Rise*Rise-Inward*Inward)));
                            if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Rail pivot %d gap %.2f room %.2f drive %.2f"),
                                Frame-48,Gap,Travel,Inward);
                        }
                    }
                }
            }
            if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Wall support %d interval %.1f %.1f outside %.2f settle %.1f"),
                Frame-48,Low,High,Outside,Settle);
            const double Vertical=FMath::Abs(Advance)>.25?FMath::Sign(Advance):0.;
            // An oblique lip normally deflects the trunk sideways.
            // A second solid in that direction can pinch it instead.
            // While the feet still have leverage, press tangentially
            // past the opposing face along a verified open path.
            if(Vertical>0.&&!Overhang&&Crest==0.&&S.Grip>.45&&FMath::Abs(Strafe)<.25) {
                const double Belly=.99*Radius;
                const double Retreat=.60*Radius;
                const V Ascent=Up*(1.96*Radius);
                const auto Sill=Trace(Root,Root+Ascent,Belly,Player.Body);
                if(Sill.IsValidBlockingHit()&&Sill.Normal.Z<-.05&&Sill.Normal.Z>-.75&&
                   Sill.GetComponent()->IsPhysicsCollisionEnabled()&&!Sill.GetComponent()->IsSimulatingPhysics()) {
                    const V Glance=Dir(Sill.Normal);
                    const auto Back=Trace(Root,Root+Glance*Retreat,Belly,Player.Body);
                    if(Back.IsValidBlockingHit()&&(Back.Normal|Glance)<-.58&&
                       Back.GetComponent()->IsPhysicsCollisionEnabled()&&!Back.GetComponent()->IsSimulatingPhysics()) {
                        const V Resist=Dir(Back.Normal);
                        const V Skim=Dir(Out-Resist*FMath::Min(.0,Out|Resist));
                        // Two projecting ledges can meet around a post.
                        // Test the whole route before asking the feet to
                        // lower the chest and swing it under the corner.
                        if((Skim|Out)>.45) for(int Step=0;Step<4;Step++) {
                            const double Reach=Retreat+Step*.18*Radius;
                            const V Room=Root+Skim*Reach;
                            // A clear detour beyond every grip would
                            // drive the body off its own footholds. A
                            // bent hip can follow the bearing pad past
                            // its search depth by its remaining travel.
                            bool HeldAtTurn=false;
                            for(int i=0;i<Feet;i++) if(StrokeWeight[i]>0.) {
                                const auto& Paw=S.Paws[i];
                                const double Travel=BindPose?(Paw.Normal.Z>.7?.39:.46)*Player.FreeRadius():0.;
                                if(((Room-Paw.Point)|Out)<=WallReach*Radius+Travel) {
                                    HeldAtTurn=true;
                                    break;
                                }
                            }
                            if(!HeldAtTurn) break;
                            if(Trace(Room,Room+Ascent,Belly,Player.Body).bBlockingHit) continue;
                            double Lower=0.;
                            if(Trace(Root,Room,Belly,Player.Body).bBlockingHit) {
                                for(int j=1;j<=4;j++) {
                                    const V Down=Up*(.10*j*Radius);
                                    if(Trace(Root,Root-Down,Belly,Player.Body).bBlockingHit) break;
                                    if(Trace(Root-Down,Room-Down,Belly,Player.Body).bBlockingHit||
                                       Trace(Room-Down,Room,Belly,Player.Body).bBlockingHit) continue;
                                    Lower=Down.Z;
                                    break;
                                }
                                if(Lower==0.) continue;
                            }
                            // The tangent must replace any inward brace
                            // into the post. Resolve all three directions
                            // through the same bounded paw reactions.
                            const double SideLoad=2.07*Radius;
                            const double MaxRise=Lower>0.?-FMath::Min(1.46*Radius,11.*Lower):
                                SideLoad*FMath::Max(.0,Sill.Distance-.43*Radius)/Reach;
                            const double Rise=FMath::Min(Target.Z+Brace.Z,MaxRise);
                            Brace=Skim*(Lower>0.?.48*SideLoad:SideLoad)+Up*Rise-Target;
                            if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Pinch clearance %d rise %.2f back %.2f step %s reach %.2f lower %.2f"),
                                Frame-48,Sill.Distance,Back.Distance,*Skim.ToCompactString(),Reach,Lower);
                            break;
                        }
                    }
                }
            }
            if(Vertical<0.) {
                // Peek along the actual path of the chest. A sweep
                // towards the wall from several metres away can hit
                // a different balcony or a wire behind the climber.
                const V Rise=Up*(Radius*1.52*Vertical);
                const auto Lip=Trace(Root,Root+Rise,.94*Radius,Player.Body);
                if(Lip.bBlockingHit&&!Lip.bStartPenetrating&&Lip.Normal.Z*Vertical<-.33&&
                    Lip.GetComponent()->IsPhysicsCollisionEnabled()) {
                    // Ask how far out the planted limbs must press to
                    // let the belly travel past this obstacle. This is
                    // a force request, never a correction to position.
                    double Clear=0.;
                    for(int Project=1;Project<=9;Project++) {
                        const V Lift=Out*(Radius*.18*Project);
                        const auto Pass=Trace(Root+Lift,Root+Lift+Rise,.975*Radius,Player.Body);
                        if(!Pass.bBlockingHit) {Clear=Lift.Size();break;}
                    }
                    if(Clear>0.) {
                        const double PushOut=FMath::Min(2.07*Radius,6.*Clear);
                        Brace+=Out*FMath::Max(.0,PushOut-(Brace|Out));
                    }
                    if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Vertical clearance %d next %.2f object %s"),
                        Frame-48,Clear,*GetNameSafe(Lip.GetComponent()));
                }
            }
            // The hips can run into the outside post while moving
            // under the next grip, just as on a deliberate traverse.
            // Look ahead along the actual corrective movement as well.
            const double CrossStep=FMath::Clamp(Strafe+Balance*Settle/(3.*Radius),-1.,1.);
            if(FMath::Abs(CrossStep)>.25||Overhang) {
                // Reach around a projecting ladder or balcony with
                // the leading side. The current planted diagonal must
                // still supply the force to clear the obstruction.
                const double ReachUp=1.18*FMath::Max(.0,Advance);
                const V Next=Root+Radius*(Across*(1.09*CrossStep)+Up*ReachUp);
                const auto Guard=Trace(Next+Out*(2.95*Radius),Next-Out*(.32*Radius),
                    .98*Radius,Player.Body);
                if(Guard.bBlockingHit&&!Guard.bStartPenetrating&&Guard.GetComponent()->IsPhysicsCollisionEnabled()) {
                    const double GapAhead=(Guard.Location-Next)|Out;
                    // Only a reachable lip can be cleared by a
                    // push from these feet. A farther fixture behind
                    // the back must not kick the body off the wall.
                    if(GapAhead>0.&&GapAhead<Radius*1.76&&(!Overhang||GapAhead>Radius*.26)) {
                        // Push off before the inside pads reach the
                        // end of their stroke beside the obstruction.
                        // A bent hind leg drives the hips clear of the
                        // soffit. Losing the heel ends that extra work.
                        double Drive=0.;
                        if(BindPose&&Overhang) for(int k=2;k<4;++k) {
                            const auto& Heel=S.Paws[k];
                            const double Bend=FMath::SmoothStep(.025,.25,1.-Heel.Extension);
                            Drive=FMath::Max(Drive,Bend*StrokeWeight[k]*FMath::Max(.0,Heel.Normal|Out));
                        }
                        // The stance can steer around a nearby edge.
                        // At full extension the limb has no leverage
                        // left for this manoeuvre. Taper both the side
                        // push and the loss of rise together, so a moving
                        // obstacle cannot reverse the grip in one tick.
                        const double Leverage=1.-FMath::SmoothStep(1.39*Radius,1.76*Radius,GapAhead);
                        const double SideLoad=FMath::Min((2.07+1.67*Drive+.88*FMath::Abs(CrossStep))*Radius,6.*(GapAhead+.065*Radius));
                        Brace+=Out*(Leverage*FMath::Max(.0,SideLoad-(Brace|Out)));
                        if(Overhang&&Headroom<1.74) {
                            // Trade height for clearance. At full climb
                            // speed we would hit the underside before
                            // the current stroke could clear the edge.
                            const double RiseLeft=Radius*FMath::Max(.0,Headroom-1.09);
                            const double MaxRise=SideLoad*RiseLeft/FMath::Max(1.,GapAhead);
                            Brace-=Up*(Leverage*FMath::Max(.0,Target.Z+Brace.Z-MaxRise));
                        }
                    }
                    if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Side clearance %d gap %.2f bearing %d at %s object %s slot %d loose %d"),
                        Frame-48,GapAhead,Bearing,*Guard.ImpactPoint.ToCompactString(),*GetNameSafe(Guard.GetComponent()),
                        Guard.Item,int(Guard.GetComponent()->IsSimulatingPhysics()));
                }
            }
        }
        const V Slip=Target+Brace-Speed;
        // A stopped climber can brace both grips. During a stride
        // the recovering hand needs a more compliant response.
        // A loaded line above the body can brace a single planted
        // limb. Use the same force limits as a two-paw stop.
        const bool Braced=Bearing>=2||(Bearing&&S.Stuck&&S.LastLoad*S.PullAxis.Z>.25*Kg*Tune.Gravity);
        const bool Arrest=I.Move.IsNearlyZero()&&Braced&&!I.Jump&&!Player.Preload;
        const double Response=FMath::Lerp(12.,Arrest?26.:18.,FMath::SmoothStep(0.,1.,Purchase));
        Demand=(Slip*(Response/(1.+Response*Dt))+Up*Tune.Gravity)*Kg;
        // A fast ascent can take the pad completely past the
        // narrow cap between ticks. Use the actual upward velocity
        // and gravity to test whether the core will clear it in free
        // flight. The last push still requires a bearing surface.
        const double Rise=FMath::Square(FMath::Max(.0,Speed.Z))/(2.*Tune.Gravity*Radius);
        // A high arc alone can fall outside the roof. Require enough
        // inward travel to pass over the planted hands before returning
        // to the current height. A slow mantle stays on the hands.
        const double Inward=-(Speed|Out)*2.*FMath::Max(.0,Speed.Z)/Tune.Gravity;
        const double ToHands=Bearing?((Root-ReactionCentre/Bearing)|Out):DBL_MAX;
        const bool CrossingLip=LiftOver>.67&&LiftOver+Rise>=1.&&Inward>FMath::Max(.0,ToHands);
        if(Bearing&&!HigherWall&&(LiftOver>.92||CrossingLip)&&Span.Z<=0.) {
            PushFromPaws();
            // Hands now carry the body over the edge. A hold below the
            // feet should peel off, never haul the body back down.
            Anchor=nullptr;
            S.Stuck=false;
            S.AwaitRelease=true;
            S.OverRim=true;
            return;
        }
        // A climbing diagonal can take the load before the abdomen
        // reaches the height of the hook. Do not leave a slack strand
        // across the body while both a forepaw and a heel are driving.
        bool Diagonal=false;
        for(int Fore=0;Fore<2;++Fore) {
            if(StrokeWeight[Fore]<=0.) continue;
            const int Rear=BindPose?3-Fore:2+Fore;
            Diagonal|=StrokeWeight[Rear]>0.&&(BindPose||StrokeWeight[5-Fore]>0.);
        }
        const bool Advancing=Advance>.1&&Speed.Z>.41*Radius&&Diagonal&&S.Grip>.95;
        // A planted diagonal can already be carrying the full weight
        // while the hips swing under it. Only discount the lateral
        // motion those pads drive, and only on a slack line. A fall or
        // an outward swing must still be arrested before the handoff.
        const bool Settling=Arrest&&Diagonal&&S.Grip>.95&&Length<=S.Rest;
        const V Drift=Settling?Speed-Across*(Brace|Across):Speed;
        const bool Transfer=(Advancing||(I.Move.IsNearlyZero()&&Drift.Size()<.34*Radius))&&
            Bearing>=2&&S.LastLoad<.34*Kg*Tune.Gravity;
        // On the last rung a rear foot can still push while both
        // arms are reaching. Keep the line across this gap until a
        // hand can take over, or until the hook is below the belly.
        const bool InHand=StrokeWeight[0]+StrokeWeight[1]>0.;
        const bool NearHeight=InHand&&Span.Z<FMath::Max(Radius*.67,Span.Size()*.46);
        const double StepRange=1.42*Radius;
        bool InReach=-(Span|Out)<StepRange;
        // A brace can be at the same depth as the hook but several
        // metres to one side. Test the hooked receiver at hook height.
        // The near end of a broad landing can still be within a step.
        if(InReach&&S.Stuck&&S.Peel>=1.&&Span.Z>0.&&
           (Transfer||(Bearing&&Advance>.1&&NearHeight))&&
           Flat(Span).SizeSquared()>StepRange*StepRange) {
            const auto* Receiver=Anchor->GetBodyInstance(NAME_None,true,S.Instance);
            V Nearest;
            const double Gap=Receiver?Receiver->GetDistanceToBody(Root+Up*Span.Z,Nearest):-1.;
            InReach=Gap>=0.&&Gap<StepRange;
            if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Transfer reach %d span %s receiver %.2f ready %d"),
                Frame-48,*Span.ToCompactString(),Gap,int(InReach));
        }
        const bool Passed=(Span.Z<=0.&&(InHand||InReach))||(NearHeight&&InReach);
        if((I.Jump||Player.Preload)&&Bearing&&S.Stuck) S.Peel=FMath::Max(0.,S.Peel-Dt*4.);
        else if(Traversing||(S.Stuck&&((Transfer&&InReach)||(Bearing&&Advance>.1&&Passed)||S.Peel<1.))) {
            // Throw the next hold above the hands. No target above
            // the lip means the planted hind feet finish the step.
            // Lead the hook in the direction of travel. A vertical
            // pull at a ladder cancels the very sideways impulse
            // needed to get the ribs past it.
            // The final step on a balcony is too far from the next
            // wall for the fingers. Above a short railing a high cast
            // can also miss over the roof. Search down the exposed
            // face until we find a direct path above the shoulder.
            const bool ReachBack=Advance>.1&&Bearing&&StrokeWeight[0]+StrokeWeight[1]<=0.&&
                !S.Paws[0].Base.IsValid()&&!S.Paws[1].Base.IsValid();
            const V Over=Root+Radius*(Up*2.37+Across*(1.84*Strafe));
            auto Next=Trace(Over,Over-Out*Radius*(HigherWall?3.25:2.28),3.,Player.Body);
            bool BeyondRail=false;
            if(ReachBack&&!S.Peel) {
                for(double Height:{2.37,1.91,1.47,1.03,.69}) {
                    const V Cast=Over-Up*Radius*(2.37-Height);
                    const auto Candidate=Trace(Cast,Cast-Out*(3.25*Radius),3.,Player.Body);
                    if(!Candidate.bBlockingHit||Candidate.bStartPenetrating||
                        Candidate.Distance<1.53*Radius||(Candidate.ImpactNormal|Out)<.86||
                        !Candidate.GetComponent()->IsPhysicsCollisionEnabled()||Candidate.GetComponent()->IsSimulatingPhysics()) continue;
                    const auto Approach=Trace(Root,Candidate.ImpactPoint,3.,Player.Body,Held);
                    if(Approach.bBlockingHit&&V::Dist(Approach.ImpactPoint,Candidate.ImpactPoint)>8.) continue;
                    Next=Candidate;
                    BeyondRail=true;
                    break;
                }
            }
            // Once the hands have passed the hook, moving farther up
            // cannot load it again. Reel it back even above an opening.
            S.Peel=FMath::Max(0.,S.Peel-Recoil*Dt);
            // A higher wall may simply be the next rung. Cast across
            // a gap only if the hands cannot carry it. A planted
            // diagonal keeps its existing stroke and the far hand
            // stays free to reach the next hold.
            const bool Bridge=!Bearing||(HigherWall&&!InHand)||BeyondRail||
                (Bearing==1&&FMath::Abs(Strafe)>.25);
            if(Bridge&&!I.Move.IsNearlyZero()&&Next.bBlockingHit&&(Next.ImpactNormal|Out)>.86&&!Next.GetComponent()->IsSimulatingPhysics()) {
                // Keep the old pad in view while its fibres recoil.
                // Recast only after the open end is back in the body.
                if(!S.Peel) {
                    const auto Path=Trace(Root,Next.ImpactPoint,3.,Player.Body,Held);
                    const bool Clear=!Path.bBlockingHit||V::Dist(Path.ImpactPoint,Next.ImpactPoint)<8.;
                    const bool Near=!Clear&&(Path.ImpactNormal|Out)>.62&&!Path.GetComponent()->IsSimulatingPhysics();
                    if((!Clear&&!Near)||!Bind(Clear?Next:Path,3.)) {
                        Anchor=nullptr;
                        S.Stuck=S.Routed=false;
                    }
                }
            } else if(!S.Peel) {
                S.Stuck=S.Routed=false;
                Anchor=nullptr;
            }
        }
    } else if(S.Stuck&&S.Peel<1.) {
        // Losing the last hand cannot freeze a retracting tendon
        // half-way between the body and the old receiver.
        S.Peel=FMath::Max(0.,S.Peel-Recoil*Dt);
        if(!S.Peel) {
            S.Stuck=S.Routed=false;
            Anchor=nullptr;
        }
    }
    if(S.Stuck) {
        // Integrate an extension-only spring implicitly along the strand.
        // Tangential speed is free. The reduced mass includes a movable
        // receiver so a small loose object cannot launch the whole player.
        double InverseMass=1./Kg;
        double Closing=Speed|Axis;
        // Several bends and the terminal bite can share one rigid
        // body. Sum the force and moment per unit tension before
        // computing how readily that body can give under the pull.
        TArray<FTendonLoad,TInlineAllocator<4>> Loads;
        auto Include=[&](UPrimitiveComponent* Body,V Point,V Turn) {
            if(!Body||!Body->IsSimulatingPhysics()) return;
            Closing+=Turn|Body->GetPhysicsLinearVelocityAtPoint(Point);
            auto* Load=Loads.FindByPredicate([&](const FTendonLoad& Item){return Item.Body==Body;});
            if(!Load) Load=&Loads.Emplace_GetRef(Body);
            Load->Add(Point,Turn);
        };
        if(Free) Include(Anchor,S.Handhold,-S.TerminalAxis);
        for(const auto& Guide:S.Guides) Include(Guide.Body.Get(),Guide.Point,Guide.Turn);
        for(const auto& Item:Loads) InverseMass+=Item.InverseMass();
        const double Mass=1./InverseMass;
        const double End=Radius*1.09;
        // Spread the pad first. Build force over the contraction of the
        // fascicles, rather than applying the full load in one frame.
        const double TakeUp=FMath::SmoothStep(.04,.33,double(Time)-S.ContactAt);
        // Close the muscle only on command. Holding the brake allows
        // gravity and existing transverse momentum to carry the arc.
        // Once the feet have taken over, a pause means hang at
        // this height. Losing a toe must not restart the winch.
        const bool PausedOnWall=S.Grip>.45&&I.Move.IsNearlyZero()&&!I.Jump&&!Player.Preload;
        const double Reel=Swinging||PausedOnWall?0.:Tune.ReelSpeed*TakeUp*FMath::SmoothStep(End,End+Radius*3.,Length);
        // Only a load-bearing paw can unload the strand. Keep some
        // tension on the adhesive tip as each diagonal changes over.
        // Never feed slack back into a line that is still reeling.
        const double Shared=Bearing?S.Grip*FMath::Min(.88,.52*Bearing):0.;
        // Put the active muscle in series with the elastic fibres.
        // The parallel damper resists relative motion of the two ends.
        // Driving that damper with the reel as well as the spring
        // launches the body even at almost zero extension.
        const double Wound=FMath::Clamp(S.Rest-Reel*Dt,Length-Radius*(2.5-1.94*S.Grip),Length);
        if(!Swinging&&!PausedOnWall) S.Rest=FMath::Max(End,FMath::Lerp(Wound,Length-.106*Radius,Shared));
        const double Extension=Length-S.Rest;
        if(Extension>0.&&S.Peel>=.86) {
            const double K=164.,D=19.;
            const double Load=(K*Extension-(D+K*Dt)*Closing)/(1.+Dt*(D+K*Dt));
            const double Tear=FMath::Min(Capacity,Mass*6530.);
            S.Tension=FMath::Clamp(Load*Mass,0.,Tear*TakeUp)*(1.-Shared)*S.Peel;
            FTendonRelease Release;
            Release.Resolve(*this,InverseMass);
            const V Pull=Axis*S.Tension;
            Player.Body->AddForce(Pull);
            // The core accelerates first. Unloaded feet retain their
            // momentum until the muscles pull them into the swing.
            if(S.Tension>0.&&BindPose&&!Bearing&&Player.Plants.IsEmpty()&&S.Grip<=0.) {
                const V Change=Pull*(Dt/Kg);
                Player.SwingFeet(*BindPose,-Change,.0,Time,false);
                const double Onset=FMath::Max(.0,S.Tension-S.LastLoad)/Kg;
                if(Onset>0.) {
                    const V Toward=Player.Hide->GetComponentQuat().UnrotateVector(Axis);
                    Player.Tissue.Strike(Up+.71*Toward,Toward,-FMath::Min(8.,Onset*.0023));
                }
            }
            auto ApplyContact=[&](UPrimitiveComponent* Body,int Slot,V At,V Turn) {
                const V Force=Turn*Release.Transmitted(Body,S.Tension);
                // The membrane feels the local pressure even when
                // the bolts take it all or an opposite pull balances it.
                const auto* Fixture=Parts.Find(Body);
                if(Fixture&&Fixture->FabricCanopy()&&Turn.Z!=0.)
                    LoadCanvas(Body,At,Up*(Turn.Z*S.Tension));
                if(Body->IsSimulatingPhysics()) Body->AddForceAtLocation(Force,At);
                else PullWire(Body,Slot,Force);
                return Force;
            };
            if(Anchor) ApplyContact(Anchor,S.Instance,S.Handhold,-S.TerminalAxis);
            S.Pull=S.Tension/Capacity;
            if(S.Tension>0.) for(const auto& Guide:S.Guides) {
                auto* Body=Guide.Body.Get();
                if(!Body) continue;
                const V Force=ApplyContact(Body,Guide.Slot,Guide.Point,Guide.Turn);
                if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Tendon guide %d kN %.4f kN line %.4f at %s"),
                    Frame-48,Force.Size()*.00001,S.Tension*.00001,*Guide.Point.ToCompactString());
            }
        }
    }
    // Release the stretched skin into the shoulder as the line
    // unloads. A slack line has no stored force to kick back.
    if(S.LastLoad>S.Tension&&S.Grip>0.&&!LoadedAxis.IsNearlyZero()) {
        const V Toward=Player.Hide->GetComponentQuat().UnrotateVector(LoadedAxis);
        Player.Tissue.Strike(Up+.71*Toward,Toward,FMath::Min(8.,(S.LastLoad-S.Tension)*.0023/Kg));
    }
    PushFromPaws();
    if(ControlRun&&Swinging) UE_LOG(LogTemp,Display,TEXT("Pendulum %d lock %.2f length %.2f tension %.2f radial %.2f speed %.2f"),
        Frame-48,S.Rest,Length,S.Tension,Speed|Axis,V::VectorPlaneProject(Speed,Axis).Size());
    S.Rotate(Player,Speed,Dt);
    const V SideSpeed=V::VectorPlaneProject(Speed,Axis);
    S.Trail=FMath::VInterpTo(S.Trail,-SideSpeed*.081,Dt,7.f);
    if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Tendon %d stuck %d span %.1f rest %.1f force %.2f swing %.1f wall %d grip %.2f feet %d height %.1f normal %.2f %.2f %.2f"),
        Frame-48,int(S.Stuck),Length,S.Rest,S.Tension,SideSpeed.Size(),int(S.Climbing),S.Grip,Bearing,Root.Z,
        S.TipNormal.X,S.TipNormal.Y,S.TipNormal.Z);
}

// Rebuild about the post-solver body and target, including their rotations.
// The throat flares from a patch of live skin. The last rows spread into
// a pressure disk against the struck face rather than ending on its pivot.
void FStreet::DrawTendril()
{
    auto& S=Strand;
    const V Root=Player.Pos();
    const double R=Player.Radius();
    FTransform Basis;
    if(AttachmentFrame(Anchor,S.Instance,Basis)) {
        const V End=Basis.TransformPosition(Hook);
        S.LastTip=S.Stuck?End:Root+(End-Root).GetClampedToMaxSize(S.Travelled);
        S.TipNormal=Basis.TransformVectorNoScale(S.ContactNormal);
        if(!S.Stuck) {
            bool AtTip;
            const auto Hit=CastBlock(*this,Root,End,S.LastTip,AtTip);
            if(Hit.bBlockingHit) S.LastTip=Hit.Location;
        }
    }
    // Hold the glued tip for the first part of the peel. Recoil
    // starts in the narrow neck and travels into the rooted tissue.
    // Retract along the collision path. Shortening a straight chord
    // while drawing all the old links folds the tissue back on itself,
    // and lets the tip cut through the rail which took the load.
    const double Fraction=FMath::SmoothStep(0.,.86,S.Peel);
    double Arc[FTether::Links+1]{};
    const bool Routed=S.Routed;
    // The body and a moving hook have advanced one physics step
    // since routing. Distribute that travel over the free span,
    // tapering to zero at the first bearing point on either end.
    // Warping just the first few links caused a kink at speed.
    auto Knot=[&](int i) {
        const double A=FMath::Max(.0,1.-double(i)/S.FirstGuide);
        const double B=FMath::Max(.0,double(i-S.LastGuide)/(FTether::Links-S.LastGuide));
        return S.Line[i]+(Root-S.Line[0])*A+(S.LastTip-S.Line[FTether::Links])*B;
    };
    if(Routed) {
        // Chaos has moved the chest and the receiver since Route().
        // A free span carried sideways can hit the underside of a
        // balcony within that step. Keep the new constraint on the
        // physical line too, before sampling the arc for the skin.
        const double Thickness=FMath::Min3(14.,.132*R,V::Dist(Root,S.LastTip)*.073);
        for(int i=1;i<FTether::Links&&Thickness>0.;++i) {
            const V Before=S.Line[i],Now=Knot(i);
            if(V::DistSquared(Before,Now)<.01) continue;
            const auto Stop=Trace(Before,Now,Thickness,Player.Body,Held);
            if(!Stop.IsValidBlockingHit()||!Stop.GetComponent()->IsPhysicsCollisionEnabled()) continue;
            const V Axis=Stop.Normal.GetSafeNormal(1.e-6,Stop.ImpactNormal);
            const double Depth=(Stop.Location-Now)|Axis;
            if(Depth<=0.) continue;
            S.Line[i]+=Axis*(Depth+.22);
            S.Velocity[i]-=Axis*FMath::Min(.0,S.Velocity[i]|Axis);
            if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Tendon catch %d node %d depth %.2f normal %s on %s"),
                Frame-48,i,Depth,*Axis.ToCompactString(),*GetNameSafe(Stop.GetComponent()));
        }
        for(int i=1;i<=FTether::Links;i++)
            Arc[i]=Arc[i-1]+V::Distance(Knot(i-1),Knot(i));
    }
    const double TotalRun=Arc[FTether::Links]*Fraction;
    if(ControlRun&&Routed&&S.Stuck&&Fraction>=.999)
        UE_LOG(LogTemp,Display,TEXT("Tendon skin %d run %.2f chord %.2f load %.2f guides %d"),
            Frame-48,TotalRun,V::Dist(Root,S.LastTip),S.Tension,int(S.LastGuide>0));
    auto Sample=[&](double Distance) {
        int J=1;
        while(J<FTether::Links&&Arc[J]<Distance) ++J;
        const double U=(Distance-Arc[J-1])/FMath::Max(.001,Arc[J]-Arc[J-1]);
        return FMath::Lerp(Knot(J-1),Knot(J),U);
    };
    const V Tip=Routed?Sample(TotalRun):FMath::Lerp(Root,S.LastTip,Fraction);
    const double Span=V::Distance(Tip,Root);
    const bool Visible=S.Peel>0.&&Span>.65*R;
    if(S.SkinMesh) S.SkinMesh->SetVisibility(Visible);
    if(!Visible) return;
    if(!S.SkinMesh) {
        S.SkinMesh=Component<Skin>();
        S.SkinMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    }
    auto* Sheet=S.SkinMesh;
    Sheet->SetWorldLocation(Root);
    if(Sheet->GetMaterial(0)!=Player.Hide->GetMaterial(0)) Sheet->SetMaterial(0,Player.Hide->GetMaterial(0));
    const bool Init=Sheet->GetNumSections()==0;
    const V Axis=(Tip-Root)/Span;
    const FTransform& SkinFrame=Player.Hide->GetComponentTransform();
    const V SocketAxis=S.Outlet(Root).GetSafeNormal(1.e-6,Axis);
    const V Probe=SkinFrame.InverseTransformPosition(Root+SocketAxis*R*.94);
    V Centre=V::ZeroVector;
    double Total=0.;
    for(const V& Node:Player.Pose) {
        const double W=FMath::Square(FMath::Max(0.,1.-V::DistSquared(Node,Probe)/.32));
        Centre+=Node*W;Total+=W;
    }
    const V Socket=Total>0.?SkinFrame.TransformPosition(Centre/Total):Root+SocketAxis*R*.71;
    const V Mouth=Socket-SocketAxis*(R*.34);
    if(ControlRun&&Anchor&&S.Grip>.9&&!S.Stuck)
        UE_LOG(LogTemp,Display,TEXT("Reaching tissue %d tip %.2f outside %.2f face %.2f"),
            Frame-48,Span,(Tip-Socket)|Axis,V::Dist(Root,S.Handhold));
    const V Along=(Tip-Mouth).GetSafeNormal(1.e-6,Axis);
    const double Length=V::Distance(Mouth,Tip);
    if(Length<1.) {Sheet->SetVisibility(false);return;}
    const double Taut=FMath::Sqrt(S.Pull);
    const double Extra=S.Stuck?FMath::Max(0.,S.Rest*Fraction-TotalRun):0.;
    const double Sag=FMath::Min(Length*.31,FMath::Sqrt(Extra*Length*.37)+.019*Length*(1.-Taut));
    const V Bow=V::VectorPlaneProject(S.Trail*(.7-.64*Taut)-Up*Sag,Along).GetClampedToMaxSize(Length*.33);
    const double Flare=S.Stuck?FMath::SmoothStep(0.,.143,double(Time)-S.ContactAt)*FMath::SmoothStep(.72,1.,S.Peel):0.;
    const double Spread=FMath::Min(.39*R,.31*Length);
    const double Drawn=FMath::SmoothStep(.2,.94,S.Peel);
    // The same muscle occupies a shorter span on the way in.
    // Conserve cross-sectional volume under tensile strain. Gather
    // the returning fascicles at the shoulder before they recede.
    const double Stretch=S.Stuck?FMath::Max(1.,TotalRun/FMath::Max(1.,S.Rest)):1.;
    const double Fill=1./FMath::Sqrt(Stretch);
    const double Shortening=S.Gathering(R);
    const double Size=FMath::Min(.238*R,38.)*Fill*FMath::Min(1.,Length/R)*(.33+.67*Drawn);
    const double Bulge=FMath::Exp(-11.*FMath::Max(0.,double(Time)-S.ContactAt));
    // The muscle should meet the receiver at the angle of the
    // last length of fibre. Turn just the flared disk onto the face.
    // A long perpendicular neck makes a sharp elbow on oblique hits.
    const V Incident=Routed?(Tip-Sample(FMath::Max(.0,TotalRun-.41*R))).GetSafeNormal(1.e-6,Along):Along;
    const V EndAxis=FMath::Lerp(Incident,-S.TipNormal,Flare).GetSafeNormal(1.e-6,Incident);
    const double Pad=FMath::Min(Length*.28,Spread*(.48+.44*FMath::Max(.0,Incident|EndAxis)));
    const V Collar=Tip-EndAxis*Pad;
    constexpr int Rows=59,Rays=32,Count=Rows*Rays;
    TArray<V> P,N;
    TArray<FProcMeshTangent> Tangent;
    TArray<FVector2D> UV,Grain;
    TArray<FColor> Pattern;
    TArray<int32> Edges;
    P.SetNumUninitialized(Count);N.SetNumUninitialized(Count);Tangent.SetNum(Count);
    V Side=(Up^Along).GetSafeNormal(1.e-6,V::RightVector);
    // Trim off the part of the solved strand inside the shoulder
    // and the pad. Offsetting a fixed percentage of the rope to the
    // socket could fold its first few links backwards on short pulls.
    const double Trim=FMath::Clamp((Mouth-Root)|SocketAxis,0.,TotalRun*.68);
    const double Finish=FMath::Max(Trim,TotalRun-Pad);
    const V RootCorrection=Mouth-Sample(Trim),TipCorrection=Collar-Sample(Finish);
    // Apply each end offset to the full free span rather than just a
    // short section near the shoulder or wrist. A rail pins the path
    // and stops that correction. Leave the far span untouched.
    const double SpanLength=Finish-Trim;
    const double FirstPin=FMath::Clamp(Arc[S.FirstGuide]-Trim,.0,SpanLength);
    const double LastPin=FMath::Clamp(Finish-Arc[S.LastGuide],.0,SpanLength);
    // A close transfer unfolds from the side of the loaded
    // shoulder. Leave the wrist in flight, then straighten the
    // fibres as the pad reaches the receiver. The loaded line
    // always follows the collision chain below.
    V Fold=V::ZeroVector;
    if(!Routed&&Anchor&&S.Grip>0.) {
        const double Open=Span/FMath::Max(R,V::Dist(Root,S.Handhold));
        const V Return=V::VectorPlaneProject(S.TipNormal-Up*.36,Along).GetSafeNormal();
        const double Bend=FMath::Min(.49*R,.38*Length)*S.Grip*(1.-FMath::SmoothStep(.44,1.,Open));
        const V Mid=(Mouth+Collar)*.5;
        const auto Limit=Trace(Mid,Mid+Return*Bend,.135*R,Player.Body,Held);
        Fold=Return*(Limit.bBlockingHit?Limit.Distance:Bend);
    }
    auto Path=[&](double U) {
        const V Mid=FMath::Lerp(Mouth,Collar,U)+(Bow*(.24+.76*(1.-S.Peel))+Fold)*FMath::Sin(U*PI);
        if(!Routed) return Mid;
        if(SpanLength<1.) return FMath::Lerp(Mouth,Collar,U);
        const double D=FMath::Lerp(Trim,Finish,U);
        V Pressure=Sample(D);
        const double FromRoot=FMath::Max(.0,1.-U*SpanLength/FMath::Max(.014*SpanLength,FirstPin));
        const double FromTip=FMath::Max(.0,1.-(1.-U)*SpanLength/FMath::Max(.014*SpanLength,LastPin));
        Pressure+=RootCorrection*FromRoot+TipCorrection*FromTip;
        return Pressure;
    };
    double Boundary[Rays]{};
    V Centres[Rows];
    double Girth[Rows]{};
    double Envelope=0.;
    double DrawLength=0.;
    V LastPoint=Mouth;
    for(int i=0;i<Rows;i++) {
        const double U=FMath::Min(1.,i/48.);
        const double Cap=FMath::Max(0.,(i-48.)/10.);
        const V At=Path(U)+EndAxis*Pad*Cap;
        Centres[i]=At;
        if(ControlRun&&i<=48) {
            DrawLength+=V::Dist(At,LastPoint);
            LastPoint=At;
            if(i==48&&Routed&&S.Stuck&&Fraction>=.999)
                UE_LOG(LogTemp,Display,TEXT("Tendon muscle %d run %.2f chord %.2f load %.2f guides %d"),
                    Frame-48,DrawLength,V::Distance(Mouth,Collar),S.Tension,int(S.LastGuide>0));
        }
        const V Run=(Path(U+.01)-Path(U-.01)).GetSafeNormal(1.e-6,Along);
        const V Direction=FMath::Lerp(Run,EndAxis,FMath::SmoothStep(.82,1.,U)).GetSafeNormal(1.e-6,Run);
        Side=V::VectorPlaneProject(Side,Direction).GetSafeNormal(1.e-6,V::RightVector);
        const V Cross=Direction^Side;
        const double Reach=U*(Length-Pad)+Cap*Pad;
        const double RootMass=FMath::Exp(-Reach/(.38*R));
        const double Pulse=FMath::Exp(-FMath::Square((U-FMath::Fmod((Time-S.CastAt)*1.69,1.))/.12));
        const double Gather=FMath::Exp(-FMath::Square((U-.31)/.22))*Shortening;
        const double Belly=Size*(.62+.086*FMath::Sin(Reach*.037)+.17*Pulse+.45*Gather)+.28*R*RootMass;
        for(int j=0;j<Rays;j++) {
            const int k=i*Rays+j;
            const double A=j*(2.*PI/Rays);
            const double Twist=A+.0031*Reach;
            const double Cord=FMath::Pow(.5+.5*FMath::Cos(6.*Twist+.73*FMath::Sin(Twist*3.)),3.);
            const double Branch=FMath::Square(.5+.5*FMath::Cos(5.*A+.9*FMath::Sin(A*3.+.81)));
            const V Radial=Side*FMath::Cos(A)+Cross*FMath::Sin(A);
            double Width=Belly*(.91+.18*Cord+.1*FMath::Sin(3.*Twist));
            const double Knuckle=FMath::Sin(Cap*PI);
            Width+=Size*Knuckle*(.42+.21*Branch);
            Width*=1.-(1.-Flare)*FMath::SmoothStep(.65,1.,Cap);
            Width+=Flare*Spread*FMath::Pow(Cap,1.67)*(.53+.19*Branch+.12*Bulge);
            // Longitudinal bundles part near the pad and carry out
            // different lengths of skin under load.
            Width+=Size*Branch*FMath::Sin(U*PI)*(.34+.23*FMath::Sin(2.*Twist+U*8.));
            // The fan cannot extend across the edge of a broken beam.
            // Test the footprint against the original component and slot.
            if(i==48&&Flare>0.) {
                double Lo=0.,Hi=Spread+Size;
                for(int Pass=0;Pass<6;Pass++) {
                    const double ReachOut=.5*(Lo+Hi);
                    const V Rim=S.LastTip+Radial*ReachOut;
                    const auto Hit=Trace(Rim+S.TipNormal*4.,Rim-S.TipNormal*5.,0.,Player.Body);
                    if(!Hit.bStartPenetrating&&Hit.GetComponent()==Anchor&&Hit.Item==S.Instance&&
                       (Hit.ImpactNormal|S.TipNormal)>.54) Lo=ReachOut;
                    else Hi=ReachOut;
                }
                Boundary[j]=Lo;
            }
            if(Cap>0.) Width=FMath::Lerp(Width,FMath::Min(Width,Boundary[j]),
                Flare*FMath::SmoothStep(.0,1.,Cap));
            P[k]=At-Root+Radial*Width;
            Girth[i]=FMath::Max(Girth[i],Width);
            UV.Emplace(double(j)/Rays,Reach/(Size*5.));
            Grain.Emplace(Reach/(Size*8.),double(j)/Rays);
            Pattern.Emplace(251,241-31*Cord,226,223-114*Cord-55*Branch);
            if(Init&&i) {
                const int b=i*Rays+(j+1)%Rays;
                Edges.Append({k-Rays,k,b,b,b-Rays,k-Rays});
            }
        }
        // A rung can displace the outside of a ring into a nearby
        // post. Include the same one-radius reserve used by the
        // separating plane test, without inflating the actual contact.
        Envelope=FMath::Max(Envelope,2.*Girth[i]+FMath::PointDistToSegment(At,Mouth,Tip));
    }
    // The swept core carries tension. The fascicles beside it can
    // spread twice as wide, particularly while the pad flares.
    // Both rings of a strip must share a supporting plane. Pressing
    // the two rows onto different faces of a post let the triangles
    // connecting them pass directly through its corner.
    TendonStrip::FPlanes Backing[Rows];
    TArray<FOverlapResult> Surfaces;
    FCollisionQueryParams Query;
    Query.AddIgnoredComponent(Player.Body);
    if(Held) Query.AddIgnoredComponent(Held);
    World->OverlapMultiByChannel(Surfaces,(Mouth+Tip)*.5,FRotationMatrix::MakeFromZ(Along).ToQuat(),
        ECC_Visibility,FCollisionShape::MakeCapsule(Envelope,Length*.5+Envelope),Query);
    for(const auto& Hit:Surfaces) {
        auto* Piece=Hit.GetComponent();
        if(!Hit.bBlockingHit||!Piece||!Piece->IsPhysicsCollisionEnabled()) continue;
        auto* Rigid=Piece->GetBodyInstance(NAME_None,true,Hit.GetItemIndex());
        if(!Rigid) continue;
        TendonStrip::Bind(*Rigid,Piece,Hit.GetItemIndex(),S,Root,Centres,Girth,Backing);
    }
    // The next strip can touch another bar at the same ring. Retain
    // both constraints, including where the strand wraps a sharp edge.
    for(int i=0;i<Rows;++i) if(!Backing[i].IsEmpty()) {
        for(int j=0;j<Rays;++j) TendonStrip::Press(P[i*Rays+j],Backing[i]);
        if(ControlRun&&Backing[i].Num()>1) {
            double Residual=0.,Shift=0.;
            for(int j=0;j<Rays;++j) {
                const V& Vertex=P[i*Rays+j];
                Shift=FMath::Max(Shift,V::Dist(Vertex+Root,Centres[i])-Girth[i]);
                for(const auto& Face:Backing[i]) Residual=FMath::Max(Residual,Face.Height-(Vertex|Face.Axis));
            }
            if(Residual>.025||Shift>.25*Girth[i]) {
                UE_LOG(LogTemp,Display,TEXT("Tendon rail %d ring %d centre %s radius %.3f residual %.3f excess %.3f"),
                    Frame-48,i,*Centres[i].ToCompactString(),Girth[i],Residual,Shift);
                for(const auto& Face:Backing[i]) UE_LOG(LogTemp,Display,
                    TEXT("Tendon plane %d ring %d axis %s centre gap %.3f"),
                    Frame-48,i,*Face.Axis.ToCompactString(),((Centres[i]-Root)|Face.Axis)-Face.Height);
            }
        }
    }
    for(int i=0;i<Rows;i++) for(int j=0;j<Rays;j++) {
        const int k=i*Rays+j;
        const V Around=P[i*Rays+(j+1)%Rays]-P[i*Rays+(j+Rays-1)%Rays];
        const V Course=P[FMath::Min(Rows-1,i+1)*Rays+j]-P[FMath::Max(0,i-1)*Rays+j];
        N[k]=(Around^Course).GetSafeNormal(1.e-6,-EndAxis);
        Tangent[k]=FProcMeshTangent(Around.GetSafeNormal(1.e-6,Side),false);
    }
    if(Init) Sheet->CreateMeshSection(0,P,Edges,N,UV,Grain,{},{},Pattern,Tangent,false);
    else Sheet->UpdateMeshSection(0,P,N,UV,Grain,{},{},Pattern,Tangent);
}

