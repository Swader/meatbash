#include "Simulation.h"
#include "LimbMotion.h"
#include "BearingPatch.h"
#include "Async/ParallelFor.h"
#include "Chaos/Box.h"
#include "Chaos/Convex.h"
#include "Chaos/ImplicitObjectScaled.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "SupportAudit.h"
#include "Engine/OverlapResult.h"
#include "PhysicsEngine/BodySetup.h"
#include "Physics/Experimental/PhysScene_Chaos.h"

bool FCreature::FLimb::Seat(UPrimitiveComponent* Surface,int32 Slot,V Ankle,V Normal,V Axis)
{
    FTransform Basis;
    if(!AttachmentFrame(Surface,Slot,Basis)) {Anchor.Reset();return false;}
    Anchor=Surface;
    Instance=Slot;
    Local=Basis.InverseTransformPosition(Ankle);
    GroundNormal=Normal;
    LocalNormal=Basis.InverseTransformVectorNoScale(Normal);
    ToeAxis=V::VectorPlaneProject(Axis,Normal).GetSafeNormal();
    LocalAxis=Basis.InverseTransformVectorNoScale(ToeAxis);
    return true;
}

bool FCreature::FLimb::Follow(V& Ankle)
{
    FTransform Basis;
    if(!AttachmentFrame(Anchor.Get(),Instance,Basis)) {Anchor.Reset();return false;}
    GroundNormal=Basis.TransformVectorNoScale(LocalNormal);
    if(GroundNormal.Z<=.45) {Anchor.Reset();return false;}
    ToeAxis=Basis.TransformVectorNoScale(LocalAxis);
    Ankle=Basis.TransformPosition(Local);
    return true;
}

// Save the final sole correction, then follow that exact slot before
// using last frame's pressure. A retired slot cannot carry a reaction.
void FCreature::RefreshPlants(bool SaveSeat)
{
    for(int k=Plants.Num()-1;k>=0;--k) {
        auto& Foot=Plants[k];
        FTransform Basis;
        if(AttachmentFrame(Foot.Floor.Get(),Foot.Instance,Basis)) {
            if(SaveSeat||Foot.LocalNormal.IsZero()) {
                Foot.LocalPoint=Basis.InverseTransformPosition(Foot.Point);
                Foot.LocalNormal=Basis.InverseTransformVectorNoScale(Foot.Normal);
            } else {
                Foot.Point=Basis.TransformPosition(Foot.LocalPoint);
                Foot.Normal=Basis.TransformVectorNoScale(Foot.LocalNormal);
            }
            if(Foot.Normal.Z>.45) continue;
        }
        SupportMask&=~(1<<Foot.Index);
        if(LimbState.IsValidIndex(Foot.Index)) LimbState[Foot.Index].Anchor.Reset();
        if(Foot.Index>=6&&Foot.Index<10) Pads[Foot.Index-6].Support.Reset();
        Plants.RemoveAt(k,1,EAllowShrinking::No);
    }
}

// Reaction at one foot, divided by its share of the animal's mass.
// The ground can push but cannot pull a jumping creature back down.
double FCreature::Support(const FPlant& Foot,V Velocity,double* WetCompression) const
{
    if(WetCompression) *WetCompression=0.;
    const double R=Radius();
    const double Height=(Pos()-Foot.Point)|Up;
    double Length=R*(Form==2?1.39:Form==1?1.022:1.074);
    Length*=1.-.18*Load-.11*Spring;
    // A crawling foreleg can bear down from the elbow even with the
    // belly below the sill. Stop loading it when the palm reaches
    // shoulder height or when the edge turns into a vertical face.
    const double Fold=Foot.Index==6||Foot.Index==7?Squeeze:0.;
    const double Minimum=.28*R-Fold*.226*FreeRadius();
    if(Height<Minimum||Foot.Normal.Z<.45) return 0;
    auto* Floor=Foot.Floor.Get();
    if(!Floor) return 0;
    if(Floor->IsSimulatingPhysics()) Velocity-=Floor->GetPhysicsLinearVelocityAtPoint(Foot.Point);
    // Compression shortens the core, not the two bones. A planted
    // elbow or hock can still extend into a lower tread. Use only
    // the remaining travel along this face, never a rising limb.
    const int PadId=Foot.Index-6;
    if(Squeeze>0.f&&Height>Length&&Foot.LinkSpan>0.&&UsesPads()&&!Curl&&
       PadId>=0&&PadId<4&&!(Severed&(1<<PadId))&&(SupportMask&(1<<Foot.Index))&&
       Feet.IsValidIndex(Foot.Index)&&(Velocity|Foot.Normal)<=0.) {
        const auto& Hold=Pads[PadId];
        FTransform Tread;
        if(!Hold.StepTime&&Hold.Support.Get()==Floor&&Hold.Instance==Foot.Instance&&
           AttachmentFrame(Floor,Foot.Instance,Tread)) {
            const V Ankle=Tread.TransformPosition(Hold.Local);
            const V Chord=Pos()+Foot.HipOffset-Ankle;
            const double Down=Chord|Foot.Normal;
            const double Slack=Foot.LinkSpan*Foot.LinkSpan-Chord.SizeSquared();
            const double Patch=FMath::Square(.37*FreeRadius());
            if(Down>0.&&Slack>0.&&V::DistSquared(Ankle,Feet[Foot.Index])<=Patch&&
               V::DistSquared(Ankle,Foot.Point)<=Patch) {
                // Reach weight-bearing length at most. Do not add a
                // spring preload by extending past the measured tread.
                const double Lift=(FMath::Sqrt(Down*Down+Slack)-Down)*Foot.Normal.Z;
                Length+=FMath::Min3(Height-Length,Lift,FMath::Max(.0,FreeRadius()-R));
            }
        }
    }
    if(Height>Length+.37*R) {
        // A real tread can brake a descending leg before the core
        // reaches walking height. A probe alone cannot carry weight.
        if((Velocity|Foot.Normal)>=0.||Foot.Index<0||Foot.Index>=16||!(SupportMask&(1<<Foot.Index))) return 0;
        if(Form==2) {
            if(!LimbState.IsValidIndex(Foot.Index)) return 0;
            const auto& Leg=LimbState[Foot.Index];
            if(Leg.Anchor.Get()!=Floor||Leg.Instance!=Foot.Instance||V::DistSquared(Leg.Tip,Foot.Point)>FMath::Square(.37*R)||
               V::DistSquared(Leg.Hip,Leg.Tip)>FMath::Square(3.43*R)) return 0;
        } else {
            // The final sole fit retained this receiver. Use the actual
            // ankle reach, including its allowance for a rolling heel.
            const int Id=Foot.Index-6;
            if(!UsesPads()||Curl||Squeeze||Id<0||Id>=4||(Severed&(1<<Id))||!Feet.IsValidIndex(Foot.Index)) return 0;
            const auto& Heel=Pads[Id];
            const V Ankle=Feet[Foot.Index];
            if(Heel.Support.Get()!=Floor||Heel.Instance!=Foot.Instance||Heel.StepTime>0.f||
               V::DistSquared(Ankle,Foot.Point)>FMath::Square(.37*R)||Height>Previous.Z-Ankle.Z+.37*R) return 0;
        }
    }
    double Stroke=Length-Height;
    const double Damping=16.2*(Velocity|Foot.Normal);
    double Response=-Body->GetWorld()->GetGravityZ()+FPlant::Stiffness*Stroke-Damping;
    if(WetCompression&&Foot.LinkSpan>0.&&PadId>=0&&PadId<4&&(SupportMask&(1<<Foot.Index))) {
        const auto& Hold=Pads[PadId];
        if(!Hold.StepTime&&Hold.Support.Get()==Floor&&Hold.Instance==Foot.Instance) {
            // Water supports the animal at rest. A course above the
            // underside still shortens the seated leg, and a closing
            // tread still damps relative motion. Remove the preload
            // that an extended foot carries at belly height.
            const double Shortening=FMath::Min(R,Length)-Height;
            *WetCompression=FMath::Clamp(FPlant::Stiffness*Shortening-Damping,0.,FPlant::MaxResponse)*Foot.Normal.Z;
        }
    }
    return FMath::Clamp(Response,0.,FPlant::MaxResponse)*Foot.Normal.Z;
}

void FCreature::ResetImpact()
{
    Barb={};Puncture={};Pierce=false;Evaded=EEvasion::None;BluntDrive=V::ZeroVector;BluntStop={};StrikeRunIn=0.;
    Lean=LeanRate=ImpulseLeft=HipShift=HipRate=V::ZeroVector;
    GuardSpeedLeft=0.;
    WoundDelay=0.f;
    ContactLeft=Buckle=Preload=Curl=LandingLoad=0;
    Resistance=V::ZeroVector;
    PadSlip=0.;
    for(auto& Pad:Pads) Pad.Drift=Pad.DriftRate=Pad.WaterStroke=V::ZeroVector;
    BrakeBend=LandingBend=LandingRate=LandingSpring=PelvicYaw=PelvicSpeed=HeelMoment=HeelMomentRate=WristMoment=WristMomentRate=0.;
    LandingMoment=LandingMomentRate=0.;
    Deflection=DeflectionRate=0;
    Receiver=nullptr;
}

void FCreature::LoadImpact(V Change,double GuardSpeed)
{
    ImpulseLeft+=Change;
    GuardSpeedLeft+=GuardSpeed;
    ContactLeft=ImpactDuration;
    CatchStep(Change);
}

// The sphere receives the linear impulse once. The opposing hip and
// shoulder motion comes from the same angular impulse on push and catch.
V FCreature::TurnBody(V AngularChange)
{
    const V Tilt=AngularChange^Up;
    const V LocalTip(Tilt|Facing,Tilt|(Up^Facing),0.);
    LeanRate+=LocalTip*1.52;
    HipRate-=LocalTip*.63;
    PelvicSpeed+=AngularChange.Z;
    return LocalTip;
}

// A foot which hasn't touched down still carries the incoming speed.
// The part of that speed perpendicular to its leg drives the free arc.
double FCreature::SwingFeet(const FScan& Scan,V Carry,double Spin,float Seconds,bool Report)
{
    if(!UsesPads()||!Hide) return 0.;
    double Peak=0.;
    for(int i=0;i<4;i++) {
        auto& Pad=Pads[i];
        if(Pad.Support.IsValid()||(Severed&(1<<i))) continue;
        const V Foot=Feet[i+6];
        const V Hip=Hide->GetComponentTransform().TransformPosition(Scan.Hips[i]);
        const V Down=(Foot-Hip).GetSafeNormal();
        const V Slip=V::VectorPlaneProject(Carry+(Up^Flat(Foot-Previous))*Spin,Down);
        Pad.DriftRate+=Slip.GetClampedToMaxSize(15.*FreeRadius());
        Peak=FMath::Max(Peak,Slip.Size());
        if(Report) UE_LOG(LogTemp,Display,TEXT("Heel arc %.3f leg %d from %s swing %s"),Seconds,i,
            *(Foot-Hip).ToCompactString(),*Slip.ToCompactString());
    }
    return Peak;
}

void FCreature::CatchStep(V Change)
{
    // A lateral impulse has to be caught beyond the current pressure
    // centre. Release one pad on that side, leaving the other supports
    // in place. The normal step solver still has to find a landing.
    const V Travel=Flat(Change);
    if(!UsesPads()||Curl||Squeeze||Travel.Size2D()<1.25*Radius()) return;
    // A hard landing may pitch over a leading hand. A level shove
    // from behind already drives the normal forward stride.
    if((Travel|Facing)>0.&&Change.Z<=0.) return;
    PlaceCatch(Travel*.215,Change.Z>0.?-Body->GetWorld()->GetGravityZ():0.);
}

// The leading half of the stroke pays out flesh along the whole arm.
// When the tip finds no resistance, carry the displaced centre of mass
// over the supporting pads. The attack already advanced the core.
void FCreature::FollowThrough(double SpinInertia)
{
    if(!UsesPads()||Curl||Squeeze||Stun>0.f||Trapped||Connected||Grip.IsValid()||Charge>0.f) return;
    const double R=Radius();
    const double Span=R*(FullReach()-.65);
    const V Shift=Flat(Strike)*(.5*Span*StrikingFraction());
    if(Shift.IsNearlyZero()) return;
    V Ground=V::ZeroVector;
    int Count=0;
    for(int i=0;i<4;i++) if(Pads[i].Support.IsValid()&&!(Severed&(1<<i))) {
        Ground+=Feet[i+6];
        ++Count;
    }
    if(!Count) return;
    const V Lever=Pos()-Ground/Count;
    if(Lever.Z<=0.) return;
    // Angular momentum about the tread, including the longer arm's
    // moment of inertia. Mass cancels. No second linear impulse.
    const double Moment=SpinInertia*(FMath::Square(R)+StrikingFraction()*FMath::Square(Span)/3.)+Lever.SizeSquared();
    TurnBody((Lever^Shift)*(StrokeRate()/(.16*Moment)));
    PlaceCatch(Shift,-Body->GetWorld()->GetGravityZ());
}

void FCreature::PlaceCatch(V Shift,double Gravity)
{
    int Grounded=0,Leading=INDEX_NONE;
    double Best=0.;
    for(int i=0;i<4;i++)
        if(!(Severed&(1<<i))&&Pads[i].Support.IsValid()) ++Grounded;
    if(!Grounded) return;
    for(int i=0;i<4;i++) {
        const auto& Pad=Pads[i];
        if(!Pad.CatchShift.IsZero()) return;
        if(Severed&(1<<i)) continue;
        // A strike can arrive mid-stride. Divert the unloaded heel
        // towards the fall instead of taking away another support.
        const bool OnGround=Pad.Support.IsValid();
        if(OnGround&&Grounded<3) continue;
        const double Ahead=(Shift|(Feet[i+6]-Pos()))*(OnGround?1.:2.1);
        if(Ahead>Best) {Best=Ahead;Leading=i;}
    }
    if(Leading==INDEX_NONE) return;
    auto& Pad=Pads[Leading];
    FTransform TreadFrame;
    Pad.Release=AttachmentFrame(Pad.Support.Get(),Pad.Instance,TreadFrame)?
        TreadFrame.TransformPosition(Pad.Local):Feet[Leading+6];
    Pad.CatchShift=Shift.GetClampedToMaxSize(.63*Radius());
    Pad.StartStep(Leading,Gravity);
}

// Integrate a finite contact load. The area under the force curve is
// independent of display rate. It peaks as the compressed flesh springs back.
void FCreature::TransferImpact(float Dt)
{
    if(ContactLeft<=0) return;
    float Remaining=FMath::Max(0.f,ContactLeft-Dt);
    auto Tail=[](float Rest){return FMath::SmoothStep(0.f,ImpactDuration,Rest);};
    const double Share=1.-Tail(Remaining)/Tail(ContactLeft);
    V Delta=ImpulseLeft*Share;
    if(GuardSpeedLeft>0.) {
        // A broken panel can be gone before the first transfer. Carry
        // the strain through the same contact steps as the body impulse.
        const double Delivered=GuardSpeedLeft*Share;
        if(Delivered>0.) Tissue.Strike(V(.91,0,1.12),V::ForwardVector,Delivered);
        GuardSpeedLeft-=Delivered;
    }
    Body->AddImpulse(Delta,NAME_None,true);
    // Feed the impulse into the same damped pelvis that balances
    // over the support polygon. The hip keeps yielding after the
    // last part of the impulse has passed through the shoulder.
    if(UsesPads()&&!Curl&&!Squeeze) {
        const double Arrest=FMath::Max(0.,-(Delta|Facing));
        HipRate.X=FMath::Max(-15.,HipRate.X-1.09*Arrest/FreeRadius());
    }
    ImpulseLeft-=Delta;
    ContactLeft=Remaining;
}

// The mantle tips toward the unsupported side. Integrate the moment of
// the actual foot loads, so crawling over a ledge also changes balance.
V FCreature::MissingSupport() const
{
    V Side=V::ZeroVector;
    if(!UsesPads()) {
        for(int i=0;i<6;i++) if(TendonCuts&(1<<i)) {
            const double A=i*PI/3+PI/6;
            Side+=V(FMath::Cos(A),FMath::Sin(A),0.);
        }
        return Dir(Side);
    }
    for(int i=0;i<4;i++) if(Severed&(1<<i))
        Side+=V(i<2?1.:-1.,i%2?1.:-1.,0.);
    return Dir(Side);
}

void FCreature::Balance(float Dt)
{
    V Centre=V::ZeroVector;
    double Total=0.,Delivered=0.;
    const double PadMass=UsesPads()&&!Plants.IsEmpty()?Body->GetMass()/Plants.Num():0.;
    const V Speed=Body->GetPhysicsLinearVelocity();
    double RearLoad=0.,RearMoment=0.,RunningMoment=0.;
    const double Wade=FMath::Clamp(double(Wading),0.,1.);
    V WaterCentre=V::ZeroVector;
    double AppliedWeight=0.,PassiveWeight=0.,RearTorque=0.,FrontTorque=0.,RearTwist=0.;
    const bool Stilt=Form==2&&LimbState.Num()==6;
    double Paid[6]{};
    for(const auto& Leg:Plants) {
        const double Requested=Support(Leg,Speed)*PlantShare(Leg.Index);
        double Weight=Requested;
        // A loose tread can give way under a single heel. Use the
        // reaction Move actually paid, including any backing from
        // wheels. Keep the requested load in the moment denominator
        // so a shard alone cannot steer the pelvis like a fixed floor.
        auto* Deck=Leg.Floor.Get();
        if(Requested>0.&&PadMass>0.&&Deck&&Deck->IsSimulatingPhysics()&&Deck->GetMass()<PadMass)
            Weight=FMath::Min(Requested,Leg.NormalForce/PadMass);
        if(Wade>0.||UsesPads()||Stilt) {
            const double Upward=Leg.NormalForce*FMath::Max(.0,Leg.Normal.Z);
            if(Stilt&&LimbState.IsValidIndex(Leg.Index)) Paid[Leg.Index]+=Upward;
            const V Moment=(Leg.Point-Pos())*Upward;
            WaterCentre+=Moment;
            AppliedWeight+=Upward;
            if(LandingSpring>0.&&LandingLoad<=0.f&&PadMass>0.)
                PassiveWeight+=FMath::Min(Upward,Weight*PadMass*FMath::Max(.0,Leg.Normal.Z));
            if(Leg.Index>=8) {
                RearTorque+=Moment|(Up^Facing);
                // The sole turns with the support until its print slips.
                // Only a rear pad still carrying weight can wind the hips.
                if(UsesPads()&&Leg.Index<=9&&Deck&&Pads[Leg.Index-6].Support.Get()==Deck)
                    RearTwist+=Upward*Pads[Leg.Index-6].StanceTwist;
            }
            else if(Leg.Index>=6) FrontTorque+=Moment|(Up^Facing);
        }
        if(Leg.Index>=8) {
            RearLoad+=Requested;
            const double Bank=(Leg.Point-Pos())|(Up^Facing);
            RearMoment+=Weight*Bank;
            if(UsesPads()&&Leg.Index<=9&&Deck&&Leg.Normal.Z>.45)
                RunningMoment+=Pads[Leg.Index-6].StanceBend*Bank;
        }
        Centre+=(Leg.Point-Pos())*Weight;
        Total+=Requested;
        Delivered+=Weight;
    }
    // With no tread reaction, the shoulder must brake the pelvis
    // through the spine. A planted leg arrests that rotation sooner.
    const double GravityLoad=-Body->GetWorld()->GetGravityZ();
    double Bearing=FMath::SmoothStep(.0,GravityLoad,Delivered);
    V Offset=Total>1.?-Flat(Centre)/(Total*Radius()):V::ZeroVector;
    double Across=RearLoad>1.?RearMoment/(RearLoad*Radius()):0.;
    const double FullWeight=FMath::Max(1.,GravityLoad*Body->GetMass());
    // At the bottom of a catch the core may already have stopped.
    // Convert the excess reaction still borne by the pads to the
    // corresponding spring travel. Share the existing stroke with the
    // impact and braking responses, without recording another landing.
    // A spring can stay compressed after the arrest pulse ends. Only
    // the still loaded part of that stroke survives. An ordinary step
    // or a powered extension cannot start a second arrest.
    const double BearingWeight=LandingLoad>0.f?AppliedWeight:PassiveWeight;
    if(UsesPads()&&!Preload&&!Curl&&!Squeeze&&BearingWeight>FullWeight) {
        const double FullStroke=Body->GetMass()*FPlant::Stiffness*FreeRadius()*PadSettle;
        LandingSpring=FMath::Min(LandingLoad>0.f?1.:LandingSpring,(BearingWeight-FullWeight)/FMath::Max(1.,FullStroke));
    } else LandingSpring=0.;
    // A landing impulse starts the legs moving. It cannot change
    // their stroke in one frame. Integrate a critically damped brace
    // in closed form so a long display frame cannot invert the back.
    const double Brace=FMath::Max3(LandingSpring,BrakeBend,.96*FMath::SmoothStep(.0,.37,double(LandingLoad)));
    const double Error=LandingBend-Brace;
    // The leg accepts weight quickly. Lifting the torso back over
    // the planted foot takes a longer extension stroke.
    const double Frequency=Brace>=LandingBend?25.:PadRecovery;
    const double Rate=LandingRate+Frequency*Error;
    const double Decay=FMath::Exp(-Frequency*Dt);
    LandingBend=Brace+(Error+Rate*Dt)*Decay;
    LandingRate=(LandingRate-Frequency*Rate*Dt)*Decay;
    if(Stilt) {
        // The common landing bend already lowers all six sockets.
        // A late leg keeps the unused part of that stroke until it
        // takes weight. It cannot lift past the unbraced position.
        const double MassKg=FMath::Max(UE_SMALL_NUMBER,double(Body->GetMass()));
        constexpr double SocketTravel=.37;
        const double SharedStroke=SocketTravel*FMath::Clamp(LandingBend,0.,1.);
        for(int i=0;i<6;++i) {
            const double Extra=(6.*Paid[i]-AppliedWeight)/MassKg;
            const double Stroke=FMath::Clamp(Extra,-FPlant::MaxResponse,FPlant::MaxResponse)/(FPlant::Stiffness*Radius());
            const double Travel=FMath::Clamp(Stroke,-SharedStroke,SocketTravel);
            auto& Leg=LimbState[i];
            Leg.SeatBend=FMath::Max(-SharedStroke,FLimb::Response(Leg.SeatBend,Travel,Dt));
        }
    }
    const double ScaleArm=FMath::Max(FullWeight,AppliedWeight)*Radius();
    // The stilt sockets and the back must take the same load. A light
    // roof can yield under a fully compressed leg, and a rebound can
    // unload the spring before the back has felt the arrest.
    if(Stilt) Offset=-Flat(WaterCentre)/ScaleArm;
    if(Wade>0.) {
        // The last planted toe cannot steer a floating torso as if it
        // still bore the whole animal. Its recorded force already includes
        // buoyancy, load transfer and the purchase on a moving tread.
        Offset=FMath::Lerp(Offset,-Flat(WaterCentre)/ScaleArm,Wade);
        Across=FMath::Lerp(Across,RearTorque/ScaleArm,Wade);
        Bearing=FMath::Lerp(Bearing,FMath::SmoothStep(.0,FullWeight,AppliedWeight),Wade);
    }
    const double Torsion=4.75+5.25*Bearing;
    // The full weight sets the spring scale. An unloaded print cannot
    // keep twisting the hips after toe-off, even on a rotating slab.
    const double RestYaw=RearTwist*BearingShare()/FMath::Max(FullWeight,AppliedWeight);
    const double TwistError=PelvicYaw-RestYaw;
    const double Drift=PelvicSpeed+Torsion*TwistError;
    const double Settle=FMath::Exp(-Dt*Torsion);
    PelvicYaw=FMath::Clamp(RestYaw+(TwistError+Dt*Drift)*Settle,-.61,.61);
    PelvicSpeed=(PelvicSpeed-Torsion*Drift*Dt)*Settle;
    V Target=V(Offset|Facing,Offset|(Up^Facing),0).GetClampedToMaxSize(.88);
    // The upper body tips into the missing support. The pelvis moves
    // the other way, towards the pressure centre of the feet that are
    // actually carrying it. A fast running step has less time to settle.
    // The stilt back already tips under the moment of the paid
    // reactions. Carry the hips over those same feet as the sockets
    // compress. The landing spring gives that travel back on extension.
    const double LandingShare=Stilt&&!Preload?FMath::Clamp(LandingBend,0.,1.):0.;
    V BalancePoint=!Curl&&!Squeeze?
        V(-Target.X*.129,-Target.Y*.28,0.)*(InjuredStance()?1.14:1.)*(UsesPads()?1.:LandingShare):V::ZeroVector;
    if((Across!=0.||RunningMoment!=0.)&&!Curl&&!Squeeze) {
        // A diagonal can balance the whole animal yet put all rear
        // weight on one heel. Carry the hock's measured compression
        // up to the pelvis. Share the existing travel with the brace
        // instead of adding a second shift during a collision.
        const double Press=FMath::SmoothStep(.24,.63,Resistance.Size());
        const double Running=FMath::Clamp(RunningMoment/(.5*Radius()),-.83,.83)*(1.-Wade);
        const double Bank=FMath::Lerp(Running,FMath::Clamp(Across,-.83,.83),Press);
        BalancePoint.Y+=Bank*.357;
        BalancePoint.Z-=FMath::Abs(Bank)*.116;
    }
    const V Displacement=HipShift-BalancePoint;
    const double FreeTurn=(1.-Bearing)*FMath::SmoothStep(.06,.32,FMath::Abs(PelvicYaw)+.04*FMath::Abs(PelvicSpeed));
    const double HipFrequency=13.7-5.3*FMath::Max(FreeTurn,FMath::SmoothStep(.021,.167,
        FMath::Max(0.,-Displacement.Z)));
    const V Velocity=HipRate+Displacement*HipFrequency;
    const double Factor=FMath::Exp(-HipFrequency*Dt);
    // Each end of the spine rolls under the vertical reaction paid
    // by its own pair. A loose foothold can carry very little of it.
    // The diagonal can already carry weight while the other feet
    // unfold. BearingShare limits rotation to the exposed sockets.
    // A deliberate roll retracts the pads beyond the birth fold.
    const bool BearingPads=UsesPads()&&!Squeeze&&!Preload&&Curl<=HatchFold&&Curl<1.f;
    auto TakeLoad=[&](double Torque,double& Angle,double& AngularSpeed) {
        const double Goal=BearingPads?
            FMath::Clamp(Torque/(.5*ScaleArm),-1.,1.):0.;
        const double Lag=Angle-Goal;
        const double Motion=AngularSpeed+Lag*HipFrequency;
        Angle=Goal+(Lag+Motion*Dt)*Factor;
        AngularSpeed=(AngularSpeed-Motion*(HipFrequency*Dt))*Factor;
    };
    TakeLoad(RearTorque,HeelMoment,HeelMomentRate);
    TakeLoad(FrontTorque,WristMoment,WristMomentRate);
    // During impact the reaction through the first feet also pitches
    // the spine. The same moment arm covers fore, rear and diagonal
    // catches. As the legs extend the unloaded spring settles to level.
    const double Arrest=Curl?0.:FMath::Max(LandingSpring,FMath::SmoothStep(.0,.32,double(LandingLoad)));
    TakeLoad((WaterCentre|Facing)*Arrest,LandingMoment,LandingMomentRate);
    HipShift=BalancePoint+(Displacement+Velocity*Dt)*Factor;
    HipRate=(HipRate-Velocity*(HipFrequency*Dt))*Factor;
    if(InjuredStance()) {
        // The freshly unloaded corner drops before a surviving pad
        // catches the mantle. A shorter step remains after recovery.
        const V Loss=MissingSupport();
        const double Lunge=.5+.5*FMath::Cos(Phase*2.35+Loss.X*Loss.Y*PI*.5);
        const double SpeedRatio=FMath::Min(1.,Speed.Size2D()/350.);
        // No roll moment from a missing heel until another pad takes
        // weight. Ramp the imbalance up on the first supporting step.
        Target=Target*.66+Loss*((.28+Lunge*.39*SpeedRatio+Buckle*.64)*Bearing);
    } else Target*=.54;
    // Without a tread reaction the shoulder and pelvis can only
    // counter-rotate one another. Restore the strong righting moment
    // in proportion to the weight that the limbs actually take.
    const double Righting=UsesPads()&&!Curl&&!Squeeze?FMath::Lerp(.31,1.,Bearing):1.;
    for(float Left=Dt;Left>0;Left-=.01f) {
        double Step=FMath::Min(Left,.01f);
        // Surface compression acts immediately. The deeper load takes
        // time to pass through the mantle into the surviving supports.
        DeflectionRate+=((Load-Deflection)*181.-DeflectionRate*17.4)*Step;
        Deflection=FMath::Clamp(Deflection+DeflectionRate*Step,0.,1.);
        LeanRate+=((Target-Lean)*(57.*Righting)-LeanRate*8.7)*(Step*Righting);
        Lean=(Lean+LeanRate*Step).GetClampedToMaxSize(1.05);
    }
}

void FStreet::FReceiverPose::ReadLocked(FBodyInstance& Body,int Current,const FCoachwork* Car)
{
    Continuous=false;
    ShaftPaid=0;
    const auto* Setup=Body.GetBodySetup();
    if(!Setup||!Body.IsValidBodyInstance()) {Step=INDEX_NONE;return;}
    // Bound the entire axle stroke. A moving wheel is not a panel recook.
    const FBox Bounds=Car&&Car->ContactRange.IsValid?Car->ContactRange:
        FPhysicsInterface::GetBoundsLocal_AssumesLocked(Body.GetPhysicsActor());
    // A replacement convex is not the previous shape carried through
    // space. Keep discrete contact until that geometry has two poses.
    Continuous=Step>=0&&Step+1==Current&&Geometry==Setup->BodySetupGuid&&
        Bounds.IsValid&&Local.IsValid&&Local.Min.Equals(Bounds.Min,1.e-5)&&Local.Max.Equals(Bounds.Max,1.e-5);
    Start=End;
    End=Body.GetUnrealWorldTransform_AssumesLocked();
    End.SetScale3D(V::OneVector);
    Geometry=Setup->BodySetupGuid;
    Local=Bounds;
    Step=Current;
}

bool FStreet::InspectLimbTravel()
{
    static const bool Enabled=FParse::Param(FCommandLine::Get(),TEXT("StreetLimbSweep"));
    return Enabled;
}

// A fracture replaces the old contact surfaces. Start each new hull at
// its own release pose before Chaos advances the first frame of motion.
void FStreet::CaptureRelease(TConstArrayView<UPrimitiveComponent*> Pieces)
{
    if(Frame<=0||Pieces.IsEmpty()) return;
    FPhysicsCommand::ExecuteRead(World->GetPhysicsScene(),[&]() {
        for(auto* Piece:Pieces) if(Piece&&Piece->IsRegistered())
            RigidReceivers.FindChecked(Piece).ReadLocked(Piece->BodyInstance,Frame-1);
    });
}

void FStreet::ReadReceivers()
{
    MovingWires.Reset();
    // A loose prop can sweep through a folded wing as well as a leg.
    // Read each receiver once for all forms and all contact queries.
    for(auto It=RigidReceivers.CreateIterator();It;++It)
        if(!It.Key().IsValid()) It.RemoveCurrent();
    if(RigidReceivers.IsEmpty()) return;
    FPhysicsCommand::ExecuteRead(World->GetPhysicsScene(),[&]() {
        auto CapturePose=[&](UPrimitiveComponent* Surface,FReceiverPose& Receiver) {
            if(!Surface||!Surface->IsRegistered()||!Surface->IsPhysicsCollisionEnabled()||
               Surface->GetCollisionResponseToChannel(ECC_Visibility)!=ECR_Block||
               !Surface->BodyInstance.IsInstanceSimulatingPhysics()) return;
            Receiver.ReadLocked(Surface->BodyInstance,Frame,Coachwork.Find(Surface));
            if(Receiver.Cable&&Receiver.Continuous) MovingWires.Add(Surface);
        };
        for(auto& Pair:RigidReceivers) CapturePose(Pair.Key.Get(),Pair.Value);
    });
}

namespace {
// Visible at neither endpoint is still a possible collision. Merge the
// swept slots with the normal scene query once per strip query. Identify
// receivers by instance as many adjacent spans share one component.
struct FLimbReceivers {
    struct FMoving {
        UPrimitiveComponent* Surface;
        int Slot;
        FLimbMotion Motion;
        FBox Box{ForceInit};
    };
    TArray<FMoving> Moving;
    const FStreet* Source=nullptr;
    mutable FBox Window{ForceInit};
    mutable TArray<FMoving> Rigid;
    struct FHit {
        UPrimitiveComponent* Surface;
        int Slot;
        const FLimbMotion* Motion;
        bool StaticPost() const {
            return !Motion&&RoundPost(Surface);
        }
    };
    using FHits=TArray<FHit,TInlineAllocator<16>>;

    template<class Visitor>
    void Visit(const FHit& Receiver,FBodyInstance& Body,Visitor&& Callback) const {
        const auto* Car=Source&&Receiver.Motion?Source->Coachwork.Find(Receiver.Surface):nullptr;
        VisitContactShapes(Body,[&](const auto& Hull,const FTransform& Frame,const FBox& Box,const auto& Shape) {
            if(const double Travel=Car?TyreStep(Body,*Car,Shape):0.) {
                auto Axle=*Receiver.Motion;
                Axle.Start.AddToTranslation(Axle.Start.TransformVector(Up*Travel));
                Callback(Hull,Frame,Box,&Axle);
                return;
            }
            Callback(Hull,Frame,Box,Receiver.Motion);
        });
    }

    // Repeated grip and toe solves usually query inside the same area.
    // Never use the initial reach as a limit. Any larger query, including
    // the final replay faces, refills the list from all dynamic bodies.
    void Expand(const FCreature& G,const FBox& Required) const {
        if(!Source||(Window.IsValid&&Window.IsInsideOrOn(Required))) return;
        Window+=Required;
        Window=Window.ExpandBy(G.ShaftRadius());
        Rigid.Reset();
        for(const auto& Pair:Source->RigidReceivers) {
            const auto& Pose=Pair.Value;
            if(!Pose.Continuous||Pose.Step!=Source->Frame) continue;
            // Rigid bodies already include their full Chaos scale. A
            // local corner of radius r cannot leave the pivot box by
            // more than r. Include even the maximum chord allowance
            // of Swept(), using the longest possible half-turn.
            const V A=Pose.Start.GetLocation(),B=Pose.End.GetLocation();
            const double R=Pose.Local.Min.GetAbs().ComponentMax(Pose.Local.Max.GetAbs()).Size();
            const FBox Path(A.ComponentMin(B),A.ComponentMax(B));
            if(!Window.Intersect(Path.ExpandBy((1.+.125*UE_DOUBLE_PI*UE_DOUBLE_PI)*R+.001))) continue;
            auto* Surface=Pair.Key.Get();
            if(!Surface||Surface==G.Body) continue;
            const FLimbMotion Travel(Pose.Start,Pose.End);
            const FBox Box=Travel.Swept(Pose.Local);
            if(Window.Intersect(Box)) Rigid.Add({Surface,INDEX_NONE,Travel,Box});
        }
    }

    void Capture(const FStreet& Street,const FCreature& G,V PriorRoot) {
        Source=&Street;
        const bool Audit=&G==&Street.Player;
        FBox Reach=G.Hide->Bounds.GetBox();
        for(int i=0;i<2;++i) if(const auto* Section=G.Legs->GetProcMeshSection(i))
            if(Section->SectionLocalBox.IsValid) Reach+=Section->SectionLocalBox.ShiftBy(PriorRoot);
        Expand(G,Reach);
        if(Street.SignalStep!=Street.Frame) return;
        for(const auto& Pair:Street.SignalPrior) {
            if(!Street.SignalParts.Contains(Pair.Key)) continue; // detached this step
            auto* Surface=Pair.Key.Key;
            const int Slot=Pair.Key.Value;
            FTransform Current;
            if(AttachmentFrame(Surface,Slot,Current)) {
                if(auto* Body=Surface->GetBodyInstance(NAME_None,true,Slot)) {
                    FMoving Receiver{Surface,Slot,FLimbMotion(Pair.Value,Current)};
                    VisitContactHulls(*Body,[&](const auto&,const FTransform& Basis,const FBox& Bounds) {
                        Receiver.Motion.End=Basis;
                        Receiver.Box+=Receiver.Motion.Swept(Bounds);
                    });
                    if(Receiver.Box.IsValid) {
                        Moving.Add(MoveTemp(Receiver));
                        continue;
                    }
                }
            }
            if(Audit) UE_LOG(LogTemp,Error,TEXT("Limb receiver %d missing moving hull %s slot %d"),
                Street.Frame-48,*GetNameSafe(Surface),Slot);
        }
    }

    void Query(const FCreature& G,V Center,V Extent,FHits& Hits) const {
        TArray<FOverlapResult> Surfaces;
        FCollisionQueryParams Params;
        Params.AddIgnoredComponent(G.Body);
        G.Body->GetWorld()->OverlapMultiByChannel(Surfaces,Center,FQuat::Identity,
            ECC_Visibility,FCollisionShape::MakeBox(Extent),Params);
        for(const auto& Hit:Surfaces) {
            auto* Object=Hit.GetComponent();
            if(Hit.bBlockingHit&&Object&&Object->IsPhysicsCollisionEnabled())
                Hits.Add({Object,Hit.GetItemIndex(),nullptr});
        }
        const FBox Region(Center-Extent,Center+Extent);
        Expand(G,Region);
        const TArray<FMoving>* Lists[]={&Rigid,&Moving};
        for(const auto* List:Lists) for(const auto& Receiver:*List) {
            if(!Region.Intersect(Receiver.Box)) continue;
            auto* Existing=Hits.FindByPredicate([&](const FHit& H){
                return H.Surface==Receiver.Surface&&(Receiver.Slot==INDEX_NONE||H.Slot==Receiver.Slot);
            });
            if(Existing) Existing->Motion=&Receiver.Motion;
            else Hits.Add({Receiver.Surface,Receiver.Slot,&Receiver.Motion});
        }
    }
};

// Exposed extensor bands bridge the joint. The terminal pads split into
// three independently curved toes and spread when the foot bears weight.
struct FFootDetails {
    FLimbReceivers Receivers;
    TArray<V> P,N;
    TArray<FVector2D> UV;
    TArray<FProcMeshTangent> T;
    TArray<int32> Edges;
    struct FBand {int Start,Steps,Sides;};
    TArray<FBand,TInlineAllocator<5>> Bands;
    // The leg mesh still holds the last published pose until all
    // six feet are complete. Its vertices are relative to that root.
    const FProcMeshSection* Prior[2]={};
    V Delta=V::ZeroVector;

    // The muscle and tendon buffers grow as we add legs. Retain
    // offsets into the finished skin, never pointers across a resize.
    struct FFold {
        FBox Box;
        int Start,Pitch;
        bool Tendon;
    };
    struct FNeighbour {
        FBox Box{ForceInit};
        int Begin,End;
    };
    TArray<FNeighbour,TInlineAllocator<6>> Neighbours;
    TArray<FFold> Folds;

    template<typename Visit>
    void FreeSkin(const TArray<V>& Muscle,int Sides,Visit Each) const {
        // The socket shares its rim with the torso. Start where the
        // skin has left the shoulder, including the exposed extensors.
        constexpr int Steps=FCreature::LegRows-1;
        const int Base=Muscle.Num()-(Steps+1)*Sides;
        for(int j=0;j<Steps;++j) if(double(j)/Steps>=.28)
            Each(Base+j*Sides,Sides,false);
        for(int n=0;n<Bands.Num();++n) {
            const auto& B=Bands[n];
            for(int j=0;j<B.Steps;++j)
                Each(B.Start+j*B.Sides,B.Sides,true);
        }
    }

    void Keep(const TArray<V>& Muscle,int Sides) {
        auto& Leg=Neighbours.AddDefaulted_GetRef();
        Leg.Begin=Folds.Num();
        FreeSkin(Muscle,Sides,[&](int Start,int Pitch,bool Tendon) {
            const FBox Box((Tendon?P:Muscle).GetData()+Start,2*Pitch);
            Leg.Box+=Box;
            Folds.Add({Box,Start,Pitch,Tendon});
        });
        Leg.End=Folds.Num();
    }

    // The joint solver leaves room for the nominal bone and muscle.
    // The loaded calf and heel can still bulge into a neighbour. Press
    // only the facing skin against the actual two rings on that limb.
    // The environment solve follows this step and has final priority.
    void PressAgainstLegs(TArray<V>& Muscle,int Sides,double& Movement) {
        if(Neighbours.IsEmpty()) return;
        auto Centre=[](const V* Ring,int Pitch) {
            V Sum=V::ZeroVector;
            for(int k=0;k<Pitch;++k) Sum+=Ring[k];
            return Sum/double(Pitch);
        };
        FreeSkin(Muscle,Sides,[&](int Start,int Pitch,bool Tendon) {
            V* Ring=(Tendon?P:Muscle).GetData()+Start;
            const FBox Span(Ring,2*Pitch);
            for(const auto& Leg:Neighbours) {
                if(!Span.Intersect(Leg.Box)) continue;
                for(int b=Leg.Begin;b<Leg.End;++b) {
                    const auto& Fold=Folds[b];
                    if(!Span.Intersect(Fold.Box)) continue;
                    const V* Other=(Fold.Tendon?P:Muscle).GetData()+Fold.Start;
                    V Here,There;
                    FMath::SegmentDistToSegmentSafe(Centre(Ring,Pitch),Centre(Ring+Pitch,Pitch),
                        Centre(Other,Fold.Pitch),Centre(Other+Fold.Pitch,Fold.Pitch),Here,There);
                    const V Axis=(Here-There).GetSafeNormal();
                    if(Axis.IsZero()) continue;
                    double Limit=-DBL_MAX;
                    for(int k=0;k<2*Fold.Pitch;++k)
                        Limit=FMath::Max(Limit,Other[k]|Axis);
                    for(int k=0;k<2*Pitch;++k) {
                        const double Push=Limit+.08-(Ring[k]|Axis);
                        if(Push<=0.) continue;
                        Movement=FMath::Max(Movement,Push);
                        Ring[k]+=Axis*Push;
                    }
                }
            }
        });
    }

    template<typename Path,typename Width>
    void Band(Path At,Width Size,int Steps,V Side,V SoleUp,double Floor,bool New) {
        constexpr int Sides=8;
        const int Base=P.Num();
        Bands.Add({Base,Steps,Sides});
        for(int j=0;j<=Steps;j++) {
            const double U=double(j)/Steps;
            const V Centre=At(U);
            const V Axis=(At(U+.005)-At(U-.005)).GetSafeNormal(1.e-6,Up);
            Side=V::VectorPlaneProject(Side,Axis).GetSafeNormal(1.e-6,V::RightVector);
            const V Across=Axis^Side;
            for(int k=0;k<Sides;k++) {
                const double A=k*2.*PI/Sides;
                const V Normal=Side*FMath::Sin(A)+Across*FMath::Cos(A);
                V Point=Centre+Normal*Size(U);
                Point+=SoleUp*FMath::Max(.0,Floor-(Point|SoleUp));
                P.Add(Point);N.Add(Normal);UV.Emplace(double(k)/Sides,2.*U);
                T.Emplace(Normal^Axis,false);
                if(New&&j) {
                    const int a=Base+(j-1)*Sides+k,b=Base+(j-1)*Sides+(k+1)%Sides;
                    Edges.Append({a,a+Sides,b,b,a+Sides,b+Sides});
                }
            }
        }
    }

    void Foot(const FCreature& G,int i,V Radial,V SoleUp,double Angle,bool Gripping,bool New) {
        Bands.Reset();
        const auto& Leg=G.LimbState[i];
        const bool Stump=G.TendonCuts&(1<<i);
        const double R=G.Radius(),Width=G.ShaftRadius();
        const V Forward=(Leg.Anchor.IsValid()||Gripping)?Radial.RotateAngleAxis(-FMath::RadiansToDegrees(Angle),SoleUp):
            V::VectorPlaneProject(G.Facing,SoleUp).GetSafeNormal(1.e-6,Radial);
        const V Side=SoleUp^Radial;
        const V Root=G.Pos();
        const V Tip=Leg.Tip-Root;
        const double Press=Leg.Anchor.IsValid()||Gripping?FMath::Clamp(.23+.71*Leg.Reaction,.23,1.):0.;
        const double Floor=Press>0?(Tip|SoleUp)-R*.063:-DBL_MAX;
        auto Draw=[&](V Point){
            return G.Enveloped>0?FMath::Lerp(Point,G.DrawTo-Root,double(G.Enveloped)):Point;
        };
        for(int s:{-1,0,1}) {
            const V Along=(Radial+Forward*.23+Side*(s*(.33+.36*Press))).GetSafeNormal();
            const double Length=R*(Stump?.057:.22+.124*Press+.043*FMath::Sin(3.*i+s));
            Band([&](double U) {
                const V Heel=Leg.At(.895)-Root;
                V Toe=Tip+Along*(Length*U);
                Toe+=SoleUp*R*((.105-.157*Press)*FMath::Sin(U*PI)-.061*U-(1.-Press)*.103*U*U);
                return Draw(FMath::Lerp(Heel,Toe,FMath::SmoothStep(.0,.68,U)));
            },[&](double U) {
                return Width*(Stump?.092:.36+.19*Press)*(.41+.76*FMath::Sin(2.94*U))*(1.-U*U*.91);
            },9,Side,SoleUp,Floor,New);
        }
    }

    // A rail can run between adjacent rings without touching a single
    // vertex. Keep both rings of a strip on one supporting plane of
    // each convex shape. This includes the web of each spreading toe.
    bool Resolve(const FCreature& G,V Root,TArray<V>& Muscle,int Sides,double& Movement,V Hook,bool Peeling,bool Finish=false) {
        struct FStrip {
            V* First;
            int Count;
            FBox Bounds;
            int Pitch;
            const FProcMeshVertex* Before=nullptr;
            FBox Motion{ForceInit};
        };
        TArray<FStrip,TInlineAllocator<100>> Strips;
        FBox Reach(ForceInit);
        auto Strip=[&](V* First,int Steps,int Pitch,bool Socket) {
            FBox Last(First,Pitch);
            Reach+=Last;
            for(int j=1;j<=Steps;++j) {
                V* Ring=First+j*Pitch;
                const FBox Next(Ring,Pitch);
                // The insertion itself belongs to the mantle. Keep
                // its shared vertices welded through compression.
                const int Count=Socket&&j==1?Pitch:2*Pitch;
                Strips.Add({Ring+Pitch-Count,Count,Last+Next,Pitch});
                Reach+=Next;
                Last=Next;
            }
        };
        Strip(Muscle.GetData()+Muscle.Num()-FCreature::LegRows*Sides,FCreature::LegRows-1,Sides,true);
        const int FirstToe=Strips.Num();
        for(int n=0;n<Bands.Num();++n) {
            const auto& Cord=Bands[n];
            if(Peeling||Prior[1]) {
                // Each toe curls back as one digit. Keeping
                // the whole toe on the approach side stops a trapped
                // fold from travelling one ring at a time to the tip.
                V* Start=P.GetData()+Cord.Start;
                const int Count=(Cord.Steps+1)*Cord.Sides;
                const FBox Toe(Start,Count);
                Strips.Add({Start,Count,Toe,Cord.Sides});
                Reach+=Toe;
            } else Strip(P.GetData()+Cord.Start,Cord.Steps,Cord.Sides,false);
        }
        if(Prior[0]&&Prior[1]) for(int k=1;k<Strips.Num();++k) {
            // The first ring shares the socket's fixed boundary.
            // Every other patch is free to slide as a unit.
            auto& StripRun=Strips[k];
            const bool Detail=k>=FCreature::LegRows-1;
            const auto& Buffer=Prior[Detail]->ProcVertexBuffer;
            const int Base=StripRun.First-(Detail?P:Muscle).GetData();
            if(Base+StripRun.Count>Buffer.Num()) continue;
            StripRun.Before=Buffer.GetData()+Base;
            StripRun.Motion=StripRun.Bounds;
            for(int j=0;j<StripRun.Count;++j) StripRun.Motion+=Delta+StripRun.Before[j].Position;
            Reach+=StripRun.Motion;
        }
        constexpr double SkinGap=.32;
        // A sill can displace an adjacent ring onto a rail that was
        // initially clear. Include this reserve in the query, not in
        // the required clearance from the surface.
        const double Reserve=.48*G.ShaftRadius();
        FLimbReceivers::FHits Surfaces;
        Receivers.Query(G,Root+Reach.GetCenter(),Reach.GetExtent()+V(SkinGap+Reserve),Surfaces);
        struct FContactPlane {V Axis; double Limit; int StripIndex,Shape; bool Swept=false;};
        TArray<FBox,TInlineAllocator<12>> Solids;
        TArray<FContactPlane,TInlineAllocator<64>> Planes;
        // A cable can move a wrist back through a post, even when it
        // clears the post at both endpoints. Keep the actual supporting
        // plane only where the post already pressed this corner.
        struct FBearing {
            FSkinPlane Wall;
            V Centre,Axis;
            double Radius,Half;
            bool Crosses(V Start,V End) const {
                Start-=Centre;
                End-=Centre;
                if(FMath::Max(FMath::Abs(Start|Axis),FMath::Abs(End|Axis))>=Half) return false;
                return FMath::PointDistToSegment(V::ZeroVector,V::VectorPlaneProject(Start,Axis),
                    V::VectorPlaneProject(End,Axis))<Radius;
            }
        };
        TMap<V*,FBearing> Bearings;
        const bool Moving=Finish&&Surfaces.ContainsByPredicate([](const FLimbReceivers::FHit& R){return R.Motion!=nullptr;});
        for(const auto& Hit:Surfaces) {
            auto* Object=Hit.Surface;
            auto* Body=Object->GetBodyInstance(NAME_None,true,Hit.Slot);
            if(!Body) continue;
            const bool CanSweep=Hit.Motion||!Object->IsSimulatingPhysics();
            const auto* Rod=Hit.Motion&&Receivers.Source?Receivers.Source->Parts.Find(Object):nullptr;
            const bool Round=Rod&&Rod->RoundShaft();
            const int* Signal=Hit.Motion&&Receivers.Source?Receivers.Source->SignalParts.Find({Object,Hit.Slot}):nullptr;
            const bool Cable=(Round&&Rod->Finish==TEXT("rubber"))||(Signal&&Receivers.Source->Crossings[*Signal].Carries(Object,Hit.Slot));
            const bool Post=Moving&&Hit.StaticPost();
            if(Finish&&!CanSweep) continue;
            Receivers.Visit(Hit,*Body,[&](const Chaos::FImplicitObject& Hull,const FTransform& Frame,const FBox& Bounds,const FLimbMotion* TravelPose) {
                const FBox Edge=Bounds.TransformBy(Frame).ShiftBy(-Root).ExpandBy(SkinGap);
                const FBox Travel=TravelPose?TravelPose->Swept(Bounds).ShiftBy(-Root).ExpandBy(SkinGap):Edge;
                const FBox Solid=Edge.ExpandBy(Reserve);
                if(!Solid.Intersect(Reach)&&!Travel.Intersect(Reach)) return;
                const int Shape=Solids.Add(Edge);
                const int StartPlane=Planes.Num();
                const V From=Frame.InverseTransformPosition(Root);
                auto BeforePoint=[&](V Point) {
                    return TravelPose?TravelPose->Start.InverseTransformPosition(Root+Delta+Point):
                        From+Frame.InverseTransformVectorNoScale(Delta+Point);
                };
                auto Hold=[&](TConstArrayView<V> Previous,TConstArrayView<V> Next,FSkinPlane& Limit) {
                    if(Round&&TravelPose->HoldShaft(Bounds,Previous,Next,Limit)) return true;
                    return TravelPose?TravelPose->Hold(Hull,Bounds,Previous,Next,Limit):
                        HoldSkinPatch(Hull,Bounds,Previous,Next,Limit);
                };
                // A planted hand can hook around the end of a rung.
                // Its toes approach the upright from the seated ankle,
                // which can be on the opposite side to the trunk.
                V Ankle=From;
                if(!Hook.IsZero()) {
                    Chaos::FVec3 Away;
                    const V Local=From+Frame.InverseTransformVectorNoScale(Hook);
                    if(Hull.PhiWithNormal(Local,Away)>SkinGap) Ankle=Local;
                }
                for(int k=0;k<Strips.Num();++k) {
                    const auto& Belt=Strips[k];
                    const FBox& Span=Belt.Bounds;
                    if(Finish) {
                        if(!Belt.Before||!Travel.Intersect(Belt.Motion)) continue;
                        // The wrist can curl around an upright. A single
                        // tangent for the entire band then has no solution.
                        // Refine only the individual triangles in reach.
                        const int Pitch=Belt.Pitch;
                        auto Fit=[&](int a,int b,int c) {
                            const int Node[3]={a,b,c};
                            V Old[3],Aim[3];
                            for(int j=0;j<3;++j) {
                                const int Id=Node[j];
                                Old[j]=BeforePoint(Belt.Before[Id].Position);
                                Aim[j]=From+Frame.InverseTransformVectorNoScale(Belt.First[Id]);
                            }
                            FSkinPlane Face;
                            if(!Hold(Old,Aim,Face)) return;
                            if(Cable) CablePlane(*TravelPose,Bounds,Old,Aim,Face);
                            const V Axis=Frame.TransformVectorNoScale(Face.Normal);
                            for(int j=0;j<3;++j) {
                                const double Push=Face.Height-(Aim[j]|Face.Normal);
                                if(Push<=0.) continue;
                                V& At=Belt.First[Node[j]];
                                V Shift=Axis*Push;
                                if(Post) {
                                    const V Half=Bounds.GetExtent();
                                    Bearings.Add(&At,FBearing{{Axis,(At|Axis)+Push},
                                        Frame.TransformPosition(Bounds.GetCenter())-Root,
                                        Frame.TransformVectorNoScale(Up),FMath::Max(Half.X,Half.Y),Half.Z});
                                } else if(Cable) {
                                    const auto* Seat=Bearings.Find(&At);
                                    if(Seat&&((At+Shift)|Seat->Wall.Normal)<Seat->Wall.Height&&
                                       Seat->Crosses(Delta+Belt.Before[Node[j]].Position,At+Shift)) {
                                        // Restore the post support along the wire tangent.
                                        // Near-parallel planes have no bounded joint slide.
                                        const V Slide=Seat->Wall.Restore(At+Shift,Axis,Seat->Wall.Height,FMath::Square(G.ShaftRadius()));
                                        if((Slide|Axis)>=-1.e-6) Shift+=Slide;
                                    }
                                }
                                At+=Shift;
                                Movement=FMath::Max(Movement,Shift.Size());
                            }
                        };
                        for(int a=0;a<Belt.Count-Pitch;++a) {
                            const int b=(a+1)%Pitch?a+1:a+1-Pitch;
                            Fit(a,a+Pitch,b);
                            Fit(b,a+Pitch,b+Pitch);
                        }
                        continue;
                    }
                    auto CatchStroke=[&](V Direction,double Level) {
                        TArray<V,TInlineAllocator<48>> Previous,Next;
                        for(int j=0;j<Belt.Count;++j) {
                            Previous.Add(BeforePoint(Belt.Before[j].Position));
                            const V At=Belt.First[j];
                            const V Goal=At+Direction*FMath::Max(.0,Level-(At|Direction));
                            Next.Add(From+Frame.InverseTransformVectorNoScale(Goal));
                        }
                        FSkinPlane Wall;
                        if(!Hold(Previous,Next,Wall)) return false;
                        Planes.Add({Frame.TransformVectorNoScale(Wall.Normal),
                            Wall.Height-(From|Wall.Normal),k,Shape,true});
                        return true;
                    };
                    if(CanSweep&&Belt.Before&&Travel.Intersect(Belt.Motion)&&CatchStroke(V::ZeroVector,0.)) continue;
                    if(!Solid.Intersect(Span)) continue;
                    const V Mid=Span.GetCenter();
                    const V To=From+Frame.InverseTransformVectorNoScale(Mid);
                    Chaos::FVec3 Normal;
                    V Probe=To;
                    double Gap=Hull.PhiWithNormal(Probe,Normal);
                    if(Gap>SkinGap+(Peeling?0.:Reserve)+Span.GetExtent().Size()) continue;
                    // Inside a thin sill, the nearest exit can be the
                    // far face. Recover the entry side of this link.
                    const V Start=k>=FirstToe?Ankle:From;
                    if(k==0||Peeling) {
                        // The welded rim and first band share the
                        // approach plane of the shoulder.
                        // Adjacent rings caught on opposite faces
                        // must uncurl together. The separating plane
                        // facing the shoulder is common to the entire
                        // strip, including its shared ring.
                        Probe=From;
                        Gap=Hull.PhiWithNormal(Probe,Normal);
                    } else if(Gap==0.||((Start-Probe)|Normal)+Gap<.0) {
                        // At zero distance a box can return its fallback
                        // axis. Recover the face from the approach line.
                        Probe=Start;
                        for(int Pass=0;Pass<8;++Pass) {
                            Gap=Hull.PhiWithNormal(Probe,Normal);
                            const double Closing=(Probe-To)|Normal;
                            if(Gap<=.01||Closing<=Gap||Pass==7) break;
                            Probe+=(To-Probe)*(Gap/Closing);
                        }
                    }
                    const V Axis=Frame.TransformVectorNoScale(Normal);
                    const double Limit=((Probe-From)|Normal)-Gap+SkinGap;
                    const double Low=(Mid|Axis)-(Span.GetExtent()|Axis.GetAbs());
                    if(Low>=Limit+Reserve) continue;
                    // A wrist can reach around an upright. Its earlier
                    // stroke is clear, but pressing it to the shoulder
                    // side could drive the whole ring back through steel.
                    // Sweep that correction before accepting its plane.
                    if(CanSweep&&!TravelPose&&Belt.Before&&Low<Limit-SkinGap&&CatchStroke(Axis,Limit)) continue;
                    Planes.Add({Axis,Limit,k,Shape});
                }
                if(!Round||!Cable||Hook.IsZero()||Finish) return;
                // Two strips pressing the same cable share a ring.
                // Two active opposing constraints take more elastic
                // work together than their independent pushes. Test
                // a common tangent once this costs a muscle radius.
                for(int p=StartPlane+1;p<Planes.Num();++p) {
                    auto& A=Planes[p-1];
                    auto& B=Planes[p];
                    if(!A.Swept||!B.Swept||B.StripIndex!=A.StripIndex+1||B.StripIndex>=FirstToe) continue;
                    const double Dot=A.Axis|B.Axis;
                    if(Dot>=0.) continue;
                    const auto& Top=Strips[A.StripIndex];
                    const auto& Bottom=Strips[B.StripIndex];
                    if(Top.Count!=2*Top.Pitch||Bottom.First!=Top.First+Top.Pitch) continue;
                    double Peak2=0.;
                    for(int j=0;j<Bottom.Pitch;++j) {
                        const V At=Bottom.First[j];
                        const double X=A.Limit-(At|A.Axis),Y=B.Limit-(At|B.Axis);
                        if(X<=Dot*Y||Y<=Dot*X) continue;
                        const double Both=(X*X+Y*Y-2.*Dot*X*Y)/FMath::Max(1.e-9,1.-Dot*Dot);
                        Peak2=FMath::Max(Peak2,Both);
                    }
                    if(Peak2<=FMath::Square(G.ShaftRadius())) continue;
                    TArray<V,TInlineAllocator<112>> Previous,Next;
                    for(int j=0;j<3*Top.Pitch;++j) {
                        Previous.Add(BeforePoint(Top.Before[j].Position));
                        Next.Add(From+Frame.InverseTransformVectorNoScale(Top.First[j]));
                    }
                    FSkinPlane Whole;
                    const bool Shared=Hold(Previous,Next,Whole);
                    double Burden=0.;
                    if(Shared) for(V Q:Next)
                        Burden=FMath::Max(Burden,Whole.Height-(Whole.Normal|Q));
                    if(Receivers.Source&&Receivers.Source->ControlRun&& &G==&Receivers.Source->Player)
                        UE_LOG(LogTemp,Display,TEXT("Ring tangent %d rows %d %d peak %.3f joint %d cost %.3f"),
                            Receivers.Source->Frame-48,A.StripIndex,B.StripIndex,FMath::Sqrt(Peak2),int(Shared),Burden);
                    if(!Shared||Burden*Burden>=Peak2) continue;
                    A.Axis=B.Axis=Frame.TransformVectorNoScale(Whole.Normal);
                    A.Limit=B.Limit=Whole.Height-(From|Whole.Normal);
                    ++p;
                }
            });
        }
        // The two sides of a thin rail cannot both own a shared
        // ring. Route one strip over the nearest free end instead.
        // A flashing that lies flush on its coping has the same
        // problem even though the solids are distinct.
        bool Reachable=true;
        Planes.Sort([](const FContactPlane& A,const FContactPlane& B) {
            return A.StripIndex<B.StripIndex;
        });
        if(!Hook.IsZero()&&Receivers.Source&&Receivers.Source->ControlRun&& &G==&Receivers.Source->Player) {
            double Peak=0.;
            int Row=INDEX_NONE;
            for(const auto& Face:Planes) {
                if(Face.StripIndex>=FirstToe) continue;
                const auto& Link=Strips[Face.StripIndex];
                for(int j=0;j<Link.Count;++j) {
                    const double Depth=Face.Limit-(Link.First[j]|Face.Axis);
                    if(Depth>Peak) {Peak=Depth;Row=Face.StripIndex;}
                }
            }
            if(Peak>2.*G.ShaftRadius()) for(const auto& Face:Planes) {
                if(FMath::Abs(Face.StripIndex-Row)>1) continue;
                const auto& Link=Strips[Face.StripIndex];
                double Force=-DBL_MAX;
                for(int j=0;j<Link.Count;++j)
                    Force=FMath::Max(Force,Face.Limit-(Link.First[j]|Face.Axis));
                UE_LOG(LogTemp,Display,TEXT("Ring pressure %d toe %s row %d peak %.3f swept %d at %s normal %s"),
                    Receivers.Source->Frame-48,*(Root+Hook).ToCompactString(),Face.StripIndex,Force,int(Face.Swept),
                    *(Root+Solids[Face.Shape].GetCenter()).ToCompactString(),*Face.Axis.ToCompactString());
            }
        }
        for(int a=0;a<Planes.Num();++a) {
            auto& A=Planes[a];
            const auto& Row=Strips[A.StripIndex];
            for(int b=a+1;b<Planes.Num();++b) {
                auto& B=Planes[b];
                if(B.StripIndex>A.StripIndex+1) break;
                if((A.Axis|B.Axis)>-.86) continue;
                const auto& Other=Strips[B.StripIndex];
                if(A.StripIndex!=B.StripIndex&&Row.First+Row.Count!=Other.First+Other.Count/2) continue;
                const V Mid=Other.Bounds.GetCenter();
                if(A.Limit+B.Limit<=((A.Axis+B.Axis)|Mid)) continue;
                double Least=DBL_MAX;
                FContactPlane* Change=nullptr;
                FContactPlane Around{};
                for(auto* Face:{&A,&B}) {
                    const auto& Span=Strips[Face->StripIndex];
                    const FBox& Box=Solids[Face->Shape];
                    for(int Direction=0;Direction<3;++Direction) {
                        if(FMath::Abs(Face->Axis[Direction])>.47) continue;
                        for(double Sign:{-1.,1.}) {
                            V Out=V::ZeroVector;
                            Out[Direction]=Sign;
                            const double End=Sign>0.?Box.Max[Direction]:-Box.Min[Direction];
                            // Bounds are relative to the body centre.
                            // Keep the new plane on its approach side
                            // too. The far lip of a grate can be closer
                            // but leads straight into the post above it.
                            if(End>SkinGap+(Face->StripIndex>=FirstToe?(Hook|Out):.0)) continue;
                            double Push=0.;
                            for(int j=0;j<Span.Count&&Push<Least;++j)
                                Push=FMath::Max(Push,End-(Span.First[j]|Out));
                            if(Push>=Least) continue;
                            Least=Push;
                            Change=Face;
                            Around={Out,End,Face->StripIndex,Face->Shape};
                        }
                    }
                }
                if(!Change) continue;
                if(Least>G.ShaftRadius()) {
                    if(Reachable&&!Hook.IsZero()&&Receivers.Source&&Receivers.Source->ControlRun&&
                       &G==&Receivers.Source->Player)
                        UE_LOG(LogTemp,Display,TEXT("Grip opposition %d toe %s rows %d %d push %.3f sweep %d %d at %s %s axes %s %s"),
                            Receivers.Source->Frame-48,*(Root+Hook).ToCompactString(),A.StripIndex,B.StripIndex,Least,
                            int(A.Swept),int(B.Swept),*(Root+Solids[A.Shape].GetCenter()).ToCompactString(),
                            *(Root+Solids[B.Shape].GetCenter()).ToCompactString(),*A.Axis.ToCompactString(),*B.Axis.ToCompactString());
                    // This is a face through the leg, not a reachable
                    // edge. Release the hold rather than forcing the
                    // skin sideways by more than a muscle radius.
                    Reachable=false;
                    if(A.Shape==B.Shape) {
                        const auto& Near=A.Limit<B.Limit?A:B;
                        A.Axis=B.Axis=Near.Axis;
                        A.Limit=B.Limit=Near.Limit;
                    }
                    continue;
                }
                *Change=Around;
            }
        }
        // A planted foot may be against a wall and a landing at once.
        // Iterate only active constraints, outside the Chaos read lock.
        for(int Pass=0;Pass<4;++Pass) {
            double Worst=0.;
            for(const auto& Plane:Planes) {
                const auto& Span=Strips[Plane.StripIndex];
                for(int j=0;j<Span.Count;++j) {
                    V& At=Span.First[j];
                    const double Push=Plane.Limit-(At|Plane.Axis);
                    if(Push<=0.) continue;
                    if(Peeling&&!Plane.Swept&&Plane.Limit<0.) {
                        // Retraction along the original reach preserves
                        // every cleared plane facing the same socket.
                        // A sideways nudge can trap the adjacent band
                        // against the next rung and never converge.
                        const V Draw=At*(Push/(Push-Plane.Limit));
                        At-=Draw;
                        Worst=FMath::Max(Worst,Draw.Size());
                    } else {
                        At+=Plane.Axis*Push;
                        Worst=FMath::Max(Worst,Push);
                    }
                }
            }
            Movement=FMath::Max(Movement,Worst);
            if(Worst<.025) return Reachable;
        }
        // At an acute intersection, alternating pushes can keep
        // undoing one another. Only those few vertices need an exact
        // solution. The nearest point in the intersection of the
        // supporting half spaces lies on a face, an edge or a corner.
        for(const auto& Plane:Planes) {
            const auto& Span=Strips[Plane.StripIndex];
            for(int j=0;j<Span.Count;++j) {
                V& At=Span.First[j];
                if(Plane.Limit-(At|Plane.Axis)<=.025) continue;
                struct FLimit {V Axis; double Gap;};
                TArray<FLimit,TInlineAllocator<8>> Local;
                const double ReachLimit=G.ShaftRadius();
                for(const auto& Other:Planes) {
                    const int Apart=Other.StripIndex-Plane.StripIndex;
                    if(Apart<-1) continue;
                    if(Apart>1) break;
                    const auto& Adjacent=Strips[Other.StripIndex];
                    // A shared ring belongs to both strips. The
                    // insertion strip has only one movable ring.
                    if(Apart<0&&(j>=Span.Count/2||Adjacent.First+Adjacent.Count!=Span.First+Span.Count/2)) continue;
                    if(Apart>0&&(j<Span.Count-Adjacent.Count/2||Span.First+Span.Count!=Adjacent.First+Adjacent.Count/2)) continue;
                    const double Gap=Other.Limit-(At|Other.Axis);
                    if(Gap>=-ReachLimit) Local.Add({Other.Axis,Gap});
                }
                V Best=V::ZeroVector;
                double Least=ReachLimit*ReachLimit;
                auto Try=[&](V Shift) {
                    const double Cost=Shift.SizeSquared();
                    if(Cost>=Least) return;
                    for(const auto& Face:Local)
                        if((Shift|Face.Axis)<Face.Gap-.001) return;
                    Least=Cost;
                    Best=Shift;
                };
                for(int a=0;a<Local.Num();++a) {
                    const auto& A=Local[a];
                    if(A.Gap>0.) Try(A.Axis*A.Gap);
                    for(int b=a+1;b<Local.Num();++b) {
                        const auto& B=Local[b];
                        const V Edge=A.Axis^B.Axis;
                        const double Den=Edge.SizeSquared();
                        if(Den<1.e-10) continue;
                        const V InPlane=(B.Axis^Edge)*A.Gap+(Edge^A.Axis)*B.Gap;
                        Try(InPlane/Den);
                        for(int c=b+1;c<Local.Num();++c) {
                            const auto& C=Local[c];
                            const double Triple=Edge|C.Axis;
                            if(FMath::Abs(Triple)<1.e-8) continue;
                            Try(((B.Axis^C.Axis)*A.Gap+(C.Axis^A.Axis)*B.Gap+Edge*C.Gap)/Triple);
                        }
                    }
                }
                if(Best.IsZero()) {
                    if(Reachable&&!Hook.IsZero()&&Receivers.Source&&Receivers.Source->ControlRun&&
                       &G==&Receivers.Source->Player)
                        UE_LOG(LogTemp,Display,TEXT("Grip intersection %d toe %s row %d corner %d normals %d at %s"),
                            Receivers.Source->Frame-48,*(Root+Hook).ToCompactString(),Plane.StripIndex,j,Local.Num(),
                            *(Root+Solids[Plane.Shape].GetCenter()).ToCompactString());
                    Reachable=false;
                    continue;
                }
                At+=Best;
                Movement=FMath::Max(Movement,FMath::Sqrt(Least));
            }
        }
        return Reachable;
    }

    // Orient the fibres and specular response from the final contact
    // surface. A pressed toe can be flat even on a curved muscle.
    void Orient(FSkinStrip& Muscle,int Sides) {
        auto FrameBand=[](TArray<V>& Points,TArray<V>& Out,TArray<FProcMeshTangent>& Tangents,
                          int First,int Steps,int Pitch,bool Socket) {
            for(int j=Socket?1:0;j<=Steps;++j) for(int k=0;k<Pitch;++k) {
                const int Base=First+j*Pitch;
                const int At=Base+k;
                const V Circ=Points[Base+(k+1)%Pitch]-Points[Base+(k+Pitch-1)%Pitch];
                const V Axis=Points[j==Steps?At:At+Pitch]-Points[j?At-Pitch:At];
                const V Normal=(Circ^Axis).GetSafeNormal(1.e-6,Out[At]);
                Out[At]=(Normal|Out[At])<0.?-Normal:Normal;
                Tangents[At]=FProcMeshTangent(Circ.GetSafeNormal(1.e-6,V(Tangents[At].TangentX)),false);
            }
        };
        FrameBand(Muscle.P,Muscle.N,Muscle.T,Muscle.P.Num()-FCreature::LegRows*Sides,FCreature::LegRows-1,Sides,true);
        for(const auto& Cord:Bands) FrameBand(P,N,T,Cord.Start,Cord.Steps,Cord.Sides,false);
    }
};
}

namespace {
// A moving surface can miss the toes but reach the outer skin.
// Only the original approach carries load.
struct FSkinBlow {
    V Contact=V::ZeroVector,Normal=V::ZeroVector;
    double Advance=0.;
    void Offer(const FLimbMotion& Path,V Station,V Step,V Out) {
        const V Point=Path.End.TransformPosition(Station);
        const double Closing=(Point-Path.Start.TransformPosition(Station)-Step)|Out;
        if(Closing>Advance) {Advance=Closing;Contact=Point;Normal=Out;}
    }
    void Measure(const FShaftSweep& Sweep,const Chaos::FImplicitObject& Hull,
                 const int* Corners,const TArray<V>& Start,const TArray<V>& Unloaded,V Out) {
        V From[3],To[3],Station,Step;
        for(int k=0;k<3;++k) {
            From[k]=Start[Corners[k]];
            To[k]=Unloaded[Corners[k]];
        }
        if(Sweep.MeetFace(From,To,true,Station,Step,&Hull)) Offer(Sweep.Path,Station,Step,Out);
    }
    // The leg can cross a loose cut and finish clear on the other side.
    // Price only a real entry on the original stroke, never a displaced
    // corner or a separating plane that extends past the convex edge.
    void MeasureCut(const FLimbMotion& Path,FLimbMotion::FKnots& Knots,const Chaos::FImplicitObject& Hull,
                    const FBox& Bounds,V A,V B,V From,V To) {
        FBox Relative(ForceInit);
        double RadiusSq=0.;
        const double Bend=Path.ChordBend(MakeArrayView(&A,1),MakeArrayView(&B,1),Relative,RadiusSq,&Knots);
        // Same 0.02 cm chord tolerance as the swept pressure planes.
        const int Steps=FMath::Max(1,FMath::CeilToInt(FMath::Sqrt(Bend/.16)));
        V Low=A;
        for(int i=1;i<=Steps;++i) {
            const double T=double(i)/Steps;
            const V High=i==Steps?B:Knots.Get(T).InverseTransformPosition(FMath::Lerp(From,To,T));
            if(Bounds.Intersect(FBox(Low.ComponentMin(High),Low.ComponentMax(High)))) {
                const V Ray=High-Low;
                const double Length=Ray.Size();
                Chaos::FReal Entry;
                Chaos::FVec3 Station,Axis;
                int32 Face=INDEX_NONE;
                if(Length>.0001&&Hull.Raycast(Low,Ray/Length,Length,0.,Entry,Station,Axis,Face)) {
                    if(Entry<=0.||Entry>=Length) return;
                    Offer(Path,Station,To-From,Path.End.TransformVectorNoScale(Axis));
                    return;
                }
            }
            Low=High;
        }
    }
    void Apply(FCreature& Owner,UPrimitiveComponent* Receiver,FStreet::FReceiverPose& Motion,uint8 Share) const {
        if(Advance<=0.||!Owner.Body->IsSimulatingPhysics()||!Receiver->IsSimulatingPhysics()) return;
        // A roll can already have been stopped by the ground. Spend
        // only remaining rigid approach, irrespective of skin stretch.
        const V Relative=Receiver->GetPhysicsLinearVelocityAtPoint(Contact)-Owner.Body->GetPhysicsLinearVelocityAtPoint(Contact);
        const double Speed=Relative|Normal;
        if(Speed<=0.) return;
        FShaftSweep::Exchange(Owner,Receiver,Contact,Normal,Speed);
        Motion.ShaftPaid|=Share;
    }
};
}

// A transfer is measured between the same two material points before
// and after the stroke. Start with the requested taut point, then fit
// the recipient against the planes it already carries.
static V FitStitch(V Start,V Driver,V Old,V Other,V Free,V Goal,double Limit2,double Pull2,const FSkinPlanes* Stops)
{
    if(Stops) {
        FitSkinPlanes(*Stops,Other,Goal);
        if(V::DistSquared(Driver,Goal)>=V::DistSquared(Driver,Other)) return Other;
    }
    // Prior overextension is not motion supplied by the receiver this
    // tick. Transfer only the separating stroke along the taut link.
    const bool Owed=V::DistSquared(Start,Old)>Limit2;
    const bool Lifted=Stops&&V::DistSquared(Goal,Free)>Pull2;
    if(!Owed&&!Lifted) return Goal;
    const V Step=Goal-Other;
    const double Distance=Step.Size();
    if(Distance<.0001) return Goal;
    const V Axis=Step/Distance;
    double Travel=Distance;
    if(Owed) {
        // At a corner the slide and the loaded edge need not be
        // parallel. Recover the opening along the edge without
        // gaining travel when the slide runs almost across it.
        const V Gap=Driver-Other,Motion=(Driver-Start)-(Other-Old);
        const double Closing=Gap|Axis;
        if(Closing<=0.) return Other;
        Travel=FMath::Clamp((Motion|Gap)/Closing,0.,FMath::Min(Distance,Motion.Size()));
    }
    // Fitting a second plane can add a transverse component. The
    // earlier seat and the fitted point share every support, so only
    // spend the part of that segment within the driver's actual draw.
    if(Lifted) {
        const V Taken=Other-Free;
        Travel=FLimbMotion::RimTravel(Pull2-Taken.SizeSquared(),Taken|Axis,Travel);
    }
    return Travel<Distance?Other+Axis*Travel:Goal;
}

// Faces 3329 and 5473 meet at one weld (2277/3709). Use a solid
// box as a controlled receiver, not an estimate of the missing chip.
static bool CheckWeldedRim()
{
    const V Half(8.290,28.,37.342);
    const FBox Bounds(-Half,Half);
    const Chaos::TBox<Chaos::FReal,3> Box(Bounds.Min,Bounds.Max);
    const Chaos::FImplicitObject& Hull=Box;
    const FLimbMotion Track(
        FTransform(Rot(-.618823,179.853438,5.554425),V(1119.151714,1078.415462,57.324187)),
        FTransform(Rot(.008929,178.359074,5.623551),V(1118.915498,1078.146446,57.221308)));
    // Both rows start with the weld. The prior world positions were
    // recorded in the end frame. Convert them back to the moving start.
    const V Prior[]={V(-9.650,31.812,-4.689),V(-9.745,35.306,-4.775),V(-10.077,41.669,-1.455),
                     V(-10.114,17.529,-10.071),V(-9.327,19.253,-6.644)};
    const int Face[][3]={{0,1,2},{0,3,4}};
    V Old[2][3];
    for(int f=0;f<2;++f) for(int j=0;j<3;++j)
        Old[f][j]=Track.Start.InverseTransformPosition(Track.End.TransformPosition(Prior[Face[f][j]]));
    // Six measured spans (including the relaxed triangle lengths).
    // Columns are the two radii from the weld and the fixed outer edge.
    // Compute before rounding: 2277-2279 is 12.227818 cm and
    // 2277-2278 is 10.382667 cm from the full-size scan.
    const double Span[][3]={{12.228,10.383,15.502},{15.342,16.356,8.745}};
    const V Bed(26.889,76.703,1.270);
    const V Incoming(-.946307,23.977379,-3.677963);
    const V First(-8.582992,17.068234,-10.636303),Last(-9.964,11.755,-11.170);
    const V Rim(-Half.X-FSkinPlane::Clearance,Half.Y+FSkinPlane::Clearance,Prior[0].Z);
    constexpr double Draw=14.662;
    bool Valid=V::Dist(Incoming,Rim)<Draw&&V::Dist(Rim,Last)>Span[1][0];
    // Hold 3706 still. Move 3708 only part way to the later seat:
    // the complete shift would put this same rim out of reach.
    for(double Part:{0.,.5}) {
        V End[]={Incoming,V(-8.045,29.511,-6.282),V(-2.157,33.143,.192),FMath::Lerp(First,Last,Part),Prior[4]};
        FLimbMotion::FKnots Knots(&Track);
        auto Clear=[&](int f,V At) {
            const V P[]={At,End[Face[f][1]],End[Face[f][2]]};
            FSkinPlane Wall;
            return !Track.Hold(Hull,Bounds,Old[f],P,Wall,{},{},0.,&Knots);
        };
        auto Excess=[&](V At) {
            double Peak=0.;
            for(int f=0;f<2;++f) for(int j=1;j<=2;++j)
                Peak=FMath::Max(Peak,V::Dist(End[Face[f][j]],At)-Span[f][j-1]);
            return Peak;
        };
        for(int f=0;f<2;++f) {
            const int A=Face[f][1],B=Face[f][2];
            Valid&=V::Dist(Prior[0],Prior[A])<=Span[f][0]&&V::Dist(Prior[0],Prior[B])<=Span[f][1]&&
                V::Dist(Prior[A],Prior[B])<=Span[f][2]&&V::Dist(End[A],End[B])<=Span[f][2]&&Clear(f,Rim);
        }
        Chaos::FVec3 Gauge;
        Valid&=Hull.PhiWithNormal(Incoming,Gauge)<-3.&&Excess(Incoming)<.001&&Excess(Rim)<.001;
        int Refits=0;
        double Peak=0.;
        V At=Incoming;
        for(int f=0;f<2;++f) {
            const V P[]={At,End[Face[f][1]],End[Face[f][2]]};
            FSkinPlane Wall;
            double Need[3]{};
            if(!Track.Hold(Hull,Bounds,Old[f],P,Wall,Need,{},FSkinPlane::Clearance,&Knots)) continue;
            // Only the shared point is free. Keep both outer seams.
            Valid&=Need[1]<.001&&Need[2]<.001;
            if(Need[0]<.001) continue;
            At+=Wall.Normal*Need[0];
            if(V::Dist(At,Bed)<=Draw||Excess(At)<=0.) continue;
            const int g=1-f;
            const double Reach2[]={0.,FMath::Square(Span[f][0]),FMath::Square(Span[f][1])};
            const FLimbMotion::FLoadedEdge Loaded[]={{End[Face[g][1]],FMath::Square(Span[g][0])},
                {End[Face[g][2]],FMath::Square(Span[g][1])}};
            const V Held=Track.ReleasePatch(Hull,Bounds,Old[f],P,0,Bed,At,Draw,&Knots,Reach2,Loaded,
                [](auto){},[&](V Trial){return Clear(g,Trial);});
            ++Refits;
            Peak=FMath::Max(Peak,V::Dist(At,Held));
            At=Held;
        }
        const bool Across=Clear(0,At),Along=Clear(1,At);
        UE_LOG(LogTemp,Display,TEXT("Welded rim %.2f refits %d step %.4f gap %.4f clear %d %d end %s"),
            Part,Refits,Peak,Excess(At),int(Across),int(Along),*At.ToCompactString());
        Valid&=Across&&Along&&Excess(At)<.001;
    }
    return Valid;
}

// A free triangle clears a finite lip. Shortening it after the sweep
// can put it through the box even when the entire final face is clear.
static bool CheckLatePull()
{
    const V Half(8.290,28.,37.342);
    const FBox Bounds(-Half,Half);
    const Chaos::TBox<Chaos::FReal,3> Box(Bounds.Min,Bounds.Max);
    const Chaos::FImplicitObject& Hull=Box;
    const FLimbMotion Track(FTransform::Identity,FTransform::Identity);
    bool Valid=true;
    for(double Side:{-1.,1.}) for(double Lift:{0.,4.}) {
        const V X=V::ForwardVector*Side,Y=V::RightVector;
        const V Corner=X*Half.X+Y*(Half.Y+Lift);
        const V Start=Corner+X*FSkinPlane::Clearance-Y*3.4;
        const V Base=Corner+X*4.8-Y*1.4;
        const V Old[]={Start,Base-Up*3.,Base+Up*3.};
        const V Beyond=Corner-X*20.6+Y*19.6;
        V End[]={Start+Y*21.,Beyond-Up*3.,Beyond+Up*3.};
        FSkinPlane Wall;
        const bool Before=Track.Hold(Hull,Bounds,Old,End,Wall);
        // Two equally stretched edges share the free corner. The third
        // is slack. All weights are 1/2. Read every edge before writing.
        const double Limit=1.8*1.15*V::Dist(Old[0],Old[1]);
        const double Initial=V::Dist(End[0],End[1]);
        for(int Pass=0;Pass<4;++Pass) {
            const double Scale=.5*FMath::Max(.0,1.-Limit/V::Dist(End[0],End[1]));
            const V A=(End[1]-End[0])*Scale,B=(End[2]-End[0])*Scale;
            End[0]+=(A+B)*.5;
            End[1]-=A;
            End[2]-=B;
        }
        const bool Final=Track.Hold(Hull,Bounds,End,End,Wall);
        const bool Swept=Track.Hold(Hull,Bounds,Old,End,Wall);
        Chaos::FVec3 Gauge;
        const double Gap=Hull.PhiWithNormal(FMath::Lerp(Old[0],End[0],.14),Gauge);
        const double Length=V::Dist(End[0],End[1]);
        UE_LOG(LogTemp,Display,TEXT("Late pull %.0f lift %.0f before %d final %d swept %d gap %.4f length %.4f to %.4f limit %.4f"),
            Side,Lift,int(Before),int(Final),int(Swept),Gap,Initial,Length,Limit);
        Valid&=!Before&&!Final&&Initial>Limit&&FMath::Abs(Length-Limit)<.001&&
            (Lift>0.?!Swept&&Gap>0.:Swept&&Gap<0.);
    }
    return Valid;
}

// Freeze the five incident faces around weld 450/1228 at the recorded
// end positions. The release was on face 599 of a slowly turning chip.
// The box encloses the irregular chip. All coordinates are centimetres.
static bool CheckForkedReturn()
{
    const V Half(8.2905,28.,37.342);
    const FBox Bounds(-Half,Half);
    const Chaos::TBox<Chaos::FReal,3> Box(Bounds.Min,Bounds.Max);
    const Chaos::FImplicitObject& Hull=Box;
    const FLimbMotion Track(
        FTransform(Rot(.008984,-179.962122,.000268),V(1118.732055,1079.745253,55.238641)),
        FTransform(Rot(.007416,-179.960281,-.006203),V(1118.730856,1079.749582,55.237856)));
    const V Before(-16.848,30.456,-12.981),Bed(141.263,112.478,-12.779);
    const V Pulled(-24.883,19.668,-12.544),Incoming(-23.835,17.644,-12.544);
    constexpr double Draw=14.662;
    // Keep distinct ties on both sides of the UV seam, as BindFans does.
    struct FTie {V Old,End; double Reach;};
    const FTie Tie[]={
        {{128.622,101.325,-13.358},{139.038,103.703,-13.502},14.462},
        {{-25.110,33.158,-12.331},{-32.394,16.129,-13.229},8.717},
        {{-3.963,28.524,-13.225},{140.236,101.505,-13.333},13.032},
        {{-9.058,33.410,-13.426},{127.767,100.946,-12.096},8.344},
        {{12.702,58.190,-12.010},{106.567,101.752,-8.911},22.588}};
    const int Pairs[][2]={{0,1},{2,3},{0,2},{4,3},{1,4}};
    auto Prior=[&](V Point){return Track.Start.InverseTransformPosition(Track.End.TransformPosition(Point));};
    auto Clear=[&](V Point) {
        for(const auto& Pair:Pairs) {
            const auto& A=Tie[Pair[0]];
            const auto& B=Tie[Pair[1]];
            const V From[]={Prior(A.Old),Prior(Before),Prior(B.Old)};
            const V To[]={A.End,Point,B.End};
            FSkinPlane Wall;
            if(Track.Hold(Hull,Bounds,From,To,Wall)) return false;
        }
        return true;
    };
    auto Visit=[&](auto Record) {
        for(int i:{0,1,2,3,4,1,3}) Record(Tie[i].End,FMath::Square(Tie[i].Reach));
    };
    auto Cost=[&](V P) {
        double Peak=0.,Sum=0.;
        Visit([&](V Peer,double Limit2) {
            const double Gap=FMath::Max(.0,V::Dist(P,Peer)-FMath::Sqrt(Limit2));
            Peak=FMath::Max(Peak,Gap);
            Sum+=Gap*Gap;
        });
        return FVector2D(Peak,Sum);
    };
    const V Old[]={Prior(Tie[0].Old),Prior(Before),Prior(Tie[1].Old)};
    const V Aim[]={Tie[0].End,Incoming,Tie[1].End};
    const double Reach2[]={FMath::Square(Tie[0].Reach),0.,FMath::Square(Tie[1].Reach)};
    const V Free=ReleaseFold(Hull,Bounds,Bed,Pulled,Draw);
    const V Denied=Track.ReleasePatch(Hull,Bounds,Old,Aim,1,Bed,Pulled,Draw,nullptr,Reach2,{},Visit);
    const V Held=Track.ReleasePatch(Hull,Bounds,Old,Aim,1,Bed,Pulled,Draw,nullptr,Reach2,{},Visit,Clear);
    const auto Stop=Cost(Pulled),Drop=Cost(Free),Paid=Cost(Held);
    const bool ClearHeld=Clear(Held);
    UE_LOG(LogTemp,Display,TEXT("Forked return pull %.3f drop %.3f seat %.3f cost %.0f %.0f %.0f swept %d"),
        Stop.X,Drop.X,Paid.X,Stop.Y,Drop.Y,Paid.Y,int(ClearHeld));
    return V::Dist(Aim[0],Aim[2])>Tie[0].Reach+Tie[1].Reach&&Denied.Equals(Free,.001)&&Clear(Free)&&ClearHeld&&
        V::DistSquared(Before,Held)<V::DistSquared(Before,Free)&&V::DistSquared(Bed,Held)<V::DistSquared(Bed,Pulled)&&
        Paid.X<FMath::Min(Stop.X,Drop.X)&&Paid.Y<FMath::Min(Stop.Y,Drop.Y);
}

static bool CheckStitchStroke()
{
    bool Valid=true;
    for(double Side:{-1.,1.}) {
        // Six cm between free points, with six cm of material. The
        // existing taut solve therefore asks for the entire common pull.
        const V X=V::ForwardVector*Side,Free=V::RightVector*6.;
        auto Tow=[&](double Prior,double Advance,double Drawback) {
            const V End=X*(Prior+Advance);
            const V Seat=FitStitch(X*Prior,End,Free+X*Drawback,Free,Free,
                Free+End,36.,End.SizeSquared(),nullptr);
            return (Seat-Free)|X;
        };
        const double Held=Tow(100.,0.,0.),Carry=Tow(88.,12.,0.);
        const double Return=Tow(112.,-12.,0.),Back=Tow(88.,12.,20.),Clear=Tow(0.,100.,0.);
        // At right angles, a 60 cm fixed stop cannot turn 80 cm of
        // pull into 100 cm. The stop and the driver leave sqrt(2800).
        FSkinPlanes Planes;
        Planes.Add({Up,60.});
        const V Foot=Free+Up*60.,Pull=X*80.;
        const V Fitted=FitStitch(V::ZeroVector,Pull,Foot,Foot,Free,Free+Pull,36.,6400.,&Planes);
        UE_LOG(LogTemp,Display,TEXT("Stitch stroke %.0f held %.4f carry %.4f return %.4f back %.4f clear %.4f seat %.4f pull %.4f"),
            Side,Held,Carry,Return,Back,Clear,Fitted.Z,V::Dist(Fitted,Free));
        Valid&=FMath::Abs(Held)<.001&&FMath::Abs(Carry-12.)<.001&&FMath::Abs(Return)<.001&&
            FMath::Abs(Back-32.)<.001&&FMath::Abs(Clear-100.)<.001&&
            Fitted.Equals(Foot+X*FMath::Sqrt(2800.),.001);
    }
    return Valid;
}

// The last pressure, wing or wire correction can put a different part
// of the hide across a beam. Use the actual published skin on both
// sides of the stroke. Work on small face batches so a shopfront near
// a heel doesn't require testing all the triangles at the shoulder.
// The three corners of one creased foreleg, before and after the
// receiver turns. Build the actual tapered collision and sweep it again
// with the entire face lifted clear of the receiver's finite edge.
bool CheckTurningChip(FStreet& Rig,V Base)
{
    ++Rig.Frame;
    FPart Chip;
    Chip.Kind=FPart::Loose;
    Chip.Finish=TEXT("repair_closed");
    Chip.Size=V(24.,21.580,20.819);
    Chip.Outline={{0.,.444215989},{.234186460,0.},{1.,.210689321},{.593389311,1.}};
    Chip.Center=Base+V(-5.146,-10.218,-13.178);
    auto* Piece=Rig.Add(Chip);
    const V Turn(-.16784789,-.21891269,-.07077813);
    Piece->SetWorldRotation(FQuat(Turn.GetSafeNormal(),Turn.Size()),false,nullptr,ETeleportType::TeleportPhysics);
    Rig.CaptureRelease(MakeArrayView(&Piece,1));
    Piece->SetWorldLocationAndRotation(Base,FQuat::Identity,false,nullptr,ETeleportType::TeleportPhysics);
    Rig.ReadReceivers();
    const auto& Track=Rig.RigidReceivers.FindChecked(Piece);
    const V Old[]={V(10.433,8.877,6.402),V(12.471,4.303,7.057),V(11.236,8.433,5.634)};
    const V Goal[]={V(12.080,-4.568,-9.885),V(-3.924,-8.324,-8.683),V(-3.490,-5.426,-10.773)};
    auto& Leg=Rig.Player;
    Leg.Body->SetWorldLocation(Base+V(22.,-28.,102.));
    Leg.Hide->SetWorldTransform(FTransform(FQuat::Identity,Base,V(88.)));
    FScan Fold;
    Fold.Index={0,1,2};
    for(V P:Old) Fold.P.Add(P/88.);
    Fold.BindFans({0,1,2});
    Fold.BindSweeps();
    bool Valid=Track.Continuous;
    Valid&=CheckStitchStroke();
    Valid&=CheckForkedReturn();
    Valid&=CheckWeldedRim();
    Valid&=CheckLatePull();
    double Raw=0.,Held=0.,Open=0.,KnownCut=0.,Longest=0.,Loaded=0.;
    for(double Above:{0.,54.}) {
        FProcMeshSection Prior;
        Prior.ProcIndexBuffer={0,1,2};
        Leg.Pose.Reset();
        V From[3],Aim[3],Final[3];
        for(int i=0;i<3;++i) {
            From[i]=Track.Start.TransformPosition(Old[i])+Up*Above;
            Aim[i]=Base+Goal[i]+Up*Above;
            Prior.ProcVertexBuffer.Emplace_GetRef().Position=(From[i]-Base)/88.;
            Prior.SectionLocalBox+=(From[i]-Base)/88.;
            Leg.Pose.Add((Aim[i]-Base)/88.);
        }
        Leg.Hide->SetProcMeshSection(0,Prior);
        Leg.SlideHide(Rig,Fold,Leg.Hide->GetComponentTransform());
        for(int i=0;i<3;++i) {
            Final[i]=Base+Leg.Pose[i]*88.;
            if(Above>0.) Open=FMath::Max(Open,V::Dist(Final[i],Aim[i]));
        }
        if(Above>0.) continue;
        VisitContactHulls(*Piece->GetBodyInstance(),[&](const auto& Hull,const FTransform& Last,const FBox& Bounds) {
            const FLimbMotion Path(Track.Start,Last);
            FSkinPlane Wall{V::ZeroVector,0.};
            double Need[3]{};
            Valid&=Path.Hold(Hull,Bounds,Old,Goal,Wall,Need);
            V Witness[3];
            for(int i=0;i<3;++i) {
                Loaded=FMath::Max(Loaded,Need[i]);
                Witness[i]=Aim[i]+Wall.Normal*Need[i];
                const int Next=(i+1)%3;
                Longest=FMath::Max(Longest,V::Dist(Final[i],Final[Next])-V::Dist(Aim[i],Aim[Next]));
            }
            for(int j=0;j<=128;++j) {
                const double T=j/128.;
                const FTransform Receiving=Path.At(T);
                auto Depth=[&](const V* Tip) {
                    V P[3],Touch;
                    for(int i=0;i<3;++i) P[i]=Receiving.InverseTransformPosition(FMath::Lerp(From[i],Tip[i],T));
                    return ProbeTriangle(Hull,P[0],P[1],P[2],Touch,0.);
                };
                Raw=FMath::Max(Raw,Depth(Aim));
                KnownCut=FMath::Max(KnownCut,Depth(Witness));
                Held=FMath::Max(Held,Depth(Final));
            }
        });
    }
    Rig.Remove(Piece);
    UE_LOG(LogTemp,Display,TEXT("Turning chip raw %.4f press %.4f witness %.4f held %.4f growth %.4f open %.4f"),
        Raw,Loaded,KnownCut,Held,Longest,Open);
    return Valid&&Raw>5.&&Loaded>88.*.21*(Rig.Tune.FibreStretch-1.)&&KnownCut<.001&&
        Held<.001&&Longest<.001&&Open<.001;
}

// A corner of a fixed pier can already run through an edge even
// though each endpoint is outside. There is then no single departure
// plane. Let the individual corners keep their own side of the solid
// until the entire triangle reaches a common face.
template<typename Valid>
static bool FreeSeam(const FBox& Box,const V (&Old)[3],const V (&Goal)[3],
                     const V (&Offered)[3],const double (&Span2)[3],V (&Recovered)[3],Valid&& Allowed)
{
    const V Middle=Box.GetCenter(),Half=Box.GetExtent();
    double LeastStrain=DBL_MAX,LeastWork=DBL_MAX;
    for(int k=0;k<3;++k) for(double Side:{-1.,1.}) {
        const double Level=Middle[k]*Side+Half[k]+FSkinPlane::Clearance;
        V Trial[3];
        double Work=0.;
        bool Clear=true;
        for(int j=0;j<3;++j) {
            V Point=Goal[j];
            Point[k]+=Side*FMath::Max(.0,Level-Side*Point[k]);
            // Project onto the nearest side occupied at the start.
            // Retaining that half-space certifies the whole chord.
            double Best=DBL_MAX;
            for(int d=0;d<3;++d) {
                const double Delta=Old[j][d]-Middle[d];
                if(FMath::Abs(Delta)<Half[d]) continue;
                const double Sign=FMath::Sign(Delta);
                if(k==d&&Sign!=Side) continue;
                const double Stop=FMath::Min(FMath::Abs(Delta),Half[d]+FSkinPlane::Clearance);
                const double Shift=FMath::Max(.0,Stop-Sign*(Point[d]-Middle[d]));
                if(Shift>=Best) continue;
                V P=Point;
                P[d]+=Sign*Shift;
                if(V::DistSquared(P,Old[j])>V::DistSquared(Offered[j],Old[j])+1.e-6) continue;
                if(!Allowed(j,P)) continue;
                Trial[j]=P;
                Best=Shift;
            }
            if(Best==DBL_MAX) {Clear=false;break;}
            Work+=V::DistSquared(Trial[j],Goal[j]);
        }
        if(!Clear) continue;
        // A cheap push through the short end can still draw the
        // opposite corner away. Prefer the least unpaid strain.
        double Strain=0.;
        for(int j=0;j<3;++j)
            Strain+=FMath::Max(.0,V::DistSquared(Trial[j],Trial[(j+1)%3])-Span2[j]);
        if(Strain>LeastStrain||(Strain==LeastStrain&&Work>=LeastWork)) continue;
        LeastStrain=Strain; LeastWork=Work;
        for(int j=0;j<3;++j) Recovered[j]=Trial[j];
    }
    return LeastWork<DBL_MAX;
}

void FCreature::SlideHide(FStreet& Street,const FScan& D,const FTransform& Before,TConstArrayView<V> FreeSurface)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_SlideHide);
    const auto* Last=Hide->GetProcMeshSection(0);
    if(!Last||Last->ProcVertexBuffer.Num()!=Pose.Num()||!Last->SectionLocalBox.IsValid) return;
    // Keep the pressure fit and all physical contacts for a distant
    // opponent. The extra triangle pass can spend longer on a fallen
    // lead beside a tiny rival than on the entire block around it.
    const bool Distant=(this==&Street.Rival||this==&Street.Scout)&&Street.Tune.ContactDetail>0.f&&
        FreeRadius()<V::Dist(Pos(),Street.Camera)*FMath::Sin(FMath::DegreesToRadians(.5*Street.Tune.ContactDetail));
    const auto& Faces=Tendon->IsVisible()?D.Extended:D.Index;
    const int Common=FMath::Min(Faces.Num(),Last->ProcIndexBuffer.Num());
    if(!Common) return;
    if(this==&Street.Player&&Street.InspectLimbTravel()) UE_LOG(LogTemp,Display,TEXT("Skin sweep %d previous %d triangles %d"),Street.Frame-48,SkinStep-48,Common/3);
    const FTransform& Now=Hide->GetComponentTransform();
    const FBox Offered=FBox(Pose.GetData(),Pose.Num()).TransformBy(Now);
    const auto* History=LastPrint();
    FBox Path=Last->SectionLocalBox.TransformBy(Before)+Offered;
    if(History) Path+=History->Bounds.TransformBy(Before);
    FBox Searched=Path;
    FLimbReceivers Receivers;
    Receivers.Capture(Street,*this,Before.GetLocation());
    FLimbReceivers::FHits Hits;
    Receivers.Query(*this,Path.GetCenter(),Path.GetExtent(),Hits);
    const bool Report=this==&Street.Player&&(Street.InspectLimbTravel()||(Street.Review&&(Street.Demolition||Street.CounterRun||Street.TitanRun)));
    if(Hits.IsEmpty()&&!Report) return;
    constexpr int Batch=FScan::SweepBatch;
    const int Count=FMath::DivideAndRoundUp(Common,Batch);
    TArray<FBox> Groups;
    // A bit per triangle within each 48-face group. Build the tight
    // world sweep only when a receiver actually reaches the group.
    TArray<FBox> Sweeps;
    TArray<uint64> Cached;
    // Atlas neighbours share most corners. Keep the two receiver-space
    // endpoints for this hull until a slide changes the welded corner.
    struct FCornerStroke { V Old,Next; uint32 Outside; bool Priced; };
    TArray<FCornerStroke> Strokes;
    TArray<int> Tags;
    int HullTag=0;
    TArray<V> Start,End;
    auto Prepare=[&]() {
        Start.SetNumUninitialized(Pose.Num());
        End.SetNumUninitialized(Pose.Num());
        // Capture the immutable section on the game thread. Finish every
        // endpoint before reducing shared corners into their sweep bounds.
        const auto SweepPoints=MakeConstArrayView(Last->ProcVertexBuffer);
        const FTransform SweepOld=Before,SweepNow=Now;
        ParallelFor(TEXT("SkinSweepPoints"),Pose.Num(),2048,[&](int i) {
            Start[i]=SweepOld.TransformPosition(FPrint::Position(History,SweepPoints,i));
            End[i]=SweepNow.TransformPosition(Pose[i]);
        });
        for(const auto& Seam:SeamSources) Start[Seam.X]=Start[Seam.Y];
        Sweeps.SetNumUninitialized(Common/3);
        Strokes.SetNumUninitialized(Pose.Num());
        Tags.SetNumZeroed(Pose.Num());
        Cached.Init(0,Count);
        Groups.SetNumUninitialized(Count);
        ParallelFor(TEXT("SkinSweepBounds"),Count,48,[&](int g) {
            FBox Group(ForceInit);
            for(int Id:D.StrokeCorners(g*Batch,Common)) {
                Group+=Start[Id];
                Group+=End[Id];
            }
            Groups[g]=Group;
        });
    };
    // Move all copies of the same point on the UV chart. Invalidate
    // every adjacent group, even when it has already cleared a rail.
    static_assert(Batch/3<=64);
    TArray<uint64> Active,Dirty;
    TArray<int,TInlineAllocator<128>> Revisit;
    Active.Init(~uint64(0),Count);
    Dirty.Init(0,Count);
    TMap<int,FSkinPlanes> Contacts;
    TArray<V> Unloaded;
    TArray<UPrimitiveComponent*> Holder;
    int ChangedCorners=0,Released=0;
    struct FPawSlip {
        int Changes,Vertex;
        double Gap2;
        UPrimitiveComponent* Source;
    };
    TArray<FPawSlip,TInlineAllocator<4>> PawSlip;
    if(Street.CoverRun&&Street.Review&&!Street.Stress&&Street.Frame>=49&&this==&Street.Player&&UsesPads())
        PawSlip.SetNumZeroed(4);
    const double SkinScale=Now.GetScale3D().X;
    const double Stretch=Street.Tune.FibreStretch;
    const double Draw=SkinScale*.21*(Stretch-1.);
    // A paid stop may pin the underside of an entire compressed body.
    // Peel when even a full roll cannot bring this seat back to the
    // uncompressed pose. The last pressure imprint cannot enlarge it.
    const FBox FreeShape=FreeSurface.IsEmpty()?Offered:
        FBox(FreeSurface.GetData(),FreeSurface.Num()).TransformBy(Now);
    const FBox ReachBox=FreeShape.ExpandBy(FreeRadius()*(2.+FScan::SeatReach(Stretch)));
    const bool WebActive=this==&Street.Player&&UsesPads()&&Street.Web.Opening>0.;
    auto Dorsal=[&](int Id){return WebActive&&D.P[Id].Z>.91&&D.P[Id].X<1.;};
    auto FibreSpan2=[&](int Id,int Other,double RestSquared) {
        // A deployed fold has the same available material during the
        // contact sweep as it did while spreading across the ribs.
        // A raised shoulder still seats against a moving edge. The extra
        // draw allowance belongs only to a hide carrying the sail.
        const double Limit2=FStreet::FWeb::SkinSail&&Dorsal(Id)?FStreet::FWeb::SpanLimit2(RestSquared):Stretch*Stretch*RestSquared+.000036;
        const double Reach=SkinScale*(.079+FMath::Sqrt(Limit2));
        return FMath::Max(Reach*Reach,V::DistSquared(Unloaded[Id],Unloaded[Other]));
    };
    auto FibreRadius2=[&](int Id,const auto& Link) {
        return FibreSpan2(Id,Link.Vertex,Link.RestSquared);
    };
    struct FDrawLink { int Vertex; int Toe; };
    TArray<FDrawLink,TInlineAllocator<128>> Drawn;
    auto MoveCorner=[&](int Id,V Goal,UPrimitiveComponent* Surface) {
        const FIntPoint Fan=D.Fan[Id];
        if(!ReachBox.IsInsideOrOn(Goal)&&ReachBox.ComputeSquaredDistanceToPoint(Goal)>
           ReachBox.ComputeSquaredDistanceToPoint(Unloaded[Id])) {
            Contacts.Remove(Fan.X);
            Goal=Unloaded[Id];
            Surface=nullptr;
            ++Released;
        }
        if(V::DistSquared(Goal,End[Id])<1.e-8) return false;
        Path+=Goal;
        for(int k=Fan.X;k<Fan.Y;++k) {
            const int Face=D.Adjacent[k]*3;
            if(Face<Common) {
                const int Group=Face/Batch;
                const uint64 Bit=uint64(1)<<((Face%Batch)/3);
                Cached[Group]&=~Bit;
                Dirty[Group]|=Bit;
                // Later receivers in this pass must see the moved
                // face whenever the original group was active.
                if(Active[Group]) Active[Group]|=Bit;
                Groups[Group]+=Goal;
            }
        }
        const V Local=Now.InverseTransformPosition(Goal);
        int Copy=Id;
        do {
            End[Copy]=Goal;
            Tags[Copy]=0;
            Pose[Copy]=Local;
            if(Report) Holder[Copy]=Surface;
            Copy=D.NextCopy[Copy];
        } while(Copy!=Id);
        return true;
    };
    auto Slide=[&](int Id,V Axis,double Push,bool Fixed,bool SamePlane,bool FoldSeat,bool Wire,const int* CableFace,bool Together,V Slip,UPrimitiveComponent* Surface,auto&& Refit) {
        const FIntPoint Fan=D.Fan[Id];
        V Goal=End[Id]+Axis*Push+Slip;
        // A neighbouring face can otherwise slide this corner back
        // through a cable. Retain its swept plane only if the material
        // point's old position is a feasible fallback. A wire sweeping
        // into a stationary paw must still carry that paw along.
        if(!Slip.IsZero()) if(const auto* Supports=Contacts.Find(Fan.X)) {
            for(const auto& Seat:*Supports) if((Seat.Normal|Goal)<Seat.Height) {
                Goal-=Slip;
                break;
            }
        }
        const double Level=Goal|Axis;
        // All three corners under the same wire share its support.
        // Pulling the first corner ahead of two as-yet unprocessed
        // neighbours is translation, not a strain on those fibres.
        auto Overdrawn=[&]() {
            if(V::DistSquared(Goal,Unloaded[Id])<=Draw*Draw) return false;
            for(int i=D.StretchOffset[Id];i<D.StretchOffset[Id+1];++i) {
                const auto& Link=D.StretchEdges[i];
                if(!(Tendon->IsVisible()?Link.Open:Link.Closed)) continue;
                V Peer=End[Link.Vertex];
                if(CableFace) for(int j=0;j<3;++j) if(D.Fan[CableFace[j]]==D.Fan[Link.Vertex]) {
                    const double Lift=FMath::Max(.0,Level-(Peer|Axis));
                    Peer+=Axis*Lift;
                    // A hook and its backing act together. Predict its
                    // neighbour on the same ramp as the current corner.
                    if(!Wire&&Lift>.0001) if(const auto* Stops=Contacts.Find(D.Fan[Link.Vertex].X))
                        Peer=SlideOnSkinPlanes(*Stops,Start[Link.Vertex],Peer,Axis,
                            FMath::Max(Lift*Lift,V::DistSquared(Start[Link.Vertex],End[Link.Vertex])),Unloaded[Link.Vertex],Draw);
                    break;
                }
                if(V::DistSquared(Goal,Peer)>FibreRadius2(Id,Link)) return true;
            }
            return false;
        };
        // Only a cable can keep its no-slip seat. Check the hook
        // after sliding against any existing supports below.
        const bool Stuck=Wire&&CableFace&&!Overdrawn();
        const V BeforeSupports=Goal;
        // Another body can press this face back into a loose slab.
        // Keep a support shared by both poses for this sweep only.
        // The pad can still slide, peel over a lip or exhaust its draw.
        const bool WithinSeat=Slip.IsZero()&&((SamePlane&&V::DistSquared(Goal,Unloaded[Id])<=Draw*Draw)||
            (FoldSeat&&!Overdrawn()));
        if(Fixed||((Stuck||WithinSeat)&&(Start[Id]|Axis)>=Level)) {
            // Alternating projections onto a cap and its post can
            // walk a corner away from its neighbours. Once the fold
            // is taut, project the free position against all supports
            // together. The previous position remains feasible.
            // The first pull from the free pose already paid for its
            // rim slide from this stroke. Folding it back onto the normal
            // while its neighbours await projection traps the entire toe.
            const bool FirstPeel=!Slip.IsZero()&&End[Id]==Unloaded[Id]&&!Contacts.Contains(Fan.X);
            auto& FixedSeats=Contacts.FindOrAdd(Fan.X);
            if(Fixed&&!FirstPeel&&Overdrawn()) {
                // A fixed deck can be the last receiver this tick. Releasing
                // straight to the free pose can tear the other end off a
                // moving rail with no remaining pass to restore the stroke.
                V Pressed=Goal;
                Goal=Unloaded[Id];
                HoldSkinPoint(FixedSeats,Start[Id],Goal,Axis,Level);
                FitSkinPlanes(FixedSeats,Start[Id],Pressed);
                Goal=FLimbMotion::ReleaseSeat(Pressed,Goal,[&](auto Allow) {
                    const bool Open=Tendon->IsVisible();
                    for(int i=D.StretchOffset[Id];i<D.StretchOffset[Id+1];++i) {
                        const auto& Link=D.StretchEdges[i];
                        if(!(Open?Link.Open:Link.Closed)) continue;
                        const int Other=Link.Vertex;
                        if(V::DistSquared(End[Other],Unloaded[Other])>Draw*Draw)
                            Allow(End[Other],FibreRadius2(Id,Link));
                    }
                });
            } else HoldSkinPoint(FixedSeats,Start[Id],Goal,Axis,Level);
        }
        else if(const auto* Supports=Contacts.Find(Fan.X)) {
            // A falling plate can press this corner against pavement.
            // Slide along the plate to keep the existing solid contact.
            // If the gap closes, a nearly opposing pair of normals must
            // not send the corner farther than its available stroke.
            const double Travel2=FMath::Max(Push*Push,V::DistSquared(Start[Id],End[Id]));
            Goal=SlideOnSkinPlanes(*Supports,Start[Id],Goal,Axis,Travel2,Unloaded[Id],Draw);
        }
        // A sweep is a no-slip constraint only while the fibres
        // connecting this point to its loaded neighbours can hold.
        // Test the entire welded fan, including the other UV island.
        const V BeforeRefit=Goal;
        if(!Fixed&&!Together&&(!Stuck||Goal!=BeforeSupports)&&Overdrawn()) {
            const V Fitted=Refit(Unloaded[Id],Goal,Draw,Contacts.Find(Fan.X),Stuck);
            if(!Stuck||Fitted!=Goal) ++Released;
            Goal=Fitted;
        }
        if(!MoveCorner(Id,Goal,Surface)) return false;
        if(!PawSlip.IsEmpty()&&BeforeRefit!=Goal&&D.P[Id].Z<.178&&D.Weights[Id].A<24) {
            const int Bone=D.Bones[Id].R;
            if(Bone>=3&&Bone<=12&&Bone%3==0&&!(Severed&(1<<(Bone/3-1)))) {
                auto& Sample=PawSlip[Bone/3-1];
                ++Sample.Changes;
                const double Gap2=V::DistSquared(BeforeRefit,Goal);
                if(Gap2>Sample.Gap2) {Sample.Vertex=Id;Sample.Gap2=Gap2;Sample.Source=Surface;}
            }
        }
        // A corner can remain seated on a sliding face after release
        // because its relaxed triangle cuts the solid. Spread that pull
        // like a fixed stop. The cylindrical sweep seats each seam
        // around the shaft and allows it to slip round the far side.
        if(!Wire&&V::DistSquared(End[Id],Unloaded[Id])>Draw*Draw) Drawn.Add({Id,0});
        else if(!Wire&&Fixed&&UsesPads()&&!Curl&&!D.Bones.IsEmpty()) {
            // Even a short stop can exhaust a short fibre. Let the
            // existing transfer pay just the excess within this free paw.
            const int Toe=D.Bones[Id].R;
            if(Toe>=3&&Toe<=12&&Toe%3==0&&!(Severed&(1<<(Toe/3-1)))&&!Pads[Toe/3-1].Support.IsValid())
                Drawn.Add({Id,Toe});
        }
        return true;
    };
    struct FHookSeat {
        UPrimitiveComponent* Slab;
        V A,B;
        FBox Box;
        const FExposedBar* Bar;
        int Ring;

        // A hook travels with its slab and also bends at the anchor.
        // Look for a tangent in the translating frame. Test the actual
        // endpoints as well, allowing for the arc between the two poses.
        bool CarriedSeat(const FStreet& S,const V* Free,TConstArrayView<V> Pressed,FSkinPlane& Stop,double& GaugeHeight) const {
            const auto* Carrier=S.RigidReceivers.Find(Slab);
            if(!Carrier||!Carrier->Continuous||Carrier->Step!=S.Frame) return false;
            const auto& Frame=Slab->GetComponentTransform();
            const auto& From=Bar->BendFrame==S.Frame?Bar->PriorBend:Bar->Bend;
            const V Pivot=Bar->Rest[0];
            auto Prior=[&](int i) {
                const V P=Frame.TransformPosition(Pivot+From.RotateVector(Bar->Rest[i]-Pivot));
                return Carrier->Start.TransformPosition(Carrier->End.InverseTransformPosition(P));
            };
            const V OldA=Prior(Ring-1),OldB=Prior(Ring);
            const V Advance=((A-OldA)+(B-OldB))*.5;
            if(Advance.IsNearlyZero()) return false;
            const V Relative[]={Free[0]+Advance,Free[1]+Advance,Free[2]+Advance,Free[3],Free[4],Free[5]};
            if(!HoldSkinPatch(*this,Box,Relative,Pressed,Stop,.55)) return false;

            // If M bounds endpoint acceleration over the step, the
            // chord can miss the arc by M*t*(1-t)/2. The two gaps
            // interpolate linearly. Their square roots must add to
            // at least sqrt(M/2) to cover the error at every t.
            const double Turn=Carrier->End.GetRotation().AngularDistance(Carrier->Start.GetRotation());
            const double Bend=Bar->Bend.AngularDistance(From);
            const double Reach=FMath::Max(V::Distance(Bar->Rest[Ring-1],Pivot),V::Distance(Bar->Rest[Ring],Pivot));
            const double Base=V::Distance(Frame.TransformPosition(Pivot),Carrier->End.GetLocation());
            const double Acceleration=Base*Turn*Turn+
                Reach*Frame.GetScale3D().GetAbsMax()*FMath::Square(Turn+Bend);
            const V N=Stop.Normal;
            const double Initial=FMath::Max(OldA|N,OldB|N)+FExposedBar::Radius;
            const double Gap=FMath::Min3(Free[0]|N,Free[1]|N,Free[2]|N)-Initial;
            if(Gap<0.) return false;
            const double Extra=FMath::Max(.0,FMath::Sqrt(.5*Acceleration)-FMath::Sqrt(Gap));
            GaugeHeight=FMath::Max(A|N,B|N)+FExposedBar::Radius+Extra*Extra+.0001;
            Stop.Height=FMath::Max(Stop.Height,GaugeHeight);
            return FMath::Min3(Free[3]|N,Free[4]|N,Free[5]|N)>=Stop.Height-.00001;
        }

        double PhiWithNormal(V At,Chaos::FVec3& Out) const {
            const V Radial=At-FMath::ClosestPointOnSegment(At,A,B);
            const double Distance=Radial.Size();
            Out=Chaos::FVec3(Distance>UE_SMALL_NUMBER?Radial/Distance:V::ZeroVector);
            return Distance-FExposedBar::Radius;
        }
    };
    TArray<FHookSeat,TInlineAllocator<24>> Hooks;
    FBox HookBounds(ForceInit);
    // A cable can sweep a fold across a new pavement face on the
    // last moving pass. Finish just the faces it disturbed against
    // fixed geometry. Never pull the same fold through it again.
    constexpr int MovingPasses=5;
    for(int Pass=0;Pass<=MovingPasses;++Pass) {
        bool Moved=false;
        for(const auto& Hit:Hits) {
            if(Pass==MovingPasses&&Hit.Motion) continue;
            if(Distant&&!Hit.Motion) continue;
            auto* Rigid=Hit.Surface->GetBodyInstance(NAME_None,true,Hit.Slot);
            if(!Rigid||(!Hit.Motion&&Rigid->IsInstanceSimulatingPhysics())) continue;
            const bool Post=Hit.StaticPost();
            auto* MovingPart=Hit.Motion?Street.RigidReceivers.Find(Hit.Surface):nullptr;
            const auto* Piece=Hit.Motion?Street.Parts.Find(Hit.Surface):nullptr;
            // The analytic sweep applies to any cylinder. Only a
            // tensioned wire can pull a fold along with the receiver.
            // A loose iron crossarm has finite ends and must release
            // stretched material just like a rotating piece of plate.
            // A live signal span moves before it becomes loose debris.
            // Keep the round sweep during that bend, including on the
            // cantilever. Only an actual cable can tow the loaded skin.
            const int* Signal=(Hit.Motion||Post)?Street.SignalParts.Find({Hit.Surface,Hit.Slot}):nullptr;
            const bool Cable=(MovingPart&&MovingPart->Cable)||
                (Signal&&Street.Crossings[*Signal].Carries(Hit.Surface,Hit.Slot));
            const bool Wire=Cable||(Piece&&Piece->RoundShaft())||(Signal&&Hit.Motion&&RoundPost(Hit.Surface));
            const bool RollEdge=Piece&&Piece->Soffit();
            // A fallen crown keeps the same tapered stems as a detached fork.
            const bool Bough=Piece&&Piece->Kind==FPart::Loose&&
                (Piece->Finish==TEXT("bough")||(Piece->Finish==TEXT("bark")&&Piece->TreeForks))&&
                UsesPads()&&!Curl&&!D.Bones.IsEmpty();
            FSkinBlow SkinBlow;
            // A loose fragment that fits across the palm gets one
            // swept impulse. Keep the full solve for live signal spans,
            // bonded masonry, planted supports and anything being held.
            // The rigid core and any cable joints still run in Chaos.
            const bool SweptChip=Piece&&MovingPart&&PhysicalMass()>=Street.Tune.PanelMass&&
                Piece->CanNudge(Hit.Surface,PhysicalMass())&&Piece->Size.GetMax()<Radius()*PadScale(1.)&&
                !Signal&&!Street.BrickJoints.Contains(Hit.Surface)&&Hit.Surface!=Street.Held&&Hit.Surface!=Grip.Get()&&
                !Plants.ContainsByPredicate([&](const auto& Seat){return Seat.Floor.Get()==Hit.Surface;});
            const bool Unpaid=Pass==0&&MovingPart&&(!Cable||SweptChip)&&Piece&&
                !(MovingPart->ShaftPaid&Street.ShaftShare(*this))&&Hit.Surface!=Street.Held&&Hit.Surface!=Grip.Get();
            const bool IncomingRail=Unpaid&&Wire&&Piece->Kind==FPart::Loose;
            const bool LightPiece=Unpaid&&(Piece->Glazing()||Piece->Product())&&Piece->CanNudge(Hit.Surface,PhysicalMass());
            if(SweptChip&&!Unpaid) continue;
            const bool IncomingStroke=SweptChip||(Unpaid&&(Piece->LooseCut()||LightPiece)&&
                !Plants.ContainsByPredicate([&](const auto& Seat){return Seat.Floor.Get()==Hit.Surface;}));
            if(Distant&&!IncomingRail&&!IncomingStroke) continue;
            Receivers.Visit(Hit,*Rigid,[&](const auto& Hull,const FTransform& Frame,const FBox& Box,const FLimbMotion* TravelPose) {
                // The first touch often happens before the line starts
                // moving. The cable has the same limited purchase then
                // as it does on the return stroke.
                const FLimbMotion Stationary(Frame,Frame);
                if(Cable&&!TravelPose) TravelPose=&Stationary;
                TOptional<FShaftSweep> Shaft;
                if(TravelPose&&TravelPose->Start.GetScale3D()==V::OneVector) {
                    if(Wire) Shaft.Emplace(*TravelPose,Box);
                    else {
                        // Reject skin outside a spinning rail's path before
                        // subdividing the turn. The box and its sharp ends
                        // still get the normal hull test. Allow the 0.02 cm
                        // chord error in the broad phase.
                        V Extent=Box.Min.GetAbs().ComponentMax(Box.Max.GetAbs());
                        int Along=Extent.Y>Extent.X?1:0;
                        if(Extent.Z>Extent[Along]) Along=2;
                        const double Longest=Extent[Along];
                        Extent[Along]=0.;
                        if(Longest*Longest>9.*Extent.SizeSquared()) Shaft.Emplace(*TravelPose,Box,Along,.021);
                    }
                }
                const FBox Region=Shaft?Shaft->Travel():TravelPose?TravelPose->Swept(Box):Box.TransformBy(Frame);
                if(!Region.Intersect(Path)||(Shaft&&!Shaft->MayReach(Path))) return;
                if(Start.IsEmpty()) {
                    Prepare();
                    Unloaded=End;
                    if(Report) Holder.SetNumZeroed(End.Num());
                }
                const auto& Prior=TravelPose?TravelPose->Start:Frame;
                const V Backing=Prior.InverseTransformVectorNoScale(Pos()-Frame.GetLocation());
                V JacketA=V::ZeroVector,JacketB=V::ZeroVector,SkinRoot=V::ZeroVector;
                // An ankle and the chest can pass on opposite sides
                // of a post. Use the same backing as the pressure solve
                // for both fixed and moving shafts. Only a wire can tow.
                const bool FixedShaft=Post&&!Wire;
                const V HalfBox=Box.Min.GetAbs().ComponentMax(Box.Max.GetAbs());
                const double WireRadius=Wire&&Shaft?Shaft->Radius:FMath::Max(HalfBox.X,HalfBox.Y);
                if(FixedShaft||(Wire&&Shaft)) {
                    const V Run=Frame.GetRotation().GetAxisZ()*(FixedShaft?HalfBox.Z:Shaft->Half);
                    JacketA=Now.InverseTransformPosition(Frame.GetLocation()-Run);
                    JacketB=Now.InverseTransformPosition(Frame.GetLocation()+Run);
                    SkinRoot=Now.InverseTransformPosition(Pos());
                }
                ++HullTag;
                // Preserve the separate analytic shaft tests. For every
                // other convex bound each corner in receiver space. Its
                // stroke is at most twice the larger world radius R.
                // Travel(R,2R) = R*Travel(1,2). All sampled chords lie
                // inside the endpoint box expanded by this arc bound.
                const bool LocalTest=!Wire&&!Post;
                FLimbMotion::FKnots Knots(TravelPose);
                const double Arc=TravelPose&&LocalTest ? .125*TravelPose->Travel(1.,2.,&Knots).Bend*
                    FMath::Max(1.,Prior.GetScale3D().GetAbsMax()) : 0.;
                // The bounding box around a slanted fracture can reach
                // the entire animal while the actual stone misses it.
                // Keep extra separating directions in the corner mask.
                // Bound each against the original vertices, including
                // the wrapper scale and collision margin. Omitting a
                // direction only sends more faces to the full test.
                FSkinPlane Planes[25];
                const int PlaneCount=LocalTest||Wire?FSkinPlane::Supports(Hull,Planes):0;
                FConvexSkinProbe Jacket;
                bool NeedJacket=TravelPose!=nullptr;
                // Test whole 48-face batches against the receiver face
                // nearest the trunk. Project their world bounds into
                // both support frames. Travel bounds the curve between
                // those endpoints, including linear changes of scale.
                const V Centre=Path.GetCenter();
                const V OldOrigin=Prior.GetLocation(),NewOrigin=Frame.GetLocation();
                const V OldCentre=Prior.InverseTransformPosition(Centre);
                const V NewCentre=Frame.InverseTransformPosition(Centre);
                FSkinPlane Separator{V::ZeroVector,0.};
                double Best=-DBL_MAX;
                auto Prefer=[&](FSkinPlane Face) {
                    const double Gap=FMath::Min(OldCentre|Face.Normal,NewCentre|Face.Normal)-Face.Height;
                    if(Gap>Best) {Best=Gap;Separator=Face;}
                };
                if(LocalTest) {
                    for(int i=0;i<3;++i) {
                        V Axis=V::ZeroVector; Axis[i]=1.;
                        Prefer({Axis,Box.Max[i]});
                        Prefer({-Axis,-Box.Min[i]});
                    }
                }
                // The corner mask always includes the box axes. A corner
                // outside the box can omit the other supporting planes.
                const double BoxGap=Best;
                if(LocalTest) for(int i=0;i<PlaneCount;++i) Prefer(Planes[i]);
                const bool BoxPlane=LocalTest&&Best==BoxGap;
                const V OldAxis=Prior.TransformVectorNoScale(Separator.Normal/Prior.GetScale3D());
                const V NewAxis=Frame.TransformVectorNoScale(Separator.Normal);
                const V OldAbs=OldAxis.GetAbs(),NewAbs=NewAxis.GetAbs();
                const FBox Bounded=Path.ExpandBy(.25);
                const double Reach=Bounded.GetExtent().Size();
                const double RadiusBound=Reach+FMath::Max(V::Dist(Centre,OldOrigin),V::Dist(Centre,NewOrigin));
                const double Padding=TravelPose?.125*TravelPose->Travel(RadiusBound,
                    2.*Reach+V::Dist(OldOrigin,NewOrigin),&Knots).Bend:0.;
                const double Height=Separator.Height+Padding+.002;
                const auto Clear=[&](const FBox& Group,double Extra=0.) {
                    const V Mid=Group.GetCenter(),Half=Group.GetExtent();
                    return ((Mid-OldOrigin)|OldAxis)-(Half|OldAbs)>Height+Extra&&
                        ((Mid-NewOrigin)|NewAxis)-(Half|NewAbs)>Height+Extra&&Bounded.IsInsideOrOn(Group);
                };
                auto Corner=[&](int Id)->const FCornerStroke& {
                    auto& C=Strokes[Id];
                    if(Tags[Id]!=HullTag) {
                        Tags[Id]=HullTag;
                        C.Old=Prior.InverseTransformPosition(Start[Id]);
                        C.Next=Frame.InverseTransformPosition(End[Id]);
                        C.Outside=0;
                        C.Priced=false;
                        if(LocalTest) {
                            const V Low=C.Old.ComponentMin(C.Next),High=C.Old.ComponentMax(C.Next);
                            const V Far=Low.GetAbs().ComponentMax(High.GetAbs());
                            const double Coarse=Arc*(Far.X+Far.Y+Far.Z);
                            double Margin=.002+Coarse;
                            if(Coarse>.02) {
                                // Bound this point's own arc. The frame
                                // translation cancels in the relative
                                // stroke. All sampled chords lie in the
                                // same expanded support half-space.
                                const V A=Start[Id]-Prior.GetTranslation();
                                const V B=End[Id]-Frame.GetTranslation();
                                Margin=.002+.125*TravelPose->Travel(FMath::Sqrt(FMath::Max(
                                    A.SizeSquared(),B.SizeSquared())),V::Dist(A,B),&Knots).Bend;
                            }
                            C.Outside=uint8(int(High.X<Box.Min.X-Margin) | ((Low.X>Box.Max.X+Margin)<<1) |
                                ((High.Y<Box.Min.Y-Margin)<<2) | ((Low.Y>Box.Max.Y+Margin)<<3) |
                                ((High.Z<Box.Min.Z-Margin)<<4) | ((Low.Z>Box.Max.Z+Margin)<<5));
                            // Flag if the bound also proves that Hold would
                            // use the very same single straight chord.
                            if(Coarse<.02) C.Outside|=64;
                            if(!(C.Outside&63)) for(int j=0;j<PlaneCount;++j) {
                                const auto& Face=Planes[j];
                                if(FMath::Min(C.Old|Face.Normal,C.Next|Face.Normal)>Face.Height+Margin)
                                    C.Outside|=uint32(128)<<j;
                            }
                        }
                    }
                    return C;
                };
                const int Visits=Pass?Revisit.Num():Count;
                for(int n=0;n<Visits;++n) {
                    const int g=Pass?Revisit[n]:n;
                    if(!Groups[g].Intersect(Region)||(LocalTest&&Clear(Groups[g]))||
                        (Shaft&&!Shaft->MayReach(Groups[g]))) continue;
                    const int Limit=FMath::Min((g+1)*Batch,Common);
                    for(int t=g*Batch;t<Limit;t+=3) {
                        uint64 Bit=uint64(1)<<((t-g*Batch)/3);
                        if(!(Active[g]&Bit)) {
                            // A slide can wake a later face in this same
                            // group. Read the live mask at each skip.
                            const uint64 Remaining=Active[g]&~(Bit-1);
                            if(!Remaining) break;
                            const int NextFace=int(FMath::CountTrailingZeros64(Remaining));
                            t=g*Batch+3*NextFace;
                            if(t>=Limit) break;
                            Bit=uint64(1)<<NextFace;
                        }
                        FBox& Sweep=Sweeps[t/3];
                        if(!(Cached[g]&Bit)) {
                            Sweep=FBox(ForceInit);
                            for(int j=t;j<t+3;++j) {
                                Sweep+=Start[Faces[j]];
                                Sweep+=End[Faces[j]];
                            }
                            Cached[g]|=Bit;
                        }
                        if(!Sweep.Intersect(Region)||(Shaft&&!Shaft->MayReach(Sweep))) continue;
                        // A sloping slab can reach a whole group but miss
                        // most of its faces. Use the same swept bound on
                        // each face. Allow the full 0.02 cm chord tolerance
                        // plus roundoff before skipping all three corners.
                        if(BoxPlane&&Clear(Sweep,.0201)) continue;
                        const auto& P0=Corner(Faces[t]);
                        const auto& P1=Corner(Faces[t+1]);
                        const auto& P2=Corner(Faces[t+2]);
                        const uint32 Flags=P0.Outside&P1.Outside&P2.Outside;
                        if(Flags&~uint32(64)) continue;
                        const V A[3]={P0.Old,P1.Old,P2.Old};
                        const V B[3]={P0.Next,P1.Next,P2.Next};
                        if(SweptChip&&TravelPose) {
                            for(int j=0;j<3;++j) {
                                const int Id=Faces[t+j];
                                // Adjacent faces reuse the exact same
                                // relative ray. Pay it once per hull.
                                if(Strokes[Id].Priced||End[Id]!=Unloaded[Id]) continue;
                                Strokes[Id].Priced=true;
                                SkinBlow.MeasureCut(*TravelPose,Knots,Hull,Box,A[j],B[j],Start[Id],Unloaded[Id]);
                            }
                            if(SkinBlow.Advance>0.) return;
                            continue;
                        }
                        // A sheet sliding around a post has a single
                        // loaded side. Pick the entry tangent nearest
                        // the core, keeping the previous corners clear.
                        // Leave the actual cap and bevel to the hull.
                        FSkinPlane Wall{V::ZeroVector,-DBL_MAX};
                        V ToeSide=Backing;
                        if(FixedShaft||(Wire&&Shaft)) {
                            const V Base=JacketCore(*this,D,Faces.GetData()+t,SkinRoot,JacketA,JacketB,WireRadius/SkinScale);
                            if(Base!=SkinRoot)
                                ToeSide=Prior.InverseTransformVectorNoScale(Now.TransformPosition(Base)-Frame.GetLocation());
                        }
                        if(FixedShaft) {
                            CablePlane(Stationary,Box,A,B,Wall,ToeSide);
                            // Give the arriving fold the same clearance as
                            // the steel contact solve. Leaving it exactly
                            // tangent strands it on this generator next tick.
                            if(Wall.Height!=-DBL_MAX) Wall.Height+=.55;
                        }
                        // Keep the loose jacket's roll out of the endpoint
                        // correction. A tangent from just the first rotating
                        // substep can otherwise pin one corner for a frame.
                        // Retain the finite hull sweep at caps and bends.
                        FSkinPlane JacketExit{V::ZeroVector,-DBL_MAX};
                        bool Pierced=false;
                        if(Wire) {
                            if(ClearCableStroke(*TravelPose,Box,A,B,JacketExit,ToeSide)) continue;
                            // A bending span also changes length. Its end
                            // caps require the full scaled hull sweep.
                            if(Shaft) TravelPose->HoldShaft(Box,A,B,Wall);
                        }
                        double CornerPush[3]{};
                        const bool ArcContact=Wall.Height==-DBL_MAX&&TravelPose&&!(Flags&64);
                        if(Wall.Height==-DBL_MAX) {
                            // Most nearby rubble clears the batch bounds.
                            // Only unpack the cooked faces when a triangle
                            // reaches the sweep. Keep them for its release.
                            if(NeedJacket) {
                                Jacket.Prepare(Hull);
                                NeedJacket=false;
                            }
                            auto SweepPatch=[&](const auto& Receiver) {
                                return ArcContact?TravelPose->Hold(Receiver,Box,A,B,Wall,CornerPush,
                                    MakeArrayView(Planes,PlaneCount),FSkinPlane::Clearance,&Knots):
                                    HoldSkinPatch(Receiver,Box,A,B,Wall);
                            };
                            if(!(Jacket.Faces.IsEmpty()?SweepPatch(Hull):SweepPatch(Jacket))) {
                                if(Bough||(!TravelPose&&!Post&&Pass+1<MovingPasses&&UsesPads()&&!D.Bones.IsEmpty())) {
                                    // A fork or pier can lie between all three corners.
                                    // Without an entry plane, recover only a live paw
                                    // still crossing this same finite member.
                                    const int PadBone=D.Bones[Faces[t]].R;
                                    const int LegId=PadBone/3-1;
                                    if(PadBone<3||PadBone>12||PadBone%3||(Severed&(1<<LegId))||
                                       D.Bones[Faces[t+1]].R!=PadBone||D.Bones[Faces[t+2]].R!=PadBone||
                                       !D.PadFace(t)||!Box.Intersect(FBox(B,3))||!Box.Intersect(FBox(A,3))) continue;
                                    V Mark;
                                    if(ProbeTriangle(Hull,B[0],B[1],B[2],Mark,.001)<=.001||
                                       ProbeTriangle(Hull,A[0],A[1],A[2],Mark,.001)<=.001) continue;
                                    if(!Bough) {
                                        V Offered[3],Seat[3];
                                        double Span2[3];
                                        for(int j=0;j<3;++j) {
                                            const int Id=Faces[t+j],Next=Faces[t+(j+1)%3];
                                            Offered[j]=Frame.InverseTransformPosition(Unloaded[Id]);
                                            Span2[j]=FibreSpan2(Id,Next,V::DistSquared(D.P[Id],D.P[Next]));
                                        }
                                        auto Allowed=[&](int j,V P) {
                                            const V WorldPoint=Frame.TransformPosition(P);
                                            if(const auto* Stops=Contacts.Find(D.Fan[Faces[t+j]].X))
                                                for(const auto& Stop:*Stops) if((WorldPoint|Stop.Normal)<Stop.Height-.0001) return false;
                                            return true;
                                        };
                                        if(FreeSeam(Box,A,B,Offered,Span2,Seat,Allowed)) {
                                            for(int j=0;j<3;++j) {
                                                const int Id=Faces[t+j];
                                                if(!MoveCorner(Id,Frame.TransformPosition(Seat[j]),Hit.Surface)) continue;
                                                Drawn.Add({Id,0});
                                                Moved=true;
                                                if(Report) ++ChangedCorners;
                                            }
                                        }
                                        continue;
                                    }
                                    // Keep the ankle where the tread solved it. Seat
                                    // the fold on its side within the available draw.
                                    const V Pad=Frame.InverseTransformPosition(Now.TransformPosition(
                                        Pads[LegId].Joint.TransformPositionNoScale(D.Pads[LegId]+Up*(.115-D.Pads[LegId].Z))));
                                    Chaos::FVec3 Axis;
                                    const double Gap=Hull.PhiWithNormal(Pad,Axis);
                                    if(Gap<=0.) continue;
                                    Wall={Axis,(Pad|Axis)-Gap};
                                    const double Seat=FMath::Min3(B[0]|Axis,B[1]|Axis,B[2]|Axis)-Wall.Height;
                                    if(Wall.SeatFold(Hull,Box,B,Pad,nullptr,Seat)<FSkinPlane::Clearance-Draw) continue;
                                    Wall.Height+=FSkinPlane::Clearance;
                                } else if(!Wire||Cable||!Shaft||!Piece||Piece->Kind!=FPart::Loose||
                                          !Shaft->SeatPierced(A,B,ToeSide,Wall)) continue;
                                Pierced=true; // existing overlap cannot earn a fresh impact
                            }
                        }
                        if(JacketExit.Height!=-DBL_MAX) Wall=JacketExit;
                        // A rolling shaft can fall back to the full swept hull at
                        // the cap. Only that sweep prices each corner separately.
                        // Jacket and pierced contacts supply one common plane.
                        const bool Priced=ArcContact&&!Pierced&&JacketExit.Height==-DBL_MAX;
                        bool Rounding=false;
                        if(!TravelPose&&!Post&&this==&Street.Player&&Street.Web.Opening>0.&&UsesPads()&&
                           Box.GetSize().GetMin()<=Draw) {
                            bool WebFold=true;
                            for(int j=t;j<t+3;++j) {
                                const V Bind=D.P[Faces[j]];
                                WebFold&=Bind.Z>.91&&Bind.X<1.;
                            }
                            if(WebFold) Rounding=FLimbMotion::FoldOverRim(Box,A,B,Frame.InverseTransformPosition(Pos()),Draw,Wall);
                        }
                        // A free paw can approach the back of a lip from
                        // beyond its end. Prefer the side carrying both
                        // joints if the whole stroke fits a shared tangent.
                        if(!TravelPose&&!Post&&!Rounding&&UsesPads()&&!Curl&&!D.Bones.IsEmpty()&&
                           Box.GetSize().GetMin()<=Draw) {
                            const int PadBone=D.Bones[Faces[t]].R;
                            const int LegId=(PadBone-1)/3;
                            if(PadBone>=3&&PadBone<=12&&PadBone%3==0&&!(Severed&(1<<LegId))&&
                               D.Bones[Faces[t+1]].R==PadBone&&D.Bones[Faces[t+2]].R==PadBone&&
                               !Pads[LegId].Support.IsValid()) {
                                const V Core=Frame.InverseTransformPosition(Pos());
                                const FBox Guard=Box.ExpandBy(FSkinPlane::Clearance);
                                FSkinPlane Rim=Wall;
                                const V Pad=Frame.InverseTransformPosition(Now.TransformPosition(
                                    Pads[LegId].Joint.TransformPositionNoScale(D.Pads[LegId]+Up*(.115-D.Pads[LegId].Z))));
                                if(FLimbMotion::FoldOverRim(Guard,A,B,Pad,Draw,Rim)) {
                                    const V Size=Guard.GetSize();
                                    const int Thin=Size.X==Size.GetMin()?0:Size.Y==Size.GetMin()?1:2;
                                    // The ankle can be farther along the
                                    // near face than the lip's tangent.
                                    // Its projected skin must stay within
                                    // the original distance to the joint.
                                    const double PadDepth=Rim.Height-(Pad|Rim.Normal);
                                    bool CanRound=(Core|Rim.Normal)>=Rim.Height&&
                                        Wall.Normal[Thin]*Rim.Normal[Thin]<=0.&&
                                        (Pad[Thin]>Guard.Max[Thin]?Core[Thin]>Guard.Max[Thin]:Core[Thin]<Guard.Min[Thin]);
                                    // Projection cannot lengthen a stroke
                                    // from the clear side. The two triangles
                                    // and every swept edge share this plane.
                                    for(int u=0;u<3&&CanRound;++u) {
                                        const int Id=Faces[t+u];
                                        const double Cost=Rim.Height-(B[u]|Rim.Normal);
                                        // A neighbour can already have seated this
                                        // corner. Only test corners we would move.
                                        if(Cost<.001) continue;
                                        CanRound=End[Id]==Unloaded[Id]&&!Contacts.Contains(D.Fan[Id].X)&&Cost<=Draw;
                                        if(!CanRound) break;
                                        if(Cost<2.*PadDepth) {CanRound=false;break;}
                                        const V Press=End[Id]+Frame.TransformVectorNoScale(Rim.Normal)*Cost;
                                        for(int k=D.StretchOffset[Id];k<D.StretchOffset[Id+1];++k) {
                                            const auto& Link=D.StretchEdges[k];
                                            if(!(Tendon->IsVisible()?Link.Open:Link.Closed)) continue;
                                            const int Other=Link.Vertex;
                                            if(D.Fan[Other]==D.Fan[Faces[t+(u+1)%3]]||D.Fan[Other]==D.Fan[Faces[t+(u+2)%3]]) continue;
                                            if(V::DistSquared(Press,End[Other])>FibreRadius2(Id,Link)) {CanRound=false;break;}
                                        }
                                    }
                                    if(CanRound) {Wall=Rim; Rounding=true;}
                                }
                            }
                        }
                        if(TravelPose&&!Wire&&!Pierced&&!(Flags&64)&&Box.GetSize().GetMin()<=Draw) {
                            V Used[3];
                            for(int j=0;j<3;++j) {
                                const int Id=Faces[t+j];
                                Used[j]=Frame.InverseTransformVectorNoScale(End[Id]-Unloaded[Id]);
                            }
                            auto Slack=[&](int j,V Diagonal) {
                                const int Id=Faces[t+j];
                                const V Axis=Frame.TransformVectorNoScale(Diagonal);
                                double LimitCm=Draw;
                                for(int i=D.StretchOffset[Id];i<D.StretchOffset[Id+1];++i) {
                                    const auto& Link=D.StretchEdges[i];
                                    if(!(Tendon->IsVisible()?Link.Open:Link.Closed)) continue;
                                    const V Edge=End[Id]-End[Link.Vertex];
                                    const double Surplus=FibreRadius2(Id,Link)-Edge.SizeSquared();
                                    const double Along=Edge|Axis;
                                    LimitCm=FLimbMotion::RimTravel(Surplus,Along,LimitCm);
                                    if(LimitCm<=0.) break;
                                }
                                return LimitCm;
                            };
                            Rounding=TravelPose->SweepRim(Box,A,B,Draw,Wall.Normal,CornerPush,Used,Slack);
                        }
                        if(TravelPose&&!Wire&&!Pierced&&!Post&&!Rounding&&Box.GetSize().GetMin()<=Draw&&
                           End[Faces[t]]==Unloaded[Faces[t]]&&End[Faces[t+1]]==Unloaded[Faces[t+1]]&&
                           End[Faces[t+2]]==Unloaded[Faces[t+2]])
                            Rounding=TravelPose->LiftedLip(Box,A,B,Draw,Wall,CornerPush,Knots);
                        const V Out=Frame.TransformVectorNoScale(Wall.Normal);
                        if(IncomingRail&&Shaft&&!Pierced) SkinBlow.Measure(*Shaft,Hull,Faces.GetData()+t,Start,Unloaded,Out);
                        if(IncomingStroke&&LightPiece&&!Pierced&&SkinBlow.Advance==0.) {
                            // A small object can pass between the three corner rays. Find
                            // the nearest point of the old triangle, then cast that
                            // same material point on its original unloaded stroke.
                            // Proximity alone cannot drive loose debris.
                            V Near,W;
                            if(ProbeTriangle(Hull,A[0],A[1],A[2],Near,-DBL_MAX)<-.001&&
                               FMath::ComputeBarycentricTri(Near,A[0],A[1],A[2],W,1.e-16)&&W.GetMin()>=0.) {
                                const V Aim=Unloaded[Faces[t]]*W.X+Unloaded[Faces[t+1]]*W.Y+Unloaded[Faces[t+2]]*W.Z;
                                SkinBlow.MeasureCut(*TravelPose,Knots,Hull,Box,Near,Frame.InverseTransformPosition(Aim),
                                    Prior.TransformPosition(Near),Aim);
                            }
                        }
                        const bool SamePlane=TravelPose&&!Wire&&!Rounding&&Prior.GetScale3D()==V::OneVector&&
                            Prior.TransformVectorNoScale(Wall.Normal).Equals(Out,1.e-8)&&
                            FMath::Abs((NewOrigin-OldOrigin)|Out)<.001;
                        // A rolling solid can carry all three corners. Testing one
                        // against the other two *before* they seat creates a false
                        // tensile load. Require the actual price of each stop, the
                        // full welded neighbourhood and a clear moving triangle.
                        auto SeatsTogether=[&]() {
                            V Face[3],Seat[3];
                            for(int j=0;j<3;++j) {
                                const int Id=Faces[t+j];
                                if((RollEdge&&Dorsal(Id))||CornerPush[j]<.001||Contacts.Contains(D.Fan[Id].X)||
                                   D.Fan[Id]==D.Fan[Faces[t+(j+1)%3]]) return false;
                                Face[j]=B[j]+Wall.Normal*CornerPush[j];
                                if(V::DistSquared(A[j],Face[j])>V::DistSquared(A[j],B[j])) return false;
                                Seat[j]=End[Id]+Out*CornerPush[j];
                            }
                            const bool Extended=Tendon->IsVisible();
                            for(int j=0;j<3;++j) {
                                const int Id=Faces[t+j];
                                for(int i=D.StretchOffset[Id];i<D.StretchOffset[Id+1];++i) {
                                    const auto& Link=D.StretchEdges[i];
                                    if(!(Extended?Link.Open:Link.Closed)) continue;
                                    V Peer=End[Link.Vertex];
                                    for(int m=0;m<3;++m) if(D.Fan[Link.Vertex]==D.Fan[Faces[t+m]]) Peer=Seat[m];
                                    if(V::DistSquared(Seat[j],Peer)>FibreRadius2(Id,Link)) return false;
                                }
                            }
                            FSkinPlane Obstruction;
                            return !TravelPose->Hold(Hull,Box,A,Face,Obstruction,{},{},0.,&Knots);
                        };
                        // A new shared pressure needs one more moving pass
                        // for the neighbouring faces. Let a wing at the
                        // canopy edge keep its tangential peel.
                        const bool Together=Pass+1<MovingPasses&&Priced&&!Wire&&!Rounding&&!SamePlane&&Box.GetSize().GetMin()>Draw&&
                            FMath::Max3(CornerPush[0],CornerPush[1],CornerPush[2])>Draw&&SeatsTogether();
                        for(int j=0;j<3;++j) {
                            const double Push=Priced?CornerPush[j]:Wall.Height-(B[j]|Wall.Normal);
                            if(Push<.001) continue;
                            const int Id=Faces[t+j];
                            if(IncomingStroke&&End[Id]==Unloaded[Id])
                                SkinBlow.MeasureCut(*TravelPose,Knots,Hull,Box,A[j],B[j],Start[Id],Unloaded[Id]);
                            V Slip=V::ZeroVector;
                            // A pinned fold can be left behind as the rest of the
                            // hide passes a finite rim. Use the same strain limit
                            // as the pressure solve. Spend the blocked part of
                            // the stroke sliding tangentially towards the trunk.
                            const bool Wing=RollEdge&&Dorsal(Id);
                            const double Scale2=FMath::Square(Now.GetScale3D().X);
                            auto Stretched=[&](int Other) {
                                const double Limit=FMath::Sqrt(Scale2*(Stretch*Stretch*V::DistSquared(D.P[Id],D.P[Other])+.000036));
                                return V::DistSquared(End[Id]+Out*Push,End[Other])>FMath::Square(Limit+.079*FMath::Sqrt(Scale2));
                            };
                            // An entire toe can hang from a lip without stretching
                            // either edge of this face. Price its pull from the
                            // ankle even after the foot lands on another tread.
                            auto TautToe=[&]() {
                                if(TravelPose||!UsesPads()||Curl||D.Bones.IsEmpty()||Box.GetSize().GetMin()>Draw) return false;
                                const int Bone=D.Bones[Id].R;
                                if(Bone<3||Bone>12||Bone%3||(Severed&(1<<(Bone/3-1)))) return false;
                                const auto& Pad=Pads[Bone/3-1];
                                if(Pad.Support.Get()==Hit.Surface&&Pad.Instance==Hit.Slot) return false;
                                const V Free=Now.TransformPosition(Pad.Joint.TransformPositionNoScale(D.P[Id]));
                                return V::DistSquared(End[Id]+Out*Push,Free)>Draw*Draw;
                            };
                            if(!Together&&!Rounding&&(Wing||(!Wire&&!Post&&
                               (Stretched(Faces[t+(j+1)%3])||Stretched(Faces[t+(j+2)%3])||TautToe())))) {
                                const V Core=Frame.InverseTransformPosition(Pos());
                                const auto& Motion=TravelPose?*TravelPose:Stationary;
                                Slip=Frame.TransformVectorNoScale(Motion.Peel(Box,A[j],B[j],Core,Wall.Normal,Push));
                            }
                            // A second moving body can drive a clear stitch
                            // into a yielding support on every pass. Retain
                            // the seat for this stroke only when both the
                            // old and unloaded points clear that same face.
                            // An extended tangent beyond the rim cannot hold it.
                            bool SharedSeat=SamePlane;
                            if(!SharedSeat&&TravelPose&&!Wire&&!Rounding&&Slip.IsZero()&&
                               End[Id]!=Unloaded[Id]&&
                               ((Unloaded[Id]-End[Id])|Out)>=Push&&((Start[Id]-End[Id])|Out)>=Push&&
                               ((A[j]-B[j])|Wall.Normal)>=Push) {
                                // The second load can drive the corner right through
                                // a thin sheet. Require material just inside the paid
                                // face on that same normal, never the extended plane.
                                const bool Through=((B[j]-Box.GetCenter())|Wall.Normal)<-(Box.GetExtent()|Wall.Normal.GetAbs());
                                const double Used=Through?FMath::Max(0.,Push-1.5*FSkinPlane::Clearance):0.;
                                const V CheckPoint=B[j]+Wall.Normal*Used;
                                if(Box.IsInside(CheckPoint)) {
                                    Chaos::FVec3 SupportAxis;
                                    const double Gap=Hull.PhiWithNormal(CheckPoint,SupportAxis);
                                    const double Room=Push-Used+Gap;
                                    SharedSeat=Gap<0.&&Room>=0.&&Room<=FSkinPlane::Clearance+.001&&
                                        (V(SupportAxis)|Wall.Normal)>1.-1.e-8;
                                }
                            }
                            // A moving hem can press through the deployed fold between
                            // all three corners. Keep that support through the next rib
                            // only when the actual face covers it and the corner can
                            // stop within draw, on the old side, without new tension.
                            bool FoldSeat=false;
                            if(!SharedSeat&&TravelPose&&!Wire&&!Rounding&&Slip.IsZero()&&Dorsal(Id)&&Push<=Draw&&
                               ((Start[Id]-End[Id])|Out)>=Push&&((A[j]-B[j])|Wall.Normal)>=Push) {
                                const V Seat=End[Id]+Out*Push;
                                const V Inside=(2.*B[j]+B[(j+1)%3]+B[(j+2)%3])*.25;
                                Chaos::FVec3 SupportAxis;
                                FoldSeat=V::DistSquared(Seat,Start[Id])<=FMath::Min(Draw*Draw,V::DistSquared(Unloaded[Id],Start[Id]))&&
                                    Box.IsInside(Inside)&&Hull.PhiWithNormal(Inside,SupportAxis)<-.001;
                            }
                            if(!Slide(Id,Out,Push,!TravelPose,SharedSeat,FoldSeat,Wire,Cable?Faces.GetData()+t:nullptr,Together,Slip,Hit.Surface,[&](V Bed,V Pulled,double LimitCm,const FSkinPlanes* Supports,bool LateWire) {
                                // Restoring an earlier support can extend a
                                // short wire press far along its tangent.
                                // Recover only beyond the finite jacket,
                                // with another moving pass still available.
                                if(LateWire) {
                                    if(!Supports||!Shaft||Pass+1>=MovingPasses) return Pulled;
                                    V Footing=Bed;
                                    FitSkinPlanes(*Supports,Start[Id],Footing);
                                    if(V::DistSquared(Footing,Bed)>LimitCm*LimitCm) return Pulled;
                                    const bool Open=Tendon->IsVisible();
                                    // An adjacent taut stitch can run out
                                    // before the corner spends its draw.
                                    const V Shorter=FLimbMotion::ReleaseSeat(Footing,Pulled,[&](auto Allow) {
                                        Allow(Bed,LimitCm*LimitCm);
                                        for(int m=D.StretchOffset[Id];m<D.StretchOffset[Id+1];++m) {
                                            const auto& Link=D.StretchEdges[m];
                                            if(Open?Link.Open:Link.Closed) Allow(End[Link.Vertex],FibreRadius2(Id,Link));
                                        }
                                    });
                                    const double CordStroke2=FMath::Max(V::DistSquared(Start[Id],End[Id]),V::DistSquared(Start[Id],Pulled));
                                    if(V::DistSquared(Start[Id],Shorter)>CordStroke2||
                                       Supports->ContainsByPredicate([&](const FSkinPlane& P){return (Shorter|P.Normal)<P.Height-.0001;}))
                                        return Pulled;
                                    for(int m=D.StretchOffset[Id];m<D.StretchOffset[Id+1];++m) {
                                        const auto& Link=D.StretchEdges[m];
                                        if((Open?Link.Open:Link.Closed)&&V::DistSquared(Shorter,End[Link.Vertex])>FibreRadius2(Id,Link))
                                            return Pulled;
                                    }
                                    const FIntPoint CordFan=D.Fan[Id];
                                    for(int m=CordFan.X;m<CordFan.Y;++m) {
                                        const int BaseIndex=D.Adjacent[m]*3;
                                        if(BaseIndex>=Common) continue;
                                        V TrialFrom[3],TrialTo[3];
                                        for(int q=0;q<3;++q) {
                                            const int Tip=Faces[BaseIndex+q];
                                            TrialFrom[q]=Prior.InverseTransformPosition(Start[Tip]);
                                            TrialTo[q]=Frame.InverseTransformPosition(D.Fan[Tip]==CordFan?Shorter:End[Tip]);
                                        }
                                        FSkinPlane Proof;
                                        if(TravelPose->HoldShaft(Box,TrialFrom,TrialTo,Proof)||
                                           TravelPose->Hold(Hull,Box,TrialFrom,TrialTo,Proof)) return Pulled;
                                    }
                                    return Shorter;
                                }
                                V Current[3];
                                for(int m=0;m<3;++m) Current[m]=Frame.InverseTransformPosition(End[Faces[t+m]]);
                                double Length2[3]{};
                                TConstArrayView<double> Reach2;
                                TArray<FLimbMotion::FLoadedEdge,TInlineAllocator<6>> Loaded;
                                if(!Wire&&Slip.IsZero()&&V::DistSquared(End[Id],Bed)>LimitCm*LimitCm) {
                                    for(int m=0;m<3;++m) if(m!=j) {
                                        const int Other=Faces[t+m];
                                        Length2[m]=FibreSpan2(Id,Other,V::DistSquared(D.P[Id],D.P[Other]));
                                    }
                                    Reach2=MakeConstArrayView(Length2);
                                    if(!Supports) {
                                        const bool Open=Tendon->IsVisible();
                                        for(int i=D.StretchOffset[Id];i<D.StretchOffset[Id+1];++i) {
                                            const auto& Link=D.StretchEdges[i];
                                            if(!(Open?Link.Open:Link.Closed)) continue;
                                            const int Other=Link.Vertex;
                                            if(V::DistSquared(End[Other],Unloaded[Other])<=LimitCm*LimitCm||
                                               D.Fan[Other]==D.Fan[Faces[t+(j+1)%3]]||D.Fan[Other]==D.Fan[Faces[t+(j+2)%3]]) continue;
                                            const double Radius2=FibreRadius2(Id,Link);
                                            Loaded.Add({Frame.InverseTransformPosition(End[Other]),Radius2});
                                        }
                                    }
                                }
                                // The next corner may still owe part of the same stop.
                                // Test this stitch against that shared pressure when
                                // both moves shorten the original stroke. Only this
                                // corner can move here. Check every real edge below.
                                V SeatedFace[3]={Current[0],Current[1],Current[2]};
                                if(!Reach2.IsEmpty()&&!Supports&&Box.GetSize().GetMin()>LimitCm&&
                                   V::DistSquared(Pulled,End[Id])<=LimitCm*LimitCm) {
                                    for(int m=j+1;m<3;++m) {
                                        const int Peer=Faces[t+m];
                                        const double Step=Priced?CornerPush[m]:Wall.Height-(B[m]|Wall.Normal);
                                        if(Step<.001||Step>LimitCm||Contacts.Contains(D.Fan[Peer].X)) continue;
                                        const V Press=End[Peer]+Out*Step;
                                        if(V::DistSquared(Press,Start[Peer])<V::DistSquared(End[Peer],Start[Peer]))
                                            SeatedFace[m]=Frame.InverseTransformPosition(Press);
                                    }
                                }
                                auto FanClear=[&](const auto& Receiver,V Candidate,bool Padded) {
                                    // Check the proposed local seat on
                                    // every adjoining face through the turn.
                                    const FIntPoint Bank=D.Fan[Id];
                                    for(int h=Bank.X;h<Bank.Y;++h) {
                                        const int Face=D.Adjacent[h]*3;
                                        if(Face==t) continue;
                                        if(Face>=Common) return false;
                                        V From[3],Seat[3];
                                        for(int n=0;n<3;++n) {
                                            const int Tip=Faces[Face+n];
                                            From[n]=Prior.InverseTransformPosition(Start[Tip]);
                                            Seat[n]=D.Fan[Tip]==Bank?Candidate:Frame.InverseTransformPosition(End[Tip]);
                                        }
                                        FSkinPlane Stop;
                                        if(TravelPose->Hold(Receiver,Box,From,Seat,Stop,{},{},0.,&Knots)||
                                           (Padded&&TravelPose->Hold(Receiver,Box,From,Seat,Stop,{},{},FSkinPlane::Clearance,&Knots))) return false;
                                    }
                                    return true;
                                };
                                auto RefitPatch=[&](const auto& Receiver) {
                                    return TravelPose->ReleasePatch(Receiver,Box,A,SeatedFace,j,
                                        Frame.InverseTransformPosition(Bed),Frame.InverseTransformPosition(Pulled),LimitCm,&Knots,Reach2,Loaded,
                                        [&](auto Visit) {
                                            const bool Open=Tendon->IsVisible();
                                            for(int i=D.StretchOffset[Id];i<D.StretchOffset[Id+1];++i) {
                                                const auto& Link=D.StretchEdges[i];
                                                if(!(Open?Link.Open:Link.Closed)) continue;
                                                const int Other=Link.Vertex;
                                                Visit(Frame.InverseTransformPosition(End[Other]),FibreRadius2(Id,Link));
                                            }
                                        },[&](V Candidate) {return FanClear(Receiver,Candidate,false);},
                                        // Earlier transfers can still restore the seam. Never balance
                                        // against a forecast seat or a corner tied to another support.
                                        Pass+1==MovingPasses&&!Supports&&SeatedFace[(j+1)%3]==Current[(j+1)%3]&&
                                        SeatedFace[(j+2)%3]==Current[(j+2)%3]);
                                };
                                V ReleasedPoint=Jacket.Faces.IsEmpty()?RefitPatch(Hull):RefitPatch(Jacket);
                                // A shorter stride can still need more of the normal
                                // stop than the free fibres can draw. Keep it only if
                                // letting go would cut the moving solid on the way out.
                                // A peel can also return through a thick face. Only
                                // keep that arrest without a prior seat and when it
                                // shortens both the free and the released stroke.
                                auto ShorterPeel=[&](const V& Point) {
                                    return Slip.IsZero()||(!Supports&&V::DistSquared(Point,Start[Id])<
                                        FMath::Min(V::DistSquared(Bed,Start[Id]),V::DistSquared(Frame.TransformPosition(ReleasedPoint),Start[Id])));
                                };
                                if(!Wire&&Box.GetSize().GetMin()>LimitCm&&ShorterPeel(Pulled)&&
                                   ((Frame.InverseTransformPosition(Pulled)-ReleasedPoint)|Wall.Normal)>(Slip.IsZero()?.001:LimitCm)&&
                                   ((Pulled-Start[Id])|Out)<=LimitCm&&
                                   (!Supports||(V::DistSquared(Pulled,Start[Id])<V::DistSquared(Bed,Start[Id])&&
                                    !Supports->ContainsByPredicate([&](const FSkinPlane& Face) {
                                       return (Pulled|Face.Normal)<Face.Height-.0001;
                                   })))) {
                                    V Pressed=Pulled;
                                    auto Crossing=[&](const auto& Receiver) {
                                        return TravelPose->ArrestSupported(Receiver,Box,A,Current,j,ReleasedPoint,Wall.Normal,
                                            Frame,Pressed,Pulled-Start[Id],V::DistSquared(Bed,Start[Id]),LimitCm,Supports,&Knots,
                                            [&](V Candidate) {
                                                const V Point=Frame.TransformPosition(Candidate);
                                                if(V::DistSquared(Point,Bed)>=V::DistSquared(Pulled,Bed)) return false;
                                                const bool Open=Tendon->IsVisible();
                                                for(int i=D.StretchOffset[Id];i<D.StretchOffset[Id+1];++i) {
                                                    const auto& Link=D.StretchEdges[i];
                                                    if(!(Open?Link.Open:Link.Closed)) continue;
                                                    const V Peer=End[Link.Vertex];
                                                    if(V::DistSquared(Point,Peer)>FMath::Max(FibreRadius2(Id,Link),
                                                       V::DistSquared(Pulled,Peer))) return false;
                                                }
                                                return FanClear(Receiver,Candidate,true);
                                            });
                                    };
                                    // Entry already required ShorterPeel(Pulled) on the retained seat.
                                    if((Jacket.Faces.IsEmpty()?Crossing(Hull):Crossing(Jacket))&&ShorterPeel(Pressed))
                                        return Pressed;
                                }
                                // A thin cable can thread a folded face even
                                // when every released vertex is clear. Use the
                                // same finite hull and edge test as a rigid mast.
                                if(Wire) ReleasedPoint=FSteelContact::SeatRelease(Hull,Box,ReleasedPoint,
                                    Current[(j+1)%3],Current[(j+2)%3],Wall.Normal,Wall.Height);
                                const V Free=Frame.TransformPosition(ReleasedPoint);
                                if(!Supports) return Free;
                                V Seated=Free;
                                FitSkinPlanes(*Supports,Start[Id],Seated);
                                // Restoring an earlier cable can put a clear
                                // release inside this moving flank. Keep the
                                // joint seat only inside the actual stroke
                                // and only if every prior plane still holds.
                                if(Seated!=Free&&V::DistSquared(Pulled,Bed)<=V::DistSquared(Frame.TransformPosition(A[j]),Bed)) {
                                    Chaos::FVec3 Gauge;
                                    if(Hull.PhiWithNormal(Frame.InverseTransformPosition(Seated),Gauge)<0.&&
                                       Hull.PhiWithNormal(ReleasedPoint,Gauge)>=0.&&Hull.PhiWithNormal(Frame.InverseTransformPosition(Pulled),Gauge)>=0.&&
                                       !Supports->ContainsByPredicate([&](const FSkinPlane& Face){return (Pulled|Face.Normal)<Face.Height-.0001;}))
                                        return Pulled;
                                }
                                return Seated;
                            })) continue;
                            if(Report) ++ChangedCorners;
                            Moved=true;
                        }
                    }
                }
            });
            if(IncomingRail||IncomingStroke) SkinBlow.Apply(*this,Hit.Surface,*MovingPart,Street.ShaftShare(*this));
        }
        // A fold still pinned on the far side of a plate can pull a
        // long spike out of one triangle. Pass the excess along its
        // welded fibres. Slide a supported neighbour only within its
        // contact planes and keep a full pass to check new contacts.
        if(Pass+1<MovingPasses&&!Drawn.IsEmpty()) {
            const bool OpenSocket=Tendon->IsVisible();
            const int PullCount=Drawn.Num();
            // The final transfer still has a full moving sweep in hand.
            // A dense strip can have more taut links than contact passes.
            // Follow only the moved links, once per welded point, until
            // the next edge has slack. A single link can run out of
            // material even when the remaining pull is below Draw.
            const bool FinishPull=Pass+2==MovingPasses;
            TBitArray<> Followed;
            for(int n=0;n<(FinishPull?Drawn.Num():PullCount);++n) {
                const int Id=Drawn[n].Vertex,Toe=Drawn[n].Toe;
                if(n>=PullCount) {
                    if(!Followed.Num()) Followed.Init(false,End.Num());
                    if(Followed[Id]) continue;
                    int Copy=Id;
                    do {
                        Followed[Copy]=true;
                        Copy=D.NextCopy[Copy];
                    } while(Copy!=Id);
                }
                V Pull=End[Id]-Unloaded[Id];
                if(Pull.IsZero()) continue;
                for(int k=D.StretchOffset[Id];k<D.StretchOffset[Id+1];++k) {
                    const auto& Link=D.StretchEdges[k];
                    if(!(OpenSocket?Link.Open:Link.Closed)) continue;
                    const int Other=Link.Vertex;
                    if(Toe&&(D.Bones[Other].R!=Toe||Contacts.Contains(D.Fan[Other].X))) continue;
                    const V Gap=End[Id]-End[Other];
                    const double Limit2=FibreRadius2(Id,Link);
                    const double Excess=Gap.SizeSquared()-Limit2;
                    if(Excess<=0.) continue;
                    // Translate along the pull until the edge is just
                    // taut. The common translation fits by construction
                    // because it restores the unloaded edge length.
                    const V PriorPull=End[Other]-Unloaded[Other];
                    if(PriorPull.SizeSquared()>=Pull.SizeSquared()) {
                        // This corner may have slipped along a different
                        // edge after the loaded end already took its turn.
                        // Restore the pull from that end while the final
                        // contact check is still available.
                        if(PriorPull.SizeSquared()>Pull.SizeSquared()) Drawn.Add({Other,Toe});
                        continue;
                    }
                    const V Shift=Pull-PriorPull;
                    const double Along=Gap|Shift;
                    if(Along<=0.) continue;
                    const double Left=FMath::Max(0.,Along*Along-Shift.SizeSquared()*Excess);
                    const double Fraction=FMath::Min(1.,Excess/(Along+FMath::Sqrt(Left)));
                    const V Target=End[Other]+Shift*Fraction;
                    const V Goal=FitStitch(Start[Id],End[Id],Start[Other],End[Other],Unloaded[Other],
                        Target,Limit2,Pull.SizeSquared(),Contacts.Find(D.Fan[Other].X));
                    if(MoveCorner(Other,Goal,Report?Holder[Id]:nullptr)) {
                        Moved=true;
                        Drawn.Add({Other,Toe});
                    }
                    // If the far stitch caught the opposite side of a rim,
                    // return the unpaid part of the pull to this end. Both
                    // points must stay on their own supports. Only unwind
                    // a stretch, with a full contact sweep still to come.
                    const V Delivered=End[Other];
                    if(Delivered!=Target) if(const auto* Stops=Contacts.Find(D.Fan[Id].X)) {
                        V Back=End[Id]+(Delivered-Target);
                        FitSkinPlanes(*Stops,End[Id],Back);
                        if(V::DistSquared(Back,Unloaded[Id])<Pull.SizeSquared()&&
                           V::DistSquared(Back,Delivered)<V::DistSquared(End[Id],Delivered)&&
                           MoveCorner(Id,Back,Report?Holder[Id]:nullptr)) {
                            Pull=Back-Unloaded[Id];
                            Moved=true;
                            Drawn.Add({Id,Toe});
                        }
                    }
                }
            }
            if(FinishPull) Drawn.Reset();
            else Drawn.RemoveAt(0,PullCount,EAllowShrinking::No);
        }
        // A plate can press a previously clear fold across the exposed
        // steel. Catch it while another receiver pass and fibre transfer
        // are available. The backing slab alone does not include its bars.
        if(Moved&&Pass+2<MovingPasses&&!Street.Reinforcement.IsEmpty()) {
            constexpr double Gauge=FExposedBar::Radius;
            if(!HookBounds.IsValid||!HookBounds.IsInsideOrOn(Path)) {
                HookBounds=Path.ExpandBy(Gauge);
                Hooks.Reset();
                for(const auto& Row:Street.Reinforcement) {
                    if(!Row.Key->Bounds.GetBox().Intersect(HookBounds)) continue;
                    const auto& SteelFrame=Row.Key->GetComponentTransform();
                    for(const auto& Bar:Row.Value.Bars) {
                        V A=SteelFrame.TransformPosition(Bar.At(0));
                        for(int r=1;r<FExposedBar::Rings;r++) {
                            const V B=SteelFrame.TransformPosition(Bar.At(r));
                            const FBox Box=FBox(A.ComponentMin(B),A.ComponentMax(B)).ExpandBy(Gauge);
                            if(Box.Intersect(HookBounds)&&!A.Equals(B)) Hooks.Add({Row.Key,A,B,Box,&Bar,r});
                            A=B;
                        }
                    }
                }
            }
            if(!Hooks.IsEmpty()) for(int g=0;g<Count;++g) if(Dirty[g]) {
                for(const auto& Hook:Hooks) if(Groups[g].Intersect(Hook.Box)) {
                    for(uint64 Bits=Dirty[g];Bits;Bits&=Bits-1) {
                        const int First=g*Batch+3*int(FMath::CountTrailingZeros64(Bits));
                        if(First>=Common) break;
                        const int* Tri=Faces.GetData()+First;
                        const V HitFace[]={End[Tri[0]],End[Tri[1]],End[Tri[2]]};
                        if(!FBox(HitFace,3).Intersect(Hook.Box)) continue;
                        V Point;
                        if(!FSteelContact::Touches(Hook.A,Hook.B,Gauge,HitFace[0],HitFace[1],HitFace[2],Point)) continue;
                        // Require the same tangent for both the arriving
                        // skin and the pressure fit. Neither pose may be
                        // dragged through the hook to obtain a seat.
                        const V FreeFace[]={Start[Tri[0]],Start[Tri[1]],Start[Tri[2]],
                            Unloaded[Tri[0]],Unloaded[Tri[1]],Unloaded[Tri[2]]};
                        FSkinPlane Stop;
                        // Both source triangles have the same destination.
                        const V PressedFace[]={HitFace[0],HitFace[1],HitFace[2],HitFace[0],HitFace[1],HitFace[2]};
                        double GaugeHeight=0.;
                        const bool FixedSeat=!Hook.CarriedSeat(Street,FreeFace,PressedFace,Stop,GaugeHeight);
                        if(FixedSeat&&!HoldSkinPatch(Hook,Hook.Box,FreeFace,PressedFace,Stop,.55)) {
                            // The old ankle and the unpressed fit need not
                            // share a plane. They must reach the same whole
                            // triangle without cutting the steel on either path.
                            if(!HoldSkinPatch(Hook,Hook.Box,MakeConstArrayView(FreeFace+3,3),HitFace,Stop,.55)) continue;
                            // Slide the face as a unit. Seating each point
                            // on two planes can collapse it onto their line.
                            int Lead=0;
                            for(int n=1;n<3;++n)
                                if((HitFace[n]|Stop.Normal)<(HitFace[Lead]|Stop.Normal)) Lead=n;
                            const int Corner=Tri[Lead];
                            const double Need=FMath::Max(.0,Stop.Height-(End[Corner]|Stop.Normal));
                            V Seat=End[Corner]+Stop.Normal*Need;
                            if(const auto* Stops=Contacts.Find(D.Fan[Corner].X))
                                Seat=SlideOnSkinPlanes(*Stops,Start[Corner],Seat,Stop.Normal,
                                    FMath::Max(Need*Need,V::DistSquared(Start[Corner],End[Corner])),Unloaded[Corner],Draw);
                            const V Shift=Seat-End[Corner];
                            V Proof[]={FreeFace[0],FreeFace[1],FreeFace[2],HitFace[0]+Shift,HitFace[1]+Shift,HitFace[2]+Shift};
                            bool Fits=true;
                            for(int n=0;n<3&&Fits;++n) {
                                const int Id=Tri[n];
                                const V Trial=Proof[3+n];
                                if(const auto* Stops=Contacts.Find(D.Fan[Id].X))
                                    for(const auto& Floor:*Stops) if((Trial|Floor.Normal)<Floor.Height-.0001) Fits=false;
                                if((Trial|Stop.Normal)<Stop.Height-.0001||V::DistSquared(Trial,Unloaded[Id])>Draw*Draw)
                                    Fits=false;
                            }
                            // The second plane certifies the prior pose and
                            // the proposed seat over the moving bar's full arc.
                            if(!Fits||!Hook.CarriedSeat(Street,Proof,PressedFace,Stop,GaugeHeight)) continue;
                            for(int n=0;n<3;++n)
                                if(MoveCorner(Tri[n],Proof[3+n],Hook.Slab)&&Report) ++ChangedCorners;
                            continue;
                        }
                        // Keep the soft clearance when every corner can
                        // reach it. A moving bar can use up this cushion
                        // but never the solid gauge or its swept arc.
                        if(!FixedSeat) for(int n=0;n<3;++n) {
                            const int Id=Tri[n];
                            const double Need=FMath::Max(.0,Stop.Height-(End[Id]|Stop.Normal));
                            if(Need<=.0001) continue;
                            V Test=End[Id]+Stop.Normal*Need;
                            if(const auto* Stops=Contacts.Find(D.Fan[Id].X))
                                Test=SlideOnSkinPlanes(*Stops,Start[Id],Test,Stop.Normal,
                                    FMath::Max(Need*Need,V::DistSquared(Start[Id],End[Id])),Unloaded[Id],Draw);
                            if(V::DistSquared(Test,Unloaded[Id])>Draw*Draw) {
                                Stop.Height=GaugeHeight;
                                break;
                            }
                        }
                        for(int n=0;n<3;++n) {
                            const int Id=Tri[n];
                            const double Need=FMath::Max(.0,Stop.Height-(End[Id]|Stop.Normal));
                            // Retain the shared tangent on all three corners,
                            // including those not yet carrying any pressure.
                            if(Need<=.0001) {
                                if(!FixedSeat) continue;
                                V ClearPoint=End[Id];
                                HoldSkinPoint(Contacts.FindOrAdd(D.Fan[Id].X),Start[Id],ClearPoint,Stop.Normal,Stop.Height);
                            } else if(Slide(Id,Stop.Normal,Need,FixedSeat,false,false,false,FixedSeat?nullptr:Tri,false,V::ZeroVector,Hook.Slab,
                                [&](V,V,double,const FSkinPlanes*,bool){return End[Id];})) {
                                if(Report) ++ChangedCorners;
                            }
                        }
                    }
                }
            }
        }
        if(!Moved||Pass==MovingPasses) break;
        // A slide can bring another ledge into reach. Refresh only
        // after leaving the receiver loop, as Query owns motion slots.
        if(!Searched.IsInsideOrOn(Path)) {
            Searched=Path.ExpandBy(.25);
            Hits.Reset();
            Receivers.Query(*this,Searched.GetCenter(),Searched.GetExtent(),Hits);
            // A refreshed list can include a new hull. Repeat the
            // original full groups for it, in the same scan order.
            for(auto& Mask:Dirty) if(Mask) Mask=~uint64(0);
        }
        Swap(Active,Dirty);
        Dirty.Reset();
        Dirty.Init(0,Count);
        // Within a pass only an already active group can gain faces.
        // New groups wait in Dirty. Preserve the original scan order.
        Revisit.Reset();
        for(int g=0;g<Count;++g) if(Active[g]) Revisit.Add(g);
        if(Revisit.IsEmpty()) break;
    }
    for(int k=0;k<PawSlip.Num();++k) if(PawSlip[k].Changes) {
        const auto& Peak=PawSlip[k];
        const auto* Block=Street.Parts.Find(Peak.Source);
        FBox TrialFit(ForceInit),TrialSlide(ForceInit);
        double TrialDraw=0.;
        int TrialVertex=INDEX_NONE,TrialMoved=0;
        const FQuat TrialBasis=Now.GetRotation()*Pads[k].Joint.GetRotation();
        for(int q=0;q<D.P.Num();++q) if(D.Bones[q].R==3*(k+1)&&D.P[q].Z<.178&&D.Weights[q].A<24) {
            TrialFit+=TrialBasis.UnrotateVector(Unloaded[q]);
            TrialSlide+=TrialBasis.UnrotateVector(End[q]);
            const double TrialDist=V::Dist(Unloaded[q],End[q]);
            TrialMoved+=TrialDist>.1;
            if(TrialDist>TrialDraw) {TrialVertex=q;TrialDraw=TrialDist;}
        }
        if(TrialVertex!=INDEX_NONE)
            UE_LOG(LogTemp,Display,TEXT("Paw box %d leg %d receiver %s fit %s slide %s moved %d draw %.3f id %d from %s to %s end %s"),
                Street.Frame-48,k,*GetNameSafe(Peak.Source),*TrialFit.GetSize().ToCompactString(),*TrialSlide.GetSize().ToCompactString(),
                TrialMoved,TrialDraw,TrialVertex,*Start[TrialVertex].ToCompactString(),
                *Unloaded[TrialVertex].ToCompactString(),*End[TrialVertex].ToCompactString());
        UE_LOG(LogTemp,Display,TEXT("Foot release %d leg %d changes %d peak %.3f cm node %d receiver %s finish %s"),
            Street.Frame-48,k,Peak.Changes,FMath::Sqrt(Peak.Gap2),Peak.Vertex,*GetNameSafe(Peak.Source),
            Block?*Block->Finish:TEXT("other"));
    }
    // Measure the mesh after the sweep, including changes made
    // after the pressure solve and through welds on a texture seam.
    if(Report) {
        // Count airborne frames too. Measure the actual pose, even
        // when there was no candidate close enough for a sweep.
        if(End.IsEmpty()) {
            Prepare();
            Unloaded=End;
            Holder.SetNumZeroed(End.Num());
        }
        if(Released) UE_LOG(LogTemp,Display,TEXT("Fold slip %d released %d"),Street.Frame-48,Released);
        // A naturally long seam can hide a shorter torn fibre.
        // Track the greatest extension independently of length.
        double Worst=-1.,Growth=0.;
        int A=0,B=0,U=0,W=0;
        for(int i=0;i<Common;i+=3) for(int j=0;j<3;++j) {
            const int X=Faces[i+j],Y=Faces[i+(j+1)%3];
            const double Gap=V::DistSquared(End[X],End[Y]);
            if(Gap>Worst) {Worst=Gap;A=X;B=Y;}
            if((Holder[X]||Holder[Y])&&Gap>Growth*Growth) {
                const double Added=FMath::Sqrt(Gap)-V::Distance(Unloaded[X],Unloaded[Y]);
                if(Added>Growth) {Growth=Added;U=X;W=Y;}
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Fibre growth %d cm %.4f a %d b %d"),Street.Frame-48,Growth,U,W);
        if(V::DistSquared(End[A],Unloaded[A])<V::DistSquared(End[B],Unloaded[B])) Swap(A,B);
        auto* Panel=Holder[A];
        const auto* Block=Street.Parts.Find(Panel);
        const V Change=End[A]-Unloaded[A];
        UE_LOG(LogTemp,Display,TEXT("Final edge %d initial %.2f proposed %.2f delivered %.2f a %d b %d bone %d at %s travel %s deflection %s pushes %d holder %s finish %s"),
            Street.Frame-48,V::Dist(Start[A],Start[B]),V::Dist(Unloaded[A],Unloaded[B]),FMath::Sqrt(Worst),
            A,B,int(D.Bones[A].R),*End[A].ToCompactString(),*(End[A]-Start[A]).ToCompactString(),
            *Change.ToCompactString(),ChangedCorners,*GetNameSafe(Panel),Block?*Block->Finish:TEXT("other"));
    }
}

// Rotating the hinge about the socket-to-ankle line preserves both
// segment lengths. Every ring centre on FLimb::At turns on the same
// axis. Each overlapping pair excludes an arc of this rotation.
static void ClearFold(FCreature::FLimb& Leg,const FCreature::FLimb& Other,double Width)
{
    const V Axis=(Leg.Tip-Leg.Hip).GetSafeNormal();
    if(Axis.IsZero()) return;
    // A planted wrist can pass directly across the next elbow.
    // Include every ring through the taper as well as the bellies.
    constexpr int Last=FCreature::LegRows-1;
    struct FSection {V Centre;double Radius;};
    FSection Neighbour[Last+1];
    for(int k=Last/4;k<=Last;++k) {
        const double T=double(k)/Last;
        Neighbour[k]={Other.At(T),Width*Other.Width(T)};
    }
    double Negative=0.,Positive=0.;
    for(int j=Last/4;j<Last;++j) {
        const double U=double(j)/Last;
        const V From=Leg.At(U);
        const V A=V::VectorPlaneProject(From-Leg.Hip,Axis);
        const double Size=Width*Leg.Width(U);
        for(int k=Last/4;k<=Last;++k) {
            const V To=Neighbour[k].Centre;
            const double Gap=V::DistSquared(From,To)-FMath::Square(Size+Neighbour[k].Radius);
            if(Gap>=0.) continue;
            const V B=V::VectorPlaneProject(To-Leg.Hip,Axis);
            const double Product=FMath::Sqrt(A.SizeSquared()*B.SizeSquared());
            // A locked ankle or fully straight leg has no lever here.
            if(Product<1.e-6||(A|B)+.5*Gap<=-Product) continue;
            const double Half=FMath::Acos(((A|B)+.5*Gap)/Product);
            const double Angle=FMath::Atan2(Axis|(A^B),A|B);
            Negative=FMath::Min(Negative,Angle-Half);
            Positive=FMath::Max(Positive,Angle+Half);
        }
    }
    // Keep the bend on its anatomical side. The existing sweeps and
    // velocity projection take the resulting swing through the scene.
    const double Turn=Positive<-Negative?Positive:Negative;
    if(Turn!=0.&&FMath::Abs(Turn)<.5*PI)
        Leg.Hinge=Leg.Hip+(Leg.Hinge-Leg.Hip).RotateAngleAxis(FMath::RadiansToDegrees(Turn),Axis);
}

namespace {
struct FTransitFace {
    V A[3],B[3];
    int Leg=4,Section=0,Triangle=INDEX_NONE;
    FBox Box{ForceInit};
};
}

static void AuditTravel(const FStreet& Street,TArray<FTransitFace>& Faces,const FLimbReceivers& Receivers);

// The socket rim is part of the mantle even when the legs use
// separate procedural sections. Append the common torso faces to
// the same world sweep so the same receiver poses cover the weld.
static bool AppendMantle(FStreet& Street,TArray<FTransitFace>& Faces,bool Reset)
{
    auto& Player=Street.Player;
    auto& History=Street.PreviousHide;
    auto* Hide=Player.Hide;
    const auto* SkinSection=Hide?Hide->GetProcMeshSection(0):nullptr;
    const auto& Scan=Street.LoadScan(Player.Anatomy)[0];
    const int Sample=Street.Frame-48;
    if(!SkinSection||!SkinSection->bSectionVisible||!Hide->IsVisible()||
       SkinSection->ProcVertexBuffer.Num()!=Scan.P.Num()) {
        UE_LOG(LogTemp,Error,TEXT("Limb sweep %d missing mantle"),Sample);
        return false;
    }
    // LoadRoots keeps the shoulder cap at the end. On opening or
    // closing it, sweep the entire common surface. The end-pose audit
    // separately tests any new faces which have no previous positions.
    const auto& Ids=SkinSection->ProcIndexBuffer;
    if((Ids.Num()!=Scan.Index.Num()&&Ids.Num()!=Scan.Extended.Num())||
       FMemory::Memcmp(Ids.GetData(),Scan.Index.GetData(),Ids.Num()*sizeof(uint32))) {
        UE_LOG(LogTemp,Error,TEXT("Limb sweep %d unknown mantle topology"),Sample);
        return false;
    }
    TArray<V> Now;
    Now.Reserve(Scan.P.Num());
    const auto& Basis=Hide->GetComponentTransform();
    for(const auto& Vertex:SkinSection->ProcVertexBuffer) Now.Add(Basis.TransformPosition(Vertex.Position));
    const int Count=Ids.Num()/3;
    const bool Seed=Reset||History.Surface.Get()!=Hide;
    if(Seed) {
        UE_LOG(LogTemp,Display,TEXT("Limb sweep %d initial pose"),Sample);
    } else if(History.World.Num()!=Now.Num()) {
        UE_LOG(LogTemp,Error,TEXT("Limb sweep %d changed vertex count"),Sample);
        return false;
    } else {
        const int Common=FMath::Min(History.Faces,Count);
        const int LegFaces=Faces.Num();
        Faces.AddDefaulted(Common);
        int Areas[10]{};
        if(!LegFaces) {
            // The leg lists include elbows and shoulders. Split the distal
            // sole triangles out so a deeper knee hit cannot hide a toe hit.
            // Regions 0..3 are limbs, 4 torso, 6..9 the physical pad indices.
            TArray<int8> Sole;
            Sole.Init(INDEX_NONE,Scan.P.Num());
            for(int Leg=0;Leg<4;++Leg) {
                for(int Vertex:Scan.Soles[Leg]) Sole[Vertex]=Leg;
                for(int First:Scan.LimbFaces[Leg]) {
                    if(First>=Common*3) break;
                    const bool Toe=Sole[Ids[First]]==Leg||Sole[Ids[First+1]]==Leg||Sole[Ids[First+2]]==Leg;
                    Faces[First/3].Leg=Toe?Leg+6:Leg;
                }
            }
        }
        for(int i=0;i<Common;++i) {
            auto& Face=Faces[LegFaces+i];
            if(LegFaces) {Face.Leg=6;Face.Section=2;}
            Face.Triangle=i;
            ++Areas[Face.Leg];
            for(int k=0;k<3;++k) {
                const int Index=Ids[3*i+k];
                Face.A[k]=History.World[Index];
                Face.B[k]=Now[Index];
            }
            if(FMath::Max3(V::DistSquared(Face.B[0],Face.B[1]),V::DistSquared(Face.B[1],Face.B[2]),
               V::DistSquared(Face.B[2],Face.B[0]))>FMath::Square(Player.Radius())) {
                for(int k=0;k<3;++k) {
                    const int Id=Ids[3*i+k];
                    UE_LOG(LogTemp,Display,TEXT("Skin strain %d tri %d vertex %d bone %d mix %d bind %s target %s"),
                        Sample,i,Id,int(Scan.Bones[Id].R),int(Scan.Weights[Id].A),
                        *Scan.P[Id].ToCompactString(),*Face.B[k].ToCompactString());
                }
            }
        }
        if(LegFaces) {
            UE_LOG(LogTemp,Display,TEXT("Mantle motion %d previous %d current %d limbs %d trunk %d"),
                Sample,History.Faces,Count,LegFaces,Areas[6]);
        } else {
            UE_LOG(LogTemp,Display,TEXT("Pad motion %d previous %d current %d soles %d %d %d %d limbs %d %d %d %d trunk %d"),
                Sample,History.Faces,Count,Areas[6],Areas[7],Areas[8],Areas[9],Areas[0],Areas[1],Areas[2],Areas[3],Areas[4]);
        }
    }
    History.Surface=Hide;
    History.World=MoveTemp(Now);
    History.Faces=Count;
    return !Seed;
}

void FStreet::AuditPadTravel()
{
    TArray<FTransitFace> Faces;
    if(!AppendMantle(*this,Faces,false)) return;
    FLimbReceivers Receivers;
    Receivers.Capture(*this,Player,Player.Pos());
    AuditTravel(*this,Faces,Receivers);
}

static void AuditLimbTravel(FStreet& Street,V Before,const FScan& Scan,const TArray<V>& SkinPoints,const TArray<V>& DetailPoints,
                            const FLimbReceivers& Receivers)
{
    const auto& G=Street.Player;
    const V Root=G.Pos();
    const int Frame=Street.Frame-48;
    TArray<FTransitFace> Faces;
    for(int Section=0;Section<2;++Section) {
        const auto* Last=G.Legs->GetProcMeshSection(Section);
        const auto& Current=Section?DetailPoints:SkinPoints;
        if(!Last||Last->ProcVertexBuffer.Num()!=Current.Num()||Scan.Insertions.Num()<7) {
            UE_LOG(LogTemp,Error,TEXT("Limb sweep %d missing section %d"),Frame,Section);
            return;
        }
        const auto& Indices=Last->ProcIndexBuffer;
        int Begin=0;
        for(int Leg=0;Leg<6;++Leg) {
            const int Count=Section?Indices.Num()/6:
                (FCreature::LegRows-1)*6*Scan.Insertions[Leg+1].Strip.Num();
            if(Count%3||Count<=0||Begin+Count>Indices.Num()) {
                UE_LOG(LogTemp,Error,TEXT("Limb sweep %d topology mismatch section %d"),Frame,Section);
                return;
            }
            if(!(G.TendonCuts&(1<<Leg))) for(int j=Begin;j<Begin+Count;j+=3) {
                auto& Face=Faces.AddDefaulted_GetRef();
                Face.Leg=Leg;Face.Section=Section;Face.Triangle=j/3;
                for(int k=0;k<3;++k) {
                    const int Id=Indices[j+k];
                    Face.A[k]=Before+Last->ProcVertexBuffer[Id].Position;
                    Face.B[k]=Root+Current[Id];
                }
            }
            Begin+=Count;
        }
        if(Begin!=Indices.Num()) {
            UE_LOG(LogTemp,Error,TEXT("Limb sweep %d unclassified faces section %d"),Frame,Section);
            return;
        }
    }
    if(AppendMantle(Street,Faces,false)) AuditTravel(Street,Faces,Receivers);
}

// Independently test the published faces against fixed hulls and
// matching pairs of receiver poses. Include the withdrawing stroke.
static void AuditTravel(const FStreet& Street,TArray<FTransitFace>& Faces,const FLimbReceivers& Receivers)
{
    const auto& G=Street.Player;
    const int Frame=Street.Frame-48;
    double MaxEdge2=0.;
    int WorstLeg=INDEX_NONE,WorstSection=INDEX_NONE,WorstFace=INDEX_NONE;
    FBox Sweep(ForceInit);
    for(auto& Face:Faces) {
        for(int k=0;k<3;++k) {
            Face.Box+=Face.A[k]; Face.Box+=Face.B[k];
            const double Length2=V::DistSquared(Face.B[k],Face.B[(k+1)%3]);
            if(Length2>MaxEdge2) {
                MaxEdge2=Length2;
                WorstLeg=Face.Leg;WorstSection=Face.Section;WorstFace=Face.Triangle;
            }
        }
        Sweep+=Face.Box;
    }
    UE_LOG(LogTemp,Display,TEXT("Limb edge %d leg %d section %d triangle %d length %.4f radius %.4f"),
        Frame,WorstLeg,WorstSection,WorstFace,FMath::Sqrt(MaxEdge2),G.Radius());
    int Pairs=0,Samples=0,Hits=0,Skipped=0,Hulls=0;
    FLimbReceivers::FHits Surfaces;
    if(Sweep.IsValid) Receivers.Query(G,Sweep.GetCenter(),Sweep.GetExtent(),Surfaces);
    for(const auto& Overlap:Surfaces) {
        auto* Piece=Overlap.Surface;
        const int Slot=Overlap.Slot;
        const auto* Motion=Overlap.Motion;
        auto* Body=Piece->GetBodyInstance(NAME_None,true,Slot);
        if(!Body||(!Motion&&Piece->IsSimulatingPhysics())) {
            const auto* Part=Street.Parts.Find(Piece);
            UE_LOG(LogTemp,Display,TEXT("Limb receiver %d skipped %s surface %s slot %d reason %s"),Frame,
                *GetNameSafe(Piece),Part?*Part->Finish:TEXT("other"),Slot,
                !Body?TEXT("no body"):Street.RigidReceivers.Contains(Piece)?TEXT("new or reshaped"):TEXT("unregistered"));
            ++Skipped;
            continue;
        }
        if(Motion) UE_LOG(LogTemp,Display,TEXT("Limb receiver %d moving %s slot %d cm %.3f rad %.6f tilt %.6f"),
            Frame,*GetNameSafe(Piece),Slot,V::Dist(Motion->Start.GetLocation(),Motion->End.GetLocation()),
            Motion->Start.GetRotation().AngularDistance(Motion->End.GetRotation()),
            FMath::Acos(Motion->Start.GetRotation().GetAxisZ()|Motion->End.GetRotation().GetAxisZ()));
        struct FWorst {double Depth=.25,Phase=0.;V Point=V::ZeroVector;int Section=0,Triangle=-1;};
        FWorst Worst[10];
        Receivers.Visit(Overlap,*Body,[&](const auto& Hull,const FTransform& Basis,const FBox& Bounds,const FLimbMotion* TravelPose) {
            const FBox WorldBox=TravelPose?TravelPose->Swept(Bounds):Bounds.TransformBy(Basis);
            if(!WorldBox.Intersect(Sweep)) return;
            ++Hulls;
            for(const auto& Face:Faces) {
                if(!Face.Box.Intersect(WorldBox)) continue;
                auto& Peak=Worst[Face.Leg];
                V A[3],B[3];
                double Square=0.;
                FBox Patch(ForceInit);
                for(int k=0;k<3;++k) {
                    A[k]=(TravelPose?TravelPose->Start:Basis).InverseTransformPosition(Face.A[k]);
                    B[k]=Basis.InverseTransformPosition(Face.B[k]);
                    Patch+=A[k];Patch+=B[k];
                    Square=FMath::Max(Square,V::DistSquared(A[k],B[k]));
                }
                // Independent sampling of the world-space face against
                // interpolated receiver poses. Enlarge the chord bounds
                // and supporting-plane exclusion by the arc error.
                double Bend=0.;
                if(TravelPose) {
                    double RadiusSq=0.,StrokeSq=0.;
                    for(int k=0;k<3;++k) {
                        const V X=Face.A[k]-TravelPose->Start.GetLocation(),Y=Face.B[k]-Basis.GetLocation();
                        RadiusSq=FMath::Max3(RadiusSq,X.SizeSquared(),Y.SizeSquared());
                        StrokeSq=FMath::Max(StrokeSq,V::DistSquared(X,Y));
                    }
                    const auto Rate=TravelPose->Travel(FMath::Sqrt(RadiusSq),FMath::Sqrt(StrokeSq));
                    Square=FMath::Max(Square,Rate.Speed*Rate.Speed);
                    Bend=Rate.Bend*.125;
                    Patch=Patch.ExpandBy(Bend);
                }
                if(!Patch.Intersect(Bounds)) continue;
                // One convex supporting plane can exclude the swept prism.
                const V Mid=Patch.GetCenter();
                Chaos::FVec3 Axis;
                const double Gap=Hull.PhiWithNormal(Mid,Axis);
                const double Level=(Mid|Axis)-Gap-Peak.Depth+Bend;
                bool Outside=true;
                for(int k=0;k<3;++k) if(FMath::Min(A[k]|Axis,B[k]|Axis)<Level) Outside=false;
                if(Outside) continue;
                ++Pairs;
                // Match CheckWebTravel. At most 2 mm between samples.
                const int Steps=FMath::Max(2,FMath::CeilToInt(FMath::Sqrt(Square)*5.));
                // Clip intervals of the original sample grid. A rapidly
                // spinning body can have a very loose whole-frame box.
                // The deviation from each shorter chord falls with the
                // square of its duration. Discard only intervals whose
                // entire curved triangle is outside the receiver bounds.
                auto Sample=[&](int i,V (&Position)[3]) {
                    const double T=double(i)/Steps;
                    const FTransform Receiving=TravelPose?TravelPose->At(T):Basis;
                    for(int k=0;k<3;++k)
                        Position[k]=TravelPose?Receiving.InverseTransformPosition(FMath::Lerp(Face.A[k],Face.B[k],T)):
                            FMath::Lerp(A[k],B[k],T);
                    const FBox Box(Position,3);
                    if(!Bounds.Intersect(Box)) return;
                    ++Samples;
                    V Point=V::ZeroVector;
                    const double Depth=ProbeTriangle(Hull,Position[0],Position[1],Position[2],Point);
                    if(Depth>Peak.Depth) Peak={Depth,T,Receiving.TransformPosition(Point),Face.Section,Face.Triangle};
                };
                auto Visit=[&](auto&& Self,int Lo,int Hi,const V (&Left)[3],const V (&Right)[3])->void {
                    if(Hi<=Lo+1) return;
                    if(Bend>0.) {
                        FBox Chord(Left,3);
                        Chord+=FBox(Right,3);
                        if(!Bounds.Intersect(Chord.ExpandBy(Bend*FMath::Square(double(Hi-Lo)/Steps)))) return;
                        if(Hi-Lo>8) {
                            const int MidStep=(Lo+Hi)/2;
                            V Centre[3];
                            Sample(MidStep,Centre);
                            Self(Self,Lo,MidStep,Left,Centre);
                            Self(Self,MidStep,Hi,Centre,Right);
                            return;
                        }
                    }
                    V Position[3];
                    for(int i=Lo+1;i<Hi;++i) Sample(i,Position);
                };
                const double Earlier=Peak.Depth;
                Visit(Visit,0,Steps,A,B);
                if(Peak.Depth>Earlier) {
                    const auto* Rod=Street.Parts.Find(Piece);
                    const bool Round=TravelPose&&Rod&&Rod->RoundShaft();
                    FSkinPlane Wall;
                    const bool Held=(Round&&TravelPose->HoldShaft(Bounds,A,B,Wall))||
                        (TravelPose?TravelPose->Hold(Hull,Bounds,A,B,Wall):HoldSkinPatch(Hull,Bounds,A,B,Wall));
                    double Push=0.;
                    if(Held) for(V Corner:B) Push=FMath::Max(Push,Wall.Height-(Corner|Wall.Normal));
                    UE_LOG(LogTemp,Display,TEXT("Meet %d leg %d tri %d phi %.4f press %.4f old %s %s %s new %s %s %s"),
                        Frame,Face.Leg,Face.Triangle,Peak.Depth,Push,*A[0].ToCompactString(),*A[1].ToCompactString(),
                        *A[2].ToCompactString(),*B[0].ToCompactString(),*B[1].ToCompactString(),*B[2].ToCompactString());
                }
            }
        });
        for(int Leg=0;Leg<int(UE_ARRAY_COUNT(Worst));++Leg) if(Worst[Leg].Triangle>=0) {
            ++Hits;
            const auto& Peak=Worst[Leg];
            const auto* Static=Cast<Mesh>(Piece);
            UE_LOG(LogTemp,Display,TEXT("Limb transit %d leg %d section %d triangle %d phi_cm %.4f phase %.5f receiver %s mesh %s slot %d witness %s"),
                Frame,Leg,Peak.Section,Peak.Triangle,-Peak.Depth,Peak.Phase,*Piece->GetPathName(),
                Static?*GetNameSafe(Static->GetStaticMesh()):TEXT("solid"),Slot,*Peak.Point.ToCompactString());
        }
    }
    UE_LOG(LogTemp,Display,TEXT("Limb sweep %d faces %d hulls %d skipped %d candidates %d samples %d crossings %d"),
        Frame,Faces.Num(),Hulls,Skipped,Pairs,Samples,Hits);
}

void FStreet::Stride(FCreature& G,float Dt)
{
    const bool Stilt=G.Form==2;
    const bool Maw=G.Form==1;
    Skin* Tendons=G.Legs;
    Tendons->SetVisibility(Maw||Stilt);
    if(!Maw&&!Stilt) {G.LimbState.Reset();return;}
    const bool New=Tendons->GetNumSections()==0;
    const V Root=G.Pos();
    const double Radius=G.Radius();
    const V PriorRoot=Tendons->GetComponentLocation();
    const double RootTravelZ=Root.Z-PriorRoot.Z;
    Tendons->SetWorldLocation(Root);
    FFootDetails Details;
    FSkinStrip SkinRows;
    auto& [P,Normals,UV,Grain,Pigment,Edges,T]=SkinRows;
    constexpr int Sections=FCreature::LegRows;
    const auto& Mantle=LoadScan(G.Anatomy)[0];
    const auto& Rims=Mantle.Rims;
    const auto& SkinFrame=G.Hide->GetComponentTransform();
    const bool Reset=G.LimbState.Num()!=6;
    if(Reset) G.LimbState.SetNum(6);
    if(!New&&!Reset&&G.Enveloped<=0.) {
        Details.Prior[0]=Tendons->GetProcMeshSection(0);
        Details.Prior[1]=Tendons->GetProcMeshSection(1);
        Details.Delta=PriorRoot-Root;
        Details.Receivers.Capture(*this,G,PriorRoot);
    }
    // The torso is still turning as the first walking contacts
    // arrive. Do not send these legs back into the hanging pose.
    const bool Cresting=Stilt&& &G==&Player&&Strand.OverRim&&!Strand.Climbing&&!Strand.Stuck;
    const bool Scramble=&G==&Player&&Strand.Grip>0.&&!Cresting;
    const double HangLength=.83*Radius;
    const double Crouch=G.CrouchDepth();
    // Read both sides from the same physics step.
    double Reactions[6];
    for(int i=0;i<6;i++) Reactions[i]=G.LimbState[i].Reaction;
    // Predict the touchdown of the belly. A descending tripod reaches
    // for the ground before its partner, even over uneven rubble.
    const double Drop=Radius*1.8+FMath::Max(0.,-G.LastSpeed.Z)*.36;
    const auto Landing=Trace(Root,Root-Up*Drop,Radius*.27,G.Body);
    const double Clearance=Landing.bBlockingHit?Landing.Distance+Radius*.27:Drop+Radius;
    // A rail can carry the side of the trunk while the centre probe
    // sees only the deck below. A near-body sweep permits a search
    // for a tread. It cannot grant an anchor or unfold a missed leg.
    bool Perch=false;
    if(Stilt&&!Scramble&&Clearance>=1.78*Radius&&G.LastSpeed.Z<=280.) {
        const auto RimHit=Trace(Root,Root-Up*(.24*Radius),.95*Radius,G.Body);
        Perch=RimHit.IsValidBlockingHit()&&RimHit.Normal.Z>.57&&RimHit.ImpactNormal.Z>.54&&
            RimHit.GetComponent()->IsPhysicsCollisionEnabled();
    }
    const double ClosingSpeed=FMath::Max(119.,-G.LastSpeed.Z);
    const double ExtensionRate=Radius*(Stilt?13.5:10.2);
    const double FreeStroke=Dt*(ExtensionRate+G.LastSpeed.Size());
    // The tripod due to swing next must leave the other triangle
    // supporting the body. Take the old contact set before lifting a
    // foot, otherwise the order of the leg loop decides the stance.
    int Grounded[2]={},Ready[2]={};
    double Pressure[2]={};
    V Spokes[6];
    const double Reach=Stilt?1.98+.26*Crouch:1.55+G.Spread*.79;
    for(int k=0;k<6;k++) {
        const double Angle=k*PI/3+PI/6;
        Spokes[k]=G.Facing*FMath::Cos(Angle)+(Up^G.Facing)*FMath::Sin(Angle);
        if((G.TendonCuts&(1<<k))||!G.LimbState[k].Follow(G.Feet[k])) continue;
        ++Grounded[k%2];
        Pressure[k%2]+=Reactions[k];
        if(V::Dist2D(G.Feet[k],Root+Spokes[k]*Radius*Reach)<2.11*Radius) ++Ready[k%2];
    }
    // A turn or hard stop can carry both tripods past their stance
    // boundary together. Keep the one with more viable supports down
    // until two opposite feet can take weight. Never extend its reach.
    // At a stop, phase freezes between steps. Keep both tripods down
    // and recover one raised toe at a time onto the broad tread.
    const bool Settled=Stilt&&!Scramble&&!Cresting&&!G.Preload&&G.LastSpeed.Size()<=.06*320.;
    bool ShiftDown=false;
    const int Holding=Grounded[0]<2?1:Grounded[1]<2?0:
        Ready[0]!=Ready[1]?int(Ready[1]>Ready[0]):int(Pressure[1]>Pressure[0]);
    for(int i=0;i<6;i++) {
        FCreature::FLimb& Limb=G.LimbState[i];
        const bool Amputated=(G.TendonCuts&(1<<i))!=0;
        double Angle=i*PI/3+PI/6;
        V Radial=Spokes[i];
        const auto& Rim=Rims[i+1];
        const int Sides=Rim.Num();
        const V Hip=G.Socket(Rim);
        const V LastHip=Limb.Hip,LastFoot=Limb.Tip,LastHinge=Limb.Hinge;
        const V FromTread=Reset?Hip:G.Feet[i];
        const double Pace=FMath::Min(1.,G.LastSpeed.Size2D()/320.);
        const V Neutral=Root+Radial*Radius*Reach;
        // Put the foot ahead of the chest at touchdown. Keep that world
        // point until the opposite tripod has passed it on the next step.
        V Desired=Neutral+Dir(G.LastSpeed)*(Radius*Pace*.61);
        const bool PredictTread=Stilt&&!Scramble&&G.LastSpeed.Z<-146.;
        // A probe that starts inside a vent can put the tread beyond
        // its far wall. Reserve space for the calf on this side first.
        if(!Scramble) {
            const double Width=G.ShaftRadius()*1.34;
            const auto Wall=Trace(Root,Desired,Width,G.Body);
            if(Wall.bBlockingHit&&!Wall.bStartPenetrating&&Wall.ImpactNormal.Z<.54&&
               Wall.GetComponent()->IsPhysicsCollisionEnabled()) {
                const V NearWall=Wall.Location+Wall.Normal*(.19*Radius);
                if(Stilt&&!Amputated&&(Grounded[0]+Grounded[1]>0||(PredictTread&&!Cresting))) {
                    // A wall shortens the reach across it, not the stride
                    // along it. Keep the order of the adjacent wrists
                    // until the opposite tripod gives up its footholds.
                    const V AlongWall=(Up^Wall.Normal).GetSafeNormal();
                    double Travel=(Desired-NearWall)|AlongWall;
                    // The first falling ankle also needs a lane beside
                    // the core. Follow its own oblique approach along
                    // the face. The deck, stroke and sweep still decide
                    // whether the calf can take any load there.
                    if(PredictTread&&!Cresting&&!Limb.Anchor.IsValid()) {
                        const double Side=(Desired-Root)|AlongWall;
                        const V Out=V::VectorPlaneProject(Flat(NearWall-Root),AlongWall);
                        const double Gap2=FMath::Square(Radius+G.ShaftRadius())-Out.SizeSquared();
                        if(Gap2>Side*Side&&FMath::Abs(Side)>UE_KINDA_SMALL_NUMBER)
                            Travel+=FMath::CopySign(FMath::Sqrt(Gap2),Side)-Side;
                    }
                    for(int j:{(i+5)%6,(i+1)%6}) {
                        const auto& Other=G.LimbState[j];
                        if(!Other.Anchor.IsValid()) continue;
                        const V Offset=Flat(G.Feet[j]-NearWall);
                        const double Side=Offset|AlongWall;
                        if((Offset-AlongWall*Travel).SizeSquared()>=FMath::Square(2.*Width)) continue;
                        if(((Radial-Other.ToeAxis)|AlongWall)>0.)
                            Travel=FMath::Max(Travel,Side+2.*Width);
                        else Travel=FMath::Min(Travel,Side-2.*Width);
                    }
                    Desired=NearWall+AlongWall*Travel;
                    // A second face can block the rest of the stroke.
                    const auto Slide=Trace(Root,Desired,Width,G.Body);
                    if(Slide.bBlockingHit) Desired=NearWall;
                } else Desired=NearWall;
            }
        }
        // Look as far ahead as the belly probe on a fast descent.
        // Each ankle needs its own receiver, especially over a roof lip.
        const double ToeDepth=PredictTread?FMath::Max(2.35*Radius,Drop):2.35*Radius;
        auto Hit=Trace(Desired+Up*Radius,Desired-Up*ToeDepth,0,G.Body);
        if(Hit.bStartPenetrating) Hit=FHitResult();
        // A wide tripod can straddle the edge before its belly gets
        // there. Bring the free toes back towards the hip until a
        // whole pad fits on the near tread. A miss remains airborne.
        if(Stilt&&!Scramble&&!Amputated&&(Perch||(Landing.bBlockingHit&&Clearance<1.78*Radius))&&
           (!Hit.bBlockingHit||Hit.ImpactNormal.Z<.54||Root.Z-Hit.ImpactPoint.Z>1.73*Radius)) {
            const V Extend=Desired-Root;
            const double Width=.145*Radius;
            // A toe reaches below its centre. Check the full lateral
            // stride at that depth before shortening it toward the
            // belly, particularly along the face of a roof vent.
            for(double Portion:{1.,.79,.58,.37,.16}) {
                const V Near=Root+Extend*Portion;
                const auto Bearing=Trace(Near+Up*(.32*Radius),Near-Up*(1.73*Radius),Width,G.Body);
                if(!Bearing.bBlockingHit||Bearing.bStartPenetrating||Bearing.ImpactNormal.Z<.9||
                   Root.Z-Bearing.ImpactPoint.Z<.48*Radius) continue;
                // The sphere can brush a narrow edge with its side.
                // Aim over the measured top. The line under the toe
                // and the deformed sole must still find real support.
                Desired=Perch?Bearing.ImpactPoint-Dir(Bearing.Normal)*(.02*Radius):Near;
                if(ControlRun&&Perch&& &G==&Player) UE_LOG(LogTemp,Display,
                    TEXT("Rail search %d leg %d point %s slot %d"),
                    Frame-48,i,*Desired.ToCompactString(),Bearing.Item);
                Hit=Bearing;
                break;
            }
        }
        bool StepIn=false;
        if(Settled&&!Amputated&&Landing.IsValidBlockingHit()&&Landing.ImpactNormal.Z>.9&&
           Clearance<1.78*Radius&&Ready[0]>=2&&Ready[1]>=2&&
           (!Limb.Anchor.IsValid()||(!ShiftDown&&Ready[i%2]>2))) {
            // A high, narrow return can hold a wrist during braking.
            // If there is room under the hip, step back toward the
            // body instead of balancing on that edge indefinitely.
            const double Width=G.ShaftRadius()*1.34;
            const double BaseZ=Landing.ImpactPoint.Z;
            const double SoleZ=Limb.Anchor.IsValid()?G.Feet[i].Z-.064*Radius:Hit.ImpactPoint.Z;
            if(SoleZ>BaseZ+Width) {
                auto SettleAt=[&](V Near) {
                    const auto Bearing=Trace(Near+Up*(.32*Radius),Near-Up*(1.73*Radius),Width,G.Body);
                    if(!Bearing.IsValidBlockingHit()||Bearing.ImpactNormal.Z<.9||
                       FMath::Abs(Bearing.ImpactPoint.Z-BaseZ)>.064*Radius) return false;
                    Desired=Near;
                    Hit=Bearing;
                    StepIn=true;
                    ShiftDown|=Limb.Anchor.IsValid();
                    return true;
                };
                for(double Portion:{1.,.79,.58,.37})
                    if(SettleAt(Root+(Desired-Root)*Portion)) break;
                // At a narrow lip the wrist cannot retract any further
                // without crowding the opposite leg. Follow the measured
                // curb instead, keeping the stride along its length.
                if(!StepIn) {
                    const V Low(Root.X,Root.Y,BaseZ+Width+.32);
                    const V Offset=Flat(Desired-Root);
                    const auto RimHit=Trace(Low,Low+Offset,Width,G.Body);
                    if(RimHit.IsValidBlockingHit()&&FMath::Abs(RimHit.ImpactNormal.Z)<.45) {
                        const V AlongRim=V::VectorPlaneProject(Offset,Dir(RimHit.ImpactNormal));
                        if(AlongRim.SizeSquared()>4.*Width*Width) SettleAt(Root+AlongRim);
                    }
                }
            }
        }
        if(Hit.bBlockingHit) Desired.Z=Hit.ImpactPoint.Z+Radius*.064;
        else Desired.Z-=Radius*.8;
        V& Foot=G.Feet[i];
        const double Phase=G.Phase*2.36+i*PI+.139*FMath::Sin(i*2.);
        const double Beat=FMath::Sin(Phase);
        const double Rate=2.36*G.LastSpeed.Size2D()/Radius;
        const double Ahead=FMath::Clamp(Rate*Dt,.0,1.14);
        // A vertical recovery can outlast the landing brace. Only a
        // travelling swing should lift a sound foothold at that phase.
        const bool Swinging=Pace>.06&&Beat>.16&&FMath::Sin(Phase+Ahead*.71)>.16;
        // Reach down in travelling order. The leading tripod extends
        // earlier and can take weight before its partner has unfolded.
        const double First=FMath::Clamp(.5+.32*(Radial|Dir(G.LastSpeed))+(i%2?-.18:.18),.0,1.);
        const double Anticipation=.147+.227*First;
        const bool Pushing=Stilt&&G.Preload>0&&Limb.Anchor.IsValid()&&Root.Z-Foot.Z<Radius*2.35&&
            V::DistSquared(Hip,Foot)<FMath::Square(3.43*Radius);
        // Brace can outlast the physical contact. Once a rebound opens
        // the stance, let the old ankle swing instead of immediately
        // acquiring another patch of the same slab under load.
        const bool Rebounding=Stilt&&G.LandingLoad>0&&!Pushing&&G.LastSpeed.Z>0.&&
            (G.LastSpeed.Z>280.||Root.Z-Desired.Z>=1.72*Radius);
        const bool Bracing=Pushing||(Stilt&&!Rebounding&&Hit.bBlockingHit&&G.LandingLoad>0&&Root.Z-Desired.Z<Radius*2.35);
        // Use the higher tread at the toe as well as the belly
        // probe. A parapet can still support a loaded leg when the
        // centre ray is already over the lower slab.
        double ReachDown=Clearance;
        if(Stilt&&!Scramble&&Hit.bBlockingHit&&Hit.ImpactNormal.Z>.54)
            ReachDown=FMath::Min(ReachDown,Root.Z-Hit.ImpactPoint.Z);
        if(Stilt&&Limb.Anchor.IsValid()) ReachDown=FMath::Min(ReachDown,Root.Z-Foot.Z+.064*Radius);
        // Once a tripod takes weight on a raised tread, the lower
        // deck never approaches at the forecast fall speed. Step
        // down to it within the same reach as a planted leg. This
        // only unfolds the limb. The toe and skin must still land.
        const bool SupportedReach=Stilt&&!Scramble&&!G.Preload&&Grounded[0]+Grounded[1]>0&&
            G.LastSpeed.Z<=280.&&Hit.IsValidBlockingHit()&&Hit.ImpactNormal.Z>.54&&
            V::DistSquared(Hip,Desired)<FMath::Square(3.43*Radius);
        const double BeyondTread=Root.Z-Desired.Z-1.72*Radius;
        const bool StepDown=SupportedReach&&BeyondTread<0.;
        // The rim can support the other feet while the next tread is
        // just beyond standing height. Predict only the remaining drop
        // for the swing. The ankle must still reach and seat on that tread.
        const double FlightGap=FMath::Max(.0,ReachDown-Radius*1.42);
        // The extended ankle reaches the surface before the belly
        // reaches standing height. Predict that crossing from the
        // actual tread and this leg's travel, before the first plant.
        const double LegDrop=Radius*(1.52+.42*First);
        const bool Intercept=PredictTread&&!Cresting&&!Perch&&!Grounded[0]&&!Grounded[1]&&
            Hit.IsValidBlockingHit()&&Hit.ImpactNormal.Z>.54;
        const double InterceptGap=Intercept?FMath::Clamp(Root.Z-Desired.Z-LegDrop,.0,FlightGap):FlightGap;
        const double Arrival=StepDown?0.:InterceptGap/ClosingSpeed;
        const double FoldArrival=SupportedReach?FMath::Clamp(BeyondTread,.0,FlightGap)/ClosingSpeed:Arrival;
        const double Retract=Bracing?0.:G.LastSpeed.Z>280.?1.:FMath::SmoothStep(.013,Anticipation,FoldArrival);
        const bool Falling=Stilt&&G.LastSpeed.Z<-146.&&Arrival<Anticipation&&Hit.bBlockingHit;
        Limb.Fold=FMath::FInterpTo(Limb.Fold,float(Retract),Dt,Retract>Limb.Fold?4.3f:12.f);
        // The distant tread can start a reach, never grant a foothold.
        // Let the folded tripod open to its own stroke in free flight.
        const bool Approaching=Root.Z-Desired.Z>LegDrop;
        if(PredictTread&&Approaching) Desired.Z=Root.Z-LegDrop;
        // A distant running target can be several metres beyond a
        // planted ankle on takeoff. Reset only a displaced socket.
        const bool Displaced=Stilt?V::DistSquared(Hip,LastHip)>FMath::Square(Radius*3.43+G.LastSpeed.Size()*Dt):
            !Cresting&&!PredictTread&&Limb.Fold<=.28&&V::Dist(Foot,Desired)>Radius*3.4;
        if(Reset||(!Scramble&&Displaced)) {
            Foot=Desired;
            Limb.Anchor=nullptr;
            Limb.Hinge=Hip;
            Limb.Speed=V::ZeroVector;
        }
        // A landing can carry every planted foot past its neutral
        // point. Unload the advancing tripod first. Keep supporting
        // toes on the old surface while the next three find a tread,
        // up to the physical reach of the thigh and shin.
        // A foreleg supporting the lip is already extended. The fall
        // forecast cannot retract that wrist before another foot lands.
        const bool BearingLip=Cresting&&Grounded[0]+Grounded[1]<=2&&
            FTether::PadForLeg[i]<2&&Limb.Anchor.IsValid();
        // A loaded ankle resists the impact at its measured seat.
        // Swing phase alone must not move that contact to a new tread.
        const bool Transfer=Stilt&&!Cresting&&i%2==Holding&&Grounded[Holding]>=2&&Ready[1-Holding]<2;
        const bool StanceFoot=!StepIn&&(Settled||BearingLip||Bracing||Transfer||!Swinging||Grounded[1-i%2]<2);
        const bool Stays=Stilt&&!G.Preload&&StanceFoot&&Limb.Anchor.IsValid()&&
            V::DistSquared(Hip,Foot)<FMath::Square(3.43*Radius)&&
            (BearingLip||Transfer||V::Dist2D(Foot,Neutral)<2.11*Radius)&&
            Root.Z-Foot.Z<1.72*Radius&&G.LastSpeed.Z<=280.&&(BearingLip||Limb.Fold<.28);
        const int PadIndex=FTether::PadForLeg[i];
        auto* Paw=Scramble?&Strand.Paws[PadIndex]:nullptr;
        const bool Supporting=Paw&&Paw->Seated&&Paw->Base.IsValid()&&!Paw->Reaction.IsNearlyZero();
        if(Paw) Paw->Seated=false;
        const bool Contact=Paw&&!Amputated&&Paw->Base.IsValid();
        const V LastAnkle=Foot;
        const bool HadTread=Limb.Anchor.IsValid();
        const V WallOut=Scramble?Strand.ClimbNormal.GetSafeNormal(1.e-6,Up):Up;
        const V SoleUp=Contact?Paw->Normal:Stilt?Up:WallOut;
        V SocketAxis=Radial;
        if(Scramble) {
            // The opposite socket gives the direction of this limb on
            // the deformed body, including roll under a loaded tendon.
            SocketAxis=SkinFrame.TransformVectorNoScale(V(FMath::Cos(Angle),FMath::Sin(Angle),0.));
            if(Stilt) SocketAxis=(Hip-G.Socket(Rims[(i+3)%6+1])).GetSafeNormal(1.e-6,SocketAxis);
            Radial=V::VectorPlaneProject(SocketAxis,SoleUp).GetSafeNormal(1.e-6,
                V::VectorPlaneProject(Radial,SoleUp).GetSafeNormal(1.e-6,Up));
        }
        // A swinging shin can reach through a nearby housing even
        // if the tread probe landed on the near side. Sweep the
        // knee and foot separately from the safe central sphere.
        // Store the faces found by the two joint sweeps. The soft
        // calf can bulge past either joint when it takes the load.
        V Faces[2],Axes[2];
        int Walls=0;
        auto StopAtWall=[&](V& End,double Width) {
            if(Scramble||Amputated) return false;
            V Across=End;
            Across.Z=FMath::Max(Root.Z,End.Z);
            // Include the change in radius between the joint and
            // the widest fold. Compress only the actual overlap.
            auto Barrier=Trace(Root,Across,Width+G.ShaftRadius()*.5,G.Body);
            if(!Barrier.bBlockingHit||Barrier.bStartPenetrating||FMath::Abs(Barrier.ImpactNormal.Z)>.57||
                !Barrier.GetComponent()->IsPhysicsCollisionEnabled()) return false;
            const V Away=Barrier.Normal;
            const double Gap=(End-Barrier.ImpactPoint)|Away;
            Faces[Walls]=Barrier.ImpactPoint;
            Axes[Walls++]=Away;
            if(Gap>=Width) return false;
            End+=Away*(Width-Gap);
            return true;
        };
        if(Amputated) {
            Limb.Anchor=nullptr;
            Foot=Hip+Radial*Radius*.46+SoleUp*(Radius*(-.24+.079*FMath::Sin(Time*13.+i)));
        } else if(Scramble) {
            Limb.Anchor.Reset();
            // An unweighted leg folds under its socket. Sweep back
            // against travel, instead of posing it as a loaded tread.
            const V Trailing=(G.LastSpeed*.043).GetClampedToMaxSize(Radius*.37);
            V ReachFor=Contact?Paw->Point+SoleUp*(.064*Radius):
                Hip+Radius*(Radial*.14-SoleUp*.33-Up*.27)-Trailing;
            if(Stilt&&!Contact) {
                // There is no wall at a released foot. Let it swing
                // under its own socket with the motion of the knee.
                // The relaxation time scales with the pendulum length.
                const double Omega=FMath::Sqrt(Tune.Gravity/HangLength);
                // Keep the lateral spread of the sockets, but let
                // gravity set the vertical drop. On a vertical wall
                // the front socket points up and would otherwise
                // lift the loose wrist back through its own elbow.
                const V Hanging=Hip+Flat(SocketAxis)*(.56*Radius)-Up*HangLength;
                // Rolling onto a horizontal support can lift the knee much
                // faster than the trunk. The unloaded ankle trails that
                // turn. Its hip spring below still takes up the slack.
                const double Lift=FMath::Max(.0,Limb.Speed.Z-G.LastSpeed.Z);
                const V Carry=Limb.Speed-Up*(Lift*FMath::Max(.0,WallOut.Z));
                const V FreeAnkle=Foot+Carry*Dt-Up*(.5*Tune.Gravity*Dt*Dt);
                ReachFor=FMath::Lerp(Hanging,FreeAnkle,FMath::Exp(-2.*Omega*Dt));
            }
            Foot+=(ReachFor-Foot).GetClampedToMaxSize(FreeStroke);
            Foot=Hip+(Foot-Hip).GetClampedToMaxSize(Radius*(Stilt?3.43:2.06));
            if(Contact) {
                Paw->Sole=Foot-SoleUp*(.064*Radius);
                Paw->Seated=Paw->Load>.45&&V::DistSquared(Paw->Point,Paw->Sole)<=1.;
            }
        } else if(Pushing||Stays) {
            // Keep the foot in the anchor frame until the final sweep.
        // Once the loaded leg reaches its limit, it must actually
        // leave its old tread before stepping onto a different one.
        } else if((Stilt&&Limb.Anchor.IsValid())||Rebounding||(!Bracing&&((!Falling&&Swinging&&!G.Preload)||V::Dist2D(Foot,Neutral)>Radius*1.28||
                  !Hit.bBlockingHit||G.LastSpeed.Z>280.||Limb.Fold>.28||
                  (!StepDown&&Approaching)))) {
            Limb.Anchor=nullptr;
            const double Height=Falling?0.:FMath::Max(0.,FMath::Sin(Phase+Ahead*.74))*(Stilt?.54:.32)*Pace;
            V Aim=Desired+Up*Radius*Height;
            V Folded=Root+(Radial*(.59+.12*Beat)-G.Facing*(.33+.13*Beat)
                -Up*(.28-.17*FMath::Sin(Angle*2.+G.Phase*1.3)))*Radius;
            // Tuck along the flank. The forward trail can otherwise
            // pull a shin through the core that its own sweep ignores.
            if(Stilt&&!Cresting&&!Grounded[0]&&!Grounded[1]&&Limb.Fold>0.f) {
                const double Flank=FMath::Max(Radius,(Hip-Root)|Radial);
                Folded+=Radial*FMath::Max(.0,Flank+G.ShaftRadius()-((Folded-Root)|Radial));
            }
            Aim=FMath::Lerp(Aim,Folded,double(Limb.Fold));
            // While the front pair still carry the rim, unload the
            // hanging feet into the flight tuck as wrist tension falls.
            if(Cresting&&Strand.Grip>0.) {
                const double AnkleDrop=FMath::Max(.0,Aim.Z-(Hip.Z-HangLength));
                Aim.Z-=AnkleDrop*Strand.Grip*Limb.Fold;
            }
            // The leg unfolds before touchdown. Lower each tripod in
            // turn and arrest the swing against the approaching road.
            const double Near=1.-FMath::SmoothStep(.019,Anticipation,FoldArrival);
            const double TreadRate=18.+11.*Near+.87*Rate;
            // Blend from the tucked swing to the running stroke as the
            // leg unfolds. Avoid a rate jump while moving over a ledge.
            const double ReachRate=SupportedReach?
                FMath::Lerp(TreadRate,8.3,FMath::SmoothStep(.0,.28,double(Limb.Fold))):
                (Limb.Fold>.08&&G.LastSpeed.Z>0?8.3:TreadRate);
            // A retracted leg inherits the trunk's translation. Carry
            // momentum in free flight so the shin cannot lag several
            // metres behind the shoulder and reset to a walking target.
            const V Carry=Stilt&&!Reset?(Hip-LastHip).GetClampedToMaxSize(G.LastSpeed.Size()*Dt)
                *FMath::SmoothStep(.05,.83,double(Limb.Fold)):V::ZeroVector;
            const V NextFoot=FMath::Lerp(Foot+Carry,Aim,1.-FMath::Exp(-ReachRate*Dt));
            // The same limb can move only one stroke per tick after
            // releasing either a wall grip or a ground contact.
            Foot=Stilt?Foot+(NextFoot-Foot).GetClampedToMaxSize(FreeStroke):NextFoot;
            if(Stilt) Foot=Hip+(Foot-Hip).GetClampedToMaxSize(3.43*Radius);
        } else if(Hit.ImpactNormal.Z>.45) {
            if(!Limb.Anchor.IsValid()||V::Dist2D(Foot,Neutral)>Radius*1.28) {
                if(TreadAudit::Enabled(*this,G)&&Limb.Anchor.IsValid())
                    UE_LOG(LogTemp,Display,TEXT("Tread reseat %d leg %d brace %d preload %.3f stance %d neutral %.3f hip %.3f height %.3f vz %.1f fold %.3f old %s new %s"),
                        Frame-48,i,int(Bracing),double(G.Preload),int(StanceFoot),V::Dist2D(Foot,Neutral)/Radius,
                        V::Dist(Hip,Foot)/Radius,(Root.Z-Foot.Z)/Radius,G.LastSpeed.Z,double(Limb.Fold),
                        *Foot.ToCompactString(),*Desired.ToCompactString());
                // Finish the swing at the actual toe, not the next
                // running target. Probe there before accepting a load.
                const double Down=FMath::Max(.0,-G.LastSpeed.Z);
                // Intercept the returning tread before the other feet
                // unload. Include horizontal travel during the step.
                const double Stroke=Dt*(Radius*(Stilt?7.2:5.7)+Down+G.LastSpeed.Size2D());
                Foot+=(Desired-Foot).GetClampedToMaxSize(Stroke);
                auto UnderToe=[&](V Site){return Trace(Site+Up*(.32*Radius),Site-Up*(.62*Radius),0,G.Body);};
                auto Tread=UnderToe(Foot);
                // A descending toe can reach the same deck short of its
                // running target. Spend the vertical stroke first, then
                // check the remaining advance against the actual surface.
                if(Intercept&&!Reset&&!HadTread&&!Approaching&&LastFoot.Z>Desired.Z&&
                   (!Tread.IsValidBlockingHit()||Foot.Z-Tread.ImpactPoint.Z>Radius*.108)) {
                    const double Room2=Stroke*Stroke-FMath::Square(LastFoot.Z-Desired.Z);
                    if(Room2>0.) {
                        const V Short=LastFoot+Flat(Desired-LastFoot).GetClampedToMaxSize(FMath::Sqrt(Room2));
                        const auto NearTread=UnderToe(V(Short.X,Short.Y,Desired.Z));
                        const V NearAnkle=NearTread.ImpactPoint+Up*(Radius*.064);
                        if(NearTread.IsValidBlockingHit()&&NearTread.GetComponent()==Hit.GetComponent()&&
                           NearTread.Item==Hit.Item&&NearTread.ImpactNormal.Z>.54&&
                           V::DistSquared(LastFoot,NearAnkle)<=Stroke*Stroke+1.e-6&&
                           FMath::Abs(NearAnkle.Z-LastFoot.Z-RootTravelZ)<=Dt*ExtensionRate) {
                            Foot=NearAnkle;
                            Tread=NearTread;
                        }
                    }
                }
                Limb.Anchor=nullptr;
                if(Tread.bBlockingHit&&!Tread.bStartPenetrating&&Tread.ImpactNormal.Z>.45&&
                   Foot.Z-Tread.ImpactPoint.Z<=Radius*.108) {
                    const V Ankle=Tread.ImpactPoint+Up*(Radius*.064);
                    // The bounded stroke can end short of the target.
                    // Test the ankle that would actually take the load.
                    bool Room=true;
                    if(Stilt) for(int j=0;j<6;++j) {
                        if(i!=j&&G.LimbState[j].Anchor.IsValid()&&
                           V::DistSquared(Ankle,G.Feet[j])<FMath::Square(2.*G.ShaftRadius())) {
                            Room=false;
                            break;
                        }
                    }
                    if(Room&&Limb.Seat(Tread.GetComponent(),Tread.Item,Ankle,Tread.ImpactNormal,Radial)) Foot=Ankle;
                }
            }
        } else Limb.Anchor=nullptr;
        // Forward speed buys no extra vertical reach. A tread first
        // seen above the falling ankle cannot lift it through a cap.
        // Limit the active stroke in both directions. The free ankle
        // still deflects off actual surfaces in the sweep below.
        if(PredictTread&&!Reset&&!Amputated&&!HadTread) {
            const double FreeHeight=LastFoot.Z+RootTravelZ;
            const double Stroke=Dt*ExtensionRate;
            if(FMath::Abs(Foot.Z-FreeHeight)>Stroke) {
                Foot.Z=FMath::Clamp(Foot.Z,FreeHeight-Stroke,FreeHeight+Stroke);
                Limb.Anchor.Reset();
            }
        }
        // The support probe describes a landing, not the current free
        // joint. Arrest an unweighted foot and a swinging knee on the
        // near side of the actual tread before bending the muscle.
        auto SweepJoint=[&](V From,V& Joint,double Width)->V {
            auto Stop=Trace(From,Joint,Width,G.Body);
            // The broad flesh may start pressed against a neighbouring
            // bar. The joint itself must still stay on its entry side.
            if(Stop.bStartPenetrating&&From!=Root) Stop=Trace(From,Joint,0.,G.Body);
            if(!Stop.IsValidBlockingHit()||!Stop.GetComponent()||!Stop.GetComponent()->IsPhysicsCollisionEnabled()) return V::ZeroVector;
            Joint=Stop.Location+Stop.Normal*.32;
            return Stop.Normal;
        };
        V SwingFace=V::ZeroVector;
        if(!Limb.Anchor.IsValid()&&(!Contact||!Paw->Seated)) {
            // Picking a handhold cannot make the hand narrower while
            // it is still reaching past a rail. Fold the toes against
            // the face only within the last wrist radius of the seat.
            const double Shaft=G.ShaftRadius();
            const double Open=Contact?FMath::SmoothStep(.0,Shaft,V::Dist(Paw->Point,Paw->Sole)):1.;
            const double Width=Stilt&&Scramble&&!Amputated?FMath::Lerp(.064*Radius,Shaft,Open):.064*Radius;
            if(Stilt&&Scramble&&!Reset&&!Amputated) {
                // A rail arrests only the inward part of a free swing.
                // Sweep the remaining travel along its face. A second
                // face can guide the ankle along an edge, a third stops it.
                V From=LastAnkle;
                for(int Face=0;Face<3;++Face) {
                    // A rail can deflect a free wrist through a planted
                    // one even with distinct goals. Give back only the
                    // part of this swing which closes toward that wrist.
                    // Keep the remaining stroke, then sweep it as usual.
                    const double PadSpace=2.*G.ShaftRadius();
                    for(int j=0;j<6;++j) {
                        const auto& Loaded=Strand.Paws[j];
                        if(j==PadIndex||!Loaded.Base.IsValid()||Loaded.Reaction.IsNearlyZero()) continue;
                        const V Seat=Loaded.Point+Loaded.Normal*(.064*Radius);
                        if(FMath::PointDistToSegment(Seat,From,Foot)>=PadSpace) continue;
                        const V BackToHip=(Hip-Seat).GetSafeNormal();
                        const double Limit=FMath::Min(PadSpace,(From-Seat)|BackToHip);
                        Foot+=BackToHip*FMath::Max(.0,Limit-((Foot-Seat)|BackToHip));
                    }
                    const auto Stop=Trace(From,Foot,Width,G.Body);
                    if(!Stop.GetComponent()||!Stop.GetComponent()->IsPhysicsCollisionEnabled()) break;
                    if(Stop.bStartPenetrating&&Face) {Foot=From;break;}
                    if(!Stop.IsValidBlockingHit()) break;
                    const V Along=V::VectorPlaneProject(Foot-Stop.Location,Stop.Normal);
                    Foot=Stop.Location+Stop.Normal*.32;
                    if(Face==2||Along.SizeSquared()<=.32*.32) break;
                    From=Foot;
                    Foot+=Along;
                }
            }
            SwingFace=SweepJoint(Root,Foot,Width);
            // A wrist can see a hold through the gap between two bars
            // while its calf approaches from the other side. The knee
            // owns this reach. Stop the new stroke on its side of the
            // obstruction before the ankle can start transmitting load.
            if(Stilt&&Contact&&!Reset&&!Amputated) {
                const V Block=SweepJoint(LastHinge,Foot,Width);
                if(!Block.IsZero()) SwingFace=Block;
            }
            if(Contact) Paw->Sole=Foot-SoleUp*(.064*Radius);
        }
        if(StopAtWall(Foot,G.ShaftRadius()*1.14)) {
            Limb.Anchor.Reset();
            SwingFace=Axes[Walls-1];
        }
        // A ray from the trunk to a swinging toe can strike the side of
        // a vent well behind the ankle's destination. Keep the required
        // normal correction, but spend only the rest of the free stroke
        // along the face. The temporal sweep still checks this new path.
        if(Stilt&&!Amputated&&!Reset&&!Limb.Anchor.IsValid()&&(!Contact||!Paw->Seated)) {
            const V StrokeDelta=Foot-FromTread;
            const double Push=FMath::Max(0.,StrokeDelta|SwingFace);
            if(StrokeDelta.SizeSquared()>FreeStroke*FreeStroke) {
                const V Out=SwingFace*FMath::Min(Push,FreeStroke);
                const double Budget=FMath::Sqrt(FMath::Max(.0,FreeStroke*FreeStroke-Push*Push));
                Foot=FromTread+Out+(StrokeDelta-Out).GetClampedToMaxSize(Budget);
                if(Contact) Paw->Sole=Foot-SoleUp*(.064*Radius);
            }
        }
        // A reach can finish in contact on the other side of a post.
        // Test the final displacement, including the motion introduced
        // by the core sweep, before giving any hold a reaction.
        const V BeforeTravel=Foot;
        if(!Reset&&!Amputated&&V::DistSquared(LastFoot,Foot)>1.) {
            for(int j=0;j<3;++j) {
                auto Stop=Trace(LastFoot,Foot,.054*Radius,G.Body);
                if(Stop.bStartPenetrating) Stop=Trace(LastFoot,Foot,0.,G.Body);
                if(!Stop.IsValidBlockingHit()||!Stop.GetComponent()||!Stop.GetComponent()->IsPhysicsCollisionEnabled()) break;
                // The torso can already be over a parapet while a
                // recovering toe is below its projecting metal cap.
                // Find the upper edge and lift on the approach side.
                // A vertical rise may first need a short outward peel.
                if(j==0&&!Scramble&&(!Limb.Anchor.IsValid()||!HadTread)&&Stop.ImpactNormal.Z<.48&&
                   Hip.Z>LastFoot.Z+.34*Radius) {
                    const V Out=Flat(Stop.ImpactNormal).GetSafeNormal();
                    const double Gauge=.054*Radius;
                    const V Over=Stop.ImpactPoint-Out*Gauge;
                    const double Top=FMath::Min(Hip.Z,LastFoot.Z+1.27*Radius);
                    const auto Cap=Trace(V(Over.X,Over.Y,Top),Over-Up*Gauge,Gauge,G.Body);
                    if(Cap.IsValidBlockingHit()&&Cap.ImpactNormal.Z>.62&&
                       Cap.Location.Z>=LastFoot.Z-.02*Radius&&
                       ((Hip-LastFoot)|Out)<-.35*Radius) {
                        const double Rise=Cap.Location.Z+Gauge-LastFoot.Z;
                        bool Lifted=false;
                        for(double Back:{.0,.12,.25,.47}) {
                            const V Away=Out*(Back*Radius);
                            V Step=Away+Up*Rise;
                            if(Trace(LastFoot,LastFoot+Step,Gauge,G.Body).bBlockingHit) {
                                if(!Back||Trace(LastFoot,LastFoot+Away,Gauge,G.Body).bBlockingHit||
                                   Trace(LastFoot+Away,LastFoot+Step,Gauge,G.Body).bBlockingHit) continue;
                                Step=Away;
                            }
                            Foot=LastFoot+Step.GetClampedToMaxSize(FreeStroke);
                            if(ControlRun&& &G==&Player)
                                UE_LOG(LogTemp,Display,TEXT("Toe lift %d leg %d from %s to %s over %s"),
                                    Frame-48,i,*LastFoot.ToCompactString(),*Foot.ToCompactString(),*Cap.ImpactPoint.ToCompactString());
                            Lifted=true;
                            break;
                        }
                        if(Lifted) {Limb.Anchor.Reset();break;}
                    }
                }
                const V Next=Stop.Location+Stop.Normal*.32;
                const V Slide=V::VectorPlaneProject(Foot-Next,Stop.Normal);
                Foot=j<2?Next+Slide:Next;
            }
            if(Contact) {
                Paw->Sole=Foot-SoleUp*(.064*Radius);
                Paw->Seated=Paw->Load>.45&&V::DistSquared(Paw->Point,Paw->Sole)<=1.;
            }
        }
        // If a ledge blocks the knee travel needed to reach a lower
        // tread, keep the free ankle on its swept path. Wait for the
        // knee to slide clear before committing a new plant.
        const double KneeWidth=G.ShaftRadius()*1.14;
        const double Shin=2.36*Radius;
        if(Stilt&&!Scramble&&!Reset&&!Amputated&&!HadTread&&
           V::DistSquared(LastHinge,Foot)>Shin*Shin) {
            V Needed=Foot+(LastHinge-Foot).GetClampedToMaxSize(Shin);
            if(!SweepJoint(LastHinge,Needed,KneeWidth).IsZero()) {
                const V Along=(Foot-LastFoot).GetSafeNormal();
                const V Offset=LastHinge-LastFoot;
                const double Axial=Offset|Along;
                const double AnkleReach=Axial+FMath::Sqrt(FMath::Max(.0,Shin*Shin-Offset.SizeSquared()+Axial*Axial));
                Foot=LastFoot+(Foot-LastFoot).GetClampedToMaxSize(FMath::Max(.0,AnkleReach));
                Limb.Anchor.Reset();
            }
        }
        // A cap can stop the first swing short of its probe while the
        // spread toes still land on top. Store that swept ankle before
        // the next Follow. An existing contact cannot slide to a new
        // place if an obstacle prevents it following the support.
        if(Limb.Anchor.IsValid()&&!Foot.Equals(BeforeTravel,.001)) {
            if(HadTread) Limb.Anchor.Reset();
            else Limb.Seat(Limb.Anchor.Get(),Limb.Instance,Foot,Limb.GroundNormal,Limb.ToeAxis);
        }
        // Predict compression from the joint, but publish a force
        // only after checking the deformed sole on this same support.
        const FCreature::FPlant Tread{Limb.Anchor,Foot-Up*Radius*.064,Limb.GroundNormal,i,Limb.Instance};
        const bool Gripping=Contact&&Paw->Seated;
        const double Planted=Limb.Anchor.IsValid()||Gripping?1.:0.;
        const double Reaction=Gripping?FMath::Min(2.,Paw->Reaction.Size()):Limb.Anchor.IsValid()?
            G.Support(Tread,G.LastSpeed)/Tune.Gravity:0.;
        // The pad reacts at contact. Its muscle stays loaded for part
        // of a step as the adjacent foot takes over.
        auto Response=[&](double Force) {
            return FCreature::FLimb::Response(Reactions[i],Force,Dt);
        };
        Limb.Reaction=Response(Reaction);
        const double Stance=Planted*(.4+.6*FMath::Max(0.,-Beat)*Pace);
        // The global brace already accounts for the mean load. The
        // earlier tripod bends more by the excess over its opposite.
        const double Difference=Reactions[i]-Reactions[(i+3)%6];
        const double Bearing=FMath::Clamp(Limb.Reaction*Stance,.0,1.4);
        const double KneeLoad=Crouch+G.LandingBend*.38*FMath::Clamp(Difference,-1.,1.);
        // The hip already contributes 47 percent of its descent to the
        // bend target. Pass the rest through the existing knee spring.
        const double Flex=.083*Planted+.16*G.Feed+.32*Bearing+
            (Stilt&&!Scramble&&!Amputated?.53*Limb.SeatBend:0.);
        const double Extension=Pushing?FCreature::Extension(G.Preload):0.;
        V Target=FMath::Lerp(Hip,Foot,.53)+SoleUp*Radius*(Amputated?.16:Stilt?1.37-Flex-KneeLoad*.52-Limb.Fold*.87-Extension*.86:.40-Flex*.44)
            +Radial*(Radius*(Amputated?.08:.36+Flex*.41+Crouch*.23+Limb.Fold*.37-Extension*.27)+3*FMath::Cos(Time*6+i));
        if(Stilt&&!Scramble&&!Amputated) {
            // A wrist directly below its hip cannot lift a knee by
            // bending back along the shin. Turn that part of the bend
            // out around the socket while the foot passes underneath.
            const V Axis=(Foot-Hip).GetSafeNormal(1.e-6,-Up);
            const double Reverse=FMath::Max(.0,(Hip-Target)|Axis);
            const V Side=V::VectorPlaneProject(Radial,Axis).GetClampedToMaxSize(1.);
            Target+=(Axis*Reverse+Side*FMath::Min(.52*Radius,Reverse*.72))*(1.-Limb.Fold);
        }
        if(Scramble) {
            // In a wall stroke the elbow opens away from the contact
            // while loaded, and folds towards the flank as the wrist
            // peels. A vertical knee lift would splay the free legs
            // above the back during the turn past the parapet.
            const double Press=FMath::Min(1.,Limb.Reaction);
            const double Brace=Gripping?.5+.5*Press:.32*Press;
            V Rest;
            if(Stilt) {
                // Bend in the plane of this socket. A common wall
                // normal folds all six elbows into parallel loops.
                // Tension straightens an arm. A pushing leg bows out.
                const V Axis=(Foot-Hip).GetSafeNormal(1.e-6,-Up);
                const double Axial=Gripping?FMath::Clamp(Paw->Reaction|Axis,-1.,1.):0.;
                const double Used=V::DistSquared(Hip,Foot)/FMath::Square(3.43*Radius);
                const double Leverage=FMath::Sqrt(FMath::Max(.0,1.-Used));
                const V Out=Contact?SoleUp:Strand.Climbing?WallOut:V::ZeroVector;
                const V Pole=V::VectorPlaneProject(SocketAxis+Out*(Contact?.92:.43),Axis).GetClampedToMaxSize(1.);
                Rest=FMath::Lerp(Hip,Foot,.47)+Pole*(Radius*Leverage*(.87-.24*Axial));
            } else {
                const double Open=FMath::Clamp((Foot-Hip).Size()/Radius,.0,1.8);
                const V Side=V::VectorPlaneProject(Radial,(Foot-Hip).GetSafeNormal()).GetSafeNormal();
                const V Inertia=(G.LastSpeed*.061).GetClampedToMaxSize(.29*Radius);
                Rest=FMath::Lerp(Hip,Foot,.47)+Radius*(SoleUp*(.32+.12*Open-.22*Brace)+
                    Side*(.134+.16*Brace)-Up*.118)-Inertia*(1.-Brace);
            }
            Target=FMath::Lerp(Target,Rest,FMath::SmoothStep(.0,.51,Strand.Grip));
        }
        if(Reset) Limb.Hinge=Target;
        const V LastKnee=Limb.Hinge;
        // A damped joint with hard reach limits. Free feet fall, planted
        // feet follow the supporting body until the tendon runs out of reach.
        for(float Left=Dt;Left>0;Left-=.008f) {
            double Step=FMath::Min(Left,.008f);
            Limb.Speed+=((Target-Limb.Hinge)*493-Limb.Speed*23-Up*Tune.Gravity)*Step;
            Limb.Hinge+=Limb.Speed*Step;
            Limb.Hinge=Hip+(Limb.Hinge-Hip).GetClampedToMaxSize(Radius*(Stilt?1.76:1.02));
            Limb.Hinge=Foot+(Limb.Hinge-Foot).GetClampedToMaxSize(Radius*(Stilt?2.36:1.23));
        }
        const V Before=Limb.Hinge;
        Limb.Hip=Hip;
        Limb.Tip=Foot;
        StopAtWall(Limb.Hinge,G.ShaftRadius()*1.72);
        if(Stilt&&Scramble&&!Reset&&!Amputated) {
            // Adjacent legs on one flank can fold across one another
            // even with clear wrists. Use the knee's full muscle width.
            if(Contact) for(int j=0;j<6;++j) {
                if(j==i||(G.TendonCuts&(1<<j))) continue;
                const auto& Neighbour=Strand.Paws[FTether::PadForLeg[j]];
                if(!Neighbour.Base.IsValid()) continue;
                // A wrist already transmitting force occupies its old
                // bend until it moves. Route an incoming elbow around
                // that calf even when the calf solves later in the loop.
                // A later swing target has no such claim on the space.
                if(j>i&&(!Neighbour.Seated||Neighbour.Reaction.IsNearlyZero())) continue;
                ClearFold(Limb,G.LimbState[j],1.41*G.ShaftRadius());
            }
            // A glancing wire can intercept the line from the core
            // without stopping the elbow. Slide the joint along the
            // contact plane before checking its final clearance. Keep
            // the part of the actual swing on this side of the wire.
            auto SlideKnee=[&](V From) {
                const auto HitKnee=Trace(From,Limb.Hinge,KneeWidth,G.Body);
                if(!HitKnee.IsValidBlockingHit()||!HitKnee.GetComponent()||
                   !HitKnee.GetComponent()->IsPhysicsCollisionEnabled()) return;
                const V Plane=HitKnee.Location+HitKnee.Normal*.32;
                Limb.Hinge=Plane+V::VectorPlaneProject(Limb.Hinge-Plane,HitKnee.Normal);
            };
            SlideKnee(Root);
            SlideKnee(LastKnee);
            Limb.Hinge=Hip+(Limb.Hinge-Hip).GetClampedToMaxSize(Radius*1.76);
            Limb.Hinge=Foot+(Limb.Hinge-Foot).GetClampedToMaxSize(Radius*2.36);
        }
        V KneePlane=SweepJoint(Root,Limb.Hinge,KneeWidth);
        // Retraction towards the trunk can cut across a stay that
        // the earlier tangent motion had cleared. Sweep the final
        // travel before committing the knee and its outgoing speed.
        if(!Reset&&!Amputated&&V::DistSquared(LastKnee,Limb.Hinge)>.25) {
            const V Goal=Limb.Hinge;
            const V Face=SweepJoint(LastKnee,Limb.Hinge,KneeWidth);
            if(Scramble&&!Face.IsZero()) KneePlane=Face;
            if(Stilt&&!Scramble&&!Face.IsZero()) {
                // A ledge arrests the inward stroke. Spend the rest
                // along its face and sweep both chords again.
                Limb.Hinge+=V::VectorPlaneProject(Goal-Limb.Hinge,Face);
                Limb.Hinge=Hip+(Limb.Hinge-Hip).GetClampedToMaxSize(Radius*1.76);
                Limb.Hinge=Foot+(Limb.Hinge-Foot).GetClampedToMaxSize(Shin);
                KneePlane=SweepJoint(Root,Limb.Hinge,KneeWidth);
                const V LastPlane=SweepJoint(LastKnee,Limb.Hinge,KneeWidth);
                if(!LastPlane.IsZero()) KneePlane=LastPlane;
            }
        }
        // A final knee sweep can arrest the elbow while its shoulder
        // keeps travelling. Project back on the supporting tangent
        // with the same reach limits as the damped two-link solve.
        auto SeatKnee=[&](V Pivot,double Length,V Far,double OtherLength) {
            if(V::DistSquared(Pivot,Limb.Hinge)<=Length*Length) return;
            if(KneePlane.IsZero()&&Walls) KneePlane=Axes[Walls-1];
            const double Gap=(Limb.Hinge-Pivot)|KneePlane;
            const double Span=FMath::Sqrt(FMath::Max(.0,Length*Length-Gap*Gap));
            const V Centre=Pivot+KneePlane*Gap;
            V Bend=Centre+(Limb.Hinge-Centre).GetClampedToMaxSize(Span);
            SweepJoint(Root,Bend,KneeWidth);
            SweepJoint(LastKnee,Bend,KneeWidth);
            if(Scramble&&!KneePlane.IsZero()&&Span>.32&&
               V::DistSquared(Bend,Pivot)>Length*Length+1.e-6) {
                // The straight correction can run back through the
                // wire. On the tangent, the reach sphere cuts out a
                // circle. Its intersection with the remaining stroke
                // gives the two limits of the permitted knee arc.
                const V PriorOffset=LastKnee-Centre;
                const V Across=V::VectorPlaneProject(PriorOffset,KneePlane);
                const double Width=Across.Size();
                if(Width>.32) {
                    const double Cosine=(Span*Span+PriorOffset.SizeSquared()-FreeStroke*FreeStroke)/(2.*Span*Width);
                    const double Arc=FMath::Acos(FMath::Clamp(Cosine,-1.,1.));
                    const V Axis=Across/Width,Side=KneePlane^Axis;
                    double LeastTurn=DBL_MAX;
                    for(double Sign:{-1.,1.}) {
                        auto Clear=[&](double Turn) {
                            V Point=Centre+(Axis*FMath::Cos(Turn)+Side*(Sign*FMath::Sin(Turn)))*Span;
                            if(V::DistSquared(Point,Far)>OtherLength*OtherLength||
                               V::DistSquared(Point,LastKnee)>FreeStroke*FreeStroke+1.e-6||
                               !SweepJoint(LastKnee,Point,KneeWidth).IsZero()||
                               !SweepJoint(Root,Point,KneeWidth).IsZero()) return false;
                            if(Turn<LeastTurn) {Bend=Point;LeastTurn=Turn;}
                            return true;
                        };
                        // Either end of the allowable arc can touch a
                        // different rail. Bracket the first opening
                        // instead of requiring a clear end point.
                        if(Arc<=0.) continue;
                        const int Slices=FMath::CeilToInt(Arc*Span/FMath::Max(.32,.44*KneeWidth));
                        double Lo=0.,Hi=0.;
                        bool Open=false;
                        for(int k=0;k<=Slices;k++) {
                            Hi=Arc*k/Slices;
                            if(Hi>=LeastTurn) break;
                            if(Clear(Hi)) {Open=true;break;}
                            Lo=Hi;
                        }
                        if(!Open) continue;
                        while((Hi-Lo)*Span>.32) {
                            const double Mid=.5*(Lo+Hi);
                            if(Clear(Mid)) Hi=Mid;
                            else Lo=Mid;
                        }
                    }
                }
            }
            if(V::DistSquared(Bend,Pivot)<V::DistSquared(Limb.Hinge,Pivot)&&
                V::DistSquared(Bend,Far)<=FMath::Square(OtherLength)) Limb.Hinge=Bend;
        };
        if(Stilt&&!Amputated) {
            SeatKnee(Hip,1.76*Radius,Foot,Shin);
            SeatKnee(Foot,Shin,Hip,1.76*Radius);
            // A stopped knee may still lie inside the torso while
            // the toe reaches a real tread. Only a clear shin can
            // start a new support. Keep the ankle on its swept path.
            if(!Scramble&&!Cresting&&!HadTread&&Limb.Anchor.IsValid())
                for(int Row=Sections/2;Row<Sections;++Row) {
                    if(V::DistSquared(Root,Limb.At(double(Row)/(Sections-1)))>=Radius*Radius) continue;
                    Limb.Anchor.Reset();
                    Limb.Reaction=Response(0.);
                    break;
                }
        }
        if(ControlRun&&Scramble&&Stilt&& &G==&Player&&V::Dist(LastKnee,Limb.Hinge)>FreeStroke*.75)
            UE_LOG(LogTemp,Display,TEXT("Hinge motion %d leg %d stroke %.2f from %s before %s after %s target %s"),
                Frame-48,i,FreeStroke,*LastKnee.ToCompactString(),*Before.ToCompactString(),
                *Limb.Hinge.ToCompactString(),*Target.ToCompactString());
        if(!Before.Equals(Limb.Hinge)) {
            const V Away=(Limb.Hinge-Before).GetSafeNormal();
            Limb.Speed-=Away*FMath::Min(.0,Limb.Speed|Away);
        }
        if(Amputated) Limb.Hinge=Hip+(Limb.Hinge-Hip).GetClampedToMaxSize(Radius*.52);
        // A planted palm stays on the same patch as the shoulders
        // rotate over it. Peel the digits before turning for the
        // next stroke. Wall grips are fixed supports.
        if(Gripping&&!Supporting) Limb.ToeAxis=Radial;
        const V ToeAxis=(Limb.Anchor.IsValid()||Gripping)&&!Limb.ToeAxis.IsZero()?Limb.ToeAxis:Radial;
        Details.Foot(G,i,ToeAxis,Limb.Anchor.IsValid()?Limb.GroundNormal:SoleUp,Angle,Gripping,New);
        auto Path=[&](double U) {return Limb.At(U);};
        V Side=(SkinFrame.TransformPosition(G.Pose[Rim[0]])-Hip).GetSafeNormal(1.e-6,Up);
        double Distance=0;
        for(int j=0;j<Sections;j++) {
            double U=double(j)/(Sections-1);
            const V Center=Path(U);
            if(j) Distance+=V::Dist(Center,Path(double(j-1)/(Sections-1)));
            V Dir1=(Path(U+.01)-Path(U-.01)).GetSafeNormal();
            Side=V::VectorPlaneProject(Side,Dir1).GetSafeNormal(1.e-6,Up^Radial);
            V Other=Dir1^Side;
            double Width=G.ShaftRadius()*Limb.Width(Amputated?U*.42:U);
            const double Heel=FMath::SmoothStep(.824,.99,U);
            // A contracting thigh thickens ahead of the kneecap. The rear
            // tendon stays narrow, with the calf taking load on landing.
            const double Thigh=FMath::Max(0.,1.-FMath::Square((U-.21)/.25));
            const double Calf=FMath::Max(0.,1.-FMath::Square((U-.662)/.18));
            const double Knee=FMath::Max(0.,1.-FMath::Square((U-.49)/.083));
            const double GroundPressure=FMath::Min(1.,Limb.Reaction);
            Width*=1.+Heel*(.13+.59*GroundPressure)+Thigh*(.24+.38*Bearing)
                +Calf*(.19+.26*Bearing+.19*GroundPressure)+Knee*.29;
            Width*=1.+.115*FMath::Sin(26*U+i)+.07*FMath::Sin(8*U+i);
            if(j==Sections-1) Width*=.34;
            const double TurnAcross=.56+.47*FMath::Sin(6.7*U+i)+.09*FMath::Cos(27*U);
            const double Skew=.42*FMath::Sin(PI*U);
            const double StandingOut=FMath::SmoothStep(.11,.37,U)*(1.-FMath::SmoothStep(.72,.91,U))
                *(.88+.21*Bearing+.14*GroundPressure);
            for(int k=0;k<Sides;k++) {
                double A=2*PI*k/Sides;
                V Normal=Side*FMath::Cos(A)+Other*FMath::Sin(A);
                double Crest=1+.14*FMath::Cos(4*A+U*7)+.073*FMath::Sin(5*A-U*11+i+2*Time);
                const double Ridge=FMath::Pow(FMath::Max(0.,FMath::Cos(7*A-U*5+i)),6.);
                // The two extensors share the muscle's topology.
                // A bar pressing into a ridge now bends its bed too.
                // Compress the grooves beside each tendon as it loads.
                const double PathAngle=A-TurnAcross;
                const double Large=FMath::Max(0.,FMath::Cos(PathAngle));
                const double Small=FMath::Max(0.,-FMath::Cos(PathAngle+Skew));
                const double Relief=StandingOut*(.22*FMath::Pow(Large,26.)+.14*FMath::Pow(Small,33.)
                    -.042*(FMath::Pow(Large,7.)+FMath::Pow(Small,9.)));
                V Vertex=Center+Normal*Width*(Crest+.114*Ridge+Relief);
                // A walking ankle rolls over its toes. An adhesive
                // ankle presses straight into the measured hold, even
                // when the pad is only just hooked over a return.
                if(Limb.Anchor.IsValid()) Vertex+=ToeAxis*(Radius*.052*Heel);
                if(Gripping) Vertex-=SoleUp*Radius*(.064+.036*GroundPressure)*Heel;
                if(Limb.Anchor.IsValid()) Vertex-=Limb.GroundNormal*Radius*(.048+.036*GroundPressure)*Heel;
                // R, G and B expose cut, fascia and bruising in Flesh.
                // Raised fibres are intact tissue. SkinJoin carries the
                // mantle's real wounds onto each root before it opens.
                const double Bruise=Amputated?FMath::SmoothStep(.32,.68,U)*(.59+.23*FMath::Sin(19*U+A*3.)):0.;
                Pigment.Emplace(Amputated&&U>.81?30:255,255,255-177*Bruise,255);
                Grain.Emplace(double(k)/Sides,Distance/(Radius*2.41));
                if(Limb.Anchor.IsValid()) {
                    const V Plane=Foot-Up*(Radius*.061);
                    Vertex-=Limb.GroundNormal*FMath::Min(.0,(Vertex-Plane)|Limb.GroundNormal);
                }
                for(int Face=0;Face<Walls;Face++) {
                    const V N=Axes[Face];
                    Vertex-=N*FMath::Min(.0,(Vertex-Faces[Face])|N);
                }
                if(Gripping&&U>.54) Vertex-=SoleUp*FMath::Min(.0,(Vertex-Paw->Point)|SoleUp);
                if(G.Enveloped>0) {
                    const double Pull=FMath::SmoothStep(.14*U,1.,double(G.Enveloped));
                    Vertex=FMath::Lerp(Vertex,G.DrawTo,Pull)
                        +Radial*Radius*.46*FMath::Sin(PI*Pull)*FMath::Sin(5*U+i+17*Time);
                }
                // Start on the original moving edge, carrying the shoulder
                // folds into the leg before the knee takes over the bend.
                if(U<.28) {
                    const V SkinPoint=SkinFrame.TransformPosition(G.SocketVertex(Rim[k]));
                    const V SkinNormal=SkinFrame.TransformVectorNoScale(G.Normals[Rim[k]]);
                    const double Blend=FMath::SmoothStep(.0,.28,U);
                    Vertex=FMath::Lerp(SkinPoint+(Center-Hip)*.71,Vertex,Blend);
                    Normal=FMath::Lerp(SkinNormal,Normal,Blend).GetSafeNormal();
                }
                P.Add(Vertex-Root);Normals.Add(Normal);UV.Emplace(double(k)/Sides,Distance/(Radius*1.21));
                T.Emplace(Normal^Dir1,false);
            }
        }
        V ToeOrigin=Gripping?Foot-Root:V::ZeroVector;
        bool Reachable=true;
        // A large bend can put an adjacent strip on a different
        // contact, for example the cap directly above a sill. Repeat
        // only while the last projection still moved the skin.
        for(int Pass=0;Pass<FCreature::LegRows;++Pass) {
            double Movement=0.;
            if(G.Enveloped<=0.) Details.PressAgainstLegs(P,Sides,Movement);
            const bool Clear=Details.Resolve(G,Root,P,Sides,Movement,ToeOrigin,!Reachable);
            // A digit caught between bars can alternate between two
            // locally clear faces. If the skin is still moving farther
            // than a shaft radius after resolving adjacent rings, the
            // proposed grip cannot hold. Withdraw it with the calf.
            Reachable&=Clear&&!(Pass>=2&&Movement>G.ShaftRadius());
            // A trapped digit cannot keep curling around a hold
            // that failed the joint limit. Peel back on the same
            // side as the calf before checking adjacent rails.
            if(!Reachable) ToeOrigin=V::ZeroVector;
            if(ControlRun&& &G==&Player&&(!Clear||Pass||Movement>.15*G.ShaftRadius()))
                UE_LOG(LogTemp,Display,TEXT("Sole projection %d leg %d pass %d peak %.3f clear %d anchor %s ankle %s"),
                    Frame-48,i,Pass,Movement,int(Clear),*GetNameSafe(Limb.Anchor.Get()),*Foot.ToCompactString());
            // A corner can roll along the folded shin by more than
            // one band per pass. Finish the release while it still moves.
            if(Movement<.025||(Reachable&&(Pass>=2||Movement<=.15*G.ShaftRadius()))) break;
        }
        if(Details.Prior[0]&&!Amputated) for(int Pass=0;Pass<4;++Pass) {
            double Movement=0.;
            Details.Resolve(G,Root,P,Sides,Movement,ToeOrigin,!Reachable,true);
            if(Pass==3&&Movement>.025&&ControlRun&& &G==&Player)
                UE_LOG(LogTemp,Display,TEXT("Press motion %d leg %d still %.3f"),Frame-48,i,Movement);
            if(Movement<.025) break;
        }
        const bool ProbeBend=ControlRun&&Scramble&&Stilt&& &G==&Player;
        const bool FailedReach=Scramble&&Stilt&&!Reachable&&!Contact&&!Amputated&&!Reset;
        const bool Seeking=Scramble&&Stilt&&Contact&&!Supporting&&!Gripping&&!Reset;
        if(ProbeBend||FailedReach||Seeking) {
            auto Drift=[&](int Row) {
                V Sum=V::ZeroVector;
                for(int Index=0;Index<Sides;++Index)
                    Sum+=P[P.Num()-(Sections-Row)*Sides+Index];
                return Root+Sum/Sides-Path(double(Row)/(Sections-1));
            };
            const V MidDrift=Drift(Sections/2),EndDrift=Drift(Sections-2);
            if(ProbeBend&&(!Reachable||MidDrift.Size()>G.ShaftRadius()||EndDrift.Size()>G.ShaftRadius()))
                UE_LOG(LogTemp,Display,TEXT("Flesh travel %d leg %d clear %d hinge %s sole %s"),
                    Frame-48,i,int(Reachable),*MidDrift.ToCompactString(),*EndDrift.ToCompactString());
            // A finger can enter a gap that stops the palm. Measure
            // the compressed wrist at its last full ring, before the
            // cap. If every corner was held back past the joint, take
            // the blocked part out of the stroke. Keep the slide and
            // the current skin contact for the next reach.
            constexpr double WristU=double(Sections-2)/(Sections-1);
            const double WristWidth=G.ShaftRadius()*Limb.Width(WristU);
            if(Seeking&&EndDrift.SizeSquared()>WristWidth*WristWidth) {
                const V Out=EndDrift.GetSafeNormal();
                const double Closing=(LastFoot-Foot)|Out;
                const V Centre=Path(WristU);
                double Over=EndDrift.Size();
                for(int j=0;j<Sides&&Over>0.;++j) {
                    const V Here=Root+P[P.Num()-2*Sides+j];
                    Over=FMath::Min(Over,(Here-Centre)|Out);
                }
                if(Over>0.&&Closing>0.) {
                    const double Stop=FMath::Min3(Closing,EndDrift.Size(),Over+WristWidth);
                    V Seat=Foot+Out*Stop;
                    SweepJoint(Root,Seat,.064*Radius);
                    SweepJoint(LastFoot,Seat,.054*Radius);
                    if(V::DistSquared(Seat,LastFoot)<=FreeStroke*FreeStroke&&
                       V::DistSquared(Seat,Limb.Hinge)<=Shin*Shin&&
                       V::DistSquared(Seat,Hip)<=FMath::Square(3.43*Radius)&&
                       V::DistSquared(Seat,Foot+EndDrift)<EndDrift.SizeSquared()&&
                       SweepJoint(Root,Seat,.064*Radius).IsZero()) {
                        if(ProbeBend) UE_LOG(LogTemp,Display,TEXT("Wrist reaction %d leg %d depth %.3f from %s to %s"),
                            Frame-48,i,Over,*Foot.ToCompactString(),*Seat.ToCompactString());
                        Limb.Tip=Foot=Seat;
                        Paw->Sole=Foot-SoleUp*(.064*Radius);
                        Paw->Seated=false;
                    }
                }
            }
            // A free knee can be squeezed completely outside its own
            // skin. Carry the reaction back to the joint before the
            // next stroke. Only correct the part past the nearest
            // bearing point of the actual compressed ring.
            if(FailedReach&&!MidDrift.IsNearlyZero()) {
                const V Out=MidDrift.GetSafeNormal();
                double Over=MidDrift.Size();
                for(int j=0;j<Sides;++j) {
                    const V Here=Root+P[P.Num()-(Sections-Sections/2)*Sides+j];
                    Over=FMath::Min(Over,(Here-Limb.Hinge)|Out);
                }
                if(Over>0.) {
                    V Bend=Limb.Hinge+Out*Over;
                    Bend=LastKnee+(Bend-LastKnee).GetClampedToMaxSize(FreeStroke);
                    if(V::DistSquared(Bend,Hip)<=FMath::Square(1.76*Radius)&&
                       V::DistSquared(Bend,Foot)<=Shin*Shin&&
                       V::DistSquared(Limb.Hinge+MidDrift,Bend)<MidDrift.SizeSquared()&&
                       SweepJoint(LastKnee,Bend,KneeWidth).IsZero()&&
                       SweepJoint(Root,Bend,KneeWidth).IsZero()) {
                        Limb.Hinge=Bend;
                        Limb.Speed-=Out*FMath::Min(.0,Limb.Speed|Out);
                        if(ProbeBend) UE_LOG(LogTemp,Display,TEXT("Knee reaction %d leg %d depth %.3f position %s"),
                            Frame-48,i,Over,*Limb.Hinge.ToCompactString());
                    }
                }
            }
        }
        if(ControlRun&&Scramble&&Stilt&&!Amputated)
            UE_LOG(LogTemp,Display,TEXT("Strider reach %d leg %d pad %d target %d load %.3f hip %s knee %s ankle %s"),
                Frame-48,i,PadIndex,int(Contact),Reaction,*Hip.ToCompactString(),
                *Limb.Hinge.ToCompactString(),*Foot.ToCompactString());
        if(FormsRun&&Stilt&& &G==&Player) UE_LOG(LogTemp,Display,
            TEXT("Strider tread %d leg %d plant %d load %.2f root %.1f hip %.1f knee %.1f toe %.1f vertical %.1f"),
            Frame-48,i,int(Planted),double(Limb.Reaction),Root.Z,Hip.Z,Limb.Hinge.Z,Foot.Z,G.LastSpeed.Z);
        // Final skin checks alone miss a fast wrist passing completely
        // through a rung between poses. Bracket the solid with hits
        // from both ends of the chord. A curved motion can go around
        // an end, so retain the two faces for closer inspection.
        if(!Reset&&!Amputated&&TreadAudit::Enabled(*this,G)) {
            auto Chord=[&](const TCHAR* Joint,V A,V B) {
                if(V::DistSquared(A,B)<.25) return;
                const auto Enter=Trace(A,B,0.,G.Body);
                auto* Surface=Enter.GetComponent();
                if(!Enter.IsValidBlockingHit()||!Surface||!Surface->IsPhysicsCollisionEnabled()||
                    Surface->IsSimulatingPhysics()) return;
                const auto Leave=Trace(B,A,0.,G.Body);
                if(!Leave.IsValidBlockingHit()||Surface!=Leave.GetComponent()||Enter.Item!=Leave.Item||
                   Enter.Time+Leave.Time>=1.) return;
                const double Inward=(Enter.ImpactPoint-Leave.ImpactPoint)|Enter.ImpactNormal;
                if(Inward<=.5) return;
                const auto* Object=Parts.Find(Surface);
                UE_LOG(LogTemp,Display,TEXT("Joint chord %d leg %d joint %s through %.3f surface %s %s slot %d from %s to %s in %s out %s"),
                    Frame-48,i,Joint,Inward,Object?*Object->Finish:TEXT("fixed"),*GetNameSafe(Surface),Enter.Item,
                    *A.ToCompactString(),*B.ToCompactString(),*Enter.ImpactPoint.ToCompactString(),*Leave.ImpactPoint.ToCompactString());
            };
            Chord(TEXT("hip"),LastHip,Hip);
            Chord(TEXT("knee"),LastHinge,Limb.Hinge);
            Chord(TEXT("foot"),LastFoot,Foot);
        }
        Details.Orient(SkinRows,Sides);
        if(i<5&&G.Enveloped<=0.) Details.Keep(P,Sides);
        if(Limb.Anchor.IsValid()) {
            const V Normal=Tread.Normal;
            // The nearest toe can overhang the end of the parapet.
            // Check the remaining skin against this exact piece before
            // releasing. A neighbouring slab cannot inherit the load.
            auto VisitSole=[&](auto&& Test) {
                for(int k=P.Num()-Sides;k<P.Num();++k) if(Test(Root+P[k])) return true;
                for(int n=0;n<Details.Bands.Num();++n) {
                    const auto& Toe=Details.Bands[n];
                    for(int k=Toe.Steps*Toe.Sides/2;k<(Toe.Steps+1)*Toe.Sides;++k)
                        if(Test(Root+Details.P[Toe.Start+k])) return true;
                }
                return false;
            };
            double Best=DBL_MAX;
            V Press=Foot;
            VisitSole([&](V At) {
                const V Delta=At-Tread.Point;
                const double Score=FMath::Abs(Delta|Normal)+.075*Delta.Size();
                if(Score<Best) {Best=Score;Press=At;}
                return false;
            });
            FHitResult Seat;
            auto Supports=[&](V At) {
                Seat=Trace(At+Normal*6.,At-Normal*6.,0.,G.Body);
                return Seat.IsValidBlockingHit()&&Seat.GetComponent()==Limb.Anchor.Get()&&Seat.Item==Limb.Instance&&
                    Seat.ImpactNormal.Z>.45&&V::DistSquared(At,Seat.ImpactPoint)<=3.1*3.1;
            };
            if(Reachable&&(Supports(Press)||VisitSole([&](V At) {
                return !At.Equals(Press)&&FMath::Abs((At-Tread.Point)|Normal)<=3.1&&Supports(At);
            }))) {
                G.SupportMask|=1<<i;
                G.Plants.Add({Limb.Anchor,Seat.ImpactPoint,Seat.ImpactNormal,i,Seat.Item});
                // Support requires the seated skin for an extended leg.
                // Give the shoulder its first load from that verified
                // plant, using the same pre-step reaction exactly once.
                if(Intercept&&Reaction==0.)
                    Limb.Reaction=Response(G.Support(G.Plants.Last(),G.LastSpeed)/Tune.Gravity);
                TreadAudit::Seat(*this,G,i,false,Seat.GetComponent(),Seat.Item,Foot,Seat.ImpactPoint,Seat.ImpactNormal);
                if(ControlRun&&Cresting) UE_LOG(LogTemp,Display,TEXT("Roof pressure %d leg %d foot %s seat %s"),
                    Frame-48,i,*Foot.ToCompactString(),*Seat.ImpactPoint.ToCompactString());
            } else Limb.Anchor.Reset();
        }
        if((WingsRun||(ControlRun&&Stilt))&& &G==&Player) {
            if(!i) UE_LOG(LogTemp,Display,TEXT("Stride state %d dt %.8f radius %.4f speed %.3f vz %.3f reset %d wall %d preload %.4f"),
                Frame-48,double(Dt),Radius,G.LastSpeed.Size(),G.LastSpeed.Z,int(Reset),int(Scramble),double(G.Preload));
            // Count a tripod contact only after the actual skin
            // has passed the same receiver test as the force solver.
            const auto* Plant=!G.Plants.IsEmpty()&&G.Plants.Last().Index==i?&G.Plants.Last():nullptr;
            UE_LOG(LogTemp,Display,TEXT("Flight sole %d leg %d root %s ankle %s hip %s knee %s target %s hit %s slot %d plant %s point %s held %d reach %d fold %.3f from %s"),
                Frame-48,i,*Root.ToCompactString(),*Foot.ToCompactString(),*Hip.ToCompactString(),*Limb.Hinge.ToCompactString(),
                *Desired.ToCompactString(),*GetNameSafe(Hit.GetComponent()),Hit.Item,
                *GetNameSafe(Plant?Plant->Floor.Get():nullptr),*(Plant?Plant->Point:V::ZeroVector).ToCompactString(),
                int(Planted),int(Reachable),double(Limb.Fold),*FromTread.ToCompactString());
        }
        if(Gripping) {
            // A narrow bar can sit between the inner and outer toes.
            // Find actual purchase on the rim before accepting the foot.
            Paw->Seated=false;
            if(!Reachable) continue;
            for(int k=P.Num()-Sides;k<P.Num();++k) {
                const V Tip=Root+P[k];
                if(FMath::Abs((Tip-Paw->Point)|SoleUp)>3.1) continue;
                const auto Seat=Trace(Tip+SoleUp*6.,Tip-SoleUp*6.,0.,G.Body,Held);
                if(Seat.GetComponent()!=Paw->Base.Get()||Seat.Item!=Paw->Instance||
                   !Seat.bBlockingHit||Seat.bStartPenetrating||V::DistSquared(Tip,Seat.ImpactPoint)>3.1*3.1) continue;
                Paw->Ankle=Tip;
                Paw->Seated=true;
                break;
            }
            if(!Paw->Seated) continue;
            TreadAudit::Seat(*this,G,i,true,Paw->Base.Get(),Paw->Instance,Foot,Paw->Ankle,Paw->Normal);
            if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Wall pad %d id %d planted %.3f grip %.3f x %.2f y %.2f z %.2f miss %.3f"),
                Frame-48,PadIndex,Paw->Load,Strand.Grip,Paw->Sole.X,Paw->Sole.Y,Paw->Sole.Z,V::Distance(Paw->Point,Paw->Sole));
        }
    }
    if(ControlRun&& &G==&Player) {
        // Compare the rendered leg vertices with the roof equipment
        // and measure how far the last toe has cleared the coping.
        for(const auto& Site:Sites) {
            const V Deck=Site.Center+Up*(Site.Size.Z+12.);
            const V Local=(Root-Deck).GetAbs();
            if(Site.RoofResolved||Local.Z>4.*Radius||Local.X>Site.Size.X*.5+Radius||
                Local.Y>Site.Size.Y*.5+Radius||Site.Roof.IsEmpty()) continue;
            const V Interior=Site.Size*.5-V(40.5,40.5,0.);
            const double Inset=FMath::Min(Interior.X-Local.X,Interior.Y-Local.Y);
            double Deepest=0.,ToeInset=DBL_MAX;
            for(const auto& Leg:G.LimbState) {
                const V D=(Leg.Tip-Deck).GetAbs();
                ToeInset=FMath::Min3(ToeInset,Interior.X-D.X,Interior.Y-D.Y);
            }
            for(const auto& Box:Site.Roof) {
                if(Box.Size.Z<55.) continue;
                const V Half=Box.Size*.5;
                const auto Q=Box.Angle.Quaternion();
                double Depth=0.;
                int Worst=0;
                for(int Index=0;Index<P.Num();Index++) {
                    const V D=Half-Q.UnrotateVector(Root+P[Index]-Box.Center).GetAbs();
                    if(D.GetMin()>Depth) {Depth=D.GetMin();Worst=Index;}
                }
                if(Depth>Deepest) {
                    Deepest=Depth;
                    if(Depth>1.) UE_LOG(LogTemp,Display,TEXT("Leg overlap %d depth %.2f vertex %d of %d box %s at %s point %s"),
                        Frame-48,Depth,Worst,P.Num(),*Box.Finish,*Box.Center.ToCompactString(),*(Root+P[Worst]).ToCompactString());
                }
            }
            UE_LOG(LogTemp,Display,TEXT("Roof stance %d inset %.2f toe %.2f equipment %.2f"),
                Frame-48,Inset,ToeInset,Deepest);
        }
    }
    int Base=0;
    for(int k=1;k<Rims.Num();k++) {
        SkinRows.Join(G,Mantle,k,Base,Sections,Sections-1,New);
        Base+=Rims[k].Num()*Sections;
    }
    if(InspectLimbTravel()&& &G==&Player) {
        if(New||Reset) {
            TArray<FTransitFace> Seed;
            AppendMantle(*this,Seed,true);
        } else AuditLimbTravel(*this,PriorRoot,Mantle,P,Details.P,Details.Receivers);
    }
    if(New) Tendons->CreateMeshSection(0,P,Edges,Normals,UV,Grain,{},{},Pigment,T,false);
    else Tendons->UpdateMeshSection(0,P,Normals,UV,Grain,{},{},Pigment,T);
    if(New) Tendons->CreateMeshSection(1,Details.P,Details.Edges,Details.N,Details.UV,{},Details.T,false);
    else Tendons->UpdateMeshSection(1,Details.P,Details.N,Details.UV,{},Details.T);
}

// The same live curve drives skin, foot placement and strikes. Stop at
// the nearest reachable section of tissue, including the scout when two
// opponents are crossing the player's line of attack.
bool FStreet::CutSupport(FCreature& Attacker,FCreature& Target,V From,V To,double Radius,const FHitResult& Obstacle)
{
    double Closest=Obstacle.bBlockingHit?Obstacle.Distance:V::Dist(From,To)+.01;
    FCreature* Victim=nullptr;
    V At=V::ZeroVector;
    int Index=INDEX_NONE;
    auto Intersect=[&](FCreature& Other) {
        if(!Other.Body||Other.UsesPads()||Other.Mass<=8.||Other.LimbState.Num()!=6||Other.Deflects(Attacker.Strike)) return;
        const double Scale=Other.ShaftRadius();
        const double Reach=Other.Radius()*3.7+Radius;
        if(V::DistSquared(Other.Pos(),FMath::ClosestPointOnSegment(Other.Pos(),From,To))>Reach*Reach) return;
        for(int i=0;i<6;i++) {
            if(Other.TendonCuts&(1<<i)) continue;
            const auto& Leg=Other.LimbState[i];
            V A=Leg.At(.25);
            for(int j=4;j<=12;j++) {
                V B=Leg.At(j/12.);
                V Strike,Touch;
                FMath::SegmentDistToSegmentSafe(From,To,A,B,Strike,Touch);
                A=B;
                const double Width=Radius+Scale*Leg.Width((j-.5)/12.);
                const double Gap=V::DistSquared(Strike,Touch);
                if(Gap>=Width*Width||V::DistSquared(Other.Pos(),Touch)<FMath::Square(Other.Radius()*1.14)) continue;
                const double Depth=FMath::Max(0.,V::Dist(Strike,From)-FMath::Sqrt(Width*Width-Gap));
                if(Depth>=Closest) continue;
                if(Trace(From,Touch,2.,Attacker.Body,Other.Body).bBlockingHit) continue;
                Closest=Depth;At=Touch;Index=i;Victim=&Other;
            }
        }
    };
    Intersect(Target);
    if(&Attacker==&Player&& &Target!=&Scout) Intersect(Scout);
    if(!Victim) return false;
    auto& G=*Victim;
    const V Out=Dir(At-G.Pos());
    const V Axis=G.Hide->GetComponentTransform().InverseTransformVectorNoScale(Out);
    const V Kick=Attacker.Strike*(460.+1050.*Attacker.Power);
    Attacker.Connected=true;
    Attacker.ContactPoint=At;Attacker.Swing=Attacker.ContactTime=.16f;
    const auto& Leg=G.LimbState[Index];
    const V Limb=(Leg.Tip-Leg.Hinge).GetSafeNormal(1.e-6,-Up);
    const float Loss=G.Cut(FMath::Min(26.f,G.Mass*(G.Form==1?.135f:.105f)));
    G.TendonCuts|=1<<Index;
    G.Plants.RemoveAllSwap([&](const FCreature::FPlant& Foot){return Foot.Index==Index;});
    G.SupportMask&=~(1<<Index);
    G.LimbState[Index].Anchor=nullptr;
    G.Stun=.28f;G.Load=1.f;G.Buckle=1.f;
    G.Charge=0;
    G.LeanRate+=G.MissingSupport()*11.;
    G.LoadImpact(Kick*(Loss/G.Mass));
    G.RecoilRate-=Up*G.Radius()*3.7;
    G.TearAt=V(0,0,G.Form==1?.56:1.04)+Axis*.76;
    G.Tissue.Strike(G.TearAt,Axis,13.);
    G.Wounds.Add({G.TearAt,1.f});
    G.TearTime=G.TensionPeak=0;G.CutCenter=INDEX_NONE;
    G.TearLinks.Reset();
    FPart Strip;
    Strip.Finish=TEXT("sinew");
    Strip.Kind=FPart::Meat;
    Strip.Food=Loss*.75f;
    const double Width=FMath::Pow(Strip.Food*445.,1./3.);
    Strip.Size=V(Width,Width,Width*3.1);
    Strip.Angle=FRotationMatrix::MakeFromZ(Limb).Rotator();
    Strip.Center=At+Out*Width;
    Strip.Center.Z=FMath::Max(Strip.Center.Z,G.Pos().Z-G.Radius()+Width*1.6);
    G.Torn=Add(Strip,G.LastSpeed+Kick*.34+Up*213,Random.VRand()*6.);
    Splatter(At,Kick);Sound(TEXT("rip2"),At);
    ImpactPause(.107f);Shake=.14f;Dirty=true;
    UE_LOG(LogTemp,Display,TEXT("Severed support %d on form %d at %s. Lost %.2f kg, detached %.2f kg"),
        Index,G.Form,*At.ToCompactString(),Loss,Strip.Food);
    return true;
}

