#include "Simulation.h"
#include "BearingPatch.h"
#include "RearCarry.h"
#include "StreetLens.h"

bool FStreet::TryCatch(V From,V To,double Pad,const FHitResult& Obstacle,float Before,float Dt)
{
    const double Age=Time-Counter.DodgeAt;
    // Restrict the old fingers to the part of the sweep they guarded.
    // A new tap at the end of the frame cannot fill an earlier gap.
    const float Closing=Dt>0.f?Counter.ClosingParry:0.f;
    double Last=Player.CatchWindow(Rival,Tune.StepTime);
    if(Closing>0.f) Last=FMath::Min(Last,Age-Dt+Closing);
    if(Counter.Turning()||Held||Anchor||Age-Dt>Last||
        !Player.CanCatch(Rival,FMath::Min(Age,Last),Tune.StepTime,Closing)) return false;
    if(Age>Last) {
        // The pad accelerates along the stroke. Sweep only as far as
        // it actually reached while the paid sidestep was still open.
        const double Until=Last-(Age-Dt);
        const double Timer=FMath::Max(double(.16f),Before-Until*Rival.StrokeRate());
        To=Rival.StrokePoint(Rival.Power,Rival.ExtensionAt(Timer));
    }
    const V Reach=Player.Pos()-Rival.Pos();
    if((Dir(Reach)|Player.Facing)>-.54||FMath::Abs(Rival.Strike.Z)>.61) return false;
    const V Cross=Up^Dir(Rival.Strike);
    const double Step=(Player.Pos()-Counter.DodgeOrigin)|Cross;
    const double R=Player.Radius();
    if(FMath::Abs(Step)<.18*R) return false;
    // The punch must have threatened the pre-step position. Catch the
    // exposed pad on the side where the body has actually moved.
    const V End=Rival.Pos()+Rival.Strike*(Rival.Radius()*Rival.FullReach());
    const V Nearest=FMath::ClosestPointOnSegment(Counter.DodgeOrigin,Rival.Pos(),End);
    if(V::Dist(Nearest,Counter.DodgeOrigin)>R+Pad) return false;
    // Clip the outgoing stroke to its exposed part on approach, inside
    // the defender's reach. Both limits must hold at contact itself.
    const double Closest=Reach|Rival.Strike;
    const double ChordSq=FMath::Square(Pad+R*(Player.Form==1?1.75:1.55))-
        (Reach-Rival.Strike*Closest).SizeSquared();
    if(ChordSq<0.) return false;
    const double Entry=FMath::Max3(double(Rival.Radius())*1.21,Closest-FMath::Sqrt(ChordSq),
        (From-Rival.Pos())|Rival.Strike);
    const double Limit=FMath::Min(Closest,(To-Rival.Pos())|Rival.Strike);
    if(Limit<Entry) return false;
    // The dodge window only permits a catch. The incoming pad must
    // actually sweep the open fingers before the two arms can bind.
    // Grasp publishes the hand in centimetres relative to the core.
    if(!Player.Tendon||!Player.Tendon->IsVisible()||Player.Flexor.Palm<=0.) return false;
    const auto* Fingers=Player.Tendon->GetProcMeshSection(2);
    if(!Fingers||!Fingers->bSectionVisible) return false;
    const auto& Tri=Fingers->ProcIndexBuffer;
    const auto& Digits=Fingers->ProcVertexBuffer;
    const V Start=Rival.Strike*Entry-Reach;
    double First=Limit;
    bool Touch=false;
    for(int i=0;i<Tri.Num()&&(!Touch||First>Entry);i+=3) {
        auto SweptTo=[&](double Along) {
            V OnSkin;
            return FSteelContact::Touches(Start,Rival.Strike*Along-Reach,Pad,Digits[Tri[i]].Position,
                Digits[Tri[i+1]].Position,Digits[Tri[i+2]].Position,OnSkin);
        };
        if(!SweptTo(First)) continue;
        Touch=true;
        // A sweep of a longer prefix includes every earlier contact.
        // Narrow only the triangles that improve the first-hit bound.
        if(SweptTo(Entry)) First=Entry;
        else for(double Low=Entry;First-Low>.01;) {
            const double Mid=(First+Low)*.5;
            if(SweptTo(Mid)) First=Mid;
            else Low=Mid;
        }
    }
    if(!Touch) return false;
    const V Wrist=Rival.Pos()+Rival.Strike*First;
    const double Span=V::Distance(Player.Pos(),Wrist);
    if(Obstacle.bBlockingHit&&Obstacle.GetComponent()!=Player.Body&&
        Obstacle.Distance<=V::Dist(Wrist,From)+1.) return false;
    if(Trace(Player.Pos(),Wrist,.17*R,Player.Body,Rival.Body).bBlockingHit) return false;
    Counter.Side=Step>0.?1:-1;
    Counter.PlantSide=Counter.Side;
    Counter.PreviousAxis=Dir(-Reach);
    Counter.Intercept=Counter.PreviousAxis.Rotation().UnrotateVector(Wrist-Player.Pos());
    Counter.EyeSide=Dir(Camera-(Player.Pos()+Rival.Pos())*.5);
    // Choose the flank once. A quick sidestep can carry the wrist
    // behind the player's back while the camera blends into profile.
    // Only the tangential speed in the captured turn changes sides.
    V ViewAxis=Counter.PreviousAxis;
    if((Counter.EyeSide|ViewAxis)<0.) {
        const V Tangent=(Up^ViewAxis)*Counter.Side;
        const V Relative=Rival.Body->GetPhysicsLinearVelocity()-Player.Body->GetPhysicsLinearVelocity();
        // The caught pair still has this physics step to travel before
        // the eye sees the latch with zero blend in CameraStep.
        const double Across=FMath::Max(0.,Relative|Tangent)*(Dt+StreetLens::WristBlend+StreetLens::WristLead);
        ViewAxis=ViewAxis*Reach.Size2D()+Tangent*Across;
    }
    Counter.ViewSign=((Up^ViewAxis)|Counter.EyeSide)<0.?-1:1;
    Counter.Arc=0.;
    Counter.GripLoad=0.;
    Counter.Rest=FMath::Clamp(Reach.Size2D(),1.45*(R+Rival.Radius()),1.82*(R+Rival.Radius()));
    Counter.Started=Time;
    Counter.DodgeAt=-10.f;
    Counter.Released=-10.f;
    Counter.Landed=false;
    Player.Energy-=8.f;
    Player.Parry=0.f;
    Counter.ClosingParry=0.f;
    Rival.Swing=Rival.Charge=0.f;
    Rival.Connected=false;
    Rival.Receiver=nullptr;
    Rival.Stun=.17f;
    Player.Load=Rival.Load=.89f;
    Player.Tissue.Strike(V(.82,.31*Counter.Side,1.22),V::ForwardVector,13.);
    Rival.Tissue.Strike(V(.94,0,1.07),-V::ForwardVector,16.);
    ImpactPause(.063f);
    Shake=.11f;
    Sound(TEXT("fold1"),Wrist);
    UE_LOG(LogTemp,Display,TEXT("Wrist caught at %.3f step %.1f cm after %.3f s pad clearance %.1f cm"),Time,Step,Age,Span-Pad);
    return true;
}

V FStreet::CounterWrist() const
{
    // A single shared grip. Let each creature contribute reach according
    // to its shoulder height and length, even when one leaves the ground.
    const double A=Player.Radius()*(Player.Form==1?1.95:1.62);
    const double B=Rival.Radius()*(1.6+.64*Rival.Power);
    // At close quarters the line joining the cores runs through
    // both shoulders. Bend the joined arms out of that line like two
    // links sharing one elbow. At arrest the pad moves out along the
    // tangent of the swing. Only the unloaded wrist can ride high.
    const V Between=Rival.Pos()-Player.Pos();
    const double Span=FMath::Max(1.,Between.Size());
    const V Axis=Between/Span;
    const V Side=(Up^Axis).GetSafeNormal()*Counter.Side;
    const double HeldUp=FMath::Lerp(.81,.26,Counter.GripLoad);
    const V Bend=V::VectorPlaneProject(Up*HeldUp+Side*FMath::Sqrt(1.-HeldUp*HeldUp),Axis).GetSafeNormal();
    const double RadiusA=FMath::Max(A,Player.Radius()*1.68);
    const double RadiusB=FMath::Clamp(B,1.52*Rival.Radius(),1.72*Rival.Radius());
    const double Along=FMath::Clamp((Span*Span+RadiusA*RadiusA-RadiusB*RadiusB)/(2.*Span),.32*Span,.68*Span);
    const double Extended=FMath::SmoothStep(.86,1.08,Span/(RadiusA+RadiusB));
    const double Radius=FMath::Min(A,B);
    const double Rise=FMath::Sqrt(FMath::Max(0.,RadiusA*RadiusA-Along*Along));
    const V UnderLoad=Player.Pos()+Axis*Along+Bend*FMath::Max(.29*Radius,Rise);
    const V Stretched=FMath::Lerp(Player.Pos(),Rival.Pos(),A/(A+B))+Bend*(.29*Radius);
    const V Loaded=FMath::Lerp(UnderLoad,Stretched,Extended);
    // Both arms meet at the swept pad. Rotate that contact with the
    // pair while the pull transfers to the shoulders.
    const V First=Player.Pos()+Counter.PreviousAxis.Rotation().RotateVector(Counter.Intercept);
    return FMath::Lerp(First,Loaded,FMath::SmoothStep(.0,.119,double(Time-Counter.Started)));
}

void FStreet::EndCounter()
{
    UE_LOG(LogTemp,Display,TEXT("Wrist released at %.3f arc %.1f deg speed %.1f cm/s from %s with %s"),Time,Counter.Arc,
        Rival.Body->GetPhysicsLinearVelocity().Size2D(),*Rival.Pos().ToCompactString(),*Rival.Body->GetPhysicsLinearVelocity().ToCompactString());
    // Once the hold opens, frame the flight across the street.
    // Looking along the flight hides the gap between chest and door.
    // Keep the eye on the nearer flank, just outside the hit plane.
    const V Flight=Flat(Rival.Body->GetPhysicsLinearVelocity());
    const V From=Rival.Pos();
    const V Now=Dir(Camera-(From+Player.Pos())*.5);
    Counter.EyeSide=Now;
    if(Flight.SizeSquared()>FMath::Square(Rival.Radius()*3.)) {
        const auto Wall=Trace(From,From+Flight*.49,.81*Rival.Radius(),Player.Body,Rival.Body);
        if(Wall.bBlockingHit&&!Wall.bStartPenetrating&&FMath::Abs(Wall.ImpactNormal.Z)<.5) {
            const V Out=Dir(Wall.ImpactNormal);
            const V Across=Up^Out;
            // Prefer a view beyond the thrown shoulder. Looking
            // diagonally through the player can conceal the door.
            const double SideOffset=(From-Player.Pos())|Across;
            const double Bank=(FMath::Abs(SideOffset)>.73*Rival.Radius()?SideOffset:(Now|Across))<0.?-1.:1.;
            Counter.EyeSide=Dir(Out*.57+Across*Bank);
            if(CounterRun) UE_LOG(LogTemp,Display,TEXT("Throw flank %.3f surface %s eye %s range %.1f"),
                Time,*Out.ToCompactString(),*Counter.EyeSide.ToCompactString(),Wall.Distance);
        }
    }
    Counter.Side=0;
    Counter.ReleasePending=false;
    Counter.Released=Time;
    Player.Cool=FMath::Max(Player.Cool,.24f);
    Rival.Stun=FMath::Max(Rival.Stun,.21f);
    Rival.Cool=FMath::Max(Rival.Cool,.42f);
    Dirty=true;
}

void FStreet::TurnCounter(float Dt,bool Hold)
{
    const V Separation=Rival.Pos()-Player.Pos();
    const V Axis=Dir(Separation);
    const double Age=Time-Counter.Started;
    // The wrist must take the initial load before opening. A new
    // press during that interval cannot take back the release.
    if(!Hold) Counter.ReleasePending=true;
    if(Player.Stun>0.f||Player.Mass<=0||Rival.Mass<=0||Player.Trapped||Player.Energy<=0.f||
       Separation.Size()>Counter.Rest*1.63||Age>.94||Counter.Arc>166.||(Counter.ReleasePending&&Age>=.14)||
       Trace(Player.Pos(),Rival.Pos(),Player.Radius()*.15,Player.Body,Rival.Body).bBlockingHit) {
        EndCounter();
        return;
    }
    const double Mp=Player.PhysicalMass(),Mr=Rival.PhysicalMass();
    const double Ratio=Mr/Mp;
    const V Tangent=(Up^Axis)*Counter.Side;
    const double R=Player.Radius();
    // The feet own traction. The belly can slide on the street even
    // while all four soles are up. A planted heel can take the pull
    // while its opposite foot is still finishing the sidestep.
    auto Bearing=[&](const FCreature::FPlant& Foot,double Pressure) {
        if(!Foot.Floor.IsValid()||Foot.Normal.Z<=.51) return 0.;
        const V Offset=Player.Pos()-Foot.Point;
        const double Reach=1.-FMath::SmoothStep(1.37,1.81,Offset.Z/R);
        const double Heel=Player.UsesPads()&&Foot.Index>=8?1.18:.81;
        // A retained sole may already be lifting. Apply the same
        // pressure curve as steering, using the force delivered to
        // this receiver and counting the hind transfer only once.
        const double Share=Player.PlantShare(Foot.Index);
        if(Share<=0.||Pressure<=0.) return 0.;
        const double Load=Pressure/(Mp*Share/Player.Plants.Num());
        return Reach*Foot.Normal.Z*Share*Heel*FCreature::FPlant::Purchase(Load,Tune.Gravity);
    };
    double Support=0.;
    for(const auto& Foot:Player.Plants) Support+=Bearing(Foot,Foot.TurnPressure);
    const double Grip=FMath::Min(1.,Support/1.82)*(1.-.33*Wet*Tune.WetSlip);
    const V Speed=Rival.Body->GetPhysicsLinearVelocity();
    const V Relative=Speed-Player.Body->GetPhysicsLinearVelocity();
    const double Strength=Player.Form==0?1.17:Player.Form==1?.96:.81;
    const double Limit=Tune.SwingSpeed*Strength*FMath::Clamp(FMath::Sqrt(1./Ratio),.57,1.4);
    // Drive around the instantaneous line joining the two bodies.
    // Radial tension supplies the centripetal acceleration. The contact
    // solver can stop the turn at any point, including before release.
    const double Run=Relative|Tangent;
    // First take the lateral load, then drive through the turn.
    // The intercepted runner keeps its incoming angular momentum.
    const double Set=FMath::SmoothStep(.017,.113,Age);
    const double Angular=FMath::Clamp((Limit-Run)*9.,-3100.,6250.)*Grip*Set;
    // A planted counter folds the opponent toward the shoulder as the
    // elbow closes. Stop at the remaining room between the two cores.
    // The wrist spring still pays both bodies the same impulse.
    const double Room=FMath::Max(.0,Counter.Rest-(R+Rival.Radius()));
    const double Draw=Grip*Set*FMath::Min(Room,Tune.CounterDraw*R);
    // A shortened wrist can take tension or damp an inward swing.
    // Losing the floor cannot spring the elbow back out to full reach.
    const double Stretch=FMath::Max(.0,Separation.Size2D()-(Counter.Rest-Draw));
    const double Pull=-Stretch*142.-(Relative|Axis)*23.-
        FMath::Square(Run)/FMath::Max(1.,Separation.Size2D());
    // Lift just far enough to unweight the opposing soles. At speed
    // the tension runs across the planted shoulder. A long upward
    // pull instead carries the opponent over a car at release.
    const double Clearance=R*FMath::Clamp(.32*Strength/Ratio,.14,.53);
    // Dampen motion relative to the rising wrist. A damper aimed at
    // zero velocity brakes the lift itself. Use the slope of the same
    // lift curve and let a slack grip coast when the heel comes free.
    constexpr double RiseTime=.176;
    const double Rise=Rival.Radius()-R+Clearance;
    const double Phase=FMath::Clamp(Age/RiseTime,0.,1.);
    const double Lift=Rise*FMath::SmoothStep(0.,1.,Phase);
    const double LiftSpeed=Rise*6.*Phase*(1.-Phase)/RiseTime;
    const double Plant=FMath::Min(1.,Support)*Set;
    const double Damping=Separation.Z<Lift&&Relative.Z>0.?Plant:1.;
    const double Vertical=((Lift-Separation.Z)*91.-World->GetGravityZ()+14.*LiftSpeed)*Plant-
        Relative.Z*(14.*Damping);
    const V Force=(Axis*Pull+Tangent*Angular+Up*Vertical).GetClampedToMaxSize(11900.*Strength)*Mr;
    // Combine the closing fingers with the force carried across their
    // contact. Both wrists use this pressure until the grip releases.
    const double Arrest=Force.Size()/(11900.*Strength*Mr);
    const double Closing=FMath::SmoothStep(.0,.118,Age);
    Counter.GripLoad=FMath::Lerp(Counter.GripLoad,Closing*(.63+.37*Arrest),1.-FMath::Exp(-29.*Dt));
    // Hands transmit equal and opposite impulses. Ground contact takes
    // part of the reaction. A loose slab underfoot can slide away.
    Rival.Body->AddForce(Force);
    Player.Body->AddForce(-Force);
    // Turning a loaded wrist also twists the two bodies against each
    // other. Follow the measured orbital speed up to the moment the
    // grip can deliver. Chaos then carries the spin through release.
    const double Orbit=(Axis^Relative).Z/FMath::Max(1.,Separation.Size2D());
    const double Spin=Rival.Body->GetPhysicsAngularVelocityInRadians().Z;
    const double Arm=Rival.Radius();
    const double LimitTorque=Force.Size()*Arm*.66*Counter.GripLoad;
    const double Torque=FMath::Clamp(.4*Mr*Arm*Arm*(Orbit-Spin)*26.,-LimitTorque,LimitTorque);
    Rival.Body->AddTorqueInRadians(Up*Torque);
    Player.Body->AddTorqueInRadians(-Up*Torque);
    V Reaction=V::ZeroVector,Footing=V::ZeroVector;
    if(Support>0.) for(auto& Foot:Player.Plants) {
        const double Paid=Bearing(Foot,Foot.TurnPressure);
        if(!Paid) continue;
        const double Share=Paid/Support;
        const V Brace=(V::VectorPlaneProject(Force,Foot.Normal)*(.89*Grip)+
            Foot.Normal*FMath::Max(0.,Force|Foot.Normal)*.63)*Share;
        Player.Body->AddForce(Brace);
        // The stance feels the reaction through its existing purchase.
        // Extra purchase from a powered toe belongs to the launch.
        const double Seated=Foot.NormalForce>=Foot.TurnPressure?1.:Bearing(Foot,Foot.NormalForce)/Paid;
        Foot.NormalForce+=Seated*FMath::Max(0.,Brace|Foot.Normal);
        if(CounterRun) UE_LOG(LogTemp,Display,TEXT("Pivot foot %.3f pad %d brace N %s contact %s"),
            Time,Foot.Index,*(Brace*.01).ToCompactString(),*Foot.Point.ToCompactString());
        Reaction+=Brace;
        Footing+=(Foot.Point-Player.Pos())*Share;
        if(Foot.Floor->IsSimulatingPhysics())
            Foot.Floor->AddForceAtLocation(-Brace,Foot.Point);
    }
    // The wrist pulls the shoulder away from the support. The
    // opposite ground reaction arrives through the loaded leg. Drive
    // the existing hip and stance springs with these two impulses so
    // that a sliding foot, a wet road and a heavier throw feel different.
    const V Across=Up^Axis;
    auto Local=[&](V Load){return V(Load|Axis,Load|Across,Load.Z);};
    const V Ground=Local(Reaction)/(Mp*R);
    const V Hand=Local(-Force)/(Mp*R);
    const V Stance=Flat(Local(Footing)/R).GetClampedToMaxSize(1.);
    const double BearingLoad=FMath::SmoothStep(4.,56.,Ground.Size());
    const double Yield=FMath::Max(0.,-Hand.Z);
    const V Pelvic=(Flat(Ground)*.42+Stance*(43.*BearingLoad)-
        Up*(.81*Yield+31.*BearingLoad)).GetClampedToMaxSize(92.);
    Player.HipRate+=Pelvic*Dt;
    Player.LeanRate+=Flat(Hand).GetClampedToMaxSize(77.)*(.46*Dt);
    if(BearingLoad>0.&&Player.UsesPads())
        Player.LandingLoad=FMath::Max(Player.LandingLoad,float(.235*BearingLoad+.072*FMath::SmoothStep(0.,23.,Yield)));
    if(CounterRun) UE_LOG(LogTemp,Display,
        TEXT("Grip reaction %.3f kN %.2f bearing %.3f hip %s bend %.3f"),
        Time,Reaction.Size()*.00001,BearingLoad,*Player.HipShift.ToCompactString(),Player.LandingBend);
    if(CounterRun) UE_LOG(LogTemp,Display,TEXT("Pivot %.3f angle %.1f plants %d heel difference %.2f speed %.0f cm/s grip %.2f span %.1f load %.3f"),
        Time,Counter.Arc,Player.Plants.Num(),Player.HindLoad,Player.Body->GetPhysicsLinearVelocity().Size2D(),Grip,Separation.Size(),Counter.GripLoad);
    Player.Energy=FMath::Max(0.,Player.Energy-Tune.PivotCost*Dt*FMath::Sqrt(Ratio));
    Player.Load=FMath::Max(.72f,Player.Load);
    Player.Facing=Axis;
    Rival.Facing=-Axis;
    Rival.Stun=.12f;
    ExchangeHold=1.f;
}

double FStreet::SlamYield(const FPart* Face) const
{
    return Face?FMath::Min(Tune.ChipThreshold(*Face),Tune.Threshold(*Face)):
        FMath::Min3(Tune.GlassBreak,Tune.BrickChip,Tune.ConcreteChip);
}

bool FStreet::CounterImpact(const FContact& Contact,float Dt,float& ApproachTime)
{
    const auto& Hit=Contact.Hit;
    const V Impulse=Contact.Impulse;
    if(!Counter.CanLand(Time)||FMath::Abs(Hit.ImpactNormal.Z)>.5) return false;
    auto* Other=Hit.GetComponent();
    const bool Vehicle=Coachwork.Contains(Other);
    if(!Vehicle&&!Buildings.Contains(Other)&&!Parts.Contains(Other)) return false;
    const double Kg=Rival.Body->GetMass();
    // Pressure between two stops and the outgoing rebound can both
    // increase the solver impulse beyond the actual closing stroke.
    const double Arrest=FMath::Min(Contact.Approach,FMath::Abs(Impulse|Hit.ImpactNormal)/FMath::Max(1.,Kg));
    const double Work=.00005*Kg*Arrest*Arrest;
    const double Force=SlamForce(Work);
    // The pane can fail before the shoulder tears. Spend that stop
    // once, with the same approach and impulse limits as a hard slam.
    // Leave glancing contact and a moving target to their own solvers.
    if(Work<Tune.SlamWork) {
        if(Counter.Turning()||Vehicle||Other->IsSimulatingPhysics()) return false;
        const FPart* Face=Parts.Find(Other);
        if(Face&&!(Face->Masonry()||Face->Glazing())) return false;
        if(Force<SlamYield(Face)) return false;
        Counter.Landed=true;
        Impact(Hit,-Hit.ImpactNormal*Arrest,Force,Kg,Rival.Body);
        return true;
    }
    if(Review&&Vehicle) {
        auto* Hull=CastChecked<Skin>(Other);
        UE_LOG(LogTemp,Display,TEXT("Visible bodywork %.3f %s separation %.2f cm at %s"),
            Time,*Coachwork.FindChecked(Hull).Model,FCoachwork::SurfaceGap(Hull,Hit.ImpactPoint),
            *Hull->GetComponentTransform().InverseTransformPosition(Hit.ImpactPoint).ToCompactString());
    }
    // The impact belongs to the physics step which just ended.
    // Split it at contact so the spring does not dissipate a frame of
    // energy before the viewer sees the leading shoulder stop.
    const V Outgoing=Rival.Body->GetPhysicsLinearVelocity();
    ApproachTime=FCreature::BeforeImpact(Dt,Rival.Pos()-Rival.Previous,Rival.LastSpeed,Outgoing,Hit.ImpactNormal);
    if(ApproachTime>0.f) {
        Rival.Balance(ApproachTime);
        Rival.Tissue.Step(ApproachTime);
    }
    if(Review) UE_LOG(LogTemp,Display,TEXT("Arrest timing %.3f step %.4f approaching %.4f normal velocity %.1f to %.1f"),
        Time,Dt,ApproachTime,Rival.LastSpeed|Hit.ImpactNormal,Outgoing|Hit.ImpactNormal);
    if(Counter.Turning()) EndCounter();
    Counter.Landed=true;
    // Chaos has applied the impact to both bodies. The vehicle's own
    // contact event drives its dent and ignition. Only immovable scenery
    // needs a separate fracture request here.
    if(!Other->IsSimulatingPhysics())
        Impact(Hit,-Hit.ImpactNormal*Arrest,Force,Kg,Rival.Body);
    // The core has already stopped. The leading shoulder takes the
    // load while the pelvis keeps travelling. Feed the differential
    // velocity to the existing springs without a second body impulse.
    const V Out=Dir(Hit.ImpactNormal);
    const V Local(Out|Rival.Facing,Out|(Up^Rival.Facing),0.);
    const double Kick=FMath::Min(17.,Arrest/Rival.FreeRadius());
    // A hit below the rib cage arrests the lower trunk first. The
    // shoulders then carry into the panel. A high hit reverses that
    // couple. The core already took the linear impulse in Chaos.
    const double Height=(Hit.ImpactPoint.Z-Rival.Pos().Z)/Rival.FreeRadius();
    const double Lever=FMath::Clamp(Height-.31,-.76,.76);
    Rival.LeanRate+=Local*(Lever*Kick);
    // A broadside collision can stop the shoulder without changing
    // the sphere's spin. Route the existing hip velocity through the
    // spine. Only the free heels retain their full incoming velocity.
    const V Carry=-Local*(.58*Kick);
    const double ArrestedSpin=Counter.ApproachSpin-Rival.Body->GetPhysicsAngularVelocityInRadians().Z;
    double Turning=1.84*ArrestedSpin;
    if(Rival.UsesPads()) {
        const auto& Scan=LoadScan(Rival.Anatomy)[0];
        const FRearCarry Rear(Scan,Carry);
        Rival.HipRate+=Rear.Slide;
        Turning+=Rear.Turn;
        Rival.SwingFeet(Scan,-Out*Arrest,ArrestedSpin,Time,CounterRun);
    } else Rival.HipRate+=Carry;
    Rival.PelvicSpeed+=FMath::Clamp(Turning,-Kick,Kick);
    // The committed counter lands even after a grazing hit.
    Rival.Stun=Rival.WoundDelay=0.f;
    Hurt(Rival,FMath::Min(38.,(Work-Tune.SlamWork)*.0024+5.),Hit.ImpactNormal*Arrest,Hit.ImpactPoint,true);
    const float Severity=FMath::SmoothStep(.0f,1.f,float(Work/11800.));
    ImpactPause(.094f+.043f*Severity,.38f-.119f*Severity);
    Shake=.23f;
    Sound(TEXT("slam1"),Hit.ImpactPoint,Vehicle?.37f:1.f);
    UE_LOG(LogTemp,Display,TEXT("Counter slam into %s at %.3f work %.1f J arrest %.1f cm/s"),
        Vehicle?TEXT("vehicle"):TEXT("architecture"),Time,Work,Arrest);
    return true;
}

