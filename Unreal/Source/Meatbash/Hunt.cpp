#include "Simulation.h"

double FStreet::FightingBrake(double Effort,double Reach,double Runout) const
{
    double Guard=Player.Radius()*1.23+Rival.Radius()*(.65+FCreature::PadScale(Effort));
    double Limit=Reach-.25*Rival.Radius();
    if(Held) {
        const V From=Rival.Pos(),Target=Player.Pos();
        const double Distance=V::Dist(From,Target);
        if(Distance<=Reach+Runout) {
            // Only a face in the actual closing lane changes the stop.
            // The sweep already includes the pad. Reserve the shoulder
            // radius and the same wrist span drawn at full windup.
            const auto Stop=Trace(From,Target,Rival.Radius()*FCreature::PadScale(Effort),Rival.Body);
            if(Stop.GetComponent()==Held) {
                const double Wrist=FCreature::WindupSpan(FCreature::GatherFor(Effort));
                const double Face=Distance-Stop.Distance+Rival.Radius()*(1.+Wrist);
                // Strike reach bounds the settled stance. The feet must
                // start braking one coast distance before that stance.
                if(Face>Guard) { Guard=Face;Limit+=Runout; }
            }
        }
    }
    return FMath::Min(Limit,FMath::Max(289.,Guard+Runout));
}

// A target within striking distance can still be on the far side of
// a moving vehicle. Refit the two possible turns to the actual chassis
// every step. Once a shoulder fits, resume the ordinary approach.
TOptional<V> FStreet::FlankVehicle(V From,V Target,double Radius) const
{
    const double Sweep=.76*Radius;
    // The gripped cut travels with the jaw. It cannot be the
    // obstruction that hides a bus from the route query.
    UPrimitiveComponent* Carried=Rival.Grip.IsValid()?Rival.Grip.Get():Held;
    // A fallen cut can yield under the foot. Look through it for
    // the rest of the route, but keep the collision and toe impulse.
    FCollisionQueryParams Lane;
    Lane.AddIgnoredComponent(Rival.Body);
    if(Carried) Lane.AddIgnoredComponent(Carried);
    auto Path=[&](V A,V B,double Width) {
        const auto Shape=FCollisionShape::MakeSphere(Width);
        FHitResult Hit;
        while(World->SweepSingleByChannel(Hit,A,B,FQuat::Identity,ECC_Visibility,Shape,Lane)) {
            auto* Obstacle=Hit.GetComponent();
            const auto* Part=Parts.Find(Obstacle);
            if(!Part||!Part->LooseCut()||Part->BearsPad(Rival)||Obstacle==Held||!Obstacle->IsSimulatingPhysics()) break;
            Lane.AddIgnoredComponent(Obstacle);
        }
        return Hit;
    };
    const auto Stop=Path(From,Target,Sweep);
    const auto* Hull=Stop.GetComponent();
    if(!Hull||!Stop.IsValidBlockingHit()||FMath::Abs(Stop.ImpactNormal.Z)>.6) return {};
    const auto* Car=Coachwork.Find(Stop.GetComponent());
    if(!Car||!Car->ContactRange.IsValid) return {};
    const FTransform& Chassis=Hull->GetComponentTransform();
    // Comparing distances straight through the hull reverses the turn
    // beside a bumper. Use both corners when neither one alone can see
    // both actors. A moving or crushed vehicle changes the next step.
    const V Mid=Car->ContactRange.GetCenter();
    const V Half=Car->ContactRange.GetExtent()+V(1.14*Radius)/Chassis.GetScale3D().GetAbs();
    V Turns[4];
    double ToTarget[4];
    for(int i=0;i<4;i++) {
        Turns[i]=Chassis.TransformPosition(Mid+V((i==1||i==2)?Half.X:-Half.X,i<2?-Half.Y:Half.Y,0.));
        Turns[i].Z=From.Z;
        const auto Last=Path(Turns[i],Target,Sweep);
        ToTarget[i]=Last.bBlockingHit&&Last.GetComponent()!=Player.Body?DBL_MAX:V::Dist2D(Target,Turns[i]);
    }
    TOptional<V> Course;
    double Best=DBL_MAX;
    for(int i=0;i<4;i++) {
        const double Distance=V::Dist(From,Turns[i]);
        if(Distance<.1*Radius||Distance>=Best||
            Path(From,Turns[i],.99*Radius).bBlockingHit) continue;
        double Remaining=ToTarget[i];
        for(int Next:{(i+1)%4,(i+3)%4}) {
            if(ToTarget[Next]>=Remaining) continue;
            const double Via=V::Dist(Turns[i],Turns[Next])+ToTarget[Next];
            if(Via<Remaining&&!Path(Turns[i],Turns[Next],Sweep).bBlockingHit)
                Remaining=Via;
        }
        if(Remaining>=Best-Distance) continue;
        Best=Distance+Remaining;
        // The corner moves with the bumper. Close on it in chassis
        // space, then return to the street frame for the feet. A
        // passing vehicle can supply most of the closing speed.
        const V Along=(Turns[i]-From)/Distance;
        // A loaded jaw already caps travel below the fighting pace.
        // Match the bumper in cm/s before converting to stick input.
        const double Limit=Rival.DriveSpeedLimit();
        const double Pace=FMath::Min(Limit,FightingPace*Rival.RunSpeed());
        const V Drift=Flat(Hull->GetPhysicsLinearVelocityAtPoint(Turns[i]));
        Course=((Along*Pace+Drift)/Limit).GetClampedToMaxSize(1.);
    }
    return Course;
}

FInputFrame FStreet::RivalIntent(V P,V R,float Dt)
{
    FInputFrame AI;
    RivalDraw=0.f;
    float Dist=V::Dist(P,R);
    if(Dist<Tune.NoticeRange||Rival.Mass<Invasion.Population[Invasion.Active].Mass) Rival.Engaged=true;
    if(Rival.Engaged&&!Stake.RivalKg)
        Stake={FMath::Max(Player.Mass,24.f),Invasion.Population[Invasion.Active].Mass,0};
    // The wrist owns the heading through the release step. Move reads
    // it before TurnCounter opens the grip and leaves the body spinning.
    if(Counter.Turning()) {
        Rival.Facing=Dir(P-R);
        return AI;
    }
    V Aim=P;
    double Near=Rival.Open()?1750:Rival.Mass<95?510:186;
    // A moving piece is conspicuous from farther away. A wall hides
    // the lure, and an exposed player core is still worth more.
    if(!Player.Open()) {
        double Sight=1330.;
        for(auto* M:Mimics) {
            const V At=M->GetComponentLocation();
            const double Range=V::Dist(R,At);
            if(Range>=Sight||Trace(R,At,3.,Rival.Body).GetComponent()!=M) continue;
            Aim=At;Sight=Range;Near=0;
        }
    }
    for(auto& [M,Part]:Parts) if(Part.Kind==FPart::Meat) {
        // Live bait already had its sight test. For loose food use
        // the same clear line as Eat before giving up the pursuit.
        const V At=M->GetComponentLocation();
        const double Gap=V::Dist(R,At);
        if(Gap<Near&&!Player.Open()&&!Mimics.Contains(M)&&Trace(R,At,0,Rival.Body).GetComponent()==M) {
            Near=Gap;Aim=At;
        }
    }
    // Once the tendons take the weight, keep the attacker in
    // sight. A feeding animal can guard the meal without having
    // to drop it to turn away from a wall.
    const bool Guarding=Rival.Engaged&&Rival.Grip.IsValid()&&!Player.Open()&&
        V::DistSquared(Aim,Rival.Grip->GetComponentLocation())<1.;
    // Judge the gap against the opponent's fully extended wrist.
    // Once the jaw is loaded the legs can carry the cut. Unprotected
    // cores still hide and a live decoy still draws the rival away.
    const double JawHold=Guarding?FMath::SmoothStep(.0,.68,double(Rival.Chew)):0.;
    const double Arm=Player.Radius()*(FCreature::ReachScale(1.)+FCreature::PadScale(1.));
    const double Room=(Dist-Arm-Rival.Radius())/Rival.Radius();
    const double Threat=JawHold*(1.-FMath::SmoothStep(-2.,0.,Room));
    const bool Secured=JawHold>0.&&!Rival.Open()&&!Mimics.Contains(Rival.Grip.Get());
    const double Close=Secured?JawHold*FMath::SmoothStep(0.,2.,Room):0.;
    if(Rival.Stun>0.) {
        // A stunned fighter cannot steer back towards its target
        // in midair. The ground or a wall can still arrest its yaw.
        const double Radians=Rival.Body->GetPhysicsAngularVelocityInRadians().Z*Dt;
        const FQuat Turn(Up,Radians);
        Rival.Facing=Turn.RotateVector(Rival.Facing);
        // Keep the inertial shifts in world space as the torso turns.
        Rival.Lean=Turn.UnrotateVector(Rival.Lean);
        Rival.LeanRate=Turn.UnrotateVector(Rival.LeanRate);
        Rival.HipShift=Turn.UnrotateVector(Rival.HipShift);
        Rival.HipRate=Turn.UnrotateVector(Rival.HipRate);
    } else if(Rival.Swing<=0&&Rival.Charge<.43&&V::DistSquared2D(Aim,R)>9.) {
        const double Turn=Rival.InjuredStance()?156.-74.*Rival.Buckle:396.;
        // At arm's length both the advance and retreat requests vanish.
        // Keep watching the opponent while the jaw carries the meal.
        const Rot Look=FMath::Lerp(Dir(Aim-R).Rotation(),Dir(P-R).Rotation(),Secured?JawHold:Threat);
        Rival.Facing=FMath::RInterpConstantTo(Rival.Facing.Rotation(),Look,Dt,Turn).Vector();
    }
    if(!Aim.Equals(P)||(Rival.Engaged&&Player.Open())) {
        // Stop for a living core only when the two current bodies
        // are within jaw reach. Eat still checks the path to the heart.
        const double FeedSpan=Player.Open()?Rival.CaptureReach(Player):210.;
        AI.Feed=V::Dist(Aim,R)<FeedSpan;
        AI.Move=AI.Feed?V::ZeroVector:Dir(Aim-R);
        // A vehicle between the two jaws blocks the player's
        // stroke. Round it while carrying the meal, even when the
        // player would be in reach across open ground.
        const bool Carry=AI.Feed&&Secured;
        const auto Bypass=Carry?FlankVehicle(R,P,Rival.Radius()):TOptional<V>();
        if(Bypass) AI.Move=*Bypass*JawHold;
        else if(AI.Feed&&Threat>0.) {
            // Step out of the opponent's reach. Slide along a
            // blocking surface instead of driving into the bodywork.
            const V Retreat=Dir(R-P);
            const auto Hit=Trace(R,R+Retreat*(Rival.Radius()+63.),Rival.Radius()*.79,Rival.Body,Rival.Grip.Get());
            const V Step=Hit.bBlockingHit?Flat(V::VectorPlaneProject(Retreat,Hit.ImpactNormal)):Retreat;
            AI.Move=Step*(Threat*.29);
        } else if(AI.Feed&&Close>0.) AI.Move=Dir(P-R)*(FightingPace*Close);
    } else if(Rival.Engaged) {
        if(Rival.Open()) AI.Move=-Dir(P-R);
        else {
            // Let the planted feet arrest the closing speed before
            // the cocked pad crowds the other fighter's guard.
            // Integrate the wet pavement braking response up to
            // release. Forecast only as long as this windup lasts.
            // Jab while a missed punch returns. Outside jab range
            // keep winding up for the longer reach.
            constexpr double Jab=.45;
            const bool Missed=!Player.Connected&&!Player.DrivingStroke()&&Player.Recovery>0.f&&
                (Player.Swing>0.f||Player.Cool>0.f);
            const double JabReach=Player.Radius()+Rival.Radius()*FCreature::ReachScale(Jab);
            // Power keeps the previous release throughout the next windup.
            // Follow an ordinary blow with a full draw when stamina permits.
            const bool Heavy=Rival.Power>=.78f&&Rival.Power<1.f&&Rival.ChargeLimit()>=1.f;
            const double Effort=Missed&&Dist<JabReach?FMath::Max(Jab,double(Rival.Charge)):(Heavy?1.:.78);
            const V Heading=Dir(P-R);
            const double Closing=(Rival.Body->GetPhysicsLinearVelocity()-
                Player.Body->GetPhysicsLinearVelocity())|Heading;
            const double Rate=FCreature::DriveResponse*Rival.SurfaceGrip(Wet*Tune.WetSlip)*
                (1.-.37*Rival.Limp)/Tune.MonsterInertia;
            const double UntilRelease=FMath::Max(.0,Effort-Rival.Charge)*Tune.ChargeTime+.08;
            const double Runout=FMath::Max(0.,Closing)*(1.-FMath::Exp(-Rate*UntilRelease))/Rate;
            const double Reach=Player.Radius()+Rival.Radius()*FCreature::ReachScale(Effort);
            const double Brake=FightingBrake(Effort,Reach,Runout);
            const auto Flank=Rival.Charge>0.?TOptional<V>():FlankVehicle(R,P,Rival.Radius());
            if(Flank) AI.Move=*Flank;
            else {
                // Recover the ground a retreating target would gain
                // during windup. Let the usual braking distance take
                // over as the opponent comes back within reach.
                const double Retreat=(Player.Body->GetPhysicsLinearVelocity()|Heading)*UntilRelease;
                const double Pursue=FMath::SmoothStep(.0,Reach,Retreat)*FMath::SmoothStep(Brake,Reach,double(Dist));
                if(Dist>Brake) AI.Move=Heading*FMath::Lerp(FightingPace,1.,Pursue);
                AI.Strike=(Dist<Reach||Rival.Charge>0)&&Rival.Charge<Effort&&Rival.Energy>=34;
                if(AI.Strike) RivalDraw=float(Effort);
            }
        }
    }
    if(CounterRun&&Frame%6==0)
        UE_LOG(LogTemp,Display,TEXT("Saffron pursuit %.3f position %s distance %.1f mass %.2f feed %d grip %s chew %.3f approach %.3f back %.3f steer %s"),
            Time,*R.ToCompactString(),Dist,Rival.Mass,int(AI.Feed),*GetNameSafe(Rival.Grip.Get()),
            Rival.Chew,Close,Threat,*AI.Move.ToCompactString());
    return AI;
}

void FStreet::IdentifyRival()
{
    const int Id=Invasion.Active;
    const auto& R=Invasion.Population[Id];
    Rival.Form=R.Form;
    FormBody(Rival);
    Opponent=Id==FInvasion::Saffron?TEXT("SAFFRON"):Id==FInvasion::Witness?TEXT("WITNESS"):
        FString::Printf(TEXT("%s %04d"),R.Form==0?TEXT("BOULDER"):R.Form==1?TEXT("MAW"):TEXT("STRIDER"),Id);
    if(Id==FInvasion::Saffron) return;
    FLinearColor Hue=Id==FInvasion::Witness?FLinearColor(.071f,.39f,.49f):
        FLinearColor::MakeFromHSV8((Id*107)%255,118,255)*.74f;
    auto* Base=Surface(Rival.Anatomy);
    auto* Dye=Mat::Create(Base->Parent,Pawn);
    Dye->CopyParameterOverrides(Base);
    Dye->SetVectorParameterValue(TEXT("Tint"),Hue);
    Rival.Hide->SetMaterial(0,Dye);
}

void FStreet::NextHunt(float Dt)
{
    if(Defeat) return;
    FIntPoint Here(FMath::RoundToInt(Player.Pos().X/CityBlockCm),FMath::RoundToInt(Player.Pos().Y/CityBlockCm));
    Invasion.Seconds+=Dt;
    if(Invasion.Seconds>=24) {
        Invasion.Seconds-=24;
        Invasion.Distant(Here);
        Dirty=true;
    }
    if(!Won) return;
    HuntDelay=FMath::Max(0.f,HuntDelay-Dt);
    if(HuntDelay>0&&!Destination.IsZero()) return;
    const int Next=Invasion.Nearest(Here);
    if(Next<0||(Next==FInvasion::Witness&&Scout.Body)) return;
    const auto& R=Invasion.Population[Next];
    Destination=V(R.Street.X*CityBlockCm+385,R.Street.Y*CityBlockCm+145,157);
    if(HuntDelay>0) return;
    HuntDelay=.5f;
    if(V::Dist2D(Destination,Player.Pos())>8900) return;
    // The street coordinate owns the encounter. Choose a free lane when
    // earlier rubble or the player occupies the intended spawn point.
    bool Clear=false;
    for(V Offset:{V::ZeroVector,V(-770,0,0),V(0,1110,0),V(0,-1110,0)}) {
        V Spot=Destination+Offset;
        if(V::Dist(Spot,Player.Pos())<720) continue;
        if(Trace(Spot,Spot+Up,145).bBlockingHit) continue;
        Destination=Spot; Clear=true;break;
    }
    if(!Clear) return;
    Invasion.Active=Next;
    Stake={};
    Rival.Mass=R.Mass;Rival.Energy=100;
    Rival.Squeeze=0;
    IdentifyRival();
    Rival.ResetImpact();
    Rival.Wounds.Reset();Rival.Severed=Rival.TendonCuts=0;
    Rival.Power=Rival.Capture=Rival.Charge=Rival.Swing=Rival.Feed=Rival.Parry=Rival.Cool=Rival.Stun=0;
    Rival.Engaged=false;Rival.Feeding=false;
    Rival.Tissue={};Rival.Flexor.Active=false;Rival.Load=Rival.Recovery=0;
    Rival.Grip=nullptr;Rival.Torn=nullptr;Rival.Chew=Rival.Gulp=Rival.ReachTime=0;
    Rival.Recoil=Rival.RecoilRate=Rival.LastSpeed=V::ZeroVector;
    Rival.Previous=Destination;
    Rival.Body->SetWorldLocation(Destination,false,nullptr,ETeleportType::TeleportPhysics);
    Rival.ResetPose();
    Solid(Rival.Body,true,Rival.PhysicalMass());
    Rival.FitCore(FleshContact,Mucus);
    Rival.Body->SetCollisionResponseToChannel(ECC_Camera,ECR_Ignore);
    Rival.Body->SetPhysicsLinearVelocity(V::ZeroVector);
    Rival.Body->SetPhysicsAngularVelocityInRadians(V::ZeroVector);
    Rival.Facing=Dir(Player.Pos()-Destination);
    Rival.Hide->SetVisibility(true);
    ScoutLock=Locked&&WatchingScout();
    Won=false; Dirty=true;Locked=ScoutLock;
    Announce(FString::Printf(TEXT("%d REMAINING     /     %s"),Invasion.Remaining(),*Opponent));
}

// Preserve the original encounter stake across repeated losses. Replacing
// the graft cannot compound the deficit or leave two recoverable copies.
void FStreet::Rematch()
{
    if(!Stake.RivalKg) Stake={100,Invasion.Population[Invasion.Active].Mass,0};
    const V End=Rival.Pos();
    V Middle(FMath::RoundToDouble(End.X/CityBlockCm)*CityBlockCm,FMath::RoundToDouble(End.Y/CityBlockCm)*CityBlockCm,0);
    V Left,Right;
    bool Found=false;
    for(int Ring=0;Ring<=4&&!Found;Ring++) for(int k=0;k<8&&!Found;k++) {
        V Lane=Rot(0,k*45,0).Vector();
        V Hub=Middle+V(FMath::RoundToDouble(Lane.X),FMath::RoundToDouble(Lane.Y),0)*Ring*CityBlockCm;
        V Across=Rot(0,90*(k%4),0).Vector();
        auto Free=[&](V At,float Kg,V& Place) {
            double Radius=88*FMath::Pow(Kg/100.f,1.f/3);
            auto Base=Trace(At+Up*490,At-Up*430,0,Player.Body,Rival.Body);
            if(!Base.bBlockingHit||Base.ImpactNormal.Z<.79) return false;
            Place=Base.ImpactPoint+Up*(Radius+21);
            return !Trace(Place,Place+Up,Radius+6,Player.Body,Rival.Body).bBlockingHit;
        };
        Found=Free(Hub-Across*599,Stake.PlayerKg,Left)&&Free(Hub+Across*599,Stake.RivalKg+12,Right);
    }
    if(!Found) {Announce(TEXT("NO CLEAR LANDING     /     R   RETRY"));return;}
    TArray<UPrimitiveComponent*> Old;
    for(auto& [M,P]:Parts) if(P.Kind==FPart::Meat&&P.Finish==TEXT("graft")&&P.Carrier==Invasion.Active) Old.Add(M);
    for(auto* M:Old) Remove(M);
    Stake.Graft=FMath::Clamp(Stake.PlayerKg*.12f,0.f,12.f);
    Stake.Graft=FMath::Min(Stake.Graft,FMath::Max(0.f,Stake.PlayerKg-24));
    Defeat=false;Lost++;
    Player.Mass=Stake.PlayerKg-Stake.Graft;
    Rival.Mass=Stake.RivalKg+Stake.Graft;
    for(auto* G:{&Player,&Rival}) {
        G->Squeeze=0;
        G->Trapped=G->SupportingLoad=G->Braced=false;
        G->TrappedChips.Reset();
        G->FitCore(FleshContact,Mucus);
        V Where=G==&Player?Left:Right;
        G->Body->SetWorldLocation(Where,false,nullptr,ETeleportType::TeleportPhysics);
        Solid(G->Body,true,G->PhysicalMass());
        G->Body->SetCollisionResponseToChannel(ECC_Camera,ECR_Ignore);
        G->Body->SetPhysicsLinearVelocity(V::ZeroVector);
        G->Body->SetPhysicsAngularVelocityInRadians(V::ZeroVector);
        G->Hide->SetVisibility(true);
        G->Previous=Where; G->Energy=100;G->Limp=0;
        G->Capture=G->Charge=G->Swing=G->Feed=G->Stun=G->Cool=G->Gulp=G->Chew=0;
        G->Torn=nullptr;G->Grip=nullptr;G->Feeding=false;G->Connected=false;
        G->Tissue={};G->Flexor.Active=false;G->Load=G->Recovery=0;
        G->Recoil=G->RecoilRate=G->LastSpeed=V::ZeroVector;
        G->ResetImpact();
        G->Wounds.Reset();G->Severed=G->TendonCuts=0;
        G->ResetPose();
    }
    LeaveBurial();
    ExitPan=FVector2D::ZeroVector;
    Rival.Engaged=false;
    Rival.Power=0.f;
    Player.Facing=Dir(Right-Left);Rival.Facing=-Player.Facing;
    View.Yaw=Player.Facing.Rotation().Yaw;
    Camera=Left-Player.Facing*488+Up*143;
    Dirty=true;
    Announce(Stake.Graft>0?TEXT("REMATCH     /     TEAR OFF YOUR GRAFT"):TEXT("REMATCH"));
}

void FStreet::ShowGraft()
{
    if(!Graft&&Stake.Graft>0) {
        Graft=Model(TEXT("morsel"),Rival.Pos(),1);
        Graft->SetMaterial(0,Surface(TEXT("graft")));
    }
    if(!Graft) return;
    Graft->SetVisibility(Stake.Graft>0&&Rival.Mass>0&&!Defeat);
    if(!Graft->IsVisible()) return;
    const auto& Pose=Rival.Hide->GetComponentTransform();
    V Point=Pose.TransformPosition(V(.56,-.68,1.14)+Rival.Tissue.Sample(V(.56,-.68,1.14)));
    double Pulse=1.+.094*FMath::Sin(9.*Time);
    Graft->SetWorldTransform(FTransform(Pose.GetRotation(),Point,V(1.,.79,1.36)*Rival.Radius()*.35*Pulse));
}

float FStreet::ShedGraft(V Push)
{
    if(Stake.Graft<=0) return 0;
    FPart Patch;
    Patch.Kind=FPart::Meat;Patch.Finish=TEXT("graft");Patch.Carrier=Invasion.Active;
    Patch.Food=Rival.Cut(Stake.Graft);
    Stake.Graft=0;
    if(Graft) Graft->SetVisibility(false);
    if(Patch.Food<=0) return 0;
    const V From=Graft?Graft->GetComponentLocation():Rival.Pos()+Rival.Facing*Rival.Radius();
    Patch.Center=Rival.Pos()+(From-Rival.Pos()).GetSafeNormal()*(Rival.Radius()+42);
    Patch.Size=V(59,46,41)*FMath::Pow(Patch.Food/12.f,1.f/3);
    Patch.Angle=Rival.Hide->GetComponentRotation();
    Add(Patch,-Push*.18+Up*178,Random.VRand()*5.);
    Splatter(Patch.Center,Push);
    Dirty=true;
    return Patch.Food;
}

