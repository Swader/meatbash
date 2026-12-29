#include "Simulation.h"

// The Witness sends out an independently moving piece, like the player's
// decoy. Its mass is drawn from the actual survivor. Only what escapes
// rejoins the Witness. The core stays on Bell Street until the last duel.
void FStreet::LaunchScout(V Start,float Mass)
{
    Scout.Mass=Mass;
    Scout.CarriesCore=false;
    Spawn(Scout,Start,2);
    Scout.Facing=Dir(Player.Pos()-Start);
    ScoutAge=0;
    ScoutFleeing=false;
    LastScoutSight=Start;
    LastScoutMotion=V::ZeroVector;
    LastScoutRise=NearestScoutTurn=0.;
    Loan=Mass;
    Dirty=true;
}

void FStreet::SeeScout(V Here)
{
    LastScoutSight=Here;
    LastScoutMotion=Scout.Body->GetPhysicsLinearVelocity();
    LastScoutRise=Locked&&WatchingScout()?Scout.Radius()*1.75+36.:0.;
}

void FStreet::PassScoutTurn(V Here)
{
    // Keep a street landmark through a pause or sidestep. Reaching it,
    // backing away a full reach, or choosing a new target ends the trail.
    const double Range=V::Dist2D(Here,LastScoutSight);
    const double Reach=Player.FreeRadius()*FCreature::ReachScale(0.);
    if(!ScoutTurnMark().IsSet()||LastScoutSight.IsZero()||Range<=Reach||Range>NearestScoutTurn+Reach)
        NearestScoutTurn=0.;
    else NearestScoutTurn=FMath::Min(NearestScoutTurn,Range);
}

void FStreet::EndScout(bool Escaped)
{
    if(!Scout.Body) return;
    // Only keep the last marker the player actually followed. The
    // retreating body has no effect on its height, bearing or position.
    NearestScoutTurn=Escaped&&Locked&&WatchingScout()&&OutOfSight>0.f&&LastScoutRise>0.?
        V::Dist2D(Player.Pos(),LastScoutSight):0.;
    if(Escaped) {
        Invasion.Population[FInvasion::Witness].Mass+=Scout.Mass;
        if(Scout.Mass>Loan) Announce(FString::Printf(TEXT("WITNESS ESCAPED     /     +%.1f KG"),Scout.Mass-Loan));
        else Announce(TEXT("WITNESS RETREATED"));
        UE_LOG(LogTemp,Display,TEXT("Witness recovered %.2f kg, net %.2f kg"),Scout.Mass,Scout.Mass-Loan);
    } else {
        FPart Lump;
        Lump.Kind=FPart::Meat;
        Lump.Finish=TEXT("cut");
        Lump.Food=Scout.Mass;
        Lump.Size=V(41,32,31);
        Lump.Center=Scout.Pos();
        Add(Lump,Scout.Body->GetPhysicsLinearVelocity(),V(4,2,1));
        Splatter(Lump.Center,Up*190);
        Announce(TEXT("SCOUT TORN APART     /     E   FEED"));
        UE_LOG(LogTemp,Display,TEXT("Witness lost its scout and left %.2f kg"),Lump.Food);
    }
    UPrimitiveComponent* Shell[]={Scout.Body,Scout.Hide,Scout.Ribbons,Scout.Fibres,Scout.Tendon,Scout.Legs};
    for(auto* Piece:Shell) Piece->DestroyComponent();
    if(WatchingScout()) Locked=false;
    ScoutLock=false;
    OutOfSight=0;
    Scout=FCreature{};
    ScoutDelay=64;
    ScoutAge=Loan=0;
    Dirty=true;
}

void FStreet::Scavenge(float Dt)
{
    if(NearestScoutTurn>0.) PassScoutTurn(Player.Pos());
    if(Stage!=Hunting||Defeat||Invasion.Active==FInvasion::Witness) return;
    if(Invasion.Population[FInvasion::Saffron].Carrier!=FInvasion::Player) return;
    if(Scout.Body&&Scout.Mass<=8.01f) {EndScout(false);return;}
    if(!Scout.Body) {
        if(ScoutDelay>0) {ScoutDelay-=Dt;return;}
        ScoutDelay=.58f;
        if(Invasion.Remaining()<=2) return;
    }
    auto& Keeper=Invasion.Population[FInvasion::Witness];
    const V Origin=Scout.Body?Scout.Pos():Player.Pos();
    UPrimitiveComponent* Goal=nullptr;
    double Dist=Scout.Body?2530.:1400.;
    for(auto& [M,Part]:Parts) {
        if(Part.Kind!=FPart::Meat||Part.Finish==TEXT("graft")) continue;
        if(Scout.Body&&M==Scout.Grip.Get()) {Goal=M;Dist=V::Dist(Origin,M->GetComponentLocation());break;}
        if(Part.Food<3.) continue;
        const double D=V::Dist(Origin,M->GetComponentLocation());
        if(D<Dist) {Goal=M;Dist=D;}
    }
    if(!Scout.Body) {
        const float Mass=FMath::Min(42.f,Keeper.Mass-79.f);
        if(!Goal||Mass<24.f) return;
        // Approach from a side street with a clear lane to the meal.
        const V Food=Goal->GetComponentLocation();
        const V Across=Up^Player.Facing;
        for(V Direction:{Across,-Across,Player.Facing,-Player.Facing}) {
            V From=Food+Direction*1580.;
            auto Ground=Trace(From+Up*440,From-Up*270);
            if(!Ground.bBlockingHit||Ground.ImpactNormal.Z<.79) continue;
            const V Spot=Ground.ImpactPoint+Up*117;
            if(V::Dist2D(Spot,Origin)<931||Trace(Spot,Spot+Up,83).bBlockingHit) continue;
            if(Trace(Spot,Food+Up*94,35,Goal).bBlockingHit) continue;
            Keeper.Mass-=Mass;
            LaunchScout(Spot,Mass);
            Scout.Body->SetPhysicsLinearVelocity(Dir(Food-Spot)*364+Up*131);
            Sound(TEXT("seal1"),Spot);
            Announce(TEXT("WITNESS SCOUT     /     TAB   TRACK"));
            UE_LOG(LogTemp,Display,TEXT("Witness sent %.1f kg from %s"),Mass,*Spot.ToCompactString());
            break;
        }
        return;
    }
    ScoutAge+=Dt;
    const V Here=Scout.Pos();
    const double Range=V::Dist(Here,Player.Pos());
    if(RaidRun&&Frame%24==0) UE_LOG(LogTemp,Display,TEXT("Witness scout at %s, %.0f cm away, %.2f kg"),*Here.ToCompactString(),Range,Scout.Mass);
    // Estimate the blow that can land during another bite. Time
    // spent extending the wrist is unavailable for charging it.
    const float Windup=FMath::Max(0.f,FCreature::BitePeriod-.5f*FCreature::SwingDuration);
    const double Effort=Player.DrivingStroke()?Player.Power:
        FMath::Clamp(Player.Charge+Windup/Tune.ChargeTime,0.f,1.f);
    const double Reach=Player.Radius()*(FCreature::ReachScale(Effort)+FCreature::PadScale(Effort))+Scout.Radius();
    const float BitePhase=FMath::Frac(Scout.Chew/FCreature::BitePeriod);
    const bool BetweenBites=BitePhase>=FCreature::BiteEnd||BitePhase<FCreature::BiteStart;
    const bool Claimed=Scout.Mass>Loan+5&&(!Scout.Grip.IsValid()||
        (BetweenBites&&Range<=Reach&&!Trace(Here+Up*(.5*Scout.Radius()),Player.Pos()+Up*(.5*Player.Radius()),
            0,Scout.Body,Player.Body).bBlockingHit));
    ScoutFleeing=Claimed||Scout.Mass<Loan-4||ScoutAge>7.5||!Goal;
    FInputFrame Action;
    if(ScoutFleeing) {
        // Keep the mass physical while it remains in sight. Take the
        // clearest escape route and vault a low obstruction if necessary.
        const bool Hidden=Range>ScoutEscapeRange&&Trace(Camera,Here,0,Player.Body,Scout.Body).bBlockingHit&&
            Trace(Player.Pos()+Up*38,Here+Up*32,0,Player.Body,Scout.Body).bBlockingHit;
        OutOfSight=Hidden?OutOfSight+Dt:0;
        if(Range>7420||OutOfSight>.56f||(Range>ScoutEscapeRange&&((Here-Camera)|Lens.Vector())<0)) {
            EndScout(true);
            return;
        }
        // A scout can keep moving behind the corner during the grace
        // period. Remember the corner until a sight line opens again.
        if(!Hidden) SeeScout(Here);
        const V Away=Dir(Here-Player.Pos());
        double Best=-1;
        V F=Away;
        for(double Angle:{0.,43.,-43.,88.,-88.,132.,-132.}) {
            V Course=Away.RotateAngleAxis(Angle,Up);
            auto Barrier=Trace(Here,Here+Course*825.,Scout.Radius()*.79,Scout.Body);
            double Distance=Barrier.bBlockingHit?Barrier.Distance:825.;
            double Score=Distance*(1.+.39*(Course|Away)+.21*(Course|Scout.Facing));
            // Look ahead through a cross street and value a route that
            // actually breaks line of sight above a few extra metres.
            if(Range>ScoutCornerRange&&Distance>755.&&FMath::Abs(Course|Away)<.84) {
                const V Exit=Here+Course*1670.;
                auto Lane=Trace(Here,Exit,Scout.Radius()*.52,Scout.Body);
                if(!Lane.bBlockingHit&&Trace(Player.Pos()+Up*51,Exit,0,Player.Body,Scout.Body).bBlockingHit)
                    Score+=976.;
            }
            if(Score>Best) {Best=Score;F=Course;}
        }
        Action.Move=F;
        Action.Jump=Best<380.;
        Scout.Facing=F;
    } else {
        LastScoutSight=Here;
        LastScoutMotion=Scout.Body->GetPhysicsLinearVelocity();
        LastScoutRise=0.;
        const V Aim=Goal->GetComponentLocation();
        Scout.Facing=Dir(Aim-Here);
        Action.Move=Dist>147?Scout.Facing:V::ZeroVector;
        Action.Feed=Dist<231;
        if(!Action.Feed&&Range<258&&!Player.Open()) {
            Scout.Facing=Dir(Player.Pos()-Here);
            Action.Strike=Scout.Charge<.43&&Scout.Energy>28;
        }
    }
    Move(Scout,Action,Dt);
    Attack(Scout,Player,Dt);
    const float Previous=Scout.Mass;
    const bool HadGrip=Scout.Grip.IsValid();
    Eat(Scout,Player,Dt);
    if(Previous<=Loan&&Scout.Mass>Loan) {
        Announce(TEXT("THE WITNESS IS FEEDING"));
        UE_LOG(LogTemp,Display,TEXT("Witness stole tissue at %.2f s"),Time);
    }
    if(HadGrip&&!Scout.Grip.IsValid()&&Scout.Mass>Loan+5)
        Announce(FString::Printf(TEXT("SCOUT FLEEING     /     %.1f KG STOLEN"),Scout.Mass-Loan));
}
