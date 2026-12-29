#include "Simulation.h"

// Exercise the opening with player inputs through the normal gameplay path.
// This driver can see the simulation, but cannot move a body, apply damage,
// award mass or trigger a lesson. Save writing is disabled for this run.
void FStreet::OpeningTrial(FInputFrame& Input,float Dt)
{
    const V Origin=Player.Pos();
    UPrimitiveComponent* Goal=Rival.Body;
    double Score=DBL_MAX;
    for(auto& [Body,Part]:Parts) {
        double Range=V::Dist(Body->GetComponentLocation(),Origin);
        bool Quarry=Part.Kind==FPart::Prey;
        bool Meal=Part.Kind==FPart::Meat;
        bool Bird=Part.Kind==FPart::Bird&&Stage==Landing;
        if(!Quarry&&!Meal&&!Bird) continue;
        // Finish the pursuit before duelling. Do not lose sight of a charging rival.
        if(Meal) {
            if(Range>1100) continue;
            const bool Lesson=Stage==Feeding||Part.Finish==TEXT("rat")||Part.Finish==TEXT("cat")||Part.Finish==TEXT("dog");
            if(!Lesson) {
                // Stay with a bite through the end of the jaw cycle, not
                // just until the core disappears under the first mouthful.
                const bool Hungry=Player.Mass<66&&Range<355&&Part.Food>4.;
                if((!Hungry&&!Player.Open()&&Player.Grip.Get()!=Body)||Rival.Open()||
                    Rival.Charge>.26f||Rival.Swing>0||Player.Charge>0) continue;
                if(Trace(Origin,Body->GetComponentLocation(),0,Player.Body).GetComponent()!=Body) continue;
            }
        }
        double CostToReach=Range-(Quarry||Bird?3100.:0.);
        if(Stage==Feeding&&!Meal) continue;
        if(CostToReach<Score) {Goal=Body;Score=CostToReach;}
    }
    const auto* Target=Parts.Find(Goal);
    const V Offset=Goal->GetComponentLocation()-Origin;
    double Dist=Offset.Size2D();
    bool Meal=Target&&Target->Kind==FPart::Meat;
    bool Dog=Target&&Target->Kind==FPart::Prey&&Target->Finish==TEXT("dog");
    bool Combat=Goal==Rival.Body;
    bool Exposed=Combat&&Rival.Open();
    double Aim=Offset.Rotation().Yaw;
    double Angle=FMath::FindDeltaAngleDegrees(View.Yaw,Aim);
    View.Yaw=FMath::FixedTurn(View.Yaw,Aim,Dt*395);
    Player.Facing=Dir(View.Vector());
    if(Frame%48==2) {
        UE_LOG(LogTemp,Display,TEXT("Trial t%.2f seeking %s at %.0f cm, facing %.1f deg. Mass %.2f vs %.2f, power %.2f, energy %.1f"),
            Time,Target?*Target->Finish:*Opponent,Dist,Angle,Player.Mass,Rival.Mass,Player.Charge,Player.Energy);
    }
    if(Time<1.73||Defeat||Won) return;
    const bool Clear=Combat&&Trace(Origin,Rival.Pos(),0,Player.Body).GetComponent()==Rival.Body;
    // Catch a retreat between attacks with the same tether used to
    // close on an exposed core. Release it before the counterstrike.
    if(Clear&&(Exposed||(Rival.InjuredStance()&&Dist>313&&Rival.Charge<.32f&&Player.Energy>42))) {
        View.Pitch=Rot::NormalizeAxis(FMath::FixedTurn(View.Pitch,Offset.Rotation().Pitch,Dt*313.));
        const bool LinedUp=(View.Vector()|Offset.GetSafeNormal())>.999;
        Input.Sling=Dist<2780&&(LinedUp||Anchor==Rival.Body);
    }
    if(Exposed) {
        const double Reach=Player.Radius()+Rival.Radius()+85.;
        if(!Clear||Offset.Size()>Reach-24.) Input.Move=Dir(Offset);
        Input.Feed=Clear&&Offset.Size()<Reach+31.;
        // A retreating core can be behind a parked vehicle or a wall.
        // Look for a flank with the same clearance probes as the escape
        // hint. Save a ram for a blocked pocket instead of spending all
        // our stamina dashing into the first obstruction.
        if(!Clear&&Dist>Reach) {
            const V Heading=Dir(Offset);
            const auto Gap=FindPassage(Player,Heading,TunnelHeading);
            const bool Detour=Gap.Reach>Player.Radius()*.86;
            if(Detour) {
                TunnelHeading=Gap.Heading;
                Input.Move=Gap.Heading;
            } else if(Player.Energy>=36&&Player.Body->GetPhysicsLinearVelocity().Size2D()<135.)
                Input.Dodge=true;
            if(Frame%12==2) {
                const auto Sight=Trace(Origin,Rival.Pos(),0.,Player.Body);
                const auto* Barrier=Parts.Find(Sight.GetComponent());
                UE_LOG(LogTemp,Display,TEXT("Pursuit %.2f blocked by %s bearing %.1f available %.1f cm"),
                    Time,Barrier?*Barrier->Finish:*GetNameSafe(Sight.GetComponent()),Input.Move.Rotation().Yaw,Gap.Reach);
            }
        }
        return;
    }
    if(Meal) {
        if(Dist>146) Input.Move=Dir(Offset);
        Input.Feed=Dist<216;
        return;
    }
    double Range=Player.Radius()*(Combat?3.5:2.1);
    double Closing=FMath::Max(0.,Flat(Player.Body->GetPhysicsLinearVelocity())|Dir(Offset));
    if(Dist>Range+Closing*.149&&(!Dog||Dist>250)) Input.Move=Dir(Offset);
    if(Dog&&Target->Wear>=0) {
        Input.Parry=Target->Wear>.66f&&Dist<147;
        return;
    }
    // At point blank range a release can make contact on the same
    // input frame. Read the late windup when the blow is aimed at us.
    const bool Threat=Combat&&Dist<495&&(Rival.Facing|-Dir(Offset))>.64;
    if(Threat&&(Rival.Charge>.69f||Rival.Swing>.245)&&Player.Parry==0)
        Input.Parry=true;
    double Desired=Combat?.68:Dog?.62:.55;
    // Do not wait for a charge that the available energy cannot supply.
    double Limit=FMath::Min(Desired,(Player.Energy-10.)/30.);
    Input.Strike=Player.Charge<Limit&&
        (Player.Charge>0||(Player.Energy>=10+30*Desired&&Dist<Range+Closing*(Combat?.54:.36)+112&&FMath::Abs(Angle)<28));
}
