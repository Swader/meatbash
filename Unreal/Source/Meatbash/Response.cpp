#include "Simulation.h"

namespace
{
int DistrictAt(V P)
{
    return 1+FInvasion::City(FMath::RoundToInt(P.X/CityBlockCm));
}
}

// Nearby witnesses respond straight away. District orders persist even
// when the player crosses a bridge, dies, or reloads a checkpoint.
void FStreet::Incident(V Where,bool Building)
{
    auto& District=Districts[DistrictAt(Where)];
    const bool Evacuating=District.Evacuate();
    District.Casualties=FMath::Min(255,District.Casualties+int(!Building));
    District.Unsafe|=Building;
    District.Last=Where;
    if(!Evacuating&&District.Evacuate()) {
        UE_LOG(LogTemp,Display,TEXT("Evacuation started near %s"),*Where.ToCompactString());
        Announce(FString::Printf(TEXT("%s     /     EVACUATION"),FInvasion::District(FMath::RoundToInt(Where.X/CityBlockCm))));
    }
    const double Range=Building?3400:1630;
    for(auto& Person:Crowd) {
        if(Person.Down||Person.Escaped||V::DistSquared(Person.Last,Where)>Range*Range) continue;
        Person.Danger=Where;
        Person.Alarm=FMath::Max(Person.Alarm,Building?.83f:.34f);
        Person.Decision=0;
        Person.Hiding=false;
    }
    Dirty=true;
}

void FStreet::Evacuate(FPedestrian& H)
{
    H.Escaped=true;
    H.Model->SetVisibility(false);
    H.Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Dirty=true;
}

// Find a clear route around the current wreckage. Replan in staggered
// time slices. Each candidate must have a walkable landing. Prefer
// shelter behind an intact surface to a straight dash across a road.
V FStreet::EscapeRoute(FPedestrian& H,V P,bool Evacuating)
{
    V Out=Dir(P-H.Danger);
    if(Out.IsNearlyZero()) Out=H.Heading;
    V Forward=Dir(Out*1.35+H.Heading*.57);
    const V Eye=H.Danger+Up*33;
    // At speed a complete reversal gives away the braking distance.
    // Peel off on the open side before turning away from a new threat.
    const double CutOff=FMath::SmoothStep(.21,.89,-(H.Heading|Out))*
        FMath::SmoothStep(166.,367.,double(H.Speed))*FMath::SmoothStep(289.,771.,V::Dist2D(P,H.Danger));
    const int Id=&H-Crowd.GetData();
    const double Hand=Id%2?1.:-1.;
    // A clear patch of road can be occupied by the time the next
    // foot lands. Plan against closing traffic within one stride.
    struct FTraffic {
        V Offset,Velocity;
        double Clearance;
        static constexpr double Stride() {return .31;}
        double Risk(V Travel,double Weight,double LookAhead=0.,bool Approach=false) const {
            const V Relative=Travel-Velocity;
            const double Rate=FMath::Max(1.,Relative.SizeSquared());
            const double T=(Offset|Relative)/Rate;
            if(T<=0.||(!Approach&&T>.57+LookAhead)) return 0.;
            const double Gap=(Offset-Relative*T).Size2D();
            // The curve needs an extra debit only for a predicted
            // collision. Time the first contact, not centre alignment.
            if(Approach&&Gap>=Clearance) return 0.;
            const double Entry=Approach?T-FMath::Sqrt((Clearance*Clearance-Gap*Gap)/Rate):T;
            const double Fade=1.-FMath::SmoothStep(Stride()+LookAhead,.57+LookAhead,Entry);
            return Weight*(1.-FMath::SmoothStep(39.,113.,Gap))*Fade;
        }
    };
    TArray<FTraffic,TInlineAllocator<8>> Neighbours;
    H.PassingLook=V::ZeroVector;
    for(const auto& Other:Crowd) {
        if(&Other==&H||!Other.Body||Other.Down||Other.Escaped) continue;
        const V Offset=Other.Body->GetComponentLocation()-P;
        if(FMath::Abs(Offset.Z)>=105.||Offset.SizeSquared2D()>=470.*470.) continue;
        const FTraffic Neighbour{Flat(Offset),Other.Heading*Other.Speed,
            H.Body->GetScaledCapsuleRadius()+Other.Body->GetScaledCapsuleRadius()};
        Neighbours.Add(Neighbour);
        // The feet commit to a new route on the next loaded step.
        // The eyes can check the crossing on the incoming course now.
        if((H.Heading|Offset)<=0.) continue;
        const double Risk=Neighbour.Risk(H.Heading*H.Speed,1.,H.Decision);
        if(Risk*Risk<=H.PassingLook.SizeSquared()) continue;
        const V From=P+Up*FPedestrian::SightHeight;
        if(!Trace(From,From+Offset,0,H.Body,Other.Body).bBlockingHit) {
            H.PassingLook=Dir(Offset)*Risk;
            H.PassingPeer=int(&Other-Crowd.GetData());
        }
    }
    // A turn has to pass through the incoming lane. Estimate the
    // available yaw from the measured stance of both shoes. Airborne
    // time contributes no turn, just as in the actual traction step.
    const double Duty=FMath::Min(1.,H.Soles[0].Release+H.Soles[1].Release);
    const double Arc=H.HasPose&&Duty<1.&&H.Speed>0.f?
        H.LoadedTurnRate(PedestrianGrip(H))*Duty*FTraffic::Stride():0.;
    double Best=-DBL_MAX;
    bool HasStride=false;
    V Course=H.Heading;
    float LookWidth=34.f;
    auto Consider=[&](V D) {
        const auto Wall=WalkClearance(H,P,P+D*361.,LookWidth);
        const double Free=Wall.bBlockingHit?Wall.Distance:361.;
        if(Free<58.) return;
        V Waypoint=P+D*FMath::Min(Free-28.,208.);
        auto Floor=Trace(Waypoint,Waypoint-Up*138,0,H.Body);
        if(!Floor.bBlockingHit||Floor.bStartPenetrating||Floor.ImpactNormal.Z<.76||
            Floor.Distance<FPedestrian::MinTreadDepth) return;
        double Merit=(D|Out)*.86+(D|H.Heading)*.36+Free/316.;
        const V Travel=D*FMath::Max(145.,double(H.Speed));
        V Approach=V::ZeroVector;
        if(Arc>0.) {
            const double Yaw=FMath::FindDeltaAngleDegrees(H.Heading.Rotation().Yaw,D.Rotation().Yaw);
            const double Slew=FMath::Clamp(Yaw,-Arc,Arc);
            // Mean heading over the stride, including any straight
            // travel after reaching the requested direction.
            if(!Neighbours.IsEmpty()) Approach=H.Heading.RotateAngleAxis(Slew*(1.-.5*FMath::Abs(Slew)/Arc),Up)*H.Speed;
            // A sprint can turn only during stance. Charge the loss of
            // forward reach from yaw still unpaid after a stride, using
            // the same distance scale as the open lane above.
            if(Yaw!=Slew) Merit-=H.Speed*FTraffic::Stride()*(1.-FMath::Cos(FMath::DegreesToRadians(Yaw-Slew)))/316.;
        }
        for(const auto& Other:Neighbours) {
            const double Direct=Other.Risk(Travel,1.52);
            Merit-=Arc>0.?FMath::Max(Direct,Other.Risk(Approach,1.52,0.,true)):Direct;
        }
        // A straight lane into the threat also costs a braking
        // stride. Prefer peeling off while both shoulders are open.
        const double Closing=FMath::Min(0.,D|Out);
        Merit-=CutOff*(FMath::Square(FMath::Min(.0,D|H.Heading))+Closing*Closing)*1.36;
        // Leaving the road takes a full braking stride. Prefer running
        // along the shopfront when the next step would face a wall.
        const double Braking=H.Speed*(.23+H.Speed/1210.);
        if(Free<Braking+104.) Merit-=FMath::SmoothStep(.0,122.,Braking+104.-Free);
        if(!Evacuating&&V::Dist2D(Eye,Waypoint)>519.) {
            auto Sight=WitnessBarrier(Waypoint,Eye,4,H.Body,Player.Body);
            if(Sight.bBlockingHit&&!Cast<UCapsuleComponent>(Sight.GetComponent())&&Sight.GetComponent()!=Rival.Body&&Sight.Distance+72<V::Dist(Waypoint,Eye)) Merit+=1.38;
        }
        // Once the speed and landing are known, prefer a lane with
        // room for the next stride to a dead end inside that stride.
        // Another walker can move. Their predicted path is scored above.
        const bool Stride=!Wall.bBlockingHit||Cast<UCapsuleComponent>(Wall.GetComponent())||
            Free>=H.Speed*FTraffic::Stride()+LookWidth;
        if((Stride&&!HasStride)||(Stride==HasStride&&Merit>Best)) {
            HasStride=Stride;Best=Merit;Course=D;
        }
    };
    for(double Turn:{0.,39.,-39.,80.,-80.,129.,-129.,180.})
        Consider(Forward.RotateAngleAxis(Turn*Hand,Up));
    // A clear aisle can fall between two of the sampled bearings.
    // Continue the stride only if it already leads away from danger.
    if(H.Speed>0.f&&(H.Heading|Out)>0.&&!Forward.Equals(H.Heading,.001)) Consider(H.Heading);
    return Course;
}

void FStreet::Evade(FPedestrian& H,V P,bool Watching,float Dt,bool Flooded)
{
    const auto& District=Districts[DistrictAt(P)];
    const int Id=&H-Crowd.GetData();
    // A wall can hide the outlet while the water runs around it.
    // Leave that shelter on contact, then use the usual route timer.
    if(Flooded&&H.Hiding) H.Decision=0.f;
    const bool Evacuating=District.Evacuate()||Flooded;
    if(Evacuating) {
        H.Hiding=false;
        if(!H.Alarm) { H.Alarm=.05f;H.Danger=District.Last; }
    }
    if(!H.Alarm||Watching) return;
    H.Alarm=FMath::Min(1.f,H.Alarm+Dt*(.81f+.071f*(Id%6)));
    H.Decision-=Dt;
    if(H.Decision>0) return;
    H.Decision=.29f+.037f*(Id%7);
    if(!Evacuating&&V::Dist2D(P,H.Danger)>830) {
        const V HalfWidth=(Up^Dir(P-H.Danger))*27.;
        auto Covered=[&](V At) {
            const auto Obstacle=WitnessBarrier(At,H.Danger,5,H.Body,Player.Body);
            return Obstacle.bBlockingHit&&!Cast<UCapsuleComponent>(Obstacle.GetComponent())&&Obstacle.Distance<511&&
                Obstacle.GetComponent()!=Rival.Body&&Obstacle.Distance+90<V::Dist(At,H.Danger);
        };
        // Hiding ends immediately if a wall falls away or the hunter rounds it.
        // Another fleeing person can briefly block sight. They cannot
        // shelter a runner or bring a crowd to an abrupt stop.
        H.Hiding=Covered(P)&&Covered(P+Up*48.+HalfWidth)&&Covered(P+Up*48.-HalfWidth);
    } else H.Hiding=false;
    if(!H.Hiding) H.Route=EscapeRoute(H,P,Evacuating);
}
