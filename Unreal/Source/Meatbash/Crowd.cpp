#include "Crowd.h"
#include "CrowdBrain.h"
#include "Fauna.h"
#include "StreetOutfits.h"
#include "AudioDevice.h"
#include "Components/AudioComponent.h"
#include "Kismet/GameplayStatics.h"
#include "Sound/SoundWaveProcedural.h"

// Crowd brains.
//
// Every pedestrian has two seeded rolls. Nerve decides whether they stand
// up to the monster at its current size; because the bold share falls as
// the monster grows, anyone bold against a large monster was also bold
// against a smaller one, and growth only ever turns fighters into the
// frightened. Flavor splits the frightened into ducking, freezing and
// running. Police and soldiers use the same rolls with their own shares.
//
// The brain re-decides a few times a second, staggered across people:
// growth, a blow from the monster, a witnessed death or the monster
// turning on an aggressor can all break their nerve. Between decisions it
// only hands the body a wish, a pace and a posture each frame.

namespace
{
// Written before the hide coat; Checkpoint.cpp reads the same value.
constexpr uint32 CrowdV1=0x43524401;

uint32 Mix(uint32 X)
{
    X^=X>>16;X*=0x7feb352du;X^=X>>15;X*=0x846ca68bu;X^=X>>16;
    return X;
}
float Roll(int Id,uint32 Salt)
{
    return float(Mix(uint32(Id)*0x9E3779B9u+Salt*0x85EBCA6Bu+0x1234567u)&0xFFFFFF)/float(0x1000000);
}

// Temperament rolls follow golden-ratio and root-two sequences, so any ten
// neighbours on a street hold close to the tuned shares instead of the
// clumps plain random numbers give a crowd of fourteen.
float NerveOf(int Id) {return float(FMath::Frac(.5+Id*.6180339887498949));}
float FlavorOf(int Id) {return float(FMath::Frac(.25+Id*.4142135623730950));}

// 1 meat ball, 2 formed body, 3 large, 4 Colossus.
uint8 SizeOf(float Kg) {return Kg<=20.f?1:Kg<=250.f?2:Kg<=5000.f?3:4;}

const TCHAR* ActName(ECrowdAct Act)
{
    static const TCHAR* Names[]={TEXT("calm"),TEXT("notice"),TEXT("run"),TEXT("duck"),TEXT("freeze"),TEXT("attack"),TEXT("shoot"),TEXT("seek")};
    return Names[FMath::Min(int(Act),int(ECrowdAct::Count)-1)];
}
const TCHAR* RoleName(ECrowdRole Role)
{
    return Role==ECrowdRole::Police?TEXT("police"):Role==ECrowdRole::Military?TEXT("soldier"):TEXT("civilian");
}

// Named views of the spare slots.
float& LastStumble(FCrowdMind& M) {return M.Spare[0];}
float& Landed(FCrowdMind& M) {return M.Spare[1];}
float& NextLine(FCrowdMind& M) {return M.Spare[2];}
float& ShotClock(FCrowdMind& M) {return M.Spare[3];}
float& CrouchGoal(FCrowdMind& M) {return M.Spare[4];}

float MoveLength(ECrowdMove Move)
{
    switch(Move) {
    case ECrowdMove::Kick: return .62f;
    case ECrowdMove::Stamp: return .74f;
    case ECrowdMove::Punch: return .46f;
    case ECrowdMove::Baton: return .64f;
    case ECrowdMove::Shove: return .55f;
    default: return 1.f;
    }
}
float MoveContact(ECrowdMove Move)
{
    switch(Move) {
    case ECrowdMove::Kick: return .5f;
    case ECrowdMove::Stamp: return .6f;
    case ECrowdMove::Punch: return .48f;
    case ECrowdMove::Baton: return .52f;
    case ECrowdMove::Shove: return .38f;
    default: return 2.f;
    }
}

double Ease(double X) {X=FMath::Clamp(X,0.,1.);return X*X*(3.-2.*X);}

float BoldShare(const FStreetTuning& T,ECrowdRole Role,uint8 Size)
{
    if(Role==ECrowdRole::Military) return 1.f;
    if(Role==ECrowdRole::Police) return Size>=4?T.PoliceBold*.85f:T.PoliceBold;
    return Size<=1?T.BoldSmall:Size==2?T.BoldFormed:Size==3?T.BoldLarge:T.BoldColossus;
}

// The temperament's answer to a monster of this size.
ECrowdAct Temper(const FStreetTuning& T,const FCrowdMind& M,uint8 Size)
{
    float Bold=BoldShare(T,M.Role,Size);
    if(M.Has(FCrowdMind::Broken)&&M.Role!=ECrowdRole::Military) Bold=0.f;
    Bold*=1.f-FMath::Clamp(M.Shaken,0.f,1.f)*(M.Role==ECrowdRole::Military?.3f:1.f);
    if(M.Nerve<Bold) return M.Role==ECrowdRole::Civilian?ECrowdAct::Attack:ECrowdAct::Shoot;
    if(M.Role==ECrowdRole::Police) {
        const float Rest=FMath::Max(.01f,1.f-T.PoliceBold);
        return M.Flavor<T.PoliceFreeze/Rest?ECrowdAct::Freeze:ECrowdAct::Run;
    }
    if(M.Role==ECrowdRole::Military) return ECrowdAct::Shoot;
    if(M.Flavor<T.DuckShare) return ECrowdAct::Duck;
    if(M.Flavor<T.DuckShare+T.FreezeShare) return ECrowdAct::Freeze;
    return ECrowdAct::Run;
}

int32 CellOf(V At) {return int32(Mix(uint32(FMath::FloorToInt(At.X/90.))*73856093u^uint32(FMath::FloorToInt(At.Y/90.))*19349663u)&0x7fffffff);}

// Garment dye relative to the scanned fabric, as in People().
FVector4 Uniform(const FPedestrian& H,ECrowdRole Role)
{
    const int Look=H.Id==TEXT("porter")?1:H.Id==TEXT("clerk")?2:0;
    const V Navy(.045,.07,.30),Olive(.36,.42,.16);
    const V Cloth=(Role==ECrowdRole::Police?Navy:Olive)*(Look==2?.61:Look==1?1.68:1.51);
    return FVector4(Cloth,1+Look);
}
}

void FStreet::SeedCrowd()
{
    if(!Brain) Brain=MakeShared<FCrowdBrain>();
    if(!Tune.CrowdBrains) return;
    // At least one officer walks Bell Street; the rest follow the share.
    int Officer=INDEX_NONE;
    float Lowest=2.f;
    for(int i=0;i<Crowd.Num();++i) {
        auto& H=Crowd[i];
        auto& M=H.Mind;
        M.Nerve=NerveOf(i);
        M.Flavor=FlavorOf(i);
        M.Timbre=Roll(i,3);
        M.Flags=FCrowdMind::Seeded;
        if(Roll(i,4)<Tune.SelfishShare) M.Flags|=FCrowdMind::Selfish;
        if(Roll(i,5)<.5f) M.Flags|=FCrowdMind::HighVoice;
        M.Role=ECrowdRole::Civilian;
        // The commuter scan carries no dye channel. The first two walkers
        // belong to the arrival and breach recordings.
        const bool Dyeable=H.Id!=TEXT("commuter")&&i>=2;
        if(!Dyeable) continue;
        const float Badge=Roll(i,6);
        if(Badge<Tune.PoliceShare) M.Role=ECrowdRole::Police;
        if(i<14&&Badge<Lowest) {Lowest=Badge;Officer=i;}
    }
    if(Tune.PoliceShare>0.f&&Crowd.IsValidIndex(Officer)) Crowd[Officer].Mind.Role=ECrowdRole::Police;
    int Police=0;
    for(auto& H:Crowd) if(H.Mind.Role==ECrowdRole::Police) {
        ++Police;
        // Officers hold their nerve on the same roll scale.
        if(H.Model) H.Model->SetCustomPrimitiveDataVector4(0,Uniform(H,ECrowdRole::Police));
    }
    UE_LOG(LogTemp,Display,TEXT("Crowd seeded %d people, %d police"),Crowd.Num(),Police);
    // What the whole seeded population would do on first sight at each size.
    for(uint8 Size=1;Size<=4;++Size) {
        int Acts[2][int(ECrowdAct::Count)]{};
        for(const auto& H:Crowd) ++Acts[H.Mind.Role==ECrowdRole::Police][int(Temper(Tune,H.Mind,Size))];
        UE_LOG(LogTemp,Display,TEXT("Crowd population size %d civilians attack %d duck %d freeze %d run %d | police fight %d freeze %d run %d"),Size,
            Acts[0][int(ECrowdAct::Attack)],Acts[0][int(ECrowdAct::Duck)],Acts[0][int(ECrowdAct::Freeze)],Acts[0][int(ECrowdAct::Run)],
            Acts[1][int(ECrowdAct::Shoot)],Acts[1][int(ECrowdAct::Freeze)],Acts[1][int(ECrowdAct::Run)]);
    }
}

void FStreet::CrowdStep(float Dt)
{
    if(!Brain) return;
    auto& B=*Brain;
    struct FClock {double& Sum;double Start=FPlatformTime::Seconds();~FClock(){Sum+=FPlatformTime::Seconds()-Start;}} Clock{B.ThinkSeconds};
    for(int k=B.Lines.Num()-1;k>=0;--k) {
        auto& Line=B.Lines[k];
        if(!Line.Sound.IsValid()) B.Lines.RemoveAtSwap(k);
        else if(Line.Until<Time) {Line.Sound->Stop();B.Lines.RemoveAtSwap(k);}
    }
    if(!Tune.CrowdBrains||Dt<=0.f||!Player.Body) return;
    B.WatchingFlock=false;
    if(Stage==Landing&&Interactive()&&Fauna&&!Fauna->Stirred) {
        const V Centre=Player.Pos();
        Fauna->Stirred=V::DistSquared2D(Centre,FlockSite())>25.*25.;
        B.WatchingFlock=!Fauna->Stirred;
        if(B.WatchingFlock&&Fauna->WaitingForMove()&&Fauna->FirstWitness==INDEX_NONE) {
            double Nearest=1400.;
            for(int32 i=0;i<Crowd.Num();++i) {
                const auto& H=Crowd[i];
                if(!H.Body||H.Escaped||H.Down||H.Mind.Role!=ECrowdRole::Civilian) continue;
                const double Gap=V::Dist2D(Centre,H.Last);
                if(Gap>=Nearest||WitnessBarrier(H.Last+Up*58.,Centre,2.,H.Body,Player.Body).bBlockingHit) continue;
                Fauna->FirstWitness=i;
                Nearest=Gap;
            }
            if(Crowd.IsValidIndex(Fauna->FirstWitness)) {
                auto& H=Crowd[Fauna->FirstWitness];
                CrowdVoice(H,ECrowdVoice::Scream);
                H.Mind.VoiceCool=2.5f;
                H.Mind.Flags|=FCrowdMind::Broken;
                UE_LOG(LogTemp,Display,TEXT("Opening witness %d recoils at %.2f s, %.0f cm"),Fauna->FirstWitness,Time,Nearest);
            }
        }
    }
    // Soldiers are sent once the monster outgrows the police. They come
    // from people already out of sight, so no one vanishes on camera.
    if(SizeOf(Player.Mass)>=4&&B.Reinforced<int(Tune.Soldiers)&&Time>=B.NextSoldier&&Time>2.5f) {
        B.NextSoldier=Time+1.7f;
        const V Hunter=Player.Pos();
        int Pick=INDEX_NONE;
        for(int i=Crowd.Num()-1;i>=2&&Pick==INDEX_NONE;--i) {
            const auto& H=Crowd[i];
            if(H.Down||!H.Body||!H.Model||H.Mind.Role!=ECrowdRole::Civilian||i==FollowPedestrian()) continue;
            if(H.Escaped||V::DistSquared2D(H.Last,Hunter)>6400.*6400.) Pick=i;
        }
        if(Pick!=INDEX_NONE) {
            // Arrive along the street a block of road away, on open ground.
            const double Reach=2600.+260.*(B.Reinforced%3);
            const V Offsets[]={V(Reach,0,0),V(-Reach,0,0),V(0,Reach,0),V(0,-Reach,0),V(Reach,300,0),V(-Reach,-300,0)};
            for(int k=0;k<int(UE_ARRAY_COUNT(Offsets));++k) {
                const V Try=Hunter+Offsets[(k+B.Reinforced)%UE_ARRAY_COUNT(Offsets)];
                const auto Floor=Trace(V(Try.X,Try.Y,Hunter.Z+900.),V(Try.X,Try.Y,Hunter.Z-900.),0,Player.Body);
                if(!Floor.IsValidBlockingHit()||Floor.ImpactNormal.Z<.9||!Floor.GetComponent()||
                   Floor.GetComponent()==Player.Body||Floor.GetComponent()->IsSimulatingPhysics()||
                   Floor.GetComponent()->IsA<UCapsuleComponent>()||(Fauna&&Fauna->Owns(Floor.GetComponent()))) continue;
                auto& H=Crowd[Pick];
                const double Height=H.Body->GetScaledCapsuleHalfHeight();
                const V At=Floor.ImpactPoint+Up*(Height+4.);
                FCollisionQueryParams Room;
                Room.AddIgnoredComponent(H.Body);
                if(World->OverlapBlockingTestByChannel(At,FQuat::Identity,H.Body->GetCollisionObjectType(),
                    H.Body->GetCollisionShape(),Room,FCollisionResponseParams(H.Body->GetCollisionResponseToChannels()))) continue;
                // Reassigning a walker can cross kilometres of traffic.
                // No vehicle on that path should see a kinematic sweep.
                H.Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                H.Body->SetWorldLocation(At,false,nullptr,ETeleportType::TeleportPhysics);
                H.Body->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
                H.Escaped=false;
                H.Last=At;
                H.Plants[0]=H.Plants[1]=At-Up*Height;
                for(auto& Sole:H.Soles) Sole.Support.Reset();
                H.Heading=Dir(Hunter-At);
                H.Speed=0.f;H.HasPose=false;H.Hiding=false;H.Decision=0.f;
                H.Alarm=1.f;H.Danger=Hunter;
                H.Mind.Role=ECrowdRole::Military;
                H.Mind.Act=ECrowdAct::Calm;
                H.Mind.Flags|=FCrowdMind::Reinforced;
                H.Mind.Shaken=0.f;
                H.Model->SetCustomPrimitiveDataVector4(0,Uniform(H,ECrowdRole::Military));
                H.Model->SetVisibility(true);
                ++B.Reinforced;
                UE_LOG(LogTemp,Display,TEXT("Crowd soldier %d arrives at %s, %.0f cm from the monster"),Pick,*At.ToCompactString(),V::Dist2D(At,Hunter));
                break;
            }
        }
    }
}

namespace
{
// Shove reply, matching the walker-to-walker shoulder contact in People.cpp:
// the struck shoulder turns away and the free foot catches the load.
void Push(FPedestrian& To,V Normal,V Point,double Strength)
{
    if(To.Down||To.Escaped||To.Stumble>0.) return;
    const V Centre=To.Body->GetComponentLocation();
    To.OffBalance=FMath::Clamp(Strength,0.,1.15);
    To.StruckSide=((Point-Centre)|(Up^To.Heading))>=0.?1.:-1.;
    To.Rebound=Normal;
    To.HitPoint=Point;
    To.HandContact={INDEX_NONE,INDEX_NONE};
    To.HitTurn=FMath::Clamp(((Point-Centre)^Normal).Z/21.,-1.,1.);
    To.HandFirst=false;
    To.Stumble=.491;
    To.Decision=0.f;
    To.Route=Dir(To.Heading+Normal*1.4);
    To.Falling=false;
    To.Hiding=false;
}
}

FCrowdOrders FStreet::Think(FPedestrian& H,int Id,V P,bool SeesHunter,bool Forced,float Dt)
{
    FCrowdOrders O;
    if(!Tune.CrowdBrains||!Brain||Id==FollowPedestrian()) return O;
    auto& B=*Brain;
    auto& M=H.Mind;
    struct FClock {double& Sum;double Start=FPlatformTime::Seconds();~FClock(){Sum+=FPlatformTime::Seconds()-Start;}} Clock{B.ThinkSeconds};
    // The nearest visible animal is the threat.
    FCreature* G=nullptr;
    {
        double Best=DBL_MAX;
        for(FCreature* C:{&Player,&Rival}) {
            if(!C->Body||C->Mass<=0.f) continue;
            if(C==&Rival&&(Won||!Rival.Hide||!Rival.Hide->IsVisible())) continue;
            const double D=V::DistSquared2D(P,C->Pos());
            if(D<Best) {Best=D;G=C;}
        }
    }
    if(!G) return O;
    const V T=G->Pos();
    const double R=G->Radius();
    const double Range=V::Dist2D(P,T);
    const V Toward=Dir(T-P);
    const uint8 Size=SizeOf(G->Mass);
    const double Ground=P.Z-88.;
    M.ActTime+=Dt;M.MoveCool-=Dt;M.VoiceCool-=Dt;ShotClock(M)-=Dt;
    M.Think-=Dt;
    const bool Due=M.Think<=0.f;
    if(Due) M.Think=.22f+.12f*M.Timbre;
    auto Say=[&](ECrowdVoice Line,float Chance=1.f,float Quiet=1.5f) {
        if(M.VoiceCool>0.f||Roll(Id*31+B.Spoken[int(Line)],uint32(Line)+int(M.ActTime*10.f))>Chance) return;
        M.VoiceCool=Quiet;
        CrowdVoice(H,Line);
    };
    auto Become=[&](ECrowdAct Act,const TCHAR* Why) {
        if(M.Act==Act) return;
        if(Review) UE_LOG(LogTemp,Display,TEXT("Crowd act %.2f id %d %s %s -> %s (%s) size %d range %.0f nerve %.2f flavor %.2f shaken %.2f"),
            Time,Id,RoleName(M.Role),ActName(M.Act),ActName(Act),Why,Size,Range,M.Nerve,M.Flavor,M.Shaken);
        if((M.Act==ECrowdAct::Seek||M.Act==ECrowdAct::Duck)&&M.Cover!=INDEX_NONE) {
            if(const int32* Holder=B.Claims.Find(M.Cover);Holder&&*Holder==Id) B.Claims.Remove(M.Cover);
            M.Cover=INDEX_NONE;
        }
        if(M.Act==ECrowdAct::Attack&&Act!=ECrowdAct::Attack) ++B.Breaks;
        M.Act=Act;M.ActTime=0.f;
        if(Act!=ECrowdAct::Attack&&Act!=ECrowdAct::Seek) {M.Move=ECrowdMove::None;M.MoveTime=-1.f;}
        NextLine(M)=2.f+3.f*Roll(Id,uint32(Time*4.f));
        // Running resumes the existing planner from here.
        if(Act==ECrowdAct::Run) {H.Decision=0.f;H.Hiding=false;H.Alarm=FMath::Max(H.Alarm,.45f);}
    };
    // Find a place out of the monster's sight: a car, a doorway, a shelter.
    auto FindCover=[&](bool IgnoreClaims)->bool {
        // At most two searches a frame. The rest duck where they stand.
        if(B.CoverFrame!=Frame) {B.CoverFrame=Frame;B.CoverSearches=0;}
        if(++B.CoverSearches>2) return false;
        double Best=DBL_MAX;
        V Spot=V::ZeroVector;
        int32 Cell=INDEX_NONE;
        for(int Ring=0;Ring<4;++Ring) {
            const double Far=240.+200.*Ring;
            for(int k=0;k<10;++k) {
                const V Out=Rot(0.,36.*k+12.*Ring+(Id%7)*5.,0.).Vector();
                if((Out|Toward)>.3) continue;
                V C=P+Out*Far;
                if(Trace(P,C,0,H.Body,G->Body).bBlockingHit) continue;
                const auto Floor=Trace(C+Up*40.,C-Up*200.,0,H.Body,G->Body);
                if(!Floor.bBlockingHit||Floor.bStartPenetrating||Floor.ImpactNormal.Z<.8) continue;
                C.Z=Floor.ImpactPoint.Z+88.;
                const V Eye=C+Up*4.;
                const auto Wall=WitnessBarrier(Eye,T,5,H.Body,G->Body);
                if(!Wall.bBlockingHit||Cast<UCapsuleComponent>(Wall.GetComponent())||Wall.Distance>340.||
                   Wall.GetComponent()==Rival.Body||Wall.Distance+90.>V::Dist(Eye,T)) continue;
                const int32 Here=CellOf(C);
                double Cost=Far;
                if(const int32* Holder=B.Claims.Find(Here);Holder&&*Holder!=Id) {
                    if(!IgnoreClaims) continue;
                    Cost-=60.;   // a selfish person wants the spot someone already proved
                }
                if(Cost<Best) {Best=Cost;Spot=C;Cell=Here;}
            }
            // The nearest ring with a spot wins; farther rings cost more anyway.
            if(Cell!=INDEX_NONE) break;
        }
        if(Cell==INDEX_NONE) return false;
        M.Goal=Spot;M.Cover=Cell;
        B.Claims.Add(Cell,Id);
        return true;
    };
    auto Decide=[&](const TCHAR* Why) {
        ECrowdAct Next=Temper(Tune,M,Size);
        // An officer at arm's length uses the baton rather than the gun.
        if(Next==ECrowdAct::Shoot&&M.Role==ECrowdRole::Police&&Range<R+260.&&Size<=2) Next=ECrowdAct::Attack;
        const bool First=M.Size!=Size;
        M.Size=Size;
        if(First) ++B.Decided[Size][int(Next)];
        if(Next==ECrowdAct::Duck) {
            Become(FindCover(M.Has(FCrowdMind::Selfish))?ECrowdAct::Seek:ECrowdAct::Duck,Why);
            Say(ECrowdVoice::Scream,.9f,2.5f);
        } else {
            Become(Next,Why);
            if(Next==ECrowdAct::Attack) Say(M.Role==ECrowdRole::Civilian?ECrowdVoice::Taunt:ECrowdVoice::Command,.85f,2.f);
            else if(Next==ECrowdAct::Shoot) Say(ECrowdVoice::Command,.9f,3.f);
            else if(Next==ECrowdAct::Freeze) Say(Roll(Id,9)<.4f?ECrowdVoice::Scream:ECrowdVoice::Whimper,.9f,2.f);
            else if(Next==ECrowdAct::Run) Say(ECrowdVoice::Scream,.6f,2.5f);
        }
    };
    // Crouch, trembling and the raised gun ease in and out.
    auto Settle=[&]() {
        CrouchGoal(M)=M.Act==ECrowdAct::Duck?.17f:M.Act==ECrowdAct::Freeze?.025f:0.f;
        M.Crouch+=(CrouchGoal(M)-M.Crouch)*(1.f-FMath::Exp(-(M.Act==ECrowdAct::Duck?7.f:4.f)*Dt));
        M.Tremble+=((M.Act==ECrowdAct::Freeze||(M.Act==ECrowdAct::Duck&&M.ActTime>.6f)?1.f:0.f)-M.Tremble)*(1.f-FMath::Exp(-3.f*Dt));
        M.Aim+=((M.Act==ECrowdAct::Shoot&&M.Move==ECrowdMove::Aim?1.f:0.f)-M.Aim)*(1.f-FMath::Exp(-7.f*Dt));
    };
    if(Forced) {
        if(M.Act!=ECrowdAct::Calm&&M.Act!=ECrowdAct::Run) Become(ECrowdAct::Run,TEXT("water or collapse"));
        Settle();
        return O;
    }
    // Leave room to unfold. Perception can turn a passer-by towards
    // the ball, but only the witness breaks into a run at the swallow.
    if(B.WatchingFlock&&G==&Player&&(Range<1050.||Id==Fauna->FirstWitness)) {
        const bool Startled=Id==Fauna->FirstWitness;
        Become(Startled?ECrowdAct::Run:ECrowdAct::Notice,TEXT("resting hatchling"));
        O.Steer=true;
        O.Face=!Startled;
        O.Wish=Startled?-Toward:Toward;
        O.Speed=Startled?425.f*Tune.FleeSpeed:0.f;
        H.Danger=T;
        Settle();
        return O;
    }
    // A fresh stumble: was it the monster or another person?
    if(H.Stumble>LastStumble(M)+.2) {
        if(V::Dist2D(H.HitPoint,T)<R+90.) {
            M.Flags|=FCrowdMind::Struck|FCrowdMind::Broken;
            M.Shaken=FMath::Min(1.f,M.Shaken+.6f);
            M.VoiceCool=0.f;
            Say(ECrowdVoice::Pain,1.f,1.2f);
            if(M.Role!=ECrowdRole::Military) Become(ECrowdAct::Run,TEXT("struck by the monster"));
        } else if(M.Act!=ECrowdAct::Calm) Say(Roll(Id,uint32(Time))<.5f?ECrowdVoice::Shove:ECrowdVoice::Pain,.45f,1.2f);
    }
    LastStumble(M)=H.Stumble;
    if(M.Act==ECrowdAct::Calm) {
        // Panic spreads: a runner, a screamer or a fresh body nearby.
        int Glances=0;   // sight lines are traces: two a look
        // Start somewhere new each look so a blocked pair never hogs it.
        const int Start=int(Frame%FMath::Max(1,Crowd.Num()));
        if(!H.Alarm&&Due) for(int k=0;k<Crowd.Num()&&Glances<2;++k) {
            const int i=(k+Start)%Crowd.Num();
            const auto& Other=Crowd[i];
            if(i==Id||Other.Escaped||!Other.Body) continue;
            const V At=Other.Down&&!Other.Bones.IsEmpty()?Other.Bones[0]->GetComponentLocation():Other.Body->GetComponentLocation();
            if(FMath::Abs(At.Z-P.Z)>200.) continue;
            const double D=V::Dist2D(At,P);
            const bool Fleeing=!Other.Down&&Other.Mind.Act!=ECrowdAct::Calm&&Other.Mind.Act!=ECrowdAct::Notice;
            const bool Body=Other.Down;
            if(!(Fleeing&&D<1100.)&&!(Body&&D<1400.)) continue;
            ++Glances;
            if(Trace(P+Up*54.,At+Up*20.,0,H.Body,Other.Down?Other.Bones[0]:Other.Body).bBlockingHit) continue;
            H.Alarm=.02f;
            H.Danger=Other.Down?At:Other.Danger;
            H.Decision=0.f;
            if(Body) M.Shaken=FMath::Min(1.f,M.Shaken+.35f);
            if(Review) UE_LOG(LogTemp,Display,TEXT("Crowd spread %.2f id %d from %d %s"),Time,Id,i,Body?TEXT("body"):TEXT("panic"));
            break;
        }
        if(!H.Alarm) {Settle();return O;}
        // First sight or sound. A small odd thing earns a long stare.
        Become(ECrowdAct::Notice,SeesHunter?TEXT("saw it"):TEXT("heard or saw panic"));
        M.Patience=Size<=1?.9f+1.3f*Roll(Id,11):Size==2?.45f+.6f*Roll(Id,11):Size==3?.25f+.3f*Roll(Id,11):.12f+.2f*Roll(Id,11);
        if(M.Role!=ECrowdRole::Civilian) M.Patience*=.5f;
    }
    if(M.Act==ECrowdAct::Notice) {
        // Not everyone speaks up at once: the first words come after a beat.
        if(const float Beat=FMath::Min(M.Patience*.8f,.2f+.9f*M.Timbre);M.ActTime>Beat&&M.ActTime-Dt<=Beat) Say(Size<=2?ECrowdVoice::Notice:ECrowdVoice::Scream,Size<=2?.85f:.7f,1.f);
        const bool Rushed=Range<R+230.||(G->Charge>.4f&&Range<R+700.)||(Size>=3&&Range<R*2.+600.);
        if(M.ActTime>=M.Patience||Rushed) Decide(Rushed?TEXT("too close"):TEXT("made up their mind"));
        else {
            O.Steer=true;O.Wish=Toward;O.Speed=0.f;O.Face=true;O.Cower=.12f+.2f*float(Size>=3);
            H.Danger=T;
            Settle();
            return O;
        }
    }
    // Staggered re-evaluation.
    if(Due) {
        if(Size>M.Size&&M.Size) Decide(TEXT("it grew"));
        // A body on the street breaks nerve, once per victim. Look for one
        // every third decision: each glance is a trace through the debris.
        M.Spare3.Z+=1.;
        int Looks=0;
        const int From=int((Frame+Id)%FMath::Max(1,Crowd.Num()));
        if(FMath::Fmod(M.Spare3.Z,3.)<.5) for(int k=0;k<Crowd.Num()&&Looks<2;++k) {
            const int i=(k+From)%Crowd.Num();
            const auto& Other=Crowd[i];
            if(!Other.Down||Other.Bones.IsEmpty()||B.Seen.Contains(Id*64+i)) continue;
            const V At=Other.Bones[0]->GetComponentLocation();
            if(V::DistSquared2D(At,P)>1300.*1300.) continue;
            ++Looks;
            if(Trace(P+Up*54.,At+Up*15.,0,H.Body,Other.Bones[0]).bBlockingHit) continue;
            B.Seen.Add(Id*64+i);
            M.Shaken=FMath::Min(1.f,M.Shaken+.55f);
            if(M.Act==ECrowdAct::Attack&&M.Role==ECrowdRole::Civilian) {
                M.Flags|=FCrowdMind::Broken;
                Become(ECrowdAct::Run,TEXT("saw someone killed"));
                Say(ECrowdVoice::Scream,1.f,2.f);
            } else if(M.Act==ECrowdAct::Attack||M.Act==ECrowdAct::Shoot) {
                if(Temper(Tune,M,Size)!=M.Act&&Temper(Tune,M,Size)!=ECrowdAct::Shoot) Decide(TEXT("saw someone killed"));
            }
            break;
        }
        // The monster turns on an aggressor.
        if(M.Act==ECrowdAct::Attack&&M.Role==ECrowdRole::Civilian&&Range<R+450.&&
           (G->Charge>.3f||G->Swing>0.f)&&(G->Facing|Dir(P-T))>.6&&M.Flavor<.6f) {
            M.Flags|=FCrowdMind::Broken;
            Become(ECrowdAct::Run,TEXT("it turned on them"));
            Say(ECrowdVoice::Scream,1.f,2.f);
        }
        if(M.Act==ECrowdAct::Freeze&&Range<R+170.&&M.ActTime>.7f&&M.Flavor>.5f) {
            Become(ECrowdAct::Run,TEXT("it came too close"));
            Say(ECrowdVoice::Scream,1.f,2.f);
        }
        if(M.Act==ECrowdAct::Freeze&&M.ActTime>7.f+9.f*M.Timbre) Become(ECrowdAct::Run,TEXT("came to their senses"));
        if(M.Act==ECrowdAct::Duck&&Range<R+210.&&M.Flavor>.15f) {
            Become(ECrowdAct::Run,TEXT("bolted from cover"));
            Say(ECrowdVoice::Scream,1.f,2.f);
        }
        if(M.Act==ECrowdAct::Seek&&(M.ActTime>4.5f||Range<R+200.)) Become(ECrowdAct::Duck,TEXT("no time to reach cover"));
        if(M.Act==ECrowdAct::Shoot&&M.Role==ECrowdRole::Police&&Range<R+240.&&Size<=2) Become(ECrowdAct::Attack,TEXT("baton range"));
        if(M.Act==ECrowdAct::Attack&&M.Role==ECrowdRole::Police&&Range>R+700.) Become(ECrowdAct::Shoot,TEXT("out of reach"));
        // Someone already holds the spot. The selfish push them out.
        if(M.Act==ECrowdAct::Seek&&M.Move==ECrowdMove::None&&V::Dist2D(P,M.Goal)<190.) {
            for(int i=0;i<Crowd.Num();++i) {
                auto& Other=Crowd[i];
                if(i==Id||Other.Down||Other.Escaped||!Other.Body||Other.Stumble>0.) continue;
                const V At=Other.Body->GetComponentLocation();
                if(V::Dist2D(At,M.Goal)>85.||Other.Speed>90.f) continue;
                if(M.Has(FCrowdMind::Selfish)) {
                    M.Move=ECrowdMove::Shove;M.MoveTime=0.f;M.Peer=i;Landed(M)=0.f;
                    M.Target=At+Up*30.;
                    M.VoiceCool=0.f;
                    Say(ECrowdVoice::Shove,1.f,1.2f);
                } else if(!FindCover(false)) Become(ECrowdAct::Duck,TEXT("cover taken"));
                break;
            }
        }
        // A selfish runner does not go around someone slower: they push
        // through. Everyone else keeps to the existing shoulder contacts.
        if(M.Act==ECrowdAct::Run&&M.Move==ECrowdMove::None&&M.Has(FCrowdMind::Selfish)&&
           M.MoveCool<=0.f&&H.Speed>160.f&&H.Stumble<=0.) {
            const V Ahead=H.Heading;
            for(int i=0;i<Crowd.Num();++i) {
                auto& Other=Crowd[i];
                if(i==Id||Other.Down||Other.Escaped||!Other.Body||Other.Stumble>0.) continue;
                const V At=Other.Body->GetComponentLocation();
                const V Off=At-P;
                if(FMath::Abs(Off.Z)>60.||Off.SizeSquared2D()>140.*140.||(Dir(Off)|Ahead)<.55||Other.Speed>H.Speed*.75f) continue;
                M.Move=ECrowdMove::Shove;M.MoveTime=0.f;M.Peer=i;Landed(M)=0.f;
                M.Target=At+Up*30.;
                M.VoiceCool=0.f;
                Say(ECrowdVoice::Shove,.7f,1.2f);
                if(Review) UE_LOG(LogTemp,Display,TEXT("Crowd barge %.2f id %d into %d"),Time,Id,i);
                break;
            }
        }
        // Keep a running commentary of fear and orders.
        if(M.ActTime>NextLine(M)) {
            NextLine(M)=M.ActTime+3.f+4.f*Roll(Id,uint32(M.ActTime*3.f));
            switch(M.Act) {
            case ECrowdAct::Duck: Say(Roll(Id,77+int(M.ActTime))<.3f?ECrowdVoice::Scream:ECrowdVoice::Whimper,.9f,2.f);break;
            case ECrowdAct::Freeze: Say(ECrowdVoice::Whimper,.8f,2.f);break;
            case ECrowdAct::Run: if(Range<1500.) Say(ECrowdVoice::Scream,.35f,3.f);break;
            case ECrowdAct::Attack: Say(M.Role==ECrowdRole::Civilian?ECrowdVoice::Taunt:ECrowdVoice::Command,.5f,2.f);break;
            case ECrowdAct::Shoot: Say(ECrowdVoice::Command,.7f,3.f);break;
            default: break;
            }
        }
    }
    // A strike or a shove under way.
    auto Strike=[&]() {
        const float Length=MoveLength(M.Move);
        const float HitAt=MoveContact(M.Move);
        const float Before=M.MoveTime/Length;
        M.MoveTime+=Dt;
        const float Phase=M.MoveTime/Length;
        // Track the target through the windup.
        if(Phase<HitAt&&M.Move!=ECrowdMove::Shove) {
            const double Height=FMath::Min(R,46.)*.7;
            if(M.Move==ECrowdMove::Stamp) M.Target=V(T.X,T.Y,FMath::Max(Ground+8.,T.Z+R*.7));
            else if(M.Move==ECrowdMove::Kick) M.Target=T-Toward*R*.8+V(0,0,Ground+Height-T.Z);
            else M.Target=V(T.X,T.Y,FMath::Clamp(T.Z,Ground+70.,Ground+150.))-Toward*R*.85;
        }
        if(Before<HitAt&&Phase>=HitAt&&!Landed(M)) {
            Landed(M)=1.f;
            if(M.Move==ECrowdMove::Shove) {
                if(Crowd.IsValidIndex(M.Peer)) {
                    auto& Victim=Crowd[M.Peer];
                    const V At=Victim.Body->GetComponentLocation();
                    if(!Victim.Down&&V::Dist2D(At,P)<125.) {
                        Push(Victim,Dir(At-P),At-Dir(At-P)*24.+Up*30.,.85+.3*M.Flavor);
                        ++B.Shoves;
                        if(Review) UE_LOG(LogTemp,Display,TEXT("Crowd shove %.2f id %d pushes %d %s"),Time,Id,M.Peer,
                            M.Act==ECrowdAct::Seek?TEXT("out of cover"):TEXT("while fleeing"));
                        Victim.Mind.VoiceCool=0.f;
                        CrowdVoice(Victim,ECrowdVoice::Pain,.9f);
                        if(Victim.Mind.Act==ECrowdAct::Calm) {
                            Victim.Alarm=FMath::Max(Victim.Alarm,.05f);
                            Victim.Danger=P;
                        } else if(Victim.Mind.Act!=ECrowdAct::Attack&&Victim.Mind.Act!=ECrowdAct::Shoot) {
                            // Shoved out, they run for it.
                            auto& VM=Victim.Mind;
                            if(VM.Cover!=INDEX_NONE) {B.Claims.Remove(VM.Cover);VM.Cover=INDEX_NONE;}
                            VM.Act=ECrowdAct::Run;VM.ActTime=0.f;VM.Move=ECrowdMove::None;
                            Victim.Alarm=FMath::Max(Victim.Alarm,.6f);
                        }
                        if(M.Cover!=INDEX_NONE) B.Claims.Add(M.Cover,Id);
                    }
                }
            } else {
                ++B.Blows;
                // Leg or arm reach from the hip or shoulder, beyond the surface.
                const double Reach=M.Move==ECrowdMove::Kick||M.Move==ECrowdMove::Stamp?125.:M.Move==ECrowdMove::Baton?140.:110.;
                const bool Foot=M.Move==ECrowdMove::Kick||M.Move==ECrowdMove::Stamp;
                const V Joint=P+Up*(Foot?0.:48.);
                // The hip or shoulder must actually reach the body.
                // A window or a parked car takes the blow first.
                const V End=Joint+(M.Target-Joint).GetClampedToMaxSize(Reach);
                const auto Hit=Trace(Joint,End,5.f,H.Body);
                if(Hit.bBlockingHit&&(Hit.GetComponent()==G->Body||Hit.GetComponent()==G->Hide)) {
                    ++B.Hits;
                    const V Along=M.Move==ECrowdMove::Stamp?-Up:(Toward+Up*(M.Move==ECrowdMove::Kick?.45:.1)).GetSafeNormal();
                    const double Light=FMath::Min(1.,20./FMath::Max(1.f,G->PhysicalMass()));
                    const double Shove=M.Move==ECrowdMove::Kick?290.:M.Move==ECrowdMove::Stamp?180.:M.Move==ECrowdMove::Baton?160.:120.;
                    const V Change=Along*Shove*Light;
                    if(G->Body->IsSimulatingPhysics()) G->Body->AddImpulse(Change,NAME_None,true);
                    const V At=Hit.ImpactPoint;
                    Sound(Roll(Id,uint32(Time*10.f))<.5f?TEXT("slap1"):TEXT("slap2"),At,M.Move==ECrowdMove::Kick||M.Move==ECrowdMove::Baton?.75f:.55f);
                    // Only the first blow in a beat can open the flesh.
                    if(Time-B.LastHumanWound>.75f&&Tune.HumanStrike>0.f) {
                        B.LastHumanWound=Time;
                        Hurt(*G,Tune.HumanStrike*(M.Move==ECrowdMove::Stamp?1.4f:M.Move==ECrowdMove::Baton?1.6f:1.f),Change,At,true);
                    }
                    if(Review) UE_LOG(LogTemp,Display,TEXT("Crowd blow %.2f id %d %s lands on %.0f kg at range %.0f"),
                        Time,Id,M.Move==ECrowdMove::Kick?TEXT("kick"):M.Move==ECrowdMove::Stamp?TEXT("stamp"):M.Move==ECrowdMove::Baton?TEXT("baton"):TEXT("punch"),G->Mass,Range);
                } else if(Review) UE_LOG(LogTemp,Display,TEXT("Crowd blow %.2f id %d misses at range %.0f"),Time,Id,Range);
            }
        }
        if(M.MoveTime>=Length) {
            M.Move=ECrowdMove::None;M.MoveTime=-1.f;
            M.MoveCool=.35f+.8f*Roll(Id,uint32(Time*7.f));
        }
    };
    // A barge: carry on at a jog through the person ahead.
    if(M.Move==ECrowdMove::Shove&&M.Act==ECrowdAct::Run) {
        O.Steer=true;O.Wish=Dir(M.Target-P);O.Speed=230.f;O.Cower=0.f;
        Strike();
        Settle();
        return O;
    }
    switch(M.Act) {
    case ECrowdAct::Attack: {
        O.Steer=true;O.Cower=0.f;
        H.Danger=T;
        const double StopAt=R+(Size<=1?70.:80.);
        if(Review&&int(M.ActTime)!=int(M.ActTime-Dt)) UE_LOG(LogTemp,Display,TEXT("Crowd closing %.2f id %d range %.0f radius %.0f facing %.2f speed %.0f move %d"),
            Time,Id,Range,R,H.Heading|Toward,H.Speed,int(M.Move));
        if(M.Move!=ECrowdMove::None) {
            O.Wish=Toward;O.Speed=0.f;O.Face=true;
            Strike();
        } else if(Range>StopAt+30.) {
            O.Wish=Toward;
            const bool Officer=M.Role!=ECrowdRole::Civilian;
            O.Speed=(Officer?360.f:Range>450.?290.f:150.f)*Tune.FleeSpeed;
        } else {
            // A standing walker only turns by stepping: shuffle round to it.
            O.Wish=Toward;O.Speed=(H.Heading|Toward)<.7?85.f:0.f;O.Face=true;
            // Square up before swinging.
            if(M.MoveCool<=0.f&&(H.Heading|Toward)>.5) {
                const float Pick=Roll(Id,uint32(B.Blows+Time*3.f));
                M.Move=M.Role!=ECrowdRole::Civilian?ECrowdMove::Baton:
                    Size<=1?(Pick<.55f||R>40.?ECrowdMove::Kick:ECrowdMove::Stamp):
                    (Pick<.4f?ECrowdMove::Kick:ECrowdMove::Punch);
                M.Side=Roll(Id,uint32(B.Blows))<.7f?1:0;
                M.MoveTime=0.f;Landed(M)=0.f;
                if(Roll(Id,uint32(B.Blows*3))<.35f) Say(M.Role==ECrowdRole::Civilian?ECrowdVoice::Taunt:ECrowdVoice::Command,1.f,1.6f);
                Strike();
            }
        }
        break;
    }
    case ECrowdAct::Shoot: {
        O.Steer=true;O.Cower=0.f;
        H.Danger=T;
        const bool Soldier=M.Role==ECrowdRole::Military;
        const double Near=R+350.,Far=R+(Soldier?2600.:1600.);
        if(Range>Far) {
            M.Move=ECrowdMove::None;
            O.Wish=Toward;O.Speed=400.f*Tune.FleeSpeed;
        } else if(Soldier&&Range<Near) {
            // Too close for a rifle: fall back to range, then turn and fire.
            M.Move=ECrowdMove::None;
            O.Wish=-Toward;O.Speed=330.f;
        } else {
            O.Wish=Toward;O.Speed=(H.Heading|Toward)<.8?80.f:0.f;O.Face=true;
            M.Move=ECrowdMove::Aim;
        }
        if(M.Move==ECrowdMove::Aim&&M.Aim>.85f&&ShotClock(M)<=0.f&&(H.Heading|Toward)>.85) {
            // Police fire single aimed shots, soldiers short bursts.
            FClock Fire{B.FireSeconds};
            ++M.Shots;
            ShotClock(M)=Soldier?(M.Shots%3?.16f:1.1f+.5f*Roll(Id,M.Shots)):.75f+.7f*Roll(Id,M.Shots);
            ++B.Shots;
            const V Muzzle=P+Up*52.+Toward*48.+(Up^Toward)*(M.Side?12.:-12.);
            const double Spread=R*.35+Range*(Soldier?.012:.02);
            const V Aimed=T+Up*R*.2+V(Roll(Id,M.Shots*3)-.5f,Roll(Id,M.Shots*3+1)-.5f,Roll(Id,M.Shots*3+2)-.5f)*2.*Spread;
            const V Ray=(Aimed-Muzzle).GetSafeNormal();
            const auto Hit=Trace(Muzzle,Muzzle+Ray*(Range+R*2.+200.),0,H.Body);
            // The report.
            if(World->GetAudioDeviceRaw()&&V::DistSquared(Muzzle,Camera)<6000.*6000.) {
                const uint32 Key=(1u<<24)|(Soldier?2u:0u)|uint32(M.Shots%3)<<4;
                TArray<int16>* Pcm=B.Bank.Find(Key);
                if(!Pcm) {Pcm=&B.Bank.Add(Key);CrowdSpeech::Report(*Pcm,Soldier,M.Shots%3);}
                auto* Wave=NewObject<USoundWaveProcedural>();
                Wave->SetSampleRate(CrowdSpeech::Rate);
                Wave->NumChannels=1;
                Wave->Duration=float(Pcm->Num())/CrowdSpeech::Rate;
                Wave->QueueAudio(reinterpret_cast<const uint8*>(Pcm->GetData()),Pcm->Num()*sizeof(int16));
                UGameplayStatics::PlaySoundAtLocation(World,Wave,Muzzle,Soldier?1.f:.85f,1.f,0.f,Acoustics());
            }
            const bool Struck=Hit.bBlockingHit&&(Hit.GetComponent()==G->Body||Hit.GetComponent()==G->Hide);
            if(Struck) {
                ++B.Hits;
                // A bullet goes in: a small, bleeding hole and little push.
                Splatter(Hit.ImpactPoint,Ray*420.);
                if(Tune.Gunshot>0.f) {
                    const float Load=Soldier?1.25f:1.f;
                    // Tuning is in kg m/s. Chaos uses kg cm/s.
                    const V Change=Ray*(100.*Tune.ShotMomentum*Load/FMath::Max(1.f,G->PhysicalMass()));
                    if(G->Body->IsSimulatingPhysics()) G->Body->AddImpulse(Change,NAME_None,true);
                    Hurt(*G,Tune.Gunshot*Load,Change,Hit.ImpactPoint,true);
                }
            } else if(Hit.bBlockingHit) Sound(TEXT("metal2"),Hit.ImpactPoint,.35f);
            if(Review) UE_LOG(LogTemp,Display,TEXT("Crowd shot %.2f id %d %s %s at range %.0f"),
                Time,Id,RoleName(M.Role),Struck?TEXT("hits"):TEXT("misses"),Range);
        }
        break;
    }
    case ECrowdAct::Seek:
        if(M.Move==ECrowdMove::Shove) {
            O.Steer=true;O.Wish=Dir(M.Target-P);O.Speed=0.f;O.Cower=0.f;
            Strike();
            break;
        }
        O.Steer=true;O.Cower=-1.f;
        O.Wish=Dir(M.Goal-P);
        O.Speed=FMath::Min(430.f,float(V::Dist2D(P,M.Goal))*3.f+60.f)*Tune.FleeSpeed;
        if(V::Dist2D(P,M.Goal)<60.) {
            Become(ECrowdAct::Duck,TEXT("reached cover"));
            Say(ECrowdVoice::Whimper,.7f,1.5f);
        }
        break;
    case ECrowdAct::Duck:
        O.Steer=true;O.Wish=Toward;O.Speed=0.f;O.Face=true;O.Cower=1.f;
        H.Danger=T;
        break;
    case ECrowdAct::Freeze:
        O.Steer=true;O.Wish=Toward;O.Speed=0.f;O.Face=true;O.Cower=.32f;
        H.Danger=T;
        break;
    default:
        break;
    }
    Settle();
    return O;
}

// Pose layers. All values are in body heights in the walker's model space,
// X forward, Y to the right, Z up.
FVector CrowdShift(const FPedestrian& H,double Time)
{
    const auto& M=H.Mind;
    if(M.Crouch<=0.f&&M.Tremble<=0.f) return FVector::ZeroVector;
    const double Phase=M.Timbre*37.;
    // Sit back over the heels as the hips drop.
    V Shift(-.42*M.Crouch,0.,-M.Crouch);
    // A fear tremor: fast, small and uneven.
    const double Shake=M.Tremble*(.0035+.002*M.Timbre);
    Shift+=V(FMath::Sin(Time*51.+Phase)*.6,FMath::Sin(Time*43.7+Phase*1.7),FMath::Sin(Time*58.3+Phase*.6)*.4)*Shake;
    return Shift;
}

double CrowdPitch(const FPedestrian& H)
{
    const auto& M=H.Mind;
    double Pitch=2.2*M.Crouch-.05*M.Tremble*(1.-M.Crouch*5.);
    if(M.Move==ECrowdMove::Punch||M.Move==ECrowdMove::Baton) {
        const double T=M.MoveTime/MoveLength(M.Move);
        Pitch+=.16*FMath::Sin(PI*FMath::Clamp((T-.3)/.5,0.,1.));
    }
    if(M.Move==ECrowdMove::Kick) Pitch-=.1*FMath::Sin(PI*FMath::Clamp(M.MoveTime/MoveLength(M.Move),0.f,1.f));
    if(M.Move==ECrowdMove::Shove) Pitch+=.14*FMath::Sin(PI*FMath::Clamp(M.MoveTime/MoveLength(M.Move)*1.4f,0.f,1.f));
    return Pitch;
}

void CrowdLeg(const FPedestrian& H,int Side,const FTransform& Frame,FVector& Target)
{
    const auto& M=H.Mind;
    if(M.MoveTime<0.f||M.Side!=Side||(M.Move!=ECrowdMove::Kick&&M.Move!=ECrowdMove::Stamp)) return;
    const double T=M.MoveTime/MoveLength(M.Move);
    const V Rest=Target;
    const V Hip=V(0.,Side?.06:-.06,.48);
    V Aim=Frame.InverseTransformPosition(M.Target);
    // Keep the strike inside the leg's reach and in front of the body.
    Aim.X=FMath::Max(Aim.X,.08);
    Aim.Y=FMath::Clamp(Aim.Y,-.16,.16);
    const V Reach=Aim-Hip;
    if(Reach.Size()>.44) Aim=Hip+Reach.GetSafeNormal()*.44;
    V Foot=Rest;
    if(M.Move==ECrowdMove::Kick) {
        const V Back=Rest+V(-.13,0.,.11);
        if(T<.4) Foot=FMath::Lerp(Rest,Back,Ease(T/.4));
        else if(T<.52) Foot=FMath::Lerp(Back,Aim,Ease((T-.4)/.12));
        else if(T<.68) Foot=FMath::Lerp(Aim,Aim+V(-.05,0.,.03),Ease((T-.52)/.16));
        else Foot=FMath::Lerp(Aim+V(-.05,0.,.03),Rest,Ease((T-.68)/.32));
    } else {
        const V Over=V(Aim.X,Aim.Y,FMath::Max(Aim.Z,Rest.Z)+.2);
        if(T<.45) Foot=FMath::Lerp(Rest,Over,Ease(T/.45));
        else if(T<.6) Foot=FMath::Lerp(Over,Aim+V(0.,0.,.01),FMath::Square((T-.45)/.15));
        else if(T<.78) Foot=Aim+V(0.,0.,.01);
        else Foot=FMath::Lerp(Aim+V(0.,0.,.01),Rest,Ease((T-.78)/.22));
    }
    Target=Foot;
}

void CrowdArm(const FPedestrian& H,int Side,const FTransform& Frame,FVector Shoulder,FVector& Lift,FVector& Reach)
{
    const auto& M=H.Mind;
    const double S=Side?1.:-1.;
    auto Blend=[&](V NewLift,V NewReach,double W) {
        if(W<=0.) return;
        W=FMath::Min(1.,W);
        Lift=FMath::Lerp(Lift,NewLift.GetSafeNormal(),W).GetSafeNormal(1.e-6,Lift);
        Reach=FMath::Lerp(Reach,NewReach.GetSafeNormal(),W).GetSafeNormal(1.e-6,Reach);
    };
    // Hands clasped over the head while ducking.
    if(M.Crouch>.02f&&M.Act==ECrowdAct::Duck)
        Blend(V(.22,S*.55,.8),V(.3,-S*.8,.35),M.Crouch/.12);
    // Frozen: one hand at the mouth, the other clutching the chest.
    if(M.Tremble>.05f&&M.Act==ECrowdAct::Freeze) {
        const bool Mouth=(Side==1)==(M.Timbre>.5f);
        if(Mouth) Blend(V(.3,S*.22,-.92),V(.42,-S*.38,.82),.9*M.Tremble);
        else Blend(V(.22,S*.18,-.96),V(.7,-S*.55,.45),.8*M.Tremble);
    }
    // Weapon raised in both hands toward the target.
    if(M.Aim>.02f) {
        V Toward=Frame.InverseTransformPosition(M.Target.IsZero()?Frame.GetLocation():M.Target);
        if(H.Mind.Act==ECrowdAct::Shoot) {
            const V Danger=Frame.InverseTransformPosition(H.Danger+FVector::UpVector*20.);
            Toward=Danger;
        }
        const V Line=(Toward-Shoulder).GetSafeNormal(1.e-6,V::ForwardVector);
        const V Grip=(Line-V(0.,S*.18,0.)).GetSafeNormal();
        Blend(Grip,Line-V(0.,S*.22,0.),M.Aim);
    }
    if(M.MoveTime<0.f) return;
    const double T=M.MoveTime/MoveLength(M.Move);
    const bool Lead=M.Side==Side;
    auto Hump=[](double X,double A,double B,double C,double D) {
        return Ease((X-A)/(B-A))*(1.-Ease((X-C)/(D-C)));
    };
    switch(M.Move) {
    case ECrowdMove::Punch: {
        const V Line=(Frame.InverseTransformPosition(M.Target)-Shoulder).GetSafeNormal(1.e-6,V::ForwardVector);
        if(Lead) {
            Blend(V(-.3,S*.45,-.84),V(.55,-S*.05,.83),Hump(T,0.,.3,.42,.5));   // cocked by the ear
            Blend(Line,Line,Hump(T,.38,.48,.6,.85));                            // thrown
        } else Blend(V(.3,S*.35,-.88),V(.5,-S*.35,.8),Hump(T,0.,.2,.75,1.));     // guard up
        break;
    }
    case ECrowdMove::Baton: {
        const V Line=(Frame.InverseTransformPosition(M.Target)-Shoulder).GetSafeNormal(1.e-6,V::ForwardVector);
        if(Lead) {
            Blend(V(.1,S*.35,.93),V(-.45,S*.1,.89),Hump(T,0.,.35,.42,.52));   // raised behind the head
            Blend(Line+V(0,0,.25),Line-V(0,0,.35),Hump(T,.45,.55,.65,.9));     // brought down
        } else Blend(V(.35,S*.3,-.88),V(.6,-S*.2,.75),Hump(T,0.,.2,.8,1.));
        break;
    }
    case ECrowdMove::Shove: {
        const V Line=(Frame.InverseTransformPosition(M.Target)-Shoulder).GetSafeNormal(1.e-6,V::ForwardVector);
        Blend(V(.25,S*.3,-.92),V(.9,-S*.1,.3),Hump(T,0.,.18,.25,.32));         // elbows in, palms up
        Blend(Line-V(0,S*.1,0),Line-V(0,S*.15,0),Hump(T,.28,.38,.55,.8));     // both arms out
        break;
    }
    case ECrowdMove::Kick:
    case ECrowdMove::Stamp:
        // Arms out for balance, opposite arm forward.
        Blend(V(.1,S*.8,-.6),V(Lead?-.3:.5,S*.5,.2),Hump(T,0.,.3,.7,1.)*.7);
        break;
    default:
        break;
    }
}

void FStreet::SaveCrowd(FArchive& Ar)
{
    if(!Brain||!Tune.CrowdBrains) return;
    TArray<int32> Kept;
    for(int32 i=0;i<Crowd.Num();++i) {
        const auto& M=Crowd[i].Mind;
        if(M.Act!=ECrowdAct::Calm||M.Role==ECrowdRole::Military||M.Shaken>0.f||M.Has(FCrowdMind::Broken)) Kept.Add(i);
    }
    if(Kept.IsEmpty()&&!Brain->Reinforced) return;
    uint32 Tag=CrowdV1;
    int32 Reinforced=Brain->Reinforced,Count=Kept.Num();
    Ar<<Tag<<Reinforced<<Count;
    for(int32 i:Kept) {
        auto& M=Crowd[i].Mind;
        uint8 Role=uint8(M.Role),Act=uint8(M.Act),Size=M.Size,Flags=M.Flags;
        Ar<<i<<Role<<Act<<Size<<Flags<<M.Shaken;
    }
}

bool FStreet::LoadCrowd(FArchive& Ar,int64 PayloadEnd)
{
    if(!Brain) Brain=MakeShared<FCrowdBrain>();
    int32 Reinforced=0,Count=0;
    Ar<<Reinforced<<Count;
    if(Ar.IsError()||Reinforced<0||Reinforced>64||Count<0||Count>Crowd.Num()) return false;
    for(int32 k=0;k<Count;++k) {
        int32 i=INDEX_NONE;
        uint8 Role=0,Act=0,Size=0,Flags=0;
        float Shaken=0.f;
        Ar<<i<<Role<<Act<<Size<<Flags<<Shaken;
        if(Ar.IsError()||Ar.Tell()>PayloadEnd||!Crowd.IsValidIndex(i)||Role>uint8(ECrowdRole::Military)||
           Act>=uint8(ECrowdAct::Count)||Size>4||!FMath::IsFinite(Shaken)||Shaken<0.f||Shaken>1.f) return false;
        auto& H=Crowd[i];
        auto& M=H.Mind;
        M.Role=ECrowdRole(Role);
        // A person saved mid-strike or mid-shove resumes from a clean act.
        M.Act=ECrowdAct(Act)==ECrowdAct::Seek?ECrowdAct::Run:ECrowdAct(Act);
        M.Size=Size;M.Flags=Flags|FCrowdMind::Seeded;M.Shaken=Shaken;
        M.Move=ECrowdMove::None;M.MoveTime=-1.f;M.ActTime=0.f;
        if(M.Role!=ECrowdRole::Civilian&&H.Model) H.Model->SetCustomPrimitiveDataVector4(0,Uniform(H,M.Role));
    }
    Brain->Reinforced=Reinforced;
    return true;
}

// Regression control: the seeded rolls reproduce the tuned shares at
// every size, fighters only ever fall away as the monster grows, and the
// voice and gunfire synthesis produce finite, audible, unclipped sound.
bool FStreet::CheckCrowd()
{
    constexpr int Samples=20000;
    bool Pass=true;
    int Acts[5][int(ECrowdAct::Count)]{};
    int Police[int(ECrowdAct::Count)]{};
    bool Nested=true;
    for(int i=0;i<Samples;++i) {
        FCrowdMind M;
        M.Nerve=NerveOf(i);M.Flavor=FlavorOf(i);
        ECrowdAct Last=ECrowdAct::Attack;
        for(uint8 Size=1;Size<=4;++Size) {
            const ECrowdAct Act=Temper(Tune,M,Size);
            ++Acts[Size][int(Act)];
            if(Act==ECrowdAct::Attack&&Last!=ECrowdAct::Attack) Nested=false;
            Last=Act;
        }
        M.Role=ECrowdRole::Police;
        ++Police[int(Temper(Tune,M,2))];
    }
    auto Share=[&](int Count){return float(Count)/Samples;};
    const float Bold[5]={0.f,Tune.BoldSmall,Tune.BoldFormed,Tune.BoldLarge,Tune.BoldColossus};
    for(int Size=1;Size<=4;++Size) {
        const float Fighters=Share(Acts[Size][int(ECrowdAct::Attack)]);
        const float Duck=Share(Acts[Size][int(ECrowdAct::Duck)]);
        const float Freeze=Share(Acts[Size][int(ECrowdAct::Freeze)]);
        const float Runners=Share(Acts[Size][int(ECrowdAct::Run)]);
        UE_LOG(LogTemp,Display,TEXT("Crowd check size %d attack %.4f duck %.4f freeze %.4f run %.4f"),Size,Fighters,Duck,Freeze,Runners);
        Pass&=FMath::Abs(Fighters-Bold[Size])<.01f;
        Pass&=FMath::Abs(Duck-(1.f-Bold[Size])*Tune.DuckShare)<.015f;
        Pass&=FMath::Abs(Freeze-(1.f-Bold[Size])*Tune.FreezeShare)<.015f;
    }
    const float Fight=Share(Police[int(ECrowdAct::Shoot)]),Still=Share(Police[int(ECrowdAct::Freeze)]);
    UE_LOG(LogTemp,Display,TEXT("Crowd check police fight %.4f freeze %.4f run %.4f nested %d"),Fight,Still,Share(Police[int(ECrowdAct::Run)]),int(Nested));
    Pass&=Nested&&FMath::Abs(Fight-Tune.PoliceBold)<.015f&&FMath::Abs(Still-Tune.PoliceFreeze)<.015f;
    for(int e=0;e<int(ECrowdVoice::Count);++e) for(int High=0;High<2;++High) {
        TArray<int16> Pcm;
        CrowdSpeech::Speak(Pcm,ECrowdVoice(e),.37f,High!=0,e);
        int Peak=0;
        for(int16 X:Pcm) Peak=FMath::Max(Peak,FMath::Abs(int(X)));
        const float Seconds=float(Pcm.Num())/CrowdSpeech::Rate;
        Pass&=Peak>8000&&Peak<32767&&Seconds>.2f&&Seconds<4.f;
        if(High) UE_LOG(LogTemp,Display,TEXT("Crowd check voice %d %.2f s peak %d"),e,Seconds,Peak);
    }
    TArray<int16> Shot;
    CrowdSpeech::Report(Shot,true,0);
    int Peak=0;
    for(int16 X:Shot) Peak=FMath::Max(Peak,FMath::Abs(int(X)));
    Pass&=Peak>8000;
    UE_LOG(LogTemp,Display,TEXT("Crowd check %s"),Pass?TEXT("passed"):TEXT("FAILED"));
    return Pass;
}

// Test route for the crowd takes: walk the gameplay camera's creature into
// the people on the street, one target at a time, and log what they do.
void FStreet::CrowdRoute(FInputFrame& I,float Dt)
{
    if(!Brain) Brain=MakeShared<FCrowdBrain>();
    auto& B=*Brain;
    const V P=Player.Pos();
    const bool Giant=Player.Mass>=5000.f;
    // Keep a target for a few seconds so the camera does not hunt.
    const bool Valid=Crowd.IsValidIndex(B.Target)&&!Crowd[B.Target].Down&&!Crowd[B.Target].Escaped;
    if(!Valid||Time-B.TargetSince>(Giant?4.f:3.2f)) {
        double Best=DBL_MAX;
        int Pick=INDEX_NONE;
        for(int i=0;i<Crowd.Num();++i) {
            const auto& H=Crowd[i];
            if(H.Down||H.Escaped||!H.Body) continue;
            // Move on from the last target unless they are fighting.
            if(Valid&&i==B.Target&&H.Mind.Act!=ECrowdAct::Attack) continue;
            const V At=H.Body->GetComponentLocation();
            const double D=V::Dist2D(At,P);
            // Nobody is out of reach: an empty street sends it after the nearest crowd.
            if(D>20000.) continue;
            // Prefer people ahead of the current view over those behind.
            const double Ahead=(Dir(At-P)|Dir(View.Vector()));
            // Face whoever comes to fight, so the take shows the blows.
            const bool Fighter=H.Mind.Act==ECrowdAct::Attack;
            const double Score=D*(1.4-.5*Ahead)*(Fighter?.3:1.);
            if(Score<Best) {Best=Score;Pick=i;}
        }
        B.TargetSince=Time;
        B.Target=Pick;
    }
    V Aim=P+V(1,0,0)*800.;
    if(Crowd.IsValidIndex(B.Target)) Aim=Crowd[B.Target].Body->GetComponentLocation();
    // Stop short of an aggressor to let them come; strike when close.
    const double Gap=V::Dist2D(Aim,P)-Player.Radius();
    const bool Fighter=Crowd.IsValidIndex(B.Target)&&Crowd[B.Target].Mind.Act==ECrowdAct::Attack;
    if(Time>.5f) I.Move=(Gap>(Fighter?380.:120.)||Giant)?Dir(Aim-P)*(Giant?.8:.72):V::ZeroVector;
    // Start the small walk down the west lane. Face the people
    // spilling into the road before following the nearest aggressor.
    if(Player.Mass<=20.f&&Time<7.f) {
        Aim=V(-2600.,-525.,0.);
        const V Lane=V(-1980.,-240.,0.)-P;
        I.Move=Time>.5f?(Flat(Lane)/240.).GetClampedToMaxSize(.92):V::ZeroVector;
    }
    View.Yaw=FMath::FixedTurn(View.Yaw,Dir(Aim-P).Rotation().Yaw,Dt*(Giant?28.:55.));
    View.Pitch=FMath::FInterpTo(View.Pitch,Giant?-14.:-9.,double(Dt),2.);
    Player.Facing=Dir(View.Vector());
    if(Frame%24==0) {
        int Alarmed=0,Running=0,Stopped=0,Hiding=0,Down=0,Near=0;
        int Acts[int(ECrowdAct::Count)]{};
        for(const auto& H:Crowd) {
            if(H.Escaped) continue;
            if(H.Down) {++Down;continue;}
            if(!H.Body||V::Dist2D(H.Body->GetComponentLocation(),P)>3000.) continue;
            ++Near;
            Alarmed+=H.Alarm>0.f;
            Running+=H.Alarm>0.f&&H.Speed>180.f;
            Stopped+=H.Alarm>0.f&&H.Speed<40.f&&!H.Hiding;
            Hiding+=H.Hiding;
            ++Acts[int(H.Mind.Act)];
        }
        UE_LOG(LogTemp,Display,TEXT("Crowd tally %.2f mass %.0f near %d alarmed %d running %d stopped %d hiding %d down %d | calm %d notice %d run %d duck %d freeze %d attack %d shoot %d seek %d target %d at %s"),
            Time,Player.Mass,Near,Alarmed,Running,Stopped,Hiding,Down,Acts[0],Acts[1],Acts[2],Acts[3],Acts[4],Acts[5],Acts[6],Acts[7],
            B.Target,*P.ToCompactString());
    }
    if(Frame+1==ReviewEnd()) {
        for(int Size=1;Size<=4;++Size) {
            const auto& D=B.Decided[Size];
            int Sum=0;
            for(int k=0;k<int(ECrowdAct::Count);++k) Sum+=D[k];
            if(Sum) UE_LOG(LogTemp,Display,TEXT("Crowd summary size %d decided %d: attack %d shoot %d duck %d freeze %d run %d"),
                Size,Sum,D[int(ECrowdAct::Attack)],D[int(ECrowdAct::Shoot)],D[int(ECrowdAct::Duck)],D[int(ECrowdAct::Freeze)],D[int(ECrowdAct::Run)]);
        }
        UE_LOG(LogTemp,Display,TEXT("Crowd summary people %.3f ms per frame, brains %d, of which thinking %.3f ms, firing %.3f ms"),Cost.Crowd*1000./FMath::Max(1,Frame),int(Tune.CrowdBrains),B.ThinkSeconds*1000./FMath::Max(1,Frame),B.FireSeconds*1000./FMath::Max(1,Frame));
        UE_LOG(LogTemp,Display,TEXT("Crowd summary blows %d shots %d hits %d shoves %d broke %d soldiers %d voices %d dropped %d"),
            B.Blows,B.Shots,B.Hits,B.Shoves,B.Breaks,B.Reinforced,
            B.Spoken[0]+B.Spoken[1]+B.Spoken[2]+B.Spoken[3]+B.Spoken[4]+B.Spoken[5]+B.Spoken[6],B.Dropped);
    }
}
