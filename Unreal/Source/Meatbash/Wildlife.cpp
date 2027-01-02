#include "Simulation.h"
#include "Fauna.h"

namespace
{
constexpr int Bones=11;
struct FQuarry {
    const TCHAR* Name;
    float Length,Height,Yield,Pace;
    const TCHAR* Lesson;
};
const FQuarry Types[]={
    {TEXT("rat"),34,19,9,287,TEXT("WASD    /    PURSUE THE RAT")},
    {TEXT("cat"),49,42,19,509,TEXT("CHARGE J    /    AIM ACROSS ITS PATH")},
    {TEXT("dog"),87,86,34,634,TEXT("TAP K AS THE DOG LUNGES")}
};

int Species(const FString& Name)
{
    for(int i=0;i<3;i++) if(Name==Types[i].Name) return i;
    return INDEX_NONE;
}

// Bind-space pivots keep the trunk, paws and head on the same scan.
void Bound(Skin* Skinning,const FScan& D,double Phase,double Pace,double Alarm,double Crouch)
{
    FTransform Pose[Bones];
    auto Turn=[&](int Joint,V Axis,double Angle,V Pivot,V Offset=V::ZeroVector) {
        FQuat Q(Axis,Angle);
        Pose[Joint]=FTransform(Q,Pivot-Q.RotateVector(Pivot)+Offset);
    };
    double S=FMath::Sin(Phase*2);
    Turn(0,V::RightVector,.051*S*Pace,V(0,0,.49),Up*(.079*S*Pace-Crouch*.18));
    for(int i=0;i<4;i++) {
        const double Local=Phase+(i==0||i==3?0:PI);
        const double Push=FMath::Cos(Local)*Pace;
        const double Lift=FMath::Max(0.,FMath::Sin(Local))*Pace;
        const V Hip(i<2?.26:-.26,i%2?-.11:.11,.49);
        Turn(1+i*2,V::RightVector,Push*.73,Hip,Up*(.049*S*Pace-.13*Crouch));
        Turn(2+i*2,V::RightVector,Push*.51-Lift*.7,Hip-Up*.25,
            V(-Push*.21,0,Lift*.161));
    }
    Turn(9,Up,.17*FMath::Sin(Phase*.5)+.28*Alarm,V(.3,0,.61),Up*(.07*Alarm-.23*Crouch));
    Turn(10,Up,.4*FMath::Sin(Phase+.41),V(-.36,0,.46),Up*(.082*S-.11*Crouch));
    TArray<V> P,N;
    P.SetNumUninitialized(D.P.Num());N.SetNumUninitialized(D.P.Num());
    for(int i=0;i<D.P.Num();i++) {
        auto J=D.Bones[i],W=D.Weights[i];
        V At=V::ZeroVector,Normal=V::ZeroVector;
        auto SkinPoint=[&](uint8 Id,uint8 Weight) {
            if(!Weight) return;
            At+=Pose[Id].TransformPosition(D.P[i])*Weight;
            Normal+=Pose[Id].TransformVectorNoScale(D.N[i])*Weight;
        };
        SkinPoint(J.R,W.R);SkinPoint(J.G,W.G);SkinPoint(J.B,W.B);SkinPoint(J.A,W.A);
        P[i]=At/255.; N[i]=Normal.GetSafeNormal();
    }
    Skinning->UpdateMeshSection(0,P,N,D.UV,D.Grain,{},{},{},D.Tangents);
}
}

void FStreet::NextAnimal(const FString& Last)
{
    int Id=Last==TEXT("bird")?0:Species(Last)+1;
    if(Last!=TEXT("bird")&&Id==0) return;
    // A street animal eaten off the pavement is not a lesson.
    if(Last!=TEXT("bird")&&Fauna&&Fauna->Swallowed()) return;
    static_assert(UE_ARRAY_COUNT(Types)==LessonCount);
    if(Id==LessonCount) {
        PendingLesson=0;
        if(PlaySlot||FormsRun) Announce(TEXT("1  BOULDER       2  MAW       3  STRIDER"));
        else if(!Invasion.Learned(FInvasion::Intake)) Announce(TEXT("TAB  TRACK     /     TAKE SAFFRON'S CORE TO CHANGE FORM"));
        else if(!Invasion.Linings()) Announce(TEXT("TAKE ANOTHER CORE TO CHANGE FORM"));
        else Announce(TEXT("AT A LANDING SITE     /     1  BOULDER     2  MAW     3  STRIDER"));
        return;
    }
    PlaceLesson(Id);
}

void FStreet::PlaceLesson(int Id)
{
    const auto& Data=Types[Id];
    FPart Animal;
    Animal.Kind=FPart::Prey;
    Animal.Size=V(Data.Length,.52*Data.Height,Data.Height);
    Animal.Finish=Data.Name;
    Animal.Food=Data.Yield;
    V Towards=Player.Facing;
    V Base=Player.Pos();
    // Search out into the street. Tight alleys can still provide
    // a nearer path around the player when no long sightline exists.
    const double Distance=(262.+Id*88.)*Tune.HuntDistance;
    // Keep an unalerted rival out of the approach to the next
    // lesson if an equally visible route exists. Once the rival
    // has joined the fight it remains an active threat.
    V Fallback=V::ZeroVector;
    V FallbackHeading=V::ZeroVector;
    const bool SafeApproach=!Rival.Engaged&&Rival.Body&&Rival.Mass>0.;
    auto AnimalTurn=[Id](V D) {return (Id==2?-D:D).Rotation();};
    auto Spawn=[&](V D) {
        Animal.Angle=AnimalTurn(D);
        Add(Animal);
        PendingLesson=0;
        Announce(Data.Lesson);
        UE_LOG(LogTemp,Display,TEXT("Hunt lesson %s"),Data.Name);
        Dirty=true;
    };
    for(double Span=Distance;Span>=141.;Span*=.64)
    for(double Angle:{0.,-37.,37.,-88.,88.,180.}) {
        V D=Towards.RotateAngleAxis(Angle,Up);
        V At=Base+D*Span+Up*120;
        auto Floor=Trace(At,At-Up*486,0,Player.Body);
        if(!Floor.bBlockingHit||Floor.ImpactNormal.Z<.8) continue;
        Animal.Center=Floor.ImpactPoint+Up*(Data.Height*.5+2.);
        if(Trace(Base,Animal.Center,3,Player.Body).bBlockingHit) continue;
        // FitAnimal gives live prey this entire oriented box. Sight
        // to the centre can still leave the muzzle inside a wall.
        if(World->OverlapBlockingTestByChannel(Animal.Center,AnimalTurn(D).Quaternion(),
            ECC_Visibility,FCollisionShape::MakeBox(Animal.Size*.5))) continue;
        if(SafeApproach&&FMath::PointDistToSegment(Rival.Pos(),Base,Animal.Center)<Tune.NoticeRange+Data.Length*2.) {
            if(FallbackHeading.IsZero()) {Fallback=Animal.Center;FallbackHeading=D;}
            continue;
        }
        Spawn(D);
        return;
    }
    if(!FallbackHeading.IsZero()) {Animal.Center=Fallback;Spawn(FallbackHeading);}
    else {
        // A bite can finish in a closed room or above the floor cast.
        // Keep the lesson, then look again from the player's next pose.
        PendingLesson=uint8(Id+1);
        LessonDelay=.25f;
    }
}

V FStreet::FellAnimal(UPrimitiveComponent* Body,V Force,V StrikePoint,V Normal,double StrikerKg)
{
    // Release the running body in place. Its last stride is the first
    // pose of the loose tissue, including the legs still in the air.
    auto& Meal=Parts.FindChecked(Body);
    const V At=Body->GetComponentLocation();
    const V Carry=Body->GetComponentVelocity();
    Meal.Kind=FPart::Meat;
    Meal.Center=At;
    Meal.Angle=Body->GetComponentRotation();
    Meal.Wear=0.f;
    FitAnimal(CastChecked<Skin>(Body),Meal);
    Solid(Body,true,Meal.Food);
    Body->SetCollisionResponseToChannel(ECC_Camera,ECR_Ignore);
    Body->SetPhysMaterialOverride(FleshContact);
    Body->SetLinearDamping(1.18f);
    Body->SetAngularDamping(1.94f);
    Meal.ContactMass=Body->GetMass();
    // Carry the measured running velocity across the change of
    // ownership. A grazing pad transfers less than a square hit.
    const V Closing=Force-Carry;
    const V Into=-Normal.GetSafeNormal(1.e-6,-Force.GetSafeNormal());
    const double Approach=FMath::Max(0.,Closing|Into);
    const V Friction=V::VectorPlaneProject(Closing,Into).GetClampedToMaxSize(.43*Approach);
    const double Reduced=Meal.ContactMass*StrikerKg/(StrikerKg+Meal.ContactMass);
    const V Impulse=(Into*Approach+Friction)*Reduced;
    Body->SetPhysicsLinearVelocity(Carry);
    Body->AddImpulseAtLocation(Impulse,StrikePoint);
    HuntTarget=Body;
    const V Forward=Impulse.GetSafeNormal(1.e-6,Into);
    LoadTissue(Body,StrikePoint,Forward,FMath::Min(14.,Approach*.017));
    if(auto* Tissue=Offcuts.Find(Body)) {
        const auto& Scan=LoadScan(Meal.Finish)[0];
        check(Tissue->Rest.Num()==Scan.P.Num());
        Tissue->Release.SetNumUninitialized(Scan.P.Num());
        for(int i=0;i<Scan.P.Num();++i) Tissue->Release[i]=Tissue->Rest[i]-Scan.P[i];
        Tissue->Rest=Scan.P;
        Tissue->Normal=Scan.N;
        Tissue->Extension=1.;
    }
    Splatter(StrikePoint,Carry*.65+Impulse/Meal.ContactMass);
    Sound(TEXT("cut2"),StrikePoint);
    // As on the first bird, retire the strike lesson immediately.
    // NoticeLine checks the moving meal's reach, cover and weight.
    if(Stage==Hunting&&!PlaySlot&&Invasion.Population.IsValidIndex(FInvasion::Player)&&
       !Invasion.Learned(FInvasion::Intake)) NoticeTime=0.f;
    else Announce(TEXT("HOLD E    /    DRAW THE MEAL IN"));
    return Impulse;
}


// The running hull admits a sweep down to a moving paw. Once the legs
// give way only the ribs and pelvis carry rigid contact. Keep one body
// across that change so the sweep, grip, momentum and save all agree.
void FStreet::FitAnimal(Skin* Hull,const FPart& Animal)
{
    TArray<V> Shape;
    if(Animal.Kind==FPart::Prey) {
        for(int i=0;i<8;i++) Shape.Add(Animal.Size*V(i&1?.5:-.5,i&2?.5:-.5,i&4?.5:-.5));
    } else {
        const auto& Scan=LoadScan(Animal.Finish)[0];
        // Sample extreme points from the actual scan, leaving the
        // skull, legs and flexible tail to the joint solver.
        TArray<V> Trunk;
        for(int i=0;i<Scan.P.Num();++i) {
            const V P=Scan.P[i];
            if(P.Z<.32||P.Z>.82||Scan.Weights[i].A>151||FMath::Abs(P.X)>.52) continue;
            Trunk.Add((P-Up*.5)*Animal.Size.Z);
        }
        check(!Trunk.IsEmpty());
        for(int Pitch=-90;Pitch<=90;Pitch+=30) for(int Yaw=0;Yaw<360;Yaw+=45) {
            const V Out=Rot(Pitch,Yaw,0.).Vector();
            V Best=Trunk[0];
            for(const V& At:Trunk) if((At|Out)>(Best|Out)) Best=At;
            Shape.AddUnique(Best);
        }
    }
    Hull->SetCollisionConvexMeshes({Shape});
}

// An impact turns the rib cage first. The head, tail and lower legs
// retain their pre-impact velocity. Solve them in the moving body frame
// and transfer ground contact through each pair of linked joints.
void FStreet::RelaxAnimal(UPrimitiveComponent* Body,FOffcut& Cut,float Dt)
{
    if(Dt<=0.) return;
    const auto& Part=Parts.FindChecked(Body);
    const auto& Scan=LoadScan(Part.Finish)[0];
    const FTransform& CoatSpace=Cut.Surface->GetComponentTransform();
    const double Size=FMath::Max(1.,CoatSpace.GetScale3D().Z);
    const V Speed=Body->GetPhysicsLinearVelocity();
    const V Spin=Body->GetPhysicsAngularVelocityInRadians();
    const V Gravity=CoatSpace.InverseTransformVectorNoScale(Up*World->GetGravityZ()-(Speed-Cut.Travel)/Dt)/Size;
    const V SpinRate=CoatSpace.InverseTransformVectorNoScale((Spin-Cut.Spin)/Dt);
    if(!Cut.Fallen) {
        check(Cut.Limbs.Num()==Bones);
        for(int k=0;k<4;k++) {
            // Derive the paw locations from bind weights. The three
            // scans differ in stride, stance width and head proportions.
            V Paw=V::ZeroVector;
            double Sum=0.;
            for(int i=0;i<Scan.P.Num();++i) if(Scan.Bones[i].B==k*2+2&&Scan.P[i].Z<.14) {
                Paw+=Scan.P[i]*Scan.Weights[i].B;
                Sum+=Scan.Weights[i].B;
            }
            const double Side=k%2?-1.:1.;
            const double Out=k<2?1.:-1.;
            Paw=Sum>0.?Paw/Sum:V(Out*.28,Side*.11,.05);
            const V Hip(Paw.X*.83,Paw.Y*.83,.49);
            const V Knee=FMath::Lerp(Hip,Paw,.52)+V(-Out*.045,Side*.021,0.);
            auto& Thigh=Cut.Limbs[1+2*k];
            auto& Shin=Cut.Limbs[2+2*k];
            Thigh.Pivot=Hip;Thigh.End=Knee;
            Shin.Pivot=Knee;Shin.End=Paw;
        }
        Cut.Limbs[9].Pivot=V(.21,0.,.61);Cut.Limbs[9].End=V(.49,0.,.74);
        Cut.Limbs[10].Pivot=V(-.36,0.,.54);Cut.Limbs[10].End=V(-.69,0.,.63);
    }
    Cut.Travel=Speed;Cut.Spin=Spin;Cut.Fallen+=Dt;
    const double Weight=FMath::SmoothStep(.0,.105,Cut.Fallen);
    FTransform Pose[Bones];
    Pose[0]=FTransform::Identity;
    double Most=0.;
    const V Centre=CoatSpace.InverseTransformPosition(Body->GetCenterOfMass());
    for(int k=1;k<Bones;k++) {
        const bool Leg=k<9,Shin=Leg&&!(k%2);
        const FTransform& Parent=Pose[Shin?k-1:0];
        auto& Joint=Cut.Limbs[k];
        const V Hinge=Parent.TransformPosition(Joint.Pivot);
        const V Axis=Parent.TransformVectorNoScale(Joint.End-Joint.Pivot);
        const double Length=Axis.Size();
        const double MaxBend=Shin?1.39:Leg?1.21:k==9?.72:1.04;
        const double Damping=Shin?10.:14.;
        const V Rest=Leg?V((k%4<1||k%4==3?-1.:1.)*.37,(k<=4?-1.:1.)*(Shin?.79:.42),0.):V::ZeroVector;
        auto Rotation=[&](){return FQuat::MakeFromRotationVector(Joint.Bend);};
        // Resolve road support at the free end. A rotating thorax can
        // bring one forefoot down while its opposite is still airborne.
        const V Place=CoatSpace.TransformPosition(Hinge+Rotation().RotateVector(Axis));
        const auto Hit=Trace(Place+Up*Size,Place-Up*(Size*.19),0.,Body,Player.Body);
        const bool Ground=Hit.bBlockingHit&&!Hit.bStartPenetrating&&Hit.ImpactNormal.Z>.49;
        const V Normal=Ground?CoatSpace.InverseTransformVectorNoScale(Hit.ImpactNormal):Up;
        const double Clear=Ground?((CoatSpace.InverseTransformPosition(Hit.ImpactPoint)-Hinge)|Normal)+
            (Shin?.053:Leg?.069:k==9?.113:.028):-1.;
        for(double Left=Dt;Left>0.;Left-=.006) {
            const double H=FMath::Min(.006,Left);
            const V Radius=Rotation().RotateVector(Axis);
            const V Load=Gravity-(SpinRate^(Hinge+Radius-Centre));
            const V Accel=((Radius^Load)/FMath::Square(Length)).GetClampedToMaxSize(1280.);
            Joint.Rate+=(Accel+((Rest-Joint.Bend)*(Leg?41.:64.)-Joint.Rate*Damping))*H;
            Joint.Rate=Joint.Rate.GetClampedToMaxSize(22.);
            Joint.Bend+=Joint.Rate*H;
            // Small rotational projection about the hinge, with a
            // preferred splay when a straight leg buckles axially.
            if(Ground) {
                const V Tip=Rotation().RotateVector(Axis);
                const double Depth=Clear-(Tip|Normal);
                if(Depth>0.) {
                    const V Gradient=Tip^Normal;
                    const V Curl=Gradient.GetSafeNormal(.00014,Rest.GetSafeNormal());
                    Joint.Bend+=Curl*FMath::Min(H*17.,Depth/FMath::Max(.073,Gradient.Size()));
                    Joint.Rate-=Curl*FMath::Min(0.,Joint.Rate|Curl);
                }
            }
            if(Joint.Bend.SizeSquared()>FMath::Square(MaxBend)) {
                const V Limit=Joint.Bend.GetSafeNormal();
                Joint.Bend=Limit*MaxBend;
                Joint.Rate-=Limit*FMath::Max(0.,Joint.Rate|Limit);
            }
        }
        const FQuat Turn=FQuat::MakeFromRotationVector(Joint.Bend*Weight)*Parent.GetRotation();
        Pose[k]=FTransform(Turn,Hinge-Turn.RotateVector(Joint.Pivot));
        Most=FMath::Max(Most,Joint.Bend.Size()*Weight);
    }
    const auto Base=Trace(Body->GetComponentLocation(),Body->GetComponentLocation()-Up*Size*1.35,0.,Body,Player.Body);
    const bool Ground=Base.bBlockingHit&&!Base.bStartPenetrating&&Base.ImpactNormal.Z>.55;
    const V GroundAxis=Ground?CoatSpace.InverseTransformVectorNoScale(Base.ImpactNormal):Up;
    const V GroundPoint=Ground?CoatSpace.InverseTransformPosition(Base.ImpactPoint):V::ZeroVector;
    double Nearest=DBL_MAX;
    for(int i=0;i<Cut.Pose.Num();i++) {
        const FColor Id=Scan.Bones[i],W=Scan.Weights[i];
        const V Raw=Cut.Pose[i];
        V At=Raw*W.R;
        if(W.G) At+=Pose[Id.G].TransformPosition(Raw)*W.G;
        if(W.B) At+=Pose[Id.B].TransformPosition(Raw)*W.B;
        if(W.A) At+=Pose[Id.A].TransformPosition(Raw)*W.A;
        At/=255.;
        if(Ground) {
            const double Height=(At-GroundPoint)|GroundAxis;
            const double Shift=FMath::Max(.0,.003-Height);
            At+=GroundAxis*Shift;
            Nearest=FMath::Min(Nearest,(Height+Shift)*Size);
        }
        Cut.Pose[i]=At;
    }
    if(ArrivalRun&&Cut.Fallen<.92) UE_LOG(LogTemp,Display,
        TEXT("Meal motion %.3f %s age %.3f z %.1f vertical %.1f bend %.2f sole %.2f"),
        Time,*Part.Finish,Cut.Fallen,Body->GetComponentLocation().Z,Speed.Z,Most,Ground?Nearest:-1.);
}

void FStreet::AnimalStep(UPrimitiveComponent* Body,FPart& Animal,float Dt)
{
    const int Id=Species(Animal.Finish);
    if(Id==INDEX_NONE) return;
    const FQuarry& Type=Types[Id];
    V Here=Body->GetComponentLocation(),Away=Here-Player.Pos();
    const double Range=Away.Size2D();
    if(Range>5900) return;
    V Heading=Dir(Away);
    double Speed=0,Threat=0,Crouch=0;
    TOptional<V> OpenMuzzle;
    const float BiteRadius=.11f*Type.Height;
    const double BiteLength=.61*Type.Length-BiteRadius;
    auto LandBite=[&](const FHitResult& Bite,V Along) {
        if(Bite.GetComponent()!=Player.Body) return false;
        // Move has spent the guard clock. A jaw already in reach meets
        // it at the start. Only the advancing tip sweeps elapsed time.
        const bool Closing=Dt>0.f&&Counter.ClosingParry>0.f&&!Held&&Player.Stun<=0.f&&
            Player.Charge<=0.f&&Player.Swing<=0.f&&(!OpenMuzzle.IsSet()||Bite.Time*Dt<=Counter.ClosingParry);
        if(Player.Parry>0.f||Closing) {
            Player.Parry=Counter.ClosingParry=0.f;
            Animal.Wear=-1.52f;
            Sound(TEXT("metal1"),Body->GetComponentLocation());
            Announce(TEXT("PARRY    /    HOLD J AND RELEASE"));
            NoticeTime=-Animal.Wear;
            UE_LOG(LogTemp,Display,TEXT("Dog lunge deflected"));
        } else {
            Hurt(Player,6,Along*655,Bite.ImpactPoint);
            Animal.Wear=-.73f;
        }
        return true;
    };
    Animal.Wear+=Dt;
    if(Id==2) {
        // Negative time is a spent lunge or a successful deflection.
        Heading=-Heading;
        if(Animal.Wear<0) Crouch=FMath::Clamp(-double(Animal.Wear),0.,1.);
        else if(Range>281) {Speed=254;Animal.Wear=0;}
        else if(Animal.Wear<.72f) {
            Threat=Animal.Wear/.72f;
            Crouch=FMath::SmoothStep(.13,.6,double(Animal.Wear));
        } else {
            Heading=Animal.Angle.Vector();
            Speed=Type.Pace;
            // Resolve a bite already in reach before choosing a recoil.
            // A blocked muzzle cannot start a second sweep beyond cover.
            const V Jaw=Here+Up*(.11*Type.Height);
            const V Tip=Jaw+Heading*BiteLength;
            const auto Bite=Trace(Jaw,Tip,BiteRadius,Body);
            if(LandBite(Bite,Heading)) {
                Heading=-Heading;Speed*=.54;
            } else {
                if(!Bite.bBlockingHit) OpenMuzzle=Tip;
                if(Animal.Wear>1.31f) Animal.Wear=-.54f;
            }
        }
    } else {
        const bool Evade=Range<(Id?326:295);
        if(Evade&&Animal.Wear>.39) {
            Speed=Type.Pace;
            const double Cut=Id?((int(Animal.Wear*1.7)%2)?71.:-71.):FMath::Sin(Animal.Wear*6.4)*33;
            Heading=Heading.RotateAngleAxis(Cut,Up);
        } else Heading=Animal.Angle.Vector();
        if(Id==1&&Player.Charge>.5&&Range<347) {
            Speed=Type.Pace;Heading=Up^Dir(Away);
        }
    }
    auto Barrier=Trace(Here,Here+Heading*(Type.Length*.55+Speed*Dt+26.),Type.Height*.26,Body,Player.Body);
    if(Barrier.bBlockingHit) Heading=Dir(Barrier.ImpactNormal+(Up^Heading));
    const double TurnLimit=636*Dt;
    const double IntentYaw=Heading.Rotation().Yaw;
    V Stride=Heading;
    if(Id!=2&&Speed>0.&&TurnLimit>0.) {
        // The paws must turn with the running hull. During the pivot
        // take only the forward component of the requested run at
        // mid-turn. Spend any time left at the new heading at full pace.
        const double Turn=FMath::FindDeltaAngleDegrees(Animal.Angle.Yaw,IntentYaw);
        const double Arc=FMath::Clamp(Turn,-TurnLimit,TurnLimit);
        const V Tangent=Rot(0.,Animal.Angle.Yaw+.5*Arc,0.).Vector();
        Stride=FMath::Lerp(Heading,Tangent*FMath::Max(0.,Tangent|Heading),FMath::Abs(Arc)/TurnLimit);
    }
    V Goal=Here+Stride*Speed*Dt;
    // A ground step can reach one leg below the feet. A lower
    // terrace is not support for a lunge on this ledge.
    const double FootDrop=Type.Height*.5+1.;
    auto Floor=Trace(Goal+Up*46,Goal-Up*(FootDrop+Type.Height*.5),0,Body,Player.Body);
    if(Floor.bBlockingHit&&Floor.ImpactNormal.Z>.47) {
        Goal.Z=Floor.ImpactPoint.Z+FootDrop;
        Animal.Angle.Yaw=FMath::FixedTurn(Animal.Angle.Yaw,IntentYaw,TurnLimit);
        Body->SetWorldLocationAndRotation(Goal,Animal.Angle,true);
    }
    if(OpenMuzzle.IsSet()) {
        // At 24 Hz a committed lunge can cover another 26 cm before
        // the next guard tick. Sweep only the travel the floor and
        // body actually allowed, including a step or turn at the kerb.
        const V Along=Body->GetForwardVector();
        const V Tip=Body->GetComponentLocation()+Up*(.11*Type.Height)+Along*BiteLength;
        if(!Tip.Equals(*OpenMuzzle,.0001))
            LandBite(Trace(*OpenMuzzle,Tip,BiteRadius,Body),Along);
    }
    Body->ComponentVelocity=Flat(Body->GetComponentLocation()-Here)/FMath::Max(.0001f,Dt);
    if(!Body->GetNumChildrenComponents()) return;
    auto* ModelSkin=Cast<Skin>(Body->GetChildComponent(0));
    if(!ModelSkin) return;
    const double Cycle=Time*2.13+Animal.Wear*(Id==2?17.:Id?22.:32.);
    const double Pace=Id==2?Speed:FMath::Min(double(Type.Pace),Body->GetComponentVelocity().Size2D());
    Bound(ModelSkin,LoadScan(Animal.Finish)[0],Cycle,Pace/Type.Pace,Threat,Crouch);
}
