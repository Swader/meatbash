#include "Simulation.h"
#include "SupportPolygon.h"
#include "Components/PointLightComponent.h"
#include "PhysicsEngine/BodySetup.h"
#include "Physics/GenericPhysicsInterface.h"

// Only the flame base rides with the wreck. Detached hot gases inherit
// the velocity of the crushed engine bay and rise into the street wind.
void FStreet::Burn(UPrimitiveComponent* Hull,FCoachwork& Car,float Dt)
{
    if(Car.Fuel<=0.f) return;
    const V Rest=Car.EnginePoint();
    const auto& Chassis=Hull->GetComponentTransform();
    const V Engine=Chassis.TransformPosition(Rest+Car.Sample(Rest));
    const V At=Chassis.TransformPosition(Car.Radiator);
    const double Pulse=Time*19.+Car.Extent.X;
    auto FuelHeat=[&]() {
        const double Released=(1.-Car.Fuel)*Tune.BurnTime;
        const double Delay=Tune.IgnitionDelay;
        return FMath::SmoothStep(0.,.16,double(Car.Fuel))*FMath::SmoothStep(Delay,Delay+.91,Released);
    };
    // A pitched car can put the exposed outlet under before the motor.
    // Use the physical column at either seat. A wet deck above the
    // motor, or the sealed footprint of a wall, cannot wet the leak.
    auto Quench=[&](V Site) {
        double Level=Site.Z;
        V Current=V::ZeroVector;
        for(const auto& Stream:Bursts) {
            const int i=Stream.ContactCell(Site);
            if(i==INDEX_NONE) continue;
            const double WaterLevel=Stream.Bed[i]+Stream.H[i];
            if(WaterLevel<=Level) continue;
            Level=WaterLevel;
            Current=Stream.Qx.IsValidIndex(i)&&Stream.Qy.IsValidIndex(i)?
                V(Stream.Qx[i],Stream.Qy[i],0.)/Stream.H[i]:V::ZeroVector;
        }
        if(Level<=Site.Z) return false;
        // The airborne soot is already detached. Only the remaining
        // heat at the source flashes off at the local free surface.
        Site.Z=Level;
        const float Vapour=float(FuelHeat());
        if(Vapour>0.f) Exhaust.Add({Site,Current+Up*132.,0.f,float(Pulse),Vapour});
        return true;
    };
    if(!Bursts.IsEmpty()&&(Quench(At)||Quench(Engine))) Car.Fuel=Car.Emit=0.f;
    Car.Fuel=FMath::Max(0.f,Car.Fuel-Dt*(1.f+.72f*RainIntensity())/Tune.BurnTime);
    Dirty=true;
    if(!Car.Fuel) {
        if(Car.FireLight) {Car.FireLight->DestroyComponent();Car.FireLight=nullptr;}
        if(Car.Flames) {Car.Flames->DestroyComponent();Car.Flames=nullptr;}
        UE_LOG(LogTemp,Display,TEXT("Fire extinguished %s at %.2f"),*Car.Model,Time);
        return;
    }
    const V Out=Hull->GetForwardVector()*FMath::Sign(Rest.X);
    const V Across=Hull->GetRightVector();
    if(!Car.FireLight) {
        Car.Flames=Component<Mesh>();
        Car.Flames->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Car.Flames->SetGenerateOverlapEvents(false);
        Car.Flames->SetStaticMesh(AirBounds);
        Car.Flames->SetAffectDistanceFieldLighting(false);
        Car.Flames->SetVisibleInRayTracing(false);
        Car.Flames->SetCastShadow(false);
        Car.Flames->SetMaterial(0,Mat::Create(EngineFlame,Pawn));
        Car.FireLight=Component<UPointLightComponent>();
        Car.FireLight->SetLightColor(FLinearColor(1.f,.243f,.036f));
        Car.FireLight->SetCastShadows(false);
        Car.FireLight->SetSpecularScale(.04f);
        Car.FireLight->SetSourceRadius(42.f);
        Car.FireLight->SetAttenuationRadius(740.f);
        UE_LOG(LogTemp,Display,TEXT("Fuel plume %s starts at %s, engine %s vent %.2f cm"),
            *Car.Model,*At.ToCompactString(),*Engine.ToCompactString(),V::Dist(At,Engine));
    }
    // The remaining fuel also records how far the leak has travelled.
    // Rain accelerates fuel loss. A reload keeps the current ignition phase.
    const double Heat=FuelHeat();
    // The hot column follows one second of relative drift. Beyond the
    // column, the actual soot parcels continue without a speed cap.
    const V Draft=Flat(WindAtStreet()-Hull->GetPhysicsLinearVelocityAtPoint(At)).GetClampedToMaxSize(310.);
    const V Size=V(312.,312.,418.)+Draft.GetAbs();
    Car.Flames->SetWorldTransform(FTransform(FQuat::Identity,At+Up*175.+Draft*.5,Size*.01));
    auto* Fire=CastChecked<Mat>(Car.Flames->GetMaterial(0));
    Fire->SetVectorParameterValue(TEXT("Base"),FLinearColor(At.X,At.Y,At.Z));
    Fire->SetVectorParameterValue(TEXT("Draft"),FLinearColor(Draft.X,Draft.Y,0));
    Fire->SetScalarParameterValue(TEXT("Heat"),Heat);
    Fire->SetScalarParameterValue(TEXT("Age"),Time);
    if(Car.Scorch<1.f) {
        Car.Scorch=FMath::Min(1.,Car.Scorch+Heat*Dt*.137);
        Car.SpreadSoot();
    }
    Car.FireLight->SetWorldLocation(At+Up*54.);
    Car.FireLight->SetIntensity(Heat*(1340.+277.*FMath::Sin(Pulse)+487.*FMath::Cos(1.7*Pulse)));
    // The engine vents in pulses. A break in the fuel stream lets
    // cooler street air enter between two rising lobes of soot.
    const double Pulses=FMath::Square(.5+.5*FMath::Cos(Pulse*.35+FMath::Sin(Pulse*.23)));
    Car.Emit+=Dt*(11.+14.*Pulses)*Heat;
    while(Car.Emit>=1.f) {
        Car.Emit-=1.f;
        const double Phase=Pulse-1.26*Car.Emit;
        // A narrow source across the grille gives way to buoyant rise
        // after the gas leaves the sheet metal and enters the street.
        const V Jet=At+Across*(26.*FMath::Cos(Phase))+Out*4.;
        const V JetSpeed=Hull->GetPhysicsLinearVelocityAtPoint(Jet)+Out*(117.+49.*FMath::Cos(Phase*.82))+Up*132.;
        Exhaust.Add({Jet,JetSpeed,0,float(Phase)});
    }
}

void FStreet::DrawFires(float Dt)
{
    const V Wind=WindAtStreet();
    for(int i=Exhaust.Num()-1;i>=0;i--) {
        auto& Gas=Exhaust[i];
        Gas.Age+=Dt;
        const bool Steam=Gas.Vapour>0.f;
        if(Gas.Age>(Steam?1.13f:3.9f)) { Exhaust.RemoveAtSwap(i);continue; }
        const double t=Gas.Age;
        const double Flame=Steam?0.:1.-FMath::SmoothStep(.13,.5+.13*FMath::Cos(Gas.Roll),t);
        // Nearby packets share a rolling updraft. Hot soot rises
        // through its centre and cools down the leeward side.
        const double Puff=FMath::Sin(Gas.Roll*.35+FMath::Sin(Gas.Roll*.23));
        const double Roll=Puff*2.7+t*(3.46-.61*Puff);
        // Velocity already relaxes into the air over 1/2.7 seconds.
        // Scaling the wind by age here would delay entrainment twice.
        const V Rise=Wind+V(FMath::Cos(Roll)*73.,FMath::Sin(Roll)*84.,244.-t*36.+Puff*63.);
        Gas.Velocity=FMath::Lerp(Gas.Velocity,Rise,1.-FMath::Exp(-Dt*2.7));
        Gas.At+=Gas.Velocity*Dt;
        const double Radius=37.+t*32.+11.*Puff;
        const V Curl=V(FMath::Cos(Roll),FMath::Sin(Roll),.42*FMath::Sin(Gas.Roll))*
            (Radius*.72*FMath::SmoothStep(.18,1.13,t));
        const float Opacity=Steam?.135*Gas.Vapour*Tune.MistDensity*(1.-FMath::SmoothStep(.13,1.13,t)):
            FMath::Lerp(.87,.037,Flame)*(.86+.41*Puff)*(1.-FMath::SmoothStep(.66,3.9,t));
        const FLinearColor Light=FLinearColor(1.f,.055f+.29f*Flame*Flame,.009f+.044f*Flame)*float(Flame*Flame*.044);
        DepositAir(Gas.At+Curl,Radius,Opacity,Gas.Age,Gas.Roll,1.+Flame*1.33,
            Steam?FLinearColor(.89f,.947f,1.f):FLinearColor(.055f,.054f,.052f),Light);
    }
}

// Return the suspension load per supported kg, in cm/s^2. The damper
// samples velocity relative to the contact. Solve its response implicitly
// so a long game frame does not reverse an unloading wheel.
double FCoachwork::SpringLoad(double Travel,double Rate,double Dt,const FStreetTuning& Tune) const
{
    const double W=UE_TWO_PI*Tune.SpringHz;
    const double K=W*W,C=2.*W*Tune.Damper;
    const double Change=(K*Travel-(C+K*Dt)*Rate)/(1.+Dt*(C+K*Dt));
    return FMath::Clamp(Tune.Gravity+Change,0.,6.*Tune.Gravity);
}

void FCoachwork::SeatTyres(Skin* Hull)
{
    if(!IsValid(Hull)||!Hull->IsRegistered()) return;
    bool Changed=false;
    for(auto& Wheel:Wheels) {
        Wheel.PreviousTravel=Wheel.AppliedTravel;
        Changed|=FMath::Abs(Wheel.Travel-Wheel.AppliedTravel)>.02;
        if(auto* Part=Wheel.MeshPart.Get();Part&&Part->IsRegistered()&&Part->GetAttachParent()==Hull)
            Part->SetRelativeLocationAndRotation(Wheel.Rest+Sample(Wheel.Rest)+Up*Wheel.Travel,Rot(Wheel.Pitch,0,0));
    }
    if(!Changed) return;
    auto* Body=Hull->GetBodyInstance();
    if(!Body||!Body->IsValidBodyInstance()) return;
    const auto* Setup=Body->GetBodySetup();
    if(!IsValid(Setup)||TyreBegin<0||!Setup->AggGeom.ConvexElems.IsValidIndex(TyreBegin+UE_ARRAY_COUNT(Wheels)-1)) return;
    const auto& Members=Setup->AggGeom.ConvexElems;
    FPhysicsCommand::ExecuteWrite(Body->GetPhysicsActor(),[&](const FPhysicsActorHandle& Actor) {
        for(int i=0;i<UE_ARRAY_COUNT(Wheels);++i) {
            auto& Wheel=Wheels[i];
            if(FMath::Abs(Wheel.Travel-Wheel.AppliedTravel)<=.02) continue;
            // Setting a local transform replaces the union. Refresh handles
            // and identify the shape by its source element, never array order.
            PhysicsInterfaceTypes::FInlineShapeArray Shapes;
            FPhysicsInterface::GetAllShapes_AssumedLocked(Actor,Shapes);
            const auto* Shape=Shapes.FindByPredicate([&](const auto& Item) {
                return Item.IsValid()&&FChaosUserData::Get<FKShapeElem>(FPhysicsInterface::GetUserData(Item))==&Members[TyreBegin+i];
            });
            if(!ensure(Shape)) continue;
            FTransform Relative=FPhysicsInterface::GetLocalTransform(*Shape);
            Relative.AddToTranslation(Up*(Wheel.Travel-Wheel.AppliedTravel));
            FPhysicsInterface::SetLocalTransform(*Shape,Relative);
            Wheel.AppliedTravel=Wheel.Travel;
        }
    });
}

namespace {
struct FTyrePatch {
    UPrimitiveComponent* Ground;
    V At,N,Speed;
    double Travel,Support;
    bool Mobile,Backing;
};

// Ride runs after the foot solver. Query the live axle frame for both
// instead of using last frame's suspension travel as a ground contact.
TOptional<FTyrePatch> WheelPatch(const FStreet& Street,UPrimitiveComponent* Hull,const FCoachwork& Car,
    const FWheel& Wheel,V Lift,float Dt)
{
    const V Mount=Wheel.Rest+Car.Sample(Wheel.Rest);
    const V Hub=Hull->GetComponentTransform().TransformPosition(Mount);
    const double Patch=Wheel.Radius*.34;
    const double Reach=Wheel.Radius-Patch;
    const V From=Hub+Lift*FWheel::Stop;
    const V To=Hub-Lift*(Reach+FWheel::Stop);
    FHitResult Road=Street.Trace(From,To,Patch,Hull);
    if(!Road.bBlockingHit||(Road.ImpactNormal|Lift)<=.55) return {};
    // The small probe sits at the bottom of the rolling circle.
    // On a grade its tangent lies farther up the tread. Rotate the
    // probe about the axle and confirm the same finite support there.
    // Pure cross slope and flat pavement retain the original sweep.
    if(!Road.bStartPenetrating) {
        const V Radial=V::VectorPlaneProject(Road.ImpactNormal,Hull->GetRightVector()).GetSafeNormal();
        const V Offset=(Lift-Radial)*Reach;
        if((Offset|Lift)>.02*(Radial|Lift)) {
            const auto Rim=Street.Trace(From+Offset,To+Offset,Patch,Hull);
            if(Rim.IsValidBlockingHit()&&Rim.GetComponent()==Road.GetComponent()&&Rim.Item==Road.Item&&
                (Rim.ImpactNormal|Lift)>.55&&Rim.Distance<Road.Distance) Road=Rim;
        }
    }
    const double Travel=FMath::Clamp(Reach+FWheel::Stop-Road.Distance,-FWheel::Stop,FWheel::Stop);
    auto* Ground=Road.GetComponent();
    const bool Mobile=Ground&&Ground->IsSimulatingPhysics();
    const V At=Road.ImpactPoint;
    const V Speed=Hull->GetPhysicsLinearVelocityAtPoint(At)-
        (Mobile?Ground->GetPhysicsLinearVelocityAtPoint(At):V::ZeroVector);
    const V N=Road.ImpactNormal;
    const double Support=Car.SpringLoad(Travel,Speed|N,Dt,Street.Tune);
    const bool Backing=Ground&&!Mobile&&Ground->IsPhysicsCollisionEnabled()&&!Road.bStartPenetrating&&
        N.Z>.55&&Support>0.;
    return FTyrePatch{Ground,At,N,Speed,Travel,Support,Mobile,Backing};
}

bool BearsRoof(const FStreet& Street,UPrimitiveComponent* Hull,const FCoachwork& Car,V Point,float Dt)
{
    const V Lift=Hull->GetUpVector();
    if(Lift.Z<=.55) return false;
    V Seats[4];
    int Count=0;
    for(const auto& Wheel:Car.Wheels) {
        const auto Tyre=WheelPatch(Street,Hull,Car,Wheel,Lift,Dt);
        if(Tyre&&Tyre->Backing) Seats[Count++]=Tyre->At-Point;
    }
    return SupportsGravity(MakeArrayView(Seats,Count));
}
}

double FStreet::LoadRoof(UPrimitiveComponent* Body,V Point,double Down,double Purchase,float Dt)
{
    auto* Vehicle=Coachwork.Find(Body);
    if(!Vehicle||Down<=0.) return Purchase;
    if(Purchase<1.&&BearsRoof(*this,Body,*Vehicle,Point,Dt)) Purchase=1.;
    const double RoofForce=Down*Purchase;
    if(RoofForce>Tune.RoofLoad*100000.) {
        // Use the force actually exchanged with the chassis. The
        // suspension and Chaos still own all reactions at the wheels.
        const V ContactPatch=Body->GetComponentTransform().InverseTransformPosition(Point);
        const double Compression=FMath::Max(0.,-Vehicle->Sample(ContactPatch).Z);
        const double Overload=RoofForce/(Tune.RoofLoad*100000.)-1.;
        const double Limit=Vehicle->Extent.Z*.63*FMath::Min(1.,Overload);
        const double Travel=FMath::Clamp(Limit-Compression,0.,Dt*FMath::Min(129.,36.*Overload));
        // RoofForce already exceeded the sustained yield load. This is
        // part of one continuous fold, so the single-impact minimum
        // must not discard the travel of a short physics step.
        if(Travel>UE_KINDA_SMALL_NUMBER) {
            const double Yield=FMath::Sqrt(FMath::Square(Travel/Tune.CarDent)+FMath::Square(double(Tune.CarYield)));
            VehicleContact(Body,Point,-Up*(Yield*(Vehicle->Mass*Tune.VehicleWeight)),UE_KINDA_SMALL_NUMBER);
            if(TitanRun&&Frame%4==0) UE_LOG(LogTemp,Display,TEXT("Roof underfoot %.2f load %.2f kN at %s"),
                Time,RoofForce*.00001,*Point.ToCompactString());
        }
    }
    return Purchase;
}

void FStreet::Ride(Skin* Hull,FCoachwork& Car,TOptional<double> Demand,float Dt)
{
    if(!IsValid(Hull)||!Hull->IsRegistered()||!Hull->BodyInstance.IsValidBodyInstance()) return;
    const FTransform& Pose=Hull->GetComponentTransform();
    const V Lift=Hull->GetUpVector();
    const V Centre=Pose.InverseTransformPosition(Hull->GetCenterOfMass());
    const double Rear=Car.Wheels[0].Rest.X,Front=Car.Wheels[2].Rest.X;
    const double FrontFraction=FMath::Clamp((Centre.X-Rear)/(Front-Rear),.05,.95);
    // Sample the contact once. The driver needs the loaded road before
    // committing to a stopping distance, including water on a dry day.
    struct FTreadLoad {
        UPrimitiveComponent* MobileGround;
        V At,N,Along,Lateral;
        double RollSpeed,Supported,Support,Mu;
    };
    TArray<FTreadLoad,TInlineAllocator<4>> Loads;
    double TotalLoad=0.,FloodLoad=0.;
    for(auto& Wheel:Car.Wheels) {
        Wheel.Travel=-FWheel::Stop;
        if(const auto Tyre=WheelPatch(*this,Hull,Car,Wheel,Lift,Dt)) {
            const auto& [Ground,At,N,Speed,Travel,Support,Mobile,Backing]=*Tyre;
            Wheel.Travel=Travel;
            const V Along=V::VectorPlaneProject(Hull->GetForwardVector(),N).GetSafeNormal();
            const V Across=N^Along;
            const double RollSpeed=Speed|Along;
            Wheel.Pitch=FMath::UnwindDegrees(Wheel.Pitch-FMath::RadiansToDegrees(Dt*RollSpeed/Wheel.Radius));
            const double Fraction=Wheel.Rest.X>Rear?FrontFraction:1.-FrontFraction;
            double Supported=Hull->GetMass()*.5*Fraction;
            if(Mobile) {
                const double OtherKg=Ground->GetMass();
                Supported*=OtherKg/(OtherKg+Supported);
            }
            // Floods saturate each loaded patch independently. Use the same
            // traction limit as rain, without charging for the film twice.
            float Film=Wet;
            if(Film<1.f&&Support>0.) for(const auto& Pool:Bursts)
                if(Pool.ContactCell(At)!=INDEX_NONE) {Film=1.f;break;}
            const double Mu=FMath::Max(.08,1.-.46*Film*Tune.WetSlip);
            TotalLoad+=Supported*Support;
            if(Film>Wet) FloodLoad+=Supported*Support;
            Loads.Add({Mobile?Ground:nullptr,At,N,Along,Across*(Speed|Across)*5.7,RollSpeed,Supported,Support,Mu});
        }
    }
    // An explicit demand (including zero during warm-up) bypasses the
    // driver. Each tyre still has its own friction and opposite reaction.
    const double Pedal=Demand?*Demand:Throttle(Hull,Car,Dt,TotalLoad>0.?FloodLoad/TotalLoad:0.);
    for(const auto& [MobileGround,At,N,Along,Lateral,RollSpeed,Supported,Support,Mu]:Loads) {
        const V Friction=Along*(Pedal-.026*RollSpeed)-Lateral;
        const V Contact=Supported*(N*Support+Friction.GetClampedToMaxSize(Mu*Support));
        Hull->AddForceAtLocation(Contact,At);
        if(MobileGround) MobileGround->AddForceAtLocation(-Contact,At);
    }
    Car.SeatTyres(Hull);
    if(CounterRun&&Time>0.&&(Car.Denting()||Car.Crush>0.))
        UE_LOG(LogTemp,Display,TEXT("Axles %.3f heave %.2f pitch %.2f roll %.2f travel %.2f %.2f %.2f %.2f %s"),
            Time,Pose.GetLocation().Z,Pose.Rotator().Pitch,Pose.Rotator().Roll,
            Car.Wheels[0].Travel,Car.Wheels[1].Travel,Car.Wheels[2].Travel,Car.Wheels[3].Travel,*Car.Model);
}

double FStreet::Throttle(Skin* Hull,const FCoachwork& Car,float Dt,double FloodShare) const
{
    // Signal a pedal application, including a held stop. Passive rolling
    // drag and collision deceleration are not commands from the driver.
    auto Pedal=[&](double Demand=0.,bool HoldBrake=false) {
        const float Lit=HoldBrake?1.f:0.f;
        if(Mat* Coat=Car.Paint.FindRef(2)) Coat->SetScalarParameterValue(TEXT("CabStop"),Lit);
        if(Mat* Coat=Car.Paint.FindRef(6)) Coat->SetScalarParameterValue(TEXT("CoachStop"),Lit);
        return Demand;
    };
    const bool Disabled=!(Car.Fuel<0.f)||Car.Crush>=Tune.CarDisable;
    // Both sealed beams run on the ignition, including a held stop.
    if(Mat* Beam=Car.Paint.FindRef(14)) Beam->SetScalarParameterValue(TEXT("Glow"),Disabled?0.f:8.f);
    if(Disabled) return Pedal();
    V P=Hull->GetComponentLocation();
    if(V::DistSquared2D(P,Player.Pos())>12700.*12700.||Hull->GetUpVector().Z<.84||P.Z>202) return Pedal();
    V F=Dir(Hull->GetForwardVector()),T=Up^F;
    V Speed=Flat(Hull->GetPhysicsLinearVelocity());
    if(FMath::Abs(Speed|T)>290||Hull->GetPhysicsAngularVelocityInRadians().Size()>1.4) return Pedal();
    V Axle=Car.Extent;
    const double Film=FMath::Lerp(double(Wet),1.,FloodShare);
    const double Grip=FMath::Max(.08,1.-.46*Film*Tune.WetSlip);
    const double Brake=Tune.Brakes*Grip;
    // A clear view of a giant blocking the lane is a reason to back
    // out. Keep the same stopping distance, signals, grip and three
    // bumper sweeps in the chosen direction. Never reverse blind.
    const double ForwardSpeed=Speed|F;
    const double Response=FMath::Max(.24f,Dt);
    double Gear=1.;
    if(Tune.ReverseSpeed>0.) for(const auto* Hunter:{&Player,&Rival}) {
        if(!Hunter->Body||Hunter->Mass<Tune.PanelMass||!Hunter->Body->IsCollisionEnabled()) continue;
        const V Offset=Hunter->Pos()-P;
        const double Radius=Hunter->Radius();
        if((Offset|F)<=0.||FMath::Abs(Offset|T)>Axle.Y+Radius||
           Offset.SizeSquared()>FMath::Square(Radius*Tune.GiantNotice)) continue;
        const auto Line=WitnessBarrier(P+Up*Axle.Z,Hunter->Pos(),0.,Hull);
        if(Line.bBlockingHit&&Line.GetComponent()!=Hunter->Body) continue;
        if(ForwardSpeed>Brake*Dt) return Pedal(-Brake,true);
        F=-F;
        Gear=-1.;
        break;
    }
    const double Pace=FMath::Max(0.,ForwardSpeed*Gear);
    double Range=365+Pace*Pace/(2*Brake);
    V Nose=P+F*(Axle.X+2);
    double Desired=(Gear<0.?Tune.ReverseSpeed:Axle.X>364?590:827)*(1.-Car.Crush)*Tune.TrafficSpeed;
    // Keep the high sightline and cover the grille down to the
    // front axle at full compression. The tyre leaves room below
    // the lower cap for the road, even under braking.
    const double HalfDrop=.5*FMath::Max(0.,-FMath::Max(Car.Wheels[2].Rest.Z,Car.Wheels[3].Rest.Z)-FWheel::Stop);
    const auto Lane=FCollisionShape::MakeCapsule(24.f,float(24.+HalfDrop));
    FCollisionQueryParams Sight;
    Sight.AddIgnoredComponent(Hull);
    for(int s:{0,-1,1}) {
        const V From=Nose+T*s*(Axle.Y-25.)-Up*HalfDrop;
        FHitResult Obstruction;
        World->SweepSingleByChannel(Obstruction,From,From+F*Range,FQuat::Identity,ECC_Visibility,Lane,Sight);
        if(Obstruction.bBlockingHit) Desired=FMath::Min(Desired,FMath::Sqrt(FMath::Max(0.,2*Brake*(Obstruction.Distance-218))));
    }
    // East-west has the green light at these junctions.
    double ToStop=FMath::GridSnap(Nose|F,CityBlockCm)-(Nose|F)-1020;
    if(FMath::Abs(F.Y)>.91&&ToStop>=0&&ToStop<Range) Desired=FMath::Min(Desired,FMath::Sqrt(2*Brake*ToStop));
    if(!Trace(Nose+F*Range+Up*222,Nose+F*Range-Up*260,0,Hull).bBlockingHit) Desired=0;
    if(Desired==0.) return Pedal(FMath::Clamp(-ForwardSpeed/Response,-Brake,Brake),true);
    const double Demand=FMath::Clamp((Desired-Pace)/Response,-Brake,Grip*Tune.Acceleration);
    return Pedal(Gear*Demand,Demand<0.);
}

void FStreet::Traffic(float Dt)
{
    for(auto* Hull:Vehicles) {
        if(!IsValid(Hull)||!Hull->IsRegistered()||!Hull->BodyInstance.IsValidBodyInstance()) continue;
        auto& Car=Coachwork.FindChecked(Hull);
        if(Car.Denting()) FitVehicle(Hull,Dt);
        Burn(Hull,Car,Dt);
        Ride(Hull,Car,{},Dt);
    }
}
