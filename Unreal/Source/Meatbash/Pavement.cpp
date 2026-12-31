#include "Simulation.h"
#include "FractureBond.h"

void FStreet::Crater(int Tile,V At,V Kick,double WorkJ)
{
    if(!Asphalt||Tile<0||Tile>=Asphalt->GetInstanceCount()||CrackedRoads.Contains(Tile)) return;
    FTransform RoadPose;
    if(!Asphalt->GetInstanceTransform(Tile,RoadPose,true)) return;
    V Mid=RoadPose.GetLocation();
    if(RoadPose.GetScale3D().Y<50) return; // the bridge has no underlying subgrade
    Mid.Z=-30;
    FPart SurfaceLayer;
    SurfaceLayer.Kind=FPart::Road;
    SurfaceLayer.Site=-1000-Tile;
    SurfaceLayer.Finish=TEXT("asphalt");
    SurfaceLayer.Size=V(60,CityBlockCm,CityBlockCm);
    SurfaceLayer.Center=Mid;
    SurfaceLayer.Angle=Rot(90,0,0);
    SurfaceLayer.Outline={{0,0},{1,0},{1,1},{0,1}};
    const FFractureBond RoadBond(*this,Asphalt,Tile);
    BreakRoad(SurfaceLayer,At,Kick,WorkJ,Asphalt,Tile);
    if(CrackedRoads.Contains(Tile)) RoadBond.Transfer(*this,SurfaceLayer);
}

void FStreet::BreakRoad(const FPart& Bed,V At,V Kick,double WorkJ,UPrimitiveComponent* RoadReceiver,int Tile)
{
    const FDeckCut RoadTreads(RoadReceiver,Tile);
    TArray<Skin*,TInlineAllocator<4>> Films;
    if(Tile==INDEX_NONE) {
        for(USceneComponent* Child:RoadReceiver->GetAttachChildren()) if(auto* Film=Cast<Skin>(Child)) {
            const auto* Deposit=Parts.Find(Film);
            if(Deposit&&Deposit->Kind==FPart::Stain) Films.Add(Film);
        }
        for(auto* Film:Films) Film->DetachFromComponent(FDetachmentTransformRules::KeepWorldTransform);
        Remove(RoadReceiver);
    }
    auto SeatSurface=[&](TConstArrayView<UPrimitiveComponent*> Slabs) {
        RoadTreads.RetainDeckTreads(*this,Slabs);
        // Reclip to the remaining asphalt before adding ejecta. An
        // unrelated seam above a hole cannot inherit the old stain.
        for(auto* Film:Films) {
            Spill(Parts.FindChecked(Film),Film);
            if(!Film->GetProcMeshSection(0)||!Slabs.Contains(Cast<UPrimitiveComponent>(Film->GetAttachParent())))
                Remove(Film);
        }
    };
    auto RestoreBed=[&] {
        if(Tile!=INDEX_NONE) return;
        auto* Replacement=Add(Bed);
        SeatSurface(MakeArrayView(&Replacement,1));
    };
    // A small impact peels the asphalt course off its compacted base.
    // Recut the actual outline on later blows, including narrow lips.
    const double Capacity=WorkJ/Tune.AsphaltCost;
    const bool Peel=Bed.Finish==TEXT("asphalt")&&Capacity<Tune.BedBreach;
    const double Depth=Peel?FMath::Min(double(Tune.RoadCap),Bed.Size.X):Bed.Size.X;
    const double PerArea=Bed.Kilograms()/Bed.Area()*Depth/Bed.Size.X;
    const double Radius=FMath::Min(182.,.46*FMath::Sqrt(Capacity/PerArea));
    if(Radius<4.) {
        RestoreBed();
        return;
    }
    auto Sections=Bed.PunchPlate(At,Radius,Scatter);
    if(Sections.IsEmpty()||Sections[0].Area()*PerArea>Capacity||
       Sections[0].Area()*PerArea<2.) {
        RestoreBed();
        return;
    }
    if(Tile!=INDEX_NONE) {
        // Instanced pavement cannot carry children per slot. Confirm
        // the actual support before the original tile sinks.
        const V Half=Bed.Size*.5+V(1.1);
        for(const auto& [Object,Deposit]:Parts) if(Deposit.Kind==FPart::Stain&&!Object->GetAttachParent()) {
            const V D=Bed.Angle.UnrotateVector(Deposit.Center-Bed.Center).GetAbs();
            if(D.X>Half.X||D.Y>Half.Y||D.Z>Half.Z) continue;
            const auto Seat=FilmSeat(Deposit);
            if(Seat.GetComponent()==RoadReceiver&&Seat.Item==Tile) Films.Add(CastChecked<Skin>(Object));
        }
        ExposeSubgrade(Tile);
    }
    TArray<UPrimitiveComponent*,TInlineAllocator<8>> Standing;
    for(int i=1;i<Sections.Num();++i) Standing.Add(Add(Sections[i]));
    SeatSurface(Standing);
    FPart& Plug=Sections[0];
    if(Depth<Bed.Size.X) {
        FPart Base=Plug;
        Base.Kind=FPart::Road;
        Base.Size.X-=Depth;
        Base.Center-=Up*(Depth*.5);
        Base.Finish=TEXT("ph_aggregate");
        Add(Base);
        Plug.Center+=Up*(Base.Size.X*.5);
        Plug.Size.X=Depth;
    }

    FHitResult Contact;
    Contact.ImpactPoint=At;
    const double Pitch=FMath::Clamp(Depth*.68,23.,48.);
    int Across=FMath::CeilToInt(Plug.Size.Y/Pitch),Rows=FMath::CeilToInt(Plug.Size.Z/Pitch);
    TArray<FPart> Fragments;
    // A sliver below the rigid body minimum would create extra mass.
    // Coarsen the same fracture until each cell carries its own weight.
    for(;;) {
        Fragments=Plug.Divide(Across,Rows,Scatter,&Contact);
        double Total=0.;
        for(const auto& Chip:Fragments) Total+=Chip.Kilograms();
        if(FMath::Abs(Total-Plug.Kilograms())<.001) break;
        if(Across==1&&Rows==1) {Fragments={Plug};break;}
        if(Across>=Rows) --Across;
        else --Rows;
    }
    const auto Unseated=StripSurface(At,Radius);
    const double BudgetMass=Plug.Kilograms()+Unseated.Num()*Tune.CoverMass;
    // Reserve the fracture work first. Limit the rest for translation
    // and leave a share for rotation and non-recoverable compression.
    const double Available=FMath::Min(.39*WorkJ,WorkJ-Plug.Kilograms()*Tune.AsphaltCost);
    const double LaunchLimit=100.*FMath::Sqrt(2.*FMath::Max(0.,Available)/BudgetMass);
    const V LiftVelocity=Flat(Kick)*.41+Up*FMath::Clamp(Kick.Size()*.77,310.,940.);
    for(const auto& Pose:Unseated) {
        FPart Lid;
        Lid.Kind=FPart::Loose;
        Lid.Site=Bed.Site;
        Lid.Finish=TEXT("sewerIron");
        Lid.Size=Manholes->GetStaticMesh()->GetBoundingBox().GetSize();
        Lid.Center=Pose.GetLocation()+Up*(Lid.Size.Z*.5);
        Lid.Angle=Pose.Rotator();
        const V Lift=LiftVelocity.GetClampedToMaxSize(LaunchLimit);
        const V Arm=Flat(At-Lid.Center).GetClampedToMaxSize(.5*Lid.Size.X);
        const V Spin=((Arm^Lift)*(16./FMath::Square(Lid.Size.X))).GetClampedToMaxSize(8.);
        Add(Lid,Lift,Spin);
    }
    for(auto& Chip:Fragments) Chip.CompactJoint(Tune.JointCrush);
    const auto Faces=PrepareWalls(Fragments);
    for(int i=0;i<Fragments.Num();++i) {
        const auto& Chip=Fragments[i];
        const V Offset=Flat(Chip.Center-At);
        const V Toss=(LiftVelocity*Scatter.FRandRange(.21,.62)+Dir(Offset)*Scatter.FRandRange(24.,143.))
            .GetClampedToMaxSize(LaunchLimit);
        const V Roll=(Offset^Toss)*(1.7/FMath::Square(Chip.Size.GetMax()));
        Add(Chip,Toss,Roll.GetClampedToMaxSize(4.7),nullptr,nullptr,Faces.IsEmpty()?nullptr:Faces[i]);
    }
    Eject(At+Up*9.,LiftVelocity.GetClampedToMaxSize(LaunchLimit)*.37,
        FMath::Clamp(FMath::RoundToInt(Radius*.49),5,37),Plug.Spall());
    UE_LOG(LogTemp,Display,TEXT("Street fracture %.0f J at %s depth %.1f radius %.1f mass %.2f kg in %d pieces"),
        WorkJ,*At.ToCompactString(),Depth,Radius,Plug.Kilograms(),Fragments.Num());
}

void FStreet::ExposeSubgrade(int Tile)
{
    FTransform RoadPose;
    if(CrackedRoads.Contains(Tile)||!Asphalt->GetInstanceTransform(Tile,RoadPose,true)) return;
    RoadPose.AddToTranslation(-Up*61);
    Asphalt->UpdateInstanceTransform(Tile,RoadPose,true,true,true);
    CrackedRoads.Add(Tile);
}

TArray<FTransform> FStreet::StripSurface(V At,double Extent)
{
    TArray<FTransform> Unseated;
    Stripped.Emplace(At.X,At.Y,At.Z,Extent);
    for(auto* Lines:Markings) {
        auto Slots=Lines->GetInstancesOverlappingSphere(At,Extent,true);
        // Remove iron in descending index order. Other markings can have
        // district-owned indices that must stay valid across a reload.
        if(Lines==Manholes) Slots.Sort(TGreater<int32>());
        for(auto Slot:Slots) {
            if(Lines==Manholes) {
                FTransform Pose;
                if(!Lines->GetInstanceTransform(Slot,Pose,true)||Pose.GetScale3D().IsNearlyZero()) continue;
                // Keep the lid seated until the cut reaches the centre of its bearing.
                if(V::Dist2D(Pose.GetLocation(),At)>Extent) continue;
                if(Lines->RemoveInstance(Slot)) Unseated.Add(Pose);
                continue;
            }
            Lines->UpdateInstanceTransform(Slot,FTransform(FQuat::Identity,At-Up*94,V::ZeroVector),true,true,true);
        }
    }
    return Unseated;
}

void FStreet::ImpactFront(V At,double Momentum,double Down,double Mass,double DriverArea)
{
    const double Strength=FMath::Clamp(Momentum/2600000.,.03,1.);
    for(auto* Hull:Vehicles) {
        V Delta=Hull->GetComponentLocation()-At;
        const double Reach=FMath::Max(0.,1.-Delta.Size()/1470);
        if(Reach<=0) continue;
        V Push=(Dir(Delta)+Up*.39)*Strength*Reach*146;
        Hull->AddImpulseAtLocation(Push*Hull->GetMass(),Hull->GetComponentLocation()-Up*55);
    }
    DustFront(At,Momentum*FMath::Max(0.,Down),Mass,DriverArea);
}

// WallMesh cooks one full untapered prism per bonded brick. Only
// material within reach of the launched sheet can drive bed pickup.
// Bound its shadow in horizontal axes tied to the course, not world XY.
static double CoursePickup(const FStreet::FBrickJoint& Bond,const FPart& First,
    const FTransform& Pose,double BedZ,double Height)
{
    const V Rise=Pose.GetRotation().UnrotateVector(V::UpVector);
    const V Scale=Pose.GetScale3D();
    const V Across=(Rise^V::ForwardVector).GetSafeNormal(1.e-16,V::RightVector);
    const V Depth=Across^Rise;
    const V Lip(.5*First.Size.X*Scale.X,0.,0.);
    auto Rim=[&](int i,const FVector2D& UV) {
        const auto& Cell=Bond.Cell(First,i);
        const auto Offset=i?Bond.Links[i-1].Offset:FVector2D::ZeroVector;
        return V(0.,Offset.X+(UV.X-.5)*Cell.Size.Y,Offset.Y+(UV.Y-.5)*Cell.Size.Z)*Scale;
    };
    // The solver can already have lifted the struck corner off the bed.
    double Low=DBL_MAX;
    for(int i=0;i<=Bond.Links.Num();++i)
        for(const auto& UV:Bond.Cell(First,i).Outline) Low=FMath::Min(Low,Rim(i,UV)|Rise);
    const double Top=FMath::Max(BedZ-Pose.GetLocation().Z,Low-FMath::Abs(Lip|Rise))+Height;
    FBox2D Cover(ForceInit);
    auto Project=[&](V P){Cover+=FVector2D(P|Across,P|Depth);};
    auto Edge=[&](V A,V B) {
        const double H=(A|Rise)-Top,K=(B|Rise)-Top;
        if(H<=0.) Project(A);
        if((H>0.)!=(K>0.)) Project(A+(B-A)*(H/(H-K)));
    };
    double Full=0.;
    for(int i=0;i<=Bond.Links.Num();++i) {
        const auto& Cell=Bond.Cell(First,i);
        V A=Rim(i,Cell.Outline.Last());
        double Min=A|Across,Max=Min;
        for(const auto& UV:Cell.Outline) {
            const V B=Rim(i,UV);
            Edge(A-Lip,B-Lip); Edge(A+Lip,B+Lip); Edge(A-Lip,A+Lip);
            Min=FMath::Min(Min,B|Across); Max=FMath::Max(Max,B|Across);
            A=B;
        }
        // The swept width of a convex rim plus its projected face
        // bounds each member. A flat hit leaves the missing corners open.
        Full+=Cell.Area()*FMath::Abs(Rise.X*Scale.Y*Scale.Z)+
            (Max-Min)*First.Size.X*FMath::Abs(Scale.X)*FMath::Sqrt(Rise.Y*Rise.Y+Rise.Z*Rise.Z);
    }
    const auto Span=Cover.GetSize();
    return FMath::Min(Full,Span.X*Span.Y);
}

void FStreet::DustFront(V At,double Momentum,double Mass,double DriverArea,UPrimitiveComponent* Course)
{
    // Fast ground flow followed by a rising, slower roll of mortar.
    const double Strength=FMath::Clamp(Momentum/(100000.*Tune.SurgeImpulse),0.,1.);
    if(Strength<.093) return;
    // Even modest impulses displace air along the pavement. Impulse
    // sets the volume and reach of the jet, not just its brightness.
    const float Surge=FMath::Sqrt(Strength);
    // Wet grains adhere to the bed. The displaced air still drives the
    // same jet, carrying the powder made by the break even in a puddle.
    // Sample the pavement once at release, below any loose slabs.
    double Bound=0.;
    if(Wet>.27&&Pavement) {
        FHitResult Bed;
        if(World->LineTraceSingleByObjectType(Bed,At+Up*24.,At-Up*426.,FCollisionObjectQueryParams(ECC_WorldDynamic))&&
           !Bed.bStartPenetrating&&Bed.ImpactNormal.Z>.5&&IsPavement(Bed.GetComponent())&&
           RainReaches(Bed.ImpactPoint,Bed.GetComponent())) {
            const double Pool=PavementPool(Bed.ImpactPoint,Bed.GetComponent());
            Bound=FMath::SmoothStep(.27,1.,double(Wet))*FMath::Min(1.,Pool+Tune.Film);
        }
    }
    const auto Lifted=[Bound](float Power) {
        return float(FPlume::SourceLoad(Power*(1.-Bound))/FPlume::SourceLoad(Power));
    };
    // Rounding the angular resolution cannot create more powder.
    // Each lobe carries powder in proportion to its source area.
    // Scale that area, leaving the fraction freed by rain unchanged.
    const int Count=2+FMath::RoundToInt(Strength*5.);
    const double Sectors=2.+Strength*5.;
    const double SectorScale=FMath::Sqrt(Sectors/Count);
    constexpr double RollOnset=.37;
    const double Excess=FMath::Max(0.,(Strength-RollOnset)/(1.-RollOnset));
    const double Spread=FMath::Sqrt(Excess);
    const float RollPower=.74f*float(Spread);
    const float JetFines=Lifted(Surge),RollFines=Lifted(RollPower);
    const double JetSize=234.+269.*Strength,CapSize=(301.+167.*Strength)*Spread;
    const double JetArm=79.,CapArm=37.*Spread;
    // The undisturbed pressure ring supplies the powder before the
    // sectors are rounded and deflected. Each sector owns the part
    // of its source disc between the two angular bisectors. Integrate
    // the squared radius to the near or far intersection of the ray.
    auto Wedge=[](double Arm,double Radius,double Angle,double Side) {
        const double S=FMath::Sin(Angle),T=FMath::Min(1.,Arm*S/Radius);
        const double Segment=FMath::Asin(T)+T*FMath::Sqrt(1.-T*T);
        return Arm*Arm*S*FMath::Cos(Angle)+Radius*Radius*(Angle+Side*Segment);
    };
    const double Sector=UE_DOUBLE_PI/Sectors;
    const double JetR=.5*FPlume::InitialWidth*JetSize,CapR=.5*FPlume::InitialWidth*CapSize;
    const double Edge=JetR<JetArm?FMath::Min(Sector,FMath::Asin(JetR/JetArm)):Sector;
    double JetArea=Wedge(JetArm,JetR,Edge,1.),CoreArea=0.;
    if(JetR<JetArm) {
        JetArea-=Wedge(JetArm,JetR,Edge,-1.);
        // The slower cap can only reach fresh bed in the central hole.
        // Split its sector where its circle meets the inner jet edge.
        if(CapR>0.) {
            const double X=(JetArm*JetArm-CapArm*CapArm-JetR*JetR+CapR*CapR)/(2.*(JetArm-CapArm));
            const double Y=FMath::Sqrt(FMath::Max(0.,CapR*CapR-FMath::Square(X-CapArm)));
            const double Join=FMath::Min(Sector,FMath::Atan2(Y,X));
            CoreArea=Wedge(JetArm,JetR,Join,-1.)+Wedge(CapArm,CapR,Sector,1.)-Wedge(CapArm,CapR,Join,1.);
        }
    }
    const double Requested=UE_DOUBLE_PI*(Surge*JetR*JetR+RollPower*CapR*CapR);
    const double BedShare=FMath::Clamp((Surge*JetArea+RollPower*CoreArea)/Requested,0.,1.);
    // Impulse drives the spreading sheet. Limit the initial height
    // and upward speed by the specific energy of the normal arrest.
    // A slow heavy deck can push a wide sheet along the road without
    // immediately raising the same cap as a fast slab of brick.
    const double Arrest2=FMath::Square(Momentum/FMath::Max(.001,Mass));
    auto Rise=[&](double Height,double Speed) {
        const double Scale=FMath::Min(1.,Arrest2/(2.*Tune.Gravity*Height+Speed*Speed));
        return FVector2D(Height*Scale,Speed*FMath::Sqrt(Scale));
    };
    const FVector2D Nose=Rise(44.,24.+32.*Strength);
    if(Course) DriverArea=FMath::Min(DriverArea,CoursePickup(BrickJoints.FindChecked(Course),
        Parts.FindChecked(Course),Course->GetComponentTransform(),At.Z,Nose.X));
    // Air spreads beyond the driver after launch. Only the bed under
    // the falling section feeds the initial ring. Scale its arms and
    // widths together so each lobe keeps the same share of fresh bed.
    const double RingArea=Sectors*(JetArea+CoreArea);
    const double ScaleAtBed=DriverArea<RingArea?FMath::Sqrt(DriverArea/RingArea):1.;
    // The cap rises from the primary sheet. Only impulse above
    // onset supplies the cap's area and its additional velocity head.
    const FVector2D Cap=Rise(44.+45.*Excess,24.+32.*Strength+(77.+71.*Strength)*Spread);
    const double Phase=DustNoise.FRandRange(-PI,PI);
    for(int i=0;i<Count;i++) {
        const double Angle=Phase+2.*PI*i/Count+DustNoise.FRandRange(-.19,.19);
        const V Ray(FMath::Cos(Angle),FMath::Sin(Angle),0.);
        const V Front=Ray*DustNoise.FRandRange(.82,1.11)*(563.+826.*Strength);
        Plume(At+Ray*(JetArm*ScaleAtBed)+Up*Nose.X,Front+Up*Nose.Y,JetSize*SectorScale*ScaleAtBed,Surge,JetFines,FPlume::Mortar,BedShare);
        if(Excess>0.) Plume(At+Ray*(CapArm*ScaleAtBed)+Up*Cap.X,Front*(.72*Spread)+Up*Cap.Y,
            CapSize*SectorScale*ScaleAtBed,RollPower,RollFines,FPlume::Mortar,BedShare);
    }
    if(Review&&Demolition) UE_LOG(LogTemp,Display,TEXT("Ground front at %.2f kNs %.2f %s"),
        Time,Momentum*.00001,*At.ToCompactString());
}
