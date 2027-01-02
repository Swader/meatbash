#include "Simulation.h"
#include "Fauna.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/RectLightComponent.h"
#include "Engine/Texture2D.h"
#include "Kismet/GameplayStatics.h"

namespace
{
constexpr int Flock=6;
const V CycleShore(0,185000,0);
}

// The last arrival is close enough to see the bird shift its neck.
// Keep the rock, low vegetation and soil on the same height field.
static void Shoreline(FStreet& S,V Origin)
{
    auto Soil=[](V D) {
        double Edge=FMath::SmoothStep(75.,349.,D.Size2D());
        return Edge*(19.+13*FMath::Sin(.028*D.X)+8*FMath::Cos(.047*D.Y+.019*D.X))+
            FMath::Sin(D.X*.27)*FMath::Sin(D.Y*.53)*.67;
    };
    FRandomStream Habitat(83);
    auto MeshAt=[&](const TCHAR* Material) {
        auto* Surface=S.Component<Skin>();
        Surface->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Surface->SetWorldLocation(Origin);
        Surface->SetMaterial(0,S.Surface(Material));
        return Surface;
    };
    TArray<V> P,N;
    TArray<FVector2D> UV;
    TArray<int32> Faces;
    constexpr int Side=111;
    for(int j=0;j<Side;j++) for(int i=0;i<Side;i++) {
        V D((i-Side/2)*10,(j-Side/2)*10,0);
        D.Z=Soil(D);
        int k=P.Add(D);
        N.Add(V(Soil(D-V::ForwardVector)-Soil(D+V::ForwardVector),
                Soil(D-V::RightVector)-Soil(D+V::RightVector),2).GetSafeNormal());
        UV.Emplace(D.X/79,D.Y/79);
        if(i&&j) Faces.Append({k-Side-1,k-1,k,k-Side-1,k,k-Side});
    }
    auto* Sand=MeshAt(TEXT("ph_shore"));
    Sand->CreateMeshSection(0,P,Faces,N,UV,{},{},false);
    // The streamer measures residency in wall time. Request all three
    // maps when the shore is built, before the flight and camera cut.
    S.Surface(TEXT("ph_shore"))->SetForceMipLevelsToBeResident(false,false,90.f,0,true);
    auto* Fill=S.Component<URectLightComponent>();
    Fill->SetWorldLocationAndRotation(Origin+V(-95,-153,79),V(82,153,-47).Rotation());
    Fill->SetIntensityUnits(ELightUnits::Lumens);
    Fill->SetIntensity(112);
    Fill->SetSourceWidth(176);
    Fill->SetSourceHeight(82);
    Fill->SetAttenuationRadius(482);
    Fill->SetCastShadows(false);
    Fill->SetLightColor(FLinearColor(1.f,.87f,.75f));
    // The foreshore has a windward bank of marram and low succulents
    // rooted in crevices. Keep the two actors' landing area unobstructed.
    auto Patch=[&](const FString& MeshName,const FString& Material) {
        auto* Pool=S.Component<Batch>();
        Pool->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Pool->SetStaticMesh(S.Asset<UStaticMesh>(TEXT("/Game/Street/MB_")+MeshName));
        Pool->SetMaterial(0,S.Surface(TEXT("ph_")+Material));
        Pool->PrestreamTextures(90,true);
        return Pool;
    };
    auto Ground=[&](Batch* Pool,V D,double Size,double Yaw,double Burial,Rot Lean=Rot::ZeroRotator) {
        auto Bounds=Pool->GetStaticMesh()->GetBoundingBox();
        V Dimensions=Bounds.GetSize();
        double Scale=Size/Dimensions.GetMax();
        D.Z=Soil(D)+(Dimensions.Z*(.5-Burial)-Bounds.GetCenter().Z)*Scale;
        Lean.Yaw=Yaw;
        Pool->AddInstance(FTransform(Lean,Origin+D,V(Scale)),true);
    };
    auto* Reef=Patch(TEXT("Reef"),TEXT("reef"));
    auto* Bank=Patch(TEXT("Headland"),TEXT("headland"));
    auto* Rock=Patch(TEXT("Boulder"),TEXT("boulder"));
    for(int j=0;j<7;j++) {
        V D=Rot(0,j*51+23,0).Vector();
        Ground(Bank,D*Habitat.FRandRange(2740,3670),Habitat.FRandRange(3140,5300),
               j*117,.31,Rot(0,0,Habitat.FRandRange(-11,9)));
    }
    for(int i=0;i<13;i++) {
        V Out=Rot(0,i*27.5,0).Vector();
        Ground(Reef,Out*Habitat.FRandRange(520,748),Habitat.FRandRange(506,935),i*137,.42);
    }
    for(int i=0;i<31;i++) {
        V D=Dir(Habitat.VRand())*Habitat.FRandRange(217,496);
        Ground(Rock,D,Habitat.FRandRange(36,136),i*141,.36,Rot(17,0,i*59));
    }
    for(int Variant=0;Variant<4;Variant++) {
        auto Kind=[&](const TCHAR* Id){return Patch(FString(Id)+FString::FromInt(Variant),FString(Id).ToLower());};
        auto* Pebble=Kind(TEXT("Pebble"));
        auto* Ice=Kind(TEXT("Iceplant"));
        auto* Tall=Kind(TEXT("Beachgrass"));
        auto* Dry=Kind(TEXT("Tuft"));
        for(int i=0;i<149;i++) {
            V D=Dir(Habitat.VRand())*Habitat.FRandRange(23,329);
            if(V::Dist2D(D,V(-47,4,0))<23) continue;
            const double Width=Habitat.FRandRange(.45,3.8)*FMath::Max(1.,D.Size2D()/80.);
            Ground(Pebble,D,Width,i*137,.17,Rot(Habitat.FRandRange(-19,16),0,i*37));
        }
        for(int j=0;j<23;j++) {
            V Anchor=Dir(Habitat.VRand())*Habitat.FRandRange(99,380);
            const double Damp=FMath::Cos(Anchor.X*.031+Anchor.Y*.015);
            const double Yaw=Habitat.FRandRange(-180,180);
            for(int i=0;i<9;i++) {
                V D=Anchor+Dir(Habitat.VRand())*Habitat.FRandRange(2,47);
                if(D.Y<2&&D.Y>-192&&D.X>-163&&D.X<46) continue;
                if(D.Size2D()<66) continue;
                double W=Habitat.FRandRange(18,54);
                auto* Leaf=Damp>.16&&i%3==0?Ice:Damp<-.23&&i%2?Tall:Dry;
                Ground(Leaf,D,W*(Leaf==Tall?1.38:Leaf==Ice?.68:.89),Yaw+i*113,.064,
                    Rot(Habitat.FRandRange(-7,9),0,Habitat.FRandRange(-8,12)));
            }
        }
    }
}

static void LookAtSeed(Skin* Bird,const FScan& D,double Turn)
{
    TArray<V> P=D.P,N=D.N;
    V Neck(.18,0,.62);
    for(int i=0;i<P.Num();i++) {
        double W=FMath::SmoothStep(.47,.81,P[i].Z);
        FQuat Twist=Rot(-13*Turn,-17*Turn,42*Turn*W).Quaternion();
        P[i]=FMath::Lerp(P[i],Neck+Twist.RotateVector(P[i]-Neck),W);
        N[i]=FMath::Lerp(N[i],Twist.RotateVector(N[i]),W).GetSafeNormal();
    }
    Bird->UpdateMeshSection(0,P,N,D.UV,D.Grain,{},{},{},D.Tangents);
}

void FStreet::PlaceBird(V At,float Height,Rot Turn)
{
    FPart Bird;
    Bird.Kind=FPart::Bird;
    Bird.Finish=TEXT("bird");
    Bird.Size=V(Height);
    Bird.Angle=Turn;
    Bird.Food=Height*.29;
    Bird.Center=At+Up*Height*.5;
    // The opening flock walks, pecks and flies with the street animals.
    Bird.Site=FFauna::Tag;
    Add(Bird);
}

// The opening witness is the reserved core's visual, not an edible
// piece or a new animal. Its pose is fully determined by the stage.
void FStreet::PlaceOpeningWitness()
{
    const V Run(681.,288.,0.);
    const double Roll=Stage==Feeding?StageTime*StageTime:0.;
    const V Away=FlockSite()+V(296,97,16)+Run*Roll;
    if(!Observer) {
        Observer=Model(TEXT("morsel"),Away,31);
        Observer->SetMaterial(0,Surface(TEXT("teal")));
    }
    Observer->SetWorldLocationAndRotation(Away,FQuat(Dir(Up^Run),Roll*47.));
}

void FStreet::FirstLight()
{
    Stage=Landing;
    Hour=9.16f;Rainfall=0;Wet=.56f;
    Player.Mass=8;
    // Keep Saffron down the avenue while the first pursuit unfolds.
    Rival.Body->SetWorldLocation(V(3790,-221,113),false,nullptr,ETeleportType::TeleportPhysics);
    Rival.Previous=Rival.Pos();
    Player.LastMouthful=V::ZeroVector;
    Player.FoldAtBirth();
    Player.FitCore(FleshContact,Mucus);
    Player.Body->SetWorldLocation(FlockSite()+Up*470,false,nullptr,ETeleportType::TeleportPhysics);
    Player.Previous=Player.Pos();
    for(int i=0;i<Flock;i++) {
        V P=i?V(144+i*29,(i%2?1:-1)*(44+17*i),0):V(103,0,0);
        PlaceBird(FlockSite()+P,36+(i%3)*3,Rot(0,167+13*i,0));
    }
    PlaceOpeningWitness();
    Sound(TEXT("seal1"),Observer->GetComponentLocation());
    UE_LOG(LogTemp,Display,TEXT("Arrival. Flock and witness present."));
}

V FStreet::FellBird(const FHitResult& Strike,V Kick)
{
    auto* Body=Strike.GetComponent();
    const bool InSight=HuntTarget.Get()==Body;
    FPart Bird=Parts[Body];
    Bird.Center=Body->GetComponentLocation();
    const FQuat Heading=Body->GetComponentQuat();
    const V Carry=Body->GetComponentVelocity();
    Remove(Body);
    FPart Piece;
    Piece.Kind=FPart::Meat; Piece.Finish=TEXT("cut"); Piece.Food=Bird.Food;
    // Keep the outside of the breast in the bird's frame while the
    // released cut tumbles. Facing and its UV frame survive a save.
    Piece.Facing=Bird.Finish;
    Piece.UV=FLinearColor(Heading.X,Heading.Y,Heading.Z,Heading.W);
    Piece.Size=V(24,18,17); Piece.Center=Bird.Center+Up*10;
    const V Swat=Flat(Kick.GetSafeNormal())*55;
    const V Flight=Swat+Up*98;
    auto* Released=Add(Piece,Carry+Flight,Scatter.VRand()*6);
    // The released hull starts clear of the street. Let its tissue
    // catch up from the struck breast as it does on a severed limb.
    LoadTissue(Released,Bird.Center,Flight,0.);
    auto& Cut=Offcuts.FindChecked(Released);
    const FQuat ToCut=Released->GetComponentQuat().Inverse()*Heading;
    FBox Bind(ForceInit);
    for(const V& At:Cut.Rest) Bind+=ToCut.UnrotateVector(At);
    const V Span=Bind.GetSize();
    const auto& SourceBird=LoadScan(TEXT("bird"))[0];
    const FBox Coat(SourceBird.P);
    FBox Skull(ForceInit);
    for(int i=0;i<SourceBird.P.Num();++i)
        if(SourceBird.Bones[i].R==1) Skull+=SourceBird.P[i];
    // Unfold the cut along the bird's spine. Keep the tail aft and
    // the crown over the throat as the breast takes the swat. Each
    // horizontal slice narrows by the reciprocal of the vertical
    // stretch. Shearing it fore and aft preserves that volume.
    const V Size=Coat.GetSize();
    const double Stretch=FMath::Sqrt((Size.X/Size.Y)*(Span.Y/Span.X));
    const double Rise=Bird.Size.Z/Span.Z;
    const V Fit(Stretch/Rise,1./Stretch,Rise);
    const double Throat=(Skull.Min.Z-Coat.Min.Z)/Size.Z;
    const double Brow=(Skull.GetCenter().X+.5*Skull.GetExtent().X-Coat.GetCenter().X)/Size.X;
    auto Spine=[&](double Height) {
        const double Upright=FMath::SmoothStep(Throat/3.,Throat,Height);
        return (Span.X*Stretch)*(1.-1./Rise)*FMath::Lerp(-.5,Brow,Upright);
    };
    Cut.Release.Reserve(Cut.Rest.Num());
    for(const V& At:Cut.Rest) {
        const V Offset=ToCut.UnrotateVector(At)-Bind.GetCenter();
        V Bent=Offset*Fit;
        Bent.X+=Spine(.5+Offset.Z/Span.Z);
        Cut.Release.Add(ToCut.RotateVector(Bent)-At);
    }
    Cut.ReleaseShift=Bird.Center-Piece.Center;
    Cut.Extension=1.;
    // The upward launch clears the street. Only the closing part
    // of the delivered swat compresses the breast. Map that point
    // back through the same fit to load the tissue in its rest pose.
    const V Normal=Strike.ImpactNormal.GetSafeNormal();
    const double Press=FMath::Min(-((Kick-Carry)|Normal),-(Swat|Normal));
    if(Press>0.&&Cut.Scale>0.) {
        V Site=Heading.UnrotateVector(Strike.ImpactPoint-Bird.Center);
        Site.X-=Spine(.5+Site.Z/Bird.Size.Z);
        const V Bound=ToCut.RotateVector(Site/Fit+Bind.GetCenter());
        LoadTissue(Released,Released->GetComponentTransform().TransformPosition(Bound),Normal,Press/Cut.Scale);
    }
    if(InSight) HuntTarget=Released;
    const V Impulse=Flight*Released->GetMass();
    Splatter(Bird.Center,Kick*.32,Piece.Size.GetMax());
    Sound(TEXT("slap2"),Bird.Center);
    for(auto& [M,P]:Parts) if(P.Kind==FPart::Bird&&V::Dist(P.Center,Bird.Center)<740)
        P.Wear=.01f;
    if(Stage==Landing) {
        Stage=Feeding;
        UE_LOG(LogTemp,Display,TEXT("Flock scatters after first strike"));
        StageTime=0;
        // Retire the strike cue. NoticeLine now owns the meal's reach,
        // bearing and remaining mass, including an interrupted first bite.
        NoticeTime=0.f;
    }
    return Impulse;
}

void FStreet::Wildlife(float Dt)
{
    TArray<UPrimitiveComponent*> Gone;
    TArray<UPrimitiveComponent*,TInlineAllocator<4>> Animals;
    if(Fauna) Fauna->Step(Dt);
    for(auto& Pair:Parts) if(Pair.Value.Kind==FPart::Prey&&!(Fauna&&Fauna->Owns(Pair.Key))) Animals.Add(Pair.Key);
    for(auto* Body:Animals) {
        // A lunge can add lost tissue and reallocate the part map.
        auto Pose=Parts[Body];
        AnimalStep(Body,Pose,Dt);
        Parts[Body].Wear=Pose.Wear;Parts[Body].Angle=Pose.Angle;
    }
    for(auto& [M,P]:Parts) if(P.Kind==FPart::Bird&&!(Fauna&&Fauna->Owns(M))) {
        if(P.Wear>0) {
            P.Wear+=Dt;
            if(P.Wear>3.1f) {Gone.Add(M); continue;}
            if(P.Wear>.21f) {
                V Run=Dir(M->GetComponentLocation()-Player.Pos());
                V Goal=M->GetComponentLocation()+(Run*520+Up*(315+106*P.Wear))*Dt;
                M->SetWorldLocationAndRotation(Goal,Rot(17,Run.Rotation().Yaw,FMath::Sin(42*P.Wear)*22));
            }
        } else {
            Rot R=P.Angle;
            R.Pitch=FMath::Min(0.,FMath::Sin(Time*4.9+P.Center.X))*(Stage==Leaving?6:20);
            R.Roll=FMath::Sin(Time*2.7+P.Center.Y)*4;
            M->SetWorldRotation(R);
        }
    }
    for(auto* M:Gone) Remove(M);
    if(PendingLesson&&Stage==Hunting&&Player.Mass>0.f&&Dt>0.f) {
        LessonDelay-=Dt;
        if(LessonDelay<=0.f) PlaceLesson(PendingLesson-1);
    }
}

// The last transfer changes what the player controls. Thousands of viable
// seeds rise from the same body which won the hunt. No simulated time passes
// while closed, and the final handoff can be replayed from its checkpoint.
void FStreet::Disperse()
{
    Stage=Leaving; StageTime=0;
    DepartureHour=Hour;DepartureRain=Rainfall;
    DepartureEye=Camera;
    DepartureTarget=Camera+Lens.Vector()*V::Dist(Player.Pos(),Camera);
    Web.Fold();
    Player.Ribbons->SetVisibility(false);
    UE_LOG(LogTemp,Display,TEXT("Launching %d successor seeds"),Invasion.Population.Num());
    Locked=false;
    Player.Body->SetPhysicsLinearVelocity(V::ZeroVector);
    Player.Body->SetSimulatePhysics(false);
    // Each burst starts at an opening in the mantle. Anchor the
    // opening to the live pose so the seed leaves the skin it swells.
    SkySeeds=Component<Batch>();
    SkySeeds->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    SkySeeds->SetStaticMesh(Asset<UStaticMesh>(TEXT("/Game/Street/Embryo")));
    SkySeeds->SetMaterial(0,Surface(TEXT("pulse")));
    SkySeeds->SetCastShadow(false);
    FRandomStream Stars(690);
    const auto& Scan=LoadScan(Player.Anatomy)[0];
    const auto& Flesh=Player.Pose.IsEmpty()?Scan.P:Player.Pose;
    for(int k=0;k<37;k++) {
        V D=Stars.VRand();D.Z=FMath::Abs(D.Z)+.1;D.Normalize();
        int Best=0;
        for(int j=1;j<Flesh.Num();j++) if((Flesh[j]|D)>(Flesh[Best]|D)) Best=j;
        V Root=Flesh[Best];
        V Heading=(Root-Up*.74).GetSafeNormal();
        Heading.Z=FMath::Max(.29,Heading.Z);
        Vesicles.Add({Root,Heading.GetSafeNormal(),Stars.FRandRange(.59,2.38)});
    }
    for(int i=0;i<Invasion.Population.Num();i++) {
        const auto& Bulb=Vesicles[i%Vesicles.Num()];
        V D=Player.Hide->GetComponentQuat().RotateVector(Bulb.Dir)+Stars.VRand()*.36;
        D.Z=FMath::Max(.18,D.Z);
        Launch.Add(D.GetSafeNormal()*Stars.FRandRange(696,4210));
        Seeds.Emplace(FQuat::Identity,Player.Pos(),V(.0));
    }
    SkySeeds->AddInstances(Seeds,false,true,false);
    Shoreline(*this,CycleShore);
    NextBird=Model(TEXT("bird"),CycleShore,44);
    NextBird->PrestreamTextures(90,true);
    NewSeed=Model(TEXT("morsel"),CycleShore+Up*500,13);
    NewSeed->SetMaterial(0,Surface(TEXT("pulse")));
    Sound(TEXT("buckle1"),Player.Pos());
}

void FStreet::Cycle(float Dt)
{
    StageTime+=Dt;
    if(Stage==Landing||Stage==Feeding) {
        if(Observer) PlaceOpeningWitness();
        if(Stage==Landing&&StageTime<1.6f) NoticeTime=0;
        else if(Stage==Landing&&NoticeTime<=0) Announce(TEXT("HOLD J AND RELEASE     /     STRIKE"));
    }
    if(Stage==Hunting&&Won&&Invasion.Remaining()==1) Disperse();
    if(Stage!=Leaving) return;
    V At=Player.Pos();
    // The sky fills the entire view during the handoff. Let the eye
    // adapt to light from the new sun before the cut to the shore.
    const float Dawning=FMath::SmoothStep(3.19f,4.52f,StageTime);
    Hour=FMath::Lerp(DepartureHour,13.43f,Dawning);
    Rainfall=FMath::Lerp(DepartureRain,.21f,Dawning);
    if(StageTime<4.55) {
        const auto& Scan=LoadScan(Player.Anatomy)[0];
        const double Drain=1.-.994*FMath::SmoothStep(.96,3.38,double(StageTime));
        double Pressure=.5+.5*FMath::Sin(StageTime*11.7);
        Player.Hide->SetWorldScale3D(V(Player.Radius()*Drain));
        Player.Pose=Player.Rest.IsEmpty()?Scan.P:Player.Rest;
        if(!Player.Rest.IsEmpty()) {
            for(auto& Point:Player.Pose) {
                double Head=FMath::SmoothStep(.54,1.82,Point.Z);
                Point+=Up*(Head*(.19+Pressure*.11));
            }
            for(const auto& Bulb:Vesicles) {
                double Age=StageTime-Bulb.Release;
                double Swell=FMath::SmoothStep(-.56,-.02,Age)*(1-FMath::SmoothStep(.01,.36,Age));
                if(Swell<=0) continue;
                for(int j=0;j<Player.Pose.Num();j++) {
                    double Dist=V::DistSquared(Player.Rest[j],Bulb.P);
                    if(Dist<.17) Player.Pose[j]+=Bulb.Dir*(.27*Swell*FMath::Square(1.-Dist/.17));
                }
            }
            Player.Tissue.Step(Dt);
            Player.Deform(Scan,*this,Dt);
        }
        const FTransform& SkinFrame=Player.Hide->GetComponentTransform();
        for(int i=1;i<Seeds.Num();i++) {
            const auto& Bulb=Vesicles[i%Vesicles.Num()];
            const double T=FMath::Max(0.,StageTime-Bulb.Release-.42*(i%43)/43.);
            V D=Launch[i];
            V Pos=SkinFrame.TransformPosition(Bulb.P)+D*(T*(.18+T*.63));
            double Size=FMath::SmoothStep(0.,.09,T)*(.026+FMath::Square((i%59)/59.)*.11);
            FQuat Twist=FQuat(D.GetSafeNormal(),i*2.39+T*(i%15-7));
            FQuat Angle=Twist*FRotationMatrix::MakeFromZ(D).ToQuat();
            double Draw=1.+1.68*FMath::Exp(-5*T)+.29*FMath::Cos(i+14*T);
            Seeds[i]=FTransform(Angle,Pos,V(Size,Size*(.66+.03*(i%17)),Size*Draw));
        }
        SkySeeds->BatchUpdateInstancesTransforms(0,Seeds,true,true,true);
        double Follow=FMath::SmoothStep(2.53,4.55,double(StageTime));
        V Highlight=At+Up*(FMath::Square(FMath::Max(0.,StageTime-1.2))*331);
        // Track the same asymmetric mass all the way to touchdown.
        NewSeed->SetWorldLocationAndRotation(Highlight,Rot(87*StageTime,26*StageTime,33));
        NewSeed->SetWorldScale3D(V(1,.83,1.23+.19*FMath::Sin(17*StageTime))*13);
        V PullBack=At+V(-493,173,143)+V(-32,53,78)*StageTime;
        double Open=FMath::SmoothStep(0.,1.43,double(StageTime));
        Camera=FMath::Lerp(FMath::Lerp(DepartureEye,PullBack,Open),Highlight+V(-71,-69,-94),Follow);
        V Look=FMath::Lerp(DepartureTarget,At,Open);
        Lens=(FMath::Lerp(Look,Highlight,FMath::SmoothStep(1.83,3.54,double(StageTime)))-Camera).Rotation();
    } else {
        if(SkySeeds->IsVisible()) {
            if(auto* Manager=UGameplayStatics::GetPlayerCameraManager(World,0)) Manager->SetGameCameraCutThisFrame();
            SkySeeds->SetVisibility(false);
        }
        const double T=StageTime-4.55;
        const double Hit=FMath::Max(0.,T-.97);
        const double Bounce=FMath::Max(0.,Hit*(65-490*Hit));
        const V Touch=CycleShore+V(-53+6*FMath::Min(1.,Hit*4),4,0);
        NewSeed->SetWorldLocation(Touch+Up*(9+FMath::Max(0.,461.-490*T*T)+Bounce));
        NewSeed->SetWorldScale3D(V(1.13,1.04,.89)*15);
        NewSeed->SetWorldRotation(Rot(33+FMath::Min(.97,T)*301+11*FMath::Min(1.,Hit*6),77,0));
        if(T>=.97&&Hit<Dt) {
            LoadTissue(NewSeed,Touch,-Up,17.);
            Sound(TEXT("slap2"),Touch,.58f);
            const auto* GroundMap=Asset<UTexture2D>(TEXT("/Game/Street/ph_shore"));
            UE_LOG(LogTemp,Display,TEXT("Seed hit shore. Sand resident mips %d of %d"),GroundMap->GetNumResidentMips(),GroundMap->GetNumMips());
        }
        if(Hit>=.134&&Hit-Dt<.134) LoadTissue(NewSeed,Touch,-Up,3.8);
        if(Hit>.43) {
            const V Direction=Rot(29.,145.+Hit*213.,0.).Vector();
            LoadTissue(NewSeed,NewSeed->GetComponentLocation()+Direction*13,Direction,Dt*16.*FMath::Sin(12*Hit));
        }
        RelaxTissue(Dt);
        Camera=CycleShore+V(-75+T*11,-104+T*13,25);
        Lens=(CycleShore+V(-20,0,22)-Camera).Rotation();
        double Alarm=FMath::SmoothStep(.92,1.12,T)-FMath::SmoothStep(1.12,1.36,T);
        NextBird->SetWorldLocation(CycleShore+V(7*Alarm,0,5*Alarm));
        NextBird->SetWorldRotation(Rot(Alarm*11,169,0));
        LookAtSeed(NextBird,LoadScan(TEXT("bird"))[0],FMath::SmoothStep(1.36,1.93,T)-.57*FMath::SmoothStep(2.41,2.76,T));
        if(T>=3.12) {
            Stage=Finished;
            UE_LOG(LogTemp,Display,TEXT("Next arrival complete"));
        }
    }
}
