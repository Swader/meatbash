#include "Simulation.h"
#include "UnrealClient.h"
#include "RHI.h"
#include "Components/DecalComponent.h"

// Kinds of deposit, kept in the stain's UV.B: a pool, a thrown droplet,
// or a smear dragged along local X. Its age in seconds is kept in Food.
namespace RemainsStain {constexpr float Pool=0.f,Drop=.5f,Smear=1.f,Seep=1.5f;}

void FStreet::StainDecal(Skin* Film,const FPart& Part)
{
    if(!BloodPool||!Film||!Film->GetProcMeshSection(0)) return;
    Film->SetMeshSectionVisible(0,false);
    if(Film->GetNumSections()>1) Film->SetMeshSectionVisible(1,false);
    UDecalComponent* Decal=nullptr;
    for(USceneComponent* Child:Film->GetAttachChildren()) if(auto* Found=Cast<UDecalComponent>(Child)) Decal=Found;
    const float Kind=Part.UV.B;
    const bool Drop=Kind>.25f&&Kind<.75f;
    const float Dry=FMath::Clamp(Part.Food/FMath::Max(1.f,Tune.BloodDry),0.f,1.f);
    const float Seed=float(GetTypeHash(Part.Center)%8191u)/8191.f;
    // The decal colour reaches the material as RGB only. Pack the kind
    // and the washed residue into blue: integer part and fraction.
    const FLinearColor State(Seed,Dry,FMath::RoundToFloat(Kind*2.f)+.9f*FMath::Clamp(Part.Residue,0.f,1.f),1.f);
    // A decal that writes normal and roughness replaces the wet road's own
    // sheen, which read as a pale haze over every rinsed stain in the rain.
    // Once rain has started on it, the stain only darkens the ground.
    UMaterialInterface* Look=BloodRinse&&Part.Residue<.9f?BloodRinse:BloodPool;
    if(Decal) {
        if(Decal->DecalColor!=State) Decal->SetDecalColor(State);
        if(Decal->GetDecalMaterial()!=Look) Decal->SetDecalMaterial(Look);
        return;
    }
    Decal=NewObject<UDecalComponent>(Pawn);
    Decal->SetDecalMaterial(Look);
    // Project down the film normal. Thin enough to keep the liquid on
    // this face, deep enough to run over a kerb arris and a joint.
    Decal->DecalSize=V(Drop?3.:6.5,.56*Part.Size.Y,.56*Part.Size.X);
    Decal->SetDecalColor(State);
    // Pools draw last so drops that landed in them merge into the liquid.
    // Seeps draw over the pool they crept from, so its rim does not show
    // as a ring inside the merged stain.
    Decal->SortOrder=Drop?0:Kind>1.25f?3:Kind>.75f?1:2;
    Decal->SetFadeScreenSize(.0008f);
    Decal->SetupAttachment(Film);
    Decal->SetRelativeLocationAndRotation(V::ZeroVector,Rot(-90.,0.,0.));
    Decal->RegisterComponent();
    if(Dry<1.f) Drying.AddUnique(Film);
}

void FStreet::DryStains(float Dt)
{
    const bool Publish=Frame%6==0;
    for(int i=Drying.Num()-1;i>=0;--i) {
        auto* Film=Drying[i];
        auto* Deposit=Parts.Find(Film);
        if(!Deposit||Deposit->Kind!=FPart::Stain) {Drying.RemoveAtSwap(i);continue;}
        Deposit->Food+=Dt;
        const bool Done=Deposit->Food>=Tune.BloodDry;
        if(Publish||Done) StainDecal(Cast<Skin>(Film),*Deposit);
        if(Done) Drying.RemoveAtSwap(i);
    }
    // Rain rinses blood from open ground twice a second. Pavement under an
    // awning, a doorway or a car keeps its stain, and the stain soaked
    // into asphalt and concrete never washes out completely.
    static float Rinse=0.f;
    if((Rinse+=Dt)<.5f) return;
    const float Step=Rinse;
    Rinse=0.f;
    const float Shower=RainIntensity();
    if(Shower<.02f||Tune.RainWash<=0.f) return;
    constexpr float Stained=.2f;
    // Shelter is fixed for a stain where it lies: ask once.
    static TMap<TWeakObjectPtr<UPrimitiveComponent>,bool> Open;
    for(auto& [Film,Part]:Parts) {
        if(Part.Kind!=FPart::Stain||Part.Finish!=TEXT("blood")||Part.Residue<=Stained) continue;
        bool* Known=Open.Find(Film);
        if(!Known) Known=&Open.Add(Film,OpenToRain(Film->GetComponentLocation(),4.));
        if(!*Known) continue;
        Part.Residue=FMath::Max(Stained,Part.Residue-Step*Shower*Tune.RainWash);
        WashFilm(Film,Part.Residue);
        Dirty=true;
    }
}

// Whether falling rain reaches this point: along the wind-slanted fall
// of the drops, past creatures, which only shelter while they stand there.
// Residue tiles and blood stains share this answer.
bool FStreet::OpenToRain(V At,double Lift) const
{
    if(!World) return false;
    const V Fall=(WindAtStreet()-Up*1460.).GetSafeNormal();
    FCollisionQueryParams Params(SCENE_QUERY_STAT(OpenToRain),false);
    for(const FCreature* G:{&Player,&Rival,&Scout}) {
        if(G->Body) Params.AddIgnoredComponent(G->Body);
        if(G->Hide) Params.AddIgnoredComponent(G->Hide);
        if(G->Legs) Params.AddIgnoredComponent(G->Legs);
    }
    const V From=At+Up*Lift;
    FHitResult Cover;
    return !World->LineTraceSingleByChannel(Cover,From,From-Fall*3200.,ECC_Visibility,Params);
}
UPrimitiveComponent* FStreet::Bleed(V At,V Along,double Length,double Width,float Kind)
{
    FHitResult Ground;
    const FCollisionQueryParams Bed(SCENE_QUERY_STAT(RemainsBleed),false);
    if(!World->LineTraceSingleByChannel(Ground,At+Up*30.,At-Up*220.,ECC_Camera,Bed)||Ground.ImpactNormal.Z<.78)
        return nullptr;
    FPart Mark;
    Mark.Kind=FPart::Stain;Mark.Finish=TEXT("blood");
    Mark.Center=Ground.ImpactPoint+Ground.ImpactNormal*.16;
    Mark.Size=V(Length,Width,.23);
    const V Heading=Flat(Along).IsNearlyZero()?V::ForwardVector:Flat(Along);
    Mark.Angle=FRotationMatrix::MakeFromZX(Ground.ImpactNormal,Heading).Rotator();
    Mark.UV.B=Kind;
    // A pool spreads from a smaller patch. Smears and drops land whole.
    Mark.Wear=Kind==RemainsStain::Pool||Kind==RemainsStain::Seep?.02f:1.f;
    return Add(Mark);
}

// Feed on a person lying in the street with the same mouth, bite timing
// and feeding rate as loose meat. Only flesh is absorbed. The clothes
// empty, the body's mass drops to what the fabric weighs, and blood
// runs out onto the road under the mouth.
bool FStreet::FeedOnRemains(FCreature& G,float Dt,float Range,double Mouth)
{
    // Rest-space centre of each ragdoll link, for where emptying starts.
    static const V Centres[]={V(.02,0,.64),V(.02,-.075,.37),V(0,-.087,.16),V(0,-.13,.69),V(0,-.15,.53),
                              V(.02,.075,.37),V(0,.087,.16),V(0,.13,.69),V(0,.15,.53),V(.02,0,.9)};
    int Best=INDEX_NONE,BestBone=INDEX_NONE;
    double Nearest=Range;
    for(int k=0;k<Crowd.Num();++k) {
        const auto& H=Crowd[k];
        if(!H.Down||H.Escaped||H.Bones.Num()!=10||H.FleshLeft()<=.01f) continue;
        for(int b=0;b<10;++b) {
            // Stay on the same body until it is empty.
            const double D=V::Dist(G.Pos(),H.Bones[b]->GetComponentLocation())*(k==MealOf?.75:1.)*(b==0||b==9?.9:1.);
            if(D<Nearest) {Nearest=D;Best=k;BestBone=b;}
        }
    }
    if(RemainsRun&&Frame%24==0) {
        double Closest=DBL_MAX;
        for(const auto& H:Crowd) if(H.Down) for(auto* B:H.Bones) Closest=FMath::Min(Closest,V::Dist(G.Pos(),B->GetComponentLocation()));
        UE_LOG(LogTemp,Display,TEXT("Remains reach %.1f, nearest bone %.1f, meal %d"),Range,Closest,Best);
    }
    if(Best==INDEX_NONE) {MealOf=INDEX_NONE;return false;}
    auto& H=Crowd[Best];
    if(MealOf!=Best) {
        MealOf=Best;G.Chew=0.f;
        if(H.Eaten<=0.f) H.BiteAt=Centres[BestBone];
        H.LastSmear=H.Bones[0]->GetComponentLocation();
    }
    MealBone=BestBone;
    auto* Bone=H.Bones[BestBone];
    const V Goal=Bone->GetComponentLocation();
    G.Ingest=Goal;
    const V Offset=Goal-G.Pos();
    G.LastMouthful=FMath::VInterpConstantTo(G.LastMouthful,Offset,Dt,Mouth*11.3);
    if(V::Dist(G.LastMouthful,Offset)>=FCreature::LipGap*Mouth) {G.Chew=0.f;return true;}
    const V Out=Offset.GetSafeNormal(1.e-6,G.Facing);
    // Draw the body against the lip. Limp cloth and the rest of the body
    // follow the pulled link through the ragdoll joints.
    const double Slack=FMath::Max(0.,Offset.Size()-Mouth*.85);
    const V Pull=(-Out*FMath::Min(Slack,50.)*36.-Bone->GetPhysicsLinearVelocity()*5.+Up*260.)*Bone->GetMass();
    Bone->AddForce(Pull);
    G.Body->AddForce(-Pull);
    // A dragged body leaves a smear from the open wounds.
    const V Hips=H.Bones[0]->GetComponentLocation();
    const double Dragged=V::Dist2D(Hips,H.LastSmear);
    if(Dragged>34.&&H.Smears<24) {
        Bleed((Hips+H.LastSmear)*.5,Hips-H.LastSmear,Dragged+22.,24.+8.*Random.FRand(),RemainsStain::Smear);
        H.LastSmear=Hips;++H.Smears;
    }
    const float Before=G.Chew;
    G.Chew+=Dt;
    constexpr float Period=FCreature::BitePeriod;
    const float Rate=Tune.FeedRate*((&G==&Player&&Invasion.Learned(FInvasion::Intake))?1.6f:1.f);
    const float Portion=FMath::Min(H.FleshLeft(),(FCreature::Mouthfuls(G.Chew)-FCreature::Mouthfuls(Before))*Rate*Period);
    if(FMath::FloorToInt(G.Chew/Period-FCreature::BiteStart)!=FMath::FloorToInt(Before/Period-FCreature::BiteStart)) {
        const V Direction=G.Hide->GetComponentTransform().InverseTransformVectorNoScale(Out);
        G.Tissue.Strike(V(0,0,.91)+Direction*.81,Direction,8.9);
        G.RecoilRate-=Out*G.Radius()*3.2;
        G.Gulp=1.f;G.Throat=Direction;G.MouthCut.Taken=0.f;
        Sound(TEXT("chew1"),G.Ingest);
        H.BloodAge=0.f;
        // The first bite opens the body over the street. Later bites
        // drip around the mouth and spread the pool under the torso.
        // A body holds about five litres: the meal leaves a dark pool
        // well past the torso, and each tear flings spatter a metre or more.
        if(H.Eaten<=0.f) {
            Bleed(Hips,Out,170.,136.,RemainsStain::Pool);
            Bleed(Goal,Out,110.,92.,RemainsStain::Pool);
        } else if(H.Smears<40) {
            const int Step=H.Smears++%4;
            if(Step==3) {
                // The pool creeps outward under the bitten part.
                const V Spread=Goal+Flat(Random.VRand())*Random.FRandRange(20.,55.);
                const double Size=Random.FRandRange(60.,105.);
                Bleed(Spread,Spread-Hips,Size*Random.FRandRange(1.05,1.4),Size,RemainsStain::Seep);
            } else {
                // Spatter thrown off the tearing mouth: small near, beads far.
                const V Fling=(Flat(Random.VRand())*.6f+Flat(Out)*-.4f).GetSafeNormal2D();
                const double Reach=Random.FRandRange(25.,170.);
                const V Drop=Goal+Fling*Reach;
                const double Size=FMath::Lerp(26.,7.,Reach/170.)*Random.FRandRange(.7,1.2);
                Bleed(Drop,Fling,Size*(1.+Reach/120.),Size,Step==1&&Reach<80.?RemainsStain::Smear:RemainsStain::Drop);
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Bite closed on walker %d, %.2f kg flesh left, %.0f%% eaten"),
            Best,H.FleshLeft(),100.f*H.Consumed());
    }
    if(Portion<=0.f) return true;
    H.Eaten+=Portion;
    G.Mass+=Portion;
    G.Body->SetMassOverrideInKg(NAME_None,G.PhysicalMass(),true);
    for(int i=0;i<H.Bones.Num();++i) H.Bones[i]->SetMassOverrideInKg(NAME_None,H.BoneMass(i),true);
    H.Settled=false;
    Dirty=true;
    if(H.FleshLeft()<=.01f) {
        Sound(TEXT("gulp1"),G.Pos());
        // Torn pieces of this body still lying near it go down with the
        // last mouthful, so a finished meal leaves only clothes and blood.
        TArray<UPrimitiveComponent*> Scraps;
        float ScrapKg=0.f;
        for(const auto& Weak:H.Scraps) {
            UPrimitiveComponent* Piece=Weak.Get();
            const FPart* Part=Piece?Parts.Find(Piece):nullptr;
            if(!Part||Part->Kind!=FPart::Meat||Piece==G.Grip.Get()||V::Dist(Piece->GetComponentLocation(),Hips)>300.) continue;
            Scraps.Add(Piece);ScrapKg+=Part->Food;
        }
        for(auto* Piece:Scraps) Remove(Piece);
        H.Scraps.Reset();
        if(ScrapKg>0.f) {
            G.Mass+=ScrapKg;
            G.Body->SetMassOverrideInKg(NAME_None,G.PhysicalMass(),true);
        }
        UE_LOG(LogTemp,Display,TEXT("Walker %d eaten. Clothes remain. %d torn pieces, %.2f kg, taken with it."),Best,Scraps.Num(),ScrapKg);
        MealOf=INDEX_NONE;
    }
    return true;
}

// Test route for casualties. Knock two walkers down in the road, splash
// the kerb, then feed on the first body with the ordinary feeding input.
// Each photograph stop takes the gameplay view, a close view and a low
// view on three consecutive frames.
void FStreet::RemainsRoute(FInputFrame& I,float Dt)
{
    RouteEye.Reset();
    if(Crowd.Num()<2) return;
    int32 MealIndex=0;
    FParse::Value(FCommandLine::Get(),TEXT("StreetRemainsMeal="),MealIndex);
    auto& Meal=Crowd[FMath::Clamp(MealIndex,0,1)];
    auto Centre=[&](const FPedestrian& H) {
        return H.Bones.IsEmpty()?H.Body->GetComponentLocation():H.Bones[0]->GetComponentLocation();
    };
    auto Ground=[&](V At) {
        const auto Hit=Trace(At+Up*300,At-Up*400,0,Player.Body);
        return Hit.bBlockingHit?V(Hit.ImpactPoint):At;
    };
    int32 Eat=-1;
    if(FParse::Value(FCommandLine::Get(),TEXT("StreetRemainsCost="),Eat)) {
        // Frame cost: knock ten walkers down, empty Eat of them at once with
        // a full meal's blood, then time frames from a fixed overview.
        static TArray<int32> Fallen;
        static double Cpu=0.,Gpu=0.,Last=0.;
        static int32 Frames=0;
        if(Time>=1.f&&Time-Dt<1.f)
            for(int32 k=0;k<Crowd.Num()&&Fallen.Num()<10;++k) if(!Crowd[k].Down&&!Crowd[k].Escaped) {
                Injure(Crowd[k],V(120,600,-80),Centre(Crowd[k]));
                if(Crowd[k].Down) Fallen.Add(k);
            }
        if(Time>=2.5f&&Time-Dt<2.5f) for(int32 n=0;n<Fallen.Num()&&n<Eat;++n) {
            auto& H=Crowd[Fallen[n]];
            if(H.Bones.Num()!=10) continue;
            const V Hips=H.Bones[0]->GetComponentLocation();
            H.Eaten=H.FleshLeft();H.BloodAge=0.f;H.Settled=false;
            for(const auto& Weak:H.Scraps) if(UPrimitiveComponent* Piece=Weak.Get()) Remove(Piece);
            H.Scraps.Reset();
            for(int i=0;i<10;++i) H.Bones[i]->SetMassOverrideInKg(NAME_None,H.BoneMass(i),true);
            Bleed(Hips,V::ForwardVector,170.,136.,RemainsStain::Pool);
            Bleed(Hips+V(30,20,0),V::RightVector,110.,92.,RemainsStain::Pool);
            for(int d=0;d<30;++d) {
                const V Fling=Flat(Random.VRand()).GetSafeNormal2D();
                const double Reach=Random.FRandRange(25.,170.);
                Bleed(Hips+Fling*Reach,Fling,12.*(1.+Reach/120.),12.,d%4==3?RemainsStain::Pool:RemainsStain::Drop);
            }
        }
        if(FParse::Param(FCommandLine::Get(),TEXT("StreetRemainsGallery"))) {
            // One close photograph of each emptied walker: every outfit,
            // and whether face, hair and hands went with the flesh.
            static int32 Shown=0,GalleryWait=0;
            if(Time<6.f||Fallen.IsEmpty()) return;
            if(Shown>=Fallen.Num()) {FPlatformMisc::RequestExit(false);return;}
            const auto& H=Crowd[Fallen[Shown]];
            const V At=Centre(H);
            const V Eye=At+V(-125,-135,120);
            RouteEye=FRouteEye{Eye,(At-Eye).Rotation(),50.f};
            if(++GalleryWait<8) return;
            GalleryWait=0;
            FString Tag=TEXT("gallery");
            FParse::Value(FCommandLine::Get(),TEXT("StreetRemainsTag="),Tag);
            const FString Folder=FPaths::ProjectSavedDir()/TEXT("Remains");
            IFileManager::Get().MakeDirectory(*Folder,true);
            FScreenshotRequest::RequestScreenshot(Folder/FString::Printf(TEXT("%s-%02d-%s.png"),*Tag,Shown,*H.Id),false,false);
            UE_LOG(LogTemp,Display,TEXT("Remains gallery %d %s eaten %.2f, %.2f kg left"),Shown,*H.Id,H.Eaten,H.FleshLeft());
            ++Shown;
            return;
        }
        if(!Fallen.IsEmpty()) {
            V Mid=V::ZeroVector;
            for(int32 k:Fallen) Mid+=Centre(Crowd[k]);
            Mid/=Fallen.Num();
            const V Eye=Mid+V(-900,-900,1100);
            RouteEye=FRouteEye{Eye,(Mid-Eye).Rotation(),60.f};
        }
        const double Now=FPlatformTime::Seconds();
        if(Time>=5.f&&Time<13.f&&Last>0.) {
            Cpu+=(Now-Last)*1000.;
            Gpu+=FPlatformTime::ToMilliseconds(RHIGetGPUFrameCycles());
            ++Frames;
        }
        Last=Now;
        if(Time>=13.f) {
            int32 Decals=0;
            for(auto* P:Drying) Decals+=P!=nullptr;
            UE_LOG(LogTemp,Display,TEXT("Remains cost %d eaten of %d down: frame %.2f ms, gpu %.2f ms over %d frames, %d stains drying"),
                FMath::Min(Eat,Fallen.Num()),Fallen.Num(),Cpu/FMath::Max(1,Frames),Gpu/FMath::Max(1,Frames),Frames,Decals);
            FPlatformMisc::RequestExit(false);
        }
        return;
    }
    const bool Reload=FParse::Param(FCommandLine::Get(),TEXT("StreetRemainsReload"));
    static const float Strikes[]={1.f,1.25f};
    for(int k=0;k<2;++k) if(!Reload&&Time>=Strikes[k]&&Time-Dt<Strikes[k]) {
        auto& H=Crowd[k];
        const V At=Centre(H);
        Injure(H,V(160,k?-820:820,-90),At+V(0,k?18:-18,12));
        UE_LOG(LogTemp,Display,TEXT("Remains route knocked %d (%s) at %s"),k,*H.Id,*At.ToCompactString());
    }
    static V Kerb=V::ZeroVector;
    if(Time>=1.5f&&Time-Dt<1.5f) {
        // Walk across the lane until the ground steps up onto the kerb.
        const double X=Centre(Meal).X+260;
        double Road=Ground(V(X,-300,200)).Z;
        Kerb=Ground(V(X,-655,200));
        for(double Y=-300;Y>-1200;Y-=8) {
            const V G=Ground(V(X,Y,200));
            if(G.Z-Road>8.) {Kerb=G;break;}
        }
        UE_LOG(LogTemp,Display,TEXT("Remains route kerb at %s, road %.1f"),*Kerb.ToCompactString(),Road);
        if(!Reload) {
            Splatter(Kerb+V(0,-30,40),V(60,380,-260));
            Splatter(Kerb+V(90,60,35),V(-120,260,-300));
        }
    }
    const V C=Centre(Meal);
    const bool Feeding=Time>2.2f&&Time<40.f;
    // Once the body is empty, step back so the cameras see the remains.
    static V Rest=V::ZeroVector;
    const bool Done=Time>=40.f||(Time>5.f&&Meal.FleshLeft()<=.01f);
    if(Done&&Rest.IsZero()) Rest=C+V(120,560,0);
    static bool Saved=false;
    if(!Reload&&!Saved&&Time>=45.f) {
        // Write a test checkpoint of the finished meal for the reload pass.
        Saved=true;ReadOnly=false;
        const bool Ok=Save();
        ReadOnly=true;
        UE_LOG(LogTemp,Display,TEXT("Remains saved %d, walker 0 eaten %.2f of %.2f, %d stains drying"),Ok,Meal.Eaten,Meal.FleshKg-Meal.LostKg(),Drying.Num());
    }
    if(Reload&&Time>=2.f&&Time-Dt<2.f) for(int32 i=0;i<Crowd.Num();++i) if(Crowd[i].Down)
        UE_LOG(LogTemp,Display,TEXT("Remains reloaded walker %d eaten %.2f, %.2f kg left, blood age %.1f"),i,Crowd[i].Eaten,Crowd[i].FleshLeft(),Crowd[i].BloodAge);
    if(Reload) {}
    else if(Done) {
        const V To=Flat(Rest-Player.Pos());
        if(To.Size()>40.) I.Move=Dir(To)*FMath::Clamp(To.Size()/260.,.25,.8);
        View.Yaw=FMath::FixedTurn(View.Yaw,(-To).Rotation().Yaw,Dt*90.);
    } else if(Time>1.8f) {
        const V To=Flat(C-Player.Pos());
        const double Reach=Player.FeedReach();
        if(To.Size()>Reach*.55) I.Move=Dir(To)*FMath::Clamp(To.Size()/260.,.25,.8);
        View.Yaw=FMath::FixedTurn(View.Yaw,To.Rotation().Yaw,Dt*90.);
        View.Pitch=FMath::FInterpConstantTo(View.Pitch,-24.,Dt,30.);
        Player.Facing=Dir(View.Vector());
        I.Feed=Feeding;
    }
    static const float Played[]={1.7f,4.f,7.f,10.f,14.f,19.f,25.f,32.f,41.f,55.f};
    // The reload pass also shows the remains in evening shade, at night,
    // and through a shower that rinses the open street.
    static const float Reloaded[]={2.5f,6.f,10.f,30.f,58.f};
    if(Reload&&Time>=4.f&&Time-Dt<4.f) Hour=18.9f;
    if(Reload&&Time>=8.f&&Time-Dt<8.f) Hour=23.f;
    if(Reload&&Time>=12.f&&Time-Dt<12.f) {Hour=15.2f;Rainfall=1.f;Wet=1.f;}
    const float* Stops=Reload?Reloaded:Played;
    const int32 Count=Reload?UE_ARRAY_COUNT(Reloaded):UE_ARRAY_COUNT(Played);
    static int Next=0,Sub=0,Hold=0;
    if(Next<Count&&Time>=Stops[Next]) {
        // Hold each view long enough for motion blur and the temporal
        // upscaler to settle after the cut, then take the picture.
        const bool Take=++Hold>=7;
        FString Tag=TEXT("shot");
        FParse::Value(FCommandLine::Get(),TEXT("StreetRemainsTag="),Tag);
        const TCHAR* Views[]={TEXT("game"),TEXT("close"),TEXT("low"),TEXT("kerb")};
        if(Sub==1) RouteEye=FRouteEye{C+V(-150,-160,135),(C-(C+V(-150,-160,135))).Rotation(),52.f};
        if(Sub==2) RouteEye=FRouteEye{C+V(170,110,48),(C+Up*-10-(C+V(170,110,48))).Rotation(),46.f};
        if(Sub==3) {
            const V Eye=Kerb+V(-190,140,150);
            RouteEye=FRouteEye{Eye,(Kerb-Eye).Rotation(),50.f};
        }
        if(Take) {
            const FString Folder=FPaths::ProjectSavedDir()/TEXT("Remains");
            IFileManager::Get().MakeDirectory(*Folder,true);
            FScreenshotRequest::RequestScreenshot(Folder/FString::Printf(TEXT("%s-%02d-%s.png"),*Tag,int(Stops[Next]),Views[Sub]),false,false);
            double Residue=0.;int32 Blood=0;
            for(const auto& [Film,Part]:Parts) if(Part.Kind==FPart::Stain&&Part.Finish==TEXT("blood")) {Residue+=Part.Residue;++Blood;}
            UE_LOG(LogTemp,Display,TEXT("Remains shot %.2f %s mass %.2f corpse %s eaten %.2f hour %.1f rain %.2f, %d blood stains at mean residue %.2f"),
                Time,Views[Sub],Player.Mass,*C.ToCompactString(),Meal.Eaten,Hour,Rainfall,Blood,Blood?Residue/Blood:0.);
            Hold=0;
            if(++Sub==4) {Sub=0;++Next;}
        }
    }
    if(Next>=Count) FPlatformMisc::RequestExit(false);
}
