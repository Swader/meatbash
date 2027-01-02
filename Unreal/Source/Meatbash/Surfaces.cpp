#include "Simulation.h"
#include "StreetOutfits.h"
#include "SupportAudit.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "Kismet/GameplayStatics.h"
#include "Engine/Texture2D.h"
#include "MaterialShared.h"
#include "Materials/Material.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "Physics/GenericPhysicsInterface.h"
#if WITH_EDITOR
#include "StaticMeshCompiler.h"
#endif
#include "Serialization/MemoryReader.h"


// The light occluded by an ankle follows the same solved foot as its
// load path. Keep the paint and asphalt underneath it in agreement.
void FStreet::RoadLight()
{
    static const FName Keys[]={TEXT("Sole0"),TEXT("Sole1"),TEXT("Sole2"),TEXT("Sole3"),TEXT("Sole4"),TEXT("Sole5"),TEXT("Sole6"),TEXT("Sole7"),TEXT("Sole8"),TEXT("Sole9"),TEXT("Sole10"),TEXT("Sole11"),TEXT("Sole12"),TEXT("Sole13")};
    static const FName AxisKeys[][2]={{TEXT("SoleAxis4"),TEXT("SoleAxis5")},{TEXT("SoleAxis11"),TEXT("SoleAxis12")}};
    const auto Road=RoadFilms();
    // Raised slabs share the occluded sky, not the water level,
    // fire reflection or travelling ripples on the carriageway.
    Mat* Paving[]={Surface(TEXT("paver")),Surface(TEXT("paverPatch")),Surface(TEXT("kerbFace"))};
    Mat* ShopFloor=Surface(TEXT("walk"));
    // Reflect the nearest burning engine using the actual water normal,
    // fire position and gas field. Other fires retain their diffuse light.
    Mat* NearestFire=nullptr;
    double Distance=DBL_MAX;
    for(const auto& [Hull,Car]:Coachwork) if(Car.Flames) {
        const double Range=V::DistSquared(Camera,Car.Flames->GetComponentLocation());
        if(Range<Distance) {Distance=Range;NearestFire=Cast<Mat>(Car.Flames->GetMaterial(0));}
    }
    for(Mat* M:Road) {
        M->SetScalarParameterValue(TEXT("StreetTime"),Time);
        M->SetScalarParameterValue(TEXT("FireHeat"),NearestFire?NearestFire->K2_GetScalarParameterValue(TEXT("Heat")):0.f);
        if(NearestFire) {
            M->SetVectorParameterValue(TEXT("FirePosition"),NearestFire->K2_GetVectorParameterValue(TEXT("Base")));
            M->SetVectorParameterValue(TEXT("FireWind"),NearestFire->K2_GetVectorParameterValue(TEXT("Draft")));
        }
    }
    // A four-pad form leaves one unused pair in the road material.
    // Keep the first walker beyond capacity to fade a contested pair
    // to zero at equal distance. Reordering two visible pairs has no
    // effect on the product of their projected solid angles.
    const FCreature* Actors[]={&Player,WatchingScout()?&Scout:&Rival};
    const int SparePairs=int(Actors[0]->UsesPads())+int(Actors[1]->UsesPads());
    struct FWalkerShade {const FPedestrian* Person=nullptr;double Merit=0.;} Near[3];
    const V Forward=Lens.Vector();
    if(SparePairs) for(const auto& H:Crowd) {
        if(H.Down||H.Escaped||!H.HasPose||H.LastSkinTime!=Time||!H.Model||!H.Model->IsVisible()) continue;
        const V Offset=H.Model->GetComponentLocation()-Camera;
        const double ShoeRange=Offset.Size();
        // Fade before the reduced-rate poses and the off-screen cull.
        const double Merit=(1650.-ShoeRange)*FMath::SmoothStep(.42,.72,(Offset|Forward)/FMath::Max(1.,ShoeRange));
        if(Merit<=Near[SparePairs].Merit) continue;
        int Rank=SparePairs;
        while(Rank&&Merit>Near[Rank-1].Merit) {Near[Rank]=Near[Rank-1];--Rank;}
        Near[Rank]={&H,Merit};
    }
    int Slot=0,WalkerIndex=0;
    for(const FCreature* G:Actors) {
        const bool Visible=G->Body&&G->Mass>0&&G->Hide&&G->Hide->IsVisible();
        const bool Padded=G->UsesPads();
        const double Radius=Visible?G->Radius():0.;
        const FScan* Tucked=Visible&&Padded&&G->Curl>0.f&&!G->Pose.IsEmpty()?&LoadScan(G->Anatomy)[0]:nullptr;
        for(int i=0;i<7;i++,Slot++) {
            FLinearColor Solid(0,0,0,0);
            if(Visible) {
                if(i==6) {
                    const V Center=G->Pos()+Up*(Radius*.13);
                    Solid=FLinearColor(Center.X,Center.Y,Center.Z,Radius*.921);
                } else if(i<(Padded?4:6)&&!((Padded?G->Severed:G->TendonCuts)&(1<<i))) {
                    const int Key=Padded?i+6:i;
                    if(G->Feet.IsValidIndex(Key)) {
                        const double Size=(Padded?.23:.14)*Radius;
                        V Center=G->Feet[Key]+Up*(Size-Radius*(Padded?.137:.064));
                        const auto* Plant=G->Plants.FindByPredicate([Key](const auto& Leg){return Leg.Index==Key;});
                        if(Plant) Center=Plant->Point+Plant->Normal*Size;
                        else if(Tucked&&G->Pose.Num()==Tucked->P.Num()&&!Tucked->Soles[i].IsEmpty()) {
                            // A tucked leg no longer updates its walking target.
                            // Use the sole in the rotating skin. One projection
                            // per point gives its actual height above the road.
                            const auto& PoseFrame=G->Hide->GetComponentTransform();
                            const V Vertical=PoseFrame.GetRotation().UnrotateVector(Up)*PoseFrame.GetScale3D();
                            double Bottom=DBL_MAX;
                            V Sum=V::ZeroVector;
                            for(int Id:Tucked->Soles[i]) {
                                const V& Vertex=G->Pose[Id];
                                Sum+=Vertex;
                                Bottom=FMath::Min(Bottom,Vertical|Vertex);
                            }
                            Center=PoseFrame.TransformPosition(Sum/Tucked->Soles[i].Num());
                            Center.Z=PoseFrame.GetTranslation().Z+Bottom+Size;
                        }
                        Solid=FLinearColor(Center.X,Center.Y,Center.Z,Size);
                    }
                }
            }
            FLinearColor SpanShade=FLinearColor::Transparent;
            if(Padded&&(i==4||i==5)) {
                const auto& Walk=Near[WalkerIndex];
                if(Walk.Person) {
                    Solid=Walk.Person->ShoeShade[i-4];
                    SpanShade=Walk.Person->ShoeAxis[i-4];
                    const double Height=Walk.Person->Model->GetComponentScale().Z;
                    Solid.A*=FMath::SmoothStep(0.,Height,Walk.Merit-Near[SparePairs].Merit);
                }
            }
            // Distance to the road is measured from the bottom of each
            // occluder. A giant's centre can be above the whole range
            // even with both heels planted. Fade over its own radius.
            const float AirGap=Solid.B-Solid.A-595.f;
            if(AirGap>0.f) {
                if(AirGap>=Solid.A) Solid=FLinearColor::Transparent;
                else Solid.A*=1.f-FMath::SmoothStep(0.f,Solid.A,AirGap);
            }
            for(Mat* M:Road) M->SetVectorParameterValue(Keys[Slot],Solid);
            for(Mat* M:Paving) M->SetVectorParameterValue(Keys[Slot],Solid);
            // The pavement gives way to the continuous block floor at
            // the door. Fade the lower end of each caster over one radius
            // before the underside of the first 23 cm storey slab.
            constexpr float SoffitZ=9.f+410.f-11.5f;
            FLinearColor Ground=Solid;
            const float LowEnd=Ground.B-Ground.A+FMath::Min(0.f,SpanShade.B);
            if(Ground.A>0.f&&LowEnd>SoffitZ-Ground.A)
                Ground.A*=1.f-FMath::SmoothStep(FMath::Max(9.f,SoffitZ-Ground.A),SoffitZ,LowEnd);
            ShopFloor->SetVectorParameterValue(Keys[Slot],Ground.A>0.f?Ground:FLinearColor::Transparent);
            if(i==4||i==5) {
                // Slots revert to spheres for six-foot forms. Clear
                // both their axes and any fully faded walking pair.
                if(Solid.A<=0.f) SpanShade=FLinearColor::Transparent;
                const auto& AxisKey=AxisKeys[Slot/7][i-4];
                for(Mat* M:Road) M->SetVectorParameterValue(AxisKey,SpanShade);
                for(Mat* M:Paving) M->SetVectorParameterValue(AxisKey,SpanShade);
                ShopFloor->SetVectorParameterValue(AxisKey,Ground.A>0.f?SpanShade:FLinearColor::Transparent);
            }
        }
        if(Padded) ++WalkerIndex;
    }
}

Mat* FStreet::Surface(const FString& Name)
{
    if(Name==TEXT("jacket")) return Surface(TEXT("cement"));
    if(Name==TEXT("lampTube")) return Surface(TEXT("mastIron"));
    if(Name==TEXT("roofVent")) return Surface(TEXT("iron"));
    if(Name==TEXT("ventCap")) return Surface(TEXT("ph_edge"));
    if(Mat** Old=Materials.Find(Name)) return *Old;
    if(Name==TEXT("shard")||Name==TEXT("splitGlass")||Name==TEXT("glassChip")) {
        auto* M=Mat::Create(Asset<UMaterialInterface>(TEXT("/Game/Street/FracturedGlass")),Pawn);
        Materials.Add(Name,M); Pawn->Assets.Add(M);
        if(Name==TEXT("splitGlass")) {
            M->SetVectorParameterValue(TEXT("Through"),M->K2_GetVectorParameterValue(TEXT("LipThrough")));
            M->SetVectorParameterValue(TEXT("Scatter"),M->K2_GetVectorParameterValue(TEXT("LipScatter")));
            M->SetScalarParameterValue(TEXT("Grain"),.142f);
            M->SetScalarParameterValue(TEXT("Haze"),M->K2_GetScalarParameterValue(TEXT("LipHaze")));
        } else if(Name==TEXT("glassChip")) {
            // Keep the original sheet finish on the two broad faces.
            // FracturedGlass shades the broken sides from the prism normals.
            M->SetScalarParameterValue(TEXT("Prism"),1.f);
            M->SetVectorParameterValue(TEXT("Scatter"),M->K2_GetVectorParameterValue(TEXT("Smoke")));
            M->SetScalarParameterValue(TEXT("Grain"),M->K2_GetScalarParameterValue(TEXT("SheetGrain")));
            M->SetScalarParameterValue(TEXT("Haze"),M->K2_GetScalarParameterValue(TEXT("SheetFilm")));
        }
        return M;
    }
    if(Name==TEXT("ClayCore")) {
        auto* M=Mat::Create(Asset<UMaterialInterface>(TEXT("/Game/Street/ClayCore")),Pawn);
        Materials.Add(Name,M); Pawn->Assets.Add(M);
        return M;
    }
    if(Name==TEXT("streetCanvas")) {
        auto* M=Mat::Create(Asset<UMaterialInterface>(TEXT("/Game/Street/StreetCanvas")),Pawn);
        Materials.Add(Name,M); Pawn->Assets.Add(M);
        return M;
    }
    if(Name.EndsWith(TEXT("_windscreen"))) {
        auto* M=Mat::Create(Asset<UMaterialInterface>(TEXT("/Game/Street/VehicleGlass")),Pawn);
        Materials.Add(Name,M); Pawn->Assets.Add(M);
        M->SetTextureParameterValue(TEXT("ColorMap"),Asset<UTexture2D>(TEXT("/Game/Street/")+Name.LeftChop(11)));
        return M;
    }
    if(Name==TEXT("crossing")||Name==TEXT("curbline")) {
        auto* M=Mat::Create(Asset<UMaterialInterface>(TEXT("/Game/Street/RoadPaint")),Pawn);
        Materials.Add(Name,M); Pawn->Assets.Add(M);
        if(Name==TEXT("curbline")) M->SetVectorParameterValue(TEXT("Pigment"),FLinearColor(.71f,.42f,.086f));
        M->SetVectorParameterValue(TEXT("Smooth"),FLinearColor(.243f,.243f,1));
        return M;
    }
    // Each scan carries its own diffuse, tangent normal and packed
    // occlusion, roughness and metallic textures, with an optional mask.
    const bool Roof=Name==TEXT("roofFelt")||Name==TEXT("roofPatch")||Name==TEXT("roofStone");
    const bool Footway=Name==TEXT("paver")||Name==TEXT("paverPatch")||Name==TEXT("kerbFace")||Name==TEXT("gutter");
    if(Name.StartsWith(TEXT("ph_"))||Name==TEXT("asphalt")||Roof||Footway) {
        const bool Lane=Name==TEXT("asphalt"),Drain=Name==TEXT("gutter");
        const FString Id=Name==TEXT("kerbFace")?TEXT("ph_edge"):Name==TEXT("gutter")?TEXT("ph_street"):
            Name==TEXT("paver")?TEXT("ph_slab"):Name==TEXT("paverPatch")?TEXT("ph_aggregate"):Name==TEXT("roofStone")?TEXT("ph_slab"):Name==TEXT("roofFelt")?TEXT("ph_street"):
            Name==TEXT("roofPatch")?TEXT("ph_edge"):Lane?TEXT("ph_street"):Name;
        const bool Plant=Id==TEXT("ph_beachgrass")||Id==TEXT("ph_iceplant")||Id==TEXT("ph_tuft");
        const TCHAR* Recipe=Plant?TEXT("/Game/Street/ScannedFoliage"):
            (Lane||Drain)?TEXT("/Game/Street/StreetAsphalt"):
            Footway?TEXT("/Game/Street/Footway"):TEXT("/Game/Street/ScannedSurface");
        auto* M=Mat::Create(Asset<UMaterialInterface>(Recipe),Pawn);
        Materials.Add(Name,M);Pawn->Assets.Add(M);
        FString Path=TEXT("/Game/Street/")+Id;
        M->SetTextureParameterValue(TEXT("Base"),Asset<UTexture2D>(Path));
        M->SetTextureParameterValue(TEXT("Grain"),Asset<UTexture2D>(Path+TEXT("_n")));
        M->SetTextureParameterValue(TEXT("Response"),Asset<UTexture2D>(Path+TEXT("_arm")));
        if(Plant) M->SetTextureParameterValue(TEXT("Veil"),Asset<UTexture2D>(Path+TEXT("_alpha")));
        if(Footway) {
            M->SetScalarParameterValue(TEXT("Repeat"),Drain?.62f:1.04f);
            if(!Drain) M->SetScalarParameterValue(TEXT("Film"),.29f);
            M->SetVectorParameterValue(TEXT("Tint"),Drain?FLinearColor(.51f,.54f,.56f):
                Name==TEXT("paverPatch")?FLinearColor(.28f,.291f,.32f):Name==TEXT("kerbFace")?
                FLinearColor(.47f,.46f,.43f):FLinearColor(.55f,.579f,.629f));
        }
        if(Roof) {
            const bool Stone=Name==TEXT("roofStone");
            M->SetScalarParameterValue(TEXT("Repeat"),Stone?6.7f:4.2f);
            M->SetScalarParameterValue(TEXT("Film"),.2f);
            M->SetScalarParameterValue(TEXT("Wet"),Wet*.77f);
            M->SetVectorParameterValue(TEXT("Tint"),Stone?FLinearColor(.43f,.42f,.39f):
                Name==TEXT("roofFelt")?FLinearColor(.56f,.59f,.61f):FLinearColor(.28f,.26f,.26f));
        }
        if(Lane) {
            // A blow replaces a Nanite tile with the same material on
            // procedural sections. Finish both shader variants at street
            // load so the first split never shows the editor grid.
            M->EnsureIsComplete();
            M->SetScalarParameterValue(TEXT("Repeat"),19.5f);
            M->SetScalarParameterValue(TEXT("Repairs"),.84f);
            M->SetVectorParameterValue(TEXT("Tint"),FLinearColor(.8f,1.03f,1.22f));
        }
        if(Lane||Drain) {
            M->SetScalarParameterValue(TEXT("Minimum"),.081f);
            M->SetVectorParameterValue(TEXT("FilmNormal"),FLinearColor(.028f,.028f,1));
        }
        if(Name==TEXT("ph_slab")) {
            M->SetScalarParameterValue(TEXT("Repeat"),5.9f);
            M->SetVectorParameterValue(TEXT("Tint"),FLinearColor(.47f,.564f,.66f));
        }
        if(Name==TEXT("ph_edge")) M->SetVectorParameterValue(TEXT("Tint"),FLinearColor(.56f,.49f,.421f));
        if(Name==TEXT("ph_brickgrit")) {
            M->SetVectorParameterValue(TEXT("Tint"),FLinearColor(.62f,.499f,.423f));
            M->SetScalarParameterValue(TEXT("Repeat"),1.9f);
        }
        if(Name==TEXT("ph_shore")) M->SetScalarParameterValue(TEXT("Repeat"),.39f);
        if(Name==TEXT("ph_aggregate")) M->SetVectorParameterValue(TEXT("Tint"),FLinearColor(.32f,.37f,.47f));
        return M;
    }
    const bool Flesh=Name==TEXT("membrane")||Name==TEXT("flexor")||Name==TEXT("boulder")||Name==TEXT("saffron")||Name==TEXT("brute")||Name==TEXT("ochre")||Name==TEXT("maw")||Name==TEXT("strider")||Name==TEXT("scout");
    const bool Facade=Name.StartsWith(TEXT("loft"))||Name.StartsWith(TEXT("factory"))||Name.StartsWith(TEXT("limestone"));
    const bool Window=Name.EndsWith(TEXT("_pane"));
    const bool VehiclePaint=Name==TEXT("coachEnamel")||Name==TEXT("cab")||Name==TEXT("van")||Name==TEXT("coach");
    const auto* Garment=StreetOutfit(Name);
    Mat* M=Mat::Create(Asset<UMaterialInterface>(Name==TEXT("walk")?TEXT("/Game/Street/StreetWalk"):Name==TEXT("cut")?TEXT("/Game/Street/StreetMeal"):Name==TEXT("log")?TEXT("/Game/Street/StreetTimber"):(Name==TEXT("leafLime")||Name==TEXT("leafElm")||Name==TEXT("leafOchre"))?TEXT("/Game/Street/StreetLeaves"):Garment?TEXT("/Game/Street/StreetWear"):VehiclePaint?TEXT("/Game/Street/CoachPaint"):Window?TEXT("/Game/Street/Shopfront"):Flesh?TEXT("/Game/Street/Flesh"):Name==TEXT("bough")?TEXT("/Game/Street/Canopy"):Facade?TEXT("/Game/Street/Facade"):TEXT("/Game/Street/Surface")),Pawn);
    Materials.Add(Name,M);
    if(Flesh) M->SetScalarParameterValue(TEXT("SkinSpecular"),Tune.SkinSpecular);
    Pawn->Assets.Add(M);
    FString Map=Name, Normal=TEXT("grit_n");
    FLinearColor Tint=FLinearColor::White;
    float Rough=.47f,Glow=0,Metal=0,Detail=.13f,Tile=1;
    auto Paint=[&](float R,float G,float B,float Gloss,float Light=0){
        Map=TEXT("cement"); Tint=FLinearColor(R,G,B); Rough=Gloss; Glow=Light; Detail=.05f;
    };
    if(Garment) {
        Rough=.69f;
        if(Garment->Detailed()) {
            Normal=Name+TEXT("_n");
            Detail=.96f;
            M->SetTextureParameterValue(TEXT("SurfaceMap"),Asset<UTexture2D>(TEXT("/Game/Street/")+Name+TEXT("_rm")));
            M->SetScalarParameterValue(TEXT("MapWeight"),.93f);
        }
    }
    if(Name==TEXT("rat")||Name==TEXT("cat")||Name==TEXT("dog")) {
        Normal=Name+TEXT("_n");Detail=.91f;Rough=.71f;
    }
    if(Name==TEXT("log")||Name==TEXT("barkPlank")) {Map=TEXT("bark");Normal=TEXT("bark_n");Detail=.78f;}
    if(Name==TEXT("enamel")) {Paint(.061f,.245f,.177f,.32f);Metal=.24f;}
    if(Name==TEXT("brass")) {Paint(.58f,.33f,.112f,.31f);Metal=.76f;Normal=TEXT("cement_n");Detail=.12f;}
    if(Name==TEXT("blind")) {Paint(.64f,.68f,.57f,.51f);Detail=.16f;}
    if(Name==TEXT("opal")) Paint(1.13f,.64f,.29f,.19f,5.7f);
    if(Name==TEXT("stainless")) {Paint(.57f,.585f,.59f,.265f);Metal=.86f;Normal=TEXT("cement_n");Detail=.056f;}
    if(Name==TEXT("wroughtIron")) {Paint(.232f,.194f,.159f,.52f);Metal=.72f;Normal=TEXT("cement_n");Detail=.23f;}
    if(Name==TEXT("sewerIron")) {Paint(.417f,.361f,.29f,.51f);Metal=.53f;Normal=TEXT("cement_n");Detail=.27f;}
    if(Name==TEXT("vaultSteel")) {Paint(.742f,.697f,.572f,.54f);Metal=.56f;Normal=TEXT("cement_n");Detail=.18f;}
    if(Name==TEXT("castIron")) {Paint(.084f,.073f,.062f,.43f);Metal=.55f;Normal=TEXT("cement_n");Detail=.39f;}
    if(Name==TEXT("drainBed")) {Paint(.012f,.009f,.006f,.86f);}
    if(Name==TEXT("rubber")||Name==TEXT("cableJacket")) Paint(.054f,.049f,.043f,.66f);
    if(Name==TEXT("roller")) {
        Map=TEXT("repair");Tint=FLinearColor(1.13f,1.19f,1.28f);
        Metal=.41f;Rough=.39f;Normal=TEXT("cement_n");Detail=.11f;
    }
    if(Name==TEXT("iron")) {Paint(.39f,.42f,.43f,.46f);Metal=.49f;Normal=TEXT("cement_n");Detail=.21f;}
    if(Name==TEXT("cistern")||Name==TEXT("cisternPlate")||Name==TEXT("tankLid")) {
        Paint(.64f,.83f,.84f,.39f);Metal=.43f;Normal=TEXT("cement_n");Detail=.43f;Tile=3;
    }
    if(Name==TEXT("hydrant")) {Paint(.823f,.059f,.027f,.44f);Metal=.29f;Normal=TEXT("cement_n");Detail=.32f;Tile=3.1f;}
    if(Name==TEXT("valveIron")) {Paint(.217f,.158f,.123f,.51f);Metal=.68f;Normal=TEXT("cement_n");Detail=.56f;Tile=4.2f;}
    if(Name==TEXT("mastIron")) {Paint(.232f,.239f,.223f,.49f);Metal=.54f;Normal=TEXT("cement_n");Detail=.22f;}
    if(Name==TEXT("lampHead")) {Paint(.39f,.42f,.43f,.46f);Metal=.49f;Normal=TEXT("cement_n");Detail=.21f;}
    if(Name==TEXT("streetLensOff")) {Paint(1.12f,.85f,.52f,.26f);Metal=.21f;}
    if(Name==TEXT("gravel")) {Map=TEXT("cement"); Normal=TEXT("cement_n");Detail=1.28f;Rough=.86f;Tint=FLinearColor(.71f,.64f,.53f);}
    if(Name==TEXT("oxidized")) {Paint(.26f,.13f,.069f,.5f);Metal=.66f;}
    // A chipped lip scatters along many glass-air interfaces. A
    // polished metal response reflects the unlit room at this angle.
    const bool Frosted=Name==TEXT("glint");
    if(Frosted) {Tint=FLinearColor(.74f,.86f,.89f);Rough=.27f;Glow=.06f;Detail=.05f;}
    if(Name==TEXT("glass")) {Paint(.055f,.105f,.15f,.11f);Metal=.55f;}
    if(Name==TEXT("grabRail")) {Paint(2.48f,1.217f,.127f,.32f);Metal=.22f;}
    if(Name==TEXT("coachEnamel")) {
        Paint(1.34f,1.31f,1.24f,.238f);
        Detail=.078f;
        Metal=.207f;
    }
    if(Name==TEXT("stripe")) Paint(1.38f,1.32f,1.14f,.36f);
    if(Name==TEXT("seatTrim")||Name==TEXT("upholstery")) {
        const bool Trim=Name==TEXT("seatTrim");
        Map=TEXT("Twill");Normal=TEXT("Twill_n");
        Tint=Trim?FLinearColor(1.33f,1.56f,1.79f):FLinearColor(.81f,1.01f,1.24f);
        Detail=.34f;Tile=3.f;Rough=Trim?.61f:.73f;
    }
    if(Name==TEXT("cabLight")) Paint(.93f,.74f,.43f,.32f,1.08f);
    if(Name==TEXT("yellow")) {Paint(1.56f,.714f,.067f,.249f); Detail=.025f;Metal=.167f;}
    if(Name==TEXT("cabPaint")) {Paint(1.47f,.666f,.066f,.197f);Detail=.041f;Metal=.243f;}
    if(Name==TEXT("lamp")||Name==FSite::WarmTube||Name==FSite::CoolTube) {
        Paint(2,1.36f,.74f,.18f,12);
        if(Name!=TEXT("lamp")) {
            // Match the source spectrum without lifting its luminance.
            const FLinearColor Hue=FSite::TubeColour(Name==FSite::CoolTube);
            Tint=Hue*(Tint.GetLuminance()/Hue.GetLuminance());
            Tint.A=1.f;
            Glow*=Tune.ShopLight;
        }
    }
    if(Name==TEXT("leafCopper")) {Paint(.81f,.293f,.027f,.44f);Detail=.77f;}
    if(Name==TEXT("leafRot")) {Paint(.29f,.138f,.03f,.42f);Detail=.71f;}
    if(Name==TEXT("receipt")) {Paint(.94f,.843f,.633f,.77f);Detail=.43f;}
    if(Name==TEXT("leafElm")) {Paint(.12f,.269f,.038f,.46f);Tile=6.f;Detail=.29f;}
    if(Name==TEXT("leafLime")) {Paint(.31f,.483f,.068f,.53f);Tile=5.f;Detail=.35f;}
    if(Name==TEXT("leafOchre")) {Paint(.45f,.211f,.019f,.49f);Tile=5.f;Detail=.31f;}
    if(Name==TEXT("streetLens")) {Paint(1.12f,.85f,.52f,.26f);Metal=.21f;}
    if(Name==TEXT("cherry")) Paint(2,.038f,.008f,.13f,24);
    if(Name==TEXT("mint")) Paint(.14f,2,.84f,.14f,16);
    if(Name==TEXT("honey")) Paint(2,.78f,.11f,.14f,15);
    if(Name==TEXT("aqua")) Paint(.06f,.81f,2,.12f,19);
    if(Name==TEXT("oxblood")) Paint(.82f,.022f,.012f,.51f);
    if(Name==TEXT("bottle")) Paint(.021f,.23f,.128f,.71f);
    if(Name==TEXT("marine")) Paint(.016f,.119f,.41f,.68f);
    if(Name==TEXT("canvas")) Paint(1.05f,.92f,.63f,.73f);
    if(Name==TEXT("signal")) Paint(2,.035f,.01f,.16f,17);
    if(Name==TEXT("rain")) Paint(.46f,.61f,.8f,.08f,.65f);
    // Liquid blood has no tissue texture: a deep, glossy red that
    // reads almost black where it is thick.
    if(Name==TEXT("blood")) {Paint(.2f,.0062f,.0045f,.075f);Detail=.02f;}
    // A torn opening in clothing shows flesh under a coat of blood.
    if(Name==TEXT("wound")) {
        Map=TEXT("cut");Normal=TEXT("cut_n");Detail=.3f;Rough=.12f;
        Tint=FLinearColor(.075f,.009f,.007f);
    }
    if(Window) {
        // The head uses the lit facade. The pane also carries the tiled skirt.
        Map=Name.LeftChop(5); Rough=.14f;Detail=.042f;
    }
    if(Name==TEXT("compressor")||Name==TEXT("booth")||Name==TEXT("tabletop")) Paint(.38f,.31f,.29f,.42f);
    if(Name==TEXT("display")||Name==TEXT("register")) {Paint(.22f,.19f,.15f,.46f);Metal=.34f;}
    if(Name==TEXT("shelfIvory")) {
        Paint(.91f,.835f,.662f,.398f);Metal=.083f;Normal=TEXT("cement_n");Detail=.095f;Tile=3.f;
    }
    if(Name==TEXT("Grocery")) {Glow=.019f;Rough=.412f;Detail=.035f;}
    if(Name.StartsWith(TEXT("stock"))) {
        int Row=FCString::Atoi(*Name.Right(1));
        Map=TEXT("market");Glow=.048f;Rough=.33f;
        M->SetVectorParameterValue(TEXT("Offset"),FLinearColor(Row%2?.085:.625,.615+.126*(Row/2),0));
        Tile=.221f;
    }
    if(Name==TEXT("graft")) {Map=TEXT("brute");Normal=TEXT("brute_n");Detail=1.13f;Rough=.22f;Tint=FLinearColor(.91f,.42f,.48f);}
    if(Name==TEXT("pulse")) {Map=TEXT("cut");Normal=TEXT("cut_n");Detail=1.34f;Glow=0;Rough=.43f;Tint=FLinearColor(.56f,.29f,.19f);}
    if(Name==TEXT("teal")) {Map=TEXT("cords");Tint=FLinearColor(.07f,2.4f,2.1f);Normal=TEXT("cords_n");Detail=.84f;Rough=.17f;}
    if(Name==TEXT("fascia")) {Normal=TEXT("muscle_n");Detail=.8f;Rough=.26f;Tint=FLinearColor(.87f,.49f,.41f);}
    if(Name==TEXT("membrane")) {
        Map=TEXT("muscle");Normal=TEXT("cords_n");Detail=.84f;Rough=.34f;
        Tint=FLinearColor(.52f,.31f,.41f);
        M->SetScalarParameterValue(TEXT("Fibre"),.43f);
        M->SetScalarParameterValue(TEXT("FibrousRoughness"),.36f);
    }
    if(Name==TEXT("flexor")) {
        Map=TEXT("muscle");Normal=TEXT("muscle_n");Detail=1.22f;Rough=.354f;
        Tint=FLinearColor(.59f,.42f,.43f);
        M->SetVectorParameterValue(TEXT("Scatter"),FLinearColor(.61f,.171f,.099f));
        M->SetScalarParameterValue(TEXT("TendonRough"),.27f);
        M->SetScalarParameterValue(TEXT("Density"),.82f);
        M->SetScalarParameterValue(TEXT("Fibre"),.274f);
        M->SetScalarParameterValue(TEXT("FibrousRoughness"),.28f);
    }
    if(Name==TEXT("sinew")) {Map=TEXT("muscle");Normal=TEXT("muscle_n");Detail=.8f;Rough=.21f;}
    if(Name==TEXT("cut")) {Normal=TEXT("cut_n");Detail=.7f;Rough=.19f;}
    if(Name==TEXT("boulder")||Name==TEXT("saffron")) {
        Normal=TEXT("muscle_n");Detail=1.02f;Rough=.39f;M->SetScalarParameterValue(TEXT("Fibre"),.47f);
        Tint=Name==TEXT("boulder")?FLinearColor(.94f,1.39f,1.47f):FLinearColor(.71f,.49f,.24f);
    }
    if(Name==TEXT("brute")||Name==TEXT("ochre")||Name==TEXT("maw")||Name==TEXT("strider")||Name==TEXT("scout")) {
        if(Name==TEXT("scout")) Map=TEXT("strider");
        Normal=Map+TEXT("_n");Detail=1.24f;Rough=.397f;
        M->SetTextureParameterValue(TEXT("SurfaceMap"),Asset<UTexture2D>(TEXT("/Game/Street/")+Map+TEXT("_rm")));
        M->SetScalarParameterValue(TEXT("MapWeight"),.56f);
        M->SetScalarParameterValue(TEXT("FibrousRoughness"),.304f);
        M->SetScalarParameterValue(TEXT("FreshCut"),.17f);
        M->SetScalarParameterValue(TEXT("Fibre"),.116f);
        M->SetVectorParameterValue(TEXT("Scatter"),FLinearColor(.61f,.171f,.099f));
        M->SetScalarParameterValue(TEXT("Density"),.821f);
        M->SetScalarParameterValue(TEXT("Amplitude"),.132f);
        Tint=Name==TEXT("brute")?FLinearColor(.679f,.641f,.698f):FLinearColor(.99f,.77f,.46f);
        if(Name==TEXT("maw")) Tint=FLinearColor(.83f,.68f,.64f);
        if(Name==TEXT("strider")) {
            Tint=FLinearColor(.53f,.409f,.48f);
            M->SetScalarParameterValue(TEXT("Fibre"),.19f);
            M->SetVectorParameterValue(TEXT("TendonDye"),FLinearColor(.64f,.49f,.52f));
        } else M->SetVectorParameterValue(TEXT("TendonDye"),Tint*FLinearColor(.562f,.514f,.648f));
        if(Name==TEXT("scout")) {
            Tint=FLinearColor(.059f,.37f,.48f);
            M->SetVectorParameterValue(TEXT("TendonDye"),FLinearColor(.057f,.41f,.59f));
            M->SetVectorParameterValue(TEXT("FasciaTint"),FLinearColor(.12f,.45f,.51f));
            M->SetVectorParameterValue(TEXT("Scatter"),FLinearColor(.16f,.31f,.42f));
            M->SetScalarParameterValue(TEXT("Fibre"),.103f);
            M->SetScalarParameterValue(TEXT("Density"),.89f);
        }
    }
    if(Name==TEXT("walk")||Name==TEXT("brick")||Name==TEXT("bark")||Name==TEXT("cement")) {
        Normal=Name+TEXT("_n"); Detail=.78f;
        if(Name==TEXT("walk")) {Tile=7; Tint=FLinearColor(.175f,.148f,.127f);}
    }
    float Repeats=Tile;
    if(Facade) {
        const bool Broken=Name.EndsWith(TEXT("_cold"));
        const FString Id=Broken?Name.LeftChop(5):Name;
        Normal=TEXT("brick_n"); Detail=.24f;Rough=.78f;
        if(FChar::IsDigit(Id[Id.Len()-1])) {
            Map=Id.LeftChop(1);
            Repeats=FCString::Atoi(*Id.Right(1));
        }
        M->SetVectorParameterValue(TEXT("Bays"),FLinearColor(Map==TEXT("factory")?5:6,3,0));
        M->SetVectorParameterValue(TEXT("Recess"),FLinearColor(Map==TEXT("factory")?.335f:Map==TEXT("limestone")?.314f:.166f,.307f,0));
        M->SetVectorParameterValue(TEXT("RailPixels"),FPart::RailPixels(Map));
        M->SetScalarParameterValue(TEXT("LightPhase"),Repeats*.337f+(Map==TEXT("loft")?.036f:.91f));
    }
    if(Name.EndsWith(TEXT("_closed"))) {
        Map=Name.LeftChop(7);Tint=FLinearColor(.26f,.31f,.37f);Rough=.29f;
    }
    if(Name==TEXT("market")||Name==TEXT("bakery")||Name==TEXT("diner")||Name==TEXT("repair")||Name==TEXT("pharmacy")) {Glow=.044f;Rough=.38f;}
    if(Name==TEXT("cab")||Name==TEXT("coach")||Name==TEXT("van")) {Rough=.265f;Metal=.24f;Detail=.036f;}
    M->SetTextureParameterValue(TEXT("ColorMap"),Asset<UTexture2D>(
        Frosted?FString(TEXT("/Engine/EngineResources/WhiteSquareTexture")):TEXT("/Game/Street/")+Map));
    M->SetTextureParameterValue(TEXT("Grain"),Asset<UTexture2D>(TEXT("/Game/Street/")+Normal));
    M->SetVectorParameterValue(TEXT("Detail"),FLinearColor(Detail,Detail,1));
    M->SetVectorParameterValue(TEXT("Tile"),FLinearColor(Tile,Name.StartsWith(TEXT("stock"))?.125:Repeats,0));
    M->SetVectorParameterValue(TEXT("Tint"),Tint);
    M->SetScalarParameterValue(TEXT("Rough"),Rough);
    M->SetScalarParameterValue(TEXT("Metal"),Metal);
    M->SetScalarParameterValue(TEXT("Glow"),Glow);
    if(Facade||Map==TEXT("bark")||Name==TEXT("mastIron")||Name==TEXT("cableJacket")) {
        // A newly exposed piece can be created between weather ticks.
        Exteriors.Add_GetRef({M,Rough,Facade&&!Name.EndsWith(TEXT("_cold"))}).Moisten(Wet);
    }
    return M;
}

void FStreet::ThawDebris(UPrimitiveComponent* Body)
{
    if(!SettledPieces.Remove(Body)) return;
    auto& Piece=Parts.FindChecked(Body);
    Piece.QuietFrames=0;
    Piece.QuietGravity=0.f;
    Body->SetSimulatePhysics(true);
    Body->SetUseCCD(true);
    Body->SetNotifyRigidBodyCollision(true);
    World->GetPhysicsScene()->UnRegisterForCollisionEvents(Body);
    Body->WakeRigidBody();
    for(auto& Stream:Bursts) Stream.Invalidate(Body->Bounds.GetBox());
}

void FStreet::SettleDebris(float Dt)
{
    // Close to a creature retain dynamic contact and the full reach
    // of the heave. Farther away only quiet pieces with a stationary
    // bearing may leave the active pile. Keep the original hull in place.
    struct FReach {V Point; double RangeSq;};
    TArray<FReach,TInlineAllocator<3>> Living;
    for(auto* G:{&Player,&Rival,&Scout}) if(G->Body)
        Living.Add({G->Pos(),FMath::Square(FMath::Max(G==&Player?PickupReach:0.,3.*G->FreeRadius()+42.))});
    auto InReach=[&](const FBox& Bounds) {
        for(const auto& G:Living) if(Bounds.ComputeSquaredDistanceToPoint(G.Point)<=G.RangeSq) return true;
        return false;
    };
    TArray<UPrimitiveComponent*,TInlineAllocator<32>> Waking;
    for(const auto& [Body,Seat]:SettledPieces) {
        FTransform Base;
        if(Seat.Hit||InReach(Body->Bounds.GetBox())||
           !AttachmentFrame(Seat.Support.Get(),Seat.Instance,Base)||!Base.Equals(Seat.Base,.005))
            Waking.Add(Body);
    }
    for(auto* Body:Waking) ThawDebris(Body);
    // Count quiet frames after the solve so a launch always gets a step.
    struct FCandidate {UPrimitiveComponent* Body; double Speed;};
    TArray<FCandidate,TInlineAllocator<128>> Quiet;
    int32 Active=0;
    for(auto& [Body,Piece]:Parts) {
        if(!Body->IsSimulatingPhysics()) continue;
        const bool Awake=Body->IsAnyRigidBodyAwake();
        // Other live bodies such as scraps of flesh share the budget,
        // but only inert debris can be put to sleep here.
        Active+=Awake;
        if(Piece.Kind!=FPart::Loose&&Piece.Kind!=FPart::FallingSpan) continue;
        const V Speed=Awake?Body->GetPhysicsLinearVelocity():V::ZeroVector;
        const V Spin=Awake?Body->GetPhysicsAngularVelocityInRadians():V::ZeroVector;
        // A broad slab can gain speed as its support gives way during
        // a substep. Keep its continuous sweep through the entire fall.
        // A held object can be launched before the next solve.
        const bool Fast=Body==Held||Speed.Size()+.5*Piece.Size.Size()*Spin.Size()>=Tune.DebrisSpeed;
        const bool Notify=Fast||Piece.Size.GetMax()>=Tune.DebrisSize;
        if(Body->BodyInstance.bUseCCD!=Notify) Body->SetUseCCD(Notify);
        if(Body->BodyInstance.bNotifyRigidBodyCollision!=Notify) {
            Body->SetNotifyRigidBodyCollision(Notify);
            if(Notify) World->GetPhysicsScene()->UnRegisterForCollisionEvents(Body);
        }
        // Angular motion counts at the edge, so a gently rotating can
        // can settle while a long beam at the same spin keeps falling.
        const double Motion=FMath::Max(Speed.Size(),Spin.Size()*.5*Piece.Size.Size());
        if(Fast||Motion>2.5*Tune.DebrisRest||Body==LaunchedDebris.Get()||
            BrickJoints.Contains(Body)||Piece.FabricCanopy()) {
            Piece.QuietFrames=0;
            Piece.QuietGravity=0.f;
            continue;
        }
        // At the apex of a flight several frames can look stationary.
        // Require enough time that free fall would have crossed the
        // entire quiet velocity band, including in slow motion.
        if(Piece.QuietFrames) Piece.QuietGravity+=Dt*Tune.Gravity;
        if(Piece.QuietFrames<255) ++Piece.QuietFrames;
        if(Piece.QuietFrames>=Tune.DebrisFrames&&Piece.QuietGravity>5.*Tune.DebrisRest)
            Quiet.Add({Body,Motion});
    }
    if(Active>Tune.DebrisLimit) Quiet.Sort([](const FCandidate& A,const FCandidate& B){return A.Speed<B.Speed;});
    // Damage for the completed solve is consumed at the next tick.
    // Preserve the dynamic mass and inertia for all pending loads.
    TSet<UPrimitiveComponent*> Loaded;
    if(!Quiet.IsEmpty()) for(const auto& Hit:Contacts) Loaded.Add(Hit.Object);
    for(const FCandidate& Entry:Quiet) {
        if(Active<=Tune.DebrisLimit&&Entry.Speed>Tune.DebrisRest) continue;
        auto* Body=Entry.Body;
        const bool Awake=Body->IsAnyRigidBodyAwake();
        if(Awake) {
            Body->PutRigidBodyToSleep();
            --Active;
        }
        const auto Box=Body->Bounds.GetBox();
        if(InReach(Box)||Loaded.Contains(Body)) continue;
        // A ray must find something already carrying this piece. Never
        // anchor an unsupported slab, a driven prop or a swinging cable.
        auto& Piece=Parts.FindChecked(Body);
        // A sleeping frame can still spill a load or break under the
        // next falling floor. Keep those receivers in the solver so
        // the first impulse reaches ShiftStock and ProcessContacts.
        if(Piece.Kind==FPart::FallingSpan||Piece.Finish==TEXT("rubber")||Piece.CanopyFitting()) continue;
        if(const auto* Stock=Displays.Find(Body);Stock&&!Stock->Items.IsEmpty()) continue;
        const V From=Body->GetCenterOfMass();
        const auto Below=Trace(From,V(From.X,From.Y,Box.Min.Z-3.),0.f,Body);
        auto* Floor=Below.GetComponent();
        FTransform Base;
        if(!Below.IsValidBlockingHit()||Below.ImpactNormal.Z<.45||
           !AttachmentFrame(Floor,Below.Item,Base)||Floor->IsSimulatingPhysics()) continue;
        // A fixed seat is a receiver, never a new striking body.
        // The moving side reports any subsequent hard hit.
        Body->SetNotifyRigidBodyCollision(false);
        Body->SetUseCCD(false);
        Body->SetSimulatePhysics(false);
        SettledPieces.Add(Body,{Floor,Base,Below.Item});
        for(auto& Stream:Bursts) Stream.Invalidate(Box);
    }
}

void FStreet::Solid(UPrimitiveComponent* C,bool Sim,float Kg,ECollisionResponse CameraResponse)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_Solid);
#if WITH_EDITOR
    // A compiling static mesh cannot create a physics actor. Resolve
    // only this dynamic receiver before registration so initial motion
    // and constraints have a live body to act on, including at reload.
    if(Sim) if(auto* Static=Cast<Mesh>(C)) {
        if(UStaticMesh* AssetMesh=Static->GetStaticMesh();AssetMesh&&AssetMesh->IsCompiling())
            FStaticMeshCompilingManager::Get().FinishCompilation({AssetMesh});
    }
#endif
    if(Sim) {
        auto& Receiver=RigidReceivers.FindOrAdd(C);
        if(Parts.Contains(C)) {
            for(auto& Stream:Bursts) Stream.Invalidate(C->Bounds.GetBox());
            // An unbolted landing has an actual start pose even when
            // its first movement occurs during this very step.
            if(C->IsRegistered()&&
               C->IsPhysicsCollisionEnabled()&&!C->IsSimulatingPhysics())
                FPhysicsCommand::ExecuteRead(World->GetPhysicsScene(),[&]() {
                    Receiver.ReadLocked(C->BodyInstance,Frame-1);
                });
        }
    }
    // Pedestrians steer from live scene queries and support traces.
    // Publishing every loose bottle and shard to the navigation octree
    // repeats that work on every physics transform.
    C->SetCanEverAffectNavigation(false);
    C->SetCollisionProfileName(Sim?TEXT("PhysicsActor"):TEXT("BlockAllDynamic"));
    C->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    FCollisionResponseContainer Responses(ECR_Block);
    Responses.SetResponse(ECC_Camera,CameraResponse);
    C->SetCollisionResponseToChannels(Responses);
    C->SetGenerateOverlapEvents(false);
    if(Sim) {
        C->SetSimulatePhysics(true);
        C->SetMassOverrideInKg(NAME_None,Kg,true);
        C->SetUseCCD(true);
        C->SetNotifyRigidBodyCollision(true);
    }
    if(!C->IsRegistered()) C->RegisterComponentWithWorld(World,FractureBatch);
    if(C->BodyInstance.bNotifyRigidBodyCollision) {
        // Keep Chaos event generation. CollectContacts handles these
        // notifications once per solver frame for every street body.
        World->GetPhysicsScene()->UnRegisterForCollisionEvents(C);
    }
}

// Publish decorative meshes here. For physical parts Solid registers
// the component once with the final profile, geometry and material.
Mesh* FStreet::Shape(const FString& Type,const FString& Finish,V Pos,V Size,Rot R)
{
    auto* M=PrepareShape(Type,Finish,Pos,Size,R);
    M->RegisterComponent();
    return M;
}

Mesh* FStreet::PrepareShape(const FString& Type,const FString& Finish,V Pos,V Size,Rot R)
{
    auto* M=NewObject<Mesh>(Pawn);
    M->SetMobility(EComponentMobility::Movable);
    M->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    if(Size.GetMax()<55||Type==TEXT("Plane")) M->SetAffectDistanceFieldLighting(false);
    // Loose parts number in the thousands. As ordinary meshes each one is
    // drawn into the shadow map of every light it touches, and moving ones
    // overflow the virtual shadow map's marking queue. The city's Nanite
    // copies keep the same geometry, UVs and collision. Only use them with
    // materials already compiled for Nanite; glass and film stay raster.
    auto* Finishing=Surface(Finish);
    const UMaterial* Base=Finishing?Finishing->GetMaterial():nullptr;
    const bool Clusters=(Type==TEXT("Cube")||Type==TEXT("Cylinder"))&&Base&&Base->GetUsageByFlag(MATUSAGE_Nanite)&&
        IsOpaqueOrMaskedBlendMode(Finishing->GetBlendMode());
    M->SetStaticMesh(Asset<UStaticMesh>((Clusters?TEXT("/Game/Street/Street"):TEXT("/Engine/BasicShapes/"))+Type));
    M->SetMaterial(0,Finishing);
    M->SetWorldTransform(FTransform(R,Pos,Size/100));
    return M;
}

Batch* FStreet::Group(const FString& Name,const FString& Type,bool Collision)
{
    FString Key=Name+Type+(Collision?TEXT("solid"):TEXT("surface"));
    if(auto Old=Batches.Find(Key)) return *Old;
    Batch* B=Component<Batch>();
    // Large city batches share one conservative visible-instance buffer
    // across every shadowed light and mip when rendered as ordinary meshes.
    // Send the opaque blocks through Nanite's cluster culler. Rain and lane
    // paint retain their dynamic and translucent materials.
    const bool Clusters=(Type==TEXT("Cube")||Type==TEXT("Cylinder"))&&Name!=TEXT("rain");
    B->SetMaterial(0,Surface(Name));
    if(Type.StartsWith(TEXT("/Game/"))) B->SetStaticMesh(Asset<UStaticMesh>(Type));
    else B->SetStaticMesh(Asset<UStaticMesh>((Clusters?TEXT("/Game/Street/Street"):TEXT("/Engine/BasicShapes/"))+Type));
    B->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    if(Collision) Solid(B,false);
    else {
        B->SetAffectDistanceFieldLighting(false);
        B->SetCullDistances(13500,16000);
    }
    Batches.Add(Key,B);
    return B;
}
int FStreet::Place(Batch* B,V P,V Size,Rot R) {return B->AddInstance(FTransform(R,P,Size/100),true);}

// Open and closed poses share face order up to the shoulder cap.
// Keep each vertex once per complete batch in first-use order.
void FScan::BindFans(const TArray<int32>& Weld)
{
    const int32 Points=Weld.Num();
    TArray<int32> Cursor;
    Cursor.Init(0,Points);
    for(int i:Index) Cursor[Weld[i]]++;
    Fan.SetNum(Points);
    int32 Base=0;
    for(int i=0;i<Points;i++) {
        const int Vertex=Weld[i];
        if(Vertex!=i) {Fan[i]=Fan[Vertex];continue;}
        const int End=Base+Cursor[i];
        Fan[i]=FIntPoint(Base,End);
        Cursor[i]=Base;Base=End;
    }
    Adjacent.SetNumUninitialized(Index.Num());
    for(int i=0;i<Index.Num();i++) Adjacent[Cursor[Weld[Index[i]]]++]=i/3;
    // Keep a circular list of the UV copies actually used by faces.
    // A fan usually has six triangles but only one position to move.
    Cursor.Init(INDEX_NONE,Points);
    NextCopy.Init(INDEX_NONE,Points);
    for(int i:Index) if(NextCopy[i]==INDEX_NONE) {
        int32& First=Cursor[Weld[i]];
        if(First==INDEX_NONE) First=i;
        else NextCopy[i]=NextCopy[First];
        NextCopy[First]=i;
    }
    // Wire and plate release both use the welded neighbourhood.
    check(P.Num()==Points);
    StretchOffset.Reset();
    StretchEdges.Reset();
    StretchOffset.Reserve(Points+1);
    StretchEdges.Reserve(Index.Num());
    for(int i=0;i<Points;++i) {
        const int Start=StretchEdges.Num();
        StretchOffset.Add(Start);
        for(int k=Fan[i].X;k<Fan[i].Y;++k) {
            const int First=3*Adjacent[k];
            for(int j=First;j<First+3;++j) {
                const int Other=Index[j];
                if(Fan[Other]==Fan[i]) continue;
                // Keep atlas copies distinct. Even on a welded seam their
                // positions and material relief have individual storage.
                int Edge=Start;
                while(Edge<StretchEdges.Num()&&StretchEdges[Edge].Vertex!=Other) ++Edge;
                if(Edge==StretchEdges.Num())
                    StretchEdges.Add({V::DistSquared(P[i],P[Other]),Other,0,0});
                ++StretchEdges[Edge].Closed;
                if(First<Extended.Num()) ++StretchEdges[Edge].Open;
            }
        }
    }
    StretchOffset.Add(StretchEdges.Num());
}

void FScan::BindSweeps()
{
    TArray<int32> Seen;
    Seen.Init(INDEX_NONE,P.Num());
    SweepStart.Reset();
    SweepCorners.Reset();
    SweepStart.Add(0);
    auto AddCorner=[&](int Id) {
        if(Seen[Id]==SweepStart.Num()) return;
        Seen[Id]=SweepStart.Num();
        SweepCorners.Add(Id);
    };
    for(int First=0;First+SweepBatch<=Index.Num();First+=SweepBatch) {
        for(int i=First;i<First+SweepBatch;++i) AddCorner(Index[i]);
        SweepStart.Add(SweepCorners.Num());
    }
    // The leg list is not contiguous in the whole-skin triangle order.
    // Keep distinct batches but use the same corner cache and marks.
    for(int k=0;k<4;++k) {
        FoldStart[k]=SweepStart.Num()-1;
        const auto& Faces=LimbFaces[k];
        for(int First=0;First<Faces.Num();First+=FoldBatch) {
            const int Stop=FMath::Min(First+FoldBatch,Faces.Num());
            for(int j=First;j<Stop;++j) for(int t=0;t<3;++t) AddCorner(Index[Faces[j]+t]);
            SweepStart.Add(SweepCorners.Num());
        }
    }
}

TConstArrayView<int32> FScan::StrokeCorners(int First,int Common) const
{
    // At most one partial group. Read its exact prefix so the cap
    // can't enlarge the bound when the shoulder has just opened.
    if(Common-First<SweepBatch) return MakeConstArrayView(Index).Slice(First,Common-First);
    return SweepGroup(First/SweepBatch);
}

void FScan::LoadRoots(const FString& Path)
{
    TArray<uint8> Binding;
    if(!FFileHelper::LoadFileToArray(Binding,*Path)) UE_LOG(LogTemp,Fatal,TEXT("Missing binding %s"),*Path);
    FMemoryReader Ar(Binding);
    int32 Points,Indices,Count;
    Ar<<Points<<Indices<<Count;
    if(Points!=P.Num()||Indices!=Index.Num()||(Count!=7&&Count!=1))
        UE_LOG(LogTemp,Fatal,TEXT("Mismatched binding %s"),*Path);
    TArray<int8> Port;
    Port.Init(-1,Indices/3);
    for(int k=0;k<Count;k++) {
        TArray<int32> Disk;
        auto& Rim=Rims.AddDefaulted_GetRef();
        Ar<<Disk<<Rim;
        if(Ar.IsError()||Rim.Num()<10||Disk.Num()==0)
            UE_LOG(LogTemp,Fatal,TEXT("Incomplete binding in %s"),*Path);
        for(int i:Disk) {
            if(!Port.IsValidIndex(i)||Port[i]!=-1) UE_LOG(LogTemp,Fatal,TEXT("Invalid face in %s"),*Path);
            Port[i]=k;
        }
        for(int i:Rim) if(!P.IsValidIndex(i)) UE_LOG(LogTemp,Fatal,TEXT("Invalid edge in %s"),*Path);
        auto& BindingSite=Insertions.AddDefaulted_GetRef();
        auto& Band=BindingSite.Region;
        // Bind to the uninjured sculpt. The same folds remain part of
        // this muscle when it recoils past the edge of its rest volume.
        V Middle=V::ZeroVector;
        for(int i:Rim) Middle+=P[i];
        Middle/=Rim.Num();
        double Width=0.;
        for(int i:Rim) Width+=V::Dist(P[i],Middle);
        Width/=Rim.Num();
        for(int i=0;i<Points;++i) {
            const double Gap=V::Dist(P[i],Middle)/Width;
            if(Gap>3.32) continue;
            const double Draw=1.-FMath::SmoothStep(.67,k?2.54:3.32,Gap);
            const double Lip=1.-FMath::SmoothStep(1.09,2.13,Gap);
            if(Draw>0.) {
                // Muscle colour follows the fan pulling on the shoulder.
                // Adjacent bands enter the back at different distances.
                const double Phase=Grain[i].X*5.2+Grain[i].Y*3.47;
                const double Length=2.49+.51*FMath::Sin(Phase)+.25*FMath::Sin(Phase*2.7+.61);
                const double Sheath=1.-FMath::SmoothStep(1.13,Length,Gap);
                const double Leg=(Weights[i].A<255&&k==0&&Count==1)?
                    (1.-Weights[i].A/255.)*(1.-FMath::SmoothStep(.64,1.12,P[i].Z)):0.;
                // The thoracic fan draws material from the flanks, not
                // the planted shin directly below it. Keep the actual
                // rim free to open even when the forefoot carries load.
                const double Pull=Draw*(1.-Leg*(1.-Lip));
                Band.Add({i,float(Pull),float(Lip),float(Sheath)});
            }
            // The decimated perimeter can double back over a fold. Bind
            // the adjacent mantle to the moving ring, including every
            // copy of a point on a texture seam.
            if(Gap>1.91) continue;
            double Distance=FMath::Square(Width*.83);
            int32 Sample=INDEX_NONE;
            for(int j=0;j<Rim.Num();++j) {
                const double D=V::DistSquared(P[i],P[Rim[j]]);
                if(D<Distance) {Distance=D;Sample=j;}
            }
            if(Sample!=INDEX_NONE) BindingSite.Collar.Add({i,Sample,
                float(1.-FMath::SmoothStep(.0,.83,FMath::Sqrt(Distance)/Width)),float(FMath::Sqrt(Distance))});
        }
    }
    // Two neighbouring folds can pull the same piece of skin. Keep
    // motion shared, but let only the closest lip align each vertex.
    TArray<float> Dominant;
    Dominant.Init(0.f,Points);
    for(const auto& Ring:Insertions) for(const auto& Guide:Ring.Collar)
        Dominant[Guide.Vertex]=FMath::Max(Dominant[Guide.Vertex],Guide.Influence);
    for(auto& Ring:Insertions) Ring.Collar.RemoveAll([&](const FInsertion::FGuide& Guide) {
        return Guide.Influence<Dominant[Guide.Vertex];
    });
    // The foot apertures stay open. Only the shoulder closes at rest.
    // The closed surface appends the cap to the same face order. Keep
    // one adjacency list for both states, welding positions at UV seams
    // while leaving each side's texture basis independent.
    Extended.Reserve(Indices);
    for(int i=0;i<Port.Num();i++) if(Port[i]<0) Extended.Append(Index.GetData()+3*i,3);
    TArray<int32> Closed=Extended;
    for(int i=0;i<Port.Num();i++) if(!Port[i]) Closed.Append(Index.GetData()+3*i,3);
    Index=MoveTemp(Closed);
    // Fold contact must cover the entire bent limb, including the
    // elbow above the calf fibres. Store each face once, in scan order.
    if(!Soles[0].IsEmpty()) for(int i=0;i<Index.Num();i+=3) {
        for(int Corner=0;Corner<3;++Corner) {
            const int Vertex=Index[i+Corner];
            const int Bone=Bones[Vertex].R;
            if(Bone<=0||Bone>12) continue;
            LimbFaces[(Bone-1)/3].Add(i);
            break;
        }
    }
    BindSweeps();
    TMap<V,int32> Unique;
    TArray<int32> Weld;
    Weld.Reserve(Points);
    for(int i=0;i<Points;i++) Weld.Add(Unique.FindOrAdd(P[i],i));
    // A point may occur on several atlas islands. The triangle left
    // on the mantle determines which corner the new strip must use.
    TArray<FIntPoint> RingSlot;
    RingSlot.Init(FIntPoint(-1,-1),Points);
    for(int k=0;k<Count;k++) {
        const auto& Rim=Rims[k];
        Insertions[k].Edges.Init(FIntPoint(-1,-1),Rim.Num());
        for(int j=0;j<Rim.Num();j++) RingSlot[Weld[Rim[j]]]=FIntPoint(k,j);
    }
    for(int i=0;i<Extended.Num();i+=3) for(int j=0;j<3;j++) {
        const int A=Extended[i+j],B=Extended[i+(j+1)%3];
        const FIntPoint From=RingSlot[Weld[A]],To=RingSlot[Weld[B]];
        if(From.X<0||From.X!=To.X) continue;
        auto& Edges=Insertions[From.X].Edges;
        if((From.Y+1)%Edges.Num()==To.Y) Edges[From.Y]=FIntPoint(A,B);
        if((To.Y+1)%Edges.Num()==From.Y) Edges[To.Y]=FIntPoint(B,A);
    }
    BindFans(Weld);
    for(int k=0;k<Count;k++) {
        auto& Site=Insertions[k];
        auto& Rim=Rims[k];
        auto Corner=[&](int j,int Id) {
            if(Id<0) UE_LOG(LogTemp,Fatal,TEXT("Open socket %s %d at %d"),*Path,k,j);
            return Rim[j]==Id?j:Rim.Num()+Site.Splits.AddUnique(FIntPoint(j,Id));
        };
        // A cap-only UV copy no longer moves with the open mantle.
        // Anchor its leg to the surviving corner of that same seam
        // before assigning the strip's split UVs at either end.
        for(int j=0;j<Rim.Num();++j)
            if(NextCopy[Rim[j]]==INDEX_NONE&&Site.Edges[j].X>=0) Rim[j]=Site.Edges[j].X;
        for(int j=0;j<Rim.Num();j++) {
            const auto& Edge=Site.Edges[j];
            const int Start=Corner(j,Edge.X);
            Site.Strip.Emplace(Start,Corner((j+1)%Rim.Num(),Edge.Y));
        }
    }
    BindShoulder(Weld);
    // Pick a dorsal point once in the unposed sculpt. A height
    // maximum in world space would crawl across a rolling animal.
    const V Crown(.0,.0,2.25);
    for(int i=0;i<Points;i++) if(Heart==INDEX_NONE||
        V::DistSquared(P[i],Crown)<V::DistSquared(P[Heart],Crown)) Heart=i;
    for(int i=0;i<Points;i++) {
        const V Offset=P[i]-P[Heart];
        const double Radius=(Offset*V(.88,1.33,1.19)).Size();
        if(Radius>=.53) continue;
        const double Channel=FMath::Sin(Offset.Y*41.+Offset.X*9.+1.16*FMath::Sin(Offset.X*20.));
        const double Vessels=FMath::Square(FMath::Max(0.,Channel));
        const double Weight=(1.-FMath::SmoothStep(.04,.53,Radius))*(.44+.56*Vessels);
        Veins.Add({i,float(Weight)});
    }
    // Material coordinates are fixed in the sculpt. The free flanks
    // and dorsal folds feed the arm. Bones, soles and the lip itself
    // cannot move under the pressure correction.
    for(int i=0;i<Index.Num();i+=3)
        RestVolume-=P[Index[i]]|(P[Index[i+1]]^P[Index[i+2]]);
    RestVolume/=6.;
    MantleFlow.Reserve(P.Num());
    CompressionFlow.Reserve(P.Num());
    for(int i=0;i<P.Num();i++) {
        const V X=P[i];
        const double Mobile=FMath::SmoothStep(.43,.99,X.Z)*Weights[i].A/255.;
        const double Belly=1.-FMath::Square(FMath::Clamp((X.X+.12)*.81,-1.,1.));
        const V Out(.41*X.X,(1.+Belly*.48)*X.Y,1.71*(X.Z-1.11));
        MantleFlow.Add(Out.GetClampedToMaxSize(1.)*Mobile);
        // A closed shoulder can take displaced mass from the other
        // flank. Let tissue around the upper links slide as well. The
        // soles and lower calves remain attached to their solved pad.
        const double Free=FMath::SmoothStep(.45,.94,X.Z)*(.39+.61*Weights[i].A/255.);
        const V Bulge(X.X+.04,X.Y,X.Z-1.08);
        CompressionFlow.Add(Bulge.GetClampedToMaxSize(1.)*Free);
    }
    for(const auto& Point:Insertions[0].Region)
        MantleFlow[Point.Vertex]*=1.-FMath::SmoothStep(.21,.89,double(Point.Lip));
    const auto& Rim=Rims[0];
    for(int i:Rim) MantleFlow[Weld[i]]=V::ZeroVector;
    for(int i=0;i<P.Num();i++) {
        MantleFlow[i]=MantleFlow[Weld[i]];
        CompressionFlow[i]=CompressionFlow[Weld[i]];
    }
    // Ignore duplicate texture vertices when integrating the closed
    // volume. This is the same winding and diagonal as FSkinStrip::Join.
    const int Pitch=Rim.Num();
    for(int i=0;i<FSkinStrip::ArmRows-1;i++) for(int j=0;j<Pitch;j++) {
        const int A=i*Pitch+j,B=i*Pitch+(j+1)%Pitch;
        ArmFaces.Append({A,A+Pitch,B,B,A+Pitch,B+Pitch});
    }
}

// Propagate the direction of the fibre bundle over the connected
// sculpt. A straight-line projection across an armpit can put two
// neighbouring triangles on opposite sides of the bundle.
void FScan::BindShoulder(const TArray<int32>& Weld)
{
    const auto& Rim=Rims[0];
    struct FFront { int32 Vertex; double Distance; };
    auto Earlier=[](const FFront& A,const FFront& B){return A.Distance<B.Distance;};
    TArray<FFront> Front;
    TArray<double> Distance;
    Distance.Init(DBL_MAX,P.Num());
    V Centre=V::ZeroVector;
    for(int Corner:Rim) Centre+=P[Corner];
    Centre/=Rim.Num();
    // Carry the secondary texture along the spine. Blending the old
    // vertical atlas back into an axial stroke reversed the fibres
    // several centimetres behind the opening on both large species.
    for(int i=0;i<P.Num();i++) {
        const V Offset=P[i]-Centre;
        Grain[i]=FVector2D(.94+1.93*(Offset.Z+.39*Offset.Y),1.31+1.37*Offset.X);
    }
    double Reach=0.;
    for(int j=0;j<Rim.Num();j++) {
        const int i=Weld[Rim[j]];
        const double A=2.*PI*j/Rim.Num();
        Distance[i]=0.;
        Reach+=V::Distance(Centre,P[i]);
        Front.HeapPush(FFront{i,0.},Earlier);
        // Keep the join continuous around the entire circumference.
        // The pad's grain advances in V. U follows the loaded crest.
        Grain[i]=FVector2D(.94+.67*FMath::Cos(A+.39),1.31+.077*FMath::Cos(3.*A-.73));
    }
    Reach*=2.02/Rim.Num();
    while(!Front.IsEmpty()) {
        FFront Pt;
        Front.HeapPop(Pt,Earlier,EAllowShrinking::No);
        const int i=Pt.Vertex;
        if(Pt.Distance>Distance[i]) continue;
        TArray<int,TInlineAllocator<12>> Near;
        for(int j=Fan[i].X;j<Fan[i].Y;j++) {
            const int Face=3*Adjacent[j];
            if(Face>=Extended.Num()) break;
            for(int k=0;k<3;k++) {
                const int Other=Weld[Extended[Face+k]];
                if(i==Other) continue;
                Near.AddUnique(Other);
            }
        }
        for(int Other:Near) {
            const double Gap=Distance[i]+V::Distance(P[i],P[Other]);
            if(Gap>=Distance[Other]||Gap>Reach) continue;
            Distance[Other]=Gap;
            Front.HeapPush(FFront{Other,Gap},Earlier);
        }
        if(!Pt.Distance||Near.IsEmpty()) continue;
        const double Mix=1.-FMath::SmoothStep(.13,1.,Pt.Distance/Reach);
        const int First=ShoulderNeighbours.Num();
        ShoulderNeighbours.Append(Near);
        ShoulderFan.Add({i,First,ShoulderNeighbours.Num(),Mix});
        // Continue the shoulder field toward the spine. The original
        // skin atlas stays on UV0, including at the closed cap.
        const V Offset=P[i]-Centre;
        const FVector2D Along(.94+1.93*(Offset.Z+.39*Offset.Y),1.31-1.42*Pt.Distance);
        Grain[i]=FMath::Lerp(Grain[i],Along,Mix);
    }
    // A compressed body still feeds the same flanks when its arm
    // opens. Spread the tether on that refill over the connected
    // shoulder. Distances are measured along the actual open surface,
    // with the same zero at every copy of a socket vertex.
    SocketFree.SetNumUninitialized(P.Num());
    for(int i=0;i<P.Num();++i)
        SocketFree[i]=float(FMath::Min(Reach,Distance[Weld[i]])/Reach);
    // Diffuse the material coordinates once in bind space. Retain the
    // exact boundary values and the original detail outside the fan.
    for(int Pass=0;Pass<14;Pass++) for(const auto& Point:ShoulderFan) {
        FVector2D Sum=FVector2D::ZeroVector;
        for(int j=Point.Start;j<Point.End;j++) Sum+=Grain[ShoulderNeighbours[j]];
        auto& Value=Grain[Point.Vertex];
        Value=FMath::Lerp(Value,Sum/double(Point.End-Point.Start),.74*Point.Influence);
    }
    // Continue the exposed ridges over the shoulder along the true
    // surface distance. Stagger their ends across the muscle bellies.
    for(auto& Pt:Insertions[0].Region) {
        const int i=Weld[Pt.Vertex];
        if(Distance[i]>Reach) continue;
        const double Across=Grain[i].X;
        const double Profile=.84+.163*FMath::Sin(9.*Across)+.11*FMath::Cos(21.*Across+.74);
        const double Depth=Distance[i]/Reach;
        const double Track=1.-FMath::SmoothStep(.04,Profile,Depth);
        Pt.Sheath=FMath::Max(Pt.Sheath,float(Track));
    }
    for(int i=0;i<Weld.Num();i++) if(i!=Weld[i]&&Distance[Weld[i]]<DBL_MAX) {
        Grain[i]=Grain[Weld[i]];
        ShoulderCopies.Emplace(i,Weld[i]);
    }
}

// The long rubbing strips can bridge several stations of a crushed
// door. Sample them at the cage spacing before either the visible
// sheet or its solid supports are built. Preserve the atlas seams.
template<class TMeasure>
static void DivideScanEdges(FScan& Sheet,double Span,TMeasure Measure)
{
    if(Span<=UE_SMALL_NUMBER) return;
    TMap<FIntPoint,int> Midpoints;
    auto Split=[&](auto&& Self,int A,int B,int C)->void {
        const double AB=Measure(A,B),BC=Measure(B,C),CA=Measure(C,A);
        if(FMath::Max3(AB,BC,CA)<=Span) {Sheet.Index.Append({A,B,C}); return;}
        if(BC>AB&&BC>=CA) {Swap(A,B); Swap(B,C);}
        else if(CA>AB&&CA>BC) {Swap(A,C); Swap(B,C);}
        // Keep the folded normal fan continuous on shared edges.
        // An atlas seam has separate source indices even at one position.
        const FIntPoint Edge(FMath::Min(A,B),FMath::Max(A,B));
        int M;
        if(const int* Existing=Midpoints.Find(Edge)) M=*Existing;
        else {
            M=Sheet.P.Add((Sheet.P[A]+Sheet.P[B])*.5);
            Sheet.N.Add((Sheet.N[A]+Sheet.N[B]).GetSafeNormal(1.e-6,Sheet.N[A]));
            Sheet.UV.Add((Sheet.UV[A]+Sheet.UV[B])*.5);
            Sheet.Grain.Add((Sheet.Grain[A]+Sheet.Grain[B])*.5);
            if(Sheet.PedestrianPoints) {
                const auto Binding=Sheet.Bones[A],Weight=Sheet.Weights[A];
                Sheet.Bones.Add(Binding); Sheet.Weights.Add(Weight);
            } else {
                Sheet.Bones.AddDefaulted(); Sheet.Weights.AddDefaulted();
            }
            Midpoints.Add(Edge,M);
        }
        Self(Self,A,M,C);
        Self(Self,M,B,C);
    };
    const auto Original=MoveTemp(Sheet.Index);
    Sheet.Index.Reserve(Original.Num());
    for(int i=0;i<Original.Num();i+=3) Split(Split,Original[i],Original[i+1],Original[i+2]);
}

const TArray<FScan>& FStreet::LoadScan(const FString& Id)
{
    if(Scans.Contains(Id)) return Scans[Id];
    TArray<FScan>& Out=Scans.Add(Id);
    TArray<uint8> Bytes;
    FString Path=FPaths::ProjectContentDir()/TEXT("Anatomy")/(Id+TEXT(".mesh"));
    if(!FFileHelper::LoadFileToArray(Bytes,*Path)) UE_LOG(LogTemp,Fatal,TEXT("Missing scan %s"),*Path);
    FMemoryReader Ar(Bytes);
    while(Ar.Tell()<Ar.TotalSize()) {
        FScan& S=Out.AddDefaulted_GetRef();
        int32 Count,Indices;
        Ar<<S.Material<<Count<<Indices;
        if(Count<1 || Indices<3 || Indices%3 || Ar.TotalSize()-Ar.Tell()<40LL*Count+4LL*Indices)
            UE_LOG(LogTemp,Fatal,TEXT("Invalid scan %s"),*Path);
        S.P.Reserve(Count); S.N.Reserve(Count); S.UV.Reserve(Count);
        for(int i=0;i<Count;i++) {
            float Data[8]; uint8 K[8];
            Ar.Serialize(Data,32); Ar.Serialize(K,8);
            S.P.Emplace(Data[0],Data[1],Data[2]);
            S.Grain.Emplace((Data[0]+Data[1]*.83)*1.6,(Data[2]+Data[1]*.31)*1.5);
            S.N.Emplace(Data[3],Data[4],Data[5]);
            S.UV.Emplace(Data[6],Data[7]);
            S.Bones.Emplace(K[0],K[1],K[2],K[3]);
            S.Weights.Emplace(K[4],K[5],K[6],K[7]);
        }
        const bool Pedestrian=StreetOutfit(Id)!=nullptr;
        if(Pedestrian) {
            S.PreparePedestrian();
            for(int i=0;i<Count;i++) S.Grain[i]=FVector2D(S.P[i].Y,S.P[i].Z);
        }
        if(Id==TEXT("brute")||Id==TEXT("ochre")||Id==TEXT("saffron")||Id==TEXT("boulder")) {
            // The shin's share is fixed by the sculpt. Keep scan order,
            // including the end of the blend where the carry is zero.
            for(int i=0;i<Count;++i) {
                const auto& J=S.Bones[i];
                const auto& W=S.Weights[i];
                const double Z=S.P[i].Z;
                if(!J.R||J.R>12||Z>=.45) continue;
                const int Leg=(J.R-1)/3;
                double Carry=(1.-W.A/255.)*(1.-FMath::SmoothStep(.13,.45,Z));
                if(Z>.18) {
                    const int Shin=Leg*3+2;
                    const int Share=J.R==Shin?W.R:J.G==Shin?W.G:J.B==Shin?W.B:J.A==Shin?W.A:0;
                    Carry*=1.-(Share/255.)*FMath::SmoothStep(.18,.236,Z);
                }
                S.AnkleBind.Add({i,Leg,Carry});
            }
            for(int j=0;j<4;j++) {
                V Contact=V::ZeroVector;
                double Sum=0;
                for(int i=0;i<Count;i++) if(S.P[i].Z<.18 && S.Bones[i].R==3*(j+1)) {
                    double W=S.Weights[i].R*(.18-S.P[i].Z);
                    S.Soles[j].Add(i);
                    Contact+=S.P[i]*W;
                    Sum+=W;
                }
                if(Sum<=0) UE_LOG(LogTemp,Fatal,TEXT("Missing contact pad %d on %s"),j,*Id);
                S.Pads[j]=Contact/Sum;
                // Start just above the toes and finish inside the patella.
                for(int i=0;i<Count;i++) if(S.Bones[i].R==3*(j+1)&&S.Weights[i].A<49) {
                    const double Z=S.P[i].Z;
                    const double U=(Z-.09)/.078;
                    if(U<0.||U>=6.) continue;
                    const double Influence=.92*FMath::SmoothStep(.14,.236,Z)*(1.-FMath::SmoothStep(.406,.552,Z));
                    S.Calves[j].Add({i,int32(U),float(U-int32(U)),float(Influence)});
                }
                // Centre the joint on this sculpt's section through the
                // limb, preserving asymmetry between the front and back.
                auto Section=[&](double Height) {
                    V Total=V::ZeroVector;
                    double Area=0.;
                    for(int i=0;i<Count;i++) if(S.Bones[i].R==3*(j+1)) {
                        const double Factor=(255-S.Weights[i].A)*FMath::Max(0.,1.-FMath::Square((S.P[i].Z-Height)/.112));
                        Total+=S.P[i]*Factor;Area+=Factor;
                    }
                    check(Area>0.);
                    return Total/Area;
                };
                S.Hips[j]=Section(.966);
                S.Knees[j]=Section(.511)+V(j<2?-.113:.141,j%2?.094:-.094,0.);
            }
        }
        S.Index.SetNumUninitialized(Indices);
        Ar.Serialize(S.Index.GetData(),Indices*4);
        if(Id!=TEXT("cab")&&Id!=TEXT("van")&&Id!=TEXT("coach"))
            for(int i=0;i<Indices;i+=3) Swap(S.Index[i+1],S.Index[i+2]);
        if(const auto* Coat=StreetOutfit(Id);Coat&&Coat->Hem>0.) {
            // The broad back spans more than a full fold in a single
            // triangle. Bound phase change in either diagonal to a third
            // of a cycle. Only split edges with the same rigid binding
            // at both ends, including the adjoining triangle on a seam.
            auto FreeRib=[&](int i) {
                const V X=S.P[i];
                return S.Bones[i].R==0&&S.Weights[i].R==255&&X.X<-.075&&
                    FMath::Abs(X.Y)<.11&&X.Z>.531&&X.Z<.747;
            };
            DivideScanEdges(S,2.*UE_DOUBLE_PI/3.,[&](int A,int B) {
                if(!FreeRib(A)||!FreeRib(B)) return 0.;
                const V Delta=S.P[B]-S.P[A];
                return FMath::Abs(Delta.Z)*FStreetOutfit::FoldRise+FMath::Abs(Delta.Y)*FStreetOutfit::FoldBias;
            });
            Count=S.P.Num();
            Indices=S.Index.Num();
            S.BindHem(Coat->Hem);
        }
        FScan Glazing;
        if(Id==TEXT("cab")||Id==TEXT("van")||Id==TEXT("coach")) {
            if(Out.Num()==4*FWheel::Sections+1&&S.Material==3) {
                double End=0.;
                for(V At:S.P) End=FMath::Max(End,FMath::Abs(At.X));
                DivideScanEdges(S,2.*End/(FCoachwork::NX-1),[&](int A,int B) {
                    return FMath::Abs(S.P[A].X-S.P[B].X);
                });
            }
            S.PrepareGlass(Glazing);
            Count=S.P.Num();
        }
        TArray<V> GrainAxes,AcrossGrain;
        if(Id==TEXT("brute")||Id==TEXT("ochre")||Id==TEXT("maw")||Id==TEXT("strider")) {
            S.LoadRoots(FPaths::ChangeExtension(Path,TEXT("roots")));
            if(Id==TEXT("brute")||Id==TEXT("ochre")) S.BindLegMass();
            Indices=S.Index.Num();
        }
        // The breast and the piece rolling over the lip use the same cut atlas.
        // Build its frame once. Only the mantle needs the strain caches.
        const bool Mantle=!Pedestrian&&!S.Rims.IsEmpty();
        if(Pedestrian||Mantle||Id==TEXT("morsel")) {
            AcrossGrain.Init(V::ZeroVector,Count);
            if(Mantle) {
                S.GrainSlope.Init(FVector2f::ZeroVector,Indices/3);
                S.RestArea2.SetNumUninitialized(Indices/3);
            }
            GrainAxes.Init(V::ZeroVector,Count);
            for(int i=0;i<Indices;i+=3) {
                int a=S.Index[i],b=S.Index[i+1],c=S.Index[i+2];
                // The rest area is physical even across a collapsed UV edge.
                if(Mantle) S.RestArea2[i/3]=float(((S.P[c]-S.P[a])^(S.P[b]-S.P[a])).Size());
                FVector2D B=S.UV[b]-S.UV[a],C=S.UV[c]-S.UV[a];
                double Det=B.X*C.Y-B.Y*C.X;
                if(FMath::Abs(Det)<1e-10) continue;
                // The socket cap is always a suffix of the closed
                // mesh. Both topologies use the same UV differential.
                if(Mantle) S.GrainSlope[i/3]=FVector2f(C.Y/Det,-B.Y/Det);
                V Axis=((S.P[b]-S.P[a])*C.Y-(S.P[c]-S.P[a])*B.Y)/Det;
                for(int j:{a,b,c}) GrainAxes[j]+=Axis.GetSafeNormal();
                // Keep the sign per UV0 corner as the skin turns,
                // independent of the welded face normal.
                const V Down=((S.P[c]-S.P[a])*B.X-(S.P[b]-S.P[a])*C.X)/Det;
                for(int j:{a,b,c}) AcrossGrain[j]+=Down.GetSafeNormal();
            }
        }
        for(int i=0;i<Count;i++) {
            V N=S.N[i];
            V Side=(V(0,.31,1)^N).GetSafeNormal();
            if(GrainAxes.Num()) Side=V::VectorPlaneProject(GrainAxes[i],N).GetSafeNormal();
            if(Side.IsNearlyZero()) Side=V::ForwardVector;
            S.Tangents.Emplace(Side,!AcrossGrain.IsEmpty()&&((N^Side)|AcrossGrain[i])<0.);
        }
        if(!Glazing.Index.IsEmpty()) {
            for(const V& Normal:Glazing.N) {
                const V Side=(V(0,.31,1)^Normal).GetSafeNormal(1.e-6,V::ForwardVector);
                Glazing.Tangents.Emplace(Side,false);
            }
            Out.Add(MoveTemp(Glazing));
        }
    }
    return Out;
}

Skin* FStreet::Model(const FString& Id,V P,float Scale)
{
    Skin* S=Component<Skin>();
    S->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    S->SetWorldTransform(FTransform(FQuat::Identity,P,V(Scale)));
    const auto& Data=LoadScan(Id);
    for(int i=0;i<Data.Num();++i) {
        const auto& D=Data[i];
        S->CreateMeshSection(i,D.P,D.Index,D.N,D.UV,D.Grain,{},{},{},D.Tangents,false);
        FString Name=Id==TEXT("morsel")?TEXT("cut"):Id;
        if(Data.Num()>1) {
            switch(D.Material) {
                case 0: Name=TEXT("iron"); break;
                case 1: case 3: Name=TEXT("rubber"); break;
                case 4: Name=TEXT("cabPaint");break;
                case 5: Name=TEXT("cabLight"); break;
                case 10: Name=TEXT("drainBed");break;
                case 11: Name=TEXT("upholstery");break;
                case 12: Name=TEXT("seatTrim");break;
                case 13: Name=TEXT("grabRail");break;
                case 7: Name=TEXT("coachEnamel");break;
                case 9: Name=TEXT("stripe");break;
            }
        }
        S->SetMaterial(i,Surface(D.VehicleGlass?Id+TEXT("_windscreen"):Name));
    }
    return S;
}

static FHitResult StreetSight(UWorld* Scene,V A,V B,float Radius,const FCollisionQueryParams& Q)
{
    FHitResult H;
    if(Radius>0) Scene->SweepSingleByChannel(H,A,B,FQuat::Identity,ECC_Visibility,FCollisionShape::MakeSphere(Radius),Q);
    else Scene->LineTraceSingleByChannel(H,A,B,ECC_Visibility,Q);
    return H;
}

FHitResult FStreet::Trace(V A,V B,float Radius,UPrimitiveComponent* Ignore,UPrimitiveComponent* Second,UPrimitiveComponent* Third) const
{
    FCollisionQueryParams Q;
    if(Ignore) Q.AddIgnoredComponent(Ignore);
    if(Second) Q.AddIgnoredComponent(Second);
    if(Third) Q.AddIgnoredComponent(Third);
    return StreetSight(World,A,B,Radius,Q);
}

FHitResult FStreet::WitnessBarrier(V At,V To,float Width,UPrimitiveComponent* SightBody,UPrimitiveComponent* Skip) const
{
    FCollisionQueryParams Q;
    if(SightBody) Q.AddIgnoredComponent(SightBody);
    if(Skip) Q.AddIgnoredComponent(Skip);
    for(;;) {
        const auto Hit=StreetSight(World,At,To,Width,Q);
        if(!Hit.bBlockingHit||Hit.bStartPenetrating) return Hit;
        const auto* Pane=Parts.Find(Hit.GetComponent());
        if(!Pane||Pane->Kind!=FPart::Wall||!Pane->Glazing()||Pane->Finish==TEXT("sash")||!Pane->Facing.IsEmpty()) return Hit;
        // The shopfront atlas survives a partial break. Keep the entire
        // sight corridor between the opaque sign and skirt on both faces.
        const V From=Pane->Angle.UnrotateVector(At-Pane->Center);
        const V Ray=Pane->Angle.UnrotateVector(To-At);
        if(FMath::Abs(Ray.X)<UE_DOUBLE_SMALL_NUMBER) return Hit;
        const double Grade=Ray.Z/Ray.X;
        const double Height=From.Z-From.X*Grade;
        const double Spread=Width+(.5*Pane->Size.X+Width)*FMath::Abs(Grade);
        const double AtlasV=Pane->UV.A+(.5-Height/Pane->Size.Z)*Pane->UV.G;
        if(FMath::Abs(AtlasV-.66)+Spread*Pane->UV.G/Pane->Size.Z>=.226) return Hit;
        // A rack, wall or remaining frame behind the pane still screens
        // the witness. Keep the original endpoints and ignored bodies.
        Q.AddIgnoredComponent(Hit.GetComponent());
    }
}
