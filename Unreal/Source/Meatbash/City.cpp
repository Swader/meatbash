#include "Simulation.h"
#include "TowerMembers.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/PointLightComponent.h"
#include "Components/RectLightComponent.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "PhysicsEngine/BodySetup.h"
#include "Chaos/ChaosEngineInterface.h"

// Distance between roads, offset of a through lane, half the axle track.
static constexpr FLinearColor RoadSection(CityBlockCm,351.f,84.f);

static float SoffitCandelas(const FSite& Building)
{
    return Building.CoolBank()?29.f:48.f;
}
// The wall bears on the ends of the two rails, behind the condenser.
// The fan and fins project farther than the nominal shipping dimensions.
static constexpr double CompressorRail=65.,CompressorSetback=6.;

// The casting stays with the sidewalk after the tree has fallen.
// Use the same planting locations when restoring a damaged district.
template<class F> static void TreePits(F Visit)
{
    for(int i=-2;i<=2;i++) for(int j:{-1,1}) {
        V Base(i*2170+440,j*663,9);
        if(FMath::Abs(Base.X)>=840) Visit(Base,-2-(i+2)*2-(j>0?1:0));
    }
}

// A grille belongs to the cover, including after the cover is unbolted
// or cut. Clip each rib in the original sheet coordinates so a cut
// cannot move it, double it, or close a gap between adjacent ribs.
template<class F> static void VentBars(const FPart& Cover,F Visit)
{
    const V Half=Cover.Size*.5;
    for(int m=0;m<8;++m) {
        const V Mid(m*14-49-Cover.UV.B,-Cover.UV.A,Half.Z+3.);
        const V Lo=(Mid-V(3,43.5,3)).ComponentMax(-Half);
        const V Hi=(Mid+V(3,43.5,3)).ComponentMin(V(Half.X,Half.Y,Half.Z+6.));
        if(Hi.X>Lo.X&&Hi.Y>Lo.Y) Visit((Lo+Hi)*.5,Hi-Lo);
    }
}

void FStreet::BuildCity()
{
    if(!FFileHelper::LoadFileToArray(StormDepth,*(FPaths::ProjectContentDir()/TEXT("Street/StormDepth.bin")))||
        StormDepth.Num()!=1024*1024) UE_LOG(LogTemp,Fatal,TEXT("Missing or corrupt street elevations"));
    FleshContact=NewObject<UPhysicalMaterial>(Pawn);
    Pawn->Assets.Add(FleshContact);
    FleshContact->Friction=.97f;
    FleshContact->StaticFriction=1.09f;
    // Impact energy goes into soft tissue before the other surface
    // can return it. Keep the lower restitution of a contacting pair.
    FleshContact->Restitution=Tune.FleshBounce;
    FleshContact->bOverrideRestitutionCombineMode=true;
    FleshContact->RestitutionCombineMode=EFrictionCombineMode::Min;
    // The compressed animal secretes a sliding film. The pads supply
    // traction separately, even against a loaded ceiling.
    Mucus=NewObject<UPhysicalMaterial>(Pawn);
    Pawn->Assets.Add(Mucus);
    Mucus->Friction=.065f;
    Mucus->StaticFriction=.085f;
    Mucus->bOverrideFrictionCombineMode=true;
    Mucus->FrictionCombineMode=EFrictionCombineMode::Min;
    Mucus->Restitution=FMath::Min(.01f,Tune.FleshBounce);
    Mucus->bOverrideRestitutionCombineMode=true;
    Mucus->RestitutionCombineMode=EFrictionCombineMode::Min;
    // A tall joined wall can still be accelerating about its foot when
    // a loose brick would come to rest. Keep the two sleep timers separate.
    auto MasonryMaterial=[&](int RestSteps,float AngularLimit) {
        auto* Material=NewObject<UPhysicalMaterial>(Pawn);
        Pawn->Assets.Add(Material);
        Material->Friction=Tune.RubbleGrip;
        Material->StaticFriction=Tune.RubbleGrip+.12f;
        Material->Restitution=Tune.RubbleBounce;
        Material->SleepLinearVelocityThreshold=6.5f;
        Material->SleepAngularVelocityThreshold=AngularLimit;
        Material->SleepCounterThreshold=RestSteps;
        return Material;
    };
    RubbleContact.Loose=MasonryMaterial(16,.106f);
    // Chaos measures linear drift at the first brick. A sill can be
    // almost still while the top of the wall sweeps across the street.
    RubbleContact.Bonded=MasonryMaterial(FMath::RoundToInt(Tune.BondedDelay),Tune.BondedTurn);
    // A slowly settling can has a smaller rolling radius than a slab.
    // Keep every hull live in Chaos so a new impact wakes the stack.
    StockContact=NewObject<UPhysicalMaterial>(Pawn);
    Pawn->Assets.Add(StockContact);
    StockContact->SleepLinearVelocityThreshold=Tune.StockRest;
    StockContact->SleepAngularVelocityThreshold=Tune.StockTurn;
    StockContact->SleepCounterThreshold=FMath::RoundToInt(Tune.StockDelay);
    if(Stress) UE_LOG(LogTemp,Display,TEXT("Shelf rest %.2f cm/s %.3f rad/s %d steps"),
        StockContact->SleepLinearVelocityThreshold,StockContact->SleepAngularVelocityThreshold,
        int(StockContact->SleepCounterThreshold));
    Pavement=NewObject<UPhysicalMaterial>(Pawn);
    Pawn->Assets.Add(Pavement);
    Pavement->Friction=.34f;
    Batch* Road=Group(TEXT("asphalt"));
    Asphalt=Road;
    Road->SetPhysMaterialOverride(Pavement);
    Batch* Walk=Group(TEXT("walk"));
    Walk->SetPhysMaterialOverride(Pavement);
    // Keep the continuous collision ramp out of the visible chipped
    // kerbstones and expansion joints. The slab beneath stays visible.
    Batch* Grade=Component<Batch>();
    Grade->SetStaticMesh(Walk->GetStaticMesh());
    Grade->SetVisibility(false);
    Grade->SetAffectDistanceFieldLighting(false);
    Grade->SetCastShadow(false);
    Solid(Grade,false);
    Grade->SetPhysMaterialOverride(Pavement);
    Batch* Lines=Group(TEXT("crossing"),TEXT("Plane"),false);
    Batch* Paint=Group(TEXT("curbline"),TEXT("Plane"),false);
    for(auto* Band:{Lines,Paint}) Band->SetCastShadow(false);
    Markings={Lines,Paint};
    // A projecting sill and the rain leader at the corner are holds
    // and obstructions, even on a facade that has yet to break.
    Batch* Poles=Group(TEXT("iron"),TEXT("Cylinder"));
    LampMasts=Group(TEXT("mastIron"),TEXT("Cylinder"),true);
    auto* Sockets=Group(TEXT("valveIron"),TEXT("/Game/Street/LampFoot"));
    Batch* Glow=Group(TEXT("lamp"),TEXT("Cube"),false);
    auto* Lantern=Group(TEXT("iron"),TEXT("/Game/Street/LampHead"));
    auto* LensGlass=Group(TEXT("streetLens"),TEXT("Sphere"),false);
    // Each lens sits directly behind its lamp's downward rect light, where
    // it cannot shade that light, yet as a raster sphere it filled ~750
    // virtual shadow pages of every lamp it touched. The Nanite lamp head
    // above it already casts the fixture's shadow.
    LensGlass->SetCastShadow(false);
    // The steel tray, mullions and diagonal stays survive broken glass.
    // Use their actual section for body, tether, camera and foot sweeps.
    Batch* Soffit=Group(TEXT("iron"));
    FrameTrim=Soffit;
    CementTrim=Group(TEXT("cement"));
    // Closed blocks use a facade atlas on the four elevations. Give the
    // top its own continuous membrane, including distant aerial views.
    const TCHAR* Caps[]={TEXT("roofFelt"),TEXT("roofStone"),TEXT("roofPatch")};
    for(auto* Cap:Caps) Group(Cap)->SetCullDistances(0,0);
    FRandomStream RoofPlan(17218);
    const TCHAR* Storefronts[]={TEXT("market"),TEXT("diner"),TEXT("pharmacy"),TEXT("repair"),TEXT("bakery")};
    const TCHAR* Upper[]={TEXT("loft"),TEXT("limestone"),TEXT("factory")};
    FRandomStream Plan(327),Dressing(561);
    for(int Region:{0,-1,1}) {
    const int Extent=Region?FInvasion::Outpost:12;
    const V Origin(Region*FInvasion::Spacing*CityBlockCm,0,0);
    for(int i=-1;i<=1;i++) for(int j=-1;j<=1;j++) Junction(Origin+V(i*CityBlockCm,j*CityBlockCm,0));
    for(int x=-Extent;x<Extent;x++) for(int y=-Extent;y<Extent;y++) {
        const V C=Origin+V((x+.5)*CityBlockCm,(y+.5)*CityBlockCm,0);
        const bool Near=V::Dist2D(C,Origin)<(Region?8900:16000);
        Place(Road,C-Up*30,V(CityBlockCm,CityBlockCm,60));
        Place(Walk,C-Up*6,V(3930,3930,30));
        for(int i:{-1,1}) for(int j:{-1,1}) {
            FSite& B=Sites.AddDefaulted_GetRef();
            B.Center=C+V(i*890,j*890,9);
            int Floors=Plan.RandRange(1,Near?2:5);
            if(Region<0) Floors=Plan.RandRange(1,2);
            if(Region>0) Floors=Plan.RandRange(3,8);
            B.Size=V(1760,1760,410+Floors*940);
            B.Front=Storefronts[Plan.RandRange(0,4)];
            B.Top=Upper[Plan.RandRange(0,2)];
            if(Region<0) {B.Top=TEXT("factory");B.Front=TEXT("repair");}
            if(Region>0) B.Top=Plan.RandRange(0,2)?TEXT("limestone"):TEXT("loft");
            if(B.Center.Equals(V(1710,1710,9))) B.Front=TEXT("market");
            if(B.Center.Equals(V(1710,-1710,9))) B.Front=TEXT("diner");
            if(B.Center.Equals(V(-1710,1710,9))) B.Front=TEXT("bakery");
            if(B.Center.Equals(V(-1710,-1710,9))) B.Front=TEXT("pharmacy");
            if(FMath::Abs(B.Center.X)==3490 && FMath::Abs(B.Center.Y)==1710) B.Front=TEXT("repair");
            if(V::Dist2D(B.Center,Origin)<2500) B.Front+=TEXT("_pane");
            else if(Dressing.FRand()<.32f) B.Front=TEXT("mural");
            else if(Dressing.FRand()<.46f) B.Front+=TEXT("_closed");
            const bool Garage=B.Front.StartsWith(TEXT("repair"));
            const bool OpenShop=B.Front!=TEXT("mural")&&!B.Front.EndsWith(TEXT("_closed"));
            const int Bays=B.Top==TEXT("factory")?5:6;
            B.Top+=FString::FromInt(Floors);
            auto Member=[&](Batch* Pool,V P,V Size,Rot R=Rot::ZeroRotator){
                int Slot=Place(Pool,P,Size,R);
                B.Instances.Emplace(Pool,Slot);
                Buildings.FindOrAdd(Pool).Add(Slot,Sites.Num()-1);
            };
            // Far blocks use two closed collision envelopes. Damage resolves either into the same members.
            const bool Shop=B.Front.EndsWith(TEXT("_pane"));
            if(Shop) Shops.Add(Sites.Num()-1);
            Member(Group(Shop?B.Front.LeftChop(5):B.Front),B.Center+Up*205,V(1760,1760,410));
            Member(Group(B.Top,TEXT("/Game/Street/StreetBlock")),B.Center+Up*(410+Floors*470),V(1760,1760,Floors*940));
            B.RoofBegin=B.Instances.Num();
            const V Deck=B.Center+Up*(B.Size.Z+12.);
            B.RoofYaw=90*RoofPlan.RandRange(0,3);
            B.RoofSurface=Caps[RoofPlan.RandRange(0,2)];
            // The visible wearing course is 12 cm above the closed
            // envelope. Resolve() retires this solid when the site
            // replaces it with the top structural plate.
            Member(Group(B.RoofSurface),Deck-Up*6.,V(1761,1761,12),Rot(0,B.RoofYaw,0));
            B.HardwareBegin=B.RoofEnd=B.Instances.Num();
            if(!Near) continue;
            // Exposed metalwork uses the same blocking instances as
            // the balcony rails, including the raised vent grilles.
            auto* Steel=Soffit;
            V Roof=B.Center+Up*(B.Size.Z+12)+V(Dressing.FRandRange(-510,510),Dressing.FRandRange(-510,510),0);
            auto Rooftop=[&](const TCHAR* Finish,V P,V Size,Rot Facing=Rot::ZeroRotator) {
                Member(Group(Finish),P,Size,Facing);
                FPart& Piece=B.Roof.AddDefaulted_GetRef();
                Piece.Center=P;Piece.Size=Size;Piece.Finish=Finish;Piece.Angle=Facing;
                Piece.Site=Sites.Num()-1;Piece.Kind=FPart::Prop;
            };
            // Coping and cap flashings unbolt with the other roof hardware.
            // Stop the short runs at the returns to avoid intersecting bodies.
            for(int k=0;k<4;k++) {
                const Rot Facing(0,k*90,0);
                const double Length=k%2?1677.:1763.;
                Rooftop(TEXT("cement"),Deck+Facing.Vector()*861+Up*17,V(34,Length,34),Facing);
                Rooftop(TEXT("iron"),Deck+Facing.Vector()*861+Up*36,V(43,Length,4),Facing);
            }
            const int Runs=RoofPlan.RandRange(0,2);
            for(int n=0;n<Runs;n++) {
                const int Side=n*2-1;
                const V Vent=Deck+V(Side*704,RoofPlan.RandRange(-649,649),0);
                Rooftop(TEXT("roofVent"),Vent+Up*39,V(124,114,78));
                Rooftop(TEXT("ventCap"),Vent+Up*82,V(134,126,8));
                const FPart& Cover=B.Roof.Last();
                VentBars(Cover,[&](V Offset,V Size){Member(Steel,Cover.Center+Offset,Size);});
            }
            const bool Stairwell=Dressing.FRand()<.68f;
            const V CapSize(371,310,16);
            if(Stairwell) {
                Rooftop(TEXT("cement"),Roof+Up*121,V(342,288,242));
                Rooftop(TEXT("iron"),Roof+Up*247,CapSize);
                Rooftop(TEXT("iron"),Roof+V(173,0,105),V(9,113,210));
            }
            if(Dressing.FRand()<.34f) {
                V Tank=2*Deck-Roof;
                auto& Tower=B.Roof.AddDefaulted_GetRef();
                Tower.Site=Sites.Num()-1;Tower.Kind=FPart::Prop;Tower.Finish=TEXT("roofTank");
                Tower.Size=V(358,358,606);
                // Mirrored positions converge near the middle of a
                // roof. Slide only intersecting barrels along the clear
                // run between the two vent banks. Keep the same seed.
                if(Stairwell) {
                    const double Radius=Tower.Size.X*.5;
                    const V Gap=((Tank-Roof).GetAbs()-CapSize*.5).ComponentMax(V::ZeroVector);
                    if(Gap.SizeSquared2D()<Radius*Radius)
                        Tank.Y=Roof.Y+FMath::CopySign(CapSize.Y*.5+Radius+12.,Tank.Y-Roof.Y);
                }
                Tower.Center=Tank+Up*303;
                VisitTowerMembers([&](ETowerMember Type,V Offset,V Size,Rot Facing) {
                    auto* Pool=Type==ETowerMember::Support?Soffit:
                        Type==ETowerMember::Barrel?Group(TEXT("bark"),TEXT("Cylinder")):Poles;
                    Member(Pool,Tower.Center+Offset,Size,Facing);
                });
            }
            B.RoofEnd=B.Instances.Num();
            if(B.Front.EndsWith(TEXT("_pane"))) {
                // A separate lighting circuit covers the stockroom. The fascia
                // lights on the street cannot illuminate the back of the shop.
                V Rear=B.Center-V(i*348,j*348,0);
                for(int s:{-1,1}) {
                    V At=Rear+V(s*252,0,373);
                    Member(Steel,At,V(65,235,12));
                    StockLenses=Group(TEXT("lamp"));
                    B.StockLensSlot[s>0?1:0]=B.Instances.Num();
                    Member(StockLenses,At-Up*8,V(49,214,6));
                }
                auto* Stockroom=Component<UPointLightComponent>();
                Stockroom->SetWorldLocation(Rear+Up*309);
                Stockroom->SetSourceRadius(109);
                Stockroom->SetAttenuationRadius(990);
                Stockroom->SetLightColor(FLinearColor(.85f,.94f,1.f));
                Stockroom->SetIntensity(3430);
                Stockroom->SetCastShadows(true);
                B.Fixtures.Add(Stockroom);
                B.StockLight=Stockroom;
            }
            for(int Side=0;Side<2;Side++) {
                V N=Side?V(i,0,0):V(0,j,0);
                Rot R=N.Rotation();
                V T=Up^N;
                for(int l=0;l<=Floors;l++) Member(CementTrim,B.Center+N*883+Up*(410+l*940),V(34,1790,27),R);
                for(int l=0;l<Floors*3;l++) {
                    for(int bay=0;bay<Bays;bay++) {
                        V Base=B.Center+N*885+Up*(451+l*313.3333)+T*((bay+.5)*1760/Bays-880);
                        Member(CementTrim,Base,V(33,Bays==5?263:187,13),R);
                        const bool Balcony=(B.Top.StartsWith(TEXT("limestone"))&&l%3==1)||Dressing.FRand()<.087f;
                        if(Balcony&&!(Shop&&!Side&&bay>=Bays-2)) {
                            const int DeckSlot=B.Instances.Num();
                            Member(CementTrim,Base+N*61,V(136,210,14),R);
                            FBalustrade::Bars(Base+N*121+Up*57.,R,[&](V At,V Size) {
                                Member(Soffit,At,Size,R);
                            });
                            B.Balconies.Emplace(DeckSlot,B.Instances.Num()-1);
                        }
                    }
                }
                for(int s:{-1,1}) {
                    if(!Garage&&B.Front!=TEXT("mural")&&V::Dist2D(C,Origin)<6500) {
                        const int FirstRail=B.Instances.Num();
                        auto* FrameSteel=Soffit;
                        // Butt the sill into the jamb and downpipe. The
                        // upright starts on its upper face. Intersecting
                        // these solids ejects the rail as the bolts let go.
                        const double JambDepth=Shop?25.:17.;
                        // The diner has a layer of fluted cladding in
                        // front of the steel. Leave it on the facade.
                        const bool Clad=B.Front.StartsWith(TEXT("diner"));
                        const double SillFace=Clad?888.:899.5;
                        const double SillDepth=SillFace-(Shop?878.5:880.5);
                        const double UprightDepth=Clad?7.:12.;
                        Member(FrameSteel,B.Center+N*(897.5-.5*JambDepth)+T*s*231+Up*142,V(JambDepth,11,283),R);
                        Member(FrameSteel,B.Center+N*(881.+.5*UprightDepth)+T*s*558+Up*166.25,V(UprightDepth,9,233.5),R);
                        Member(FrameSteel,B.Center+N*(SillFace-.5*SillDepth)+T*s*523.5+Up*43,V(SillDepth,574.,13),R);
                        for(int Slot=FirstRail;Slot<B.Instances.Num();++Slot) B.WindowRails.Add(Slot);
                        if(!Shop) Member(FrameSteel,B.Center+N*875+T*s*24+Up*125,V(20,5,67),R);
                    }
                    Member(CementTrim,B.Center+N*886+T*s*849+Up*205,V(41,54,410),R);
                    Member(Poles,B.Center+N*893+T*s*817+Up*B.Size.Z*.5,V(13,13,B.Size.Z),R);
                }
                // The rectangular source belongs to the underside
                // of this row of tubes, including the short work light.
                const V TubeOffset=Garage?V(900,-493,321):V(FPart::SoffitOffset+FPart::SoffitTubeOffset,0,288);
                const V TubeSize=Garage?V(7,122,6):V(7,158,4);
                const double TubePitch=Garage?0.:438.;
                const V BankCentre=B.Center+N*TubeOffset.X+T*TubeOffset.Y+Up*TubeOffset.Z;
                if(Garage) {
                    // The roll and guides frame the 8.9 m metal curtain.
                    // Conduit and a short covered work light sit over the
                    // personnel door. No shopping-window trim crosses it.
                    const FPart Door=B.GarageDoor(N);
                    if(V::Dist2D(C,Origin)<6000) {
                        auto* Sheet=DoorMesh(Door,false);
                        Sheet->RegisterComponent();
                        B.Curtains.Add(Sheet);
                    }
                    const auto Hardware=[&](Batch* Pool,double Out,double Along,double Z,V Size) {
                        Member(Pool,B.Center+N*Out+T*Along+Up*Z,Size,R);
                    };
                    auto* Rim=Group(TEXT("oxidized"));
                    for(double Post:{-98.,808.}) {
                        Hardware(Soffit,889,Post,199,V(18,16,394));
                        Hardware(Rim,898,Post+4,199,V(3,5,390));
                    }
                    Hardware(Soffit,897,355,381,V(43,933,36));
                    Hardware(Rim,919,355,366,V(5,930,4));
                    Hardware(Steel,887,355,13,V(15,900,15));
                    Hardware(Soffit,888,-493,325,V(17,148,19));
                    Hardware(Group(TEXT("oxidized")),905,-493,335,V(51,152,5));
                    for(double Along:{-560.,-426.})
                        Hardware(Steel,904,Along,322,V(28,5,23));
                    B.DoorHardware[Side]=B.Instances.Num();
                    Hardware(Steel,890,-489,118,V(18,7,40));
                    Hardware(Rim,890,-534,116,V(20,19,7));
                    if(OpenShop) Member(Glow,BankCentre,TubeSize,R);
                }
                if(!OpenShop) continue;
                if(!Garage) {
                    const int TrimStart=B.Instances.Num();
                    Member(Soffit,B.Center+N*932+Up*297,V(110,1628,11),R);
                    auto* Tubes=Shop?Group(B.Diffuser(),TEXT("Cube"),false):Glow;
                    for(int Fixture:{-1,0,1}) Member(Tubes,BankCentre+T*(Fixture*TubePitch),TubeSize,R);
                    if(Shop) for(int SlotId=TrimStart;SlotId<B.Instances.Num();SlotId++) B.FittingSlots.Add(SlotId);
                }
                if(V::Dist2D(C,Origin)<6000) {
                    auto* L=Component<UPointLightComponent>();
                    L->SetWorldLocation(Garage?B.Center+N*928-T*493+Up*312:B.Center+N*1020+Up*244);
                    L->SetAttenuationRadius(820); L->SetIntensity(630);
                    L->SetLightColor(FLinearColor(1,.52f,.21f)); L->SetCastShadows(false);
                    L->SetSourceRadius(42);
                    B.Fixtures.Add(L);
                    if(B.Front.EndsWith(TEXT("_pane"))) {
                        // A rect light stops abruptly behind its emitting
                        // plane. Mount it just below the tubes so the whole
                        // doorway stays on the lit side of that plane.
                        auto* Interior=Component<URectLightComponent>();
                        // The reflector spreads the same output over the tray.
                        // A narrow source here burns out skin close to the tubes.
                        const V Reflector=Garage?BankCentre:BankCentre-N*FPart::SoffitTubeOffset;
                        Interior->SetWorldLocationAndRotation(Reflector-Up*(.5*TubeSize.Z+1.),
                            Rot(-90.,R.Yaw,0.));
                        Interior->SetIntensityUnits(ELightUnits::Candelas);
                        Interior->SetSourceWidth(2.*TubePitch+TubeSize.Y);
                        Interior->SetSourceHeight(Garage?34.f:float(FPart::SoffitWidth));
                        Interior->SetBarnDoorAngle(57);
                        Interior->SetBarnDoorLength(25);
                        Interior->SetAttenuationRadius(1530);
                        Interior->SetIntensity(SoffitCandelas(B)*(Garage?1.f:Tune.ShopLight));
                        Interior->SetLightColor(FSite::TubeColour(B.CoolBank()));
                        // Under the soffit the sun cannot resolve shoe contact.
                        // Trace the ankle scale in world space under the bank.
                        Interior->ContactShadowLengthInWS=true;
                        Interior->ContactShadowLength=14.f;
                        // The screen trace samples the centre tube. Leave
                        // the two side tubes to the area light's shadow.
                        Interior->ContactShadowCastingIntensity=1.f/3.f;
                        Interior->SetCastShadows(true);
                        Interior->SetVolumetricScatteringIntensity(.38f);
                        B.Fixtures.Add(Interior);
                        Frontage(Sites.Num()-1,N,Soffit,L);
                    }
                }
            }
            // End the upper glazing bars at the faces of the removable
            // jambs and mullions. A continuous bar through the steel
            // starts a freed post embedded in another solid. Append the
            // returns after both fronts so saved trim indices stay stable.
            if(Shop&&!Garage) for(V N:{V(i,0,0),V(0,j,0)}) for(double Side:{-1.,1.}) {
                auto Header=[&](double Start,double End) {
                    Member(Soffit,B.Center+N*884.+(Up^N)*(Side*.5*(Start+End))+Up*257.,
                        V(13.,End-Start,6.),N.Rotation());
                };
                Header(231.+5.5,558.-4.5);
                Header(558.+4.5,817.-6.5);
            }
        }
        if(!Near) continue;
        Sidewalk(C,Grade);
        for(int a:{0,1}) {
            Rot R(0,90*a,0);
            auto P=[&](double X,double Y,double Z){return C+R.RotateVector(V(X,Y,Z));};
            for(int k=-3;k<=3;k++) Place(Lines,P(k*450,-2590,.123),V(195,10,1),R);
            for(int s:{-1,1}) {
                // The sloped 42 cm channel and its grates end at 2010.9.
                // Keep the 8 cm marking on the asphalt beyond that joint.
                Place(Paint,P(0,s*2016,.146),V(3810,8,1),R);
                for(int k=-5;k<=5;k++) Place(Lines,P(s*1770,-2600+k*92,.151),V(244,49,1),R);
            }
            auto& Signal=Crossings.AddDefaulted_GetRef();
            Signal.Base=P(-1380,-1938,0);Signal.Outward=R.RotateVector(-V::RightVector);
            Signal.Lamp=true;
            LampPoles.Add(Signal.Base);
            // The iron socket stays bolted to the paving when the tube
            // shears at its collar. Track the tube by collision instance.
            Place(Sockets,Signal.Base+Up*13.7,V(100.),R);
            const int Mast=Place(LampMasts,Signal.Base+Up*294.,V(14,14,570),R);
            Signal.Slots.Emplace(LampMasts,Mast);
            SignalParts.Add({LampMasts,Mast},Crossings.Num()-1);
            const int Arm=Place(Poles,P(-1380,-2048,572),V(8,8,224),Rot(0,90*a,90));
            Signal.Slots.Emplace(Poles,Arm);
            SignalParts.Add({Poles,Arm},Crossings.Num()-1);
            const int Housing=Place(Lantern,Signal.Head()+Up*6.,V(100.),R);
            Signal.Slots.Emplace(Lantern,Housing);
            SignalParts.Add({Lantern,Housing},Crossings.Num()-1);
            const V LensDims(30,53,11);
            const V LensSeat=Signal.Head()-Up*1.5;
            Signal.Slots.Emplace(LensGlass,Place(LensGlass,LensSeat,LensDims,R));
            {
                auto* L=Component<URectLightComponent>();
                Signal.Bulb=L;
                // The iron cap backs a downward oval diffuser. Match
                // its face area and aspect just outside the glass.
                const double ApertureScale=.5*FMath::Sqrt(UE_DOUBLE_PI);
                L->SetWorldLocationAndRotation(LensSeat-Up*(.5*LensDims.Z+1.),Rot(-90.,R.Yaw,0.));
                L->SetSourceWidth(float(LensDims.Y*ApertureScale));
                L->SetSourceHeight(float(LensDims.X*ApertureScale));
                L->SetAttenuationRadius(1890);
                // Each intact pole lights the block. The renderer follows
                // the viewer and fades out over one pool of light.
                L->SetMaxDrawDistance(7100.f);
                L->SetMaxDistanceFadeRange(L->AttenuationRadius);
                L->SetLightColor(FLinearColor(1,.62f,.33f)); L->SetIntensity(8120);
                L->SetCastShadows(true);
            }
        }
    }
    }
    // Append after the lane covers to retain their slots. Junction lids
    // belong to the paving, independent of a signal bending or breaking.
    for(const auto& Signal:Crossings) if(!Signal.Lamp) {
        const V N=Signal.Outward;
        const V Lid=Signal.Base+N*438.-(Up^N)*594.+Up*.05;
        Manholes->AddInstance(FTransform(N.Rotation(),Lid),true);
    }
    // Connect both islands to Bell Street along the east-west avenue.
    for(int Side:{-1,1}) {
        const int Gap=FInvasion::Spacing-FInvasion::Outpost-12;
        for(int i=0;i<Gap;i++) {
            V Middle(Side*(12+i+.5)*CityBlockCm,0,0);
            Place(Road,Middle-Up*30,V(CityBlockCm,1460,60));
            for(int j:{-1,1}) {
                Place(Walk,Middle+V(0,j*701,26),V(CityBlockCm,50,82));
                for(int s=-4;s<=4;s++) Place(Lines,Middle+V(s*560,j*321,.149),V(254,9,1));
                Place(Poles,Middle+V(0,j*702,533),V(46,46,1096));
                for(int s:{-1,1}) {
                    V D(s*CityBlockCm*.5,0,-979);
                    Place(Poles,Middle+V(0,j*702,1070)+D*.5,V(19,19,D.Size()),FRotationMatrix::MakeFromZ(D).Rotator());
                }
            }
        }
    }
    auto* Collar=Group(TEXT("castIron"),TEXT("/Game/Street/TreeIron"),false);
    auto* Bed=Group(TEXT("drainBed"),TEXT("Cylinder"),false);
    TreePits([&](V Base,int) {
        const double Towards=FMath::Sign(Base.Y);
        const Rot Tilt(0,0,Towards*1.47);
        const V Centre=Base+V(0,Towards*5.,5.72);
        Place(Bed,Centre-Up*.88,V(79,67,1.96),Tilt);
        Collar->AddInstance(FTransform(Tilt,Centre,V(.84,.72,1.)),true);
    });
    auto Vehicle=[&](const TCHAR* Name,V P,V Size,float Yaw) {
        Skin* Hull=Model(Name,P+Up*(Size.Z/2+1),1);
        Hull->SetWorldRotation(Rot(0,Yaw,0));
        Hull->bUseComplexAsSimpleCollision=false;
        FCoachwork& Car=Coachwork.Add(Hull);
        Car.Extent=Size*.5;
        // The layout length reserves parking space. Map the first and
        // last deformation stations onto the real ends of the vehicle.
        double NoseDistance=0.;
        const auto& Panels=LoadScan(Name);
        for(int i=4*FWheel::Sections;i<Panels.Num();++i)
            for(V At:Panels[i].P) NoseDistance=FMath::Max(NoseDistance,100.*FMath::Abs(At.X));
        check(NoseDistance>0.);
        Car.Extent.X=NoseDistance;
        Car.Mass=Size.X>800?6800:1430;
        Car.Model=Name;
        Vehicles.Add(Hull);
        FitVehicle(Hull,0.);
    };
    Vehicle(TEXT("cab"),V(1120,-470,0),V(446,186,149),0);
    Vehicle(TEXT("van"),V(-1640,470,0),V(521,207,242),180);
    Vehicle(TEXT("coach"),V(3390,351,0),V(1100,245,323),180);
    // A westbound cab meets the crossing on green while the van
    // approaches from the side street and brakes at the light.
    Vehicle(TEXT("cab"),V(2.*CityBlockCm+1120.,351,0),V(446,186,149),180);
    Vehicle(TEXT("van"),V(CityBlockCm+486,-2030,0),V(521,207,242),90);
}

// The three lit trays share one area light on each elevation. Keep
// its output and emitting span on the surviving diffusers. Rebuild only
// on detachment, restore or an adjustment of the shop light output.
void FStreet::SoffitLights(int Site)
{
    if(!Sites.IsValidIndex(Site)) return;
    const auto& B=Sites[Site];
    if(B.FittingSlots.IsEmpty()||B.Front.StartsWith(TEXT("repair"))) return;
    for(auto* Source:B.Fixtures) {
        auto* Bank=Cast<URectLightComponent>(Source);
        if(!Bank||!Bank->IsVisible()) continue;
        const float Full=SoffitCandelas(B)*Tune.ShopLight;
        // The three tubes are still instanced until the shop opens.
        if(!B.Open) { Bank->SetIntensity(Full); continue; }
        const V Along=Bank->GetRightVector(),Out=Along^Up;
        const V Origin=Bank->GetComponentLocation();
        int Tubes=0;
        double Low=DBL_MAX,High=-DBL_MAX;
        for(const auto& [Panel,Tray]:Parts) {
            if(Tray.Site!=Site||Tray.Kind!=FPart::Prop||!Tray.Soffit()||
               (Tray.Angle.Vector()|Out)<.99||!Panel->GetNumChildrenComponents()) continue;
            const auto& Box=Panel->GetChildComponent(0)->Bounds;
            const double At=(Box.Origin-Origin)|Along;
            const double Half=Box.BoxExtent|Along.GetAbs();
            Low=FMath::Min(Low,At-Half);
            High=FMath::Max(High,At+Half);
            ++Tubes;
        }
        Bank->SetIntensity(Tubes==3?Full:Full*Tubes/3.f);
        if(Tubes==3) continue;
        if(!Tubes) Bank->SetVisibility(false);
        else {
            Bank->SetWorldLocation(Origin+Along*(.5*(Low+High)));
            Bank->SetSourceWidth(float(High-Low));
        }
    }
}

void FStreet::PowerOff(int Index)
{
    for(auto* Light:Sites[Index].Fixtures) Light->SetVisibility(false);
    // The tubes use emissive paint. They share the stockroom circuit
    // even on an earlier save where the case stayed bolted to a ruin.
    for(auto& [Cabinet,Stock]:Displays)
        if(Parts.FindChecked(Cabinet).Site==Index) Stock.Disconnect(Surface(TEXT("streetLensOff")));
}

void FStreet::StockShops()
{
    TreePits([&](V Base,int Site) {
        FPart Tree;
        Tree.Kind=FPart::Timber; Tree.Finish=TEXT("bark"); Tree.Center=Base+Up*245; Tree.Size=V(38,38,490);
        Tree.Site=Site;
        Add(Tree);
    });
    Dock();
    OpenNearbyShops();
    if(Demolition||PlaySlot==3) {
        // The demolition scenario starts at a stripped building. At the
        // two north columns the concrete has already been cut back to
        // the reinforcement. Leave the shoes and heads in place. The
        // remaining section uses the same impact law as every other pier.
        TArray<UPrimitiveComponent*> Cut;
        for(auto& [M,P]:Parts) if(P.Kind==FPart::Column&&Sites[P.Site].Center.Equals(V(1710,1710,9))&&P.Center.Y>1710)
            Cut.Add(M);
        for(auto* M:Cut) {
            FPart Stem=Parts[M];
            Remove(M);
            for(double End:{-1.,1.}) {
                FPart Sleeve=Stem;
                Sleeve.Kind=FPart::Prop;
                Sleeve.Finish=TEXT("jacket");
                Sleeve.Size.Z=End>0?134.:29.;
                Sleeve.Center+=Up*(End*(Stem.Size.Z-Sleeve.Size.Z)*.5);
                Add(Sleeve);
            }
            Stem.Center-=Up*52.5;
            Stem.Size=V(7.,8.,Stem.Size.Z-163.);
            Stem.Finish=TEXT("oxidized");
            Add(Stem);
        }
    }
}

void FStreet::OpenStreet(int Region,int Index)
{
    // One bit per street. A moved bin or ruptured hydrant belongs to
    // the checkpoint even when the player crosses to another city.
    const uint32 Bit=1u<<((Region+1)*5+Index+2);
    if(StockedStreets&Bit) return;
    StockedStreets|=Bit;
    for(int s:{-1,1}) {
        FPart Pipe;
        Pipe.Kind=FPart::Prop; Pipe.Finish=TEXT("hydrant");
        Pipe.Center=V((Region*FInvasion::Spacing+Index)*CityBlockCm+1020*s,702*s,59.1);
        Pipe.Size=V(34,34,92);
        Add(Pipe);
    }
    if(Index==0) {
        V Center(Region*FInvasion::Spacing*CityBlockCm,0,9);
        auto Loose=[&](const TCHAR* Finish,V At,V Size,double Yaw) {
            FPart Item;
            Item.Kind=FPart::Loose;Item.Finish=Finish;Item.Size=Size;
            Item.Center=Center+At+Up*(Size.Z*.5+1);Item.Angle=Rot(0,Yaw,0);
            Add(Item);
        };
        Loose(TEXT("ph_bin"),V(2261,744,0),V(61,56,86),49);
        Loose(TEXT("ph_rustbin"),V(-1156,-724,0),V(59,55,83),11);
        Loose(TEXT("ph_bin"),V(2642,-756,0),V(61,56,86),115);
        Loose(TEXT("ph_rustbin"),V(-712,1108,0),V(60,55,83),135);
        Loose(TEXT("ph_sack"),V(-1268,-744,0),V(58,38,19),-24);
        Loose(TEXT("ph_sack"),V(-1341,-752,0),V(58,38,19),11);
        Loose(TEXT("ph_sack"),V(-1334,-752,21),V(58,38,19),-8);
    }
}

void FStreet::OpenNearbyShops()
{
    const V Around=Player.Pos();
    for(int Region:{0,-1,1}) for(int i=-2;i<=2;i++) {
        const V Mid((Region*FInvasion::Spacing+i)*CityBlockCm,0,9);
        if(V::DistSquared2D(Around,Mid)<7800.*7800.) OpenStreet(Region,i);
    }
    for(int Site:Shops) {
        const double D=V::DistSquared2D(Player.Pos(),Sites[Site].Center);
        if(!Sites[Site].Open&&D<7100.*7100.) OpenBuilding(Site);
        // A glass storefront already exposes the back wall. Furnish
        // the entire room before its first draw, including on old saves.
        if(Sites[Site].Open) OpenStockroom(Site);
    }
}

void FStreet::OpenStockroom(int Site)
{
    if(Stockrooms.Contains(Site)||!Shops.Contains(Site)) return;
    Stockrooms.Add(Site);
    // Never restock a ruin, even when streaming an older checkpoint.
    bool Standing=false;
    for(const auto& Pair:Parts) if(Pair.Value.Site==Site&&Pair.Value.Kind==FPart::Column) {Standing=true;break;}
    if(!Standing) return;
    const auto& B=Sites[Site];
    V Origin(FInvasion::City(FMath::RoundToInt(B.Center.X/CityBlockCm))*FInvasion::Spacing*CityBlockCm,0,0);
    V Arm=B.Center-Origin;
    FRandomStream Units(Site+317);
    for(V N:{V(-FMath::Sign(Arm.X),0,0),V(0,-FMath::Sign(Arm.Y),0)}) {
        auto Fixture=[&](const TCHAR* Id,V Local,V Size,int Side=1) {
            FPart Unit;
            Unit.Site=Site;Unit.Finish=Id;Unit.Kind=FPart::Prop;Unit.Size=Size;
            Unit.Angle=N.Rotation();
            Unit.Center=B.Center+Unit.Angle.RotateVector(Local);
            if(Side<0) Unit.Angle.Yaw+=180;
            Add(Unit);
        };
        if(B.Front==TEXT("diner_pane")) {
            if(N.X!=0) Fixture(TEXT("register"),V(-475,0,52),V(121,648,104));
            continue;
        }
        // Rear bays face back toward the entrance and keep a repair
        // passage between the cases and the brick party wall.
        for(int k=-1;k<=1;k++) {
            double Width=Units.FRandRange(257.,294.);
            // The canopy overhangs the upper tray by 4 cm. Leave
            // room for the open stock lip across from the register.
            Fixture(TEXT("display"),V(-772,k*321,123),V(66,Width,246));
        }
        if(N.X!=0) {
            // Centre the checkout between the cross-aisle gondola
            // (206 cm half span) and the projecting refrigerated trays.
            // At 162 cm the counter started inside the other display.
            constexpr double Checkout=456.;
            Fixture(TEXT("register"),V(-Checkout,-215,52),V(121,384,104));
            Fixture(TEXT("register"),V(-Checkout,265,52),V(121,378,104),-1);
        }
    }
    Dirty=true;
}

Mesh* FStreet::FitHydrant(const FPart& Part)
{
    // Keep the nozzle hulls and the stem on one pressure body. Both
    // meshes share the same pivot after the flange tears off.
    auto Fit=[&](const TCHAR* AssetPath,const TCHAR* Finish) {
        auto* M=Component<Mesh>();
        M->SetStaticMesh(Asset<UStaticMesh>(AssetPath));
        M->SetMaterial(0,Surface(Finish));
        M->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        M->SetWorldLocationAndRotation(Part.Center,Part.Angle);
        return M;
    };
    auto* Barrel=Fit(TEXT("/Game/Street/ValveShell"),TEXT("hydrant"));
    auto* Hardware=Fit(TEXT("/Game/Street/ValveSteel"),TEXT("valveIron"));
    Hardware->AttachToComponent(Barrel,FAttachmentTransformRules::KeepWorldTransform);
    return Barrel;
}

void FStreet::Furnish(int Site)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_Furnish);
    Awnings(Site);
    Soffits(Site);
    Signs(Site);
    const auto& B=Sites[Site];
    V Origin(FInvasion::City(FMath::RoundToInt(B.Center.X/CityBlockCm))*FInvasion::Spacing*CityBlockCm,0,0);
    V Arm=B.Center-Origin;
    FRandomStream Units(Site+331);
    auto Fixture=[&](V N,const TCHAR* Kind,V Position,V Size,int Side=1) {
        FPart P;
        P.Site=Site; P.Kind=FPart::Prop; P.Finish=Kind;
        P.Angle=N.Rotation(); P.Size=Size;
        P.Center=B.Center+P.Angle.RotateVector(Position);
        if(Side<0) P.Angle.Yaw+=180;
        Add(P);
    };
    for(V N:{V(-FMath::Sign(Arm.X),0,0),V(0,-FMath::Sign(Arm.Y),0)}) {
            const bool Egress=FMath::Abs(N.Y)>.5;
            if(Egress) {
                const int Levels=FMath::RoundToInt((B.Size.Z-410)*3./940.);
                // Keep the grate just below the window sills. Each
                // ladder reaches the side opening in the landing above.
                for(int Floor=0;Floor<Levels;++Floor) {
                    const double Deck=438.+Floor*(940./3.);
                    Fixture(N,TEXT("EscapeLanding"),V(946.,549.,Deck+24.),V(130.,474.,164.));
                    if(Floor+1<Levels) Fixture(N,TEXT("EscapeLadder"),V(946.,790.,Deck+940./6.),V(66.,8.4,311.));
                }
            }
            for(int Floor=0;Floor<3;Floor++) {
                if(Floor>0&&Units.FRand()<.33) continue;
                double Bay=Units.RandRange(-2,1)+.5;
                if(Egress&&Bay>1.) Bay=-Bay;
                const double Seat=B.Size.X*.5+CompressorSetback+CompressorRail*.5;
                Fixture(N,TEXT("compressor"),V(Seat,Bay*1670/6,523+Floor*313.33),V(59,96,66));
            }
            if(B.Front==TEXT("diner_pane")) {
                for(int k=-2;k<=1;k++) {
                    const double Bay=FSite::DiningBay(k);
                    Fixture(N,TEXT("tabletop"),V(568,Bay,39),V(108,124,78));
                    for(int Side:{-1,1})
                        Fixture(N,TEXT("booth"),V(568,Bay+Side*97,43),V(112,60,86),Side);
                }
                continue;
            }
            for(int Bay:{-1,0,1}) {
                FPart P;
                P.Kind=FPart::Prop; P.Site=Site; P.Finish=TEXT("display");
                P.Angle=N.Rotation();
                P.Size=V(75,Bay?316:412,Bay?138:223);
                P.Center=B.Center+N*(Bay?733:361)+(Up^N)*Bay*422+Up*(P.Size.Z*.5);
                Add(P);
            }
    }
}

namespace {
const V RegisterFoot(-5.,-123.,60.5);

template<class F> void TerminalParts(float Roll,F Visit)
{
    const FQuat Tilt(V::ForwardVector,Roll);
    auto Member=[&](const TCHAR* Material,V Base,V Extent,Rot Angle=Rot::ZeroRotator) {
        Visit(Material,RegisterFoot+Tilt.RotateVector(Base-RegisterFoot),Extent,(Tilt*Angle.Quaternion()).Rotator());
    };
    Member(TEXT("iron"),V(-5,-123,83),V(9,8,45));
    Member(TEXT("rubber"),V(-5,-123,103),V(11,55,39),Rot(13,0,0));
    Member(TEXT("glass"),V(2,-123,104),V(2,48,33),Rot(13,0,0));
    Member(TEXT("mint"),V(4,-123,116),V(3,34,2));
}
}

double FStreet::BendRegister(Skin* Body,FPart& Piece,V At,V Axis,double WorkJ)
{
    if(Body->IsSimulatingPhysics()||WorkJ<=0.||
        (Sites.IsValidIndex(Piece.Site)&&Sites[Piece.Site].Front==TEXT("diner_pane"))) return 0.;
    const FTransform Pose=Body->GetComponentTransform();
    const V Local=Pose.InverseTransformPosition(At);
    if(Local.Z<=67.) return 0.; // the till and belt stay on the base
    const V Tangent=(V::ForwardVector^(Local-RegisterFoot)).GetSafeNormal();
    const double Across=Pose.InverseTransformVectorNoScale(Axis)|Tangent;
    // Treat the 90 x 80 mm stem as a 1 mm steel tube. Plastic moment
    // in N m is 235 N/mm² times the hollow section modulus, divided
    // by 1000. Pay M * angle from the tangential share of closing work.
    constexpr double YieldMoment=.235*(90.*80.*80.-88.*78.*78.)*.25;
    const double Stroke=WorkJ*Across*FMath::Abs(Across)/YieldMoment;
    const float Next=FMath::Clamp(float(Piece.RegisterRoll+Stroke),-FPart::RegisterStop,FPart::RegisterStop);
    const double Travel=double(Next)-Piece.RegisterRoll;
    if(FMath::Abs(Travel)<1.e-5) return 0.;

    // Locate the original visual members by their authored seats, so
    // attached deposits and the other counter fittings are left alone.
    TArray<Mesh*,TInlineAllocator<4>> Station;
    TerminalParts(Piece.RegisterRoll,[&](const TCHAR*,V Seat,V,Rot) {
        for(USceneComponent* Child:Body->GetAttachChildren()) if(auto* Trim=Cast<Mesh>(Child))
            if(Trim->GetRelativeLocation().Equals(Seat,.01)) {Station.Add(Trim);break;}
    });
    if(Station.Num()!=4) return 0.;
    // Only refit into free space. Turning the fixed post into a nearby
    // body would give it a second impulse during depenetration.
    FCollisionQueryParams Query;
    Query.AddIgnoredComponent(Body);
    bool Clear=true;
    TerminalParts(Next,[&](const TCHAR*,V Seat,V Size,Rot Angle) {
        if(World->OverlapBlockingTestByChannel(Pose.TransformPosition(Seat),Pose.GetRotation()*Angle.Quaternion(),
            ECC_Visibility,FCollisionShape::MakeBox(Size*.5),Query)) Clear=false;
    });
    if(!Clear) return 0.;
    int Slot=0;
    TerminalParts(Next,[&](const TCHAR*,V Seat,V,Rot Angle) {
        Station[Slot++]->SetRelativeLocationAndRotation(Seat,Angle);
    });
    if(Anchor==Body&&Hook.Z>67.) {
        const FQuat Turn(V::ForwardVector,Travel);
        Hook=RegisterFoot+Turn.RotateVector(Hook-RegisterFoot);
        Strand.ContactNormal=Turn.RotateVector(Strand.ContactNormal);
    }
    Piece.RegisterRoll=Next;
    DressFixture(Body,Piece,true);
    Dirty=true;
    Sound(TEXT("buckle1"),At);
    return FMath::Min(WorkJ,FMath::Abs(Travel)*YieldMoment);
}

// The root is a single carryable body. Feet, upholstery, vents, and
// place settings inherit its orientation, including after a checkpoint.
void FStreet::DressFixture(Skin* Body,const FPart& Piece,bool Refit)
{
    Body->SetVisibility(false);
    // Keep a single rigid body and a single saved transform. Build the
    // convex pieces from the same local fittings as the visible fixture
    // so the space under a table or behind a register remains open.
    TArray<TArray<V>> Shapes;
    FProcMeshSection Bounds;
    const bool SignalHead=Piece.Finish==TEXT("yellow");
    TMap<Mat*,Batch*> HeadBatches;
    auto Attach=[&](const TCHAR* Finish,V Offset,V Size,const TCHAR* Type,Rot Turn){
        if(Refit) return;
        if(SignalHead) {
            // Four small local batches share the one moving rigid body.
            auto* Material=Surface(Finish);
            auto*& Pool=HeadBatches.FindOrAdd(Material);
            if(!Pool) {
                Pool=Component<Batch>();
                Pool->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                Pool->SetStaticMesh(Asset<UStaticMesh>(FString(TEXT("/Game/Street/Street"))+Type));
                Pool->SetMaterial(0,Material);
                Pool->AttachToComponent(Body,FAttachmentTransformRules::SnapToTargetIncludingScale);
            }
            Pool->AddInstance(FTransform(Turn,Offset,Size/100.));
            return;
        }
        auto* M=Shape(Type,Finish,Piece.Center+Piece.Angle.RotateVector(Offset),Size,
            (Piece.Angle.Quaternion()*Turn.Quaternion()).Rotator());
        M->AttachToComponent(Body,FAttachmentTransformRules::KeepWorldTransform);
    };
    auto Fit=[&](const TCHAR* Finish,V Offset,V Size,const TCHAR* Type=TEXT("Cube"),Rot Turn=Rot::ZeroRotator){
        Attach(Finish,Offset,Size,Type,Turn);
        const bool Round=FCString::Strcmp(Type,TEXT("Cylinder"))==0;
        auto& Points=Shapes.AddDefaulted_GetRef();
        const int Corners=Round?16:4;
        const FQuat Rotation=Turn.Quaternion();
        for(int i=0;i<Corners;++i) {
            const double Phi=2.*UE_DOUBLE_PI*i/Corners;
            const double X=Round?FMath::Cos(Phi):(i&1?1.:-1.);
            const double Y=Round?FMath::Sin(Phi):(i&2?1.:-1.);
            for(double End:{-1.,1.}) {
                const V P=Offset+Rotation.RotateVector(Size*V(X,Y,End)*.5);
                Points.Add(P);
                Bounds.SectionLocalBox+=P;
            }
        }
    };
    if(SignalHead) {
        Attach(TEXT("yellow"),V::ZeroVector,Piece.Size,TEXT("Cube"),Rot::ZeroRotator);
        Body->GetBodySetup()->AggGeom.BoxElems.Emplace(Piece.Size.X,Piece.Size.Y,Piece.Size.Z);
        Bounds.SectionLocalBox+=Piece.Size*.5;
        Bounds.SectionLocalBox+=Piece.Size*-.5;
        const Rot FaceAxis=FRotationMatrix::MakeFromZ(V::ForwardVector).Rotator();
        FCrossing::Faces([&](int,FCrossing::EFace Element,V Offset,V Size) {
            if(Element==FCrossing::EFace::Shade) Fit(TEXT("iron"),Offset,Size);
            else Fit(Element==FCrossing::EFace::Lens?TEXT("glass"):TEXT("rubber"),
                Offset,Size,TEXT("Cylinder"),FaceAxis);
        });
        // The cast sections also read from behind when the lenses land down.
        for(int Side:{-1,1}) Attach(TEXT("iron"),Up*(Side*17.5),
            V(Piece.Size.X+.28,Piece.Size.Y+.28,.86),TEXT("Cube"),Rot::ZeroRotator);
    } else if(Piece.Finish==TEXT("display")) {
        // A falling case lands on its projecting steel shelves. A box
        // around the cabinet alone let the product rows cross the
        // floor as it tipped forward. Keep the gaps between trays open.
        const FCaseLayout Layout(Piece.Size);
        // Every shelf has six planar faces, aligned to the back. A
        // native box has precisely the same extents and lets Chaos
        // use its box manifold for contacts with fallen cartons.
        auto& Boxes=Body->GetBodySetup()->AggGeom.BoxElems;
        Boxes.Reserve(Layout.Levels+2+int(Layout.Refrigerated()));
        auto Panel=[&](const TCHAR* Finish,V Offset,V Size) {
            Attach(Finish,Offset,Size,TEXT("Cube"),Rot::ZeroRotator);
            Boxes.Emplace_GetRef(Size.X,Size.Y,Size.Z).Center=Offset;
            Bounds.SectionLocalBox+=Offset-.5*Size;
            Bounds.SectionLocalBox+=Offset+.5*Size;
        };
        // The dry aisle uses a pale powder coat. The coolers behind it
        // have a dark liner and their own lamps. Both keep their finish
        // when carried, including a rack restored from a checkpoint.
        Panel(Layout.Refrigerated()?TEXT("display"):TEXT("shelfIvory"),V::ZeroVector,Piece.Size);
        for(int i=0;i<Layout.Levels;i++) Panel(TEXT("iron"),Layout.Tray(i),Layout.TraySize());
        Panel(TEXT("stripe"),Layout.Tray(Layout.Levels),Layout.TraySize());
        if(Layout.Refrigerated()) Panel(TEXT("enamel"),Layout.Hood(),Layout.HoodSize());
    } else if(Piece.Finish==TEXT("ventCap")) {
        Fit(TEXT("ventCap"),V::ZeroVector,Piece.Size);
        VentBars(Piece,[&](V Offset,V Size){Fit(TEXT("iron"),Offset,Size);});
    } else if(Piece.Finish==TEXT("register")&&Sites.IsValidIndex(Piece.Site)&&Sites[Piece.Site].Front==TEXT("diner_pane")) {
        const double Length=Piece.Size.Y;
        Fit(TEXT("iron"),V(0,0,-6),V(110,Length-7,91));
        Fit(TEXT("oxblood"),V(55,0,-4),V(6,Length-12,78));
        Fit(TEXT("canvas"),V(0,0,46),V(120,Length,10));
        Fit(TEXT("iron"),V(59,0,45),V(4,Length,8));
        for(int i=-2;i<=2;++i) {
            Fit(TEXT("canvas"),V(27,119*i,55),V(24,24,8),TEXT("Cylinder"));
            Fit(TEXT("iron"),V(32,119*i+33,61),V(16,16,20));
        }
        Fit(TEXT("rubber"),V(-13,179,73),V(46,111,44));
        Fit(TEXT("iron"),V(-12,179,103),V(48,117,18));
        for(int i:{-1,1}) {
            Fit(TEXT("glass"),V(2,179+28*i,70),V(23,23,26),TEXT("Cylinder"));
            Fit(TEXT("iron"),V(10,179+28*i,90),V(9,9,10),TEXT("Cylinder"));
        }
    } else if(Piece.Finish==TEXT("register")) {
        const double Length=Piece.Size.Y;
        Fit(TEXT("enamel"),V(0,0,-5),V(110,Length-7,91));
        Fit(TEXT("iron"),V(0,0,-44),V(109,Length-3,13));
        Fit(TEXT("canvas"),V(0,0,45),V(121,Length,9));
        Fit(TEXT("rubber"),V(11,51,50),V(75,Length-142,3));
        for(int Sign:{-1,1}) {
            Fit(TEXT("iron"),V(45*Sign,51,53),V(5,Length-139,7));
            Fit(TEXT("stripe"),V(56*Sign,0,11),V(2,Length-9,7));
        }
        Fit(TEXT("rubber"),V(10,-136,58),V(68,73,18));
        TerminalParts(Piece.RegisterRoll,[&](const TCHAR* Material,V Seat,V Size,Rot Angle) {
            Fit(Material,Seat,Size,TEXT("Cube"),Angle);
        });
        Fit(TEXT("cherry"),V(5,-79,51),V(24,16,2));
        Fit(TEXT("iron"),V(10,Length*.5-5,53),V(9,9,87),TEXT("Cylinder"),Rot(90,0,0));
    } else if(Piece.Finish==TEXT("compressor")) {
        const double Loss=FMath::Max(0.,59.-Piece.Size.X);
        // Keep the coil centred. The guard follows the front panel,
        // the feet fold in and the punched vents buckle in alternate rows.
        auto Casing=[&](const TCHAR* Finish,V Seat,V Span,const TCHAR* Type=TEXT("Cube"),Rot Turn=Rot::ZeroRotator) {
            V Offset=Seat;
            Rot Bend=Turn;
            if(Seat.X<=0.) Span.X-=Loss;
            else {
                Offset.X-=.5*Loss;
                if(Seat.Y<0.) {
                    Bend.Yaw+=((int(Seat.Z/4.)&1)?1.:-1.)*Loss*.48;
                    Offset.X-=Loss*.038;
                }
            }
            if(Refit) {
                for(USceneComponent* Child:Body->GetAttachChildren()) if(auto* Trim=Cast<Mesh>(Child))
                    if(Trim->GetRelativeLocation().Equals(Seat,.01)&&Trim->GetRelativeRotation().Quaternion().Equals(Turn.Quaternion(),.001)) {
                        Trim->SetRelativeTransform(FTransform(Bend,Offset,Span/100.));
                        break;
                    }
            }
            Fit(Finish,Offset,Span,Type,Bend);
        };
        Casing(TEXT("canvas"),V::ZeroVector,V(57,96,66));
        Casing(TEXT("rubber"),V(29,12,0),V(56,56,2),TEXT("Cylinder"),Rot(90,0,0));
        Casing(TEXT("iron"),V(31,12,0),V(14,14,4),TEXT("Cylinder"),Rot(90,0,0));
        for(int k=0;k<6;k++) Casing(TEXT("iron"),V(32,12,0),V(2,52,1.8),TEXT("Cube"),Rot(0,0,k*30));
        for(int k=-5;k<=5;k++) Casing(TEXT("iron"),V(29,-31,k*4),V(3,19,1.55));
        for(int Side:{-1,1}) Casing(TEXT("oxidized"),V(-CompressorSetback,Side*32,-34),V(CompressorRail,7,5));
    } else if(Piece.Finish==TEXT("booth")) {
        Fit(TEXT("iron"),V(0,0,-29),V(93,39,28));
        Fit(TEXT("oxblood"),V(0,0,-8),V(111,57,23));
        Fit(TEXT("oxblood"),V(0,22,17),V(112,13,51));
        for(int i=-4;i<=4;i++) Fit(TEXT("oxblood"),V(i*12,17,23),V(14,15,37),TEXT("Cylinder"));
        Fit(TEXT("iron"),V(0,22,42),V(112,14,3));
    } else {
        Fit(TEXT("iron"),V(0,0,-37),V(62,41,4));
        Fit(TEXT("iron"),V::ZeroVector,V(14,14,74),TEXT("Cylinder"));
        Fit(TEXT("canvas"),V(0,0,36),V(108,124,6));
        for(int Side:{-1,1}) {
            Fit(TEXT("canvas"),V(0,Side*36,40),V(28,28,2),TEXT("Cylinder"));
            Fit(TEXT("oxblood"),V(25,Side*32,47),V(9,9,16),TEXT("Cylinder"));
        }
        Fit(TEXT("iron"),V(36,0,49),V(15,24,20));
        Fit(TEXT("canvas"),V(36,0,61),V(3,15,7));
    }
    Body->SetProcMeshSection(0,Bounds);
    if(!Shapes.IsEmpty()) Body->SetCollisionConvexMeshes(Shapes);
    if(SignalHead) {
        // The arm already includes the full 24 kg assembly at the
        // housing centre. Keep the centre and inertia on the housing.
        for(auto& Hull:Body->GetBodySetup()->AggGeom.ConvexElems) Hull.SetContributeToMass(false);
    }
}

void FStreet::Lighting()
{
    Component<USkyAtmosphereComponent>();
    auto* Cloud=Component<UVolumetricCloudComponent>();
    Cloud->SetMaterial(Asset<UMaterialInterface>(TEXT("/Engine/EngineSky/VolumetricClouds/m_SimpleVolumetricCloud_Inst")));
    Cloud->SetLayerBottomAltitude(1.47f);
    Cloud->SetLayerHeight(4.1f);
    Cloud->SetViewSampleCountScale(.62f);
    Cloud->SetShadowViewSampleCountScale(.43f);
    Cloud->SetReflectionViewSampleCountScale(.32f);
    Cloud->SetShadowTracingDistance(8.f);
    Sun=Component<UDirectionalLightComponent>();
    Sun->bCastCloudShadows=true;
    Sun->CloudShadowExtent=26.f;
    Sun->CloudShadowStrength=.45f;
    Sun->CloudShadowRaySampleCountScale=.53f;
    Sun->SetAtmosphereSunLight(true);
    Sun->SetLightSourceAngle(.83f);
    Sun->ContactShadowLengthInWS=true;
    Sun->ContactShadowLength=57.f;
    Sun->ContactShadowCastingIntensity=.91f;
    Sky=Component<USkyLightComponent>();
    Sky->SetRealTimeCapture(true);
    Sky->SetLowerHemisphereColor(FLinearColor(.025f,.028f,.034f));
    Fog=Component<UExponentialHeightFogComponent>();
    Fog->SetVolumetricFog(true);
    Fog->SetFogHeightFalloff(.16f);
    Fog->SetVolumetricFogScatteringDistribution(.62f);
    Fog->SetStartDistance(810);
    Fog->SetVolumetricFogDistance(14700);
    Fog->SetVolumetricFogAlbedo(FColor(200,218,237));
    Flash=Component<UPointLightComponent>();
    Flash->SetLightColor(FLinearColor(.82f,.89f,1)); Flash->SetAttenuationRadius(26300);
    Flash->SetCastShadows(false);
    EngineFlame=Asset<UMaterialInterface>(TEXT("/Game/Street/EngineFlame"));
    Aerosol=Asset<UMaterialInterface>(TEXT("/Game/Street/StreetAerosol"));
    AirBounds=Asset<UStaticMesh>(TEXT("/Engine/BasicShapes/Cube"));
    Drops=Group(TEXT("rain"),TEXT("Cube"),false);
    Drops->SetCastShadow(false);
    for(int i=0;i<2400;i++) Rain.Emplace(Rot(0,0,-12),V(Random.FRandRange(-1100,1100),Random.FRandRange(-1100,1100),Random.FRandRange(0,1190)),V(.0019,.0019,.23));
    Drops->AddInstances(Rain,false,true,false);
    Weather(0);
    Precipitation(0);
}

// Signed depths on a unit disk in material space, in capillary heights.
void FStreet::TimberLine(Mat* Coat,bool Plus,V DepthPlane)
{
    FLinearColor Line=FLinearColor::Transparent;
    const double Span=DepthPlane.Size2D();
    if(Tune.Gravity>0.f&&FMath::Abs(DepthPlane.Z)<Span) {
        const double Offset=DepthPlane.Z/Span;
        const double Submerged=(FMath::Acos(-Offset)+Offset*FMath::Sqrt(1.-Offset*Offset))/UE_DOUBLE_PI;
        const double Rise=100.*FMath::Sqrt(2.*.072/(1000.*.01*Tune.Gravity));
        Line=FLinearColor(float(DepthPlane.X/Rise),float(DepthPlane.Y/Rise),float(DepthPlane.Z/Rise),float(Submerged));
    }
    Coat->SetVectorParameterValue(Plus?TEXT("PlusWaterline"):TEXT("MinusWaterline"),Line);
}

void FStreet::WetTimber(UPrimitiveComponent* Piece,float Immersed,FVector2f CutDip,const FFlood::FCutFilm* Rim)
{
    if(Immersed<=0.f) return;
    auto* Grain=Cast<Mat>(Piece->GetMaterial(0));
    if(!Grain) return;
    auto* Film=SoakedTimber.Find(Grain);
    if(!Film) {
        // Never darken the shared bark or replace another finish such
        // as a charred surface. Keep one instance through later dips.
        if(Grain!=Surface(TEXT("log"))) return;
        auto* Coat=Mat::Create(Grain->Parent,Piece);
        Coat->CopyInterpParameters(Grain);
        Piece->SetMaterial(0,Coat);
        Film=&SoakedTimber.Add(Coat);
        Grain=Coat;
        const V Local=Piece->CalcBounds(FTransform::Identity).BoxExtent*Piece->GetComponentScale().GetAbs();
        Film->Diameter=float(FMath::Max(1.,2.*Local.GetMin()));
        Film->RimSpan=float(Local.GetMin()/FMath::Max(1.,Local.Z));
        Film->DryDetail=Grain->K2_GetVectorParameterValue(TEXT("Detail"));
    }
    Film->Dip=FMath::Max(Film->Dip,Immersed);
    // Use the same fixed spokes as runoff. Interpolating opposite rim
    // depths gives the wet fraction of each radius, measured by area.
    constexpr int N=FFlood::FCutFilm::Sectors;
    static_assert(N%4==0&&N<=16);
    if(Rim) for(int k=0;k<N;++k) if(Rim->WetBark&(1u<<k)) Film->BarkSoak[k]=1.f;
    for(int j=0;j<2;++j) {
        if(CutDip[j]<=0.f) continue;
        // Fit signed height over this cut from four measured diameters.
        // Directions stay fixed in material space as the stock rolls.
        V DepthPlane=V::ZeroVector;
        if(Rim&&Tune.Gravity>0.f) {
            static_assert(N%8==0);
            const float* D=Rim->Depth+j*N;
            double Mean=0.,AlongX=0.,AlongY=0.;
            bool Complete=true;
            for(int k=0;k<4;++k) {
                const double A=D[k*(N/8)],B=D[k*(N/8)+N/2];
                // Wake invalidates a spoke that has no water column.
                if(A==-1.||B==-1.) { Complete=false; break; }
                const double Angle=k*(UE_DOUBLE_PI/4.);
                Mean+=(A+B)*.125;
                AlongX+=(A-B)*.25*FMath::Cos(Angle);
                AlongY+=(A-B)*.25*FMath::Sin(Angle);
            }
            if(Complete) DepthPlane=V(AlongX,AlongY,Mean);
        }
        TimberLine(Grain,j!=0,DepthPlane);
        Film->CutDip[j]=FMath::Max(Film->CutDip[j],CutDip[j]);
        float CarriedArea=0.f;
        for(int k=0;k<N;++k) {
            float Area=CutDip[j];
            if(Rim) {
                const float* Depth=Rim->Depth+j*N;
                const float Edge=Depth[k],Core=.5f*(Edge+Depth[(k+N/2)%N]);
                Area=Edge>0.f?1.f:0.f;
                if((Edge>0.f)!=(Core>0.f)) {
                    const float Inner=FMath::Square(Core/(Core-Edge));
                    Area=Core>0.f?Inner:1.f-Inner;
                }
            }
            // The same disk area can cover different grain as the log
            // rolls. Union the fresh and draining areas on each radius
            // before averaging, never adding water twice on one spoke.
            if(Rim) {
                auto& Tail=Film->SpokeRun[j][k];
                if(Area>Tail*Tail) Tail=FMath::Sqrt(Area);
                CarriedArea+=Tail*Tail;
            }
            // Keep the wet grain on the same material radius after
            // runoff. A roll can soak a different part of one quarter.
            auto& Absorbed=Film->EndSoak[j][k];
            Absorbed=FMath::Max(Absorbed,Area);
        }
        Film->CutDip[j]=FMath::Max(Film->CutDip[j],CarriedArea/N);
    }
}

void FStreet::DryTimberFilm(float Dt)
{
    // The drains and the shader follow the same material spokes.
    constexpr int Rays=FFlood::FCutFilm::Sectors;
    FVector2f Bearing[Rays];
    for(int k=0;k<Rays;++k)
        FMath::SinCos(&Bearing[k].Y,&Bearing[k].X,float(2.*UE_DOUBLE_PI*k/Rays));
    for(auto It=SoakedTimber.CreateIterator();It;++It) {
        auto* Coat=It.Key().Get();
        if(!Coat||!IsValid(Coat->GetOuter())) {It.RemoveCurrent();continue;}
        auto& Film=It.Value();
        // Keep absorbed colour long after the free film runs off. Store
        // remaining fall time in units of sqrt(2 * diameter / gravity).
        // A rolling stem exposes fresh grain at the same draft. Integrate
        // coverage in material space, retaining draft as the lower bound.
        const float PrevSoak=Film.Soak;
        const float Loss=Dt*Tune.DryRate;
        float Bark=0.f;
        for(float& Moisture:Film.BarkSoak) {
            Moisture=FMath::Max(0.f,Moisture-Loss);
            Bark+=Moisture;
        }
        Film.Soak=FMath::Max(FMath::Max(PrevSoak,Film.Dip)-Loss,Bark/FFlood::FCutFilm::Sectors);
        const float Drain=Dt*FMath::Sqrt(.5f*Tune.Gravity/Film.Diameter);
        const float Prev=Film.Run;
        Film.Run=FMath::Max(FMath::Sqrt(Film.Dip),Prev-Drain);
        Film.Dip=0.f;
        // The two cuts leave the surface at different times. Their
        // runoff follows the rolling grain, independently of the barrel.
        const FVector2f LastCuts=Film.CutRun;
        FLinearColor CutSlope=FLinearColor::Transparent;
        for(int j=0;j<2;++j) {
            if(Film.CutDip[j]<=0.f&&LastCuts[j]>0.f)
                Coat->SetVectorParameterValue(j?TEXT("PlusWaterline"):TEXT("MinusWaterline"),FLinearColor::Transparent);
            // The last wet spokes can outlive the averaged film. Drain
            // them even after the cut has completely cleared the pool.
            if(Film.CutDip[j]>0.f||LastCuts[j]>0.f) {
                float RemainingArea=0.f;
                FVector2f Balance=FVector2f::ZeroVector;
                for(int k=0;k<Rays;++k) {
                    float& Tail=Film.SpokeRun[j][k];
                    const float CurrentArea=Tail*Tail;
                    Tail=FMath::Max(0.f,Tail-Drain);
                    RemainingArea+=Tail*Tail;
                    // A fresh dip already includes the carried area before
                    // drainage. On full lift only the remaining area shines.
                    Balance+=Bearing[k]*(Film.CutDip[j]>0.f?CurrentArea:Tail*Tail);
                }
                const float Coverage=FMath::Max(Film.CutDip[j],RemainingArea/Rays);
                Film.CutRun[j]=FMath::Max(FMath::Sqrt(Coverage),LastCuts[j]-Drain);
                // A linear gradient on the circular cut integrates to zero.
                // Keep both extremes in range to preserve that mean.
                const float Gloss=FMath::SmoothStep(0.f,1.f,Film.CutRun[j]);
                const float Headroom=FMath::Min(Gloss,1.f-Gloss);
                Balance/=float(Rays);
                if(Balance.SizeSquared()>Headroom*Headroom) Balance=Balance.GetSafeNormal()*Headroom;
                CutSlope.Component(2*j)=Balance.X;
                CutSlope.Component(2*j+1)=Balance.Y;
            }
            Film.CutDip[j]=0.f;
            // Keep the mean and signed differences in material space.
            // Only the free water controls the specular film.
            constexpr int N=FFlood::FCutFilm::Sectors;
            bool Damp=false;
            float Q[4]{};
            for(int k=0;k<N;++k) {
                auto& Moisture=Film.EndSoak[j][k];
                if(Moisture<=0.f) continue;
                Damp=true;
                Moisture=FMath::Max(0.f,Moisture-Loss);
                // Split spokes on an axis equally between quarters.
                const int Quarter=k/(N/4);
                const float Half=k%(N/4)==0?.5f*Moisture:0.f;
                Q[Quarter]+=Moisture-Half;
                Q[(Quarter+3)%4]+=Half;
            }
            if(Damp) {
                const FLinearColor Soaked((Q[0]+Q[1]+Q[2]+Q[3])/N,
                    (Q[0]-Q[1]-Q[2]+Q[3])/N,(Q[0]+Q[1]-Q[2]-Q[3])/N);
                Coat->SetVectorParameterValue(j?TEXT("PlusGrain"):TEXT("MinusGrain"),Soaked);
            }
        }
        if(LastCuts.X>0.f||LastCuts.Y>0.f||Film.CutRun.X>0.f||Film.CutRun.Y>0.f)
            Coat->SetVectorParameterValue(TEXT("CutSlope"),CutSlope);
        if(Film.CutRun!=LastCuts) Coat->SetVectorParameterValue(TEXT("CutFilm"),
            FLinearColor(FMath::SmoothStep(0.f,1.f,Film.CutRun.X),FMath::SmoothStep(0.f,1.f,Film.CutRun.Y),Film.RimSpan));
        if(Prev==Film.Run&&Film.Soak<=PrevSoak&&Frame%6!=0&&Stage!=Leaving) continue;
        // A continuous surface reflects across the grain. Separate
        // beads appear as the film breaks, then leave the damp bark.
        const float Sheet=FMath::SmoothStep(0.f,1.f,Film.Run);
        const float Rough=FMath::Lerp(.47f,.14f,Sheet);
        FExterior{Coat,Rough,false}.Moisten(FMath::Max(Wet,Film.Run*(1.f-Sheet)));
        FLinearColor Grain=Film.DryDetail;
        Grain.R*=Rough/.47f;
        Grain.G*=Rough/.47f;
        Coat->SetVectorParameterValue(TEXT("Detail"),Grain);
        const float Albedo=1.f-.56f*Film.Soak;
        Coat->SetVectorParameterValue(TEXT("Tint"),FLinearColor(Albedo,Albedo,Albedo));
    }
}

void FStreet::Weather(float Dt)
{
    Hour=FMath::Fmod(Hour+Dt*Tune.ClockRate/180.f,24.f);
    Wet=FMath::Clamp(Wet+Dt*(RainIntensity()*Tune.WetRate-Tune.DryRate),0.f,1.f);
    if(!SoakedTimber.IsEmpty()) DryTimberFilm(Dt);
    float Angle=FMath::Sin((Hour-6)*PI/12);
    if(Frame%6==0||Stage==Leaving) {
        float Friction=FMath::Lerp(Tune.DryGrip,Tune.WetGrip,Wet);
        if(FMath::Abs(Pavement->Friction-Friction)>.005f) {
            Pavement->Friction=Friction;
            Pavement->StaticFriction=Friction+.09f;
            FChaosEngineInterface::UpdateMaterial(Pavement->GetPhysicsMaterial(),Pavement);
        }
        if(!WingTrial) Sun->SetWorldRotation(Rot(-FMath::Max(.07f,FMath::Abs(Angle))*65,Hour*15-239,0));
        const float High=FMath::SmoothStep(.04f,.79f,Angle);
        // The last direct sunlight disappears below the cloud bank
        // before the blue skylight fades. Keep both transitions smooth
        // through sunset, including during a continuous storm.
        const float SunUp=FMath::SmoothStep(.04f,.47f,Angle);
        const float Horizon=FMath::SmoothStep(-.068f,.19f,Angle);
        const float Twilight=FMath::SmoothStep(-.214f,.137f,Angle);
        // A high sun softens behind rain even before twilight.
        // Shift direct light into sky fill through the afternoon.
        const float Overcast=RainIntensity()*(1.-.37f*High);
        const FLinearColor Day=FMath::Lerp(FLinearColor(1,.71f,.49f),FLinearColor(1,.949f,.877f),High);
        const FLinearColor Warm=FMath::Lerp(Day,FLinearColor(.76f,.86f,1.f),Overcast*.59f);
        Sun->SetLightColor(FMath::Lerp(FLinearColor(.31f,.44f,.77f),Warm,Horizon));
        const float CloudCover=FMath::SmoothStep(.14f,.94f,RainIntensity())*SunUp;
        Sun->SetIntensity(Tune.SunPower*(1.f-.37f*CloudCover)*FMath::Lerp(.21f,(2.4f+FMath::Max(0.f,Angle)*26.f)*(1.f-(.73f+.139f*High)*RainIntensity()),Horizon));
        Sun->SetLightSourceAngle(.83f+RainIntensity()*(2.7f+2.3f*High));
        Sky->SetIntensity(Tune.SkyPower*(1.f+1.45f*CloudCover)*FMath::Lerp(.39f,1.27f-(.62f-.21f*High)*RainIntensity(),Twilight)*(1.f-.27f*Overcast*(1.f-SunUp)));
        // The street lights have a separate photocell. The shops and
        // signs keep their own circuits in broad daylight.
        const float StreetLight=1.f-FMath::SmoothStep(.04f,.29f,Angle-.086f*Overcast);
        Surface(TEXT("streetLens"))->SetScalarParameterValue(TEXT("Glow"),StreetLight*11.f);
        for(auto& Light:Crossings) if(Light.Bulb&&!Light.Slots.IsEmpty())
            Light.Bulb->SetIntensity(StreetLight*8120.f);
        const float Glow=.015f+.28f*(1.f-FMath::SmoothStep(-.2f,.34f,Angle));
        for(const auto& Finish:Exteriors) {
            Finish.Moisten(Wet);
            if(Finish.Powered) Finish.Material->SetScalarParameterValue(TEXT("Occupancy"),Glow);
        }
        Fog->SetFogDensity(Tune.FogAmount*(.012f+RainIntensity()*(.046f-.018f*High)));
        Fog->SetFogInscatteringColor(FLinearColor(.38f,.54f,.77f)*FMath::Lerp(.036f,.68f,Twilight));
        Fog->SetStartDistance(FMath::Lerp(810.f,208.f,Overcast));
        // At dusk the low mist catches light from the street fixtures.
        // Reduce forward scattering under overcast skies, so the colour
        // of a sign survives as the player turns away from the sun.
        Fog->SetVolumetricFogScatteringDistribution(.62f-.34f*Overcast);
        Fog->SetVolumetricFogExtinctionScale(1.f+Overcast*.53f);
        for(auto* M:RoadFilms()) {
            M->SetScalarParameterValue(TEXT("Wet"),Wet);
            M->SetScalarParameterValue(TEXT("RainRate"),RainIntensity());
            M->SetScalarParameterValue(TEXT("Film"),Tune.Film);
            M->SetScalarParameterValue(TEXT("WaterTable"),Tune.WaterTable);
            M->SetScalarParameterValue(TEXT("BankSlope"),Tune.BankSlope);
            M->SetVectorParameterValue(TEXT("Crossfall"),RoadSection);
            M->SetScalarParameterValue(TEXT("Ruts"),Tune.Ruts);
            M->SetScalarParameterValue(TEXT("ChannelDepth"),Tune.ChannelDepth);
        }

        for(const TCHAR* Id:{TEXT("ph_slab"),TEXT("ph_aggregate"),TEXT("ph_edge"),TEXT("ph_brickgrit"),TEXT("ph_bin"),TEXT("ph_rustbin"),TEXT("roofFelt"),TEXT("roofPatch"),TEXT("roofStone"),
            TEXT("kerbFace"),TEXT("paver"),TEXT("paverPatch"),TEXT("castIron")})
            if(auto** M=Materials.Find(Id)) (*M)->SetScalarParameterValue(TEXT("Wet"),Wet*.69f);
        for(const TCHAR* Id:{TEXT("vaultSteel"),TEXT("sewerIron"),TEXT("wroughtIron")})
            if(auto** M=Materials.Find(Id)) (*M)->SetScalarParameterValue(TEXT("Wet"),Wet*.43f);
        if(auto** M=Materials.Find(TEXT("streetCanvas"))) {
            const V Breeze=WindAtStreet();
            (*M)->SetVectorParameterValue(TEXT("Wind"),FLinearColor(Breeze.X,Breeze.Y,0));
            (*M)->SetScalarParameterValue(TEXT("Wet"),Wet);
        }
        for(const TCHAR* Id:{TEXT("cab_windscreen"),TEXT("coach_windscreen"),TEXT("van_windscreen")})
            if(auto** M=Materials.Find(Id)) {
                (*M)->SetScalarParameterValue(TEXT("Wet"),Wet);
                (*M)->SetScalarParameterValue(TEXT("RainRate"),RainIntensity());
            }
        Surface(TEXT("walk"))->SetScalarParameterValue(TEXT("Rough"),.69f-.41f*Wet);
    }
    // A stroke illuminates a fixed portion of cloud. The weaker return
    // stroke and tail share its position. Thunder trails by the flight time.
    FlashAge+=Dt;
    const bool Waiting=NextFlash>=0;
    NextFlash-=Dt;
    if(Waiting&&NextFlash<0&&RainIntensity()>.66f) {
        const double Azimuth=Storm.FRandRange(-PI,PI);
        const V Position=V(FMath::Cos(Azimuth),FMath::Sin(Azimuth),0.)*6352.+Up*14100.;
        Flash->SetWorldLocation(Player.Pos()+Position);
        PealDelay=Position.Size()/34300.;
        FlashAge=-NextFlash;
        UE_LOG(LogTemp,Display,TEXT("Cloud flash at %.2f s. Thunder delay %.2f s"),Time,PealDelay);
    }
    if(NextFlash<-.29) NextFlash=Random.FRandRange(8,24);
    float Radiance=0;
    if(FlashAge<1.f) {
        auto Pulse=[&](float Peak,float Duration) {
            return FMath::Exp(-FMath::Square((FlashAge-Peak)/Duration));
        };
        Radiance=FMath::SmoothStep(0.f,.099f,FlashAge)*
            (Pulse(.126f,.113f)+.41f*Pulse(.308f,.094f)+.29f*Pulse(.38f,.29f));
    }
    Flash->SetIntensity(Radiance*217000.f);
    if(PealDelay>=0) {
        PealDelay-=Dt;
        if(PealDelay<0) {
            Sound(TEXT("Thunder"),Camera+(Flash->GetComponentLocation()-Camera).GetSafeNormal()*1230,.82f);
            UE_LOG(LogTemp,Display,TEXT("Thunder at %.2f s"),Time);
        }
    }
}

// Mirror rain_depth in Materials.py, including the half texel offset,
// wrap on negative streets and sRGB decoding before the filter.
double FStreet::BedDepth(V At) const
{
    auto Bed=[&](double X,double Y) {
        const double U=At.X*X*1024.-.5,Vv=At.Y*Y*1024.-.5;
        int i=FMath::FloorToInt(U),j=FMath::FloorToInt(Vv);
        auto Height=[&](int a,int b) {
            uint8 Green=StormDepth[(b&1023)*1024+(a&1023)];
            return double(FLinearColor::FromSRGBColor(FColor(0,Green,0)).G);
        };
        return FMath::Sqrt(FMath::Lerp(FMath::Lerp(Height(i,j),Height(i+1,j),U-i),
            FMath::Lerp(Height(i,j+1),Height(i+1,j+1),U-i),Vv-j));
    };
    double Slope=FMath::Lerp(Bed(.00056,.00042),Bed(-.00231,.00089),.24);
    double Level=FMath::Lerp(Slope,Bed(.01091,-.00712),.204);
    // Same cross section as StreetAsphalt and RoadPaint, in centimetres.
    auto Offset=[](double Coordinate) {
        return FMath::Abs(Coordinate-FMath::RoundToDouble(Coordinate/CityBlockCm)*CityBlockCm);
    };
    const double X=Offset(At.X),Y=Offset(At.Y),Across=FMath::Min(X,Y);
    const double Wheel=FMath::Abs(FMath::Abs(Across-RoadSection.G)-RoadSection.B);
    const double Rut=1.-FMath::SmoothStep(8.,51.,Wheel);
    const double Gutter=FMath::SmoothStep(462.,595.,Across);
    const double Profile=FMath::SmoothStep(528.,837.,FMath::Max(X,Y))*(Tune.Ruts*Rut+Tune.ChannelDepth*Gutter);
    return FMath::Clamp((Level-.422)*Tune.BankSlope+Tune.WaterTable+Profile,0.,1.);
}

// The same wind and flight time determine where rain can collect.
static constexpr double RainSkyTime=4.8,RainDropTime=.84;
static V RainVelocity(const FStreet& S) {return S.WindAtStreet()-Up*1460;}

bool FStreet::RainReaches(V At,const UPrimitiveComponent* Floor) const
{
    if(Floor!=Asphalt) {
        // The sidewalk collision slab continues under the shop. Test
        // the whole rain column for stationary cover. A moving receiver
        // can pass above a wet tread or a roof that is still in place.
        const V End=At+Up*2.;
        const V Start=End-RainVelocity(*this)*(RainSkyTime+RainDropTime);
        TArray<FHitResult> Covers;
        World->LineTraceMultiByObjectType(Covers,Start,End,FCollisionObjectQueryParams::AllObjects);
        for(const auto& Cover:Covers) {
            auto* Lid=Cover.GetComponent();
            if(Lid&&Lid!=Floor&&Lid->GetCollisionResponseToChannel(ECC_Visibility)==ECR_Block&&
               !Lid->IsSimulatingPhysics()) return false;
        }
    }
    return true;
}

void FStreet::WetStep(const FCreature::FPlant& Foot,V Velocity,double Radius,double Kg,bool PushOff)
{
    if(Wet<=.27||!Foot.Floor.IsValid()||
        V::DistSquared(Foot.Point,Player.Pos())>1260.*1260.) return;
    if(!IsPavement(Foot.Floor.Get())) return;
    for(const auto& Wave:Bursts) if(Wave.Depth(Foot.Point)>1.) return;
    const V Travel=PushOff?-Flat(Velocity):Flat(Velocity);
    // Water carried by the toes separates in a trailing fan, with no
    // second pressure pulse at the centre of the receding footprint.
    const double Press=PushOff?.81*FMath::SmoothStep(132.,610.,Travel.Size()):
        FMath::Clamp(.21+Travel.Size()/932.-Velocity.Z/650.,0.,1.71);
    const double Pool=PavementPool(Foot.Point,Foot.Floor.Get());
    const double Water=FMath::Min(1.,Pool+Tune.Film);
    const double Energy=Press*FMath::Sqrt(FMath::Clamp(Kg*.01,.12,2.))*FMath::SmoothStep(.27,1.,double(Wet))*
        Tune.Spray*FMath::Sqrt(Water);
    if(Energy<.104) return;
    if(!RainReaches(Foot.Point,Foot.Floor.Get())) return;
    if(Impacts.Num()>=178) {
        const int Spent=Impacts.IndexOfByPredicate([](const FSplash& D){return D.Age>D.SurfaceTime();});
        if(Spent==INDEX_NONE) return;
        Impacts.RemoveAtSwap(Spent);
    }
    const double Width=Radius*(.42+.47*FMath::Min(1.,Energy));
    const float Kick=91.+FMath::Min(Energy,1.65)*152.;
    if(SidewalkRun&&Foot.Floor.Get()==Asphalt)
        UE_LOG(LogTemp,Display,TEXT("Water contact %.2f ankle %d release %d at %s pool %.2f drive %.2f speed %.0f"),
            Time,Foot.Index,int(PushOff),*Foot.Point.ToCompactString(),Pool,Energy,Travel.Size());
    Impacts.Add({Foot.Point,0.f,float(Width),Travel.GetClampedToMaxSize(750.)*FMath::Lerp(.235,.42,Water),Kick});
    // Each crossing ramp rises along its local Y axis. Verify that
    // the high side opens onto lower road before extending any flight.
    auto* Ramp=Cast<Batch>(Foot.Floor.Get());
    FTransform Bank;
    if(Ramp&&Ramp!=Asphalt&&Foot.Instance!=INDEX_NONE&&Ramp->GetStaticMesh()&&
       Ramp->GetInstanceTransform(Foot.Instance,Bank,true)&&Bank.GetUnitAxis(EAxis::Y).Z>UE_KINDA_SMALL_NUMBER) {
        const V Out=Dir(Bank.GetUnitAxis(EAxis::Y));
        const FBox Bounds=Ramp->GetStaticMesh()->GetBoundingBox();
        const V Lip=Bank.TransformPosition(Bounds.Max);
        const double Gap=(Lip-Foot.Point)|Out;
        const V Probe=Foot.Point+Out*(Gap+1.);
        const auto Lower=Trace(Probe+Up*(Lip.Z-Foot.Point.Z+1.),
            Probe-Up*(Bounds.GetSize().Z*Bank.GetScale3D().Z),0.f,Player.Body);
        if(Gap>=0.&&Lower.IsValidBlockingHit()&&Lower.GetComponent()==Asphalt&&
           Lower.ImpactNormal.Z>.99&&Lower.ImpactPoint.Z<Foot.Point.Z)
            Impacts.Last().Verge=FVector4f(float(Out.X),float(Out.Y),float(Gap),float(Foot.Point.Z-Lower.ImpactPoint.Z));
    }
    if(Foot.Floor.Get()==Asphalt) {
        if(PushOff) {
            // Trace the parting shear in the direction of the real toe
            // spray. A planted pad already generated the pressure wave.
            const FName Key(*FString::Printf(TEXT("Skim%d"),NextSkim));
            const FName FlowKey(*FString::Printf(TEXT("Throw%d"),NextSkim));
            NextSkim=(NextSkim+1)%4;
            const auto& SprayDrop=Impacts.Last();
            const V Ray=SprayDrop.Drift.GetSafeNormal();
            const double Speed=SprayDrop.Drift.Size()+Kick*.86;
            const FLinearColor Origin(Foot.Point.X,Foot.Point.Y,Time,Tune.WakeStrength*Energy);
            const FLinearColor Flow(Ray.X,Ray.Y,Speed,Width*.21);
            for(auto* M:RoadFilms()) {
                M->SetVectorParameterValue(Key,Origin);
                M->SetVectorParameterValue(FlowKey,Flow);
            }
            return;
        }
        const FName Key(*FString::Printf(TEXT("Wake%d"),NextWake));
        const FName Jet(*FString::Printf(TEXT("Jet%d"),NextWake));
        NextWake=(NextWake+1)%8;
        const double Liquid=FMath::SmoothStep(.04,.71,Pool);
        const V Flow=Travel.GetClampedToMaxSize(470.)/470.;
        const double Phase=Foot.Point.X*.073+Foot.Point.Y*.027;
        const FLinearColor JetFlow(Flow.X,Flow.Y,FMath::Cos(Phase),FMath::Sin(Phase));
        const FLinearColor Pulse(Foot.Point.X,Foot.Point.Y,Time,Liquid*Tune.WakeStrength*FMath::Min(1.8,Energy));
        for(auto* M:RoadFilms()) {
            M->SetVectorParameterValue(Key,Pulse);
            M->SetVectorParameterValue(Jet,JetFlow);
        }
    }
    if(!PushOff&&Review&&!Demolition&&Velocity.Z<-440.) UE_LOG(LogTemp,Display,
        TEXT("Wet landing %.2f ankle %d speed %.1f kick %.1f at %s"),
        Time,Foot.Index,-Velocity.Z,Kick,*Foot.Point.ToCompactString());
}

// Each drop recycles at the first exposed surface along the wind.
void FStreet::Precipitation(float Dt)
{
    Drainage(Player.Pos(),Dt);
    const V Focus=Player.Pos();
    const V Origin=Focus-Up*140;
    const V Fall=RainVelocity(*this);
    const FQuat Incline=FRotationMatrix::MakeFromZ(-Fall).ToQuat();
    const bool Raining=RainIntensity()>0;
    const double Intensity=Raining?FMath::Sqrt(RainIntensity()):0.;
    constexpr double Thickness=.0036;
    const double Diameter=100.*Thickness*Intensity;
    Drops->SetVisibility(Raining);
    if(!Raining) {
        RainPaths.Reset();
        if(Impacts.IsEmpty()) {
            if(Ripples) Ripples->SetVisibility(false);
            return;
        }
    }
    const bool Init=RainPaths.Num()!=Rain.Num();
    if(Init&&Raining) RainPaths.SetNumUninitialized(Rain.Num());
    for(int i=0;Raining&&i<Rain.Num();++i) {
        auto& Path=RainPaths[i];
        const V From=Rain[i].GetLocation();
        V P=From;
        // Keep the entire wind ray. Reusing only the impact height put
        // horizontal ripples in mid-air at windows and moving obstacles.
        const bool Hit=!Init&&P.Z+Fall.Z*Dt<=Path.End.Z;
        if(!Init&&!Hit) P+=(Path.End-P)*(Fall.Z*Dt/(Path.End.Z-P.Z));
        double Gap=Init||Bursts.IsEmpty()?DBL_MAX:
            Path.Waterline(Bursts,From,Hit?Path.End:P,Focus,-Fall.Z,Dt,Diameter);
        if(Hit&&Path.OnRoad) {
            // Sample the contact before culling its ripple. The next
            // wind ray and the breaker jets use this same stream.
            const double RoadSample=WeatherNoise.FRandRange(5.,14.);
            if(Impacts.Num()<154&&V::DistSquared(Path.End,Camera)<780.*780.) {
                const double Depth=BedDepth(Path.End)*Wet;
                const float Radius=RoadSample*FMath::SmoothStep(.04,.77,Depth);
                // A flood intercept still spends the road slot, without
                // producing another ring beneath the water.
                if(Radius>1.) Impacts.Add({Path.End,0,Path.Entered?0.f:Radius});
            }
        }
        if(Init||Hit||P.Z<Origin.Z||FMath::Abs(P.Y-Origin.Y)>1150||FMath::Abs(P.X-Origin.X)>1150) {
            V Top=Origin+V(WeatherNoise.FRandRange(-1100,1100),WeatherNoise.FRandRange(-1100,1100),1120);
            V Start=Top-Fall*RainSkyTime;
            auto Cover=Trace(Start,Top+Fall*RainDropTime,0,Player.Body);
            Path.End=Cover.bBlockingHit?V(Cover.ImpactPoint):Top+Fall*RainDropTime;
            Path.OnRoad=Cover.bBlockingHit&&Cover.GetComponent()==Asphalt&&Cover.ImpactNormal.Z>.99;
            if(Path.End.Z>Top.Z)
                Top=Path.End-Fall*WeatherNoise.FRandRange(.01,.57);
            P=Init?FMath::Lerp(Top,Path.End,double(WeatherNoise.FRand())):Top;
            // Keep each streak aligned to its traced wind ray until impact.
            Rain[i].SetRotation(Incline);
            Path.Entered=false;
            Gap=Bursts.IsEmpty()?DBL_MAX:Path.Waterline(Bursts,P,P,Focus,-Fall.Z,0.f,Diameter);
        }
        Rain[i].SetLocation(P);
        double Fade=FMath::SmoothStep(41.,187.,V::Dist(P,Camera));
        V Scale=V(Thickness,Thickness,.235+.085*(i%3))*Fade*Intensity;
        // End is the first solid along the same ray. Its leading tip can
        // reach a thin canopy before the centre triggers the impact.
        Gap=FMath::Min(Gap,FMath::Max(0.,P.Z-Path.End.Z));
        if(Path.Entered) Scale=V::ZeroVector;
        else if(Gap<50.*Scale.Z) Scale.Z=FMath::Min(Scale.Z,Gap/(50.*Rain[i].GetRotation().GetAxisZ().Z));
        Rain[i].SetScale3D(Scale);
    }
    if(Raining) Drops->BatchUpdateInstancesTransforms(0,Rain,true,true,true);
    int Launches=0;
    for(int j=Impacts.Num()-1;j>=0;j--) {
        auto& D=Impacts[j];
        D.Age+=Dt;
        if(D.Age<=D.SurfaceTime()) Launches+=D.Kick>0;
        else if(Tune.Gravity*D.Age>=2.*D.PeakLift&&
            (D.LowerLift<=0.f||D.Age*(.5*Tune.Gravity*D.Age-D.LowerLift)>=D.Verge.W)) Impacts.RemoveAtSwap(j);
    }
    if(!Ripples) {
        Ripples=Component<Skin>();
        Ripples->SetCastShadow(false);
        Ripples->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        // A centimetre of water on the paving needs a shorter depth
        // fade than a flood. Keep the broken edges of each ripple.
        auto* Film=Mat::Create(Asset<UMaterialInterface>(TEXT("/Game/Street/SheetWater")),Pawn);
        Film->SetScalarParameterValue(TEXT("EdgeDepth"),.69f);
        Film->SetScalarParameterValue(TEXT("Bubble"),2.84f);
        Film->SetScalarParameterValue(TEXT("Opacity"),.74f);
        Film->SetVectorParameterValue(TEXT("Foam"),FLinearColor(.71f,.79f,.84f));
        Film->SetVectorParameterValue(TEXT("Waves"),FLinearColor(.36f,.36f,1.f));
        Film->SetVectorParameterValue(TEXT("Sky"),FLinearColor(.29f,.31f,.33f));
        Film->SetVectorParameterValue(TEXT("Absorption"),FLinearColor(.047f,.056f,.062f));
        Ripples->SetMaterial(0,Film);
    }
    Ripples->SetVisibility(!Impacts.IsEmpty());
    if(Impacts.IsEmpty()) return;
    // Keep the vertex frame still as the player runs. Following the
    // player with the component gives every droplet the player's
    // velocity on top of its own flight when the renderer reprojects.
    const V WaterBase=Origin.GridSnap(4096.);
    Ripples->SetWorldLocation(WaterBase);
    const bool New=Ripples->GetNumSections()==0;
    TArray<V> P,N;
    TArray<FColor> Colors;
    TArray<int32> Faces;
    TArray<FVector2D> UV;
    // The engine uploads a whole mesh section on every update. Keep
    // the rain and the first six foot sprays in one draw. Extra sprays
    // use fixed groups in the same order, with no change to the cap.
    constexpr int Rings=154,Sprays=24,SpraysPerSection=6;
    static_assert(Sprays%SpraysPerSection==0);
    FSplash* Slots[Rings+Sprays]={};
    int Small=0,Large=Rings;
    for(auto& Drop:Impacts) {
        if(Drop.Kick>0) {
            // Reserve the original slots for fresh strikes. A displaced
            // tail cannot reappear when a newer packet lands.
            if(Drop.Age>Drop.SurfaceTime()&&++Launches>Sprays) {Drop.PeakLift=Drop.LowerLift=0;continue;}
            if(Large<Rings+Sprays) Slots[Large++]=&Drop;
        } else Slots[Small++]=&Drop;
    }
    constexpr int CrownSides=42,Droplets=46;
    constexpr int DropVertices=6*Droplets;
    const int Vertices=Rings*11*3+SpraysPerSection*(DropVertices+CrownSides*3);
    P.Reserve(Vertices);N.Reserve(Vertices);UV.Reserve(Vertices);Colors.Reserve(Vertices);
    // SheetWater samples its normal map in tangent space. On an
    // update, write the tangent into the same buffer UE will upload.
    TArray<FProcMeshTangent> InitialAxes;
    FProcMeshVertex* StoredSpray=nullptr;
    auto SplashFrame=[&](const V& Normal,const V& Along) {
        const int VertexId=N.Add(Normal);
        if(StoredSpray) StoredSpray[VertexId].Tangent=FProcMeshTangent(Along,false);
        else InitialAxes.Emplace(Along,false);
    };
    auto SplashPlane=[&](const V& Normal) {
        // Both sheets use road XY. The U axis follows a constant Y.
        SplashFrame(Normal,V(Normal.Z,0.,-Normal.X).GetSafeNormal(1.e-12,V::ForwardVector));
    };
    auto AppendImpact=[&](int i) {
        const int Points=i<Rings?11:DropVertices/3+CrownSides;
        FSplash* Drop=Slots[i];
        const bool Live=Drop&&Drop->Radius>0.f;
        if(!Live&&!New) {
            P.AddZeroed(3*Points);N.AddZeroed(3*Points);UV.AddZeroed(3*Points);Colors.AddZeroed(3*Points);
            return;
        }
        const double Age=Live?Drop->Age/Drop->SurfaceTime():1.;
        const bool Step=Live&&Drop->Kick>0;
        const V C=Live?Drop->At-WaterBase+Drop->Drift*Drop->Age:V::ZeroVector;
        const double R=Live?Drop->Radius*FMath::Sqrt(Age):0;
        // A heavy foot throws droplets with different flight times.
        // Keep their launch directions stable while gravity turns each
        // streak down. Retire a drop on contact with the asphalt.
        if(i>=Rings) {
            const V Heading=Step?Drop->Drift.GetSafeNormal():V::ZeroVector;
            const double Seed=Step?.073*Drop->At.X+.027*Drop->At.Y:0.;
            const double Forward=Step?FMath::Clamp(Drop->Drift.Size()/63.,0.,1.):0.;
            // The pad sets the release perimeter. Its pressure sets
            // how fast water can leave and how far the film can span.
            const double Kick=Step?Drop->Kick:0.;
            const double Span=Step?FMath::Min(double(Drop->Radius),Kick*Kick/Tune.Gravity):0.;
            // As each arc sweeps up the street film its loaded mass
            // grows with the circumference. Integrate (1+x/r) dx = v dt
            // from the nominal toe radius before splitting into lobes.
            const double Run=Step?Kick*Drop->Age:0.;
            const double ToeRadius=Step?.207*Drop->Radius:0.;
            const double Advance=Step?2.*Run/(1.+FMath::Sqrt(1.+2.*Run/ToeRadius)):0.;
            double FastestJet=0.,LowerJet=0.;
            for(int j=0;j<Droplets;j++) {
                const double Angle=Seed+j*2.399963;
                // The leading edge of a sliding foot drives two sprays
                // out from the toe. A vertical landing remains radial.
                const V SideJet=(Heading+(Up^Heading)*(j%2?.91:-.91)).GetSafeNormal();
                const V Ray(FMath::Cos(Angle),FMath::Sin(Angle),0);
                const V Out=(Ray+SideJet*(Forward*(j%4?2.16:.61))).GetSafeNormal();
                const double ScatterHeight=.82+.36*FMath::Cos(Seed*7.+j*1.41)+.159*(Heading|Out);
                const double Vy=Step?Drop->Kick*ScatterHeight:0.;
                FastestJet=FMath::Max(FastestJet,Vy);
                const double T=Live?Drop->Age:0.;
                const double Height=T*(Vy-.5*Tune.Gravity*T);
                const double Reach=Step?Drop->Radius*(.24+.07*FMath::Cos(Seed+j*2.31)):0.;
                // The foot drives a spray beyond the pad shadow. The
                // leading edge carries the fast drops ahead of the foot.
                const double Speed=FMath::Min(Reach,Kick/7.6)*(7.6+3.1*FMath::Sin(Seed+j*5.73))+
                    Vy*(.21+.62*FMath::Max(0.,Heading|Out));
                const V Travel=(Step?Drop->Drift:V::ZeroVector)+Out*Speed;
                double Clearance=Height;
                if(Step&&Drop->Verge.W>0.f) {
                    // Only a droplet beyond the kerb on returning to
                    // launch height can continue down to the road.
                    const V Axis(Drop->Verge.X,Drop->Verge.Y,0.);
                    const double Across=Travel|Axis;
                    if(Across>0.&&(Out|Axis)*Reach+Across*(2.*Vy/Tune.Gravity)>Drop->Verge.Z) {
                        LowerJet=FMath::Max(LowerJet,Vy);
                        if(T*Tune.Gravity>Vy) Clearance+=Drop->Verge.W;
                    }
                }
                const double Width=FMath::SmoothStep(.0,1.52,Clearance)*(1.36+.81*FMath::Cos(j*3.1+Seed));
                const V Centre=C+Out*(Reach+T*Speed)+Up*(Height+.3);
                const V Velocity=Travel+Up*(Vy-Tune.Gravity*T);
                const V Long=Velocity.GetSafeNormal(1.e-6,Up);
                const V Side=(Long^Up).GetSafeNormal(1.e-6,V::RightVector);
                const V Cross=Long^Side;
                const int Base=P.Num();
                for(V Axis:{Side,Cross,-Side,-Cross,Long,-Long}) {
                    const double Axial=FMath::Abs(Axis|Long);
                    P.Add(Centre+Axis*(Width+Axial*Width*Velocity.Size()*.0045));
                    // One texel per drop. Follow its flight along the
                    // four sides and use a transverse axis at the poles.
                    SplashFrame(Axis,Axial>.5?Side:Long);
                    UV.Emplace(Centre.X*.037,Centre.Y*.037);
                    Colors.Emplace(221,128,128,Width>0.?241:0);
                }
                if(New) for(int k=0;k<4;k++) {
                    int A=Base+k,B=Base+(k+1)%4;
                    Faces.Append({A,Base+4,B,A,B,Base+5});
                }
            }
            if(Step) {Drop->PeakLift=float(FastestJet);Drop->LowerLift=float(LowerJet);}
            // The crest has fallen flat. Its droplets finish their own
            // ballistic arcs, with the original launch and no second rim.
            if(!New&&Age>=1.) {
                P.AddZeroed(CrownSides*3);N.AddZeroed(CrownSides*3);
                UV.AddZeroed(CrownSides*3);Colors.AddZeroed(CrownSides*3);
                return;
            }
            // The pad pushes a sheet ahead of the loose droplets.
            // Advect the crest with the foot and let it break into low,
            // uneven arcs as momentum spreads over a longer perimeter.
            // The sheet starts on the paving. Until the toe jet breaks
            // free, its leading drop bounds how high the crest can rise.
            const double Lift=Step?FMath::Max(0.,Drop->Age*(FastestJet-.5*Tune.Gravity*Drop->Age)):0.;
            const double Press=Step?FMath::Clamp((Drop->Kick-80.)/141.,0.,1.):0.;
            const double Decay=FMath::Square(FMath::Max(0.,1.-Age));
            // The same impulse now feeds a longer rim. At a given
            // breadth its wave energy scales with height squared.
            const double HeadScale=Step?FMath::Sqrt(ToeRadius/(ToeRadius+Advance)):0.;
            const int Begin=P.Num();
            for(int j=0;j<CrownSides;j++) {
                const double Angle=2.*PI*j/CrownSides;
                const V Out(FMath::Cos(Angle),FMath::Sin(Angle),0);
                const double Direction=Heading|Out;
                // The leading jets leave a dry wake at the heel.
                // A sole pressing down vertically still pushes through
                // separate gaps between the toes, not a circular dam.
                const double Lobes=FMath::Sin(Angle*3.+Seed*1.83)+.68*FMath::Cos(Angle*5.-Seed);
                const double Ruffle=FMath::Sin(Angle*7.+Seed)+.61*FMath::Sin(Angle*11.-Seed);
                const double Jet=FMath::Square(FMath::Max(0.,1.-FMath::Square((Direction-.62)/.44)));
                const double Fan=FMath::Lerp(.61+.37*Lobes,.071+1.12*Jet+.41*Direction,Forward);
                const double Head=FMath::Max(.0,Fan+.23*Ruffle);
                const double Travel=Step?Drop->Radius*(.207+.047*Lobes)+
                    Advance*(.46+.45*Fan+.089*Ruffle+.097*Lobes):0.;
                const double Sheet=FMath::SmoothStep(.11,.73,Head+.26*Lobes-.65*Age);
                // The thin film rolls over and falls back on the wet side
                // of the crest. Carry its width with the moving toe jet.
                const double Height=FMath::Min(Lift,HeadScale*Press*Decay*(.48+12.42*Head))*Sheet;
                const double Breadth=Span*(.061+.087*Head+.054*Age)*Sheet;
                const int k=P.Num(),l=Begin+((j+1)%CrownSides)*3;
                for(int Edge=-1;Edge<=1;Edge++) {
                    const V Offset=Out*(Travel+Edge*Breadth+(Edge==0?.47*Height:0.));
                    P.Add(C+Offset+Up*(.14+(Edge==0?Height:0.)));
                    const double Slope=Height/FMath::Max(.25,Breadth);
                    SplashPlane((Up+Out*(Slope*(Edge+.28*Ruffle)+.19*Lobes)).GetSafeNormal());
                    UV.Emplace(Offset.X*.023,Offset.Y*.023);
                    const int Opacity=Edge?0:FMath::RoundToInt(233.*Sheet*Decay*FMath::Clamp(Head*1.17,0.,1.));
                    Colors.Emplace(47+144*Press*Decay,128,128,Opacity);
                }
                if(New) Faces.Append({k,l,k+1,k+1,l,l+1,k+1,l+1,k+2,k+2,l+1,l+2});
            }
            return;
        }
        for(int j=0;j<Points;j++) {
            double Angle=2*PI*j/Points;
            V Axis(FMath::Cos(Angle),FMath::Sin(Angle),0);
            int k=P.Num(),l=k+(j==Points-1?3-3*Points:3);
            for(int Side=-1;Side<=1;Side++) {
                // The wet film breaks at aggregate. Leave faint arcs
                // where a drop has too little water to form a full ring.
                const double Cut=Live?FMath::Sin(Angle*3.+Drop->At.X*.43)+.62*FMath::Sin(Angle*5.+Drop->At.Y*.29):0.;
                const double Pool=Live?FMath::SmoothStep(4.,14.,double(Drop->Radius)):0.;
                const double Arc=FMath::SmoothStep(-.83-.85*Pool,.19-.39*Pool,Cut);
                const V Offset=Axis*(R*(1.+.037*Cut)+Side*(Live?.78+1.23*Pool:0));
                P.Add(C+Offset+Up*(.19+(Side?0.:.53*(1.-Age))));
                SplashPlane((Up+Axis*(.74*Side)).GetSafeNormal());
                UV.Emplace(Offset.X*.061,Offset.Y*.061);
                Colors.Emplace(66+71*Pool,128,128,(1.-Age)*(Side?0.:64.+107.*Pool)*Arc);
            }
            if(New) Faces.Append({k,l,k+1,k+1,l,l+1,k+1,l+1,k+2,k+2,l+1,l+2});
        }
    };
    for(int Section=0;Section<Sprays/SpraysPerSection;Section++) {
        const int First=Section?Rings+Section*SpraysPerSection:0;
        const int End=Rings+(Section+1)*SpraysPerSection;
        const bool Active=First<Large;
        const bool Visible=Ripples->IsMeshSectionVisible(Section);
        if(!New&&!Active&&!Visible) continue;
        P.Reset();N.Reset();UV.Reset();Colors.Reset();Faces.Reset();
        if(New) InitialAxes.Reset(Vertices);
        else StoredSpray=Ripples->GetProcMeshSection(Section)->ProcVertexBuffer.GetData();
        for(int i=First;i<End;i++) AppendImpact(i);
        if(New) {
            if(Section) Ripples->SetMaterial(Section,Ripples->GetMaterial(0));
            Ripples->CreateMeshSection(Section,P,Faces,N,UV,Colors,InitialAxes,false);
        } else {
            // Clear a retiring group once so its old position cannot
            // enlarge the component bounds while the group is hidden.
            Ripples->UpdateMeshSection(Section,P,N,UV,Colors,{});
            if(Active!=Visible) Ripples->SetMeshSectionVisible(Section,Active);
        }
    }
}
