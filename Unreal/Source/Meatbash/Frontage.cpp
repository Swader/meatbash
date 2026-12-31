#include "Simulation.h"
#include "FractureBond.h"
#include "Async/ParallelFor.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "Components/PointLightComponent.h"
#include "Components/SpotLightComponent.h"

// The steel curtain uses the scan's own roll pitch. In the 704 pixel
// repair photograph the seams run from v=.04 to v=.952 in 27 pitches.
namespace {
constexpr double DoorPitch=410.*(.952-.04)/27.;
constexpr double DoorDepth=6., DoorGauge=.24;
constexpr double UpperLip=DoorPitch*.24,LowerLip=DoorPitch*.18;
}
FPart FSite::GarageDoor(V Normal) const
{
    FPart P;
    P.Kind=FPart::Wall; P.Finish=TEXT("roller");
    P.Angle=Normal.Rotation();
    P.Size=V(DoorDepth,890.,27.*DoorPitch);
    P.Center=Center+Normal*883.5+(Up^Normal)*355.+Up*(410.*.504);
    P.UV=FLinearColor(890.f/1736.f,.912f,778.f/1736.f,.04f);
    return P;
}

Skin* FStreet::DoorMesh(const FPart& Piece,bool Collision)
{
    auto* Door=NewObject<Skin>(Pawn);
    Door->SetWorldLocationAndRotation(Piece.Center,Piece.Angle);
    Door->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Door->bUseComplexAsSimpleCollision=false;
    const V Half=Piece.Size*.5;
    const int Count=FMath::RoundToInt32(Piece.Size.Z/DoorPitch);
    // Y and Z measure the unrolled steel for mass and the photograph.
    // Only torn rows have extra depth. Keep the centre span in place and
    // turn the captured ends into the bay, mitred at the corrugation.
    const double Setback=Half.X-.5*DoorDepth;
    const double Tab=Setback>0.?DoorPitch:0.;
    const double Bend=Half.Y-Tab;
    // The lower edge carries the four fold lines in material coordinates.
    // A flat or older curtain has no interior fold lines.
    TArray<double,TInlineAllocator<4>> Crease;
    if(Tab>0.) for(auto P:Piece.Outline) if(P.Y==0.&&P.X>0.&&P.X<1.)
        Crease.Add((P.X-.5)*Piece.Size.Y);
    const double Depth=2.*Setback;
    const double Reach=Crease.Num()==4?Crease[1]-Crease[0]:0.;
    const double Mitre=Reach>Depth&&Depth>0.?Depth/(Reach+FMath::Sqrt(Reach*Reach-Depth*Depth)):0.;
    const double Draw=Depth*Mitre; // Reach minus its projected length.
    struct FLine {double Y; FVector2D Centre,Across;};
    TArray<FLine,TInlineAllocator<8>> Lines;
    if(Tab>0.) Lines.Add({-Half.Y,{-Tab,-Bend+Draw},{0.,-1.}});
    Lines.Add({-Bend,{0.,-Bend+Draw},{1.,Tab>0.?-1.:0.}});
    if(Mitre>0.) {
        Lines.Add({Crease[0],{0.,Crease[0]+Draw},{1.,Mitre}});
        Lines.Add({Crease[1],{-Depth,Crease[1]},{1.,Mitre}});
        Lines.Add({Crease[2],{-Depth,Crease[2]},{1.,-Mitre}});
        Lines.Add({Crease[3],{0.,Crease[3]-Draw},{1.,-Mitre}});
    }
    Lines.Add({Bend,{0.,Bend-Draw},{1.,Tab>0.?1.:0.}});
    if(Tab>0.) Lines.Add({Half.Y,{-Tab,Bend-Draw},{0.,1.}});
    const int Last=Lines.Num()-1;
    auto Form=[&](V At,int Index) {
        if(Tab>0.) {
            const auto XY=Lines[Index].Centre+Lines[Index].Across*At.X;
            At.X=XY.X+Setback;
            At.Y=XY.Y;
            // Fold just the disconnected interlocks down to the gauge.
            const double Lip=At.Z>0.?UpperLip:LowerLip;
            const double Over=FMath::Abs(At.Z)+Lip-Half.Z;
            if(Over>0.) At.Z-=FMath::Sign(At.Z)*Over*(1.-DoorGauge/Lip);
        }
        return At;
    };
    TArray<V> P,N;
    TArray<FVector2D> UV;
    TArray<int32> I;
    auto Face=[&](V A,V B,V C,V D,int L,int R) {
        const int Base=P.Num();
        auto Vertex=[&](V At,int Index) {
            P.Add(Form(At,Index));
            UV.Emplace(1.-Piece.UV.B-(.5+Lines[Index].Y/Piece.Size.Y)*Piece.UV.R,
                Piece.UV.A+(.5-At.Z/Piece.Size.Z)*Piece.UV.G);
        };
        Vertex(A,L); Vertex(B,R); Vertex(C,R); Vertex(D,L);
        const V Out=((P[Base+2]-P[Base])^(P[Base+1]-P[Base])).GetSafeNormal();
        N.Append({Out,Out,Out,Out});
        I.Append({Base,Base+1,Base+2,Base,Base+2,Base+3});
    };
    auto Quad=[&](V A,V B,V C,V D) {
        if(A.Y==B.Y) return Face(A,B,C,D,A.Y<0.?0:Last,A.Y<0.?0:Last);
        for(int i=0;i<Last;++i)
            Face(A,B,C,D,A.Y<B.Y?i:Last-i,A.Y<B.Y?i+1:Last-i-1);
    };
    const V Width=V::RightVector*Half.Y, Gauge=V::ForwardVector*DoorGauge;
    V A(-2.74,0,Half.Z);
    Quad(A-Width-Gauge,A+Width-Gauge,A+Width,A-Width);
    for(int k=0;k<Count;k++) {
        const double Z=Half.Z-DoorPitch*k;
        for(auto Step:{FVector2D(-1.83,.073),FVector2D(2.64,.24),
                       FVector2D(2.97,.39),FVector2D(2.51,.71),
                       FVector2D(1.98,.82),FVector2D(-2.74,1.)}) {
            const V B(Step.X,0,Z-Step.Y*DoorPitch);
            Quad(A-Width,A+Width,B+Width,B-Width);
            Quad(A+Width-Gauge,A-Width-Gauge,B-Width-Gauge,B+Width-Gauge);
            Quad(A+Width,A+Width-Gauge,B+Width-Gauge,B+Width);
            Quad(A-Width-Gauge,A-Width,B-Width,B-Width-Gauge);
            A=B;
        }
    }
    Quad(A-Width,A+Width,A+Width-Gauge,A-Width-Gauge);
    Door->CreateMeshSection(0,P,I,N,UV,{},{},false);
    Door->SetMaterial(0,Surface(Piece.Finish));
    if(Collision) {
        TArray<TArray<V>> Hulls;
        auto Band=[&](int Left) {
            auto& Hull=Hulls.AddDefaulted_GetRef();
            for(int x:{-1,1}) for(int j:{Left,Left+1}) for(int z:{-1,1})
                Hull.Add(Form(V(x*.5*DoorDepth,Lines[j].Y,z*Half.Z),j));
        };
        if(Tab==0.) Band(0);
        else {
            for(int j=1;j<Last-1;++j) Band(j);
            Band(0); Band(Last-1);
        }
        Door->SetCollisionConvexMeshes(Hulls);
    }
    return Door;
}

// End locks release at the struck rows. The guides still retain the
// untouched slats above and below. A second blow can open either edge.
TArray<FPart> FPart::TearDoor(V At,double Work) const
{
    TArray<FPart> Pieces;
    const int Count=FMath::RoundToInt32(Size.Z/DoorPitch);
    const double Row=(Size.Z*.5-Angle.UnrotateVector(At-Center).Z)/DoorPitch;
    const int Open=FMath::Clamp(FMath::RoundToInt32(5.*FMath::Sqrt(Work)),1,Count);
    const int First=FMath::Clamp(FMath::RoundToInt32(Row-.5*Open),0,Count-Open);
    auto Rows=[&](int Begin,int End,bool Released) {
        if(End==Begin) return;
        auto& Sheet=Pieces.Add_GetRef(*this);
        Sheet.Size.Z=DoorPitch*(End-Begin);
        Sheet.Center+=Angle.RotateVector(Up)*(.5*(Size.Z-DoorPitch*(Begin+End)));
        Sheet.UV.A+=UV.G*Begin/Count;
        Sheet.UV.G=UV.G*(End-Begin)/Count;
        Sheet.Wear=0;
        if(Released) {
            Sheet.Kind=Loose;
            // Each failed end lock takes a slat pitch with it. Record the
            // formed depth so saved strips rebuild the same three hulls.
            Sheet.Size.X=DoorPitch+.5*DoorDepth;
            Sheet.Center-=Angle.Vector()*(.5*(Sheet.Size.X-DoorDepth));
        }
    };
    Rows(0,First,false);
    Rows(First,First+Open,true);
    Rows(First+Open,Count,false);
    return Pieces;
}

// Bend the freed rows inwards at the strike, preserving the length
// along the neutral surface, the steel area and the scan.
void FStreet::CreaseDoor(FPart& Strip,const FHitResult& Hit,V Velocity,double Kg,double Work,double Surplus)
{
    const V N=Strip.Angle.Vector();
    const V Mid=Strip.Center+N*(.5*(Strip.Size.X-DoorDepth));
    const V Arm=Strip.Angle.UnrotateVector(Hit.ImpactPoint-Mid);
    const double Span=Strip.Size.Y,Height=Strip.Size.Z;
    const double Run=FMath::Min(Height,.5*Span-FMath::Abs(Arm.Y)-2.*DoorPitch-DoorDepth);
    const double Closing=-(Velocity|N);
    if(Run<=DoorDepth||Closing<=0.) return;
    const double Mass=Strip.Kilograms(),Reduced=Mass*Kg/(Kg+Mass);
    const V J=Strip.Angle.UnrotateVector(Velocity)*Reduced;
    const V L=Arm^J;
    // Reserve the translational and rotational work for the same
    // point impulse, estimated on the unbent strip.
    const double SpinJ=.00005*12./Mass*(
        L.X*L.X/(Span*Span+Height*Height)+L.Y*L.Y/(Height*Height+DoorDepth*DoorDepth)+
        L.Z*L.Z/(Span*Span+DoorDepth*DoorDepth));
    const double Available=FMath::Min(Work-.00005*J.SizeSquared()/Mass,.00005*Reduced*Closing*Closing)-SpinJ;
    if(Available<=0.) return;
    // Four plastic hinges across the 0.9 mm steel. The rib
    // profile has a mean lever of 16 mm about its median.
    const double Moment=240.e6*.0009*.016*(.01*Height);
    const double Angle=FMath::Min(.25*PI,Available*Surplus/(4.*Moment));
    double Depth=Run*FMath::Sin(Angle);
    if(Depth<=Strip.Size.X-DoorDepth) return;
    // Keep the relieved lips clear of the sill and test the full
    // raised web against anything already standing inside the bay.
    const V Centre=Mid+Strip.Angle.RotateVector(V(0.,Arm.Y,.5*(LowerLip-UpperLip)));
    const V Half(.5*DoorDepth,Run+DoorPitch+DoorDepth,.5*(Height-LowerLip-UpperLip)+DoorGauge);
    FCollisionQueryParams Query(SCENE_QUERY_STAT(ShutterFold),false);
    Query.AddIgnoredComponent(Hit.GetComponent());
    FHitResult Stop;
    if(World->SweepSingleByChannel(Stop,Centre,Centre-N*Depth,Strip.Angle.Quaternion(),ECC_Visibility,
            FCollisionShape::MakeBox(Half),Query)) Depth=Stop.Distance-DoorGauge;
    if(Depth<=Strip.Size.X-DoorDepth) return;
    // Mark hinge positions as collinear vertices in material space.
    const double A=.5+(Arm.Y-DoorPitch-Run)/Span,B=.5+(Arm.Y-DoorPitch)/Span;
    const double C=.5+(Arm.Y+DoorPitch)/Span,D=.5+(Arm.Y+DoorPitch+Run)/Span;
    Strip.Outline={{0,0},{A,0},{B,0},{C,0},{D,0},{1,0},{1,1},{D,1},{C,1},{B,1},{A,1},{0,1}};
    Strip.Size.X=DoorDepth+Depth;
    Strip.Center=Mid-N*(.5*Depth);
}

// Facade parts belong to the same building as its floor plates. Power and
// decorative geometry disappear with that building, including after reload.
void FStreet::Frontage(int Id,V N,Batch* FrameSteel,UPointLightComponent* Lamp)
{
    auto& B=Sites[Id];
    V T=Up^N;
    Rot R=N.Rotation();
    auto Mount=[&](const FString& Finish,V Offset,V Size,Rot Turn=Rot::ZeroRotator,const FString& Type=TEXT("Cube")) {
        // A broken pane exposes the kick plates, handles, lamp
        // fittings and blind slats to both limbs and the tether.
        auto* Pool=Finish==TEXT("iron")&&Type==TEXT("Cube")?FrameSteel:Group(Finish,Type);
        int Slot=Place(Pool,B.Center+R.RotateVector(Offset),Size,R+Turn);
        const int Index=B.Instances.Emplace(Pool,Slot);
        Buildings.FindOrAdd(Pool).Add(Slot,Id);
        return Index;
    };
    const bool Diner=B.Front.StartsWith(TEXT("diner"));
    const bool Market=B.Front.StartsWith(TEXT("market"));
    const bool Garage=B.Front.StartsWith(TEXT("repair"));
    const bool Medic=B.Front.StartsWith(TEXT("pharmacy"));
    const TCHAR* Neon=Diner?TEXT("cherry"):Medic?TEXT("aqua"):Market?TEXT("mint"):TEXT("honey");
    const TCHAR* Canvas=Diner?TEXT("oxblood"):Medic?TEXT("marine"):Market?TEXT("bottle"):TEXT("canvas");
    // The diner has a lit counter and fluted metal kick plates. Keep
    // the doors clear. The lamp cords hang above the actual tables.
    if(Diner) {
        for(int k=-2;k<=1;k++) {
            const double Bay=FSite::DiningBay(k);
            const double Shade=208.+4.*FMath::Cos(Bay);
            Mount(TEXT("rubber"),V(568,Bay,(403+Shade)*.5),V(1.7,1.7,403-Shade),Rot::ZeroRotator,TEXT("Cylinder"));
            Mount(TEXT("brass"),V(568,Bay,Shade+8),V(17,17,15),Rot::ZeroRotator,TEXT("Cylinder"));
            Mount(TEXT("oxblood"),V(568,Bay,Shade),V(53,53,18),Rot::ZeroRotator,TEXT("Sphere"));
            const V Diffuser(568,Bay,Shade-5),LensSize(44,44,13);
            Mount(TEXT("opal"),Diffuser,LensSize,Rot::ZeroRotator,TEXT("Sphere"));
            // The opal shade is visible through the window. Its small
            // emitting face supplies direct light over its own table.
            const V Lip=Diffuser-Up*(.5*LensSize.Z+1.);
            auto* Pendant=Component<USpotLightComponent>();
            Pendant->SetWorldLocationAndRotation(B.Center+R.RotateVector(Lip),Rot(-90.,R.Yaw,0.));
            Pendant->SetIntensityUnits(ELightUnits::Candelas);
            Pendant->SetIntensity(8.f);
            Pendant->SetLightColor(FLinearColor(1.f,.64f,.29f));
            Pendant->SetSourceRadius(.5f*float(LensSize.X));
            Pendant->SetInnerConeAngle(24.f);
            Pendant->SetOuterConeAngle(43.f);
            // End the local pool above the slab and inside the shop.
            Pendant->SetAttenuationRadius(float(Lip.Z-1.));
            Pendant->SetCastShadows(false);
            Pendant->SetAffectTranslucentLighting(false);
            Pendant->SetAffectGlobalIllumination(false);
            Pendant->SetVolumetricScatteringIntensity(0.f);
            Pendant->SetMaxDrawDistance(2.f*float(B.Size.X));
            Pendant->SetMaxDistanceFadeRange(.5f*float(B.Size.X));
            B.Fixtures.Add(Pendant);
            Mount(TEXT("brass"),V(568,Bay,Shade-2),V(54,54,2.4),Rot::ZeroRotator,TEXT("Cylinder"));
        }
        for(int Side:{-1,1}) {
            Mount(TEXT("stainless"),V(893,Side*544,36),V(7,604,47));
            // The local Z axis runs along the kick plate after the roll.
            for(int i=0;i<5;i++)
                Mount(TEXT("stainless"),V(897,Side*544,18+i*9),V(6,5,601),Rot(0,0,90),TEXT("Cylinder"));
            for(int i=0;i<4;i++) Mount(TEXT("brass"),V(893,Side*544,247.-i*9),V(3,597,2));
            Mount(TEXT("brass"),V(897,Side*44,141),V(5,5,83),Rot::ZeroRotator,TEXT("Cylinder"));
        }
    }
    // Individual blinds hang behind the glass. Leave the central
    // doorway and the short display bay open to the street.
    if(Medic||B.Front.StartsWith(TEXT("bakery"))) {
        for(int Side:{-1,1}) for(int Bay:{0,1}) {
            const double Across=Side*(391.+Bay*304.);
            const int Slats=Medic?(Side<0?14+Bay*4:6):(4+Bay*3);
            Mount(TEXT("iron"),V(834,Across,269),V(11,287,8));
            for(int k=0;k<Slats;k++) Mount(Medic?TEXT("blind"):TEXT("brass"),
                V(834,Across,260-7.5*k),V(10,285,1.4),Rot(-33.-7.*Side,0,0));
            for(int i:{-1,1}) Mount(TEXT("canvas"),V(836,Across+i*110,263.-3.75*Slats),V(1,2.1,7.5*Slats));
        }
    }
    // Anchor the sign to a pier between windows. The escape uses
    // the positive half of the elevation. Keep the bracket on the
    // outermost full pier to clear the entrance and its condenser.
    const int Bays=B.Top.StartsWith(TEXT("factory"))?5:6;
    const double Pier=(FMath::Abs(N.Y)>.5?-B.Size.X:B.Size.Y)*(.5-1./Bays);
    const int First=B.Instances.Num();
    const V Bracket(966,Pier,504);
    auto& Sign=B.Signs.AddDefaulted_GetRef();
    const V RailSize(192,13,11);
    Sign.LowerRail=Mount(TEXT("iron"),Bracket-Up*69.,RailSize)-First;
    Sign.UpperRail=Mount(TEXT("iron"),Bracket+Up*69.,RailSize)-First;
    Sign.Housing=Mount(TEXT("iron"),Bracket,V(FSite::FSign::HousingLength,24,201))-First;
    for(int s:{-1,1}) {
        V Center=Bracket+V(0,s*FSite::FSign::PanelOffset,0);
        Mount(Canvas,Center,V(121,FSite::FSign::PanelGauge,183));
        for(int t:{-1,1}) {
            Mount(Neon,Center+V(t*54,s*3,0),V(3,3,162));
            Mount(Neon,Center+V(0,s*3,t*81),V(112,3,3));
        }
        auto Tube=[&](V A,V C,double Width=5.) {
            auto D=C-A;
            auto Q=FRotationMatrix::MakeFromZ(D).Rotator();
            auto* TubePool=Group(Neon,TEXT("Cylinder"));
            int Slot=Place(TubePool,B.Center+R.RotateVector(Center+(A+C)*.5+V(0,s*5,0)),V(Width,Width,D.Size()+2),
                (R.Quaternion()*Q.Quaternion()).Rotator());
            B.Instances.Emplace(TubePool,Slot);
            Buildings.FindOrAdd(TubePool).Add(Slot,Id);
        };
        if(Medic) {
            Tube(-Up*45,Up*45,16);Tube(V(-40,0,0),V(40,0,0),16);
        } else if(Diner) {
            Tube(V(-37,0,3),V(36,0,3));Tube(V(-23,0,-34),V(24,0,-34));
            for(int j:{-1,1}) Tube(V(35*j,0,2),V(17*j,0,-29));
            for(int k=-1;k<=1;k++) {
                V X(k*19,0,14);
                Tube(X,X+V(7,0,18),3);Tube(X+V(7,0,18),X+V(-4,0,41),3);
            }
        } else if(Garage) {
            // The mechanic's spanner uses the same ten tubes per face.
            const V Jaw[]={V(0,0,-13),V(-29,0,4),V(-26,0,30),V(-12,0,46),
                V(-12,0,14),V(12,0,14),V(12,0,46),V(26,0,30),V(29,0,4),V(0,0,-13)};
            for(int j=1;j<int(UE_ARRAY_COUNT(Jaw));++j) Tube(Jaw[j-1],Jaw[j],4.);
            Tube(-Up*11.,-Up*52.,11.);
        } else {
            for(int i=0;i<8;i++) {
                auto Oct=[](double A){return V(FMath::Cos(A)*34,0,FMath::Sin(A)*54);};
                Tube(Oct(i*PI/4),Oct((i+1)*PI/4),4);
            }
            Tube(V(-9,0,31),V(6,0,-22));Tube(V(8,0,37),V(-4,0,-32));
        }
    }
    // The box, mounting bars and lettering share a bracket. Preserve
    // the authored local transforms when the shop gets individual bodies.
    Sign.Center=B.Center+R.RotateVector(Bracket);
    Sign.Angle=R;
    Sign.Light=Lamp;
    Sign.Neon=Surface(Neon);
    const FTransform SignBasis(R,Sign.Center);
    for(int j=First;j<B.Instances.Num();++j) {
        const auto& Slot=B.Instances[j];
        FTransform WorldPose;
        verify(Slot.Key->GetInstanceTransform(Slot.Value,WorldPose,true));
        Sign.Trim.Emplace(Slot.Key,WorldPose.GetRelativeTransform(SignBasis));
        B.FittingSlots.Add(j);
    }
    // Garage doors have their own guides, fascia and work light.
    // The shop bars would still cross the opening after a slat tears.
    if(!Garage) {
        for(int l:{-1,1}) {
            Mount(Neon,V(899,l*579,393),V(7,537,4));
            Mount(Neon,V(899,l*579,350),V(7,537,3));
        }
        // The side window stools stop at the two jambs. A continuous
        // lower glazing bar here would also block the open doorway.
        Mount(TEXT("iron"),V(884,0,4),V(13,451,6));
        // The head butts against the same jambs as the threshold.
        // The side runs go in after the saved facade slots.
        Mount(TEXT("iron"),V(884,0,257),V(13,451,6));
    }
    Lamp->SetLightColor(Diner?FLinearColor(1,.033f,.104f):Medic?FLinearColor(.025f,.56f,1):Market?FLinearColor(.085f,1,.69f):FLinearColor(.99f,.4f,.12f));
    // The street-facing edge of the projecting sign clears the
    // awning. Its vertical tube projects light down onto the street.
    Lamp->SetAttenuationRadius(1810);Lamp->SetIntensity(Diner?4250:3750);
    Lamp->SetSourceRadius(8.5);
    Lamp->SetCastShadows(true);
    Lamp->SetVolumetricScatteringIntensity(1.38f);
    Lamp->SetSourceLength(162);
    // The point-light segment follows local Z. Place it just
    // outside both rails so neither cuts into the luminous tube.
    Lamp->SetWorldLocationAndRotation(Sign.Center+N*(.5*RailSize.X+Lamp->SourceRadius),R);
}

void FStreet::Junction(V Center)
{
    auto* Iron=Group(TEXT("iron"),TEXT("Cylinder"));
    auto* Wire=Group(TEXT("cableJacket"),TEXT("Cylinder"));
    // A 23 mm cable carries a tendon and stops a body. Do not reel
    // the camera in several metres as its much wider boom crosses it.
    Wire->SetCollisionResponseToChannel(ECC_Camera,ECR_Ignore);
    auto* Enamel=Group(TEXT("yellow"));
    // The visors project beyond the box. Share the same flex, collision
    // and breakaway owner as the head.
    auto* Visor=Group(TEXT("iron"));
    auto* SignalBezel=Group(TEXT("rubber"),TEXT("Cylinder"));
    auto Record=[&](Batch* Pool,V At,V Size,Rot R) {
        int32 Index=Place(Pool,At,Size,R);
        Crossings.Last().Slots.Emplace(Pool,Index);
        if(Pool->IsPhysicsCollisionEnabled()) SignalParts.Add({Pool,Index},Crossings.Num()-1);
    };
    auto Tube=[&](Batch* Pool,V A,V B,double Dia) {
        Record(Pool,Center+(A+B)*.5,V(Dia,Dia,V::Distance(A,B)),FRotationMatrix::MakeFromZ(B-A).Rotator());
    };
    for(int side=0;side<4;side++) {
        Rot R(0,90*side,0);
        V N=R.Vector(),T=Up^N;
        V Pole=N*739+T*712;
        LampPoles.Add(Center+Pole);
        auto* Active=&Crossings.AddDefaulted_GetRef();
        Active->Base=Center+Pole; Active->Outward=N;
        // The mast, load-bearing arm and yellow housings share the
        // anchor. The same geometry stops the camera, bodies and rubble.
        Tube(LampMasts,Pole,Pole+Up*796.,18);
        for(int k=0;k<4;k++) Tube(Iron,Pole+Up*(10+k*16),Pole+Up*(26+k*16),39-k*4);
        for(int Row=0;Row<2;Row++) for(int k=0;k<14;k++) {
            // Batch membership describes a material and mesh. Only
            // these two spans own bending modes, even if a lens rim
            // and cable use the same material.
            const V A=Active->CablePoint(Row,k/14.),B=Active->CablePoint(Row,(k+1)/14.);
            const int Slot=Place(Wire,(A+B)*.5,V(2.3,2.3,V::Dist(A,B)),FRotationMatrix::MakeFromZ(B-A).Rotator());
            Active->Cables.Emplace(Wire,Slot);
            SignalParts.Add({Wire,Slot},Crossings.Num()-1);
        }
        Active->ArmBegin=Active->Slots.Num();
        V Arm=Pole+Up*561;
        Tube(LampMasts,Arm,Arm-T*1020,13);
        Tube(Iron,Arm+Up*122,Arm-T*838,5);
        for(int k:{0,1}) {
            V P=Active->Housing(k)-Center;
            Record(Enamel,Center+P,FCrossing::CaseSize(),R);
            Tube(Iron,P+Up*48,P+Up*75,7);
            const Rot FaceAxis=FRotationMatrix::MakeFromZ(N).Rotator();
            FCrossing::Faces([&](int h,FCrossing::EFace Element,V Offset,V Size) {
                const bool Shade=Element==FCrossing::EFace::Shade;
                auto* Pool=Shade?Visor:SignalBezel;
                if(Element==FCrossing::EFace::Lens&&(side%2?1:-1)==h)
                    Pool=Group(h>0?TEXT("signal"):TEXT("mint"),TEXT("Cylinder"));
                Record(Pool,Center+P+R.RotateVector(Offset),Size,Shade?R:FaceAxis);
            });
        }
    }
}

// Disconnect both ends of a failed span together. Wire segments follow
// their supporting masts until a cut, then drop in short lengths.
void FStreet::DropSignals(V Corner,bool Restore)
{
    for(auto& Signal:Crossings) {
        V Delta=Corner-Signal.Base;
        const bool Mast=!Signal.Slots.IsEmpty()&&Delta.Size2D()<=1980;
        const bool Line=!Signal.Cables.IsEmpty()&&(Mast||(Delta+Signal.Outward*1478).Size2D()<=1980);
        if(!Mast&&!Line) continue;
        DisconnectSignal(Signal,Mast,Line,-Dir(Delta),Restore);
    }
}

// Each cylinder runs from -Z to +Z in its own frame. Keep the two
// material endpoints even when a checkpoint catches them under load.
// Joint frames use centimetres in the unscaled rigid body, independent of mesh scale.
void FStreet::JoinWire(UPrimitiveComponent* First,UPrimitiveComponent* Next)
{
    const FQuat Along=FQuat::FindBetweenNormals(V::ForwardVector,Up);
    const FTransform Head(Along,Up*(.5*Parts.FindChecked(First).Size.Z));
    const FTransform Tail(Along,-Up*(.5*Parts.FindChecked(Next).Size.Z));
    auto* Joint=Component<UPhysicsConstraintComponent>();
    FTransform Basis=First->GetComponentTransform();
    Basis.RemoveScaling();
    Joint->SetWorldTransform(Head*Basis);
    // Axial tension passes through the common point. The jacket
    // bends freely and does not collide with its immediate neighbour.
    Joint->SetDisableCollision(true);
    Joint->SetProjectionEnabled(false);
    Joint->SetLinearXLimit(LCM_Locked,0.f);
    Joint->SetLinearYLimit(LCM_Locked,0.f);
    Joint->SetLinearZLimit(LCM_Locked,0.f);
    Joint->SetAngularSwing1Limit(ACM_Free,0.f);
    Joint->SetAngularSwing2Limit(ACM_Free,0.f);
    Joint->SetAngularTwistLimit(ACM_Free,0.f);
    Joint->SetConstrainedComponents(First,NAME_None,Next,NAME_None);
    Joint->SetConstraintReferenceFrame(EConstraintFrame::Frame1,Head);
    Joint->SetConstraintReferenceFrame(EConstraintFrame::Frame2,Tail);
    WireJoints.Add(First,{Next,Joint});
}

void FStreet::UnlinkWire(UPrimitiveComponent* Piece)
{
    for(auto It=WireJoints.CreateIterator();It;++It) {
        if(It.Key()!=Piece&&It.Value().Next!=Piece) continue;
        auto* Joint=It.Value().Pivot;
        Joint->BreakConstraint();
        Joint->DestroyComponent();
        It.RemoveCurrent();
    }
}

void FStreet::DisconnectSignal(FCrossing& Signal,bool Mast,bool Line,V Away,bool Restore,FLampDebris* HitParts,
    const FSocketRelease* Shear)
{
    // Keep the old collision keys for further substep reports. The
    // unlit lens has no body. The shaft, arm and housing each have one.
    TArray<TPair<Batch*,int32>,TInlineAllocator<3>> LampKeys;
    if(HitParts) for(const auto& Slot:Signal.Slots)
        if(SignalParts.Contains({Slot.Key,Slot.Value})) LampKeys.Add(Slot);
    auto Disconnect=[&](auto& Slots) {
        for(auto& Slot:Slots) {
            if(Anchor==Slot.Key&&Strand.Instance==Slot.Value) FFractureBond::Release(*this);
            SignalParts.Remove({Slot.Key,Slot.Value});
            Slot.Key->UpdateInstanceTransform(Slot.Value,FTransform(FQuat::Identity,Signal.Base,V::ZeroVector),true,true,true);
        }
        Slots.Reset();
    };
    if(Mast&&!Signal.Lamp) {
        // Each span belongs to its starting mast. A direct blow also
        // releases the line ending here, without dropping its far post.
        Line=!Signal.Cables.IsEmpty();
        for(auto& Other:Crossings) if(!Other.Lamp&&!Other.Cables.IsEmpty()&&
            (Other.Base-Other.Outward*1478.).Equals(Signal.Base,.1))
            DisconnectSignal(Other,false,true,Away,Restore,nullptr,Shear);
    }
    // The arm and both heads already have a pose and a bending rate.
    // Save the previous pose before removing the three live receivers.
    const FQuat Bend=FQuat::MakeFromRotationVector(Signal.Flex);
    FQuat PreviousBend=Bend;
    if(Mast&&!Signal.Lamp&&SignalStep==Frame&&Signal.Slots.IsValidIndex(Signal.ArmBegin)) {
        const auto& Slot=Signal.Slots[Signal.ArmBegin];
        if(const auto* Last=SignalPrior.Find({Slot.Key,Slot.Value})) {
            const FQuat Rest=FRotationMatrix::MakeFromZ(-(Up^Signal.Outward)).ToQuat();
            PreviousBend=Last->GetRotation()*Rest.Inverse();
        }
    }
    if(Line) Disconnect(Signal.Cables);
    if(Mast) {Disconnect(Signal.Slots);LampPoles.Remove(Signal.Base);}
    if(Signal.Bulb) Signal.Bulb->SetVisibility(false);
    if(Restore) return;
    TArray<UPrimitiveComponent*,TInlineAllocator<12>> Released;
    auto Drop=[&](V A,V B,double Dia,const TCHAR* Finish,V Speed,V Difference=V::ZeroVector) {
        FPart Segment;
        Segment.Size=V(Dia,Dia,V::Distance(A,B));
        Segment.Kind=FPart::Loose;Segment.Finish=Finish;
        // Hollow steel tube and jacketed wire. Collision uses the
        // outside diameter. Mass follows the wall section.
        if(Segment.Finish==TEXT("iron")) {
            const double Gauge=.024*Dia;
            Segment.BulkDensity=PI*Gauge*(Dia-Gauge)*.00785/(Dia*Dia);
        } else if(Segment.Finish==TEXT("rubber")) Segment.BulkDensity=.00089;
        Segment.Center=Signal.Base+(A+B)*.5;
        Segment.Angle=FRotationMatrix::MakeFromZ(B-A).Rotator();
        const V Spin=Segment.Finish==TEXT("rubber")?
            ((B-A)^Difference)/(B-A).SizeSquared():(Up^Away)*1.48;
        auto* Piece=HitParts?Add(Segment):Add(Segment,Shear?Speed:Speed+Up*37,Spin);
        Released.Add(Piece);
        return Piece;
    };
    if(Signal.Lamp) {
        Drop(Up*58,Up*578,14,TEXT("lampTube"),Away*281);
        Drop(Up*572+Signal.Outward*8,Up*572+Signal.Outward*189,8,TEXT("lampTube"),Away*362);
        FPart Head;
        Head.Size=V(39,70,16);
        Head.Kind=FPart::Loose;Head.Finish=TEXT("lampHead");
        Head.Center=Signal.Head()+Up*6.;
        Head.Angle=Rot(0.,Signal.Outward.Rotation().Yaw+90.,0.);
        Released.Add(HitParts?Add(Head):Add(Head,Away*403+Up*37,(Up^Away)*1.48));
        if(HitParts) {
            check(LampKeys.Num()==Released.Num());
            for(int i=0;i<LampKeys.Num();++i)
                HitParts->Add({LampKeys[i].Key,LampKeys[i].Value},Released[i]);
        }
        Sound(TEXT("metal1"),Signal.Base+Up*276,.7f);
    } else if(Line) for(int Row=0;Row<2;Row++) {
        const auto& Run=Signal.Runs[Row];
        auto At=[&](double U) {return Signal.CablePoint(Row,U)-Signal.Base;};
        auto Rate=[&](double U) {return Run.Rate[0]*FMath::Sin(PI*U)+Run.Rate[1]*FMath::Sin(2.*PI*U);};
        UPrimitiveComponent* Previous=nullptr;
        for(int k=0;k<4;++k) {
            const double A=k/4.,B=(k+1)/4.;
            // Match the transverse endpoint velocities of the original
            // span. A common artificial spin would tear each join apart.
            const V VA=Rate(A),VB=Rate(B);
            auto* Lead=Drop(At(A),At(B),3,TEXT("rubber"),Away*180+(VA+VB)*.5,VB-VA);
            if(Previous) JoinWire(Previous,Lead);
            Previous=Lead;
        }
    }
    int ArmFirst=INDEX_NONE;
    if(Mast&&!Signal.Lamp) {
        auto* Upright=Drop(Up*8,Up*797,18,TEXT("iron"),Away*213);
        V ToPost=Shear?Shear->Impulse:V::ZeroVector;
        const V Pivot=Signal.ArmPivot();
        const V Axis=-(Up^Signal.Outward);
        ArmFirst=Released.Num();
        auto Shed=[&](const TCHAR* Finish,V Rest,V Size,FQuat Basis,double Kg,V Launch) {
            FPart Unit;
            Unit.Kind=FPart::Loose;Unit.Finish=Finish;
            Unit.Size=Size;
            Unit.BulkDensity=Kg/(Size.X*Size.Y*Size.Z);
            Unit.Center=Pivot+Bend.RotateVector(Rest-Pivot);
            Unit.Angle=(Bend*Basis).Rotator();
            // StrikeArm already gave this mass its share of the blow.
            // Only a support broken independently has a base kick.
            const bool Driven=!Signal.Unloaded.IsEmpty();
            const V Rate=Driven?Signal.AngularRate:(Up^Away)*1.48;
            const V Motion=Driven?(Rate^(Unit.Center-Pivot)):Launch+Up*37.;
            // Only the change in the arm and heads' momentum came
            // from this strike. Keep any earlier swing on release.
            if(Shear) ToPost-=((Rate-Shear->PriorRate)^(Unit.Center-Pivot))*Kg;
            Released.Add(Add(Unit,Motion,Rate));
        };
        // The socket stays on the mast. Keep the same outer diameter,
        // free end and masses used by Junction and StrikeArm.
        Shed(TEXT("iron"),Pivot+Axis*519.,V(13.,13.,1002.),FRotationMatrix::MakeFromZ(Axis).ToQuat(),83.,Away*383.);
        for(int k:{0,1}) {
            Shed(TEXT("yellow"),Signal.Housing(k),FCrossing::CaseSize(),Signal.Outward.Rotation().Quaternion(),24.,Away*299.);
        }
        if(Shear&&Shear->Joules>0.&&!ToPost.IsNearlyZero()) {
            // The socket has spent part of the closing work. Limit
            // the rest at the actual pivot, including mast rotation.
            const double Kg=PointMass(Upright->BodyInstance,Pivot,ToPost.GetSafeNormal());
            if(Kg>0.) Upright->AddImpulseAtLocation(ToPost.GetClampedToMaxSize(
                FMath::Sqrt(20000.*Kg*Shear->Joules)),Pivot);
        }
        Sound(TEXT("metal1"),Signal.Base+Up*351,.7f);
        UE_LOG(LogTemp,Display,TEXT("Traffic signal disconnected at %s"),*Signal.Base.ToCompactString());
    }
    CaptureRelease(Released);
    // CaptureRelease registered the new hulls at detachment. Carry
    // the earlier arm swing into that same first physics interval.
    if(ArmFirst!=INDEX_NONE&&Frame>0&&!PreviousBend.Equals(Bend,1.e-9)) {
        const FQuat Back=PreviousBend*Bend.Inverse();
        const V Pivot=Signal.ArmPivot();
        for(int i=ArmFirst;i<Released.Num();++i) {
            auto& Birth=RigidReceivers.FindChecked(Released[i]);
            if(Birth.Step!=Frame-1) continue;
            Birth.End.SetLocation(Pivot+Back.RotateVector(Birth.End.GetLocation()-Pivot));
            Birth.End.SetRotation(Back*Birth.End.GetRotation());
        }
    }
}

void FStreet::Signs(int Site)
{
    const auto& Frames=Sites[Site].Signs;
    for(int i=0;i<Frames.Num();++i) {
        FPart Blade;
        Blade.Site=Site;
        Blade.Kind=FPart::Prop;
        Blade.Finish=TEXT("shopSign");
        Blade.Center=Frames[i].Center;
        Blade.Angle=Frames[i].Angle;
        Blade.Size=V(192.,52.,201.);
        Blade.UV.B=i;
        Add(Blade);
    }
}

Skin* FStreet::SignMesh(const FPart& Piece,Skin* Existing)
{
    const auto& Sign=Sites[Piece.Site].Signs[int(Piece.UV.B)];
    auto* Body=Existing?Existing:NewObject<Skin>(Pawn);
    if(!Existing) {
        Body->SetMobility(EComponentMobility::Movable);
        Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Body->SetWorldLocationAndRotation(Piece.Center,Piece.Angle);
        Body->bUseComplexAsSimpleCollision=false;
    }
    TMap<Batch*,Batch*> Trim;
    TArray<TArray<V>> Hulls;
    for(int Slot:{Sign.LowerRail,Sign.UpperRail,Sign.Housing}) if(Sign.Trim.IsValidIndex(Slot)) {
        const auto& Pose=Sign.Trim[Slot].Value;
        auto& Box=Hulls.AddDefaulted_GetRef();
        V Half=Pose.GetScale3D()*50.;
        if(Slot==Sign.Housing) Half.Y=Piece.Size.Y*.5;
        for(int i=0;i<8;++i) Box.Add(Pose.GetTranslation()+
            Half*V(i&1?1.:-1.,i&2?1.:-1.,i&4?1.:-1.));
    }
    if(!Existing) for(const auto& Detail:Sign.Trim) {
        auto* Source=Detail.Key;
        if(Piece.Size.Y<=FSite::FSign::ShellWidth&&Source->GetMaterial(0)==Sign.Neon) continue;
        auto& Grouped=Trim.FindOrAdd(Source);
        if(!Grouped) {
            Grouped=NewObject<Batch>(Pawn);
            Grouped->SetMobility(EComponentMobility::Movable);
            Grouped->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Grouped->SetStaticMesh(Source->GetStaticMesh());
            Grouped->SetMaterial(0,Source->GetMaterial(0));
            Grouped->SetupAttachment(Body);
        }
        Grouped->AddInstance(Detail.Value);
    }
    if(Existing) {
        auto* Dark=Surface(TEXT("streetLensOff"));
        for(int i=Body->GetAttachChildren().Num()-1;i>=0;--i)
            if(auto* Row=Cast<Batch>(Body->GetAttachChildren()[i]);Row&&Row->GetMaterial(0)==Dark)
                Row->DestroyComponent();
    }
    Body->SetCollisionConvexMeshes(Hulls);
    for(auto& Pair:Trim) Pair.Value->RegisterComponent();
    if(Piece.Kind==FPart::Loose) DisconnectSign(Body,Piece);
    return Body;
}

void FStreet::DisconnectSign(UPrimitiveComponent* Body,const FPart& Piece)
{
    const auto& Sign=Sites[Piece.Site].Signs[int(Piece.UV.B)];
    Sign.Light->SetVisibility(false);
    for(USceneComponent* Child:Body->GetAttachChildren())
        if(auto* Trim=Cast<Batch>(Child);Trim&&Trim->GetMaterial(0)==Sign.Neon)
            Trim->SetMaterial(0,Surface(TEXT("streetLensOff")));
}

// The metal ribs carry four stripes each. Each section stops a camera
// sweep and rain, can detach on impact and survives in the street save.
void FStreet::Soffits(int Site)
{
    const auto& B=Sites[Site];
    if(B.FittingSlots.IsEmpty()||B.Front.StartsWith(TEXT("repair"))) return;
    // The seams flank the three recessed lights. Ground-floor hits
    // can now knock out a single tray without removing the sign.
    const V Origin(FInvasion::City(FMath::RoundToInt(B.Center.X/CityBlockCm))*FInvasion::Spacing*CityBlockCm,0,0);
    const V Arm=B.Center-Origin;
    constexpr double Cuts[]={-814.,-563.,-216.,216.,563.,814.};
    FPart Tray;
    Tray.Site=Site;
    Tray.Kind=FPart::Prop;
    Tray.Finish=TEXT("soffit");
    for(V N:{V(-FMath::Sign(Arm.X),0,0),V(0,-FMath::Sign(Arm.Y),0)}) {
        Tray.Angle=N.Rotation();
        for(int k=0;k<5;k++) {
            Tray.Center=B.Center+N*FPart::SoffitOffset+(Up^N)*(.5*(Cuts[k]+Cuts[k+1]))+Up*297;
            Tray.Size=V(FPart::SoffitWidth,Cuts[k+1]-Cuts[k]-.8,11.);
            Tray.UV.B=k;
            Add(Tray);
        }
    }
}

void FStreet::Awnings(int Site)
{
    const auto& B=Sites[Site];
    if(B.Front.StartsWith(TEXT("repair"))) return;
    V Origin(FInvasion::City(FMath::RoundToInt(B.Center.X/CityBlockCm))*FInvasion::Spacing*CityBlockCm,0,0);
    V Arm=B.Center-Origin;
    FPart Panel;
    Panel.Site=Site;Panel.Kind=FPart::Prop;
    const bool Diner=B.Front.StartsWith(TEXT("diner"));
    const bool Medic=B.Front.StartsWith(TEXT("pharmacy"));
    Panel.Finish=Diner?TEXT("awning_steel"):
        Medic?TEXT("awning_marine"):
        B.Front.StartsWith(TEXT("market"))?TEXT("awning_bottle"):TEXT("awning_canvas");
    for(V N:{V(-FMath::Sign(Arm.X),0,0),V(0,-FMath::Sign(Arm.Y),0)}) {
        // The tubular braces share the canopy's fasteners. Keep
        // their own bodies so they can bend away under an impact.
        if(!Medic&&!Diner) for(int Side:{-1,1}) {
            FPart Rail;
            Rail.Kind=FPart::Prop;Rail.Site=Site;Rail.Finish=TEXT("canopyRail");
            Rail.Center=B.Center+N*949+(Up^N)*(699*Side)+Up*256;
            Rail.Angle=FRotationMatrix::MakeFromZ(Rot(28,N.Rotation().Yaw,0).Vector()).Rotator();
            Rail.Size=V(7,7,164);
            Add(Rail);
        }
        for(int k=0;k<6;k++) {
            // The pharmacy only shades the entrance. The diner has a
            // deeper cantilever at its doors and a rolled steel nose.
            const bool Door=k==2||k==3;
            if(Medic&&!Door) continue;
            const double Depth=Diner?(Door?181.:121.):146.;
            Panel.Size=V(Depth,248.5,Diner?43.:6.);
            Panel.Angle=Rot(Diner?0.:-17.,N.Rotation().Yaw,0);
            Panel.UV.B=k;
            Panel.Center=B.Center+N*(Diner?882.+Depth*.5:952.)+(Up^N)*((k-2.5)*249)+Up*(Diner?322.:326.);
            Add(Panel);
        }
    }
}

// A rolled stainless canopy carries its own return, red enamel inlay and
// two lamps. The rounded end and back form a single convex contact hull.
static Skin* DinerCanopy(FStreet& Street,const FPart& Piece)
{
    Skin* Body=NewObject<Skin>(Street.Pawn);
    Body->SetWorldLocationAndRotation(Piece.Center,Piece.Angle);
    Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Body->bUseComplexAsSimpleCollision=false;
    const double Depth=Piece.Size.X*.5,Half=Piece.Size.Y*.5,Radius=Piece.Size.Z*.5;
    struct FStrip {
        TArray<V> P,N;
        TArray<FVector2D> UV;
        TArray<int32> I;
        void Tri(V A,V B,V C,V Normal) {
            for(V At:{A,B,C}) {
                I.Add(P.Add(At)); N.Add(Normal);
                UV.Emplace((At.X+At.Y)*.009,(At.Z+.25*At.Y)*.011);
            }
        }
        void Quad(V A,V B,V C,V D,V Normal) {
            Tri(A,B,C,Normal);Tri(A,C,D,Normal);
        }
    } Stock[3];
    TArray<V> Face={V(-Depth,0.,Radius)};
    constexpr int Steps=36;
    for(int k=0;k<=Steps;k++) {
        const double Arc=PI*k/Steps;
        Face.Add(V(Depth-Radius+Radius*FMath::Sin(Arc),0.,Radius*FMath::Cos(Arc)));
    }
    Face.Add(V(-Depth,0.,-Radius));
    TArray<V> Hull;
    const V Across=V::RightVector*Half;
    const V Root(-Depth*.52,0.,0.);
    for(int k=0;k<Face.Num();k++) {
        const V A=Face[k],B=Face[(k+1)%Face.Num()];
        const V Normal=((B-A)^Across).GetSafeNormal();
        const int Distance=FMath::Abs(k-18);
        const bool Trim=k>=1&&k<=Steps;
        const int Material=!Trim||Distance>12?0:Distance==7||Distance==8?2:Distance==10?0:1;
        Stock[Material].Quad(A-Across,B-Across,B+Across,A+Across,Normal);
        Stock[0].Tri(Root+Across,A+Across,B+Across,V::RightVector);
        Stock[0].Tri(Root-Across,B-Across,A-Across,-V::RightVector);
        if(k==0||k==Face.Num()-1||(k-1)%4==0) {Hull.Add(A-Across);Hull.Add(A+Across);}
    }
    const TCHAR* Finish[]={TEXT("stainless"),TEXT("oxblood"),Piece.Kind==FPart::Prop?TEXT("cherry"):TEXT("oxblood")};
    for(int k=0;k<3;k++) {
        const auto& Layer=Stock[k];
        Body->CreateMeshSection(k,Layer.P,Layer.I,Layer.N,Layer.UV,{},{},false);
        Body->SetMaterial(k,Street.Surface(Finish[k]));
    }
    Body->SetCollisionConvexMeshes({Hull});
    return Body;
}

// The front starts with one vertex per stitch. Only a change of dye
// needs another vertex at that stitch. The underside mirrors this layout.
namespace {
constexpr int CanvasWidth=64,CanvasRun=12,CanvasEnd=23;
constexpr int StitchRows[]={0,3,6,9,CanvasRun,16,19,CanvasEnd};
constexpr int CanvasSamples=(CanvasEnd+1)*(CanvasWidth+1);
// Each roller stays rigid in the bay frame. The cloth and one roller
// share each side of the vertex buffer so the two faces still pair by index.
constexpr int RollerSides=12;
constexpr int RollerVertices=2*RollerSides+2;
constexpr double RollerRadius=1.9;
int Stitch(int r,int j) { return r*(CanvasWidth+1)+j; }
// The two triangles are ABC and BDC, in this order on every sheet.
int ClothIndex(int Quad,int Corner) { return 6*Quad+(Corner==3?4:Corner); }
}

void FStreet::FCanvasMotion::Bind(Skin* Panel)
{
    Previous=Panel->GetComponentTransform();
    const auto& Mesh=*Panel->GetProcMeshSection(0);
    const auto& Vertices=Mesh.ProcVertexBuffer;
    const int CanvasSide=Vertices.Num()/2,CanvasFace=CanvasSide-RollerVertices;
    check(Vertices.Num()==2*CanvasSide&&CanvasFace>=CanvasSamples);
    DyeSeams.Init(INDEX_NONE,CanvasFace-CanvasSamples);
    for(int r=0;r<CanvasEnd;r++) for(int j=0;j<CanvasWidth;j++) for(int k=0;k<4;k++) {
        const int Vertex=Mesh.ProcIndexBuffer[ClothIndex(r*CanvasWidth+j,k)];
        if(Vertex>=CanvasSamples) DyeSeams[Vertex-CanvasSamples]=Stitch(r+k/2,j+k%2);
    }
    check(!DyeSeams.Contains(INDEX_NONE));
    Pattern.Reserve(CanvasSamples);
    FaceNormal.Reserve(CanvasSamples);
    for(int k=0;k<CanvasSamples;k++) {
        Pattern.Add(Vertices[k].Position);
        FaceNormal.Add(Vertices[k].Normal);
    }
    Position.SetNumUninitialized(2*CanvasSide);
    Normals.SetNumUninitialized(2*CanvasSide);
    for(int Face:{0,CanvasSide}) for(int k=CanvasFace;k<CanvasSide;++k) {
        Position[Face+k]=Vertices[Face+k].Position;
        Normals[Face+k]=Vertices[Face+k].Normal;
    }
    for(int r=0;r<Rows;r++) for(int j=0;j<Cols;j++) {
        Rest[r][j]=Pattern[Stitch(StitchRows[r],j*8)];
        Point[r][j]=Previous.TransformPosition(Rest[r][j]);
        Velocity[r][j]=Panel->IsSimulatingPhysics()?Panel->GetPhysicsLinearVelocityAtPoint(Point[r][j]):V::ZeroVector;
    }
    HalfRun=FMath::Abs(Rest[0][0].X)-RollerRadius;
}

// The frame has already received the rigid reaction. Only the hanging
// hem can take a sideways shove. Neither roller bends with the cloth.
void FStreet::FCanvasMotion::PressAt(V Local,V Across,double Thickness,V Normal,double Impulse)
{
    const bool OnHem=Local.X>=HalfRun&&Local.Z<-.5*Thickness;
    if(!OnHem&&FMath::Abs(Local.X)>=HalfRun) return;
    const V Push=(OnHem?Normal:Across*(Normal|Across))*Impulse;
    if(Push.IsNearlyZero()) return;
    Presses.Add({Local,Push});
    RestTime=0.;
}

void FStreet::LoadCanvas(UPrimitiveComponent* Panel,V At,V Force)
{
    auto& Sheet=CanvasMotion.FindOrAdd(Panel);
    if(Sheet.Pattern.IsEmpty()) Sheet.Bind(CastChecked<Skin>(Panel));
    const double Weight=Force.Size();
    if(Weight>0.) {
        Sheet.At=FMath::Lerp(Sheet.At,At,Weight/(Sheet.Load.Size()+Weight));
        Sheet.Load+=Force;
    }
    Sheet.RestTime=0.;
}

// The rails of each bay have an independent sheet. Snapshot their
// poses before the solve. Read and write components only on the game
// thread, in the same order as the forces on the rigid frames.
struct FStreet::FCanvasMotion::FPass
{
    FCanvasMotion* Sheet;
    Skin* Panel;
    FTransform Next;
    bool Free;
    V Centre,Force=V::ZeroVector,Moment=V::ZeroVector;
    FPass(FCanvasMotion& Cloth,Skin* Surface)
        :Sheet(&Cloth),Panel(Surface),Next(Surface->GetComponentTransform()),
         Free(Surface->IsSimulatingPhysics()),Centre(Free?Surface->GetCenterOfMass():V::ZeroVector) {}

    void Publish() const {
        if(Free&&Panel->IsAnyRigidBodyAwake()) {
            Panel->AddForce(Force);
            Panel->AddTorqueInRadians(Moment);
        }
        Panel->UpdateMeshSection(0,Sheet->Position,Sheet->Normals,{},{},{});
    }
};

void FStreet::FCanvasMotion::Step(Skin* Panel,double Dt,V Wind,double Gravity)
{
    FPass Work(*this,Panel);
    Bend(Work,Dt,Wind,Gravity);
    Work.Publish();
}

void FStreet::FCanvasMotion::Bend(FPass& Work,double Dt,V Wind,double Gravity)
{
    const FTransform& Next=Work.Next;
    const int Steps=FMath::Clamp(FMath::CeilToInt(Dt*120.),1,12);
    const double H=FMath::Min(.1,Dt)/Steps;
    // The tubes carry the bolt reactions. The 4.9 kg textile only
    // receives the share of pressure falling between the tubes.
    constexpr int Nose=4;
    static_assert(StitchRows[Nose]==CanvasRun);
    const auto Pinned=[](int r){return r==0||r==Nose;};
    const bool FreeBay=Work.Free;
    // The roller can pay out half a turn of cloth once its fastener
    // releases. The two metal rails stay on their collision shapes.
    const double Run=V::Distance(Rest[0][0],Rest[Nose][0]);
    const double Payout=FreeBay?2.85*UE_DOUBLE_PI:0.;
    const double ExtraRun=Payout/Nose;
    const double Bow=.5*FMath::Sqrt(Payout*(2.*Run+Payout));
    V AirLoad[Rows][Cols]{};
    if(FreeBay) {
        // Integrate ram pressure over the deformed cloth, including the
        // hanging valance. Pressure follows each fold, not the frame.
        // Air density is 1.225e-6 kg/cm^3. The 15.4 kg body already owns
        // the textile mass. Apply its resultant once, at the same moment.
        const V Centre=Work.Centre;
        for(int r=1;r<Rows;r++) for(int j=1;j<Cols;j++) {
            const V A=Point[r-1][j-1],B=Point[r-1][j],C=Point[r][j],D=Point[r][j-1];
            const V Area=((C-A)^(D-B))*.5;
            const V FaceVelocity=(Velocity[r-1][j-1]+Velocity[r-1][j]+Velocity[r][j]+Velocity[r][j-1])*.25;
            const double Flow=FMath::Clamp((Wind-FaceVelocity)|Area.GetSafeNormal(),-1600.,1600.);
            const V LoadHere=Area*(.5*1.225e-6*1.15*Flow*FMath::Abs(Flow));
            Work.Force+=LoadHere;
            Work.Moment+=((A+B+C+D)*.25-Centre)^LoadHere;
            const V Accel=LoadHere*(.25*Rows*Cols/4.9);
            AirLoad[r-1][j-1]+=Accel;
            AirLoad[r-1][j]+=Accel;
            AirLoad[r][j]+=Accel;
            AirLoad[r][j-1]+=Accel;
        }
    }
    double Share[Rows][Cols]={};
    auto Spread=[&](V Spot) {
        double Total=0.;
        for(int r=0;r<Rows;r++) for(int j=0;j<Cols;j++) {
            Share[r][j]=FMath::Exp(-V::DistSquared(Spot,Point[r][j])/1800.);
            Total+=Share[r][j];
        }
        return (Rows-2)*Cols/(4.9*FMath::Max(1.,Total));
    };
    // Distribute solved impulses over their own patches in the previous
    // stitch frame. Use a single pressure budget for the whole interval.
    // This acceleration stays internal and never enters the air resultant.
    if(!Presses.IsEmpty()) {
        double Sum=0.;
        for(const auto& Press:Presses) Sum+=Press.Impulse.Size();
        const double Duration=FMath::Max(H*Steps,Sum/150000.);
        for(const auto& Press:Presses) {
            const V Push=Press.Impulse*(Spread(Previous.TransformPosition(Press.Local))/Duration);
            const bool OnHem=Press.Local.X>=HalfRun;
            for(int r=OnHem?Nose+1:1;r<(OnHem?Rows:Nose);r++) for(int j=0;j<Cols;j++)
                AirLoad[r][j]+=Push*Share[r][j];
        }
        Presses.Reset();
    }
    const V Pressure=Load.IsNearlyZero()?V::ZeroVector:Load.GetClampedToMaxSize(150000.)*Spread(At);
    Load=V::ZeroVector;
    for(int s=1;s<=Steps;s++) {
        FTransform Pose;
        Pose.Blend(Previous,Next,double(s)/Steps);
        V Old[Rows][Cols];
        for(int r=0;r<Rows;r++) for(int j=0;j<Cols;j++) {
            V& X=Point[r][j];
            Old[r][j]=X;
            const V Tie=Pose.TransformPosition(Rest[r][j]);
            if(Pinned(r)) {X=Tie;continue;}
            const V Flow=(Wind-Velocity[r][j]).GetClampedToMaxSize(1600.);
            const V WindDrag=FreeBay?AirLoad[r][j]:Flow*(Flow.Size()*.0042);
            const V Pull=(Tie-X)*(!FreeBay&&r<Nose?83.:18.);
            const V A=Pressure*Share[r][j]+Pull+WindDrag-Up*Gravity;
            X+=H*(Velocity[r][j]+H*A);
        }
        // Cloth goes slack in compression. Diagonals oppose shear.
        auto Thread=[&](int a,int i,int b,int j,double Stiffness) {
            const V Delta=Point[b][j]-Point[a][i];
            const double Gap=Delta.Size();
            double Length=V::Dist(Rest[a][i],Rest[b][j]);
            if(FreeBay&&b<=Nose&&a!=b) {
                // Add the reserve to the warp only, including the
                // longitudinal component of both diagonal stitches.
                const double Warp=V::Dist(Rest[a][i],Rest[b][i]);
                Length=i==j?Length+ExtraRun:FMath::Sqrt(Length*Length+ExtraRun*(2.*Warp+ExtraRun));
            }
            const double Extra=Gap-Length;
            if(Extra<=0.) return;
            const int FreeA=!Pinned(a),FreeB=!Pinned(b);
            if(!FreeA&&!FreeB) return;
            const V Shift=Delta*(Extra*Stiffness/(Gap*(FreeA+FreeB)));
            if(FreeA) Point[a][i]+=Shift;
            if(FreeB) Point[b][j]-=Shift;
        };
        for(int pass=0;pass<5;pass++) {
            for(int y=0;y<Rows;y++) for(int x=0;x<Cols;x++) {
                const int r=pass%2?Rows-1-y:y,j=pass%2?Cols-1-x:x;
                if(j) Thread(r,j-1,r,j,.94);
                if(r) Thread(r-1,j,r,j,.96);
                if(j&&r) {
                    Thread(r-1,j-1,r,j,.34);
                    Thread(r-1,j,r,j-1,.34);
                }
            }
        }
        for(int r=0;r<Rows;r++) for(int j=0;j<Cols;j++) {
            const V Tie=Pose.TransformPosition(Rest[r][j]);
            V& X=Point[r][j];
            const double Slack=r<Nose?FMath::Max(16.,Bow):29.;
            X=Tie+(X-Tie).GetClampedToMaxSize(Slack);
            const V BaseSpeed=(Next.TransformPosition(Rest[r][j])-Previous.TransformPosition(Rest[r][j]))/(H*Steps);
            const V Drift=(X-Old[r][j])/H-BaseSpeed;
            Velocity[r][j]=BaseSpeed+Drift.GetClampedToMaxSize(690.)*(1.-H*5.);
        }
    }
    Previous=Next;

    V Offset[Rows][Cols];
    const double Strength=FreeBay?1.:1.-FMath::SmoothStep(.65,1.3,RestTime);
    for(int r=0;r<Rows;r++) for(int j=0;j<Cols;j++)
        Offset[r][j]=(Next.InverseTransformPosition(Point[r][j])-Rest[r][j])*Strength;
    // Keep the original weave and wrinkles. Bend the shading normal
    // through the same angle as the pattern, including under the hem.
    for(int r=0,k=0;r<=CanvasEnd;r++) {
        if(r>StitchRows[k+1]) k++;
        const double T=double(r-StitchRows[k])/(StitchRows[k+1]-StitchRows[k]);
        for(int j=0;j<=CanvasWidth;j++) {
            const int c=FMath::Min(j/8,Cols-2);
            const double U=(j-8*c)/8.;
            const int i=Stitch(r,j);
            Position[i]=Pattern[i]+FMath::Lerp(FMath::Lerp(Offset[k][c],Offset[k][c+1],U),
                FMath::Lerp(Offset[k+1][c],Offset[k+1][c+1],U),T);
        }
    }
    // When the loose bay tips, cloth gathers between neighbouring
    // stitches. Straight interpolation alone shortens the cut. For
    // eight steps the sum of squared lengths is chord^2 / 8 plus
    // the squared deviations from the mean step. Put the lost span
    // into the existing folds, leaving every pressure point in place.
    if(FreeBay) for(int r=1;r<CanvasRun;++r) for(int j=0;j<CanvasWidth;j+=8) {
        const int i=Stitch(r,j);
        const double WidthSlack=V::DistSquared(Pattern[i],Pattern[i+8])-V::DistSquared(Position[i],Position[i+8]);
        if(WidthSlack<=0.) continue;
        const double WarpSlope=(Pattern[i+8].Z-Pattern[i].Z)/8.;
        double FoldEnergy=0.;
        for(int n=0;n<8;++n)
            FoldEnergy+=FMath::Square(Pattern[i+n+1].Z-Pattern[i+n].Z-WarpSlope);
        if(FoldEnergy<=UE_DOUBLE_SMALL_NUMBER) continue;
        const double Rise=FMath::Sqrt(1.+WidthSlack/(8.*FoldEnergy))-1.;
        for(int n=1;n<8;++n)
            Position[i+n].Z+=Rise*(Pattern[i+n].Z-Pattern[i].Z-n*WarpSlope);
    }
    for(int r=0;r<=CanvasEnd;r++) for(int j=0;j<=CanvasWidth;j++) {
        const int i=Stitch(r,j);
        const int a=Stitch(FMath::Max(0,r-1),j),b=Stitch(FMath::Min(CanvasEnd,r+1),j);
        const int c=Stitch(r,FMath::Max(0,j-1)),d=Stitch(r,FMath::Min(CanvasWidth,j+1));
        const V Before=((Pattern[b]-Pattern[a])^(Pattern[d]-Pattern[c])).GetSafeNormal();
        const V After=((Position[b]-Position[a])^(Position[d]-Position[c])).GetSafeNormal();
        Normals[i]=FQuat::FindBetweenNormals(Before,After).RotateVector(FaceNormal[i]);
    }
    for(int k=0;k<DyeSeams.Num();k++) {
        Position[CanvasSamples+k]=Position[DyeSeams[k]];
        Normals[CanvasSamples+k]=Normals[DyeSeams[k]];
    }
    const int CanvasSide=Position.Num()/2;
    for(int k=0;k<CanvasSide-RollerVertices;k++) {
        Position[k+CanvasSide]=Position[k]-Normals[k]*.27;
        Normals[k+CanvasSide]=-Normals[k];
    }
}

void FStreet::StepCanvas(float Dt)
{
    if(Dt<=0.) return;
    const V Wind=WindAtStreet();
    TArray<FCanvasMotion::FPass,TInlineAllocator<8>> Bays;
    for(auto& [Cover,Sheet]:CanvasMotion) {
        Skin* Panel=CastChecked<Skin>(Cover);
        if(Panel->IsAnyRigidBodyAwake()) Sheet.RestTime=0.;
        else if(Sheet.RestTime>=1.3&&Panel->GetComponentTransform().Equals(Sheet.Previous)) continue;
        else Sheet.RestTime+=Dt;
        Bays.Emplace(Sheet,Panel);
    }
    if(Bays.IsEmpty()) return;
    const double Gravity=Tune.Gravity;
    ParallelFor(TEXT("CanvasBays"),Bays.Num(),1,[&](int i) {
        Bays[i].Sheet->Bend(Bays[i],Dt,Wind,Gravity);
    });
    for(const auto& Bay:Bays) {
        Bay.Publish();
        if(Bay.Sheet->RestTime>=1.3&&!Bay.Free) CanvasMotion.Remove(Bay.Panel);
    }
}

Skin* FStreet::AwningMesh(const FPart& Piece)
{
    if(Piece.Finish==TEXT("awning_steel")) return DinerCanopy(*this,Piece);
    // One cloth pattern per bay. The canvas sags between its side arms,
    // rolls over the nose and hangs in scallops below a sewn hem.
    auto* Sheet=NewObject<Skin>(Pawn);
    Sheet->SetWorldLocationAndRotation(Piece.Center,Piece.Angle);
    Sheet->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Sheet->bUseComplexAsSimpleCollision=false;
    const V Fall=Rot(-17.,0.,0.).UnrotateVector(-Up);
    const V Out=Rot(-17.,0.,0.).UnrotateVector(V::ForwardVector);
    const double Phase=Piece.Site*.32+Piece.UV.B*4.7;
    const double Slack=7.7+3.4*FMath::Cos(Phase);
    const double Bias=FMath::Sin(Phase*2.7);
    const double Pool=.5+.24*FMath::Cos(Phase*1.35);
    const double Width=Piece.Size.Y;
    const bool Torn=Piece.FoldedCanvas();
    const int Across=Torn?FMath::Max(12,FMath::RoundToInt(CanvasWidth*Piece.UV.R)):CanvasWidth;
    constexpr int Run=CanvasRun,Roll=4,End=CanvasEnd;
    auto Point=[&](double U,double Row) {
        const double T=FMath::Clamp(Row/Run,0.,1.);
        const double Bow=4.*U*(1.-U);
        if(Torn) {
            // Three slack folds replace the taut span. The weave still
            // runs the original distance over the rounded folds.
            const double Down=Row/End,Arc=Down*PI*3.;
            const double Wrinkle=FMath::Sin(14.*U+Phase+2.*Down);
            const double Bend=Arc+.18*Wrinkle+.074*FMath::Sin(43.*U+Phase);
            const double Loose=FMath::Sin(25.*U+2.*Phase+Arc);
            const double WidthAt=(U-.5)*Width*.94+Bow*3.*FMath::Sin(1.7*Arc+Phase);
            const double Lift=10.*(Down-.5)+3.6*FMath::Sin(Bend)+2.36*Wrinkle+1.4*Loose;
            return V(-.46*Piece.Size.X*FMath::Cos(Bend),WidthAt,Lift);
        }
        // Tension lines radiate from the nearest tie. The low point
        // drifts to one side with the bias of the cloth in that bay.
        const double AcrossTie=U+Bow*(.041*Bias*FMath::Sin(PI*T)+.049*(U-.5)*T);
        const double Fold=FMath::Sin(AcrossTie*PI*(23.+3.*Bias)+Phase+2.2*T);
        const double Crease=FMath::Sin(AcrossTie*PI*15.+Phase-T*1.6);
        const double Hollow=FMath::Exp(-28.*FMath::Square(U-Pool));
        // Both pinned rows lie on straight rollers, even at maximum sag.
        const double Sag=Slack*Bow*(.63+.69*Hollow)*FMath::Sin(PI*T*(.87+.13*FMath::SmoothStep(.5,1.,T)))+2.25*FMath::Sin(T*PI);
        const double Ridge=(.67*Fold+1.24*Crease)*Bow*FMath::Sin(T*PI);
        V At((T-.5)*(Piece.Size.X-5.),(U-.5)*Width+2.31*Bias*Bow*FMath::Sin(PI*T),Ridge-Sag+.8+(RollerRadius-.8)*FMath::Square(2.*T-1.));
        const double Arc=PI*.5*FMath::Clamp((Row-Run)/Roll,0.,1.);
        At+=Out*(2.85*FMath::Sin(Arc))+Fall*(2.85*(1.-FMath::Cos(Arc)));
        const double Hang=FMath::Clamp((Row-Run-Roll)/(End-Run-Roll),0.,1.);
        // The cuts stretch unevenly when one of the edge cords pulls
        // tighter. Keep the two sewn corners fixed at the bay supports.
        const double Pull=Bow*FMath::Sin(Phase+U*12.7);
        const double Round=FMath::Abs(FMath::Sin(PI*U*8.+Pull*.46));
        At+=Fall*Hang*(18.+Round*(6.4+3.1*Pull)+Bow*(Crease+2.6*Fold+4.4*FMath::Sin(Phase))+4.8*Pull);
        At+=Out*(Hang*Bow*(3.1*Crease+Fold+1.71*FMath::Sin(41.*U+Row*.71)+4.2*Pull));
        return At;
    };
    const FString Fabric=Piece.Finish.RightChop(7);
    const FLinearColor Dye=Fabric==TEXT("bottle")?FLinearColor(.025f,.192f,.087f):
        Fabric==TEXT("marine")?FLinearColor(.039f,.142f,.29f):
        Fabric==TEXT("oxblood")?FLinearColor(.53f,.042f,.021f):FLinearColor(.68f,.51f,.31f);
    struct FCloth {
        TArray<V> P,N;
        TArray<int32> I;
        TArray<FVector2D> UV,Ties;
        TArray<FColor> Ink;
    } Band;
    struct FSample {
        double Stain;
        int32 Vertex[3]={INDEX_NONE,INDEX_NONE,INDEX_NONE};
        bool Inked=false;
    };
    TArray<FSample> Grid;
    const int Points=(End+1)*(Across+1);
    Grid.Reserve(Points);
    Band.P.Reserve(Points);Band.N.Reserve(Points);Band.Ties.Reserve(Points);Band.UV.Reserve(Points);
    Band.Ink.SetNumUninitialized(Points);
    Band.I.Reserve(12*(End*Across+End+Across+2*RollerSides));
    for(int r=0;r<=End;r++) for(int j=0;j<=Across;j++) {
        const double U=j/double(Across);
        const double S=r;
        V Position=Point(U,S);
        const V Along=Point(U,FMath::Min(double(End),S+.3))-Point(U,FMath::Max(0.,S-.3));
        const V Side=Point(U+.001,S)-Point(U-.001,S);
        const V Normal=(Along^Side).GetSafeNormal();
        if(j%8==0) Position+=Normal*.43;
        const double Down=FMath::Clamp((S-Run-Roll)/(End-Run-Roll),0.,1.);
        const double Gap=4.*U*(1.-U);
        const double Give=Gap*(.14*FMath::Sin(PI*FMath::Min(1.,S/Run))+Down);
        const double Weave=Torn?Piece.UV.A+Piece.UV.R*U:U;
        const FVector2D UV(Weave+(Piece.Site%47)*.073+Piece.UV.B*.531,S<=Run?S*.061:.732+(S-Run)*.015);
        const double Track=.5+.5*FMath::Sin(Piece.UV.B+U*63.+.75*FMath::Sin(137.*U));
        const double Stain=1.-.24*Track*Track*FMath::Square(S/End)-.17*Down-.155*Gap*FMath::Square(S/End);
        Grid.Add({Stain});
        Band.P.Add(Position);Band.N.Add(Normal);Band.UV.Add(UV);
        Band.Ties.Emplace(Give,FMath::Fmod(Phase,2.*PI));
    }
    for(int r=0;r<End;r++) for(int j=0;j<Across;j++) {
        const int Stripe=Torn?FMath::FloorToInt(64.*(Piece.UV.A+Piece.UV.R*(j+.5)/Across)):j;
        const int Material=r==End-1?2:Fabric==TEXT("marine")?(r==End-3):Fabric==TEXT("canvas")?(Stripe%32<3):((Stripe/8)&1);
        const FLinearColor Ink=Material==0?Dye:Material==1?FLinearColor(.73f,.57f,.37f):FLinearColor(.16f,.12f,.064f);
        int32 Quad[4];
        for(int dy:{0,1}) for(int dx:{0,1}) {
            const int Source=(r+dy)*(Across+1)+j+dx;
            auto& Sample=Grid[Source];
            int32& Vertex=Sample.Vertex[Material];
            if(Vertex==INDEX_NONE) {
                if(Sample.Inked) {
                    Vertex=Band.P.Add(V(Band.P[Source]));
                    Band.N.Add(V(Band.N[Source]));
                    Band.UV.Add(FVector2D(Band.UV[Source]));
                    Band.Ties.Add(FVector2D(Band.Ties[Source]));
                    Band.Ink.AddUninitialized();
                } else Vertex=Source;
                Sample.Inked=true;
                Band.Ink[Vertex]=(Ink*Sample.Stain).ToFColor(false);
            }
            Quad[2*dy+dx]=Vertex;
        }
        Band.I.Append({Quad[0],Quad[1],Quad[2],Quad[1],Quad[3],Quad[2]});
    }
    Grid.Empty();
    {
        auto& Layer=Band;
        // The underside has its own normals where shop light catches it.
        const int Cloth=Layer.P.Num(),IndexCount=Layer.I.Num();
        const int Base=Torn?Cloth:Cloth+RollerVertices;
        Layer.P.Reserve(Base*2);Layer.N.Reserve(Base*2);Layer.UV.Reserve(Base*2);
        Layer.Ties.Reserve(Base*2);Layer.Ink.Reserve(Base*2);
        // Keep the wrapped 38 mm rails present before the seams release.
        // Ties have zero wind weight here. The cloth takes the pressure.
        auto Roller=[&](int Side) {
            if(Torn) return;
            const V Axis=V::RightVector;
            const V Core=V::ForwardVector*(Side*(Piece.Size.X*.5-2.));
            const int Start=Layer.P.Num();
            const auto Place=[&](int EndSign,V Rim,V Direction,double Arc) {
                Layer.P.Add(Core+Axis*(EndSign*Width*.5)+Rim*RollerRadius);
                Layer.N.Add(Direction);
                Layer.Ties.Emplace(0.,0.);
                Layer.UV.Emplace(double(EndSign),Arc*.06);
                Layer.Ink.Add(FColor(78,74,60));
            };
            for(int j=0;j<RollerSides;++j) {
                const double Phi=2.*UE_DOUBLE_PI*j/RollerSides;
                const V Rim(FMath::Cos(Phi),0.,FMath::Sin(Phi));
                for(int EndSign:{-1,1}) Place(EndSign,Rim,Rim,double(j)/RollerSides);
                const int A=Start+2*j,B=Start+2*((j+1)%RollerSides),Cap=Start+2*RollerSides;
                Layer.I.Append({A,B,A+1,A+1,B,B+1,Cap,B,A,Cap+1,A+1,B+1});
            }
            for(int EndSign:{-1,1}) Place(EndSign,V::ZeroVector,Axis*EndSign,0.);
        };
        Roller(-1);
        for(int k=0;k<Cloth;k++) {
            Layer.P.Add(Layer.P[k]-Layer.N[k]*.27);
            Layer.N.Add(-Layer.N[k]);Layer.UV.Emplace(Layer.UV[k].X,Layer.UV[k].Y);
            const FVector2D Tie=Layer.Ties[k];
            const FColor Ink=Layer.Ink[k];
            Layer.Ties.Add(Tie);Layer.Ink.Add(Ink);
        }
        for(int k=0;k<IndexCount;k+=3)
            Layer.I.Append({Base+Layer.I[k+2],Base+Layer.I[k+1],Base+Layer.I[k]});
        Roller(1);
        // Sew the two faces together along the perimeter. The seam
        // uses the moving cloth vertices, including the scalloped hem.
        const auto Seam=[&](int A,int B) {
            Layer.I.Append({B,A,B+Base,A,A+Base,B+Base});
        };
        const auto Corner=[&](int Row,int Column,int k) {
            return Layer.I[ClothIndex(Row*Across+Column,k)];
        };
        for(int j=0;j<Across;++j) {
            Seam(Corner(0,j,0),Corner(0,j,1));
            Seam(Corner(End-1,j,3),Corner(End-1,j,2));
        }
        for(int r=0;r<End;++r) {
            Seam(Corner(r,0,2),Corner(r,0,0));
            Seam(Corner(r,Across-1,1),Corner(r,Across-1,3));
        }
        Sheet->CreateMeshSection(0,Layer.P,Layer.I,Layer.N,Layer.UV,Layer.Ties,{},{},Layer.Ink,{},false);
        Sheet->SetMaterial(0,Surface(TEXT("streetCanvas")));
        Sheet->SetBoundsScale(1.05f);
    }
    TArray<TArray<V>> Contact;
    for(int Rib=0;Rib<3;Rib++) {
        TArray<V> Patch;
        for(double U:{Rib/3.,(Rib+.5)/3.,(Rib+1.)/3.})
            for(double T:{0.,6.,12.}) {
                const V Sample=Point(U,T);
                if(Torn||T==6.) for(double D:{-1.6,1.3}) Patch.Add(Sample+Up*D);
                else {
                    Patch.Add(Sample-Up*(2.*RollerRadius));
                    Patch.Add(Sample+Up*.43);
                }
            }
        if(Torn) for(double U:{Rib/3.,(Rib+.5)/3.,(Rib+1.)/3.})
            for(double T:{8.,15.,20.,23.}) Patch.Add(Point(U,T));
        Contact.Add(MoveTemp(Patch));
    }
    if(!Torn) {
        TArray<V> Hem;
        for(double U:{0.,.5,1.}) for(double T:{14.,22.}) for(double D:{-1.6,1.6}) Hem.Add(Point(U,T)+Out*D);
        Contact.Add(MoveTemp(Hem));
    }
    Sheet->SetCollisionConvexMeshes(Contact);
    return Sheet;
}
