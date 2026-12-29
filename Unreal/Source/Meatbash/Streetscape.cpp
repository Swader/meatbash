#include "Simulation.h"
#include "Components/DecalComponent.h"

// Keep a continuous contact surface under the paving. Hairline expansion
// joints and chips should cast shadows without catching a runner's toes.
void FStreet::Sidewalk(V C,Batch* Grade)
{
    FRandomStream Wear(GetTypeHash(C));
    auto Pick=[&](double A,double B){return Wear.FRandRange(A,B);};
    auto Stone=[&](const FString& Finish,const FString& Type) {
        return Group(Finish,TEXT("/Game/Street/")+Type,false);
    };
    auto Lay=[](Batch* B,V P,V Size,Rot R,FRandomStream* GrainSeed=nullptr) {
        const FBox Bounds=B->GetStaticMesh()->GetBoundingBox();
        V Scale=Size/Bounds.GetSize();
        if(GrainSeed&&B->NumCustomDataFloats==0) B->SetNumCustomDataFloats(3);
        const int Slot=B->AddInstance(FTransform(R,P-R.RotateVector(Bounds.GetCenter()*Scale),Scale),true);
        if(GrainSeed) {
            // StreetDetail projects the top of each flag along local X,Y.
            // Keep its narrower or wider joint spacing out of the scan.
            const float StoneUV[]={float(Scale.X/Scale.Y-1.),GrainSeed->FRand(),GrainSeed->FRand()};
            verify(B->SetCustomData(Slot,StoneUV,false));
        }
    };
    DrainCovers=Stone(TEXT("castIron"),TEXT("CatchBasin"));
    Manholes=Stone(TEXT("sewerIron"),TEXT("StormCover"));
    auto* Pit=Group(TEXT("drainBed"),TEXT("Cube"),false);
    auto* Channel=Group(TEXT("gutter"),TEXT("Cube"),false);
    // Loss of asphalt also removes the iron and silt immediately above it.
    for(auto* Detail:{DrainCovers,Pit,Channel,Manholes}) Markings.AddUnique(Detail);
    const V District=V(FMath::RoundToDouble(C.X/(FInvasion::Spacing*CityBlockCm))*FInvasion::Spacing*CityBlockCm,0,0);
    const bool Close=V::Dist2D(C,District)<6000.;
    auto* Silt=Close?Asset<UMaterialInterface>(TEXT("/Game/Street/Runoff")):nullptr;
    for(int Side=0;Side<4;Side++) {
        const Rot R(0,90*Side,0);
        auto Local=[&](double X,double Y,double Z){return C+R.RotateVector(V(X,Y,Z));};
        auto Stain=[&](V At,double Length,double Width,double Yaw) {
            if(!Silt) return;
            auto* Dirt=NewObject<UDecalComponent>(Pawn);
            Dirt->SetDecalMaterial(Silt);
            Dirt->DecalSize=V(At.Z>5.?4.5:2.4,Width*.5,Length*.5);
            Dirt->SetWorldLocationAndRotation(At,Rot(-90,R.Yaw+Yaw,0));
            Dirt->SetFadeScreenSize(.009f);
            Dirt->RegisterComponent();
        };
        // Small loose litter shares the road's damage mask. Use the
        // actual low point of each curled mesh so it meets the pavement.
        auto Sweepings=[&](Batch* Pool,V Foot,Rot Orient,double Size) {
            FBox Bounds=Pool->GetStaticMesh()->GetBoundingBox();
            const V Anchor(Bounds.GetCenter().X,Bounds.GetCenter().Y,Bounds.Min.Z);
            Pool->AddInstance(FTransform(Orient,Foot-Orient.RotateVector(Anchor*Size),V(Size)),true);
            Pool->SetCullDistances(2950,4900);
            Markings.AddUnique(Pool);
        };
        auto Drift=[&](double X,double Y,double Z,double Load) {
            if(!Close) return;
            auto* Grit=Stone(TEXT("ph_aggregate"),TEXT("Grit"));
            Sweepings(Grit,Local(X,Y,Z),Rot(0,R.Yaw+Pick(-6,6),0),Pick(.53,1.08));
            const FString MeshId=FString::Printf(TEXT("LeafDrift%d"),Wear.RandRange(0,2));
            const auto Shade=Wear.FRand()<.53?TEXT("leafRot"):TEXT("leafCopper");
            Sweepings(Stone(Shade,MeshId),Local(X+Pick(-17,17),Y+3.,Z+.26),
                Rot(0,R.Yaw+Pick(-9,9),0),Load*Pick(.61,1.17));
            if(Wear.FRand()<Load*.31)
                Sweepings(Stone(TEXT("receipt"),TEXT("Receipt")),Local(X+Pick(-43,43),Y+5.,Z+.69),
                    Rot(0,R.Yaw+Pick(-58,58),0),Pick(.51,1.06));
        };
        if(Close) {
            // At a junction the tyres polish two paths. The old stop
            // line, the space between lanes and the centre of each car
            // collect loose grit, paper and oil. Keep the pavement
            // dressing sequence independent of traffic wear.
            FRandomStream TrafficWear(GetTypeHash(C)^(0x694e71+Side*263));
            auto Offset=[&](double A,double B){return TrafficWear.FRandRange(A,B);};
            const double Corner=CityBlockCm*.5;
            const double Stop=Corner-Offset(512.,664.);
            for(double Track:{71.,228.,398.}) {
                const double Y=Corner-Track+Offset(-17.,17.);
                const double Yaw=Offset(-3.,3.);
                Stain(Local(Stop,Y,1.),Offset(264.,511.),Offset(23.,56.),Yaw);
                Stain(Local(Stop-Offset(82.,136.),Y+6.,1.),Offset(97.,246.),Offset(29.,53.),Yaw);
            }
            const double Centre=Corner-Offset(9.,37.);
            Stain(Local(Stop,Centre,1.),341.,86.,Offset(-11.,11.));
            Stain(Local(Stop+138.,Centre-24.,1.),125.,103.,Offset(-67.,67.));
            auto* Grit=Stone(TEXT("ph_aggregate"),TEXT("Grit"));
            for(int j=0;j<7;j++) {
                const double X=Stop+Offset(-134.,183.);
                const double Y=Centre+Offset(-42.,19.);
                Sweepings(Grit,Local(X,Y,-.29),Rot(0,R.Yaw+Offset(-27.,27.),0),Offset(.41,.96));
                if(j%3==0) {
                    const bool Paper=j==3&&TrafficWear.FRand()>.47;
                    Sweepings(Stone(Paper?TEXT("receipt"):TEXT("leafRot"),
                        Paper?TEXT("Receipt"):FString::Printf(TEXT("LeafDrift%d"),j/3)),
                        Local(X+21.,Y+Offset(-28.,15.),.09),Rot(0,R.Yaw+Offset(-87.,87.),0),
                        Offset(.34,.74));
                }
            }
        }
        // From the doorway to the raised kerb the sidewalk follows a
        // continuous crossfall. Give Chaos the same incline as the slabs.
        const Rot Slope(0,R.Yaw,-1.47);
        // Match the slab crown at 1856 cm and continue to the lip of
        // the 26 cm kerbstone. The old ramp stopped 4 cm inside it.
        // The underside of a 10 cm ramp left 5 cm of air above
        // the asphalt at the raised lip. Seat its base below the road.
        // Extruding along the local normal preserves the entire tread.
        const V Tread=Local(0,1870.,7.68)+Slope.RotateVector(Up*5.);
        constexpr double Thickness=18.;
        Place(Grade,Tread-Slope.RotateVector(Up*(Thickness*.5)),
            V(Side%2?3542.:3938.,198.,Thickness),Slope);
        // Alternate the corner lap. In FBX the chipped +Y lip arrives
        // mirrored, so rotate each kerb with its damaged face into traffic.
        const double Step=(Side%2?3882.:3930.)/26.;
        for(int i=0;i<26;i++) {
            const double X=(i-12.5)*Step;
            const double Top=Pick(15.3,17.1);
            auto* Edge=Stone(TEXT("kerbFace"),FString::Printf(TEXT("Kerb%d"),Wear.RandRange(0,4)));
            Lay(Edge,Local(X,1955.8+Pick(-.27,.64),Top*.5-.4),V(Step-Pick(.4,1.22),26.1,Top+.8),Rot(0,R.Yaw+180.,0));
        }
        if(Close&&(Side==1||Side==2)) {
            FRandomStream Utility(GetTypeHash(C)^(267+Side));
            const double X=Utility.FRandRange(-503,613),Y=Utility.FRandRange(2380.,2490.);
            const Rot Angle(0,R.Yaw+Utility.FRandRange(-179,179),0);
            Manholes->AddInstance(FTransform(Angle,Local(X,Y,.05)),true);
            Stain(Local(X,Y,1.),133.,106.,25.);
        }
        const int Slabs=Side%2?24:26;
        const double Pitch=(Side%2?3540.:3884.)/Slabs;
        // Infills and repairs shift the joints. Share each edge with the
        // next flagstone. Keep the two end faces fixed at the returns.
        FRandomStream Joints(GetTypeHash(C)^((Side+1)*137));
        FRandomStream GrainSeed(GetTypeHash(C)^((Side+1)*1279));
        double Left=-Slabs*.5*Pitch;
        for(int k=0;k<Slabs;k++) {
            const bool Hatch=Close&&k==Slabs/2+2;
            const bool BesideHatch=Close&&k==Slabs/2+1;
            const double Joint=k==Slabs-1?0.:Hatch?27.:BesideHatch?-27.:
                Joints.FRandRange(-24.,24.);
            const double End=(k+1.-Slabs*.5)*Pitch+Joint;
            const double X=(Left+End)*.5;
            const double Top=Pick(12.04,12.61);
            const int Profile=Wear.RandRange(0,7)%5;
            auto* Slab=Stone(Wear.FRand()<.19f?TEXT("paverPatch"):TEXT("paver"),FString::Printf(TEXT("Paving%d"),Profile));
            const Rot Tilt=(Slope.Quaternion()*Rot(0,180*Wear.RandRange(0,1),0).Quaternion()).Rotator();
            Lay(Slab,Local(X,1856.,Top-6.2),V(End-Left-Pick(.73,1.62),171.62,12.4),Tilt,&GrainSeed);
            if(k%2==0) Stain(Local(X+Pick(-52,52),Pick(1806,1932),12.5),Pick(76,272),Pick(69,169),Pick(-36,36));
            if(Hatch) {
                // Inset the steel flange on the same crossfall as its host
                // stone. Only the handles project above the tread.
                auto* Doors=Stone(TEXT("vaultSteel"),TEXT("CellarHatch"));
                Lay(Doors,Local(X,1843.,Top-.19),V(175.2,115.2,4.52),Slope);
                Stain(Local(X,1898.,14.),213.,91.,-3.);
            } else if(Close&&(k==Slabs/2-3||k==Slabs/2+7)) {
                const double Y=Joints.FRandRange(1865.,1912.);
                const double Mid=X+Joints.FRandRange(-24.,24.);
                auto* Service=Stone(TEXT("castIron"),TEXT("ServiceLid"));
                const Rot Spin=(Slope.Quaternion()*Rot(0,Joints.FRandRange(0.,90.),0).Quaternion()).Rotator();
                Lay(Service,Local(Mid,Y,Top+(Y-1856.)*.0256+.14),V(34.8,34.8,2.7),Spin);
                Stain(Local(Mid,Y,14.),67.,55.,27.);
            }
            Left=End;
        }
        // Cut the channel at each iron seat. Water runs into the grate
        // through open slots, with a larger stain on the upstream side.
        const double Run=3928./26.;
        for(int i=0;i<26;i++) {
            double X=(i-12.5)*Run;
            // The hydrants sit 10.2 m from the intersection. Seat
            // each inlet in the channel directly below its outlet.
            const bool Basin=i==2||i==23;
            auto Trough=[&](double Mid,double Span) {
                Place(Channel,Local(Mid,1989.9,-.08),V(Span-.3,42.,1.23),Rot(0,R.Yaw,1.05));
            };
            if(Basin) {
                const double End=(Run-81.4)*.5;
                for(int s:{-1,1}) Trough(X+s*(40.7+End*.5),End);
                Place(Pit,Local(X,1989.9,-.07),V(82,42,.54),R);
                Lay(DrainCovers,Local(X,1989.9,-.47),V(81.2,42.,2.3),Rot(0,R.Yaw,.67));
                Stain(Local(X-61,1989,1),293,82,2);
                Stain(Local(X+32,1933,14),216,129,-16);
                Drift(X-62,1979,.79,1.2);
                Drift(X+45,1981,.88,.94);
            } else {
                Trough(X,Run);
                if(Wear.FRand()<.42) Drift(X+Pick(-59,59),1978,.88,.84);
            }
            if(Close&&Wear.FRand()<.18) {
                const double Y=Pick(1789,1929);
                const bool Paper=Wear.FRand()<.53;
                Sweepings(Stone(Paper?TEXT("receipt"):TEXT("leafRot"),Paper?TEXT("Receipt"):TEXT("LeafDrift0")),
                    Local(X,Y,12.41+(Y-1856.)*.0256),Rot(0,R.Yaw+Pick(-16,16),-1.47),Pick(.49,.89));
            }
            if(i%2==0) Stain(Local(X,1981,1),Pick(289,561),Pick(64,147),Pick(-5,5));
        }
    }
}

// Both sides of a low point feed the same inlet. The crossfall drops
// toward the road edge, so the stream narrows there as the street dries.
void FStreet::Drainage(V Viewer,float Dt)
{
    const double Flow=FMath::SmoothStep(.33,1.,double(Wet))*(.36+.64*RainIntensity());
    const double InletSpeed=Tune.DrainSpeed*FMath::Sqrt(Flow);
    // Even outside the draw radius only the current step travels at this speed.
    DrainDistance+=Dt*InletSpeed;
    TArray<int32> Seats;
    if(Flow>.008&&DrainCovers)
        Seats=DrainCovers->GetInstancesOverlappingSphere(Viewer,2030.,true);
    if(Seats.IsEmpty()) {
        if(Streamlets) Streamlets->SetVisibility(false);
        return;
    }
    if(!Streamlets) {
        Streamlets=Component<Skin>();
        Streamlets->SetCastShadow(false);
        Streamlets->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        auto* Film=Mat::Create(Asset<UMaterialInterface>(TEXT("/Game/Street/SheetWater")),Pawn);
        Film->SetScalarParameterValue(TEXT("EdgeDepth"),.39f);
        Film->SetScalarParameterValue(TEXT("Bubble"),1.88f);
        Film->SetScalarParameterValue(TEXT("Capillary"),.12f);
        Film->SetScalarParameterValue(TEXT("Opacity"),.54f);
        Film->SetVectorParameterValue(TEXT("Waves"),FLinearColor(.29f,.29f,1.f));
        Film->SetVectorParameterValue(TEXT("Foam"),FLinearColor(.55f,.52f,.45f));
        Film->SetVectorParameterValue(TEXT("Sky"),FLinearColor(.27f,.274f,.26f));
        Film->SetVectorParameterValue(TEXT("Absorption"),FLinearColor(.037f,.031f,.024f));
        Streamlets->SetMaterial(0,Film);
    }
    const FBox Bounds=DrainCovers->GetStaticMesh()->GetBoundingBox();
    TArray<V> P,N;
    TArray<FColor> Colors;
    TArray<FVector2D> UV;
    TArray<int32> Faces;
    constexpr int Steps=60,Across=7;
    // In the straight channel the old spacing holds. Stretch it through
    // the intake so each crest crosses a section in length / local speed.
    auto Station=[](int i){return i<=5?32.+i*2.:42.+(i-5)*6.;};
    auto IntakeAt=[](double X){return 1.-FMath::SmoothStep(41.,93.,X);};
    auto Rate=[](double Intake){return .56+.44*Intake;};
    double Phase[Steps+1];
    Phase[Steps]=Station(Steps)+Rate(0.)*DrainDistance;
    for(int i=Steps;i>0;--i) {
        const double A=Station(i-1),B=Station(i);
        Phase[i-1]=Phase[i]-(B-A)*Rate(0.)/Rate(IntakeAt((A+B)*.5));
    }
    for(int Slot:Seats) {
        FTransform Transform;
        if(!DrainCovers->GetInstanceTransform(Slot,Transform,true)||Transform.GetScale3D().IsNearlyZero()) continue;
        const V C=Transform.TransformPosition(Bounds.GetCenter());
        const V Lane=Transform.GetUnitAxis(EAxis::X),Outside=Up^Lane;
        const double Visibility=1.-FMath::SmoothStep(1330.,1980.,V::Dist(C,Viewer));
        const double Seed=C.X*.073+C.Y*.052;
        for(int Sign:{-1,1}) {
            const V Along=Lane*Sign;
            for(int i=0;i<=Steps;i++) {
                // Short spacing at the lip lets the falling sheet disappear
                // between the first iron bars instead of crossing the drain.
                const double X=Station(i);
                const double Intake=IntakeAt(X);
                const double Fringe=FMath::SmoothStep(32.,40.,X)*(1.-FMath::SmoothStep(229.,369.,X));
                const double Speed=InletSpeed*Rate(Intake);
                const double Travel=Phase[i];
                const double Crest=FMath::Sin(Travel*.117+Seed)+.51*FMath::Cos(Travel*.231+Seed);
                const double Eddy=FMath::Sin(Seed+Sign*X*.036);
                const double Lip=Sign<0?62.:45.;
                const double Obstruction=FMath::Exp(-FMath::Square((X-Lip)/21.));
                const double Ripple=FMath::Sin(Travel*.38+Seed)*Obstruction;
                const double Width=7.+Flow*(17.+5.*Eddy+4.*Crest+7.*Intake);
                // Let the moving bank recede with the stream. Full-flow
                // excursions can cross the opposite edge beside the litter.
                const double Bank=FMath::Min(20.8,14.+Flow*(FMath::Sin(X*.13+Seed)*3.+Eddy*4.+Crest*1.6));
                for(int j=0;j<Across;j++) {
                    const double U=double(j)/(Across-1);
                    const double Core=4.*U*(1.-U);
                    const double Y=Bank-(Width+Bank-14.-7.*Obstruction)*U;
                    const double Foam=FMath::Clamp(.07+.42*Intake+.31*FMath::Max(0.,Crest+.41*Eddy)+.49*Ripple,0.,1.);
                    const double H=.575-.0183*Y+Flow*(.63+.25*Crest+.61*Intake+.22*Ripple)*Core-1.6*(1.-FMath::SmoothStep(32.,40.,X));
                    const V At=C+Along*X+Outside*Y+Up*(H-C.Z);
                    const V Current=-Along*(Speed*(.59+.41*Core))+Outside*(Eddy*6.+Obstruction*Speed*U*.42);
                    P.Add(At);
                    UV.Emplace(At.X*.0026,At.Y*.0026);
                    N.Add((Up+Outside*(.0183+.071*Ripple)-Along*(.061*Crest+.18*Ripple+.53*(X<40))).GetSafeNormal());
                    Colors.Emplace(FMath::RoundToInt(255.*Foam),FMath::RoundToInt(128.+.127*Current.X),
                        FMath::RoundToInt(128.+.127*Current.Y),FMath::RoundToInt(251.*Core*Visibility*Fringe*FMath::Sqrt(Flow)));
                    if(i&&j) {
                        int k=P.Num()-1;
                        // Along reverses at the inlet. Across does not.
                        if(Sign<0) Faces.Append({k-Across-1,k-Across,k,k-Across-1,k,k-1});
                        else Faces.Append({k-Across-1,k,k-Across,k-Across-1,k-1,k});
                    }
                }
            }
        }
    }
    Streamlets->SetVisibility(!P.IsEmpty());
    if(P.IsEmpty()) return;
    if(!Streamlets->GetNumSections()||Streamlets->GetProcMeshSection(0)->ProcVertexBuffer.Num()!=P.Num())
        Streamlets->CreateMeshSection(0,P,Faces,N,UV,Colors,{},false);
    else Streamlets->UpdateMeshSection(0,P,N,UV,Colors,{});
}
