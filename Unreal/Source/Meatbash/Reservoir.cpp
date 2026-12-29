#include "Simulation.h"

V FStreet::Waterworks()
{
    return V(-FInvasion::Spacing*CityBlockCm-2680,0,0);
}

void FStreet::Dock()
{
    FPart Vessel;
    Vessel.Kind=FPart::Prop;
    Vessel.Finish=TEXT("cistern");
    Vessel.Size=V(1080,1080,1120);
    Vessel.Center=Waterworks()+Up*560;
    Add(Vessel);
    // A timber yard lies downstream. Logs and sheet metal have different
    // mass, displacement and contact area even at the same water depth.
    for(int i=0;i<13;i++) {
        FPart Cargo;
        Cargo.Kind=FPart::Loose;
        Cargo.Size=i%4?V(53,53,282+31*(i%3)):V(134,191,19);
        Cargo.Finish=i%4?TEXT("log"):TEXT("oxidized");
        Cargo.Angle=i%4?Rot(90,30*i,0):Rot(0,17*i,0);
        Cargo.Center=Waterworks()+V(1150+(i/2)*365,(i%2?1:-1)*(224+(i%3)*53),i%4?29:11);
        Add(Cargo);
    }
}

void FStreet::FitTank(UPrimitiveComponent* Tank,const FPart& Piece)
{
    auto Detail=[&](const TCHAR* Finish,V At,V Size,Rot R=Rot::ZeroRotator){
        auto* M=Shape(TEXT("Cylinder"),Finish,Piece.Center+At,Size,R);
        M->AttachToComponent(Tank,FAttachmentTransformRules::KeepWorldTransform);
    };
    for(int j=-4;j<=4;j++) Detail(TEXT("iron"),Up*(133*j),V(1094,1094,j==4?24:11));
    for(int j:{-1,1}) Detail(TEXT("oxblood"),Up*(191*j),V(1085,1085,77));
    Detail(TEXT("oxidized"),Up*570,V(1121,1121,19));
    Detail(TEXT("iron"),Up*601,V(310,310,55));
    for(int i=0;i<12;i++){
        V E=Rot(0,30*i,0).Vector();
        Detail(TEXT("iron"),E*540,V(14,14,1114));
        Detail(TEXT("iron"),E*522+Up*634,V(7,7,111));
        V F=Rot(0,30*i+30,0).Vector();
        Detail(TEXT("iron"),(E+F)*261+Up*690,V(7,7,276),FRotationMatrix::MakeFromZ(F-E).Rotator());
    }
}

// The outside radius, ribs and paint lines use the same height datum
// on every piece. Record that datum alongside its UVs so it survives a
// second tear, rotation, carried cover and checkpoint reconstruction.
Skin* FStreet::VesselSkin(const FPart& Piece)
{
    Skin* Body=NewObject<Skin>(Pawn);
    Body->SetMobility(EComponentMobility::Movable);
    Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Body->bUseComplexAsSimpleCollision=false;
    Body->SetWorldLocationAndRotation(Piece.Center,Piece.Angle);
    const double Z0=Piece.UV.A,Z1=Z0+Piece.Size.Z;
    constexpr double Radius=533.;
    const double Half=PI/20.*Piece.Size.Y/170.;
    struct FStrip {
        TArray<V> P,N;
        TArray<FVector2D> ST;
        TArray<int32> Faces;
        void Triangles(V A,V B,V C,V D,V Normal) {
            const int At=P.Num();
            P.Append({A,B,C,D});
            for(int j=0;j<4;j++) N.Add(Normal);
            const double Width=V::Distance(A,B)/327.,Length=V::Distance(A,D)/481.;
            ST.Append({{0,0},{Width,0},{Width,Length},{0,Length}});
            if((((C-A)^(B-A))|Normal)>0) Faces.Append({At,At+1,At+2,At,At+2,At+3});
            else Faces.Append({At,At+2,At+1,At,At+3,At+2});
        }
    };
    FStrip Plating,Paint,Steel;
    auto Radial=[](double Angle){return V(FMath::Cos(Angle),FMath::Sin(Angle),0);};
    auto Point=[&](double A,double Z,double R){return Radial(A)*R-V::ForwardVector*Radius+Up*(Z-(Z1+Z0)*.5);};
    TArray<V> Hull;
    constexpr int Steps=7;
    // Banding follows the arc. Narrow raised rings remain with the shell.
    for(int k=0;k<Steps;k++) {
        const double A=Half*(2.*k/Steps-1),B=Half*(2.*(k+1)/Steps-1);
        const V Normal=Radial(.5*(A+B));
        auto Wrap=[&](FStrip& Strip,double Low,double High,double R,bool Inside=false) {
            double L=FMath::Max(Z0,Low),H=FMath::Min(Z1,High);
            if(H<=L) return;
            Strip.Triangles(Point(A,L,R),Point(B,L,R),Point(B,H,R),Point(A,H,R),Inside?-Normal:Normal);
        };
        Wrap(Plating,Z0,Z1,540);
        Wrap(Steel,Z0,Z1,TankBoreRadius,true);
        for(double Level:{369.,751.}) Wrap(Paint,Level-38.5,Level+38.5,542.5);
        for(int j=-4;j<=4;j++) Wrap(Steel,560+133*j-5.5,560+133*j+5.5,547.);
        for(double Z:{Z0,Z1}) {
            Steel.Triangles(Point(A,Z,TankBoreRadius),Point(B,Z,TankBoreRadius),Point(B,Z,540),Point(A,Z,540),Z==Z0?-Up:Up);
            Hull.Add(Point(A,Z,540));
            if(k==Steps-1) Hull.Add(Point(B,Z,540));
        }
    }
    for(double A:{-Half,Half}) {
        Steel.Triangles(Point(A,Z0,TankBoreRadius),Point(A,Z0,540),Point(A,Z1,540),Point(A,Z1,TankBoreRadius),
            (Up^Radial(A))*FMath::Sign(A));
        for(double Z:{Z0,Z1}) Hull.Add(Point(A,Z,TankBoreRadius));
    }
    auto Publish=[&](FStrip& Layer,const TCHAR* Name) {
        if(Layer.P.IsEmpty()) return;
        const int Section=Body->GetNumSections();
        Body->CreateMeshSection(Section,Layer.P,Layer.Faces,Layer.N,Layer.ST,{},{},false);
        Body->SetMaterial(Section,Surface(Name));
    };
    Publish(Plating,TEXT("cisternPlate"));
    Publish(Steel,TEXT("iron"));
    Publish(Paint,TEXT("oxblood"));
    Body->AddCollisionConvexMesh(MoveTemp(Hull));
    Body->RegisterComponent();
    return Body;
}

void FStreet::Rupture(UPrimitiveComponent* Tank,V Where)
{
    const FPart Vessel=Parts[Tank];
    const V Root=Vessel.Center-Up*560;
    Remove(Tank);
    V Strike=Dir(Where-Root);
    if(Strike.IsNearlyZero()) Strike=V::ForwardVector;
    const V Tangent=Up^Strike;
    constexpr float StoredVolume=924.e6f;
    // The inside of the curved steel is at 526 cm. Use the actual
    // fill before the column is averaged onto the street grid.
    const double Fill=TankHead(StoredVolume);
    const double HitZ=Where.Z-Root.Z;
    auto Coupling=[&](double Z) {return 1./(1.+FMath::Square((Z-HitZ)/533.));};
    for(int i=0;i<20;i++) {
        FPart Shell;
        Shell.Finish=TEXT("cisternPlate");
        Shell.Angle=Rot(0,Strike.Rotation().Yaw+i*18,0);
        V Axis=Shell.Angle.Vector();
        double Head=Axis|Strike;
        Shell.Size=V(11,170,1110);
        Shell.Center=Vessel.Center+Axis*533;
        Shell.UV.A=5.f;
        if(Head<.47) {
            Shell.Kind=FPart::Prop;
            Add(Shell);
            continue;
        }
        // Unzip the front seam and peel its courses sideways. The back
        // plates still hold a head of water until they too are struck.
        Shell.Kind=FPart::Loose;
        int Sections=3+(i%2);
        double Side=(Axis|Tangent)<0?-1.:1.;
        Shell.Size.Z=1104./Sections;
        for(int k=0;k<Sections;k++) {
            const double Height=Shell.Size.Z,Bottom=8.+Height*k;
            Shell.UV.A=Bottom;
            Shell.Center=Root+Axis*533+Up*(Bottom+.5*Height);
            // Adjacent lips start with the same seam velocity. The
            // strike peels steel most strongly at the height of contact.
            // A torn hoop unloads in proportion to p*r. Radius and
            // steel stock are constant, so the existing foot speed
            // falls with pressure to zero at the waterline. The direct
            // strike still drives the dry steel outward and upward.
            auto EdgeSpeed=[&](double Z) {
                const double Tension=FMath::Max(0.,Fill-Z)/Fill;
                return (Axis*61.+Tangent*(Side*536.*Tension)+Up*117.)*(Head*Coupling(Z));
            };
            const V Lower=EdgeSpeed(Bottom),Upper=EdgeSpeed(Bottom+Height);
            const V SeamSpeed=.5*(Lower+Upper);
            const V Twist=(Up^(Upper-Lower))/Height;
            // Integrate p = rho g (depth - z) and its first moment about
            // this course's centre over the wet part only. Approximate
            // the initial unloading pulse as 1.4 ms. Water density is
            // kg/cm^3. The lower edge must rotate out first.
            const double Depth=FMath::Max(0.,Fill-Bottom);
            const double WettedHeight=FMath::Min(Depth,Height);
            const double Thrust=WettedHeight*(Depth-.5*WettedHeight);
            const double Moment=WettedHeight*WettedHeight*(.5*Depth-WettedHeight/3.)-.5*Height*Thrust;
            const double Pulse=.001*.0014*Tune.Gravity*Shell.Size.Y/Shell.Kilograms();
            Add(Shell,SeamSpeed+Axis*(Pulse*Thrust),
                Twist+(Up^Axis)*(12.*Pulse*Moment/(Height*Height)));
        }
        Eject(Root+Axis*534+Up*66,Axis*467,9);
    }
    // The split lid falls as radial plates, clear of the breach.
    for(int i=0;i<12;i++) {
        V Axis=Rot(0,Strike.Rotation().Yaw+i*30.,0).Vector();
        FPart Petal;
        Petal.Finish=TEXT("oxidized");
        Petal.Kind=FPart::Loose;
        Petal.Center=Root+Axis*277+Up*1132;
        Petal.Angle=FRotationMatrix::MakeFromXZ(Up,Axis).Rotator();
        Petal.Size=V(12,261,535);
        Petal.Outline={{.485,0},{.515,0},{1,1},{0,1}};
        Add(Petal,-Strike*246+Axis*132+Up*117,Scatter.VRand()*1.7);
    }
    Sound(TEXT("crash1"),Root);
    // The full cylinder holds just over 1000 cubic metres. The initial
    // column becomes a free surface as soon as the shell breaks.
    Bursts.AddDefaulted_GetRef().Open(*this,Root,StoredVolume);
}
