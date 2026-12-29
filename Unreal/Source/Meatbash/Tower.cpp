#include "Simulation.h"
#include "TowerMembers.h"

// The staves, hoops, cap and stand share one rigid frame. Use separate
// contact hulls below the barrel so the structure can pivot on a single foot.
Skin* FStreet::WaterTower(const FPart& Piece)
{
    Skin* Body=Component<Skin>();
    Body->bUseComplexAsSimpleCollision=false;
    Body->SetWorldLocationAndRotation(Piece.Center,Piece.Angle);
    TArray<TArray<V>> Hulls;
    TArray<V> P,N;
    TArray<int32> Faces;
    TArray<FVector2D> UV;
    FProcMeshSection FrameBounds;
    VisitTowerMembers([&](ETowerMember Type,V Point,V Size,Rot R) {
        const bool Round=Type!=ETowerMember::Support;
        const bool Barrel=Type==ETowerMember::Barrel;
        if(!Barrel) {
            auto* Part=Shape(Round?TEXT("Cylinder"):TEXT("Cube"),TEXT("iron"),
                Piece.Center+Piece.Angle.RotateVector(Point),Size,
                (Piece.Angle.Quaternion()*R.Quaternion()).Rotator());
            Part->AttachToComponent(Body,FAttachmentTransformRules::KeepWorldTransform);
        }
        // Both StreetCylinder and the attached cylinder have 32 sides.
        // Keep all of them. The 16-sided inscribed barrel lost 3.35 cm.
        const int Corners=Round?32:4;
        const FQuat Turn=R.Quaternion();
        auto& Hull=Hulls.AddDefaulted_GetRef();
        for(int i=0;i<Corners+int(Barrel);i++) {
            const double A=2.*UE_DOUBLE_PI*i/Corners;
            const double X=Round?FMath::Cos(A):(i&1?1.:-1.);
            const double Y=Round?FMath::Sin(A):(i&2?1.:-1.);
            for(double End:{-1.,1.}) {
                const V Vertex=Point+Turn.RotateVector(V(X,Y,End)*Size*.5);
                if(i<Corners) {
                    Hull.Add(Vertex);
                    FrameBounds.SectionLocalBox+=Vertex;
                }
                if(Barrel) {
                    P.Add(Vertex);
                    N.Emplace(X,Y,0.);
                    UV.Emplace(3.*i/Corners,End<0.?1.:0.);
                }
            }
            if(Barrel&&i) {
                const int k=i*2;
                Faces.Append({k-2,k-1,k,k,k-1,k+1});
                if(i>1) Faces.Append({0,k-2,k,1,k+1,k-1});
            }
        }
    });
    Body->CreateMeshSection(0,P,Faces,N,UV,{},{},false);
    Body->SetMaterial(0,Surface(TEXT("log")));
    Body->SetProcMeshSection(1,FrameBounds);
    Body->SetCollisionConvexMeshes(Hulls);
    return Body;
}

// Only the first high-energy contact splits the assembly. The independent
// staves inherit point velocities from the rotating body at the instant of impact.
void FStreet::BurstTower(UPrimitiveComponent* Body,V Contact)
{
    auto Piece=Parts[Body];
    Piece.Kind=FPart::Loose;
    const V Pivot=Body->GetComponentLocation();
    const FQuat Rotation=Body->GetComponentQuat();
    const V Speed=Body->GetPhysicsLinearVelocity();
    const V Spin=Body->GetPhysicsAngularVelocityInRadians();
    Remove(Body);
    auto Drop=[&](const TCHAR* Finish,V Point,V Size,Rot Angle) {
        Piece.Finish=Finish;
        Piece.Size=Size;
        const V Offset=Rotation.RotateVector(Point);
        Piece.Center=Pivot+Offset;
        Piece.Angle=(Rotation*Angle.Quaternion()).Rotator();
        Add(Piece,Speed+(Spin^Offset),Spin);
    };
    for(int u:{-1,1}) for(int v:{-1,1})
        Drop(TEXT("iron"),V(u*104,v*104,-204),V(19,19,198),Rot::ZeroRotator);
    for(int i=0;i<16;i++) {
        Rot Facing(0,22.5*i,0);
        Drop(TEXT("barkPlank"),Facing.Vector()*169+Up*65,V(11,64,340),Facing);
    }
    Drop(TEXT("tankLid"),Up*247,V(311,311,18),Rot::ZeroRotator);
    Sound(TEXT("buckle1"),Contact,.79f);
    // Route the released water through any active local simulation. The
    // rupture is a single pulse with no pressurised jet.
    constexpr double Water=11.8e6;
    FFlood* Flow=Bursts.FindByPredicate([&](const FFlood& Flood) {
        int i=Flood.CellAt(Contact);
        return i>=0&&FMath::Abs(i%FFlood::N-FFlood::N/2)<30&&FMath::Abs(i/FFlood::N-FFlood::N/2)<30;
    });
    if(!Flow) {
        Flow=&Bursts.AddDefaulted_GetRef();
        Flow->Open(*this,Contact,0);
    }
    Flow->Spill(Contact,Speed,Water);
    UE_LOG(LogTemp,Display,TEXT("Roof tank ruptured at %s. Released %.1f cubic metres"),*Contact.ToCompactString(),Water*1.e-6);
}
