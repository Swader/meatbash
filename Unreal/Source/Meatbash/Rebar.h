#pragma once
#include "CoreMinimal.h"

// One continuous hook from the embedded ring to the torn end. The
// three exposed segments rotate about the same buried anchor. Contact
// uses the centre lines of the rings that generate the visible mesh.
struct FExposedBar {
    static constexpr int Rings=4,Sides=5;
    static constexpr double Radius=1.73;
    FVector Rest[Rings];
    FQuat Bend=FQuat::Identity;
    FQuat PriorBend=FQuat::Identity;
    int BendFrame=INDEX_NONE;

    FVector At(int Ring) const {return Rest[0]+Bend.RotateVector(Rest[Ring]-Rest[0]);}

    FVector Nearest(FVector Centre) const {
        FVector Point=At(0),A=Point;
        for(int i=1;i<Rings;i++) {
            const FVector B=At(i);
            const FVector Q=FMath::ClosestPointOnSegment(Centre,A,B);
            if(FVector::DistSquared(Centre,Q)<FVector::DistSquared(Centre,Point)) Point=Q;
            A=B;
        }
        return Point;
    }

    // The soft mantle dimples around the exposed steel. Once it bottoms
    // out against the core, swing the hook away. Solve the cosine rule
    // at the closest point, which may migrate along the shaft as it bends.
    double Flex(FVector Centre,double Core) {
        const FVector Line=Centre-Rest[0];
        const double D=Line.Size();
        if(D<.01) return 0.;
        const double Clearance=FMath::Min(D,Core+Radius);
        double Rotation=0.;
        for(int Pass=0;Pass<5;Pass++) {
            const FVector Lever=Nearest(Centre)-Rest[0];
            const double Span=Lever.Size();
            if(Span<.02||(Lever-Line).SizeSquared()>=FMath::Square(Clearance-.015)) break;
            const double Cosine=(D*D+Span*Span-Clearance*Clearance)/(2.*D*Span);
            const double Angle=FMath::Acos(FMath::Clamp(Cosine,-1.,1.))-
                FMath::Acos(FMath::Clamp((Lever|Line)/(D*Span),-1.,1.));
            if(Angle<=0.) break;
            FVector Axis=(Line^Lever).GetSafeNormal();
            if(Axis.IsZero()) {
                FVector Other;
                Line.GetSafeNormal().FindBestAxisVectors(Axis,Other);
            }
            Bend=(FQuat(Axis,Angle)*Bend).GetNormalized();
            Rotation+=Angle;
        }
        return Rotation;
    }
};

struct FSlabSteel {
    int Section=INDEX_NONE;
    TArray<FExposedBar> Bars;
    TArray<FVector> Offsets,Normals;
    bool Deflected=false;
};
