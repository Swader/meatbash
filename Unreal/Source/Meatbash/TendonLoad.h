#pragma once
#include "Simulation.h"
#include "PhysicsEngine/BodyInstance.h"

// Sum the line directions before squaring. Two bends on one body
// can cancel in translation and still exert a turning moment.
struct FTendonLoad {
    UPrimitiveComponent* Body;
    V Force=V::ZeroVector,Torque=V::ZeroVector;
    double Threshold=0.;
    int Points=0;
    explicit FTendonLoad(UPrimitiveComponent* Receiver):Body(Receiver) {}

    void Add(V Point,V Turn) {
        ++Points;
        Force+=Turn;
        Torque+=(Point-Body->GetCenterOfMass())^Turn;
    }

    double InverseMass() const {
        double Gain=Force.SizeSquared()/FMath::Max(.001f,Body->GetMass());
        if(const auto* Rigid=Body->GetBodyInstance()) {
            const V Local=Rigid->GetMassSpaceToWorldSpace().InverseTransformVectorNoScale(Torque);
            const V Moment=Rigid->GetBodyInertiaTensor().ComponentMax(V(.001));
            Gain+=Local|(Local/Moment);
        }
        return Gain;
    }
};

struct FTendonRelease {
    TArray<FTendonLoad,TInlineAllocator<2>> Broken;

    void Resolve(FStreet& Street,double MovingGain);

    double Transmitted(UPrimitiveComponent* Body,double Tension) const {
        for(const auto& Piece:Broken) if(Piece.Body==Body) return FMath::Max(0.,Tension-Piece.Threshold);
        return Tension;
    }
};
