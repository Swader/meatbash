#pragma once
#include "Async/ParallelFor.h"
#include "ProceduralMeshComponent.h"
#include "PhysicsEngine/BodySetup.h"
#include "Chaos/Convex.h"
#include "Components/PrimitiveComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Physics/GenericPhysicsInterface.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

// A panel refit replaces the physics actor. Chaos keeps impulses and
// forces for the next step separately from the already solved motion.
struct FProfileMotion {
    FVector Travel=FVector::ZeroVector,Spin=FVector::ZeroVector;

    explicit FProfileMotion(UPrimitiveComponent* Item) {
        if(!Item->IsSimulatingPhysics()) return;
        FVector Turn=FVector::ZeroVector;
        FPhysicsCommand::ExecuteRead(Item->BodyInstance.GetPhysicsActor(),[&](const FPhysicsActorHandle& Actor) {
            Active=true;
            const auto& Body=Actor->GetGameThreadAPI();
            Travel=Body.V();
            Spin=Body.W();
            Kick=Body.LinearImpulse();
            if(!Body.AngularImpulseVelocity().IsZero()) Twist=Body.AngularImpulse();
            Press=Body.Acceleration()*Body.M();
            Turn=Body.AngularAcceleration();
        });
        if(!Kick.IsZero()||!Press.IsZero()||!Turn.IsZero()) {
            const auto Basis=Item->BodyInstance.GetMassSpaceToWorldSpace();
            Centre=Basis.GetLocation();
            if(!Turn.IsZero()) {
                const FVector Local=Basis.InverseTransformVectorNoScale(Turn);
                Torque=Basis.TransformVectorNoScale(Item->BodyInstance.GetBodyInertiaTensor()*Local);
            }
        }
    }

    void Restore(UPrimitiveComponent* Item) const {
        if(!Active) return;
        Item->SetPhysicsLinearVelocity(Travel);
        Item->SetPhysicsAngularVelocityInRadians(Spin);
        // Apply at the previous mass centre. The shift to the new one
        // changes both moments without inventing another linear load.
        if(!Kick.IsZero()) Item->AddImpulseAtLocation(Kick,Centre);
        if(!Twist.IsZero()) Item->AddAngularImpulseInRadians(Twist);
        if(!Press.IsZero()) Item->AddForceAtLocation(Press,Centre);
        if(!Torque.IsZero()) Item->AddTorqueInRadians(Torque);
    }
private:
    bool Active=false;
    FVector Centre=FVector::ZeroVector,Kick=FVector::ZeroVector,Twist=FVector::ZeroVector;
    FVector Press=FVector::ZeroVector,Torque=FVector::ZeroVector;
};

inline UBodySetup* PrepareStreetProfiles(UObject* Owner,TConstArrayView<FKConvexElem*> Profiles)
{
    auto* BatchSetup=NewObject<UBodySetup>(Owner);
    BatchSetup->bGenerateMirroredCollision=false;
    BatchSetup->bDoubleSidedGeometry=true;
    BatchSetup->bHasCookedCollisionData=true;
    BatchSetup->CollisionTraceFlag=CTF_UseDefault;
    auto& Elements=BatchSetup->AggGeom.ConvexElems;
    Elements.Reserve(Profiles.Num());
    for(const auto* Profile:Profiles) {
        auto& Element=Elements.Emplace_GetRef();
        Element.VertexData=Profile->VertexData;
        Element.ElemBox=FBox(Element.VertexData);
    }
    BatchSetup->InvalidatePhysicsData();
    return BatchSetup;
}

inline void StoreStreetProfiles(UBodySetup* BatchSetup,TConstArrayView<FKConvexElem*> Profiles)
{
    const auto& Elements=BatchSetup->AggGeom.ConvexElems;
    check(Elements.Num()==Profiles.Num());
    for(int k=0;k<Profiles.Num();k++) {
        const auto& Cooked=Elements[k];
        auto Shared=Cooked.GetChaosConvexMesh();
        check(Shared);
        *Profiles[k]=Cooked;
        Profiles[k]->SetConvexMeshObject(MoveTemp(Shared),
            FKConvexElem::EConvexDataUpdateMethod::UpdateConvexDataOnlyIfMissing);
    }
}

// Batch the changed profiles into one native cook. Each component
// keeps its own shape metadata and a reference to the immutable hull.
inline void CookStreetProfiles(UObject* Owner,TConstArrayView<FKConvexElem*> Profiles)
{
    if(Profiles.IsEmpty()) return;
    UBodySetup* Setup=PrepareStreetProfiles(Owner,Profiles);
    Setup->CreatePhysicsMeshes();
    StoreStreetProfiles(Setup,Profiles);
}

// A refit changes several independent profiles. As for window bays,
// build private setups on the game thread, join the cooks and install
// them in input order. No worker touches the live body aggregate.
inline void CookPanelProfiles(UProceduralMeshComponent* Hull,TConstArrayView<FKConvexElem*> Profiles)
{
    if(Profiles.Num()<2||Hull->ContainsPhysicsTriMeshData(false))
        return CookStreetProfiles(Hull,Profiles);
    TArray<UBodySetup*,TInlineAllocator<24>> Pending;
    for(int k=0;k<Profiles.Num();++k) Pending.Add(PrepareStreetProfiles(Hull,Profiles.Slice(k,1)));
    ParallelFor(TEXT("PanelConvex"),Pending.Num(),1,[&](int k) {
        Pending[k]->CreatePhysicsMeshes();
    });
    for(int k=0;k<Profiles.Num();++k) StoreStreetProfiles(Pending[k],Profiles.Slice(k,1));
}
