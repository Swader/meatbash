#pragma once
#include "PhysicsEngine/BodyInstance.h"
#include "Physics/GenericPhysicsInterface.h"
#include "Chaos/ImplicitObject.h"

// A rail, landing and stair can belong to the same component. Visit
// their individual shapes in body space. Chaos already scaled the hulls.
// Do not issue scene queries or retain references past the read lock.
template<class Visitor>
void VisitContactShapes(FBodyInstance& Body,Visitor&& Visit)
{
    FTransform Frame=Body.GetUnrealWorldTransform();
    Frame.SetScale3D(FVector::OneVector);
    FPhysicsCommand::ExecuteRead(Body.GetPhysicsActor(),[&](const FPhysicsActorHandle& Handle) {
        PhysicsInterfaceTypes::FInlineShapeArray Shapes;
        FPhysicsInterface::GetAllShapes_AssumedLocked(Handle,Shapes);
        for(const auto& Shape:Shapes) {
            if(!Shape.IsValid()||!Shape.GetGeometry().IsConvex()) continue;
            const auto& Hull=Shape.GetGeometry();
            const auto& Bounds=Hull.BoundingBox();
            Visit(Hull,Frame,FBox(Bounds.Min(),Bounds.Max()),Shape);
        }
    });
}

template<class Visitor>
void VisitContactHulls(FBodyInstance& Body,Visitor&& Visit)
{
    VisitContactShapes(Body,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds,const auto&) {
        Visit(Hull,Frame,Bounds);
    });
}
