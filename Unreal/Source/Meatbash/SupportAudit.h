#pragma once
#include "Simulation.h"

// Instanced brickwork can be retired independently of the component.
// A scale of zero is the city's retired slot, never a new attachment.
inline bool AttachmentFrame(UPrimitiveComponent* Surface,int32 Instance,FTransform& Basis)
{
    if(!IsValid(Surface)||!Surface->IsRegistered()||!Surface->IsPhysicsCollisionEnabled()) return false;
    if(auto* Pool=Cast<Batch>(Surface)) {
        if(!Pool->GetInstanceTransform(Instance,Basis,true)) return false;
    } else Basis=Surface->GetComponentTransform();
    return Basis.GetScale3D().GetAbsMin()>.00001;
}

namespace TreadAudit {
inline bool Enabled(const FStreet& Street,const FCreature& G)
{
    return &G==&Street.Player&&(Street.ControlRun||Street.WingsRun||Street.FormsRun||Street.TitanRun);
}

// Coordinates in the actual receiver frame survive component translation,
// rotation and instancing. To recover travel in cm, apply the current
// scale to the difference of the two local points, then project onto N.
inline void Seat(const FStreet& Street,const FCreature& G,int Leg,bool Wall,
                 UPrimitiveComponent* Surface,int Slot,V Ankle,V Contact,V Normal)
{
    if(!Enabled(Street,G)) return;
    FTransform Basis;
    if(!AttachmentFrame(Surface,Slot,Basis)) {
        UE_LOG(LogTemp,Display,TEXT("Tread invalid %d form %d leg %d wall %d slot %d"),
            Street.Frame-48,G.Form,Leg,int(Wall),Slot);
        return;
    }
    const V A=Basis.InverseTransformPosition(Ankle);
    const V P=Basis.InverseTransformPosition(Contact);
    const V N=Basis.InverseTransformVectorNoScale(Normal).GetSafeNormal();
    const V S=Basis.GetScale3D();
    UE_LOG(LogTemp,Display,TEXT("Tread seat %d form %d leg %d wall %d receiver %u slot %d ankle %.9f %.9f %.9f contact %.9f %.9f %.9f normal %.7f %.7f %.7f scale %.9f %.9f %.9f on %s"),
        Street.Frame-48,G.Form,Leg,int(Wall),Surface->GetUniqueID(),Slot,
        A.X,A.Y,A.Z,P.X,P.Y,P.Z,N.X,N.Y,N.Z,S.X,S.Y,S.Z,*GetNameSafe(Surface));
}

// A ground reaction needs positive normal pressure. An adhesive grip
// can also carry shear or tension, including the final push-off impulse.
inline void Load(const FStreet& Street,const FCreature& G,int Leg,bool Wall,
                 UPrimitiveComponent* Surface,double Force)
{
    if(!Enabled(Street,G)||!IsValid(Surface)||Force<=0.) return;
    UE_LOG(LogTemp,Display,TEXT("Tread load %d form %d leg %d wall %d receiver %u newtons %.4f"),
        Street.Frame-48,G.Form,Leg,int(Wall),Surface->GetUniqueID(),Force*.01);
}
}
