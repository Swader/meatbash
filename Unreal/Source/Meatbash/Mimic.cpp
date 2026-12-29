#include "Simulation.h"

// The cost is paid once, on separation. The decoy is already edible,
// has no core and stays where it comes to rest when its muscles tire.
void FStreet::MoveMimics(const FInputFrame& I,float Dt)
{
    for(int k=Mimics.Num()-1;k>=0;k--) {
        auto* M=Mimics[k];
        auto& Piece=Parts.FindChecked(M);
        const float Old=Piece.MimicLife;
        Piece.MimicLife=FMath::Max(0.f,Old-Dt);
        Dirty=true;
        const double Life=Piece.MimicLife;
        if(!Life) {
            Mimics.RemoveAtSwap(k);
            continue;
        }
        if(Life>5.56||Player.Grip.Get()==M||Rival.Grip.Get()==M||Scout.Grip.Get()==M) continue;
        const V At=M->GetComponentLocation();
        const auto Floor=Trace(At,At-Up*(Piece.Size.GetMax()*.7),4,M);
        if(!Floor.bBlockingHit||Floor.ImpactNormal.Z<.49) continue;
        // Echo the player's changes of heading and jump. The soft contact
        // sends the same momentum into a beam, vehicle or loose rock.
        const V Velocity=M->GetPhysicsLinearVelocity();
        const bool Push=FMath::FloorToInt(Old*2.7)!=FMath::FloorToInt(Life*2.7);
        const V Aim=I.StepBearing(Player.Facing*.31);
        const V Target=Aim*(I.Dodge?913.:577.);
        const V Change=((Target-Flat(Velocity))*6.13).GetClampedToMaxSize(2520.);
        V Transfer=V::VectorPlaneProject(Change,Floor.ImpactNormal)*Dt;
        if(Push||I.Jump||I.Dodge) {
            Transfer+=Floor.ImpactNormal*(I.Jump?439.:98.)+Aim*(I.Dodge?481.:84.);
            LoadTissue(M,Floor.ImpactPoint,-Floor.ImpactNormal,13.);
            for(auto& Stream:Bursts) Stream.Footprint(Floor.ImpactPoint,Velocity,13.);
        }
        const V Impulse=Transfer*M->GetMass()*FMath::SmoothStep(0.,.61,Life);
        M->AddImpulseAtLocation(Impulse,At);
        if(Floor.GetComponent()->IsSimulatingPhysics())
            Floor.GetComponent()->AddImpulseAtLocation(-Impulse,Floor.ImpactPoint);
    }
}
