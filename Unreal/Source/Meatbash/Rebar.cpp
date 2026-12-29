#include "Rebar.h"
#include "Simulation.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"

void FStreet::LoadSteel(float Dt)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Steel);
    const double Release=1.-FMath::Exp(-Dt*9.);
    int Bent=0;
    double Reaction=0.;
    for(auto& Row:Reinforcement) {
        auto* Slab=CastChecked<Skin>(Row.Key);
        auto& Grid=Row.Value;
        FCreature* Nearby[3];
        int Count=0;
        const FBox Bounds=Slab->Bounds.GetBox();
        for(auto* G:{&Player,&Rival,&Scout}) {
            if(!G->Body||G->Mass<=0||!G->Hide||!G->Hide->IsVisible()) continue;
            if(Bounds.ComputeSquaredDistanceToPoint(G->Pos())>FMath::Square(G->Radius()+12.)) continue;
            Nearby[Count++]=G;
        }
        if(!Count&&!Grid.Deflected) continue;
        const FTransform& SlabFrame=Slab->GetComponentTransform();
        Grid.Deflected=false;
        bool Changed=false;
        for(auto& Bar:Grid.Bars) {
            const FQuat Previous=Bar.Bend;
            Bar.PriorBend=Previous;
            Bar.BendFrame=Frame;
            if(!Previous.IsIdentity()) {
                Bar.Bend=FQuat::Slerp(Previous,FQuat::Identity,Release).GetNormalized();
                if(Bar.Bend.IsIdentity(.0005)) Bar.Bend=FQuat::Identity;
            }
            for(int i=0;i<Count;i++) {
                auto& Animal=*Nearby[i];
                const V Centre=SlabFrame.InverseTransformPosition(Animal.Pos());
                const double Core=Animal.Radius();
                // A few centimetres of tissue cushion the hard contact.
                const V Contact=Bar.Nearest(Centre);
                const double Turn=Bar.Flex(Centre,Core+FMath::Min(6.,Core*.12));
                if(Turn<=0.) continue;
                // Elastic reaction at the actual lever arm. Apply a pair
                // of opposite impulses so lifting a slab also loads the feet.
                const double Lever=FMath::Max(14.,V::Distance(Contact,Bar.Rest[0]));
                const double Force=FMath::Min(62000.,Bar.Bend.GetAngle()*2600000./Lever);
                const V Impulse=SlabFrame.TransformVectorNoScale((Contact-Centre).GetSafeNormal())*(Dt*Force);
                const V At=SlabFrame.TransformPosition(Contact);
                if(Slab->IsSimulatingPhysics()) Slab->AddImpulseAtLocation(Impulse,At);
                Animal.Body->AddImpulse(-Impulse);
                Reaction+=Force;
                Bent++;
            }
            Grid.Deflected|=!Bar.Bend.IsIdentity();
            Changed|=!Previous.Equals(Bar.Bend,1.e-7);
        }
        if(!Changed) continue;
        TArray<V> P,N;
        P.Reserve(Grid.Offsets.Num());
        N.Reserve(Grid.Offsets.Num());
        for(const auto& Bar:Grid.Bars) {
            for(int k=0;k<FExposedBar::Rings*FExposedBar::Sides;k++) {
                int i=P.Num();
                P.Add(Bar.Rest[0]+Bar.Bend.RotateVector(Grid.Offsets[i]));
                N.Add(Bar.Bend.RotateVector(Grid.Normals[i]));
            }
        }
        Slab->UpdateMeshSection(Grid.Section,P,N,{},{},{});
    }
    if(Review&&Bent) UE_LOG(LogTemp,Display,TEXT("Steel load %.2f bars %d reaction %.2f kN"),Time,Bent,Reaction*.00001);
}
