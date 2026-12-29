#pragma once
#include "Simulation.h"

// Relative to a checked rib cage, the two hip sockets can travel
// along the spine and turn together about it. Scan distances are
// in body radii and the incoming velocity is in radii per second.
struct FRearCarry {
    static V Pivot(){return V(.21,0.,.86);}
    // Both loading and recovery use the socket travel left after the
    // ankle sweep. Project the two links onto the hip-to-ankle line
    // with the knee one heel-lift off that line. A returning heel can
    // close the hock only as far as a fully loaded one.
    static V DrawOver(V Upper,V Lower,V Span,V Axis,double Minimum,double Spare,double Ready,double Rise) {
        const double A=Upper.SizeSquared(),B=Lower.SizeSquared();
        double Chord=FMath::Sqrt(A+B+(2.-Ready)*Upper.Size()*Lower.Size());
        if(Rise>0.) {
            const double Lift2=Rise*Rise;
            const double Fold=FMath::Sqrt(FMath::Max(.0,A-Lift2))+FMath::Sqrt(FMath::Max(.0,B-Lift2));
            Chord=FMath::Min(Chord,FMath::Max(Fold,FMath::Sqrt(A+B+Upper.Size()*Lower.Size())));
        }
        V Bent=Span.GetClampedToMaxSize(Chord);
        Bent+=Axis*FMath::Max(.0,Minimum-(Bent|Axis));
        return (Bent-Span).GetClampedToMaxSize(Spare);
    }
    // Let the haunch turn freely round its real socket. Beyond the
    // material length, tension acts only along the stretched fibre.
    // A transfer through the torso cannot translate the femur again.
    static V Tension(V Rest,V Current,double Stretch,double Share) {
        const double Limit2=Rest.SizeSquared()*FMath::Square(Stretch);
        const double Length2=Current.SizeSquared();
        if(Length2<=Limit2) return V::ZeroVector;
        return Current*(Share*(FMath::Sqrt(Limit2/Length2)-1.));
    }
    V Slide;
    double Turn=0.;

    FRearCarry(const FScan& Scan,V Carry) : Slide(Carry) {
        const V Left=Flat(Scan.Hips[2]-Pivot()),Right=Flat(Scan.Hips[3]-Pivot());
        const V Pair=Left+Right;
        if(Pair.IsNearlyZero()) return;
        // Project both equal loads onto one angular velocity. Their
        // combined moment is retained without adding rotational work
        // on top of the original lateral translation.
        const V Axis=Pair.GetSafeNormal();
        Slide=Axis*(Carry|Axis);
        Turn=(Pair^Carry).Z/(Left.SizeSquared()+Right.SizeSquared());
    }
};
