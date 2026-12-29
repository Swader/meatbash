#pragma once
#include "Simulation.h"

// The load path is vertical. Opposing contacts on the same fitting
// can cancel or form a couple if their distances to the wall differ.
struct FBracketLoad {
    double Down=0.,Edge=0.,Peak=0.;
    V Point=V::ZeroVector;

    static bool Supported(const FPart& Piece) {
        return Piece.Kind==FPart::Prop&&(Piece.Finish==TEXT("compressor")||
            Piece.FireEscape()||Piece.ShopSign()||Piece.CanopyFitting());
    }
    static double Limit(const FPart& Piece,const FStreetTuning& Tune) {
        if(Piece.ShopSign()) return Tune.SignLoad*100.;
        if(Piece.FireEscape()) return Tune.EscapeLoad*1.e5;
        if(Piece.Finish==TEXT("compressor")) return Tune.CompressorLoad*1.e5;
        return (Piece.Soffit()?Tune.SoffitLoad:Tune.CanopyLoad)*100.;
    }
    void Add(const FPart& Piece,V At,double Force) {
        double Applied=Force;
        if(Piece.CanopyFitting()||Piece.ShopSign()) {
            const V Local=Piece.Angle.UnrotateVector(At-Piece.Center);
            const double Reach=Piece.CanopyRail()?Local.Z/Piece.Size.Z:Local.X/Piece.Size.X;
            Applied*=FMath::Clamp(.5+Reach,.0,1.);
        }
        Down+=Force;
        Edge+=Applied;
        if(FMath::Abs(Applied)>Peak) {Point=At;Peak=FMath::Abs(Applied);}
    }
    double Threshold(const FPart& Piece,const FStreetTuning& Tune) const {
        const double Rate=Piece.FireEscape()?Edge:FMath::Abs(Edge);
        return Rate>0.?Limit(Piece,Tune)/Rate:DBL_MAX;
    }
    void Release(FStreet& Street,UPrimitiveComponent* Body,double Scale) const;
};
