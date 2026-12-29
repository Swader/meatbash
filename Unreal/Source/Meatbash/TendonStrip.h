#pragma once
#include "Simulation.h"
#include "ContactHull.h"

// Each strip shares its supporting planes across both rings, including
// the surfaces of different bars in one compound collision body.
namespace TendonStrip
{
    struct FBacking {V Axis;double Height;};
    using FPlanes=TArray<FBacking,TInlineAllocator<4>>;

    template<int Rows>
    void Bind(FBodyInstance& Body,UPrimitiveComponent* Piece,int Slot,const FStreet::FTether& S,
        const V& Root,const V (&Centres)[Rows],const double (&Girth)[Rows],FPlanes (&Backing)[Rows])
    {
        VisitContactHulls(Body,[&](const Chaos::FImplicitObject& Hull,FTransform BasisToWorld,const FBox& Bounds) {
            // A rounded physics quaternion shortens even axial face
            // normals. Restore a rigid basis before comparing planes.
            BasisToWorld.NormalizeRotation();
            auto Apply=[&](int Strip,const FBacking& Support) {
                for(int row=Strip-1;row<=Strip;++row) {
                    auto* Same=Backing[row].FindByPredicate([&](const FBacking& Plane) {
                        return (Plane.Axis|Support.Axis)>1.-1.e-12;
                    });
                    if(Same) Same->Height=FMath::Max(Same->Height,Support.Height);
                    else Backing[row].Add(Support);
                }
            };
            FBacking Pending{};
            int Previous=0;
            for(int i=1;i<Rows;++i) {
                const V A=BasisToWorld.InverseTransformPosition(Centres[i-1]);
                const V B=BasisToWorld.InverseTransformPosition(Centres[i]);
                const double Radius=FMath::Max(Girth[i-1],Girth[i]);
                const double Range=2.*Radius+.5*V::Distance(A,B);
                if(Bounds.ComputeSquaredDistanceToPoint((A+B)*.5)>Range*Range) continue;
                // Minimise signed clearance along the segment, including
                // the taper. Each candidate normal gives a separating
                // plane for the entire convex bar. Keep the one which
                // leaves most room for the tighter end of the tissue.
                double Lo=0.,Hi=1.,Best=-DBL_MAX;
                FBacking Seat{};
                for(int pass=0;pass<8;++pass) {
                    const double U=(Lo+Hi)*.5;
                    const V At=FMath::Lerp(A,B,U);
                    Chaos::FVec3 Normal;
                    const double Gap=Hull.PhiWithNormal(At,Normal);
                    const double Left=Gap+((A-At)|Normal)-Girth[i-1];
                    const double Right=Gap+((B-At)|Normal)-Girth[i];
                    const double Margin=FMath::Min(Left,Right);
                    if(Margin>Best) {
                        Best=Margin;
                        Seat.Axis=BasisToWorld.TransformVectorNoScale(Normal);
                        Seat.Height=((BasisToWorld.TransformPosition(At)-Root)|Seat.Axis)-Gap;
                    }
                    if(Best>=0.||FMath::Abs(Left-Right)<.02) break;
                    if(Left<Right) Hi=U;
                    else Lo=U;
                }
                if(Best>=Radius) continue;
                // The shortest way out at a bar end can face straight
                // into a welded upright. Where the core is in bearing,
                // use the actual side carrying the bend for this bar.
                if(Best<-.5*Radius) {
                    double Nearest=Radius;
                    for(const auto& Guide:S.Guides) {
                        if(Guide.Body.Get()!=Piece||Guide.Slot!=Slot) continue;
                        const V Contact=BasisToWorld.InverseTransformPosition(Guide.Point);
                        const double Near=FMath::PointDistToSegment(Contact,A,B);
                        if(Near>Nearest) continue;
                        Chaos::FVec3 Face;
                        if(FMath::Abs(Hull.PhiWithNormal(Contact,Face))>.35) continue;
                        const V Away=BasisToWorld.InverseTransformVectorNoScale(-Guide.Turn.GetSafeNormal());
                        // Sample just off the guide, before the
                        // tangential load can reach another end face.
                        const V Probe=Contact+Away*FMath::Min(1.,Radius);
                        const double Gap=Hull.PhiWithNormal(Probe,Face);
                        if(Gap<=0.) continue;
                        // A strand crossing the plane needs the loaded
                        // face at a weld. Once both ring centres have
                        // turned past it, imposing that face again can
                        // trap a shared ring on opposite sides of a bar.
                        if(Gap+FMath::Max((A-Probe)|Face,(B-Probe)|Face)<0.) continue;
                        Nearest=Near;
                        Seat.Axis=BasisToWorld.TransformVectorNoScale(Face);
                        Seat.Height=((BasisToWorld.TransformPosition(Probe)-Root)|Seat.Axis)-Gap;
                    }
                }
                if(Previous) {
                    // Opposite faces of this bar can pinch the ring
                    // shared by two strips. Project its centre into
                    // the middle of the bar along the pinch axis. The
                    // nearest free edge there can carry both strips.
                    const V Joint=Centres[i-1]-Root;
                    const double GapA=(Joint|Pending.Axis)-Pending.Height;
                    const double GapB=(Joint|Seat.Axis)-Seat.Height;
                    // A wall and projecting trim can overlap. Their
                    // buried faces give the shared ring incompatible
                    // half-spaces. Use the other strip's plane on this
                    // same convex if both rings can reach it instead.
                    if(Previous+1==i&&GapA+GapB<0.&&(Pending.Axis|Seat.Axis)<1.-1.e-12) {
                        auto Opposed=[&](int Row,const FBacking& Face) {
                            return Backing[Row].ContainsByPredicate([&](const FBacking& Other) {
                                return (Other.Axis|Face.Axis)<-1.+1.e-12&&Other.Height+Face.Height>0.;
                            });
                        };
                        const bool Before=Opposed(i-1,Pending),After=Opposed(i-1,Seat);
                        if(Before!=After) {
                            const FBacking& Edge=Before?Seat:Pending;
                            const int Outer=Before?i-2:i;
                            if(!Opposed(Outer,Edge)&&((Centres[Outer]-Root)|Edge.Axis)+Girth[Outer]>=Edge.Height)
                                (Before?Pending:Seat)=Edge;
                        }
                    }
                    if(Previous+1==i&&(Pending.Axis|Seat.Axis)<0.&&GapA+GapB<0.) {
                        const V Across=BasisToWorld.InverseTransformVectorNoScale(
                            (Pending.Axis-Seat.Axis).GetSafeNormal());
                        const V Probe=A-Across*((A-Bounds.GetCenter())|Across);
                        Chaos::FVec3 Face;
                        const double Gap=Hull.PhiWithNormal(Probe,Face);
                        const double Shared=Gap+((A-Probe)|Face);
                        if(Shared>FMath::Min(GapA,GapB)) {
                            Seat.Axis=BasisToWorld.TransformVectorNoScale(Face);
                            Seat.Height=(Joint|Seat.Axis)-Shared;
                            Pending=Seat;
                        }
                    }
                    Apply(Previous,Pending);
                }
                Previous=i;
                Pending=Seat;
            }
            if(Previous) Apply(Previous,Pending);
        });
    }

    inline void Press(V& Point,const FPlanes& Planes)
    {
        for(int pass=0;pass<8;++pass) {
            double Worst=0.;
            for(const auto& Plane:Planes) {
                const double Depth=Plane.Height-(Point|Plane.Axis);
                if(Depth<=0.) continue;
                Point+=Plane.Axis*Depth;
                Worst=FMath::Max(Worst,Depth);
            }
            if(Worst<.01||Planes.Num()==1) break;
        }
    }
}
