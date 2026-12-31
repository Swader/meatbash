#pragma once
#include "SkinProbe.h"
#include "BearingPatch.h"
#include "Chaos/Capsule.h"
#include "PhysicsEngine/BodySetup.h"

double StridePace(const FCreature& G,const FStreetTuning& Tune);

template<class Visitor>
void VisitSkinBearings(const UBodySetup& Setup,const FTransform& Frame,const FPart* Part,
                       const FCoachwork* Car,V Root,Visitor&& Bear)
{
    const auto& Members=Setup.AggGeom.ConvexElems;
    auto Measure=[&](const FKConvexElem& Member,const FTransform& Basis) {
        V NearPoint=Root,Normal;
        // FKConvexElem queries with absolute scale. Reflect the query
        // and its result in member space for a signed Chaos instance.
        const FTransform Local=Member.GetTransform()*Basis;
        const V Signs=Local.GetScale3D().GetSignVector();
        const bool Reflected=Signs.GetMin()<0.;
        auto Reflect=[&](V At) {
            return Local.TransformPositionNoScale(Local.InverseTransformPositionNoScale(At)*Signs);
        };
        const V Query=Reflected?Reflect(Root):Root;
        double Gap=Member.GetClosestPointAndNormal(Query,Basis,NearPoint,Normal);
        // The scaled convex query can return the nearest point of just
        // one face. A true closest point supports the whole hull along
        // the ray to the body. Only search the other faces if a vertex
        // actually projects past that tangent.
        if(Gap>0.) if(const auto& Shape=Member.GetChaosConvexMesh()) {
            const V Scale=Local.GetScale3D().GetAbs();
            const V Out=Local.InverseTransformVectorNoScale(Normal);
            const V Contact=Local.InverseTransformPositionNoScale(NearPoint);
            int32 Corner=INDEX_NONE;
            const V Extreme=Shape->SupportScaled(Out,0.,Scale,Corner);
            if(Corner!=INDEX_NONE&&((Extreme-Contact)|Out)>UE_KINDA_SMALL_NUMBER) {
                const V From=Local.InverseTransformPositionNoScale(Query);
                V Closest=Contact;
                for(int Face=0;Face<Shape->NumPlanes();++Face) {
                    auto Point=[&](int k) {return Scale*V(Shape->GetVertex(Shape->GetPlaneVertex(Face,k)));};
                    for(int j=2;j<Shape->NumPlaneVertices(Face);++j) {
                        const V At=FMath::ClosestPointOnTriangleToPoint(From,Point(0),Point(j-1),Point(j));
                        if(V::DistSquared(From,At)<V::DistSquared(From,Closest)) Closest=At;
                    }
                }
                NearPoint=Local.TransformPositionNoScale(Closest);
                Gap=V::Distance(From,Closest);
            }
        }
        if(Reflected&&Gap>0.) NearPoint=Reflect(NearPoint);
        Bear(Part,Basis.GetLocation(),NearPoint,Gap,&Member);
    };
    // SeatTyres shifts only the live Chaos member. The shared cooked
    // element remains at neutral travel. Translate both the distance
    // probe and the origin of its finite footprint in chassis space.
    int i=0;
    if(Car&&Car->TyreBegin>=0&&Members.IsValidIndex(Car->TyreBegin+UE_ARRAY_COUNT(Car->Wheels)-1)) {
        for(;i<Car->TyreBegin;++i) Measure(Members[i],Frame);
        for(const auto& Wheel:Car->Wheels) {
            FTransform Raised=Frame;
            Raised.AddToTranslation(Frame.TransformVectorNoScale(FVector::UpVector)*Wheel.AppliedTravel);
            Measure(Members[i++],Raised);
        }
    }
    for(;i<Members.Num();++i) Measure(Members[i],Frame);
}

// Use the same live suspension and bevel for the load test, the
// point impulse that shifts that load and the eye passing the bumper.
inline double ClosestBearing(UPrimitiveComponent* Body,const FCoachwork* Car,V At,V& Contact)
{
    const auto* Setup=Car?Body->GetBodySetup():nullptr;
    if(!Setup||Setup->AggGeom.ConvexElems.IsEmpty()||
       Setup->AggGeom.ConvexElems.Num()!=Setup->AggGeom.GetElementCount())
        return Body->GetClosestPointOnCollision(At,Contact);
    double Distance=DBL_MAX;
    VisitSkinBearings(*Setup,Body->GetComponentTransform(),nullptr,Car,At,
        [&](const FPart*,V,V Near,double Gap,const FKConvexElem*) {
            if(Gap<Distance) {Distance=Gap;Contact=Near;}
        });
    return Distance<DBL_MAX?Distance:-1.;
}

// Each tyre is a member of the chassis. Recover the local suspension
// travel between the same two poses for both joint and skin sweeps.
template<class ShapeRef>
double TyreStep(FBodyInstance& Body,const FCoachwork& Car,const ShapeRef& Shape)
{
    const auto* Setup=Body.GetBodySetup();
    if(!IsValid(Setup)||Car.TyreBegin<0) return 0.;
    const auto& Members=Setup->AggGeom.ConvexElems;
    if(!Members.IsValidIndex(Car.TyreBegin+UE_ARRAY_COUNT(Car.Wheels)-1)) return 0.;
    const auto* Member=FChaosUserData::Get<FKShapeElem>(FPhysicsInterface::GetUserData(Shape));
    for(int i=0;i<UE_ARRAY_COUNT(Car.Wheels);++i) if(Member==&Members[Car.TyreBegin+i])
        return Car.Wheels[i].PreviousTravel-Car.Wheels[i].AppliedTravel;
    return 0.;
}

// Each sweep reuses the same cooked convex inside one read lock.
// Preserve Chaos face order, normals, projection and edge tie-breaks.
struct FConvexSkinProbe
{
    using Point=Chaos::FVec3;
    struct FFace {Point Normal,Origin; int First,Count; mutable int LastInterior=2;};
    TArray<FFace> Faces;
    TArray<Point> Corners;
    // Borrowed only for this receiver visit, under the same read lock.
    const Chaos::FImplicitObject* Cooked=nullptr;

    // Consecutive bisection samples stay close together. On a dense
    // convex only a few of the supporting planes can lead in this ball.
    // The scratch list belongs to this one synchronous receiver visit.
    static constexpr int Dense=64;
    bool Scaled=false;
    double Radius2=0.,Magnitude=0.,Closure=0.;
    mutable Point Anchor=Point::ZeroVector;
    mutable TArray<int,TInlineAllocator<24>> LocalFaces;
    mutable TArray<double> AnchorGaps;
    struct FPlanes4 {
        double Origin[3][4],Normal[3][4];
        void Set(int Lane,const FFace& Face) {
            for(int j=0;j<3;++j) {
                Origin[j][Lane]=Face.Origin[j];
                Normal[j][Lane]=Face.Normal[j];
            }
        }
        VectorRegister4Double Distances(VectorRegister4Double X,VectorRegister4Double Y,VectorRegister4Double Z) const {
            const auto DX=VectorMultiply(VectorSubtract(X,VectorLoad(Origin[0])),VectorLoad(Normal[0]));
            const auto DY=VectorMultiply(VectorSubtract(Y,VectorLoad(Origin[1])),VectorLoad(Normal[1]));
            const auto DZ=VectorMultiply(VectorSubtract(Z,VectorLoad(Origin[2])),VectorLoad(Normal[2]));
            return VectorAdd(VectorAdd(DX,DY),DZ);
        }
    };
    TArray<FPlanes4> Packets;
    mutable TArray<FPlanes4> LocalPackets;

    void Prepare(const Chaos::FImplicitObject& Hull,int Minimum=0)
    {
        Cooked=&Hull;
        Scaled=Chaos::IsScaled(Hull.GetType());
        Point Scale;
        Chaos::FReal Margin;
        const auto* Shape=Chaos::UnwrapImplicit<Chaos::FConvex>(Hull,Scale,Margin);
        if(!Shape||Shape->NumPlanes()<Minimum||Scale.GetAbsMin()<=UE_SMALL_NUMBER) return;
        const auto& Box=Hull.BoundingBox();
        Magnitude=FMath::Max(Point(Box.Max()).GetAbsMax(),Point(Box.Min()).GetAbsMax());
        if(Shape->NumPlanes()>=Dense) {
            Radius2=FMath::Square(.16*Point(Box.Max()-Box.Min()).GetMin());
            AnchorGaps.SetNumZeroed(Shape->NumPlanes());
        }
        double Longest2=0.;
        Faces.Reserve(Shape->NumPlanes());
        Corners.Reserve(4*Shape->NumPlanes());
        for(int i=0;i<Shape->NumPlanes();++i) {
            const auto& Plane=Shape->GetPlaneRaw(i);
            const int Count=Shape->NumPlaneVertices(i);
            if(Count<3) {Faces.Reset(); return;}
            const Point Axis=Scaled?(Plane.Normal()/Scale).GetUnsafeNormal():Point(Plane.Normal());
            if(Radius2>0.) Longest2=FMath::Max(Longest2,Axis.SizeSquared());
            Faces.Add(FFace{Axis,Plane.X()*Scale,Corners.Num(),Count});
            for(int j=0;j<Count;++j) Corners.Add(Scale*Shape->GetVertex(Shape->GetPlaneVertex(i,j)));
        }
        Closure=2.*FMath::Sqrt(Radius2*Longest2);
        if(Faces.Num()>=24) {
            Packets.SetNumUninitialized(Faces.Num()/4);
            for(int i=0;i<4*Packets.Num();++i) Packets[i/4].Set(i%4,Faces[i]);
        }
    }

    double Distance(const Point& P,int i) const {
        return Point::DotProduct(P-Faces[i].Origin,Faces[i].Normal);
    }

    // Evaluate four distances at a time. Only dense anchors need the
    // gaps again. Keep the same (P-X)*N and (x+y)+z as the scalar dot.
    // Each lane tracks the first winner and, on chords, its runner-up.
    template<bool Margin,bool SaveGaps=true>
    int FillAnchor(const TArray<FPlanes4>& Groups,const Point& P,double& Gap,int& Leading,double& Second) const
    {
        if(Groups.IsEmpty()) return 0;
        const auto X=VectorSetFloat1(P.X),Y=VectorSetFloat1(P.Y),Z=VectorSetFloat1(P.Z);
        auto Peak=VectorSetFloat1(-DBL_MAX),Next=Peak;
        auto Slot=MakeVectorRegisterDouble(0.,1.,2.,3.),Winner=Slot;
        int Count=0;
        for(const auto& Group:Groups) {
            const auto D=Group.Distances(X,Y,Z);
            if constexpr(SaveGaps) VectorStore(D,AnchorGaps.GetData()+Count);
            const auto Higher=VectorCompareGT(D,Peak);
            Winner=VectorSelect(Higher,Slot,Winner);
            if constexpr(Margin) Next=VectorMax(Next,VectorMin(Peak,D));
            if constexpr(SaveGaps) Peak=VectorMax(Peak,D);
            else Peak=VectorSelect(Higher,D,Peak);
            Slot=VectorAdd(Slot,VectorSetFloat1(4.));
            Count+=4;
        }
        double Id[4],Other[4],High[4];
        VectorStore(Winner,Id);
        if constexpr(!SaveGaps) VectorStore(Peak,High);
        if constexpr(Margin) VectorStore(Next,Other);
        for(int j=0;j<4;++j) {
            const int i=int(Id[j]);
            const double D=SaveGaps?AnchorGaps[i]:High[j];
            if constexpr(Margin) Second=FMath::Max3(Second,Other[j],FMath::Min(Gap,D));
            // Merge lane ties by the original cooked face order.
            if(D>Gap||(D==Gap&&i<Leading)) {Gap=D; Leading=i;}
        }
        return Count;
    }

    // At a fresh anchor the packets still hold these exact normals in
    // cooked order. Reject a quartet together when every plane is too
    // distant. Keep the two inclusive tests and append in face order.
    int AnchorNeighbours(int Leading,double Gap,double Far,double Slack) const
    {
        const auto& N=Faces[Leading].Normal;
        const auto X=VectorSetFloat1(N.X),Y=VectorSetFloat1(N.Y),Z=VectorSetFloat1(N.Z);
        const auto Cut=VectorSetFloat1(Far),Peak=VectorSetFloat1(Gap);
        const auto Allow=VectorSetFloat1(Slack),R2=VectorSetFloat1(Radius2);
        int Base=0;
        for(const auto& Group:Packets) {
            const auto D=VectorLoad(AnchorGaps.GetData()+Base);
            const auto Close=VectorCompareGE(D,Cut);
            if(VectorMaskBits(Close)) {
                const auto DX=VectorSubtract(VectorLoad(Group.Normal[0]),X);
                const auto DY=VectorSubtract(VectorLoad(Group.Normal[1]),Y);
                const auto DZ=VectorSubtract(VectorLoad(Group.Normal[2]),Z);
                const auto XY=VectorAdd(VectorMultiply(DX,DX),VectorMultiply(DY,DY));
                const auto Limit=VectorMultiply(R2,VectorAdd(XY,VectorMultiply(DZ,DZ)));
                const auto Need=VectorSubtract(VectorSubtract(Peak,D),Allow);
                const auto Within=VectorBitwiseOr(VectorCompareLE(Need,VectorZeroDouble()),
                    VectorCompareLE(VectorMultiply(Need,Need),Limit));
                for(uint32 Bits=VectorMaskBits(VectorBitwiseAnd(Close,Within));Bits;Bits&=Bits-1)
                    LocalFaces.Add(Base+int(FMath::CountTrailingZeros(Bits)));
            }
            Base+=4;
        }
        return Base;
    }

    template<bool Margin>
    double FindPlane(const Point& P,int& Leading,double& Second) const
    {
        double Gap=-DBL_MAX;
        Leading=0;
        auto Visit=[&](int i) {
            const double D=Distance(P,i);
            if constexpr(Margin) Second=FMath::Max(Second,FMath::Min(Gap,D));
            if(D>Gap) {Gap=D; Leading=i;}
            return D;
        };
        if(!LocalFaces.IsEmpty()&&Point::DistSquared(P,Anchor)<=Radius2) {
            if(LocalFaces.Num()<8) {
                for(int i:LocalFaces) Visit(i);
            } else {
                // Gather only on reuse. LocalFaces is in cooked order, so
                // ties still resolve to the first face, including the tail.
                if(LocalPackets.IsEmpty()) {
                    LocalPackets.SetNumUninitialized(LocalFaces.Num()/4);
                    for(int i=0;i<4*LocalPackets.Num();++i) LocalPackets[i/4].Set(i%4,Faces[LocalFaces[i]]);
                }
                const int First=FillAnchor<Margin,false>(LocalPackets,P,Gap,Leading,Second);
                Leading=LocalFaces[Leading];
                for(int i=First;i<LocalFaces.Num();++i) Visit(LocalFaces[i]);
            }
        } else if(Radius2<=0.) {
            const int First=Packets.IsEmpty()?0:FillAnchor<Margin,false>(Packets,P,Gap,Leading,Second);
            for(int i=First;i<Faces.Num();++i) Visit(i);
        } else {
            Anchor=P;
            LocalFaces.Reset();
            LocalPackets.Reset();
            for(int i=FillAnchor<Margin>(Packets,P,Gap,Leading,Second);i<Faces.Num();++i) AnchorGaps[i]=Visit(i);
            // Inside this ball a rival can gain at most r |n_i - n_lead|,
            // bounded by 2 r max |n|. Reject distant planes from the stored
            // dot products alone. Keep the exact ordered test for close ties.
            const double Slack=1.e-10*(1.+P.GetAbsMax()+Magnitude);
            const double Far=Gap-Closure-2.*Slack;
            for(int i=AnchorNeighbours(Leading,Gap,Far,Slack);i<Faces.Num();++i) {
                if(AnchorGaps[i]<Far) continue;
                const double Deficit=Gap-AnchorGaps[i]-Slack;
                if(Deficit<=0.||Deficit*Deficit<=Radius2*(Faces[i].Normal-Faces[Leading].Normal).SizeSquared())
                    LocalFaces.Add(i);
            }
        }
        return Gap;
    }

    // The full edge search costs O(edges * vertices). It cannot find
    // a separating plane if the old triangle contains a point more
    // than .001 cm inside the convex. Prove this with four actual
    // supports. Never rely on cooked plane offsets at a bevel.
    mutable TOptional<V> InsidePivot;
    bool EnclosesPatch(TConstArrayView<V> Patch,V ContactSample) const
    {
        if(Faces.IsEmpty()) return false;
        if(!InsidePivot) {
            V Sum=V::ZeroVector;
            for(const auto& P:Corners) Sum+=V(P);
            InsidePivot=Sum/Corners.Num();
        }
        const V Hub=*InsidePivot;
        auto Inside=[&](V P) {
            // Trace out from a convex combination of vertices. These
            // planes only nominate the face. A miss takes the full test.
            const FFace* Front=nullptr;
            double Best=DBL_MAX;
            for(const FFace& F:Faces) {
                const double Gap=(V(F.Origin)-P)|V(F.Normal);
                if(Gap<=.002) return false;
                const double Depth=(V(F.Origin)-Hub)|V(F.Normal);
                if(Depth>0.&&(!Front||Gap<Best*Depth)) {Best=Gap/Depth; Front=&F;}
            }
            if(!Front) return false;
            // Each tetrahedron lies inside the hull. A strict interior
            // margin on all four sides covers every normalized search
            // direction, including edges that don't meet this face.
            auto Clear=[&](V A,V B,V C,V D) {
                const V N=((B-A)^(C-A)).GetSafeNormal();
                const double Side=(P-A)|N;
                return FMath::Abs(Side)>.002&&Side*((D-A)|N)>0.;
            };
            const V A=V(Corners[Front->First]);
            for(int j=2;j<Front->Count;++j) {
                const V B=V(Corners[Front->First+j-1]),C=V(Corners[Front->First+j]);
                if(Clear(A,B,C,Hub)&&Clear(A,B,Hub,C)&&Clear(A,C,Hub,B)&&Clear(B,C,Hub,A)) return true;
            }
            return false;
        };
        if(Inside((Patch[0]+Patch[1]+Patch[2])/3.)||Inside(Patch[0])||Inside(Patch[1])||Inside(Patch[2])) return true;
        // A narrow rolling shaft can pierce a long face between all
        // four samples. The distance search supplies another point on
        // the old triangle. Only the same strict tetrahedron can prove
        // that no cooked separating axis will support it.
        return Inside(ContactSample);
    }

    double PhiWithNormal(const Point& P,Point& Normal) const
    {
        int Leading;
        double Unused=0.;
        const double Gap=FindPlane<false>(P,Leading,Unused);
        return Project(P,Normal,Leading,Gap);
    }

    // The next simplex update is the midpoint of the final bracket.
    // Reuse only its strict plane. Recompute the signed distance and
    // finite polygon projection, including the cap and bevel tests.
    double PhiAtMidpoint(const Point& P,Point& Normal,int Leading) const
    {
        if(Leading==INDEX_NONE||Packets.IsEmpty()||Faces.Num()>=Dense)
            return PhiWithNormal(P,Normal);
        return Project(P,Normal,Leading,Distance(P,Leading));
    }

    // At this midpoint Leading already beats every other plane by Guard.
    // A rival that trails it at the retained endpoint too cannot win
    // inside that interval. Keep ties and all possible challengers.
    uint32 Contenders(const Point& Other,int Leading,double Guard) const
    {
        const double Cut=Distance(Other,Leading)-Guard;
        const auto Floor=VectorSetFloat1(Cut);
        const auto X=VectorSetFloat1(Other.X),Y=VectorSetFloat1(Other.Y),Z=VectorSetFloat1(Other.Z);
        uint32 Bits=1u<<Leading;
        int Base=0;
        for(const auto& Group:Packets) {
            const auto D=Group.Distances(X,Y,Z);
            Bits|=uint32(VectorMaskBits(VectorCompareGE(D,Floor)))<<Base;
            Base+=4;
        }
        for(;Base<Faces.Num();++Base) if(Distance(Other,Base)>=Cut) Bits|=1u<<Base;
        return Bits;
    }

    // Differences of signed plane distances are affine along this chord.
    // Once both ends of a bisection interval strictly prefer the same
    // plane, every remaining midpoint does too. Only skip the plane
    // search. A foot can still slide over any of its edges or vertices.
    double PhiOnChord(const Point& P,Point& Normal,V Origin,V Direction,
                      double Lo,double Hi,int (&Ends)[2],uint32& Rivals) const
    {
        if(Ends[0]!=INDEX_NONE&&Ends[0]==Ends[1])
            return Project(P,Normal,Ends[0],Distance(P,Ends[0]));
        if(Rivals) {
            // Visit in cooked order, re-evaluating the exact distance,
            // finite polygon projection and derivative at every sample.
            int Face=int(FMath::CountTrailingZeros(Rivals));
            double Best=Distance(P,Face);
            for(uint32 Bits=Rivals&(Rivals-1);Bits;Bits&=Bits-1) {
                const int Index=int(FMath::CountTrailingZeros(Bits));
                const double D=Distance(P,Index);
                if(D>Best) {Best=D;Face=Index;}
            }
            return Project(P,Normal,Face,Best);
        }
        int Leading;
        double Second=-DBL_MAX;
        const double Gap=FindPlane<true>(P,Leading,Second);
        const double Phi=Project(P,Normal,Leading,Gap);
        const int Upper=(Direction|V(Normal))>0.;
        // Leave room for errors in both the dot products and the rounded
        // evaluation of Origin + Direction*T. A near tie is never evidence.
        const double Guard=1.e-11*(1.+Magnitude+Origin.GetAbsMax()+Direction.GetAbsMax());
        const double Lead=Gap-Second-Guard;
        const bool Local=Radius2>0.;
        if(Lead<=0.||(Local&&Guard>1.e-10*(1.+Anchor.GetAbsMax()+Magnitude))) {
            Ends[Upper]=INDEX_NONE;
            return Phi;
        }
        Ends[Upper]=Leading;
        // A monotone search can keep one end unsampled. Unit normals can
        // close at most twice the distance from the midpoint to that end.
        // On a dense hull the entire interval must stay in the local ball.
        if(Ends[1-Upper]!=Leading&&Lead*Lead>1.00001*Direction.SizeSquared()*FMath::Square(Hi-Lo)&&
           (!Local||Point::DistSquared(Anchor,Origin+Direction*(Upper?Lo:Hi))<=Radius2))
            Ends[1-Upper]=Leading;
        // A zero gap can substitute a box normal and reverse the split.
        // On the third split seven samples may use this one certificate.
        else if(Ends[1-Upper]!=Leading&&Hi-Lo==.25&&Phi!=0.&&!Packets.IsEmpty()&&Faces.Num()<=32) {
            Rivals=Contenders(Origin+Direction*(Upper?Lo:Hi),Leading,Guard);
            if(!(Rivals&(Rivals-1))) Ends[1-Upper]=Leading;
        }
        return Phi;
    }

    double Project(const Point& P,Point& Normal,int Leading,double Gap) const
    {
        const auto& Side=Faces[Leading];
        Normal=Side.Normal;
        if(Gap<0.) return Gap;
        const Point Foot=P-Gap*Normal;
        if(Foot==P) return Gap;
        const Point* Fan=Corners.GetData()+Side.First;
        // Nearby samples often land on the same triangle of a cap.
        // Only a zero distance can win out of order. An edge hit still
        // competes with every triangle in the original Chaos order.
        const int Hint=Side.LastInterior;
        Point Nearest=Fan[0],Candidate=Fan[0];
        double Best=DBL_MAX;
        if(Hint>2) {
            Candidate=Chaos::FindClosestPointOnTriangle(Foot,Fan[0],Fan[Hint-1],Fan[Hint],P);
            if(Candidate==Foot) {Nearest=Foot; Best=0.;}
        }
        for(int j=2;Best>0.&&j<Side.Count;++j) {
            const Point Q=Hint>2&&Hint==j?Candidate:Chaos::FindClosestPointOnTriangle(Foot,Fan[0],Fan[j-1],Fan[j],P);
            const double D=(Q-Foot).Size();
            if(D<Best) {Best=D; Nearest=Q;}
            // Chaos returns Foot itself inside a triangle. Later fan
            // triangles cannot improve on zero or win a tie.
            if(D==0.) {Side.LastInterior=j; break;}
        }
        const Point Offset=P-Nearest;
        const double Length=Offset.Size();
        if(Length<=UE_SMALL_NUMBER) return Scaled?Gap:Length;
        Normal=Offset/Length;
        return Length;
    }
};

// Chaos already scaled the current hull. Only the ratio of the two slot
// scales belongs in the map from that hull to the old world pose.
struct FLimbMotion
{
    FTransform Start,End;

    FLimbMotion(FTransform Old,FTransform Now):Start(Old),End(Now)
    {
        Start.SetScale3D(Old.GetScale3D()/Now.GetScale3D());
        End.SetScale3D(V::OneVector);
    }

    FTransform At(double T) const
    {
        return FTransform(FQuat::Slerp(Start.GetRotation(),End.GetRotation(),T),
            FMath::Lerp(Start.GetLocation(),End.GetLocation(),T),
            FMath::Lerp(Start.GetScale3D(),End.GetScale3D(),T));
    }

    // Rotation coefficients depend on the receiver, not the triangle.
    // Keep each rate in the same precision as the direct chord test.
    struct FChordTurn {
        V Axis;
        bool Rigid;
        double S=0.,Rate=0.,Change=0.;
        explicit FChordTurn(const FLimbMotion& Path) {
            const FQuat Delta=Path.End.GetRotation()*Path.Start.GetRotation().Inverse();
            Axis=V(Delta.X,Delta.Y,Delta.Z); // world axis times sin(half angle)
            Rigid=Path.Start.GetScale3D()==V::OneVector&&
                FMath::Abs(Path.Start.GetRotation().SizeSquared()-1.)<1.e-12&&FMath::Abs(Path.End.GetRotation().SizeSquared()-1.)<1.e-12;
            if(!Rigid) return;
            // Slerp uses a normalized linear blend above cosine .9999.
            // There the squared quaternion norm d=1-2t(1-t)(1-c) is at
            // least (1+c)/2. Angular rate is 2s/d. Bound its derivative
            // with |d'| <= 2(1-c). Both coefficients below divide out s,
            // already in Axis. Leave rounding room at the branch boundary.
            const double C=FMath::Min(1.,FMath::Abs(Delta.W));
            S=Axis.Size();
            const bool Blend=C>=.999899;
            Rate=Blend?4./(1.+C):2.*FMath::Acos(C)/S;
            Change=Blend?16.*(1.-C)/FMath::Square(1.+C):0.;
        }
    };

    // One synchronous visit to a moving receiver evaluates many skin
    // triangles at the same times. Reuse receiver motion only. A slot
    // collision recomputes At, never samples an adjacent time.
    struct FKnots {
        explicit FKnots(const FLimbMotion* Source):Motion(Source) {}
        const FLimbMotion* const Motion;
        TOptional<FChordTurn> Curve;
        double Turn=-1.;

        const FChordTurn& Rotation() {
            if(!Curve) Curve.Emplace(*Motion);
            return *Curve;
        }
        double Angle() {
            if(Turn<0.) Turn=Motion->Start.GetRotation().AngularDistance(Motion->End.GetRotation());
            return Turn;
        }
        struct FSample { double Time=-1.; FTransform Frame{NoInit}; };
        FSample Slots[16];
        // Scratch for a single triangle. ChordBend overwrites all six
        // endpoints before the interval scan, even on a release or refit.
        struct FEnds { V Old,Next; };
        FEnds Triangle[3];

        const FTransform& Get(double T) {
            FSample& Knot=Slots[FMath::RoundToInt(T*(UE_ARRAY_COUNT(Slots)-1))];
            if(Knot.Time!=T) {
                Knot.Frame=Motion->At(T);
                Knot.Time=T;
            }
            return Knot.Frame;
        }
    };

    FBox Swept(const FBox& Bounds) const
    {
        FBox Both=Bounds.TransformBy(Start);
        Both+=Bounds.TransformBy(End);
        // The chord error is at most 1/8 the maximum second derivative
        // of a corner on this rotation and linear stretch.
        const double Turn=Start.GetRotation().AngularDistance(End.GetRotation());
        const V Extent=Bounds.Min.GetAbs().ComponentMax(Bounds.Max.GetAbs());
        const V Scale=Start.GetScale3D();
        const double Radius=(Extent*Scale.GetAbs().ComponentMax(V::OneVector)).Size();
        const double Stretch=(Extent*(Scale-V::OneVector)).Size();
        return Both.ExpandBy(.125*Turn*(Turn*Radius+2.*Stretch));
    }

    // Bounds on the first and second derivative of an interpolated
    // vertex in receiver coordinates. Translation alone has zero bend.
    struct FTravel {double Speed,Bend;};
    FTravel Travel(double Radius,double Stroke,FKnots* Knots=nullptr) const
    {
        check(!Knots||Knots->Motion==this);
        const double Turn=Knots?Knots->Angle():Start.GetRotation().AngularDistance(End.GetRotation());
        const V Scale=Start.GetScale3D();
        const double Min=FMath::Min(1.,Scale.GetMin());
        const double Stretch=(Scale-V::OneVector).GetAbsMax()/Min;
        const double Speed=(Stroke+Turn*Radius+Stretch*Radius)/Min;
        return {Speed,Turn*(2.*Stroke+Turn*Radius)/Min+2.*Stretch*Speed};
    }

    // A closing fold pressed against a loose plate can draw towards
    // the trunk along the underside. Pay for that slide with the part
    // of this stroke lost to contact. Stop as soon as the rim clears.
    V Peel(const FBox& Bounds,V From,V To,V Core,V Normal,double Push) const
    {
        const V Seat=To+Normal*Push;
        if(((Core-Seat)|Normal)>=0.||Start.GetScale3D()!=V::OneVector) return V::ZeroVector;
        const V Pull=V::VectorPlaneProject(Core-Seat,Normal);
        const double Turn=Start.GetRotation().AngularDistance(End.GetRotation());
        if(Turn>=UE_DOUBLE_PI/3.||Pull.IsNearlyZero()) return V::ZeroVector;
        // A tangent of the final pose alone could re-enter a turning
        // plate. Tip the draw away by the full angle of this stroke.
        // Its projection on every intermediate support stays positive.
        const V Ray=Pull.GetSafeNormal()*FMath::Cos(Turn)+Normal*FMath::Sin(Turn);
        const V Half=Bounds.GetExtent()+V(.22),P=Seat-Bounds.GetCenter();
        double Travel=DBL_MAX;
        for(int i=0;i<3;++i) {
            if(FMath::Abs(Normal[i])==Normal.GetAbsMax()) continue;
            if(FMath::Abs(P[i])>=Half[i]) return V::ZeroVector;
            if(FMath::Abs(Ray[i])<UE_DOUBLE_SMALL_NUMBER) continue;
            const double Edge=FMath::Sign(Ray[i])*Half[i];
            if((Pull[i]+P[i]-Edge)*Ray[i]>0.&&(Core[i]-Bounds.GetCenter()[i]-Edge)*Ray[i]>0.)
                Travel=FMath::Min(Travel,(Edge-P[i])/Ray[i]);
        }
        // Returning towards the old point can shorten a long stroke
        // while pulling the fold all the way back across the plate.
        // Only the blocked part can pay for sliding to that edge.
        if(Travel==DBL_MAX||Travel>Push) return V::ZeroVector;
        const V Slip=Ray*Travel;
        return V::DistSquared(Seat+Slip,From)<=V::DistSquared(To,From)?Slip:V::ZeroVector;
    }

    // A round jacket does not carry a nearby patch of flesh around its
    // axis when it rolls. Use the actual axis and an enclosing round
    // section to obtain one contact plane for the entire stroke. The
    // normal lives in world space. Only the ends can tilt into that plane.
    bool HoldShaft(const FBox& Bounds,TConstArrayView<V> From,TConstArrayView<V> To,FSkinPlane& Result) const
    {
        const V Extent=Bounds.Min.GetAbs().ComponentMax(Bounds.Max.GetAbs());
        const double Radius=FMath::Max(Extent.X,Extent.Y);
        const double Half=Extent.Z;
        FQuat Delta=Start.GetRotation().Inverse()*End.GetRotation();
        if(Delta.W<0.) Delta=Delta*(-1.);
        const V Omega=Delta.ToRotationVector();
        const double Tilt=(Omega^Up).Size();
        // End-over-end tumbles need the curved sweep below.
        if(Tilt>FMath::Abs(Omega.Z)) return false;
        struct FJacket {
            double Half,Radius;
            double PhiWithNormal(V Point,Chaos::FVec3& Normal) const {
                Point.Z-=FMath::Clamp(Point.Z,-Half,Half);
                const double Length=Point.Size();
                Normal=Length>1.e-9?Point/Length:V::ForwardVector;
                return Length-Radius;
            }
        };
        const FJacket Jacket{Half,Radius};
        TArray<V,TInlineAllocator<48>> Endpoints;
        Endpoints.Reserve(To.Num());
        for(V P:To) Endpoints.Add(Delta.RotateVector(P));
        FSkinPlane Wall;
        if(!HoldSkinPatch(Jacket,Bounds.ExpandBy(Radius),From,Endpoints,Wall)) return false;
        const V Axis=Delta.UnrotateVector(Wall.Normal);
        // For each endpoint bound its advance along the original
        // contact normal per fraction of the step. On an interval of
        // width dt, the maximum chord error divided by t is bounded
        // by half the acceleration times dt, including t approaching 0.
        constexpr int Segments=12;
        double Rate=0.;
        for(int i=1;i<=Segments;++i) {
            const double T=double(i)/Segments;
            const V Along=FQuat::Slerp(FQuat::Identity,Delta,T).GetAxisZ();
            Rate=FMath::Max(Rate,(FMath::Abs(Wall.Normal|Along)-FMath::Abs(Wall.Normal.Z))/T);
        }
        Result={Axis,Wall.Height+Half*FMath::Min(Tilt,Rate+.5*Omega.Size()*Tilt/Segments)};
        return true;
    }

    // In a rigid receiver's rotating frame a straight stroke p(t)
    // has acceleration R^-1(w x (w x p) - 2 w x p' - w' x p).
    // Only motion perpendicular to the rotation axis contributes.
    // |axis x p| is convex in t, hence bounded by the two endpoints.
    double ChordBend(TConstArrayView<V> From,TConstArrayView<V> To,FBox& Relative,double& RadiusSq,FKnots* Knots=nullptr) const
    {
        check(!Knots||Knots->Motion==this);
        const FChordTurn Arc=Knots?Knots->Rotation():FChordTurn(*this);
        const V Axis=Arc.Axis;
        const bool Rigid=Arc.Rigid;
        auto* World=Knots&&From.Num()==3?Knots->Triangle:nullptr;
        double OrbitSq=0.,StrokeSq=0.;
        for(int i=0;i<From.Num();++i) {
            const V A=Start.TransformVector(From[i]),B=End.TransformVector(To[i]);
            // Same scale and rotation as TransformPosition. Add the
            // translation once instead of at every recursive split.
            if(World) World[i]={A+Start.GetTranslation(),B+End.GetTranslation()};
            Relative+=A; Relative+=B;
            RadiusSq=FMath::Max3(RadiusSq,A.SizeSquared(),B.SizeSquared());
            if(Rigid) {
                OrbitSq=FMath::Max3(OrbitSq,(Axis^A).SizeSquared(),(Axis^B).SizeSquared());
                StrokeSq=FMath::Max(StrokeSq,(Axis^(B-A)).SizeSquared());
            } else StrokeSq=FMath::Max(StrokeSq,V::DistSquared(A,B));
        }
        if(!Rigid) return Travel(FMath::Sqrt(RadiusSq),FMath::Sqrt(StrokeSq),Knots).Bend;
        return (2.*Arc.Rate*FMath::Sqrt(StrokeSq)+(Arc.S*Arc.Rate*Arc.Rate+Arc.Change)*FMath::Sqrt(OrbitSq))*1.0000001;
    }

    // From and To are already in the two different receiver frames.
    // For translation this is the exact original swept convex test.
    // For rotation or stretch, limit the chord error to 0.02 cm.
    template<class Convex>
    bool Hold(const Convex& Hull,const FBox& Bounds,
              TConstArrayView<V> From,TConstArrayView<V> To,FSkinPlane& Result,
              TArrayView<double> CornerPush={},TConstArrayView<FSkinPlane> Planes={},
              double Clearance=FSkinPlane::Clearance,FKnots* Knots=nullptr) const
    {
        check(!Knots||Knots->Motion==this);
        check(CornerPush.IsEmpty()||CornerPush.Num()==To.Num());
        double RadiusSq=0.;
        FBox Relative(ForceInit);
        const double Bend=ChordBend(From,To,Relative,RadiusSq,Knots);
        const int Steps=FMath::CeilToInt(FMath::Sqrt(Bend/.16));
        if(Steps<=1) {
            if(!HoldSkinPatch(Hull,Bounds,From,To,Result,Clearance)) return false;
            for(int i=0;i<CornerPush.Num();++i)
                CornerPush[i]=FMath::Max(.0,Result.Height-(To[i]|Result.Normal));
            return true;
        }
        // Every point in the true path is in Relative. Bound the old
        // solver's chord hull too. Express both ends of a substep in
        // its midpoint frame: rotation and stretch displace either by
        // at most half a step times the maximum frame derivative.
        const V Extent=Bounds.Min.GetAbs().ComponentMax(Bounds.Max.GetAbs());
        const V Stretch=Start.GetScale3D();
        const double Outer=(Extent*Stretch.ComponentMax(V::OneVector)).Size();
        const double Turn=Knots?Knots->Angle():Start.GetRotation().AngularDistance(End.GetRotation());
        const double Speed=Turn*FMath::Max(1.,Stretch.GetMax())+(Stretch-V::OneVector).GetAbsMax();
        const double Slack=.5*Speed*FMath::Sqrt(RadiusSq)/(Steps*FMath::Min(1.,Stretch.GetMin()));
        if(Relative.ComputeSquaredDistanceToPoint(V::ZeroVector)>FMath::Square(Outer+Slack+.001)) return false;

        auto Sample=[&](double T) {return Knots?Knots->Get(T):At(T);};
        const auto* World=Knots&&From.Num()==3?Knots->Triangle:nullptr;
        auto Scan=[&](auto&& Self,int Lo,int Hi,TConstArrayView<V> Prior,TConstArrayView<V> Now)->bool {
            // The six endpoints and the bend bound contain every
            // interpolated triangle. A free interval beside the bevel
            // of a rolling shaft can still be inside its axis-aligned
            // box. Keep the same 0.22 cm allowance as HoldSkinPatch.
            const double Pad=Hi-Lo==1?0.:.125*Bend*FMath::Square(double(Hi-Lo)/Steps);
            if(Hi-Lo>1) {
                const FBox Arc=FBox(Prior.GetData(),Prior.Num())+FBox(Now.GetData(),Now.Num());
                if(!Arc.ExpandBy(Pad+.001).Intersect(Bounds)) return false;
            }
            for(const auto& Face:Planes) {
                const double Threshold=Face.Height+Pad+.221;
                bool Clear=true;
                for(int i=0;i<Prior.Num();++i) {
                    if((Prior[i]|Face.Normal)<=Threshold||(Now[i]|Face.Normal)<=Threshold) {
                        Clear=false;
                        break;
                    }
                }
                if(Clear) return false;
            }
            if(Hi-Lo==1) {
                FSkinPlane Hit;
                if(!HoldSkinPatch(Hull,Bounds,Prior,Now,Hit,Clearance)) return false;
                // A grazing touch on one chord can mask a deeper entry
                // later in the stroke. Carry the local tangent across the
                // remaining knots. Each end displacement contributes t
                // times its projection onto the rotating support normal.
                if(Hi<Steps&&Turn*(Steps-Lo)/Steps<UE_DOUBLE_PI/3.&&Stretch==V::OneVector) {
                    const V Axis=End.TransformVectorNoScale(Hit.Normal);
                    double Level=-DBL_MAX;
                    for(double& D:CornerPush) D=.0;
                    for(int j=Hi;j<=Steps;++j) {
                        const double U=double(j)/Steps;
                        const FQuat Q=Knots?Knots->Get(U).GetRotation():FQuat::Slerp(Start.GetRotation(),End.GetRotation(),U);
                        const V N=Q.RotateVector(Hit.Normal);
                        const V A=Start.InverseTransformVectorNoScale(N);
                        const V B=End.InverseTransformVectorNoScale(N);
                        for(int i=0;i<To.Num();++i) {
                            const double Missing=Hit.Height-FMath::Lerp(From[i]|A,To[i]|B,U);
                            if(Missing>.00001) {
                                // All three corners must clear the same rotating
                                // plane at every knot. A corner that already
                                // clears it need not follow another corner's
                                // longer retreat in the final pose.
                                const double Push=Missing/(U*(N|Axis));
                                Level=FMath::Max(Level,(To[i]|Hit.Normal)+Push);
                                if(!CornerPush.IsEmpty()) CornerPush[i]=FMath::Max(CornerPush[i],Push);
                            }
                        }
                    }
                    if(Level!=-DBL_MAX) {
                        Result={Hit.Normal,Level};
                        return true;
                    }
                }
                const double T=double(Hi)/Steps;
                const FTransform Receiving=Sample(T);
                // A correction of the final vertex appears at this
                // contact in proportion to the elapsed frame fraction.
                const V Gradient=End.InverseTransformVectorNoScale(
                    Receiving.TransformVectorNoScale(Hit.Normal/Receiving.GetScale3D()));
                const double Scale=Gradient.Size();
                Result={Gradient/Scale,-DBL_MAX};
                for(int i=0;i<From.Num();++i) {
                    const double Gap=Hit.Height-(Now[i]|Hit.Normal);
                    if(!CornerPush.IsEmpty()) CornerPush[i]=FMath::Max(.0,Gap/(Scale*T));
                    if(Gap>0.) Result.Height=FMath::Max(Result.Height,(To[i]|Result.Normal)+Gap/(Scale*T));
                }
                return true;
            }
            // Same sample indices and same chronological order as a
            // linear scan. The error bound encloses every intermediate
            // vertex and therefore each substep convex hull.
            const int Mid=Lo+(Hi-Lo)/2;
            const double T=double(Mid)/Steps;
            const FTransform Receiving=Sample(T);
            TArray<V,TInlineAllocator<48>> Between;
            Between.Reserve(From.Num());
            for(int i=0;i<From.Num();++i) {
                const V A=World?World[i].Old:Start.TransformPosition(From[i]);
                const V B=World?World[i].Next:End.TransformPosition(To[i]);
                Between.Add(Receiving.InverseTransformPosition(FMath::Lerp(A,B,T)));
            }
            return Self(Self,Lo,Mid,Prior,Between)||Self(Self,Mid,Hi,Between,Now);
        };
        TArray<V,TInlineAllocator<48>> Last;
        const FTransform Final=Sample(1.);
        Last.Reserve(To.Num());
        for(int i=0;i<To.Num();++i)
            Last.Add(Final.InverseTransformPosition(World?World[i].Next:End.TransformPosition(To[i])));
        return Scan(Scan,0,Steps,From,Last);
    }

    // The ankle translates every point by one common displacement.
    // On a turning receiver the most obstructed trajectory need not
    // finish nearest the plane. Using one point's required endpoint
    // height at another point adds the pad's projected width twice.
    template<class Convex>
    double HoldPad(const Convex& Hull,const FBox& Bounds,TConstArrayView<V> From,TConstArrayView<V> To,
                   FSkinPlane& Wall,int& Deepest,TArray<double>& Advances,double Clearance,int ClosingTip=INDEX_NONE) const
    {
        Advances.SetNumUninitialized(To.Num(),EAllowShrinking::No);
        if(!Hold(Hull,Bounds,From,To,Wall,Advances,{},Clearance)) {
            // A rim can lie inside the bend between heel and calf.
            // The three band centres then lack a common tangent even
            // though the two links started clear. Require a real cut
            // through one of those links before redirecting the ankle.
            if(From.Num()==3&&To.Num()==3&&ClosingTip==INDEX_NONE) for(int j=0;j<2;++j) {
                const auto Aim=To.Slice(j,2);
                if(!Bounds.Intersect(FBox(Aim.GetData(),2))) continue;
                FSkinPlane Link;
                double Move[2]{};
                if(!Hold(Hull,Bounds,From.Slice(j,2),Aim,Link,Move,{},Clearance)) continue;
                V Witness;
                auto Cut=[&](V A,V B){return ProbeTriangle(Hull,A,B,B,Witness,.001)>.001;};
                if(!Cut(Aim[0],Aim[1])||Cut(From[0],From[1])||Cut(From[1],From[2])) continue;
                const double Push=FMath::Max(Move[0],Move[1]);
                const V Shift=Link.Normal*Push;
                // The same translation must still clear both moving
                // spans. Do not spend a second stroke on the neighbour.
                const V Next[]={To[0]+Shift,To[1]+Shift,To[2]+Shift};
                FSkinPlane Check;
                if(Hold(Hull,Bounds,From.Slice(0,2),MakeArrayView(Next,2),Check,{},{},0.)||
                   Hold(Hull,Bounds,From.Slice(1,2),MakeArrayView(Next+1,2),Check,{},{},0.)) continue;
                Wall=Link;
                for(double& D:Advances) D=0.;
                Advances[j]=Move[0];Advances[j+1]=Move[1];
                Deepest=Move[0]>=Move[1]?j:j+1;
                return Push;
            }
            // A heel folded around a plate can lack a shared tangent.
            // Arrest the ankle only at the toe that actually swept into
            // this finite face. Other toes keep their local skin slide.
            if(!From.IsValidIndex(ClosingTip)||!To.IsValidIndex(ClosingTip)) return 0.;
            for(double& Shift:Advances) Shift=0.;
            if(!Hold(Hull,Bounds,From.Slice(ClosingTip,1),To.Slice(ClosingTip,1),Wall,
                     MakeArrayView(Advances.GetData()+ClosingTip,1),{},Clearance)) return 0.;
            Deepest=ClosingTip;
            return Advances[Deepest];
        }
        Deepest=0;
        for(int i=1;i<Advances.Num();++i) if(Advances[i]>Advances[Deepest]) Deepest=i;
        // The pad can slide across a rolling forearm. A tangent fixed to
        // the bone would carry the opposite edge of a wide sole along
        // with that roll. Also try a normal fixed in world space.
        const auto* Bone=Hull.template GetObject<Chaos::FCapsule>();
        if(!Bone) return Advances[Deepest];
        const FChordTurn Arc(*this);
        if(!Arc.Rigid||Arc.S==0.) return Advances[Deepest];
        const FQuat Relative=Start.GetRotation().Inverse()*End.GetRotation();
        TArray<V> Straight;
        Straight.Reserve(To.Num());
        for(V P:To) Straight.Add(Relative.RotateVector(P));
        FSkinPlane Fixed{V::ZeroVector,-DBL_MAX};
        HoldSkinPatch(Hull,Bounds,From,Straight,Fixed,Clearance);
        if(Fixed.Height==-DBL_MAX) return Advances[Deepest];
        // In the translating frame, each endpoint of the capsule stem
        // can advance at most |omega x endpoint| per unit of stroke.
        // The caps' radius never changes. If the old skin clears this
        // support and the new one clears its travel bound, linear
        // interpolation separates the whole patch for every fraction.
        const V A(Bone->GetX1f()),B(Bone->GetX2f());
        const double Level=FMath::Max(A|Fixed.Normal,B|Fixed.Normal)+Bone->GetRadiusf();
        for(V P:From) if((P|Fixed.Normal)<Level) return Advances[Deepest];
        const V Axis=Start.InverseTransformVectorNoScale(Arc.Axis);
        const double Rise=Arc.Rate*FMath::Max((Axis^A).Size(),(Axis^B).Size());
        const FSkinPlane Guide{Relative.UnrotateVector(Fixed.Normal),FMath::Max(Level,Fixed.Height)+Rise};
        int Corner=0;
        for(int i=1;i<To.Num();++i) if(((To[i]-To[Corner])|Guide.Normal)<0.) Corner=i;
        if(Guide.Height-(To[Corner]|Guide.Normal)<Advances[Deepest]) {
            Wall=Guide;
            Deepest=Corner;
            for(int i=0;i<To.Num();++i) Advances[i]=FMath::Max(.0,Wall.Height-(To[i]|Wall.Normal));
        }
        return Advances[Deepest];
    }

    // At a thin fixed edge the descending fold can reach both faces.
    // Choose the support on the side carrying the body. Roll it about
    // the lip only as far as the last corner of the old triangle allows.
    // A prior point already behind the lip prevents this handoff.
    static bool FoldOverRim(const FBox& Bounds,const V (&Old)[3],const V (&Aim)[3],
                           V Core,double Draw,FSkinPlane& Wall)
    {
        const V Extent=Bounds.GetExtent(),Mid=Bounds.GetCenter();
        const int Thin=Extent.X==Extent.GetMin()?0:Extent.Y==Extent.GetMin()?1:2;
        if(2.*Extent[Thin]>Draw||FMath::Abs(Core[Thin]-Mid[Thin])<=Extent[Thin]) return false;
        V Near=V::ZeroVector;
        Near[Thin]=FMath::Sign(Core[Thin]-Mid[Thin]);
        for(int i=0;i<3;++i) if(i!=Thin) for(double Side:{1.,-1.}) {
            V Cap=V::ZeroVector;
            Cap[i]=Side;
            const V Rim=Mid+Near*Extent[Thin]+Cap*Extent[i];
            if(((Core-Rim)|Cap)>=0.) continue;
            double Turn=1.;
            bool Crossing=false;
            for(int j=0;j<3;++j) {
                const double Outside=(Old[j]-Rim)|Near;
                if(Outside>=0.) continue;
                const double Above=(Old[j]-Rim)|Cap;
                if(Outside<-Draw||Above<=0.) {Turn=0.;break;}
                Turn=FMath::Min(Turn,Above/(Above-Outside));
                Crossing|=((Aim[j]-Rim)|Cap)<0.;
            }
            if(!Crossing||Turn<=0.) continue;
            const V Axis=FMath::Lerp(Cap,Near,Turn).GetSafeNormal();
            const double Height=Rim|Axis;
            // Corners on the approaching side can be below this rim.
            // Retain the original constraint unless all three clear.
            bool Clear=true;
            for(V P:Old) if((P|Axis)<Height-1.e-7) Clear=false;
            if(!Clear) continue;
            Wall={Axis,Height};
            return true;
        }
        return false;
    }

    // A lifted patch can pass the thickness while both ends of its
    // stroke still lie inside the same lip. A single tilted support
    // then costs less than catching the skin on the broad face. Keep
    // the whole chord outside, including rotation after correction.
    bool LiftedLip(const FBox& Bounds,const V (&Old)[3],const V (&Aim)[3],double Draw,
                   FSkinPlane& Wall,double (&Press)[3],FKnots& Knots) const
    {
        const V Mid=Bounds.GetCenter(),Half=Bounds.GetExtent();
        const int Thin=Half.X==Half.GetMin()?0:Half.Y==Half.GetMin()?1:2;
        if(2.*Half[Thin]>Draw||Start.GetScale3D()!=V::OneVector||FMath::Abs(Wall.Normal[Thin])<1.-1.e-8) return false;
        V Face=V::ZeroVector;
        Face[Thin]=FMath::Sign(Wall.Normal[Thin]);
        double Radius=0.,Span=0.;
        for(int j=0;j<3;++j) {
            if(((Aim[j]-Mid)|Face)>=-Half[Thin]||Wall.Height-(Aim[j]|Wall.Normal)<=Draw) return false;
            Radius=FMath::Max3(Radius,Old[j].Size(),Aim[j].Size());
            Span=FMath::Max(Span,V::Dist(Start.TransformVector(Old[j]),End.TransformVector(Aim[j])));
        }
        const double Pad=FSkinPlane::Clearance+.125*Travel(Radius+Draw,Span+Draw,&Knots).Bend;
        const FSkinPlane Broad{Face,(Mid|Face)+Half[Thin]+Pad};
        for(int i=0;i<3;++i) if(i!=Thin) {
            V Side=V::ZeroVector;
            Side[i]=FMath::Sign(Aim[0][i]-Mid[i]);
            const double Height=(Mid|Side)+Half[i];
            if(Side[i]==0.||(Aim[0]|Side)<Height-Draw) continue;
            const auto Rim=Broad.RollToward({Side,Height+Pad},Old[0],Old[1],Old[2]);
            double Cost[3];
            bool Reach=true;
            for(int j=0;j<3;++j) {
                Cost[j]=Rim.Height-(Aim[j]|Rim.Normal);
                Reach&=Cost[j]>.001&&Cost[j]<=Draw&&(Old[j]|Rim.Normal)>=Rim.Height-1.e-8&&
                    FMath::Max(Old[j]|Side,Aim[j]|Side)<=Height&&(Aim[j]|Side)>=Height-Draw;
            }
            if(!Reach) continue;
            Wall=Rim;
            for(int j=0;j<3;++j) Press[j]=Cost[j];
            return true;
        }
        return false;
    }

    // Maximum step along the rim that stays inside a strand's reach.
    // Even at full extension a movement back towards the other end
    // shortens it. An already overstretched strand can only relax.
    static double RimTravel(double Spare,double Along,double Limit) {
        if(Spare<0.) return FMath::Clamp(-Along,.0,Limit);
        if(Spare>=Limit*(Limit+2.*Along)) return Limit;
        return FMath::Max(.0,FMath::Sqrt(Spare+Along*Along)-Along);
    }

    // The projected free pose and the seated pose both satisfy all
    // fixed planes. The segment between them does too. Spend only
    // the slack left by neighbours still carrying a separate load.
    template<class Neighbours>
    static V ReleaseSeat(V Pressed,V Free,Neighbours&& Visit)
    {
        const V Step=Free-Pressed;
        const double Distance=Step.Size();
        if(Distance<.001) return Free;
        const V Axis=Step/Distance;
        double Travel=Distance;
        Visit([&](V Peer,double Limit2) {
            const V Edge=Pressed-Peer;
            if(V::DistSquared(Free,Peer)>Limit2)
                Travel=RimTravel(Limit2-Edge.SizeSquared(),Edge|Axis,Travel);
        });
        return Travel<Distance?Pressed+Axis*Travel:Free;
    }

    static double WireTravel(V Taken,V Axis,double Draw,double Request) {
        // A second lead, or another turn of the same one, cannot
        // spend the transverse draw again. Keep the longest admissible
        // part of this normal displacement. Steel may already have
        // pushed farther, in which case only relaxation is possible.
        return RimTravel(Draw*Draw-Taken.SizeSquared(),Taken|Axis,Request);
    }

    // View the swept triangle along the lip. The receiver is inside
    // the negative quadrant. When one corner is behind X and another
    // behind Y, their edge clears exactly while its determinant is
    // nonnegative. For linear strokes that is a quadratic in time.
    // Enlarge both faces by the rotation error of the entire chord.
    static bool ClearsLip(const V (&Old)[3],const V (&Aim)[3],int Moving,V Slip,V Lip,V Side,V Out,double Error)
    {
        FVector2D A[3],D[3];
        for(int i=0;i<3;++i) {
            const V X=Old[i]-Lip,Step=Aim[i]-Old[i]+(i==Moving?Slip:V::ZeroVector);
            A[i]={(X|Side)-Error,(X|Out)-Error};
            D[i]={Step|Side,Step|Out};
        }
        for(int i=0;i<3;++i) for(int j=0;j<3;++j) {
            double Lo=0.,Hi=1.;
            auto Behind=[&](double StartGap,double Rate) {
                if(Rate==0.) return StartGap<=0.;
                if(Rate>0.) Hi=FMath::Min(Hi,-StartGap/Rate);
                else Lo=FMath::Max(Lo,-StartGap/Rate);
                return Lo<=Hi;
            };
            if(!Behind(A[i].X,D[i].X)||!Behind(A[j].Y,D[j].Y)) continue;
            if(i==j) return false;
            const double P=D[j]^D[i],Q=(D[j]^A[i])+(A[j]^D[i]),R=A[j]^A[i];
            auto Cuts=[&](double T){return (P*T+Q)*T+R<0.;};
            if(Cuts(Lo)||Cuts(Hi)||(P>0.&&-Q>2.*P*Lo&&-Q<2.*P*Hi&&Cuts(-Q/(2.*P)))) return false;
        }
        return true;
    }

    // As a fold rounds a sheet, a fixed plane can pull the two
    // leading corners back under the rim. Guide the last one clear,
    // sharing the strain only if it cannot clear the rim on its own.
    // Each chord has its own plane supporting the same finite edge.
    bool SweepRim(const FBox& Bounds,const V (&Old)[3],const V (&Aim)[3],double Draw,
                  V& Axis,double (&Press)[3],const V* Used=nullptr,
                  TFunctionRef<double(int,V)> Slack=[](int,V){return 0.;}) const
    {
        const V Extent=Bounds.GetExtent(),Mid=Bounds.GetCenter();
        if(2.*Extent.GetMin()>Draw||Start.GetScale3D()!=V::OneVector) return false;
        const int Thin=Extent.X==Extent.GetMin()?0:Extent.Y==Extent.GetMin()?1:2;
        int Side=-1,Rear=-1;
        V Over=V::ZeroVector,Out=V::ZeroVector;
        for(int i=0;i<3;++i) if(i!=Thin) {
            const double Sign=FMath::Sign(Aim[0][i]-Mid[i]);
            int Tail=-1;
            bool Leading=false,InReach=true;
            for(int j=0;j<3;++j) {
                if(Sign*(Aim[j][i]-Mid[i])<Extent[i]-Draw) InReach=false;
                if(Sign*(Old[j][i]-Mid[i])<=Extent[i]) Tail=j;
                else Leading=true;
            }
            if(InReach&&Leading&&Tail>=0) {Side=i;Rear=Tail;Over[i]=Sign;break;}
        }
        if(Side<0) {
            // Entering lengthwise, all three points can start beyond
            // the end but slightly inside the sheet's thickness. Tilt
            // that support toward the near face before towing the
            // whole patch back by the length of the incoming stroke.
            if(Axis.GetAbsMax()<1.-1.e-8||FMath::Abs(Axis[Thin])>1.e-8||
               FMath::Min3(Press[0],Press[1],Press[2])<=Draw) return false;
            const FSkinPlane Cap{Axis,(Mid|Axis)+(Extent|Axis.GetAbs())+FSkinPlane::Clearance};
            Out[Thin]=FMath::Sign(Old[0][Thin]-Mid[Thin]);
            double Range=0.,Stroke=0.;
            for(int j=0;j<3;++j) {
                if((Old[j]|Axis)<Cap.Height||((Old[j]-Mid)|Out)<=0.||
                   (Aim[j]|Axis)>Cap.Height-Draw) return false;
                Range=FMath::Max3(Range,Old[j].Size(),Aim[j].Size());
                Stroke=FMath::Max(Stroke,V::Dist(Start.TransformVector(Old[j]),End.TransformVector(Aim[j])));
            }
            const auto Seat=Cap.RollToward({Out,(Mid|Out)+Extent[Thin]+FSkinPlane::Clearance},Old[0],Old[1],Old[2]);
            // Local chord error <= Bend*t*(1-t)/2. Pay it at the
            // arriving end, so the previous seat needs no extra room.
            const double Gap=.5*Travel(Range+Draw,Stroke+Draw).Bend;
            double Price[3];
            for(int j=0;j<3;++j) {
                Price[j]=Seat.Height+Gap-(Aim[j]|Seat.Normal);
                if(Price[j]<.001||Price[j]>Draw||
                   (Used&&(Used[j]+Seat.Normal*Price[j]).SizeSquared()>Draw*Draw)) return false;
            }
            Axis=Seat.Normal;
            for(int j=0;j<3;++j) Press[j]=Price[j];
            return true;
        }
        Out[Thin]=FMath::Sign(Old[Rear][Thin]-Mid[Thin]);
        const double Turn=Start.GetRotation().AngularDistance(End.GetRotation());
        if(Turn>=UE_DOUBLE_PI*.25) return false;
        // Below 45 degrees of turn the bisector projects
        // outward along both axes throughout the stroke.
        const V Diagonal=(Over+Out).GetSafeNormal();
        const V Direction=End.TransformVectorNoScale(Diagonal);
        // A welded corner may already have used nearly all its travel
        // clearing the adjacent face. Intersect the new stroke with
        // the original sphere of reach, as in the final strain check.
        double Room[3]={Draw,Draw,Draw};
        if(Used) for(int j=0;j<3;++j) {
            const double Along=Used[j]|Diagonal;
            const double Spare=Draw*Draw-Used[j].SizeSquared();
            const double Free=RimTravel(Spare,Along,Draw);
            // A joint can draw farther while every strand is slack.
            Room[j]=Free>=Draw?Draw:FMath::Max(Free,Slack(j,Diagonal));
        }
        V Begin[3],Finish[3];
        double Radius=0.,Span=0.;
        for(int j=0;j<3;++j) {
            Begin[j]=Start.TransformVector(Old[j]);
            Finish[j]=End.TransformVector(Aim[j]);
            Radius=FMath::Max3(Radius,Begin[j].Size(),Finish[j].Size());
            Span=FMath::Max(Span,V::Dist(Begin[j],Finish[j]));
        }
        // Concentrate the first chords near departure. Their widths
        // are at most 2/N. Include the whole allowed correction in
        // the angular error bound before choosing the support.
        const double Bend=Travel(Radius+Draw,Span+Draw).Bend;
        // All three fibres can be taut while one is already bent over
        // the sheet thickness. Turn its existing deflection towards the
        // free edge without increasing the distance to the unloaded skin.
        if(Used&&FMath::Max3(Room[0],Room[1],Room[2])<.001) {
            const V Lip=Mid+Over*Extent[Side]+Out*Extent[Thin];
            const double Error=Bend*.125+.001;
            if(ClearsLip(Old,Aim,0,V::ZeroVector,Lip,Over,Out,Error)) {
                // A neighbouring face may revisit the same corner.
                // Never ratchet an already clear fold down the edge.
                Axis=Over;
                Press[0]=Press[1]=Press[2]=0.;
                return true;
            }
            for(int j=0;j<3;++j) {
                const double Lift=Used[j]|Out,Reach=Used[j]|Over;
                if(Lift<=Draw||Reach<-.001||((Old[j]-Lip)|Over)>=0.||((Aim[j]-Lip)|Over)<=0.) continue;
                const double Radius2=Lift*Lift+Reach*Reach;
                const double Paid=FMath::Sqrt(Radius2);
                if(Paid>Draw+2.*Extent[Thin]) continue;
                auto Roll=[&](double Chord) {
                    const double Face=Paid-Chord*Chord/(2.*Paid);
                    return Over*(FMath::Sqrt(FMath::Max(0.,Radius2-Face*Face))-Reach)+Out*(Face-Lift);
                };
                double Lo=FMath::Sqrt(FMath::Max(0.,2.*Paid*(Paid-Lift))),Hi=Draw;
                if(Lo>=Hi||!ClearsLip(Old,Aim,j,Roll(Hi),Lip,Over,Out,Error)) continue;
                for(int n=0;n<8;++n) {
                    const double Half=(Lo+Hi)*.5;
                    if(ClearsLip(Old,Aim,j,Roll(Half),Lip,Over,Out,Error)) Hi=Half;
                    else Lo=Half;
                }
                const V Slip=Roll(Hi);
                const double Cost=Slip.Size();
                if(Cost<.001||Cost>FMath::Min(Draw,FMath::Max3(Press[0],Press[1],Press[2]))) continue;
                Axis=Slip/Cost;
                Press[0]=Press[1]=Press[2]=0.;
                Press[j]=Cost;
                return true;
            }
        }
        const int N=FMath::Max(8,FMath::CeilToInt(FMath::Sqrt(Bend/.04)));
        const double Pad=.5*Bend/FMath::Square(double(N))+.001;
        struct FKnot { double X[3],Y[3],RimWeight,T,DX,DY; };
        FKnot Last{};
        double Cost[3]{};
        for(int k=0;k<=N;++k) {
            FKnot Here{};
            Here.T=FMath::Square(double(k)/N);
            const FQuat Q=FQuat::Slerp(Start.GetRotation(),End.GetRotation(),Here.T);
            const V Gain=Q.UnrotateVector(Direction)*Here.T;
            Here.DX=Gain|Over;Here.DY=Gain|Out;
            for(int j=0;j<3;++j) {
                const V P=Q.UnrotateVector(FMath::Lerp(Begin[j],Finish[j],Here.T))-Mid;
                Here.X[j]=(P|Over)-Extent[Side]-Pad;
                Here.Y[j]=(P|Out)-Extent[Thin]-Pad;
                if(((Old[j]-Mid)|Over)<=Extent[Side]) continue;
                // The leading corner can turn back inside the rim.
                // Its uncorrected path then needs the side normal.
                // Keep that limiting case finite so the same draw
                // budget can correct it together with its neighbours.
                if(Here.Y[j]<0.) Here.RimWeight=FMath::Max(Here.RimWeight,
                    Here.X[j]>0.?-Here.Y[j]/(Here.X[j]-Here.Y[j]):1.);
            }
            if(k) {
                // The same convex combination of side and face
                // normals must support both ends of this chord.
                // A corner still under the lip at full draw limits
                // the side weight. The leading skin takes the rest.
                double RimWeight=FMath::Max(Last.RimWeight,Here.RimWeight);
                for(const FKnot* P:{&Last,&Here}) for(int j=0;j<3;++j) {
                    const double Available=FMath::Max(.0,Room[j]-Pad);
                    const double X=P->X[j]+Available*P->DX;
                    if(X>=0.) continue;
                    const double Y=P->Y[j]+Available*P->DY;
                    if(Y<0.) return false;
                    RimWeight=FMath::Min(RimWeight,Y/(Y-X));
                }
                for(const FKnot* P:{&Last,&Here}) for(int j=0;j<3;++j) {
                    const double Debt=-FMath::Lerp(P->Y[j],P->X[j],RimWeight);
                    if(Debt<=.00001) continue;
                    if(!P->T) return false;
                    Cost[j]=FMath::Max(Cost[j],Debt/FMath::Lerp(P->DY,P->DX,RimWeight));
                    if(Cost[j]>Room[j]) return false;
                }
            }
            Last=Here;
        }
        if(FMath::Max3(Cost[0],Cost[1],Cost[2])>FMath::Max3(Press[0],Press[1],Press[2])) return false;
        Axis=Diagonal;
        for(int j=0;j<3;++j) Press[j]=Cost[j];
        return true;
    }

    // A pressure fit can be on the opposite side of a sheet. A
    // corner can then release clear of the solid while its two
    // incident edges cut back through it. Keep the swept support
    // only if the released triangle needs this corner to move back.
    // A thick moving support still blocks an overdrawn seam when a
    // release toward the relaxed skin would pass through it.
    template<class Convex>
    bool ArrestFold(const Convex& Hull,const FBox& Bounds,V From,V Trial,V Outward,V& Held,double Draw,FKnots* Knots=nullptr) const
    {
        FSkinPlane ContactFace;
        auto Blocked=[&](const V& Point) {
            return Hold(Hull,Bounds,MakeArrayView(&From,1),MakeArrayView(&Point,1),ContactFace,{},{},0.,Knots);
        };
        if(!Blocked(Trial)||(ContactFace.Normal|Outward)<=0.) return false;
        // A second triangle can drag the shared vertex along the wall.
        // Keep the normal arrest, but use the relaxed endpoint along
        // the face if the complete moving hull clears that shorter pull.
        const V Offset=Held-Trial;
        const double Depth=Offset|ContactFace.Normal;
        // An earlier pull can also have dragged the point *away*
        // from the face. Keep the actual swept stop, plus its skin
        // clearance. Do not spend a neighbour's old pull as pressure.
        const V StopAxis=ContactFace.Normal;
        const double StopDepth=ContactFace.Height-(Trial|StopAxis)+FSkinPlane::Clearance;
        const bool LongSlide=Offset.SizeSquared()-Depth*Depth>Draw*Draw;
        if(StopDepth>0.&&Depth-StopDepth>Draw) {
            const V Seat=LongSlide?Trial+StopAxis*StopDepth:Held-StopAxis*(Depth-StopDepth);
            const V OriginAtEnd=End.InverseTransformPosition(Start.TransformPosition(From));
            if(V::DistSquared(Seat,OriginAtEnd)<=V::DistSquared(Trial,OriginAtEnd)&&!Blocked(Seat)) {
                Held=Seat;
                return true;
            }
        }
        // A short tangential displacement is still held by the local
        // fibres. Releasing it while a neighbouring triangle is seating
        // can undo that triangle's clearance around the same corner.
        if(Depth>0.&&LongSlide) {
            const V Slide=Trial+StopAxis*Depth;
            if(!Blocked(Slide)) Held=Slide;
        }
        return true;
    }

    // Keep an arrest within the travel of the free stroke. Distances
    // come from the actual world positions before the local transform.
    template<class Convex>
    bool ArrestPatch(const Convex& Hull,const FBox& Bounds,const V (&Old)[3],V (&Pose)[3],int Corner,
                     V Trial,V Normal,V& Paid,V Stroke,double Travel2,double Draw,FKnots* Knots=nullptr) const
    {
        if(Stroke.SizeSquared()>=Travel2) {
            // The nearest exit from a buried rest pose can lie across
            // the solid. Retain the normal stop and give back just the
            // excess tangent if the actual release would travel farther.
            const V Axis=End.TransformVectorNoScale(Normal).GetSafeNormal();
            const double Depth=Stroke|Axis;
            const double Room=Travel2-Depth*Depth;
            if(Depth<=0.||Depth>Draw||Room<=0.||
               V::DistSquared(End.TransformPosition(Trial),Start.TransformPosition(Old[Corner]))<=Stroke.SizeSquared()) return false;
            const V Tangent=Stroke-Axis*Depth;
            const V Excess=Tangent-Tangent.GetClampedToMaxSize(FMath::Sqrt(Room));
            if(Excess.SizeSquared()>Draw*Draw) return false;
            FSkinPlane Wall;
            if(!Hold(Hull,Bounds,MakeArrayView(Old+Corner,1),MakeArrayView(&Trial,1),Wall,{},{},0.,Knots)||
               (Wall.Normal|Normal)<=0.) return false;
            const V Seat=Paid-End.InverseTransformVectorNoScale(Excess);
            V Face[3]={Pose[0],Pose[1],Pose[2]};
            Face[Corner]=Seat;
            if(Hold(Hull,Bounds,Old,Face,Wall,{},{},0.,Knots)) return false;
            Paid=Seat;
            return true;
        }
        const V PriorSeat=Paid;
        if(!ArrestFold(Hull,Bounds,Old[Corner],Trial,Normal,Paid,Draw,Knots)) return false;
        if(PriorSeat!=Paid) {
            // The point can pass beside an arris while the triangle
            // on the other side of the fold still sweeps through it.
            Pose[Corner]=Paid;
            FSkinPlane CrossingFace;
            if(Hold(Hull,Bounds,Old,Pose,CrossingFace,{},{},0.,Knots)) Paid=PriorSeat;
        }
        // A corner can travel from outside an end cap to above a
        // girder. The common triangle stop may still pin it to the
        // vertical end long after a shorter diagonal seat is possible.
        // Turn from the arriving support toward the departing one,
        // keeping the old point clear. Test the actual moving triangle
        // before accepting any reduction of that stop.
        if(V::DistSquared(Paid,Trial)>Draw*Draw) {
            Chaos::FVec3 Entry,Exit;
            const double Gap=Hull.PhiWithNormal(Old[Corner],Entry);
            const double Away=Hull.PhiWithNormal(Trial,Exit);
            if(Gap>FSkinPlane::Clearance&&Away>0.&&(Entry|Exit)>-.999&&(Entry|Exit)<.999) {
                const FSkinPlane First{Entry,(Old[Corner]|Entry)-Gap+FSkinPlane::Clearance};
                const FSkinPlane Last{Exit,(Trial|Exit)-Away+FSkinPlane::Clearance};
                const auto Rim=First.RollToward(Last,Old[Corner]);
                const double Push=Rim.Height-(Trial|Rim.Normal);
                if(Push>0.&&Push*Push<V::DistSquared(Paid,Trial)) {
                    const V Rolled=Trial+Rim.Normal*Push;
                    if(V::DistSquared(End.TransformPosition(Rolled),Start.TransformPosition(Old[Corner]))<=Travel2) {
                        FSkinPlane Check;
                        Pose[Corner]=Rolled;
                        if(!Hold(Hull,Bounds,Old,Pose,Check,{},{},0.,Knots)) Paid=Rolled;
                    }
                }
            }
        }
        return true;
    }

    // A swept stop around the far end of this receiver still owes
    // every previously loaded plane.
    template<class Convex,class CheckSeat>
    bool ArrestSupported(const Convex& Hull,const FBox& Bounds,const V (&Old)[3],V (&Pose)[3],int Corner,
                         V Trial,V Normal,const FTransform& Frame,V& Paid,V Stroke,double Travel2,
                         double Draw,const FSkinPlanes* Supports,FKnots* Knots,CheckSeat&& CanReturn) const
    {
        const V Live=Pose[Corner],Seat=Frame.InverseTransformPosition(Paid);
        V Held=Seat;
        if(!ArrestPatch(Hull,Bounds,Old,Pose,Corner,Trial,Normal,Held,Stroke,Travel2,Draw,Knots)) return false;
        auto Backed=[&](V At) {
            return !Supports||!Supports->ContainsByPredicate([&](const FSkinPlane& Face) {
                return (At|Face.Normal)<Face.Height-.0001;
            });
        };
        const V Pressed=Frame.TransformPosition(Held);
        if(Backed(Pressed)) { Paid=Pressed; return true; }

        // The roll crosses the backing. If the paid slide is wholly
        // beyond this hull, try shortening it on its own segment.
        const V Slide=Seat-Live;
        if(Slide.SizeSquared()<=Draw*Draw||Stroke.SizeSquared()>=Travel2||
           Bounds.ExpandBy(FSkinPlane::Clearance).Intersect(FBox(Live.ComponentMin(Seat),Live.ComponentMax(Seat)))) return true;
        V Face[3]={Pose[0],Pose[1],Pose[2]};
        FSkinPlane Proof;
        Face[Corner]=Live;
        if(Hold(Hull,Bounds,Old,Face,Proof,{},{},0.,Knots)) return true;
        const V Before=Frame.InverseTransformPosition(Paid-Stroke);
        const V Near=FMath::ClosestPointOnSegment(Before,Live,Seat);
        const V Along=Slide.GetSafeNormal();
        // Another corner can still owe the clearance at Near. Test
        // the two edges of that same allowance, never a new direction.
        for(int Side:{0,-1,1}) {
            const V At=Near+Along*(Side*FSkinPlane::Clearance);
            if(((At-Live)|Slide)<=0.||((At-Seat)|Slide)>=0.||
               V::DistSquared(At,Before)>=FMath::Min(V::DistSquared(Live,Before),Stroke.SizeSquared())||
               V::DistSquared(At,Trial)>=V::DistSquared(Seat,Trial)) continue;
            const int Left=(Corner+1)%3,Right=(Corner+2)%3;
            if(V::DistSquared(At,Face[Left])>V::DistSquared(Seat,Face[Left])||
               V::DistSquared(At,Face[Right])>V::DistSquared(Seat,Face[Right])) continue;
            const V Point=Frame.TransformPosition(At);
            if(!Backed(Point)) continue;
            Face[Corner]=At;
            if(Hold(Hull,Bounds,Old,Face,Proof,{},{},FSkinPlane::Clearance,Knots)||
               Hold(Hull,Bounds,Old,Face,Proof,{},{},0.,Knots)||!CanReturn(At)) continue;
            Paid=Point;
            break;
        }
        return true;
    }

    // A straight return towards the relaxed pose can miss a nearby
    // pair of taut strands. Find the closest position they can both
    // reach, either on one sphere or on their common circle.
    static bool SharedReach(V Trial,V A,V B,double A2,double B2,V& Joint) {
        if(V::DistSquared(Trial,A)<=A2&&V::DistSquared(Trial,B)<=B2) {Joint=Trial;return true;}
        const double Span2=V::DistSquared(A,B);
        const double Ra=FMath::Sqrt(A2),Rb=FMath::Sqrt(B2);
        if(Span2>FMath::Square(Ra+Rb)) return false;
        auto Project=[&](V At,double Radius,V Other,double Limit2) {
            const V Delta=Trial-At;
            if(Delta.SizeSquared()<=Radius*Radius) return false;
            Joint=At+Delta.GetSafeNormal()*Radius;
            return V::DistSquared(Joint,Other)<=Limit2;
        };
        if(Project(A,Ra,B,B2)||Project(B,Rb,A,A2)) return true;
        if(Span2<1.e-10||Span2<FMath::Square(Ra-Rb)) return false;
        const double Span=FMath::Sqrt(Span2);
        const V Axis=(B-A)/Span;
        const double Along=(Span2+A2-B2)/(2.*Span);
        const V Center=A+Axis*Along;
        const V Side=V::VectorPlaneProject(Trial-Center,Axis).GetSafeNormal();
        if(Side.IsZero()) return false;
        Joint=Center+Side*FMath::Sqrt(FMath::Max(.0,A2-Along*Along));
        return true;
    }

    struct FLoadedEdge { V Peer; double Limit2; };

    template<class Convex>
    V ReleasePatch(const Convex& Hull,const FBox& Bounds,const V (&Old)[3],const V (&Aim)[3],
                   int Corner,V Bed,V Pulled,double Draw,FKnots* Knots=nullptr,TConstArrayView<double> Reach2={},
                   TConstArrayView<FLoadedEdge> Loaded={},
                   TFunctionRef<void(TFunctionRef<void(V,double)>)> OtherEdges=[](TFunctionRef<void(V,double)>){},
                   TFunctionRef<bool(V)> ClearFan=[](V){return false;},bool FinalNeighbours=true) const
    {
        bool TautStop=false;
        const V Free=ReleaseFace(Hull,Bounds,Old,Aim,Corner,Bed,Pulled,Draw,Knots,Reach2,Loaded,TautStop,OtherEdges);
        // A corner carried by an adjacent stitch can still need a
        // short stroke to seat the whole triangle against a broad
        // support. A free point alone can miss that support. Compare
        // both sweeps before returning the adjacent stitch's pull.
        const bool Thin=Bounds.GetSize().GetMin()<=Draw;
        if(!TautStop&&!Reach2.IsEmpty()&&(!Thin||!Loaded.IsEmpty())&&
           V::DistSquared(Aim[Corner],Bed)>Draw*Draw&&V::DistSquared(Pulled,Aim[Corner])<=Draw*Draw&&
           V::DistSquared(Pulled,Free)>Draw*Draw) {
            const V Before=End.InverseTransformPosition(Start.TransformPosition(Old[Corner]));
            // A taut neighbour can already have drawn this corner past
            // its free stroke. Allow a shorter stop on that same sweep.
            const double Stroke2=V::DistSquared(Pulled,Before);
            if(Stroke2<=V::DistSquared(Bed,Before)||
               (!Thin&&!Loaded.IsEmpty()&&Stroke2<V::DistSquared(Aim[Corner],Before))) {
                V Face[3]={Aim[0],Aim[1],Aim[2]};
                FSkinPlane Wall;
                Face[Corner]=Free;
                // The end of a thin sheet can pass between old and new
                // poses. Keep the short stop only if this very corner
                // crosses the sheet and the whole welded fan clears.
                const bool Crosses=Thin?
                    Hold(Hull,Bounds,MakeArrayView(Old+Corner,1),MakeArrayView(&Free,1),Wall,{},{},0.,Knots):
                    Hold(Hull,Bounds,Old,Face,Wall,{},{},0.,Knots);
                if(Crosses) {
                    Face[Corner]=Pulled;
                    TautStop=!Hold(Hull,Bounds,Old,Face,Wall,{},{},0.,Knots)&&(!Thin||ClearFan(Pulled));
                }
            }
        }
        // A thin chip can roll between two faces of a taut weld.
        if(!TautStop&&!Loaded.IsEmpty()&&!Reach2.IsEmpty()&&Thin&&
           V::DistSquared(Aim[Corner],Bed)>Draw*Draw&&V::DistSquared(Pulled,Free)>Draw*Draw) {
            const bool Radial=Free.Equals(Bed+(Pulled-Bed).GetClampedToMaxSize(Draw),.001);
            const V Before=End.InverseTransformPosition(Start.TransformPosition(Old[Corner]));
            const V Step=Pulled-Aim[Corner];
            if(Step.SizeSquared()<=Draw*Draw&&((Pulled-Bed)|Step)<=Draw*Step.Size()&&
               (Radial||V::DistSquared(Pulled,Before)<FMath::Min(V::DistSquared(Free,Before),V::DistSquared(Bed,Before)))&&
               V::DistSquared(Pulled,Before)<V::DistSquared(Aim[Corner],Before)) {
                for(const auto& Link:Loaded) {
                    if(V::DistSquared(Free,Link.Peer)<=FMath::Max(Link.Limit2,V::DistSquared(Pulled,Link.Peer))) continue;
                    V AtEdge;
                    if(Radial) AtEdge=FMath::ClosestPointOnSegment(Bounds.GetCenter(),Free,Link.Peer);
                    else {
                        // A slide clear of this face can still shear through
                        // a remote stitch. Require the two ends on opposite
                        // banks and an actual crossing of the cooked solid.
                        const V Size=Bounds.GetSize();
                        const int Side=Size.X==Size.GetMin()?0:Size.Y==Size.GetMin()?1:2;
                        const double Mid=Bounds.GetCenter()[Side];
                        const double A=Free[Side]-Mid,B=Link.Peer[Side]-Mid;
                        if(A*B>=0.||FMath::Min(FMath::Abs(A),FMath::Abs(B))<=.5*Size[Side]) continue;
                        AtEdge=FMath::Lerp(Free,Link.Peer,A/(A-B));
                    }
                    Chaos::FVec3 Gauge;
                    if(!Bounds.IsInside(AtEdge)||Hull.PhiWithNormal(AtEdge,Gauge)>=-.001||
                       FMath::LineBoxIntersection(Bounds.ExpandBy(FSkinPlane::Clearance),Pulled,Link.Peer,Link.Peer-Pulled)) continue;
                    V Held[3]={Aim[0],Aim[1],Aim[2]};
                    Held[Corner]=Pulled;
                    FSkinPlane Wall;
                    TautStop=!Hold(Hull,Bounds,Old,Held,Wall,{},{},0.,Knots)&&(Radial||ClearFan(Pulled));
                    break;
                }
            }
        }
        if(Pulled.Equals(Free,1.e-8)) return Free;
        // The two reach balls can be disjoint after a neighbouring fold
        // transfers a pull. A full radial release can simply move the tear
        // across the weld. Balance tension along that same release chord.
        if(FinalNeighbours&&!Thin&&!TautStop&&!Reach2.IsEmpty()&&V::DistSquared(Pulled,Aim[Corner])<=Draw*Draw&&
           V::DistSquared(Pulled,Free)>Draw*Draw&&Free.Equals(Bed+(Pulled-Bed).GetClampedToMaxSize(Draw),.001)) {
            const int A=(Corner+1)%3,B=(Corner+2)%3;
            if(V::Dist(Aim[A],Aim[B])>FMath::Sqrt(Reach2[A])+FMath::Sqrt(Reach2[B])) {
                const V Along=Free-Pulled;
                struct FLinkCost {double Peak=0.,Work=0.,Pull=0.;};
                auto Tension=[&](V At) {
                    FLinkCost Load;
                    OtherEdges([&](V Peer,double Limit2) {
                        const V Edge=Peer-At;
                        if(Edge.SizeSquared()<=Limit2) return;
                        const double Length=Edge.Size(),Extra=Length-FMath::Sqrt(Limit2);
                        Load.Peak=FMath::Max(Load.Peak,Extra);
                        Load.Work+=Extra*Extra;
                        Load.Pull+=(Along|Edge)*(Extra/Length);
                    });
                    return Load;
                };
                const FLinkCost HoldLoad=Tension(Pulled),DropLoad=Tension(Free);
                if(HoldLoad.Pull>0.&&DropLoad.Pull<0.) {
                    // Take one secant step. Require both the peak extension
                    // and the sum of squared extensions to improve.
                    const V At=Pulled+Along*(HoldLoad.Pull/(HoldLoad.Pull-DropLoad.Pull));
                    const V Origin=End.InverseTransformPosition(Start.TransformPosition(Old[Corner]));
                    const FLinkCost Trial=Tension(At);
                    V Face[3]={Aim[0],Aim[1],Aim[2]};
                    Face[Corner]=At;
                    FSkinPlane Wall;
                    if(Trial.Peak<FMath::Min(HoldLoad.Peak,DropLoad.Peak)&&Trial.Work<FMath::Min(HoldLoad.Work,DropLoad.Work)&&
                       V::DistSquared(Origin,At)<V::DistSquared(Origin,Free)&&
                       !Hold(Hull,Bounds,Old,Face,Wall,{},{},FSkinPlane::Clearance,Knots)&&ClearFan(At)) return At;
                }
            }
        }
        // A rolling solid can overtake the old world point. The
        // new face can clear while its release threads a loaded
        // stitch. Try the shortest seat on the old supporting plane.
        if(!TautStop) {
            if(!Thin||Loaded.IsEmpty()||Reach2.IsEmpty()||
               V::DistSquared(Pulled,Bed)<=Draw*Draw||V::DistSquared(Pulled,Aim[Corner])>Draw*Draw) return Free;
            const V Before=End.InverseTransformPosition(Start.TransformPosition(Old[Corner]));
            if(!Bounds.IsInside(Before)||!Loaded.ContainsByPredicate([&](const FLoadedEdge& Link) {
                if(V::DistSquared(Free,Link.Peer)<=FMath::Max(Link.Limit2,V::DistSquared(Pulled,Link.Peer))) return false;
                const V Stitch=FMath::ClosestPointOnSegment(Pulled,Free,Link.Peer);
                Chaos::FVec3 Gauge;
                return Bounds.IsInside(Stitch)&&Hull.PhiWithNormal(Stitch,Gauge)<-.001;
            })) return Free;
            Chaos::FVec3 Axis;
            if(Hull.PhiWithNormal(Before,Axis)>=0.) return Free;
            const double Gap=Hull.PhiWithNormal(Old[Corner],Axis);
            if(Gap<FSkinPlane::Clearance) return Free;
            const V FaceAxis=Axis;
            V Seat=Before+FaceAxis*(((Old[Corner]-Before)|FaceAxis)-Gap);
            // The old tangent may project beyond the flat. Return to
            // the shared edge along the face before adding clearance.
            const double Height=Hull.PhiWithNormal(Seat,Axis);
            if(Height>.001) {
                const V Side=V::VectorPlaneProject(V(Axis),FaceAxis);
                if(Side.SizeSquared()<1.e-8) return Free;
                Seat-=Side*(Height/Side.SizeSquared());
            }
            Seat+=FaceAxis*FSkinPlane::Clearance;
            if(V::DistSquared(Seat,Before)>=FMath::Min(V::DistSquared(Free,Before),V::DistSquared(Aim[Corner],Before))||
               V::DistSquared(Seat,Pulled)>Draw*Draw||V::DistSquared(Seat,Bed)>Draw*Draw||
               FMath::Abs(Hull.PhiWithNormal(Seat,Axis)-FSkinPlane::Clearance)>.001) return Free;
            Pulled=Seat;
        }
        // A stitch under no prior load can still be the shortest one
        // on the other side of a weld. Read it only on a real choice.
        double FullDrop=0.,FullStop=0.;
        auto Measure=[&](V Peer,double Limit2) {
            const double Radius=FMath::Sqrt(Limit2);
            FullDrop=FMath::Max(FullDrop,V::Dist(Free,Peer)-Radius);
            FullStop=FMath::Max(FullStop,V::Dist(Pulled,Peer)-Radius);
        };
        auto EachEdge=[&](auto Visit) {
            for(int j=0;j<3;++j) if(j!=Corner) Visit(Aim[j],Reach2[j]);
            for(const auto& Link:Loaded) Visit(Link.Peer,Link.Limit2);
            OtherEdges(Visit);
        };
        EachEdge(Measure);
        if(FullStop>=FullDrop) return Free;
        if(!TautStop) {
            // The new seat must fit every stitch and clear both
            // this triangle and the adjoining faces through the turn.
            if(FullStop>0.) return Free;
            V Held[3]={Aim[0],Aim[1],Aim[2]};
            Held[Corner]=Pulled;
            FSkinPlane Wall;
            if(Hold(Hull,Bounds,Old,Held,Wall,{},{},0.,Knots)||!ClearFan(Pulled)) return Free;
        } else if(!Thin&&FullStop>0.&&!Loaded.IsEmpty()) {
            // A second face can seat the weld yet leave a taut fibre
            // just beyond reach. Slide along the common tangent of the
            // arrest and the nearest surface without spending either gap.
            const V Step=Pulled-Aim[Corner];
            const double Spare=Draw*Draw-Step.SizeSquared();
            Chaos::FVec3 Face;
            if(Spare<=0.||Hull.PhiWithNormal(Pulled,Face)<=0.) return Pulled;
            V Along=Step^V(Face);
            if(!Along.Normalize()) return Pulled;
            double High=FMath::Sqrt(Spare),Low=-High;
            EachEdge([&](V Peer,double Limit2) {
                const V Edge=Peer-Pulled;
                const double Mid=Edge|Along;
                const double Room=Limit2-(Edge-Along*Mid).SizeSquared();
                if(Room<0.) {Low=DBL_MAX;return;}
                const double Half=FMath::Sqrt(Room);
                Low=FMath::Max(Low,Mid-Half);
                High=FMath::Min(High,Mid+Half);
            });
            if(Low>High) return Pulled;
            const V Seat=Pulled+Along*FMath::Clamp(.0,Low,High);
            const V Before=End.InverseTransformPosition(Start.TransformPosition(Old[Corner]));
            if(V::DistSquared(Seat,Before)>=V::DistSquared(Pulled,Before)) return Pulled;
            V Held[3]={Aim[0],Aim[1],Aim[2]};
            Held[Corner]=Seat;
            FSkinPlane Wall;
            if(!Hold(Hull,Bounds,Old,Held,Wall,{},{},0.,Knots)&&ClearFan(Seat)) return Seat;
        }
        return Pulled;
    }

    template<class Convex>
    V ReleaseFace(const Convex& Hull,const FBox& Bounds,const V (&Old)[3],const V (&Aim)[3],
                  int Corner,V Bed,V Pulled,double Draw,FKnots* Knots,TConstArrayView<double> Reach2,
                  TConstArrayView<FLoadedEdge> Loaded,bool& TautStop,
                  TFunctionRef<void(TFunctionRef<void(V,double)>)> OtherEdges) const
    {
        checkSlow(Reach2.IsEmpty()||Reach2.Num()==3);
        const V Trial=ReleaseFold(Hull,Bounds,Bed,Pulled,Draw);
        const V Size=Bounds.GetSize();
        const double Thickness=Size.GetMin();
        if(Trial.Equals(Pulled,.001)) return Trial;
        // Locate a sample within the finite bounds. Only the cooked
        // hull can prove penetration, especially at a bevel.
        auto InteriorTime=[&](V From,V Delta) {
            double Enter=0.,Exit=1.;
            for(int k=0;k<3&&Enter<Exit;++k) {
                if(FMath::Abs(Delta[k])<1.e-10) {
                    if(From[k]<=Bounds.Min[k]||From[k]>=Bounds.Max[k]) Exit=0.;
                    continue;
                }
                const double A=(Bounds.Min[k]-From[k])/Delta[k],B=(Bounds.Max[k]-From[k])/Delta[k];
                Enter=FMath::Max(Enter,FMath::Min(A,B));
                Exit=FMath::Min(Exit,FMath::Max(A,B));
            }
            return Enter<Exit?.5*(Enter+Exit):-1.;
        };
        auto CrossesRim=[&]() {
            for(int j=0;j<3;++j) {
                if(j==Corner||V::DistSquared(Pulled,Aim[j])>=V::DistSquared(Trial,Aim[j])) continue;
                const V Delta=Aim[j]-Trial;
                const double T=InteriorTime(Trial,Delta);
                Chaos::FVec3 Gauge;
                if(T>=0.&&Hull.PhiWithNormal(Trial+Delta*T,Gauge)<-.001) return true;
            }
            return false;
        };
        // A thin sheet and a deep block can carry the same tight
        // stitch. Test the shared return before handling their rims.
        // A neighbour may already have drawn this stitch away from Bed.
        // Only give back slack available on both incident edges. The
        // shortened release must still clear the complete moving face.
        if(!Reach2.IsEmpty()&&V::DistSquared(Pulled,Bed)>Draw*Draw) {
            const V ReturnStep=Trial-Pulled;
            // Another face can have drawn an old, stretched seam back
            // together before this one seats. A shorter return is within
            // budget if it uses no more travel than that existing pose.
            const V OriginAtEnd=End.InverseTransformPosition(Start.TransformPosition(Old[Corner]));
            const double Drawn2=V::DistSquared(Aim[Corner],OriginAtEnd);
            const double Stroke2=FMath::Max(Drawn2,V::DistSquared(Trial,OriginAtEnd));
            const double Offered=ReturnStep.Size();
            const V Direction=ReturnStep/Offered;
            double Free=Offered,FirstFit=0.;
            // The two visible edges and a loaded stitch across a UV
            // seam share one return stroke. A neighbour can start
            // out of reach, come back into range, then leave it again.
            auto IntersectReach=[&](V Peer,double Limit2,double& First,double& Last) {
                const V Edge=Pulled-Peer;
                const double Spare=Limit2-Edge.SizeSquared();
                const double Along=Edge|Direction;
                if(Spare>=0.) Last=RimTravel(Spare,Along,Last);
                else {
                    // A return towards an overdrawn neighbour can
                    // re-enter its reach before leaving the other's.
                    // Intersect both intervals along the same stroke.
                    const double Half2=Along*Along+Spare;
                    if(Along>=0.||Half2<0.) {First=DBL_MAX;return;}
                    const double Half=FMath::Sqrt(Half2);
                    First=FMath::Max(First,-Along-Half);
                    Last=FMath::Min(Last,-Along+Half);
                }
            };
            for(int j=0;j<3;++j) if(j!=Corner) IntersectReach(Aim[j],Reach2[j],FirstFit,Free);
            if(FirstFit>Free) {
                const int L=(Corner+1)%3,R=(Corner+2)%3;
                V Joint;
                if(SharedReach(Trial,Aim[L],Aim[R],Reach2[L],Reach2[R],Joint)&&
                   V::DistSquared(Joint,Bed)<V::DistSquared(Pulled,Bed)&&
                   V::DistSquared(Joint,Pulled)<=Offered*Offered) {
                    if(V::DistSquared(Joint,OriginAtEnd)<=Stroke2&&
                       !Loaded.ContainsByPredicate([&](const FLoadedEdge& Link) {
                           return V::DistSquared(Joint,Link.Peer)>Link.Limit2;
                       })) {
                        V Face[3]={Aim[0],Aim[1],Aim[2]};
                        Face[Corner]=Joint;
                        FSkinPlane Stop;
                        if(!Hold(Hull,Bounds,Old,Face,Stop,{},{},0.,Knots)) return Joint;
                    }
                }
            }
            // A welded stitch outside this triangle may already be
            // bearing load. Give back its remaining slack only within
            // the common interval and only on a clear, shorter stroke.
            if(!Loaded.IsEmpty()&&FirstFit<=Free) {
                double Entry=FirstFit,Slack=Free;
                for(const auto& Link:Loaded) IntersectReach(Link.Peer,Link.Limit2,Entry,Slack);
                // The normal stop itself can open a previously closed
                // stitch across the lip. If the two near fibres still
                // fit and every further step only opens that stitch,
                // the normal stop spent all the available slack. Keep
                // the same stroke and whole-face checks below.
                bool AtStop=false;
                if(Entry>Slack&&FirstFit==0.&&V::DistSquared(Pulled,Bed)<V::DistSquared(Aim[Corner],Bed)) {
                    for(const auto& Link:Loaded) {
                        const V Edge=Pulled-Link.Peer;
                        if(Edge.SizeSquared()<=Link.Limit2) continue;
                        if((Edge|Direction)<0.||V::DistSquared(Aim[Corner],Link.Peer)>Link.Limit2+1.e-8) {
                            AtStop=false;
                            break;
                        }
                        AtStop=true;
                    }
                    if(AtStop) Entry=Slack=0.;
                }
                // A straight return may fit the two edges of this face but
                // miss a third strand across the weld. Try their common
                // arc before letting the two-edge return tear that strand.
                if(Entry>Slack) {
                    V Best=Pulled;
                    double Gap2=Offered*Offered;
                    for(const auto& Link:Loaded) for(int j=0;j<3;++j) if(j!=Corner) {
                        V Joint;
                        if(!SharedReach(Trial,Aim[j],Link.Peer,Reach2[j],Link.Limit2,Joint)||
                           V::DistSquared(Joint,Trial)>=Gap2||V::DistSquared(Joint,Pulled)>FMath::Min(Draw*Draw,Offered*Offered)||
                           V::DistSquared(Joint,OriginAtEnd)>FMath::Min(Drawn2,V::DistSquared(Bed,OriginAtEnd))||
                           V::DistSquared(Joint,Bed)>=V::DistSquared(Pulled,Bed)) continue;
                        bool Fits=true;
                        auto CheckLink=[&](V Peer,double Limit2) { Fits&=V::DistSquared(Joint,Peer)<=Limit2+1.e-8; };
                        for(int m=0;m<3;++m) if(m!=Corner) CheckLink(Aim[m],Reach2[m]);
                        for(const auto& Other:Loaded) CheckLink(Other.Peer,Other.Limit2);
                        if(Fits) OtherEdges(CheckLink);
                        if(!Fits) continue;
                        V Face[3]={Aim[0],Aim[1],Aim[2]};
                        Face[Corner]=Joint;
                        FSkinPlane Stop;
                        if(Hold(Hull,Bounds,Old,Face,Stop,{},{},0.,Knots)) continue;
                        Best=Joint;
                        Gap2=V::DistSquared(Joint,Trial);
                    }
                    if(Best!=Pulled) return Best;
                }
                // Zero slack can be the only common position when a
                // neighbouring fibre has just reached full extension.
                if(Entry<=Slack&&Slack+.001<Free) {
                    const V Fitted=Pulled+Direction*Slack;
                    const double Budget2=FMath::Max(Drawn2,V::DistSquared(Pulled+Direction*Free,OriginAtEnd));
                    if(V::DistSquared(Fitted,OriginAtEnd)<=FMath::Min(Budget2,Stroke2)) {
                        V Face[3]={Aim[0],Aim[1],Aim[2]};
                        Face[Corner]=Fitted;
                        FSkinPlane Stop;
                        if(!Hold(Hull,Bounds,Old,Face,Stop,{},{},0.,Knots)) {
                            if(!AtStop) return Fitted;
                            TautStop=true;
                        }
                    }
                }
            }
            if(FirstFit<=Free&&Free+.001<Offered) {
                const V Joined=Pulled+Direction*Free;
                if(V::DistSquared(Joined,OriginAtEnd)<=Stroke2) {
                    V Linked[3]={Aim[0],Aim[1],Aim[2]};
                    Linked[Corner]=Joined;
                    FSkinPlane Obstruction;
                    double Need[3]{};
                    if(!Hold(Hull,Bounds,Old,Linked,Obstruction,Need,{},0.,Knots)) return Joined;
                    // Another corner can still owe the same face its
                    // normal stop. Compare with the fully held tip.
                    // Never add work to either neighbour or accept a
                    // release that still crosses after they seat.
                    const int L=(Corner+1)%3,R=(Corner+2)%3;
                    if(Need[Corner]==0.&&Need[L]+Need[R]>.001) {
                        Linked[Corner]=Pulled;
                        FSkinPlane Seat;
                        double Waiting[3]{};
                        if(Hold(Hull,Bounds,Old,Linked,Seat,Waiting,{},FSkinPlane::Clearance,Knots)&&
                           Waiting[Corner]==0.&&Seat.Normal.Equals(Obstruction.Normal,1.e-8)&&
                           Need[L]<=Waiting[L]&&Need[R]<=Waiting[R]) {
                            Linked[Corner]=Joined;
                            for(int m:{L,R}) Linked[m]+=Seat.Normal*Waiting[m];
                            if((Waiting[L]==0.||V::DistSquared(Joined,Linked[L])<=Reach2[L])&&
                               (Waiting[R]==0.||V::DistSquared(Joined,Linked[R])<=Reach2[R])&&
                               !Hold(Hull,Bounds,Old,Linked,Seat,{},{},FSkinPlane::Clearance,Knots)) return Joined;
                        }
                    }
                }
            }
        }
        if(Thickness>Draw) {
            // The point itself can clear the top of a block while
            // an edge still runs through it to a seated neighbour.
            // Retain a common support only if the held pose fits
            // the blocked stroke and the entire swept face clears.
            if(V::DistSquared(Pulled,Bed)<=Draw*Draw) return Trial;
            // A neighbour can already have drawn this stitch up to the
            // near face. The short normal stop there may take it farther
            // from Bed. Accept that extra displacement only within the
            // available draw and without worsening an overstretched seam.
            const bool Redrawn=((Aim[Corner]-Trial)|(Pulled-Aim[Corner]))>0.;
            if(Redrawn) {
                if(Reach2.IsEmpty()||V::DistSquared(Aim[Corner],Bed)<=Draw*Draw||
                   V::DistSquared(Pulled,Aim[Corner])>Draw*Draw) return Trial;
                for(int j=0;j<3;++j) if(j!=Corner&&V::DistSquared(Pulled,Aim[j])>Reach2[j]) return Trial;
                bool Overdrawn=false;
                for(const auto& Link:Loaded) {
                    const double Held2=V::DistSquared(Pulled,Link.Peer);
                    if(Held2<=Link.Limit2) continue;
                    // A loaded seam can already be past full extension.
                    // Keep the seat only if returning would stretch that
                    // stitch farther and carry its face through the slab.
                    if(V::DistSquared(Trial,Link.Peer)<=Held2) return Trial;
                    Overdrawn=true;
                }
                if(Overdrawn) {
                    V Released[3]={Aim[0],Aim[1],Aim[2]};
                    Released[Corner]=Trial;
                    FSkinPlane Wall;
                    double Due[3]{};
                    if(!Hold(Hull,Bounds,Old,Released,Wall,Due,{},0.,Knots)||Due[Corner]<=.001) return Trial;
                }
            }
            if(!CrossesRim()) return Trial;
            const V Before=End.InverseTransformPosition(Start.TransformPosition(Old[Corner]));
            if(V::DistSquared(Pulled,Before)>V::DistSquared(Bed,Before)) return Trial;
            if(Redrawn&&V::DistSquared(Pulled,Before)>=V::DistSquared(Trial,Before)) return Trial;
            V Seated[3]={Aim[0],Aim[1],Aim[2]};
            Seated[Corner]=Pulled;
            FSkinPlane Block;
            if(Hold(Hull,Bounds,Old,Seated,Block,{},{},0.,Knots)) return Trial;
            if(!Redrawn) return Pulled;
            // ReleasePatch also checks the other side of the weld.
            TautStop=true;
            return Trial;
        }
        // A whole fold can start outside a thin lip, then one corner
        // ducks under it while its neighbours stay above. The corner
        // itself is clear. Only stop a returning stroke if its seam
        // actually cuts the solid. Retain all travel along the lip.
        const int Narrow=Size.X==Thickness?0:Size.Y==Thickness?1:2;
        const V& Origin=Old[Corner];
        const V Stroke=Trial-Origin;
        if(FMath::Abs(Stroke[Narrow])>Draw&&Origin[Narrow]>=Bounds.Min[Narrow]&&Origin[Narrow]<=Bounds.Max[Narrow]) {
            const V Mid=Bounds.GetCenter(),Half=Bounds.GetExtent();
            for(int Side=0;Side<3;++Side) if(Side!=Narrow) {
                const double Sign=FMath::Sign(Origin[Side]-Mid[Side]);
                auto Gap=[&](V Point){return Sign*(Point[Side]-Mid[Side])-Half[Side];};
                const double StartGap=Gap(Origin);
                if(StartGap<=FSkinPlane::Clearance||Gap(Trial)>=0.||Gap(Pulled)<=Gap(Trial)) continue;
                V Stop=FMath::Lerp(Origin,Trial,(StartGap-FSkinPlane::Clearance)/(StartGap-Gap(Trial)));
                const int Run=3-Side-Narrow;
                Stop[Run]=Trial[Run];
                if(V::DistSquared(Stop,Origin)>=V::DistSquared(Bed,Origin)) continue;
                V Held[3]={Aim[0],Aim[1],Aim[2]};
                Held[Corner]=Stop;
                bool Cut=false,Shorter=true;
                for(int j=0;j<3;++j) if(j!=Corner) {
                    if(Gap(Old[j])<=0.||Gap(Aim[j])<=0.||V::DistSquared(Stop,Aim[j])>=V::DistSquared(Trial,Aim[j])) {
                        Shorter=false;
                        break;
                    }
                    const double Across=Trial[Narrow]-Mid[Narrow],Back=Aim[j][Narrow]-Mid[Narrow];
                    if(Across*Back>=0.||FMath::Abs(Back)<=Half[Narrow]) continue;
                    const V Pierce=FMath::Lerp(Trial,Aim[j],Across/(Across-Back));
                    Chaos::FVec3 Normal;
                    if(Bounds.IsInside(Pierce)&&Hull.PhiWithNormal(Pierce,Normal)<-.001) Cut=true;
                }
                FSkinPlane Check;
                if(Shorter&&Cut&&!Hold(Hull,Bounds,Old,Held,Check,{},{},FSkinPlane::Clearance,Knots)) return Stop;
            }
        }
        if(V::DistSquared(Bed,Pulled)>FMath::Square(Draw+Thickness)) {
            // A fold can wrap the end of a thin sheet. The outgoing
            // and incoming skin must both reach the same cross section
            // of that rim. Never follow an infinite tangent or a
            // distant point further along the edge.
            const int Thin=Size.X==Thickness?0:Size.Y==Thickness?1:2;
            const V Prior=Old[Corner];
            const V Centre=Bounds.GetClosestPointTo(Prior);
            bool Wrapped=false;
            for(int Side=0;Side<3&&!Wrapped;++Side) if(Size[Side]>Thickness) {
                for(double Lip:{Bounds.Min[Side],Bounds.Max[Side]}) {
                    FBox Rim(Centre,Centre);
                    Rim.Min[Side]=Rim.Max[Side]=Lip;
                    Rim.Min[Thin]=Bounds.Min[Thin];
                    Rim.Max[Thin]=Bounds.Max[Thin];
                    // Slip can move the shared point along the lip.
                    // Intersect the actual reachable intervals instead of
                    // fixing that point at the previous contact station.
                    const int Run=3-Side-Thin;
                    double Low=Bounds.Min[Run],High=Bounds.Max[Run];
                    auto Reaches=[&](V Point,double Span) {
                        const double Along=Point[Run];
                        Point[Run]=Centre[Run];
                        const double Left=Span*Span-Rim.ComputeSquaredDistanceToPoint(Point);
                        if(Left<0.) return false;
                        const double Room=FMath::Sqrt(Left);
                        Low=FMath::Max(Low,Along-Room);
                        High=FMath::Min(High,Along+Room);
                        return Low<=High;
                    };
                    if(!Reaches(Prior,Draw)) continue;
                    const double First=Low,Last=High;
                    // A point already beyond the lip has a free length
                    // outside the panel. It can turn through the corner
                    // without stretching that much new tissue. Credit
                    // only this overhang, never travel along the edge.
                    const double Outside=Prior[Side]-Centre[Side];
                    const double FreeRun=FMath::Max(0.,Lip==Bounds.Max[Side]?Outside:-Outside);
                    if(Reaches(Pulled,Draw)&&Reaches(Trial,Draw+FreeRun)) {Wrapped=true;break;}
                    // A fold can slide down a long edge as it rounds it.
                    // Carry the old interval only by the common part of
                    // the free stroke, never by the motion of the rail.
                    const double Out=Lip==Bounds.Max[Side]?1.:-1.;
                    if(Outside!=0.||Out*(Trial[Side]-Lip)<=0.||Out*(Pulled[Side]-Lip)<=0.||
                       V::DistSquared(Pulled,Trial)>Draw*Draw||Start.GetScale3D()!=V::OneVector||
                       FMath::Abs(Pulled[Run]-Bed[Run])>.001||FMath::Abs(Trial[Run]-Bed[Run])>.001) continue;
                    const V Before=End.InverseTransformPosition(Start.TransformPosition(Prior));
                    if(V::DistSquared(Pulled,Before)>=V::DistSquared(Trial,Before)) continue;
                    const double Sign=FMath::Sign(Bed[Run]-Prior[Run]);
                    double Shared=FMath::Min3(Sign*(Bed[Run]-Prior[Run]),Sign*(Trial[Run]-Prior[Run]),
                        Sign*(Pulled[Run]-Prior[Run]));
                    Shared=FMath::Min(Shared,Sign*(Bed[Run]-Before[Run]));
                    for(int j=0;j<3&&Shared>0.;++j) if(j!=Corner) {
                        const V Here=End.InverseTransformPosition(Start.TransformPosition(Old[j]));
                        Shared=FMath::Min3(Shared,Sign*(Aim[j][Run]-Old[j][Run]),Sign*(Aim[j][Run]-Here[Run]));
                    }
                    if(Shared<=0.) continue;
                    Low=FMath::Max(Bounds.Min[Run],First+Sign*Shared);
                    High=FMath::Min(Bounds.Max[Run],Last+Sign*Shared);
                    if(!Reaches(Pulled,Draw)||!Reaches(Trial,Draw)) continue;
                    // Leave the entire draw inside both finite caps,
                    // including the bend of the stroke on a turning lip.
                    FBox Sweep(ForceInit);
                    double RadiusSq=0.;
                    const V Entry[3]={Prior,Prior,Prior},Exit[3]={Bed,Pulled,Trial};
                    const double Inset=Draw+FSkinPlane::Clearance+.125*ChordBend(Entry,Exit,Sweep,RadiusSq,Knots);
                    if(FMath::Min(Prior[Run],Bed[Run])<Bounds.Min[Run]+Inset||
                       FMath::Max(Prior[Run],Bed[Run])>Bounds.Max[Run]-Inset) continue;
                    Wrapped=true;
                    break;
                }
            }
            // A corner can finish beyond the lip yet cut the solid with
            // an edge as it releases. In that case the tangent still has
            // work to do if it can shorten the seam within this stroke.
            // Let the same swept hold and peel below choose the motion.
            auto CutsSeam=[&]() {
                if(V::DistSquared(Pulled,Prior)>V::DistSquared(Bed,Prior)) return false;
                // The existing fold must still reach the contact along
                // this pressure direction. Travel along the surface does
                // not spend the draw across it.
                const V Correction=Pulled-Aim[Corner];
                const double Used=(Aim[Corner]-Bed)|Correction;
                if(Used>0.&&Used*Used>Correction.SizeSquared()*Draw*Draw) return false;
                return CrossesRim();
            };
            if(!Wrapped&&!CutsSeam()) {
                // A whole free fold can clip a corner and finish well past
                // the rim. Check the real stroke, not an extended tangent.
                // All three stops must fit the same pressure plane. This
                // projection shortens their edges as the neighbours seat.
                // The next face sees the pressure already paid at a
                // shared vertex. Measure its remaining stroke from there.
                if(V::DistSquared(Aim[Corner],Bed)<=FMath::Square(Draw+.001)&&Loaded.IsEmpty()&&
                   Start.GetScale3D()==V::OneVector&&V::DistSquared(Pulled,Trial)<=Draw*Draw) {
                    const V Normal=(Pulled-Aim[Corner]).GetSafeNormal();
                    V Together[3];
                    bool Fits=true;
                    for(int j=0;j<3;++j) {
                        const double Need=(Pulled-Aim[j])|Normal;
                        if(Need>2.*Draw) {Fits=false;break;}
                        Together[j]=Aim[j]+Normal*FMath::Max(0.,Need);
                        const V Before=End.InverseTransformPosition(Start.TransformPosition(Old[j]));
                        if(V::DistSquared(Before,Together[j])>V::DistSquared(Before,Aim[j])+.000001) {Fits=false;break;}
                    }
                    FSkinPlane Contact;
                    if(Fits&&Hold(Hull,Bounds,MakeArrayView(&Prior,1),MakeArrayView(&Trial,1),Contact,{},{},0.,Knots)&&
                       (Contact.Normal|Normal)>0.&&!Hold(Hull,Bounds,Old,Together,Contact,{},{},0.,Knots)) return Pulled;
                }
                // A fold still sliding on the broad face cannot get to
                // the other side by releasing its grip. Measure slip
                // on the receiver, not the free pose behind the slab.
                // A remote tangent has no such claim on this corner.
                Chaos::FVec3 Axis;
                bool ThroughFace=false;
                int EntryAxis=Thin;
                if(Hull.PhiWithNormal(Pulled,Axis)>FSkinPlane::Clearance+.001||
                    ((Bed-Pulled)|V(Axis))>=0.) {
                    // A point can leave the footprint of a sliding
                    // sheet at the end of the stroke but still cross it
                    // on the way there. Confirm actual intervening solid
                    // before keeping the common face over the lip.
                    auto CrossesFace=[&](int Index) {
                        const double Middle=Bounds.GetCenter()[Index],Half=.5*Size[Index];
                        const double NearSide=Prior[Index]-Middle,FarSide=Trial[Index]-Middle;
                        if(NearSide*FarSide>=0.||FMath::Abs(NearSide)<Half||
                           (Pulled[Index]-Middle)*FMath::Sign(NearSide)<Half) return false;
                        auto InsideAt=[&](V From,V To,double T) {
                            if(T<0.) return false;
                            const V World=FMath::Lerp(Start.TransformPosition(From),End.TransformPosition(To),T);
                            const V Inside=At(T).InverseTransformPosition(World);
                            return Bounds.IsInside(Inside)&&Hull.PhiWithNormal(Inside,Axis)<-.001;
                        };
                        if(!InsideAt(Prior,Trial,NearSide/(NearSide-FarSide))) {
                            // A fold can run out past the rim before reaching
                            // the middle of the rail. Test actual material on
                            // the moving hull during the clipped interval.
                            bool Crossed=InsideAt(Prior,Trial,InteriorTime(Prior,Trial-Prior));
                            // The trailing point can remain on the face while
                            // both leaders clear the end. A stretched edge can
                            // still cut the lip even though its endpoints miss.
                            for(int j=0;j<3&&!Crossed;++j) if(j!=Corner&&
                               FMath::Abs(Pulled[Index]-Aim[j][Index])<=FSkinPlane::Clearance&&
                               V::DistSquared(Pulled,Aim[j])<V::DistSquared(Trial,Aim[j])&&
                               V::DistSquared(Pulled,Prior)<V::DistSquared(Trial,Prior)) {
                                const V From=(Prior+Old[j])*.5,To=(Trial+Aim[j])*.5;
                                Crossed=InsideAt(From,To,InteriorTime(From,To-From));
                            }
                            if(!Crossed) return false;
                        }
                        Axis=V::ZeroVector;
                        Axis[Index]=FMath::Sign(NearSide);
                        return true;
                    };
                    if(!CrossesFace(Thin)) {
                        // A rotating rectangular rail can intercept the shin
                        // across its deeper face. Test only the direction
                        // carrying the stop, and require the same solid cut.
                        const V Load=(Pulled-Aim[Corner]).GetAbs();
                        EntryAxis=Load.Y>Load.X?1:0;
                        if(Load.Z>Load[EntryAxis]) EntryAxis=2;
                        if(EntryAxis==Thin||!CrossesFace(EntryAxis)) return Trial;
                    }
                    ThroughFace=true;
                }
                // The whole fold may slide along the face. Only travel
                // beyond the stroke asks the skin to stretch.
                const V Slide=V::VectorPlaneProject(Bed-Prior,V(Axis));
                const V Near=FMath::ClosestPointOnSegment(Pulled,Prior,Prior+Slide);
                if(EntryAxis!=Thin||V::DistSquared(Near,Pulled)>Draw*Draw) {
                    // A second press can stop a seam already drawn by
                    // another face. The surface's own advance is not
                    // material travel. Keep only a real rim crossing
                    // where this stop shortens both edges and the
                    // corner's world stroke, and clears the whole sweep.
                    const V Before=End.InverseTransformPosition(Start.TransformPosition(Prior));
                    const double Arrest=V::DistSquared(Before,Pulled);
                    // When a rim turns away, the old local tangent can
                    // overstate the actual transverse stroke. A verified
                    // crossing can stop on the near side if that stop
                    // costs less travel and the whole fold can follow.
                    // The intervening solid proves the crossing.
                    // Measure draw along the contact normal of the bevel.
                    const V PressureAxis=(Pulled-Aim[Corner]).GetSafeNormal();
                    if(ThroughFace&&(PressureAxis|V(Axis))>0.&&Start.GetScale3D()==V::OneVector&&
                       !Start.GetRotation().Equals(End.GetRotation(),1.e-8)&&
                       Arrest<FMath::Min3(V::DistSquared(Before,Bed),V::DistSquared(Before,Trial),V::DistSquared(Before,Aim[Corner]))&&
                       V::VectorPlaneProject(Pulled-Bed,PressureAxis).IsNearlyZero(.001)) {
                        bool Fits=FMath::Square((Pulled-Before)|PressureAxis)<=Draw*Draw;
                        auto FitsEdge=[&](V Peer,double Limit2) {
                            Fits&=V::DistSquared(Pulled,Peer)<=FMath::Min(Limit2,V::DistSquared(Trial,Peer));
                        };
                        for(int j=0;j<3&&Fits;++j) if(j!=Corner)
                            FitsEdge(Aim[j],Reach2.IsEmpty()?V::DistSquared(Prior,Old[j]):Reach2[j]);
                        for(const auto& Link:Loaded) FitsEdge(Link.Peer,Link.Limit2);
                        // Refit runs because at least one weld is overdrawn.
                        // Beyond the seated fold, keep a taut stitch only if
                        // it shortens against both the incoming and free poses.
                        if(Fits) OtherEdges([&](V Peer,double Limit2) {
                            const double NewLink2=V::DistSquared(Pulled,Peer);
                            const double Return2=V::DistSquared(Trial,Peer);
                            Fits&=NewLink2<=Limit2?NewLink2<=Return2:
                                NewLink2<FMath::Min(Return2,V::DistSquared(Aim[Corner],Peer));
                        });
                        if(Fits) {
                            V Stopped[3]={Aim[0],Aim[1],Aim[2]};
                            Stopped[Corner]=Pulled;
                            FSkinPlane Proof;
                            if(!Hold(Hull,Bounds,Old,Stopped,Proof,{},{},0.,Knots)) return Pulled;
                        }
                    }
                    // Only the checked world stroke above can keep a
                    // secondary face. Otherwise preserve the free rim.
                    if(EntryAxis!=Thin||V::DistSquared(Aim[Corner],Bed)<=Draw*Draw||
                       Arrest>=FMath::Min(V::DistSquared(Before,Aim[Corner]),V::DistSquared(Before,Trial))) return Trial;
                    for(int j=0;j<3;++j) if(j!=Corner&&V::DistSquared(Pulled,Aim[j])>=
                        FMath::Min(V::DistSquared(Trial,Aim[j]),V::DistSquared(Aim[Corner],Aim[j]))) return Trial;
                    if(!CrossesRim()) return Trial;
                    V Arrested[3]={Aim[0],Aim[1],Aim[2]};
                    Arrested[Corner]=Pulled;
                    FSkinPlane Check;
                    return Hold(Hull,Bounds,Old,Arrested,Check,{},{},0.,Knots)?Trial:Pulled;
                }
            }
        }
        V Released[3]={Aim[0],Aim[1],Aim[2]};
        Released[Corner]=Trial;
        FSkinPlane Face;
        double Need[3]{};
        if(!Hold(Hull,Bounds,Old,Released,Face,Need,{},FSkinPlane::Clearance,Knots)||
            Need[Corner]<=.001||((Pulled-Trial)|Face.Normal)<=.001) return Trial;
        // A toe sliding past a chip may need just the normal part of
        // this hold. Keeping the old tangent as well can strand a
        // corner on the rim while both neighbours clear the same side.
        // Restore the required endpoint pressure on the free stroke,
        // then certify the entire face again in the moving frame.
        const double Seat=Need[Corner]+((Trial-Bed)|Face.Normal);
        if(Seat>0.&&Seat<=Draw&&V::DistSquared(Pulled,Bed)>Draw*Draw) {
            const V Sliding=Bed+Face.Normal*Seat;
            bool Shorter=V::DistSquared(Old[Corner],Sliding)<=V::DistSquared(Old[Corner],Bed);
            for(int i=0;i<3;++i) if(i!=Corner)
                Shorter&=V::DistSquared(Sliding,Aim[i])<=V::DistSquared(Pulled,Aim[i]);
            if(Shorter) {
                Released[Corner]=Sliding;
                FSkinPlane Stop;
                if(!Hold(Hull,Bounds,Old,Released,Stop,{},{},FSkinPlane::Clearance,Knots))
                    return Sliding;
            }
        }
        // A thin chip can block the whole normal stroke while the
        // heel is already moving towards one end. Spend the blocked
        // travel along that tangent only if the lip is within draw.
        // Leave the actual turn to the next swept stroke.
        const double Blocked=(Pulled-Bed)|Face.Normal;
        if(Blocked>Draw+Thickness&&Pulled.Equals(Bed+Face.Normal*Blocked,.001)) {
            const V Along=V::VectorPlaneProject(Bed-Old[Corner],Face.Normal).GetClampedToMaxSize(Draw);
            const V Slip=Peel(Bounds,Old[Corner],Bed,Bed+Along,Face.Normal,Blocked);
            if(!Slip.IsZero()&&Slip.SizeSquared()<=Draw*Draw) {
                Released[Corner]=Pulled+Slip;
                FSkinPlane Pending;
                double Owed[3]{};
                if(!Hold(Hull,Bounds,Old,Released,Pending,Owed,{},FSkinPlane::Clearance,Knots))
                    return Released[Corner];
                // The other corners may still be waiting for this same
                // press. A tangential slide can proceed if it clears its
                // own stroke without changing their support or asking
                // either neighbour to move any farther.
                if(Owed[Corner]<=.001&&Pending.Normal.Equals(Face.Normal,1.e-8)&&
                   Owed[(Corner+1)%3]<=Need[(Corner+1)%3]+.001&&
                   Owed[(Corner+2)%3]<=Need[(Corner+2)%3]+.001)
                    return Released[Corner];
            }
        }
        // A previous slide can put this corner beyond its draw. On
        // a chipped edge even the capped pull can cut the passing
        // solid while the pressure fit clears it. A valid slide or
        // peel above keeps precedence. Never undo either neighbour.
        if(V::DistSquared(Aim[Corner],Bed)>Draw*Draw&&
            V::DistSquared(Pulled,Bed)>Draw*Draw&&
            !Bounds.ExpandBy(FSkinPlane::Clearance).Intersect(FBox(Old,3))) {
            bool Shorten=true;
            for(int j=0;j<3;++j) if(j!=Corner)
                Shorten&=V::DistSquared(Bed,Aim[j])<FMath::Min(V::DistSquared(Aim[Corner],Aim[j]),
                    V::DistSquared(Pulled,Aim[j]));
            if(Shorten) {
                Released[Corner]=Bed;
                FSkinPlane Pending;
                if(!Hold(Hull,Bounds,Old,Released,Pending,{},{},FSkinPlane::Clearance,Knots)) return Bed;
            }
        }
        // A deep normal stop on a thin face need not retain the entire
        // sideways draw from another contact. Restore only its pressure
        // if the loaded stitches and the complete moving face can follow.
        if(Seat>Draw&&!Reach2.IsEmpty()&&Seat*Seat<V::DistSquared(Pulled,Bed)) {
            const V Sliding=Bed+Face.Normal*Seat;
            const V Before=End.InverseTransformPosition(Start.TransformPosition(Old[Corner]));
            bool Taut=false,Allowed=V::DistSquared(Sliding,Before)<=V::DistSquared(Bed,Before)&&
                V::DistSquared(Sliding,Pulled)<=V::DistSquared(Trial,Pulled);
            for(int j=0;j<3;++j) if(j!=Corner) {
                Taut|=V::DistSquared(Pulled,Aim[j])>Reach2[j];
                Allowed&=V::DistSquared(Sliding,Aim[j])<=Reach2[j];
            }
            if(Taut&&Allowed) {
                auto Fits=[&](V Peer,double Limit2) {
                    Allowed&=V::DistSquared(Sliding,Peer)<=Limit2;
                };
                for(const auto& Link:Loaded) Fits(Link.Peer,Link.Limit2);
                if(Allowed) OtherEdges(Fits);
                Released[Corner]=Sliding;
                FSkinPlane Stop;
                if(Allowed&&!Hold(Hull,Bounds,Old,Released,Stop,{},{},FSkinPlane::Clearance,Knots)) return Sliding;
            }
        }
        return Pulled;
    }
};

// Bound a moving shaft in the same frame as the swept skin. Enclose
// the entire local cross section, including the bevel at either end.
struct FShaftSweep {
    FLimbMotion Path;
    FBox Local;
    double Tilt,Radius,Half,RadialLimit;
    V LocalRun,Mid,Direction;
    double Width;
    static constexpr int Pieces=6;
    struct FStation { V Center,Arm; };
    FStation Stations[Pieces+1];
    double Padding=0.;
    FShaftSweep(const FLimbMotion& Motion,const FBox& Bounds,int Along=2,double Margin=0.)
        :Path(Motion),Local(Bounds),LocalRun(V::ZeroVector)
    {
        FQuat Turn=Path.Start.GetRotation().Inverse()*Path.End.GetRotation();
        if(Turn.W<0.) Turn=Turn*(-1.);
        // A rectangular rail may be authored along X or Y. Use the
        // diagonal of its cross section to enclose all four corners.
        LocalRun[Along]=1.;
        Tilt=(Turn.ToRotationVector()^LocalRun).Size();
        V Extent=Local.Min.GetAbs().ComponentMax(Local.Max.GetAbs());
        Half=Extent[Along];
        Extent[Along]=0.;
        Radius=Extent.GetMax();
        RadialLimit=Extent.Size()+Margin;
        const auto Middle=Path.At(.5);
        Mid=Middle.GetLocation();
        Direction=Middle.GetRotation().RotateVector(LocalRun);
        const double Swing=.5*(V::Dist(Path.Start.GetLocation(),Path.End.GetLocation())+Tilt*Half);
        Width=RadialLimit+Swing;
        if(Swing>RadialLimit) {
            Padding=RadialLimit+.125*Turn.ToRotationVector().Size()*Tilt*Half/(Pieces*Pieces);
            for(int i=0;i<=Pieces;++i) {
                const FTransform At=Path.At(double(i)/Pieces);
                Stations[i]={At.GetLocation(),At.GetRotation().RotateVector(LocalRun)*Half};
            }
        }
    }

    // A previous fold can lie across the axis with all three corners
    // clear. It has no entry tangent. Recover only a continued piercing
    // by the finite segment, using the same backing as the steel fit.
    bool SeatPierced(const V (&From)[3],const V (&To)[3],V Backing,FSkinPlane& Result) const {
        const V Run=Up*Half;
        auto Pierces=[&](const V (&Corners)[3],V& At) {
            for(int i=0;i<2;++i)
                if(FMath::Min3(Corners[0][i],Corners[1][i],Corners[2][i])>0.||
                   FMath::Max3(Corners[0][i],Corners[1][i],Corners[2][i])<0.) return false;
            V Axis;
            return FMath::SegmentTriangleIntersection(-Run,Run,Corners[0],Corners[1],Corners[2],At,Axis)&&
                FMath::Abs(At.Z)<Half;
        };
        V Old,Hit;
        if(!Pierces(To,Hit)||!Pierces(From,Old)) return false;
        const V Core=Path.End.InverseTransformVectorNoScale(Path.Start.TransformVectorNoScale(Backing));
        V Seat,Out;
        const double Gap=Radius+.55;
        FSteelContact::SeatFace(-Run,Run,Core,Hit,To[0],To[1],To[2],Gap,Seat,Out);
        if(Out.IsNearlyZero()) return false;
        Result={Out,(Out|Seat)+Gap};
        return true;
    }

    bool MeetFace(const V (&From)[3],const V (&To)[3],bool Incoming,V& LeadPoint,V& SkinStep,
                  const Chaos::FImplicitObject* Solid=nullptr) const {
        const V TravelDelta=Path.End.GetLocation()-Path.Start.GetLocation();
        double Speed=0.;
        for(int k=0;k<3;++k) Speed=FMath::Max(Speed,(To[k]-From[k]-TravelDelta).Size());
        Speed+=Tilt*Half;
        // The triangle and any material point on the axis can close
        // by at most Speed times half this interval. Subdivide only
        // undecided intervals down to a small fraction of the radius.
        auto Meets=[&](auto&& Self,double T,double Span)->bool {
            const FTransform At=Path.At(T);
            const V Run=At.GetRotation().GetAxisZ()*Half;
            const V Start=At.GetLocation()-Run,End=At.GetLocation()+Run;
            const V A=FMath::Lerp(From[0],To[0],T);
            const V B=FMath::Lerp(From[1],To[1],T);
            const V C=FMath::Lerp(From[2],To[2],T);
            V Near;
            const double Reach=Speed*Span;
            const auto Sample=FSteelContact::Station(Start,End,Radius,Reach,A,B,C,Near);
            if(Sample==FSteelContact::ESpan::Clear) return false;
            if(Sample==FSteelContact::ESpan::Contact) {
                V W;
                if(Incoming&&FMath::ComputeBarycentricTri(Near,A,B,C,W,1.e-16)) {
                    const V LocalHit=At.InverseTransformPosition(Near);
                    // The jacket encloses the end caps. A free rigid tube can
                    // only receive momentum inside its finite cooked hull.
                    Chaos::FVec3 Gauge;
                    if(Solid&&Solid->PhiWithNormal(LocalHit,Gauge)>=0.) return false;
                    LeadPoint=Up*FMath::Clamp(LocalHit.Z,-Half,Half);
                    SkinStep=(To[0]-From[0])*W.X+(To[1]-From[1])*W.Y+(To[2]-From[2])*W.Z;
                } else if(Solid) return false;
                return true;
            }
            const double Step=Span*.5;
            return Self(Self,T-Step,Step)||Self(Self,T+Step,Step);
        };
        return Meets(Meets,.5,.5);
    }

    static V Exchange(FCreature& Owner,UPrimitiveComponent* Segment,V Touch,V Axis,double Closing) {
        const double WireKg=FStreet::PointMass(Segment->BodyInstance,Touch,Axis);
        const double BodyKg=FStreet::PointMass(Owner.Body->BodyInstance,Touch,Axis);
        const V Impulse=Axis*(Closing*WireKg*BodyKg/FMath::Max(.001,WireKg+BodyKg));
        Segment->AddImpulseAtLocation(-Impulse,Touch);
        Owner.Body->AddImpulseAtLocation(Impulse,Touch);
        return Impulse;
    }

    // At every instant the shaft lies inside its midpoint capsule
    // enlarged by half the maximum endpoint speed. A diagonal wire
    // can otherwise include almost the entire mantle in its AABB.
    bool MayReach(const FBox& Box) const {
        const V Offset=Box.GetCenter()-Mid;
        const V Across=Offset-Direction*FMath::Clamp(Offset|Direction,-Half,Half);
        const double Square=Across.SizeSquared();
        const double Length=FMath::Sqrt(Square);
        const double Gap=Square-(Across.GetAbs()|Box.GetExtent());
        if(Gap>Width*Length+1.e-10) return false;
        if(Padding<=0.) return true;
        // Bound both moving tips in the same separating direction.
        // On each subinterval the furthest tip stays inside the
        // padded chord between its two stations. A fast turn about
        // the tip need not sweep the entire length sideways.
        const double Limit=Gap-Padding*Length-1.e-9;
        for(const auto& S:Stations)
            if(((S.Center-Mid)|Across)+FMath::Abs(S.Arm|Across)>=Limit) return true;
        return false;
    }

    FBox Travel() const {
        FBox Both(ForceInit);
        for(const auto* Basis:{&Path.Start,&Path.End}) {
            const V Run=Basis->GetRotation().RotateVector(LocalRun)*Half;
            Both+=Basis->GetLocation()+Run;
            Both+=Basis->GetLocation()-Run;
        }
        // The chord error of each endpoint depends on tilt. Rolling
        // in place cannot enlarge a round wire's swept volume.
        const double Turn=Path.Start.GetRotation().AngularDistance(Path.End.GetRotation());
        return Both.ExpandBy(RadialLimit+.125*Turn*Tilt*Half);
    }
};

// Follow the moving cable axis, ignoring roll of its circular jacket.
// A tangent to the first curved substep can stop a face there yet
// leave the end of the frame on the other side of the same wire.
inline void CablePlane(const FLimbMotion& Path,const FBox& Bounds,
                       const V (&Old)[3],const V (&Aim)[3],FSkinPlane& Face,
                       const V& Backing=V::ZeroVector) {
    const V Extent=Bounds.Min.GetAbs().ComponentMax(Bounds.Max.GetAbs());
    const double Radius=FMath::Max(Extent.X,Extent.Y);
    const V Scale=Path.Start.GetScale3D();
    const double Half=Extent.Z*FMath::Max(1.,Scale.Z);
    FQuat Relative=Path.Start.GetRotation().Inverse()*Path.End.GetRotation();
    if(Relative.W<0.) Relative=Relative*(-1.);
    const V Along=Relative.GetAxisZ();
    if(Along.Z<=0.) return;
    const V Omega=Relative.ToRotationVector();
    const double Tilt=Omega.Size2D();
    V Before[3],After[3];
    double Low=-DBL_MAX,High=DBL_MAX,First=0.;
    for(int k=0;k<3;++k) {
        // End caps and a face which already wraps around the axis
        // need the ordinary finite hull sweep instead.
        if(FMath::Max(FMath::Abs(Old[k].Z),FMath::Abs(Aim[k].Z))>=Extent.Z) return;
        Before[k]=Scale*Old[k];
        After[k]=Relative.RotateVector(Aim[k]);
        const double Distance=Before[k].Size2D();
        if(Distance<Radius) return;
        const double Angle=FMath::Atan2(Before[k].Y,Before[k].X);
        if(k==0) First=Angle;
        const double Mid=First+FMath::FindDeltaAngleRadians(First,Angle);
        const double Span=FMath::Acos(Radius/Distance);
        Low=FMath::Max(Low,Mid-Span);
        High=FMath::Min(High,Mid+Span);
        if(Low>High) return;
    }
    // Skin backed by the core has a common exit side. Neighbouring
    // faces taking independently cheaper routes can thread the fold
    // around the shaft. Stay within every corner's entry tangents.
    const bool Supported=Backing.SizeSquared2D()>1.e-12;
    if(Supported) {
        // Use the entry cone itself as the angular origin. At a heel
        // opposite the fold, a cyclic change of first corner otherwise
        // switches which side of the jacket receives the same patch.
        const double Centre=.5*(Low+High);
        const double Want=Centre+FMath::FindDeltaAngleRadians(Centre,FMath::Atan2(Backing.Y,Backing.X));
        Low=FMath::Clamp(Want,Low,High);
        High=Low;
    }
    // A rolling wire can have a large end swing far from this contact.
    // In the start frame the skin interpolates linearly, and a tangent
    // correction changes only XY. A point on the axis within one radius
    // of this patch therefore has |z| <= PatchZ + Radius. On the short
    // rotation arc axis.z never falls below Along.Z.
    double Reach=Half,EndSign=0.;
    if(Supported&&Tilt>0.&&Scale==V::OneVector) {
        double MinZ=DBL_MAX,MaxZ=-DBL_MAX;
        for(int k=0;k<3;++k) {
            MinZ=FMath::Min3(MinZ,Before[k].Z,After[k].Z);
            MaxZ=FMath::Max3(MaxZ,Before[k].Z,After[k].Z);
        }
        const double PatchZ=FMath::Max(MaxZ,-MinZ);
        // A normal correction lies in XY. When the entire stroke
        // clears the middle by one radius only one end can reach it.
        EndSign=MinZ>Radius?1.:MaxZ<-Radius?-1.:0.;
        Reach=FMath::Min(Half,(PatchZ+Radius)/Along.Z);
    }
    double Least=DBL_MAX;
    for(int j=0;j<=8;++j) {
        const double Angle=FMath::Lerp(Low,High,j/8.);
        const V Axis(FMath::Cos(Angle),FMath::Sin(Angle),0.);
        // n(t) = Axis + t * D * Up is perpendicular to the rod at
        // each endpoint. Between them |n(t).rod(t)| is bounded by
        // half its maximum second derivative times t(1-t).
        const double D=-(Axis|Along)/Along.Z;
        const double Width=FMath::Sqrt(1.+D*D);
        double Bend=.5*Reach*Tilt*(Width*Omega.Size()+2.*FMath::Abs(D)*Tilt);
        // Use the tighter arc only on UE's spherical interpolation,
        // leaving its near-parallel linear path unchanged.
        if(EndSign!=0.&&Relative.W<.9999) {
            // A rolling shaft can bow away from the loaded face. Bound
            // the signed advance on each half of the same rotation.
            // For t <= 1/2 the upper bound is 2t*Mid + Bend*t*(.5-t).
            // Dividing by t(1-t) gives its maximum at zero since
            // Mid <= Bend/4. The other half has the same bound.
            const V Middle=(FQuat::Identity+Relative).GetNormalized().GetAxisZ();
            const double Mid=EndSign*Reach*((Axis|Middle)+.5*D*Middle.Z);
            Bend=FMath::Clamp(.5*Bend+2.*Mid,0.,Bend);
        }
        if(Supported) {
            // A corner that began clear need not absorb the full bend
            // of a 3.7 m rod. Interpolate the old clearance linearly.
            // After division by t the highest extra end support is
            // max (1-t)*(Arc - Free/t) = (sqrt(Arc)-sqrt(Free))_+^2.
            double Stop=-DBL_MAX;
            for(int k=0;k<3;++k) {
                const double Free=FMath::Max(.0,(Axis|Before[k])-Radius);
                const double Arc=FMath::Max(.0,Bend+D*(After[k].Z-Before[k].Z));
                const double Extra=FMath::Max(.0,FMath::Sqrt(Arc)-FMath::Sqrt(Free));
                Stop=FMath::Max(Stop,Extra*Extra-D*After[k].Z);
            }
            Face={Relative.UnrotateVector(Axis),Radius*Width+Stop};
            return;
        }
        double Height=-DBL_MAX;
        for(int k=0;k<3;++k)
            Height=FMath::Max3(Height,-D*After[k].Z,Bend-D*Before[k].Z);
        Height+=Radius*Width;
        double Cost=0.;
        for(V Point:After) Cost+=FMath::Square(FMath::Max(.0,Height-(Axis|Point)));
        if(Cost>=Least) continue;
        Least=Cost;
        Face={Relative.UnrotateVector(Axis),Height};
    }
}

// A rotating receiver can require a large final displacement after
// a brief early contact. Only the approaching stroke has momentum.
// Measure it before any projection, including the receiver's motion.
inline double TreadClosure(V Joint,V SkinStart,V Goal,V RootTravel,V ReceiverTravel,V Into,double StrokeLimit)
{
    const V Free=RootTravel+(Goal-Joint-RootTravel).GetClampedToMaxSize(StrokeLimit);
    return FMath::Max(.0,FMath::Min((Free-ReceiverTravel)|Into,(Goal-SkinStart-ReceiverTravel)|Into));
}

// A panel or a low overhang can push the ankle through the street.
// Keep the deflecting face clear while bracing on a real tread.
inline V BraceTread(const FHitResult& Bed,V Sole,V Motion,V Face,double Reach,V Advance=V::ZeroVector)
{
    const V Normal=Bed.ImpactNormal;
    if(!Bed.IsValidBlockingHit()||Normal.Z<=.5) return Motion;
    auto* Surface=Bed.GetComponent();
    if(!Surface) return Motion;
    const V From=Sole+Normal*FSkinPlane::Clearance,To=Sole+Motion;
    const double Level=(Bed.ImpactPoint-Sole)|Normal;
    auto FixedBedAt=[&](V A,V B)->FHitResult {
        TArray<FHitResult> Hits;
        Surface->GetWorld()->LineTraceMultiByObjectType(Hits,A,B,FCollisionObjectQueryParams::AllObjects);
        for(const auto& Hit:Hits) {
            auto* Deck=Hit.GetComponent();
            if(!Deck||Hit.bStartPenetrating||Hit.ImpactNormal.Z<=.5||!Deck->IsPhysicsCollisionEnabled()||
               Deck->GetCollisionResponseToChannel(ECC_Visibility)!=ECR_Block||Deck->IsSimulatingPhysics()) continue;
            return Hit;
        }
        return {};
    };
    auto Brace=[&](const FHitResult& Touch) {
        const FSkinPlane Stop{Touch.ImpactNormal,(Touch.ImpactPoint-Sole)|Touch.ImpactNormal};
        const V Lift=Stop.Restore(Motion,Face,Stop.Height,Reach*Reach);
        const double Lost=-(Lift|Face);
        // A tight pin can exhaust the active slide. A swinging ankle
        // can still stop short of its goal. Only withhold travel that
        // remains along the bed, never send the foot back past its start.
        if(Lost>.0001&&!Advance.IsZero()) {
            const V Side=V::VectorPlaneProject(Face,Stop.Normal);
            const V Stroke=V::VectorPlaneProject(Advance,Stop.Normal);
            const double Closing=-(Stroke|Face);
            if(Closing>=Lost&&-((Advance+Motion)|Side)>=Lost) {
                // Withhold only the incoming part of this step. Retreat
                // along the tilted face would invent a lateral push after
                // the foot has already exhausted its active recovery.
                const V Held=Motion+Lift-Stroke*(Lost/Closing);
                // The ankle can stop over the next paving tile. Verify
                // the same height and normal on a real fixed tread there.
                const V End=Sole+Held,Gap=Stop.Normal*FSkinPlane::Clearance;
                const auto Seat=FixedBedAt(End+Gap,End-Gap);
                if(Seat.GetComponent()&&(Seat.ImpactNormal|Stop.Normal)>.99999&&
                   Seat.ImpactPoint.Equals(End,.001)) return Held;
            }
        }
        return Motion+Lift;
    };
    if(Level<=.001&&(Motion|Normal)<Level&&!Surface->IsSimulatingPhysics()) {
        auto* Body=Surface->GetBodyInstance(NAME_None,true,Bed.Item);
        FHitResult Touch;
        // BuildOverlapAll reports a body-only line hit without bBlockingHit.
        if(Body&&Body->LineTrace(Touch,From,To,false)&&!Touch.bStartPenetrating&&Touch.ImpactNormal.Z>.5)
            return Brace(Touch);
    }
    // An earlier shove may already have cleared the finite curb.
    // Sweep the remaining stroke through loose bodies to the next
    // fixed face. Empty space past a ledge must stay empty.
    if(Motion.Z>=0.||To.Z>=Bed.ImpactPoint.Z) return Motion;
    const auto Footing=FixedBedAt(From,To);
    return Footing.GetComponent()?Brace(Footing):Motion;
}

inline bool RoundPost(const UPrimitiveComponent* Surface)
{
    const auto* MeshBody=Cast<Mesh>(Surface);
    const UStaticMesh* Model=MeshBody?MeshBody->GetStaticMesh():nullptr;
    return Model&&(Model->GetFName()==TEXT("StreetCylinder")||Model->GetFName()==TEXT("Cylinder"));
}

// Use the same entry side for a swinging ankle and the skin it
// carries. A planted pad can already curl around the foot of a post.
// Its outer points no longer have a common tangent, but the joint does.
inline V GuideAnkle(const FBox& Bounds,V From,V To,V Core,double Width)
{
    const V Half=Bounds.GetExtent(),Mid=Bounds.GetCenter();
    const double Radius=FMath::Max(Half.X,Half.Y)+Width;
    const V P=From-Mid,Q=To-Mid,Chest=Core-Mid;
    // Keep cap and end-on contacts on the actual convex sweep.
    if(FMath::Max(FMath::Abs(P.Z),FMath::Abs(Q.Z))+Width>=Half.Z) return V::ZeroVector;
    const V Axis=V::ZeroVector;
    if(FMath::ClosestPointOnSegment(Axis,Flat(P),Flat(Q)).SizeSquared()>=Radius*Radius) {
        // A wide step can send the ankle around the far side of the
        // pole. The shin then crosses the shaft even though the ankle
        // cleared. Include its swept fan up to the supporting body.
        if(FMath::Abs(Chest.Z)>=Half.Z||FMath::Abs(((Q-P)^(Chest-P)).Z)<1.e-6||
           FMath::ClosestPointOnTriangleToPoint(Axis,Flat(P),Flat(Q),Flat(Chest)).SizeSquared()>=Radius*Radius)
            return V::ZeroVector;
    }
    const V Span=Up*Width,Extent(Radius,Radius,Half.Z);
    const V Old[]={P,P-Span,P+Span},Aim[]={Q,Q-Span,Q+Span};
    FSkinPlane Face{V::ZeroVector,-DBL_MAX};
    CablePlane(FLimbMotion(FTransform::Identity,FTransform::Identity),FBox(-Extent,Extent),Old,Aim,Face,Chest);
    return Face.Normal*FMath::Max(.0,Face.Height-(Q|Face.Normal));
}

template<class Convex>
inline V GuideBark(const Convex& Hull,FBox Bounds,const FPart& Tree,V From,V To,V Core,double Width)
{
    // The bark changes taper at the root collar. Its upper
    // face is internal to the standing trunk.
    FBox Shaft=Bounds;
    if(Bounds.Min.Z<=-.5*Tree.Size.Z+.1&&Bounds.Max.Z>Bounds.Min.Z+Tree.Size.X)
        Shaft.Max.Z=.5*Tree.Size.Z;
    const V Turn=GuideAnkle(Shaft,From,To,Core,Width);
    if(Turn.IsNearlyZero()) return Turn;
    // The projected cylinder chooses the exit side. Only the finite
    // bark can block the span between the chest and the moving ankle.
    const V Start[]={From,Core},End[]={To,Core};
    FSkinPlane Wall;
    return HoldSkinPatch(Hull,Bounds,Start,End,Wall,Width)?Turn:V::ZeroVector;
}

// The same wire can be under the chest and over an extended pad.
// In the skin frame, back a toe contact from its pressure centre.
// Blend directions up the shin so a distant chest cannot dominate
// a near heel. This chooses a tangent, never relaxes its clearance.
inline V JacketCore(const FCreature& G,const FScan& D,const int* Face,V Core,V A,V B,double Radius)
{
    if(!G.UsesPads()||G.Curl||D.Bones.IsEmpty()) return Core;
    double Weight=0.;
    int Leg=INDEX_NONE;
    for(int k=0;k<3;++k) {
        const int Id=Face[k];
        const double Share=D.PadInfluence(Id,false);
        if(Share>Weight) {Weight=Share;Leg=(D.Bones[Id].R-1)/3;}
    }
    if(Leg==INDEX_NONE||(G.Severed&(1<<Leg))) return Core;
    const V Pad=G.Pads[Leg].Joint.TransformPositionNoScale(D.Pads[Leg]+Up*(.115-D.Pads[Leg].Z));
    const V Seat=FMath::ClosestPointOnSegment(Pad,A,B);
    const V Out=Pad-Seat;
    const double Depth=Out.Size();
    if(Depth<=Radius) return Core;
    const V Chest=Core-FMath::ClosestPointOnSegment(Core,A,B);
    return Seat+FMath::Lerp(Chest.GetSafeNormal()*Depth,Out,Weight);
}

// The mantle solver works in body lengths. Shaft contact tolerances
// and the jacket clearance are in centimetres, even at a cut end.
inline bool PressMantleWire(const FLimbMotion& Path,const FBox& Bounds,double Cm,
                            const V (&From)[3],const V (&To)[3],V Core,V& Out,double& Gap)
{
    V Old[3],Aim[3];
    for(int k=0;k<3;++k) {
        Old[k]=Path.Start.InverseTransformPosition(From[k])*Cm;
        Aim[k]=Path.End.InverseTransformPosition(To[k])*Cm;
    }
    const FBox Jacket(Bounds.Min*Cm,Bounds.Max*Cm);
    FSkinPlane Wall{V::ZeroVector,-DBL_MAX};
    const V Backing=Path.Start.InverseTransformVectorNoScale(Core-Path.End.GetLocation())*Cm;
    CablePlane(Path,Jacket,Old,Aim,Wall,Backing);
    if(Wall.Height==-DBL_MAX&&!Path.HoldShaft(Jacket,Old,Aim,Wall)) return false;
    Out=Path.End.TransformVectorNoScale(Wall.Normal);
    Gap=Wall.Height/Cm;
    for(const auto& P:Aim) if((P|Wall.Normal)<Wall.Height-1.e-6) return true;
    return false;
}

// CablePlane replaces the contact plane, independent of which
// convex substep touched first. When every corner clears that final
// plane even a positive hull test would leave the pose unchanged.
inline bool ClearCableStroke(const FLimbMotion& Path,const FBox& Bounds,
                             const V (&Old)[3],const V (&Aim)[3],FSkinPlane& Exit,const V& Backing)
{
    Exit={V::ZeroVector,-DBL_MAX};
    CablePlane(Path,Bounds,Old,Aim,Exit,Backing);
    if(Exit.Height==-DBL_MAX) return false;
    for(V P:Aim) if(!((P|Exit.Normal)>=Exit.Height)) return false;
    return true;
}
