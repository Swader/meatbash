#pragma once
#include "ContactHull.h"
#include "Chaos/Convex.h"
#include "Chaos/ImplicitObjectScaled.h"

// A second face of a tight corner can project a point through the
// first. Resolve the residual in the tangent of the new face. If the
// two planes are incompatible or almost parallel, preserve the first
// contact without extrapolating beyond the incoming displacement.
struct FSkinPlane
{
    static constexpr double Clearance=.22;
    V Normal;
    double Height;
    // The ankle and chest see opposite sides of one finite member.
    // This is the rim case in the welded fold solve.
    static bool AcrossRim(V Pad,V Chest) {return (Pad|Chest)<-.18;}
    static V CornerStep(V Pad,V Chest,double OutPad,double OutBody)
    {
        // Blending opposing normals can pull adjacent points around
        // opposite ends of a beam. Let the hull solve pick a common
        // tangent from the actual rim and the two supporting joints.
        if(FMath::Min(OutPad,OutBody)<-.078||AcrossRim(Pad,Chest)) return V::ZeroVector;
        const double Along=FMath::SmoothStep(-.078,.078,OutPad-OutBody);
        const double Depth=FMath::Lerp(OutPad,OutBody,Along);
        if(Depth<=0.) return V::ZeroVector;
        const V Into=FMath::Lerp(Pad,Chest,Along);
        // Even the midpoint of the two remaining unit normals
        // has squared length at least (1 - .18) / 2.
        return Into*(Depth/Into.SizeSquared());
    }

    // A convex combination of two enclosing half spaces still contains
    // the hull. Turn only until the first joint or old skin vertex touches.
    template<class... Corners>
    FSkinPlane RollToward(FSkinPlane Face,V A,Corners... Rest) const
    {
        double Turn=1.;
        for(V Joint:{A,Rest...}) {
            const double Gap=(Joint|Normal)-Height;
            if(Gap<0.) return *this;
            const double Target=(Joint|Face.Normal)-Face.Height;
            if(Target<0.) Turn=FMath::Min(Turn,Gap/(Gap-Target));
        }
        if(Turn>=1.) return Face;
        const V Axis=FMath::Lerp(Normal,Face.Normal,Turn);
        const double Size=Axis.Size();
        if(Size<1.e-6) return *this;
        return {Axis/Size,FMath::Lerp(Height,Face.Height,Turn)/Size};
    }
    // Triangle normal and edge cross axes complete the three box axes.
    // These are also supporting planes of any hull inside the box.
    template<class Offer>
    static void RimPlanes(const FBox& Bounds,TConstArrayView<V> From,Offer Plane)
    {
        const V Mid=Bounds.GetCenter(),Half=Bounds.GetExtent();
        auto Check=[&](V Axis) {
            if(!Axis.Normalize()) return;
            const double Width=Axis.GetAbs()|Half;
            Plane(Axis,(Mid|Axis)+Width);
            Plane(-Axis,Width-(Mid|Axis));
        };
        Check((From[1]-From[0])^(From[2]-From[0]));
        for(int i=0;i<3;++i) {
            const V D=From[(i+1)%3]-From[i];
            Check(D^V::ForwardVector);
            Check(D^V::RightVector);
            Check(D^V::UpVector);
        }
    }
    // Find a tangent that separates all three corners. Above the
    // pad's reach only the chest can support the face. The held
    // ankle may also supply a support on its own side of a beam.
    template<class Shape>
    double SeatFold(const Shape& Hull,const FBox& Bounds,const V (&Points)[3],V ChestPoint,const V* Heel,double Best)
    {
        V TracedPoint=(Points[0]+Points[1]+Points[2])/3.;
        for(int Step=0;Step<8;++Step) {
            Chaos::FVec3 Axis;
            const double Gap=Hull.PhiWithNormal(TracedPoint,Axis);
            const double Seat=(TracedPoint|Axis)-Gap;
            int Worst=0;
            for(int j=1;j<3;++j)
                if((Points[j]|Axis)<(Points[Worst]|Axis)) Worst=j;
            const double Slack=(Points[Worst]|Axis)-Seat;
            const bool SameSide=(ChestPoint|Axis)>=Seat||(Heel&&(*Heel|Axis)>=Seat);
            if(Slack>Best) {
                if(SameSide||Slack>=-.04) {Best=Slack;Normal=Axis;Height=Seat;}
                else if(!Heel) {
                    // The upper fold can meet the end of a block
                    // before reaching its underside. Turn towards
                    // that end only as far as the chest permits.
                    const auto Corner=RollToward({Axis,Seat},ChestPoint);
                    const V N=Corner.Normal;
                    const double Room=FMath::Min3(Points[0]|N,Points[1]|N,Points[2]|N)-Corner.Height;
                    if(Room>Best) {Best=Room;*this=Corner;}
                }
            }
            if(Best>=-.04||Gap<=Best+.01) break;
            TracedPoint=FMath::Lerp(TracedPoint,Points[Worst],.5);
        }
        // Every sampled point may have the broad face as its nearest
        // surface. A finite end can still support the chest and clear
        // the whole triangle with a shorter stroke.
        if(!Heel&&Best<-.04) for(int d=0;d<3;++d) {
            double Side=0.;
            if(ChestPoint[d]<=Bounds.Min[d]) Side=-1.;
            else if(ChestPoint[d]>=Bounds.Max[d]) Side=1.;
            else continue;
            const double End=Side>0.?Bounds.Max[d]:-Bounds.Min[d];
            const double Room=FMath::Min3(Points[0][d]*Side,Points[1][d]*Side,Points[2][d]*Side)-End;
            if(Room<=Best) continue;
            Best=Room;Normal=V::ZeroVector;Normal[d]=Side;Height=End;
        }
        return Best;
    }

    // Sampled normals can alternate between adjacent faces of a post.
    // Certify a clear corner only if one plane separates the entire
    // stroke from the stationary box. The two endpoints alone can lie
    // on opposite sides of a grate.
    static bool ClearsRim(const FBox& Bounds,const V (&Old)[3],const V (&Points)[3])
    {
        bool Clear=false;
        RimPlanes(Bounds,Points,[&](V Axis,double Limit) {
            if(FMath::Min3(Points[0]|Axis,Points[1]|Axis,Points[2]|Axis)>=Limit+Clearance&&
                FMath::Min3(Old[0]|Axis,Old[1]|Axis,Old[2]|Axis)>=Limit) Clear=true;
        });
        return Clear;
    }

    // Pressure can spread to a nearby fold. Projecting a distant
    // vertex onto an infinite tangent must not pull it into range.
    // Keep the entire stroke in the neighborhood of the finite hull.
    static double FoldShare(const FBox& Bounds,V Point,V Projected,double Full,double Reach)
    {
        const double Gap2=FMath::Max(Bounds.ComputeSquaredDistanceToPoint(Point),
                                     Bounds.ComputeSquaredDistanceToPoint(Projected));
        if(Gap2>=Reach*Reach) return 0.;
        return 1.-FMath::SmoothStep(Full,Reach,FMath::Sqrt(Gap2));
    }

    // Pressure can spread past the contacting face. Its local stroke
    // has to close any free space first. The shared tangent alone can
    // extend far beyond the end of the actual member.
    template<class Shape>
    static V FoldTravel(const Shape& Hull,const FBox& Bounds,V Point,V Direction,double Stroke)
    {
        if(Bounds.ComputeSquaredDistanceToPoint(Point)>=Stroke*Stroke) return V::ZeroVector;
        Chaos::FVec3 Out;
        const double Gap=Hull.PhiWithNormal(Point,Out);
        V Move=Direction*FMath::Max(.0,Stroke-FMath::Max(.0,Gap));
        // A fold on the far side cannot pull a clear fibre through
        // the nearer face. Retain the slide in its supporting plane.
        // Embedded points still need the full separating stroke.
        const double End=Gap+(Move|Out);
        if(Gap>=0.&&End<0.) Move-=V(Out)*End;
        return Move;
    }

    bool NeedsRim(const V (&Points)[3],const FSkinPlane& Side,const FBox& Bounds,double Reach) const
    {
        const double Depth=Height-FMath::Min3(Points[0]|Normal,Points[1]|Normal,Points[2]|Normal);
        if(Depth>=Reach) return false;
        // A corner already resting on the rim can slide along it
        // to the near face. Keep the wrap when even one point still
        // needs both clearances or the slide would unseat a corner.
        if((Normal|Side.Normal)<0.) return true;
        for(int i=0;i<3;++i) {
            const double Gap=Side.Height-(Points[i]|Side.Normal);
            if(Gap<=0.) continue;
            if(Gap>=Depth||(Points[i]|Normal)<Height) return true;
            // Do not drag a fold from the opposite side across
            // the entire end of the plate.
            if(((Points[i]-Bounds.GetCenter())|Side.Normal)<=-(Bounds.GetExtent()|Side.Normal.GetAbs())) return true;
        }
        return false;
    }

    // Only the oblique supports are needed in addition to the local box.
    static int Supports(const Chaos::FImplicitObject& Hull,TArrayView<FSkinPlane> Planes)
    {
        return Supports(Hull,Planes,FMath::Max(0.,double(Hull.GetMarginf())));
    }
    static int Supports(const Chaos::FImplicitObject& Hull,TArrayView<FSkinPlane> Planes,double Padding)
    {
        int PlaneCount=0;
        Chaos::FVec3 Scale;
        Chaos::FReal SkinMargin;
        const auto* Stone=Chaos::UnwrapImplicit<Chaos::FConvex>(Hull,Scale,SkinMargin);
        if(Stone&&Stone->NumVertices()&&Scale.GetAbsMin()>UE_SMALL_NUMBER) {
            for(int j=0;j<Stone->NumPlanes()&&PlaneCount<Planes.Num();++j) {
                Chaos::FVec3 Axis,Point;
                Stone->GetPlaneNX(j,Axis,Point);
                Axis=V(Axis/Scale).GetSafeNormal();
                if(Axis.GetAbsMax()>.99999||Axis.IsNearlyZero()) continue;
                double Height=-DBL_MAX;
                const V Local=Axis*Scale;
                for(int p=0;p<Stone->NumVertices();++p)
                    Height=FMath::Max(Height,Local|V(Stone->GetVertex(p)));
                Planes[PlaneCount++]={Axis,Height+Padding};
            }
        }
        return PlaneCount;
    }
    V Restore(V Target,V Face,double Level,double BudgetSquared) const
    {
        const double Over=Level-(Normal|Target);
        if(Over<=0.) return V::ZeroVector;
        const V Tangent=V::VectorPlaneProject(Normal,Face);
        const double Square=Tangent.SizeSquared();
        if(Square>1.e-8&&Over*Over<=BudgetSquared*Square)
            return Tangent*(Over/Square);
        return Normal*Over;
    }
};

// A corner shared by adjacent triangles can be pressed against two
// different sides of a post. Keep its earlier supports through the
// stroke. The old point is feasible on every stationary plane.
using FSkinPlanes=TArray<FSkinPlane,TInlineAllocator<4>>;
inline void FitSkinPlanes(const FSkinPlanes& Planes,V Prior,V& Point)
{
    const V Wanted=Point;
    const FSkinPlane* Seated=nullptr;
    const FSkinPlane* Stop=nullptr;
    for(int pass=0;pass<8;++pass) {
        double Worst=0.;
        for(const auto& P:Planes) {
            const double Push=P.Height-(Point|P.Normal);
            if(Push<=.0001) continue;
            if(Planes.Num()>1&&!Seated&&FMath::Abs((Prior|P.Normal)-P.Height)<=.0001) Seated=&P;
            Point+=P.Normal*Push;
            Worst=FMath::Max(Worst,Push);
        }
        if(Worst<.001||Planes.Num()==1) {
            // A second push can leave the first seated face slack.
            // Check the crease even when the last pass has no intrusion.
            if(!Seated||(Point|Seated->Normal)<=Seated->Height+.001) return;
            Stop=Seated;
            break;
        }
    }
    // Clip to the last feasible stroke first. A tight wedge can
    // exhaust this fraction while leaving all motion along the
    // crease unconstrained. Recover that motion on the active pair.
    const bool Relaxing=Stop!=nullptr;
    double Part=1.;
    for(const auto& P:Planes) {
        const double Gap=P.Height-(Point|P.Normal);
        if(Relaxing) {
            if(Gap>.001||(Prior|P.Normal)<P.Height-.0001) return;
            continue;
        }
        if(Gap<=.001) continue;
        const double Room=FMath::Max(.0,(Prior|P.Normal)-P.Height);
        const double Span=Room/(Room+Gap);
        if(Span<Part) { Part=Span; Stop=&P; }
    }
    if(!Stop) return;
    if(!Relaxing) Point=FMath::Lerp(Prior,Point,Part);
    const V A=Stop->Normal;
    const double Reach2=V::DistSquared(Prior,Wanted);
    for(const auto& Other:Planes) {
        const V B=Other.Normal,Line=A^B;
        const double Square=Line.SizeSquared();
        if(Square<1.e-10) continue;
        if(Relaxing) {
            // Both old seats must actually be loaded. The two normal
            // reactions share the same positive divisor |A x B| squared.
            if(FMath::Abs((Prior|B)-Other.Height)>.0001) continue;
            const double GapA=Stop->Height-(A|Wanted),GapB=Other.Height-(B|Wanted),Cos=A|B;
            if(GapA<=Cos*GapB||GapB<=Cos*GapA) continue;
        }
        // Nearest point on the intersection of the two infinite
        // planes, then the interval allowed by every other contact.
        const V Base=Wanted+((B^Line)*(Stop->Height-(A|Wanted))+
            (Line^A)*(Other.Height-(B|Wanted)))/Square;
        if(V::DistSquared(Base,Wanted)>=V::DistSquared(Point,Wanted)) continue;
        double Low=-DBL_MAX,High=DBL_MAX;
        for(const auto& Seat:Planes) {
            if(&Seat==Stop||&Seat==&Other) continue;
            const double Gap=Seat.Height-(Base|Seat.Normal),Slope=Line|Seat.Normal;
            if(Slope>1.e-10) Low=FMath::Max(Low,Gap/Slope);
            else if(Slope<-1.e-10) High=FMath::Min(High,Gap/Slope);
            else if(Gap>1.e-6) {Low=1.;High=0.;break;}
        }
        if(Low>High) continue;
        const V Trial=Base+Line*FMath::Clamp(.0,Low,High);
        if(V::DistSquared(Prior,Trial)<=Reach2+1.e-7&&
           V::DistSquared(Trial,Wanted)<V::DistSquared(Point,Wanted)) Point=Trial;
    }
}

inline void HoldSkinPoint(FSkinPlanes& Planes,V Prior,V& Point,V Normal,double Level)
{
    Level=FMath::Min(Level,Prior|Normal);
    if(auto* Old=Planes.FindByPredicate([&](const FSkinPlane& P){return (P.Normal|Normal)>1.-1.e-10;}))
        Old->Height=FMath::Min(Prior|Old->Normal,FMath::Max(Old->Height,Level));
    else Planes.Add({Normal,Level});
    FitSkinPlanes(Planes,Prior,Point);
}

// Restoring the second contact can put a corner back through the
// first. A moving receiver has no claim on the solid beneath it.
// Keep all earlier contacts, including a plane supplied by a weld.
inline V SlideOnSkinPlanes(const FSkinPlanes& Planes,V Prior,V Point,V Face,double BudgetSquared,V Unloaded,double Draw)
{
    const V Wanted=Point;
    for(const auto& Seat:Planes)
        Point+=Seat.Restore(Point,Face,Seat.Height,BudgetSquared);
    if(Planes.Num()>1) FitSkinPlanes(Planes,Prior,Point);
    if(Point==Wanted) return Point;
    // The incoming stroke may already have spent its full travel.
    // Sliding along a second solid cannot buy that distance again.
    const double Reach2=FMath::Max(BudgetSquared,V::DistSquared(Prior,Wanted));
    const V Used=Point-Wanted;
    // A bend can still fit entirely within the material at its free pose.
    // Taking that slack away forces a moving hook through the ankle.
    if((V::DistSquared(Prior,Point)<=Reach2+1.e-7||V::DistSquared(Unloaded,Point)<=Draw*Draw)&&
       (Planes.Num()==1||((Used|Face)>=-.0001&&V::VectorPlaneProject(Used,Face).SizeSquared()<=BudgetSquared)))
        return Point;

    // Each seat could afford its own slide, but the whole corner has
    // only one stroke. Find the nearest common point on the moving
    // face. Each newly violated boundary must contain the new nearest
    // point, so clip its line against all earlier seats.
    V Shift=V::ZeroVector;
    int i=0;
    for(;i<Planes.Num();++i) {
        const auto& Seat=Planes[i];
        const double Gap=Seat.Height-(Wanted|Seat.Normal);
        if(Gap-(Shift|Seat.Normal)<=.0001) continue;
        const V Line=Face^Seat.Normal;
        const double Square=Line.SizeSquared();
        if(Square<1.e-16) break;
        const V Base=(Line^Face)*(Gap/Square);
        const double Left=BudgetSquared-Base.SizeSquared();
        if(Left< -1.e-7) break;
        double High=FMath::Sqrt(FMath::Max(0.,Left)/Square),Low=-High;
        // Intersect this boundary with both the transverse allowance
        // and the reach from the previous world-space point.
        const V Offset=Wanted-Prior+Base;
        const double Mid=-(Offset|Line)/Square;
        const double Room=Reach2-(Offset+Line*Mid).SizeSquared();
        if(Room< -1.e-7) break;
        const double Half=FMath::Sqrt(FMath::Max(0.,Room)/Square);
        Low=FMath::Max(Low,Mid-Half);
        High=FMath::Min(High,Mid+Half);
        if(Low>High) break;
        for(int j=0;j<i;++j) {
            const auto& Other=Planes[j];
            const double Need=Other.Height-((Wanted+Base)|Other.Normal);
            const double Slope=Line|Other.Normal;
            // Divide only when the boundary cuts the finite interval.
            const double A=Slope*Low,B=Slope*High;
            if(Need<=FMath::Min(A,B)+1.e-7) continue;
            if(Need>FMath::Max(A,B)+1.e-7) {Low=1.;High=0.;break;}
            if(Slope>0.) Low=FMath::Min(High,Need/Slope);
            else High=FMath::Max(Low,Need/Slope);
        }
        if(Low>High) break;
        Shift=Base+Line*FMath::Clamp(.0,Low,High);
    }
    if(i==Planes.Num()) return Wanted+Shift;
    // In a closed wedge the moving contact must yield before a
    // stationary support. Remove its tangential leverage.
    Point=Wanted;
    FitSkinPlanes(Planes,Prior,Point);
    return Point;
}

// A separating plane common to the starting and finishing vertices
// clears every interpolated triangle in the patch. Of planes that
// already separate the starting pose from the solid, prefer the one
// requiring least movement of the arriving flesh.
template<class Convex>
inline bool HoldSkinPatch(const Convex& Hull,const FBox& Bounds,
    TConstArrayView<V> From,TConstArrayView<V> To,FSkinPlane& Stop,double Clearance=FSkinPlane::Clearance)
{
    FBox Motion(ForceInit);
    for(int k=0;k<From.Num();++k) {Motion+=From[k];Motion+=To[k];}
    if(!Motion.Intersect(Bounds)) return false;
    const Chaos::FImplicitObject* Cooked=nullptr;
    if constexpr(requires { Hull.Cooked; }) Cooked=Hull.Cooked;
    else if constexpr(std::is_base_of_v<Chaos::FImplicitObject,Convex>) Cooked=&Hull;
    double Loss=DBL_MAX;
    auto Plane=[&](V Axis,double Height,bool Projected=false) {
        double Floor=Height+Clearance;
        for(V P:From) Floor=FMath::Min(Floor,P|Axis);
        if(Floor<Height-.001) return;
        double Work=0.;
        for(V P:To) Work+=FMath::Square(FMath::Max(.0,Floor-(P|Axis)));
        // Outside a bevel the nearest point on the leading polygon need
        // not be the nearest point on the convex. Its apparent tangent
        // can cut a neighbour. Before clearing the whole stroke, require
        // the farthest cooked vertex to lie behind the proposed plane.
        if(Projected&&Work<1.e-8&&Cooked) {
            Chaos::FVec3 Scale;
            Chaos::FReal Margin;
            const auto* Shape=Chaos::UnwrapImplicit<Chaos::FConvex>(*Cooked,Scale,Margin);
            if(Shape&&Shape->NumVertices()) {
                const V Local=Axis*V(Scale);
                int32 Tip=INDEX_NONE;
                if((Local|V(Shape->Support(Local,0.,Tip)))>Floor+.001) return;
            }
        }
        if(Work<Loss) {Loss=Work;Stop={Axis,Floor};}
    };
    for(int j=0;j<3;++j) {
        V Axis=V::ZeroVector; Axis[j]=1.;
        Plane(Axis,Bounds.Max[j]);
        Plane(-Axis,-Bounds.Min[j]);
    }
    // A departing face can graze a corner between two axial normals.
    // When the whole target has passed the side, offer the steepest
    // tangent there that still supports the entire previous triangle.
    // The usual pressure comparison keeps any closer hull contact.
    if(Loss<DBL_MAX&&Loss>0.&&From.Num()==3&&To.Num()==3) {
        const V Mid=Bounds.GetCenter(),Half=Bounds.GetExtent();
        const FSkinPlane Face{Stop.Normal,(Mid|Stop.Normal)+(Half|Stop.Normal.GetAbs())};
        const double Seat=FMath::Min3(From[0]|Face.Normal,From[1]|Face.Normal,From[2]|Face.Normal);
        const bool Lifted=Seat>Stop.Height+.001;
        const bool Seated=Clearance>=FSkinPlane::Clearance&&Seat>=Face.Height+Clearance;
        // After the entire free face has crossed the solid, its destination
        // alone does not tell which rim is nearer to the entering patch.
        // An old vertex just below the top can clear that edge on a much
        // shorter tangent than the one beneath the beam.
        const double FarFace=(Mid|Face.Normal)-(Half|Face.Normal.GetAbs());
        const bool Through=Lifted&&FMath::Max3(To[0]|Face.Normal,To[1]|Face.Normal,To[2]|Face.Normal)<FarFace-Clearance;
        if(Face.Height<=Stop.Height&&(Lifted||Seated)) for(int j=0;j<3;++j) if(Face.Normal[j]==0.) {
            V Side=V::ZeroVector;
            Side[j]=FMath::Sign(To[0][j]-Mid[j]);
            const double Height=(Side|Mid)+Half[j];
            const double Nearest=FMath::Min3(To[0]|Side,To[1]|Side,To[2]|Side);
            if(!Lifted) {
                // A seated patch cannot turn its support. It can leave
                // the finite face if the whole triangle clears the side
                // before any corner loses the old face. Axial gaps are
                // linear on this chord. Keep the full margin on both.
                if(Nearest<Height+Clearance) continue;
                double Enter=0.,Leave=1.;
                for(int k=0;k<3;++k) {
                    const double A=From[k]|Side,B=To[k]|Face.Normal;
                    if(A<Height+Clearance) Enter=FMath::Max(Enter,(Height+Clearance-A)/((To[k]|Side)-A));
                    if(B<Stop.Height) {
                        const double Start=From[k]|Face.Normal;
                        Leave=FMath::Min(Leave,(Start-Stop.Height)/(Start-B));
                    }
                    if(Enter>Leave) break;
                }
                if(Enter<=Leave) return false;
                continue;
            }
            if(!Through&&Nearest<=Height+Clearance) continue;
            if(Side[j]==0.) Side[j]=1.;
            for(int k=0;k<(Through?2:1);++k) {
                const V Axis=k?-Side:Side;
                const double RimHeight=(Axis|Mid)+Half[j];
                // The old print can be just inside a lip while the
                // leading toes have already cleared it. Offer the rim
                // tangent for the trailing corner too. A central strike
                // or one straddling both ends still stops on the face.
                const bool Peeling=Through&&
                    FMath::Min3(From[0]|Axis,From[1]|Axis,From[2]|Axis)>=RimHeight-FSkinPlane::Clearance&&
                    FMath::Max3(To[0]|Axis,To[1]|Axis,To[2]|Axis)>RimHeight;
                if(!Peeling&&(k||Nearest<=Height+Clearance)) {
                    if(FMath::Max3(From[0]|Axis,From[1]|Axis,From[2]|Axis)<RimHeight) continue;
                    // A broad patch can already span both edges. Require
                    // one material point to travel between them.
                    bool Crossed=false;
                    for(int i=0;i<3;++i)
                        Crossed|=(From[i]|Axis)>=RimHeight-Clearance&&(To[i]|Axis)<RimHeight-2.*Half[j]-Clearance;
                    if(!Crossed) continue;
                }
                const auto Rim=Face.RollToward({Axis,RimHeight},From[0],From[1],From[2]);
                Plane(Rim.Normal,Rim.Height);
                if(Loss<1.e-8) return false;
            }
        }
    }
    // Chaos can normalize a submillimetre box gap to zero and
    // return an arbitrary axis. A sample outside the bounds has a
    // known separator. Use that instead of a plane through the solid.
    bool ZeroGap=false;
    auto OuterGap=[&](V At,Chaos::FVec3& Axis,double Gap) {
        if(Gap!=0.) return Gap;
        ZeroGap=true;
        const V Offset=At-Bounds.GetClosestPointTo(At);
        const double Depth=Offset.Size();
        if(Depth>0.) Axis=Chaos::FVec3(Offset/Depth);
        return Depth;
    };
    // Project from inside each simplex toward its least clear point.
    // The directional derivative changes sign at the minimum distance
    // on that chord. This also resolves long, oblique rail braces.
    // The last search visits From alone. Retain its final point. The
    // centroid and every update toward a vertex lie in that triangle.
    V ContactSample=V::ZeroVector;
    for(int Count:{From.Num()+To.Num(),From.Num()}) {
        if(Loss<1.e-8) return false;
        auto Point=[&](int i) {return i<From.Num()?From[i]:To[i-From.Num()];};
        V& P=ContactSample;
        P=V::ZeroVector;
        for(int i=0;i<Count;++i) P+=Point(i);
        P/=Count;
        [[maybe_unused]] int MidpointPlane=INDEX_NONE;
        for(int pass=0;pass<9;++pass) {
            Chaos::FVec3 Axis;
            double Gap;
            if constexpr(requires { Hull.PhiAtMidpoint(P,Axis,MidpointPlane); })
                Gap=Hull.PhiAtMidpoint(P,Axis,MidpointPlane);
            else Gap=Hull.PhiWithNormal(P,Axis);
            Gap=OuterGap(P,Axis,Gap);
            Plane(Axis,(P|Axis)-Gap,Gap>0.);
            if(Loss<1.e-8) return false;
            if(Gap<=0.) break;
            V Toward=Point(0);
            for(int i=1;i<Count;++i) if((Point(i)|Axis)<(Toward|Axis)) Toward=Point(i);
            const V D=Toward-P;
            if((D|Axis)>-.001) break;
            double Lo=0.,Hi=1.;
            int Ends[2]={INDEX_NONE,INDEX_NONE};
            [[maybe_unused]] uint32 Rivals=0;
            ZeroGap=false;
            for(int n=0;n<10;++n) {
                const double T=(Lo+Hi)*.5;
                const V Probe=P+D*T;
                double Phi;
                if constexpr(requires {Hull.PhiOnChord(Probe,Axis,P,D,Lo,Hi,Ends,Rivals);})
                    Phi=Hull.PhiOnChord(Probe,Axis,P,D,Lo,Hi,Ends,Rivals);
                else Phi=Hull.PhiWithNormal(Probe,Axis);
                Phi=OuterGap(Probe,Axis,Phi);
                Plane(Axis,(Probe|Axis)-Phi,Phi>0.);
                if(Loss<1.e-8) return false;
                if((D|Axis)>0.) Hi=T;
                else Lo=T;
            }
            // A zero gap can replace the normal after PhiOnChord has
            // selected its endpoint. Never reuse that bracket.
            MidpointPlane=!ZeroGap&&Ends[0]==Ends[1]?Ends[0]:INDEX_NONE;
            P+=D*(.5*(Lo+Hi));
        }
    }
    // A long thin triangle grazing an edge may have a separator
    // narrower than the normal search can resolve. Test the remaining
    // triangle/box separating axes. A plane outside the box is also
    // outside the actual convex, including cases with a bevel.
    // A proposed stop can still have a small axial debt even when
    // every point clears a sloping rim. For an exact crossing query
    // accept a separating edge plane before demanding more stroke.
    if((Loss==DBL_MAX||Clearance==0.)&&From.Num()==3) {
        // Keep the original pressure solution if these extra axes
        // cannot prove separation. Contact prices determine the next
        // vertex's stroke as well as the current one.
        const bool HaveStop=Loss<DBL_MAX;
        const FSkinPlane Priced=HaveStop?Stop:FSkinPlane{};
        FSkinPlane::RimPlanes(Bounds,From,Plane);
        if(Clearance==0.&&Loss<1.e-8) return false;
        if(HaveStop) Stop=Priced;
    }
    // An edge resting on a bevel can overlap the box on all axes.
    // The contact cone can be narrower than the resolution of the
    // distance search. Complete the separating axes on the cooked
    // hull only when the old triangle had no usable support.
    if(Loss==DBL_MAX&&From.Num()==3) {
        if constexpr(requires { Hull.EnclosesPatch(From,ContactSample); })
            if(Hull.EnclosesPatch(From,ContactSample)) return false;
        if(Cooked) {
            Chaos::FVec3 Scale;
            Chaos::FReal Margin;
            const auto* Shape=Chaos::UnwrapImplicit<Chaos::FConvex>(*Cooked,Scale,Margin);
            if(Shape&&Shape->NumVertices()&&Scale.GetAbsMin()>UE_SMALL_NUMBER) {
                auto Vertex=[&](int i){return V(Shape->GetVertex(i))*V(Scale);};
                auto Support=[&](V Axis,V Point) {
                    if(!Axis.Normalize()) return;
                    const double Seat=FMath::Min3(From[0]|Axis,From[1]|Axis,From[2]|Axis);
                    if((Point|Axis)>Seat+.001) return;
                    double Height=-DBL_MAX;
                    const V Local=Axis*V(Scale);
                    for(int i=0;i<Shape->NumVertices();++i) {
                        Height=FMath::Max(Height,Local|V(Shape->GetVertex(i)));
                        if(Height>Seat+.001) return;
                    }
                    // GetVertex gives the outside of the cooked shape.
                    // Chaos subtracts its solver margin from the support
                    // core. Adding it here expands the hem a second time.
                    Plane(Axis,Height);
                };
                const V Face=(From[1]-From[0])^(From[2]-From[0]);
                Support(Face,Vertex(0));
                Support(-Face,Vertex(0));
                for(int i=0;i<Shape->NumPlanes()&&Loss>=1.e-8;++i) {
                    Chaos::FVec3 Axis,Origin;
                    Shape->GetPlaneNX(i,Axis,Origin);
                    Support(V(Axis/Scale),V(Origin*Scale));
                }
                for(int i=0;i<Shape->NumEdges()&&Loss>=1.e-8;++i) {
                    const V A=Vertex(Shape->GetEdgeVertex(i,0));
                    const V Edge=Vertex(Shape->GetEdgeVertex(i,1))-A;
                    for(int j=0;j<3;++j) {
                        const V Axis=Edge^(From[(j+1)%3]-From[j]);
                        Support(Axis,A);
                        Support(-Axis,A);
                    }
                }
            }
        }
        if(Loss<1.e-8) return false;
    }
    return Loss<DBL_MAX;
}

// A loose surface can drag a fold around a lip until the material
// underneath yields. Re-seat the fold on the current solid from its
// pressure-fitted side. An infinite tangent from an earlier contact
// cannot hold material across a gap in the current pose.
template<class Convex>
inline V ReleaseFold(const Convex& Hull,const FBox& Bounds,V Bed,V Pulled,double Draw)
{
    // Bed and Pulled share the *end* frame of the obstacle. Keep
    // normal pressure even when a closing plate has overtaken Bed.
    const V Tip=Bed+(Pulled-Bed).GetClampedToMaxSize(Draw);
    if(!Bounds.ExpandBy(FSkinPlane::Clearance).Intersect(FBox(Bed.ComponentMin(Tip),Bed.ComponentMax(Tip))))
        return Tip;
    Chaos::FVec3 Axis;
    const double Depth=Hull.PhiWithNormal(Bed,Axis);
    if(Depth<FSkinPlane::Clearance)
        return Bed+V(Axis)*(FSkinPlane::Clearance-Depth);
    // Don't draw through a thin bevel and land clear on the far side.
    FSkinPlane Wall;
    if(!HoldSkinPatch(Hull,Bounds,MakeArrayView(&Bed,1),MakeArrayView(&Tip,1),Wall)) return Tip;
    const double Length=(Bed-Tip)|Wall.Normal;
    if(Length<=UE_DOUBLE_SMALL_NUMBER) return Bed;
    return FMath::Lerp(Bed,Tip,FMath::Clamp(((Bed|Wall.Normal)-Wall.Height)/Length,0.,1.));
}

// A rail can pass through the middle of a face while all corners stay
// outside. Each signed-distance query gives a supporting plane of the
// convex solid. Keep the polygon on the side that can still be deeper.
// This runs only during input replay and never moves the player's skin.
inline double ProbeTriangle(const Chaos::FImplicitObject& Hull,V A,V B,V C,V& Witness,double Depth=.25)
{
    TArray<V,TInlineAllocator<24>> Polygon{A,B,C},Next;
    for(int Pass=0;Pass<20&&!Polygon.IsEmpty();++Pass) {
        V Centre=V::ZeroVector;
        for(V P:Polygon) Centre+=P;
        Centre/=Polygon.Num();
        Chaos::FVec3 Normal;
        const double Gap=Hull.PhiWithNormal(Centre,Normal);
        if(-Gap>Depth) {Depth=-Gap;Witness=Centre;}
        Next.Reset();
        auto Beyond=[&](V P){return ((P-Centre)|Normal)+Gap+Depth+1.e-5;};
        V From=Polygon.Last();
        double D0=Beyond(From);
        for(V To:Polygon) {
            const double D1=Beyond(To);
            if((D0<0.)!=(D1<0.)) Next.Add(From+(To-From)*(D0/(D0-D1)));
            if(D1<0.) Next.Add(To);
            From=To;D0=D1;
        }
        Swap(Polygon,Next);
    }
    return Depth;
}
