#include "Simulation.h"
#include "StreetLens.h"
#include "FractureBond.h"
#include "ContactHull.h"
#include "BracketLoad.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "Async/ParallelFor.h"
#include "Misc/ScopeExit.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/PointLightComponent.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsEngine/BodySetup.h"
#include "Physics/GenericPhysicsInterface.h"
#include "Chaos/ShapeInstance.h"
#include "EventsData.h"
#include "EventManager.h"

// A planted hand can carry the weight and momentum of the torso.
// Its share of the impulse cannot stop it faster than it arrived.
static constexpr double LimbArrest(double ImpulseSpeed,double Closing)
{
    return ImpulseSpeed<Closing?ImpulseSpeed:Closing;
}
static_assert(LimbArrest(1771.,473.)==473.);
static_assert(LimbArrest(970.,1500.)==970.);
static_assert(LimbArrest(3200.,0.)==0.);

// The reinforcing grid is embedded in the slab. Only draw broken ends
// where a bar crosses an irregular rim. Its short hook turns with the body.
template<typename LayersType>
static void ReinforcingSteel(Skin* MeshBody,const FPart& Piece,const TArray<V>& Rim,
                            FRandomStream& Noise,int Section,FSlabSteel& Grid,const LayersType& Layers)
{
    // Section the torn pour once at each bar depth. Even the unchipped
    // polygon may taper to less than the usual 12 cm of embedment.
    V Centre=V::ZeroVector;
    for(const V& Corner:Rim) Centre+=Corner;
    Centre/=Rim.Num();
    using Plan=FVector2D;
    TArray<TPair<Plan,Plan>> Cuts[2];
    // Consecutive cuts normally follow a short stretch of one lip.
    // Keep their order, including ties at a shared corner.
    constexpr int RunLength=16;
    TArray<FBox2D,TInlineAllocator<32>> Bounds[2];
    const double Depth=Piece.Size.X*.21;
    for(int Side=0;Side<2;++Side) {
        const double X=Side?Depth:-Depth;
        for(const auto& Layer:Layers) for(int i=0;i+2<Layer.Faces.Num();i+=3) {
            const V& A=Layer.Positions[Layer.Faces[i]];
            const V& B=Layer.Positions[Layer.Faces[i+1]];
            const V& C=Layer.Positions[Layer.Faces[i+2]];
            const bool AB=(A.X<X)!=(B.X<X),AC=(A.X<X)!=(C.X<X);
            if(!AB&&!AC) continue;
            auto Cut=[&](V L,V R) {
                const V D=FMath::Lerp(L,R,(X-L.X)/(R.X-L.X))-Centre;
                return Plan(D.Y,D.Z);
            };
            if(Cuts[Side].Num()%RunLength==0) Bounds[Side].Emplace(ForceInit);
            const auto& Edge=Cuts[Side].Emplace_GetRef(AB?Cut(A,B):Cut(B,C),AC?Cut(A,C):Cut(B,C));
            auto& Box=Bounds[Side].Last();
            Box+=Edge.Key;
            Box+=Edge.Value;
            // UE interpolates as Start + (End - Start)*t. Enclose that
            // endpoint too, even if subtraction rounded the last bit.
            Box+=Edge.Key+(Edge.Value-Edge.Key);
        }
    }
    // Preserve a buried pivot. On a thin corner move the whole bar
    // to the nearest surviving section, one radius towards its hub.
    auto Seat=[&](V Pivot) {
        const int Face=Pivot.X>0.?1:0;
        const auto& Pour=Cuts[Face];
        const Plan Ray(Pivot.Y-Centre.Y,Pivot.Z-Centre.Z);
        bool Buried=true;
        for(int i=0;i<Pour.Num();i+=RunLength) {
            // The cross product is linear over the rectangle. Only
            // skip it when both product intervals are strictly apart.
            const auto& Box=Bounds[Face][i/RunLength];
            const double A0=Ray.X*Box.Min.Y,A1=Ray.X*Box.Max.Y;
            const double B0=Ray.Y*Box.Min.X,B1=Ray.Y*Box.Max.X;
            if(FMath::Min(A0,A1)>FMath::Max(B0,B1)||FMath::Max(A0,A1)<FMath::Min(B0,B1)) continue;
            const int End=FMath::Min(i+RunLength,Pour.Num());
            for(int j=i;j<End;++j) {
                const auto& Edge=Pour[j];
                const double A=Ray^Edge.Key,B=Ray^Edge.Value;
                if((A<0.)==(B<0.)) continue;
                const double Hit=(Edge.Key^Edge.Value)/(B-A);
                if(Hit>0.&&Hit<=1.) Buried=!Buried;
            }
        }
        if(Buried) return Pivot;
        Plan SeatPoint=Plan::ZeroVector;
        double Best=DBL_MAX;
        for(int i=0;i<Pour.Num();i+=RunLength) {
            if(Bounds[Face][i/RunLength].ComputeSquaredDistanceToPoint(Ray)>Best) continue;
            const int End=FMath::Min(i+RunLength,Pour.Num());
            for(int j=i;j<End;++j) {
                const auto& Edge=Pour[j];
                const Plan Near=FMath::ClosestPointOnSegment2D(Ray,Edge.Key,Edge.Value);
                const double Gap=(Ray-Near).SizeSquared();
                if(Gap<Best) {Best=Gap;SeatPoint=Near;}
            }
        }
        const V Inside(0.,SeatPoint.X,SeatPoint.Y);
        return V(Pivot.X,Centre.Y,Centre.Z)+Inside-Inside.GetClampedToMaxSize(FExposedBar::Radius);
    };
    TArray<V> P,Normals;
    TArray<FVector2D> ST;
    TArray<int32> Faces;
    for(int k=0;k<Rim.Num();k++) {
        const V A=Rim[k],B=Rim[(k+1)%Rim.Num()];
        const V Side=B-A;
        const int Across=FMath::Abs(Side.Y)>FMath::Abs(Side.Z)?1:2;
        if(FMath::Abs(Side[Across])<31.) continue;
        const V Out=Side^V::ForwardVector;
        const V Axis=Across==1?Up*FMath::Sign(Out.Z):V::RightVector*FMath::Sign(Out.Y);
        constexpr double Spacing=26.;
        const double Start=FMath::Min(A[Across],B[Across]),End=FMath::Max(A[Across],B[Across]);
        for(double Along=FMath::CeilToDouble(Start/Spacing)*Spacing;Along<End;Along+=Spacing) {
            if(Noise.FRand()<.53f) continue;
            const double T=(Along-A[Across])/Side[Across];
            V Root=FMath::Lerp(A,B,T);
            Root.X=Across==1?Depth:-Depth;
            const V Pivot=Root-Axis*12.;
            Root+=Seat(Pivot)-Pivot;
            const double Length=Noise.FRandRange(24.,94.);
            const V Twist=(Axis^V::ForwardVector);
            const V Hook=V::ForwardVector*Noise.FRandRange(-.79,.79)+Twist*Noise.FRandRange(-.52,.52);
            auto& Bar=Grid.Bars.AddDefaulted_GetRef();
            constexpr int Sides=FExposedBar::Sides;
            for(int j=0;j<FExposedBar::Rings;j++) {
                const double U=double(j)/3.;
                const double Flex=FMath::Max(0.,2*U-1.);
                V At=Root+Axis*(Length*U-12)+Hook*(Flex*Flex*Length*.57);
                Bar.Rest[j]=At;
                V Normal=(Axis+Hook*(2.*Flex)).GetSafeNormal();
                V L=(Normal^Twist).GetSafeNormal();
                V H=Normal^L;
                for(int s=0;s<Sides;s++) {
                    const double Angle=2*PI*s/Sides;
                    V D=L*FMath::Cos(Angle)+H*FMath::Sin(Angle);
                    int Index=P.Num();
                    const V Offset=D*(j==3?1.19:FExposedBar::Radius);
                    Grid.Offsets.Add(At-Bar.Rest[0]+Offset);
                    P.Add(At+Offset);
                    Normals.Add(D);
                    ST.Emplace(double(s)/Sides,U);
                    if(j) {
                        int Next=Index+(s==Sides-1?1-Sides:1);
                        Faces.Append({Index-Sides,Index,Next-Sides,Next-Sides,Index,Next});
                    }
                }
            }
        }
    }
    if(!P.Num()) return;
    MeshBody->CreateMeshSection(Section,P,Faces,Normals,ST,{},{},false);
    Grid.Section=Section;
    Grid.Normals=MoveTemp(Normals);
}

// A shop return has one material frame all the way across the bay.
// Clipping preserves that frame as a normalized UV window, including
// on bare clay. A core from behind a facing has no such elevation.
struct FShopElevation {
    static constexpr double Width=1736.,Height=410.;
    static bool Brick(const FPart& Piece) {
        return Piece.Brickwork()&&Piece.Facing.IsEmpty()&&
            FMath::IsNearlyEqual(Piece.Size.Y,Width*Piece.UV.R,.001)&&
            FMath::IsNearlyEqual(Piece.Size.Z,Height*Piece.UV.G,.001);
    }
    // Expose one complete bearing under the first hole in a full
    // height return. It is still bonded. Only the paid plug departs.
    static void SplitBed(const FPart& Wall,TArray<FPart>& Pieces) {
        if(!Brick(Wall)||Wall.UV.G!=1.f||Wall.UV.R<1.f||Wall.BulkDensity>0.||
           FMath::Abs(Wall.Angle.Quaternion().GetAxisZ().Z-1.)>.0001||
           Pieces.Num()<2||Pieces[0].Kind!=FPart::Loose) return;
        const double Base=Wall.Center.Z-.5*Wall.Size.Z;
        const double Lip=Pieces[0].Center.Z-.5*Pieces[0].Size.Z-Base;
        const double BedRise=Wall.CourseHeight()*FMath::FloorToDouble(Lip/Wall.CourseHeight());
        if(BedRise<=0.) return;
        const double Minimum=2.*Wall.Area()/Wall.Kilograms();
        TArray<FPart> Divided;
        Divided.Add(Pieces[0]);
        for(int i=1;i<Pieces.Num();++i) {
            const auto& Cell=Pieces[i];
            const double Level=Base+BedRise-Cell.Center.Z+.5*Cell.Size.Z;
            if(Level<=0.||Level>=Cell.Size.Z) {Divided.Add(Cell);continue;}
            // Reflect two sites across the same physical joint. Cells
            // clips both halves in the inherited UV frame. Leave the
            // entire bed intact if one half cannot become a rigid body.
            auto Halves=Cell.Cells({{0.,Level-1.},{0.,Level+1.}});
            if(Halves.Num()!=2||Halves[0].Area()<Minimum||Halves[1].Area()<Minimum||
               FMath::Abs(Halves[0].Area()+Halves[1].Area()-Cell.Area())>.001) return;
            Divided.Append(MoveTemp(Halves));
        }
        Pieces=MoveTemp(Divided);
    }

    // The UV window fixes the fragment's centre in the original
    // wall. Both mortar and aggregate stay put through later cuts.
    static FVector2D Origin(const FPart& Piece) {
        return FVector2D((Piece.UV.B+.5*Piece.UV.R-.5)*Width,(1.-Piece.UV.A-.5*Piece.UV.G)*Height);
    }
    static double Course(const FPart& Piece,double Z) {
        return -(Origin(Piece).Y+Z)/Piece.CourseHeight();
    }

    struct FStep { double T,Loss; };
    static void BrokenEdge(const FPart& Piece,V A,V B,TArray<FStep>& Steps,FRandomStream& Noise) {
        const bool Rise=FMath::Abs(B.Z-A.Z)>.5*FMath::Abs(B.Y-A.Y);
        const double Row=FMath::FloorToDouble(Course(Piece,.5*(A.Z+B.Z)));
        auto Phase=[&](V Q) {
            if(Rise) return Course(Piece,Q.Z);
            return (Origin(Piece).X+Q.Y)/21.6+.5*Row;
        };
        // A missing header leaves about half a brick on a rising edge.
        // On a horizontal tear one missing course sets the depth.
        auto Loss=[&]() {
            return Noise.FRand()<.44f?Noise.FRandRange(.59,1.)*(Rise?10.1:Piece.CourseHeight()):0.;
        };
        const double Start=Phase(A),Finish=Phase(B),Span=FMath::Abs(Finish-Start);
        const double First=Finish>Start?FMath::CeilToDouble(Start)-Start:Start-FMath::FloorToDouble(Start);
        const int Base=Steps.Num();
        Steps.Add({0.,0.});
        double Prior=Loss();
        // Keep the existing per-edge limit on long pieces. Leave a
        // narrow transition across the mortar between adjacent courses.
        const int Stride=FMath::Max(1,FMath::CeilToInt(Span/28.));
        for(double Joint=First;Joint<Span-.15;Joint+=Stride) {
            if(Joint<.15) continue;
            const double After=Loss();
            Steps.Add({(Joint-.07)/Span,Prior});
            Steps.Add({(Joint+.07)/Span,After});
            Prior=After;
        }
        if(Steps.Num()==Base+1) Steps.Add({.5,0.});
    }
    static FVector2D Lining(const FPart& Piece,V Point) {
        const auto Base=Origin(Piece);
        return FVector2D(Base.X+Point.Y,.5*Height-Base.Y-Point.Z)/227.;
    }
};

// Sample a torn face at the bed and head joints of the scan. The
// underlying convex hull remains the envelope of the broken core.
// The outside wythe loses only material inside that envelope.
struct FCourseRim
{
    TArray<V> Front,Back;
    TArray<double> Along;
    struct FChip { double Scar,Draw; bool Bonded=false; };
    TArray<FChip> Missing;
    TArray<double,TInlineAllocator<8>> Loss;
    TArray<int32,TInlineAllocator<8>> Start;
    static double RowsOnFace(const FPart& Piece) {
        return FCString::Atoi(*Piece.Facing.Right(1))*(Piece.Finish==TEXT("brick")?112.:27.);
    }
    // A blown sash uncovers the side of the standing pier before
    // the pier itself tears. Recess the beds and chipped headers into
    // the reveal. Leave all four seams on the original contact prism.
    static bool Reveal(const FPart& Piece,V A,V B,V Hub,TArray<V>& Points,TArray<V>& Normals,
        TArray<FVector2D>& Tex,TArray<int32>& Faces)
    {
        if(FMath::Abs(B.Y-A.Y)>.001) return false;
        const double Count=RowsOnFace(Piece);
        const double First=(Piece.UV.A+(.5-A.Z/Piece.Size.Z)*Piece.UV.G)*Count;
        const double Span=(A.Z-B.Z)*Piece.UV.G*Count/Piece.Size.Z;
        if(FMath::Abs(Span)<1.2) return false;
        const V Out=((B-A)^V::ForwardVector).GetSafeNormal();
        const double Project=(Hub.Z-A.Z)/(B.Z-A.Z);
        const double Air=FMath::Max(0.,(A-Hub)|Out);
        const int Base=Points.Num();
        constexpr double Depths[]={0.,.11,.36,.63,.91,1.};
        constexpr int Width=UE_ARRAY_COUNT(Depths);
        const double U=Piece.UV.B+(.5+A.Y/Piece.Size.Y)*Piece.UV.R;
        auto Slice=[&](double T,bool Joint) {
            const V At=FMath::Lerp(A,B,T);
            // The whole slice stays inside the triangle A, B, Hub
            // even on a narrow remnant beside an earlier breach.
            const double Limit=T<=0.||T>=1.?0.:Air*.46*(T<Project?T/Project:(1.-T)/(1.-Project));
            const int Course=FMath::FloorToInt(First+Span*T);
            FRandomStream Grain(GetTypeHash(FMath::RoundToInt(4096.*U))^(uint32(Course)*0x9e3779b9u));
            for(int j=0;j<Width;++j) {
                V Q=At-V::ForwardVector*(Depths[j]*Piece.Size.X);
                if(j&&j<Width-1) {
                    const double Loss=Grain.FRandRange(.09,.76)+(Joint?Grain.FRandRange(.81,1.91):0.);
                    Q-=Out*FMath::Min(Limit,Loss);
                }
                const int k=Points.Add(Q);
                Tex.Emplace(Q.X/128.+Piece.UV.B,Q.Z/128.+Piece.UV.A);
                Normals.Add(Out);
                if(k>=Base+Width&&j) Faces.Append({k-Width-1,k-1,k,k-Width-1,k,k-Width});
            }
        };
        Slice(0.,false);
        const double Rows=FMath::Abs(Span);
        const double Next=Span>0.?FMath::CeilToDouble(First)-First:First-FMath::FloorToDouble(First);
        for(double Bed=Next;Bed<Rows-.15;Bed+=1.) if(Bed>.15) {
            Slice((Bed-.115)/Rows,false);
            Slice(Bed/Rows,true);
            Slice((Bed+.115)/Rows,false);
        }
        Slice(1.,false);
        for(int k=Base;k<Points.Num();++k) {
            const int j=(k-Base)%Width;
            const V Into=Points[k+(j+1<Width)]-Points[k-(j>0)];
            const V Along=Points[k+Width<Points.Num()?k+Width:k]-Points[k>=Base+Width?k-Width:k];
            Normals[k]=(Into^Along).GetSafeNormal(1.e-6,Out);
        }
        return true;
    }
    void Cut(const FPart& Piece,const FPart& Body,V Relative,V Middle,FRandomStream& Noise,TConstArrayView<FPart> Course) {
        const bool Brick=Piece.Finish==TEXT("brick");
        const double Rows=RowsOnFace(Piece);
        const double Units=Brick?70.:29.;
        // A detached window member keeps its fired face and bond
        // pattern even after the surrounding aperture is gone.
        const bool ShedCourse=Brick&&(Body.Kind==FPart::Loose||Body.HasWindows());
        Middle.X=.5*Piece.Size.X;
        auto Position=[&](FVector2D Pt) {return V(Middle.X,(Pt.X-.5)*Piece.Size.Y,(Pt.Y-.5)*Piece.Size.Z);};
        auto InBody=[&](V Q){
            return FVector2D(.5+(Q.Y+Relative.Y)/Body.Size.Y,.5+(Q.Z+Relative.Z)/Body.Size.Z);
        };
        for(int i=0;i<Piece.Outline.Num();i++) {
            Start.Add(Front.Num());
            const V A=Position(Piece.Outline[i]),B=Position(Piece.Outline[(i+1)%Piece.Outline.Num()]);
            Front.Add(A);Along.Add(0.);Missing.Add({0.,0.});
            if(Piece.Kind==FPart::Wall&&!Piece.TornEdges.Contains(i)) continue;
            // Contact hull divisions inside a bonded frame are neither
            // cracks nor geometry we should pull apart.
            if(Body.HasWindows()) {
                bool Exterior=false;
                for(int j=0;j<Body.Outline.Num();j++) {
                    const auto Origin=Body.Outline[j],Direction=Body.Outline[(j+1)%Body.Outline.Num()]-Origin;
                    if(FMath::Abs(Direction^(InBody(A)-Origin))<1.e-6&&FMath::Abs(Direction^(InBody(B)-Origin))<1.e-6) {
                        Exterior=true; break;
                    }
                }
                if(!Exterior) continue;
            }
            const auto& UV=Piece.UV;
            const double DU=(B.Y-A.Y)/Piece.Size.Y*UV.R*Units;
            const double DV=(A.Z-B.Z)/Piece.Size.Z*UV.G*Rows;
            const bool Vertical=FMath::Abs(DV)>FMath::Abs(DU);
            const double Pitch=Vertical?DV:DU;
            if(FMath::Abs(Pitch)<1.2) continue;
            const double Phase=Vertical?(UV.A+(.5-A.Z/Piece.Size.Z)*UV.G)*Rows:
                                        (UV.B+(.5+A.Y/Piece.Size.Y)*UV.R)*Units;
            const double Distance=FMath::Abs(Pitch);
            const double First=Pitch>0.?FMath::CeilToDouble(Phase)-Phase:Phase-FMath::FloorToDouble(Phase);
            const double Recess=Brick?(Vertical?17.6:8.1):8.6;
            // Where a whole unit leaves a broken sill or head, the notch
            // runs through the joint. Measure the course across the bed,
            // not along the ray from the end of a long strip to its hub.
            // A common fraction keeps both skins and the core on their
            // original rays, including sloping beds and narrow remnants.
            double RowLoss=0.;
            if(ShedCourse&&Vertical&&Units*UV.R>0.) {
                // A vertical tear can take the half brick projecting
                // past a staggered head joint. Measure the loss across
                // the row, so an oblique ray to the middle of a tall
                // pier does not leave a straight strip of backing.
                const double Reach=Middle.Y-A.Y-(Middle.Z-A.Z)*(B.Y-A.Y)/(B.Z-A.Z);
                const double Header=.5*Piece.Size.Y/(Units*UV.R);
                RowLoss=FMath::Min(.26,Header/FMath::Max(1.,FMath::Abs(Reach)));
            } else if(ShedCourse&&!Vertical&&Rows*UV.G>0.) {
                const double Rise=Middle.Z-A.Z-(Middle.Y-A.Y)*(B.Z-A.Z)/(B.Y-A.Y);
                const double Height=Piece.Size.Z/(Rows*UV.G);
                RowLoss=FMath::Min(.26,Height/FMath::Max(1.,FMath::Abs(Rise)));
            }
            // Small chips stay at the bed. Elsewhere half a brick has
            // pulled away, leaving a short step at each course boundary.
            double Prior=Noise.FRandRange(.04,.47);
            for(double Joint=First;Joint<Distance-.14;Joint+=1.) {
                if(Joint<.14) continue;
                double Next=Noise.FRandRange(.04,.41);
                if(Noise.FRand()<(Brick&&Vertical?.52f:.36f)) Next+=.59;
                for(double Side:{-1.,1.}) {
                    const double T=(Joint+.077*Side)/Distance;
                    const V Edge=FMath::Lerp(A,B,T);
                    const V In=Middle-Edge;
                    // Keep the two ends of each brick in the same row.
                    // A broken header leaves a recess through the bed.
                    const double Scar=Side<0?Prior:Next;
                    const double Draw=Scar>.5?RowLoss:0.;
                    Missing.Add({Brick?Scar:0.,Draw});
                    const double Chip=Recess*Scar;
                    Front.Add(Edge+In*FMath::Clamp(Chip/FMath::Max(1.,In.Size()),Draw,.26));
                    Along.Add(T);
                }
                Prior=Next;
            }
        }
        Start.Add(Front.Num());
        // A released window still carries its bonded beds. Keep both
        // samples around every finite overlap on the unbroken prism.
        // One lintel can meet several jambs along part of its length.
        for(const auto& Other:Course) {
            V Contact=Piece.Center;
            TPair<V,V> Bed;
            if(&Other==&Piece||FPart::SharedCut(Piece,Other,0.,Contact,&Bed)<=.001) continue;
            const V L=Piece.Angle.UnrotateVector(Bed.Key-Piece.Center)+V::ForwardVector*Middle.X;
            const V R=Piece.Angle.UnrotateVector(Bed.Value-Piece.Center)+V::ForwardVector*Middle.X;
            for(int i=0;i<Piece.Outline.Num();++i) {
                const int End=Start[i+1];
                const V A=Front[Start[i]],B=Front[End%Front.Num()];
                const V Span=B-A;
                const double Length=Span.Size();
                if(Length<=.001) continue;
                const V Axis=Span/Length;
                const double Low=(L-A)|Axis,High=(R-A)|Axis;
                if(!(A+Axis*Low).Equals(L,.001)||!(A+Axis*High).Equals(R,.001)) continue;
                for(int k=Start[i];k<End;++k) {
                    const double From=Along[k],To=k+1==End?1.:Along[k+1];
                    if(To*Length<=Low||From*Length>=High) continue;
                    const int Next=(k+1)%Front.Num();
                    Front[k]=A+Span*From;
                    Front[Next]=A+Span*To;
                    Missing[k]=Missing[Next]={0.,0.,true};
                }
            }
        }
    }

    // The thin fired layer spalls farther back than the bed. The
    // intact scan ends on that lip. Normals roll over it into the
    // rough clay below. Share an eroded corner between adjacent cuts,
    // keeping every endpoint of a bonded seam in its original place.
    void BreakFace(const FPart& Piece,V Hub,TArray<V>& Rim,TArray<V>& Vert,TArray<V>& Normals,
        TArray<FVector2D>& UVs,TArray<FVector2D>& Scars,TArray<int32>& Faces)
    {
        const int N=Piece.Outline.Num(),Count=Front.Num();
        FRandomStream Grain(GetTypeHash(Piece.Size)^GetTypeHash(Piece.UV.ToFColor(false))^0xe7d25);
        Hub.X=.5*Piece.Size.X;
        const double Depth=FMath::Min(Piece.Size.X*.18,Piece.Finish==TEXT("brick")?5.8:3.7);
        auto Add=[&](V At,V Normal,double Dust,double Grit) {
            Vert.Add(At);Normals.Add(Normal);
            UVs.Emplace(1.-Piece.UV.B-(.5+At.Y/Piece.Size.Y)*Piece.UV.R,
                Piece.UV.A+(.5-At.Z/Piece.Size.Z)*Piece.UV.G);
            Scars.Emplace(Dust,Grit);
        };
        Vert.Reset(1+2*Count);Normals.Reset(1+2*Count);
        UVs.Reset(1+2*Count);Scars.Reserve(1+2*Count);Faces.Reset(9*Count);
        Add(Hub,V::ForwardVector,0.,0.);
        auto Broken=[&](int i){return Start[i+1]-Start[i]>1;};
        for(int i=0;i<N;i++) {
            const bool Corner=!Missing[Start[i]].Bonded&&Broken(i)&&Broken((i+N-1)%N);
            const double Lost=Corner?Depth*Grain.FRandRange(.72,1.58):0.;
            Loss.Add(Lost);
            if(Corner) {
                const V In=Hub-Front[Start[i]];
                Rim[i]+=In.GetClampedToMaxSize(FMath::Min(.21*In.Size(),Lost*.66));
            }
            double Cut=Grain.FRandRange(.13,.96);
            for(int k=Start[i];k<Start[i+1];k++) {
                V& Edge=Front[k];
                const bool End=k==Start[i];
                const V Arm=Edge-Hub;
                const double Reach=Arm.Size();
                const V Out=Arm.GetSafeNormal();
                if(!End) Cut=.51*Cut+.49*Grain.FRand();
                const double Break=Missing[k].Bonded?0.:End?Lost:Depth*(.061+1.46*Cut*Cut);
                const double Bite=FMath::Min(.23*Reach,Break);
                const double Chip=FMath::Min(Piece.Size.X*.38,
                    FMath::Min(Depth,Bite*Grain.FRandRange(.41,1.22))+Piece.Size.X*.25*FMath::Square(Missing[k].Scar));
                Edge-=Out*Bite+V::ForwardVector*Chip;
                const double Width=FMath::Min(Reach*.24,Depth*(1.12+Cut*1.93));
                const V Inner=Hub+Out*(Reach-Bite-Width);
                const double Roll=FMath::Atan2(Chip,Width);
                const double Dust=Chip/Depth;
                Add(Inner,V::ForwardVector,0.,0.);
                Add(Edge,V::ForwardVector*FMath::Cos(Roll)+Out*FMath::Sin(Roll),Dust,Cut*Dust);
                const int a=1+k*2,b=1+((k+1)%Count)*2;
                Faces.Append({0,b,a, a,b,b+1, a,b+1,a+1});
            }
        }
    }

    // A course can lose a large piece of its bed behind a fairly intact
    // fired face. Trace the rear cut independently and keep the vertices
    // on that cut for the strip of aggregate between the two surfaces.
    void BreakBed(const FPart& Piece,V Hub,const TArray<V>& Bevel,FRandomStream& Noise,
        TArray<V>& Vert,TArray<V>& Normals,TArray<FVector2D>& UVs,TArray<int32>& Faces)
    {
        const int N=Piece.Outline.Num(),Count=Front.Num();
        check(Count>N&&Start.Num()==N+1&&Bevel.Num()==2*N);
        const double Depth=FMath::Min(7.7,.28*Piece.Size.X);
        Hub.X=-Piece.Size.X*.5;
        Back.Reserve(Count);
        for(int i=0;i<N;i++) {
            const V A=Bevel[i+N],B=Bevel[N+(i+1)%N];
            const V Inward=Hub-A;
            const double Break=FMath::Min(.22*Inward.Size(),Loss[i]*.79);
            Back.Add(A+Inward.GetClampedToMaxSize(Break)+V::ForwardVector*(Break*.43));
            double Flake=.47;
            for(int k=Start[i]+1;k<Start[i+1];k++) {
                V Edge=FMath::Lerp(A,B,Along[k]);
                if(Missing[k].Bonded) {Back.Add(Edge);continue;}
                Flake=.49*Flake+.51*Noise.FRand();
                const V In=Hub-Edge;
                const double Bite=Depth*(.13+1.52*Flake*Flake+1.21*Missing[k].Scar);
                const double Run=In.Size();
                Edge+=In.GetSafeNormal()*FMath::Clamp(Bite,Run*Missing[k].Draw,Run*.29);
                Edge.X+=FMath::Min(.36*Piece.Size.X,Depth*(Flake*Noise.FRandRange(.32,1.14)+.73*Missing[k].Scar));
                Back.Add(Edge);
            }
        }
        check(Back.Num()==Count);
        Vert.Reset(1+2*Count);Normals.Reset(1+2*Count);
        UVs.Reset(1+2*Count);Faces.Reset(9*Count);
        auto Add=[&](V At,V Normal) {
            Vert.Add(At);Normals.Add(Normal);UVs.Emplace(At.Y/227.,-At.Z/227.);
        };
        Add(Hub,-V::ForwardVector);
        for(int k=0;k<Count;k++) {
            const V Edge=Back[k];
            const V Arm=V(0.,Edge.Y-Hub.Y,Edge.Z-Hub.Z);
            const double Width=FMath::Min(Arm.Size()*.32,Depth*Noise.FRandRange(.45,1.66));
            const V Out=Arm.GetSafeNormal();
            V Foot=Edge-Out*Width;
            Foot.X=Hub.X+FMath::Min(Edge.X-Hub.X,Width*.22)*Noise.FRandRange(.17,.71);
            const double Roll=FMath::Atan2(Edge.X-Foot.X,Width);
            Add(Foot,(Out*(.19*Roll)-V::ForwardVector).GetSafeNormal());
            Add(Edge,Out*FMath::Sin(Roll)-V::ForwardVector*FMath::Cos(Roll));
            const int a=1+k*2,b=1+((k+1)%Count)*2;
            Faces.Append({0,a,b, a,b+1,b, a,a+1,b+1});
        }
    }
};

// The tempered storefront and its preview share both rings of the
// fracture. Laminated side panes may have a shorter, irregular rim.
static void ShopStar(const TArray<FVector2D>& Rim,FVector2D Focus,FRandomStream& Noise,
                     TFunctionRef<void(TArray<FVector2D>)> Emit)
{
    TArray<FVector2D,TInlineAllocator<16>> Inner,Outer;
    for(const auto& Pt:Rim) {
        Inner.Add(FMath::Lerp(Focus,Pt,Noise.FRandRange(.19,.36)));
        Outer.Add(FMath::Lerp(Focus,Pt,Noise.FRandRange(.54,.77)));
    }
    for(int i=0;i<Rim.Num();i++) {
        const int j=(i+1)%Rim.Num();
        Emit({Focus,Inner[i],Inner[j]});
        Emit({Inner[i],Outer[i],Outer[j],Inner[j]});
        Emit({Outer[i],Rim[i],Rim[j],Outer[j]});
    }
}

static int PaneDivisions(double Span) {return FMath::Clamp(FMath::CeilToInt32(Span/79.),1,4);}

// Limit the effect of a broken rim on either polished face to two
// degrees, including at the tip of a very narrow wedge.
static V GlassCorner(V Normal)
{
    const V Axis(Normal.X,0.,0.);
    return (Axis+(Normal-Axis).GetClampedToMaxSize(.035)).GetSafeNormal();
}

// A further cut replaces these components. Rebar flex only updates
// vertices on the non-colliding steel section. Keep glazed bays on
// the normal path until the last pane is gone.
static bool LoosePrism(const FPart& Piece)
{
    return Piece.Kind==FPart::Loose&&Piece.Outline.Num()>=3&&
        (Piece.Finish==TEXT("asphalt")||Piece.Finish==TEXT("ph_aggregate")||
         Piece.Finish==TEXT("brick")||Piece.Finish==TEXT("ph_edge")||
         Piece.Finish==TEXT("cement")||(Piece.HasWindows()&&!Piece.GlazedBays));
}

TArray<Skin*,TInlineAllocator<8>> FStreet::PrepareWalls(TConstArrayView<FPart> Pieces)
{
    if(Pieces.IsEmpty()) return {};
    if(Pieces[0].Kind!=FPart::Hanging) {
        // A window reveal needs several convex hulls per piece.
        // On plain walls the join pays off only in larger bursts.
        if(Pieces.Num()<3||(Pieces.Num()<8&&!Pieces.ContainsByPredicate(
            [](const FPart& Piece){return Piece.HasWindows();}))) return {};
        if(Pieces.ContainsByPredicate([](const FPart& Piece){return !LoosePrism(Piece);})) return {};
    }
    TArray<UBodySetup*> Pending;
    TArray<Skin*,TInlineAllocator<8>> Faces;
    Pending.Reserve(Pieces.Num());
    Faces.Reserve(Pieces.Num());
    for(const auto& Piece:Pieces) Faces.Add(WallMesh(Piece,nullptr,&Pending));
    CookBays(Pending);
    return Faces;
}

Skin* FStreet::WallMesh(const FPart& Body,Skin* Existing,TArray<UBodySetup*>* PendingBays,
    TConstArrayView<FPart> Course)
{
    check(!PendingBays||(!Existing&&(Body.Kind==FPart::Hanging||LoosePrism(Body))));
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_WallMesh);
    const double Start=FPlatformTime::Seconds();
    using UV=FVector2D;
    // Prepare all surfaces before publishing the render and physics state.
    Skin* M=Existing;
    if(!M) {
        M=NewObject<Skin>(Pawn);
        M->SetMobility(EComponentMobility::Movable);
        M->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        M->bUseComplexAsSimpleCollision=false;
        M->SetWorldLocationAndRotation(Body.Center,Body.Angle);
    }
    // An irregular piece can expose the same stone on its face, rim
    // and back. Submit those triangles together without changing their
    // individual normals, projection, or the collision hull.
    struct FLayer {
        UMaterialInterface* Finish;
        TArray<V> Positions,Directions;
        TArray<UV> UVs,Beds;
        TArray<int32> Faces;
        int FacetVertices=0;
    };
    TArray<FLayer,TInlineAllocator<3>> Layers;
    TArray<TArray<V>> Convex;
    const bool JoinedCourse=!Course.IsEmpty();
    TArray<V> SteelRim;
    FRandomStream SteelNoise;
    auto SectionOfWall=[&](const FPart& P) {
        const V Relative=Body.Angle.UnrotateVector(P.Center-Body.Center);
        auto Submit=[&](UMaterialInterface* Material,TArray<V>& Positions,TArray<V>& Normals,TArray<UV>& Tex,TArray<int32>& Faces,bool Clay=false,TArray<UV> Beds={},bool Independent=false) {
            if(Clay) {
                // Both projections are fixed in the fragment. Preserve
                // the bed height from the parent scan through later splits.
                Beds.Reserve(Positions.Num());
                const double Courses=FCourseRim::RowsOnFace(P);
                const bool Return=FShopElevation::Brick(P);
                for(const V& Point:Positions) {
                    const double Row=Return?FShopElevation::Course(P,Point.Z):
                        Courses>0.?(P.UV.A+(.5-Point.Z/P.Size.Z)*P.UV.G)*Courses:
                        (P.UV.A+.5*P.UV.G)*112.-Point.Z/8.4;
                    Beds.Emplace(.5*P.Size.X-Point.X,Row);
                }
            }
            if(!Relative.IsZero()) for(auto& Point:Positions) Point+=Relative;
            for(auto& Layer:Layers) if(Layer.Finish==Material) {
                const int Offset=Layer.Positions.Num();
                Layer.FacetVertices=Independent?Layer.FacetVertices+Positions.Num():0;
                Layer.Positions.Append(Positions); Layer.Directions.Append(Normals);
                Layer.UVs.Append(Tex); Layer.Beds.Append(Beds);
                for(int Index:Faces) Layer.Faces.Add(Offset+Index);
                return;
            }
            const int FacetVertices=Independent?Positions.Num():0;
            Layers.Add({Material,MoveTemp(Positions),MoveTemp(Normals),MoveTemp(Tex),MoveTemp(Beds),MoveTemp(Faces),FacetVertices});
        };
        TArray<V> Hull;
        const int N=P.Outline.Num();
        const bool Window=P.Glazing();
        // A released shop fragment carries only the laminate. Its
        // position in the sign or sill band of the fitted atlas cannot
        // turn either face or the cut through its thickness into metal.
        const bool Glass=Window&&P.Kind==FPart::Loose&&
            (P.Finish==TEXT("sash")?!Body.HasWindows():P.Facing.IsEmpty());
        const bool Chipped=P.Kind==FPart::Wall&&!P.TornEdges.IsEmpty();
        // A building releases its window steel at the fasteners. The
        // saved loose rail still has the same section as its mounting.
        const bool FrameRail=P.Finish==TEXT("wroughtIron")&&Sites.IsValidIndex(P.Site)&&!Sites[P.Site].WindowRails.IsEmpty();
        const bool Stone=!Window&&((P.Kind==FPart::Loose&&!FrameRail)||Chipped)&&(P.Size.X>12||(!P.Facing.IsEmpty()&&P.Size.X>7));
        const bool Faced=!P.Facing.IsEmpty();
        const bool Joined=Faced&&(Body.HasWindows()||Chipped||JoinedCourse);
        // Opening a mortar bed doesn't change the prism on either
        // side. Keep the same mass centre, inertia and chipped surface
        // before, during and after a course breaks apart.
        const bool ReturnWall=FShopElevation::Brick(P);
        const bool Bonded=Stone&&!Faced&&!Chipped&&!ReturnWall&&P.Area()>12700;
        // Paint changes the scan on the street face, not the broken core.
        // Keep the contact taper of a loose shop wedge when the lips spall.
        const bool Pour=Stone&&!Faced&&P.Finish==TEXT("cement");
        const bool BrokenPour=Pour&&Bonded;
        const bool Infill=Stone&&!Faced&&P.ShopInfill();
        const bool Concrete=Pour||Infill;
        const bool Continuous=Concrete||(Stone&&ReturnWall);
        const bool Tapered=Stone&&P.Kind==FPart::Loose&&!Bonded&&!Pour&&!Faced&&P.Finish!=TEXT("brick");
        const bool Masonry=Stone&&(P.Brickwork()||P.Finish==TEXT("ph_edge"));
        const bool FiredClay=Masonry&&P.Brickwork();
        const bool BrickJamb=P.Kind==FPart::Wall&&Faced&&P.Finish==TEXT("brick");
        // Keep the broken faces within the original fracture planes.
        // Scaling each corner independently used to recess the end of
        // a long beam by half a metre and leave the ridge outside Chaos.
        TArray<V> Rim,Bevel;
        // The fracture runs all the way through the finish. Hold the
        // sampled outlines until the aggregate strip joins both faces.
        TArray<V> UpperLip,LowerLip;
        TArray<FShopElevation::FStep> Relief;
        TArray<int,TInlineAllocator<12>> EdgeStart;
        V Centre=V::ZeroVector;
        for(auto C:P.Outline) Centre+=V(0,(C.X-.5)*P.Size.Y,(C.Y-.5)*P.Size.Z);
        Centre/=N;
        FCourseRim Courses;
        const bool Torn=Stone&&Faced;
        const double Depth=Bonded?FMath::Min(3.9,.146*P.Size.X):0.;
        FRandomStream Rough(GetTypeHash(P.UV.ToFColor(false))^GetTypeHash(P.Size));
        // Local chips must not change the stream that locates the
        // rear contact ring of an infill panel.
        FRandomStream PaintChips(Rough.GetInitialSeed()^0x2E965EB3);
        // A 9 mm shop cut is a single transmitting quad. Share each
        // cut's area between both faces and the two ends of the edge.
        // As on a chipped sash, the polished centre retains its normal.
        const double LipShare=Glass&&P.Finish!=TEXT("sash")?.25*P.Size.X/FMath::Max(.01,P.Area()):0.;
        auto& Pits=Infill?PaintChips:Rough;
        for(int Side:{1,-1}) {
            const double Split=Pour?Rough.FRandRange(16.,33.):Stone&&!Joined?Rough.FRandRange(5.5,15.):0.;
            const double Shoulder=(Chipped&&(Concrete||P.HasWindows()))||ReturnWall?0.:FMath::Min(.196,Split/FMath::Max(P.Size.Y,P.Size.Z));
            TArray<V> Vert,Normals;
            TArray<UV> Coords,Scars;
            TArray<int32> Indices;
            for(auto C:P.Outline) {
                V A(P.Size.X*Side*.5,(C.X-.5)*P.Size.Y,(C.Y-.5)*P.Size.Z);
                Hull.Add(A);
                if(Stone) {
                    if(Side>0) Rim.Emplace(P.Size.X*Rough.FRandRange(-.21,.21),A.Y,A.Z);
                    // Keep the entire fired face at its original scale. Chipping
                    // the backing must never stretch mortar across the cut.
                    if(!Faced||Side<0) {
                        A.Y=FMath::Lerp(A.Y,Centre.Y,Shoulder);
                        A.Z=FMath::Lerp(A.Z,Centre.Z,Shoulder);
                    }
                    A.X-=Side*Depth;
                    Bevel.Add(A);
                } else if(Glass&&P.Finish==TEXT("sash")) {
                    // Chip both faces back to the cut. The reflective
                    // facet remains visible head-on, inside the hull.
                    const double Inset=FMath::Min(.14,2.4/FMath::Max(P.Size.Y,P.Size.Z));
                    A.Y=FMath::Lerp(A.Y,Centre.Y,Inset);
                    A.Z=FMath::Lerp(A.Z,Centre.Z,Inset);
                    Bevel.Add(A);
                }
                Vert.Add(A);Normals.Add(V(Side,0,0));
                if((Side>0&&(!Masonry||Faced||P.Finish==TEXT("mural")))||Window) Coords.Emplace(1-(P.UV.B+C.X*P.UV.R),P.UV.A+(1-C.Y)*P.UV.G);
                else if(ReturnWall) Coords.Add(FShopElevation::Lining(P,A));
                else Coords.Emplace(A.Y/227.,-A.Z/227.);
            }
            if(LipShare>0.) for(int i=0;i<N;++i) {
                // Add the two adjacent outward normals weighted by the
                // lengths of their cuts. Opposite caps share the rim.
                const V Chord=Vert[(i+1)%N]-Vert[(i+N-1)%N];
                Normals[i]=GlassCorner(Normals[i]+(Chord^V::ForwardVector)*LipShare);
            }
            for(int i=1;i<N-1;i++) {
                Indices.Append({0,Side>0?i+1:i,Side>0?i:i+1});
            }
            if(Torn&&Side>0) {
                Courses.Cut(P,Body,Relative,Centre,Rough,Course);
                Courses.BreakFace(P,Centre,Rim,Vert,Normals,Coords,Scars,Indices);
            }
            if(Torn&&Side<0&&Courses.Front.Num()>N)
                Courses.BreakBed(P,Centre,Bevel,Rough,Vert,Normals,Coords,Indices);
            if(Continuous&&!Joined) {
                // The original pour is continuous across the face. Let the
                // perimeter crumble, leaving local troughs and lifted flecks
                // rather than dividing the slab into regular surface tiles.
                TArray<V>& BrokenEdge=Side>0?UpperLip:LowerLip;
                // Both lips and the aggregate strip use the same cuts.
                // Count once, then fill the original streams in order.
                if(Side>0) {
                    EdgeStart.Add(0);
                    FRandomStream Headers(Rough.GetInitialSeed()^0x39e149c2);
                    for(int i=0;i<N;++i) {
                        const bool Intact=Chipped&&!P.TornEdges.Contains(i);
                        if(ReturnWall) {
                            if(Intact) Relief.Add({0.,0.});
                            else FShopElevation::BrokenEdge(P,Rim[i],Rim[(i+1)%N],Relief,Headers);
                            EdgeStart.Add(Relief.Num());
                        } else {
                            const int Steps=Intact?1:FMath::Clamp(FMath::CeilToInt32(V::Dist(Rim[i],Rim[(i+1)%N])/9.),2,57);
                            EdgeStart.Add(EdgeStart.Last()+Steps);
                        }
                    }
                }
                const int Knots=EdgeStart.Last();
                BrokenEdge.Reserve(Knots);
                Vert.Reset(2*Knots+1);Normals.Reset(2*Knots+1);
                Coords.Reset(2*Knots+1);Indices.Reset(9*Knots);
                const V Hub=Centre+V(Side*P.Size.X*.5,0,0);
                auto Point=[&](V A,V Normal) {
                    Vert.Add(A); Normals.Add(Normal);
                    if(Side>0) Coords.Emplace(1.-P.UV.B-(.5+A.Y/P.Size.Y)*P.UV.R,P.UV.A+(.5-A.Z/P.Size.Z)*P.UV.G);
                    else if(ReturnWall) Coords.Add(FShopElevation::Lining(P,A));
                    else Coords.Emplace(A.Y/227.,-A.Z/227.);
                };
                Point(Hub,V(Side,0,0));
                for(int i=0;i<N;i++) {
                    const int j=(i+1)%N,Offset=Side>0?0:N;
                    const int Steps=EdgeStart[i+1]-EdgeStart[i];
                    double SplitDepth=Pits.FRand();
                    for(int k=0;k<Steps;k++) {
                        const double T=ReturnWall?Relief[EdgeStart[i]+k].T:double(k)/Steps;
                        const V Edge=FMath::Lerp(Bevel[i+Offset],Bevel[j+Offset],T);
                        const V In=Centre-V(0,Edge.Y,Edge.Z);
                        SplitDepth=.68*SplitDepth+.32*Pits.FRand();
                        const double LipSpan=In.Size();
                        // A shared bed is still inside the joined wall. Both
                        // neighbouring skins reach the same edge. Only an
                        // exposed lip can shed a chip into the opening.
                        const bool JoinedLip=ReturnWall&&JoinedCourse&&k&&Course.ContainsByPredicate([&](const FPart& Other) {
                            if(&Other==&P) return false;
                            const V WorldPoint=P.Center+P.Angle.RotateVector(Edge);
                            return Other.ClosestOnPrism(WorldPoint).Equals(WorldPoint,.001);
                        });
                        double Notch=0.;
                        if(k&&!JoinedLip) {
                            const double Flake=FMath::Square(SplitDepth)*Pits.FRandRange(.23,1.31);
                            Notch=ReturnWall?FMath::Min(LipSpan*.41,Relief[EdgeStart[i]+k].Loss+4.*Flake):
                                FMath::Min(P.Size.X*.72,LipSpan*.41)*Flake;
                        }
                        const V Scar=Edge+In.GetSafeNormal()*Notch-
                            V(Side*FMath::Min(.18*P.Size.X,Notch*Pits.FRandRange(.16,.78)),0,0);
                        BrokenEdge.Add(Scar);
                        // A through-depth break can spall back by a slab thickness.
                        // A longer floor span doesn't broaden that fracture.
                        double LipStart=.59+.18*SplitDepth;
                        if(BrokenPour&&LipSpan-Notch>P.Size.X)
                            LipStart=FMath::Max(LipStart,1.-P.Size.X/(LipSpan-Notch));
                        const V Inset=FMath::Lerp(Hub,Scar,LipStart);
                        Point(V(Side*(P.Size.X*.5-.24*SplitDepth),Inset.Y,Inset.Z),V(Side,0,0));
                        Point(Scar,BrokenPour?V::ZeroVector:(V(Side,0,0)-In.GetSafeNormal()*(.09+.21*SplitDepth)).GetSafeNormal());
                    }
                }
                for(int i=0;i<BrokenEdge.Num();i++) {
                    const int a=1+i*2,b=1+((i+1)%BrokenEdge.Num())*2;
                    if(BrokenPour) {
                        // Follow the existing lip along the cut and up the spall.
                        const V LipChord=Vert[b+1]-BrokenEdge[i?i-1:Knots-1];
                        Normals[a+1]=((Vert[a+1]-Vert[a])^LipChord).GetSafeNormal(1.e-8,V::ForwardVector)*Side;
                    }
                    if(Side>0) Indices.Append({0,b,a, a,b,b+1, a,b+1,a+1});
                    else Indices.Append({0,a,b, a,b+1,b, a,a+1,b+1});
                }
            } else if(Bonded) {
                // Crushed concrete can still hang together on the reinforcement.
                // Recess the cracks into the surface, then allow another impact
                // to divide this same polygon into independently carried masses.
                FPart Layer=P;
                for(int i=0;i<N;i++) Layer.Outline[i]=UV(Vert[i].Y/P.Size.Y+.5,Vert[i].Z/P.Size.Z+.5);
                Vert.Reset();Normals.Reset();Coords.Reset();Indices.Reset();
                int Width=FMath::Clamp(FMath::CeilToInt(P.Size.Y/(Masonry?62.:92.)),2,8);
                int Height=FMath::Clamp(FMath::CeilToInt(P.Size.Z/(Masonry?39.:86.)),2,8);
                for(const auto& Tile:Layer.Divide(Width,Height,Rough)) {
                    V Origin=P.Angle.UnrotateVector(Tile.Center-P.Center);
                    double Tilt=Rough.FRandRange(-.03,.03);
                    V Core=V::ZeroVector;
                    for(auto Pin:Tile.Outline) Core+=V(0,(Pin.X-.5)*Tile.Size.Y,(Pin.Y-.5)*Tile.Size.Z);
                    Core/=Tile.Outline.Num();
                    const double Lip=Rough.FRandRange(.037,.129);
                    int First=Vert.Num();
                    for(int i=0;i<Tile.Outline.Num();i++) {
                        UV Corner=Tile.Outline[i];
                        V D(0,(Corner.X-.5)*Tile.Size.Y,(Corner.Y-.5)*Tile.Size.Z);
                        V A=Origin+D;
                        A.X=Side*(.5*P.Size.X-Depth);
                        V B=Origin+FMath::Lerp(D,Core,Lip);
                        B.X=Side*(.5*P.Size.X-FMath::Clamp(.72-Tilt*D.Z+Rough.FRandRange(-.84,.84),0.,Depth*.74));
                        Vert.Append({A,B});
                        Normals.Append({(V(Side*.56,0,0)+D.GetSafeNormal()).GetSafeNormal(),V(Side,0,-Tilt*Side).GetSafeNormal()});
                        UV U=Side>0&&!Masonry?UV(1-(Tile.UV.B+Corner.X*Tile.UV.R),Tile.UV.A+(1-Corner.Y)*Tile.UV.G):
                            UV(A.Y/227.,-A.Z/227.);
                        Coords.Append({U+UV(.009,.013),U});
                        int X=First+2*i,Y=First+2*((i+1)%Tile.Outline.Num());
                        if(Side>0) Indices.Append({X,X+1,Y,Y,X+1,Y+1});
                        else Indices.Append({X,Y,X+1,Y,Y+1,X+1});
                        if(i>=2) Indices.Append({First+1,Side>0?X+1:X-1,Side>0?X-1:X+1});
                    }
                }
            }
            bool BackOfSign=Window&&Side<0&&P.UV.A+P.UV.G*.5<.32;
            FString Finish=Side>0||Window||P.Finish==TEXT("cement")?P.Finish:TEXT("brick");
            // The solid head retains the opaque elevation from the closed
            // building. Only the thin pane needs the translucent scan.
            if(Side>0&&!Window&&Finish.EndsWith(TEXT("_pane"))) Finish.LeftChopInline(5);
            if(P.Site>=0&&Finish==Sites[P.Site].Top&&P.Kind!=FPart::Wall)
                Finish+=TEXT("_cold");
            if(Side>0&&P.Kind==FPart::Floor&&Sites.IsValidIndex(P.Site)&&Sites[P.Site].IsRoof(P))
                Finish=Sites[P.Site].RoofSurface;
            if(Side<0&&(P.Finish==TEXT("asphalt")||P.Finish==TEXT("ph_aggregate"))) Finish=TEXT("ph_aggregate");
            if(BackOfSign) Finish=TEXT("iron");
            if(Glass) Finish=TEXT("shard");
            if(Masonry&&!ReturnWall) {
                // A fired face, dusty backing and mortar edge survive on
                // different sides of each broken piece.
                const uint32 Variation=GetTypeHash(P.Size);
                if(Side<0) Finish=Variation%2?TEXT("ph_brickgrit"):TEXT("ph_edge");
                else if(P.Finish==TEXT("brick")&&Variation%5<2) Finish=TEXT("ph_brickgrit");
            }
            if((Infill||P.HasWindows())&&Side<0) Finish=TEXT("ph_aggregate");
            if(Stone&&!Chipped&&Finish==TEXT("cement")) Finish=Side<0?TEXT("ph_aggregate"):TEXT("ph_slab");
            if(Faced&&!Glass) {
                if(Side>0) Finish=P.Kind==FPart::Wall?P.Facing:P.Facing+TEXT("_cold");
                else Finish=P.Glazing()?TEXT("iron"):TEXT("brick");
            }
            // The inside of a broken section exposes backing and broken
            // mortar. Only the original exterior carries the facade scan.
            const bool Backing=FiredClay&&!ReturnWall&&(Side<0||!Faced);
            if(Backing) {
                Finish=TEXT("ClayCore");
                for(int i=0;i<Vert.Num();i++)
                    Coords[i]=UV(Vert[i].Y,-Vert[i].Z)/128.+UV(P.UV.B,P.UV.A);
            }
            Submit(Surface(Finish),Vert,Normals,Coords,Indices,Backing,MoveTemp(Scars));
        }
        TArray<V> Edges,Normals;
        TArray<UV> Coords;
        TArray<int32> Indices;
        if(Continuous) {
            // Eight triangles per step less four at the ends. An
            // uncut edge uses a single quad with four vertices.
            int Points=0,Refs=0;
            for(int i=0;i<N;++i) {
                const int Steps=EdgeStart[i+1]-EdgeStart[i];
                Points+=Steps==1?4:24*Steps-12;
                Refs+=Steps==1?6:24*Steps-12;
            }
            Edges.Reserve(Points);Normals.Reserve(Points);Coords.Reserve(Points);Indices.Reserve(Refs);
        }
        TArray<TPair<int,V>,TInlineAllocator<2>> SashRays;
        auto GlassFacet=[&](V L,V R,V Tip) {
            const V Slope=((Tip-L)^(R-L)).GetSafeNormal();
            if(Slope.IsZero()) return;
            const int At=Edges.Num();
            Edges.Append({L,R,Tip});
            Normals.Append({Slope,Slope,Slope});
            Coords.Append({UV(0,0),UV(1,0),UV(1,1)});
            Indices.Append({At,At+1,At+2});
        };
        for(int i=0;i<N;i++) {
            int j=(i+1)%N, Base=Edges.Num();
            const bool Cut=Torn&&Courses.Start[i+1]-Courses.Start[i]>1;
            if(Cut||(Stone&&(Chipped?P.TornEdges.Contains(i):!Joined))) {
                // Each broken edge exposes two uneven slopes and a chipped ridge.
                auto Face=[&](V A,V B,V C) {
                    int k=Edges.Num();
                    V Normal=((C-A)^(B-A)).GetSafeNormal();
                    Edges.Append({A,B,C});Normals.Append({Normal,Normal,Normal});
                    // Project along the dominant plane. A common origin prevents
                    // the same fleck of aggregate repeating on every triangle.
                    const V Major=Normal.GetAbs();
                    auto Grain=[&](V Q) {
                        if(ReturnWall) {
                            const auto Datum=FShopElevation::Origin(P);
                            Q.Y+=Datum.X; Q.Z+=Datum.Y;
                        }
                        const UV Plane=Major.Z>Major.Y&&Major.Z>Major.X?UV(Q.X,Q.Y):
                            Major.Y>Major.X?UV(Q.X,Q.Z):UV(Q.Y,Q.Z);
                        return ReturnWall?Plane/128.:Plane/128.+UV(P.UV.B,P.UV.A);
                    };
                    Coords.Append({Grain(A),Grain(B),Grain(C)});
                    Indices.Append({k,k+1,k+2});
                };
                if(Cut) {
                    // Carry the stepped exterior to the unbroken core
                    // through a separate band of fresh aggregate.
                    const int End=Courses.Start[i+1];
                    V Prev=Rim[i],Back=Courses.Back[Courses.Start[i]];
                    for(int k=Courses.Start[i];k<End;k++) {
                        const V A=Courses.Front[k],B=Courses.Front[(k+1)%Courses.Front.Num()];
                        const double T=k+1==End?1.:Courses.Along[k+1];
                        V Ridge=FMath::Lerp(Rim[i],Rim[j],T);
                        if(k+1<End&&!Courses.Missing[k+1].Bonded) {
                            const auto& Missing=Courses.Missing[k+1];
                            const double Jitter=Rough.FRandRange(1.,6.);
                            const double CentreDepth=FMath::Lerp(Courses.Back[k+1].X,B.X,.56);
                            Ridge.X=FMath::Clamp(CentreDepth+.24*Ridge.X+(Jitter-3.5)*.49,
                                Courses.Back[k+1].X+.03*P.Size.X,B.X-.03*P.Size.X);
                            // Break out a pocket behind each exposed
                            // brick. Leave the two end points shared
                            // with the next edge of this piece.
                            const double Setback=FMath::Min(P.Size.X*.44,18.3)*
                                (.95*Missing.Scar+.33*Rough.FRandRange(.05,1.));
                            const V Toward=Centre-V(0,Ridge.Y,Ridge.Z);
                            const double Run=Toward.Size();
                            Ridge+=Toward.GetClampedToMaxSize(FMath::Clamp(Setback,Run*Missing.Draw,.34*Run));
                        }
                        Face(A,B,Ridge);
                        Face(A,Ridge,Prev);
                        const V Next=Courses.Back[(k+1)%Courses.Back.Num()];
                        Face(Back,Ridge,Next);Face(Back,Prev,Ridge);
                        Back=Next;Prev=Ridge;
                    }
                    continue;
                }
                // The concrete core crumbles behind the surface lip.
                // Two independent fracture paths join the finished faces
                // to the exposed aggregate. Sample the full perimeter in
                // local space so a dislodged slab keeps its break pattern.
                const int Samples=Continuous?EdgeStart[i+1]-EdgeStart[i]:
                    FMath::Clamp(FMath::CeilToInt32(V::Dist(Rim[i],Rim[j])/13.),2,57);
                V Top=Bevel[i],Bottom=Bevel[i+N];
                double TopLoss=.46,BottomLoss=.39;
                V Prev=Rim[i],B=Bevel[i],D=Bevel[i+N];
                double Scar=0.,Fault=0.;
                for(int s=1;s<=Samples;s++) {
                    const double U=ReturnWall&&Continuous&&s<Samples?Relief[EdgeStart[i]+s].T:
                        Continuous?double(s)/Samples:s==Samples?1.:(s+Rough.FRandRange(-.34,.34))/Samples;
                    const V A=B,C=D;
                    if(Continuous) {
                        const int Next=(EdgeStart[i]+s)%UpperLip.Num();
                        B=UpperLip[Next];
                        D=LowerLip[Next];
                    } else {
                        B=FMath::Lerp(Bevel[i],Bevel[j],U);
                        D=FMath::Lerp(Bevel[i+N],Bevel[j+N],U);
                    }
                    V Ridge=FMath::Lerp(Rim[i],Rim[j],U);
                    if(s<Samples) {
                        // Fracture runs along strata until a pocket of
                        // aggregate breaks out. Vary spacing independently
                        // of depth, and stay inside the parent polygon.
                        Scar=Scar*.61+FMath::Square(double(Rough.FRand()))*.39;
                        Fault=.72*Fault+Rough.FRandRange(-.12,.12);
                        // On a tapered wedge both the lip and the ridge
                        // are contact points. Cut toward the centre instead
                        // of lifting the crag beyond the convex surface.
                        if(!Tapered||!Concrete) Ridge.X=FMath::Clamp(Ridge.X+Fault*P.Size.X,-.36*P.Size.X,.36*P.Size.X);
                        // Keep the meander in the surviving core. The two
                        // lips lose different amounts of the original pour.
                        if(BrokenPour) Ridge.X=FMath::Lerp(D.X,B.X,.5+Ridge.X/P.Size.X);
                        const V Inward=Centre-V(0,Ridge.Y,Ridge.Z);
                        // A missing header leaves the inner leaf behind.
                        // Keep its broken mortar inside the contact prism.
                        // Only the structural cut can remove a whole course.
                        const double Recess=ReturnWall?
                            FMath::Min(.45*Inward.Size(),.5*P.CourseHeight()*Scar):
                            FMath::Min(P.Size.X*.29,9.)*Scar;
                        Ridge+=Inward.GetClampedToMaxSize(Recess);
                    }
                    if(Continuous) {
                        auto Lip=[&](V Outer,double& Loss,double Side) {
                            if(s==Samples) return Outer;
                            // One face can shell off while the other
                            // keeps a sharp tongue of cement. Stay
                            // inside the original support prism.
                            Loss=.54*Loss+.46*Rough.FRand();
                            V Crag=FMath::Lerp(Outer,Ridge,.81-.58*Loss);
                            if(Tapered) return Crag;
                            const double Flake=.47-.34*Loss*Rough.FRandRange(.56,1.26);
                            // Stop at the actual chip. Reaching back up to
                            // the original face folds the strip inside out.
                            Crag.X=FMath::Lerp(Ridge.X,BrokenPour?Outer.X:Side*.5*P.Size.X,2.*Flake);
                            return Crag;
                        };
                        const V LastTop=Top,LastBottom=Bottom;
                        Top=Lip(B,TopLoss,1.);
                        Bottom=Lip(D,BottomLoss,-1.);
                        if(s<Samples) {Face(A,B,Top);Face(C,Bottom,D);}
                        if(s>1) {Face(A,Top,LastTop);Face(C,LastBottom,Bottom);}
                        Face(LastTop,Top,Ridge);Face(LastTop,Ridge,Prev);
                        Face(LastBottom,Ridge,Bottom);Face(LastBottom,Prev,Ridge);
                    } else {
                        Face(A,B,Ridge);Face(A,Ridge,Prev);
                        Face(C,Ridge,D);Face(C,Prev,Ridge);
                    }
                    Prev=Ridge;
                }
                continue;
            }
            if(Glass&&P.Finish==TEXT("sash")) {
                const V A=Hull[i]*V(0.,1.,1.),B=Hull[j]*V(0.,1.,1.);
                // The crack changes direction through the thickness.
                // Keep both lips on the polygon and terminate the ridge
                // at the shared corner. The facets catch light in turn.
                const int Steps=FMath::Clamp(FMath::CeilToInt(V::Dist(A,B)/10.),1,14);
                V Prev=A;
                for(int Step=1;Step<=Steps;++Step) {
                    const double U=double(Step)/Steps;
                    V Ridge=Step==Steps?B:FMath::Lerp(A,B,U);
                    if(Step<Steps) Ridge.X=P.Size.X*Rough.FRandRange(-.35,.35);
                    Rim.Add(Ridge);
                    const int End=Step*2<=Steps?i:j;
                    if(Step==Steps/2+1) {
                        if(P.TornEdges.Contains(i)) SashRays.Emplace(i,Prev);
                        else {
                            GlassFacet(Bevel[i],Bevel[j],Prev);
                            GlassFacet(Prev,Bevel[j+N],Bevel[i+N]);
                        }
                    }
                    GlassFacet(Bevel[End],Ridge,Prev);
                    GlassFacet(Prev,Ridge,Bevel[End+N]);
                    Prev=Ridge;
                }
                continue;
            }
            if(BrickJamb&&!P.TornEdges.Contains(i)&&
                FCourseRim::Reveal(P,Hull[i],Hull[j],Centre,Edges,Normals,Coords,Indices)) continue;
            Edges.Append({Hull[i],Hull[j],Hull[j+N],Hull[i+N]});
            V Normal=((Hull[j]-Hull[i])^V::ForwardVector).GetSafeNormal();
            if(Glass) {
                // Both 90 degree joints bisect the polished face and
                // the rough split. The lip rolls through its true normal
                // at mid-thickness without opening a gap in either cap.
                const V Front=(Normal+V::ForwardVector).GetSafeNormal();
                const V Rear=(Normal-V::ForwardVector).GetSafeNormal();
                Normals.Append({Front,Front,Rear,Rear});
            } else for(int k=0;k<4;k++) Normals.Add(Normal);
            double U=V::Dist(Hull[i],Hull[j])/91.;
            Coords.Append({UV(0,0),UV(U,0),UV(U,.31),UV(0,.31)});
            Indices.Append({Base,Base+1,Base+2,Base,Base+2,Base+3});
        }
        // CompactJoint keeps the original UV frame. Fit the actual
        // inset corners, including their offset inside that frame.
        // The two edges must follow different axes and close exactly
        // at the fourth corner, allowing only clipping roundoff.
        // A single broken core tapers from its ridge to the two lips.
        // Extruding its full outline jams adjoining pieces together at
        // the fracture. Composite faces have their own load envelope.
        bool Rectangular=false;
        if(!Existing&&!Tapered&&!JoinedCourse&&N==4) {
            const double Roundoff=64.*DBL_EPSILON*FMath::Max(P.Size.Y,P.Size.Z);
            V Along=Hull[1]-Hull[0],Rise=Hull[3]-Hull[0];
            if(FMath::Abs(Along.Y)<FMath::Abs(Along.Z)) Swap(Along,Rise);
            Rectangular=FMath::Abs(Along.Y)>Roundoff&&FMath::Abs(Rise.Z)>Roundoff&&
                FMath::Abs(Along.Z)<=Roundoff&&FMath::Abs(Rise.Y)<=Roundoff&&
                (Hull[2]-Hull[0]).Equals(Along+Rise,Roundoff);
            if(Rectangular) {
                const FBox ContactBox(Hull);
                const V Widths=ContactBox.GetSize();
                auto& Box=M->GetBodySetup()->AggGeom.BoxElems.Emplace_GetRef(Widths.X,Widths.Y,Widths.Z);
                Box.Center=Relative+ContactBox.GetCenter();
            }
        }
        // A broken mortar bed exposes more grey backing than fired clay.
        const uint32 Grade=GetTypeHash(P.Size)%9;
        const TCHAR* Edge=Masonry?(Grade<3?TEXT("ph_brickgrit"):Grade<7?TEXT("ph_edge"):TEXT("ph_aggregate")):
            (Stone?(Grade<3?TEXT("ph_aggregate"):TEXT("ph_edge")):TEXT("cement"));
        if(Joined) Edge=Stone?TEXT("ph_brickgrit"):TEXT("iron");
        if(Faced&&P.Finish==TEXT("ph_edge")) Edge=TEXT("ph_edge");
        if(FiredClay||BrickJamb) Edge=TEXT("ClayCore");
        if(P.Finish==TEXT("asphalt")||P.Finish==TEXT("ph_aggregate")) Edge=TEXT("ph_aggregate");
        else if(P.BulkDensity>0.&&!P.Masonry()) Edge=TEXT("iron");
        // The rough bevel transmits through the thickness.
        // On an entirely broken rim every edge uses Face with its own
        // three corners. Intact reveals and clipped walls may share them.
        Submit(Surface(Glass?TEXT("splitGlass"):Window?TEXT("iron"):Edge),Edges,Normals,Coords,Indices,
            FiredClay||BrickJamb,{},Stone&&!Joined&&!Chipped);
        // Narrow, closed air fissures catch light on opposite slopes.
        // On a seated pane the long lines are the actual shared edges
        // of the cells that will separate. Each branch stays in a
        // convex cell and is cut from the same material after release.
        if((Glass&&P.Finish==TEXT("sash"))||(Window&&P.Kind==FPart::Wall&&!P.Scars.IsEmpty())) {
            Edges.Reset();Normals.Reset();Coords.Reset();Indices.Reset();
            // The crushed lip scatters along the two primary rays. Move
            // the existing front and back slopes here, leaving the rest
            // of the bevel translucent as the pieces turn.
            if(!SashRays.IsEmpty()) {
                // Both clear faces were submitted together. Each split lip
                // keeps its three boundary edges, including the entire cap
                // seam. The small chip is recessed towards the ridge within
                // the glass, so it cannot change the rigid contact envelope.
                const auto* ClearFace=Surface(TEXT("shard"));
                auto& Cap=Layers.FindByPredicate([&](const FLayer& L){return L.Finish==ClearFace;})->Directions;
                const int FirstCap=Cap.Num()-2*N;
                const double FaceArea=FMath::Max(.01,P.Area());
                auto ChipLip=[&](int a,int b,V Tip) {
                    const V L=Bevel[a],R=Bevel[b];
                    V Chip=(L+R+Tip)/3.;
                    Chip.X+=(Tip.X-L.X)*.12;
                    GlassFacet(L,R,Chip);
                    GlassFacet(R,Tip,Chip);
                    GlassFacet(Tip,L,Chip);
                    // Carry the projected chip area into the adjoining
                    // clear corners. The thin front and deep back of the
                    // same break scatter different amounts of the view.
                    const V Tilt=((Tip-L)^(R-L))*V(0.,.5,.5)/FaceArea;
                    Cap[FirstCap+a]+=Tilt;
                    Cap[FirstCap+b]+=Tilt;
                };
                for(const auto& [i,Tip]:SashRays) {
                    const int j=(i+1)%N;
                    ChipLip(i,j,Tip);
                    ChipLip(j+N,i+N,Tip);
                }
                for(int k=FirstCap;k<Cap.Num();++k) Cap[k]=GlassCorner(Cap[k]);
            }
            auto Fissure=[&](V A,V B,V Inside,double Width) {
                if(V::DistSquared(A,B)<4.) return;
                const V In=V::VectorPlaneProject(Inside-A,(B-A).GetSafeNormal());
                const double Reach=FMath::Min(Width,.19*In.Size());
                if(Reach<.035) return;
                const V Tip=FMath::Lerp(A,B,.43);
                // After release even the shoulder of a cut must stay
                // inside the inset face of a narrow, oblique wedge.
                const V Flank=Glass?(Inside-Tip)*(Reach/In.Size()):In.GetSafeNormal()*Reach;
                const double BranchRise=Glass?FMath::Min(.045,.3*Reach):.045;
                auto Facet=[&](V L,V R,V Q) {
                    const V Normal=((Q-L)^(R-L)).GetSafeNormal();
                    const int Base=Edges.Num();
                    Edges.Append({L,R,Q});
                    Normals.Append({Normal,Normal,Normal});
                    Coords.Append({UV(0,0),UV(1,0),UV(.43,1)});
                    Indices.Append({Base,Base+1,Base+2});
                };
                for(double Side:{1.,-1.}) {
                    const V SkinFace(Side*(P.Size.X*.5+BranchRise),0.,0.);
                    const V L=A+SkinFace,R=B+SkinFace;
                    V Shoulder=Tip+SkinFace+Flank;
                    V Cut=Tip+SkinFace-V(Side*Reach*.61,0.,0.);
                    if((((Shoulder-L)^(R-L))|(Cut-L))>0.) Swap(Shoulder,Cut);
                    Facet(L,R,Shoulder);Facet(L,Cut,R);
                    Facet(L,Shoulder,Cut);Facet(R,Cut,Shoulder);
                }
            };
            auto TraceCell=[&](const FPart& Cell) {
                FRandomStream Veins(GetTypeHash(Cell.Size)^GetTypeHash(Cell.UV.ToFColor(false)));
                const V Origin=P.Angle.UnrotateVector(Cell.Center-P.Center);
                auto Corner=[&](int i) {
                    // The turning shard's flat face ends at the bevel.
                    // Root each branch there, not on the old outline.
                    if(Glass) return V(0.,Bevel[i].Y,Bevel[i].Z);
                    const auto Q=Cell.Outline[i];
                    return Origin+V(0.,(Q.X-.5)*Cell.Size.Y,(Q.Y-.5)*Cell.Size.Z);
                };
                V Hub=V::ZeroVector;
                for(int i=0;i<Cell.Outline.Num();i++) Hub+=Corner(i);
                Hub/=Cell.Outline.Num();
                // Crack emits the centre wedges with the point of
                // impact first. Fan short splits from this point into
                // each wedge. Each pair of lips travels with its glass.
                if(Glass&&Cell.Outline.Num()==3) {
                    const V Start=Corner(0),Left=Corner(1),Right=Corner(2);
                    for(double Side:{.23,.67}) {
                        const V End=FMath::Lerp(Left,Right,Side+Veins.FRandRange(-.09,.09));
                        const V RimSide=Side>.5?Right:Left;
                        const V Base=FMath::Lerp(Start,End,.06);
                        const V Knee=FMath::Lerp(Start,End,Veins.FRandRange(.27,.44));
                        const V Tip=FMath::Lerp(End,Hub,Veins.FRandRange(.14,.41));
                        Fissure(Base,Knee,RimSide,.94);
                        Fissure(Knee,Tip,RimSide,.49);
                        Fissure(Knee,FMath::Lerp(Knee,RimSide,.29),Tip,.32);
                    }
                }
                for(int i=0;i<Cell.Outline.Num();i++) {
                    const V A=Corner(i),B=Corner((i+1)%Cell.Outline.Num());
                    if(!Glass) {
                        // Both cells include this edge. Keep one winding
                        // and skip the original rebate.
                        bool Border=B.Y<A.Y-.001||(FMath::Abs(B.Y-A.Y)<=.001&&B.Z<A.Z);
                        for(int j=0;j<N&&!Border;j++) {
                            const V Edge=Hull[(j+1)%N]-Hull[j];
                            const V Along=(V(1.,0.,0.)^Edge).GetSafeNormal();
                            if(FMath::Abs((A-Hull[j])|Along)<.01&&FMath::Abs((B-Hull[j])|Along)<.01) {Border=true;break;}
                        }
                        if(!Border) Fissure(A,B,Hub,.32);
                    }
                    if(V::DistSquared(A,B)<144.||Veins.FRand()<.46f) continue;
                    const V Root=FMath::Lerp(A,B,Veins.FRandRange(.21,.76));
                    const V Bend=FMath::Lerp(Root,Hub,Veins.FRandRange(.34,.61));
                    const V End=FMath::Lerp(Hub,B,Veins.FRandRange(.09,.31));
                    Fissure(Root,Bend,A,Glass?.43:.265);
                    Fissure(Bend,End,A,Glass?.21:.126);
                }
            };
            if(Glass) TraceCell(P);
            else if(P.Finish==TEXT("sash")) {
                for(const FPart& Cell:P.Crack(P.Center,0.,Tune,Rough)) TraceCell(Cell);
            } else {
                const int Count=PaneDivisions(FMath::Min(P.Size.Y,P.Size.Z));
                TArray<UV> Border;
                for(int i=0;i<N;i++) for(int k=0;k<Count;k++)
                    Border.Add(FMath::Lerp(P.Outline[i],P.Outline[(i+1)%N],double(k)/Count));
                const V Tip=P.Scars[0].Local/P.Size;
                const UV Focus(FMath::Clamp(.5+Tip.Y,.12,.88),FMath::Clamp(.5+Tip.Z,.12,.88));
                FPart Sample=P;
                FRandomStream Pattern(GetTypeHash(P.Size));
                ShopStar(Border,Focus,Pattern,[&](TArray<UV> Cell) {
                    Sample.Outline=MoveTemp(Cell);
                    TraceCell(Sample);
                });
            }
            // Use the same light-scattering faces before and after the
            // split. The transmitting bevel is a separate section.
            if(!Indices.IsEmpty()) Submit(Surface(TEXT("glint")),Edges,Normals,Coords,Indices);
        }
        if(Stone&&P.Finish==TEXT("cement")&&P.Size.X<31&&P.Area()>13900.) {
            SteelRim=Rim;
            SteelNoise=Rough;
        }
        if(!Rectangular&&!Existing) {
            // A loose pane narrows to the shared fracture ridge. Full
            // square edges here lock neighbouring wedges together when
            // their tips start to rotate. Use the actual lips and ridge.
            if(Tapered||(Glass&&P.Finish==TEXT("sash"))) {
                Hull=MoveTemp(Bevel);
                Hull.Append(Rim);
            }
            for(auto& Point:Hull) Point+=Relative;
            Convex.Add(MoveTemp(Hull));
        }
    };
    // Broken glazing leaves a compound body. A box or clipped convex
    // hull for each bonded lintel, sill and upright keeps the voids open.
    const auto Border=Body.WindowSolids();
    // An explicit course supplies the same aligned local prisms as a window.
    check(Course.IsEmpty()||(!Existing&&!PendingBays&&Border.IsEmpty()));
    if(Course.IsEmpty()) Course=Border;
    if(Course.IsEmpty()) SectionOfWall(Body);
    else for(const auto& Piece:Course) SectionOfWall(Piece);
    const double DrawStart=FPlatformTime::Seconds();
    // Create the last real layer first on a new component. UE allocates
    // all lower slots in that call. Their triangles never own collision,
    // so updating them need not recook the same body for each material.
    FSlabSteel Grid;
    // A recut keeps its component. Reuse the slot after the current
    // wall layers so clearing old sections cannot erase a live hook.
    if(!SteelRim.IsEmpty()) ReinforcingSteel(M,Body,SteelRim,SteelNoise,Layers.Num(),Grid,Layers);
    const bool HasSteel=Grid.Section!=INDEX_NONE;
    const bool FreshLayers=!Existing&&(Layers.Num()>1||HasSteel);
    // Cap and exposed split share the fracture coordinates. A new component
    // publishes the split first, so take both from the cap source vertices.
    const int FrostCount=Body.Outline.Num();
    const bool FracturedPane=Body.Kind==FPart::Loose&&Body.Facing.IsEmpty()&&FrostCount>=3&&
        Body.Glazing()&&Body.Finish!=TEXT("sash")&&!Layers.IsEmpty()&&
        Layers[0].Beds.IsEmpty()&&Layers[0].Positions.Num()==2*FrostCount;
    auto FrostPoint=[&](int i) {return UV(Layers[0].Positions[i].Y,Layers[0].Positions[i].Z);};
    double FrostWidth=Body.Size.X;
    int PowderTip=INDEX_NONE;
    if(FracturedPane) {
        UV FrostHub=UV::ZeroVector;
        for(int i=0;i<FrostCount;++i) FrostHub+=FrostPoint(i)/FrostCount;
        // Keep a clear centre even on a narrow splinter.
        for(int i=0;i<FrostCount;++i) {
            const UV Edge=(FrostPoint((i+1)%FrostCount)-FrostPoint(i)).GetSafeNormal();
            FrostWidth=FMath::Min(FrostWidth,.5*FMath::Abs(Edge^(FrostHub-FrostPoint(i))));
        }
        if(Body.TornEdges.Num()==2) {
            const int Tip=Body.TornEdges[0];
            if(Body.Outline.IsValidIndex(Tip)&&Body.TornEdges[1]==(Tip+FrostCount-1)%FrostCount)
                PowderTip=Tip;
        }
    }
    for(int LayerOrder=0;LayerOrder<Layers.Num();++LayerOrder) {
        const int Section=FreshLayers?Layers.Num()-1-LayerOrder:LayerOrder;
        const auto& Layer=Layers[Section];
        // ProcMesh defaults to +X, parallel to the normal of every
        // intact face here. Match the UV basis on either side of the
        // plate and along its broken edge, also on vertical reveals.
        const int Shared=Layer.Positions.Num()-Layer.FacetVertices;
        auto UVFrame=[&](int a,int b,int c) {
            const V One=Layer.Positions[b]-Layer.Positions[a],Two=Layer.Positions[c]-Layer.Positions[a];
            const UV U=Layer.UVs[b]-Layer.UVs[a],W=Layer.UVs[c]-Layer.UVs[a];
            const double Signed=FMath::Sign(U^W);
            const V Along=(One*W.Y-Two*U.Y)*Signed,Down=(Two*U.X-One*W.X)*Signed;
            return [Along,Down](V Normal) {
                const V Tangent=V::VectorPlaneProject(Along,Normal).GetSafeNormal();
                return FProcMeshTangent(Tangent,((Normal^Tangent)|Down)<0.);
            };
        };
        auto Perpendicular=[&](int i) {
            V Tangent,Across;
            Layer.Directions[i].FindBestAxisVectors(Tangent,Across);
            return FProcMeshTangent(Tangent,false);
        };
        auto FacetAxis=[&](int i) {
            auto Axis=UVFrame(i,i+1,i+2)(Layer.Directions[i]);
            return Axis.TangentX.IsZero()?Perpendicular(i):Axis;
        };
        // A separate stone rim owns three fresh corners per triangle.
        // If steel already allocated its slot, write each vertex once.
        // Section zero runs last and publishes all bounds through UE.
        if(FreshLayers&&Section>0&&Shared==0&&Layer.FacetVertices>0&&Layer.Beds.IsEmpty())
            if(auto* RimSlot=M->GetProcMeshSection(Section)) {
                check(!M->IsRegistered()&&RimSlot->ProcVertexBuffer.IsEmpty()&&RimSlot->ProcIndexBuffer.IsEmpty()&&!RimSlot->bEnableCollision);
                RimSlot->ProcIndexBuffer.Append(Layer.Faces);
                RimSlot->ProcVertexBuffer.Reserve(Layer.FacetVertices);
                for(int i=0;i<Layer.FacetVertices;i+=3) {
                    const auto Axis=FacetAxis(i);
                    for(int j=i;j<i+3;j++) {
                        auto& Corner=RimSlot->ProcVertexBuffer.Emplace_GetRef();
                        Corner.Position=Layer.Positions[j];
                        Corner.Normal=Layer.Directions[j];
                        Corner.UV0=Layer.UVs[j];
                        Corner.Tangent=Axis;
                        RimSlot->SectionLocalBox+=Corner.Position;
                    }
                }
                continue;
            }
        TArray<FProcMeshTangent> Axes;
        Axes.Reserve(Layer.Positions.Num());
        Axes.SetNumZeroed(Shared);
        Axes.AddUninitialized(Layer.FacetVertices);
        // Shared corners take the first nondegenerate UV basis.
        for(int i=0;i<Layer.Faces.Num()-Layer.FacetVertices;i+=3) {
            const int a=Layer.Faces[i],b=Layer.Faces[i+1],c=Layer.Faces[i+2];
            const bool A=Axes[a].TangentX.IsZero(),B=Axes[b].TangentX.IsZero(),C=Axes[c].TangentX.IsZero();
            if(!A&&!B&&!C) continue;
            const auto Project=UVFrame(a,b,c);
            const auto& Normal=Layer.Directions;
            if(A&&B&&C&&Normal[a]==Normal[b]&&Normal[a]==Normal[c])
                Axes[a]=Axes[b]=Axes[c]=Project(Normal[a]);
            else {
                if(A) Axes[a]=Project(Normal[a]);
                if(B) Axes[b]=Project(Normal[b]);
                if(C) Axes[c]=Project(Normal[c]);
            }
        }
        for(int i=0;i<Shared;++i) if(Axes[i].TangentX.IsZero()) Axes[i]=Perpendicular(i);
        // At the end of the layer, each aggregate facet owns three
        // consecutive vertices and one normal. There is no later UV
        // candidate, so resolve a singular projection immediately.
        for(int i=Shared;i<Axes.Num();i+=3) {
            Axes[i]=Axes[i+1]=Axes[i+2]=FacetAxis(i);
        }
        // A shop fragment has two opposing caps, each a fan about
        // corner zero. Only the two edges meeting that corner and the
        // opposite side of each triangle are fractured. Leave UV0 intact.
        TArray<UV> FrostPlane,FrostRays,FrostFan;
        TArray<FColor> GlassColor;
        if(FracturedPane&&Section==0) {
            const UV Origin=FrostPoint(0),FirstRay=(FrostPoint(1)-Origin).GetSafeNormal();
            const UV LastRay=(FrostPoint(FrostCount-1)-Origin).GetSafeNormal();
            if(PowderTip!=INDEX_NONE) {
                GlassColor.Init(FColor::White,2*FrostCount);
                GlassColor[PowderTip].A=GlassColor[PowderTip+FrostCount].A=0;
            }
            FrostPlane.Reserve(2*FrostCount);
            FrostRays.Reserve(2*FrostCount);
            FrostFan.Reserve(2*FrostCount);
            for(int i=0;i<2*FrostCount;++i) {
                const UV Point=FrostPoint(i),Ray=Point-Origin;
                FrostPlane.Add(Point);
                FrostRays.Emplace(FMath::Abs(FirstRay^Ray),FMath::Abs(LastRay^Ray));
                FrostFan.Emplace(i%FrostCount==0?1.:0.,-FrostWidth);
            }
        } else if(FracturedPane&&Section==1&&Layer.Beds.IsEmpty()&&Layer.Positions.Num()==4*FrostCount) {
            // Each quad follows the cut on the front and returns on the
            // back. Negative U in UV3 stores the chip width on the split.
            FrostPlane.Reserve(4*FrostCount);
            FrostFan.Reserve(4*FrostCount);
            if(PowderTip!=INDEX_NONE) GlassColor.Init(FColor::White,4*FrostCount);
            for(int i=0;i<FrostCount;++i) {
                const int j=(i+1)%FrostCount;
                const double CutLength=(FrostPoint(j)-FrostPoint(i)).Size();
                for(int End:{i,j,j,i}) {
                    if(End==PowderTip) GlassColor[FrostPlane.Num()].A=0;
                    FrostPlane.Add(FrostPoint(End));
                    FrostFan.Emplace(-FrostWidth,CutLength);
                }
            }
        }
        const auto& Detail=FrostPlane.IsEmpty()?Layer.Beds:FrostPlane;
        if(!FreshLayers||(!LayerOrder&&Grid.Section==INDEX_NONE)) {
            M->CreateMeshSection(Section,Layer.Positions,Layer.Faces,Layer.Directions,Layer.UVs,Detail,FrostRays,FrostFan,GlassColor,Axes,false);
        } else {
            auto& Slot=*M->GetProcMeshSection(Section);
            check(!M->IsRegistered()&&Slot.ProcVertexBuffer.IsEmpty()&&!Slot.bEnableCollision);
            // Defaults supply white, zero UVs and visibility, just as on
            // creation. Keep UE's index clamp and repeated-index rejection.
            Slot.ProcVertexBuffer.SetNum(Layer.Positions.Num());
            const int MaxIndex=Layer.Positions.Num()-1;
            Slot.ProcIndexBuffer.Reserve(Layer.Faces.Num());
            for(int j=0;j+2<Layer.Faces.Num();j+=3) {
                const int A=FMath::Min(MaxIndex,Layer.Faces[j]);
                const int B=FMath::Min(MaxIndex,Layer.Faces[j+1]);
                const int C=FMath::Min(MaxIndex,Layer.Faces[j+2]);
                if(A!=B&&A!=C&&B!=C) Slot.ProcIndexBuffer.Append({uint32(A),uint32(B),uint32(C)});
            }
            // The component computes the section and aggregate bounds
            // from the original positions before any proxy is published.
            M->UpdateMeshSection(Section,Layer.Positions,Layer.Directions,Layer.UVs,Detail,FrostRays,FrostFan,GlassColor,Axes);
        }
        if(!FreshLayers) M->SetMaterial(Section,Layer.Finish);
    }
    if(FreshLayers) for(int i=0;i<Layers.Num();++i) M->SetMaterial(i,Layers[i].Finish);
    if(HasSteel) {
        M->SetMaterial(Grid.Section,Surface(TEXT("oxidized")));
        Reinforcement.Add(M,MoveTemp(Grid));
    } else if(Existing) Reinforcement.Remove(M);
    if(Stress) {
        Cost.WallPoints+=DrawStart-Start;
        Cost.WallSections+=FPlatformTime::Seconds()-DrawStart;
    }
    if(Existing) {
        for(int i=Layers.Num()+int(HasSteel);i<M->GetNumSections();i++) M->ClearMeshSection(i);
    } else if(!Convex.IsEmpty()) {
        const double CookStart=Stress?FPlatformTime::Seconds():0.;
        if(PendingBays) {
            // These new bodies keep their sections until the next cut
            // retires the body. Publish the exact same local prisms
            // after the last section update, beside any box supports.
            check(!M->IsRegistered()&&(Body.HasWindows()||LoosePrism(Body)));
            auto* Setup=M->GetBodySetup();
            auto& Members=Setup->AggGeom.ConvexElems;
            check(Members.IsEmpty());
            Members.Reserve(Convex.Num());
            for(auto& Points:Convex) {
                auto& Member=Members.Emplace_GetRef();
                Member.VertexData=MoveTemp(Points);
                Member.ElemBox=FBox(Member.VertexData);
            }
            Setup->bHasCookedCollisionData=true;
            Setup->InvalidatePhysicsData();
            PendingBays->Add(Setup);
        } else M->SetCollisionConvexMeshes(Convex);
        if(Stress) Cost.WallConvex+=FPlatformTime::Seconds()-CookStart;
    }
    // Solid publishes the finished body after material, response and
    // mass are known. Registering here created a second physics state.
    if(Stress) Cost.RenderMesh+=FPlatformTime::Seconds()-Start;
    return M;
}

void FStreet::CookBays(TConstArrayView<UBodySetup*> Setups)
{
    if(Setups.IsEmpty()) return;
    const double BeginCook=Stress?FPlatformTime::Seconds():0.;
    // As in Chaos deferred physics creation, only cook distinct private
    // body setups here. Registration and all actor work follow the join.
    ParallelFor(TEXT("WindowSupports"),Setups.Num(),1,[Setups](int i) {
        Setups[i]->CreatePhysicsMeshes();
    });
    if(Stress) {
        const double ElapsedCook=FPlatformTime::Seconds()-BeginCook;
        Cost.WallConvex+=ElapsedCook;
        Cost.RenderMesh+=ElapsedCook;
    }
}

FHitResult FStreet::FilmSeat(const FPart& Part) const
{
    const V Out=Part.Angle.RotateVector(Up);
    FHitResult SurfaceHit;
    // The rim probes use the receiver's simple collision. Many broken
    // parts have a cooked hull and no collision on the render triangles.
    World->LineTraceSingleByChannel(SurfaceHit,Part.Center+Out*1.1,Part.Center-Out*1.1,ECC_Camera,
        FCollisionQueryParams(SCENE_QUERY_STAT(BloodFilmSeat),false));
    return SurfaceHit;
}

Skin* FStreet::Spill(const FPart& Part,Skin* Existing)
{
    // Keep the film flush to the sampled surface. The same saved position
    // reproduces the edge without consuming the gameplay random stream.
    FRandomStream Edge(GetTypeHash(Part.Center));
    Skin* M=Existing?Existing:Component<Skin>();
    if(Existing) M->ClearAllMeshSections();
    M->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    M->SetCastShadow(false);
    M->SetWorldLocationAndRotation(Part.Center,Part.Angle);
    const double Depth=FMath::Min(.8,.041*Part.Size.Y);
    TArray<V> P{Up*Depth},Normals{Up};
    TArray<FColor> Depths{FColor::White};
    TArray<FVector2D> UV{FVector2D(.5,.5)};
    TArray<int32> Tri;
    constexpr int Steps=55;
    const double Phase=Edge.FRandRange(0,PI*2);
    // A hit at the centre does not guarantee support at the edge.
    // Intersect this deposit with the actual face (including its ISM
    // slot), keeping torn fibres inside the same footprint.
    const V Out=Part.Angle.RotateVector(Up);
    const auto SurfaceHit=FilmSeat(Part);
    auto* Base=SurfaceHit.GetComponent();
    auto* Receiver=Base?Base->GetBodyInstance(NAME_None,true,SurfaceHit.Item):nullptr;
    if(!Receiver||SurfaceHit.bStartPenetrating||(SurfaceHit.ImpactNormal|Out)<.96) return M;
    // A loose sill can turn after the splash lands. Keep the patch
    // on that receiver as it moves. The film thickness stays in cm.
    if(!Cast<Batch>(Base)) {
        M->SetAbsolute(false,false,true);
        M->AttachToComponent(Base,FAttachmentTransformRules::KeepWorldTransform);
    }
    double Limit[Steps],FibreScale=1.;
    for(double& Reach:Limit) Reach=1.;
    // On a compound body the end of a spoke can land on the next
    // board across open air. Trace just under the face from both ends.
    // Convex sections give intervals. Only the run joined to the hit
    // can carry this film, even if the body later moves.
    const auto* Setup=Base->GetBodySetup();
    if(Setup&&Setup->AggGeom.GetElementCount()>1) {
        TArray<FVector2D,TInlineAllocator<2>> Runs[Steps];
        V Rays[Steps];
        for(int i=0;i<Steps;++i) {
            const double A=i*2*PI/Steps;
            Rays[i]=Part.Angle.RotateVector(V(FMath::Cos(A),FMath::Sin(A),0)*Part.Size);
        }
        VisitContactHulls(*Receiver,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
            const V Start=Frame.InverseTransformPosition(SurfaceHit.ImpactPoint-Out*.08);
            const double MaxReach=Part.Size.GetMax();
            if(Bounds.ComputeSquaredDistanceToPoint(Start)>MaxReach*MaxReach) return;
            Chaos::FVec3 Point,Normal;
            const bool Inside=Hull.PhiWithNormal(Start,Normal)<=0.;
            for(int i=0;i<Steps;++i) {
                const V Ray=Frame.InverseTransformVectorNoScale(Rays[i]);
                const V End=Start+Ray;
                if(!Inside&&!Bounds.Intersect(FBox(Start.ComponentMin(End),Start.ComponentMax(End)))) continue;
                const double Length=Ray.Size();
                if(Length<=.001) continue;
                const V Along=Ray/Length;
                Chaos::FReal First=0.,Last=0.;
                int Face=INDEX_NONE;
                if(!Inside&&!Hull.Raycast(Start,Along,Length,0.,First,Point,Normal,Face)) continue;
                if(Hull.PhiWithNormal(End,Normal)>0.&&!Hull.Raycast(End,-Along,Length,0.,Last,Point,Normal,Face)) continue;
                Runs[i].Emplace(First/Length,1.-Last/Length);
            }
        });
        for(int i=0;i<Steps;++i) {
            Runs[i].Sort([](const FVector2D& A,const FVector2D& B){return A.X<B.X;});
            double Reach=0.;
            for(const auto& Run:Runs[i]) {
                if(Run.X>Reach+.0001) break;
                Reach=FMath::Max(Reach,Run.Y);
            }
            Limit[i]=Reach;
        }
    }
    auto TouchesFace=[&](V Local) {
        const V Probe=Part.Center+Part.Angle.RotateVector(Local);
        FHitResult Hit;
        return Receiver->LineTrace(Hit,Probe+Out*.79,Probe-Out*.79,false)&&
            !Hit.bStartPenetrating&&(Hit.ImpactNormal|Out)>.96&&
            FMath::Abs((Hit.ImpactPoint-SurfaceHit.ImpactPoint)|Out)<.51;
    };
    // The thin film has a raised meniscus. Its edge and inner ripples
    // share the shape of the deposit instead of a perfectly flat decal.
    for(int Ring=0;Ring<4;Ring++) for(int i=0;i<Steps;i++) {
        const double A=i*2*PI/Steps;
        const double EdgeFlow=.46+.084*FMath::Sin(3*A+Phase)+.079*FMath::Cos(7*A-Phase)
            +.042*FMath::Sin(16*A+Phase)+.029*FMath::Cos(22*A);
        double R=EdgeFlow*(Ring==0?.45:Ring==1?.76:Ring==2?.94:1.);
        const V Direction(FMath::Cos(A),FMath::Sin(A),0);
        if(!Ring) {
            double Lo=0.,Hi=FMath::Min(EdgeFlow,Limit[i]);
            if(TouchesFace(Direction*Part.Size*Hi)) Lo=Hi;
            else for(int n=0;n<8;n++) {
                const double Mid=(Lo+Hi)*.5;
                if(TouchesFace(Direction*Part.Size*Mid)) Lo=Mid;
                else Hi=Mid;
            }
            Limit[i]=Lo;
            FibreScale=FMath::Min(FibreScale,Lo/.41);
        }
        R=FMath::Min(R,Limit[i]*(Ring==0?.72:Ring==1?.91:Ring==2?.976:1.));
        const double H=Depth*(Ring==3?.01:Ring==2?.38:Ring==1?.77:1.);
        Depths.Emplace(H*245/Depth,0,0,255);
        P.Add(Direction*Part.Size*R+Up*H);
        UV.Emplace(Direction.X*R+.5,Direction.Y*R+.5);
        Normals.Add(Ring<2?(Up+Direction*Edge.FRandRange(-.04,.04)).GetSafeNormal():V::ZeroVector);
        int K=1+Ring*Steps+i,J=1+Ring*Steps+(i+1)%Steps;
        if(!Ring) Tri.Append({0,J,K});
        else Tri.Append({K-Steps,J,K,K-Steps,J-Steps,J});
    }
    // The thin rim catches reflected light at grazing angles. Its
    // gradient changes with the stretch along the hit and with the
    // clipping against the edge of a receiver. Use the actual film.
    constexpr int Meniscus=1+2*Steps;
    for(int t=0;t<Tri.Num();t+=3) {
        const int a=Tri[t],b=Tri[t+1],c=Tri[t+2];
        if(a<Meniscus&&b<Meniscus&&c<Meniscus) continue;
        const V Area=(P[c]-P[a])^(P[b]-P[a]);
        for(int j:{a,b,c}) if(j>=Meniscus) Normals[j]+=Area;
    }
    for(int j=Meniscus;j<Normals.Num();++j) Normals[j]=Normals[j].GetSafeNormal(1.e-12,Up);
    M->CreateMeshSection(0,P,Tri,Normals,UV,Depths,{},false);
    M->SetMaterial(0,BloodFilm);
    // Threads of torn material collect inside the thickest deposits.
    if(Part.Size.Y>17&&FibreScale>.09) {
        P.Reset();Normals.Reset();UV.Reset();Tri.Reset();
        for(int i=0;i<5;i++) {
            double Drift=Edge.FRandRange(-.21,.21);
            double W=Edge.FRandRange(.47,2.0);
            for(int j=0;j<=12;j++) {
                double U=j/12.,Arch=FMath::Sin(PI*U);
                V Center=V((U-.5)*Part.Size.X*.57,Part.Size.Y*Drift+FMath::Sin(i+8*U)*2.,
                           Depth+W*Arch*1.6);
                for(int k=0;k<8;k++) {
                    V Normal=V(0,FMath::Cos(PI*k/4),FMath::Sin(PI*k/4));
                    const V StrandPoint=Center+Normal*Arch*W*(1+.27*FMath::Cos(U*16+k));
                    int a=P.Add(StrandPoint*V(FibreScale,FibreScale,1.));
                    Normals.Add(Normal);UV.Emplace(U*1.3,k/8.);
                    int b=a+(k==7?-7:1);
                    if(j) Tri.Append({a-8,a,b-8,b-8,a,b});
                }
            }
        }
        M->CreateMeshSection(1,P,Tri,Normals,UV,{},{},false);
        M->SetMaterial(1,Surface(TEXT("blood")));
    }
    // The film keeps the supported footprint. The liquid itself is
    // projected, so it follows joints, camber and the kerb edge.
    StainDecal(M,Part);
    if(Part.Residue<1) WashFilm(M,Part.Residue);
    return M;
}

void FStreet::WashFilm(UPrimitiveComponent* Film,float Residue)
{
    if(!CastChecked<Skin>(Film)->GetProcMeshSection(0)) return;
    auto* Material=Cast<Mat>(Film->GetMaterial(0));
    if(!Material) Material=Film->CreateDynamicMaterialInstance(0);
    if(Material) Material->SetScalarParameterValue(TEXT("Residue"),Residue);
    if(Residue<.37f) CastChecked<Skin>(Film)->ClearMeshSection(1);
    if(const auto* Deposit=Parts.Find(Film)) {
        FPart Washed=*Deposit;
        Washed.Residue=Residue;
        StainDecal(CastChecked<Skin>(Film),Washed);
    }
}

static float FixtureMass(const FPart& Part,const FStreetTuning& Tune)
{
    const FString& Finish=Part.Finish;
    if(Finish==TEXT("ph_bin")||Finish==TEXT("ph_rustbin")) return 21;
    if(Finish==TEXT("ph_sack")) return 35;
    if(Finish==TEXT("sewerIron")) return Tune.CoverMass;
    if(Finish==TEXT("wroughtIron")) return Part.Kilograms();
    if(Finish==TEXT("EscapeLanding")) return 286.f;
    if(Finish==TEXT("EscapeLadder")) return 42.f;
    if(Finish==TEXT("hydrant")) return 54;
    if(Finish==TEXT("lampTube")) return Part.Size.Z*(Part.Size.X>10?.122f:.064f);
    if(Finish==TEXT("lampHead")) return 14.f;
    if(Part.ShopSign()) return 63.f;
    if(Finish==TEXT("roofTank")) return 11800.f+16*11*64*340*.00039f+4*19*19*198*.0016f+311*311*18*.0016f;
    if(Finish==TEXT("compressor")) return 58;
    if(Part.FabricCanopy()||Part.FoldedCanvas()||Part.CanopyRail()||Part.Soffit()) return Part.Kilograms();
    if(Finish==TEXT("awning_steel")) return Part.Size.X*Part.Size.Y*.00158;
    if(Finish==TEXT("tabletop")) return 42;
    if(Finish==TEXT("booth")) return 73;
    if(Finish==TEXT("display")) return 174;
    if(Finish==TEXT("register")) return 217;
    if(Finish.StartsWith(TEXT("stock"))) return .64f;
    return 0;
}

// The same physical cover can enter simulation through release or reload.
// The orbit query excludes a carried object only while it is in hand.
static ECollisionResponse MovingCameraResponse(const FPart& Piece)
{
    const bool Cover=Piece.FireEscape()||Piece.FabricCanopy()||Piece.FoldedCanvas()||
        (Piece.Size.GetMax()>154.&&Piece.Size.GetAbsMin()>=4.);
    return Cover?ECR_Block:ECR_Ignore;
}

void FStreet::SetDebrisDrag(UPrimitiveComponent* Body,const FPart& Piece)
{
    // A rebuilt bay or display is the same body as at bearing or bracket loss.
    if(Piece.Kind==FPart::FallingSpan) {
        Body->SetAngularDamping(.72f);
        return;
    }
    if(Piece.Kind==FPart::Loose) {
        if(Piece.Finish==TEXT("display")) {
            Body->SetAngularDamping(1.05f);
            return;
        }
        if(auto* Instance=Body->GetBodyInstance()) Instance->SetMaxDepenetrationVelocity(135.f);
    }
    const bool Meat=Piece.Kind==FPart::Meat;
    Body->SetAngularDamping(Meat?1.94f:.85f);
    if(Meat) Body->SetLinearDamping(1.18f);
}

// Local material coordinates stay fixed as the assembly turns.
void FStreet::FBrickJoint::Place(const FPart& First)
{
    for(auto& Link:Links) {
        Link.Other.Angle=First.Angle;
        Link.Other.Center=First.Center+First.Angle.RotateVector(V(0.,Link.Offset.X,Link.Offset.Y));
    }
}

bool FStreet::FBrickJoint::Fits(const FPart& First) const
{
    auto Whole=[](const FPart& Piece) {
        const auto& Rim=Piece.Outline;
        if(Piece.Kind!=FPart::Loose||Piece.Finish!=TEXT("brick")||Piece.HasWindows()||
           Piece.GlazedBays||Rim.Num()<3||Rim.Num()>256||
           Piece.Size.ContainsNaN()||Piece.Size.GetMin()<=0.||Piece.Angle.ContainsNaN()||
           Piece.Center.ContainsNaN()||!FMath::IsFinite(Piece.Wear)||
           !FMath::IsFinite(Piece.UV.R)||!FMath::IsFinite(Piece.UV.G)||
           !FMath::IsFinite(Piece.UV.B)||!FMath::IsFinite(Piece.UV.A)) return false;
        for(int Edge:Piece.TornEdges) if(!Rim.IsValidIndex(Edge)) return false;
        // Test the same convex footprint that Chaos will build. A
        // locally consistent turn alone would also admit a star.
        double Sign=0.;
        for(int i=0;i<Rim.Num();++i) {
            const auto A=Rim[i],D=Rim[(i+1)%Rim.Num()]-A;
            if(A.ContainsNaN()||D.IsNearlyZero()) return false;
            for(int j=0;j<Rim.Num();++j) {
                const auto& P=Rim[j];
                // A second lap has the same half-spaces but adds mass.
                if(j<i&&P==A) return false;
                const double Cross=D^(P-A);
                if(FMath::Abs(Cross)<1.e-10) continue;
                if(Sign*Cross<0.) return false;
                Sign=FMath::Sign(Cross);
            }
        }
        return Sign!=0.&&Piece.Area()>0.&&FMath::IsFinite(Piece.Kilograms())&&Piece.Kilograms()>.08;
    };
    if(!Whole(First)||Links.IsEmpty()||Links.Num()>254) return false;
    if(!First.Facing.IsEmpty()) {
        const auto Name=First.Facing.LeftChop(1);
        const TCHAR Height=First.Facing[First.Facing.Len()-1];
        if((Name!=TEXT("loft")&&Name!=TEXT("factory"))||Height<'1'||Height>'8') return false;
    }
    TArray<int,TInlineAllocator<8>> Group;
    for(int i=0;i<=Links.Num();++i) Group.Add(i);
    for(int i=1;i<=Links.Num();++i) {
        const auto& Link=Links[i-1];
        const auto& Other=Link.Other;
        if(!Whole(Other)||First.Site!=Other.Site||First.Size.X!=Other.Size.X||First.Facing!=Other.Facing||
           First.BulkDensity!=Other.BulkDensity||!Other.Angle.Equals(First.Angle,.0001)||
           Link.Beds.Num()>i) return false;
        const V Separation=First.Angle.UnrotateVector(Other.Center-First.Center);
        if(!Separation.Equals(V(0.,Link.Offset.X,Link.Offset.Y),.001)) return false;
        // All and only actual cuts must be present in ascending order.
        // After a split a cell can reach the pivot via a later cell.
        int Next=0;
        for(int j=0;j<i;++j) {
            const auto& Prior=Cell(First,j);
            V At=Prior.Center;
            if(FPart::MortarContact(Prior,Other,At)>0.) return false;
            if(FPart::SharedCut(Prior,Other,0.,At)<=.001) continue;
            if(!Link.Beds.IsValidIndex(Next)) return false;
            const auto& Bed=Link.Beds[Next++];
            if(Bed.Parent!=j||!(Bed.Wear>=0.f&&Bed.Wear<1.f)) return false;
            const int From=Group[i],To=Group[j];
            if(From!=To) for(int& Index:Group) if(Index==From) Index=To;
        }
        if(Next!=Link.Beds.Num()) return false;
    }
    return !Group.ContainsByPredicate([&](int Id){return Id!=Group[0];});
}

// The cooked source identifies the prism. Query slot order can differ.
bool FStreet::FBrickJoint::Bind(Skin* Hull)
{
    auto& Cells=Hull->GetBodySetup()->AggGeom.ConvexElems;
    if(Cells.Num()!=1+Links.Num()) return false;
    Shape.Init(INDEX_NONE,Cells.Num());
    FPhysicsCommand::ExecuteRead(Hull->BodyInstance.GetPhysicsActor(),[&](const FPhysicsActorHandle& Actor) {
        PhysicsInterfaceTypes::FInlineShapeArray Shapes;
        FPhysicsInterface::GetAllShapes_AssumedLocked(Actor,Shapes);
        if(Shapes.Num()!=Cells.Num()) return;
        for(const auto& Entry:Shapes) if(Entry.IsValid()) {
            const auto* Source=FChaosUserData::Get<FKShapeElem>(FPhysicsInterface::GetUserData(Entry));
            for(int i=0;i<Cells.Num();++i) if(Source==&Cells[i]&&Cells[i].GetChaosConvexMesh())
                Shape[i]=Entry.Shape->GetShapeIndex();
        }
    });
    for(int i=0;i<Shape.Num();++i)
        if(Shape[i]<0||Shape[i]>=255||Shape.IndexOfByKey(Shape[i])!=i) return false;
    return true;
}

// Compare each member's solved rigid motion with the impulse delivered
// directly to its own faces. Their difference is the impulse the mortar
// had to carry. A flat arrest can be violent and still load neither side
// of the joint more than the other.
struct FBedImpulse {
    V TotalJ=V::ZeroVector,UnplacedJ=V::ZeroVector,UnplacedL=V::ZeroVector;
    V Drift,Twist,Shear[2],Couple[2];
    bool Complete=true;
    double DifferentialJ=0.;

    FBedImpulse(const FFragmentMass (&Bodies)[2],const Rot& Angle,TConstArrayView<int> Id,
        TConstArrayView<int> Side,const FTransform& Basis,
        V Principal,V Seam,TConstArrayView<FStreet::FContact::FReaction> Rows) {
        const double Kg=Bodies[0].Kg+Bodies[1].Kg;
        const V Centroid=(Bodies[0].Pivot*Bodies[0].Kg+Bodies[1].Pivot*Bodies[1].Kg)/Kg;
        V TotalL=V::ZeroVector;
        V DirectJ[2]={V::ZeroVector,V::ZeroVector},DirectL[2]={V::ZeroVector,V::ZeroVector};
        for(const auto& Row:Rows) {
            TotalJ+=Row.Impulse;
            TotalL+=(Row.Point-Centroid)^Row.Impulse;
            const int Index=Id.IndexOfByKey(Row.Shape);
            const int Arm=Index==INDEX_NONE?INDEX_NONE:Side[Index];
            const V AboutBed=(Row.Point-Seam)^Row.Impulse;
            if(Arm==INDEX_NONE) {
                Complete=false;
                UnplacedJ+=Row.Impulse;
                UnplacedL+=AboutBed;
            } else {
                DirectJ[Arm]+=Row.Impulse;
                DirectL[Arm]+=AboutBed;
            }
        }
        // The registered tensor was checked against these same prisms.
        // Use the member COMs for balance. No independent spin per arm.
        Drift=TotalJ/Kg;
        Twist=Basis.TransformVectorNoScale(Basis.InverseTransformVectorNoScale(TotalL)/Principal);
        for(int i=0;i<2;++i) {
            const auto& Piece=Bodies[i];
            const V Hub=Piece.Pivot;
            const V Taken=(Drift+(Twist^(Hub-Centroid)))*Piece.Kg;
            Shear[i]=Taken-DirectJ[i];
            Couple[i]=Piece.Transform(Angle,Twist,false)+((Hub-Seam)^Taken)-DirectL[i];
            // Convert the restoring impulse and its free moment at
            // this member's centre into relative kinetic work. This is
            // a demand on the joint, never extra energy for ejection.
            const V Torque=Couple[i]-((Hub-Seam)^Shear[i]);
            DifferentialJ+=.00005*(Shear[i].SizeSquared()/Piece.Kg+(Torque|Piece.Transform(Angle,Torque,true)));
        }
        if(!Complete) DifferentialJ=0.;
    }
};

static V BrickSpinMomentum(UPrimitiveComponent* Body)
{
    const auto Basis=Body->BodyInstance.GetMassSpaceToWorldSpace();
    return Basis.TransformVectorNoScale(Body->BodyInstance.GetBodyInertiaTensor()*
        Basis.InverseTransformVectorNoScale(Body->GetPhysicsAngularVelocityInRadians()));
}

// A 24 cm concrete return and a pad meet along -X. The cuboid integrals
// below are independent of the contact mass and inertia query helpers.
static bool CheckSpanImpulse(FStreet& Main)
{
    constexpr double Kg=24.*200.*200.*.0016;
    constexpr double Izz=Kg*(24.*24.+200.*200.)/12.;
    const V Out=V::ForwardVector;
    auto Trial=[&](FPart::EKind Kind,int Side,float Power,double Run=0.,double Away=0.,double Spin=0.,
                   bool Solved=false,bool WallFirst=false,double NormalShare=1.) {
        auto Room=MakeUnique<FStreet>(Main.Pawn);
        Room->Tune=Main.Tune;
        Room->Tune.Strike=Room->Tune.ConcreteBend=1.f;
        Room->Tune.AttachmentBreak=.36f;
        Room->Materials=Main.Materials;
        Room->RubbleContact=Main.RubbleContact;
        Room->Player.Body=Main.Player.Body;
        auto& Driver=Room->Rival;
        Driver.Mass=Solved?50.f:100.f;
        Driver.Power=Power;
        Driver.Curl=Solved||Run>0.?1.f:0.f;
        Driver.Swing=.26f;
        Driver.Strike=Driver.Facing=-Out;
        Driver.Hide=Room->Component<Skin>();
        Driver.Body=Room->Component<USphereComponent>();
        ON_SCOPE_EXIT {
            Driver.Hide->DestroyComponent();
            Driver.Body->DestroyComponent();
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
            for(auto* Pool:Room->ChipPools) if(Pool) Pool->DestroyComponent();
        };
        const bool Moving=Kind==FPart::FallingSpan;
        const double Arm=70.*Side;
        FPart P;
        P.Site=Room->Sites.AddDefaulted();
        Room->Sites[P.Site].Center=V::ZeroVector;
        Room->Sites[P.Site].Size=V(200.,200.,200.);
        P.Kind=Kind;P.Finish=TEXT("cement");P.Size=V(24.,200.,200.);
        P.Center=V(271.,493.,33100.);
        P.Wear=Solved&&!Moving?.35f:0.f;
        // OpenBuilding's west iron girder. A level strike from inside
        // reaches its centreline, 1 cm clear of the columns at both ends.
        const bool Repeat=Kind==FPart::Loose;
        const bool Girder=Kind==FPart::Floor||Repeat;
        if(Girder) {
            Room->Tune.ConcreteBreak=.7f;
            Room->Tune.PropBreak=1.5f;
            P.Kind=FPart::Floor;
            P.Size=V(1164.,23.,26.); P.Angle=Rot(0.,90.,0.); P.Finish=TEXT("iron");
            if(Solved) P.Wear=.69f; // A rolling arrest can finish a cracked support.
            Room->Sites[P.Site].Center=P.Center+V(611.,0.,-384.5);
        }
        const V Touch=P.Center+V(Girder?11.5:12.,Arm+(Repeat?291.:0.),0.);
        // For a solved pair both bodies already have the common exit speed.
        constexpr double Arrest=340.,Paid=50.*Arrest;
        const double Exit=Solved&&Moving?Paid/Kg:0.;
        const V Travel=-Out*(Exit+Away),Turn=Up*Spin;
        auto* Slab=Room->Add(P,Travel,Turn);
        if(!Slab||Slab->IsSimulatingPhysics()!=Moving) return false;
        const double R=Driver.FreeRadius(),Width=Solved?R:R*FCreature::PadScale(Power);
        Driver.Body->SetSphereRadius(R);
        Driver.Body->SetWorldLocation(Touch+Out*(Solved?R:Width+2.*R));
        Room->Solid(Driver.Body,true,Driver.PhysicalMass());
        Driver.Body->SetPhysicsLinearVelocity(-Out*(Exit+Run));
        auto H=Room->Trace(Touch+Out*(Width+10.),Touch+Out*(Width-10.),Width,Driver.Body);
        if(!H.IsValidBlockingHit()||H.GetComponent()!=Slab||!H.ImpactPoint.Equals(Touch,.05)||
           !H.ImpactNormal.Equals(Out,.0001)) {
            UE_LOG(LogTemp,Display,TEXT("Span impulse invalid face kind %d effort %.4f side %d"),int(Kind),Power,Side);
            return false;
        }
        // Use the real first cut, including the inherited density and wear.
        // Set the released half in motion before a fresh wrist strike.
        UPrimitiveComponent* Sibling=nullptr;
        if(Repeat) {
            Room->Impact(H,-Out*1510.,1.14f,24.);
            if(Room->Parts.Contains(Slab)||Room->Parts.Num()!=2) return false;
            H=Room->Trace(Touch+Out*(Width+10.),Touch+Out*(Width-10.),Width,Driver.Body);
            Slab=H.GetComponent();
            if(!H.IsValidBlockingHit()||!Room->Parts.Contains(Slab)||!Slab->IsSimulatingPhysics()||
               !H.ImpactPoint.Equals(Touch,.05)||!H.ImpactNormal.Equals(Out,.0001)) return false;
            for(const auto& [Piece,Steel]:Room->Parts) if(Piece!=Slab) Sibling=Piece;
            P=Room->Parts.FindChecked(Slab);
            if(!Sibling||P.Kind!=FPart::Loose||P.Size.X!=582.||!(P.Center+V(11.5,Arm,0.)).Equals(Touch,.01)) return false;
            Slab->SetPhysicsLinearVelocity(Travel);
            Slab->SetPhysicsAngularVelocityInRadians(Turn);
        }
        Room->Dirty=false;
        if(Solved) {
            // A trapped core can deliver more pressure than its incoming speed.
            Room->Contacts.Add({Driver.Body,H,Out*Paid,Arrest*NormalShare+Exit});
            if(Moving) {
                H.Component=Driver.Body;
                H.Normal=H.ImpactNormal=-Out;
                Room->Contacts.Add({Slab,H,-Out*Paid,Arrest+Exit});
                if(WallFirst) Room->Contacts.Swap(0,1);
            }
            Room->ProcessContacts(1.f/24);
        } else {
            if(NormalShare!=1.) {
                // Keep the sphere at the same measured contact, changing
                // only the incoming direction in the horizontal plane.
                const V N=H.ImpactNormal.GetSafeNormal();
                Driver.Strike=Driver.Facing=-N*NormalShare+(Up^N)*(Side*FMath::Sqrt(1.-NormalShare*NormalShare));
                Room->Impact(H,-Out*1510.,0.f,24.);
                Room->Impact(H,-Out*1510.,-.1f,24.);
                if(Room->Dirty||!Room->Parts.Contains(Slab)||Room->Parts.FindChecked(Slab).Wear!=0.f) return false;
            }
            Room->MeetStroke(Driver,Room->Player,H,Width,V::ZeroVector);
        }

        const auto* Left=Room->Parts.Find(Slab);
        if(Girder) {
            if(NormalShare!=1.) {
                const double Speed=FMath::Max(0.,NormalShare)*(Solved?Arrest:1510.);
                const double Wear=Solved?.69+.00005*50.*Speed*Speed/15000.:1.14*FMath::Square(Speed/1510.);
                const V Recoil=Driver.ImpulseLeft*Driver.PhysicalMass();
                UE_LOG(LogTemp,Display,TEXT("Girder glance side %d solved %d speed %.2f wear %.7f of %.7f recoil %.3f"),
                    Side,int(Solved),Speed,Left?Left->Wear:-1.,Wear,Recoil|Out);
                return Left&&Room->Parts.Num()==1&&!Slab->IsSimulatingPhysics()&&
                    FMath::Abs(Left->Wear-Wear)<.000001&&
                    (Solved||(Driver.Connected==(Speed>0.)&&Recoil.Equals(Out*(24.*Speed),.01)));
            }
            if(!Repeat&&!Solved&&!Driver.Connected) return false;
            if(!Repeat&&Power<1.f) return Left&&Room->Parts.Num()==1&&!Slab->IsSimulatingPhysics()&&
                FMath::Abs(Left->Wear-(.22+.92*Power))<.0001;
            if(!Repeat&&(Left||Room->Parts.Num()!=2)) return false;
            // The stroke arrests 24 kg at full charge. The bearings may
            // take part of that impulse. They cannot supply kinetic energy.
            const double Incident=Solved?Arrest:FMath::Max(0.,460.+1050.*Power-Away-Arm*Spin);
            const double SourceKg=Solved?50.:100.*(.1+.14*Power);
            const double Available=Incident*SourceKg,Work=.00005*Available*Incident;
            // Independent rectangular beam integrals about its midspan.
            // Both the 1.14 strike and the .01927 rolling impact
            // leave more than enough work to match speed at the contact.
            const double Length=Repeat?582.:1164.;
            const double BeamKg=Length*23.*26.*.0016;
            const double Iz=BeamKg*(Length*Length+23.*23.)/12.;
            const double Mobility=1./BeamKg+Arm*Arm/Iz;
            const double Push=Incident/(1./SourceKg+Mobility);
            const V TurnRate=Turn+Up*(Arm*Push/Iz);
            const V CentreSpeed=Travel-Out*(Push/BeamKg);
            double Total=0.,Energy=0.;
            V Momentum=V::ZeroVector,Angular=V::ZeroVector;
            bool Carried=true;
            for(const auto& [Piece,Steel]:Room->Parts) {
                if(Piece==Sibling) continue;
                if(!Piece->IsSimulatingPhysics()||Steel.Kind!=FPart::Loose||Steel.Finish!=P.Finish) return false;
                const auto& Rigid=Piece->BodyInstance.GetPhysicsActor()->GetGameThreadAPI();
                const V U=Piece->GetPhysicsLinearVelocity()+V(Rigid.LinearImpulseVelocity());
                const V W=Piece->GetPhysicsAngularVelocityInRadians()+V(Rigid.AngularImpulseVelocity());
                const auto Space=Piece->BodyInstance.GetMassSpaceToWorldSpace();
                const V Local=Space.InverseTransformVectorNoScale(W);
                const V L=Space.TransformVectorNoScale(Piece->BodyInstance.GetBodyInertiaTensor()*Local);
                const V D=Piece->GetCenterOfMass()-P.Center;
                Angular+=L+(D^(U*Piece->GetMass()));
                Energy+=.00005*(Piece->GetMass()*U.SizeSquared()+(W|L));
                Carried&=W.Equals(TurnRate,.00001)&&U.Equals(CentreSpeed+(TurnRate^D),.01);
                Total+=Piece->GetMass();
                Momentum+=U*Piece->GetMass();
            }
            const V Immediate=V(Driver.Body->BodyInstance.GetPhysicsActor()->GetGameThreadAPI().LinearImpulseVelocity());
            if(!Immediate.Equals(Solved?Out*(Arrest*.58):V::ZeroVector,.01)) return false;
            const double RecoilPaid=Solved?Paid:(Driver.ImpulseLeft|Out)*Driver.PhysicalMass();
            if(Repeat) {
                const bool Split=Power==1.f&&Push>0.;
                const double ExpectedJ=.00005*(BeamKg*CentreSpeed.SizeSquared()+Iz*TurnRate.SizeSquared());
                UE_LOG(LogTemp,Display,TEXT("Girder repeat side %d power %.2f closure %.2f impulse %.3f recoil %.3f expected %.3f Lz %.1f of %.1f J %.3f of %.3f"),
                    Side,Power,Incident,-((Momentum-Travel*BeamKg)|Out),RecoilPaid,Push,Angular.Z,Iz*TurnRate.Z,Energy,ExpectedJ);
                return Room->Parts.Contains(Sibling)&&Room->Parts.Num()==(Split?3:2)&&bool(Left)!=Split&&
                    Driver.Connected==(Push>0.)&&Driver.ImpulseLeft.Equals(Out*(Push/Driver.PhysicalMass()),.003)&&
                    Carried&&FMath::Abs(Total-BeamKg)<.01&&Momentum.Equals(CentreSpeed*BeamKg,.3)&&
                    Angular.Equals(TurnRate*Iz,25.)&&FMath::Abs(Energy-ExpectedJ)<.02;
            }
            UE_LOG(LogTemp,Display,TEXT("Girder turn side %d solved %d carry %d P %.3f of %.3f Lz %.2f of %.2f"),
                Side,int(Solved),int(Carried),-(Momentum|Out),Push,Angular.Z,Arm*Push);
            UE_LOG(LogTemp,Display,TEXT("Girder strike kg %.3f of %.3f transfer %.2f recoil %.2f available %.2f energy %.2f of %.2f J"),
                Total,P.Kilograms(),-(Momentum|Out),RecoilPaid,Available,Energy,Work);
            return Carried&&FMath::Abs(Total-BeamKg)<.01&&Momentum.Equals(-Out*Push,.3)&&
                Angular.Equals(Up*(Arm*Push),25.)&&FMath::Abs(Energy-.00005*Push*Push*Mobility)<.01&&
                RecoilPaid>0.&&FMath::Abs(RecoilPaid-Available)<=.3&&(Momentum|Out)<0.&&Momentum.Size()<=RecoilPaid+.3&&
                Energy>0.&&Energy<=Work+.01;
        }
        if(!Left||Room->Parts.Num()!=1) {
            UE_LOG(LogTemp,Display,TEXT("Span impulse lost body kind %d effort %.4f side %d"),int(Kind),Power,Side);
            return false;
        }
        const bool Free=Slab->IsSimulatingPhysics();
        V Sent=V::ZeroVector,Delta=V::ZeroVector;
        if(Free) {
            const auto& Rigid=Slab->BodyInstance.GetPhysicsActor()->GetGameThreadAPI();
            if(FMath::Abs(Slab->GetMass()-Kg)>.01||!Slab->GetCenterOfMass().Equals(P.Center,.01)) return false;
            Sent=(Slab->GetPhysicsLinearVelocity()+V(Rigid.LinearImpulseVelocity())-Travel)*Kg;
            Delta=Slab->GetPhysicsAngularVelocityInRadians()+V(Rigid.AngularImpulseVelocity())-Turn;
        }
        const V Immediate=V(Driver.Body->BodyInstance.GetPhysicsActor()->GetGameThreadAPI().LinearImpulseVelocity());
        if(Solved) {
            const double Wear=Moving?(FMath::Sqrt(Exit*(Arrest+Exit))-6.)*1.06/112.:0.;
            UE_LOG(LogTemp,Display,TEXT("Span arrest moving %d first %d paid %.2f added %.3f wear %.6f expected %.6f rebound %.3f"),
                int(Moving),int(WallFirst),Paid,-(Sent|Out),Left->Wear,Wear,Immediate|Out);
            if(!Free||Left->Kind!=FPart::FallingSpan||FMath::Abs(Wear-Left->Wear)>.0001||!Delta.IsNearlyZero(.00001)) return false;
            if(Moving) return Sent.IsNearlyZero(.1)&&Immediate.Equals(Out*(Arrest*.58),.01);
            // The old bearing can take some of the arrest, never add to it.
            return -(Sent|Out)>0.&&Sent.Size()<=Paid+.1&&V::VectorPlaneProject(Sent,Out).IsNearlyZero(.1);
        }
        const double Closing=FMath::Max(0.,460.+1050.*Power+Run-Away-Arm*Spin);
        const double Hand=100.*(.1+.14*Power);
        // No running case is attached. For a held face Force prices the
        // attachment, and the pad's kinetic energy bounds the free work.
        const float Force=.22+.92*Power;
        const double Fraction=FMath::Max(0.,double(Force-Room->Tune.AttachmentBreak)/Force);
        const double Inverse=1./Kg+Arm*Arm/Izz;
        const double Common=Closing/(1./Hand+Inverse);
        const double Expected=Moving?Common:FMath::Min(Common,Closing*FMath::Sqrt(Hand*Fraction/Inverse));
        const double Recoil=Moving?Common:Hand*Closing;
        const V Back=Driver.ImpulseLeft*Driver.PhysicalMass();
        UE_LOG(LogTemp,Display,TEXT("Span impulse kind %d side %d effort %.4f closure %.3f expected %.3f sent %.3f recoil %.3f spin %.6f wear %.6f"),
            int(Kind),Side,Power,Closing,Expected,-(Sent|Out),Back|Out,Delta.Z,Left->Wear);
        if(Free!=(Moving||Fraction>0.)||Left->Kind!=(Free?FPart::FallingSpan:Kind)||Driver.Connected!=(Closing>0.)||
           !Sent.Equals(-Out*Expected,.3)||!Delta.Equals(Up*(Arm*Expected/Izz),.00001)||
           !Back.Equals(Out*Recoil,.3)||!Immediate.IsNearlyZero(.001)) return false;
        if(!Moving) return Room->Dirty&&FMath::Abs(Left->Wear-(Free?0.f:Force))<.0001;
        return Closing>0.?Left->Wear>0.f:Left->Wear==0.f&&!Driver.Receiver.IsValid();
    };
    bool Valid=Trial(FPart::Hanging,1,.1f);
    Valid&=Trial(FPart::Floor,0,.1f);
    Valid&=Trial(FPart::Floor,0,1.f);
    Valid&=Trial(FPart::Loose,0,1.f);
    Valid&=Trial(FPart::Loose,0,1.f,0.,1510.);
    for(int Side:{-1,1}) {
        Valid&=Trial(FPart::Loose,Side,1.f,0.,75.,Side*1.);
        Valid&=Trial(FPart::Loose,Side,.1f,0.,75.,Side*1.);
        Valid&=Trial(FPart::Loose,Side,1.f,0.,1440.,Side*1.2);
        Valid&=Trial(FPart::Floor,Side,1.f);
        Valid&=Trial(FPart::Floor,Side,1.f,0.,0.,0.,true);
        for(double Share:{-.25,0.,.01,.5})
            Valid&=Trial(FPart::Floor,Side,1.f,0.,0.,0.,false,false,Share);
        Valid&=Trial(FPart::Floor,Side,1.f,0.,0.,0.,true,false,.5);
    }
    Valid&=Trial(FPart::Retained,-1,.1525f);
    for(int Side:{-1,1}) Valid&=Trial(FPart::Hanging,Side,1.f);
    Valid&=Trial(FPart::FallingSpan,-1,.1f,120.,100.,-1.);
    // The centre retreats more slowly than the fist in both cases.
    Valid&=Trial(FPart::FallingSpan,1,.8f,0.,1140.,1.);
    Valid&=Trial(FPart::FallingSpan,1,.8f,0.,1200.,2.);
    Valid&=Trial(FPart::Retained,0,0.f,0.,0.,0.,true);
    for(bool First:{false,true}) Valid&=Trial(FPart::FallingSpan,0,0.f,0.,0.,0.,true,First);
    return Valid;
}

static bool CheckSillEnds();

// The two prisms meet only at an 80 cm bed. Each clipped brick
// course has one convex hull and one fired core material. Compare the
// registered singles and the pair against independent prism integrals.
bool FStreet::CheckClayElbow(bool& Balanced,bool Send)
{
    const Rot FacingCourse(0.,31.,0.);
    const V Root(271.,493.,33100.),Normal=FacingCourse.RotateVector(V::ForwardVector);
    auto At=[&](double Across,double Height){return Root+FacingCourse.RotateVector(V(0.,Across,Height));};
    FPart Sill;
    Sill.Kind=FPart::Loose; Sill.Finish=TEXT("brick"); Sill.Angle=FacingCourse;
    Sill.Center=At(0.,-40.); Sill.Size=V(24.,224.,80.);
    Sill.Outline={{0,0},{.75,0},{1,.25},{1,1},{0,1}};
    FPart Jamb=Sill;
    Jamb.Center=At(-72.,96.); Jamb.Size=V(24.,80.,192.);
    Jamb.Outline={{0,0},{1,0},{1,1},{.25,1},{0,.75}};
    V Seam=At(-72.,0.);
    if(FMath::Abs(FPart::SharedCut(Sill,Jamb,0.,Seam)-80.)>.001) return false;

    int SoloVertices=0,SoloIndices=0;
    auto CheckAssembly=[&](TConstArrayView<FPart> Course,bool Release=false) {
        const bool Pair=Course.Num()==2;
        const auto& First=Course[0];
        double Kg=0.;
        V Centroid=V::ZeroVector;
        for(const auto& Piece:Course) {
            Kg+=Piece.Kilograms();
            Centroid+=Piece.MassCenter()*Piece.Kilograms();
        }
        Centroid/=Kg;
        auto* Hull=Pair?WallMesh(First,nullptr,nullptr,Course):WallMesh(First);
        ON_SCOPE_EXIT {
            if(!ClayFlight||ClayFlight->Hull.Get()!=Hull) {RigidReceivers.Remove(Hull); Hull->DestroyComponent();}
        };
        Hull->SetPhysMaterialOverride(RubbleContact.Bonded);
        SetDebrisDrag(Hull,First);
        Solid(Hull,true,float(Kg),MovingCameraResponse(First));
        const auto* Layer=Hull->GetProcMeshSection(0);
        const auto& Solids=Hull->GetBodySetup()->AggGeom;
        const auto& Cells=Solids.ConvexElems;
        if(!Hull->IsSimulatingPhysics()||!Hull->GetComponentScale().Equals(V::OneVector)||
           !Layer||Layer->bEnableCollision||Hull->GetNumSections()!=1||Hull->GetMaterial(0)!=Surface(TEXT("ClayCore"))||
           Cells.Num()!=Course.Num()||Solids.GetElementCount()!=Course.Num()) return false;
        if(!Pair) {
            SoloVertices+=Layer->ProcVertexBuffer.Num();
            SoloIndices+=Layer->ProcIndexBuffer.Num();
        } else if(!SoloVertices||!SoloIndices||SoloVertices!=Layer->ProcVertexBuffer.Num()||
            SoloIndices!=Layer->ProcIndexBuffer.Num()) return false;

        const auto Basis=Hull->BodyInstance.GetMassSpaceToWorldSpace();
        const V Principal=Hull->BodyInstance.GetBodyInertiaTensor();
        double Worst=0.;
        for(V Axis:{V::ForwardVector,V::RightVector,Up}) {
            V Target=V::ZeroVector;
            for(const auto& Piece:Course) {
                const V D=Piece.MassCenter()-Centroid;
                Target+=Piece.Moment(Axis)+(D^(Axis^D))*Piece.Kilograms();
            }
            const V Actual=Basis.TransformVectorNoScale(Principal*Basis.InverseTransformVectorNoScale(Axis));
            if(Actual.ContainsNaN()||Target.IsNearlyZero()) return false;
            Worst=FMath::Max(Worst,(Actual-Target).Size()/Target.Size());
        }
        const double Offset=V::Dist(Basis.GetLocation(),Centroid);
        const bool Weight=FMath::Abs(Hull->GetMass()-Kg)<.01&&Offset<.02&&Worst<.001;
        UE_LOG(LogTemp,Display,TEXT("Clay elbow %d first %.0f kg %.4f of %.4f centre %.6f tensor %.8f"),
            Course.Num(),First.Size.Y,Hull->GetMass(),Kg,Offset,Worst);
        if(!Pair) return Weight;

        // Bind the live actor's indices through the actual cooked source
        // element. Registration order and FHitResult::Item are not IDs.
        FBrickJoint Binding;
        Binding.Links.Add({Course[1],FVector2D::ZeroVector,{{0,0.f}}});
        if(!Binding.Bind(Hull)) return false;
        int Id[2]={INDEX_NONE,INDEX_NONE};
        const auto Pose=Hull->GetComponentTransform();
        for(int i=0;i<2;++i) {
            if(Cells[i].VertexData.Num()!=10) return false;
            const V Hub=Pose.TransformPosition(Cells[i].ElemBox.GetCenter());
            if(Hub.Equals(Sill.Center,.01)) Id[0]=Binding.Shape[i];
            if(Hub.Equals(Jamb.Center,.01)) Id[1]=Binding.Shape[i];
        }
        const V Descent(67.,-41.,-123.),Spin(.25,-.375,.5);
        Hull->SetPhysicsLinearVelocity(Descent);
        Hull->SetPhysicsAngularVelocityInRadians(Spin);
        auto Driver=MakeUnique<FCreature>();
        Driver->Body=NewObject<USphereComponent>(Pawn);
        Driver->Body->SetSphereRadius(Driver->FreeRadius());
        ON_SCOPE_EXIT {Driver->Body->DestroyComponent();};
        bool Seen=Id[0]>=0&&Id[1]>=0&&Id[0]!=Id[1];
        // Both thin rays and an ordinary 100 kg creature's 29.48 cm pad
        // fit the missing quadrant. The two real faces are 12 cm forward.
        const V Probes[]={At(62.,-40.),At(-72.,93.),At(62.,93.)};
        for(int i=0;i<3;++i) {
            const V P=Probes[i],From=P+Normal*64.,To=P-Normal*64.;
            const auto WorldHit=Trace(From,To,2.);
            FHitResult Direct;
            const bool Found=Hull->SweepComponent(Direct,From,To,FQuat::Identity,FCollisionShape::MakeSphere(2.f),false);
            Driver->Body->SetWorldLocation(P+Normal*180.);
            const auto Hand=Trace(Driver->StrokePoint(.25,0.,-Normal),Driver->StrokePoint(.25,1.,-Normal),
                Driver->Radius()*FCreature::PadScale(.25),Driver->Body);
            auto ShapeId=[](bool Hit,const FHitResult& H){return Hit?int(H.ElementIndex):INDEX_NONE;};
            UE_LOG(LogTemp,Display,TEXT("Clay arm %d expected %d world %d component %d hand %d"),
                i,i<2?Id[i]:INDEX_NONE,ShapeId(WorldHit.bBlockingHit,WorldHit),ShapeId(Found,Direct),ShapeId(Hand.bBlockingHit,Hand));
            if(i==2) {Seen&=!WorldHit.bBlockingHit&&!Found&&!Hand.bBlockingHit;continue;}
            const V Front=P+Normal*12.;
            auto Fits=[&](const FHitResult& H) {
                return !H.bStartPenetrating&&H.GetComponent()==Hull&&H.ElementIndex==Id[i]&&H.ImpactPoint.Equals(Front,.1);
            };
            Seen&=WorldHit.IsValidBlockingHit()&&Found&&Hand.IsValidBlockingHit()&&Fits(WorldHit)&&Fits(Direct)&&Fits(Hand)&&
                Hull->GetPhysicsLinearVelocityAtPoint(Front).Equals(Descent+(Spin^(Front-Centroid)),.05);
        }
        const auto Chip=Trace(At(108.,-76.)+Normal*64.,At(108.,-76.)-Normal*64.,2.);
        // Arrest two translating bodies at zero final velocity. Each arm
        // stops at its mass centre projected onto the common contact plane.
        // The forces have zero resultant torque about either mass centre.
        auto Arrest=MakeUnique<FStreet>(Pawn);
        Arrest->Materials=Materials;
        Arrest->RubbleContact=RubbleContact;
        Arrest->Tune=Tune;
        Arrest->BrickJoints.Add(Hull,Binding);
        FPart Press=Sill;
        Press.Outline={{0,0},{1,0},{1,1},{0,1}};
        Press.Size=V(24.,312.,348.);
        Press.Center=Centroid+Normal*24.;
        auto* Plate=Arrest->Add(Press);
        ON_SCOPE_EXIT {Arrest->Remove(Plate);};
        Hull->SetPhysicsLinearVelocity(V::ZeroVector);
        Hull->SetPhysicsAngularVelocityInRadians(V::ZeroVector);
        if(!Plate->IsSimulatingPhysics()||Plate->GetBodySetup()->AggGeom.GetElementCount()!=1||
           !Plate->GetCenterOfMass().Equals(Press.Center,.02)) return false;
        const double A=Plate->GetMass(),B=Hull->GetMass();
        const double Speed=1600.,Push=Speed*A*B/(A+B);
        const double Kinetic=.00005*(A*FMath::Square(Push/A)+B*FMath::Square(Push/B));
        const V Touch[]={Sill.MassCenter()+Normal*12.,Jamb.MassCenter()+Normal*12.};
        const double Share[]={Sill.Kilograms()/Kg,Jamb.Kilograms()/Kg};
        // Impulses act on the two courses. Coordinates and
        // independent prism integrals below use its original X,Y,Z axes.
        using FBedRow=FContact::FReaction;
        auto CheckBed=[&](TConstArrayView<FBedRow> Rows,bool Strike,bool Assigned) {
            if(!Weight||!Seen||!(Principal.GetMin()>0.)) return false;
            const FFragmentMass Arms[]={FFragmentMass(Sill),FFragmentMass(Jamb)};
            const int Sides[]={0,1};
            const FBedImpulse Demand(Arms,FacingCourse,Id,Sides,Basis,Principal,Seam,Rows);
            const auto& [TotalJ,UnplacedJ,UnplacedL,Drift,Twist,Shear,Couple,Complete,DifferentialJ]=Demand;
            if(Assigned&&Strike?!(DifferentialJ>0.):DifferentialJ>1.e-6) return false;
            // Allow the measured inertia error already bounded by Weight.
            constexpr double LinTol=.1,AngTol=10.;
            bool Good=Complete==Assigned&&(Shear[0]+Shear[1]).Equals(UnplacedJ,LinTol)&&
                (Couple[0]+Couple[1]).Equals(UnplacedL,AngTol);
            if(!Strike) return Good&&TotalJ.Equals(-Normal*Push,.01)&&
                UnplacedJ.Equals(Assigned?V::ZeroVector:-Normal*(Push*Share[1]),.01)&&
                Twist.IsNearlyZero(1.e-7)&&Shear[0].IsNearlyZero(.01)&&Couple[0].IsNearlyZero(.1);
            Good&=FacingCourse.UnrotateVector(Drift).Equals(V(-80.774400331,0.,0.),.00001)&&
                FacingCourse.UnrotateVector(Twist).Equals(V(0.,.718890840,.276698739),.00001);
            // Without the shape the group still turns. Its remainder cannot
            // be used to charge a particular joint.
            if(!Assigned) return Good&&UnplacedJ.Equals(-Normal*100000.,.01)&&
                FacingCourse.UnrotateVector(UnplacedL).Equals(V(0.,3892473.118,6898924.731),.01);
            return Good&&Shear[0].Equals(Normal*11099.886,LinTol)&&
                FacingCourse.UnrotateVector(Couple[0]).Equals(V(0.,-182220.806,-64481.888),AngTol);
        };
        const FBedRow Uniform[]={{Touch[0],-Normal*(Push*Share[0]),Id[0],0},
                                 {Touch[1],-Normal*(Push*Share[1]),Id[1],0}};
        // A 100 kg sphere at 1133.358706 cm/s arrests against the sill alone.
        const FBedRow SillOnly[]={{Touch[0],-Normal*100000.,Id[0],INDEX_NONE}};
        const FBedRow Unplaced[]={{Touch[0],-Normal*100000.,INDEX_NONE,Id[1]}};
        const FBedRow Partial[]={Uniform[0],{Touch[1],Uniform[1].Impulse,INDEX_NONE,Id[0]}};
        const bool EvenBed=CheckBed(Uniform,false,true);
        const bool PartialBed=CheckBed(Partial,false,false);
        const bool LoadedBed=CheckBed(SillOnly,true,true);
        const bool FreeBed=CheckBed(Unplaced,true,false);
        UE_LOG(LogTemp,Display,TEXT("Clay bed uniform %d sill %d unresolved %d mixed %d"),
            int(EvenBed),int(LoadedBed),int(FreeBed),int(PartialBed));
        Balanced&=EvenBed&&LoadedBed&&FreeBed&&PartialBed;
        auto CheckArrest=[&](bool Flip,bool Known,bool PlateKnown,bool SwapJamb=false,bool LoseJamb=false) {
            Chaos::FCollisionEventData Event;
            Event.CollisionData.TimeCreated=Arrest->LastContactTime+1.;
            auto& Map=Event.PhysicsProxyToCollisionIndices.PhysicsProxyToIndicesMap;
            for(int i=0;i<2;++i) {
                auto& Pulse=Event.CollisionData.AllCollisionsArray.Emplace_GetRef();
                Pulse.SolverTime=Event.CollisionData.TimeCreated;
                Pulse.Location=Touch[i];
                Pulse.Normal=Normal;
                Pulse.AccumulatedImpulse=Normal*(Push*Share[i]);
                Pulse.Proxy1=Plate->BodyInstance.GetPhysicsActor();
                Pulse.Proxy2=Hull->BodyInstance.GetPhysicsActor();
                Pulse.ShapeIndex1=PlateKnown?0:INDEX_NONE;
                Pulse.ShapeIndex2=Known&&(!i||!LoseJamb)?Id[i]:INDEX_NONE;
                // Chaos repeats each body's whole step delta on both constraints.
                Pulse.Mass1=A; Pulse.Mass2=B;
                Pulse.DeltaVelocity1=Normal*(Push/A);
                Pulse.DeltaVelocity2=-Normal*(Push/B);
                if(Flip!=(i&&SwapJamb)) {
                    Swap(Pulse.Proxy1,Pulse.Proxy2);
                    Swap(Pulse.ShapeIndex1,Pulse.ShapeIndex2);
                    Swap(Pulse.Mass1,Pulse.Mass2);
                    Swap(Pulse.DeltaVelocity1,Pulse.DeltaVelocity2);
                    Pulse.Normal*=-1.; Pulse.AccumulatedImpulse*=-1.;
                }
                Map.FindOrAdd(Pulse.Proxy1).Add(Chaos::FEventManager::EncodeCollisionIndex(i,false));
                Map.FindOrAdd(Pulse.Proxy2).Add(Chaos::FEventManager::EncodeCollisionIndex(i,true));
            }
            Arrest->Contacts.Reset();
            Arrest->CollectContacts(Event);
            double Net[2]{},AtArm[2][2]{},Paid=0.;
            V Moment[2]={V::ZeroVector,V::ZeroVector};
            bool BothDirections=Arrest->Contacts.Num()==2;
            for(const auto& Receipt:Arrest->Contacts) {
                const int Side=Receipt.Object==Plate?0:1;
                const V N=Side?-Normal:Normal;
                const auto& H=Receipt.Hit;
                BothDirections&=(Side?Receipt.Object==Hull&&H.GetComponent()==Plate:H.GetComponent()==Hull)&&
                    H.ImpactNormal.Equals(N,.0001);
                const double J=FMath::Abs(Receipt.Impulse|N);
                Net[Side]+=J;
                V Applied=V::ZeroVector;
                BothDirections&=Receipt.Load.Points.Num()==2;
                for(const auto& Row:Receipt.Load.Points) {
                    const double ShareJ=Row.Impulse|N;
                    Applied+=Row.Impulse;
                    Moment[Side]+=(Row.Point-Centroid)^Row.Impulse;
                    const int Arm=Row.Point.Equals(Touch[0],.01)?0:1;
                    const int Expected=Known&&(!Arm||!LoseJamb)?Id[Arm]:INDEX_NONE;
                    BothDirections&=Row.Point.Equals(Touch[Arm],.01)&&ShareJ>0.&&
                        (Side?Row.Shape:Row.Against)==Expected&&(Side?Row.Against:Row.Shape)==(PlateKnown?0:INDEX_NONE);
                    AtArm[Side][Arm]+=ShareJ;
                }
                BothDirections&=Applied.Equals(Receipt.Impulse,.01);
                if(Side&&Known) BothDirections&=CheckBed(Receipt.Load.Points,false,!LoseJamb);
                // The reciprocal reports describe the same lost kinetic energy.
                if(!Side) Paid+=Receipt.ClosingWork();
            }
            bool Balance=BothDirections&&FMath::Abs(Paid-Kinetic)<.1;
            for(int Side=0;Side<2;++Side) {
                Balance&=FMath::Abs(Net[Side]-Push)<1.;
                Balance&=Moment[Side].Size()/Push<.01;
                for(int i=0;i<2;++i) Balance&=FMath::Abs(AtArm[Side][i]-Share[i]*Push)<1.;
            }
            UE_LOG(LogTemp,Display,TEXT("Clay arrest reverse %d known %d plate %d swap %d missing %d reports %d work %.3f of %.3f J arm %.4f %.4f lever %.4f %.4f cm ok %d"),
                int(Flip),int(Known),int(PlateKnown),int(SwapJamb),int(LoseJamb),Arrest->Contacts.Num(),Paid,Kinetic,AtArm[0][1]/Push,AtArm[1][1]/Push,
                Moment[0].Size()/Push,Moment[1].Size()/Push,int(Balance));
            return Balance;
        };
        Balanced&=CheckArrest(false,true,true);
        Balanced&=CheckArrest(true,true,true);
        Balanced&=CheckArrest(false,true,false);
        Balanced&=CheckArrest(true,false,true);
        Balanced&=CheckArrest(false,true,true,true);
        Balanced&=CheckArrest(true,true,true,true,true);
        // Send the reversed pair through one real step, after the save.
        // The two positive stops touch parallel faces. A third flies
        // through the vacant quadrant at the same depth.
        if(Release&&Seen) {
            ClayFlight=MakeShared<FClayFlight>();
            auto& FlightCheck=*ClayFlight;
            FlightCheck.Hull=Hull;FlightCheck.Axis=Normal;
            for(int i=0;i<3;++i) {
                if(i<2) FlightCheck.Id[i]=Id[i];
                auto* Ball=NewObject<USphereComponent>(Pawn);
                Ball->InitSphereRadius(14.f);
                Ball->SetWorldLocation(Probes[i]+Normal*27.);
                Solid(Ball,true,64.f);
                FlightCheck.Stop[i]=Ball;
            }
            Hull->SetPhysicsLinearVelocity(Normal*650.);
            Hull->SetPhysicsAngularVelocityInRadians(Normal*.25);
        }
        return Weight&&Seen&&!Chip.bBlockingHit;
    };
    // Reciprocal reports describe one solved impact. A rolling core
    // receives its active bounce, but the paired wall cannot be punched
    // again by the same stop. Repeat for a broad, flat landing.
    auto CheckReturn=[&](bool Landing,bool WallFirst) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        auto& Roller=Room->Rival;
        Roller.Curl=1.f;
        Roller.Hide=Component<Skin>();
        Roller.Body=Component<USphereComponent>();
        ON_SCOPE_EXIT {
            Roller.Hide->DestroyComponent();
            Roller.Body->DestroyComponent();
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        FPart FlatSill=Sill;
        if(Landing) FlatSill.Angle=Rot(90.,0.,0.);
        FBrickJoint Bed;
        Bed.Seat=FTransform(FlatSill.Angle,FlatSill.Center);
        Bed.Links.Add({Jamb,FVector2D(-72.,136.),{{0,0.f}}});
        Bed.Place(FlatSill);
        const V N=FlatSill.Angle.RotateVector(V::ForwardVector);
        const double Mass=Landing?300.:100.,Arrest=Landing?825.:340.;
        const double Push=Mass*Arrest,Whole=FlatSill.Kilograms()+Bed.Links[0].Other.Kilograms();
        const V Touch=Landing?FlatSill.MassCenter()+N*12.:
            FlatSill.Center+FlatSill.Angle.RotateVector(V(12.,-48.,60.));
        Roller.Body->SetSphereRadius(54.);
        Roller.Body->SetWorldLocation(Touch+N*54.);
        Room->Solid(Roller.Body,true,Mass);
        const V Exit=-N*(Push/Whole);
        auto* Pair=Room->Add(FlatSill,Exit,V::ZeroVector,nullptr,nullptr,nullptr,&Bed);
        if(!Pair) return false;
        const auto& Binding=Room->BrickJoints.FindChecked(Pair);
        FHitResult H;
        H.bBlockingHit=true;
        H.ImpactPoint=H.Location=Touch;
        H.Normal=H.ImpactNormal=N;
        H.Component=Pair;
        H.ElementIndex=uint8(Binding.Shape[Landing?0:1]);
        Room->Contacts.Add({Roller.Body,H,N*Push,Arrest});
        H.Component=Roller.Body;
        H.Normal=H.ImpactNormal=-N;
        H.ElementIndex=0;
        auto& Load=Room->Contacts.Add_GetRef({Pair,H,-N*Push,Arrest}).Load;
        Load.Shape=Binding.Shape[Landing?0:1];
        if(Landing) {
            Load.Points.Add({Touch,Exit*FlatSill.Kilograms(),Binding.Shape[0],0});
            Load.Points.Add({Bed.Links[0].Other.MassCenter()+N*12.,Exit*Bed.Links[0].Other.Kilograms(),Binding.Shape[1],0});
        }
        if(WallFirst) Room->Contacts.Swap(0,1);
        Room->ProcessContacts(1.f/24);
        if(!Room->BrickJoints.Contains(Pair)) {
            UE_LOG(LogTemp,Display,TEXT("Clay reciprocal landing %d wall first %d split again"),int(Landing),int(WallFirst));
            return false;
        }
        const V Pending=V(Pair->BodyInstance.GetPhysicsActor()->GetGameThreadAPI().LinearImpulseVelocity());
        const V Kick=V(Roller.Body->BodyInstance.GetPhysicsActor()->GetGameThreadAPI().LinearImpulseVelocity());
        const double Wear=Room->BrickJoints[Pair].Links[0].Beds[0].Wear;
        UE_LOG(LogTemp,Display,TEXT("Clay reciprocal landing %d wall first %d extra %.5f recoil %.3f wear %.6f"),
            int(Landing),int(WallFirst),Pending.Size(),Kick|N,Wear);
        return Pending.IsNearlyZero(.01)&&Pair->GetPhysicsLinearVelocity().Equals(Exit,.01)&&
            (Landing?Wear==0.:Wear>0.&&FMath::Abs((Kick|N)-Arrest*.58)<.01);
    };
    // A free jamb meets only the mass in the hand. Rotation about the
    // registered centre can carry the patch out of reach before impact.
    auto CheckPunch=[&](bool Departing) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        auto& Driver=Room->Player;
        Driver.Mass=100.f;
        Driver.Power=.2f;
        Driver.Swing=.26f;
        Driver.Strike=Driver.Facing=-Normal;
        Driver.Hide=Component<Skin>();
        Driver.Body=Component<USphereComponent>();
        ON_SCOPE_EXIT {
            Driver.Hide->DestroyComponent();
            Driver.Body->DestroyComponent();
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        FBrickJoint Bed;
        Bed.Seat=FTransform(Sill.Angle,Sill.Center);
        Bed.Links.Add({Jamb,FVector2D(-72.,136.),{{0,0.f}}});
        auto* Pair=Room->Add(Sill,V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&Bed);
        if(!Pair) return false;
        const V Touch=At(-48.,20.)+Normal*12.;
        Driver.Body->SetSphereRadius(Driver.FreeRadius());
        const double Width=Driver.Radius()*FCreature::PadScale(Driver.Power);
        Driver.Body->SetWorldLocation(Touch+Normal*(Width+2.*Driver.Radius()));
        Room->Solid(Driver.Body,true,Driver.PhysicalMass());
        constexpr float Dt=1.f/24;
        auto Reach=[&](double Clock){return Driver.StrokePoint(Driver.Power,Driver.ExtensionAt(Clock));};
        const auto Hit=Room->Trace(Reach(Driver.Swing),Reach(Driver.Swing-Driver.AdvanceStroke(Dt)),Width,Driver.Body);
        if(!Hit.IsValidBlockingHit()||Hit.GetComponent()!=Pair||Hit.ElementIndex!=Room->BrickJoints[Pair].Shape[1]||
           !Hit.ImpactPoint.Equals(Touch,.1)) return false;
        const V Into=-Hit.ImpactNormal,Lever=(Hit.ImpactPoint-Pair->GetCenterOfMass())^Into;
        const double Speed=(460.+1050.*Driver.Power)*Tune.Strike;
        if(Departing) {
            Pair->SetPhysicsLinearVelocity(Into*(Speed*.75));
            Pair->SetPhysicsAngularVelocityInRadians(Lever*(Speed*.5/Lever.SizeSquared()));
        }
        const V Before=Pair->GetPhysicsLinearVelocity();
        const double Out=Pair->GetPhysicsLinearVelocityAtPoint(Hit.ImpactPoint)|Into;
        if(Departing&&(!(Out>Speed)||(Before|Into)>=Speed)) return false;
        const double Hand=Driver.StrikingMass()*Driver.WeightScale;
        const double Expected=FMath::Max(0.,Speed-Out)/(1./Hand+1./PointMass(Pair->BodyInstance,Hit.ImpactPoint,Into));
        Room->Attack(Driver,Room->Rival,Dt);
        const auto* Remaining=Room->BrickJoints.Find(Pair);
        const V Reaction=Driver.ImpulseLeft*Driver.PhysicalMass();
        V Received=V::ZeroVector;
        if(Remaining) Received=(Pair->GetPhysicsLinearVelocity()-Before+
            V(Pair->BodyInstance.GetPhysicsActor()->GetGameThreadAPI().LinearImpulseVelocity()))*Pair->GetMass();
        UE_LOG(LogTemp,Display,TEXT("Clay punch receding %d speed %.2f expected %.3f recoil %.3f received %.3f parts %d"),
            int(Departing),Out,Expected,-(Reaction|Into),Received|Into,Room->Parts.Num());
        return Remaining&&Room->Parts.Num()==1&&Received.Equals(Into*Expected,.1)&&Reaction.Equals(-Into*Expected,.1)&&
            (Departing?!Driver.Connected&&!Driver.Receiver.IsValid()&&Remaining->Links[0].Beds[0].Wear==0.f:
             Driver.Connected&&Driver.Receiver.Get()==Pair&&Remaining->Links[0].Beds[0].Wear>0.f);
    };
    // Two newly broken joints in a row. A heavy end can drive the
    // middle into the far body even if each pair kicks apart in isolation.
    auto CheckRowKick=[&](int Wide,bool Pair,double Speed) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        const V Along=Up^Normal;
        TArray<FPart> Row;
        FBrickJoint Parent;
        for(int i=0;i<3+int(Pair);++i) {
            FPart Tile=Sill;
            Tile.Size=V(24.,20.*(i?1:Wide),8.);
            Tile.Outline={{0,0},{1,0},{1,1},{0,1}};
            const double X=i?20.*i-10.:-10.*Wide;
            Tile.Center=At(X,0.);
            Row.Add(Tile);
            if(!i) Parent.Seat=FTransform(Tile.Angle,Tile.Center);
            else Parent.Links.Add({Tile,FVector2D(X+10.*Wide,0.),{{i-1,0.f}}});
        }
        auto* Beam=Room->Add(Row[0],V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&Parent);
        if(!Beam) return false;
        const double Kg=Beam->GetMass();
        const V Centre=Beam->GetCenterOfMass(),Drift(42.,-18.,-235.),Spin=Normal*.25;
        Beam->SetPhysicsLinearVelocity(Drift);
        Beam->SetPhysicsAngularVelocityInRadians(Spin);
        const V Before=BrickSpinMomentum(Beam);
        TArray<FBondedRange> Groups;
        if(Pair) {
            FBrickJoint Tail;
            Tail.Seat=FTransform(Row[2].Angle,Row[2].Center);
            Tail.Links.Add({Row[3],FVector2D(20.,0.),{{0,.25f}}});
            auto* End=Room->Add(Row[2],V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&Tail);
            if(!End) return false;
            Groups.Add({2,2,End});
        }
        FHitResult Patch;
        Patch.ImpactPoint=At(-20.*Wide,0.);
        Patch.ImpactNormal=Along;
        Room->ReleasePieces(Beam,Row[0],Patch,Row,Drift,Spin,Speed,{},V::ZeroVector,Groups);
        if(Room->Parts.Num()!=3||Room->BrickJoints.Num()!=int(Pair)) return false;
        UPrimitiveComponent* Segment[3]{};
        for(int i=0;i<Row.Num();++i) {
            const V P=Row[i].Center;
            auto* Body=Room->Trace(P+Normal*64.,P-Normal*64.,1.).GetComponent();
            if(!Body||!Room->Parts.Contains(Body)||(i==3&&Body!=Segment[2])) return false;
            if(i<3) Segment[i]=Body;
        }
        double After=0.,OutJ=0.;
        V Linear=Kg*Drift,Angular=Before;
        for(auto* Body:Segment) {
            const V U=Body->GetPhysicsLinearVelocity(),W=Body->GetPhysicsAngularVelocityInRadians();
            const V P=U*Body->GetMass(),L=BrickSpinMomentum(Body);
            Linear-=P;
            Angular-=L+((Body->GetCenterOfMass()-Centre)^P);
            After+=Body->GetMass();
            OutJ+=.00005*((U|P)+(W|L));
        }
        auto GapSpeed=[&](int i) {
            const V P=At(20.*i,0.);
            return (Segment[i+1]->GetPhysicsLinearVelocityAtPoint(P)-Segment[i]->GetPhysicsLinearVelocityAtPoint(P))|Along;
        };
        const double Near=GapSpeed(0),Far=GapSpeed(1);
        const double Extra=OutJ-.00005*(Kg*Drift.SizeSquared()+(Spin|Before));
        UE_LOG(LogTemp,Display,TEXT("Clay row kick %d pair %d speed %.3f opening %.5f %.5f momentum %.4f angular %.4f extra %.5f"),
            Wide,int(Pair),Speed,Near,Far,Linear.Size(),Angular.Size(),Extra);
        const double Equal=.315*Speed/3.;
        // In the symmetric 2:1:2 row, only the far end is made of
        // two cells. Its intact bed cannot change either opening speed.
        if(Wide==2&&Pair) {
            const double Gap=.315*Speed/5.;
            if(FMath::Abs(Near-Gap)>.001||FMath::Abs(Far-Gap)>.001) return false;
        }
        return FMath::Abs(After-Kg)<.001&&Linear.Size()<.12&&Angular.Size()<25.&&
            Extra>=-.01&&Extra<=.121*.00005*Kg*Speed*Speed+.01&&
            (Speed>0.?Near>1.&&Far>=-.001:FMath::Abs(Near)<.001&&FMath::Abs(Far)<.001)&&
            (Wide!=1||(FMath::Abs(Near-Equal)<.001&&FMath::Abs(Far-Equal)<.001));
    };
    // A round stationary stop arrests the left brick, above or below
    // its centre. Chaos has already given the joined body the impulse.
    auto CheckPitch=[&](int Sign) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Tune.BrickBonds=.023f;
        Room->Tune.BrickBend=1.f;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        auto* Stop=Room->Component<USphereComponent>();
        ON_SCOPE_EXIT {
            Stop->DestroyComponent();
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        FPart Tile=Sill;
        Tile.Outline={{0,0},{1,0},{1,1},{0,1}};
        Tile.Size=V(24.,80.,80.);
        Tile.Center=At(-40.,0.);
        FBrickJoint Bed;
        Bed.Seat=FTransform(Tile.Angle,Tile.Center);
        Bed.Links.Add({Tile,FVector2D(80.,0.),{{0,.875f}}});
        Bed.Place(Tile);
        auto* Beam=Room->Add(Tile,V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&Bed);
        if(!Beam) return false;
        const V Along=Up^Normal,Touch=At(-40.,20.*Sign)-Normal*12.;
        const auto Face=Room->Trace(Touch-Normal*20.,Touch+Normal*4.,1.);
        if(!Face.IsValidBlockingHit()||Face.GetComponent()!=Beam||!Face.ImpactPoint.Equals(Touch,.02)) return false;
        Stop->SetSphereRadius(8.f);
        Stop->SetWorldLocation(Touch-Normal*8.);
        Room->Solid(Stop,false);
        Room->Buildings.Add(Stop);
        // Box integrals per kg. At the point of contact the incoming
        // translation plus the rigid normal velocity change is zero.
        constexpr double Kg=24.*80.*80.*.0016,I=(24.*24.+80.*80.)/12.,Iz=I+40.*40.;
        constexpr double Push=Kg*100.,WY=20.*50./I,WZ=40.*50./Iz;
        constexpr double Approach=50.+20.*WY+40.*WZ;
        const V Travel=Normal*(50.-Approach),Spin=Along*(Sign*WY)+Up*WZ;
        Beam->SetPhysicsLinearVelocity(Travel);
        Beam->SetPhysicsAngularVelocityInRadians(Spin);
        V Linear=Travel*(2.*Kg),Angular=(Touch-Root)^(Normal*Push);
        if(FMath::Abs(Beam->GetMass()-2.*Kg)>.001||!Beam->GetCenterOfMass().Equals(Root,.001)||
           !BrickSpinMomentum(Beam).Equals(Angular,25.)||FMath::Abs(Beam->GetPhysicsLinearVelocityAtPoint(Touch)|Normal)>.01)
            return false;
        FHitResult H;
        H.bBlockingHit=true;
        H.ImpactPoint=H.Location=Touch;
        H.Normal=H.ImpactNormal=Normal;
        H.Component=Stop;
        auto& Load=Room->Contacts.Add_GetRef({Beam,H,Normal*Push,Approach}).Load;
        Load.Shape=Room->BrickJoints.FindChecked(Beam).Shape[0];
        Load.Points.Add({Touch,Normal*Push,Load.Shape,0});
        Room->ProcessContacts(1.f/24);
        if(Room->Parts.Num()!=2||!Room->BrickJoints.IsEmpty()) return false;
        UPrimitiveComponent* Segment[2]{};
        double Extra=-.00005*((Travel|Linear)+(Spin|Angular));
        for(const auto& Entry:Room->Parts) {
            auto* Child=Entry.Key;
            const V P=Child->GetCenterOfMass(),U=Child->GetPhysicsLinearVelocity();
            const V W=Child->GetPhysicsAngularVelocityInRadians(),L=BrickSpinMomentum(Child);
            const int Side=((P-Root)|Along)>0.;
            if(Segment[Side]||!P.Equals(At(Side?40.:-40.,0.),.001)||FMath::Abs(Child->GetMass()-Kg)>.001) return false;
            Segment[Side]=Child;
            Linear-=U*Child->GetMass();
            Angular-=L+((P-Root)^(U*Child->GetMass()));
            Extra+=.00005*(Child->GetMass()*U.SizeSquared()+(W|L));
        }
        double Gap=DBL_MAX;
        for(int X:{-12,12}) for(int Z:{-40,40}) {
            const V P=At(0.,Z)+Normal*X;
            Gap=FMath::Min(Gap,(Segment[1]->GetPhysicsLinearVelocityAtPoint(P)-Segment[0]->GetPhysicsLinearVelocityAtPoint(P))|Along);
        }
        // Direct minus rigid has opposite pitch and centre velocity,
        // with equal yaw changes. Allow the full axial kick at either
        // end of the bed before pricing the remaining pitch response.
        const double Demand=.0001*Kg*(FMath::Square(50.-40.*WZ)+I*(WY*WY+WZ*WZ));
        const double Due=80.*24.*7.5*.023*.125,Left=.00005*Push*Approach-Due;
        const double Budget=.121*Left;
        const double Axial=Left*FMath::Square(.315*.5)*(1.+40.*40./((80.*80.+80.*80.)/12.));
        const double Minimum=WY*FMath::Sqrt((Budget-Axial)/Demand);
        const double Near=Sign*((Segment[0]->GetPhysicsAngularVelocityInRadians()-Spin)|Along);
        const double Far=Sign*((Spin-Segment[1]->GetPhysicsAngularVelocityInRadians())|Along);
        const double Exit=Segment[0]->GetPhysicsLinearVelocityAtPoint(Touch)|Normal;
        UE_LOG(LogTemp,Display,TEXT("Clay pitch %d near %.5f far %.5f minimum %.5f gap %.4f exit %.4f momentum %.4f angular %.4f extra %.5f budget %.5f"),
            Sign,Near,Far,Minimum,Gap,Exit,Linear.Size(),Angular.Size(),Extra,Budget);
        return Demand>Due&&Left<8.*Due&&Near>=Minimum&&Far>=Minimum&&Gap>0.&&Exit>=-.001&&
            Linear.Size()<.12&&Angular.Size()<25.&&Extra>0.&&Extra<=Budget+.01;
    };
    // The sill carries two posts. Only the left post carries a cap.
    // Opening its foot must retain two separate rigid pairs. The struck
    // side is non-contiguous in the original order and gets a new root.
    auto CheckFour=[&]() {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        FPart Post=Jamb,Cap=Jamb;
        Post.Size.Z=Cap.Size.Z=96.;
        Post.Outline={{0,0},{1,0},{1,1},{0,1}};
        Cap.Outline.Last().Y=.5;
        Post.UV.G=Cap.UV.G=.5f; Post.UV.A=.5f;
        FBrickJoint Bed;
        // The wall has already moved away from its original bearing.
        Bed.Seat=FTransform(Rot(0.,-23.,0.),Sill.Center+V(360.,-480.,170.));
        Bed.Links.Add({Post,FVector2D(-72.,88.),{{0,.999f}}});
        Bed.Links.Add({Post,FVector2D(72.,88.),{{0,.25f}}});
        Bed.Links.Add({Cap,FVector2D(-72.,184.),{{1,.625f}}});
        Bed.Links[1].Other.UV.B=.25f;
        Bed.Links[2].Other.MarkCourse(V(12.,-8.,16.),111.);
        Bed.Place(Sill);
        auto* Body=Room->Add(Sill,V(42.,-18.,-235.),V(.12,-.17,.23),nullptr,nullptr,nullptr,&Bed);
        if(!Body) return false;
        auto Ray=[&](int i) {
            const V P=Bed.Cell(Sill,i).Center;
            return Room->Trace(P+Normal*64.,P-Normal*64.,2.);
        };
        const auto Hit=Ray(1);
        const auto* Before=Room->BrickJoints.Find(Body);
        if(!Before||Before->Shape.Num()!=4||!Hit.IsValidBlockingHit()||
           Hit.GetComponent()!=Body||Hit.ElementIndex!=Before->Shape[1]) return false;
        const V Bearing=Bed.Cell(Sill,3).Center+Normal*12.;
        Room->Anchor=Body;
        Room->Strand.Stuck=true;
        Room->Hook=Body->GetComponentTransform().InverseTransformPosition(Bearing);
        Room->Strand.ContactNormal=V::ForwardVector;
        const V Hub=Body->GetCenterOfMass(),Into=-Hit.ImpactNormal;
        const double Hand=100.,Speed=180.;
        const V Impulse=Into*(Speed/(1./Hand+1./PointMass(Body->BodyInstance,Hit.ImpactPoint,Into)));
        V Remainder=Body->GetPhysicsLinearVelocity()*Body->GetMass()+Impulse;
        V Torque=BrickSpinMomentum(Body)+((Hit.ImpactPoint-Hub)^Impulse);
        Room->Impact(Hit,Into*Speed,float(.00005*Hand*Speed*Speed/38000.),Hand);
        auto* Right=Ray(0).GetComponent();
        auto* Left=Ray(1).GetComponent();
        UE_LOG(LogTemp,Display,TEXT("Clay four bodies %d arms %d tether %d"),
            Room->Parts.Num(),Room->BrickJoints.Num(),int(Left&&Room->Anchor==Left));
        if(!Left||!Right||Left==Right||Room->Parts.Num()!=2||Room->BrickJoints.Num()!=2||
           Room->Parts.Contains(Body)||Room->Anchor!=Left||!Room->Strand.Stuck||
           !Left->GetComponentTransform().TransformPosition(Room->Hook).Equals(Bearing,.01)) return false;
        for(int i=0;i<2;++i) {
            auto* Child=i?Left:Right;
            const auto* Joint=Room->BrickJoints.Find(Child);
            const auto& Base=Bed.Cell(Sill,i);
            const auto& Old=Bed.Links[i+1];
            const V Offset=FacingCourse.UnrotateVector(Base.Center-Sill.Center);
            const auto Tip=Ray(i+2);
            if(!Joint||Joint->Links.Num()!=1||Joint->Shape.Num()!=2||!Child->IsSimulatingPhysics()||
               !Tip.IsValidBlockingHit()||Tip.GetComponent()!=Child||Tip.ElementIndex!=Joint->Shape[1]||
               Ray(i).ElementIndex!=Joint->Shape[0]||!Child->GetComponentLocation().Equals(Base.Center,.01)||
               !Joint->Seat.Equals(FTransform(Bed.Seat.GetRotation(),Bed.Seat.TransformPosition(Offset)),.001)||
               FMath::Abs(Child->GetMass()-Base.Kilograms()-Old.Other.Kilograms())>.01) return false;
            const auto& Kept=Joint->Links[0];
            if(Kept.Beds.Num()!=1||Kept.Beds[0].Parent!=0||Kept.Beds[0].Wear!=Old.Beds[0].Wear||Kept.Other.UV!=Old.Other.UV||
               !Kept.Offset.Equals(Old.Offset-FVector2D(Offset.Y,Offset.Z),.001)||
               !Kept.Other.Center.Equals(Old.Other.Center,.001)||Kept.Other.Scars.Num()!=Old.Other.Scars.Num()||
               (i&&(Kept.Other.Scars.Num()!=1||Kept.Other.Scars[0].Local!=Old.Other.Scars[0].Local||Kept.Other.Scars[0].Joules!=111.))) return false;
            const V P=Child->GetPhysicsLinearVelocity()*Child->GetMass();
            Remainder-=P;
            Torque-=BrickSpinMomentum(Child)+((Child->GetCenterOfMass()-Hub)^P);
        }
        UE_LOG(LogTemp,Display,TEXT("Clay four two arms linear %.5f angular %.3f"),Remainder.Size(),Torque.Size());
        return Remainder.Size()<.12&&Torque.Size()<25.;
    };
    // Release the wall through the same support search as a hole in
    // the shop. Put a loaded hook on the upper member beforehand.
    // A neighbouring pair with a vertical saw cut has two separate
    // seats on the same footing and must not weld across the slot.
    auto CheckFooting=[&](bool Slot,bool SwapOrder,bool FireBed=false) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        ON_SCOPE_EXIT {
            if(!Room) return;
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        auto& Shop=Room->Sites.AddDefaulted_GetRef();
        const V Lane=FireBed?Normal*600.:V::ZeroVector;
        Shop.Center=At(0.,-160.)+Lane;
        Shop.Open=true;
        FPart Low=Sill,High=Jamb;
        Low.Center+=Lane; High.Center+=Lane;
        Low.Kind=High.Kind=FPart::Wall;
        Low.Site=High.Site=0;
        if(Slot) High.Center=At(-152.25,16.);
        FPart Base=Low;
        Base.Center=At(0.,-120.)+Lane;
        Base.Size.Y=420.;
        Base.Outline={{0,0},{1,0},{1,1},{0,1}};
        auto* Footing=Room->Add(Base);
        auto* A=Room->Add(SwapOrder?High:Low);
        auto* B=Room->Add(SwapOrder?Low:High);
        auto* Loaded=SwapOrder?A:B;
        const V Bearing=High.Center+Normal*12.;
        Room->Anchor=Loaded;
        Room->Strand.Stuck=true;
        Room->Hook=Loaded->GetComponentTransform().InverseTransformPosition(Bearing);
        Room->Strand.ContactNormal=V::ForwardVector;
        Room->CheckWallSupport(Low);
        if(Room->Parts.Num()!=3||!Room->BrickJoints.IsEmpty()||A->IsSimulatingPhysics()||B->IsSimulatingPhysics()) return false;
        Room->Remove(Footing);
        Room->CheckWallSupport(Base);
        double Released=0.;
        int Falling=0;
        for(auto& [Member,Part]:Room->Parts) if(Member->IsSimulatingPhysics()) {
            ++Falling;
            Released+=Member->GetMass();
        }
        const auto Upper=Room->Trace(Bearing+Normal*8.,Bearing-Normal*8.,0.);
        const V Lower=Low.Center+Normal*12.;
        const auto LowerHit=Room->Trace(Lower+Normal*8.,Lower-Normal*8.,0.);
        const bool Hooked=Upper.IsValidBlockingHit()&&Upper.GetComponent()==Room->Anchor&&Room->Strand.Stuck&&
            Upper.GetComponent()->GetComponentTransform().TransformPosition(Room->Hook).Equals(Bearing,.01);
        const bool Joined=Upper.IsValidBlockingHit()&&LowerHit.IsValidBlockingHit()&&
            Upper.GetComponent()==LowerHit.GetComponent()&&Upper.ElementIndex!=LowerHit.ElementIndex;
        UE_LOG(LogTemp,Display,TEXT("Clay footing slot %d reversed %d falling %d kg %.3f hooked %d shared %d"),
            int(Slot),int(SwapOrder),Falling,Released,int(Hooked),int(Joined));
        const bool Ready=Falling==(Slot?2:1)&&Falling==Room->Parts.Num()&&Room->BrickJoints.Num()==(Slot?0:1)&&
            Hooked&&LowerHit.IsValidBlockingHit()&&Joined!=Slot&&FMath::Abs(Released-Low.Kilograms()-High.Kilograms())<.01;
        if(Ready&&FireBed) {
            // Same unsupported elbow, alone in a second lane. The sphere
            // starts 1 cm clear of the jamb, 20 cm above the shared bed.
            auto* Pair=Upper.GetComponent();
            auto* Bed=Room->BrickJoints.Find(Pair);
            if(!Bed||!Pair->IsGravityEnabled()) return false;
            FFractureBond::Release(*Room);
            Bed->Links[0].Beds[0].Wear=.5f;
            auto* Ball=NewObject<USphereComponent>(Pawn);
            Ball->InitSphereRadius(14.f);
            Ball->SetPhysMaterialOverride(RubbleContact.Loose);
            Ball->SetWorldLocation(At(-48.,20.)+Lane+Normal*27.);
            Room->Solid(Ball,true,200.f);
            Pair->SetPhysicsLinearVelocity(-Up*123.);
            Ball->SetPhysicsLinearVelocity(-Up*123.-Normal*650.);
            ClayFlight->FreePair=Pair;
            ClayFlight->MortarShot=Ball;
            ClayFlight->JambId=Upper.ElementIndex;
            ClayFlight->InitialZ=Pair->GetCenterOfMass().Z;
            ClayFlight->FreeRoom=MoveTemp(Room);
        }
        return Ready;
    };
    // Divide the same jamb at z=96. Its bevel, open corner and inertia
    // belong to the original silhouette, independent of the extra bed.
    auto CheckThree=[&](bool Reverse) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        auto& Shop=Room->Sites.AddDefaulted_GetRef();
        Shop.Center=At(0.,-160.);
        Shop.Open=true;
        FPart Low=Sill,Mid=Jamb,High=Jamb;
        Low.Kind=Mid.Kind=High.Kind=FPart::Wall;
        Low.Site=Mid.Site=High.Site=0;
        Mid.Center=At(-72.,48.); High.Center=At(-72.,144.);
        Mid.Size.Z=High.Size.Z=96.;
        Mid.UV.G=High.UV.G=.5f; Mid.UV.A=.5f;
        Mid.Outline={{0,0},{1,0},{1,1},{0,1}};
        High.Outline={{0,0},{1,0},{1,1},{.25,1},{0,.5}};
        FPart Base=Low;
        Base.Center=At(0.,-120.); Base.Size.Y=420.; Base.Outline=Mid.Outline;
        auto* Footing=Room->Add(Base);
        auto* A=Room->Add(Reverse?High:Low);
        auto* B=Room->Add(Mid);
        auto* C=Room->Add(Reverse?Low:High);
        const V Bearing=High.Center+Normal*12.;
        Room->Anchor=Reverse?A:C;
        Room->Strand.Stuck=true;
        Room->Hook=Room->Anchor->GetComponentTransform().InverseTransformPosition(Bearing);
        Room->Strand.ContactNormal=V::ForwardVector;
        Room->CheckWallSupport(Low);
        for(auto* Member:{Footing,A,B,C})
            if(!Room->Parts.Contains(Member)||Member->IsSimulatingPhysics()) return false;
        Room->Remove(Footing);
        Room->CheckWallSupport(Base);
        auto CastAt=[&](V P,double Width=2.) {return Room->Trace(P+Normal*64.,P-Normal*64.,Width);};
        const auto Foot=CastAt(Low.Center),Stem=CastAt(Mid.Center),Tip=CastAt(High.Center);
        auto* Body=Cast<Skin>(Tip.GetComponent());
        const bool Shared=Body&&Foot.GetComponent()==Body&&Stem.GetComponent()==Body&&
            Foot.ElementIndex!=Stem.ElementIndex&&Stem.ElementIndex!=Tip.ElementIndex&&Foot.ElementIndex!=Tip.ElementIndex;
        UE_LOG(LogTemp,Display,TEXT("Clay third reversed %d bodies %d shared %d shapes %d %d %d"),
            int(Reverse),Room->Parts.Num(),int(Shared),Foot.ElementIndex,Stem.ElementIndex,Tip.ElementIndex);
        if(!Shared||Room->Parts.Num()!=1||!Room->Parts.Contains(Body)||!Body->IsSimulatingPhysics()||
           !Body->IsGravityEnabled()||Body->GetBodySetup()->AggGeom.ConvexElems.Num()!=3||
           !Foot.IsValidBlockingHit()||!Stem.IsValidBlockingHit()||!Tip.IsValidBlockingHit()||
           CastAt(At(62.,93.),29.48).bBlockingHit||CastAt(At(-108.,186.)).bBlockingHit||
           Room->Anchor!=Body||!Room->Strand.Stuck||!Body->GetComponentTransform().TransformPosition(Room->Hook).Equals(Bearing,.01))
            return false;
        const double Kg=Sill.Kilograms()+Jamb.Kilograms();
        const V Pivot=(Sill.MassCenter()*Sill.Kilograms()+Jamb.MassCenter()*Jamb.Kilograms())/Kg;
        const auto Basis=Body->BodyInstance.GetMassSpaceToWorldSpace();
        const V Principal=Body->BodyInstance.GetBodyInertiaTensor();
        if(FMath::Abs(Body->GetMass()-Kg)>.01||!Basis.GetLocation().Equals(Pivot,.02)) return false;
        for(V Axis:{V::ForwardVector,V::RightVector,Up}) {
            V Expected=V::ZeroVector;
            for(const auto* Part:{&Sill,&Jamb}) {
                const V D=Part->MassCenter()-Pivot;
                Expected+=Part->Moment(Axis)+(D^(Axis^D))*Part->Kilograms();
            }
            const V Actual=Basis.TransformVectorNoScale(Principal*Basis.InverseTransformVectorNoScale(Axis));
            if(Actual.ContainsNaN()||(Actual-Expected).Size()>.001*Expected.Size()) return false;
        }
        if(Reverse) {
            // Search starts at the same exposed footing in both insertion
            // orders. Also rebuild with the sill as the pivot so the hit
            // frees a leaf instead of freeing the root.
            Room->Remove(Body);
            FPart PivotCell=Low;
            PivotCell.Kind=Mid.Kind=High.Kind=FPart::Loose;
            FBrickJoint Lower;
            Lower.Seat=FTransform(PivotCell.Angle,PivotCell.Center);
            Lower.Links.Add({Mid,FVector2D(-72.,88.),{{0,0.f}}});
            Lower.Links.Add({High,FVector2D(-72.,184.),{{1,0.f}}});
            Body=Cast<Skin>(Room->Add(PivotCell,V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&Lower));
            if(!Body) return false;
            Room->Anchor=Body;
            Room->Strand.Stuck=true;
            Room->Hook=Body->GetComponentTransform().InverseTransformPosition(Bearing);
            Room->Strand.ContactNormal=V::ForwardVector;
        }
        const auto UpperHit=CastAt(High.Center);
        if(UpperHit.GetComponent()!=Body||!UpperHit.IsValidBlockingHit()||
           (UpperHit.ElementIndex==Room->BrickJoints.FindChecked(Body).Shape[0])==Reverse) return false;
        // Only the upper bed is close to failure. A small normal strike
        // there must leave the other bed, its accumulated wear and the
        // hook on the struck face intact. The parent is already moving.
        auto* Tree=Room->BrickJoints.Find(Body);
        if(!Tree||Tree->Links.Num()!=2) return false;
        const auto& RootCell=Room->Parts.FindChecked(Body);
        int Weak=0;
        for(auto& Link:Tree->Links) {
            if(Link.Beds.Num()!=1) return false;
            const auto& Parent=Tree->Cell(RootCell,Link.Beds[0].Parent);
            const bool OnTip=Link.Other.Center.Equals(High.Center,.01)||Parent.Center.Equals(High.Center,.01);
            Link.Beds[0].Wear=OnTip?.999f:.25f;
            Weak+=int(OnTip);
        }
        if(Weak!=1) return false;
        const V Descent(42.,-18.,-235.),Turn(.12,-.17,.23);
        Body->SetPhysicsLinearVelocity(Descent);
        Body->SetPhysicsAngularVelocityInRadians(Turn);
        const V Into=-UpperHit.ImpactNormal;
        const double Hand=100.,Speed=180.;
        const V Impulse=Into*(Speed/(1./Hand+1./PointMass(Body->BodyInstance,UpperHit.ImpactPoint,Into)));
        V Remainder=Descent*Body->GetMass()+Impulse;
        V Torque=BrickSpinMomentum(Body)+((UpperHit.ImpactPoint-Body->GetCenterOfMass())^Impulse);
        const V Centre=Body->GetCenterOfMass();
        Room->Impact(UpperHit,Into*Speed,float(.00005*Hand*Speed*Speed/38000.),Hand);
        auto* BaseBody=CastAt(Low.Center).GetComponent();
        auto* EndBody=CastAt(High.Center).GetComponent();
        const auto* Kept=Room->BrickJoints.Find(BaseBody);
        UE_LOG(LogTemp,Display,TEXT("Clay third strike reversed %d shape %d impulse %.3f parts %d remaining %d"),
            int(Reverse),int(UpperHit.ElementIndex),Impulse.Size(),Room->Parts.Num(),Room->BrickJoints.Num());
        if(!BaseBody||!EndBody||BaseBody==EndBody||BaseBody!=CastAt(Mid.Center).GetComponent()||
           !Kept||Kept->Links.Num()!=1||Kept->Links[0].Beds[0].Wear!=.25f||Room->BrickJoints.Num()!=1||
           Room->Parts.Num()!=2||Room->Parts.Contains(Body)||Room->Anchor!=EndBody||!Room->Strand.Stuck||
           !EndBody->GetComponentTransform().TransformPosition(Room->Hook).Equals(Bearing,.01)||
           FMath::Abs(BaseBody->GetMass()-Low.Kilograms()-Mid.Kilograms())>.01||
           FMath::Abs(EndBody->GetMass()-High.Kilograms())>.01||
           !EndBody->GetCenterOfMass().Equals(High.MassCenter(),.002)||
           !BrickSpinMomentum(EndBody).Equals(High.Moment(EndBody->GetPhysicsAngularVelocityInRadians()),1.)) return false;
        for(auto* Child:{BaseBody,EndBody}) {
            const V P=Child->GetPhysicsLinearVelocity()*Child->GetMass();
            Remainder-=P;
            Torque-=BrickSpinMomentum(Child)+
                ((Child->GetCenterOfMass()-Centre)^P);
        }
        UE_LOG(LogTemp,Display,TEXT("Clay third opened reversed %d bodies %d hooks %d wear %.3f residual %.5f angular %.3f"),
            int(Reverse),Room->Parts.Num(),int(Room->Anchor==EndBody),Kept->Links[0].Beds[0].Wear,Remainder.Size(),Torque.Size());
        return Remainder.Size()<.12&&Torque.Size()<25.;
    };
    // Four 20 cm squares share four beds. A corner cannot leave by
    // opening just one. A fifth square at the side has only one bed.
    auto CheckCycle=[&](bool Reverse,bool Leaf,bool Open) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        auto& Shop=Room->Sites.AddDefaulted_GetRef();
        Shop.Center=At(0.,-40.);
        Shop.Open=true;
        const int Count=Leaf?5:4,Target=Leaf?4:(Reverse?1:2);
        const V Centres[]={At(-10.,-10.),At(10.,-10.),At(-10.,10.),At(10.,10.),At(30.,10.)};
        FPart Tile=Sill;
        Tile.Kind=FPart::Wall;
        Tile.Site=0;
        Tile.Outline={{0,0},{1,0},{1,1},{0,1}};
        Tile.Size=V(24.,20.,20.);
        FPart Base=Tile;
        Base.Center=At(0.,-30.);
        Base.Size.Y=40.;
        auto* Footing=Room->Add(Base);
        for(int j=0;j<Count;++j) {
            const int i=Reverse?Count-1-j:j;
            Tile.Center=Centres[i];
            Tile.UV=FLinearColor(.25f,.5f,(i==4?2:i%2)*.25f,i<2?.5f:0.f);
            Room->Add(Tile);
        }
        Room->CheckWallSupport(Base);
        if(Room->Parts.Num()!=Count+1) return false;
        for(const auto& Entry:Room->Parts) if(Entry.Key->IsSimulatingPhysics()) return false;
        Room->Remove(Footing);
        Room->CheckWallSupport(Base);
        const V RayAxis=Reverse?-Normal:Normal;
        auto Ray=[&](int i) {return Room->Trace(Centres[i]+RayAxis*64.,Centres[i]-RayAxis*64.,2.);};
        // Identify the physical neighbours from their face centres, not
        // from insertion order, cooked slots or the chosen root.
        auto CheckBeds=[&](UPrimitiveComponent* Joined,int Missing,bool Before) {
            auto* Joint=Room->BrickJoints.Find(Joined);
            const int N=Count-int(Missing!=INDEX_NONE);
            if(!Joint||Joint->Shape.Num()!=N||Joint->Links.Num()!=N-1||!Joined->IsSimulatingPhysics()||
               FMath::Abs(Joined->GetMass()-N*15.36)>.01) return false;
            const auto& First=Room->Parts.FindChecked(Joined);
            int Physical[5]={};
            uint32 Expected=0,Seen=0;
            for(int i=0;i<Count;++i) if(i!=Missing) {
                const auto Hit=Ray(i);
                const int Slot=Joint->Shape.IndexOfByKey(int(Hit.ElementIndex));
                if(!Hit.IsValidBlockingHit()||Hit.GetComponent()!=Joined||Slot==INDEX_NONE||
                   !Joint->Cell(First,Slot).Center.Equals(Centres[i],.01)) return false;
                Physical[Slot]=i;
                for(int j=0;j<i;++j) if(j!=Missing&&V::Dist(Centres[i],Centres[j])<20.01)
                    Expected|=1u<<(5*j+i);
            }
            for(int i=1;i<N;++i) for(auto& Bed:Joint->Links[i-1].Beds) {
                if(Bed.Parent<0||Bed.Parent>=i) return false;
                const int A=Physical[i],B=Physical[Bed.Parent];
                const int Key=5*FMath::Min(A,B)+FMath::Max(A,B);
                const uint32 Bit=1u<<Key;
                if((Seen&Bit)||!(Expected&Bit)) return false;
                Seen|=Bit;
                if(Leaf&&A!=4&&B!=4) {
                    const float Prior=float(Key+1)/64.f;
                    if(Before) Bed.Wear=Prior;
                    else if(Bed.Wear!=Prior) return false;
                }
            }
            return Seen==Expected;
        };
        const auto Hit=Ray(Target);
        auto* Body=Hit.GetComponent();
        UE_LOG(LogTemp,Display,TEXT("Clay cycle reverse %d leaf %d open %d released %d groups %d"),
            int(Reverse),int(Leaf),int(Open),Room->Parts.Num(),Room->BrickJoints.Num());
        if(!Body||Room->Parts.Num()!=1||Room->BrickJoints.Num()!=1||!CheckBeds(Body,INDEX_NONE,true)) return false;
        const V Bearing=Centres[0]+Normal*12.;
        Room->Anchor=Body;
        Room->Strand.Stuck=true;
        Room->Hook=Body->GetComponentTransform().InverseTransformPosition(Bearing);
        Room->Strand.ContactNormal=V::ForwardVector;
        Body->SetPhysicsLinearVelocity(V(42.,-18.,-235.));
        Body->SetPhysicsAngularVelocityInRadians(V(.12,-.17,.23));
        // Independent box inertias about the axis perpendicular to the
        // normal and the in-plane lever. The added square shifts the
        // centre 1/5 of the way along its 30 by 10 cm arm.
        const V Hub=Body->GetCenterOfMass();
        const double Mass=15.36,SquareI=4.*Mass*(24.*24.+40.*40.)/12.;
        const double LeafI=SquareI+Mass*(24.*24.+20.*20.)/12.+.8*Mass*1000.;
        const double Inverse=1./(Count*Mass)+(Leaf?640./LeafI:200./SquareI);
        const double Cost=20.*24.*7.5*Tune.BrickBonds*Tune.BrickBend;
        const double Speed=(Open&&!Leaf?420.:375.)*FMath::Sqrt(Cost/82.8);
        const double Hand=200.,Push=Speed/(1./Hand+Inverse);
        const double Work=.00005*Push*Speed,Demand=.00005*Push*Push*(1./Mass-Inverse);
        const double Due=Leaf?Cost:2.*Cost;
        if(!Hub.Equals(Leaf?At(6.,2.):Root,.01)||!Hit.ImpactPoint.Equals(Centres[Target]+RayAxis*12.,.01)||
           Demand<=Cost||Demand>=Work||(Demand>Due)!=Open||Work<=Due||Work-Due>=Cost) return false;
        // Use the measured contact for the tight momentum ledger.
        const double Delivered=Speed/(1./Hand+1./PointMass(Body->BodyInstance,Hit.ImpactPoint,-RayAxis));
        if(FMath::Abs(Delivered-Push)>.001*Push) return false;
        const V Impulse=-RayAxis*Delivered;
        V Linear=Body->GetPhysicsLinearVelocity()*Body->GetMass()+Impulse;
        V Angular=BrickSpinMomentum(Body)+((Hit.ImpactPoint-Hub)^Impulse);
        Room->Impact(Hit,-RayAxis*Speed,float(.00005*Hand*Speed*Speed/38000.),Hand);
        auto* Rest=Ray(0).GetComponent();
        auto* Tip=Ray(Target).GetComponent();
        UE_LOG(LogTemp,Display,TEXT("Clay cycle demand %.3f due %.3f available %.3f bodies %d groups %d"),
            Demand,Due,Work,Room->Parts.Num(),Room->BrickJoints.Num());
        if(!Rest||!Tip||Room->Parts.Num()!=1+int(Open)||Room->BrickJoints.Num()!=1||
           Room->Parts.Contains(Body)==Open||(Rest!=Tip)!=Open||!CheckBeds(Rest,Open?Target:INDEX_NONE,false)||
           Room->Anchor!=Rest||!Room->Strand.Stuck||!Rest->GetComponentTransform().TransformPosition(Room->Hook).Equals(Bearing,.01)||
           (Open&&(!Tip->IsSimulatingPhysics()||FMath::Abs(Tip->GetMass()-Mass)>.01))) return false;
        for(const auto& Entry:Room->Parts) {
            auto* Child=Entry.Key;
            auto& Rigid=Child->BodyInstance.GetPhysicsActor()->GetGameThreadAPI();
            const auto Basis=Child->BodyInstance.GetMassSpaceToWorldSpace();
            const V P=(Child->GetPhysicsLinearVelocity()+V(Rigid.LinearImpulseVelocity()))*Child->GetMass();
            const V Pending=Basis.InverseTransformVectorNoScale(V(Rigid.AngularImpulseVelocity()));
            Linear-=P;
            Angular-=BrickSpinMomentum(Child)+Basis.TransformVectorNoScale(Child->BodyInstance.GetBodyInertiaTensor()*Pending)+
                ((Child->GetCenterOfMass()-Hub)^P);
        }
        UE_LOG(LogTemp,Display,TEXT("Clay cycle residual %.5f angular %.3f"),Linear.Size(),Angular.Size());
        return Linear.Size()<.12&&Angular.Size()<25.;
    };
    bool Valid=true;
    Valid&=CheckRowKick(1,false,380.581);
    Valid&=CheckRowKick(4,true,0.);
    Valid&=CheckRowKick(2,true,380.581);
    for(bool Pair:{false,true}) Valid&=CheckRowKick(4,Pair,380.581);
    for(int Sign:{-1,1}) Valid&=CheckPitch(Sign);
    for(bool Reverse:{false,true}) {
        Valid&=CheckCycle(Reverse,false,false);
        Valid&=CheckCycle(Reverse,false,true);
        Valid&=CheckCycle(Reverse,true,true);
    }
    for(bool Reverse:{false,true}) Valid&=CheckThree(Reverse);
    // Four equal cells struck end-on. No torque. The two far cells
    // receive exactly half the kinetic work of the rigid impulse.
    auto CheckRun=[&](bool Reverse,bool Through) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        ON_SCOPE_EXIT {for(auto* Pool:Room->ChipPools) if(Pool) Pool->DestroyComponent();};
        FPart Tile=Sill;
        Tile.Outline={{0,0},{1,0},{1,1},{0,1}};
        Tile.Size=V(24.,20.,8.);
        Tile.Center=At(-30.,0.);
        FBrickJoint Bed;
        Bed.Seat=FTransform(Tile.Angle,Tile.Center);
        for(int i=1;i<4;++i) {
            FPart Next=Tile;
            Next.Center=At(-30.+20.*i,0.);
            Bed.Links.Add({Next,FVector2D(20.*i,0.),{{i-1,0.f}}});
        }
        auto* Beam=Room->Add(Tile,V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&Bed);
        if(!Beam) return false;
        const double Sign=Reverse?-1.:1.;
        const V Along=(Up^Normal)*Sign;
        const auto Hit=Room->Trace(Root-Along*75.,Root,1.);
        if(!Hit.IsValidBlockingHit()||Hit.GetComponent()!=Beam||!Hit.ImpactPoint.Equals(Root-Along*40.,.01)) return false;
        const double Kg=4.*6.144,Hand=200.;
        const double Due=8.*24.*7.5*Tune.BrickBonds*Tune.BrickBend;
        const double RigidJ=Due*(Through?2.06:1.94);
        const double Push=FMath::Sqrt(20000.*Kg*RigidJ),Speed=Push*(1./Kg+1./Hand);
        const double Work=.00005*Push*Speed;
        if(FMath::Abs(Beam->GetMass()-Kg)>.001||Work<2.*Due||Work>=3.*Due) return false;
        Room->Impact(Hit,Along*Speed,float(.00005*Hand*Speed*Speed/38000.),Hand);
        UPrimitiveComponent* Segment[4];
        for(int i=0;i<4;++i) {
            const V P=At(Sign*(-30.+20.*i),0.);
            Segment[i]=Room->Trace(P+Normal*64.,P-Normal*64.,1.).GetComponent();
            if(!Segment[i]||!Room->Parts.Contains(Segment[i])) return false;
        }
        V Linear=Along*Push,Angular=V::ZeroVector;
        double After=0.,OutJ=0.;
        for(const auto& [Body,Piece]:Room->Parts) {
            const V Drift=Body->GetPhysicsLinearVelocity(),Spin=Body->GetPhysicsAngularVelocityInRadians();
            const V L=BrickSpinMomentum(Body),P=Drift*Body->GetMass();
            Linear-=P;
            Angular-=L+((Body->GetCenterOfMass()-Root)^P);
            After+=Body->GetMass();
            OutJ+=.00005*((Drift|P)+(Spin|L));
        }
        const int Paid=1+int(Through);
        UE_LOG(LogTemp,Display,TEXT("Clay run reverse %d through %d tail %.4f due %.4f available %.4f bodies %d kg %.4f out %.4f residual %.4f angular %.4f"),
            int(Reverse),int(Through),.5*RigidJ,Due,Work,Room->Parts.Num(),After,OutJ,Linear.Size(),Angular.Size());
        // A paid opening supplies grit from its own moving lips.
        // Count only flakes resting flush on that exact 8 cm cut.
        int Emitted[3]={};
        double Lag=0.;
        for(const auto& Chip:Room->Chips) {
            const V P=Chip.P-Root;
            if(FMath::Abs(FMath::Abs(P|Normal)-12.-Chip.Depth(Normal))>.001||FMath::Abs(P.Z)>4.001) continue;
            for(int i=0;i<3;++i) if(FMath::Abs((P|Along)-20.*(i-1))<.001) {
                ++Emitted[i];
                const V A=Segment[i]->GetPhysicsLinearVelocityAtPoint(Chip.P);
                const V B=Segment[i+1]->GetPhysicsLinearVelocityAtPoint(Chip.P);
                // Both jaws have zero spin in this end-on case. The
                // outward scatter and the run along the bed cannot
                // supply any of the motion along the loaded beam.
                Lag=FMath::Max(Lag,FMath::Abs((Chip.Velocity-.5*(A+B))|Along));
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Clay grit reverse %d through %d source %d %d %d total %d slip %.5f"),
            int(Reverse),int(Through),Emitted[0],Emitted[1],Emitted[2],Room->Chips.Num(),Lag);
        if(Lag>.01) return false;
        if(Room->Chips.Num()!=21||Emitted[0]!=3||Emitted[1]!=(Through?3:0)||Emitted[2]) return false;
        return Room->Parts.Num()==1+Paid&&Room->BrickJoints.Num()==1&&
            Segment[0]!=Segment[1]&&(Segment[1]!=Segment[2])==Through&&Segment[2]==Segment[3]&&
            FMath::Abs(After-Kg)<.001&&Linear.Size()<.12&&Angular.Size()<25.&&
            OutJ<=RigidJ+Work-Paid*Due+.01;
    };
    for(bool Reverse:{false,true}) for(bool Through:{false,true}) Valid&=CheckRun(Reverse,Through);
    // Two 8 cm beds on the same stem, separated by an 8 cm slot.
    // The total arm mass is fixed. With no twist, each arm carries
    // precisely its own mass fraction of the rigid impulse energy.
    auto CheckFork=[&](bool Reverse,bool Equal,double Multiple) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        const double Sign=Reverse?-1.:1.;
        const V Along=(Up^Normal)*Sign;
        const double Long=Equal?72.:120.,Short=Equal?72.:24.;
        auto Brick=[&](double Y,double Z,double Width,double Height) {
            FPart Tile=Sill;
            Tile.Size=V(24.,Width,Height);
            Tile.Outline={{0,0},{1,0},{1,1},{0,1}};
            Tile.Center=At(Sign*Y,Sign*Z);
            return Tile;
        };
        const FPart Cell[]={Brick(-18.,0.,12.,24.),Brick(0.,0.,24.,24.),
            Brick(12.+Long*.5,8.,Long,8.),Brick(12.+Short*.5,-8.,Short,8.)};
        // Reverse the binding as well as the geometry. The two leaves
        // then precede their common stem and have no bed between them.
        const auto& First=Cell[Reverse?3:0];
        FBrickJoint Bed;
        Bed.Seat=FTransform(First.Angle,First.Center);
        for(int i=1;i<4;++i) {
            const int Id=Reverse?3-i:i;
            const V D=First.Angle.UnrotateVector(Cell[Id].Center-First.Center);
            auto& Link=Bed.Links.AddDefaulted_GetRef();
            Link.Other=Cell[Id];
            Link.Offset=FVector2D(D.Y,D.Z);
            for(int j=0;j<i;++j) {
                const int Prior=Reverse?3-j:j;
                if(Id==1||Prior==1) Link.Beds.Add({j,(Id==0||Prior==0)?.92f:0.f});
            }
        }
        auto* Beam=Room->Add(First,V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&Bed);
        if(!Beam) return false;
        constexpr double Kg=2016.*24.*.0016,Hand=400.;
        const V CentreLine=At(0.,Sign*8.*8.*(Long-Short)/2016.);
        const auto Hit=Room->Trace(CentreLine-Along*64.,CentreLine,1.);
        if(!Hit.IsValidBlockingHit()||Hit.GetComponent()!=Beam||!Hit.ImpactPoint.Equals(CentreLine-Along*24.,.01)||
           FMath::Abs(Beam->GetMass()-Kg)>.001||((Beam->GetCenterOfMass()-CentreLine)^Along).Size()>.002) return false;
        const double Due=8.*24.*7.5*Tune.BrickBonds*Tune.BrickBend;
        const double RigidJ=Multiple*Due,Upper=RigidJ*8.*Long/2016.,Lower=RigidJ*8.*Short/2016.;
        const double Push=FMath::Sqrt(20000.*Kg*RigidJ),Speed=Push*(1./Kg+1./Hand);
        const double Work=.00005*Push*Speed;
        // A 288 cm2 tip is below a bonded pair. Even the whole incident
        // budget cannot crush it. Its 92% worn first bed costs .24 D.
        if(Cell[0].HasBondedPair()||Work>=288.*24.*Tune.BrickBonds*Tune.BrickBend||
           Work<2.24*Due||Upper<=Due||(Lower>Due)!=Equal) return false;
        Room->Impact(Hit,Along*Speed,float(.00005*Hand*Speed*Speed/38000.),Hand);
        UPrimitiveComponent* Segment[4];
        for(int i=0;i<4;++i) {
            const V P=Cell[i].Center;
            Segment[i]=Room->Trace(P+Normal*64.,P-Normal*64.,1.).GetComponent();
            if(!Segment[i]||!Room->Parts.Contains(Segment[i])) return false;
        }
        V Linear=Along*Push,Angular=V::ZeroVector;
        double After=0.,OutJ=0.;
        for(const auto& [Body,Piece]:Room->Parts) {
            const V Drift=Body->GetPhysicsLinearVelocity(),Spin=Body->GetPhysicsAngularVelocityInRadians();
            const V L=BrickSpinMomentum(Body),P=Drift*Body->GetMass();
            Linear-=P;
            Angular-=L+((Body->GetCenterOfMass()-CentreLine)^P);
            After+=Body->GetMass();
            OutJ+=.00005*((Drift|P)+(Spin|L));
        }
        UE_LOG(LogTemp,Display,TEXT("Clay fork reverse %d equal %d rigid %.4f arms %.4f %.4f due %.4f open %d %d bodies %d kg %.4f out %.4f residual %.4f angular %.4f"),
            int(Reverse),int(Equal),RigidJ,Upper,Lower,Due,int(Segment[2]!=Segment[1]),int(Segment[3]!=Segment[1]),
            Room->Parts.Num(),After,OutJ,Linear.Size(),Angular.Size());
        return Room->Parts.Num()==3+int(Equal)&&Room->BrickJoints.Num()==int(!Equal)&&
            Segment[0]!=Segment[1]&&Segment[0]!=Segment[2]&&Segment[0]!=Segment[3]&&
            Segment[2]!=Segment[1]&&Segment[2]!=Segment[3]&&(Segment[3]!=Segment[1])==Equal&&
            FMath::Abs(After-Kg)<.001&&Linear.Size()<.12&&Angular.Size()<25.&&
            OutJ<=RigidJ+Work-(1.24+int(Equal))*Due+.01;
    };
    for(bool Reverse:{false,true}) {
        Valid&=CheckFork(Reverse,true,4.);
        Valid&=CheckFork(Reverse,false,4.);
        Valid&=CheckFork(Reverse,false,3.);
    }
    // A six-cell pier cap spans two identical feet, one at each edge.
    // The surviving toe is at 40 cm. Its lever shrinks to 10 cm with
    // a broader seat. Mirror the cut as well as the storage order.
    auto CheckToe=[&](int Side,double Width,float Resistance,float Gravity,bool Falls) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Tune.Gravity=Gravity;
        Room->Tune.BedTension=.15f;
        Room->Tune.BrickBend=Resistance;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        auto& Shop=Room->Sites.AddDefaulted_GetRef();
        Shop.Center=At(0.,-220.);
        Shop.Open=true;
        FPart Pier=Sill;
        Pier.Outline={{0,0},{1,0},{1,1},{0,1}};
        Pier.Size=V(24.,Width,220.);
        Pier.Kind=FPart::Wall;
        Pier.Site=0;
        Pier.Center=At(Side*(100.-.5*Width),-110.);
        auto* Foot=Room->Add(Pier);
        FPart Cut=Pier;
        Cut.Center=At(-Side*(100.-.5*Width),-110.);
        auto* Removed=Room->Add(Cut);
        FPart Head=Pier;
        Head.Size=V(24.,100.,140.);
        for(int i=0;i<6;++i) {
            Head.Center=At(Side*(i%2?-50.:50.),70.+140.*(i/2));
            if(!Room->Add(Head)) return false;
        }
        auto Falling=[&]() {
            int Number=0;
            for(const auto& [Body,Piece]:Room->Parts) if(Body->IsSimulatingPhysics()) ++Number;
            return Number;
        };
        Room->CheckWallSupport(Head);
        if(!Foot||!Removed||Room->Parts.Num()!=8||Falling()) return false;
        Room->Remove(Removed);
        Room->CheckWallSupport(Cut);
        double Kg=0.;
        int Cells=0,Beds=0;
        bool Still=true;
        for(const auto& [Body,Joint]:Room->BrickJoints) {
            Kg+=Body->GetMass();
            Cells+=1+Joint.Links.Num();
            for(const auto& Link:Joint.Links) Beds+=Link.Beds.Num();
            Still&=Body->GetPhysicsLinearVelocity().IsNearlyZero(.01)&&
                Body->GetPhysicsAngularVelocityInRadians().IsNearlyZero(.0001);
        }
        UE_LOG(LogTemp,Display,TEXT("Clay toe %d width %.1f resistance %.2f gravity %.1f bodies %d moving %d cells %d joints %d kg %.3f still %d"),
            Side,Width,Resistance,Gravity,Room->Parts.Num(),Falling(),Cells,Beds,Kg,int(Still));
        if(!Room->Parts.Contains(Foot)||Foot->IsSimulatingPhysics()||!Still) return false;
        return Falls?Room->Parts.Num()==2&&Falling()==1&&Cells==6&&Beds==7&&FMath::Abs(Kg-6.*Head.Kilograms())<.01:
            Room->Parts.Num()==7&&Falling()==0&&Cells==0;
    };
    for(int Side:{-1,1}) {
        Valid&=CheckToe(Side,60.,1.f,980.f,true);
        Valid&=CheckToe(Side,90.,1.f,980.f,false);
        Valid&=CheckToe(Side,60.,3.f,980.f,false);
        Valid&=CheckToe(Side,60.,1.f,240.f,false);
    }
    // The full 160 cm bed carries the head. Undercutting its plinth
    // leaves a shorter joint at the pavement. The adjacent pier only
    // helps if it reaches above the missing triangle to the head.
    auto CheckPierSeat=[&](int Side,double Width,bool Tall) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Tune.Gravity=980.f;
        Room->Tune.BedTension=.15f;
        Room->Tune.BrickBend=1.f;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        auto& Shop=Room->Sites.AddDefaulted_GetRef();
        Shop.Center=Root-Normal*868.;
        Shop.Open=true;
        auto Cell=[&](double A,double B,double Low,double High) {
            FPart P=Sill;
            P.Kind=FPart::Wall;
            P.Site=0;
            P.Center=At(Side*.5*(A+B),.5*(Low+High));
            P.Size=V(24.,B-A,High-Low);
            P.UV=FLinearColor((B-A)/1736.,(High-Low)/410.,.5+(Side>0?A:-B)/1736.,1.-High/410.);
            P.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
            return P;
        };
        FPart Pier=Cell(0.,160.,0.,97.5);
        if(Side>0) Pier.Outline[1].X=Width/160.;
        else Pier.Outline[0].X=1.-Width/160.;
        FPart Cut=Cell(Width,160.,0.,97.5);
        Cut.Outline.RemoveAt(Side>0?3:2);
        const FPart Head=Cell(0.,160.,97.5,410.);
        const FPart Next=Cell(160.,208.,0.,Tall?410.:97.5);
        V Point=Root;
        if(FPart::SharedCut(Pier,Cut,0.,Point)<97.5||FPart::SharedCut(Pier,Next,0.,Point)>0.||
           FMath::Abs(FPart::SharedCut(Pier,Head,0.,Point)-160.)>.001||
           FMath::Abs(FPart::SharedCut(Next,Head,0.,Point)-(Tall?312.5:0.))>.001) return false;
        // The pier by itself stays seated in both cases. Evaluate the
        // loaded moment about the outside toe in N m.
        const double X=Side*FacingCourse.UnrotateVector(Pier.MassCenter()-Root).Y;
        const double Kg=Pier.Kilograms()+Head.Kilograms();
        const double Own=Pier.Kilograms()*(X-Width)*.098;
        const double Turn=Own+Head.Kilograms()*(80.-Width)*.098;
        const double Limit=.5*24.*Width*Width*.15;
        if(Own>=Limit||(Turn>Limit)!=(Width==48.)) return false;
        auto* Removed=Room->Add(Cut);
        auto* Peer=Room->Add(Next);
        if(!Removed||!Peer||!Room->Add(Pier)||!Room->Add(Head)) return false;
        Room->CheckWallSupport(Head);
        if(Room->Parts.Num()!=4) return false;
        for(const auto& [Body,Piece]:Room->Parts) if(Body->IsSimulatingPhysics()) return false;
        Room->Remove(Removed);
        Room->CheckWallSupport(Cut);
        if(!Room->Parts.Contains(Peer)||Peer->IsSimulatingPhysics()) return false;
        double Falling=0.;
        for(const auto& [Body,Piece]:Room->Parts) if(Body->IsSimulatingPhysics()) Falling+=Body->GetMass();
        UE_LOG(LogTemp,Display,TEXT("Clay pavement %d toe %.1f tall %d turn %.2f limit %.2f Nm moving %.3f of %.3f kg"),
            Side,Width,int(Tall),Turn,Limit,Falling,Kg);
        if(Tall||Turn<=Limit) return Room->Parts.Num()==3&&Falling==0.&&Room->BrickJoints.IsEmpty();
        return Room->Parts.Num()==2&&Room->BrickJoints.Num()==1&&FMath::Abs(Falling-Kg)<.01;
    };
    for(int Side:{-1,1}) {
        Valid&=CheckPierSeat(Side,48.,false);
        Valid&=CheckPierSeat(Side,60.,false);
        Valid&=CheckPierSeat(Side,48.,true);
    }
    auto PierRoom=[&]() {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Tune.Gravity=980.f;
        Room->Tune.BedTension=.15f;
        Room->Tune.BrickBend=1.f;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        auto& Shop=Room->Sites.AddDefaulted_GetRef();
        Shop.Center=Root-Normal*868.;
        Shop.Open=true;
        return Room;
    };
    auto PierCell=[&](int Side,TArray<FVector2D> Rim) {
        const FBox2D Bounds(Rim);
        FPart P=Sill;
        P.Kind=FPart::Wall;
        P.Site=0;
        P.Center=At(Side*Bounds.GetCenter().X,Bounds.GetCenter().Y);
        P.Size=V(24.,Bounds.GetSize().X,Bounds.GetSize().Y);
        P.UV=FLinearColor(P.Size.Y/1736.,P.Size.Z/410.,
            .5+(Side>0?Bounds.Min.X:-Bounds.Max.X)/1736.,1.-Bounds.Max.Y/410.);
        P.Outline.Reset();
        for(int j=0;j<Rim.Num();++j) {
            FVector2D Q=(Rim[Side>0?j:Rim.Num()-1-j]-Bounds.Min)/Bounds.GetSize();
            if(Side<0) Q.X=1.-Q.X;
            P.Outline.Add(Q);
        }
        return P;
    };
    auto PiersStanding=[](const FStreet& Yard,int Count) {
        if(Yard.Parts.Num()!=Count||!Yard.BrickJoints.IsEmpty()) return false;
        for(const auto& [Body,Piece]:Yard.Parts) if(Body->IsSimulatingPhysics()) return false;
        return true;
    };
    // Two undercut returns balance about the centre even as each
    // turns away from the other. The only tie starts at pavement level.
    auto CheckTwinPier=[&](int FirstSide,double NearFoot,double FarFoot,double Neck,double Run,int Falling) {
        auto Room=PierRoom();
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        FPart Pier[2],Head[2],Cut[2];
        UPrimitiveComponent* Removed[2]{};
        UPrimitiveComponent* Plinth[2]{},*Crown[2]{};
        double Kg[2]{},Turn[2]{};
        V Point=Root;
        for(int i=0;i<2;++i) {
            const int Side=i?-FirstSide:FirstSide;
            const double Width=i?FarFoot:NearFoot;
            Pier[i]=PierCell(Side,{{0.,0.},{Width,0.},{160.,97.5},{32.,97.5},{i?-Run:Run,Neck}});
            Head[i]=PierCell(Side,{{32.,97.5},{160.,97.5},{160.,410.},{32.,410.}});
            Cut[i]=PierCell(Side,{{Width,0.},{160.,0.},{160.,97.5}});
            if(FMath::Abs(FPart::SharedCut(Pier[i],Head[i],0.,Point)-128.)>.001||
               FPart::SharedCut(Pier[i],Cut[i],0.,Point)<97.5) return false;
            for(const auto* Part:{&Pier[i],&Head[i]}) {
                Kg[i]+=Part->Kilograms();
                const double Arm=Side*FacingCourse.UnrotateVector(Part->MassCenter()-Root).Y-Width;
                Turn[i]+=Arm*Part->Kilograms()*Room->Tune.Gravity*.0001;
            }
            Removed[i]=Room->Add(Cut[i]);
            Plinth[i]=Room->Add(Pier[i]);
            Crown[i]=Room->Add(Head[i]);
            if(!Removed[i]||!Plinth[i]||!Crown[i]) return false;
        }
        TPair<V,V> Edge;
        const double Span=FPart::SharedCut(Pier[0],Pier[1],0.,Point,&Edge);
        const V Top=At(FirstSide*Run,Neck);
        if(!((Edge.Key.Equals(Root,.001)&&Edge.Value.Equals(Top,.001))||
             (Edge.Value.Equals(Root,.001)&&Edge.Key.Equals(Top,.001)))) return false;
        // The two toe moments are in N m. Solve for the vertical force
        // at the seam's base that equalises their remaining demands.
        // A uniform normal traction gives the couple about that base.
        const double StripFactor=.5*Pier[0].Size.X*Room->Tune.BedTension*Room->Tune.BendScale(Pier[0]);
        const double Toe=StripFactor*NearFoot*NearFoot,Tie=StripFactor*Span*Span;
        const double NearNeed=Turn[0]-Toe,FarNeed=Turn[1]-StripFactor*FarFoot*FarFoot;
        const double Transfer=100.*(NearNeed-FarNeed)/(NearFoot+FarFoot);
        const double Demand=NearNeed-.01*NearFoot*Transfer;
        if((Demand>Tie)!=(Falling>0)||FMath::Abs(Demand-Tie)<1.) return false;
        if(NearFoot==FarFoot&&(FMath::Abs(Span-Neck)>.001||FMath::Abs(Turn[0]-Turn[1])>.001||
           FMath::Abs(Kg[0]-Kg[1])>.001||(Falling?Turn[0]<=Toe+Tie:Turn[0]>=FMath::Max(Toe,Tie)))) return false;
        // Using the seam midpoint as the pivot omits the horizontal
        // shear moment. It gives the wrong verdict on both slopes.
        if(Run!=0.&&(Demand+.005*Run*Transfer>Tie)==(Falling>0)) return false;
        if(Run!=0.&&!Falling&&Demand<=StripFactor*Neck*Span) return false;
        Room->CheckWallSupport(Head[0]);
        if(!PiersStanding(*Room,6)) return false;
        // Remove both wedges before the first graph update. Neither
        // side can rely on a wedge still present across the seam.
        for(auto* Member:Removed) Room->Remove(Member);
        Room->CheckWallSupport(Cut[0]);
        UE_LOG(LogTemp,Display,TEXT("Clay twins side %d foot %.1f neck %.1f turn %.2f toe %.2f tie %.2f Nm bodies %d groups %d far %.1f run %.1f need %.2f transfer %.2f N"),
            FirstSide,NearFoot,Span,Turn[0],Toe,Tie,Room->Parts.Num(),Room->BrickJoints.Num(),FarFoot,Run,Demand,Transfer);
        if(!Falling) return PiersStanding(*Room,4);
        if(Room->Parts.Num()!=4-Falling||Room->BrickJoints.Num()!=Falling) return false;
        int Seen=0;
        for(const auto& [Body,Joint]:Room->BrickJoints) {
            if(!Body->IsSimulatingPhysics()||Joint.Links.Num()!=1||Joint.Shape.Num()!=2) return false;
            const auto& A=Room->Parts.FindChecked(Body);
            const auto& B=Joint.Links[0].Other;
            const int i=FirstSide*FacingCourse.UnrotateVector(A.Center-Root).Y>0.?0:1;
            if(!(A.Center.Equals(Pier[i].Center,.01)&&B.Center.Equals(Head[i].Center,.01))&&
               !(B.Center.Equals(Pier[i].Center,.01)&&A.Center.Equals(Head[i].Center,.01))) return false;
            if(FMath::Abs(Body->GetMass()-Kg[i])>.01) return false;
            Seen|=1<<i;
        }
        for(int i=0;i<2;++i) {
            const bool Falls=(Seen&(1<<i))!=0;
            if(Falls!=((i?FarNeed:NearNeed)>0.)) return false;
            if(!Falls) for(auto* Member:{Plinth[i],Crown[i]})
                if(!Room->Parts.Contains(Member)||Member->IsSimulatingPhysics()) return false;
        }
        return Falling==2?Seen==3:(Seen==1||Seen==2);
    };
    for(int Side:{-1,1}) {
        Valid&=CheckTwinPier(Side,48.,48.,7.5,0.,2);
        Valid&=CheckTwinPier(Side,60.,60.,7.5,0.,0);
        Valid&=CheckTwinPier(Side,48.,48.,90.,0.,0);
        Valid&=CheckTwinPier(Side,48.,60.,7.5,0.,1);
        Valid&=CheckTwinPier(Side,60.,48.,7.5,0.,1);
        Valid&=CheckTwinPier(Side,48.,90.,7.5,0.,0);
        Valid&=CheckTwinPier(Side,48.,60.,28.5,-6.,1);
        Valid&=CheckTwinPier(Side,48.,60.,28.5,9.,0);
    }
    // Cutting the wedge frees its pier and head. The strip between
    // the two piers must now carry its own weight at the surviving end.
    auto CheckPierReturn=[&](int Side,double Width,bool Falls) {
        auto Room=PierRoom();
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        const FPart Pier=PierCell(-Side,{{0.,0.},{48.,0.},{160.,97.5},{32.,97.5},{0.,37.5}});
        const FPart Head=PierCell(-Side,{{32.,97.5},{160.,97.5},{160.,410.},{32.,410.}});
        const FPart Cut=PierCell(-Side,{{48.,0.},{160.,0.},{160.,97.5}});
        const FPart Strip=PierCell(Side,{{0.,30.},{Width,30.},{Width,37.5},{0.,37.5}});
        const FPart Foot=PierCell(Side,{{Width,0.},{Width+30.,0.},{Width+30.,37.5},{Width,37.5}});
        V Point=Root;
        const double Joint=FPart::SharedCut(Strip,Foot,0.,Point);
        if(FMath::Abs(Joint-7.5)>.001||FMath::Abs(FPart::SharedCut(Pier,Strip,0.,Point)-Joint)>.001||
           FPart::SharedCut(Head,Strip,0.,Point)>0.||FPart::SharedCut(Pier,Cut,0.,Point)<97.5) return false;
        // A vertical edge carries no normal weight. The footing can
        // resist the turning moment in both trials, but the joint cannot.
        const double Kg=Strip.Kilograms();
        const double Moment=.0001*Room->Tune.Gravity*Kg*.5*Width;
        const double Factor=.5*Strip.Size.X*Room->Tune.BedTension*Room->Tune.BendScale(Strip);
        const double Limit=Factor*Joint*Joint;
        if((Moment>Limit)!=Falls||Moment>=Factor*30.*30.) return false;
        auto* Wedge=Room->Add(Cut);
        auto* Base=Room->Add(Foot);
        auto* Bar=Room->Add(Strip);
        if(!Wedge||!Base||!Bar||!Room->Add(Pier)||!Room->Add(Head)) return false;
        Room->CheckWallSupport(Head);
        if(!PiersStanding(*Room,5)) return false;
        Room->Remove(Wedge);
        Room->CheckWallSupport(Cut);
        if(Room->Parts.Num()!=3||Room->BrickJoints.Num()!=1||!Room->Parts.Contains(Base)||
           Base->IsSimulatingPhysics()||!Room->Parts.Contains(Bar)) return false;
        for(const auto& [Body,Bed]:Room->BrickJoints)
            if(!Body->IsSimulatingPhysics()||Bed.Links.Num()!=1||Bed.Shape.Num()!=2||
               FMath::Abs(Body->GetMass()-Pier.Kilograms()-Head.Kilograms())>.01) return false;
        UE_LOG(LogTemp,Display,TEXT("Clay return span %.1f side %d demand %.2f limit %.2f Nm free %d"),
            Width,Side,Moment,Limit,int(Bar->IsSimulatingPhysics()));
        return Bar->IsSimulatingPhysics()==Falls&&Room->Parts.FindChecked(Bar).Kind==(Falls?FPart::Loose:FPart::Wall)&&
            (!Falls||FMath::Abs(Bar->GetMass()-Kg)<.01);
    };
    for(int Side:{-1,1}) {
        Valid&=CheckPierReturn(Side,60.,false);
        Valid&=CheckPierReturn(Side,120.,true);
    }
    // A window reveal sits on the rim of a real 23 cm slab. Its
    // bottom is at slab centre, with a 2 cm setback to the inside face.
    // Crash the narrow post between the sill and the two upper cells.
    auto CheckReveal=[&](int Side,bool Post,int BayEdge,double Width=100.,float Pull=.15f,double Rise=0.) {
        auto Room=PierRoom();
        Room->Tune.BedTension=Pull;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        auto& Tower=Room->Sites[0];
        Tower.Center=Root-Normal*858.;
        Tower.Top=TEXT("loft2");
        Tower.Size=V(1760.,1760.,2290.);
        FPart Deck;
        Deck.Site=0;Deck.Kind=FPart::Floor;Deck.Finish=TEXT("cement");
        Deck.Size=V(1668.,1668.,23.);
        Deck.Center=Tower.Center+Up*410.;
        Deck.Angle=FacingCourse;
        auto* Slab=Room->Add(Deck);
        if(!Slab) return false;
        auto Reveal=[&](double A,double B,double Low,double High) {
            FPart Panel=PierCell(Side,{{A,Low},{B,Low},{B,High},{A,High}});
            Panel.Size.X=44.;
            Panel.Center+=Up*410.;
            Panel.Facing=Tower.Top;
            Panel.UV=FLinearColor((B-A)/1670.,(High-Low)/1880.,.5+(Side>0?A:-B)/1670.,1.-High/1880.);
            return Panel;
        };
        const FPart Foot=Reveal(0.,100.,0.,60.),Cut=Reveal(0.,50.,60.,120.);
        const FPart JambTop=Reveal(0.,50.,120.,200.),Head=Reveal(0.,100.,200.,240.);
        auto* Base=Room->Add(Foot);
        auto* Stem=Room->Add(Cut);
        if(!Base||!Stem||!Room->Add(JambTop)||!Room->Add(Head)) return false;
        // A window and an adjoining masonry post touch the same edges.
        FPart Return=Reveal(50.,100.,60.,200.);
        if(!Post) {
            Return.Finish=TEXT("sash");
            Return.Size.X=2.4;
            Return.Center+=Normal*18.8;
        }
        auto* OtherSide=Room->Add(Return);
        if(!OtherSide) return false;
        if(BayEdge) {
            // The neighbouring bay is still a single wall. Its depth
            // and outline match in both trials. Slide the atlas across
            // to put either a pane or a solid jamb beside the head.
            FPart Bay=Reveal(100.,140.,0.,940./3.);
            Bay.Finish=Tower.Top;
            Bay.Facing.Reset();
            Bay.UV=FLinearColor(40.f/1670.f,1.f/6.f,BayEdge==1?.07f:.01f,5.f/6.f);
            const auto Bricks=Bay.WindowFrame();
            V Joint=Head.Center;
            const bool Bearing=Bricks.ContainsByPredicate([&](const FPart& Cell) {
                return FPart::SharedCut(Cell,Head,0.,Joint)>.001;
            });
            if(Bearing!=(BayEdge==2)||!Room->Add(Bay)) return false;
        }
        Room->CheckWallSupport(Cut);
        if(!PiersStanding(*Room,6+int(BayEdge!=0))) return false;
        Room->Remove(Stem);
        Room->CheckWallSupport(Cut);
        UE_LOG(LogTemp,Display,TEXT("Clay reveal side %d post %d frame %d bodies %d groups %d"),
            Side,int(Post),BayEdge,Room->Parts.Num(),Room->BrickJoints.Num());
        if(BayEdge==2) return PiersStanding(*Room,6);
        if(Post) {
            if(!PiersStanding(*Room,5)) return false;
            Room->Remove(Slab);
            // The bitten deck still reaches the wall, then loses the
            // last strip. A rim two centimetres farther in cannot help.
            FPart Lip=Deck;
            Lip.Angle=(Deck.Angle.Quaternion()*Rot(90.,0.,0.).Quaternion()).Rotator();
            Lip.Size=V(23.,1668.,1668.);
            Lip.Outline={{0.,0.},{1.,0.},{1.,.5},{0.,.5}};
            // Bite back the outer edge, leaving only this length of
            // bearing beneath the sill. The mass above it is identical.
            if(Width<100.) {
                const double End=.5+Side*Width/1668.;
                for(auto& Corner:Lip.Outline) if((Corner.X-.5)*Side>0.) Corner.X=End;
            }
            // A narrow strip of the ground return reaches the same
            // length of sill as the damaged slab, 10 cm on either hand.
            UPrimitiveComponent* Toe=nullptr;
            if(Rise!=0.) {
                FPart Tab=PierCell(Side,{{0.,0.},{Width,0.},{Width,410.},{0.,410.}});
                Tab.Center+=Normal*10.;
                V Joint=Foot.Center;
                if(FMath::Abs(FPart::SharedCut(Tab,Foot,0.,Joint)-Width)>.001||
                   FMath::Abs(Joint.Z-Deck.Center.Z)>.001) return false;
                Toe=Room->Add(Tab);
                if(!Toe) return false;
                Lip.Center+=Up*Rise;
            }
            auto* Bearing=Room->Add(Lip);
            Room->CheckWallSupport(Deck);
            if(!Bearing) return false;
            const double Kg=Foot.Kilograms()+Return.Kilograms()+Head.Kilograms()+JambTop.Kilograms();
            double Moment=0.;
            const FPart* Section[]={&Foot,&Return,&Head,&JambTop};
            for(const auto* Part:Section)
                Moment+=Part->Kilograms()*Side*FacingCourse.UnrotateVector(Part->MassCenter()-Root).Y;
            const double Demand=(Moment-Kg*Width)*980.;
            const double Capacity=.5*Width*Width*(44.+(Toe?24.:0.))*10000.*Pull;
            UE_LOG(LogTemp,Display,TEXT("Clay floor toe side %d width %.1f centre %.2f torque %.2f limit %.2f groups %d"),
                Side,Width,Moment/Kg,Demand*.0001,Capacity*.0001,Room->BrickJoints.Num());
            if((Demand>Capacity)!=(Width==10.||Pull==.01f)) return false;
            int Expected=2;
            if(Toe) {
                const double Gap=FMath::Abs(Lip.Center.Z-Deck.Center.Z)-.5*Lip.Size.X;
                UE_LOG(LogTemp,Display,TEXT("Clay sill levels side %d rise %.1f gap %.1f groups %d"),
                    Side,Rise,Gap,Room->BrickJoints.Num());
                if(Gap>0.) {
                    // A distinct tie below the sill's centre still carries
                    // the reveal. Pull it to expose the narrow tab alone.
                    if(!PiersStanding(*Room,6)) return false;
                    Room->Remove(Bearing);
                    Room->CheckWallSupport(Lip);
                } else {
                    Expected=3;
                    if(!Room->Parts.Contains(Bearing)||Bearing->IsSimulatingPhysics()) return false;
                }
                if(!Room->Parts.Contains(Toe)||Toe->IsSimulatingPhysics()) return false;
            } else if(Demand<=Capacity) {
                if(!PiersStanding(*Room,5)) return false;
                Room->Remove(Bearing);
                FPart Short=Lip;
                Short.Center-=Normal*2.;
                if(!Room->Add(Short)) return false;
                Room->CheckWallSupport(Lip);
            }
            if(Room->Parts.Num()!=Expected||Room->BrickJoints.Num()!=1) return false;
            for(const auto& [Body,Bed]:Room->BrickJoints)
                if(Bed.Shape.Num()!=4||!Body->IsSimulatingPhysics()||
                   FMath::Abs(Body->GetMass()-Kg)>.01) return false;
            return true;
        }
        if(!Room->Parts.Contains(Base)||Base->IsSimulatingPhysics()||Room->BrickJoints.Num()!=1) return false;
        for(const auto& [Body,Bed]:Room->BrickJoints) {
            if(!Body->IsSimulatingPhysics()||Bed.Links.Num()!=1||Bed.Shape.Num()!=2||
               FMath::Abs(Body->GetMass()-JambTop.Kilograms()-Head.Kilograms())>.01) return false;
            for(int i=0;i<2;++i) {
                const auto& Cell=Bed.Cell(Room->Parts.FindChecked(Body),i);
                if(Cell.Facing!=Tower.Top||Cell.UV!=(Cell.Center.Z<Head.Center.Z?JambTop:Head).UV) return false;
            }
        }
        // The pane rests on the sill after losing both uprights.
        // Pull the slab. Neither the pane nor its mount can hang there.
        if(!BayEdge) {
            if(!Room->Parts.Contains(OtherSide)||OtherSide->IsSimulatingPhysics()) return false;
            Room->Remove(Slab);
            Room->CheckWallSupport(Deck);
            if(!Room->Parts.Contains(Base)||!Base->IsSimulatingPhysics()||
               !Room->Parts.Contains(OtherSide)) return false;
            UE_LOG(LogTemp,Display,TEXT("Clay reveal side %d sill free 1 sash free %d"),
                Side,int(OtherSide->IsSimulatingPhysics()));
            if(!OtherSide->IsSimulatingPhysics()||Room->Parts.FindChecked(OtherSide).Kind!=FPart::Loose||
               FMath::Abs(OtherSide->GetMass()-Return.Kilograms())>.01) return false;
        }
        return true;
    };
    for(int Side:{-1,1}) {
        for(int BayEdge:{0,1,2}) Valid&=CheckReveal(Side,false,BayEdge);
        for(double Width:{100.,40.,10.}) Valid&=CheckReveal(Side,true,0,Width);
        Valid&=CheckReveal(Side,true,0,40.,.01f);
        for(double Rise:{-1.5,1.5,25.}) Valid&=CheckReveal(Side,true,0,10.,.15f,Rise);
    }
    // A first-storey reveal with no header, glass, neighbour or ceiling tie.
    // The same bite out of the slab leaves two short ties behind the sill.
    auto CheckSillPeel=[&](bool Transom,float Tie=.15f,bool Stone=false) {
        auto Room=PierRoom();
        Room->Tune.StoneBend=1.f;
        Room->Tune.FacadeTie=Tie;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
            for(auto* Pool:Room->ChipPools) if(Pool) Pool->DestroyComponent();
        };
        auto& Tower=Room->Sites[0];
        Tower.Center=Root-Normal*858.; Tower.Top=Stone?TEXT("limestone2"):TEXT("loft2"); Tower.Front=TEXT("market_pane");
        Tower.Size=V(1760.,1760.,2290.);
        // The solid party return has a 24 cm transom above the ground bay.
        FPart Lower;
        Lower.Site=0; Lower.Kind=FPart::Wall; Lower.Finish=TEXT("brick"); Lower.Angle=FacingCourse;
        Lower.Center=Tower.Center+FacingCourse.RotateVector(V(868.,7.25,143.));
        Lower.Size=V(24.,1726.5,286.);
        Lower.UV=FLinearColor(1726.5f/1736.f,286.f/410.f,12.f/1736.f,124.f/410.f);
        if(!Room->Add(Lower)) return false;
        Lower.Center=Tower.Center+FacingCourse.RotateVector(V(868.,12.,348.));
        Lower.Size=V(24.,1736.,124.);
        Lower.UV=FLinearColor(1.f,124.f/410.f,12.f/1736.f,0.f);
        auto* Beam=Transom?Room->Add(Lower):nullptr;
        if(Transom&&!Beam) return false;
        FPart Bay;
        Bay.Site=0; Bay.Kind=FPart::Wall; Bay.Finish=Tower.Top; Bay.Angle=FacingCourse;
        Bay.Size=V(44.,1670./6.,940./3.);
        Bay.Center=At(-.5*Bay.Size.Y,410.+.5*Bay.Size.Z);
        Bay.UV=FLinearColor(1.f/6.f,1.f/6.f,2.f/6.f,5.f/6.f);
        Bay.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
        auto Frame=Bay.WindowFrame();
        if(Frame.Num()!=4) return false;
        double Kg=0.;
        V Centre=V::ZeroVector;
        for(auto& Panel:Frame) {
            if(Panel.Center.Z>Bay.Center.Z+100.) continue;
            Panel.Kind=FPart::Wall;
            if(!Room->Add(Panel)) return false;
            Kg+=Panel.Kilograms();
            Centre+=Panel.MassCenter()*Panel.Kilograms();
        }
        if(Kg<=0.||!PiersStanding(*Room,4+int(Transom))) return false;
        Centre/=Kg;
        const double Margin=.5*Lower.Size.X-FMath::Abs((Centre-Lower.Center)|Normal);
        if(FMath::Abs(Margin-2.)>.001) return false;
        FPart Deck;
        Deck.Site=0; Deck.Kind=FPart::Floor; Deck.Finish=TEXT("cement"); Deck.Angle=FacingCourse;
        Deck.Size=V(1668.,1668.,23.); Deck.Center=Tower.Center+Up*410.;
        FRandomStream Cracks(712);
        const auto Cut=Deck.PunchPlate(Deck.Center+FacingCourse.RotateVector(V(784.,-131.,11.5)),140.,Cracks);
        if(Cut.Num()<3||Cut[0].Kind!=FPart::Loose) return false;
        for(int i=1;i<Cut.Num();++i) if(!Room->Add(Cut[i])) return false;
        // Read the two ends of the missing plug on the original exterior edge.
        double Left=DBL_MAX,Right=DBL_MAX;
        const auto& Plug=Cut[0];
        for(auto Q:Plug.Outline) {
            const V P=Plug.Center+Plug.Angle.RotateVector(V(0.,Q.X-.5,Q.Y-.5)*Plug.Size);
            const V Local=FacingCourse.UnrotateVector(P-Deck.Center);
            if(FMath::Abs(Local.X-834.)>.001) continue;
            Left=FMath::Min(Left,Local.Y+Bay.Size.Y);
            Right=FMath::Min(Right,-Local.Y);
        }
        const double Y=FacingCourse.UnrotateVector(Centre-Deck.Center).Y;
        if(Left<14.||Left>16.||Right<14.||Right>16.||Y<=Left-Bay.Size.Y||Y>=-Right) return false;
        // Grant the entire 23 cm slab edge in tension and unlimited
        // compression at its toe. Only its upper half faces the sill.
        const double Pull=10000.*Tie*Room->Tune.BendScale(Frame[0]);
        const double Limit=.5*Pull*(Left+Right)*FMath::Square(Deck.Size.Z);
        const double Arm=((Centre-Bay.Center)|Normal)+.5*Bay.Size.X;
        const double Demand=Kg*Room->Tune.Gravity*Arm;
        const double Bound=Pull*(Left+Right)*Bay.Size.X*Deck.Size.Z;
        if(Demand<=Limit||(Demand>Bound)!=(Tie<=(Stone?.18f:.26f))) return false;
        Room->CheckWallSupport(Deck);
        double FreeKg=0.;
        for(auto& [Body,Cell]:Room->Parts)
            if(Cell.Facing==Tower.Top&&Body->IsSimulatingPhysics()) FreeKg+=Body->GetMass();
        UE_LOG(LogTemp,Display,TEXT("Sill peel transom %d margin %.3f ties %.3f %.3f torque %.2f strip %.2f bound %.2f Nm free %.3f of %.3f kg"),
            int(Transom),Margin,Left,Right,Demand*.0001,Limit*.0001,Bound*.0001,FreeKg,Kg);
        if(!Transom) return Demand>Bound?FMath::Abs(Kg-FreeKg)<.01:PiersStanding(*Room,Cut.Num()+3);
        if(!PiersStanding(*Room,Cut.Num()+4)) return false;

        // Slab first, then a real blow below the standing sill. Only the
        // damage owner may revisit the surround after this second cut.
        const V Aim=Bay.Center+Up*(Lower.Center.Z-Bay.Center.Z)+Normal*10.;
        const FHitResult Hit=Room->Trace(Aim+Normal*70.,Aim-Normal*70.,0.f,Room->Player.Body);
        if(!Hit.bBlockingHit||Hit.GetComponent()!=Beam||(Hit.ImpactNormal|Normal)<.99) return false;
        Room->Scatter.Initialize(712);
        constexpr double Work=.00005*4000.*503.*503.;
        Room->Impact(Hit,-Normal*503.,float(Work/38000.),4000.);
        double LeftGap=DBL_MAX,RightGap=DBL_MAX,ReleasedKg=0.;
        bool Seated=false;
        for(auto& [Body,Cell]:Room->Parts) {
            if(Cell.Facing==Tower.Top&&Body->IsSimulatingPhysics()) ReleasedKg+=Body->GetMass();
            if(Cell.Kind!=FPart::Wall||Cell.Finish!=TEXT("brick")||!Cell.Facing.IsEmpty()) continue;
            V Point=Frame[0].Center;
            Seated|=FPart::SharedCut(Frame[0],Cell,0.,Point)>.001;
            for(auto Q:Cell.Outline) {
                const V P=Cell.Center+Cell.Angle.RotateVector(V(0.,Q.X-.5,Q.Y-.5)*Cell.Size);
                if(FMath::Abs(P.Z-Deck.Center.Z)>.001) continue;
                const double Across=FacingCourse.UnrotateVector(P-Deck.Center).Y;
                if(Across<Y) LeftGap=FMath::Min(LeftGap,-Bay.Size.Y-Across);
                else RightGap=FMath::Min(RightGap,Across);
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Sill strike %.1f J clear %.3f %.3f seated %d free %.3f of %.3f kg"),
            Work,LeftGap,RightGap,int(Seated),ReleasedKg,Kg);
        return !Room->Parts.Contains(Beam)&&!Seated&&LeftGap>0.&&LeftGap<Bay.Size.Y&&
            RightGap>0.&&RightGap<Bay.Size.Y&&FMath::Abs(ReleasedKg-Kg)<.01;
    };
    Valid&=CheckSillPeel(true);
    Valid&=CheckSillPeel(false);
    Valid&=CheckSillPeel(false,.26f);
    Valid&=CheckSillPeel(false,.27f);
    // Limestone has a wider opening and less weight on the same two ties.
    Valid&=CheckSillPeel(true,.15f,true);
    Valid&=CheckSillPeel(false,.18f,true);
    Valid&=CheckSillPeel(false,.19f,true);
    // Resolve a limestone bay through the same sill trace as the brick
    // window below. Glass must follow a detached surround.
    auto CheckLimestone=[&](bool CutSill) {
        auto Room=PierRoom();
        Room->Tune.StoneBend=1.35f;
        Room->Tune.FacadeTie=.15f;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        auto& Tower=Room->Sites[0];
        Tower.Center=Root-Normal*858.; Tower.Top=TEXT("limestone2"); Tower.Size=V(1760.,1760.,2290.);
        FPart Deck;
        Deck.Site=0; Deck.Kind=FPart::Floor; Deck.Finish=TEXT("cement"); Deck.Angle=FacingCourse;
        Deck.Size=V(1668.,1668.,23.); Deck.Center=Tower.Center+Up*410.;
        auto* Slab=Room->Add(Deck);
        FPart Bay;
        Bay.Site=0; Bay.Kind=FPart::Wall; Bay.Finish=Tower.Top; Bay.Angle=FacingCourse;
        Bay.Size=V(44.,1670./6.,940./3.);
        Bay.Center=At(-.5*Bay.Size.Y,410.+.5*Bay.Size.Z);
        Bay.UV=FLinearColor(1.f/6.f,1.f/6.f,2.f/6.f,5.f/6.f);
        Bay.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
        auto* Panel=Room->Add(Bay);
        const V Toe=At(-.5*Bay.Size.Y,440.);
        auto Hit=Room->Trace(Toe+Normal*80.,Toe-Normal*80.,0.f,Room->Player.Body);
        if(!Slab||!Panel||Hit.GetComponent()!=Panel||!Room->ResolveBay(Hit,0.f)||
           !Room->Parts.Contains(Hit.GetComponent())||Room->Parts.FindChecked(Hit.GetComponent()).Finish!=TEXT("ph_edge"))
            return false;
        Room->CheckWallSupport(Deck);
        if(!PiersStanding(*Room,6)) return false;
        auto* Lost=CutSill?Hit.GetComponent():Slab;
        const FPart Cut=Room->Parts.FindChecked(Lost);
        Room->Remove(Lost);
        Room->CheckWallSupport(Cut);
        int Blocks=0,Glass=0;
        double FreeKg=0.;
        for(const auto& [Body,Cell]:Room->Parts) {
            if(Body==Slab||Cell.Facing!=Tower.Top||Cell.Kind!=FPart::Loose||!Body->IsSimulatingPhysics()) continue;
            if(Cell.Glazing()) {++Glass;continue;}
            if(Cell.Finish!=TEXT("ph_edge")||Cell.BendLimit!=Room->Tune.BreakingSpeed(Cell)) return false;
            ++Blocks;
            FreeKg+=Body->GetMass();
        }
        Bay.Kind=FPart::Loose;
        const double Kg=Bay.Kilograms()-(CutSill?Cut.Kilograms():0.);
        UE_LOG(LogTemp,Display,TEXT("Limestone sill cut %d stone %d pane %d moving %.3f of %.3f kg"),
            int(CutSill),Blocks,Glass,FreeKg,Kg);
        return Blocks==4-int(CutSill)&&Glass==1&&FMath::Abs(Kg-FreeKg)<.01&&
            (!CutSill||(Room->Parts.Contains(Slab)&&!Slab->IsSimulatingPhysics()));
    };
    Valid&=CheckLimestone(false);
    Valid&=CheckLimestone(true);
    // RoadCorner uses this five-cell surround. A centred ground reaction
    // removes the torque so each cell's share of the work is known.
    enum class ERoadPair { Single,WeakFirst,WeakLast,Equal,NextTile,Recut,Concrete };
    auto CheckSillRelay=[&](bool Reverse,bool Through,ERoadPair Pair=ERoadPair::Single) {
        auto Room=PierRoom();
        Room->Tune.BrickBonds=.023f;
        auto* Stop=Room->Component<USphereComponent>();
        ON_SCOPE_EXIT {
            Stop->DestroyComponent();
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
            for(auto* Pool:Room->ChipPools) if(Pool) Pool->DestroyComponent();
        };
        FPart Bay=Sill;
        Bay.Site=0;Bay.Kind=FPart::Wall;Bay.Finish=TEXT("loft2");Bay.Center=Root;
        Bay.Size=V(44.,570.,940./3.);
        Bay.UV=FLinearColor(2.f/6.f,1.f/6.f,2.f/6.f,5.f/6.f);
        Bay.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
        const auto Cells=Bay.WindowFrame();
        if(Cells.Num()!=5) return false;
        // Sill, head and three jambs. The centre jamb has twice the
        // width of either outer. Its foot is half worn. Its head and
        // both outer feet have lost five eighths of their strength.
        auto Id=[&](int i){return Reverse?4-i:i;};
        const auto& First=Cells[Id(0)];
        FBrickJoint Bed;
        Bed.Seat=FTransform(First.Angle,First.Center);
        for(int i=1;i<5;++i) {
            auto& Link=Bed.Links.AddDefaulted_GetRef();
            Link.Other=Cells[Id(i)];
            const V D=First.Angle.UnrotateVector(Link.Other.Center-First.Center);
            Link.Offset=FVector2D(D.Y,D.Z);
            for(int j=0;j<i;++j) {
                V Point=Root;
                if(FPart::SharedCut(Link.Other,Cells[Id(j)],0.,Point)<=.001) continue;
                const bool Foot=FMath::Min(Id(j),Id(i))==0;
                const bool Middle=FMath::Max(Id(j),Id(i))==3;
                Link.Beds.Add({j,Foot!=Middle?.625f:Foot?.5f:.125f});
            }
        }
        auto* Beam=Room->Add(First,V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&Bed);
        const V Touch=Root-Up*(.5*Bay.Size.Z);
        const auto Face=Room->Trace(Touch-Up*48.,Touch+Up*4.,1.);
        if(!Beam||Face.GetComponent()!=Beam||!Face.ImpactPoint.Equals(Touch,.02)||
           !Beam->GetCenterOfMass().Equals(Root,.01)||FMath::Abs(Beam->GetMass()-10010.3694)>.01||
           Room->BrickJoints.FindChecked(Beam).Shape[Id(0)]!=int(Face.ElementIndex)) return false;
        Stop->SetSphereRadius(8.f);
        Stop->SetWorldLocation(Touch-Up*8.);
        Room->Solid(Stop,false);
        Room->Buildings.Add(Stop);
        FHitResult H;
        H.bBlockingHit=true;H.Component=Stop;H.Location=H.ImpactPoint=Touch;H.Normal=H.ImpactNormal=Up;
        const double Kg=Beam->GetMass(),Unit=95.19*44.*7.5*.023;
        if(Pair==ERoadPair::Recut||Pair==ERoadPair::Concrete) {
            // Centre the measured RoadCorner stop. Keep the receiver
            // intact so its wear records the work it was offered.
            const bool Recut=Pair==ERoadPair::Recut;
            Room->Pavement=Pavement;
            Room->Tune.AsphaltBreak=Room->Tune.ConcreteBreak=4.f;
            Room->Tune.ConcreteChip=2.f;
            FPart Base;
            Base.Kind=Recut?FPart::Road:FPart::Floor;
            Base.Site=Recut?-999:0;
            Base.Finish=Recut?TEXT("asphalt"):TEXT("cement");
            Base.Angle=Rot(90,0,0);
            Base.Size=V(60.,980.,940.);
            Base.Center=Touch-Up*30.;
            Base.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
            auto* Ground=Room->Add(Base);
            if(!Ground||Ground->IsSimulatingPhysics()||Room->IsPavement(Ground)!=Recut) return false;
            H.Component=Ground;
            constexpr double Push=3224012.503,Arrival=268.42073;
            const double Incoming=.00005*Push*Arrival;
            Room->Contacts.Add_GetRef({Beam,H,Up*Push,Arrival}).Load.Shape=Face.ElementIndex;
            Room->ProcessContacts(1.f/24);
            if(Room->Parts.Contains(Beam)||!Room->Parts.Contains(Ground)) return false;
            const double Offered=38000.*Room->Parts.FindChecked(Ground).Wear;
            double Released=0.,MassAfter=0.;
            for(const auto& [Child,Piece]:Room->Parts) if(Piece.Kind==FPart::Loose) {
                MassAfter+=Child->GetMass();
                Released+=.00005*(Child->GetMass()*Child->GetPhysicsLinearVelocity().SizeSquared()+
                    (BrickSpinMomentum(Child)|Child->GetPhysicsAngularVelocityInRadians()));
            }
            // Even before further cuts and crushing, the first bed alone
            // cost 1.5 units. No inherited linear or angular motion here.
            UE_LOG(LogTemp,Display,TEXT("Sill budget recut %d incoming %.3f first %.3f release %.3f receiver %.3f kg %.3f"),
                int(Recut),Incoming,1.5*Unit,Released,Offered,MassAfter);
            return FMath::Abs(MassAfter-Kg)<.05&&Released>0.&&Offered>0.&&
                Offered+Released+1.5*Unit<=Incoming+.05;
        }
        const double Work=(Through?4.25:2.45)*Unit,Left=Work-1.5*Unit;
        const double Drive=Work*Cells[3].Kilograms()/Kg;
        // The first seam costs 1.5 units. Only the middle foot can
        // open next, and no budget remains to crush the released sill.
        if((Left>Unit)!=Through||(Drive>Unit)!=Through||Work*Cells[2].Kilograms()/Kg>=.875*Unit||
           Left-int(Through)*Unit>=FMath::Sqrt(Cells[0].Area())*44.*7.5*.023) return false;
        const double Closing=FMath::Sqrt(20000.*Work/Kg);
        const V Travel=Normal*20.;
        Beam->SetPhysicsLinearVelocity(Travel);
        // Same receiver and impulse. A stationary load has no closing work.
        for(double Speed:{0.,Closing}) {
            if(Speed&&Pair!=ERoadPair::Single) {
                Room->Asphalt=Asphalt;
                auto RoadStop=[&](double Units,int Tile) {
                    FHitResult Ground=H;
                    Ground.Component=Asphalt;
                    Ground.Item=Tile;
                    const double Arrest=FMath::Sqrt(20000.*Units*Unit/Kg);
                    auto& Load=Room->Contacts.Add_GetRef({Beam,Ground,Up*(Kg*Arrest),Arrest}).Load;
                    Load.Shape=Face.ElementIndex;
                };
                RoadStop(Pair==ERoadPair::WeakLast?4.25:2.45,0);
                RoadStop(Pair==ERoadPair::WeakFirst||Pair==ERoadPair::NextTile?4.25:2.45,int(Pair==ERoadPair::NextTile));
            } else {
                auto& Load=Room->Contacts.Add_GetRef({Beam,H,Up*(Kg*Closing),Speed}).Load;
                Load.Shape=Face.ElementIndex;
            }
            Room->ProcessContacts(1.f/24);
            if(!Speed&&(Room->Parts.Num()!=1||!Room->BrickJoints.Contains(Beam))) return false;
        }
        UPrimitiveComponent* Body[5]{};
        for(int i=0;i<5;++i) {
            const V P=Cells[i].MassCenter();
            Body[i]=Room->Trace(P+Normal*64.,P-Normal*64.,1.).GetComponent();
            if(!Body[i]||!Room->Parts.Contains(Body[i])) return false;
        }
        V Linear=Travel*Kg,Angular=V::ZeroVector;
        double After=0.,Extra=-.00005*(Travel|Linear);
        for(const auto& [Child,Piece]:Room->Parts) {
            const V U=Child->GetPhysicsLinearVelocity(),W=Child->GetPhysicsAngularVelocityInRadians();
            const V L=BrickSpinMomentum(Child),P=U*Child->GetMass();
            After+=Child->GetMass();Linear-=P;
            Angular-=L+((Child->GetCenterOfMass()-Root)^P);
            Extra+=.00005*((U|P)+(W|L));
            if(const auto* Kept=Room->BrickJoints.Find(Child)) {
                if(!Kept->Fits(Piece)) return false;
                if(Child==Body[1]) for(const auto& Link:Kept->Links)
                    for(const auto& Edge:Link.Beds) if(Edge.Wear!=.125f) return false;
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Sill relay reverse %d through %d left %.3f carried %.3f due %.3f opened %d bodies %d kg %.3f extra %.4f linear %.4f angular %.3f"),
            int(Reverse),int(Through),Left,Drive,Unit,int(Body[0]!=Body[3]),Room->Parts.Num(),After,Extra,Linear.Size(),Angular.Size());
        return Room->Parts.Num()==2+int(Through)&&Room->BrickJoints.Num()==2-int(Through)&&
            Body[1]==Body[2]&&Body[1]==Body[4]&&Body[0]!=Body[1]&&Body[3]!=Body[1]&&(Body[0]!=Body[3])==Through&&
            FMath::Abs(After-Kg)<.01&&Linear.Size()<.12&&Angular.Size()<25.&&
            Extra>=-.01&&Extra<=.121*(Left-int(Through)*Unit)+.01;
    };
    for(bool Reverse:{false,true}) for(bool Through:{false,true}) Valid&=CheckSillRelay(Reverse,Through);
    // One pavement stop spans several solver steps. Either order must
    // use the 4.25-unit arrest. Two 2.45-unit steps cannot pool their
    // work, and a different road tile must keep its own place in line.
    for(const auto Pair:{ERoadPair::WeakFirst,ERoadPair::WeakLast,ERoadPair::Equal,ERoadPair::NextTile}) {
        const bool Open=Pair==ERoadPair::WeakFirst||Pair==ERoadPair::WeakLast;
        const bool Passed=CheckSillRelay(false,Open,Pair);
        UE_LOG(LogTemp,Display,TEXT("Sill road pair %d through %d passed %d"),int(Pair),int(Open),int(Passed));
        Valid&=Passed;
    }
    Valid&=CheckSillRelay(false,true,ERoadPair::Recut);
    Valid&=CheckSillRelay(false,true,ERoadPair::Concrete);
    Valid&=CheckSillEnds();
    // Two identical first-storey windows lose their last bearing at once.
    // A trace resolves only the near sill. No impact has paid to open a bed.
    auto CheckBayFall=[&](bool WithPier,bool UnstruckAbove=false) {
        auto Room=PierRoom();
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        auto& Tower=Room->Sites[0];
        Tower.Center=Root-Normal*858.;
        Tower.Top=TEXT("loft2");
        Tower.Size=V(1760.,1760.,2290.);
        FPart Bay;
        Bay.Site=0;Bay.Kind=FPart::Wall;Bay.Finish=Tower.Top;
        Bay.Angle=FacingCourse;
        Bay.Size=V(44.,1670./6.,940./3.);
        Bay.Center=At(-.5*Bay.Size.Y,410.+.5*Bay.Size.Z);
        Bay.UV=FLinearColor(1.f/6.f,1.f/6.f,2.f/6.f,5.f/6.f);
        Bay.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
        TArray<FPart> Panes;
        auto FrameCells=Bay.WindowFrame(&Panes);
        if(FrameCells.Num()!=4||Panes.Num()!=1) return false;
        double MasonryKg=0.;
        for(const auto& Cell:FrameCells) MasonryKg+=Cell.Kilograms();
        FPart Opposite=Bay;
        Opposite.Angle.Yaw+=180.;
        Opposite.Center-=2.*Flat(Bay.Center-Tower.Center);
        auto* Control=Room->Add(Opposite);
        auto* Near=Room->Add(Bay);
        const double SingleBayKg=MasonryKg;
        // Only the lower sill takes a hit. The touching bay above has
        // never been resolved, and the opposite face stays independent.
        if(UnstruckAbove) {
            FPart Crown=Bay;
            Crown.Center+=Up*Bay.Size.Z;
            Crown.UV.A=4.f/6.f;
            const auto UpperFrame=Crown.WindowFrame(&Panes);
            if(UpperFrame.Num()!=4||Panes.Num()!=2||!Room->Add(Crown)) return false;
            for(const auto& Cell:UpperFrame) MasonryKg+=Cell.Kilograms();
            FrameCells.Append(UpperFrame);
        }
        const V Toe=At(-.5*Bay.Size.Y,440.);
        auto Touch=Room->Trace(Toe+Normal*80.,Toe-Normal*80.,0.f,Room->Player.Body);
        if(!Near||!Control||Touch.GetComponent()!=Near||!Room->ResolveBay(Touch,0.f)||
           !PiersStanding(*Room,6+int(UnstruckAbove))||!Room->Parts.Contains(Touch.GetComponent())||
           Room->Parts.FindChecked(Touch.GetComponent()).Finish!=TEXT("brick")) return false;
        // The column lies beyond the right end of the sill. No upright
        // remains at this elevation to retain either window.
        UPrimitiveComponent* LastPier=nullptr;
        if(WithPier) {
            Room->Tune.BearingSlip=9.f;
            FPart Column;
            Column.Site=0; Column.Kind=FPart::Column; Column.Finish=TEXT("cement");
            Column.Angle=FacingCourse; Column.Size=V(56.,56.,398.);
            Column.Center=Tower.Center+FacingCourse.RotateVector(V(611.,611.,199.));
            LastPier=Room->Add(Column);
            if(!LastPier) return false;
        }
        // Integrate the original prisms independently of the cooked
        // body's pivot and inertia. The glass has its own motion.
        FFragmentMass FrameMass(FrameCells[0]);
        for(int i=1;i<FrameCells.Num();++i) FrameMass.Join(FFragmentMass(FrameCells[i]),FacingCourse);
        const V LowerEnd=At(0.,410.)-Normal*(.5*Bay.Size.X);
        const V Lever=FrameMass.Pivot-LowerEnd;
        const V BearingAxis=(Up^Lever).GetSafeNormal();
        const double Due=WithPier?MasonryKg*Lever.Size2D()*FMath::Sqrt(2.*Room->Tune.Gravity*Room->Tune.BearingSlip):0.;
        Room->Collapse(0);
        bool SoundFrame=!WithPier||(Room->Parts.Contains(LastPier)&&Room->Parts.FindChecked(LastPier).Kind==FPart::Pier&&
            !LastPier->IsSimulatingPhysics());
        // A second front without any intervening contact distinguishes a
        // late header from permanent loss of the two paths around the pane.
        for(int Pass=0;Pass<2;++Pass) {
            if(Pass) Room->FailureFront();
            const bool Whole=Room->Parts.Contains(Control)&&Control->IsSimulatingPhysics()&&
                FMath::Abs(Control->GetMass()-SingleBayKg)<.01;
            int Beds=0,Bodies=0,Glass=0; uint32 Cells=0;
            double MovingKg=0.,FixedKg=0.;
            for(const auto& [Body,Piece]:Room->Parts) {
                if(Body==Control||Body==LastPier) continue;
                if(Piece.Glazing()) {
                    ++Glass;
                    SoundFrame&=Body->IsSimulatingPhysics()&&FMath::Abs(Body->GetMass()-Panes[0].Kilograms())<.01;
                    continue;
                }
                ++Bodies;
                if(Body->IsSimulatingPhysics()) MovingKg+=Body->GetMass();
                else FixedKg+=Piece.Kilograms();
                const auto* FrameJoint=Room->BrickJoints.Find(Body);
                if(!FrameJoint) continue;
                SoundFrame&=FrameJoint->Fits(Piece)&&FrameJoint->Shape.Num()==FrameCells.Num()&&
                    Room->RubbleContact.Bonded&&Room->RubbleContact.Bonded!=Room->RubbleContact.Loose&&
                    Body->GetBodyInstance()->GetSimplePhysicalMaterial()==Room->RubbleContact.Bonded;
                const V Omega=Body->GetPhysicsAngularVelocityInRadians(),Drift=Body->GetPhysicsLinearVelocity();
                const double Carried=BearingAxis|(FrameMass.Transform(FacingCourse,Omega,false)+(Lever^(Drift*MasonryKg)));
                const double Slip=(Drift-(Omega^Lever)).Size();
                UE_LOG(LogTemp,Display,TEXT("Bay launch pier %d pass %d target %.3f measured %.3f slip %.5f spin %.6f speed %.5f"),
                    int(WithPier),Pass,Due,Carried,Slip,Omega.Size(),Drift.Size());
                SoundFrame&=Body->GetCenterOfMass().Equals(FrameMass.Pivot,.02)&&Slip<.01&&
                    (WithPier?Due>0.&&FMath::Abs(Carried-Due)<.001*Due:Drift.IsNearlyZero()&&Omega.IsNearlyZero());
                for(const auto& Link:FrameJoint->Links) Beds+=Link.Beds.Num();
                for(int i=0;i<=FrameJoint->Links.Num();++i) {
                    const auto& Cell=FrameJoint->Cell(Piece,i);
                    const int Slot=FrameCells.IndexOfByPredicate([&](const FPart& Old) {
                        return Cell.Facing==Old.Facing&&Cell.UV==Old.UV&&Cell.Center.Equals(Old.Center,.001)&&Cell.Outline==Old.Outline;
                    });
                    if(Slot!=INDEX_NONE) Cells|=1u<<Slot;
                }
            }
            UE_LOG(LogTemp,Display,TEXT("Bay fall %d control %d bodies %d moving %.2f fixed %.2f of %.2f kg beds %d mask %x glass %d"),
                Pass,int(Whole),Bodies,MovingKg,FixedKg,MasonryKg,Beds,Cells,Glass);
            if(UnstruckAbove) UE_LOG(LogTemp,Display,TEXT("Untouched crown pier %d pass %d moving %.3f of %.3f kg joints %d glass %d"),
                int(WithPier),Pass,MovingKg,MasonryKg,Beds,Glass);
            SoundFrame&=Whole&&Glass==Panes.Num()&&Bodies==1&&Cells==(UnstruckAbove?255u:15u)&&
                Beds==(UnstruckAbove?9:4)&&FMath::Abs(MovingKg-MasonryKg)<.01;
        }
        return SoundFrame;
    };
    for(bool WithPier:{false,true}) Valid&=CheckBayFall(WithPier);
    for(bool WithPier:{false,true}) Valid&=CheckBayFall(WithPier,true);
    // The corner post survives for one storey only. Its retained window
    // has either a full header or a 10 cm break below the next sill.
    auto CheckBayArrest=[&](int Side,double Gap,TOptional<double> TopGap={},bool WithFloor=false,bool Unstruck=false) {
        auto Room=PierRoom();
        Room->Tune.BearingSlip=9.f;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        auto& Tower=Room->Sites[0];
        Tower.Center=Root-Normal*858.; Tower.Top=TEXT("loft2"); Tower.Size=V(1760.,1760.,2290.);
        constexpr double Rise=940./3.,Width=1670./6.;
        const V Bed=At(Side*2.5*Width,410.+Rise);
        FPart Post;
        Post.Site=0; Post.Kind=FPart::Column; Post.Angle=FacingCourse;
        Post.Center=Tower.Center+FacingCourse.RotateVector(V(611.,Side*611.,199.));
        Post.Finish=TEXT("cement"); Post.Size=V(56.,56.,398.);
        if(!Room->Add(Post)) return false;
        Post.Kind=FPart::Post; Post.Finish=TEXT("oxidized"); Post.Size=V(27.,27.,Rise-26.);
        Post.Center+=Up*(410.+.5*Rise-199.);
        if(!Room->Add(Post)) return false;
        FPart Bay;
        Bay.Site=0; Bay.Kind=FPart::Wall; Bay.Finish=Tower.Top; Bay.Angle=FacingCourse;
        Bay.Size=V(44.,Width,Rise); Bay.Center=Bed-Up*(.5*Rise);
        Bay.UV=FLinearColor(1.f/6.f,1.f/6.f,Side>0?5.f/6.f:0.f,5.f/6.f);
        Bay.Outline={{0.,0.},{1.,0.},{1.,1.-Gap/Rise},{0.,1.-Gap/Rise}};
        auto* Lower=Room->Add(Bay);
        const auto Hit=Room->Trace(Bed+Up*20.,Bed-Up*20.,0.f,Room->Player.Body);
        if(!Lower||Hit.GetComponent()!=Lower||Hit.ImpactNormal.Z<.99||
           FMath::Abs(Bed.Z-Hit.ImpactPoint.Z-Gap)>.05) return false;
        Bay.Center+=Up*Rise; Bay.UV.A=4.f/6.f;
        Bay.Outline[2].Y=Bay.Outline[3].Y=1.;
        auto Cells=Bay.WindowFrame();
        auto* Upper=Room->Add(Bay);
        const V Toe=Bed+Up*30.;
        auto Touch=Room->Trace(Toe+Normal*80.,Toe-Normal*80.,0.f,Room->Player.Body);
        if(!Upper||Cells.Num()!=4||Touch.GetComponent()!=Upper||!Room->ResolveBay(Touch,0.f)) return false;
        // Two windows over the same damaged corner. Cutting just the
        // bed between them must change the first moving body.
        UPrimitiveComponent* FloorPlate=nullptr;
        UPrimitiveComponent* High=nullptr;
        if(WithFloor) {
            FPart Deck;
            Deck.Site=0;Deck.Kind=FPart::Floor;Deck.Finish=TEXT("cement");Deck.Angle=FacingCourse;
            Deck.Size=V(1668.,1668.,23.);Deck.Center=Tower.Center+Up*(410.+2.*Rise);
            FloorPlate=Room->Add(Deck);
            if(!FloorPlate) return false;
        }
        const bool Apart=TopGap.IsSet()&&(*TopGap>0.||WithFloor);
        double StackKg=0.;
        if(TopGap.IsSet()) {
            Bay.Center+=Up*Rise; Bay.UV.A=3.f/6.f;
            Bay.Outline[0].Y=Bay.Outline[1].Y=*TopGap/Rise;
            const auto Crown=Bay.WindowFrame();
            High=Room->Add(Bay);
            auto Strike=Room->Trace(Toe+Up*Rise+Normal*80.,Toe+Up*Rise-Normal*80.,0.f,Room->Player.Body);
            if(!High||Crown.Num()!=4||Strike.GetComponent()!=High||(!Unstruck&&!Room->ResolveBay(Strike,0.f))) return false;
            for(const auto& Cell:Cells) StackKg+=Cell.Kilograms();
            for(const auto& Cell:Crown) StackKg+=Cell.Kilograms();
            if(!Apart) Cells.Append(Crown);
        }
        Room->Collapse(0);
        const int Above=TopGap.IsSet()?(Unstruck?1:5):0;
        if(!PiersStanding(*Room,8+Above+int(WithFloor))||!Room->Parts.Contains(Lower)||
           Room->Parts.FindChecked(Lower).Kind!=FPart::Retained) return false;
        Room->FailureFront();
        if(!Room->Parts.Contains(Lower)||Lower->IsSimulatingPhysics()||Room->BrickJoints.Num()!=1) return false;
        FFragmentMass Frame(Cells[0]);
        for(int i=1;i<Cells.Num();++i) Frame.Join(FFragmentMass(Cells[i]),FacingCourse);
        const V Pivot=Tower.Center+FacingCourse.RotateVector(V(836.,611.*Side,410.+Rise));
        const V Lever=Frame.Pivot-Pivot;
        const double Due=Lever.Size2D()*FMath::Sqrt(2.*Room->Tune.Gravity*Room->Tune.BearingSlip);
        bool Launched=false;
        for(const auto& [Body,Joint]:Room->BrickJoints) {
            if(TopGap.IsSet()) {
                int Beds=0,Panes=0;
                for(const auto& Link:Joint.Links) Beds+=Link.Beds.Num();
                for(const auto& [Sheet,Piece]:Room->Parts) Panes+=Piece.Glazing()&&Sheet->IsSimulatingPhysics();
                UE_LOG(LogTemp,Display,TEXT("Stack bed gap %.1f cells %d beds %d glass %d moving %.3f of %.3f kg"),
                    *TopGap,Joint.Shape.Num(),Beds,Panes,Body->GetMass(),Frame.Kg);
                if(WithFloor&&(!Room->Parts.Contains(FloorPlate)||FloorPlate->IsSimulatingPhysics())) return false;
                if(!Joint.Fits(Room->Parts.FindChecked(Body))||Beds!=(Apart?4:9)||Panes!=(Apart?1:2)||
                   FMath::Abs(Body->GetMass()-Frame.Kg)>.01) return false;
            }
            if(Joint.Shape.Num()!=Cells.Num()||!Body->IsSimulatingPhysics()||!Body->GetCenterOfMass().Equals(Frame.Pivot,.02)) return false;
            const V Spin=Body->GetPhysicsAngularVelocityInRadians(),Drift=Body->GetPhysicsLinearVelocity();
            const V L=Frame.Transform(FacingCourse,Spin,false)/Body->GetMass()+(Lever^Drift);
            const double Paid=(Up^Lever).GetSafeNormal()|L;
            const double Speed=Body->GetPhysicsLinearVelocityAtPoint(Bed).Z;
            UE_LOG(LogTemp,Display,TEXT("Bay arrest side %d gap %.3f speed %.5f projected %.4f free %.4f"),
                Side,Bed.Z-Hit.ImpactPoint.Z,Speed,Paid,Due);
            if(Gap==0.) return Speed>=-.01;
            Launched=Speed<-.01&&FMath::Abs(Paid-Due)<.001*Due&&Body->GetPhysicsLinearVelocityAtPoint(Pivot).Size()<.01;
        }
        if(!Launched||!TopGap.IsSet()) return Launched;
        if(Unstruck) {
            // The plate meets the sill. The original, glazed third-storey
            // bay stays on it while the four cells below turn as one.
            const auto* HeldBay=Room->Parts.Find(High);
            const auto GlazingHit=Room->Trace(Bay.Center+Normal*80.,Bay.Center-Normal*80.,0.f,Room->Player.Body);
            const int PaneMask=Side>0?32:1;
            if(!HeldBay||HeldBay->Kind!=FPart::Hanging||HeldBay->GlazedBays!=PaneMask||
               HeldBay->UV!=Bay.UV||High->IsSimulatingPhysics()||GlazingHit.GetComponent()!=High||
               !High->GetComponentLocation().Equals(Bay.Center,.001)||HeldBay->WindowSolids().Num()!=5) return false;
            Room->FailureFront();
            const auto* ReleasedBay=Room->Parts.Find(High);
            const bool Intact=ReleasedBay&&ReleasedBay->Kind==FPart::FallingSpan&&ReleasedBay->GlazedBays==PaneMask&&
                High->IsSimulatingPhysics()&&Room->Parts.Contains(FloorPlate)&&FloorPlate->IsSimulatingPhysics();
            UE_LOG(LogTemp,Display,TEXT("Untouched crown seat side %d fixed glass %d released intact %d"),Side,PaneMask,int(Intact));
            return Intact&&Room->BrickJoints.Num()==1&&Room->Parts.Contains(Lower)&&!Lower->IsSimulatingPhysics()&&
                FMath::Abs(High->GetMass()+Frame.Kg-StackKg)<.01;
        }
        Room->FailureFront();
        double MovingKg=0.;
        int Panes=0;
        for(const auto& [Body,Piece]:Room->Parts) if(Body->IsSimulatingPhysics()) {
            if(Body==FloorPlate) continue;
            if(Piece.Glazing()) {++Panes;continue;}
            const auto* Joint=Room->BrickJoints.Find(Body);
            if(!Joint||!Joint->Fits(Piece)||Joint->Shape.Num()!=(Apart?4:8)) return false;
            MovingKg+=Body->GetMass();
        }
        UE_LOG(LogTemp,Display,TEXT("Stack follow gap %.1f bodies %d glass %d moving %.3f of %.3f kg"),
            *TopGap,Room->BrickJoints.Num(),Panes,MovingKg,StackKg);
        return Room->BrickJoints.Num()==1+int(Apart)&&Panes==2&&FMath::Abs(MovingKg-StackKg)<.01&&
            Room->Parts.Contains(Lower)&&!Lower->IsSimulatingPhysics();
    };
    for(int Side:{-1,1}) for(double Gap:{0.,10.}) Valid&=CheckBayArrest(Side,Gap);
    for(int Side:{-1,1}) for(double TopGap:{0.,10.}) Valid&=CheckBayArrest(Side,10.,TopGap);
    // An unbroken tie to the upstairs plate carries the upper jambs
    // until the plate itself comes down, even with no gap in the bed.
    for(int Side:{-1,1}) Valid&=CheckBayArrest(Side,10.,0.,true);
    for(int Side:{-1,1}) Valid&=CheckBayArrest(Side,10.,0.,true,true);
    // Last island of a punched floor. A pier under the missing opposite
    // corner cannot turn the island. A surviving seat is on its underside.
    auto CheckDeckSlip=[&](int Side,float Slip) {
        auto Room=PierRoom();
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        Room->Tune.BearingSlip=Slip;
        auto& Tower=Room->Sites[0];
        Tower.Top=TEXT("loft2"); Tower.Size=V(1760.,1760.,2290.);
        FPart Deck;
        Deck.Site=0; Deck.Kind=FPart::Floor; Deck.Finish=TEXT("cement");
        Deck.Size=V(1668.,1668.,23.); Deck.Center=Tower.Center+Up*410.; Deck.Angle=FacingCourse;
        FRandomStream Cracks(712);
        const auto Cut=Deck.PunchPlate(Deck.Center,153.,Cracks);
        const V Offset=FacingCourse.RotateVector(V(611.,611.,0.));
        const V Bed=Deck.Center-Up*(.5*Deck.Size.Z);
        const auto* Rim=Cut.FindByPredicate([&](const FPart& Piece) {
            return Piece.Kind==FPart::Floor&&Piece.Deck()&&Piece.Outline.Num()>=3&&
                Piece.ClosestOnPrism(Bed+Offset).Equals(Bed+Offset,.001);
        });
        if(!Rim||V::Dist(Rim->ClosestOnPrism(Bed-Offset),Bed-Offset)<100.) return false;
        for(double X:{-28.,28.}) for(double Y:{-28.,28.}) {
            const V Pin=Bed+Offset+FacingCourse.RotateVector(V(X,Y,0.));
            if(!Rim->ClosestOnPrism(Pin).Equals(Pin,.001)) return false;
        }
        FPart Column;
        Column.Site=0; Column.Kind=FPart::Column; Column.Finish=TEXT("cement");
        Column.Angle=FacingCourse; Column.Size=V(56.,56.,398.);
        Column.Center=Tower.Center+Offset*Side+Up*199.;
        auto* Slab=Room->Add(*Rim);
        auto* Post=Room->Add(Column);
        if(!Post||!Slab||Slab->IsSimulatingPhysics()) return false;
        Room->Collapse(0);
        if(!Room->Parts.Contains(Post)||Room->Parts.FindChecked(Post).Kind!=FPart::Pier||Post->IsSimulatingPhysics()||
           !Room->Parts.Contains(Slab)||Room->Parts.FindChecked(Slab).Kind!=FPart::FallingSpan||!Slab->IsSimulatingPhysics()) return false;
        const V Drift=Slab->GetPhysicsLinearVelocity(),Spin=Slab->GetPhysicsAngularVelocityInRadians();
        const double Kg=Slab->GetMass(),Joules=.00005*(Kg*Drift.SizeSquared()+(Spin|BrickSpinMomentum(Slab)));
        const double Budget=Side>0?.0001*Kg*Room->Tune.Gravity*Slip:0.;
        const double Slide=Slab->GetPhysicsLinearVelocityAtPoint(Bed+Offset).Size();
        UE_LOG(LogTemp,Display,TEXT("Deck slip %d %.1f kg %.2f work %.3f of %.3f J speed %.4f spin %.6f bed %.4f"),
            Side,Slip,Kg,Joules,Budget,Drift.Size(),Spin.Size(),Slide);
        if(Side<0||Slip==0.f) return Drift.IsNearlyZero(.001)&&Spin.IsNearlyZero(.00001)&&Joules<.001;
        return Drift.Z<0.&&Spin.Size()>0.&&Slide<.01&&Joules>0.&&Joules<=Budget+.001;
    };
    Valid&=CheckDeckSlip(1,0.f);
    Valid&=CheckDeckSlip(1,9.f);
    Valid&=CheckDeckSlip(-1,9.f);
    // The compressed laminate must open across the loaded span. A
    // corner chip can leave a single solid bridging both supports.
    auto CheckPaneAxis=[&](int Axis) {
        auto Room=PierRoom();
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
            for(auto* PoolMesh:Room->ChipPools) if(PoolMesh) PoolMesh->DestroyComponent();
        };
        Room->Scatter.Initialize(4385);
        FPart Sheet;
        Sheet.Kind=FPart::Loose; Sheet.Finish=TEXT("market_pane");
        Sheet.Center=Root; Sheet.Angle=FacingCourse;
        Sheet.Size=V(FPart::LaminateCm,312.,286.);
        Sheet.UV=FLinearColor(1,1,0,0);
        Sheet.Outline={{0,0},{1,0},{1,1},{0,1}};
        auto* Parent=Room->Add(Sheet);
        if(!Parent||!Parent->IsSimulatingPhysics()) return false;
        const Rot Live(14.,55.,-63.);
        Parent->SetWorldLocationAndRotation(Root,Live,false,nullptr,ETeleportType::TeleportPhysics);
        const V Travel(81.,-36.,-119.),Spin(.41,-.24,.63);
        Parent->SetPhysicsLinearVelocity(Travel);
        Parent->SetPhysicsAngularVelocityInRadians(Spin);
        const V Hub=Parent->GetCenterOfMass(),Before=BrickSpinMomentum(Parent);
        const double Kg=Parent->GetMass();
        V Linear=Travel*Kg,Angular=Before;
        constexpr double Dt=1./120.;
        FFoldBearing Edge;
        for(int Sign:{-1,1}) Edge.PaneEdge(2.,Sign*.5*Sheet.Size[Axis],-Sign,17000.*100.*Dt,0.);
        const double Force=Edge.BucklingLoad(Sheet,Axis,70.,Dt);
        if(Force<=0.) return false;
        FHitResult Fold;
        Fold.ImpactPoint=Hub;
        Fold.ImpactNormal=Live.RotateVector(Axis==1?V::RightVector:Up);
        Room->Contacts.Add_GetRef({Parent,Fold,V::ZeroVector}).Load.BuckleN=Force;
        Room->ProcessContacts(1.f/24);
        if(Room->Parts.Num()!=2||Room->Parts.Contains(Parent)) return false;
        double Mass=0.,Bridge=0.,SpeedError=0.;
        for(const auto& [Child,Piece]:Room->Parts) {
            if(!Piece.Glazing()||!Child->IsSimulatingPhysics()) return false;
            const V Arm=Child->GetCenterOfMass()-Hub,U=Child->GetPhysicsLinearVelocity();
            const V Momentum=U*Child->GetMass();
            Mass+=Child->GetMass();
            Linear-=Momentum;
            Angular-=BrickSpinMomentum(Child)+(Arm^Momentum);
            SpeedError=FMath::Max(SpeedError,(U-Travel-(Spin^Arm)).Size());
            if(!Child->GetPhysicsAngularVelocityInRadians().Equals(Spin,.001)) return false;
            const FTransform Pose=Child->GetComponentTransform();
            double Low=DBL_MAX,High=-DBL_MAX;
            for(const auto& Q:Piece.Outline) {
                const V P=Pose.TransformPosition(V(0.,Q.X-.5,Q.Y-.5)*Piece.Size);
                const double Reach=(P-Hub)|V(Fold.ImpactNormal);
                Low=FMath::Min(Low,Reach); High=FMath::Max(High,Reach);
            }
            Bridge=FMath::Max(Bridge,High-Low);
        }
        UE_LOG(LogTemp,Display,TEXT("Pane axis %d force %.1f longest %.4f of %.4f kg %.5f momentum %.4f angular %.4f speed %.5f"),
            Axis,Force,Bridge,Sheet.Size[Axis],Mass,Linear.Size(),Angular.Size(),SpeedError);
        return FMath::Abs(Bridge-.5*Sheet.Size[Axis])<.01&&FMath::Abs(Mass-Kg)<.001&&
            Linear.Size()<.05&&Angular.Size()<.0001*Before.Size()&&SpeedError<.01;
    };
    for(int Axis:{1,2}) Valid&=CheckPaneAxis(Axis);
    // The full wall balances on the left pier. The projecting cap and
    // its load still have to pass their moment through the short cut.
    auto CheckBridge=[&](int Side,bool Tied,bool GroundTie) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune;
        Room->Tune.Gravity=980.f;
        Room->Tune.BedTension=.15f;
        Room->Tune.BrickBend=1.f;
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
        };
        auto& Shop=Room->Sites.AddDefaulted_GetRef();
        Shop.Center=At(0.,-97.5);
        Shop.Open=true;
        auto Cell=[&](TArray<FVector2D> Rim) {
            FPart P=Sill;
            P.Kind=FPart::Wall;
            P.Site=0;
            const FBox2D Bounds(Rim);
            P.Center=At(Side*Bounds.GetCenter().X,Bounds.GetCenter().Y);
            P.Size=V(24.,Bounds.GetSize().X,Bounds.GetSize().Y);
            P.Outline.Reset();
            for(int i=0;i<Rim.Num();++i) {
                FVector2D Q=(Rim[Side>0?i:Rim.Num()-1-i]-Bounds.Min)/Bounds.GetSize();
                if(Side<0) Q.X=1.-Q.X;
                P.Outline.Add(Q);
            }
            return P;
        };
        // Measured return at the 97.5 cm course. One prism above the
        // cap replaces the eight attached cells at their combined mass.
        constexpr double H=254.557,Top=-2.233*H/7.57;
        const FPart Foot=Cell({{-280.,-97.5},{0.,-97.5},{0.,0.},{-280.,0.}});
        const FPart Cut=Cell({{0.,-97.5},{160.555,-97.5},{160.555,0.},{0.,0.}});
        // Keep the outside profile unchanged. Only the horizontal
        // joint under the pier disappears when it reaches the floor.
        const FPart Riser=Cell({{-280.,0.},{0.,0.},{Top,H},{-280.,H}});
        const FPart Pier=GroundTie?Cell({{-280.,-97.5},{0.,-97.5},{0.,0.},{Top,H},{-280.,H}}):Riser;
        const FPart Cap=Cell({{0.,0.},{160.555,0.},{160.555,.251},{25.402,34.188},{-2.233,7.57}});
        const FPart Head=Cell({{25.402,34.188},{160.555,.251},{160.555,H},{25.402,H}});
        const FPart Tie=Cell({{-2.233,7.57},{25.402,34.188},{25.402,H},{Top,H}});
        V Point=Root;
        const double Span=FPart::SharedCut(Pier,Cap,0.,Point);
        if(FMath::Abs(Span-7.89248)>.001||FPart::SharedCut(Cap,Head,0.,Point)<139.||
           FPart::SharedCut(Pier,Head,0.,Point)>0.||FPart::SharedCut(Pier,Tie,0.,Point)<200.||
           FPart::SharedCut(Head,Tie,0.,Point)<200.) return false;
        auto Across=[&](const FPart& P) {return Side*FacingCourse.UnrotateVector(P.MassCenter()-Root).Y;};
        const double Kg=Cap.Kilograms()+Head.Kilograms();
        const double Moment=Cap.Kilograms()*Across(Cap)+Head.Kilograms()*Across(Head);
        const double Whole=Moment+Pier.Kilograms()*Across(Pier)+(Tied?Tie.Kilograms()*Across(Tie):0.);
        // Outward normal rises 2.233 / Span. Convert MPa to kg/(cm s^2).
        const double GravityForce=Kg*Room->Tune.Gravity;
        const double Torque=GravityForce*(Moment/Kg+2.233*.5);
        const double Capacity=.5*Span*(GravityForce*2.233/Span+Span*Cap.Size.X*10000.*Room->Tune.BedTension);
        if(Whole>=0.||Torque<=Capacity||FMath::Abs(Kg-1342.95)>.01) return false;
        if(GroundTie&&(FMath::Abs(Pier.Kilograms()-Riser.Kilograms()-Foot.Kilograms())>.001||
           FMath::Abs(FPart::SharedCut(Pier,Cut,0.,Point)-97.5)>.001)) return false;
        // The long return alone has enough bending capacity for the
        // whole tied side, even without help from the 7.89 cm seam.
        if(Tied) {
            const double Width=FPart::SharedCut(Pier,Tie,0.,Point);
            const double Mid=.5*(Top-2.233);
            const double Load=Moment-Kg*Mid+Tie.Kilograms()*(Across(Tie)-Mid);
            if(FMath::Abs(Load)*Room->Tune.Gravity>=.5*Width*Width*Tie.Size.X*10000.*Room->Tune.BedTension) return false;
        }
        auto* Base=GroundTie?nullptr:Room->Add(Foot);
        auto* Removed=Room->Add(Cut);
        auto* PierBody=Room->Add(Pier);
        if(GroundTie) Base=PierBody;
        if(!Base||!Removed||!PierBody||!Room->Add(Cap)||!Room->Add(Head)||(Tied&&!Room->Add(Tie))) return false;
        auto Standing=[&](int Count) {
            if(Room->Parts.Num()!=Count) return false;
            for(const auto& [Body,Piece]:Room->Parts) if(Body->IsSimulatingPhysics()) return false;
            return true;
        };
        Room->CheckWallSupport(Cap);
        if(!Standing(5+int(Tied)-int(GroundTie))) return false;
        Room->Remove(Removed);
        Room->CheckWallSupport(Cut);
        double Flying=0.;
        for(const auto& [Body,Piece]:Room->Parts) if(Body->IsSimulatingPhysics()) Flying+=Body->GetMass();
        UE_LOG(LogTemp,Display,TEXT("Clay bridge %d tied %d span %.4f cm demand %.2f capacity %.2f Nm moving %.3f of %.3f kg direct %d"),
            Side,int(Tied),Span,Torque*.0001,Capacity*.0001,Flying,Kg,int(GroundTie));
        if(!Room->Parts.Contains(Base)||!Room->Parts.Contains(PierBody)||Base->IsSimulatingPhysics()||PierBody->IsSimulatingPhysics()) return false;
        return Tied?Standing(5-int(GroundTie)):Room->Parts.Num()==3-int(GroundTie)&&
            Room->BrickJoints.Num()==1&&FMath::Abs(Flying-Kg)<.01;
    };
    for(bool GroundTie:{false,true}) for(int Side:{-1,1}) for(bool Tied:{false,true}) Valid&=CheckBridge(Side,Tied,GroundTie);
    for(bool Slot:{false,true}) for(bool Reverse:{false,true}) Valid&=CheckFooting(Slot,Reverse);
    for(bool Landing:{false,true}) for(bool WallFirst:{false,true}) Valid&=CheckReturn(Landing,WallFirst);
    for(bool Departing:{false,true}) Valid&=CheckPunch(Departing);
    Valid&=CheckSpanImpulse(*this);
    Valid&=CheckFour();
    // One uncoated 24 cm wall, the same closing work 10 cm apart.
    // The outer seed near the edge would claim only 4.234 square cm.
    auto CheckClayRim=[&](bool NearEdge) {
        FPart Panel=Sill;
        Panel.Kind=FPart::Wall;
        Panel.Size=V(24.,180.,200.);
        Panel.Center=Root;
        Panel.Outline={{0,0},{1,0},{1,1},{0,1}};
        Panel.UV=FLinearColor(.6f,.5f,.2f,.25f);
        const V Tap=At(NearEdge?-70.:-60.,0.)+Normal*12.;
        FRandomStream Cracks(1907),Sequence(1907);
        for(int i=0;i<17;++i) Sequence.FRand();
        const auto Sections=Panel.PunchPlate(Tap,60.,Cracks);
        if(Sections.IsEmpty()||Cracks.GetCurrentSeed()!=Sequence.GetCurrentSeed()) return false;
        FFragmentMass Together(Sections[0]);
        bool Exact=true;
        double Area=0.,Minimum=DBL_MAX;
        for(int i=0;i<Sections.Num();++i) {
            const auto& Cell=Sections[i];
            if(i) Together.Join(FFragmentMass(Cell),FacingCourse);
            const double Surface=Cell.Area(),TrueKg=Surface*24.*.0016;
            Area+=Surface;
            Minimum=FMath::Min(Minimum,TrueKg);
            Exact&=Cell.Kind==(i?FPart::Wall:FPart::Loose)&&Cell.Finish==Panel.Finish&&
                TrueKg>=2.&&FMath::Abs(Cell.Kilograms()-TrueKg)<.001;
            for(auto Q:Cell.Outline) {
                const V D=FacingCourse.UnrotateVector(Cell.Center-Root)+V(0.,Q.X-.5,Q.Y-.5)*Cell.Size;
                Exact&=FMath::Abs((Cell.UV.B+Q.X*Cell.UV.R)-(Panel.UV.B+(.5+D.Y/180.)*Panel.UV.R))<.00001&&
                    FMath::Abs((Cell.UV.A+(1.-Q.Y)*Cell.UV.G)-(Panel.UV.A+(.5-D.Z/200.)*Panel.UV.G))<.00001;
            }
        }
        const double Hole=Sections[0].Area();
        const V Turn(.12,-.17,.23);
        UE_LOG(LogTemp,Display,TEXT("Clay rim edge %d count %d hole %.4f minimum %.5f mass %.5f drift %.6f"),
            int(NearEdge),Sections.Num(),Hole,Minimum,Together.Kg,V::Dist(Together.Pivot,Root));
        if(!Exact||FMath::Abs(Area-36000.)>.001||FMath::Abs(Together.Kg-1382.4)>.001||
           !Together.Pivot.Equals(Root,.001)||!Together.Transform(FacingCourse,Turn,false).Equals(Panel.Moment(Turn),.01)||
           !Sections[0].ClosestOnPrism(Tap).Equals(Tap,.001)) return false;
        if(!NearEdge) return Sections.Num()==7&&FMath::Abs(Hole-9012.474)<.02;
        if(Sections.Num()!=6||Hole<7915.45||Hole>7919.73) return false;
        // A light strike on a sharp tip cannot pay for a separate rigid plug.
        Panel.Size.Z=40.;
        Panel.Outline={{0,0},{1,0},{1,1}};
        Cracks.Reset();
        return Panel.PunchPlate(At(-89.,-19.9)+Normal*12.,9.,Cracks).IsEmpty()&&
            Cracks.GetCurrentSeed()==Sequence.GetCurrentSeed();
    };
    Valid&=CheckClayRim(false);
    Valid&=CheckClayRim(true);
    // First hit on the 1202 return. Keep the 11,400.5 J work of the
    // 100 kg strike, with a slower mass so the freed plug stays whole.
    // Moving the hit 2.96 cm lower would produce a 0.55 kg sliver.
    auto CheckReturnBed=[&](bool Sliver) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Materials=Materials;
        Room->RubbleContact=RubbleContact;
        Room->Player.Body=Player.Body;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
            for(auto* Pool:Room->ChipPools) if(Pool) Pool->DestroyComponent();
        };
        FPart Panel=Sill;
        Panel.Site=Room->Sites.AddDefaulted();
        Room->Sites[Panel.Site].Open=true;
        Room->Sites[Panel.Site].Center=At(-6.,-205.)-Normal*868.;
        Panel.Kind=FPart::Wall;
        Panel.Size=V(24.,1748.,410.);
        Panel.Center=Root;
        Panel.UV=FLinearColor(1748.f/1736.f,1,0,0);
        Panel.Outline={{12./1748.,0.},{1.,0.},{1.,1.},{12./1748.,1.}};
        FHitResult Hit;
        Hit.Component=Room->Add(Panel);
        Hit.ImpactPoint=At(-666.04,(Sliver?181.:183.96)-214.)-Normal*12.;
        Hit.ImpactNormal=-Normal;
        Room->Scatter.Initialize(1907);
        FRandomStream Cracks=Room->Scatter;
        const V Drive=Normal*377.5;
        // The reference work is exact in centimetres (1600 × 377.5² / 20000).
        // Recomputing it after rotating the velocity lets fast math round
        // the two results differently before either side cuts the plug.
        constexpr double Work=11400.5;
        const double Radius=FMath::Sqrt(Work/(Panel.Size.X*Room->Tune.BrickBonds)/PI);
        const auto Paid=Panel.PunchPlate(Hit.ImpactPoint,Radius,Cracks);
        if(Paid.IsEmpty()) return false;
        Room->Impact(Hit,Drive,1.14f,1600.);
        double Kg=0.,Minimum=DBL_MAX,Span=0.,Error=0.;
        int Plugs=0;
        TArray<const FPart*> Standing;
        for(const auto& [Body,Cell]:Room->Parts) {
            const double TrueKg=Cell.Area()*Cell.Size.X*.0016;
            if(FMath::Abs(TrueKg-Cell.Kilograms())>.001||!FShopElevation::Brick(Cell)) {
                UE_LOG(LogTemp,Error,TEXT("Return bed cell kg %.9f want %.9f frame %d"),Cell.Kilograms(),TrueKg,int(FShopElevation::Brick(Cell)));
                return false;
            }
            Minimum=FMath::Min(Minimum,TrueKg);
            Kg+=TrueKg;
            for(auto Q:Cell.Outline) {
                const V D=FacingCourse.UnrotateVector(Cell.Center-Root)+V(0.,Q.X-.5,Q.Y-.5)*Cell.Size;
                const FVector2D Old((.5+D.Y/Panel.Size.Y)*Panel.UV.R,.5-D.Z/Panel.Size.Z);
                const FVector2D New(Cell.UV.B+Q.X*Cell.UV.R,Cell.UV.A+(1.-Q.Y)*Cell.UV.G);
                Error=FMath::Max(Error,(Old-New).Size());
            }
            if(Cell.Kind==FPart::Loose) {
                if(!Body->IsSimulatingPhysics()||Cell.Outline!=Paid[0].Outline||Cell.Center!=Paid[0].Center||
                   Cell.Size!=Paid[0].Size||Cell.UV!=Paid[0].UV) {
                    const auto& Want=Paid[0];
                    double Vertex=0.;
                    if(Want.Outline.Num()==Cell.Outline.Num()) for(int i=0;i<Want.Outline.Num();++i)
                        Vertex=FMath::Max(Vertex,(Cell.Outline[i]-Want.Outline[i]).Size());
                    UE_LOG(LogTemp,Error,TEXT("Return bed plug sliver %d sim %d vertices %d/%d error %.17g centre %.17g size %.17g uv %d work %.17g radius %.17g"),
                        int(Sliver),int(Body->IsSimulatingPhysics()),Cell.Outline.Num(),Want.Outline.Num(),Vertex,
                        (Cell.Center-Want.Center).Size(),(Cell.Size-Want.Size).Size(),int(Cell.UV!=Want.UV),Work,Radius);
                    return false;
                }
                ++Plugs;
            } else {
                if(Cell.Kind!=FPart::Wall||Body->IsSimulatingPhysics()) return false;
                for(const auto* Other:Standing) {
                    V Point=Root;
                    TPair<V,V> Edge;
                    const double Width=FPart::SharedCut(*Other,Cell,0.,Point,&Edge);
                    if(Width>0.&&FMath::Abs(Edge.Key.Z-Edge.Value.Z)<.001&&
                       FMath::Abs(Point.Z-(Root.Z-205.+97.5))<.001) Span+=Width;
                }
                Standing.Add(&Cell);
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Return bed sliver %d span %.4f cells %d mass %.4f min %.4f UV %.8f plugs %d"),
            int(Sliver),Span,Standing.Num(),Kg,Minimum,Error,Plugs);
        return Room->Scatter.GetCurrentSeed()==Cracks.GetCurrentSeed()&&Plugs==1&&Minimum>=2.&&
            FMath::Abs(Kg-Panel.Kilograms())<.001&&Error<.00001&&
            (Sliver?Span==0.&&Standing.Num()==Paid.Num()-1:FMath::Abs(Span-1736.)<.001);
    };
    for(bool Sliver:{false,true}) Valid&=CheckReturnBed(Sliver);
    // Two windows share three jambs. Releasing the surround must not
    // tear open the six beds. Losing only the centre jamb uncovers two.
    auto CheckWindowBeds=[&](bool Open) {
        FPart Bay;
        Bay.Kind=FPart::Wall; Bay.Finish=TEXT("loft2");
        Bay.Angle=FacingCourse; Bay.Center=Root;
        Bay.Size=V(44.,1670./3.,940./3.);
        Bay.UV=FLinearColor(2.f/6.f,1.f/6.f,2.f/6.f,5.f/6.f);
        Bay.Outline={{0.,0.},{1.,0.},{1.,1.},{0.,1.}};
        TArray<FPart> Panes;
        auto Cells=Bay.WindowFrame(&Panes);
        if(Cells.Num()!=5||Panes.Num()!=2) return false;
        const int Middle=Cells.IndexOfByPredicate([&](const FPart& Cell) {
            return V::Dist2D(Cell.Center,Root)<.01&&Cell.Size.Z>100.;
        });
        if(Middle==INDEX_NONE) return false;
        const FPart Post=Cells[Middle];
        if(Open) {
            Cells.RemoveAt(Middle);
            Cells.Swap(0,Cells.Num()-1);
        }
        auto* Hull=WallMesh(Cells[0],nullptr,nullptr,Cells);
        ON_SCOPE_EXIT {Hull->DestroyComponent();};
        if(Hull->GetBodySetup()->AggGeom.ConvexElems.Num()!=Cells.Num()) return false;
        // Measure the actual triangles independently of the contact prisms.
        auto Miss=[&](V AtBed,int Side) {
            const V P=FacingCourse.UnrotateVector(AtBed-Cells[0].Center)+V::ForwardVector*(Side*.5*Bay.Size.X);
            double Error=DBL_MAX;
            for(int s=0;s<Hull->GetNumSections();++s) {
                const auto* Layer=Hull->GetProcMeshSection(s);
                const auto& I=Layer->ProcIndexBuffer;
                const auto& Points=Layer->ProcVertexBuffer;
                for(int k=0;k<I.Num();k+=3) {
                    const V Near=FMath::ClosestPointOnTriangleToPoint(P,Points[I[k]].Position,
                        Points[I[k+1]].Position,Points[I[k+2]].Position);
                    Error=FMath::Min(Error,V::Dist(P,Near));
                }
            }
            return Error;
        };
        int Beds=0;
        double Missed[2]={},Recess=DBL_MAX;
        for(int i=1;i<Cells.Num();++i) for(int j=0;j<i;++j) {
            V Point=Root;
            TPair<V,V> Edge;
            if(FPart::SharedCut(Cells[i],Cells[j],0.,Point,&Edge)<=.001) continue;
            ++Beds;
            for(double T:{.1,.5,.9}) for(double Dz:{-.05,.05}) for(int Side:{-1,1}) {
                const V Sample=FMath::Lerp(Edge.Key,Edge.Value,T)+Up*Dz;
                double& Worst=Missed[int(Side>0)];
                Worst=FMath::Max(Worst,Miss(Sample,Side));
            }
        }
        for(const auto& Pane:Panes) if(Miss(Pane.Center-Normal*((Pane.Center-Root)|Normal),1)<1.) return false;
        if(Open) for(int End:{-1,1}) for(int Side:{-1,1})
            Recess=FMath::Min(Recess,Miss(Post.Center+Up*(End*(.5*Post.Size.Z+.05)),Side));
        UE_LOG(LogTemp,Display,TEXT("Loft bed open %d joints %d rear %.5f face %.5f exposed %.4f"),
            int(Open),Beds,Missed[0],Missed[1],Open?Recess:0.);
        return Beds==(Open?4:6)&&Missed[0]<.001&&Missed[1]<.001&&(!Open||Recess>.05);
    };
    for(bool Open:{false,true}) Valid&=CheckWindowBeds(Open);
    // A clipped shop return must keep the same brick courses through
    // motion. On the shared edge both lips still meet. The exposed
    // sides can lose material without changing the map on either face.
    auto CheckReturnSkin=[&](bool Together) {
        FPart Cells[2]={Sill,Sill};
        for(int i=0;i<2;++i) {
            FPart& Cell=Cells[i];
            Cell.Kind=Together?FPart::Loose:FPart::Wall;
            Cell.Center=At(i?60.:-60.,0.);
            Cell.Size=V(24.,120.,100.);
            Cell.UV=FLinearColor(120.f/1736.f,100.f/410.f,i?.5f:748.f/1736.f,250.f/410.f);
            Cell.Outline={{0,0},{1,0},{1,1},{0,1}};
        }
        auto* Hull=Together?WallMesh(Cells[0],nullptr,nullptr,Cells):WallMesh(Cells[0]);
        ON_SCOPE_EXIT {Hull->DestroyComponent();};
        int Faces=0,Inside=0,Back=0,Clay=0,Contact[2]={};
        double Error=0.,RowError=0.,GrainError=0.;
        double Loss[2][22][2]={};
        int Samples[2]={},Steps=0;
        double Profile[81];
        for(double& Cut:Profile) Cut=DBL_MAX;
        for(int k=0;k<Hull->GetNumSections();++k) {
            auto* Section=Hull->GetProcMeshSection(k);
            if(Hull->GetMaterial(k)==Surface(TEXT("ClayCore"))) {
                // Project the whole cut along its normal. Losing a
                // header on the face cannot remove that much of the
                // backing too. Check 81 lines through the outer side.
                for(int j=0;j<Section->ProcIndexBuffer.Num();j+=3) {
                    for(int e=0;e<3;++e) {
                        const V A=Section->ProcVertexBuffer[Section->ProcIndexBuffer[j+e]].Position;
                        const V B=Section->ProcVertexBuffer[Section->ProcIndexBuffer[j+(e+1)%3]].Position;
                        if(FMath::Min(A.Y,B.Y)>=-40.||A.Z==B.Z) continue;
                        const int L=FMath::Max(-40,FMath::CeilToInt(FMath::Min(A.Z,B.Z)));
                        const int H=FMath::Min(40,FMath::FloorToInt(FMath::Max(A.Z,B.Z)));
                        for(int z=L;z<=H;++z)
                            Profile[z+40]=FMath::Min(Profile[z+40],60.+FMath::Lerp(A.Y,B.Y,(z-A.Z)/(B.Z-A.Z)));
                    }
                }
                for(const auto& Vertex:Section->ProcVertexBuffer) {
                    // This panel spans source heights 60 to 160 cm
                    // above the same mortar bed as the parent wall.
                    const double Row=(-110.-Vertex.Position.Z)/7.5;
                    RowError=FMath::Max(RowError,FMath::Abs(Row-Vertex.UV1.Y));
                    const V Major=V(Vertex.Normal).GetAbs();
                    const V P=Vertex.Position;
                    // Parent y runs from -120 to 120. The root
                    // origin is at the left cell's centre, y = -60.
                    const double Run=P.Y-60.,Rise=P.Z+110.;
                    const FVector2D Plane=Major.Z>Major.Y&&Major.Z>Major.X?FVector2D(P.X,Run):
                        Major.Y>Major.X?FVector2D(P.X,Rise):FVector2D(Run,Rise);
                    GrainError=FMath::Max(GrainError,(Plane-FVector2D(Vertex.UV0)*128.).Size());
                    ++Clay;
                }
                continue;
            }
            if(Hull->GetMaterial(k)!=Surface(TEXT("brick"))) continue;
            for(const auto& Vertex:Section->ProcVertexBuffer) {
                const V D=V(Vertex.Position)-V(0.,60.,0.);
                const bool Front=D.X>0.;
                // Project the outer left lip back onto the cut along
                // the ray from its hub. A missing brick must leave a
                // step at a bed on both faces of the same piece.
                const V P=Vertex.Position;
                if(Together&&P.Y<-47.) {
                    const double Z=-60.*P.Z/P.Y;
                    if(FMath::Abs(Z)<49.9) {
                        const double Bed=(110.+Z)/7.5;
                        const int Level=FMath::RoundToInt(Bed);
                        if(Level<8||Level>21||FMath::Abs(FMath::Abs(Bed-Level)-.07)>.001) return false;
                        Loss[int(Front)][Level][int(Bed>Level)]=P.Y+60.;
                        ++Samples[int(Front)];
                    }
                }
                const FVector2D Expected=Front?FVector2D(.5-D.Y/1736.,(300.-D.Z)/410.):FVector2D(D.Y,95.-D.Z)/227.;
                Error=FMath::Max(Error,(FVector2D(Vertex.UV0)-Expected).Size());
                if(FMath::Abs(D.Y)<.001&&FMath::Abs(FMath::Abs(D.X)-12.)<.001) ++Contact[int(Front)];
                Faces+=int(Front);Back+=int(!Front);
                Inside+=int(FMath::Abs(D.Y)>80.&&FMath::Abs(D.X)<11.95);
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Shop lining joined %d faces %d %d clay %d chips %d seam %d %d UV %.7f"),
            int(Together),Faces,Back,Clay,Inside,Contact[0],Contact[1],Error);
        for(int i=8;i<=21;++i) {
            const double A=Loss[0][i][0]-Loss[0][i][1];
            const double B=Loss[1][i][0]-Loss[1][i][1];
            Steps+=int(A*B>0.&&FMath::Min(FMath::Abs(A),FMath::Abs(B))>3.);
        }
        UE_LOG(LogTemp,Display,TEXT("Shop course joined %d error %.7f rows lips %d %d steps %d"),
            int(Together),RowError,Samples[0],Samples[1],Steps);
        UE_LOG(LogTemp,Display,TEXT("Shop grain joined %d error %.7f cm"),int(Together),GrainError);
        if(GrainError>.001) return false;
        if(Together) {
            double Least=DBL_MAX,Most=-DBL_MAX,Mean=0.;
            for(double Cut:Profile) {
                Least=FMath::Min(Least,Cut);
                Most=FMath::Max(Most,Cut);
                Mean+=Cut/UE_ARRAY_COUNT(Profile);
            }
            UE_LOG(LogTemp,Display,TEXT("Shop core recess cm %.4f to %.4f mean %.4f"),Least,Most,Mean);
            if(Least<-.001||Most>Cells[0].CourseHeight()*.5||Most-Least<.5) return false;
        }
        if(Together&&(Samples[0]!=26||Samples[1]!=26||Steps<2)) return false;
        return RowError<.00001&&Error<.00001&&Faces>=4&&Back>=4&&
            (Together?Clay>0&&Inside>0&&Contact[0]>=26&&Contact[1]>=26:Inside==0);
    };
    Valid&=CheckReturnSkin(false);
    Valid&=CheckReturnSkin(true);
    // An extra collinear point is valid. Walking that same rim twice
    // doubles the material and leaves the convex contact unchanged.
    for(bool InLink:{false,true}) {
        FPart Tile=Sill;
        Tile.Center=At(-40.,0.);
        Tile.Size=V(24.,80.,80.);
        Tile.Outline={{0,0},{.5,0},{1,0},{1,1},{0,1}};
        FBrickJoint Bed;
        Bed.Seat=FTransform(Tile.Angle,Tile.Center);
        Bed.Links.Add({Tile,FVector2D(80.,0.),{{0,.125f}}});
        Bed.Place(Tile);
        auto& Piece=InLink?Bed.Links[0].Other:Tile;
        const double Kg=Piece.Kilograms();
        const bool Single=Bed.Fits(Tile);
        const auto Rim=Piece.Outline;
        Piece.Outline.Append(Rim);
        const bool Twice=Bed.Fits(Tile);
        UE_LOG(LogTemp,Display,TEXT("Clay circuit member %d single %d twice %d mass %.3f to %.3f"),
            int(InLink),int(Single),int(Twice),Kg,Piece.Kilograms());
        Valid&=Single&&!Twice&&FMath::Abs(Kg-245.76)<.001&&FMath::Abs(Piece.Kilograms()-2.*Kg)<.001;
    }
    // A wide, chipped second course can be well above the sheet, or
    // both courses can land flush against the same bed on one impulse.
    auto CheckBedPickup=[&](double Tilt,double Yaw,bool Reverse) {
        auto Room=MakeUnique<FStreet>(Pawn);
        Room->Tune=Tune; Room->Materials=Materials; Room->RubbleContact=RubbleContact;
        Room->Asphalt=Asphalt; Room->Wet=0.f;
        ON_SCOPE_EXIT {
            TArray<UPrimitiveComponent*> Clear;
            Room->Parts.GenerateKeyArray(Clear);
            for(auto* Member:Clear) Room->Remove(Member);
            for(auto* PoolMesh:Room->ChipPools) if(PoolMesh) PoolMesh->DestroyComponent();
        };
        FPart Foot=Sill,Head=Sill;
        Foot.Size=V(24.,48.,70.);
        Foot.Outline={{0,0},{1,0},{1,1},{0,1}};
        Head.Size=V(24.,120.,64.);
        Head.Outline={{0,0},{1,0},{1,.75},{.75,1},{0,1}};
        Head.Center=Foot.Center+Up*67.;
        const auto& First=Reverse?Head:Foot;
        FBrickJoint Bed;
        Bed.Seat=FTransform(First.Angle,First.Center);
        Bed.Links.Add({Reverse?Foot:Head,FVector2D(0.,Reverse?-67.:67.),{{0,0.f}}});
        Bed.Place(First);
        auto* Hull=Room->Add(First,V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&Bed);
        if(!Hull||!Asphalt||Hull->GetBodySetup()->AggGeom.ConvexElems.Num()!=2||
           FMath::Abs(Hull->GetMass()-Foot.Kilograms()-Head.Kilograms())>.02) return false;
        // Put the lowest vertex on the road after registration. No
        // narrow-phase slot is needed to displace air under a flat face.
        const Rot Live(Tilt,Yaw,0.);
        Hull->SetWorldLocationAndRotation(Live.RotateVector(V(Tilt<0.?-12.:12.,0.,Reverse?102.:35.)),
            Live,false,nullptr,ETeleportType::TeleportPhysics);
        FHitResult Stop;
        Stop.Component=Asphalt;
        Stop.Location=Stop.ImpactPoint=V::ZeroVector;
        Stop.Normal=Stop.ImpactNormal=Up;
        constexpr double Shock=362674.88;
        Room->DustNoise.Initialize(4613);
        Room->DustFront(V::ZeroVector,Shock,Hull->GetMass());
        auto FreeRing=MoveTemp(Room->Plumes);
        Room->DustNoise.Initialize(4613);
        Room->Contacts.Add({Hull,Stop,Up*Shock,Shock/Hull->GetMass()});
        Room->ProcessContacts(1.f/24.f);
        double Pickup=0.,Full=0.;
        auto Disc=[](const FPlume& P){return UE_DOUBLE_PI*FMath::Square(.5*FPlume::InitialWidth*P.Radius);};
        for(const auto& P:FreeRing) Full+=Disc(P);
        int Jets=0;
        bool Pressure=FreeRing.Num()==3;
        for(const auto& P:Room->Plumes) if(P.Surge>0.f) {
            Pickup+=Disc(P);
            Pressure&=FreeRing.IsValidIndex(Jets)&&P.Velocity.Equals(FreeRing[Jets].Velocity,.001)&&
                P.Surge==FreeRing[Jets].Surge&&P.Grains==FreeRing[Jets].Grains&&P.Roll==FreeRing[Jets].Roll;
            ++Jets;
        }
        // At 30 degrees the lower edge spans 24*cos and the side adds
        // 44*tan. The seam starts above 60 cm. Flat, omit the cut corner.
        const double Square=48.*70.+120.*64.-.5*30.*16.;
        const double Want=Tilt==90.?Square:Tilt==0.?48.*24.:48.*(12.*FMath::Sqrt(3.)+44./FMath::Sqrt(3.));
        UE_LOG(LogTemp,Display,TEXT("Clay pickup pitch %.0f yaw %.0f reverse %d jets %d bed %.3f want %.3f free %.3f pressure %d"),
            Tilt,Yaw,int(Reverse),Jets,Pickup,Want,Full,int(Pressure));
        return Pressure&&Jets==3&&Full>120.*134.&&FMath::Abs(Pickup-Want)<.1;
    };
    for(double Tilt:{0.,30.,-30.,90.}) for(double Yaw:{0.,117.}) for(bool Reverse:{false,true})
        Valid&=CheckBedPickup(Tilt,Yaw,Reverse);

    FPart Order[]={Sill,Jamb};
    Valid&=CheckAssembly(TConstArrayView<FPart>(Order,1));
    Valid&=CheckAssembly(TConstArrayView<FPart>(Order+1,1));
    Valid&=CheckAssembly(Order);
    Swap(Order[0],Order[1]);
    Valid&=CheckAssembly(Order,Send);
    if(Send&&ClayFlight) Valid&=CheckFooting(false,true,true);
    return Valid;
}

bool FStreet::FClayFlight::CheckBedStep(FStreet& Main)
{
    if(!FreeRoom) return false;
    auto& Room=*FreeRoom;
    auto* Pair=FreePair.Get();
    auto* Ball=MortarShot.Get();
    ON_SCOPE_EXIT {
        TArray<UPrimitiveComponent*> Clear;
        Room.Parts.GenerateKeyArray(Clear);
        for(auto* Member:Clear) Room.Remove(Member);
        if(Ball) Room.Remove(Ball);
    };
    auto Ours=[&](UPrimitiveComponent* C){return C&&(C==Pair||C==Ball);};
    Main.Contacts.RemoveAll([&](const FContact& R){return Ours(R.Object)||Ours(R.Hit.GetComponent());});
    if(!Pair||!Ball||!Room.BrickJoints.Contains(Pair)||Room.Parts.Num()!=1) return false;
    const double Mass=Pair->GetMass();
    const V Hub=Pair->GetCenterOfMass();
    // Both bodies have already received the solver impulse. Splitting
    // can exchange momentum between the bricks, never pay it a second time.
    const V P=Pair->GetPhysicsLinearVelocity()*Mass,L=BrickSpinMomentum(Pair);
    double Paid=0.;
    bool Clean=true;
    int Seen=0,Actual=INDEX_NONE;
    Room.Contacts.RemoveAll([&](const FContact& R) {
        const bool Self=R.Object==Pair;
        const auto* Peer=R.Hit.GetComponent();
        if(!Ours(R.Object)&&!Ours(R.Hit.GetComponent())) return true;
        Clean&=Self?Peer==Ball:R.Object==Ball&&Peer==Pair;
        Clean&=(Self?R.Load.Shape:R.Load.Against)==JambId;
        Seen|=Self?1:2;
        if(Self) {
            Actual=R.Load.Shape;
            const double Push=FMath::Abs(R.Impulse|R.Hit.ImpactNormal);
            Paid=FMath::Max(Paid,.00005*Push*FMath::Min(R.Approach,Push/Mass));
        }
        return false;
    });
    const auto& First=Room.Parts.FindChecked(Pair);
    const auto& Bed=Room.BrickJoints.FindChecked(Pair);
    V Contact=First.Center;
    const double Due=FPart::SharedCut(First,Bed.Links[0].Other,0.,Contact)*First.Size.X*First.CourseHeight()*
        Room.Tune.BrickBonds*Room.Tune.BendScale(First)*(1.-Bed.Links[0].Beds[0].Wear);
    if(Clean) Room.ProcessContacts(Main.World->GetDeltaSeconds());
    V MissingP=P,MissingL=L;
    double Released=0.;
    for(const auto& Entry:Room.Parts) {
        auto* Child=Entry.Key;
        Clean&=Child->IsSimulatingPhysics()&&Entry.Value.Kind==FPart::Loose&&Entry.Value.Finish==TEXT("brick");
        const V Momentum=Child->GetPhysicsLinearVelocity()*Child->GetMass();
        Released+=Child->GetMass();
        MissingP-=Momentum;
        MissingL-=BrickSpinMomentum(Child)+((Child->GetCenterOfMass()-Hub)^Momentum);
    }
    UE_LOG(LogTemp,Display,TEXT("Clay bed step shape %d expected %d sides %d clean %d drop %.3f cm work %.2f of %.2f J parts %d mass %.4f residual P %.4f L %.3f"),
        Actual,JambId,Seen,int(Clean),InitialZ-Hub.Z,Paid,Due,Room.Parts.Num(),Released,MissingP.Size(),MissingL.Size());
    return Clean&&Seen==3&&Hub.Z<InitialZ&&Due>0.&&Paid>=Due&&Room.Parts.Num()==2&&Room.BrickJoints.IsEmpty()&&
        FMath::Abs(Released-Mass)<.01&&(P|Axis)<0.&&MissingP.Size()<.0001*P.Size()&&MissingL.Size()<.001*L.Size();
}

void FStreet::ReleaseMember(UPrimitiveComponent* Member,FPart& Piece)
{
    // Keep the registered body and any attached tissue. The same
    // material, fracture threshold and drag apply on checkpoint load.
    Piece.Kind=FPart::Loose;
    if(Piece.Masonry()) {
        if(!Piece.Facing.IsEmpty())
            if(auto* SurfaceMesh=Cast<Skin>(Member)) WallMesh(Piece,SurfaceMesh);
        Member->SetPhysMaterialOverride(RubbleContact.Loose);
        Piece.BendLimit=Tune.BreakingSpeed(Piece);
    }
    SetDebrisDrag(Member,Piece);
    Solid(Member,true,Piece.Kilograms(),MovingCameraResponse(Piece));
    Piece.ContactMass=Member->GetMass();
}

UPrimitiveComponent* FStreet::Add(FPart Part,V Velocity,V Spin,const FDisplay* SavedDisplay,FStockForm* Form,Skin* PreparedWall,
    const FBrickJoint* Joint)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_Add);
    const bool Bird=Part.Kind==FPart::Bird;
    const bool Meat=Part.Kind==FPart::Meat;
    const bool Carcass=Meat&&(Part.Finish==TEXT("rat")||Part.Finish==TEXT("cat")||Part.Finish==TEXT("dog"));
    const bool Moving=Meat||Part.Kind==FPart::Loose||Part.Kind==FPart::FallingSpan;
    const bool Stain=Part.Kind==FPart::Stain;
    const bool Crown=Part.Finish==TEXT("bark")||Part.Finish==TEXT("bough")||
        (Part.Kind==FPart::Timber&&Part.Finish==TEXT("log"));
    const bool Hydrant=Part.Finish==TEXT("hydrant");
    const bool Tank=Part.Finish==TEXT("cistern");
    const bool Bin=Part.Finish==TEXT("ph_bin")||Part.Finish==TEXT("ph_rustbin");
    const bool IronLid=Part.Finish==TEXT("sewerIron");
    const bool Wood=Crown||Part.Finish==TEXT("log");
    FString ShapeName=((Meat&&!Carcass)||Bird)?TEXT("Sphere"):(Tank||Bin||Wood||IronLid||Part.Finish==TEXT("tankLid"))?TEXT("Cylinder"):TEXT("Cube");
    const bool Product=Part.Product();
    if(Meat&&Part.Finish==TEXT("sinew")) ShapeName=TEXT("Cylinder");
    const bool LampHead=Part.Finish==TEXT("lampHead");
    if(Part.Kind==FPart::Wall&&Part.Outline.IsEmpty()) Part.Outline={{0,0},{1,0},{1,1},{0,1}};
    const bool Limb=Part.DetachedLeg();
    const bool Morsel=Meat&&!Carcass&&!Limb&&Part.Finish!=TEXT("sinew");
    const bool Furnished=Part.Furnished();
    UPrimitiveComponent* M;
    if(Joint) {
        if(PreparedWall||!Joint->Fits(Part)) return nullptr;
        TArray<FPart,TInlineAllocator<4>> Course;
        Course.Add(Part);
        for(const auto& Link:Joint->Links) Course.Add(Link.Other);
        M=WallMesh(Part,nullptr,nullptr,Course);
    } else if(PreparedWall) {
        check(!PreparedWall->IsRegistered()&&((Part.Kind==FPart::Hanging&&Part.HasWindows())||LoosePrism(Part)));
        M=PreparedWall;
    } else if(Morsel) {
        // Build one rigid hull from the rest cut in centimetres. Its
        // silhouette, axis of rotation and eating scale now follow the
        // same points as the compliant surface.
        auto* Flesh=NewObject<Skin>(Pawn);
        Flesh->SetMobility(EComponentMobility::Movable);
        Flesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Flesh->SetWorldLocationAndRotation(Part.Center,Part.Angle);
        Flesh->bUseComplexAsSimpleCollision=false;
        const bool Feathered=Part.Finish==TEXT("cut")&&Part.Facing==TEXT("bird");
        FBox BirdShape(ForceInit),HeadShape(ForceInit);
        if(Feathered) {
            const auto& BirdScan=LoadScan(TEXT("bird"))[0];
            for(int i=0;i<BirdScan.P.Num();++i) {
                BirdShape+=BirdScan.P[i];
                if(BirdScan.Bones[i].R==1) HeadShape+=BirdScan.P[i];
            }
        }
        const auto& Scan=LoadScan(TEXT("morsel"))[0];
        const V Span=Part.MorselScale();
        TArray<V> P=Scan.P,N=Scan.N;
        auto Tangents=Scan.Tangents;
        for(V& At:P) At*=Span;
        for(V& Axis:N) Axis=(Axis/Span).GetSafeNormal();
        for(auto& T:Tangents) T.TangentX=(T.TangentX*Span).GetSafeNormal();
        // Keep the original rigid cut, including order of support points.
        TArray<V> Extremes;
        for(int Pitch=-90;Pitch<=90;Pitch+=18) for(int Yaw=0;Yaw<360;Yaw+=18) {
            const V Axis=Rot(Pitch,Yaw,0.).Vector();
            V Best=P[0];
            for(const V& At:P) if((At|Axis)>(Best|Axis)) Best=At;
            Extremes.AddUnique(Best);
        }
        TArray<FVector2D> FeatherUV;
        if(Feathered) {
            const FQuat WingFrame=FQuat(Part.UV.R,Part.UV.G,Part.UV.B,Part.UV.A).GetNormalized();
            FBox WingBounds(ForceInit);
            for(const V& At:P) WingBounds+=WingFrame.UnrotateVector(At);
            const V WingSpan=WingBounds.GetSize();
            const double HeightScale=WingSpan.Z/BirdShape.GetSize().Z;
            const double NeckBase=WingBounds.Min.Z+(HeadShape.Min.Z-BirdShape.Min.Z)*HeightScale;
            const double NeckRise=HeadShape.GetExtent().Z*HeightScale;
            FBox CrownBand(ForceInit);
            FeatherUV.Reserve(P.Num());
            for(const V& At:P) {
                const V InWing=WingFrame.UnrotateVector(At);
                if(InWing.Z>=NeckBase) CrownBand+=InWing;
                const V WingAt=(InWing-WingBounds.GetCenter())/WingBounds.GetExtent();
                // Fold both sides about the spine. The two bars lie
                // inside the wing island (58..238, 126..164) of the 512 atlas.
                const double FoldAngle=FMath::Atan2(WingAt.Z,FMath::Abs(WingAt.Y));
                FeatherUV.Emplace((148.-90.*WingAt.X)/512.,(145.-38.*FoldAngle/PI)/512.);
            }
            // The folded neck is narrower and stands forward of the chest.
            // Use the head joint of the living sculpt. Extend each section
            // vertically by its reciprocal narrowing, leaving the breast
            // below the joint alone. The local volume factor is one.
            const double AlongScale=WingSpan.X/BirdShape.GetSize().X;
            const double AimX=WingBounds.GetCenter().X+(HeadShape.GetCenter().X-BirdShape.GetCenter().X)*AlongScale;
            const double WasX=CrownBand.GetCenter().X;
            const double Gain=CrownBand.GetSize().X/(HeadShape.GetSize().X*AlongScale)-1.;
            for(int i=0;i<P.Num();++i) {
                const V At=WingFrame.UnrotateVector(P[i]);
                if(At.Z<=NeckBase) continue;
                const double T=FMath::Min(1.,(At.Z-NeckBase)/NeckRise);
                const double Blend=T*T*(3.-2.*T);
                const double Rise=NeckRise*T*T*T*(1.-.5*T)+FMath::Max(0.,At.Z-NeckBase-NeckRise);
                const double Stretch=1.+Gain*Blend;
                P[i]=WingFrame.RotateVector(V((At.X-WasX*Blend)/Stretch+AimX*Blend,At.Y,At.Z+Gain*Rise));
                const double Slope=6.*T*(1.-T)/NeckRise*(AimX-(WasX+Gain*At.X)/(Stretch*Stretch));
                const V Axis=WingFrame.UnrotateVector(N[i]);
                const V Fibre=WingFrame.UnrotateVector(Tangents[i].TangentX);
                N[i]=WingFrame.RotateVector(V(Axis.X*Stretch,Axis.Y,Axis.Z/Stretch-Slope*Axis.X)).GetSafeNormal();
                Tangents[i].TangentX=WingFrame.RotateVector(V(Fibre.X/Stretch+Slope*Fibre.Z,Fibre.Y,Fibre.Z*Stretch)).GetSafeNormal();
            }
        }
        Flesh->CreateMeshSection(0,P,Scan.Index,N,Feathered?FeatherUV:Scan.UV,Scan.Grain,{},{},{},Tangents,false);
        Flesh->SetMaterial(0,Surface(Feathered?Part.Facing:Part.Finish==TEXT("graft")?Part.Finish:TEXT("cut")));
        Flesh->AddCollisionConvexMesh(Extremes);
        M=Flesh;
    } else if(Part.Kind==FPart::Prey||Carcass||Furnished) {
        auto* Hull=NewObject<Skin>(Pawn);
        Hull->SetMobility(EComponentMobility::Movable);
        Hull->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Hull->SetWorldLocationAndRotation(Part.Center,Part.Angle);
        Hull->bUseComplexAsSimpleCollision=false;
        if(Furnished) DressFixture(Hull,Part);
        else FitAnimal(Hull,Part);
        M=Hull;
    } else if(Part.Finish==TEXT("balustrade")) {
        TArray<FPart,TInlineAllocator<10>> Steel;
        double Kg=0.;
        FBalustrade::Bars(Part.Center,Part.Angle,[&](V At,V Size) {
            FPart& Bar=Steel.Add_GetRef(Part);
            Bar.Finish=TEXT("wroughtIron");
            Bar.Center=At;
            Bar.Size=Size;
            Bar.BulkDensity=FPart::HollowSteel;
            Bar.Outline={{0,0},{1,0},{1,1},{0,1}};
            Kg+=Bar.Kilograms();
        });
        Part.BulkDensity=Kg/(Part.Size.X*Part.Area());
        M=WallMesh(Part,nullptr,nullptr,Steel);
    } else if(Part.ShopSign()) M=SignMesh(Part);
    else if(Part.CanopyRail()) M=PrepareShape(TEXT("Cylinder"),TEXT("iron"),Part.Center,Part.Size,Part.Angle);
    else if(Part.Soffit()) M=PrepareShape(TEXT("Cube"),TEXT("iron"),Part.Center,Part.Size,Part.Angle);
    else if(Part.RoundShaft()&&Part.Outline.IsEmpty()) {
        // The saved iron and rubber keys describe mass and wire joints.
        // Keep the exterior material on release and on checkpoint load.
        M=PrepareShape(TEXT("Cylinder"),Part.Finish==TEXT("rubber")?TEXT("cableJacket"):TEXT("mastIron"),
            Part.Center,Part.Size,Part.Angle);
    } else if(Part.FireEscape()||LampHead) {
        auto* Iron=NewObject<Mesh>(Pawn);
        Iron->SetMobility(EComponentMobility::Movable);
        Iron->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        auto* Steel=Asset<UStaticMesh>(LampHead?TEXT("/Game/Street/LampHead"):TEXT("/Game/Street/")+Part.Finish);
        Iron->SetStaticMesh(Steel);
        Iron->SetMaterial(0,Surface(LampHead?TEXT("iron"):TEXT("wroughtIron")));
        Iron->SetWorldLocationAndRotation(Part.Center,Part.Angle);
        Part.Size=Steel->GetBoundingBox().GetSize();
        M=Iron;
    } else M=Part.RollingDoor()?static_cast<UPrimitiveComponent*>(DoorMesh(Part,true)):Hydrant?static_cast<UPrimitiveComponent*>(FitHydrant(Part)):Crown?StreetTree(Part):(Part.IsAwning()||Part.FoldedCanvas())?AwningMesh(Part):Product?FitProduct(Part,nullptr,Form):Part.Finish==TEXT("cisternPlate")?VesselSkin(Part):Part.Finish==TEXT("roofTank")?WaterTower(Part):Limb?SeveredLimb(Part):Stain?Spill(Part):Part.Outline.IsEmpty()?
        static_cast<UPrimitiveComponent*>(PrepareShape(ShapeName,Part.Finish,Part.Center,Part.Size,Part.Angle)):WallMesh(Part);
    if(Part.Kind==FPart::Floor&&Part.Outline.IsEmpty()&&Sites.IsValidIndex(Part.Site)) {
        // The hole looks into the actual unlit storey. Keep the deck
        // inside that room rough and the weather surface on the roof.
        if(Sites[Part.Site].IsRoof(Part)) M->SetMaterial(0,Surface(Sites[Part.Site].RoofSurface));
        else if(Part.Finish==TEXT("cement")) M->SetMaterial(0,Surface(TEXT("ph_slab")));
    }
    if(Part.Kind==FPart::Loose&&Part.Finish==TEXT("roofVent")&&Part.Size.GetMin()>4.) {
        // The cover and deck have separated. Give the heat exchanger open
        // channels instead of the dark reverse faces of a sealed cube.
        // The two possible cuts run between the four 62 x 57 cm banks.
        const int Across=Part.Size.X>62. ? 2 : 1;
        const int Rows=Part.Size.Y>57. ? 2 : 1;
        const V Cell=Part.Size/V(Across,Rows,1.);
        TArray<FTransform> Fins;
        Fins.Reserve(13*Across*Rows);
        for(int x=0;x<Across;++x) for(int y=0;y<Rows;++y) {
            const V Hub=V(x+.5,y+.5,.5)*Cell-Part.Size*.5;
            // Folded blades join the two pairs of retaining rails. Keep
            // the same mass and solid bearing profile as the bolted unit.
            for(int i=0;i<=8;++i)
                Fins.Emplace(FQuat::Identity,Hub+V(0,(i/8.-.5)*(Cell.Y-1.5),0),V(Cell.X-4.,1.5,Cell.Z)/100.);
            for(int Face:{-1,1}) for(int End:{-1,1})
                Fins.Emplace(FQuat::Identity,Hub+V(Face*(Cell.X*.5-1.),0,End*(Cell.Z*.5-1.5)),V(2.,Cell.Y,3.)/100.);
        }
        auto* Bank=Component<Batch>();
        Bank->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Bank->SetStaticMesh(Asset<UStaticMesh>(TEXT("/Game/Street/StreetCube")));
        Bank->SetMaterial(0,M->GetMaterial(0));
        Bank->SetWorldTransform(FTransform(Part.Angle,Part.Center));
        Bank->AddInstances(Fins,false,false,false);
        M->SetVisibility(false);
        Bank->AttachToComponent(M,FAttachmentTransformRules::KeepWorldTransform);
    }
    if(Bin||IronLid||Part.Finish==TEXT("ph_sack")) {
        const TCHAR* Key=!Bin?TEXT("Sack"):Part.Finish==TEXT("ph_bin")?TEXT("Bin"):TEXT("Rustbin");
        auto* ModelAsset=IronLid?Manholes->GetStaticMesh().Get():Asset<UStaticMesh>(FString(TEXT("/Game/Street/MB_"))+Key);
        auto* Prop=Component<Mesh>();
        Prop->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Prop->SetStaticMesh(ModelAsset);
        Prop->SetMaterial(0,Surface(Part.Finish));
        const FBox Bounds=ModelAsset->GetBoundingBox();
        const V Offset=IronLid?Part.Angle.RotateVector(Bounds.GetCenter()):V::ZeroVector;
        Prop->SetWorldTransform(FTransform(Part.Angle,Part.Center-Offset,IronLid?V::OneVector:Part.Size/Bounds.GetSize()));
        M->SetVisibility(false);
        Prop->AttachToComponent(M,FAttachmentTransformRules::KeepWorldTransform);
    }
    if(Part.Kind==FPart::Prey||Carcass) {
        HuntTarget=M;
        M->SetVisibility(false);
        auto* Pelage=Model(Part.Finish,Part.Center-Part.Angle.RotateVector(Up)*Part.Size.Z*.5,Part.Size.Z);
        Pelage->SetWorldRotation(Part.Angle);
        Pelage->AttachToComponent(M,FAttachmentTransformRules::KeepWorldTransform);
    }
    if(Bird) {
        M->SetVisibility(false);
        auto* Plumage=Model(TEXT("bird"),Part.Center-Up*Part.Size.Z*.5,Part.Size.Z);
        Plumage->SetWorldRotation(Part.Angle);
        Plumage->AttachToComponent(M,FAttachmentTransformRules::KeepWorldTransform);
    }
    if(Meat&&!Limb&&!Carcass&&!Morsel) {
        M->SetVisibility(false);
        auto* Tissue=Model(TEXT("morsel"),Part.Center,1);
        Tissue->SetWorldTransform(FTransform(Part.Angle,Part.Center,Part.MorselScale()));
        Tissue->AttachToComponent(M,FAttachmentTransformRules::KeepWorldTransform);
    }
    // Mass follows the actual projected area. A bevel or a triangular lip
    // must not hit like the solid rectangular block that encloses it.
    if(Part.Kind==FPart::Wall&&Part.Glazing()&&
       Part.UV.B<.5f&&Part.UV.B+Part.UV.R>.5f&&Part.Size.Y>400) {
        for(int Side:{-1,1}) {
            auto* Handle=Shape(TEXT("Cube"),TEXT("iron"),Part.Center+Part.Angle.RotateVector(V(21,24*Side,-18)),V(20,5,67),Part.Angle);
            Handle->AttachToComponent(M,FAttachmentTransformRules::KeepWorldTransform);
        }
    }
    const bool Display=Part.Finish==TEXT("display");
    if(Display) FitDisplay(M,Part,SavedDisplay);
    if(Part.Soffit()&&Part.UV.B>=1&&Part.UV.B<=3) {
        const V Offset(FPart::SoffitTubeOffset,(Part.UV.B-2.)*48.5,-9.);
        const TCHAR* LitDiffuser=Sites.IsValidIndex(Part.Site)?Sites[Part.Site].Diffuser():TEXT("lamp");
        auto* Diffuser=Shape(TEXT("Cube"),Part.Kind==FPart::Prop?LitDiffuser:TEXT("streetLensOff"),
            Part.Center+Part.Angle.RotateVector(Offset),V(7,158,4),Part.Angle);
        Diffuser->AttachToComponent(M,FAttachmentTransformRules::KeepWorldTransform);
    }
    if(Part.Finish==TEXT("lampHead")) {
        auto* Glass=Shape(TEXT("Sphere"),TEXT("streetLensOff"),Part.Center-Part.Angle.RotateVector(Up*7.5),V(30,53,11),Part.Angle);
        Glass->AttachToComponent(M,FAttachmentTransformRules::KeepWorldTransform);
    }
    if(Tank) FitTank(M,Part);
    if(Stain&&Part.Wear<1.f) Fresh.Add(M);
    double Fixture=Display?Displays.FindChecked(M).Mass:FixtureMass(Part,Tune);
    if(!Product&&Part.Finish.StartsWith(TEXT("stock"))) Fixture=2.f; // legacy cartons
    // The wrist needs the fixture's mass on the step before unbolting,
    // when the fixed body has no dynamic mass in Chaos.
    if(Part.Kind==FPart::Prop) {
        Part.ContactMass=Fixture;
        if(Part.CanopyFitting()) M->SetNotifyRigidBodyCollision(true);
    }
    if(Product) M->SetPhysMaterialOverride(StockContact);
    if(Part.Kind==FPart::Road) M->SetPhysMaterialOverride(Pavement);
    if((Part.Kind==FPart::Loose||Part.Kind==FPart::FallingSpan)&&Part.Masonry())
        M->SetPhysMaterialOverride(Joint?RubbleContact.Bonded:RubbleContact.Loose);
    if(!Stain) {
        const double Start=FPlatformTime::Seconds();
        // Install the final filter, drag and separation limit before
        // registration. A thin wire still blocks bodies and the tendon.
        if(Moving) SetDebrisDrag(M,Part);
        double Kg=Meat?FMath::Max(Part.Food,.08f):Fixture>0?Fixture:Part.Kilograms();
        if(Joint) for(const auto& Link:Joint->Links) Kg+=Link.Other.Kilograms();
        Part.QuietFrames=0;
        Part.QuietGravity=0.f;
        // Pending release impulses can still launch a stationary child.
        // Keep the new hull protected until its first velocity is known.
        Solid(M,Moving,Kg,Moving?MovingCameraResponse(Part):ECR_Block);
        if(Joint) {
            auto& Registered=BrickJoints.Add(M,*Joint);
            if(!Registered.Bind(CastChecked<Skin>(M))) {
                BrickJoints.Remove(M);
                RigidReceivers.Remove(M);
                M->DestroyComponent();
                return nullptr;
            }
        }
        if(Stress&&!Part.Outline.IsEmpty()) Cost.RenderMesh+=FPlatformTime::Seconds()-Start;
    }
    if(Moving) {
        Part.ContactMass=M->GetMass();
        if(Part.Kind==FPart::Loose) {
            LooseMassTotal+=Part.ContactMass;
            if(Part.Masonry()) FreshStone.Add(M);
        }
        Part.BendLimit=Tune.BreakingSpeed(Part);
        M->SetPhysicsLinearVelocity(Velocity);
        M->SetPhysicsAngularVelocityInRadians(Spin);
        if(Meat) M->SetPhysMaterialOverride(FleshContact);
    }
    // The workroom over a shop has its own ceiling fixture. Attach it
    // to the intact slab so punching out the ceiling also kills the
    // light. Loading a broken floor cannot bring it back.
    if(Part.Kind==FPart::Floor&&Part.Finish==TEXT("cement")&&Part.Outline.IsEmpty()&&
       Sites.IsValidIndex(Part.Site)&&Sites[Part.Site].Front.EndsWith(TEXT("_pane"))) {
        const auto& Site=Sites[Part.Site];
        const double Level=Part.Center.Z-Site.Center.Z;
        if(FMath::IsNearlyEqual(Level,410.+940./3.,.1)) {
            const V StreetSide(FMath::Sign(Site.Center.X-(FMath::FloorToDouble(Site.Center.X/CityBlockCm)+.5)*CityBlockCm),
                FMath::Sign(Site.Center.Y-(FMath::FloorToDouble(Site.Center.Y/CityBlockCm)+.5)*CityBlockCm),0.);
            const V Housing=Part.Center+StreetSide*235.-Up*(Part.Size.Z*.5+9.);
            auto* Ballast=Shape(TEXT("Cube"),TEXT("iron"),Housing,V(147,24,16));
            Ballast->AttachToComponent(M,FAttachmentTransformRules::KeepWorldTransform);
            auto* Tube=Component<UPointLightComponent>();
            Tube->SetWorldLocationAndRotation(Housing-Up*18.,FRotationMatrix::MakeFromZ(V::ForwardVector).Rotator());
            Tube->SetSourceLength(126.);
            Tube->SetSourceRadius(5.);
            Tube->SetLightColor(FLinearColor(1.f,.661f,.398f));
            Tube->SetIntensityUnits(ELightUnits::Lumens);
            Tube->SetIntensity(1470.f);
            Tube->ContactShadowLengthInWS=true;
            Tube->ContactShadowLength=39.f;
            Tube->SetAttenuationRadius(986.f);
            Tube->SetCastShadows(true);
            Tube->SetVolumetricScatteringIntensity(.53f);
            Tube->AttachToComponent(M,FAttachmentTransformRules::KeepWorldTransform);
            auto* Diffuser=Shape(TEXT("Cube"),TEXT("lamp"),Housing-Up*10.,V(136,19,5));
            Diffuser->SetCastShadow(false);
            Diffuser->AttachToComponent(Tube,FAttachmentTransformRules::KeepWorldTransform);
        }
    }
    if(!Moving&&!Stain) for(auto& Stream:Bursts) Stream.Invalidate(M->Bounds.GetBox());
    Parts.Add(M,Part);
    if(Part.Kind==FPart::Loose&&Part.BulkDensity>0.&&Part.Size.X==Part.Size.Y&&Part.Finish==TEXT("rubber"))
        RigidReceivers.FindChecked(M).Cable=true;
    if(Carcass) LoadTissue(M,Part.Center,Up,0.);
    if(Moving&&Part.FabricCanopy()) LoadCanvas(M,Part.Center,V::ZeroVector);
    if(Part.MimicLife>0) Mimics.Add(M);
    return M;
}

void FStreet::Remove(UPrimitiveComponent* Object)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_Remove);
    if(!Object->IsSimulatingPhysics()&&Object->IsCollisionEnabled())
        for(auto& Stream:Bursts) Stream.Invalidate(Object->Bounds.GetBox());
    if(Held==Object) {
        Held=nullptr;
        GripLoss=EGripLoss::Lost;
    }
    if(Anchor==Object) FFractureBond::Release(*this);
    if(!WireJoints.IsEmpty()) {
        const auto* Removed=Parts.Find(Object);
        if(Removed&&Removed->Finish==TEXT("rubber")) UnlinkWire(Object);
    }
    Reinforcement.Remove(Object);
    BrickJoints.Remove(Object);
    CanvasMotion.Remove(Object);
    Offcuts.Remove(Object);
    Displays.Remove(Object);
    Fresh.RemoveSingleSwap(Object);
    Drying.RemoveSingleSwap(Object);
    Mimics.RemoveSingleSwap(Object);
    SettledPieces.Remove(Object);
    Parts.Remove(Object);
    TArray<USceneComponent*> Children;
    Object->GetChildrenComponents(true,Children);
    for(auto* Child:Children) {
        if(auto* MeshChild=Cast<UPrimitiveComponent>(Child)) {
            const auto* Deposit=Parts.Find(MeshChild);
            if(Deposit&&Deposit->Kind==FPart::Stain) {
                Fresh.RemoveSingleSwap(MeshChild);
                Drying.RemoveSingleSwap(MeshChild);
                SettledPieces.Remove(MeshChild);
                Parts.Remove(MeshChild);
            }
        }
        Child->DestroyComponent();
    }
    Object->DestroyComponent();
    Dirty=true;
}

// A roof can change from an instance to a slab and then to cut plates
// in one landing. Follow a planted toe only where its own support
// survived. A loose plug under that toe must earn a new contact.
void FDeckCut::RetainDeckTreads(FStreet& Street,TConstArrayView<UPrimitiveComponent*> Standing) const
{
    if(Former.IsExplicitlyNull()) return;
    for(auto* G:{&Street.Player,&Street.Rival,&Street.Scout}) {
        for(auto& Sole:G->Plants) {
            const int i=Sole.Index;
            if(Sole.Instance!=Slot||!Sole.Floor.HasSameIndexAndSerialNumber(Former)||
               !G->Feet.IsValidIndex(i)) continue;
            auto* Pad=G->UsesPads()&&i>=6&&i<10?&G->Pads[i-6]:nullptr;
            auto* Leg=!G->UsesPads()&&G->LimbState.IsValidIndex(i)?&G->LimbState[i]:nullptr;
            if(Pad) {
                if(Pad->Instance!=Slot||!Pad->Support.HasSameIndexAndSerialNumber(Former)) continue;
            } else if(!Leg||Leg->Instance!=Slot||!Leg->Anchor.HasSameIndexAndSerialNumber(Former)) continue;
            const auto Contact=Street.Trace(Sole.Point+Sole.Normal*.5,Sole.Point-Sole.Normal*.5,0.f,G->Body);
            auto* Plate=Contact.GetComponent();
            FTransform Basis;
            if(!Contact.IsValidBlockingHit()||!Plate||!Standing.Contains(Plate)||Plate->IsSimulatingPhysics()||
               (Contact.ImpactNormal|Sole.Normal)<.98||V::DistSquared(Contact.ImpactPoint,Sole.Point)>.25*.25||
               !AttachmentFrame(Plate,Contact.Item,Basis)) {
                // A road tile can still be valid 61 cm below the cut.
                // The old print cannot ride it through the new opening.
                if(Pad) Pad->Support.Reset();
                else Leg->Anchor.Reset();
                Sole.Floor.Reset();
                G->SupportMask&=~(1<<i);
                continue;
            }
            if(Pad) {
                Pad->Local=Basis.InverseTransformPosition(Source.TransformPosition(Pad->Local));
                Pad->FootAxis=Basis.InverseTransformVectorNoScale(Source.TransformVectorNoScale(Pad->FootAxis));
                Pad->Support=Plate;
                Pad->Instance=Contact.Item;
            } else if(!Leg->Seat(Plate,Contact.Item,G->Feet[i],Contact.ImpactNormal,Leg->ToeAxis)) continue;
            Sole.Floor=Plate;
            Sole.Instance=Contact.Item;
            Sole.Point=Contact.ImpactPoint;
            Sole.Normal=Contact.ImpactNormal;
            Sole.LocalPoint=Basis.InverseTransformPosition(Sole.Point);
            Sole.LocalNormal=Basis.InverseTransformVectorNoScale(Sole.Normal);
        }
    }
}

void FStreet::OpenBuilding(int Index)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_OpenBuilding);
    FSite& B=Sites[Index];
    if(B.Open) return;
    UE_LOG(LogTemp,Display,TEXT("Resolved members at site %d"),Index);
    const FFractureBond EnvelopeBond(*this,Anchor);
    FDeckCut RoofCut;
    if(B.Instances.IsValidIndex(B.RoofBegin)) {
        const auto& Roof=B.Instances[B.RoofBegin];
        RoofCut=FDeckCut(Roof.Key,Roof.Value);
    }
    B.Resolve();
    FPart P; P.Site=Index;
    for(int s=0;s<4;s++) {
        P.Angle=Rot(0,90*s,0);
        V Axis=P.Angle.Vector();
        P.Kind=FPart::Wall;
        // Only the two street elevations carry a glazed shopfront. The
        // party walls against the neighbouring buildings are solid masonry.
        V BlockCenter((FMath::FloorToDouble(B.Center.X/CityBlockCm)+.5)*CityBlockCm,
                      (FMath::FloorToDouble(B.Center.Y/CityBlockCm)+.5)*CityBlockCm,0);
        auto Outside=[&](V Normal){return ((B.Center-BlockCenter)|Normal)>0.;};
        const bool StreetFace=Outside(Axis);
        const bool Garage=B.Front.StartsWith(TEXT("repair"));
        const bool Shop=B.Front.EndsWith(TEXT("_pane"));
        const V Along=Up^Axis;
        auto Thickness=[&](V Normal,double Base) {
            return Shop&&Base<286.&&Outside(Normal)?5.:24.;
        };
        P.Finish=StreetFace?B.Front:TEXT("brick");
        // The transom and the return around the door carry separate loads.
        auto Bay=[&](double Start,double End,double Low,double High,double Recess) {
            // Meet the neighbouring wall at its inside or outside face.
            // Both garage flanks rise from the pavement to the ceiling.
            const double Gauge=Thickness(Axis,Low);
            const double Bed=Garage?0.:Low;
            const double Lap=Start==-868. ? .5*Thickness(-Along,Bed) : 0.;
            if(End==868.) End+=.5*Thickness(Along,Bed);
            // A clipped pane would count as an already fractured shard.
            if(Shop) Start+=Lap;
            const double Width=End-Start;
            P.Center=B.Center+Axis*(868-Recess)+Along*((Start+End)/2)+Up*((Low+High)/2);
            P.Size=V(Gauge,Width,High-Low);
            P.UV=FLinearColor(Width/FShopElevation::Width,(High-Low)/FShopElevation::Height,
                .5+Start/FShopElevation::Width,1.-High/FShopElevation::Height);
            // Clip in the authored texture frame. This keeps the door,
            // fixtures and paint at their existing world coordinates.
            if(!Shop&&Lap>0.) P.Outline={{Lap/Width,0},{1,0},{1,1},{Lap/Width,1}};
            Add(P);
            P.Outline.Reset();
        };
        if(StreetFace&&Garage) {
            FPart Sheet=B.GarageDoor(Axis);Sheet.Site=Index;
            Add(Sheet);
            const double Low=Sheet.Center.Z-B.Center.Z-.5*Sheet.Size.Z;
            Bay(-868,-90,0,410,0);
            Bay(800,868,0,410,0);
            Bay(-90,800,0,Low,0);
            Bay(-90,800,Low+Sheet.Size.Z,410,0);
        } else if(StreetFace) {
            Bay(-868,-231,0,286,0);
            Bay(-231,231,0,286,14);
            Bay(231,868,0,286,0);
            Bay(-868,868,286,410,0);
        } else if(Shop&&!Garage) {
            // The adjacent display steps from 5 to 24 cm at the transom.
            Bay(-868,868,0,286,0);
            Bay(-868,868,286,410,0);
        } else Bay(-868,868,0,410,0);
        int Levels=FMath::RoundToInt32((B.Size.Z-410)*3/940);
        double Rise=(B.Size.Z-410)/Levels;
        // Until the first strike or loss of bearing, one solid storey
        // covers all its windows. Adjacent floors share the sloping bed.
        const double Width=1670.,Height=Rise*Levels;
        auto Bed=[&](int Floor) {
            FRandomStream Course(Index*17317+s*13731+Floor*1471);
            const double Left=Course.FRandRange(-42,42);
            const double Right=Course.FRandRange(-42,42);
            const double Z=Floor*Rise;
            return Floor==0||Floor==Levels?FVector2D(Z,Z):FVector2D(Z+Left,Z+Right);
        };
        for(int Floor=0;Floor<Levels;Floor++) {
            const FVector2D Bottom=Bed(Floor),Top=Bed(Floor+1);
            P.Outline={{0,Bottom.X},{Width,Bottom.Y},{Width,Top.Y},{0,Top.X}};
            const FBox2D Bounds(P.Outline);
            const auto Mid=Bounds.GetCenter(),Span=Bounds.GetSize();
            for(auto& Node:P.Outline) Node=(Node-Bounds.Min)/Span;
            P.UV=FLinearColor(1.,Span.Y/Height,0.,1.-Bounds.Max.Y/Height);
            P.Center=B.Center+Axis*858+Up*(410+Mid.Y);
            P.Size=V(44,Span.X,Span.Y);
            P.Finish=B.Top; Add(P);
        }
        P.Outline.Reset();
        P.UV=FLinearColor(1,1,0,0);
        P.Kind=FPart::Column;
        P.Center=B.Center+Axis*611+(Up^Axis)*611+Up*199;
        P.Finish=TEXT("cement"); P.Size=V(56,56,398);Add(P);
    }
    P.Kind=FPart::Floor;
    P.Finish=TEXT("iron");
    // End plates bear against the inside faces of two 56 cm columns.
    // Keep 1 cm clearance at each end and below the first slab. If a
    // girder intersects a support, depenetration can wreck the whole block.
    P.Size=V(2*(611-28-1),23,26);
    for(int s=0;s<4;s++) {
        P.Angle=Rot(0,90*s,0);
        P.Center=B.Center+(Up^P.Angle.Vector())*611+Up*384.5;
        Add(P);
    }
    P.Finish=TEXT("cement");P.Size=V(1668,1668,23);
    for(double Z=410;Z<B.Size.Z;Z+=313.333334) {
        P.Center=B.Center+Up*Z;Add(P);
    }
    P.Angle=Rot(0,B.RoofYaw,0);
    // Keep the 23 cm slab flush with the original 12 cm wearing
    // course and the hardware bolted to that surface.
    P.Center=B.Center+Up*(B.Size.Z+12.-P.Size.Z*.5);
    auto* Deck=Add(P);
    RoofCut.RetainDeckTreads(*this,MakeArrayView(&Deck,1));
    int Storeys=FMath::RoundToInt32((B.Size.Z-410)*3/940);
    BuildFrame(Index,Storeys,(B.Size.Z-410)/Storeys);
    if(B.Front.EndsWith(TEXT("_pane"))) Furnish(Index);
    EnvelopeBond.TransferRetired(*this,[&](const FPart& Piece) {
        return Piece.Site==Index&&(Piece.Kind==FPart::Wall||B.IsRoof(Piece)||Piece.Soffit()||Piece.ShopSign());
    });
    Dirty=true;
}

void FStreet::Collapse(int Index)
{
    if(Index<0) return;
    TArray<V> Supports;
    TArray<UPrimitiveComponent*> Falling;
    for(auto& [Object,P]:Parts) if(P.Site==Index) {
        if(P.Kind==FPart::Column) Supports.Add(Flat(P.Center-Sites[Index].Center));
        if(P.Kind==FPart::Floor||P.Kind==FPart::Wall||P.Kind==FPart::Column) Falling.Add(Object);
    }
    // The upper floors are symmetric about the foundation centre. Two
    // opposite columns can carry it. Two on one side leave it cantilevered.
    UE_LOG(LogTemp,Display,TEXT("Site %d has %d remaining columns"),Index,Supports.Num());
    if(Supports.Num()>=3) return;
    if(Supports.Num()==2) {
        V Bearing=FMath::ClosestPointOnSegment(V::ZeroVector,Supports[0],Supports[1]);
        if(Bearing.Size2D()<=28) return;
    }
    Incident(Sites[Index].Center,true);
    if(Time>=NextFailure&&V::Dist2D(Player.Pos(),Sites[Index].Center)<CityBlockCm) {
        ImpactPause(.14f,.22f);
        FailureBeat=Tune.FailureBeatSeconds;
        NextFailure=Time+2.f;
    }
    UE_LOG(LogTemp,Display,TEXT("Gravity released %d members at site %d"),Falling.Num(),Index);
    Sites[Index].ClearTrim(false);
    if(Time>=FallUntil&&V::Dist2D(Player.Pos(),Sites[Index].Center)<1450) {
        FallCenter=Sites[Index].Center;
        FallStart=Time;
        FallUntil=Time+5.25f;
        Cascade=V::ZeroVector;
    } else if(Time<FallUntil&&V::Dist2D(FallCenter,Sites[Index].Center)<3000) {
        FallUntil=Time+4.37f;
        // Hold the original junction and gradually widen to follow the
        // next loss of support. No cut to a different intersection.
        Cascade=FMath::Lerp(Cascade,Flat(Sites[Index].Center-FallCenter),.46);
    }
    PowerOff(Index);
    DropSignals(Sites[Index].Center,false);
    // Support loss sheds mortar at the remaining bearings. The heavy
    // front is driven by actual impact impulses at street level.
    for(V Bearing:Supports)
        Plume(Sites[Index].Center+Bearing+Up*54.,Dir(Bearing)*154.+Up*71.,158);
    Sound(TEXT("crash1"),Sites[Index].Center);
    Redistribute(Index);
    // Wall brackets carry the tall refrigerated cases. Once those
    // walls go, the cases stand on their feet until something hits.
    for(auto& [Cabinet,Stock]:Displays) {
        auto& Fixture=Parts.FindChecked(Cabinet);
        if(Fixture.Site==Index&&Fixture.Kind==FPart::Prop&&!Stock.Tubes.IsEmpty())
            Unbolt(Cabinet,Fixture);
    }
    for(auto& [M,P]:Parts) if(P.Site==Index&&P.Kind==FPart::Prop&&(P.Finish==TEXT("compressor")||P.CanopyFitting()||P.ShopSign())) {
        Unbolt(M,P);
        M->SetPhysicsAngularVelocityInRadians(Scatter.VRand()*3.);
    }
    for(auto* M:Falling) {
        auto& P=Parts[M];
        if(P.Finish==Sites[Index].Top) M->SetMaterial(0,Surface(P.Finish+TEXT("_cold")));
        if(P.Kind==FPart::Floor) for(USceneComponent* Child:M->GetAttachChildren())
            if(auto* Lamp=Cast<UPointLightComponent>(Child)) Lamp->SetVisibility(false,true);
        if(P.Kind==FPart::Column) {P.Kind=FPart::Pier;continue;}
        // The rail loses its mounting, with no strain across the steel.
        // Keep its rigid body and any attached tether through free fall.
        if(P.Kind==FPart::Wall&&P.Finish==TEXT("wroughtIron")) {Unbolt(M,P);continue;}
        if((P.Kind==FPart::Floor&&P.Finish==TEXT("cement"))||
           (P.Kind==FPart::Wall&&P.Center.Z>Sites[Index].Center.Z+410)) {
            // A previously resolved neighbouring bay still has its panes.
            if(P.HasWindows()&&P.UV.R<.999f) {
                TArray<FPart> Panes;
                P.WindowFrame(&Panes);
                for(const auto& Pane:Panes) P.GlazedBays|=Pane.GlazedBays;
            }
            P.Kind=FPart::Hanging;
        } else Shatter(M,V::ZeroVector);
    }
    Failing.Add(Index);
    FailureFront();
}

// Each opened bed spends two chips of facing and one of mortar.
// Wear counts the accumulated bending impulse. The material's chip
// threshold sets the onset, and its bending strength sets the rate.
static int CrumbledBeds(const FPart& Piece,const FStreetTuning& Settings)
{
    if(!Piece.HasWindows()||Piece.Spall()!=ESpall::Brick) return 0;
    const float Start=Settings.ChipThreshold(Piece)/Settings.Threshold(Piece);
    if(Start>=1.f||Piece.Wear<Start) return 0;
    return 1+FMath::Min(2,FMath::FloorToInt(3.f*(Piece.Wear-Start)/(1.f-Start)));
}

void FStreet::Shatter(UPrimitiveComponent* M,V Velocity,double Arrest,const FHitResult* Hit,double Approach,const V* ReleaseTurn)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_Shatter);
    FPart P=Parts[M];
    const V OriginPoint=Hit?V(Hit->ImpactPoint):M->GetComponentLocation();
    const V FaceNormal=Hit?V(Hit->ImpactNormal):Up;
    const bool MineralBreak=P.Masonry();
    const double BeforeBreak=LooseMassTotal;
    ON_SCOPE_EXIT {
        const double Kg=LooseMassTotal-BeforeBreak;
        RecordBreak(OriginPoint,FaceNormal,Kg,.00005*Kg*Arrest*Arrest,MineralBreak);
    };
    int Index=P.Site;
    P.Center=M->GetComponentLocation();
    P.Angle=M->GetComponentRotation();
    const V Spin=ReleaseTurn?*ReleaseTurn:
        M->IsSimulatingPhysics()?M->GetPhysicsAngularVelocityInRadians().GetClampedToMaxSize(3.2):V::ZeroVector;
    Remove(M);
    if(P.RollingDoor()) {
        P.Kind=FPart::Loose;P.Wear=0;
        Add(P,Velocity,Spin);
        return;
    }
    if(Sites.IsValidIndex(Index)&&Sites[Index].IsRoof(P)) UnseatRoof(Index,Velocity,Spin);
    TArray<FPart> Panes;
    const auto FrameDebris=P.WindowFrame(&Panes);
    if(P.Kind==FPart::FallingSpan) {
        const V Centre=Sites[Index].Center;
        V Towards=Dir(P.Center-Centre);
        if(Towards.IsNearlyZero()) Towards=Dir(Scatter.VRand());
        // Carry chips off the moving face, starting at the strike
        // and spreading across the beds. Give each spray the
        // tangential speed of its own place on the tumbling member.
        const V Origin=P.SpallSite(Hit?V(Hit->ImpactPoint):P.Center,FrameDebris);
        const int Spent=CrumbledBeds(P,Tune);
        for(int k=0;k<4;k++) {
            V Offset=P.Angle.RotateVector(V(0,P.Size.Y*Scatter.FRandRange(-.49,.49),P.Size.Z*Scatter.FRandRange(-.44,.44)));
            if(P.Finish==TEXT("cement")) Offset=Dir(Scatter.VRand())*Scatter.FRandRange(431,841);
            const V End=P.Center+Offset;
            const double Speed=Scatter.FRandRange(170,660);
            for(int j=0;j<3;j++) {
                if(!j&&k<Spent) continue;
                const double Along=(j+.25*k)/2.75;
                const V At=P.SpallSite(FMath::Lerp(Origin,End,Along),FrameDebris);
                const V Flow=Velocity+(Spin^(At-P.Center));
                Eject(At,Flow+Towards*(Speed*(1.-.57*Along)),j?4:3,P.Spall());
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Span fractured at site %d at height %.0f cm"),Index,P.Center.Z);
        Plume(P.Center,Dir(P.Center-Sites[Index].Center)*215+Up*48,152);
        // Mortar dust trails the edge that has just lost its support.
        // Generate a directed front in addition to the contact puff.
        if(P.Size.GetMax()>410) {
            const V Outward=Dir(P.Center-Centre);
            for(double Side:{-1.,1.}) {
                V Edge=P.Angle.RotateVector(V(0,Side*P.Size.Y*.41,-P.Size.Z*.29));
                Plume(P.Center+Edge,Velocity*.19+Outward*244+Up*31,189);
            }
        }
    }
    // The solver has already changed the bulk velocity. Redistribute
    // the energy available for separation around its actual contact.
    auto FreePieces=[&](const TArray<FPart>& Pieces) {
        const V Point=Hit?V(Hit->ImpactPoint):P.Center;
        const V Normal=Hit?V(Hit->ImpactNormal):Up;
        const auto Release=FPart::Release(Pieces,Point,Normal,Arrest,Velocity,Spin);
        const auto Faces=PrepareWalls(Pieces);
        for(int i=0;i<Pieces.Num();++i)
            Add(Pieces[i],Release[i].Velocity,Release[i].Spin,nullptr,nullptr,Faces.IsEmpty()?nullptr:Faces[i]);
    };
    if(!FrameDebris.IsEmpty()) {
        // A diagonal tear may have taken glass out as the bearing
        // failed. Only the surviving panes can break on landing.
        if(P.Kind==FPart::FallingSpan&&P.UV.R<.999f)
            Panes.RemoveAll([&](const FPart& Pane){return !(Pane.GlazedBays&P.GlazedBays);});
        const double Shock=FPart::ImpactWorkSpeed(Arrest,Approach);
        // A glancing impact can shake out one sash without removing
        // the adjacent glass. Measure the shock at each opening.
        auto BreakWindows=[&](bool Severed) {
            const V Contact=Hit?V(Hit->ImpactPoint):P.Center;
            P.GlazedBays=Severed?0:P.IntactGlass(Panes,Contact,Spin,Shock,Tune.GlassShock);
            for(const auto& Pane:Panes) if(!(Pane.GlazedBays&P.GlazedBays))
                Eject(Pane.Center+P.Angle.Vector()*9.,Velocity+P.Angle.Vector()*215,13,ESpall::Glass);
        };
        // Glazing can pop out while the brickwork is still bonded.
        // Another impact can shear away the remaining piers.
        P.Kind=FPart::Loose;
        P.Wear=0;
        if(FrameDebris.Num()>1) {
            // The first impulse can break the glass without severing
            // the joint. Carry the remaining bending damage into the pile.
            P.BendLimit=Tune.BreakingSpeed(P);
            const V Arm=Hit?V(Hit->ImpactPoint)-P.Center:V::ZeroVector;
            const V Axis=Hit?V(Hit->ImpactNormal):Up;
            if(!P.Bend(Arm,Axis,Shock)) {
                BreakWindows(false);
                Add(P,Velocity,Spin);
                return;
            }
            BreakWindows(true);
            FreePieces(P.Crack(P.Center+Arm,Shock,Tune,Scatter));
            return;
        }
        TArray<FPart> Members;
        for(auto& Piece:FrameDebris) {
            // Uniform free fall creates no differential stress in a
            // lintel. Retain the course until it bends or loses speed
            // against another body. A subsequent impact can still split it.
            const double Span=FMath::Max(Piece.Size.Y,Piece.Size.Z);
            const double Bending=Shock+.19*Spin.Size()*Span;
            const double Strength=Tune.BreakingSpeed(Piece);
            const int Sections=Bending>Strength?FMath::Clamp(FMath::CeilToInt(Bending/Strength),2,4):1;
            if(Sections==1) Members.Add(Piece);
            else Members.Append(Piece.Shear(Sections,Scatter));
        }
        FreePieces(Members);
        return;
    }
    if(P.Finish==TEXT("cement")&&P.Outline.IsEmpty()&&P.Size.Z<30) {
        P.Angle=(P.Angle.Quaternion()*Rot(90,0,0).Quaternion()).Rotator(); P.Size=V(P.Size.Z,P.Size.Y,P.Size.X);
        P.Outline={{0,0},{1,0},{1,1},{0,1}};
    }
    P.ReleasePanel();
    // Split masonry on an irregular grid. A shared point has exactly the
    // same location on both neighbours, so the pieces cannot interpenetrate.
    if(!P.Outline.IsEmpty()&&P.Size.GetMin()>8&&P.Size.GetMax()>129) {
        bool Slab=P.Finish==TEXT("cement");
        // The reinforcing grid retains adjacent chunks until the next blow.
        // A fast collision shears more ties than a load which just slips.
        const double Spacing=FMath::Lerp(1.,.54,FMath::SmoothStep(150.,845.,Arrest));
        int W=FMath::CeilToInt(P.Size.Y/((Slab?751:358)*Spacing));
        int H=FMath::CeilToInt(P.Size.Z/((Slab?643:384)*Spacing));
        FreePieces(P.Divide(W,H,Scatter,Hit));
        return;
    }
    int Across=FMath::CeilToInt(P.Size.Y/343), Rows=FMath::CeilToInt(P.Size.Z/291);
    int Depth=FMath::CeilToInt(P.Size.X/341);
    TArray<FPart> Blocks;
    Blocks.Reserve(Depth*Across*Rows);
    for(int x=0;x<Depth;x++) for(int y=0;y<Across;y++) for(int z=0;z<Rows;z++) {
        FPart Chunk=P;
        V Cell=P.Size/V(Depth,Across,Rows);
        Chunk.Size=Cell;
        Chunk.Center=P.Center+P.Angle.RotateVector((V(x+.5,y+.5,z+.5)*Cell-P.Size*.5));
        Chunk.UV=FLinearColor(P.UV.R/Across,P.UV.G/Rows,P.UV.B+P.UV.R*y/Across,P.UV.A+P.UV.G*(Rows-z-1)/Rows);
        Blocks.Add(MoveTemp(Chunk));
    }
    FreePieces(Blocks);
}

// Follow the same facing, backing and mortar through subsequent
// impacts. A section does not become homogeneous when it comes loose.
static TArray<FPart> FractureSection(const FPart& Piece,V At,double Arrest,
                                     const FStreetTuning& Settings,FRandomStream& Noise,V Reaction=V::ZeroVector)
{
    auto Chunks=Piece.CrushWall(At,Arrest,Settings,Noise,Reaction);
    for(auto& Chunk:Chunks) Chunk.Scars.Reset();
    if(Chunks.Num()>1&&Piece.Finish==TEXT("brick")) {
        const double Pressure=FMath::SmoothStep(.0,double(Settings.FacingRelease),Arrest);
        for(auto& Chunk:Chunks) Chunk.CompactJoint(Settings.JointCrush*Pressure);
    }
    return Chunks;
}

// The fracture plane uses local X for thickness. An uncut post or
// beam can have its thinnest section on any axis. Rotate the basis
// with its dimensions, leaving every world-space corner in place.
// An existing cut already owns the material coordinates of its face.
static void OrientMasonry(FPart& Part)
{
    if(!Part.Masonry()||!Part.Outline.IsEmpty()) return;
    if(Part.Size.X>FMath::Min(Part.Size.Y,Part.Size.Z)) {
        const bool Across=Part.Size.Y<Part.Size.Z;
        const Rot Turn=Across?Rot(0,90,0):Rot(90,0,0);
        Part.Angle=(Part.Angle.Quaternion()*Turn.Quaternion()).Rotator();
        Swap(Part.Size.X,Part.Size[Across?1:2]);
    }
    Part.Outline={{0,0},{1,0},{1,1},{0,1}};
}

// Work in joules to open a joint across the loaded section. Below two
// courses there is no bed to release. The crack crosses the stone.
static double CourseWork(const FPart& Piece,const FStreetTuning& Settings)
{
    const double Area=Piece.Area();
    const double Bed=Piece.CourseHeight()*FMath::Sqrt(Area);
    const double Cut=Piece.HasBondedPair()?Bed:FMath::Max(Bed,Area);
    const double Cost=Piece.Spall()==ESpall::Brick?Settings.BrickBonds:Settings.StoneBonds;
    return Cut*Piece.Size.X*Cost*Settings.BendScale(Piece);
}

// Project the load from the contact into the middle of each course.
// Integrate the solid angle of its actual polygon. A distant metre of
// lintel intercepts less pressure than the stone under the fist. At
// equal depth these weights add up under subdivision of any face.
static double CourseBearing(const FPart& Piece,V At)
{
    const V Hit=Piece.Angle.UnrotateVector(At-Piece.Center);
    const double Depth=FMath::Max(FMath::Abs(Hit.X),Piece.Size.X*.5)+.5*Piece.CourseHeight();
    auto Ray=[&](const FVector2D& Corner) {
        return V(Depth,(Corner.X-.5)*Piece.Size.Y-Hit.Y,(Corner.Y-.5)*Piece.Size.Z-Hit.Z).GetSafeNormal();
    };
    const auto& Rim=Piece.Outline;
    if(Rim.Num()<3) return 0.;
    const V A=Ray(Rim[0]);
    V B=Ray(Rim[1]);
    double Angle=0.;
    for(int i=2;i<Rim.Num();++i) {
        const V C=Ray(Rim[i]);
        Angle+=2.*FMath::Atan2(A|(B^C),1.+(A|B)+(A|C)+(B|C));
        B=C;
    }
    return Piece.Size.X*FMath::Abs(Angle);
}

// Follow only the crack under the load. The outgoing pieces take
// their share of kinetic energy with them. Each further separation
// must use work still available in the piece under the contact.
static TArray<FPart> SplitCourse(const FPart& Slab,V At,double& Joules,
                               const FStreetTuning& Settings,FRandomStream& Noise)
{
    TArray<FPart> Pieces;
    Pieces.Add(Slab);
    int Loaded=0;
    double LocalWork=Joules;
    for(;;) {
        FPart& LoadedPiece=Pieces[Loaded];
        const double Mass=LoadedPiece.Kilograms();
        const double Spent=LoadedPiece.DamagedWork(At);
        if(Mass<FPart::MinSplitMass) break;
        // A clipped bay sometimes contains only one solid. Load
        // its true polygon and keep the original coordinates.
        if(LoadedPiece.HasWindows()) {
            auto Solids=LoadedPiece.WindowFrame();
            if(Solids.Num()==1&&FMath::Abs(Solids[0].Kilograms()-Mass)<.001)
                LoadedPiece=MoveTemp(Solids[0]);
        }
        const double Speed=FMath::Sqrt(20000.*LocalWork/Mass);
        double Cost=FMath::Max(0.,CourseWork(LoadedPiece,Settings)-Spent);
        // Beyond the initial crack a solid plate has no mortar bed
        // to unzip. It must either bend to failure under its own
        // remaining load or crush through the loaded section.
        if(Pieces.Num()>1&&LoadedPiece.Spall()!=ESpall::Brick) {
            const double Limit=Settings.BreakingSpeed(LoadedPiece);
            const double Crush=LoadedPiece.Size.X*LoadedPiece.Area()*Settings.StoneBonds*Settings.BendScale(LoadedPiece);
            const double Bend=Limit==DBL_MAX?DBL_MAX:.00005*Mass*Limit*Limit;
            Cost=FMath::Max(Cost,FMath::Min(Crush,Bend));
        }
        if(LocalWork<Cost) break;
        auto Parts=FractureSection(LoadedPiece,At,Speed,Settings,Noise);
        if(Parts.Num()<2) break;
        double Total=0.,Nearest=DBL_MAX,Load=0.,OnContact=0.;
        int Contact=0;
        for(int i=0;i<Parts.Num();++i) {
            const FPart& Chunk=Parts[i];
            Total+=Chunk.Kilograms();
            double Bearing=0.;
            auto Check=[&](const FPart& Solid) {
                Bearing+=CourseBearing(Solid,At);
                const double Gap=V::DistSquared(Solid.ClosestOnPrism(At),At);
                if(Gap<Nearest) {Nearest=Gap;Contact=i;}
            };
            if(Chunk.HasWindows()) {
                for(const auto& Solid:Chunk.WindowFrame()) Check(Solid);
            } else Check(Chunk);
            Load+=Bearing;
            if(Contact==i) OnContact=Bearing;
        }
        // Reject cuts through very narrow tips that would introduce
        // mass at the rigid body minimum.
        if(FMath::Abs(Total-Mass)>.001||Nearest==DBL_MAX) break;
        Joules-=Cost;
        LocalWork=(LocalWork-Cost)*(Load>0.?OnContact/Load:0.);
        Pieces.RemoveAtSwap(Loaded,1,EAllowShrinking::No);
        Loaded=Pieces.Num()+Contact;
        Pieces.Append(MoveTemp(Parts));
    }
    return Pieces;
}

// RoadCorner 2593, first pavement hit after the jambs open. Reuse
// the detached sill and the work left after paying those beds. Mirror
// the contact only. The scan, angle, mass and strength draws stay put.
static bool CheckSillEnds()
{
    FPart Bay;
    Bay.Kind=FPart::Wall; Bay.Finish=TEXT("loft2");
    Bay.Angle=Rot(-77.,31.,11.); Bay.Center=V(8300.,4200.,28600.);
    Bay.Size=V(44.,570.,940./3.);
    Bay.UV=FLinearColor(2.f/6.f,1.f/6.f,2.f/6.f,5.f/6.f);
    Bay.Outline={{0,0},{1,0},{1,1},{0,1}};
    const auto Cells=Bay.WindowFrame();
    if(Cells.Num()!=5) return false;
    const auto& Sill=Cells[0];
    const double Kg=Sill.Kilograms();
    if(Sill.Kind!=FPart::Loose||Sill.Facing!=Bay.Finish||FMath::Abs(Kg-2426.673)>.01) return false;
    const FStreetTuning Settings{};
    constexpr double Paid=39851.02;
    bool Valid=true;
    for(double Side:{-1.,1.}) {
        const V Along=Sill.Angle.RotateVector(V::RightVector)*Side;
        const V Out=Sill.Angle.Vector();
        const V Hit=Sill.Center+Out*(.5*Sill.Size.X)+Along*(.5*Sill.Size.Y-2.);
        const V Far=Sill.Center-Along*(.375*Sill.Size.Y);
        FRandomStream Pattern(2593);
        double Left=Paid;
        const auto Parts=SplitCourse(Sill,Hit,Left,Settings,Pattern);
        double Total=0.,Whole=0.,TipFace=0.,TipCore=0.,Remote=0.;
        bool FarSolid=false;
        for(const auto& P:Parts) {
            if(P.Outline.Num()<3||P.Finish!=Sill.Finish||!P.Angle.Equals(Sill.Angle,.001)) return false;
            const double Mass=P.Kilograms();
            Total+=Mass;
            if(FMath::Abs(P.Size.X-Sill.Size.X)<.001) {
                if(P.Facing!=Sill.Facing) return false;
                Whole+=Mass;
                const V Deep=Out*(.45*Sill.Size.X);
                FarSolid|=P.ClosestOnPrism(Far+Deep).Equals(Far+Deep,.01)&&
                          P.ClosestOnPrism(Far-Deep).Equals(Far-Deep,.01);
                continue;
            }
            // Detached leaves must come from the struck half. Test
            // corners, since a long thin strip can span both halves.
            for(auto Q:P.Outline) {
                const V At=P.Center+P.Angle.RotateVector(V(0.,Q.X-.5,Q.Y-.5)*P.Size);
                Remote=FMath::Max(Remote,(Sill.Center-At)|Along);
            }
            const V Gap=V::VectorPlaneProject(P.ClosestOnPrism(Hit)-Hit,Out);
            if(Gap.SizeSquared()>Sill.Size.X*Sill.Size.X) continue;
            if(P.Facing.IsEmpty()) TipCore+=Mass;
            else if(P.Facing==Sill.Facing) TipFace+=Mass;
        }
        UE_LOG(LogTemp,Display,TEXT("Sill end %.0f kg %.3f full %.3f face %.3f core %.3f remote %.3f far %d spent %.2f J"),
            Side,Total,Whole,TipFace,TipCore,Remote,int(FarSolid),Paid-Left);
        Valid&=FMath::Abs(Total-Kg)<.01&&FarSolid&&Whole>.5*Kg&&TipFace>0.&&TipCore>0.&&
            Remote<.01&&Left>=0.&&Paid-Left>CourseWork(Sill,Settings);
    }
    return Valid;
}

int FStreet::ReleasePieces(UPrimitiveComponent* M,const FPart& Slab,const FHitResult& H,const TArray<FPart>& Pieces,
        V Travel,V Turn,double Speed,TConstArrayView<FPart> Panes,V Drive,TConstArrayView<FBondedRange> Groups,
        TConstArrayView<FPart::FRecoil> Recoil)
{
    // An edge can fail under a loaded pad during the actual strike
    // or in the next physics step. Carry the patch across the split
    // only if the sweep still meets a daughter of that same piece.
    TArray<FCreature*,TInlineAllocator<3>> Pressing;
    const FTransform Parent=M->GetComponentTransform();
    for(auto* Animal:{&Player,&Rival,&Scout}) {
        if(Animal->Receiver.Get()==M&&Animal->Connected&&Animal->DrivingStroke()&&Animal->FaceResistance>0.)
            Pressing.Add(Animal);
    }
    const bool HeldSlab=M==Held;
    const bool Course=Speed>0.&&BrickJoints.Contains(M);
    const bool Braced=HeldSlab&&GripRecoil>0.f&&!Slab.Outline.IsEmpty();
    const FFractureBond SlabBond(*this,M);
    Remove(M);
    for(const auto& Pane:Panes) Eject(Pane.Center+Slab.Angle.Vector()*9.,Travel+Slab.Angle.Vector()*174,13,ESpall::Glass);
    auto GroupAt=[&](int i) {
        return Groups.FindByPredicate([i](const FBondedRange& Range){return i==Range.Start;});
    };
    TArray<FReleaseArm,TInlineAllocator<24>> Arms;
    TArray<int,TInlineAllocator<24>> Index;
    for(int i=0;i<Pieces.Num();) {
        const auto* Group=GroupAt(i);
        const int Count=Group?Group->Count:1;
        const int Arm=Arms.Add({i,Count,FFragmentMass(Pieces[i])});
        for(int j=1;j<Count;++j) Arms[Arm].Mass.Join(FFragmentMass(Pieces[i+j]),Pieces[i].Angle);
        if(Course) for(int j=0;j<Count;++j) Index.Add(Arm);
        i+=Count;
    }
    auto Motion=FPart::Release(Pieces,H.ImpactPoint,H.ImpactNormal,Speed,Travel,Turn,Tune.JointCrush,Drive,Arms,Recoil);
    // A kick from another broken bed can drive two daughters together.
    // Arrest only closing motion where the original faces still touch.
    struct FCutFace { int A,B; V N,Middle,Span,Depth; };
    TArray<FCutFace,TInlineAllocator<24>> Beds;
    if(Course) {
        for(int i=0;i<Pieces.Num();++i) for(int j=i+1;j<Pieces.Num();++j) {
            const auto& A=Pieces[i];const auto& B=Pieces[j];
            if(Index[i]==Index[j]||A.Outline.IsEmpty()||B.Outline.IsEmpty()) continue;
            const V Face=A.Angle.Vector();
            if(!A.Angle.Equals(B.Angle,.0001)||FMath::Abs((A.Center-B.Center)|Face)>.001) continue;
            TPair<V,V> Edge;
            V At=H.ImpactPoint;
            if(FPart::SharedCut(A,B,0.,At,&Edge)<=.001) continue;
            const V Span=(Edge.Value-Edge.Key)*.5;
            V N=(Face^Span).GetSafeNormal();
            if(((A.MassCenter()-B.MassCenter())|N)<0.) N=-N;
            Beds.Add({Index[i],Index[j],N,(Edge.Key+Edge.Value)*.5,Span,Face*(.5*FMath::Min(A.Size.X,B.Size.X))});
        }
        // A neighbouring reaction can close an earlier bed. At each cut
        // normal speed is affine, so the two slopes give its worst point.
        for(int Pass=0;Pass<16;++Pass) {
            bool Changed=false;
            for(const auto& Bed:Beds) {
                const auto& A=Arms[Bed.A];const auto& B=Arms[Bed.B];
                auto& L=Motion[Bed.A];auto& R=Motion[Bed.B];
                const V N=Bed.N,Slope=N^(L.Spin-R.Spin);
                auto Low=[&](V Axis) {
                    const double D=Slope|Axis;
                    return FMath::Abs(D)<1.e-6?V::ZeroVector:(D>0.?-Axis:Axis);
                };
                const V At=Bed.Middle+Low(Bed.Span)+Low(Bed.Depth);
                const V U=(At-A.Mass.Pivot)^N,W=(At-B.Mass.Pivot)^N;
                const double Closing=((R.Velocity-L.Velocity)|N)+(W|R.Spin)-(U|L.Spin);
                if(Closing<=1.e-6) continue;
                const V X=A.Mass.Transform(Pieces[A.Head].Angle,U,true);
                const V Y=B.Mass.Transform(Pieces[B.Head].Angle,W,true);
                const double J=Closing/(1./A.Mass.Kg+1./B.Mass.Kg+(U|X)+(W|Y));
                L.Velocity+=N*(J/A.Mass.Kg); L.Spin+=X*J;
                R.Velocity-=N*(J/B.Mass.Kg); R.Spin-=Y*J;
                Changed=true;
            }
            if(!Changed) break;
        }
    }
    if(Braced) {
        // The pad supports the broken face until the pieces part. Resolve
        // all closing contacts together before their first Chaos step.
        const V Palm=Parent.TransformPosition(GripPatch);
        const V Face=Slab.Angle.Vector();
        const V N=((Player.Pos()-Palm)|Face)>0.?Face:-Face;
        const double Width=.28*Player.Radius();
        struct FSeat { int Index; double Speed,Mass,Kg; V Spin; };
        TArray<FSeat,TInlineAllocator<8>> Press;
        for(int i=0;i<Arms.Num();++i) {
            const int Root=Arms[i].Head;
            const auto& Piece=Pieces[Root];
            if(Piece.Outline.Num()<3) continue;
            const auto& Mass=Arms[i].Mass;
            V Seat=V::ZeroVector;
            double Best=DBL_MAX;
            // A wrist can lie across a surviving bed. Take one contact
            // on the rigid side, at the closest qualifying face.
            for(int j=Root;j<Root+Arms[i].Count;++j) {
                const V Across=V::VectorPlaneProject(Pieces[j].MassCenter()-Palm,N);
                const V At=Pieces[j].ClosestOnPrism(Palm+Across.GetClampedToMaxSize(Width));
                const double Gap=V::DistSquared(At,Palm);
                if(Gap<Best) {Best=Gap; Seat=At;}
            }
            if(Best>Width*Width+.01) continue;
            const V Torque=(Seat-Mass.Pivot)^N;
            const V Spin=Mass.Transform(Piece.Angle,Torque,true);
            const double InverseMass=1./Mass.Kg+(Torque|Spin);
            const double Closing=(Motion[i].Velocity|N)+(Motion[i].Spin|Torque);
            Press.Add({i,Closing,1./InverseMass,Mass.Kg,Spin});
        }
        // Faster fragments accelerate the palm. Those already falling
        // behind must separate freely, without tension at the cut.
        Press.Sort([](const FSeat& A,const FSeat& B){return A.Speed>B.Speed;});
        const double Before=Player.Body->GetPhysicsLinearVelocity()|N;
        double Together=Before,Mass=Player.PhysicalMass();
        for(const auto& Seat:Press) {
            if(Seat.Speed<=Together) break;
            Mass+=Seat.Mass;
            Together+=(Seat.Speed-Together)*Seat.Mass/Mass;
        }
        for(const auto& Seat:Press) {
            if(Seat.Speed<=Together) break;
            const double J=(Seat.Speed-Together)*Seat.Mass;
            Motion[Seat.Index].Velocity-=N*(J/Seat.Kg);
            Motion[Seat.Index].Spin-=Seat.Spin*J;
        }
        GuardImpulse=N*(Together-Before);
        // The pad meets the closing pieces before their momentum reaches
        // the chest. Start the free wrist at that common normal speed.
        // Preserve slip and let a faster retreating hand separate.
        auto& Wrist=Player.Flexor;
        if(Together>Before&&Wrist.Active&&Wrist.Palm>0.&&!Wrist.GripSpan.IsNearlyZero()) {
            V& TipSpeed=Wrist.Speed[FTendon::Segments];
            TipSpeed+=N*FMath::Max(0.,Together-(TipSpeed|N));
        }
        if(Review) UE_LOG(LogTemp,Display,TEXT("Guard contacts %d total %.2f kg closing %.1f to %.1f"),
            Press.Num(),Mass,Press.Num()?Press[0].Speed:0.,Together);
    }
    const auto Faces=PrepareWalls(Groups.IsEmpty()?MakeConstArrayView(Pieces):TConstArrayView<FPart>{});
    TArray<UPrimitiveComponent*,TInlineAllocator<8>> Released;
    for(int i=0;i<Arms.Num();i++) {
        const int Head=Arms[i].Head;
        UPrimitiveComponent* Child;
        if(const auto* Group=GroupAt(Head)) {
            Child=Group->Body;
            Child->SetPhysicsLinearVelocity(Motion[i].Velocity);
            Child->SetPhysicsAngularVelocityInRadians(Motion[i].Spin);
        } else Child=Add(Pieces[Head],Motion[i].Velocity,Motion[i].Spin,nullptr,nullptr,Faces.IsEmpty()?nullptr:Faces[Head]);
        if((HeldSlab||!Pressing.IsEmpty()||SlabBond.Bound)&&Child) Released.Add(Child);
    }
    // A held face can also break against scenery during recoil.
    // Report the split here. Only the intercepted strike knows it was a block.
    if(HeldSlab&&Released.Num()>1) GripLoss=EGripLoss::Split;
    SlabBond.TransferRetired(*this,[&](const FPart& Child) {
        for(auto* Body:Released) if(Parts.Find(Body)==&Child) return true;
        return false;
    });
    for(auto* Animal:Pressing) {
        const V Seat=Parent.TransformPosition(Animal->ContactLocal);
        const double Width=Animal->Radius()*Animal->StrikePad(Animal->Power);
        const auto Patch=Trace(Animal->Pos(),Seat+Animal->Strike*(Width*.12),Width,Animal->Body);
        auto* Child=Patch.GetComponent();
        if(!Released.Contains(Child)||Patch.bStartPenetrating||V::Dist(Patch.Location,Seat)>Width*.22) continue;
        Animal->Receiver=Child;
        Animal->ContactLocal=Child->GetComponentTransform().InverseTransformPosition(Patch.Location);
        if(Review&&Demolition) UE_LOG(LogTemp,Display,TEXT("Palm retained %.3f parent %.1f kg fragment %.1f kg gap %.2f cm"),
            Time,Slab.ContactMass,Child->GetMass(),V::Dist(Patch.Location,Seat));
    }

    // Some of the grit comes from the bed itself. Sample the widest
    // opening lips, using the point motion of both departing arms after
    // bracing. Leave the other nine grains for the contact and its scars.
    if(Beds.IsEmpty()||Recoil.IsEmpty()) return 0;
    struct FLip { double AreaRate; V At,Flow,Spin; FQuat Basis; double Slip,Length; };
    TArray<FLip,TInlineAllocator<4>> Lips;
    for(const auto& Bed:Beds) {
        const double Span=Bed.Span.Size()*2.;
        if(Span<Slab.CourseHeight()) continue;
        auto Velocity=[&](int i,V At) {
            return Motion[i].Velocity+(Motion[i].Spin^(At-Arms[i].Mass.Pivot));
        };
        // A joint can shear free without outward speed. In that case
        // the loose material starts with the bed's motion alone.
        FLip Lip{};
        for(int Side:{1,-1}) {
            const V Out=Bed.Depth*Side;
            const V At=Bed.Middle+Out;
            const V A=Velocity(Bed.A,At),B=Velocity(Bed.B,At);
            const double Gap=FMath::Max(0.,(A-B)|Bed.N);
            const double Rate=Gap*Span;
            if(Lip.Length>0.&&Rate<=Lip.AreaRate) continue;
            Lip={Rate,At,(A+B)*.5,(Motion[Bed.A].Spin+Motion[Bed.B].Spin)*.5,
                FRotationMatrix::MakeFromXY(Out,Bed.Span).ToQuat(),Gap,Span};
        }
        int Rank=0;
        while(Rank<Lips.Num()&&Lips[Rank].AreaRate>=Lip.AreaRate) ++Rank;
        if(Rank>=4) continue;
        if(Lips.Num()==4) Lips.Pop(EAllowShrinking::No);
        Lips.Insert(Lip,Rank);
    }
    for(const auto& Lip:Lips)
        ShedBed(Lip.At,Lip.Basis,Lip.Flow,FMath::Min(Speed,Lip.Slip),1,Lip.Length,Lip.Spin);
    return 3*Lips.Num();
}

// The solved contact and a player's blow use one mortar budget. The
// restoring wrench can be larger than the kinetic work available,
// especially near the tip of a long jamb. Cap it before pricing the cut.
static bool LoadBrickBed(FStreet& Street,UPrimitiveComponent* Body,FStreet::FBrickJoint& Bed,
    const FHitResult& H,TConstArrayView<FStreet::FContact::FReaction> Rows,double& AvailableJ,
    V Delta=V::ZeroVector,V DeltaSpin=V::ZeroVector)
{
    if(!(AvailableJ>0.)||Rows.IsEmpty()) return false;
    FPart First=Street.Parts.FindChecked(Body);
    First.Center=Body->GetComponentLocation();
    First.Angle=Body->GetComponentRotation();
    auto Current=Bed;
    Current.Place(First);
    const auto* Rigid=Body->GetBodyInstance();
    const V Principal=Rigid->GetBodyInertiaTensor();
    if(Principal.GetMin()<=0.) return false;
    const auto Basis=Rigid->GetMassSpaceToWorldSpace();
    TArray<FFragmentMass,TInlineAllocator<8>> Masses;
    for(int i=0;i<Bed.Shape.Num();++i) Masses.Emplace(Current.Cell(First,i));
    // Give each side of a prospective break a connected share of the
    // wall. On a branch the only crossing is the bed itself. A ring
    // needs every return path to open under the same impact budget.
    struct FCut {
        int A,B;
        V Point;
        double Cost,Length;
        float* Wear;
    };
    TArray<FCut,TInlineAllocator<8>> Cuts;
    TArray<TArray<int,TInlineAllocator<4>>,TInlineAllocator<8>> Neighbours;
    Neighbours.SetNum(Masses.Num());
    for(int i=1;i<Masses.Num();++i) {
        const auto& Piece=Current.Cell(First,i);
        for(auto& Joint:Bed.Links[i-1].Beds) {
            const int j=Joint.Parent;
            const auto& Prior=Current.Cell(First,j);
            V At=H.ImpactPoint;
            const double Span=FPart::SharedCut(Prior,Piece,0.,At);
            if(Span<=.001) return false;
            const double Price=Span*Prior.Size.X*Prior.CourseHeight()*Street.Tune.BrickBonds*Street.Tune.BendScale(Prior);
            Cuts.Add({j,i,At,Price,Span,&Joint.Wear});
            Neighbours[j].Add(i);
            Neighbours[i].Add(j);
        }
    }
    const int Struck=Bed.Shape.IndexOfByKey(Rows[0].Shape);
    if(Struck==INDEX_NONE) return false;
    TArray<int,TInlineAllocator<8>> Side,Queue,Opening;
    double Full=0.,Remaining=0.,Work=0.,Length=0.,Gap=0.;
    V Drift=V::ZeroVector,Twist=V::ZeroVector;
    FPart::FRecoil Bend[2]{};
    const bool Loops=Cuts.Num()>=Masses.Num();
    // Try the loaded corner alone as well as splitting through a bed.
    // Flood both sides. A detached third arm needs its own paid cut.
    for(int k=Loops?-1:0;k<Cuts.Num();++k) {
        Queue.Reset();
        Side.Init(INDEX_NONE,Masses.Num());
        if(k<0) {
            Side[Struck]=1;
            Queue.Add(Neighbours[Struck][0]);
            Side[Queue[0]]=0;
        } else {
            const auto& Cut=Cuts[k];
            const bool NearA=V::DistSquared(H.ImpactPoint,Masses[Cut.A].Pivot)<V::DistSquared(H.ImpactPoint,Masses[Cut.B].Pivot);
            // Give an equally distant neighbour to the backing arm.
            Queue.Add(NearA?Cut.B:Cut.A);
            Queue.Add(NearA?Cut.A:Cut.B);
            Side[Queue[0]]=0;
            Side[Queue[1]]=1;
        }
        for(int p=0;p<Queue.Num();++p) {
            const int From=Queue[p];
            for(int To:Neighbours[From]) if(Side[To]==INDEX_NONE) {
                Side[To]=Side[From];
                Queue.Add(To);
            }
        }
        if(Side.Contains(INDEX_NONE)) continue;
        double Capacity=0.,Due=0.,Span=0.,Near=DBL_MAX;
        V At=H.ImpactPoint;
        for(const auto& Cut:Cuts) if(Side[Cut.A]!=Side[Cut.B]) {
            Capacity+=Cut.Cost;
            Due+=Cut.Cost*(1.-*Cut.Wear);
            Span+=Cut.Length;
            const double Distance=V::DistSquared(Cut.Point,H.ImpactPoint);
            if(Distance<Near) {Near=Distance;At=Cut.Point;}
        }
        FFragmentMass Arms[]={Masses[Queue[0]],Masses[k<0?Struck:Queue[1]]};
        for(int i=k<0?1:2;i<Queue.Num();++i) {
            const int Member=Queue[i];
            Arms[Side[Member]].Join(Masses[Member],First.Angle);
        }
        const FBedImpulse Demand(Arms,First.Angle,Bed.Shape,Side,Basis,Principal,At,Rows);
        if(!Demand.Complete) return false;
        if(Demand.DifferentialJ<=1.e-6) continue;
        const double Load=FMath::Min(AvailableJ,Demand.DifferentialJ);
        if(!Opening.IsEmpty()&&(Load*Remaining<Work*Due||
           (Load*Remaining==Work*Due&&Near>=Gap))) continue;
        Opening=Side;
        Drift=Demand.Drift;
        Twist=Demand.Twist;
        // The restoring wrench imposed a single velocity field on
        // both sides of this cut. Release that constraint in proportion
        // to the work left after every fracture. Do not replay the hit.
        if(Load>=Due) for(int i=0;i<2;++i) {
            const auto& Arm=Arms[i];
            // Enforce balance at the bed despite solver inertia rounding.
            const V J=.5*(Demand.Shear[1-i]-Demand.Shear[i]);
            const V L=.5*(Demand.Couple[1-i]-Demand.Couple[i])+((At-Arm.Pivot)^J);
            Bend[i]={Arm.Pivot,J/Arm.Kg,Arm.Transform(First.Angle,L,true)};
        }
        Length=Span; Full=Capacity; Remaining=Due; Work=Load; Gap=Near;
    }
    if(Opening.IsEmpty()) return false;
    Street.Dirty=true;
    if(Work<Remaining) {
        // Distribute fatigue in proportion to remaining strength. The
        // sum of work paid across the section is still one contact.
        const double Fraction=Work/Full;
        const double Share=Street.Tune.JointFatigue*Work/Remaining*FMath::Min(1.,2.*FMath::Sqrt(Fraction));
        for(auto& Cut:Cuts) if(Opening[Cut.A]!=Opening[Cut.B]) {
            float& Wear=*Cut.Wear;
            Wear=FMath::Min(1.f-.5f*FLT_EPSILON,Wear+float(Share*(1.-Wear)));
        }
        AvailableJ=FMath::Max(0.,AvailableJ-Share*Remaining);
        return false;
    }
    // Before the first bed opened, the reaction also accelerated the
    // masonry behind it. Follow the load one joint at a time. At each
    // depth only the work carried by the more distant cells can open
    // those beds. Never credit that work back to the impact.
    TArray<FPart::FRecoil,TInlineAllocator<8>> Response;
    for(int Arm:Opening) Response.Add(Bend[Arm]);
    const int Loaded=Opening[Struck];
    const bool OneSide=!Rows.ContainsByPredicate([&](const auto& Row) {
        return !Row.Impulse.IsZero()&&Opening[Bed.Shape.IndexOfByKey(Row.Shape)]!=Loaded;
    });
    if(OneSide&&Work>Remaining&&Masses.Num()>2) {
        // A fork sends work into each arm according to its own motion.
        // Reconnecting arms share a load, separated arms cannot pay
        // for one another. Keep the struck side as group zero.
        for(int& Arm:Opening) Arm=int(Arm!=Loaded);
        TArray<double,TInlineAllocator<8>> Budget,Carried;
        for(const auto& Cell:Masses) {
            const V Kick=Drift+(Twist^(Cell.Pivot-Basis.GetLocation()));
            Carried.Add(.00005*(Cell.Kg*Kick.SizeSquared()+(Twist|Cell.Transform(First.Angle,Twist,false))));
        }
        // The near arm can still contain bonded cells behind the
        // contact. Keep every loaded cell at its root. Across an open
        // bed, the first row behind the cut is the receiving root.
        auto BeyondRoot=[&](int i,int Arm) {
            if(Arm==0) return !Rows.ContainsByPredicate([&](const auto& Row) {
                return Row.Shape==Bed.Shape[i]&&!Row.Impulse.IsZero();
            });
            return !Neighbours[i].ContainsByPredicate([&](int j){return Opening[j]!=Arm;});
        };
        // Divide the one remaining budget before either arm can spend
        // it. Each branch below is still capped by its own carried work.
        double Beyond[2]{};
        for(int i=0;i<Opening.Num();++i)
            if(BeyondRoot(i,Opening[i])) Beyond[Opening[i]]+=Carried[i];
        const double NearShare=Beyond[0]>0.?Beyond[0]/(Beyond[0]+Beyond[1]):0.;
        Budget.Add((Work-Remaining)*NearShare);
        Budget.Add((Work-Remaining)-Budget[0]);
        struct FBranch { double Work=0.,Due=0.,Length=0.; int Group; };
        TArray<FBranch,TInlineAllocator<4>> Branches;
        for(int Arm=0;Arm<Budget.Num();++Arm) {
            if(Budget[Arm]<=0.) continue;
            constexpr int Pending=-2;
            Side.Init(INDEX_NONE,Masses.Num());
            for(int i=0;i<Opening.Num();++i) if(Opening[i]==Arm&&BeyondRoot(i,Arm)) Side[i]=Pending;
            Branches.Reset();
            double Total=0.;
            for(int i=0;i<Side.Num();++i) if(Side[i]==Pending) {
                const int Index=Branches.AddDefaulted();
                Queue.Reset();
                Queue.Add(i);
                Side[i]=Index;
                for(int p=0;p<Queue.Num();++p) {
                    const int From=Queue[p];
                    Branches[Index].Work+=Carried[From];
                    for(int To:Neighbours[From]) if(Side[To]==Pending) {
                        Side[To]=Index;
                        Queue.Add(To);
                    }
                }
                Total+=Branches[Index].Work;
            }
            if(Total<=0.) continue;
            // A cell on the loaded arm may also border the paid cut.
            for(const auto& Cut:Cuts) if(Opening[Cut.A]==Opening[Cut.B]&&Side[Cut.A]!=Side[Cut.B]) {
                auto& Branch=Branches[FMath::Max(Side[Cut.A],Side[Cut.B])];
                Branch.Due+=Cut.Cost*(1.-*Cut.Wear);
                Branch.Length+=Cut.Length;
            }
            const double Share=FMath::Min(1.,Budget[Arm]/Total);
            for(auto& Branch:Branches) {
                const double Left=Branch.Work*Share-Branch.Due;
                Branch.Group=Arm;
                if(Left<0.) continue;
                Branch.Group=Budget.Add(Left);
                Remaining+=Branch.Due;
                Length+=Branch.Length;
            }
            for(int i=0;i<Side.Num();++i) if(Side[i]>=0) Opening[i]=Branches[Side[i]].Group;
        }
        // Removing a bridge may leave two separate pieces at its root.
        if(Budget.Num()>2) {
            Side=Opening;
            Opening.Init(INDEX_NONE,Masses.Num());
            int Arm=0;
            for(int i=0;i<Side.Num();++i) if(Opening[i]==INDEX_NONE) {
                Queue.Reset();
                Queue.Add(i);
                Opening[i]=Arm;
                for(int p=0;p<Queue.Num();++p)
                    for(int To:Neighbours[Queue[p]]) if(Side[To]==Side[i]&&Opening[To]==INDEX_NONE) {
                        Opening[To]=Arm;
                        Queue.Add(To);
                    }
                ++Arm;
            }
        }
    }
    // Rows[0] is the strongest reaction. Only that course can spend
    // the residual work. The adjacent prism leaves with its scars.
    FHitResult Patch=H;
    Patch.ElementIndex=uint8(Rows[0].Shape);
    Patch.ImpactPoint=Rows[0].Point;
    double Left=AvailableJ-Remaining;
    if(Street.Review||Street.Stress) UE_LOG(LogTemp,Display,
        TEXT("Mortar opening %.3f length %.2f cm paid %.2f J remaining %.2f of %.2f J"),
        Street.Time,Length,Remaining,Left,AvailableJ);
    if(!Street.BreakLoose(Body,Patch,0.,Delta,0.,&Left,DeltaSpin,Opening,Response)) return false;
    AvailableJ=Left;
    return true;
}

bool FStreet::BreakLoose(UPrimitiveComponent* M,const FHitResult& H,double Speed,V Delta,double Approach,double* BudgetJ,
    TOptional<V> PaidTurn,TConstArrayView<int> Partition,TConstArrayView<FPart::FRecoil> Response)
{
    FPart Slab=Parts[M];
    Slab.Center=M->GetComponentLocation();Slab.Angle=M->GetComponentRotation();
    OrientMasonry(Slab);
    TArray<FPart> Panes;
    if(Slab.GlazedBays) {
        Slab.WindowFrame(&Panes);
        Panes.RemoveAll([&](const FPart& Pane){return !(Pane.GlazedBays&Slab.GlazedBays);});
        Slab.GlazedBays=0;
    }
    const double Shock=FPart::ImpactWorkSpeed(Speed,Approach);
    const double StrikeJ=BudgetJ?*BudgetJ:0.;
    double EnergyLeft=StrikeJ;
    TArray<FPart> Pieces;
    const auto* Joint=BrickJoints.Find(M);
    double WholeMass=StrikeJ>0.||Joint?Slab.Kilograms():0.;
    TArray<FBondedRange,TInlineAllocator<2>> Groups;
    TArray<FPart::FRecoil,TInlineAllocator<8>> Recoil;
    if(Joint) {
        // Only a paid opening can separate this body. Keep each side
        // in parent order, including all remaining wear and local scars.
        if(Partition.Num()!=Joint->Links.Num()+1||Response.Num()!=Partition.Num()) return false;
        auto Bed=*Joint;
        Bed.Place(Slab);
        const int Hit=Bed.Shape.IndexOfByKey(int(H.ElementIndex));
        if(Hit==INDEX_NONE) return false;
        const FPart Root=Slab;
        TArray<int,TInlineAllocator<8>> Local;
        TArray<int,TInlineAllocator<4>> Count,Pivot;
        for(int i=0;i<Partition.Num();++i) {
            const int Arm=Partition[i];
            if(Arm<0||Arm>=Partition.Num()) return false;
            if(Arm>=Count.Num()) {
                Count.SetNumZeroed(Arm+1);
                Pivot.SetNumUninitialized(Arm+1);
            }
            if(Count[Arm]==0) Pivot[Arm]=i;
            Local.Add(Count[Arm]++);
            if(i) WholeMass+=Bed.Cell(Root,i).Kilograms();
        }
        if(Count.Num()<2||Count.Contains(0)) return false;
        Slab=Bed.Cell(Root,Hit);
        for(int k=0;k<Count.Num();++k) {
            // The struck arm goes first so only its tip can crush.
            const int Arm=(Partition[Hit]+k)%Count.Num();
            if(Count[Arm]==1&&Arm==Partition[Hit]) {
                Pieces=SplitCourse(Slab,H.ImpactPoint,EnergyLeft,Tune,Scatter);
                // Crushing the tip cannot concentrate its entire load
                // in whichever splinter happens to contain the contact.
                Recoil.Init(Response[Hit],Pieces.Num());
                continue;
            }
            const int Begin=Pieces.Num();
            const int Start=Pivot[Arm];
            Recoil.Add(Response[Start]);
            const auto& Base=Bed.Cell(Root,Start);
            Pieces.Add(Base);
            if(Count[Arm]==1) continue;
            FBrickJoint Child;
            const FVector2D Origin=Start?Bed.Links[Start-1].Offset:FVector2D::ZeroVector;
            Child.Seat=Bed.Seat;
            Child.Seat.SetLocation(Bed.Seat.TransformPosition(V(0.,Origin.X,Origin.Y)));
            for(int i=Start+1;i<Partition.Num();++i) if(Partition[i]==Arm) {
                auto& Link=Child.Links.Add_GetRef(Bed.Links[i-1]);
                Link.Beds.RemoveAll([&](const auto& Edge){return Partition[Edge.Parent]!=Arm;});
                for(auto& Edge:Link.Beds) Edge.Parent=Local[Edge.Parent];
                Link.Offset-=Origin;
                Pieces.Add(Link.Other);
            }
            // Bind every surviving assembly before retiring the parent.
            // Failure must not duplicate bodies or lose the uncut course.
            auto* Moving=Add(Base,V::ZeroVector,V::ZeroVector,nullptr,nullptr,nullptr,&Child);
            if(!Moving) {
                for(const auto& Group:Groups) Remove(Group.Body);
                return false;
            }
            Groups.Add({Begin,Count[Arm],Moving});
        }
    } else {
        Pieces=StrikeJ>0.?SplitCourse(Slab,H.ImpactPoint,EnergyLeft,Tune,Scatter):
            FractureSection(Slab,H.ImpactPoint,Shock,Tune,Scatter,H.ImpactNormal);
    }
    if(StrikeJ>0.) {
        Speed=FMath::Sqrt(20000.*FMath::Max(0.,EnergyLeft)/WholeMass);
        if(Review&&Demolition) UE_LOG(LogTemp,Display,TEXT("Course release %.3f spent %.2f J remaining %.2f J pieces %d"),
            Time,StrikeJ-EnergyLeft,EnergyLeft,Pieces.Num());
    }
    if((Review||Stress)&&Slab.Finish==TEXT("brick")&&Pieces.Num()>1) {
        double MassAfter=0.,Fired=0.;
        for(const auto& Piece:Pieces) {
            MassAfter+=Piece.Kilograms();
            if(!Piece.Facing.IsEmpty()) Fired+=Piece.Kilograms();
        }
        UE_LOG(LogTemp,Display,TEXT("Loose brick %.3f mass %.4f after %.4f facing %.4f backing %.4f pieces %d shock %.2f"),
            Time,Joint?WholeMass:Slab.Kilograms(),MassAfter,Fired,MassAfter-Fired,Pieces.Num(),Shock);
    }
    if(Pieces.Num()>1) {
        // The beds and any crushed tip have been paid. Reserve the full
        // opening allowance before passing work to the fixed surface.
        if(BudgetJ) *BudgetJ=FMath::Max(0.,EnergyLeft)*(1.-FPart::OpeningKineticFraction);
        if((Review||Stress)&&Speed<Slab.Endurance()&&Shock>=Slab.Endurance())
            UE_LOG(LogTemp,Display,TEXT("Rim fracture %s at %.2f arrest %.1f closing %.1f work speed %.1f limit %.1f pieces %d"),
                *Slab.Finish,Time,Speed,Approach,Shock,Slab.Endurance(),Pieces.Num());
        const V Travel=M->GetPhysicsLinearVelocity()+Delta;
        // A point impulse includes the turn. Pass it on like a solved
        // Chaos collision. A centre-only blow still owes its moment.
        const V Turn=M->GetPhysicsAngularVelocityInRadians()+PaidTurn.Get(V::ZeroVector);
        const int Shed=ReleasePieces(M,Slab,H,Pieces,Travel,Turn,Speed,Panes,Slab.Masonry()&&!PaidTurn?Delta:V::ZeroVector,Groups,Recoil);
        if(Slab.Glazing()) {
            // The new solids carry the glass. Shed a flake per fresh
            // split from the moving lip, without emitting masonry dust.
            const V Axis=Slab.Angle.Vector();
            const V Rim=Slab.Center+V::VectorPlaneProject(Slab.ClosestOnPrism(H.ImpactPoint)-Slab.Center,Axis);
            Eject(Rim,Travel+(Turn^(Rim-Slab.MassCenter())),Pieces.Num()-1,ESpall::Glass,Axis*(Slab.Size.X*.5));
            return true;
        }
        const V Out=H.ImpactNormal;
        const double Work=StrikeJ>0.?StrikeJ:.00005*Slab.ContactMass*Shock*Shock;
        const double Release=FMath::SmoothStep(2300.,49000.,Work);
        const V DustOrigin=H.ImpactPoint+Out*5.;
        // The break vents through the struck courses. Split the grit
        // budget across the two lips and the point of first contact.
        const V Grain=Slab.Angle.Vector();
        const V Across=(Grain^Out).GetSafeNormal(1.e-6,Slab.Angle.RotateVector(V::RightVector));
        const V Kick=Travel*.35+Out*172.;
        // On a loose surround the first nine chips may already have
        // left the moving jamb, even before a checkpoint was saved.
        const int SpentGrit=3*CrumbledBeds(Slab,Tune);
        if(Release>.12) {
            Eject(DustOrigin,Kick,9-SpentGrit,Slab.Spall());
            for(int Side:{-1,1}) {
                const V Drift=Across*Side;
                V Lip=V::ZeroVector;
                for(const auto& Chip:Pieces) {
                    const V Toward=Chip.Center-H.ImpactPoint;
                    if((Toward|Drift)>(Lip|Drift)) Lip=Toward;
                }
                const V Vent=DustOrigin+Lip.GetClampedToMaxSize(48.);
                const int Draw=Side<0?(Shed+1)/2:Shed/2;
                Eject(Vent,Kick+Drift*(232.*Release),6-Draw,Slab.Spall());
                Plume(Vent,Travel*.25+Out*124.+Drift*(247.+433.*Release)+Up*65.,158.+171.*Release);
            }
        } else Eject(DustOrigin,Kick,21-SpentGrit-Shed,Slab.Spall());
        Plume(H.ImpactPoint,Travel*.17+Out*(113.*Release)+Up*94,223.+148.*Release);
        UE_LOG(LogTemp,Display,TEXT("Slab split under %.1f cm/s impact over %.2f square metres into %d pieces of %s"),Speed,Slab.Area()*.0001,Pieces.Num(),*Slab.Finish);
        return true;
    }
    return false;
}

void FStreet::RipCanvas(UPrimitiveComponent* Body,V At,V Delta)
{
    const auto* Original=IsValid(Body)&&Body->IsRegistered()?Body->GetBodyInstance():nullptr;
    if(!Original||!Original->IsInstanceSimulatingPhysics()) return;
    FPart Panel=Parts.FindChecked(Body);
    Panel.Center=Body->GetComponentLocation();
    Panel.Angle=Body->GetComponentRotation();
    // A mounting can let go during this contact pass. The impulse
    // paid to the bay has not yet reached the next Chaos step.
    const auto& RigidBay=Original->GetPhysicsActor()->GetGameThreadAPI();
    const V Travel=Body->GetPhysicsLinearVelocity()+V(RigidBay.LinearImpulseVelocity())+Delta;
    // Measure moments in the frame translating with the contents.
    // The hem offsets the cooked centroid from the drawn pivot.
    const auto Basis=Original->GetMassSpaceToWorldSpace();
    const V Inertia=Original->GetBodyInertiaTensor();
    const V Spin=Body->GetPhysicsAngularVelocityInRadians()+V(RigidBay.AngularImpulseVelocity());
    const V Momentum=Basis.TransformVectorNoScale(Inertia*Basis.InverseTransformVectorNoScale(Spin));
    const auto Torn=Panel.TearCanopy(At);
    check(Torn.Num()==4);
    Remove(Body);
    TArray<UPrimitiveComponent*,TInlineAllocator<4>> Released;
    double Kg=0.;
    V Centre=V::ZeroVector;
    for(const auto& Piece:Torn) {
        auto* Member=Add(Piece,Travel);
        Released.Add(Member);
        const double MemberKg=Member->GetMass();
        Centre+=Member->GetCenterOfMass()*MemberKg;
        Kg+=MemberKg;
    }
    if(!Spin.IsZero()) {
        // The rails now carry most of the mass at the two edges.
        // Solve the combined tensor including each centre's orbit.
        Centre/=Kg;
        V Column[3]{V::ZeroVector,V::ZeroVector,V::ZeroVector};
        for(auto* Member:Released) {
            const auto* Rigid=Member->GetBodyInstance();
            const auto FrameOfMass=Rigid->GetMassSpaceToWorldSpace();
            const V Principal=Rigid->GetBodyInertiaTensor();
            const V Offset=FrameOfMass.GetLocation()-Centre;
            const double Mass=Member->GetMass();
            for(int i=0;i<3;i++) {
                const V Axis=i==0?V::ForwardVector:i==1?V::RightVector:Up;
                Column[i]+=FrameOfMass.TransformVectorNoScale(Principal*FrameOfMass.InverseTransformVectorNoScale(Axis))+
                    (Offset^(Axis^Offset))*Mass;
            }
        }
        const auto& [X,Y,Z]=Column;
        const double Determinant=X|(Y^Z);
        check(Determinant>0.);
        V Turn=V(Momentum|(Y^Z),Momentum|(Z^X),Momentum|(X^Y))/Determinant;
        // A shorter fold must not create spin energy.
        const double Work=Turn|Momentum;
        if(Work>(Spin|Momentum)) Turn*=FMath::Sqrt((Spin|Momentum)/Work);
        for(auto* Member:Released) {
            Member->SetPhysicsLinearVelocity(Travel+(Turn^(Member->GetCenterOfMass()-Centre)));
            Member->SetPhysicsAngularVelocityInRadians(Turn);
        }
    }
    CaptureRelease(Released);
    if(Review) UE_LOG(LogTemp,Display,TEXT("Canvas separated at %.2f s, %.1f kg at %s"),
        Time,Panel.ContactMass,*At.ToCompactString());
}

void FStreet::Unbolt(UPrimitiveComponent* Object,FPart& Part)
{
    if(Part.ShopSign()) DisconnectSign(Object,Part);
    if(Part.Soffit()) for(USceneComponent* Child:Object->GetAttachChildren())
        if(auto* Diffuser=Cast<Mesh>(Child)) Diffuser->SetMaterial(0,Surface(TEXT("streetLensOff")));
    if(Part.Finish==TEXT("awning_steel")) Object->SetMaterial(2,Surface(TEXT("oxblood")));
    if(Part.FabricCanopy()&&!CanvasMotion.Contains(Object)) LoadCanvas(Object,Part.Center,V::ZeroVector);
    Part.ContactMass=Part.Finish==TEXT("cisternPlate")?Part.Kilograms():FixtureMass(Part,Tune);
    // Install the loose profile before simulation, as on checkpoint load.
    Part.Kind=FPart::Loose;
    if(auto* Stock=Displays.Find(Object)) {
        Stock->Disconnect(Surface(TEXT("streetLensOff")));
        Part.ContactMass=Stock->Mass;
    }
    SetDebrisDrag(Object,Part);
    Solid(Object,true,Part.ContactMass>0?Part.ContactMass:174,MovingCameraResponse(Part));
    if(Part.Soffit()&&Part.UV.B>=1&&Part.UV.B<=3) SoffitLights(Part.Site);
    Dirty=true;
}

static constexpr double PowderFillSeconds=.32;
static constexpr float MinimumAirDensity=.002f;

// Under load the rails scour their sockets on the way out. Ordinary
// support loss, falling hardware and checkpoint restoration do not.
static void VentSignSeats(FStreet& Street,const FPart& Piece)
{
    const auto& Blade=Street.Sites[Piece.Site].Signs[int(Piece.UV.B)];
    V Lower,Upper;
    if(!Blade.RailSeats(Lower,Upper)) return;
    const V Out=Blade.Angle.Vector();
    auto Vent=[&](V Pin,int Rail) {
        for(const auto& [Body,Bed]:Street.Parts) {
            if(Bed.Site!=Piece.Site||Bed.Kind!=FPart::Wall||Bed.Outline.Num()<3||!Bed.Masonry()||
                (Bed.Angle.Vector()|Out)<.999||!Bed.ClosestOnPrism(Pin).Equals(Pin,.0001)) continue;
            // A standing shell can include glass in the same prism.
            if(Bed.HasWindows()&&!Bed.WindowFrame().ContainsByPredicate([&](const FPart& Block) {
                return Block.ClosestOnPrism(Pin).Equals(Pin,.0001);
            })) continue;
            const double Depth=Bed.Size.X*.5-((Pin-Bed.Center)|Out);
            if(Depth<=0.) continue;
            // A 45-degree pullout cone flares by its embedded depth
            // on each side. Clear the mouth during the fill interval.
            const V Section=Blade.Trim[Rail].Value.GetScale3D()*100.;
            const double Width=FMath::Sqrt(Section.Y*Section.Z)+2.*Depth;
            const FLinearColor Powder=Bed.Spall()==ESpall::Brick?FLinearColor(.82f,.48f,.31f):FLinearColor(.72f,.69f,.62f);
            Street.Plume(Pin+Out*(Depth+.25),Out*(Width/PowderFillSeconds),
                float(Width/FStreet::FPlume::InitialWidth),0.f,1.f,Powder);
            if(Street.TitanRun) UE_LOG(LogTemp,Display,TEXT("Sign pullout %.2f rail %d bed %s depth %.2f width %.2f pin %s"),
                Street.Time,Rail,*Bed.Finish,Depth,Width,*Pin.ToCompactString());
            break;
        }
    };
    Vent(Lower,Blade.LowerRail);
    Vent(Upper,Blade.UpperRail);
}

void FBracketLoad::Release(FStreet& Street,UPrimitiveComponent* Body,double Scale) const
{
    auto& Part=Street.Parts.FindChecked(Body);
    if(Part.ShopSign()) VentSignSeats(Street,Part);
    Street.Unbolt(Body,Part);
    Street.Sound(TEXT("buckle1"),Point);
    if(Part.Finish==TEXT("compressor")) {
        if(Street.ControlRun||Street.Review) UE_LOG(LogTemp,Display,TEXT("Bracket failure %d load %.2f kN at %s"),
            Street.Frame-48,Down*Scale*.00001,*Point.ToCompactString());
    } else if(Part.FireEscape()) {
        if(Street.Review) UE_LOG(LogTemp,Display,TEXT("Escape torn from wall by %.1f kN"),Down*Scale*.00001);
    } else {
        if(Street.ControlRun) UE_LOG(LogTemp,Display,TEXT("Fitting release %d %s %.2f kN"),Street.Frame-48,
            *Part.Finish,Down*Scale*.00001);
        if(Street.Review) UE_LOG(LogTemp,Display,TEXT("Awning yielded %.2f under %.0f N at the rail"),Street.Time,FMath::Abs(Edge)*Scale*.01);
    }
}

bool FStreet::LoadCanopy(UPrimitiveComponent* Object,V Foot,double Force)
{
    const auto* Part=Parts.Find(Object);
    if(!Part||!FBracketLoad::Supported(*Part)) return false;
    if(Part->FabricCanopy()&&Force!=0.) LoadCanvas(Object,Foot,-Up*Force);
    FBracketLoad Bracket;
    Bracket.Add(*Part,Foot,Force);
    if(Bracket.Threshold(*Part,Tune)>=1.) return false;
    Bracket.Release(*this,Object,1.);
    return true;
}

// The speed change at a contact includes rotation about the true
// mass centre. The same point response applies to a pulled fastener
// and to a section of a freshly broken log.
struct FPointCompliance {
    V Spin;
    double InverseMass;
    FPointCompliance(UPrimitiveComponent* Body,V At,V Direction,double MinimumKg=1.) {
        const auto* Rigid=Body->GetBodyInstance();
        const auto Centre=Rigid->GetMassSpaceToWorldSpace();
        const V Torque=Centre.InverseTransformVectorNoScale((At-Centre.GetLocation())^Direction);
        const V Moment=Rigid->GetBodyInertiaTensor().ComponentMax(V(.001));
        const V Turn=Torque/Moment;
        Spin=Centre.TransformVectorNoScale(Turn);
        InverseMass=1./FMath::Max(MinimumKg,double(Body->GetMass()))+(Torque|Turn);
    }
};

// A retained plate can rotate about either contact. Solve the closing
// normal speeds together. Each impulse is applied once at its own lever.
static void BracePlate(FStreet& Street,FCreature& Driver,const FPart& Struck,const FHitResult& H,V Velocity,
    const FPointCompliance& Knuckle)
{
    auto* Object=H.GetComponent();
    auto& Carrier=Street.Player;
    // A blow and the wrist can bear on different members. The live
    // pivot always belongs to member zero, even when the jamb was hit.
    const auto* Joint=Street.BrickJoints.Find(Object);
    FPart Plate=Joint?Street.Parts.FindChecked(Object):Struck;
    Plate.Center=Object->GetComponentLocation();
    Plate.Angle=Object->GetComponentRotation();
    const V Patch=Object->GetComponentTransform().TransformPosition(Street.GripPatch);
    V Palm=Plate.ClosestOnPrism(Patch);
    if(Joint) {
        auto Pair=*Joint;
        Pair.Place(Plate);
        for(const auto& Link:Pair.Links) {
            const V Other=Link.Other.ClosestOnPrism(Patch);
            if(V::DistSquared(Patch,Other)<V::DistSquared(Patch,Palm)) Palm=Other;
        }
    }
    const V Face=Plate.Angle.Vector();
    const V N=((Carrier.Pos()-Palm)|Face)>0.?Face:-Face;
    const V Axis=Velocity.GetSafeNormal();
    const V At=H.ImpactPoint;
    const double Closing=Velocity.Size();
    if(Closing<=0.) return;
    const double A=1./Driver.PhysicalMass()+Knuckle.InverseMass;
    double Punch=Closing/A,Hand=0.;
    if(V::DistSquared(Patch,Palm)<=FMath::Square(.28*Carrier.Radius())) {
        const FPointCompliance Heel(Object,Palm,N);
        const double B=1./Carrier.PhysicalMass()+Heel.InverseMass;
        const V R=Palm-Object->GetBodyInstance()->GetMassSpaceToWorldSpace().GetLocation();
        const double C=(Axis|N)/Object->GetMass()+(Knuckle.Spin|(R^N));
        const double Press=(Object->GetPhysicsLinearVelocityAtPoint(Palm)-Carrier.Body->GetPhysicsLinearVelocity())|N;
        // A and B include both fighters' inverse masses. The remaining
        // plate response is positive semidefinite, so B-C*C/A > 0.
        Hand=FMath::Max(.0,(Press+C*Punch)/(B-C*C/A));
        Punch=(Closing+C*Hand)/A;
        if(Punch<0.) {Punch=0.; Hand=FMath::Max(.0,Press/B);}
    }
    if(Punch>0.) {
        Object->AddImpulseAtLocation(Axis*Punch,At);
        Driver.LoadImpact(-Axis*(Punch/Driver.PhysicalMass()));
    }
    if(Hand>0.) {
        Object->AddImpulseAtLocation(-N*Hand,Palm);
        Street.GuardImpulse=N*(Hand/Carrier.PhysicalMass());
    }
}

static void BreakLog(FStreet& Street,UPrimitiveComponent* Body,const FPart& Piece,V At,V Velocity,double StrikerKg)
{
    const FFractureBond Bond(Street,Body);
    const V Travel=Body->GetPhysicsLinearVelocity();
    const V Turn=Body->GetPhysicsAngularVelocityInRadians();
    const V Centre=Body->GetCenterOfMass();
    const V Axis=Piece.Angle.RotateVector(Up);
    const V Direction=Velocity.GetSafeNormal();
    const double Station=(At-Piece.Center)|Axis;
    FPart Half=Piece;
    Half.Wear=0.f;
    Half.Size.Z*=.5;
    Half.BulkDensity=Body->GetMass()/(2.*Half.Size.X*Half.Area());
    Street.Remove(Body);
    // Each half inherits its former rigid motion. A hit on the cut
    // loads both ends at the same speed. Else only one half is struck.
    struct FEnd {UPrimitiveComponent* Segment;V Carry,Spin;double Mass;};
    TArray<FEnd,TInlineAllocator<2>> Ends;
    UPrimitiveComponent* Segments[2];
    int NextEnd=0;
    double ContactMass=0.;
    for(double Side:{-1.,1.}) {
        Half.Center=Piece.Center+Axis*(.5*Side*Half.Size.Z);
        // Only the upper half of a fallen tree carries its branches.
        if(Piece.Finish==TEXT("bark")) Half.Finish=Side<0.?TEXT("log"):TEXT("bark");
        auto* Segment=Street.Add(Half,Travel,Turn);
        Segments[NextEnd++]=Segment;
        const V Carry=Travel+(Turn^(Segment->GetCenterOfMass()-Centre));
        if(Station*Side<-.0001) {
            Segment->SetPhysicsLinearVelocity(Carry);
            continue;
        }
        const FPointCompliance Response(Segment,At,Direction);
        Ends.Add({Segment,Carry,Response.Spin,1./Response.InverseMass});
        ContactMass+=Ends.Last().Mass;
    }
    const double Advance=Velocity.Size()*StrikerKg/(StrikerKg+ContactMass);
    for(const auto& End:Ends) {
        const double Impulse=Advance*End.Mass;
        End.Segment->SetPhysicsLinearVelocity(End.Carry+Direction*(Impulse/End.Segment->GetMass()));
        End.Segment->SetPhysicsAngularVelocityInRadians(Turn+End.Spin*Impulse);
    }
    Bond.TransferRetired(Street,[&](const FPart& Part) {
        return Street.Parts.Find(Segments[0])==&Part||Street.Parts.Find(Segments[1])==&Part;
    });
}

// Convert only the struck projection. Keep the same collision face
// for the next strike and transfer any tether before the frame moves.
bool FStreet::ResolveTrim(FHitResult& Hit)
{
    auto* Trim=Hit.GetComponent()==CementTrim?CementTrim:FrameTrim;
    if(!Trim||Hit.GetComponent()!=Trim||Hit.Item==INDEX_NONE) return false;
    const auto* Grouped=Buildings.Find(Trim);
    const int32* Owner=Grouped?Grouped->Find(Hit.Item):nullptr;
    if(!Owner) return false;
    const int32 Index=*Owner;
    FSite& Building=Sites[Index];
    const bool Rail=Trim==FrameTrim;
    const int32 Slot=Rail?Building.WindowRailSlot(Trim,Hit.Item):Building.Instances.IndexOfByPredicate([&](const auto& Pair) {
        return Pair.Key==Trim&&Pair.Value==Hit.Item;
    });
    FTransform Pose;
    if(Slot<Building.RoofEnd||!Trim->GetInstanceTransform(Hit.Item,Pose,true)||
       Pose.GetScale3D().GetMin()<.001) return false;
    OpenBuilding(Index);
    const FDeckCut Treads(Trim,Hit.Item);
    const FFractureBond Bond(*this,Trim,Hit.Item);
    if(!Building.RetireTrim(CementTrim,StockLenses,Slot)) return false;
    FPart Casting;
    Casting.Site=Index;
    Casting.Kind=FPart::Wall;
    Casting.Center=Pose.GetLocation();
    Casting.Angle=Pose.Rotator();
    Casting.Size=Pose.GetScale3D()*100.;
    Casting.Finish=Rail?TEXT("wroughtIron"):TEXT("cement");
    if(Rail) Casting.BulkDensity=FPart::HollowSteel;
    auto* NewBody=Add(Casting);
    Hit.Component=NewBody;
    Treads.RetainDeckTreads(*this,MakeArrayView(&NewBody,1));
    Hit.Item=INDEX_NONE;
    Bond.Transfer(*this,Casting);
    Dirty=true;
    return true;
}

// Resolve only the struck bay. A hand that stops in front of the
// recessed pane can still reach it later in the stroke. Point impacts
// already delivered by Chaos remain in the original wall coordinates.
bool FStreet::ResolveBay(FHitResult& Hit,float PadRadius)
{
    ResolveTrim(Hit);
    while(auto* SectionBody=Hit.GetComponent()) {
        const FPart* Found=Parts.Find(SectionBody);
        if(!Found||Found->Kind!=FPart::Wall||!Found->HasWindows()) return true;
        auto Sections=Found->SplitBays(Tune);
        if(Sections.IsEmpty()) {
            TArray<FPart> Panes;
            Sections=Found->WindowFrame(&Panes);
            Sections.Append(Panes);
        }
        if(Sections.IsEmpty()) return false;
        const FFractureBond BayBond(*this,SectionBody);
        const int BaySite=Found->Site;
        Remove(SectionBody);
        FHitResult Patch=Hit;
        Patch.Component=nullptr;
        double Closest=DBL_MAX;
        for(auto& Section:Sections) {
            Section.Kind=FPart::Wall;
            Section.GlazedBays=0;
            auto* Leaf=Add(Section);
            if(PadRadius>0.f) {
                // A broad wrist can meet the surrounding brick first,
                // even if its centre line points at glass. The existing
                // hulls include the recess and any earlier clipped cuts.
                FHitResult Seat;
                if(!Leaf->SweepComponent(Seat,Hit.TraceStart,Hit.TraceEnd,FQuat::Identity,
                    FCollisionShape::MakeSphere(PadRadius))||Seat.Distance>=Closest-.001) continue;
                Closest=Seat.Distance;
                Patch=Seat;
                Patch.Component=Leaf;
                Patch.bBlockingHit=Hit.bBlockingHit;
                continue;
            }
            const V Relative=Section.Angle.UnrotateVector(Hit.ImpactPoint-Section.Center);
            const FVector2D Q(Relative.Y+Section.Size.Y*.5,Relative.Z+Section.Size.Z*.5);
            // Convex sections use counterclockwise winding. Swept
            // contacts can lie slightly outside the edge of the prism.
            double Outside=0.;
            const FVector2D Bounds(Section.Size.Y,Section.Size.Z);
            auto A=Section.Outline.Last()*Bounds;
            for(auto Corner:Section.Outline) {
                const auto B=Corner*Bounds;
                Outside=FMath::Max(Outside,(Q-A)^(B-A).GetSafeNormal());
                A=B;
            }
            // The frame is published before its glazing. A tie on the
            // common boundary belongs to that projecting surface.
            if(Outside>=Closest-.001) continue;
            Closest=Outside;
            Patch.Component=Leaf;
        }
        BayBond.TransferRetired(*this,[&](const FPart& Piece) {
            return Piece.Site==BaySite&&Piece.Kind==FPart::Wall;
        });
        Hit=Patch;
    }
    return false;
}

// The mounting spindle enters the local infill. A detached piece
// against the hole or a jamb's bounding box cannot support the bolt.
static FHitResult DoorBearing(const FStreet& Street,int Site,const FTransform& Mount)
{
    const V Out=Mount.GetRotation().GetAxisX(),Start=Mount.GetLocation();
    for(const auto& [Body,Piece]:Street.Parts) {
        if(Piece.Site!=Site||Piece.Kind!=FPart::Wall||Piece.Finish!=Street.Sites[Site].Front||
           (Piece.Angle.Vector()|Out)<.999) continue;
        // Resolve the bolt on the clipped wall itself, including the
        // instant Add() has replaced the backing with new prisms.
        const V Face=Piece.Angle.Vector();
        const V Pin=V::PointPlaneProject(Start,Piece.Center+Face*(Piece.Size.X*.5),Face);
        if(!Piece.ClosestOnPrism(Pin).Equals(Pin,.0001)) continue;
        FHitResult Seat;
        Seat.Component=Body;
        Seat.bBlockingHit=true;
        Seat.Location=Seat.ImpactPoint=Pin;
        Seat.Normal=Seat.ImpactNormal=Face;
        return Seat;
    }
    return FHitResult();
}

static void DropDoorFittings(FStreet& Street,int Site,V Normal)
{
    if(!Street.Sites.IsValidIndex(Site)) return;
    auto& Building=Street.Sites[Site];
    for(int32 First:Building.DoorHardware) if(First!=INDEX_NONE) for(int Slot:{First,First+1}) {
        const auto& [Pool,Instance]=Building.Instances[Slot];
        FTransform Mount;
        if(!Pool->GetInstanceTransform(Instance,Mount,true)||Mount.GetScale3D().GetMin()<.001||
            (Mount.GetRotation().GetAxisX()|Normal)<.999||DoorBearing(Street,Site,Mount).bBlockingHit) continue;
        const FFractureBond Bond(Street,Pool,Instance);
        if(!Building.RetireTrim(Street.CementTrim,Street.StockLenses,Slot)) continue;
        FPart Fitting;
        Fitting.Site=Site; Fitting.Kind=FPart::Loose;
        Fitting.Finish=Slot==First?TEXT("iron"):TEXT("oxidized");
        Fitting.Center=Mount.GetLocation(); Fitting.Angle=Mount.Rotator();
        Fitting.Size=Mount.GetScale3D()*100.;
        // The wall spent the blow. Gravity and subsequent contact
        // with that moving wall drive the unseated metal.
        Street.Add(Fitting);
        Bond.Transfer(Street,Fitting);
    }
}

void ExposeWallCuts(FStreet& Street,TConstArrayView<FPart> Cuts)
{
    if(Cuts.IsEmpty()) return;
    const int Site=Cuts[0].Site;
    // Keep the remaining hull, attachment and component identity.
    for(auto& [Component,Neighbour]:Street.Parts) {
        if(Neighbour.Kind!=FPart::Wall||Neighbour.Site!=Site) continue;
        bool Opened=false;
        for(const auto& Cut:Cuts) if(Cut.Kind==FPart::Loose) Opened|=Neighbour.ExposeCut(Cut);
        if(auto* SurfaceMesh=Cast<Skin>(Component);SurfaceMesh&&Opened) {
            Street.WallMesh(Neighbour,SurfaceMesh);
            if(Street.MasonryRun) UE_LOG(LogTemp,Display,TEXT("Newly exposed bed at site %d with %d torn edges"),
                Site,Neighbour.TornEdges.Num());
        }
    }
}

// The two mounting rails enter the masonry at their inboard ends. A
// detached plug may still fill the hole until the next physics step.
void DropUnsupportedSign(FStreet& Street,const FPart& Wall)
{
    if(!Street.Sites.IsValidIndex(Wall.Site)||Wall.Outline.Num()<3) return;
    const auto& Signs=Street.Sites[Wall.Site].Signs;
    for(int i=0;i<Signs.Num();++i) {
        const auto& Sign=Signs[i];
        V Lower,Upper;
        if((Sign.Angle.Vector()|Wall.Angle.Vector())<.999||!Sign.RailSeats(Lower,Upper)) continue;
        auto Bears=[&](const FPart& Bed) {
            return Bed.ClosestOnPrism(Lower).Equals(Lower,.0001)||Bed.ClosestOnPrism(Upper).Equals(Upper,.0001);
        };
        if(!Bears(Wall)) continue;
        UPrimitiveComponent* Cabinet=nullptr;
        for(const auto& [Body,Piece]:Street.Parts) if(Piece.Site==Wall.Site) {
            if(Piece.Kind==FPart::Wall&&Piece.Outline.Num()>=3&&Piece.Masonry()&&Bears(Piece)&&
               (!Piece.HasWindows()||Piece.WindowFrame().ContainsByPredicate(Bears))) return;
            if(Piece.Kind==FPart::Prop&&Piece.ShopSign()&&int(Piece.UV.B)==i) Cabinet=Body;
        }
        // The strike already drove the plug. Let the cabinet fall
        // under gravity without applying that impulse a second time.
        if(Cabinet) Street.Unbolt(Cabinet,Street.Parts.FindChecked(Cabinet));
        return;
    }
}

// The embedded end of a sill occupies the same bed as the masonry.
// Fit the loose casting against all surviving stone. Only the stone
// directly under the strike can take the rest of the blow.
static FHitResult CastingSeat(const FStreet& Street,FPart& Plug,V At,V Drive,double Radius)
{
    const V Out=Plug.Angle.Vector();
    const V Front=Plug.Center+Out*(.5*Plug.Size.X);
    const double Inward=-(Drive|Out);
    double Depth=Plug.Size.X;
    double Nearest=Radius*Radius;
    FHitResult Back;
    for(const auto& [Body,Sheet]:Street.Parts) {
        if(Sheet.Kind!=FPart::Wall||Sheet.Site!=Plug.Site||Sheet.CastWall()||!Sheet.Masonry()||
           !Sheet.Angle.Equals(Plug.Angle,.0001)) continue;
        const V Plane=Sheet.Center+Out*(.5*Sheet.Size.X);
        const double Gap=(Front-Plane)|Out;
        if(Gap<=0.||Gap>Depth) continue;
        auto Seat=[&](const FPart& Stone) {
            V Patch;
            if(FPart::MortarContact(Plug,Stone,Patch)<=0.) return;
            if(Gap<Depth) {Depth=Gap;Nearest=Radius*Radius;Back=FHitResult();}
            if(Inward<=UE_SMALL_NUMBER) return;
            const double Travel=((At-Plane)|Out)/Inward;
            if(Travel<0.) return;
            V Pin=At+Drive*Travel;
            // An oblique blow on a balcony can cross its upper surface
            // before reaching the wall. The cantilever still presses its
            // heel into the mortar directly behind the struck edge.
            if(!Plug.ClosestOnPrism(Pin).Equals(Pin,.0001)) Pin=V::PointPlaneProject(At,Plane,Out);
            if(!Plug.ClosestOnPrism(Pin).Equals(Pin,.0001)||!Stone.ClosestOnPrism(Pin).Equals(Pin,.0001)) {
                // The centre of a broad blow can be over a window as
                // well as past a corner. A continuous sill still bears
                // on the jamb. MortarContact clipped this casting against
                // this solid cell, so an empty opening has no seat.
                if(Nearest<=0.) return;
                // An aperture retains the course around it. A torn
                // corner does not. Inside the width of the wall stay
                // on the surviving outline, including after a prior cut.
                const V Local=Sheet.Angle.UnrotateVector(Pin-Sheet.Center);
                if(FMath::Abs(Local.Y)<=.5*Sheet.Size.Y&&
                   (Sheet.Outline.Num()<3||!Sheet.ClosestOnPrism(Pin).Equals(Pin,.0001))) return;
                const V Bed=V::PointPlaneProject(Patch,Plane,Out);
                const double Offset=V::DistSquared(Bed,V::PointPlaneProject(At,Plane,Out));
                if(Offset>=Nearest) return;
                Nearest=Offset;
                Pin=Bed;
            } else Nearest=0.;
            Back.Component=Body;
            Back.bBlockingHit=true;
            Back.Location=Back.ImpactPoint=Pin;
            Back.Normal=Back.ImpactNormal=Out;
        };
        if(Sheet.HasWindows()) {
            for(const auto& Cell:Sheet.WindowFrame()) Seat(Cell);
        } else Seat(Sheet);
    }
    if(Depth<Plug.Size.X) {
        // Keep the original load and exterior face. Never spawn the
        // released hull inside the bearing and let Chaos eject it.
        const double Kg=Plug.Kilograms();
        Plug.Center=Front-Out*(.5*Depth);
        Plug.Size.X=Depth;
        Plug.BulkDensity=Kg/(Depth*Plug.Area());
    }
    return Back;
}

// Budget the existing flakes by the length of the released edges.
// Each split has two moving lips. The original rebate is not a cut.
struct FGlassLips {
    struct FLip { V A,B,Motion,Spin; double Length; };
    TArray<FLip> Lips;
    double CutLength=0.;
    V HalfSheet=V::ZeroVector;

    void Gather(const FPart& Parent,const FPart& Shard,V Travel,V Spin,V Hub) {
        if(Parent.Outline.Num()<3||Shard.Outline.Num()<3) return;
        HalfSheet=Shard.Angle.Vector()*(Shard.Size.X*.5);
        auto Corner=[&](FVector2D Q) {
            return Shard.Center+Shard.Angle.RotateVector(V(0.,Q.X-.5,Q.Y-.5)*Shard.Size);
        };
        V A=Corner(Shard.Outline.Last());
        for(auto Q:Shard.Outline) {
            const V B=Corner(Q);
            const V Mid=Parent.Angle.UnrotateVector((A+B)*.5-Parent.Center);
            const FVector2D Probe(.5+Mid.Y/Parent.Size.Y,.5+Mid.Z/Parent.Size.Z);
            bool Perimeter=false;
            FVector2D Start=Parent.Outline.Last();
            for(auto End:Parent.Outline) {
                if(FMath::Abs((Probe-Start)^(End-Start))<1.e-8&&!Start.Equals(End,1.e-8)) {Perimeter=true;break;}
                Start=End;
            }
            const double Length=V::Dist(A,B);
            if(!Perimeter&&Length>.001) {
                Lips.Add({A,B,Travel+(Spin^(A-Hub)),Spin,Length});
                CutLength+=Length;
            }
            A=B;
        }
    }

    void Shed(FStreet& Street,int Flakes) const {
        int NextFlake=0;
        double Run=0.;
        for(const auto& Lip:Lips) {
            while(NextFlake<Flakes) {
                const double Along=(NextFlake+.5)*CutLength/Flakes-Run;
                if(Along>=Lip.Length) break;
                const V Offset=(Lip.B-Lip.A)*(Along/Lip.Length);
                Street.Eject(Lip.A+Offset,Lip.Motion+(Lip.Spin^Offset),1,ESpall::Glass,HalfSheet);
                ++NextFlake;
            }
            Run+=Lip.Length;
        }
    }
};

static bool SeatsBar(const FPart& Core,const FPart& Cover)
{
    return Core.Site==Cover.Site&&(Core.Kind==FPart::Column||Core.Kind==FPart::Pier)&&
        Core.Angle.Equals(Cover.Angle,.001)&&Core.Size.X<Cover.Size.X&&Core.Size.Y<Cover.Size.Y&&
        V::DistSquared2D(Cover.Center,Core.Center)<.0001&&
        FMath::IsNearlyEqual(FMath::Abs(Cover.Center.Z-Core.Center.Z),.5*(Core.Size.Z+Cover.Size.Z),.01);
}

UPrimitiveComponent* FStreet::ReplacePanes(UPrimitiveComponent* Shell,const FPart& FramePart,V Travel,V Turn)
{
    const FFractureBond SashAnchor(*this,Shell);
    Remove(Shell);
    auto* Open=Add(FramePart,Travel,Turn);
    SashAnchor.Transfer(*this,FramePart);
    CaptureRelease(MakeArrayView(&Open,1));
    return Open;
}

// Both a falling course and a loose surround can open a bed
// without severing the frame. Use the actual turning shell and
// project out of any missing window onto the fired face.
void FStreet::ShedCourses(UPrimitiveComponent* Shell,const FPart& Piece,const FHitResult& Strike,double Shock,int PriorBeds)
{
    const int Opened=CrumbledBeds(Piece,Tune)-PriorBeds;
    if(Opened<=0) return;
    FPart Panel=Piece;
    Panel.Center=Shell->GetComponentLocation();
    Panel.Angle=Shell->GetComponentRotation();
    const V Joint=Panel.SpallSite(Strike.ImpactPoint,Panel.WindowFrame());
    const V Flow=Shell->GetPhysicsLinearVelocityAtPoint(Joint);
    const double Slip=FMath::Min(Shock,FMath::Sqrt(2.*Tune.Gravity*Panel.CourseHeight()));
    ShedBed(Joint,Panel.Angle.Quaternion(),Flow,Slip,Opened);
    if(Review&&Piece.Kind==FPart::FallingSpan) UE_LOG(LogTemp,Display,TEXT("Mortar release %.3f beds %d wear %.3f speed %.1f height %.1f"),
        Time,Opened,Piece.Wear,Slip,Joint.Z);
}

// The pane can fail before the mortar both in flight and in a pile.
// Use the contact work at the rim even when the centre keeps moving.
bool FStreet::ShedPanes(UPrimitiveComponent* Shell,FPart& Piece,const FHitResult& Strike,double Shock)
{
    if(!Piece.GlazedBays||!Piece.HasWindows()||Shock<Tune.GlassShock) return false;
    FPart FramePart=Piece;
    FramePart.Center=Shell->GetComponentLocation();
    FramePart.Angle=Shell->GetComponentRotation();
    TArray<FPart> Panes;
    FramePart.WindowFrame(&Panes);
    const V Turn=Shell->GetPhysicsAngularVelocityInRadians();
    FramePart.GlazedBays&=FramePart.IntactGlass(Panes,Strike.ImpactPoint,Turn,Shock,Tune.GlassShock);
    const uint8 BrokenGlass=Piece.GlazedBays&~FramePart.GlazedBays;
    if(!BrokenGlass) return false;
    const V Travel=Shell->GetPhysicsLinearVelocity();
    for(const auto& Pane:Panes) if(Pane.GlazedBays&BrokenGlass) {
        const V Flow=Travel+(Turn^(Pane.Center-FramePart.Center));
        Eject(Pane.Center,Flow+Strike.ImpactNormal*155.,13,ESpall::Glass);
    }
    if(FramePart.Kind==FPart::Loose) {
        // Later bearing reactions in this solve still address Shell.
        // Spend the pane now so a sill fracture cannot shed it twice.
        Piece.GlazedBays=FramePart.GlazedBays;
        return true;
    }
    // FailureFront measures displacement from the original bearing.
    const V Seat=Piece.Center;
    auto* Open=ReplacePanes(Shell,FramePart,Travel,Turn);
    Parts.FindChecked(Open).Center=Seat;
    if(Review||Stress) UE_LOG(LogTemp,Display,TEXT("Sash released in flight %.2f shock %.1f height %.1f"),Time,Shock,FramePart.Center.Z);
    return true;
}

// Only the bulk speed change bends a floor. A rim blow on a wall
// also loads the frame through the approach speed and the lever.
double FStreet::BendSpan(UPrimitiveComponent* Shell,FPart& Piece,const FHitResult& Strike,double DV,double Approach)
{
    const double Lever=(Strike.ImpactPoint-Shell->GetComponentLocation()).Size()/Piece.Size.GetMax();
    const bool FloorImpact=Piece.Deck();
    const double Shock=FPart::ImpactWorkSpeed(DV,FloorImpact?0.:Approach);
    const int PriorBeds=CrumbledBeds(Piece,Tune);
    if(!FloorImpact||FMath::Max(DV,Approach)>=Piece.Endurance())
        Piece.Wear+=FMath::Max(0.,Shock-6.)*(1+Lever)/(112.*Tune.BendScale(Piece));
    ShedCourses(Shell,Piece,Strike,Shock,PriorBeds);
    return Shock;
}

// A large shoulder loads a patch of masonry at once. Sort the courses
// before replacing any components. Each bay draws from the same finite
// work and impulse, including the cost of turning an off-centre panel.
static double StrikeScale(double Kg,const FStreetTuning& Settings)
{
    return Kg>Settings.PanelMass?FMath::Pow(Kg/Settings.PanelMass,1./3.):1.;
}

static float BodyForce(double Work,double Kg,const FStreetTuning& Settings)
{
    // The limit is proportional to the moving mass. Raise it here,
    // before allocating any of the contact work to a second material.
    return float(FMath::Min(1.54*FMath::Max(1.,Kg/Settings.PanelMass),Work/20400.));
}

static double SeamWork(const FPart& Bay,const FStreetTuning& Settings)
{
    const double Bonds=Bay.Spall()==ESpall::Brick?Settings.BrickBonds:Settings.StoneBonds;
    double Length=0.;
    const FVector2D Size(Bay.Size.Y,Bay.Size.Z);
    auto Previous=Bay.Outline.Last()*Size;
    for(const auto& Corner:Bay.Outline) {
        const auto Point=Corner*Size;
        Length+=(Point-Previous).Size();
        Previous=Point;
    }
    const double Crush=Length*Settings.PanelSeam*Bay.Size.X*Bonds*Settings.BendScale(Bay);
    // A surviving sliver cannot cost more than crushing all of it.
    const double Whole=Bay.Area()*Bay.Size.X*Bonds;
    return FMath::Min(Whole,FMath::Max(Crush,38000.*FMath::Max(0.f,Settings.Threshold(Bay)-Bay.Wear)));
}

static UPrimitiveComponent* ReleaseBalustrade(FStreet& Street,int Site,int Slot,const FTransform& Mount)
{
    auto& Building=Street.Sites[Site];
    const auto& [Iron,Crown]=Building.Instances[Slot];
    const FFractureBond Weld(Street,Iron);
    const FDeckCut Top(Iron,Crown);
    if(!Building.RetireTrim(Street.CementTrim,Street.StockLenses,Slot)) return nullptr;
    FPart Rail;
    Rail.Kind=FPart::Loose;
    Rail.Finish=TEXT("balustrade");
    Rail.Site=Site;
    Rail.Center=Mount.GetLocation()-FBalustrade::Crown();
    Rail.Angle=Mount.Rotator();
    Rail.Size=FBalustrade::Extent();
    auto* Loose=Street.Add(Rail);
    Top.RetainDeckTreads(Street,MakeArrayView(&Loose,1));
    Weld.TransferRetired(Street,[&](const FPart& Piece){
        return Piece.Site==Site&&Piece.Finish==Rail.Finish&&Piece.Center.Equals(Rail.Center);
    });
    Street.Dirty=true;
    return Loose;
}

// When the wall below a balcony tears away, release both the slab
// and its steel. Either concrete piece may have been the first hit.
static void DropBalconies(FStreet& Street,TConstArrayView<FPart> Torn)
{
    auto& Building=Street.Sites[Torn[0].Site];
    for(const auto& Pair:Building.Balconies) {
        const auto& [Iron,Crown]=Building.Instances[Pair.Y];
        FTransform Mount;
        if(Building.RetiredTrim.Contains(Pair.Y)||!Iron->GetInstanceTransform(Crown,Mount,true)) continue;
        const V Out=Mount.GetUnitAxis(EAxis::X);
        const V Centre=Mount.GetLocation()-FBalustrade::Crown();
        const V Root=Centre-Up*(.5*FBalustrade::Extent().Z);
        if(!Torn.ContainsByPredicate([&](const FPart& Bay) {
            if((Bay.Angle.Vector()|Out)<.999) return false;
            const V Pin=V::PointPlaneProject(Root,Bay.Center+Out*(.5*Bay.Size.X),Out);
            return Bay.ClosestOnPrism(Pin).Equals(Pin,.001);
        })) continue;

        const auto& [Pool,Index]=Building.Instances[Pair.X];
        FTransform Seat;
        if(!Building.RetiredTrim.Contains(Pair.X)&&Pool->GetInstanceTransform(Index,Seat,true)) {
            const FFractureBond Bond(Street,Pool,Index);
            const FDeckCut Deck(Pool,Index);
            if(!Building.RetireTrim(Street.CementTrim,Street.StockLenses,Pair.X)) continue;
            FPart Slab;
            Slab.Kind=FPart::Loose;
            Slab.Site=Torn[0].Site;
            Slab.Finish=TEXT("cement");
            Slab.Center=Seat.GetLocation();
            Slab.Angle=Seat.Rotator();
            Slab.Size=Seat.GetScale3D()*100.;
            // The shallow sill shares the inner end of the slab. Split
            // them at the sill nose so the two new bodies never overlap.
            const auto& [Bed,Id]=Building.Instances[Pair.X-1];
            FTransform Edge;
            if(Bed==Pool&&Pool->GetInstanceTransform(Id,Edge,true)) {
                const double Lap=((Edge.GetLocation()-Slab.Center)|Out)+50.*Edge.GetScale3D().X+.5*Slab.Size.X;
                if(Lap>0.&&Lap<Slab.Size.X) {
                    const double Kg=Slab.Kilograms();
                    Slab.Center+=Out*(.5*Lap);
                    Slab.Size.X-=Lap;
                    Slab.BulkDensity=Kg/(Slab.Size.X*Slab.Area());
                }
            }
            auto* Free=Street.Add(Slab);
            Deck.RetainDeckTreads(Street,MakeArrayView(&Free,1));
            Bond.Transfer(Street,Slab);
        }
        ReleaseBalustrade(Street,Torn[0].Site,Pair.Y,Mount);
    }
}

// Shallow sills are embedded in the wall and can pin a loose bay.
static void DropWindowSills(FStreet& Street,TConstArrayView<FPart> Torn)
{
    if(Torn.IsEmpty()||!Street.CementTrim) return;
    DropBalconies(Street,Torn);
    auto& Building=Street.Sites[Torn[0].Site];
    for(int Slot=Building.RoofEnd;Slot<Building.Instances.Num();++Slot) {
        const auto& [Pool,Instance]=Building.Instances[Slot];
        if(Pool!=Street.CementTrim||Building.RetiredTrim.Contains(Slot)) continue;
        FTransform Mount;
        if(!Pool->GetInstanceTransform(Instance,Mount,true)) continue;
        const V Out=Mount.GetUnitAxis(EAxis::X);
        FPart Sill;
        Sill.Site=Torn[0].Site;
        Sill.Center=Mount.GetLocation();
        Sill.Angle=Mount.Rotator();
        Sill.Size=Mount.GetScale3D()*100.;
        Sill.Kind=FPart::Loose;
        Sill.Finish=TEXT("cement");
        if(Sill.Size.GetMin()<=0.) continue;
        for(const auto& Bay:Torn) {
            // The crack can run across a sill instead of around it.
            // Test the actual bearing, not the width of one broken piece.
            if((Bay.Angle.Vector()|Out)<.999||Sill.Size.X>Bay.Size.X||
               Sill.Size.Y>=Building.Size.Y||Sill.Size.Z>=Bay.Size.Z) continue;
            const V Front=Bay.Center+Out*(.5*Bay.Size.X);
            const V Foot=V::PointPlaneProject(Sill.Center,Front,Out);
            const double Depth=((Sill.Center-Foot)|Out)+.5*Sill.Size.X;
            if(Depth<=0.||Depth>Sill.Size.X||!Bay.ClosestOnPrism(Foot).Equals(Foot,.001)) continue;
            const FFractureBond Bond(Street,Pool,Instance);
            const FDeckCut Treads(Pool,Instance);
            if(!Building.RetireTrim(Street.CementTrim,Street.StockLenses,Slot)) break;
            const double Kg=Sill.Kilograms();
            Sill.Size.X=Depth;
            Sill.Center=Foot+Out*(.5*Depth);
            Sill.BulkDensity=Kg/(Depth*Sill.Area());
            auto* Free=Street.Add(Sill);
            Treads.RetainDeckTreads(Street,MakeArrayView(&Free,1));
            Bond.Transfer(Street,Sill);
            break;
        }
    }
}

// The storey's weather face follows sloping mortar beds. Its backing
// bears on horizontal slabs. When a bay shears off, keep the courses
// trapped against intact deck edges in the wall. A panel as tall as
// the whole storey cannot pass through the clear opening.
static void ShearAtDecks(FStreet& Street,FPart& Bay)
{
    if(!Bay.HasWindows()) return;
    const double Middle=Bay.Size.Z*.5;
    const double Base=Bay.Center.Z-Middle;
    double Low=0.,High=Bay.Size.Z;
    for(const auto& Entry:Street.Parts) {
        const auto& Slab=Entry.Value;
        if(Slab.Site!=Bay.Site||Slab.Kind!=FPart::Floor||!Slab.Deck()||!Slab.Outline.IsEmpty()) continue;
        const double Level=Slab.Center.Z-Base;
        if(Level<Middle) Low=FMath::Max(Low,Level+.5*Slab.Size.Z);
        else High=FMath::Min(High,Level-.5*Slab.Size.Z);
    }
    if(Low>=Middle||High<=Middle) return;
    // Mirror the central seed across each bearing plane. Cells returns
    // complementary polygons with the original facade coordinates.
    const double Across=.5*Bay.Size.Y;
    TArray<FVector2D> Seeds={{Across,Middle}};
    if(Low>Street.Tune.JointCrush) Seeds.Emplace(Across,2.*Low-Middle);
    if(Bay.Size.Z-High>Street.Tune.JointCrush) Seeds.Emplace(Across,2.*High-Middle);
    if(Seeds.Num()==1) return;
    auto Courses=Bay.Cells(Seeds);
    if(Courses.Num()!=Seeds.Num()) return;
    Bay=MoveTemp(Courses[0]);
    for(int i=1;i<Courses.Num();++i) Street.Add(Courses[i]);
}

static bool DriveBays(FStreet& Street,const FHitResult& Strike,const FPart& Source,V Velocity,
    double Kg,double Work,double Pad,UPrimitiveComponent* Striker)
{
    const int Site=Source.Site;
    if(!Street.Sites.IsValidIndex(Site)) return false;
    const auto& Settings=Street.Tune;
    const V At=Strike.ImpactPoint,Out=Source.Angle.Vector();
    const double Closing=FMath::Abs(Velocity.GetSafeNormal()|Out);
    Work*=Closing*Closing;
    if(Work<=0.) return false;
    // The compressed patch is only the start of the crack. Beyond its
    // rim the same work can reach a further band of masonry. The cut
    // and motion bills below still bound the actual released area.
    const double Bonds=Source.Spall()==ESpall::Brick?Settings.BrickBonds:Settings.StoneBonds;
    const double Reach=Pad+FMath::Sqrt(Work/(PI*Source.Size.X*Bonds));
    struct FCourse { UPrimitiveComponent* Body; TArray<FPart> Bays; TArray<UPrimitiveComponent*> Bodies; };
    TArray<FCourse> Courses;
    for(const auto& [Body,Part]:Street.Parts) {
        if(Part.Site!=Site||Part.Kind!=FPart::Wall||Part.Outline.Num()<3||
           !(Part.HasWindows()||(Part.Masonry()&&!Part.Facing.IsEmpty()&&Part.Facing==Street.Sites[Site].Top))||
           (Part.Angle.Vector()|Out)<-.001||V::DistSquared(Part.ClosestOnPrism(At),At)>Reach*Reach) continue;
        auto& Row=Courses.AddDefaulted_GetRef();
        Row.Body=Body;
        Row.Bays=Part.SplitBays(Settings,V::ZeroVector,nullptr,{},nullptr,true);
        if(Row.Bays.IsEmpty()) Row.Bays.Add(Part);
    }
    struct FTarget { int Row,Index; double Distance; };
    TArray<FTarget> Targets;
    for(int r=0;r<Courses.Num();++r) for(int i=0;i<Courses[r].Bays.Num();++i) {
        const auto& Bay=Courses[r].Bays[i];
        // A broad shoulder can reach a jamb long before the centre
        // of a neighbouring panel. Use the same physical footprint as
        // the course test. Still pay for the whole perimeter on release.
        const double Distance=V::DistSquared(Bay.ClosestOnPrism(At),At);
        if(Distance<=Reach*Reach) Targets.Add({r,i,Distance});
    }
    Targets.Sort([](const FTarget& A,const FTarget& B){return A.Distance<B.Distance;});
    if(Targets.IsEmpty()) return false;
    FStreet::FFacadeLoad Load{Work,FMath::Sqrt(20000.*Kg*Work),{}};
    // A solved shoulder reports only its arrest into the wall. The
    // body still sweeps along the facade. That slip turns the impulse
    // on the outer row, so the load can spill sideways past the hip.
    const V Slip=V::VectorPlaneProject(Striker&&Striker->IsSimulatingPhysics()?
        Striker->GetPhysicsLinearVelocityAtPoint(At):Velocity,Out);
    const double Approach=Load.Impulse/Kg;
    const V Sweep=Slip.GetClampedToMaxSize(Approach*Settings.RubbleGrip)/Approach;
    const auto& Torn=Load.Torn;
    for(const auto& Target:Targets) {
        auto& Row=Courses[Target.Row];
        auto& Bay=Row.Bays[Target.Index];
        const V Face=Bay.Angle.Vector();
        const bool Return=(Face|Out)<.999;
        const V Seat=Bay.ClosestOnPrism(At);
        // Where two elevations meet, a dressing course can pull
        // the return into the cross street. Require an opened bed on
        // the struck elevation within the physical mortar strip. Never
        // send a load through the corner of an empty room.
        if(Return&&!Torn.ContainsByPredicate([&](const FPart& Piece) {
            return (Piece.Angle.Vector()|Out)>.999&&
                V::DistSquared(Piece.ClosestOnPrism(Seat),Seat)<=FMath::Square(Settings.PanelSeam);
        })) continue;
        if(Load.Work<SeamWork(Bay,Settings)) break;
        // Publish the unstruck neighbours too, preserving the original UVs
        // and mortar beds. A later impact can still open those panels.
        if(Row.Bodies.IsEmpty()) {
            if(Row.Bays.Num()==1) Row.Bodies.Add(Row.Body);
            else {
                const FFractureBond Bond(Street,Row.Body);
                Street.Remove(Row.Body);
                for(auto& Panel:Row.Bays) {
                    Panel.Kind=FPart::Wall;
                    Row.Bodies.Add(Street.Add(Panel));
                }
                Bond.TransferRetired(Street,[&](const FPart& Piece){return Piece.Site==Site&&Piece.Kind==FPart::Wall;});
            }
        }
        FHitResult Patch=Strike;
        Patch.Component=Row.Bodies[Target.Index];
        Patch.Item=INDEX_NONE;
        Patch.Location=Patch.ImpactPoint=Seat;
        if(Return) Patch.Normal=Patch.ImpactNormal=Face;
        // Compressed panels travel into the room. Beyond the contact
        // patch a bending wall peels outwards against the remaining
        // frame. The impulse and its turning work come from this blow.
        const V Drive=(Velocity|Out)<0.?-Out:Out;
        // The deck stops the inner edge. Adjacent bays on that
        // bearing rock out of the street face, shedding their sills.
        // Taper the force smoothly without stalling a row at zero.
        const bool Direct=Patch.ImpactPoint.Equals(At,.001);
        // Keep the normal direction at the compressed centre. On the
        // peeling face the slip consumes part of the same impulse, never
        // a second kick. Compliance at the real contact pays for spin.
        const V Travel=Return?(Face+Out*Settings.RubbleGrip).GetSafeNormal():
            Direct?Drive:(-Drive+Sweep).GetSafeNormal();
        const double Falloff=FMath::SmoothStep(0.,Reach,FMath::Sqrt(Target.Distance));
        const double Speed=Load.Impulse/Kg*(1.-Settings.PanelGrip*Falloff);
        Street.Impact(Patch,Travel*Speed,float(Load.Work/38000.),Kg,Striker,nullptr,nullptr,&Load);
        if(Load.Impulse<=0.) break;
    }
    // Re-evaluate the boundary after all paid loads have arrived. A
    // newly unsupported sash cannot be charged as another direct hit.
    // A blown-out bay makes the street unsafe even if the frame stands.
    if(!Torn.IsEmpty()) Street.Incident(At,true);
    DropWindowSills(Street,Torn);
    ExposeWallCuts(Street,Torn);
    for(const auto& Bay:Torn) {
        if(Bay.HasWindows()) {
            auto Rim=Bay.WindowFrame();
            if(!Rim.IsEmpty()) Street.CheckWallSupport(Rim[0]);
        } else Street.CheckWallSupport(Bay);
        DropUnsupportedSign(Street,Bay);
    }
    return !Torn.IsEmpty()||!Street.Parts.Contains(Strike.GetComponent());
}

void FStreet::Impact(const FHitResult& H,V Velocity,float Force,double StrikerKg,UPrimitiveComponent* Striker,
    const FPanePulse* Pulse,const V* CastingContact,FFacadeLoad* Load)
{
    UPrimitiveComponent* Object=H.GetComponent();
    if(!Object||Force<=0) return;
    ThawDebris(Object);
    const V At=H.ImpactPoint;
    V Axis=Velocity.GetSafeNormal();
    if(const auto* Id=SignalParts.Find({Object,H.Item})) {
        auto& Signal=Crossings[*Id];
        if(Signal.Slots.IsEmpty()) return;
        if(Signal.Carries(Object,H.Item)) {
            // A lateral blow can tear the wire out of its clips
            // without knocking down either supporting mast.
            if(Force>=Tune.MastBreak*.21) {
                DisconnectSignal(Signal,false,true,Dir(Velocity),false);
                Dirty=true;
            }
            return;
        }
        Signal.LoadSocket(At,Force,Tune.MastBreak);
        Dirty=true;
        if(Signal.Wear>=Tune.MastBreak) DisconnectSignal(Signal,true,false,Dir(Velocity),false);
        return;
    }
    FPart* Found=Parts.Find(Object);
    double StrikeSpeedSq=Velocity.SizeSquared();
    // Only the closing part of a swipe drives into the road. Spend
    // the same fraction of work on intact tiles and on exposed beds.
    // Keep the full direction for the outgoing spray of chips.
    if(Object==Asphalt||(Found&&Found->Kind==FPart::Road)) {
        const double Closing=FMath::Clamp(-(Axis|H.ImpactNormal),0.,1.);
        if(Closing==0.) return;
        const double Share=Closing*Closing;
        Force*=Share;
        StrikeSpeedSq*=Share;
    }
    const double Scale=StrikeScale(StrikerKg,Tune);
    // Force already includes striker mass for a shoulder or a swing.
    // 38 kJ per unit must stay fixed for a metered remainder (sill,
    // pane or girder). Applying the multiplier twice creates work.
    const double PunchWork=FMath::Min(38000.*Force,.00005*StrikerKg*StrikeSpeedSq);
    // Count only bodies that registered successfully. The outer strike
    // sees all of its bays. Never add child pulses to the parent again.
    const bool MineralBreak=Found&&Found->Masonry();
    const double BeforeBreak=LooseMassTotal;
    ON_SCOPE_EXIT {
        RecordBreak(At,H.ImpactNormal,LooseMassTotal-BeforeBreak,PunchWork,MineralBreak);
    };
    if(Object==Asphalt) {
        if(Force>Tune.AsphaltBreak&&H.ImpactNormal.Z>.62) Crater(H.Item,At,Velocity,PunchWork);
        return;
    }
    if(Object==CementTrim||Object==FrameTrim) {
        FHitResult Casting=H;
        if(ResolveTrim(Casting)) {
            Impact(Casting,Velocity,Force,StrikerKg,Striker);
            return;
        }
    }
    if(auto* Pool=Buildings.Find(Object)) {
        if(auto* Site=Pool->Find(H.Item)) {
            auto& Building=Sites[*Site];
            if(Object==FrameTrim&&StrikerKg>=Tune.PanelMass) {
                const int Slot=Building.Instances.IndexOfByPredicate([&](const auto& Entry){
                    return Entry.Key==Object&&Entry.Value==H.Item;
                });
                for(const auto& Pair:Building.Balconies) {
                    if(Slot<=Pair.X||Slot>Pair.Y) continue;
                    const auto& [Iron,Crown]=Building.Instances[Pair.Y];
                    FTransform Mount;
                    const double Work=PunchWork-38000.*Tune.AttachmentBreak;
                    if(Work<=0.||Building.RetiredTrim.Contains(Pair.Y)||
                       !Iron->GetInstanceTransform(Crown,Mount,true)||Mount.GetScale3D().GetMin()<=0.) return;
                    const int Id=*Site;
                    OpenBuilding(Id);
                    auto* Rail=ReleaseBalustrade(*this,Id,Pair.Y,Mount);
                    if(!Rail) return;
                    // The first bar reached takes the load for the whole
                    // welded frame. Pay for the anchors, translation and
                    // rotation before loading the concrete at its foot.
                    const FPointCompliance Response(Rail,At,Axis);
                    const double Speed=FMath::Sqrt(20000.*Work/StrikerKg);
                    const double Impulse=Speed/(1./StrikerKg+Response.InverseMass);
                    Rail->AddImpulseAtLocation(Axis*Impulse,At);
                    Sound(TEXT("buckle1"),At);
                    const V Foot=Mount.GetLocation()-FBalustrade::Crown()-Up*(.5*FBalustrade::Extent().Z);
                    FHitResult Seat=H;
                    Seat.Location=Seat.ImpactPoint=V::PointPlaneProject(At,Foot,Up);
                    if(!Building.RetiredTrim.Contains(Pair.X)) {
                        Seat.Component=Building.Instances[Pair.X].Key;
                        Seat.Item=Building.Instances[Pair.X].Value;
                    } else {
                        // An older cut can leave one end standing. A
                        // missing bracket cannot transmit a second hit.
                        Seat.Component=nullptr;
                        Seat.Item=INDEX_NONE;
                        for(const auto& [Body,Piece]:Parts) {
                            if(Piece.Site!=Id||!Piece.CastWall()||
                               !Piece.ClosestOnPrism(Seat.ImpactPoint).Equals(Seat.ImpactPoint,.001)) continue;
                            Seat.Component=Body;
                            break;
                        }
                        if(!Seat.GetComponent()) return;
                    }
                    const double Remaining=Speed-Impulse/StrikerKg;
                    Impact(Seat,Axis*Remaining,float(.00005*StrikerKg*Remaining*Remaining/38000.),StrikerKg,Striker);
                    return;
                }
            }
            for(int32 First:Building.DoorHardware) if(First!=INDEX_NONE) for(int Slot:{First,First+1}) {
                const auto& [PoolBody,Instance]=Building.Instances[Slot];
                if(PoolBody!=Object||Instance!=H.Item) continue;
                FTransform Mount;
                if(!PoolBody->GetInstanceTransform(Instance,Mount,true)||Mount.GetScale3D().GetMin()<.001) return;
                OpenBuilding(*Site);
                // Transmit one load through the fitting, even on an
                // already opened site. A second world ray hits itself.
                const FHitResult Seat=DoorBearing(*this,*Site,Mount);
                if(Seat.bBlockingHit) Impact(Seat,Velocity,Force,StrikerKg,Striker);
                else DropDoorFittings(*this,*Site,Mount.GetRotation().GetAxisX());
                return;
            }
            if(Object==StockLenses) {
                // A glass bank can fail even in a shop whose envelope
                // has already been opened. Its metal tray is a separate
                // instance and still bears on the ceiling.
                const double Closing=-(Velocity|H.ImpactNormal);
                if(Closing<Tune.GlassShock||PunchWork<=0.) return;
                const int32 Slot=Building.Instances.IndexOfByPredicate([&](const auto& Pair) {
                    return Pair.Key==Object&&Pair.Value==H.Item;
                });
                FTransform DiffuserPose;
                if(!StockLenses->GetInstanceTransform(H.Item,DiffuserPose,true)||DiffuserPose.GetScale3D().GetMin()<.001) return;
                OpenBuilding(*Site);
                if(!Building.RetireTrim(CementTrim,StockLenses,Slot)) return;
                if(Anchor==Object&&Strand.Instance==H.Item) FFractureBond::Release(*this);
                const V Lower=V::PointPlaneProject(At,DiffuserPose.TransformPosition(V(0.,0.,-50.)),Up);
                const double Area=DiffuserPose.GetScale3D().X*DiffuserPose.GetScale3D().Y*10000.;
                Eject(Lower-Up*12.,-Up*FMath::Min(Closing,155.),13,ESpall::Glass,V::ZeroVector,Area);
                Sound(TEXT("shatter2"),At,.6f);
                Dirty=true;
                return;
            }
            const bool Hardware=!Building.RoofResolved&&At.Z>Building.Center.Z+Building.Size.Z+9.;
            if(Building.Open&&!Hardware) return;
            UE_LOG(LogTemp,Display,TEXT("Structural impact at site %d"),*Site);
            OpenBuilding(*Site);
            if(Hardware) {
                const FFractureBond FixtureBond(*this,Anchor);
                Building.UnbatchRoof();
                for(const auto& Detail:Building.Roof) Add(Detail);
                Building.Roof.Reset();
                FixtureBond.TransferRetired(*this,[&](const FPart& Piece) {
                    return Piece.Site==*Site&&Building.Equipment(Piece);
                });
            }
            // Only transfer this hit to the material that replaced the envelope.
            // A world trace here can hit the incoming body a second time.
            FHitResult Member;
            FCollisionQueryParams Query;
            for(auto& [M,Part]:Parts) if(Part.Site!=*Site) Query.AddIgnoredComponent(M);
            for(auto* Vehicle:Vehicles) Query.AddIgnoredComponent(Vehicle);
            World->LineTraceSingleByChannel(Member,At-Axis*57,At+Axis*115,ECC_Camera,Query);
            auto* Original=Parts.Find(Member.GetComponent());
            if(ControlRun||Review) UE_LOG(LogTemp,Display,
                TEXT("Envelope transfer %.3f site %d member %s finish %s accepted %d at %s"),
                Time,*Site,*GetNameSafe(Member.GetComponent()),Original?*Original->Finish:TEXT("none"),
                int(Original&&Original->Site==*Site),*At.ToCompactString());
            if(Original&&Original->Site==*Site) Impact(Member,Velocity,Force,StrikerKg,Striker);
        }
        return;
    }
    if(Object==Scout.Body) {Hurt(Scout,Force*28,Velocity,At);return;}
    if(Object==Rival.Body || Object==Player.Body) {
        Hurt(Object==Player.Body?Player:Rival,Force*28,Velocity,At); return;
    }
    for(auto& Hm:Crowd) {
        if(Hm.Body==Object&&!Hm.Down) {Injure(Hm,Velocity,At);return;}
        if(Hm.Down&&Hm.Bones.Contains(Object)) {
            if(Striker&&(Striker==Player.Body||Striker==Rival.Body||Striker==Scout.Body)) {
                // MeetStroke paid the normal impulse against this pre-cut
                // joint. Apply it once after any loss of moving mass.
                const double JointKg=PointMass(*Object->GetBodyInstance(),At,Axis);
                const V Delivered=Velocity*(JointKg*StrikerKg/(JointKg+StrikerKg));
                Injure(Hm,Velocity,At);
                Object->AddImpulseAtLocation(Delivered,At);
                return;
            }
            Object->AddImpulseAtLocation(Velocity*FMath::Min(21.f,Object->GetMass()),At);
            Injure(Hm,Velocity,At);
            return;
        }
    }
    if(!Found) {
        if(Object->IsSimulatingPhysics()) {
            double Mass=Object->GetMass();
            const auto StrikeImpulse=Velocity*(Mass*StrikerKg/(Mass+StrikerKg));
            Object->AddImpulseAtLocation(StrikeImpulse,At);
            if(Coachwork.Contains(Object)) {
                // Yield from the work at the contact patch. The entire
                // chassis gets only the strike's actual momentum.
                VehicleContact(Object,At,Velocity*FMath::Sqrt(Mass*StrikerKg));
            }
        }
        Sound(TEXT("metal1"),At,.7f); return;
    }
    // A previous impact may already have exposed the substrate behind
    // this face. A shoulder can load those piers and the next intact bay.
    if(Found->Kind==FPart::Wall&&(Found->HasWindows()||
        (!Found->Facing.IsEmpty()&&Found->Masonry()&&Sites.IsValidIndex(Found->Site)&&
         Found->Facing==Sites[Found->Site].Top))) {
        if(Load) {
            const double Cut=SeamWork(*Found,Tune);
            if(Cut>Load->Work) return;
            FPart Original=*Found;
            FPart Panel=Original;
            const FFractureBond Bond(*this,Object);
            Remove(Object);
            ShearAtDecks(*this,Panel);
            // The batched wall has a solid collision prism. Rebuild the
            // loose body from its real window openings before driving it
            // inwards, so neither the glazing nor the old prism seals it.
            Panel.Kind=FPart::Loose;
            Panel.Wear=0.f;
            Panel.GlazedBays=0;
            Panel.TornEdges.Reset();
            Load->Torn.Add(Panel);
            // The broad contact already crushed the full perimeter
            // strip in SeamWork. Leave that clearance at the head and
            // sill as well as the jambs. CompactJoint preserves mass.
            Panel.CompactJoint(FMath::Max(Tune.JointCrush,Tune.PanelSeam));
            auto* Free=Add(Panel);
            const double Kg=Free->GetMass();
            // A blow through a window loads a jamb or its sill. Aiming
            // the resultant at the empty centre left the whole surround
            // translating squarely into the slab, plugging the breach.
            TArray<FPart> Panes;
            const auto FramePieces=Panel.WindowFrame(&Panes);
            V Centre=FMath::Lerp(At,Free->GetCenterOfMass(),double(Tune.PanelGrip));
            // Pressure acts at the hit. A neighbouring bay peeling
            // towards the street is pulled by the continuous lintel,
            // above the glass. Its toe can still bear on the slab.
            // Use this same arm for compliance and the work limit.
            if((Axis|Panel.Angle.Vector())>0.) for(const auto& Pane:Panes)
                Centre.Z=FMath::Max(Centre.Z,Pane.Center.Z+.5*Pane.Size.Z);
            V Point=Panel.ClosestOnPrism(Centre);
            double Distance=DBL_MAX;
            for(const auto& Cell:FramePieces) {
                const V Bearing=Cell.ClosestOnPrism(Centre);
                const double Reach=V::DistSquared(Bearing,Centre);
                if(Reach<Distance) {Distance=Reach;Point=Bearing;}
            }
            const FPointCompliance Response(Free,Point,Axis);
            const double Limit=FMath::Sqrt(20000.*(Load->Work-Cut)/Response.InverseMass);
            const double Impulse=FMath::Min(Limit,FMath::Min(Load->Impulse,Velocity.Size()*StrikerKg)/(1.+StrikerKg*Response.InverseMass));
            const double Motion=.00005*Impulse*Impulse*Response.InverseMass;
            Load->Impulse-=Impulse;
            Load->Work=FMath::Max(0.,Load->Work-Cut-Motion);
            Free->AddImpulseAtLocation(Axis*Impulse,Point);
            Bond.Transfer(*this,Original);
            Original.Kind=FPart::Loose;
            Original.GlazedBays=0;
            for(const auto& Pane:Panes)
                Eject(Pane.Center,Axis*(Impulse/Kg),13,ESpall::Glass,V::ZeroVector,Pane.Area());
            Eject(At,H.ImpactNormal*215.+Up*99.,19,Panel.Spall());
            // A whole bay shears along its mortar bed. Powder vents
            // from the two crushed jambs as the panel opens. Air in the
            // opening stays clear until the two columns spread.
            const V Jamb=Panel.Angle.RotateVector(V::RightVector);
            const V VentFace=Panel.Center+H.ImpactNormal*(Panel.Size.X*.5);
            const double BayWidth=Panel.Size.Y,BayHeight=Panel.Size.Z;
            const double VentSize=FMath::Sqrt(.5*BayWidth*BayHeight);
            for(double Side:{-1.,1.}) {
                const V Out=Jamb*Side;
                const V Vent=VentFace+Out*(.46*BayWidth);
                Plume(Vent,H.ImpactNormal*175.+Out*116.+Up*89.,VentSize);
            }
            Sound(TEXT("spall1"),At);
            UE_LOG(LogTemp,Display,TEXT("Local wall failure, %.0f kg released from %.0f kg at %s site %d, seam %.0f J motion %.0f J remaining %.0f J"),
                Kg,Original.Kilograms(),*Panel.Center.ToCompactString(),Panel.Site,Cut,Motion,Load->Work);
            Dirty=true;
            return;
        }
        // The core already cleared the movement threshold on the
        // projecting sill. Its paid remainder must still shear each
        // seam, but it does not have to trigger a second body impact.
        const bool CarriedShoulder=CastingContact&&Striker&&
            (Striker==Player.Body||Striker==Rival.Body||Striker==Scout.Body);
        if(StrikerKg>=Tune.PanelMass&&(CarriedShoulder||PunchWork>=Tune.CrushWork)&&
           DriveBays(*this,H,*Found,Velocity,StrikerKg,PunchWork,198.*Scale,Striker)) return;
    }
    if(Found->Kind==FPart::Wall&&Found->HasWindows()) {
        FHitResult Patch=H;
        if(ResolveBay(Patch,0.f)) Impact(Patch,Velocity,Force,StrikerKg,Striker,nullptr,CastingContact);
        return;
    }
    if(Found->Kind==FPart::Prey||Found->Kind==FPart::Bird) {
        const bool Running=Found->Kind==FPart::Prey;
        const V Impulse=Running?FellAnimal(Object,Velocity,At,H.ImpactNormal,StrikerKg):FellBird(H,Velocity);
        if(Striker) for(auto* Hunter:{&Player,&Rival,&Scout}) if(Striker==Hunter->Body) {
            const V Recoil=-Impulse/Hunter->PhysicalMass();
            Hunter->LoadImpact(Recoil);
            // Only the player's own catch slows the street. Measure
            // how much of the striking speed reaches the body along
            // the blow. A glancing hit barely interrupts the stride.
            if(Running&&Hunter==&Player&&StrikeSpeedSq>0.) {
                const float Arrest=FMath::Clamp(float(-(Recoil|Velocity)/StrikeSpeedSq),0.f,1.f);
                if(Arrest>0.f) ImpactPause(.098f*Arrest,1.f-.71f*Arrest);
                Shake=FMath::Max(Shake,.16f*Arrest);
            }
            break;
        }
        return;
    }
    // The bearing consumes the first share of work. Once it lets go,
    // a point strike is limited by both the remaining work and closure.
    auto BearingPush=[&](double Closing,double Inverse,double Through) {
        const double AvailableJ=Through*FMath::Min(PunchWork,.00005*StrikerKg*Closing*Closing);
        return FMath::Min(Closing/(1./StrikerKg+Inverse),FMath::Sqrt(20000.*AvailableJ/Inverse));
    };
    // Iron girders break across the middle in the ordinary split below.
    const bool Girder=Found->GroundGirder();
    if(Girder&&(StrikerKg<=0.||(Velocity|H.ImpactNormal)>=0.)) return;
    if(!Girder&&(Found->AttachedSpan()||Found->Kind==FPart::FallingSpan)) {
        const V Into=-H.ImpactNormal.GetSafeNormal(1.e-6,-Axis);
        const double Closing=Velocity|Into;
        if(Closing<=0.||StrikerKg<=0.) return;
        Dirty=true;
        const bool Attached=Found->AttachedSpan();
        double Through=0.;
        if(Attached) {
            const float Limit=Tune.Threshold(*Found);
            Found->Wear+=Force;
            if(Found->Wear<=Limit) return;
            // Spend only the part of this blow left after breaking the bed.
            Through=FMath::Min(1.,double(Found->Wear-Limit)/Force);
            LoseBearing(Object,{});
        }
        // The hand and a rolling arrest already supply a normal speed.
        // Match it at the struck point, including the turning lever.
        const FPointCompliance Response(Object,At,Into);
        const double Push=Attached?BearingPush(Closing,Response.InverseMass,Through):
            Closing/(1./StrikerKg+Response.InverseMass);
        const double DV=Push/Object->GetMass();
        const V Turn=Object->GetPhysicsAngularVelocityInRadians()+Response.Spin*Push;
        // A later blow in this step can break the same span. Its pieces
        // must inherit this motion even before the next rigid body solve.
        Object->SetPhysicsLinearVelocity(Into*DV,true);
        Object->SetPhysicsAngularVelocityInRadians(Turn);
        if(Attached) return;
        const double Shock=BendSpan(Object,*Found,H,DV,Closing);
        if(Found->Wear>=1.f)
            Shatter(Object,Object->GetPhysicsLinearVelocity(),DV,&H,Found->Deck()?0.:Closing,&Turn);
        else ShedPanes(Object,*Found,H,Shock);
        return;
    }
    if(Found->Finish==TEXT("roofTank")) {
        if(Force>.58f) BurstTower(Object,At);
        else if(Object->IsSimulatingPhysics()) Object->AddImpulseAtLocation(Velocity*StrikerKg,At);
        return;
    }
    if(Found->Kind==FPart::Meat) {Object->AddImpulse(Velocity,NAME_None,true);return;}
    if(Found->Kind==FPart::Column)
        UE_LOG(LogTemp,Display,TEXT("Column hit %.2f s at site %d at %s. Speed %.0f cm/s, incoming %.2f, prior %.2f"),
            Time,Found->Site,*Found->Center.ToCompactString(),Velocity.Size(),Force,Found->Wear);
    if(Found->Kind==FPart::Timber) {
        ImpactAnchored(Object,At,Velocity,Force,StrikerKg);
        return;
    }
    if(Found->Finish==TEXT("bough")) {
        const double Kg=Object->GetMass();
        Object->AddImpulseAtLocation(Velocity*(Kg*StrikerKg/(StrikerKg+Kg)),At);
        return;
    }
    if(Found->Kind==FPart::Loose&&Found->Product()) {
        const double Kg=Found->ContactMass;
        const double Reduced=Kg*StrikerKg/(StrikerKg+Kg);
        const double Work=.00005*Reduced*FMath::Square(Velocity|H.ImpactNormal);
        CrushProduct(CastChecked<Skin>(Object),*Found,H.ImpactNormal,Work);
        Object->AddImpulseAtLocation(Velocity*Reduced,At);
        return;
    }
    double SpentJ=0.;
    if(Found->Kind==FPart::Prop&&Found->Finish==TEXT("register")) {
        SpentJ=BendRegister(CastChecked<Skin>(Object),*Found,At,Axis,PunchWork);
        Force=FMath::Max(0.f,Force-float(SpentJ/38000.));
    }
    const bool Bearing=Found->Kind==FPart::Column||Found->Kind==FPart::Pier||Found->Kind==FPart::Post;
    auto* JoinedBed=Found->Kind==FPart::Loose?BrickJoints.Find(Object):nullptr;
    if(!JoinedBed) Found->Wear+=Bearing?Found->SupportDamage(Velocity,H.ImpactNormal,StrikerKg,Tune):Force;
    Dirty=true;
    const float Threshold=Tune.Threshold(*Found);
    if((ControlRun||Review)&&Found->Kind==FPart::Wall) UE_LOG(LogTemp,Display,
        TEXT("Wall wear %.3f site %d member %s finish %s at %s work %.1f J added %.5f total %.5f threshold %.5f"),
        Time,Found->Site,*GetNameSafe(Object),*Found->Finish,*At.ToCompactString(),PunchWork,Force,Found->Wear,Threshold);
    // An unbolted case still takes the stroke, even when its seams hold.
    if(Found->Kind==FPart::Loose&&Found->Finish==TEXT("display")) {
        const double Kg=Object->GetMass();
        const double Reduced=Kg*StrikerKg/(Kg+StrikerKg);
        if(Force>=Threshold) Dismantle(Object,H,Velocity*Reduced,.00005*Reduced*Velocity.SizeSquared());
        else {
            Object->AddImpulseAtLocation(Velocity*Reduced,At);
            DropProducts(Object,At,4);
        }
        return;
    }
    auto StrikeFree=[&]() {
        // A hand and a projectile use different damage scales. Spend
        // only the fraction of this blow left after the last bolt fails.
        const double FreeShare=Force>0.f?FMath::Clamp(double(Found->Wear-Threshold)/Force,0.,1.):0.;
        const double AvailableJ=FMath::Max(0.,PunchWork-SpentJ)*FreeShare;
        const bool Shelf=Found->Finish==TEXT("display");
        if(Found->ShopSign()) VentSignSeats(*this,*Found);
        Unbolt(Object,*Found);
        if(Shelf) DropProducts(Object,At,11);
        if(AvailableJ<=0.) return;

        // The tall base resists lifting. Preserve that directional
        // limit, then use the inertia of the actual remaining body.
        const V Drive=Shelf?Flat(Velocity)*39.+Up*FMath::Clamp(Velocity.Z*17.,-8400.,8400.):Velocity;
        const V Along=Drive.GetSafeNormal();
        const FPointCompliance Response(Object,At,Along);
        // Stock already left the shelves with its reaction on the case.
        // The extra work of J along a moving point is v J + J² / (2 m).
        const double Prior=Shelf?(Object->GetPhysicsLinearVelocityAtPoint(At)|Along):0.;
        const double Closing=FMath::Max(0.,(Velocity|Along)-Prior)*StrikerKg/(1.+StrikerKg*Response.InverseMass);
        const double ByWork=(FMath::Sqrt(Prior*Prior+20000.*AvailableJ*Response.InverseMass)-Prior)/Response.InverseMass;
        const double Push=FMath::Min(Closing,ByWork);
        Object->AddImpulseAtLocation(Along*(Shelf?FMath::Min(Push,Drive.Size()):Push),At);
    };
    if(Found->FireEscape()||Found->ShopSign()||Found->Finish==TEXT("wroughtIron")||Found->Finish==TEXT("balustrade")) {
        if((Found->Kind==FPart::Prop||Found->Kind==FPart::Wall)&&Found->Wear>=Threshold) {
            StrikeFree();
            Sound(TEXT("buckle1"),At);
        } else if(Found->Kind==FPart::Loose) {
            const double Kg=Found->ContactMass;
            Object->AddImpulseAtLocation(Velocity*(Kg*StrikerKg/(Kg+StrikerKg)),At);
        }
        return;
    }
    const bool CabinetSheet=Object!=Held&&Found->CabinetSkin();
    if(Found->Kind==FPart::Loose&&(Found->Soffit()||CabinetSheet)) {
        // A loose tray rotates away from an off-centre hit. Only the
        // energy lost normal to the skin can tear the folded sheet.
        const V Direction=CabinetSheet?-H.ImpactNormal:Axis;
        const double ClosingSpeed=CabinetSheet?FMath::Max(0.,Velocity|Direction):Velocity.Size();
        const FPointCompliance Response(Object,At,Direction,CabinetSheet?0.:1.);
        const double Impulse=ClosingSpeed*StrikerKg/(1.+StrikerKg*Response.InverseMass);
        const double Work=.00005*Impulse*ClosingSpeed*(CabinetSheet?1.:FMath::Square(Axis|H.ImpactNormal));
        if(CabinetSheet?(Work>0.&&Object->GetMass()>=FPart::MinSplitMass):Work>Tune.SoffitTear) {
            FPart Tray=*Found;
            Tray.Center=Object->GetComponentLocation();
            Tray.Angle=Object->GetComponentRotation();
            // The broad face is local YZ in the polygon solver. Transfer
            // the sheet mass, including its folded edges, at full scale.
            FPart Plate=Tray;
            if(!CabinetSheet) {
                Plate.Angle=(Tray.Angle.Quaternion()*Rot(90,0,0).Quaternion()).Rotator();
                Swap(Plate.Size.X,Plate.Size.Z);
                Plate.Outline={{0,0},{1,0},{1,1},{0,1}};
                Plate.Finish=TEXT("iron");
                Plate.UV=FLinearColor(1,1,0,0);
            }
            Plate.BulkDensity=Object->GetMass()/(Plate.Area()*Plate.Size.X);
            // Split across the short span at the strike. A glancing
            // load tears diagonally. Leave a folded lip at each end.
            V Local=Plate.Angle.UnrotateVector(At-Plate.Center);
            V Drive=Plate.Angle.UnrotateVector(Axis);
            double Width=Plate.Size.Z,Length=Plate.Size.Y;
            const bool AcrossZ=CabinetSheet&&Width>Length;
            if(AcrossZ) {Swap(Width,Length);Swap(Local.Y,Local.Z);Swap(Drive.Y,Drive.Z);}
            const double Bias=FMath::Clamp(.53*Drive.Z+.42*Local.Z/Width,-.48,.48);
            const double Lip=.5*Width*FMath::Abs(Bias)+2.*Plate.Size.X;
            const double Mid=FMath::Clamp(.5*Length+Local.Y+Bias*Local.Z,Lip,Length-Lip);
            FVector2D Bend(Mid,.5*Width),Along(1.,Bias);
            if(AcrossZ) {Swap(Bend.X,Bend.Y);Swap(Along.X,Along.Y);}
            const auto Leaves=CabinetSheet&&Length<=2.*Lip?TArray<FPart>{}:Plate.Cells({Bend-Along,Bend+Along});
            double CutWork=Tune.SoffitTear;
            if(CabinetSheet&&Leaves.Num()==2) {
                // Use the common length of the surviving clipped edges.
                // The folded gauge encloses air. Scale the tray work by
                // the mass of sheet stock crossing the tear per cm.
                V Seam=At;
                const double Cut=FPart::SharedCut(Leaves[0],Leaves[1],0.,Seam);
                CutWork*=Cut*Plate.Size.X*Plate.BulkDensity/(FPart::SoffitWidth*FPart::SoffitStock);
            }
            if(Leaves.Num()==2&&Work>CutWork&&(!CabinetSheet||CutWork>0.)) {
                const V Travel=Object->GetPhysicsLinearVelocity()+Direction*(Impulse/Object->GetMass());
                const V Turn=Object->GetPhysicsAngularVelocityInRadians()+Response.Spin*Impulse;
                const double Speed=FMath::Sqrt(20000.*(Work-CutWork)/Object->GetMass());
                ReleasePieces(Object,Tray,H,Leaves,Travel,Turn,Speed,{});
                if(!CabinetSheet&&Tray.UV.B>=1&&Tray.UV.B<=3) {
                    const V Offset=Tray.Angle.RotateVector(V(35.,(Tray.UV.B-2.)*48.5,-9.));
                    Eject(Tray.Center+Offset,Travel+(Turn^Offset),12,ESpall::Glass);
                }
                Sound(TEXT("buckle1"),At);
                if(Review) UE_LOG(LogTemp,Display,TEXT("%s tear %.3f work %.1f J at %s"),
                    CabinetSheet?TEXT("Cabinet"):TEXT("Soffit"),Time,Work,*At.ToCompactString());
                return;
            }
        }
        Object->AddImpulseAtLocation(Direction*Impulse,At);
        return;
    }
    if(Found->Kind==FPart::Loose&&(Found->FabricCanopy()||Found->FoldedCanvas()||Found->CanopyRail())) {
        const double Kg=Found->ContactMass;
        const double Share=StrikerKg/(StrikerKg+Kg);
        const V Delta=Velocity*Share;
        // A direct blow loads the fabric over the take-up of the seam.
        // Transfer momentum once, including when the tubes come away.
        const double Work=.00005*Kg*Share*Velocity.SizeSquared();
        if(Found->FabricCanopy()&&Work>Tune.CanvasTear)
            RipCanvas(Object,At,Delta);
        else Object->AddImpulseAtLocation(Delta*Kg,At);
        return;
    }
    // A cut can retire the entire receiver while the hook remains
    // on one untouched face. Test only direct replacements, never
    // another object immediately behind the missing material.
    using FSurvivors=TArray<UPrimitiveComponent*,TInlineAllocator<3>>;
    auto RecoverPin=[&](const FFractureBond& Bond,const FSurvivors& Replacements) {
        Bond.TransferRetired(*this,[&](const FPart& Piece) {
            for(auto* Body:Replacements) if(Parts.Find(Body)==&Piece) return true;
            return false;
        });
    };
    if(Found->RollingDoor()) {
        Sound(TEXT("buckle1"),At);
        if(Found->Kind==FPart::Loose) {
            const double Mass=Found->Kilograms();
            Object->AddImpulseAtLocation(Velocity*(Mass*StrikerKg/(StrikerKg+Mass)),At);
        } else if(Found->Wear>=Threshold) {
            auto Sheets=Found->TearDoor(At,Found->Wear/Threshold);
            if(Found->Wear>Threshold) for(auto& Sheet:Sheets) if(Sheet.Kind==FPart::Loose)
                CreaseDoor(Sheet,H,Velocity,StrikerKg,PunchWork,
                    FMath::Min(1.,double(Found->Wear-Threshold)/Force));
            const FFractureBond SheetBond(*this,Object);
            FSurvivors Slats;
            Remove(Object);
            for(const auto& Sheet:Sheets) {
                auto* Panel=Add(Sheet);
                Slats.Add(Panel);
                if(Sheet.Kind==FPart::Loose) {
                    // Recompute the lever on the formed steel. Otherwise
                    // a strike near a guide can pay for spin twice.
                    const FPointCompliance Response(Panel,At,Axis);
                    const double Push=Velocity.Size()*StrikerKg/(1.+StrikerKg*Response.InverseMass);
                    Panel->AddImpulseAtLocation(Axis*Push,At);
                }
            }
            RecoverPin(SheetBond,Slats);
        }
        return;
    }
    if(Found->Kind==FPart::Loose&&Found->TimberStock()) {
        // The grain follows local Z. A short offcut still moves when hit.
        if(Found->Wear>=Threshold&&Found->Size.Z>=95.&&Found->Size.Z>FMath::Max(Found->Size.X,Found->Size.Y)) {
            FPart Stem=*Found;
            Stem.Center=Object->GetComponentLocation();
            Stem.Angle=Object->GetComponentRotation();
            BreakLog(*this,Object,Stem,At,Velocity,StrikerKg);
            Sound(TEXT("buckle1"),At);
        } else {
            // Resolve the impulse now. A second strike in this step can
            // split the same log and must inherit its travel and spin.
            const FPointCompliance Response(Object,At,Axis);
            const double Impulse=Velocity.Size()*StrikerKg/(1.+StrikerKg*Response.InverseMass);
            Object->SetPhysicsLinearVelocity(Axis*(Impulse/Object->GetMass()),true);
            Object->SetPhysicsAngularVelocityInRadians(Response.Spin*Impulse,true);
        }
        return;
    }
    const bool ExposedBar=(Found->Kind==FPart::Column||Found->Kind==FPart::Pier)&&Found->Finish==TEXT("oxidized");
    float SocketDust=0.f;
    const bool Chipping=Force>Tune.ChipThreshold(*Found);
    if(Chipping&&!Found->Glazing()) {
        // Keep chipped masonry with the other persistent fragments.
        // A temporary rigid-body cube used to disappear after a second.
        // Keep the strike draw in sequence. Bare steel sheds no concrete
        // until its cover actually separates at a socket.
        if(!ExposedBar) Eject(At-Axis*6.,-Axis*280.,13,Found->Spall());
        const float PuffSize=Random.FRandRange(78,203);
        if(ExposedBar) SocketDust=PuffSize;
        else Plume(At,-Axis*166+Up*68,PuffSize);
    }
    Sound(TEXT("spall1"),At);
    // The undamaged bed and the supported area around the first crater
    // have the same bond strength. Only a narrow cut lip has a free edge.
    // Light strikes can remove concrete cover while the inner section
    // remains continuous. The two shoulders stay bolted to that column.
    if((Found->Kind==FPart::Column||Found->Kind==FPart::Pier)&&Found->Wear<Threshold&&Chipping) {
        FPart Post=*Found;
        V Face=Post.Angle.UnrotateVector(H.ImpactNormal);
        if(FMath::Abs(Face.Z)>.6) return;
        const int FaceAxis=FMath::Abs(Face.X)>FMath::Abs(Face.Y)?0:1;
        const double Depth=FMath::Min(Post.Size[FaceAxis]-31.,(5.+Force*13.)*Tune.CoverDepth);
        if(Depth<2.) return;
        V Local=V::ZeroVector;Local[FaceAxis]=FMath::Sign(Face[FaceAxis]);
        const V Out=Post.Angle.RotateVector(Local);
        const double Height=Post.Size.Z;
        const double Cut=FMath::Clamp(At.Z-Post.Center.Z+Height*.5,0.,Height);
        const double Span=FMath::Clamp(22.+Force*77.,23.,87.);
        const double Low=FMath::Max(0.,Cut-Span),High=FMath::Min(Height,Cut+Span);
        FPart Layer=Post;
        Layer.Kind=FPart::Prop;Layer.Finish=TEXT("jacket");Layer.Wear=0;
        Layer.Center+=Out*((Post.Size[FaceAxis]-Depth)*.5);
        Layer.Size[FaceAxis]=Depth;
        Post.Center-=Out*(Depth*.5);
        Post.Size[FaceAxis]-=Depth;
        const FFractureBond ShoulderBond(*this,Object);
        FSurvivors FixedFaces;
        Remove(Object);
        FixedFaces.Add(Add(Post));
        auto JacketPiece=[&](double A,double B,bool Knocked) {
            if(B-A<.001) return;
            FPart Strip=Layer;
            Strip.Size.Z=B-A;
            Strip.Center+=Up*((B+A-Height)*.5);
            if(!Knocked) {FixedFaces.Add(Add(Strip));return;}
            Strip.Kind=FPart::Loose;Strip.Finish=TEXT("cement");
            Strip.Outline={{0,0},{1,0},{1,1},{0,1}};
            for(auto& Piece:Strip.Crack(At,Velocity.Size(),Tune,Scatter))
                Add(Piece,Out*199.+Up*103.+Scatter.VRand()*113.,Scatter.VRand()*5.);
        };
        JacketPiece(0,Low,false);JacketPiece(Low,High,true);JacketPiece(High,Height,false);
        RecoverPin(ShoulderBond,FixedFaces);
        Eject(At,Out*215.+Up*99.,19);
        return;
    }
    // A held slab struck by a live arm still has two contacts when
    // its bonds survive. A projectile does not own the other wrist.
    FCreature* Puncher=Object==Held&&Striker&&Found->Kind==FPart::Loose&&Found->Outline.Num()>=3&&Found->Masonry()?
        (Striker==Rival.Body?&Rival:Striker==Scout.Body?&Scout:nullptr):nullptr;
    const bool LooseBeam=Object!=Held&&Found->LooseBeam();
    TOptional<FPointCompliance> Knuckle;
    if(Puncher||JoinedBed||LooseBeam) Knuckle.Emplace(Object,At,Axis);
    if(JoinedBed) {
        // Compute the linear and angular response once, about the
        // registered pair's mass centre. Chaos has not seen this blow.
        const double Share=1./(1.+StrikerKg*Knuckle->InverseMass);
        const double Punch=Velocity.Size()*StrikerKg*Share;
        const V Delivered=Axis*Punch;
        const FContact::FReaction HitRow{At,Delivered,H.ElementIndex,INDEX_NONE};
        double BedJ=PunchWork*Share;
        if(LoadBrickBed(*this,Object,*JoinedBed,H,MakeArrayView(&HitRow,1),BedJ,
            Delivered/Object->GetMass(),Knuckle->Spin*Punch)) {
            if(Puncher) Puncher->LoadImpact(-Delivered/Puncher->PhysicalMass());
        } else if(Puncher) BracePlate(*this,*Puncher,Parts.FindChecked(Object),H,Velocity,*Knuckle);
        else Object->AddImpulseAtLocation(Delivered,At);
        return;
    }
    if(Found->Wear<Threshold&&!LooseBeam) {
        if(Puncher) BracePlate(*this,*Puncher,*Found,H,Velocity,*Knuckle);
        // A small knock can leave the pane seated. Keep one origin in
        // its own frame, even when a later blow strikes the other side.
        if(Found->Kind==FPart::Wall&&Found->Glazing()&&Found->Scars.IsEmpty()&&
           Found->Wear>=.18*Threshold&&PunchWork>0.&&
           (Found->Finish==TEXT("sash")||(Found->Outline.Num()==4&&
            !Found->Outline.ContainsByPredicate([](FVector2D Pt){return (Pt.X>0.&&Pt.X<1.)||(Pt.Y>0.&&Pt.Y<1.);})))) {
            Found->Scars.Add({Found->Angle.UnrotateVector(At-Found->Center),PunchWork});
            WallMesh(*Found,CastChecked<Skin>(Object));
        }
        return;
    }
    FPart P=*Found;
    if(P.Kind==FPart::Wall&&P.Finish==TEXT("sash")) {
        const FFractureBond SashBond(*this,Object);
        Remove(Object);
        // Transfer load through the strike patch. The nearest point
        // on a long wedge takes a turning impulse while the rim lags.
        // Include rotational mass so a narrow tip cannot gain energy.
        const V Plane=P.Angle.Vector();
        const V Drive=Velocity*.16+Plane*(.84*(Velocity|Plane));
        // A broad wrist bears on more than the centre of the star.
        // Use the radius of the actual sphere sweep on the new sash.
        // Ray strikes still spread through the glass around the point.
        const double PadReach=H.IsValidBlockingHit()&&!H.TraceStart.Equals(H.TraceEnd)?
            (H.Location-H.ImpactPoint)|H.Normal:0.;
        const double Reach=FMath::Max(.23*FMath::Min(P.Size.Y,P.Size.Z),PadReach);
        TArray<FPart> Retained;
        P.OpenSash(At,Reach,Retained);
        FSurvivors Fixed;
        for(auto& Piece:Retained) Fixed.Add(Add(Piece));
        RecoverPin(SashBond,Fixed);
        const auto Shards=P.Crack(At,Velocity.Size(),Tune,Scatter);
        const double Transfer=.65*StrikerKg/(StrikerKg+P.Kilograms());
        FGlassLips SashCuts;
        SashCuts.Lips.Reserve(Shards.Num()*3);
        // The middle is still travelling into the room while the rim
        // bends against the frame. Exchange balanced impulses across
        // the actual shared cuts. The release work scales with the
        // reduced mass at the pane, even for a very light striker.
        const auto Opening=FPart::Release(Shards,At,Drive.GetSafeNormal(),
            Drive.Size()*Transfer,V::ZeroVector,V::ZeroVector);
        for(int i=0;i<Shards.Num();i++) {
            const FPart& Shard=Shards[i];
            const V Near=Shard.ClosestOnPrism(At);
            const double Range=V::VectorPlaneProject(Near-At,Plane).Size();
            const double Falloff=1./(1.+FMath::Square(Range/Reach));
            const V Hub=Shard.MassCenter();
            const V Arm=(Near-Hub)*(.91-.58*Falloff);
            const V Torque=Arm^Drive.GetSafeNormal();
            const V Turn=Shard.Moment(Torque,true);
            const double Kg=Shard.Kilograms();
            const double StrokeShare=Transfer*Falloff/(1.+Kg*(Turn|Torque));
            const V Travel=Drive*StrokeShare+Opening[i].Velocity;
            const V Spin=Turn*(Kg*Drive.Size()*StrokeShare)+Opening[i].Spin;
            Add(Shard,Travel,Spin);
            SashCuts.Gather(P,Shard,Travel,Spin,Hub);
        }
        SashCuts.Shed(*this,23);
        Sound(TEXT("shatter2"),At);
        UE_LOG(LogTemp,Display,TEXT("Single sash lost at site %d, %d glazing polygons"),P.Site,Shards.Num());
        return;
    }
    // A remnant smaller than the punch zone pulls out at its existing
    // seams. A larger wall can lose a local plug, even after prior cuts.
    const double CutArea=P.Kind==FPart::Wall?PunchWork/(P.Size.X*(P.Spall()==ESpall::Brick?Tune.BrickBonds:Tune.StoneBonds)):0.;
    const bool Infill=P.Kind==FPart::Wall&&!P.Glazing()&&!P.Outline.IsEmpty()&&
        (P.Masonry()||P.Area()>1.62*CutArea);
    if(P.Kind==FPart::Loose||P.Kind==FPart::Floor||Infill) {
        V Propelled=Velocity*.38, Spin=V::ZeroVector;
        if(P.Kind==FPart::Loose) {
            P.Center=Object->GetComponentLocation();P.Angle=Object->GetComponentRotation();
            // The stroke supplies a finite impulse. A 40 kg lintel must
            // respond differently from a multi-tonne slab, even unbroken.
            const double Kg=FMath::Max(1.,double(Object->GetMass()));
            V Delta=Velocity*(StrikerKg/(StrikerKg+Kg));
            bool Split=P.Wear>=Threshold&&(P.IsAwning()?P.Size.Y:P.Size.GetMax())>=95&&Force>=.66f;
            OrientMasonry(P);
            double StrikeJ=P.Masonry()?PunchWork*Kg/(Kg+StrikerKg):0.;
            TOptional<V> PaidTurn;
            if(Knuckle) {
                // Both possible outcomes use the same incoming normal
                // speed and lever. The carrier catches the pieces later.
                const double Share=1./(1.+StrikerKg*Knuckle->InverseMass);
                const double Impulse=Velocity.Size()*StrikerKg*Share;
                StrikeJ=PunchWork*Share;
                Delta=Axis*(Impulse/Kg);
                PaidTurn=Knuckle->Spin*Impulse;
            }
            double JointReserve=0.;
            if(P.Masonry()) {
                const double Intact=CourseWork(P,Tune);
                const double Saved=P.DamagedWork(At);
                const double Limit=FMath::Max(0.,Intact-Saved);
                Split=Kg>=FPart::MinSplitMass&&StrikeJ>0.&&StrikeJ>=Limit;
                // A paid crack can still stop when the proposed tip is
                // too small to release without adding rigid mass.
                const double Paid=FMath::Min(StrikeJ,Limit);
                if(Kg>=FPart::MinSplitMass&&Paid>0.) {
                    const double Retained=P.Spall()==ESpall::Brick?Tune.JointFatigue:Tune.SlabFatigue;
                    JointReserve=Paid*Retained*FMath::Min(1.,2.*FMath::Sqrt(Paid/Intact));
                }
                if(Review&&Demolition) UE_LOG(LogTemp,Display,TEXT("Course impact %.2f %s kg %.1f energy %.1f limit %.1f break %d at %s"),
                    Time,*P.Finish,Kg,StrikeJ,Limit,int(Split),*At.ToCompactString());
            }
            if(!Split||!P.Outline.IsEmpty()) {
                if(Split&&BreakLoose(Object,H,FMath::Sqrt(Delta.Size()*Velocity.Size()),Delta,0.,&StrikeJ,PaidTurn)) {
                    if(Puncher) Puncher->LoadImpact(-Delta*(Kg/Puncher->PhysicalMass()));
                    return;
                }
                if(JointReserve>0.) Found->MarkCourse(P.Angle.UnrotateVector(At-P.Center),JointReserve);
                if(Puncher) BracePlate(*this,*Puncher,P,H,Velocity,*Knuckle);
                else if(LooseBeam) {
                    // A second blow can split the beam before the next rigid body solve.
                    Object->SetPhysicsLinearVelocity(Delta,true);
                    Object->SetPhysicsAngularVelocityInRadians(PaidTurn.GetValue(),true);
                } else Object->AddImpulseAtLocation(Delta*Kg,At);
                return;
            }
            Propelled=Object->GetPhysicsLinearVelocity()+Delta;
            Spin=Object->GetPhysicsAngularVelocityInRadians()+PaidTurn.Get(V::ZeroVector);
        }
        if(Infill||(P.Kind==FPart::Floor&&P.Deck())) {
            // Local punching shear also works in a vertical wall. A
            // large remnant keeps its clipped shape on subsequent hits.
            const double Width=Infill?FMath::Clamp(FMath::Sqrt(CutArea/PI),9.,198.*Scale):
                FMath::Clamp(166.*FMath::Sqrt(Force),48.,217.);
            TArray<FPart> Pieces;
            // The outer wythe and the backing can still bridge each
            // other's joints. Leave the far side of the jamb attached
            // until the punch can afford the entire laminated section.
            const double ReleaseArea=P.Facing.IsEmpty()?1.62*CutArea:CutArea;
            bool Unseat=Infill&&P.Area()<=ReleaseArea;
            if(Unseat&&P.CastWall()) {
                // A thin projecting course can have less volume than
                // the punch budget and still span several punch widths.
                // Keep its distant bearing until the loaded region reaches it.
                const V LocalHit=P.Angle.UnrotateVector(At-P.Center);
                const FVector2D CenterOfLoad(LocalHit.Y,LocalHit.Z);
                for(const auto& Corner:P.Outline) {
                    const FVector2D Q((Corner.X-.5)*P.Size.Y,(Corner.Y-.5)*P.Size.Z);
                    if((Q-CenterOfLoad).SizeSquared()>ReleaseArea/PI) {Unseat=false;break;}
                }
            }
            if(Unseat) {
                // A previous blow already opened the joints around this
                // remnant. The same crushing work still acts on the plug.
                auto& Remnant=Pieces.Add_GetRef(P);
                Remnant.Kind=FPart::Loose;
                Remnant.TornEdges.Reset();
                Remnant.Wear=0;
            } else if(Infill&&P.Finish==TEXT("brick")&&P.Facing.StartsWith(TEXT("loft")))
                Pieces=P.PunchBrick(At,Width,Scatter);
            else Pieces=P.PunchPlate(At,Width,Scatter);
            if(Pieces.IsEmpty()) return;
            if(Infill&&!Unseat) FShopElevation::SplitBed(P,Pieces);
            const FFractureBond PlateBond(*this,Object);
            const FDeckCut FormerPlate(P.Kind==FPart::Floor?Object:nullptr);
            Remove(Object);
            if(Infill&&(!P.Facing.IsEmpty()||P.CastWall()||P.Finish==TEXT("mural"))) ExposeWallCuts(*this,Pieces);
            // The central plug and the edge stones share one strike.
            // Treat them as a single mass until the bonds separate.
            double Detached=0.;
            for(const auto& Piece:Pieces) if(Piece.Kind==FPart::Loose) Detached+=Piece.Kilograms();
            const double Ratio=StrikerKg/(StrikerKg+Detached);
            V Through=Velocity*Ratio;
            const double Surplus=Unseat?FMath::Max(0.,1.-P.Area()/CutArea):1.;
            const double Arrest=V::Distance(Through,Velocity)*FMath::Sqrt(Surplus);
            TArray<FPart> ReleaseGroup;
            bool Fracturing=false;
            const double CrushSpeed=460.*Tune.BendScale(P);
            TArray<UPrimitiveComponent*,TInlineAllocator<8>> StandingDeck;
            for(auto& Piece:Pieces) {
                if(Piece.Kind!=FPart::Loose) {
                    auto* Member=Add(Piece);
                    if(Piece.Kind==FPart::Floor) StandingDeck.Add(Member);
                    continue;
                }
                const bool Crushed=Infill&&Arrest>CrushSpeed&&Piece.Area()>2.2*FMath::Square(P.Size.X);
                if(MasonryRun&&Unseat) UE_LOG(LogTemp,Display,TEXT("Unseated %s %.1f kg work %.1f J surplus %.2f arrest %.1f cm/s"),
                    *Piece.Finish,Piece.Kilograms(),PunchWork,Surplus,Arrest);
                if(Crushed||Arrest>Tune.BreakingSpeed(Piece)) {
                    Fracturing=true;
                    auto Chunks=FractureSection(Piece,At,Arrest,Tune,Scatter);
                    if(Chunks.Num()>1) {ReleaseGroup.Append(MoveTemp(Chunks));continue;}
                }
                ReleaseGroup.Add(MoveTemp(Piece));
            }
            // The loosened aggregate has to pass its own cut. Apply
            // the same physical seam width that the release impulse
            // below already assumes. The compacted edge keeps its mass.
            if(Infill&&(P.ShopInfill()||P.Finish==TEXT("mural"))) {
                const double Pressure=FMath::SmoothStep(.0,CrushSpeed,Arrest);
                for(auto& Chunk:ReleaseGroup) Chunk.CompactJoint(Tune.JointCrush*Pressure);
            }
            TArray<FPart::FRelease> Releases;
            FHitResult BehindPlug;
            double BackWork=0.;
            if(ReleaseGroup.Num()==1&&Fracturing) Add(ReleaseGroup[0],Through);
            else if(ReleaseGroup.Num()==1) {
                if(P.CastWall()) BehindPlug=CastingSeat(*this,ReleaseGroup[0],At,Axis,StrikerKg>=Tune.PanelMass?198.*Scale:0.);
                auto* Plug=Add(ReleaseGroup[0],V::ZeroVector,V::ZeroVector);
                // The whole plug pivots at an off-centre strike. Pay for
                // translation and spin with the same closing impulse.
                const FPointCompliance Response(Plug,At,Axis);
                const double Impulse=Velocity.Size()*StrikerKg/(1.+StrikerKg*Response.InverseMass);
                Plug->AddImpulseAtLocation(Axis*Impulse,At);
                // The powder follows the escaping mass, not its fast tip.
                Through=Axis*(Impulse/FMath::Max(.001f,Plug->GetMass()));
                if(BehindPlug.bBlockingHit&&StrikerKg>0.) {
                    // The gate and volume measure the same opening.
                    // Pay the larger, then reserve half J*v for the
                    // departing plug, including off-centre rotation.
                    const double Debond=38000.*FMath::Clamp(double(Threshold-P.Wear+Force),.0,double(Force));
                    const double Cut=ReleaseGroup[0].Area()*P.Size.X*Tune.StoneBonds;
                    const double Left=PunchWork-FMath::Max(Cut,Debond)-.00005*Impulse*Velocity.Size();
                    const double SpeedLeft=FMath::Max(.0,Velocity.Size()-Impulse/StrikerKg);
                    BackWork=FMath::Min(Left,.00005*StrikerKg*SpeedLeft*SpeedLeft)*FMath::Square(Axis|BehindPlug.ImpactNormal);
                }
            } else if(!ReleaseGroup.IsEmpty()) {
                double Budget=FMath::Min(Arrest,Velocity.Size()*FMath::Sqrt(.45*Ratio/FPart::OpeningKineticFraction));
                // The jamb confines the plug until it has travelled one
                // wall thickness. Limit separation across the bed to the
                // crushed joint in that time. The shared momentum still
                // carries the full released mass into the room.
                if(Infill&&FShopElevation::Brick(P)&&!Unseat) {
                    const double Speed=FMath::Abs(Through|P.Angle.Vector());
                    Budget=FMath::Min(Budget,Speed*Tune.JointCrush/P.Size.X);
                }
                Releases=FPart::Release(ReleaseGroup,At,H.ImpactNormal,Budget,Through,V::ZeroVector,Tune.JointCrush);
                for(int i=0;i<ReleaseGroup.Num();i++) {
                    const auto& Chunk=ReleaseGroup[i];
                    Add(Chunk,Releases[i].Velocity,Releases[i].Spin);
                    if(MasonryRun) UE_LOG(LogTemp,Display,TEXT("Wall fragment %.2f kg, facing %d, depth %.1f, out %.1f cm/s"),
                        Chunk.Kilograms(),!Chunk.Facing.IsEmpty(),Chunk.Size.X,Releases[i].Velocity|P.Angle.Vector());
                }
            }
            if((Infill&&P.Masonry())||(P.Kind==FPart::Floor&&P.Deck())) CheckWallSupport(P);
            PlateBond.Transfer(*this,P);
            if(!StandingDeck.IsEmpty()) FormerPlate.RetainDeckTreads(*this,StandingDeck);
            if(Infill&&P.Finish.StartsWith(TEXT("repair"))) DropDoorFittings(*this,P.Site,P.Angle.Vector());
            if(Infill&&!P.Facing.IsEmpty()) DropUnsupportedSign(*this,P);
            bool BackOutlet=false;
            if(BackWork>0.) if(const auto* Backing=Parts.Find(BehindPlug.GetComponent())) {
                const float Share=float(BackWork/38000.);
                BackOutlet=Backing->Wear+Share>=Tune.Threshold(*Backing);
                Impact(BehindPlug,-BehindPlug.ImpactNormal*FMath::Sqrt(20000.*BackWork/StrikerKg),Share,StrikerKg,Striker,
                    nullptr,BackOutlet?&At:nullptr);
            }
            // Vent through the opened face. Weight the centre by the
            // volume of released material. Pull two more outlets towards the
            // opposite broken edges, on the outside of the wall.
            const V Out=H.ImpactNormal;
            const auto Mineral=P.Spall();
            const bool Clay=Mineral==ESpall::Brick;
            const double DustWork=FMath::SmoothStep(640.,19500.,PunchWork);
            if(!BackOutlet&&Infill&&Detached>0.&&DustWork>0.) {
                const V Across=P.Angle.RotateVector(V::RightVector);
                const V Side=V::VectorPlaneProject(Across,Out).GetSafeNormal(1.e-6,Up);
                const V VentSpeed=Out*(141.+202.*DustWork)-Axis*69.;
                const double Reach=FMath::Clamp(Width,22.,129.);
                const FLinearColor Powder=Clay?FLinearColor(.82f,.48f,.31f):FLinearColor(.72f,.69f,.62f);
                V Middle=V::ZeroVector,InwardMomentum=V::ZeroVector,InnerCentre=V::ZeroVector;
                double Area=0.,InwardMass=0.;
                for(int i=0;i<ReleaseGroup.Num();++i) {
                    const auto& Chip=ReleaseGroup[i];
                    const V Offset=V::VectorPlaneProject(Chip.Center-At,Out);
                    // Layers of a laminated wall may overlap in projection.
                    const double Projected=Chip.Area()*Chip.Size.X/P.Size.X;
                    Middle+=Offset*Projected;
                    Area+=Projected;
                    const V Flight=Releases.IsEmpty()?Through:Releases[i].Velocity;
                    if((Flight|Out)<0.) {
                        const double Kg=Chip.Kilograms();
                        InwardMass+=Kg;
                        InwardMomentum+=Flight*Kg;
                        InnerCentre+=Offset*Kg;
                    }
                }
                Middle/=FMath::Max(Area,1.);
                const V ChipLift=Out*9.,Hub=At+ChipLift;
                // Contact scuffs a layer from the street side. Further
                // fines travel with the mass that carried them through
                // the opening. The same powder now fills two half spaces.
                const float Yield=1.f+float(DustWork)*(Clay?5.7f:3.3f);
                // The core entrains powder as it leaves the throat.
                // Until it clears one wall thickness much of the dust
                // still exits through the two freshly broken shoulders.
                const double InwardSpeed=-(InwardMomentum|Out)/FMath::Max(.001,InwardMass);
                const double TravelDuringFill=InwardSpeed*PowderFillSeconds/FMath::Sqrt(Yield);
                const double Passed=TravelDuringFill/(P.Size.X+TravelDuringFill);
                const float InteriorYield=(Yield-1.f)*float(FMath::Min(1.,InwardMass/Detached)*Passed);
                const float StreetYield=Yield-InteriorYield;
                const double CentreSize=Reach*1.97+58.,FlankSize=Reach*1.32+41.;
                // When a casting breaks through its bed the centre chips
                // come off the struck concrete. The torn edges vent the bed.
                Eject(CastingContact?*CastingContact+ChipLift:Hub,VentSpeed+Up*77.,13,
                    CastingContact?ESpall::Concrete:Mineral);
                Plume(Hub+Middle.GetClampedToMaxSize(Reach),VentSpeed*.61+Up*76.,
                    CentreSize,0.f,StreetYield,Powder);
                for(double Sign:{-1.,1.}) {
                    // Vent at the torn contour nearest the strike on
                    // each side. The centre of a long chip can be far
                    // from the mortar joint it just exposed.
                    const V Aim=Side*(Sign*Reach*1.4);
                    V Edge=V::ZeroVector;
                    double Nearest=DBL_MAX;
                    for(const auto& Chip:ReleaseGroup) {
                        const V Rim=Chip.Outline.Num()>=3?Chip.ClosestOnPrism(At+Aim):Chip.Center;
                        const V Offset=V::VectorPlaneProject(Rim-At,Out);
                        const double Gap=V::DistSquared(Offset,Aim);
                        if(Gap<Nearest) {Nearest=Gap;Edge=Offset;}
                    }
                    const V Vent=Hub+Edge;
                    const V Jet=VentSpeed*.68+Edge.GetSafeNormal()*(114.+217.*DustWork);
                    Eject(Vent,Jet,8,Mineral);
                    Plume(Vent,Jet,FlankSize,0.f,StreetYield*.76f,FMath::Lerp(Powder,FLinearColor(.85f,.79f,.68f),.51f));
                }
                if(InteriorYield>0.f) {
                    const V Rear=At-Out*(P.Size.X+9.)+InnerCentre/InwardMass;
                    const V Stream=InwardMomentum/InwardMass;
                    // Plume merging measures powder as fines times
                    // projected area. Retain that total after the split.
                    const double RearArea=(CentreSize*CentreSize+2.*.76*FlankSize*FlankSize)*InteriorYield/Yield;
                    Plume(Rear,Stream,FMath::Sqrt(RearArea),0.f,Yield,Powder);
                    if(MasonryRun) UE_LOG(LogTemp,Display,TEXT("Dust transfer %.1f of %.1f kg, normal %.1f cm/s, exterior %.3f of %.3f"),
                        InwardMass,Detached,Stream|Out,StreetYield,Yield);
                }
            } else if(!BackOutlet) {
                Eject(At+Out*17.,-Axis*124.+Up*111.,29,Mineral);
                Plume(At+Out*25.,-Axis*131.,Infill?Width*1.6:211.);
            }
            Sound(TEXT("spall1"),At);
            UE_LOG(LogTemp,Display,TEXT("Local %s failure, %.0f kg released from %.0f kg at %s"),
                Infill?TEXT("wall"):TEXT("deck"),Detached,P.Kilograms(),*At.ToCompactString());
            Dirty=true;
            return;
        }
        if(P.Finish==TEXT("tabletop")||P.Finish==TEXT("compressor")||P.Finish==TEXT("register")||P.Finish==TEXT("booth")) {
            P.BulkDensity=Object->GetMass()/(P.Size.X*P.Area());
            P.Finish=P.Finish==TEXT("booth")?TEXT("oxblood"):TEXT("iron");
        }
        if(!P.Outline.IsEmpty()) {
            TArray<FPart> Halves=P.Divide(P.Size.Y>P.Size.Z?2:1,P.Size.Y>P.Size.Z?1:2,Scatter);
            if(Halves.Num()<2) {Object->AddImpulse(Velocity,NAME_None,true);return;}
            Remove(Object);
            for(auto& Piece:Halves) Add(Piece,Velocity*.38,Random.VRand()*3);
            return;
        }
        if(P.Kind==FPart::Floor&&P.Finish==TEXT("cement")) {Shatter(Object,Velocity*.38,Velocity.Size()*.47,&H);return;}
        if(Girder) {
            // The stroke or solved arrest has already paid the recoil.
            // Use the intact section's compliance at the impact point,
            // then carry that single rigid motion across both halves.
            const FFragmentMass Beam(P);
            const V Into=-H.ImpactNormal.GetSafeNormal();
            const V Arm=(At-Beam.Pivot)^Into;
            const V Twist=Beam.Transform(P.Angle,Arm,true);
            const double Inverse=1./Beam.Kg+(Arm|Twist);
            const double Through=FMath::Clamp(double(P.Wear-Threshold)/Force,0.,1.);
            const double Push=BearingPush(Velocity|Into,Inverse,Through);
            Propelled=Into*(Push/Beam.Kg);
            Spin=Twist*Push;
            // Keep the full volumes on this cut and any later subdivision.
            P.BulkDensity=Beam.Kg/(P.Size.X*P.Area());
        }
        const FFractureBond SplitBond(*this,Object);
        Remove(Object);
        int AxisId=!P.IsAwning()&&P.Size.X>P.Size.Y?0:1;
        if(P.Size.Z>P.Size[AxisId]) AxisId=2;
        const bool MetalSheet=P.Finish==TEXT("cisternPlate");
        const bool Grille=P.Finish==TEXT("ventCap");
        const bool Joined=MetalSheet||Grille||P.Finish==TEXT("roofVent")||P.IsAwning()||P.BulkDensity>0.;
        P.Size[AxisId]*=Joined?.5:.49; P.Kind=FPart::Loose;
        for(int s:{-1,1}) {
            FPart Half=P;
            V Offset=V::ZeroVector;Offset[AxisId]=s*P.Size[AxisId]*(Joined?.5:.51);
            if(MetalSheet&&AxisId==2&&s>0) Half.UV.A+=Half.Size.Z;
            if(Grille) {Half.UV.B+=Offset.X;Half.UV.A+=Offset.Y;}
            Half.Center+=P.Angle.RotateVector(Offset);
            // Keep the existing random sequence for subsequent damage.
            const V Tumble=Random.VRand()*2;
            Add(Half,Propelled+(Spin^P.Angle.RotateVector(Offset)),Girder||LooseBeam?Spin:Spin+Tumble);
        }
        SplitBond.Transfer(*this,P);
        return;
    }
    if(P.Kind==FPart::Post) {
        ReleaseMember(Object,*Found);
        Object->AddImpulseAtLocation(Velocity*47,At);
        Redistribute(P.Site);
        Sound(TEXT("buckle1"),At);
        return;
    }
    if(P.Kind==FPart::Prop) {
        if(P.Finish==TEXT("cistern")) {Rupture(Object,At);return;}
        if(P.Finish==TEXT("jacket")) {
            // A side strip has the whole core behind it. At a shoe
            // or head the bar continues through the concrete instead.
            UPrimitiveComponent* StemBody=nullptr;
            for(const auto& [Member,Core]:Parts) if(SeatsBar(Core,P)) {
                StemBody=Member;
                break;
            }
            Remove(Object);
            P.Kind=FPart::Loose;P.Finish=TEXT("cement");
            if(StemBody) {
                const FFractureBond BarPin(*this,StemBody);
                FPart Bar=Parts.FindChecked(StemBody);
                Remove(StemBody);
                Bar.Center+=Up*(FMath::Sign(P.Center.Z-Bar.Center.Z)*P.Size.Z*.5);
                Bar.Size.Z+=P.Size.Z;
                FSurvivors Standing;
                Standing.Add(Add(Bar));
                RecoverPin(BarPin,Standing);
                // Only the four sides leave. The two shorter strips fit
                // between the long strips and share their impact budget.
                TArray<FPart> Cover;
                double CoverKg=0.;
                for(int Face:{0,1}) for(int Side:{-1,1}) {
                    auto& Piece=Cover.Add_GetRef(P);
                    Piece.Wear=0.f;
                    if(Face==1) Piece.Size.X=Bar.Size.X;
                    Piece.Size[Face]=.5*(P.Size[Face]-Bar.Size[Face]);
                    V Offset=V::ZeroVector;
                    Offset[Face]=Side*.5*(Bar.Size[Face]+Piece.Size[Face]);
                    Piece.Center+=P.Angle.RotateVector(Offset);
                    OrientMasonry(Piece);
                    CoverKg+=Piece.Kilograms();
                }
                const V Travel=Velocity*(StrikerKg/(StrikerKg+CoverKg));
                const double LostSpeed=(Velocity-Travel).Size()*FMath::Sqrt(StrikerKg/CoverKg);
                const auto Motion=FPart::Release(Cover,At,H.ImpactNormal,LostSpeed,Travel,V::ZeroVector,0.,Travel);
                for(int i=0;i<Cover.Num();++i) Add(Cover[i],Motion[i].Velocity,Motion[i].Spin);
                return;
            }
            Add(P,Velocity*(StrikerKg/(StrikerKg+P.Kilograms())),Scatter.VRand()*3.);
            return;
        }
        if(Sites.IsValidIndex(P.Site)&&Sites[P.Site].Equipment(P)) {
            UnseatRoof(P.Site,Velocity,V::ZeroVector,&P,StrikerKg,Striker);
            return;
        }
        bool Hydrant=P.Finish==TEXT("hydrant");
        if(Hydrant) Bursts.AddDefaulted_GetRef().Open(*this,P.Center,89.e6f);
        StrikeFree();
        if(P.Finish==TEXT("cisternPlate"))
            for(auto& Wave:Bursts) if(V::Dist2D(P.Center,Wave.Origin)<600) Wave.VesselWall(*this);
        Sound(TEXT("buckle1"),At);
        return;
    }
    if(P.Kind==FPart::Road) {
        const FFractureBond RoadBond(*this,Object);
        P.Wear=0;
        BreakRoad(P,At,Velocity,PunchWork,Object);
        RoadBond.Transfer(*this,P);
        return;
    }
    Remove(Object);
    const float TotalWork=P.Wear;
    P.Wear=0;
    if(P.Kind==FPart::Wall) {
        double R=FMath::Clamp(Force*148.,24.,220.);
        bool Pane=P.Glazing();
        if(!Pane) Eject(At-Axis*16,Velocity*.37,27,P.Spall());
        if(Pane) Sound(TEXT("shatter2"),At);
        UE_LOG(LogTemp,Display,TEXT("Fractured wall at site %d with force %.2f"),P.Site,Force);
        // A body pays one impulse at its footprint. The distant ring is
        // also released, but gravity and subsequent collisions move it.
        TArray<FPart> Pressed;
        TOptional<V> ShopFocus;
        FGlassLips ShopCuts;
        auto ReleasePiece=[&](const FPart& Piece,V Travel,V Turn) {
            if(ShopFocus)
                ShopCuts.Gather(P,Piece,Travel,Turn,Turn.IsZero()?Piece.Center:Piece.MassCenter());
            Add(Piece,Travel,Turn);
        };
        auto FreePanel=[&](FPart& Piece,V Travel,V Turn) {
            // A secondary cut can split a long wedge or reorder its
            // corners. Keep the two rays only on the piece that still
            // contains their common tip. Store them with the fragment.
            if(ShopFocus) {
                const V Tip=Piece.Angle.UnrotateVector(*ShopFocus-Piece.Center);
                const int Sides=Piece.Outline.Num();
                for(int i=0;i<Sides;++i) {
                    const auto& Point=Piece.Outline[i];
                    const V Corner(0.,(Point.X-.5)*Piece.Size.Y,(Point.Y-.5)*Piece.Size.Z);
                    if(!Tip.Equals(Corner,.001)) continue;
                    Piece.TornEdges={i,(i+Sides-1)%Sides};
                    break;
                }
            }
            if(!Pane||!Pulse) {ReleasePiece(Piece,Travel,Turn);return;}
            if(Piece.Outline.Num()>=3) {
                const V Nearest=Piece.ClosestOnPrism(At);
                const V Offset=V::VectorPlaneProject(Nearest-At,P.Angle.Vector());
                if(Offset.SizeSquared()>FMath::Square(Pulse->Radius)) {ReleasePiece(Piece,V::ZeroVector,V::ZeroVector);return;}
            }
            Pressed.Add(Piece);
        };
        auto DriveGlass=[&]() {
            if(Pressed.IsEmpty()) return;
            double Kg=0.;
            for(const auto& Piece:Pressed) Kg+=Piece.Kilograms();
            // The frame absorbs any impulse a small remnant cannot
            // take. Only leftover work can turn or separate the cuts.
            const double Budget=20000.*Pulse->Joules/Kg;
            const V Drive=(Pulse->Impulse/Kg).GetClampedToMaxSize(FMath::Sqrt(Budget));
            const double Lost=FMath::Sqrt(FMath::Max(0.,Budget-Drive.SizeSquared()));
            const auto Opening=FPart::Release(Pressed,At,P.Angle.Vector(),Lost,Drive,V::ZeroVector,0.,Drive);
            for(int i=0;i<Pressed.Num();++i) ReleasePiece(Pressed[i],Opening[i].Velocity,Opening[i].Spin);
        };
        // A ragged edge is already a complete fracture polygon. Release it
        // intact rather than re-cutting and duplicating its bounding rectangle.
        bool Rect=P.Outline.Num()==4;
        for(auto& Point:P.Outline)
            if((Point.X>0&&Point.X<1)||(Point.Y>0&&Point.Y<1)) Rect=false;
        if(!Rect||FMath::Max(P.Size.Y,P.Size.Z)<111) {
            if(Pane) Eject(At-Axis*16,Velocity*.37,61,P.Spall());
            P.ReleasePanel();
            V Flight=Velocity*.32;
            FreePanel(P,Flight,Random.VRand()*FMath::Min(3.4,(Flight.Size()*1.47+116.)/P.Size.GetMax()));
            DriveGlass();
            if(P.Finish.StartsWith(TEXT("repair"))) DropDoorFittings(*this,P.Site,P.Angle.Vector());
            return;
        }
        // Split in wall space. Survivors and detached material inherit the same facade coordinates.
        const V Local=P.Angle.UnrotateVector(At-P.Center)+P.Size*.5;
        // A tempered glass door releases across its entire frame once
        // accumulated load exceeds the threshold. Laminated side panes
        // hold on to the regions outside a smaller impact.
        if(Pane) {
            double Reach=FMath::Sqrt(FMath::Max(0.f,TotalWork))*384.;
            R=FMath::Max(R,Reach);
            if((P.UV.B<.5f&&P.UV.B+P.UV.R>.5f)||Reach>=FMath::Min(P.Size.Y,P.Size.Z)*.81) R=P.Size.GetMax();
        }
        const bool Scored=Pane&&!P.Scars.IsEmpty();
        const V Origin=Scored?P.Scars[0].Local+P.Size*.5:Local;
        double L=FMath::Clamp(Local.Y-R,0.,P.Size.Y),Right=FMath::Clamp(Local.Y+R,0.,P.Size.Y);
        double B=FMath::Clamp(Local.Z-R,0.,P.Size.Z),T=FMath::Clamp(Local.Z+R,0.,P.Size.Z);
        // A remote blow in a laminated panel can leave the first
        // fracture on a standing strip. Keep its origin in world space.
        const bool OpensStar=Scored&&Origin.Y>=L&&Origin.Y<=Right&&Origin.Z>=B&&Origin.Z<=T;
        const double StarWork=Scored?P.Scars[0].Joules:0.;
        if(Scored) P.Scars.Reset();
        auto Slice=[&](double X0,double Z0,double X1,double Z1){
            if(X1-X0<2||Z1-Z0<2) return;
            FPart S=P;S.Size=V(P.Size.X,X1-X0,Z1-Z0);
            S.Center+=P.Angle.RotateVector(V(0,(X1+X0-P.Size.Y)*.5,(Z1+Z0-P.Size.Z)*.5));
            if(Scored&&!OpensStar&&Origin.Y>=X0&&Origin.Y<X1&&Origin.Z>=Z0&&Origin.Z<Z1)
                S.Scars.Add({Origin-V(.5*P.Size.X,.5*(X0+X1),.5*(Z0+Z1)),StarWork});
            S.UV=FLinearColor(P.UV.R*S.Size.Y/P.Size.Y,P.UV.G*S.Size.Z/P.Size.Z,P.UV.B+P.UV.R*X0/P.Size.Y,P.UV.A+P.UV.G*(1-Z1/P.Size.Z));
            Add(S);
        };
        Slice(0,0,L,P.Size.Z); Slice(Right,0,P.Size.Y,P.Size.Z);
        Slice(L,0,Right,B); Slice(L,T,Right,P.Size.Z);
        const double Short=FMath::Min(Right-L,T-B);
        const double Long=FMath::Max(Right-L,T-B);
        int N=PaneDivisions(Short);
        FVector2D Points[5][5];
        for(int x=0;x<=N;x++) for(int y=0;y<=N;y++) {
            double U=x==0||x==N?x:x+Random.FRandRange(-.21,.21);
            double W=y==0||y==N?y:y+Random.FRandRange(-.21,.21);
            Points[x][y]=FVector2D(L+(Right-L)*U/N,B+(T-B)*W/N);
        }
        auto Patch=[&](TArray<FVector2D> Polygon,bool Loose) {
            FPart S=P;
            S.Outline=MoveTemp(Polygon);
            FBox2D Rect(S.Outline);
            FVector2D Mid=Rect.GetCenter(),Span=Rect.GetSize();
            if(Span.X<1||Span.Y<1) return;
            // The glass is cleaved along the visible star. Shrinking
            // each wedge around its own centre fans the tips apart
            // before the first physics step and loses pane area.
            S.Size=V(P.Size.X,Span.X,Span.Y)*(Loose&&!Pane?.969:1.);
            S.Center+=P.Angle.RotateVector(V(0,Mid.X-P.Size.Y*.5,Mid.Y-P.Size.Z*.5));
            S.UV=FLinearColor(P.UV.R*Span.X/P.Size.Y,P.UV.G*Span.Y/P.Size.Z,P.UV.B+P.UV.R*Rect.Min.X/P.Size.Y,P.UV.A+P.UV.G*(1-Rect.Max.Y/P.Size.Z));
            for(auto& C:S.Outline) C=(C-Rect.Min)/Span;
            if(Loose) {
                S.ReleasePanel();
                V Toss=Velocity*Random.FRandRange(.11,.47)+Random.VRand()*186;
                if(Random.FRand()<.22f) Toss=-Velocity*.13+Random.VRand()*90;
                if(Pane) {
                    const V Out=(S.Center-At).GetSafeNormal();
                    Toss=Velocity*Random.FRandRange(.05,.29)+Random.VRand()*109+Out*91.;
                    // Secondary cracks cross the radial cuts. Keep the
                    // outlines and the pane's UVs on both sides of each cut.
                    const int Cuts=FMath::Clamp(FMath::CeilToInt(S.Area()/1190.),1,5);
                    if(Cuts>1) {
                        bool Along=S.Size.Y>S.Size.Z;
                        for(auto& Shard:S.Divide(Along?Cuts:1,Along?1:Cuts,Scatter)) {
                            V Diverge=(Shard.Center-S.Center).GetSafeNormal()*Scatter.FRandRange(28.,139.);
                            FreePanel(Shard,Toss+Diverge,Scatter.VRand()*Scatter.FRandRange(4.,15.));
                        }
                        return;
                    }
                }
                const double Rate=FMath::Min(6.8,(Toss.Size()*.84+180.)/S.Size.GetMax());
                FreePanel(S,Toss,Random.VRand()*Rate);
            } else Add(S);
        };
        // A shared edge belongs to both the broken piece and its remaining lip.
        for(int s=0;s<4;s++) {
            if((s==0&&B<=0)||(s==1&&Right>=P.Size.Y)||(s==2&&T>=P.Size.Z)||(s==3&&L<=0)) continue;
            auto Edge=[&](int i)->FVector2D& {
                if(s==0) return Points[i][0];
                if(s==1) return Points[N][i];
                if(s==2) return Points[N-i][N];
                return Points[0][N-i];
            };
            const FVector2D Inward=(Edge(N)-Edge(0)).GetRotated(90).GetSafeNormal();
            FVector2D Prev=Edge(0);
            for(int i=1;i<=N;i++) {
                FVector2D Outer=Edge(i);
                if(i<N) Edge(i)+=Inward*Random.FRandRange(.12,Pane?.29:.42)*FMath::Min(Right-L,T-B)/N;
                TArray<FVector2D> Lip{Prev,Outer};
                if(i<N) Lip.Add(Edge(i));
                if(i>1) Lip.Add(Edge(i-1));
                Patch(MoveTemp(Lip),false);
                Prev=Outer;
            }
        }
        if(Pane) {
            // Rays run from the strike to the actual edge of the opening.
            // Each pair shares a ring vertex, so no shard is emitted twice.
            TArray<FVector2D> Rim;
            for(int i=0;i<N;i++) Rim.Add(Points[i][0]);
            for(int i=0;i<N;i++) Rim.Add(Points[N][i]);
            for(int i=N;i>0;i--) Rim.Add(Points[i][N]);
            for(int i=N;i>0;i--) Rim.Add(Points[0][i]);
            const V CentreHit=OpensStar?Origin:Local;
            const FVector2D Focus(FMath::Clamp(CentreHit.Y,L+(Right-L)*.12,Right-(Right-L)*.12),
                FMath::Clamp(CentreHit.Z,B+(T-B)*.12,T-(T-B)*.12));
            FRandomStream Pattern(GetTypeHash(P.Size));
            ShopFocus=P.Center+P.Angle.RotateVector(V(0.,Focus.X-P.Size.Y*.5,Focus.Y-P.Size.Z*.5));
            ShopStar(Rim,Focus,OpensStar?Pattern:Scatter,[&](TArray<FVector2D> Cell){Patch(MoveTemp(Cell),true);});
            DriveGlass();
            ShopCuts.Shed(*this,61);
        } else if(N==1&&Long>140.) {
            // Long, narrow returns have no room for a second row.
            // Cut once along their length for every 1.15 m of material.
            const int Pieces=FMath::CeilToInt(Long/115.);
            for(int k=0;k<Pieces;k++) {
                double A=double(k)/Pieces,C=double(k+1)/Pieces;
                double X0=L,X1=Right,Z0=B,Z1=T;
                if(Right-L>T-B) { X0+=A*Long;X1=L+C*Long; }
                else { Z0+=A*Long;Z1=B+C*Long; }
                Patch({{X0,Z0},{X1,Z0},{X1,Z1},{X0,Z1}},true);
            }
        } else {
            for(int x=0;x<N;x++) for(int y=0;y<N;y++)
                Patch({Points[x][y],Points[x+1][y],Points[x+1][y+1],Points[x][y+1]},true);
        }
        if(P.Finish.StartsWith(TEXT("repair"))) DropDoorFittings(*this,P.Site,P.Angle.Vector());
    } else {
        // A network of long tensile cracks and a compact group at
        // contact. Keep the concrete in complementary convex pieces.
        // A remaining jacket loses its anchor with the core.
        TArray<UPrimitiveComponent*,TInlineAllocator<8>> Coats;
        for(auto& [M,Part]:Parts) if(Part.Site==P.Site&&Part.Finish==TEXT("jacket")&&
            V::DistSquared2D(Part.Center,P.Center)<72.*72.) Coats.Add(M);
        struct FSocketRelease { V Rim,Flow; };
        TArray<FSocketRelease,TInlineAllocator<2>> Sockets;
        for(auto* M:Coats) {
            auto Strip=Parts[M];
            Remove(M);
            Strip.Kind=FPart::Loose;Strip.Finish=TEXT("cement");
            auto* EndBody=Add(Strip,Velocity*.064+Scatter.VRand()*71,Scatter.VRand()*3.);
            if(ExposedBar&&SeatsBar(P,Strip)) {
                // Carry the grit with the struck edge of the newly exposed end face.
                V Side=Strip.Angle.UnrotateVector(H.ImpactNormal);
                Side.Z=0.;
                if(Side.IsNearlyZero()) Side=V::ForwardVector;
                const V Rim=Strip.SpallSite(P.Center+Strip.Angle.RotateVector(Side*(.5/(Side/Strip.Size).GetAbsMax())),{});
                Sockets.Add({Rim,EndBody->GetPhysicsLinearVelocityAtPoint(Rim)});
            }
        }
        FPart Pier=P;
        Pier.Kind=FPart::Loose;
        Pier.Outline={{0,0},{1,0},{1,1},{0,1}};
        const V Local=Pier.Angle.UnrotateVector(At-Pier.Center);
        const double Level=FMath::Clamp(Local.Z+Pier.Size.Z*.5,19.,Pier.Size.Z-19.);
        TArray<FVector2D> Cracks;
        // Keep the head and foot of the column in long sections.
        // Crushing is concentrated at the knuckle, not at every storey.
        if(Level>38.) Cracks.Emplace(Scatter.FRandRange(.12,.88)*Pier.Size.Y,Level*.37);
        if(Pier.Size.Z-Level>38.) Cracks.Emplace(Scatter.FRandRange(.12,.88)*Pier.Size.Y,FMath::Lerp(Level,Pier.Size.Z,.61));
        for(int i=0;i<3;i++) Cracks.Emplace((i+.5)*Pier.Size.Y/3,Level+Scatter.FRandRange(-17.,17.));
        for(auto& Piece:Pier.Cells(Cracks)) {
            const double Gap=FMath::Abs(Piece.Center.Z-At.Z);
            const double Direct=FMath::Exp(-Gap*.031)*StrikerKg/(StrikerKg+Piece.Kilograms());
            const V Away=Dir(Piece.Center-At)*FMath::Min(133.,Direct*316.);
            Add(Piece,Velocity*Direct+Away,Scatter.VRand()*(.65+Direct*6.));
        }
        if(!ExposedBar) Eject(At-Axis*6,-Axis*218+Up*139,27);
        else if(!Sockets.IsEmpty()) {
            // Share the original chip budget. The closest joint vents the puff.
            int Left=27+(Chipping?13:0),Nearest=0;
            for(int i=0;i<Sockets.Num();++i) {
                const auto& End=Sockets[i];
                const int Count=Left/(Sockets.Num()-i);
                Eject(End.Rim,End.Flow,Count);
                Left-=Count;
                if(V::DistSquared(End.Rim,At)<V::DistSquared(Sockets[Nearest].Rim,At)) Nearest=i;
            }
            if(SocketDust>0.f) Plume(Sockets[Nearest].Rim,Sockets[Nearest].Flow,SocketDust);
        }
        if(P.Kind==FPart::Column) Collapse(P.Site);
        else if(P.Kind==FPart::Pier||P.Kind==FPart::Post) Redistribute(P.Site);
    }
}

void FStreet::RecordBreak(V At,V Out,double Kg,double Work,bool Stone)
{
    if(Kg<=0.||Work<=0.) return;
    if(Kg*Work>PeakBreak.Kg*PeakBreak.Work||
       (Stone&&!PeakBreak.Stone&&Kg>=PeakBreak.Kg))
        PeakBreak={At,Out,Kg,Work,Stone};
}

void FStreet::FeelBreak()
{
    // Use one coated instance per stone finish. The intact wall keeps
    // its original material. Restored loose stone takes the same finish.
    for(const auto& Body:FreshStone) if(auto* M=Body.Get()) {
        if(!M->IsRegistered()||Tune.PowderTint<=0.f) continue;
        for(int32 Slot=0;Slot<M->GetNumMaterials();++Slot) {
            Mat* Base=Cast<Mat>(M->GetMaterial(Slot));
            if(!Base) continue;
            Mat*& Coat=Chalk.FindOrAdd(Base);
            if(!Coat) {
                Coat=Mat::Create(Base->Parent,Pawn);
                Pawn->Assets.Add(Coat);
                Coat->CopyParameterOverrides(Base);
                const auto Tint=Base->K2_GetVectorParameterValue(TEXT("Tint"));
                Coat->SetVectorParameterValue(TEXT("Tint"),FMath::Lerp(Tint,FPlume::Mortar*1.48f,Tune.PowderTint));
            }
            M->SetMaterial(Slot,Coat);
        }
    }
    FreshStone.Reset();
    if(TailAt>=0.f&&Time>=TailAt) {
        Sound(TEXT("scrap2"),TailSource,TailGain*.88f);
        Sound(TEXT("spall1"),TailSource,TailGain*.65f);
        TailAt=-1.f;
    }
    const FBreakPulse B=PeakBreak;
    PeakBreak={};
    if(B.Kg<=0.) return;
    const double Load=FMath::Clamp(FMath::Pow(B.Kg/600.,.33)*FMath::Sqrt(B.Work/14000.),.0,2.);
    const double Near=1.-FMath::SmoothStep(650.,CityBlockCm,V::Dist(Player.Pos(),B.At));
    const bool Bay=B.Stone&&B.Kg>=Tune.PanelMass*.5;
    const float Weight=float(FMath::Min(1.,Load*.73)*Near);
    // The strongest break in a contact batch drives a single pulse.
    // Successive impacts from settling fragments cannot hold time still.
    if(Time>=NextBreak&&Weight>.04f) {
        Shake=FMath::Max(Shake,.34f*Weight);
        ImpactPause(.15f*Weight,.62f-.42f*Weight);
        if(Bay&&Time>=NextFailure) {
            FailureBeat=Tune.FailureBeatSeconds;
            NextFailure=Time+2.f;
        }
        if(Weight>.19f) BreakSound(B.At,1.52f*Weight*Tune.BreakVolume);
        NextBreak=Time+.18f+.3f*Weight;
    }
    if(!B.Stone||Load<.16) return;
    const V Normal=Dir(B.Out);
    const V Side=Up^Normal;
    const V Vent=B.At+B.Out*42.;
    // A hard, local punch can grind the same mass into finer powder
    // than a falling slab. Keep the work needed for a camera jolt
    // independent of the material's optical yield.
    const double Strength=FMath::Min(1.,Load*FMath::Pow(600./Tune.DustMass,.33));
    const float Size=float(180.+(Bay?735.:610.)*Strength);
    const float Life=Tune.DustLife*(1.f-.31f*RainIntensity());
    // Fast dense core and a slower, finer suspension. The side lobes
    // start in the breach and shear apart under the same street wind.
    if(auto* Core=Plume(Vent,B.Out*126.+Up*151.,Size,0.f,11.f*Strength))
        Core->Life=2.2f;
    for(double Sign:{-1.,1.}) {
        const V Slip=Side*(Sign*Size*.21);
        const V Drift=B.Out*57.+Slip+Up*54.;
        // A dusty wake settles out below the finer, rising column. Feed
        // it from the vent with enough outward speed to clear the sill.
        if(auto* Mist=Plume(Vent+Slip,Drift,Size*(Bay?1.46f:.97f),0.f,float(Strength*(Bay?12.:4.8)))) {
            Mist->Life=Life;
            Mist->Draft=(Up*(Bay?(640.+Sign*194.):29.)+Slip*.27)*Tune.DustLift;
        }
        if(Sign<0.&&!Normal.IsNearlyZero()) {
            if(auto* Veil=Plume(Vent,Normal*329.-Up*125.,Size*.85f,0.f,float(Strength*8.6))) {
                Veil->Life=Life*1.25f;
                Veil->Draft=Normal*49.-Up*(FMath::Min(1150.,B.At.Z)/3.6+85.);
            }
        }
        if(Normal.IsNearlyZero()) continue;
        // The slow wake stays near the sill after the head of the
        // street surge passes. Broadside drift is weak in the lee.
        if(auto* Wake=Plume(Vent+Slip,Normal*223.+Slip*.45-Up*65.,Size*.69f,0.f,float(7.5*Strength))) {
            Wake->Life=Life*1.23f;
            Wake->Draft=Normal*22.-Up*(80.+FMath::Min(1150.,B.At.Z)*.27)+Slip*.21;
        }
    }
    if(!Bay||Normal.IsNearlyZero()) return;
    // A diagonal railing hit can vent into both streets. Split the
    // powder between the road channels reached by the pressure patch,
    // instead of forcing both ends of a jet into the opposite shops.
    const V Outlet(Vent.X,Vent.Y,92.);
    const V Junction=Flat(Outlet.GridSnap(CityBlockCm));
    struct FChannel {V Along,Across; double Gap;};
    TArray<FChannel,TInlineAllocator<2>> Streets;
    for(const V& Axis:{V::ForwardVector,V::RightVector}) {
        const V Across=Up^Axis;
        const double Distance=(Junction-Outlet)|Across;
        if(FMath::Abs(Distance)>Size) continue;
        Streets.Add({Axis,Across*FMath::Sign(Distance),FMath::Abs(Distance)});
    }
    if(Streets.IsEmpty()) Streets.Add({Side,Normal,109.});
    for(const FChannel& Road:Streets) {
        // The leading edge leaves the kerb first. Trace its initial
        // displacement so an enclosed room cannot vent through a wall.
        const V Exit=Outlet+Road.Across*FMath::Min(.5*Size,Road.Gap);
        FHitResult Stop;
        const FCollisionObjectQueryParams Walls(ECC_TO_BITFIELD(ECC_WorldStatic)|ECC_TO_BITFIELD(ECC_WorldDynamic));
        const bool Blocked=World->LineTraceSingleByObjectType(Stop,Outlet,Exit,Walls);
        const V Spread=(Exit-Outlet)*(Blocked?Stop.Time:1.f);
        constexpr int Layers=3;
        for(double Sign:{-1.,1.}) for(int Layer=Layers;Layer>0;--Layer) {
            const double Flow=double(Layer)/Layers;
            const double Share=2.*Flow/((Layers+1.)*Streets.Num());
            const V Sweep=Road.Along*(Sign*Tune.DustRush*Strength*Flow)*Tune.DustLift;
            const V Bed=Outlet+Spread*Flow;
            if(auto* Front=Plume(Bed,Sweep+Road.Across*(150.*Flow),813.f,.83f,float(3.8*Share))) {
                Front->Draft=Sweep+Road.Across*(41.*Flow);
                Front->Life=Life*.63f;
            }
        }
    }
}

FStreet::FPlume* FStreet::Plume(V P,V Drift,float Size,float Surge,float Fines,FLinearColor Albedo,double BedShare)
{
    // Combine neighbouring puffs transported by the same current.
    // Later impacts at street level must be able to displace the fine
    // powder from the upper storeys even during the peak collapse.
    // A wide mortar cloud high in a wall has no pressure wave.
    // Only the momentum delivered to a bearing layer drives one.
    const double Seconds=(1.-.31*RainIntensity())*(DustNoise.FRandRange(2.4,5.3)+Surge*9.4);
    // Sharing a swept patch reduces only the loose grains. The unit
    // of fresh fracture powder does not come from the road.
    const double Grains=1.+(FPlume::SourceLoad(Surge)*Fines-1.)*BedShare;
    if(Plumes.Num()>=96) {
        int Fade=INDEX_NONE;
        double Weakest=FMath::Square(double(Size))*Grains;
        for(int i=0;i<Plumes.Num();i++) {
            auto& Other=Plumes[i];
            const double Gap=.48*FMath::Min(Size,double(Other.Radius));
            const double Aligned=Other.Velocity|Drift;
            // Keep the jets that sweep in different directions. Merging
            // two with a wide crossing angle stalled the leading edge.
            if(V::DistSquared(Other.Center,P)<Gap*Gap&&Aligned>0.&&
               FMath::Abs(Other.Surge-Surge)<.24f&&
               Aligned*Aligned>.57*Other.Velocity.SizeSquared()*Drift.SizeSquared()) {
                // The merged radius conserves projected area. Weight the
                // two velocities by those same areas, so minor chips
                // cannot stop the advancing cloud from a heavy impact.
                const double Area=double(Size)*Size;
                const double CombinedArea=Area+FMath::Square(double(Other.Radius));
                const double Share=Area/CombinedArea;
                Other.Center=FMath::Lerp(Other.Center,P,Share);
                Other.Velocity=FMath::Lerp(Other.Velocity,Drift,Share);
                Other.Surge=FMath::Lerp(Other.Surge,Surge,float(Share));
                Other.Fines=FMath::Lerp(Other.Fines,Fines,float(Share));
                Other.Grains=FMath::Lerp(Other.Grains,Grains,Share);
                Other.Albedo=FMath::Lerp(Other.Albedo,Albedo,float(Share*Grains/Other.Grains));
                Other.Age*=1.-Share;
                Other.RollTravel*=1.-Share;
                Other.ArcTravel*=1.-Share;
                // The extent is bounded per volume. Keep the powder
                // inside that footprint when two large waves join.
                Other.Radius=FMath::Min(632.f,float(FMath::Sqrt(CombinedArea)));
                Other.Grains*=CombinedArea/FMath::Square(double(Other.Radius));
                Other.Life=FMath::Max(Other.Life,float(Seconds));
                // A combined cloud keeps its area-weighted drift.
                Other.LiftFace.Reset();
                return nullptr;
            }
            const double Left=FMath::Square(double(Other.Radius)*(1.-Other.Age/Other.Life))*Other.Grains;
            if(Left<Weakest) {Weakest=Left;Fade=i;}
        }
        if(Plumes.Num()>=246) {
            if(Fade==INDEX_NONE) return nullptr;
            Plumes.RemoveAtSwap(Fade);
        }
    }
    Plumes.Add({P,Drift,0,float(Seconds),Size,float(DustNoise.FRandRange(-180.,180.)),Surge,Fines,Albedo,Grains});
    return &Plumes.Last();
}
double FStreet::FAirCell::Column(V From,V To) const
{
    const FTransform& AirFrame=Bounds->GetComponentTransform();
    const V A=AirFrame.InverseTransformPosition(From)*.02;
    const V D=AirFrame.InverseTransformVector(To-From)*.02;
    const double L2=D.SizeSquared();
    if(L2<1.e-12) return 0.;
    const double Along=-(A|D)/L2;
    const double Height=1.-(A+D*Along).SizeSquared();
    if(Height<=0.) return 0.;
    const double Half=FMath::Sqrt(Height/L2);
    const double Left=FMath::Max(-Half,-Along),Right=FMath::Min(Half,1.-Along);
    if(Right<=Left) return 0.;
    const double Mean=Height-L2*(Left*Left+Left*Right+Right*Right)/3.;
    return Extinction*.01*V::Dist(From,To)*(Right-Left)*Mean;
}

void FStreet::DepositAir(V At,double Radius,float FogDensity,float Age,float Seed,float Height,
                         FLinearColor Albedo,FLinearColor Glow,V Surge,V Sweep)
{
    if(FogDensity<=MinimumAirDensity||Radius<3.) return;
    if(LitVolumes==Air.Num()) {
        auto* Volume=NewObject<Mesh>(Pawn);
        Volume->SetMobility(EComponentMobility::Movable);
        Volume->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Volume->SetGenerateOverlapEvents(false);
        Volume->SetStaticMesh(AirBounds);
        Volume->SetAffectDistanceFieldLighting(false);
        Volume->SetVisibleInRayTracing(false);
        Volume->SetCastShadow(false);
        auto* Density=Mat::Create(Aerosol,Pawn);
        Volume->SetMaterial(0,Density);
        Volume->RegisterComponent();
        Air.Add({Volume,Density});
    }
    auto& Cell=Air[LitVolumes++];
    // A ground impulse ejects an arc of dust. Its cross-section rolls
    // outwards while its span grows with the distance travelled. The
    // pieces of the front meet before the surrounding air slows them.
    // Current flow sets the volume. The swept air sets its aspect
    // and heading so a braking nose cannot spin the whole roll around.
    const V Out=(Sweep.IsZero()?Surge:Sweep).GetSafeNormal2D(1.e-6,V::ForwardVector);
    const double Advance=Surge.Size2D()*Age;
    const double Span=Radius+FMath::Min(1.95*Radius,.81*Advance);
    const double Arc=Sweep.IsZero()?Span:Radius+FMath::Min(1.95*Radius,.81*Sweep.Size2D());
    // Trade depth for width at fixed area, height and extinction.
    const double DepthScale=Span==Arc?1.:FMath::Sqrt(Span/Arc);
    const V Bounds=V(Radius*DepthScale,Span/DepthScale,Radius*Height)*.02;
    Cell.Bounds->SetWorldTransform(FTransform(Out.Rotation(),At,Bounds));
    Cell.Density->SetVectorParameterValue(TEXT("CurrentArc"),FLinearColor(Out.X,Out.Y,Radius/Arc));
    Cell.Density->SetVectorParameterValue(TEXT("Hub"),FLinearColor(At.X,At.Y,At.Z,1./(Radius*DepthScale)));
    // At fixed height the rolling jet occupies Span/Radius times
    // its source volume. Spreading sideways entrains air, so the
    // extinction integrated across the entire arc stays constant.
    Cell.Extinction=FogDensity*(Radius/Span);
    Cell.Density->SetVectorParameterValue(TEXT("Flow"),FLinearColor(Cell.Extinction,Age,Seed,Height/DepthScale));
    Cell.Density->SetVectorParameterValue(TEXT("Albedo"),Albedo);
    const V Key=Sun?-Sun->GetForwardVector():Up;
    Cell.Density->SetVectorParameterValue(TEXT("Dayward"),FLinearColor(Key.X,Key.Y,Key.Z));
    Cell.Density->SetVectorParameterValue(TEXT("Airflow"),FLinearColor(AirDrift.X,AirDrift.Y,AirDrift.Z,Time));
    Cell.Density->SetVectorParameterValue(TEXT("Radiance"),Glow);
    // Estimate a second diffuse bounce from the sunlit face of a
    // travelling dust front. Integrate the available light over the
    // intercepted column. The material attenuates it toward the lee.
    const double Depth=Cell.Extinction*Radius*DepthScale*.01;
    const double Incoming=Sun&&Arc>Radius?Sun->Intensity*(1.-FMath::Exp(-Depth))*
        FMath::SmoothStep(.04,.53,1.-Radius/Arc)*.16/(4.*PI):0.;
    const auto SunBounce=Incoming>0.?Sun->GetLightColor()*Albedo*Albedo*float(Incoming):FLinearColor::Black;
    Cell.Density->SetVectorParameterValue(TEXT("ScatteredSun"),SunBounce);
    Cell.Bounds->SetVisibility(true);
}

void FStreet::DustStep(float Dt)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_DustStep);
    if(!Aerosol) return;
    const int Previous=LitVolumes;
    LitVolumes=0;
    for(int i=Plumes.Num()-1;i>=0;i--) {
        auto& Cloud=Plumes[i];
        if(Cloud.Age+Dt>=Cloud.Life) Plumes.RemoveAtSwap(i);
    }
    const V Wind=WindAtStreet();
    AirDrift+=(Wind*.51+Up*77.)*Dt;
    struct FCoreFlow {
        V Centre,Velocity;
        double Radius;
        FCreature* Owner;
        // Keep one deposit per side. Several clouds can reach opposite
        // sides at once, but a cloud behind the body cannot paint its front.
        struct FDeposit {
            V Hub=V::ZeroVector;
            double Span=0.,Aspect=1.,Peak=0.,Dose=0.;
        };
        FDeposit Sides[6]{};
    };
    TArray<FCoreFlow,TInlineAllocator<3>> Cores;
    for(auto* G:{&Player,&Rival,&Scout}) if(G->Body&&G->Body->IsPhysicsCollisionEnabled())
        Cores.Add({G->Pos(),G->Body->GetPhysicsLinearVelocity(),G->Radius(),G});
    const auto* MarkedFoe=WatchingScout()?&Scout:&Rival;
    const double PairView=LockShoulder.Get(Targeting()?1.:0.);
    const double ShoulderView=FMath::Max(PairView,Player.Body?StreetLens::CityScale(Player.Radius()):0.);
    struct FDustLeg { float LifeRatio; double Front,Crest,Turnover,Rise; };
    auto FlyDust=[&](FPlume& Cloud) -> FDustLeg {
        bool Seated=false;
        if(!Cloud.LiftFace.IsExplicitlyNull()) {
            // Heave queues the load before Chaos. Show the powder at
            // the seat immediately, then shed it with the first solved
            // chord of that exact point, including any turn or arrest.
            if(Cloud.Age<=0.f) Seated=true;
            else {
                auto* Face=Cloud.LiftFace.Get();
                const V To=Face&&Face->IsRegistered()?
                    Face->GetComponentTransform().TransformPosition(Cloud.LiftPoint):Cloud.Center;
                Cloud.Velocity=((To-Cloud.Center)/Cloud.Age).GetClampedToMaxSize(Cloud.Velocity.Size());
                Cloud.LiftFace.Reset();
            }
        }
        Cloud.Age+=Dt;
        float T=Cloud.Age/Cloud.Life;
        const float Fine=Cloud.Surge;
        const double Roll=FMath::Sin(Cloud.Roll+T*9.);
        // A sustained ground current can outlast the initial pulse.
        // While the speed head exceeds the cloud depth, air still
        // sweeps along the pavement. An obstruction can stop it early.
        const double Jet=Cloud.Draft.IsZero()?0.:FMath::SmoothStep(0.,2.*Tune.Gravity*Cloud.Radius,
            (Cloud.Velocity-Wind*.36).SizeSquared2D());
        const double Front=Fine*FMath::Max(Jet,1.-FMath::SmoothStep(1.3,3.8,double(Cloud.Age)));
        // Fast air squeezed out at contact rolls upwards, then the
        // rising powder joins the same crosswind as the falling rain.
        // The foot of the wave outruns its crest. As the jet slows
        // it rolls back over the low sheet and lifts a cap of powder.
        const double Crest=FMath::SmoothStep(.12,1.06,double(Cloud.Age));
        // The lip needs to sweep through fresh air to overturn. Once
        // it has travelled a source diameter the full roll is possible.
        // Deflected or stalled jets keep their previous entrainment.
        const V FromJet=Cloud.Center;
        double Turnover=0.;
        if(Front>0.) {
            // The shallow jet outruns its cap. While its horizontal
            // pressure head exceeds the height above street grade, it
            // spreads forward before rolling up. The slower, higher
            // release can already rise behind it. Keep the powder in
            // the sheet until drag or a wall arrests the outward flow.
            const double Slip2=(Cloud.Velocity-Wind*.36).SizeSquared2D();
            const double Head=2.*Tune.Gravity*FMath::Max(.0,Cloud.Center.Z);
            const double RollFree=Head>=Slip2?1.:FMath::SmoothStep(.0,Slip2,Head);
            Turnover=RollFree*FMath::SmoothStep(.0,2.*Cloud.Radius,Cloud.RollTravel);
        }
        const double Rise=Front*Crest*Turnover;
        const double Decay=FMath::SmoothStep(.0,7.,double(Cloud.Age));
        // The rising current entrains grit at first. Once the draft
        // dies, these grains drift down through the crosswind. Do not
        // keep lifting them on the residual buoyancy of the blast.
        const double Settling=Tune.DustFall*(1.+RainIntensity())*Tune.Gravity/980.;
        const double Vertical=Cloud.Draft.IsZero()?39.:FMath::Lerp(39.,-Settling,Decay);
        const V Current=Wind*(.29+.48*FMath::SmoothStep(32.,479.,Cloud.Center.Z))+
            V(Roll*44,0,Vertical+Roll*26-Fine*32+Rise*(264.+Roll*113.))+
            Cloud.Draft*(1.-Decay);
        if(!Seated) {
            Cloud.Velocity=FMath::VInterpTo(Cloud.Velocity,Current,Dt,1.08f-.58f*Front);
            Cloud.Velocity.Z=FMath::Lerp(Cloud.Velocity.Z,Current.Z,1.-FMath::Exp(-1.6*Rise*Dt));
            Cloud.Velocity.Z=FMath::Max(Cloud.Velocity.Z,(58.-Cloud.Center.Z)*3.1);
        }
        // A fracture vent can hit an intact return even when there
        // is no collapse wave. The sideways flow continues and part
        // of the normal kinetic energy feeds the rising sheet.
        double Remaining=Seated?0.:Dt;
        if(Remaining>0.) {
            const FCollisionObjectQueryParams Walls(ECC_TO_BITFIELD(ECC_WorldStatic)|ECC_TO_BITFIELD(ECC_WorldDynamic));
            for(int Bounce=0;Bounce<2;++Bounce) {
                FHitResult Face;
                const V To=Cloud.Center+Cloud.Velocity*Remaining;
                const bool HitWall=World->LineTraceSingleByObjectType(Face,Cloud.Center,To,Walls)&&!Face.bStartPenetrating;
                // Air expelled from a break meets the moving shoulder
                // before it can expand into the street. Follow the first
                // contact in the same interval as the wall trace.
                const FCoreFlow* Blocker=nullptr;
                double Stop=HitWall?Face.Time*Remaining:Remaining;
                V Normal=V::ZeroVector;
                for(const auto& Core:Cores) {
                    const V Offset=Cloud.Center-Core.Centre+Core.Velocity*Remaining;
                    const V Relative=Cloud.Velocity-Core.Velocity;
                    const double Closing=-(Offset|Relative);
                    if(Closing<=0.) continue;
                    const double Gap=Offset.SizeSquared()-FMath::Square(Core.Radius);
                    if(Gap>2.*Stop*Closing) continue;
                    const double Discriminant=Closing*Closing-Relative.SizeSquared()*Gap;
                    if(Discriminant<=0.) continue;
                    const double Entry=FMath::Max(.0,Gap/(Closing+FMath::Sqrt(Discriminant)));
                    if(Entry>=Stop) continue;
                    Normal=(Offset+Relative*Entry).GetSafeNormal();
                    Stop=Entry;
                    Blocker=&Core;
                }
                if(Blocker) {
                    Cloud.Center+=Cloud.Velocity*Stop;
                    Remaining-=Stop;
                    // A wall vent can open just inside a moving shoulder.
                    // Start the deflected parcel at the contact surface,
                    // unless solid masonry closes that side of the gap.
                    const V CoreAtContact=Blocker->Centre-Blocker->Velocity*Remaining;
                    const double Depth=Blocker->Radius-((Cloud.Center-CoreAtContact)|Normal);
                    if(Depth>.01) {
                        const V Rim=Cloud.Center+Normal*(Depth+.01);
                        FHitResult Backing;
                        if(!World->LineTraceSingleByObjectType(Backing,Cloud.Center,Rim,Walls)) Cloud.Center=Rim;
                        else if(!Backing.bStartPenetrating) Cloud.Center+=Normal*FMath::Max(.0,double(Backing.Distance)-.01);
                    } else Cloud.Center+=Normal*.01;
                    const V Relative=Cloud.Velocity-Blocker->Velocity;
                    const V Along=V::VectorPlaneProject(Relative,Normal);
                    const V Tangent=Along.GetSafeNormal(1.e-6,V::VectorPlaneProject(Up,Normal).GetSafeNormal());
                    Cloud.Velocity=Blocker->Velocity+Tangent*FMath::Sqrt(Along.SizeSquared()+.42*FMath::Square(Relative|Normal));
                    continue;
                }
                if(!HitWall) break;
                const V Out=Face.ImpactNormal;
                const double Speed=-(Cloud.Velocity|Out);
                if(Speed<=0.) break;
                Cloud.Center=Face.ImpactPoint+Out*.25;
                Cloud.Velocity+=Out*Speed;
                const V Along=V::VectorPlaneProject(Up,Out).GetSafeNormal();
                const double Lift=Cloud.Velocity|Along;
                Cloud.Velocity+=Along*(FMath::Sqrt(Lift*Lift+.42*Speed*Speed)-Lift);
                Remaining*=1.-Face.Time;
                if(Remaining<=0.) break;
            }
        }
        Cloud.Center+=Cloud.Velocity*Remaining;
        if(Front>0.&&Dt>0.) {
            const V Travel=Flat(Cloud.Center-FromJet-Wind*(.36*Dt));
            Cloud.RollTravel+=Travel.Size2D();
            Cloud.ArcTravel+=Travel;
        }
        return {T,Front,Crest,Turnover,Rise};
    };
    // Free parcels share the scene before the next solve. DepositAir
    // publishes only non-colliding volumes. Keep lift transforms, floor
    // materials and publication on the game thread in the original order.
    TArray<FDustLeg,TInlineAllocator<256>> Paths;
    if(Plumes.Num()>=64) {
        Paths.SetNumUninitialized(Plumes.Num());
        ParallelFor(TEXT("PowderTravel"),Plumes.Num(),16,[&](int32 i) {
            if(Plumes[i].LiftFace.IsExplicitlyNull()) Paths[i]=FlyDust(Plumes[i]);
        });
    }
    for(int32 i=0;i<Plumes.Num();++i) {
        auto& Cloud=Plumes[i];
        const FDustLeg Path=!Paths.IsEmpty()&&Cloud.LiftFace.IsExplicitlyNull()?Paths[i]:FlyDust(Cloud);
        const float T=Path.LifeRatio,Fine=Cloud.Surge;
        const double Front=Path.Front,Crest=Path.Crest,Turnover=Path.Turnover,Rise=Path.Rise;
        // A fast ground jet entrains air along its path. Its leading
        // billow grows as the sheet rolls up, before settling into the
        // same wind-driven suspension as powder from higher floors.
        const double RollUp=Front*FMath::SmoothStep(.04,1.08,double(Cloud.Age));
        const double Diameter=Cloud.Radius*(FPlume::InitialWidth+2.24*FMath::Sqrt(T)+RollUp*1.03);
        // Plume radius and vertical roll define a volume in centimetres.
        // Optical depth is the integral of extinction along the view ray.
        const double Radius=.5*Diameter;
        constexpr double SourceAspect=.89;
        // Even a small ground pulse starts as a shallow sheet.
        // Strength governs expansion, powder and roll, while age
        // controls how long the flow stays attached to the bed.
        const double Skimming=Fine>0.f?Front/Fine:0.;
        const double Height=SourceAspect+Rise*.92-Skimming*.58;
        // The dust pushed through a fresh split is already airborne
        // when the cores start to move. Denser vents fill sooner.
        const double FillTime=(PowderFillSeconds-.214*Front)/FMath::Sqrt(Cloud.Fines);
        const double Column=Cloud.Grains*FMath::SmoothStep(.0,FillTime,double(Cloud.Age))*(1.-T)*(1.-T*(1.-Fine*.66));
        // The impact supplies powder. As the jet turns upward, the
        // same powder occupies a taller cross section. Density already
        // divides by radius below. DepositAir accounts for lateral spread.
        // Ejection determines how much powder has entered the air.
        // Keep that inventory in the shallower, denser sheet when
        // there has not been enough travel to lift its crest.
        const double Filled=SourceAspect+Front*(Crest*.92-.58);
        const double Dilution=FMath::Min(Filled,FMath::Square(Cloud.Radius/Diameter)*SourceAspect)/Height;
        // The swept bed already supplied the loose grains. Losing the
        // pressure head changes their distribution, not their extinction.
        const double Optical=Tune.DustDensity*Column*.122*Dilution;
        if(Radius<3.) continue;
        V Hub=Cloud.Center+Up*(.109*RollUp*Diameter*Turnover);
        const double Vertical=Radius*Height;
        double Stretch=Height,Density=Optical*100./Radius;
        // Both fracture powder and a jet can outgrow their clearance above
        // the street. Sample the live road or walk, including holes
        // through to the subgrade. Loose bodies are PhysicsBody and
        // cannot drag the floor up with them. Skip airborne powder.
        const double Bottom=Hub.Z-Vertical;
        // A bed below the hub retains at least half the vertical span,
        // so a parcel below half the visibility threshold needs no trace.
        if(2.*Density>MinimumAirDensity&&Bottom<90.&&Hub.Z>-90.&&Pavement) {
            const V From(Hub.X,Hub.Y,FMath::Min(Hub.Z,90.));
            const V To(Hub.X,Hub.Y,FMath::Max(Bottom,-90.));
            FHitResult Bed;
            if(World->LineTraceSingleByObjectType(Bed,From,To,FCollisionObjectQueryParams(ECC_WorldDynamic))&&
               !Bed.bStartPenetrating&&Bed.ImpactNormal.Z>.5) {
                auto* SurfaceBody=Bed.GetComponent();
                if(IsPavement(SurfaceBody)) {
                    // Hold the upper surface and both horizontal axes.
                    // The inverse height change preserves the full
                    // extinction column, including the buried portion.
                    const double Half=.5*(Vertical+Hub.Z-Bed.ImpactPoint.Z);
                    Stretch=Half/Radius;
                    Density*=Vertical/Half;
                    Hub.Z=Bed.ImpactPoint.Z+Half;
                }
            }
        }
        // Sum the optical depth of overlapping jets. The strongest
        // jet on each side supplies the shape of the contact patch.
        for(auto& Core:Cores) {
            V Offset=Core.Centre-Hub;
            Offset.Z/=Stretch;
            // The jet deflects around the collision sphere. Integrate
            // the part of its column that reaches the near surface, then
            // project the cross-section there onto the moving hide.
            const double Gap=FMath::Max(.0,Offset.Size()-Core.Radius);
            if(Gap>=Radius) continue;
            const double ContactWidth=FMath::Sqrt(Radius*Radius-Gap*Gap);
            const double Exposure=Density*.01*(Radius-Gap);
            const auto Width=Offset.GetAbs();
            int Side=Width.X>Width.Y?0:1;
            if(Width.Z>Width[Side]) Side=2;
            auto& Patch=Core.Sides[2*Side+int(Offset[Side]>0.)];
            Patch.Dose+=Exposure;
            const double Intercepted=Exposure*FMath::Square(FMath::Min(Core.Radius,ContactWidth));
            if(Intercepted<=Patch.Peak) continue;
            Patch.Peak=Intercepted;
            const V Radial=(Hub-Core.Centre).GetClampedToMaxSize(Core.Radius);
            Patch.Hub=Core.Centre+Radial;
            Patch.Span=ContactWidth;
            Patch.Aspect=Stretch;
        }
        // A wide, nearby column can fill the lens while the player is
        // still in clear air beyond it. Fade its near field after all
        // contact and sediment work so the eye cannot change deposition.
        if(!Cloud.Draft.IsZero()||ShoulderView>0.) {
            const V ToCloud=Hub-Camera;
            const double Gap=ToCloud.Size()/Radius;
            const double Ahead=(ToCloud|Lens.Vector())/FMath::Max(1.,ToCloud.Size());
            const double NearField=(1.-FMath::SmoothStep(.82,2.38,Gap))*
                FMath::SmoothStep(.28,.92,Ahead);
            Density*=FMath::Lerp(.08,1.,FMath::SmoothStep(.64,1.35,Gap))*(1.-.88*NearField);
            // Several vents can overlap halfway down the boom even
            // when the lens itself is clear. Let the initial puff land,
            // then thin only the foreground mist crossing the sightline.
            // A locked exchange has two sightlines. Keep both shoulders
            // readable through overlapping columns. Take the greater
            // overlap so two silhouettes don't thin the same mist twice.
            double Occlusion=0.;
            for(const auto& Core:Cores) {
                if(Core.Owner!=&Player&&(Core.Owner!=MarkedFoe||PairView<=0.)) continue;
                V Sight=Core.Centre-Camera,Delta=ToCloud;
                Sight.Z/=Stretch;
                Delta.Z/=Stretch;
                const double Reach=Sight.Size();
                const double Along=(Sight|Delta)/FMath::Max(Reach,1.);
                // The near face of an expanding cloud can already be
                // between the fighters while its centre is behind them.
                const double FrontEdge=Along-Radius;
                if(Along<=0.||FrontEdge>=Reach+Core.Radius) continue;
                const double Offset=(Delta-Sight*(Along/Reach)).Size();
                const double Width=Core.Radius*ShoulderView*FMath::Min(1.,Along/Reach);
                const double Cover=1.-FMath::SmoothStep(.24,1.12,FMath::Max(0.,Offset-Width)/Radius);
                const double Foreground=FMath::SmoothStep(-Core.Radius,.45*Radius,Reach-FrontEdge);
                Occlusion=FMath::Max(Occlusion,Cover*Foreground*(Core.Owner==&Player?1.:PairView));
            }
            Density*=1.-.975*Occlusion*FMath::SmoothStep(.05,.46,double(Cloud.Age));
        }
        // The fracture front flings coarse grit first. Fine particles
        // spread into an opaque column as the air rolls up behind it.
        // Leave the mass deposited by this parcel independent of the lens.
        // A break can eject several overlapping vents. Coarse grains
        // are visible first. Finer powder follows as the vent opens.
        // Base that split on the source, so a jet striking a wall keeps
        // the same visible mass as one that travels freely.
        const double Early=.075/FMath::Max(1.,double(Cloud.Fines));
        Density*=FMath::Lerp(Early,1.,FMath::SmoothStep(.50,.74,double(Cloud.Age)));
        DepositAir(Hub,Radius,Density,
            Cloud.Age,Cloud.Roll,Stretch,Cloud.Albedo,FLinearColor::Black,
            Flat(Cloud.Velocity-Wind*.36)*Front,Cloud.ArcTravel*Front);
    }
    // A dense cloud cannot deposit faster than powder sticks to wet
    // tissue. Bound the total flux over the six faces, then distribute
    // it by incident column. Long exposure still builds up a crust.
    for(const auto& Core:Cores) {
        double Total=0.;
        for(const auto& Patch:Core.Sides) Total+=Patch.Dose;
        if(Total<=0.) continue;
        const double Flux=Total*Tune.DustPickup;
        const double Settle=1.-FMath::Exp(-Dt*Flux/(1.+1.45*Flux));
        for(const auto& Patch:Core.Sides) if(Patch.Dose>0.)
            Dirty|=Core.Owner->CoatHide(Patch.Hub,Patch.Span,Settle*Patch.Dose/Total,Patch.Aspect);
    }
    DrawFires(Dt);
    for(const auto& Stream:Bursts) Stream.SprayCloud(*this);
    for(int k=LitVolumes;k<Previous;k++) Air[k].Bounds->SetVisibility(false);
    if((Stress||Demolition)&&LitVolumes&&Frame%12==0)
        UE_LOG(LogTemp,Display,TEXT("Fog grid %.2f deposits %d suspended %d"),Time,LitVolumes,Plumes.Num());
}

void FStreet::Splatter(V P,V Velocity,double SourceSpan)
{
    // A cut supplies a finite swath. Scale wet dimensions together,
    // keeping the ballistic paths and random draws independent of size.
    constexpr float PoolWidth=61.f;
    const float Fraction=float(FMath::Min(1.,SourceSpan/(PoolWidth*1.6)));
    // The wound stays inside the splash, even on a fast glancing hit.
    const double Spread=PoolWidth*Fraction;
    const V SprayCentre=P+(Velocity*.06).GetClampedToMaxSize(Spread*.5);
    for(auto* G:{&Player,&Rival,&Scout})
        Dirty|=G->CoatHide(SprayCentre,Spread,-Tune.BloodPickup);
    for(int i=0;i<30&&Spray.Num()<164;++i) {
        V D=Velocity*.36+Random.VRand()*Random.FRandRange(85,490)+Up*175;
        float R=Random.FRandRange(1.2,6)*Fraction;
        // Publish the drop once with its final filter. The physics
        // body is ready immediately, even during a fracture batch.
        auto* M=PrepareShape(TEXT("Sphere"),TEXT("blood"),P,V(R,R,R*Random.FRandRange(1,3.8)),FRotationMatrix::MakeFromZ(D).Rotator());
        M->SetCollisionProfileName(TEXT("PhysicsActor")); M->SetCollisionResponseToAllChannels(ECR_Ignore);
        M->SetCollisionResponseToChannel(ECC_WorldDynamic,ECR_Block);
        M->SetSimulatePhysics(true);
        // Up to 30 raster drops fly through the shadow maps of every lamp
        // at once and overflowed the virtual shadow marking queue on each
        // wound. A drop of a few centimetres casts no visible shadow.
        M->SetCastShadow(false);
        M->RegisterComponentWithWorld(World,FractureBatch);
        M->SetPhysicsLinearVelocity(D);
        Spray.Emplace(M,Random.FRandRange(.32,.93));
    }
    FHitResult H;
    const FCollisionQueryParams Bed(SCENE_QUERY_STAT(BloodImpact),false);
    World->LineTraceSingleByChannel(H,P+Up*45,P-Up*1000,ECC_Camera,Bed);
    if(H.bBlockingHit&&H.ImpactNormal.Z>.78) {
        // One pool where the wound empties, then droplets thrown down
        // range along the blow: small, round near the source and drawn
        // out into teardrops further away.
        const V Throw=Flat(Velocity).GetSafeNormal();
        for(int i=0;i<12;i++) {
            FPart Mark; Mark.Kind=FPart::Stain; Mark.Finish=TEXT("blood");
            const V Fling=Flat(Random.VRand());
            V Offset=(Fling*.6+Throw*(.75+.25*(Fling|Throw)))*i*10;
            FHitResult Ground;
            World->LineTraceSingleByChannel(Ground,H.ImpactPoint+Offset+Up*17,H.ImpactPoint+Offset-Up*17,ECC_Camera,Bed);
            if(!Ground.bBlockingHit||Ground.ImpactNormal.Z<.78) continue;
            Mark.Center=Ground.ImpactPoint+Ground.ImpactNormal*(.14+i*.008);
            if(i) {
                const float Draw=(Random.FRandRange(3,29)-3.f)/26.f;
                const float Bead=(2.6f+15.f*Draw*Draw)*Fraction;
                Mark.Size=V(Bead*(1.f+.085f*i),Bead,.23);
                Mark.UV.B=.5f;
                Mark.Wear=1.f;
            } else Mark.Size=V(PoolWidth*Fraction*1.3f,PoolWidth*Fraction,.23);
            Mark.Angle=FRotationMatrix::MakeFromZX(Ground.ImpactNormal,Throw.IsNearlyZero()?Velocity:Offset+Throw).Rotator();
            Add(Mark);
        }
    }
}

// A pressure jet and its local spall cloud draw powder from the
// impact, not from the point tens of centimetres above it where the
// air starts rolling. Sample the contact once, before the piece breaks.
static bool FloodedImpact(TConstArrayView<FFlood> Waves,V At)
{
    for(const auto& Wave:Waves) {
        int Cell=Wave.CellAt(At);
        if(Cell==INDEX_NONE) continue;
        // A narrow wall occupies a whole cell to seal the flow solver.
        // On this footprint use the closest open face within one grid
        // interval. Never search through a dry cell or across a corner.
        if(Wave.Bed[Cell]>=1499.f) {
            const int Middle=Cell;
            double Best=FMath::Square(FFlood::Width);
            for(int K:{Middle-1,Middle+1,Middle-FFlood::N,Middle+FFlood::N}) {
                if(K<0||K>=FFlood::Cells||FMath::Abs(K%FFlood::N-Middle%FFlood::N)>1||Wave.Bed[K]>=1499.f) continue;
                const double Gap=V::DistSquared2D(At,Wave.AtCell(K));
                if(Gap<Best) {Best=Gap;Cell=K;}
            }
        }
        if(Wave.Bed[Cell]<1499.f&&Wave.H[Cell]>1.f&&Wave.Bed[Cell]+Wave.H[Cell]>At.Z) return true;
    }
    return false;
}

void FStreet::ProcessContacts(float Dt)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_ProcessContacts);
    // Keep every new collision body available to the following hits.
    // Publish its scene proxy with the surviving pieces at scope exit.
    // Exit in reverse order. Time only the existing proxy batch destructor
    // after the fracture guard and all the contact temporaries are gone.
    double ProxyStart=0.;
    ON_SCOPE_EXIT { if(Stress) Cost.ProxyClose+=FPlatformTime::Seconds()-ProxyStart; };
    FRegisterComponentContext Registration(World);
    ON_SCOPE_EXIT { if(Stress) ProxyStart=FPlatformTime::Seconds(); };
    TGuardValue<FRegisterComponentContext*> BatchScope(FractureBatch,&Registration);
    for(int i=Spray.Num()-1;i>=0;i--) if((Spray[i].Value-=Dt)<0) {
        Spray[i].Key->DestroyComponent(); Spray.RemoveAtSwap(i);
    }
    for(int i=Fresh.Num()-1;i>=0;i--) {
        auto* Body=Fresh[i];
        auto& Part=Parts[Body];
        Part.Wear=FMath::Min(1.f,Part.Wear+Dt*(1.94f+Wet*1.12f));
        double Fill=FMath::SmoothStep(0.,1.,double(Part.Wear));
        Body->SetWorldScale3D(V(.27+.73*Fill,.27+.73*Fill,1));
        if(Part.Wear>=1.f) Fresh.RemoveAtSwap(i);
    }
    DryStains(Dt);
    FailureFront();
    FragmentDt=Dt;
    if(Stress) Cost.Hits+=Contacts.Num();
    DustStep(Dt);
    auto Pending=MoveTemp(Contacts);
    // Opening a bed retires the whole body. Give its strongest arrest
    // on each fixed pavement tile the first chance to open it. Move
    // the complete manifold, never sum work across solver steps.
    if(Pending.Num()>1&&!BrickJoints.IsEmpty()) {
        using FRoadStop=TTuple<UPrimitiveComponent*,UPrimitiveComponent*,int32>;
        struct FOrder { int First,Peak; };
        TMap<FRoadStop,FOrder,TInlineSetAllocator<4>> Stops;
        for(int i=0;i<Pending.Num();++i) {
            const auto& Row=Pending[i];
            if(Row.Approach<=0.||!BrickJoints.Contains(Row.Object)) continue;
            auto* Ground=Row.Hit.GetComponent();
            if(!IsPavement(Ground)||Ground->IsSimulatingPhysics()) continue;
            auto& Order=Stops.FindOrAdd(FRoadStop(Row.Object,Ground,Row.Hit.Item),FOrder{i,i});
            if(Row.ClosingWork()>Pending[Order.Peak].ClosingWork()) Order.Peak=i;
        }
        for(const auto& [Key,Order]:Stops)
            if(Order.First!=Order.Peak) Pending.Swap(Order.First,Order.Peak);
    }
    // A walking capsule is kinematic. Pay the person before another
    // contact fractures the span or the chassis absorbs collision work.
    // Once down, the ten dynamic bones receive their own Chaos reports.
    for(auto& Fall:Pending) {
        if(Fall.Approach<=0.) continue;
        auto* Capsule=Cast<UCapsuleComponent>(Fall.Hit.GetComponent());
        if(!Capsule||Capsule->IsSimulatingPhysics()) continue;
        auto* Slab=Fall.Object;
        const auto* Span=Parts.Find(Slab);
        const bool Vehicle=Coachwork.Contains(Slab);
        const bool Core=Slab==Player.Body||Slab==Rival.Body||Slab==Scout.Body;
        // A released window panel has a compound frame but moves as
        // one body, just like a falling span. It cannot stop against
        // a walking capsule without delivering the paired impulse.
        const bool Panel=Span&&Span->Kind==FPart::Loose&&Span->HasWindows();
        if(!IsValid(Slab)||(!Core&&!Vehicle&&!Panel&&(!Span||Span->Kind!=FPart::FallingSpan))) continue;
        auto* Walker=Crowd.FindByPredicate([Capsule](const FPedestrian& P){return P.Body==Capsule;});
        if(!Walker||Walker->Escaped) continue;
        const V At=Fall.Hit.ImpactPoint;
        const V Into=-Fall.Hit.ImpactNormal;
        const double Arrival=Fall.Approach;
        const double Closing=Arrival-(Walker->WalkStep|Into)/FMath::Max(.0001,double(Dt));
        if(Vehicle||Core||(Panel&&!Span->GlazedBays)||!Span->HasWindows()) Fall.Approach=0.;
        if(Walker->Down||Closing<=0.) continue;
        const FPointCompliance Response(Slab,At,Into);
        const double NormalImpulse=FMath::Abs(Fall.Impulse|Into);
        const double Mass=64.-Walker->LostKg();
        const double Delivered=FMath::Min(NormalImpulse,Closing/(Response.InverseMass+1./Mass));
        const double Transfer=Delivered/Mass;
        // A body panel only sees the work of the coupled impact. Even
        // below knockdown speed the walker is not an immovable wall.
        if(Vehicle) {
            Fall.Approach=Closing;
            Fall.Impulse=-Into*Delivered;
        }
        const bool Knockdown=Transfer>=Tune.KnockdownSpeed;
        if(!Knockdown&&(!Core||Into.Z>=-.51||
            At.Z<Capsule->GetComponentLocation().Z+Capsule->GetScaledCapsuleHalfHeight_WithoutHemisphere()||
            (!Walker->Soles[0].Support.IsValid()&&!Walker->Soles[1].Support.IsValid()))) continue;
        // The event may include static weight and reactions elsewhere.
        // Return at most the lost speed at this point, and never let it
        // overtake the struck body. Preserve spin on off-centre hits.
        const double Remaining=FMath::Max(0.,Slab->GetPhysicsLinearVelocityAtPoint(At)|Into);
        const double Stopped=FMath::Min(NormalImpulse,(Arrival-Remaining)/Response.InverseMass);
        // A planted walker cannot support an overhead core if even the
        // stopped vertical impulse exceeds the standing knockdown budget.
        // Transfer only the coupled speed. This loss of footing cannot cut.
        if(!Knockdown&&-Into.Z*Stopped<Mass*Tune.KnockdownSpeed) continue;
        const double Restore=Stopped-Delivered;
        if(Restore>0.) {
            Slab->SetPhysicsLinearVelocity(Into*(Restore/Slab->GetMass()),true);
            Slab->SetPhysicsAngularVelocityInRadians(Response.Spin*Restore,true);
        }
        Fall.Impulse=-Into*Delivered;
        // The core still has to brace for the share the walker took.
        // Price it with the same relative approach as the transfer.
        if(Core) Fall.Approach=Closing;
        if(Knockdown) Injure(*Walker,Into*Transfer,At,EKick::Transferred);
        else Injure(*Walker,Into*Transfer,{},EKick::Transferred);
    }
    TSet<UPrimitiveComponent*> Used;
    bool HeardStone=false;
    auto Animal=[&](UPrimitiveComponent* C)->FCreature* {
        return !C?nullptr:C==Player.Body?&Player:C==Rival.Body?&Rival:C==Scout.Body?&Scout:nullptr;
    };
    // A pin on a surviving jamb follows the masonry through the recook.
    TArray<UPrimitiveComponent*,TInlineAllocator<4>> OpenBays;
    // The static solver applied the full reaction to the striker.
    // Once the fasteners give, the released mass can only absorb a
    // reduced fraction. Restore the remaining normal impulse.
    auto RetainedShare=[](UPrimitiveComponent* Fixture,UPrimitiveComponent* Other,V At,V Impulse) {
        // The end of a freed branch can spin about its own centre.
        // Match the speed at the contact, including that rotation.
        const FPointCompliance Response(Fixture,At,Impulse.GetSafeNormal());
        return 1./(1.+Other->GetMass()*Response.InverseMass);
    };
    auto ReleaseFixture=[&](UPrimitiveComponent* Fixture,UPrimitiveComponent* Other,V At,V Impulse) {
        if(!IsValid(Other)||!Other->IsSimulatingPhysics()) return 1.;
        const double Ratio=RetainedShare(Fixture,Other,At,Impulse);
        Other->AddImpulseAtLocation(Impulse*(1.-Ratio),At);
        Fixture->AddImpulseAtLocation(Impulse*Ratio,At);
        return Ratio;
    };
    // A held shoulder takes several solver receipts per game frame.
    // Keep their centre of pressure and net normal load. A sharp
    // arrest already drives the tissue and owns that whole response.
    struct FSidePress {
        FCreature* AnimalBody;
        V Centre=V::ZeroVector,Reaction=V::ZeroVector,Incoming=V::ZeroVector;
        double Weight=0.;
        bool Struck=false;
        V Scuff=V::ZeroVector;
        double ScuffSpeed=0.;
        bool Mortar=false;
    };
    FSidePress Flanks[]={{&Player},{&Rival},{&Scout}};
    auto LoadFlank=[](FCreature& G,V Contact,V Normal,double Lost,bool Broken) {
        const FTransform& SkinFrame=G.Hide->GetComponentTransform();
        const V Axis=SkinFrame.InverseTransformVectorNoScale(-Normal);
        const V Mid(0,0,1.02);
        const V ToSurface=SkinFrame.InverseTransformPosition(Contact)-Mid;
        const V Patch=Mid+ToSurface.GetSafeNormal(.07,Axis)*.9;
        G.Tissue.Strike(Patch,Axis,FMath::Min(Broken?21.:15.8,Lost*.014));
        return Patch;
    };
    FLampDebris FreedLamps;
    TArray<UPrimitiveComponent*,TInlineAllocator<2>> FreedCanopies;
    TArray<TPair<UPrimitiveComponent*,V>,TInlineAllocator<2>> TornBays;
    TArray<UPrimitiveComponent*,TInlineAllocator<2>> FreedBrackets;
    for(int Report=0;Report<Pending.Num();++Report) {
        auto& [M,H,J,Approach,CrushJ,PressFold,LandingPads,Descent,ContactLoad]=Pending[Report];
        auto* Part=Parts.Find(M);
        if(!IsValid(M)) continue;
        // Contacts already groups the manifold per opposing body and
        // solver step. A second bearing can still load an unbroken web.
        // Keep the first strike's effects and damage to its target single.
        const bool LaterBlow=Used.Contains(M);
        const bool LoadedBed=Part&&Part->Kind==FPart::Loose&&BrickJoints.Contains(M);
        if(LaterBlow&&(!Part||Part->Kind!=FPart::Loose||Approach<=0.||
            ((Part->BendLimit==DBL_MAX||!Part->Masonry())&&!Displays.Contains(M)&&!LoadedBed))) continue;
        if(ContactLoad.BuckleN>0.) {
            // The opposed edge loads were already solved. Open a crack
            // across the span with no additional kick or impact work.
            if(!Part||Part->Kind!=FPart::Loose||!Part->Glazing()) continue;
            FPart Sheet=*Part;
            Sheet.Center=M->GetComponentLocation();
            Sheet.Angle=M->GetComponentRotation();
            Sheet.Scars.Reset();
            // The opposed pair supplies a direction even at zero lever.
            // Bisect the live pane through its centroid across that axis.
            const V Hub=M->GetCenterOfMass();
            const V Local=Sheet.Angle.UnrotateVector(Hub-Sheet.Center)+.5*Sheet.Size;
            const V Load=Sheet.Angle.UnrotateVector(H.ImpactNormal);
            const FVector2D Mid(Local.Y,Local.Z);
            const FVector2D Along=FMath::Abs(Load.Y)>FMath::Abs(Load.Z)?FVector2D(1.,0.):FVector2D(0.,1.);
            const auto Leaves=Sheet.Cells({Mid-Along,Mid+Along});
            if(Leaves.Num()!=2||Leaves[0].Kilograms()<=.08||Leaves[1].Kilograms()<=.08) continue;
            const V Travel=M->GetPhysicsLinearVelocity(),Turn=M->GetPhysicsAngularVelocityInRadians();
            ReleasePieces(M,Sheet,H,Leaves,Travel,Turn,0.,{});
            Eject(Hub,Travel,1,ESpall::Glass,Sheet.Angle.Vector()*(.5*Sheet.Size.X));
            Used.Add(M);
            Dirty=true;
            if(Review||Stress) UE_LOG(LogTemp,Display,TEXT("Pane buckled frame %d load %.2f N at %s"),
                Frame-48,ContactLoad.BuckleN,*Hub.ToCompactString());
            continue;
        }
        if(CrushJ>0.) {
            if(Part) CrushProduct(CastChecked<Skin>(M),*Part,H.ImpactNormal,CrushJ,PressFold);
            continue;
        }
        // Either side of the solved pair may arrive first. Resolve the
        // bracket before the shoulder uses the static stopping impulse.
        FCreature* Landed=Animal(M);
        auto* FittingBody=Landed?H.GetComponent():M;
        const auto* FittingPart=Landed?Parts.Find(FittingBody):Part;
        if(FittingPart&&FittingPart->Kind==FPart::Prop&&FittingPart->CanopyFitting()&&
           IsValid(FittingBody)&&!Used.Contains(FittingBody)) {
            // The centre of pressure sets the bending moment at the
            // fasteners. Keep opposing loads separate. On release
            // restore all components of the lost impulse, including
            // lateral speed on a glancing blow to a diagonal brace.
            double Total[2]{};
            V Moment[2]{};
            for(const auto& Load:Pending) if(Load.Object==FittingBody) {
                const int Face=Load.Impulse.Z>0.;
                const double Push=FMath::Abs(Load.Impulse.Z);
                Total[Face]+=Push;
                Moment[Face]+=Load.Hit.ImpactPoint*Push;
            }
            for(int Face=0;Face<2;Face++) if(Total[Face]>0.) {
                const double Down=(Face?-1.:1.)*Total[Face]/FMath::Max(.0001,double(Dt));
                const V At=Moment[Face]/Total[Face];
                if(Review&&Down>5000.) UE_LOG(LogTemp,Display,TEXT("Canvas bearing %.3f %.1f N from %s at %s"),
                    Time,Down*.01,*GetNameSafe(Landed?M:H.GetComponent()),*At.ToCompactString());
                if(!LoadCanopy(FittingBody,At,Down)) continue;
                FreedCanopies.Add(FittingBody);
                double SeamWork=Tune.CanvasTear;
                V TearAt=V::ZeroVector;
                for(const auto& Load:Pending) if(Load.Object==FittingBody) {
                    auto* Striker=Load.Hit.GetComponent();
                    const double Kept=ReleaseFixture(FittingBody,Striker,Load.Hit.ImpactPoint,Load.Impulse);
                    if(!FittingPart->FabricCanopy()||Load.Approach<=0.||!IsValid(Striker)) continue;
                    const auto* SeamDriver=Striker->GetBodyInstance();
                    if(!SeamDriver||!SeamDriver->IsInstanceSimulatingPhysics()) continue;
                    // Bound each independent strike by the kinetic energy
                    // available at the point, after the bracket refund.
                    const double Arrest=FMath::Abs(Load.Impulse|Load.Hit.ImpactNormal)*Kept;
                    const double OtherKg=PointMass(*SeamDriver,Load.Hit.ImpactPoint,Load.Hit.ImpactNormal);
                    const double ClothKg=PointMass(FittingBody->BodyInstance,Load.Hit.ImpactPoint,Load.Hit.ImpactNormal);
                    if(!(OtherKg>0.&&ClothKg>0.)) continue;
                    const double Budget=Load.Approach*OtherKg*ClothKg/(OtherKg+ClothKg);
                    const double Work=.00005*FMath::Min(Arrest,Budget)*Load.Approach;
                    if(Work>SeamWork) {SeamWork=Work;TearAt=Load.Hit.ImpactPoint;}
                }
                if(SeamWork>Tune.CanvasTear) TornBays.Emplace(FittingBody,TearAt);
                break;
            }
            Used.Add(FittingBody);
            if(!Landed) continue;
        }
        // Both sides received this impulse in Chaos. Processing one side
        // may already have destroyed its component. Its opposite still
        // has to absorb its own share of the impact.
        const bool Gone=!IsValid(H.GetComponent());
        // A moving span gets its own report below. Against a fixed
        // bearing, only the paid normal arrest can start the release.
        auto SolvedImpact=[&](V Arrival,float Damage,double StrikerKg,UPrimitiveComponent* Striker=nullptr) {
            const auto* Receiver=Parts.Find(H.GetComponent());
            if(Receiver&&Receiver->Kind==FPart::FallingSpan) return;
            if(Receiver&&Receiver->AttachedSpan()) {
                if(StrikerKg<=0.) return;
                const double Lost=FMath::Min(Approach,FMath::Abs(J|H.ImpactNormal)/StrikerKg);
                if(Lost<=0.) return;
                const double Offered=Arrival.Size();
                // A sustained load can add impulse after approach stops.
                // Keep only the work of the arrest that reached this beam.
                if(Receiver->GroundGirder()&&Lost<Offered) Damage*=FMath::Square(Lost/Offered);
                Arrival=-H.ImpactNormal*FMath::Min(Lost,Offered);
            }
            Impact(H,Arrival,Damage,StrikerKg,Striker);
        };
        const bool Vehicle=Coachwork.Contains(M);
        if(Gone&&!Vehicle&&(!Part||(Part->Kind!=FPart::Loose&&Part->Kind!=FPart::FallingSpan))) continue;
        if(Landed) {
            // ReleaseFixture has already paid both rigid bodies. Only
            // the part the panel kept can twist or injure the animal.
            if(FreedCanopies.Contains(H.GetComponent()))
                J*=RetainedShare(H.GetComponent(),M,H.ImpactPoint,J);
            // Both reports of a solved pair share Chaos's impulse. The
            // normal already points into the body receiving this report.
            if((J|H.ImpactNormal)<.0) J=-J;
            // A cross-street line is a flexible support whether it is
            // struck by the belly or pulled by the adhesive pad. Chaos
            // has already delivered the impulse of a rigid obstacle.
            // When the clips tear, return the part they cannot carry.
            const double Step=FMath::Max(.0001,double(Dt));
            if(PullWire(H.GetComponent(),H.Item,-J/Step)) {
                const V Excess=J-J.GetClampedToMaxSize(Tune.CableLimit*100000.*Step);
                M->AddImpulseAtLocation(-Excess,H.ImpactPoint);
                J-=Excess;
            }
            // The solver has stopped the animal against a fixed light.
            // Pay for the socket once, then match the velocity of the
            // struck point on the moving section, including rotation.
            double Through=1.;
            bool PaidSocket=false;
            if(const int* Id=SignalParts.Find({H.GetComponent(),H.Item})) {
                auto& Signal=Crossings[*Id];
                if(Signal.Lamp) {
                    const double Work=.00005*FMath::Square(J|H.ImpactNormal)/M->GetMass();
                    if(Work>160.) {
                        PaidSocket=true;
                        const double Force=Work/15000.;
                        const double Left=Signal.LoadSocket(H.ImpactPoint,Force,Tune.MastBreak);
                        Dirty=true;
                        if(Signal.Wear>=Tune.MastBreak) {
                            Through=FMath::Sqrt(Left/Force);
                            DisconnectSignal(Signal,true,false,V::ZeroVector,false,&FreedLamps);
                            if(TitanRun) UE_LOG(LogTemp,Display,TEXT("Streetlight released %.2f work %.1f J at %s"),
                                Time,Work,*H.ImpactPoint.ToCompactString());
                        }
                    }
                } else if(Signal.ArmBegin!=INDEX_NONE&&Signal.Slots.IndexOfByPredicate([&](const auto& Piece){
                    return Piece.Key==H.GetComponent()&&Piece.Value==H.Item;
                })>=Signal.ArmBegin) {
                    // Contacts combines manifolds per solver time. A stop
                    // against the same fixed instance can span substeps.
                    // Keep the line of action and each striker separate.
                    const V StopAxis=J.GetSafeNormal();
                    double PulseWeight=J.Size();
                    for(int i=Report+1;i<Pending.Num();++i) {
                        auto& Next=Pending[i];
                        if(!Next.Object) continue;
                        if(Next.Object!=M) break;
                        if(Next.Hit.GetComponent()!=H.GetComponent()||Next.Hit.Item!=H.Item) continue;
                        const V Pulse=(Next.Impulse|Next.Hit.ImpactNormal)<0.?-Next.Impulse:Next.Impulse;
                        if(!V::Coincident(StopAxis,Pulse.GetSafeNormal())) break;
                        const double Weight=Pulse.Size();
                        PulseWeight+=Weight;
                        H.Location=H.ImpactPoint=FMath::Lerp(V(H.ImpactPoint),V(Next.Hit.ImpactPoint),Weight/PulseWeight);
                        J+=Pulse;
                        Next.Object=nullptr;
                    }
                    const V PriorRate=Signal.AngularRate;
                    const auto Exchange=Signal.StrikeArm(H.ImpactPoint,-J,M->GetMass());
                    if(!Exchange.Refund.IsNearlyZero()) M->AddImpulseAtLocation(Exchange.Refund,H.ImpactPoint);
                    J+=Exchange.Refund;
                    if(Exchange.Work>160.) {
                        PaidSocket=true;
                        const double Left=Signal.LoadSocket(H.ImpactPoint,Exchange.Work/15000.,Tune.MastBreak);
                        Dirty=true;
                        if(Signal.Wear>=Tune.MastBreak) {
                            const FSocketRelease Shear{-J,PriorRate,15000.*Left};
                            DisconnectSignal(Signal,true,false,V::ZeroVector,false,nullptr,&Shear);
                        }
                    }
                    if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Signal strike %d returned %.2f work %.1f J"),
                        Frame-48,Exchange.Refund.Size(),Exchange.Work);
                }
            }
            if(!FreedLamps.IsEmpty()) if(auto* Loose=FreedLamps.FindRef({H.GetComponent(),H.Item})) {
                const double Share=ReleaseFixture(Loose,M,H.ImpactPoint,-J*Through);
                J*=1.-Through*(1.-Share);
            }
            double HeldFraction=0.;
            if(auto* Branch=SnapFork(H.GetComponent(),H.ImpactPoint,-J/Step,&HeldFraction)) {
                const double LooseShare=ReleaseFixture(Branch,M,H.ImpactPoint,-J*(1.-HeldFraction));
                const double Share=HeldFraction+(1.-HeldFraction)*LooseShare;
                if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Branch impulse %d arrest %.2f returned %.2f Ns"),
                    Frame-48,J.Size()*.01*Share,J.Size()*.01*(1.-Share));
                J*=Share;
            }
            const auto* Fixture=Parts.Find(H.GetComponent());
            // Later substeps in this batch were solved against the same
            // fixed bracket. Share their impulses at their own contacts.
            if(FreedBrackets.Contains(H.GetComponent()))
                J*=ReleaseFixture(H.GetComponent(),M,H.ImpactPoint,-J);
            else if(Fixture&&FBracketLoad::Supported(*Fixture)&&!Fixture->CanopyFitting()) {
                auto* Mount=H.GetComponent();
                const bool StopsBoom=Landed==&Player&&Mount->GetCollisionResponseToChannel(ECC_Camera)==ECR_Block;
                const double Pressure=J.Size()/FMath::Max(.0001,double(Dt));
                if(LoadCanopy(Mount,H.ImpactPoint,Pressure)) {
                    FreedBrackets.Add(Mount);
                    // Track the loaded face only when detachment removes
                    // the mount from the boom sweep. Larger fittings stay
                    // in the ordinary flank and obstruction tests.
                    if(StopsBoom&&Mount->GetCollisionResponseToChannel(ECC_Camera)==ECR_Ignore&&
                       !Targeting()&&!CameraLoad()&&Player.UsesPads()&&!Strand.Stuck&&Strand.Grip<=0.) {
                        const auto& ReleasedPose=Mount->GetComponentTransform();
                        ReleasedBracket.Bearing=Mount;
                        ReleasedBracket.Seat=ReleasedPose.InverseTransformPosition(H.ImpactPoint);
                        ReleasedBracket.Normal=ReleasedPose.InverseTransformVectorNoScale(H.ImpactNormal);
                        ReleasedBracket.LoadedAt=Time;
                        ReleasedBracket.LoadShare=1.;
                    }
                    const V Reaction=(J|H.ImpactNormal)>0.?-J:J;
                    const double Share=ReleaseFixture(Mount,M,H.ImpactPoint,Reaction);
                    if(TitanRun&&Fixture->ShopSign()) UE_LOG(LogTemp,Display,TEXT("Sign bracket released %.2f load %.1f N at %s"),
                        Time,Pressure*.01,*H.ImpactPoint.ToCompactString());
                    J*=Share;
                }
            }
            if((ControlRun||MasonryRun||TitanRun)&&Landed==&Player&&J.Size()>4400.) {
                const auto* Block=Parts.Find(H.GetComponent());
                // Compare the largest logged compressor impulse each frame separately from structural strikes.
                if(TitanRun&&!ProfileRun&&Block&&Block->Finish==TEXT("compressor")&&
                   (CompressorSight.Step!=Frame||J.SizeSquared()>CompressorJ2)) {
                    CompressorSight={Frame,H.ImpactPoint,H.ImpactNormal,H.Component,H.Item};
                    CompressorJ2=J.SizeSquared();
                }
                UE_LOG(LogTemp,Display,TEXT("Contact at %d with %s slot %d at %s impulse %s normal %s"),
                    Frame-48,Block?*Block->Finish:*GetNameSafe(H.GetComponent()),H.Item,
                    *H.ImpactPoint.ToCompactString(),*J.ToCompactString(),*H.ImpactNormal.ToCompactString());
            }
            if(SidewalkRun&&Landed==&Player) {
                auto* Obstacle=Parts.Find(H.GetComponent());
                if(Obstacle&&Obstacle->Kind==FPart::Timber) UE_LOG(LogTemp,Display,
                    TEXT("Player struck standing tree %.2f at %s, impulse %.1f Ns"),Time,*H.ImpactPoint.ToCompactString(),J.Size()*.01);
            }
            // The floor can bear an entire roof through the core. Keep
            // that reaction in Chaos. Only the closing stroke can swing
            // the heels, bruise the belly or strike the floor again.
            if(H.ImpactNormal.Z>=.51) J=J.GetClampedToMaxSize(M->GetMass()*Approach);
            const double Stop=FMath::Abs(J.Z)/FMath::Max(1.f,M->GetMass());
            // A second blow from the now loose branch or fixture still
            // turns an airborne animal. Apply the same sensitivity to
            // that measured impulse as to the initial yielding blow.
            const bool FeetClear=LandingPads.IsSet()?LandingPads.GetValue()==0:Landed->Plants.IsEmpty();
            const bool FreeFall=FeetClear&&!(Landed==&Player&&Strand.Climbing);
            const bool CoreStop=Landed->UsesPads()&&!Landed->Curl&&!Landed->Squeeze&&
                !(Landed==&Rival&&Counter.Turning())&&J.SizeSquared()>FMath::Square(M->GetMass()*FCreature::CoreStopSpeed(FreeFall||HeldFraction>0.));
            if(CoreStop) {
                auto& Rub=Flanks[Landed==&Player?0:Landed==&Rival?1:2];
                if(Approach>Rub.ScuffSpeed&&(IsPavement(H.GetComponent())||Buildings.Contains(H.GetComponent())||Fixture)) {
                    Rub.Scuff=H.ImpactPoint;
                    Rub.ScuffSpeed=Approach;
                    Rub.Mortar=Fixture&&Fixture->Kind==FPart::Loose&&Fixture->Masonry();
                }
                // Use the impulse remaining after a fastener or branch
                // yields. The core has already changed linear velocity.
                // A planted hand can move the centre of pressure well
                // away from the contact on the collision sphere.
                const V Change=J/M->GetMass();
                const double Radius=Landed->FreeRadius();
                V BalanceArm=H.ImpactPoint-Landed->Pos();
                V SupportArm=V::ZeroVector;
                double Total=0.;
                for(const auto& Leg:Landed->Plants) {
                    if(!Leg.Floor.IsValid()||Leg.Index<6||Leg.Index>=10) continue;
                    if(LandingPads.IsSet()&&!(LandingPads.GetValue()&(1<<Leg.Index))) continue;
                    const double Weight=FMath::Max(.0,Leg.Normal|Change)*Landed->PlantShare(Leg.Index);
                    Total+=Weight;
                    SupportArm+=(Leg.Point-Landed->Pos())*Weight;
                }
                if(Total>0.) BalanceArm=FMath::Lerp(BalanceArm,SupportArm/Total,.68);
                // The heavy shoulder girdle sits ahead of the sphere.
                const auto& Surface=Landed->Hide->GetComponentTransform();
                // The torso can hang sideways or head down. Use its
                // actual mass offset in flight, not the camera heading.
                BalanceArm-=Radius*(FreeFall?Surface.TransformVectorNoScale(V(.18,0.,.13)):
                    .18*Landed->Facing+.13*Up);
                // Use the physical sphere's moment about the impact
                // axis. m*r^2 is the inertia of a hoop and suppresses
                // much of the actual recoil. Chaos includes SpinInertia.
                const V Torque=BalanceArm^J;
                const V Axis=Torque.GetSafeNormal();
                const double Inertia=Axis|M->ScaleByMomentOfInertia(Axis);
                const V Twist=(Torque/FMath::Max(1.,Inertia)).GetClampedToMaxSize(6.6);
                Landed->TurnBody(Twist);
                if(FreeFall) {
                    // The struck girdle changes course with the core.
                    // The opposite girdle still carries the incoming
                    // velocity. Let the spine spring arrest this motion.
                    const V Offset=Surface.InverseTransformPosition(H.ImpactPoint)-Up;
                    const V Carry=Surface.InverseTransformVectorNoScale(-Change)/Radius;
                    const double Front=FMath::SmoothStep(-.56,.54,Offset.X);
                    Landed->HipRate+=(Carry*(Front*.94)).GetClampedToMaxSize(7.);
                    // TurnBody rolls and pitches the trunk. Apply yaw
                    // around the hanging shoulder so that it does not
                    // stay locked to the view through a sideways hit.
                    if(Landed==&Player) Strand.TurnRate.Z+=FMath::RadiansToDegrees(Twist.Z);
                }
                // The first yielding branches can slow a limb before
                // the main landing impulse. Propagate that local
                // compression from the hit, even on a glancing blow.
                // Larger stops and ordinary tread contacts are handled
                // by the landing and side-impact paths below.
                if(FeetClear&&Stop<242.&&
                    (H.ImpactNormal.Z>=.51||HeldFraction>0.)) {
                    const V ToHit=Surface.InverseTransformPosition(H.ImpactPoint)-Up;
                    const V Direction=Surface.InverseTransformVectorNoScale(-Change.GetSafeNormal());
                    const V Patch=Up+ToHit.GetSafeNormal(1.e-6,Direction)*.86;
                    Landed->Tissue.Strike(Patch,Direction,FMath::Min(7.5,Change.Size()/Radius*2.7));
                }
                const double SwingSpeed=Landed->SwingFeet(LoadScan(Landed->Anatomy)[0],-Change,-Twist.Z,Time,false);
                if(H.ImpactNormal.Z>.51&&Stop>245.) {
                    const V Carry=Flat(M->GetPhysicsLinearVelocity()-Change);
                    const V Tip=Twist^Up;
                    Landed->CatchStep(Carry+Tip*(Radius*.58)+Up*Stop);
                }
                if((ControlRun||MasonryRun)&&Landed==&Player) UE_LOG(LogTemp,Display,TEXT("Impact rotation %d change %.2f omega %.2f free heel %.2f supports %d"),
                    Frame-48,Change.Size(),Twist.Size(),SwingSpeed,Landed->Plants.Num());
            }
            if(Landed->Curl>.38f&&FMath::Abs(H.ImpactNormal.Z)<.46) {
                const V Out=Dir(H.ImpactNormal);
                const double SpeedLost=FMath::Abs(J|Out)/FMath::Max(1.f,M->GetMass());
                if(SpeedLost>307.) {
                    const V Axis=Landed->Hide->GetComponentQuat().UnrotateVector(-Out);
                    Landed->Tissue.Strike(Up+Axis*.86,Axis,FMath::Min(21.,SpeedLost*.014));
                    Landed->Load=FMath::Max(Landed->Load,.83f);
                    // Chaos has already exchanged momentum with a car.
                    // Its own contact below pays for the crush once.
                    if(!Coachwork.Contains(H.GetComponent())) {
                        M->AddImpulse(Out*(FMath::Min(1290.,SpeedLost)*Landed->Curl*.58),NAME_None,true);
                        const double Work=.5*M->GetMass()*FMath::Square(SpeedLost*.01);
                        // The core can still rebound. The opposite
                        // report owns all work on the moving mortar.
                        if(!PaidSocket&&!BrickJoints.Contains(H.GetComponent()))
                            SolvedImpact(-Out*SpeedLost,FMath::Min(1.38,Work/15000.),M->GetMass());
                    }
                    Used.Add(M);
                    Sound(TEXT("land1"),H.ImpactPoint);
                    continue;
                }
            }
            // The solver has already changed the core's velocity. Even
            // when the wall breaks, apply the arrest to the same patch
            // of flesh and give the planted legs one chance to brace.
            if(FMath::Abs(H.ImpactNormal.Z)<.46) {
                const double SpeedLost=FMath::Abs(J|H.ImpactNormal)/FMath::Max(1.f,M->GetMass());
                const double Work=.5*M->GetMass()*FMath::Square(SpeedLost*.01);
                const double Threshold=Landed->Form==2?9200.:double(Tune.CrushWork);
                auto* Obstacle=H.GetComponent();
                // A fixed surface can arrest the planted stride without
                // breaking. Carry the same resolved stop from the swinging
                // limbs to the shoulder and hips before a recovery step.
                const bool TreadStop=CoreStop&&!Landed->Plants.IsEmpty();
                // A drive under rubble can take the brittle cover off a
                // support without crushing its centre. Static loads can
                // produce a large solver impulse without any closing work.
                const bool Cramped=Landed->Squeeze>0.f||Landed->Trapped;
                const auto* Pier=Cramped&&Approach>0.&&Work<=Threshold?Parts.Find(Obstacle):nullptr;
                // A punched body can crack a pane below the running shoulder
                // threshold. Charge only the part of its kick stopped here.
                const bool Blunt=ContactLoad.BluntSpeed>0.&&Work<=Threshold;
                double DriveSpeed=Pier?FMath::Min(SpeedLost,Approach):SpeedLost;
                auto& Bearing=Landed->BluntStop;
                if(Blunt) {
                    DriveSpeed=0.;
                    // A body already against the wall sheds the punch over
                    // several solves. Count only new delivery into one face.
                    if(Bearing.Strike!=ContactLoad.BluntStrike) {
                        Bearing={};
                        Bearing.Strike=ContactLoad.BluntStrike;
                    }
                    if(!Bearing.Spent&&Obstacle&&Approach>0.&&SpeedLost>0.) {
                        const double Kg=FMath::Max(1.f,M->GetMass());
                        const bool Continuous=Bearing.Step!=INDEX_NONE&&Frame<=Bearing.Step+1&&
                            Bearing.Face.Get()==Obstacle&&Bearing.Item==H.Item&&(Bearing.Normal|H.ImpactNormal)>.999;
                        // Different faces cannot pool impulse. A stronger stop
                        // may replace a light brush, even in the same solve.
                        // Repeated reports of one delivery only compete.
                        const double Prior=Continuous&&ContactLoad.BluntPaid>Bearing.Paid?Bearing.Impulse:0.;
                        const double Candidate=FMath::Min(Kg*ContactLoad.BluntSpeed,
                            Prior+Kg*FMath::Min(SpeedLost,Approach));
                        if(Candidate>Bearing.Impulse||Frame>Bearing.Step+1) {
                            Bearing.Face=Obstacle;
                            Bearing.Item=H.Item;
                            Bearing.Normal=H.ImpactNormal;
                            Bearing.Step=Frame;
                            Bearing.Impulse=Candidate;
                            Bearing.Paid=ContactLoad.BluntPaid;
                            DriveSpeed=Candidate/Kg;
                        }
                    }
                }
                const double DriveWork=(Blunt||Pier)?.00005*M->GetMass()*DriveSpeed*DriveSpeed:Work;
                if(ControlRun&&Blunt) UE_LOG(LogTemp,Display,
                    TEXT("Blunt bearing %.3f #%u normal %.1f kg cm/s approach %.1f paid %.1f stop %.1f cm/s work %.1f J"),
                    Time,ContactLoad.BluntStrike,FMath::Abs(J|H.ImpactNormal),Approach,ContactLoad.BluntSpeed,
                    DriveSpeed,DriveWork);
                // Chipping is an immediate effect. A wall also accumulates wear from
                // repeated hard stops. Let the full drive arrive before spending a
                // sub-chip stop so a partially delivered punch is never counted twice.
                const bool Slam=Blunt&&(SlamForce(DriveWork)>=SlamYield(Parts.Find(Obstacle))||
                    (ContactLoad.BluntPaid>=1.&&FContact::StopsThrow(DriveSpeed,DriveWork)));
                if((ControlRun||Review)&&Blunt) UE_LOG(LogTemp,Display,
                    TEXT("Bearing transfer %.3f #%u member %s item %d delivered %.5f force %.5f yield %.5f slam %d"),
                    Time,ContactLoad.BluntStrike,*GetNameSafe(Obstacle),H.Item,ContactLoad.BluntPaid,
                    SlamForce(DriveWork),SlamYield(Parts.Find(Obstacle)),int(Slam));
                const double CoverLimit=20400.;
                const bool Spall=Pier&&(Pier->Kind==FPart::Column||Pier->Kind==FPart::Pier)&&
                    DriveWork>CoverLimit*Tune.ChipThreshold(*Pier);
                const bool SteadyPress=SpeedLost>0.&&!Cramped&&!Landed->Curl&&Landed->UsesPads()&&
                    (Approach>0.||!Landed->Plants.IsEmpty())&&!(Landed==&Rival&&Counter.Turning());
                const bool FixedSurface=(Work>Threshold||Slam||TreadStop||Spall||SteadyPress)&&Obstacle&&!Obstacle->IsSimulatingPhysics()&&
                    (Buildings.Contains(Obstacle)||Parts.Contains(Obstacle));
                const bool Crush=(Work>Threshold||Slam||Spall)&&FixedSurface;
                const bool SideTransfer=TreadStop&&FixedSurface;
                const bool Brace=SpeedLost>179.&&Landed->Curl<=.38f&&
                    Obstacle!=Player.Body&&Obstacle!=Rival.Body&&Obstacle!=Scout.Body;
                auto& Flank=Flanks[Landed==&Player?0:Landed==&Rival?1:2];
                if(Crush||Brace||SideTransfer) {
                    Flank.Struck=true;
                    const V Recoil=H.ImpactNormal*SpeedLost;
                    const V Patch=LoadFlank(*Landed,H.ImpactPoint,H.ImpactNormal,SpeedLost,Crush);
                    const double Arrest=FMath::SmoothStep(179.,928.,SpeedLost);
                    Landed->Load=FMath::Max(Landed->Load,Crush?.89f:float(.67*Arrest));
                    if(Brace||SideTransfer) {
                        if(Brace) Landed->CatchStep(Recoil);
                        if(Landed->UsesPads()&&!Landed->Plants.IsEmpty()) {
                            const double Back=FMath::Max(0.,-(Recoil|Landed->Facing));
                            Landed->HipRate.X=FMath::Max(-13.,Landed->HipRate.X-.78*Back/Landed->FreeRadius());
                            // A side stop catches the ribs first. Let
                            // the planted hips carry their lateral speed
                            // until the regular spine spring arrests it.
                            const double Across=Recoil|(Up^Landed->Facing);
                            Landed->HipRate.Y-=FMath::Clamp(Across/Landed->FreeRadius(),-7.,7.);
                        }
                        if(Landed==&Player) Shake=FMath::Max(Shake,float(.117*Arrest));
                    }
                    if(SpeedLost>518.&&!Crush) Sound(TEXT("land1"),H.ImpactPoint,.58f);
                    if((SidewalkRun||TitanRun)&&Landed==&Player) UE_LOG(LogTemp,Display,
                        TEXT("Shoulder load %.2f arrest %.1f cm/s, %.3f yield at %s hip %.3f %.3f"),
                        Time,SpeedLost,Arrest,*Patch.ToCompactString(),Landed->HipRate.X,Landed->HipRate.Y);
                } else if(SteadyPress&&FixedSurface) {
                    Flank.Centre+=H.ImpactPoint*SpeedLost;
                    Flank.Reaction+=H.ImpactNormal*SpeedLost;
                    Flank.Incoming+=H.ImpactNormal*FMath::Clamp(Approach,0.,SpeedLost);
                    Flank.Weight+=SpeedLost;
                }
                if(Crush) {
                    if(ContactLoad.BluntSpeed>0.) {
                        Bearing.Strike=ContactLoad.BluntStrike;
                        Bearing.Spent=true; // The ordinary crush also spends this strike.
                    }
                    if(TitanRun) {
                        const auto* Struck=Parts.Find(H.GetComponent());
                        const auto* Grouped=Buildings.Find(H.GetComponent());
                        const bool Structure=Struck?(Struck->Kind==FPart::Wall||Struck->Kind==FPart::Column||
                            Struck->Kind==FPart::Pier||Struck->Kind==FPart::Post):
                            Grouped&&Grouped->Contains(H.Item)&&
                            (H.GetComponent()==CementTrim||!Sites[Grouped->FindChecked(H.Item)].Open);
                        if(Structure&&Landed==&Player&&!ProfileRun&&ShoulderSight.Step!=Frame)
                            ShoulderSight={Frame,H.ImpactPoint,H.ImpactNormal,H.Component,H.Item,
                                Struck?Struck->Site:Grouped->FindChecked(H.Item)};
                        UE_LOG(LogTemp,Display,TEXT("Shoulder contact %.2f %s %s work %.1f J at %s"),Time,
                            Structure?TEXT("structure"):TEXT("fixture"),Struck?*Struck->Finish:*GetNameSafe(H.GetComponent()),
                            Work,*H.ImpactPoint.ToCompactString());
                    }
                    const float Damage=Slam?float(SlamForce(DriveWork)):BodyForce(DriveWork,M->GetMass(),Tune);
                    if(Slam&&(ControlRun||Review)) UE_LOG(LogTemp,Display,
                        TEXT("Blunt wall %.3f stop %.1f cm/s work %.1f J at %s"),
                        Time,DriveSpeed,DriveWork,*H.ImpactPoint.ToCompactString());
                    SolvedImpact(-H.ImpactNormal*DriveSpeed,Damage,M->GetMass(),M);
                    Sound(TEXT("land1"),H.ImpactPoint);
                    Used.Add(M);
                    continue;
                }
            }
            if(H.ImpactNormal.Z<-.47) {
                auto* Above=Parts.Find(H.GetComponent());
                if(Above&&(Above->Kind==FPart::FallingSpan||Above->Kind==FPart::Loose)) {
                    // This is the impulse measured on the small body. A
                    // heavy span may hardly slow down while crushing it.
                    double StressLevel=FMath::Clamp((Stop-80.)/720.,0.,1.);
                    Landed->Pressure=FMath::Max(Landed->Pressure,float(StressLevel));
                    if(Stop>143) Landed->Tissue.Strike(Up*1.86,Up,4.+13.*StressLevel);
                    if(Stop>360&&Landed->Stun<=0) {
                        Used.Add(M);
                        Hurt(*Landed,FMath::Min(34.,(Stop-360.)*.045),-Up*FMath::Min(610.,Stop),H.ImpactPoint,true);
                    }
                }
                continue;
            }
            if(H.ImpactNormal.Z<.51) continue;
            // A kerb can arrest most of a fall before the road finishes
            // the stop. Brace for that work without increasing damage.
            const double PaidFall=Descent.WorkSpeed(Stop);
            const double CatchSpeed=FMath::Max(Stop,PaidFall);
            if(CatchSpeed>=242.&&(Landed->UsesPads()||Landed->Form==2)) {
                // How far would the limbs travel if they had to absorb
                // this vertical velocity under the street's gravity?
                // A drop through half a body radius needs a visible brace.
                const double Drop=.5*CatchSpeed*CatchSpeed/(Tune.Gravity*Landed->FreeRadius());
                const double Stroke=FMath::Sqrt(FMath::Clamp(Drop/1.82,0.,1.));
                const float Yield=float(.14+.39*Stroke);
                Landed->LandingLoad=FMath::Max(Landed->LandingLoad,Yield);
                // The underside can hit an exposed ramp before a paw plants
                // on the road. Do not spend the same film twice in one step.
                if(Wet>.27&&FreeFall&&PaidFall>=242.&&J.Z>0.&&IsPavement(H.GetComponent())&&
                   !Impacts.ContainsByPredicate([&](const FSplash& D) {
                       return D.Age==0.f&&D.Kick>0.f&&V::DistSquared(D.At,H.ImpactPoint)<=FMath::Square(double(D.Radius));
                   })) {
                    const V WetArrival(Descent.ArrivalXY.X,Descent.ArrivalXY.Y,Descent.BeforeZ);
                    const V WetDrive=Flat(V::VectorPlaneProject(WetArrival,H.ImpactNormal));
                    const double WetNormal=FMath::Clamp(-(WetArrival|H.ImpactNormal),0.,PaidFall);
                    WetStep({H.GetComponent(),H.ImpactPoint,H.ImpactNormal,INDEX_NONE,H.Item},
                        WetDrive-Up*WetNormal,Landed->FreeRadius(),Landed->PhysicalMass());
                }
                if(CounterRun&&Landed==&Rival)
                    UE_LOG(LogTemp,Display,TEXT("Landing arrest %.3f speed %.1f cm/s drop %.2f radii load %.3f"),Time,CatchSpeed,Drop,Yield);
            }
            if(Stop<242.) continue;
            Landed->Load=FMath::Max(Landed->Load,float(FMath::Clamp((Stop-185.)/655.,0.,1.)));
            // Without a planted pad, the body's actual point of impact
            // carries the reaction. Transfer the existing wave there,
            // in the frame of the tilted torso, before the next pose.
            V PatchAxis=-Up,PatchRay=-Up;
            if(FreeFall&&Landed->UsesPads()&&!Landed->Curl&&!Landed->Squeeze&&H.GetComponent()->IsSimulatingPhysics()) {
                const auto& Surface=Landed->Hide->GetComponentTransform();
                PatchAxis=Surface.InverseTransformVectorNoScale(-H.ImpactNormal);
                PatchRay=Surface.InverseTransformVectorNoScale(H.ImpactPoint-Landed->Pos()).GetSafeNormal(1.e-6,PatchAxis);
            }
            if(Stop<805) {
                Landed->Tissue.Strike(Up+PatchRay*.76,PatchAxis,Stop*.014);
                Used.Add(M);
                continue;
            }
            Used.Add(M);
            // The impulse measures the relative velocity lost on this
            // particular landing, including a yielding vehicle or a jump.
            double SpeedLoss=Stop*(Landed->Form==1?.68:Landed->Form==0?.86:1.);
            if(Landed->Form==2) {
                // A bent strut absorbs some of the impact. A missing foot
                // or one which never reached the ground cannot cushion it.
                double Absorbed=0.;
                for(const auto& Leg:Landed->Plants) {
                    if(!Leg.Floor.IsValid()||Leg.Normal.Z<.51) continue;
                    const double Stroke=FMath::Clamp(1.71*Landed->Radius()-Landed->Pos().Z+Leg.Point.Z,0.,Landed->Radius()*.72);
                    Absorbed+=Stroke*Leg.Normal.Z*1.14;
                }
                const double Taken=FMath::Min(Stop*.24,Absorbed);
                SpeedLoss-=Taken;
                // The extending tripod damps upward recoil with its
                // remaining stroke. Never counteract a deliberate vault.
                const double Rebound=FMath::Max(0.,M->GetPhysicsLinearVelocity().Z);
                if(Landed->Preload<=0.&&Rebound>0.)
                    M->AddImpulse(-Up*FMath::Min(Taken,Rebound),NAME_None,true);
            }
            // Animate integrates the change of velocity once on the
            // solved body. Only the local belly wave originates here.
            Landed->Tissue.Strike(Up+PatchRay*.88,PatchAxis,FMath::Min(17.,SpeedLoss*.016));
            double Work=.5*M->GetMass()*FMath::Square(Stop*.01);
            if(SpeedLoss>1350) Hurt(*Landed,FMath::Min(41.,(SpeedLoss-1350)*.043),Up*174,H.ImpactPoint,true);
            if(!PaidSocket&&Work>9200&&!Coachwork.Contains(H.GetComponent())&&!BrickJoints.Contains(H.GetComponent())&&
                H.GetComponent()!=Player.Body&&H.GetComponent()!=Rival.Body&&H.GetComponent()!=Scout.Body)
                SolvedImpact(-H.ImpactNormal*(J.Size()/M->GetMass()),BodyForce(Work,M->GetMass(),Tune),M->GetMass(),M);
            if(Landed==&Player) Shake=FMath::Min(.32,Work/104000.);
            Sound(TEXT("land1"),H.ImpactPoint);
            continue;
        }
        bool Body=false;
        if(!Part&&(Buildings.Contains(H.GetComponent())||Parts.Contains(H.GetComponent())))
            for(auto& Human:Crowd) {
                const int Limb=Human.Bones.IndexOfByKey(M);
                if(Limb==INDEX_NONE) continue;
                Body=true;
                const double ForceSpeed=FMath::Abs(J|H.ImpactNormal)/FMath::Max(1.f,M->GetMass());
                const double SpeedLost=LimbArrest(ForceSpeed,Approach);
                if(Review&&ForceSpeed>180.) UE_LOG(LogTemp,Display,
                    TEXT("Limb hit %.3f id %d bone %d impulse speed %.1f closing %.1f arrest %.1f depth %.1f on %s at %s"),
                    Time,int(&Human-Crowd.GetData()),Limb,ForceSpeed,Approach,
                    SpeedLost,H.PenetrationDepth,
                    *GetNameSafe(H.GetComponent()),*H.ImpactPoint.ToCompactString());
                if(SpeedLost>694.) Injure(Human,H.ImpactNormal*FMath::Min(1700.,SpeedLost*.72),H.ImpactPoint);
                break;
            }
        if(!Part&&!Body&&!Vehicle) continue;
        if(Vehicle) {
            // The door absorbs local contact work even when a light
            // attacker barely moves the chassis. The impulse has already
            // moved both bodies. Convert the lost work to a yield speed
            // for the cage only. Sustained static weight has no closing speed.
            const double BodyKg=FMath::Max(1.f,M->GetMass());
            // Only the adjacent frame bays engage in a short fold.
            // Cap their combined length at two body widths. A longer
            // wheelbase still resists the impulse with its full mass,
            // without making the same sheet of steel harder to crush.
            const FCoachwork& Cage=Coachwork.FindChecked(M);
            const double LocalKg=BodyKg*FMath::Min(1.,2.*Cage.Extent.Y/Cage.Extent.X);
            const double WorkSpeed=FMath::Sqrt(FMath::Abs(J|H.ImpactNormal)*Approach/LocalKg);
            if(Review&&WorkSpeed>Tune.CarYield) UE_LOG(LogTemp,Display,
                TEXT("Frame work %.3f %s kg %.1f local %.1f work %.1f J at %s"),
                Time,*Cage.Model,BodyKg,LocalKg,.00005*LocalKg*WorkSpeed*WorkSpeed,
                *M->GetComponentTransform().InverseTransformPosition(H.ImpactPoint).ToCompactString());
            VehicleContact(M,H.ImpactPoint,J.GetSafeNormal()*(BodyKg*WorkSpeed));
            if(Gone) continue;
            if(J.Size()<68.*325) continue;
            if(!Parts.Contains(H.GetComponent())&&!Buildings.Contains(H.GetComponent())) continue;
        }
        if(Body&&Parts.Contains(H.GetComponent())&&Parts[H.GetComponent()].Kind!=FPart::Wall) continue;
        const double Kg=FMath::Max(.08f,M->GetMass());
        if(Part&&Part->Kind==FPart::Meat&&J.Size()/Kg>105)
            LoadTissue(M,H.ImpactPoint,-H.ImpactNormal,FMath::Min(15.,J.Size()*.027/Kg));
        const bool Launched=ClearedLaunch(M)&&H.GetComponent()!=Player.Body;
        auto SpendThrow=[&]() {
            UE_LOG(LogTemp,Display,TEXT("Projectile struck %s after %.1f cm at %s"),*GetNameSafe(H.GetComponent()),V::Dist(LaunchPoint,M->GetComponentLocation()),*H.ImpactPoint.ToCompactString());
            if(Breach&&ReleaseView.Piece.Get()==M)
                UE_LOG(LogTemp,Display,TEXT("Throw spent %d receiver %u point %.4f %.4f %.4f"),
                    Frame,H.GetComponent()?H.GetComponent()->GetUniqueID():0u,
                    H.ImpactPoint.X,H.ImpactPoint.Y,H.ImpactPoint.Z);
            if(ReleaseView.Piece.Get()==M) {
                ReleaseView.HitAt=Time;
                ReleaseView.Contact=H.ImpactPoint;
            }
            LaunchedDebris=nullptr;
        };
        // A static roof load can dwarf the cabinet's own weight. Only a
        // change of speed during impact can throw goods off the shelf.
        if(Approach>0.) if(auto* Stock=Displays.Find(M)) {
            const double WorkJ=Pending[Report].ClosingWork();
            if(WorkJ>=Tune.CaseCrush&&Part&&Part->Kind==FPart::Loose) {
                if(Stress||Review) UE_LOG(LogTemp,Display,TEXT("Cabinet crush %.3f at %s work %.0f J"),Time,*H.ImpactPoint.ToCompactString(),WorkJ);
                Used.Add(M);
                if(Launched&&!LaterBlow) SpendThrow();
                Dismantle(M,H,V::ZeroVector,WorkJ-Tune.CaseCrush);
                continue;
            }
            const double Arrest=FMath::Min(Approach,J.Size()/Kg);
            if(Arrest>Stock->Shock) {Stock->Shock=Arrest;Stock->Contact=H.ImpactPoint;}
            // After the first arrest only the case itself can still
            // yield. Each stop must tear it on its own. ShiftStock
            // uses one peak shock, never a second hit on the fixture.
            if(LaterBlow) continue;
        }
        // Keep the outside view through nearby aftershocks. Only a
        // moving wall or heavy loose slab can extend a live shot.
        if(!LaterBlow&&OutsideFall&&Time<FallUntil&&Part&&(Part->Kind==FPart::FallingSpan||Part->Kind==FPart::Loose)&&
           Kg>185.&&J.SizeSquared()*.00005>23000.*Kg&&V::DistSquared2D(H.ImpactPoint,FallCenter)<1900.*1900.) {
            FallUntil=FMath::Max(FallUntil,FMath::Min(FallStart+6.25f,Time+.89f));
        }
        // Project the live section on the road. Its enclosing box gives
        // an upper bound even for a chipped slab or a curved shell.
        auto BedProjection=[&]() {
            const V Axis=M->GetComponentQuat().UnrotateVector(Up).GetAbs();
            const V Span=M->CalcBounds(FTransform::Identity).BoxExtent*M->GetComponentScale().GetAbs()*2.;
            return Axis.X*Span.Y*Span.Z+Axis.Y*Span.Z*Span.X+Axis.Z*Span.X*Span.Y;
        };
        if(Part&&Part->Kind==FPart::FallingSpan) {
            // Several contacts across a long span share its stopping impulse.
            // Account for their combined effect, including leverage at the ends.
            const double DV=J.Size()/Kg;
            const double Shock=BendSpan(M,*Part,H,DV,Approach);
            if(Part->Wear>=1.f) {
                Used.Add(M);
                V Outward=Dir(H.ImpactPoint-Sites[Part->Site].Center);
                const double Lift=1.-FMath::SmoothStep(166.,641.,H.ImpactPoint.Z);
                Plume(H.ImpactPoint+Up*46,Outward*(218+302*Lift)+Up*89,176+219*Lift);
                const V FallingSpeed=M->GetPhysicsLinearVelocity();
                if(H.ImpactPoint.Z<490&&J.Size()>265000) {
                    const V SprayOut=Outward*413+Up*120;
                    Plume(H.ImpactPoint+Up*80,SprayOut,485);
                    Eject(H.ImpactPoint+H.ImpactNormal*5+Up*17,SprayOut*.71,24,Part->Spall());
                }
                if(H.ImpactPoint.Z<122&&J.Size()>425000) {
                    ImpactFront(H.ImpactPoint,J.Size(),H.ImpactNormal.Z,Kg,BedProjection());
                    if(H.GetComponent()==Asphalt&&J.Size()>1490000)
                        Crater(H.Item,H.ImpactPoint,FallingSpeed,FMath::Min(49400.,.00005*FMath::Abs(J|H.ImpactNormal)*Approach));
                }
                const double Broken=FPlatformTime::Seconds();
                Shatter(M,FallingSpeed,DV,&H,Part->Deck()?0.:Approach);
                if(Stress) {Cost.Fracture+=FPlatformTime::Seconds()-Broken;Cost.Spans++;}
            } else if(ShedPanes(M,*Part,H,Shock)) Used.Add(M);
            continue;
        }
        V Speed=-H.ImpactNormal*FMath::Min(2500.,J.Size()/Kg);
        // A squeezed member can carry weight through its other end.
        // Only the closing normal arrest can do fresh bending work.
        if(LaterBlow||Gone) Speed=Speed.GetClampedToMaxSize(FMath::Min(Approach,FMath::Abs(J|H.ImpactNormal)/Kg));
        if(Review&&H.GetComponent()==Player.Body&&J.Size()>200.) UE_LOG(LogTemp,Display,
            TEXT("Debris contact %.3f %s kg %.2f impulse %s closing %.1f"),
            Time,Part?*Part->Finish:*M->GetName(),Kg,*J.ToCompactString(),Approach);
        if(M==Held||(Held&&H.GetComponent()==Held)) continue;
        // A retired body's weak reference resolves to null, as does a
        // world hit with no assigned receiver. Only the former confirms
        // another solid has taken its share of a solved pair. On this
        // side the remaining budget is the member's own normal arrest.
        if(Gone) {
            if(H.Component.IsExplicitlyNull()) continue;
            Approach=FMath::Min(Approach,Speed.Size());
        }
        // A lever impact may fracture a broad frame even if the
        // centre of mass loses less speed than a compact block.
        const auto* StruckPart=Parts.Find(H.GetComponent());
        // A streetlight or suspended line is an individual support even
        // while its housing, mast and cable share city instance batches.
        const bool Structure=Buildings.Contains(H.GetComponent())||(StruckPart&&StruckPart->LoadBearing())||
            SignalParts.Contains({H.GetComponent(),H.Item});
        const double RimWork=FPart::ImpactWorkSpeed(Speed.Size(),Approach);
        const bool PavementHit=IsPavement(H.GetComponent());
        const bool RigidImpact=Part&&Part->Kind==FPart::Loose&&RimWork>=Part->Endurance()&&
            (Gone||Structure||PavementHit||H.GetComponent()->IsSimulatingPhysics());
        FCreature* StruckAnimal=Animal(H.GetComponent());
        // Chaos has applied the contact impulse to both bodies. A light
        // brick can lose its entire speed against a heavy animal. Only the
        // latter's own change of speed belongs in its tissue response.
        const double Transferred=FMath::Abs(J|H.ImpactNormal);
        const bool Seam=Part&&Part->Kind==FPart::Loose&&Part->FabricCanopy();
        const double Joules=.00005*((StruckAnimal||Body||Seam)?Transferred*Approach:Kg*Speed.SizeSquared());
        const bool TillBlow=StruckPart&&StruckPart->Kind==FPart::Prop&&StruckPart->Finish==TEXT("register");
        const bool SharedStop=LoadedBed&&Structure&&!Gone&&!H.GetComponent()->IsSimulatingPhysics();
        double BedJ=0.;
        auto Resolve=[&](float Damage) {
            if(!StruckAnimal) {
                if(Body&&StruckPart&&StruckPart->Kind==FPart::Wall&&StruckPart->Glazing()&&
                   StruckPart->Finish.EndsWith(TEXT("_pane"))) {
                    // Unlike the predictive chest sweep, Chaos has already
                    // arrested this bone. Only the glass receives the solved
                    // normal impulse, limited by work at the contact.
                    const FPanePulse Pulse{-H.ImpactNormal*Transferred,Joules,
                        M->GetCollisionShape().GetExtent().GetAbsMin()};
                    Impact(H,Speed,Damage,Kg,nullptr,&Pulse);
                    return;
                }
                // A rotating projectile can slow without closing on the
                // counter. Spend only the loss measured at the contact.
                if(TillBlow) Damage=FMath::Min(Damage,float(.00005*Transferred*Approach/38000.));
                // Weight from a wedged case cannot shock a light. Use
                // only the normal arrest that closed on its diffuser.
                V Arrival=StockLenses&&H.GetComponent()==StockLenses?
                    -H.ImpactNormal*FMath::Min(Approach,Transferred/Kg):Speed;
                // The fixed target shares the arrest with the falling
                // wall. Both wear and speed-based damage use its balance.
                if(SharedStop) {
                    if(BedJ<=0.) return;
                    Damage=FMath::Min(Damage,float(BedJ/38000.));
                    Arrival=Arrival.GetClampedToMaxSize(FMath::Sqrt(20000.*BedJ/Kg));
                }
                SolvedImpact(Arrival,Damage,Kg);
                return;
            }
            if(Joules<720.) return;
            const V Change=-H.ImpactNormal*(Transferred/FMath::Max(1.f,StruckAnimal->Body->GetMass()));
            Hurt(*StruckAnimal,Damage*28,Change,H.ImpactPoint,true);
        };
        const double MasonryWork=FMath::Clamp(Joules/38000.,.025,1.7);
        if(Seam&&Joules>Tune.CanvasTear) {
            Used.Add(M);
            // The solver already transferred the impact velocity.
            RipCanvas(M,H.ImpactPoint,V::ZeroVector);
            continue;
        }
        if(!LaterBlow&&Launched&&FContact::StopsThrow(Speed.Size(),Joules)) SpendThrow();
        // A submerged slab already displaces water in the wake solver.
        // Its grit still enters the current and experiences water drag.
        const bool HardLanding=!LaterBlow&&Part&&Part->Kind==FPart::Loose&&Joules>=3800.;
        const bool Underwater=HardLanding&&FloodedImpact(Bursts,H.ImpactPoint);
        if(HardLanding&&!Underwater) {
            if(PavementHit&&H.ImpactPoint.Z<122.) DustFront(H.ImpactPoint,J.Size()*FMath::Max(0.,H.ImpactNormal.Z),Kg,BedProjection(),LoadedBed?M:nullptr);
            // A second floor lands on the first, which can completely
            // cover the road. Only the falling side of this contact
            // drives the dust, otherwise the pair vents twice.
            if(!PavementHit&&StruckPart&&StruckPart->Kind==FPart::Loose&&
                H.ImpactNormal.Z>.51&&H.ImpactPoint.Z<336.&&
                !Part->Outline.IsEmpty()&&!StruckPart->Outline.IsEmpty()&&
                !Part->Glazing()&&!StruckPart->Glazing()) {
                // The lower slab must resist the impact for air to be
                // driven along the pavement. If both are falling, air
                // escapes underneath instead. A tall, open pile vents
                // more readily than a tightly stacked bed of rubble.
                const V Below=H.GetComponent()->GetPhysicsLinearVelocityAtPoint(H.ImpactPoint);
                const double Down=FMath::Max(0.,-Below.Z);
                const double Backing=1./(1.+FMath::Square(Down/169.));
                const double Gap=FMath::Max(0.,H.ImpactPoint.Z-24.);
                const double Reach=(1.-FMath::SmoothStep(122.,336.,H.ImpactPoint.Z))/(1.+FMath::Square(Gap/97.));
                DustFront(H.ImpactPoint,J.Size()*H.ImpactNormal.Z*Reach*Backing,Kg,BedProjection(),LoadedBed?M:nullptr);
            }
        }
        // Fracture the travelling object and retain the other half of
        // the collision. Once the object is replaced, Part and StruckPart
        // may both be invalid. The fixed target is still addressed by H.
        // A rotating sheet can stop at its rim while the centre barely
        // slows. Use the same live glass strength for splintering and
        // the smaller bending cracks which precede it.
        auto FractureGlass=[&]() {
            Used.Add(M);
            // A broad wedge can still support a new rigid cut. Carry
            // the solved velocity and spin into its surviving pieces.
            if(Kg<FPart::MinSplitMass||!BreakLoose(M,H,Speed.Size(),V::ZeroVector,Approach)) {
                Eject(H.ImpactPoint+H.ImpactNormal*6,H.ImpactNormal*224,24,ESpall::Glass,V::ZeroVector,Part->Area());
                Remove(M);
            }
            Sound(TEXT("shatter2"),H.ImpactPoint,.6f);
        };
        if(Part&&(Launched||RigidImpact)&&Part->Shatters(RimWork)) {
            FractureGlass();
            if(!Gone&&(!H.GetComponent()->IsSimulatingPhysics()||StruckAnimal))
                Resolve(MasonryWork);
            continue;
        }
        if(LoadedBed&&Approach>0.&&(Gone||Structure||PavementHit||H.GetComponent()->IsSimulatingPhysics())) {
            // Chaos already paid both the turn and the translation. A
            // standing reaction cannot buy an opening, and the other
            // body owns its own share of the loss in a two-body arrest.
            const FContact::FReaction Single{H.ImpactPoint,J,ContactLoad.Shape,ContactLoad.Against};
            const TConstArrayView<FContact::FReaction> Rows=ContactLoad.Points.IsEmpty()?
                TConstArrayView<FContact::FReaction>(&Single,1):TConstArrayView<FContact::FReaction>(ContactLoad.Points);
            const double Closure=Gone||H.GetComponent()->IsSimulatingPhysics()?FMath::Min(Approach,Transferred/Kg):Approach;
            BedJ=.00005*Transferred*Closure;
            if(LoadBrickBed(*this,M,BrickJoints.FindChecked(M),H,Rows,BedJ)) {
                Used.Add(M);
                if(!LaterBlow&&Structure&&Speed.Size()>=295.&&Joules>=720.) Resolve(MasonryWork);
                continue;
            }
            // Staging a surviving arm can move the maps even if its
            // partner fails registration and the cut is rolled back.
            Part=Parts.Find(M);
        }
        if(RigidImpact&&!LoadedBed) {
            Dirty=true;
            V Arm=H.ImpactPoint-M->GetComponentLocation();
            V SheetNormal=H.ImpactNormal;
            if(Part->Glazing()) {
                // Use the current pose, not the angle at release.
                const FQuat SheetAxes=M->GetComponentQuat();
                Arm=SheetAxes.UnrotateVector(Arm);
                SheetNormal=SheetAxes.UnrotateVector(SheetNormal);
            }
            const float BeforeBend=Part->Wear;
            const int PriorBeds=CrumbledBeds(*Part,Tune);
            const bool Yielded=Part->Bend(Arm,SheetNormal,RimWork);
            ShedCourses(M,*Part,H,RimWork,PriorBeds);
            if(Review&&Demolition&&Part->HasWindows()) UE_LOG(LogTemp,Display,
                TEXT("Window load %.3f id=%u site=%d area=%.2f at %s pose %s contact %s other=%s paved=%d arrest=%.2f closing=%.2f rim=%.2f limit=%.2f wear=%.3f->%.3f"),
                Time,M->GetUniqueID(),Part->Site,Part->Area()*.0001,*M->GetComponentLocation().ToCompactString(),
                *M->GetComponentRotation().ToCompactString(),*H.ImpactPoint.ToCompactString(),*GetNameSafe(H.GetComponent()),
                int(PavementHit),Speed.Size(),Approach,RimWork,Part->Endurance(),BeforeBend,Part->Wear);
            // Once the last ligament fails, an exhausted sliver has
            // the same area left for grit as on a single hard strike.
            if(Yielded&&Part->Glazing()&&Kg<FPart::MinSplitMass) {
                FractureGlass();
                continue;
            }
            if(Yielded&&BreakLoose(M,H,Speed.Size(),V::ZeroVector,Approach)) {
                Used.Add(M);
                if(!LaterBlow&&Structure&&Speed.Size()>=295.&&Joules>=720.)
                    Resolve(MasonryWork);
                continue;
            }
        }
        if(LaterBlow) continue;
        if(Part&&Part->Kind==FPart::Loose&&ShedPanes(M,*Part,H,RimWork)) {
            Used.Add(M);
            OpenBays.Add(M);
            if(Structure&&Speed.Size()>=295.&&Joules>=720.)
                Resolve(MasonryWork);
            continue;
        }
        // A heavy thrown slab can deliver a damaging impulse while
        // losing less than 295 cm/s. Apply the same 720 J work threshold
        // used below for masonry even when it strikes another loose body.
        if(Speed.Size()<295.&&(!Launched||Joules<720.)) continue;
        Used.Add(M);
        if(Part&&Part->Finish==TEXT("roofTank")&&Speed.Size()>439.) {
            BurstTower(M,H.ImpactPoint);
            continue;
        }
        if(Gone) continue;
        // Chaos has already imparted momentum to loose bodies and vehicle hulls.
        // Only resolve biological injury or a new structural fracture here.
        if(H.GetComponent()->IsSimulatingPhysics()&&!StruckAnimal) continue;
        float Work=FMath::Clamp(Speed.Size()*Kg/165000.,.06,1.7);
        if(Body) Work=FMath::Clamp(Speed.Size()*Kg/36500.,.05,1.);
        else if(Part&&Part->Kind==FPart::Loose) {
            // Use normal impact energy for masonry. Slow contact under a
            // resting pile must not create another high-speed explosion.
            if(Joules<720) continue;
            Work=MasonryWork;
            if(H.GetComponent()->IsA<Batch>()&&!Structure) {
                if(Work>.2f) {
                    V Drift=Flat(M->GetPhysicsLinearVelocity()).GetClampedToMaxSize(680)+Up*158;
                    if(!Underwater) Plume(H.ImpactPoint+Up*19,Drift,400+235*Work);
                    Eject(H.ImpactPoint+Up*19,Drift,7);
                    if(!HeardStone) {Sound(TEXT("spall1"),H.ImpactPoint,.56f);HeardStone=true;}
                }
                continue;
            }
        }
        if(const auto* Struck=Parts.Find(H.GetComponent());Struck&&Struck->Kind==FPart::Column)
            UE_LOG(LogTemp,Display,TEXT("Support contacted by %s (%.1f kg), from %s at %s"),
                Part?*Part->Finish:*M->GetName(),Kg,*M->GetComponentLocation().ToCompactString(),*H.ImpactPoint.ToCompactString());
        Resolve(Work);
    }
    // Keep the final wear and motion. A broken frame has already been
    // replaced by its pieces and needs no intermediate collision body.
    for(auto* Shell:OpenBays) if(const auto* Kept=Parts.Find(Shell)) {
        FPart FramePart=*Kept;
        FramePart.Center=Shell->GetComponentLocation();
        FramePart.Angle=Shell->GetComponentRotation();
        ReplacePanes(Shell,FramePart,Shell->GetPhysicsLinearVelocity(),Shell->GetPhysicsAngularVelocityInRadians());
    }
    // Both sides must still find the same receiver for their recoil.
    for(const auto& [Bay,StrikePoint]:TornBays)
        if(IsValid(Bay)&&Parts.Contains(Bay)) RipCanvas(Bay,StrikePoint,V::ZeroVector);
    for(const auto& Flank:Flanks) {
        if(Flank.ScuffSpeed>0.) {
            // A fresh fracture transfers powder even if the airborne
            // plume has passed. Intact surfaces only leave street dirt.
            const double Width=Flank.AnimalBody->Radius();
            // Use one radius of contact travel as exposure time.
            const double Dose=Flank.Mortar?Tune.DustPickup*Width/Flank.ScuffSpeed:Tune.GrimePickup;
            Dirty|=Flank.AnimalBody->CoatHide(Flank.Scuff,Width,Dose,1.,Flank.Mortar?1.:.32);
        }
        if(Flank.Struck||Flank.Weight<=0.||Flank.Reaction.IsNearlyZero()) continue;
        auto& G=*Flank.AnimalBody;
        if(!G.Hide||!G.Body) continue;
        double Backing=0.;
        for(const auto& Leg:G.Plants) if(Leg.Floor.IsValid()&&Leg.Index>=6&&Leg.Index<10)
            Backing+=Leg.NormalForce*FMath::Max(.0,Leg.Normal.Z);
        // The pad spring can back only the pressure it actually paid.
        // Convert that force to the same velocity units as the receipts.
        const double Paid=Dt*FMath::Min(FCreature::FPlant::MaxResponse,Backing/FMath::Max(1.f,G.Body->GetMass()));
        // An approaching shoulder still stops as the feet unload.
        // Tread support and incoming momentum describe the same
        // normal impulse. Do not spend it twice or move the core.
        const V Direction=Flank.Reaction.GetSafeNormal();
        const double Press=FMath::Min(FMath::Max(Paid,Flank.Incoming|Direction),Flank.Reaction.Size());
        if(Press>0.) LoadFlank(G,Flank.Centre/Flank.Weight,Direction,Press,false);
    }
}
