#include "Simulation.h"
#include "Async/ParallelFor.h"
#include "FractureBond.h"
#include "ConvexProfiles.h"
#include "PhysicsEngine/BodyInstance.h"

// The imported fleet combines each vehicle's paint and glazing in one
// atlas. Follow the connected sheets above the belt line, across split UV
// seams, then subdivide only those sheets. All vehicles reuse the result.
void FScan::PrepareGlass(FScan& Glazing)
{
    const double Line=Material==2?1.12:Material==6?1.82:Material==8?1.79:DBL_MAX;
    if(Line==DBL_MAX) return;
    auto Key=[](V A) {return FIntVector(FMath::RoundToInt(A.X*1000),FMath::RoundToInt(A.Y*1000),FMath::RoundToInt(A.Z*1000));};
    TSet<FIntVector> Pane;
    for(V At:P) if(At.Z>Line) Pane.Add(Key(At));
    if(!Pane.Num()) return;
    int Before;
    do {
        Before=Pane.Num();
        for(int i=0;i<Index.Num();i+=3) {
            FIntVector A=Key(P[Index[i]]),B=Key(P[Index[i+1]]),C=Key(P[Index[i+2]]);
            if(Pane.Contains(A)||Pane.Contains(B)||Pane.Contains(C)) {Pane.Add(A);Pane.Add(B);Pane.Add(C);}
        }
    } while(Before!=Pane.Num());
    auto DivideInto=[&](TArray<int32>& Subdivided,int A,int B,int C) {
        // Split the longest edge until the remaining triangles fit a
        // small patch. Preserve texture coordinates and outward winding.
        auto Divide=[&](auto&& Self,int X,int Y,int Z)->void {
            double XY=V::DistSquared(P[X],P[Y]);
            double YZ=V::DistSquared(P[Y],P[Z]);
            double ZX=V::DistSquared(P[Z],P[X]);
            if(FMath::Max3(XY,YZ,ZX)<.124*.124) {Subdivided.Append({X,Y,Z});return;}
            if(YZ>XY&&YZ>=ZX) {Swap(X,Y);Swap(Y,Z);}
            else if(ZX>XY&&ZX>YZ) {Swap(X,Z);Swap(Y,Z);}
            const int H=P.Add((P[X]+P[Y])*.5);
            N.Add((N[X]+N[Y]).GetSafeNormal(1.e-6,N[X]));
            UV.Add((UV[X]+UV[Y])*.5);
            Grain.Add((Grain[X]+Grain[Y])*.5);
            Bones.AddDefaulted();Weights.AddDefaulted();
            Self(Self,X,H,Z);
            Self(Self,H,Y,Z);
        };
        Divide(Divide,A,B,C);
    };
    auto Original=MoveTemp(Index);
    int GlassCorners=0;
    for(int k=0;k<Original.Num();k+=3) {
        const int A=Original[k],B=Original[k+1],C=Original[k+2];
        if(!Pane.Contains(Key(P[A]))) {Index.Append({A,B,C});continue;}
        // Both coach end elevations are below the side strip in the
        // atlas. The metal route panels above their top window seams
        // share vertices with the glass. Keep their original tessellation
        // and opaque paint, including the dark digits and lamp housings.
        if(Material==6&&FMath::Min3(UV[A].Y,UV[B].Y,UV[C].Y)>1./3.&&
           FMath::Min3(P[A].Z,P[B].Z,P[C].Z)>2.35) {
            DivideInto(Index,A,B,C);
            continue;
        }
        Original[GlassCorners++]=A;
        Original[GlassCorners++]=B;
        Original[GlassCorners++]=C;
    }
    const int32 Count=P.Num();
    TArray<int32> Subdivided;
    for(int k=0;k<GlassCorners;k+=3)
        DivideInto(Subdivided,Original[k],Original[k+1],Original[k+2]);
    // Separate the upper sheet from the opaque atlas. Remap by original
    // corner, including the UV splits used by the sign and rubber seals.
    Glazing.VehicleGlass=true;
    Glazing.Material=Material;
    TArray<int32> Remap;
    Remap.Init(INDEX_NONE,P.Num());
    for(int Corner:Subdivided) {
        if(Remap[Corner]==INDEX_NONE) {
            Remap[Corner]=Glazing.P.Add(P[Corner]);
            Glazing.N.Add(N[Corner]);
            Glazing.UV.Add(UV[Corner]);
            Glazing.Grain.Add(Grain[Corner]);
            Glazing.Bones.Add(Bones[Corner]);
            Glazing.Weights.Add(Weights[Corner]);
        }
        Glazing.Index.Add(Remap[Corner]);
    }
    P.SetNum(Count);N.SetNum(Count);UV.SetNum(Count);Grain.SetNum(Count);
    Bones.SetNum(Count);Weights.SetNum(Count);
}

// The same cage drives the visible panels and the collision hulls.
// Positions are local to the chassis centre in centimetres.
V FCoachwork::Sample(V Point) const
{
    const V T=(Point/Extent+V::OneVector)*V(NX-1,NY-1,NZ-1)*.5;
    const int X=FMath::Clamp(FMath::FloorToInt(T.X),0,NX-2);
    const int Y=FMath::Clamp(FMath::FloorToInt(T.Y),0,NY-2);
    const int Z=FMath::Clamp(FMath::FloorToInt(T.Z),0,NZ-2);
    const int Base=X+NX*(Y+NY*Z);
    V Blend=(T-V(X,Y,Z)).BoundToBox(V::ZeroVector,V::OneVector);
    auto Row=[&](int i) {return FMath::Lerp(Offsets[i],Offsets[i+1],Blend.X);};
    auto Layer=[&](int i) {return FMath::Lerp(Row(i),Row(i+NX),Blend.Y);};
    return FMath::Lerp(Layer(Base),Layer(Base+NX*NY),Blend.Z);
}

V FCoachwork::Rest(int i) const
{
    V T(i%NX,(i/NX)%NY,i/(NX*NY));
    return Extent*(T*2/V(NX-1,NY-1,NZ-1)-V::OneVector);
}

// A tendon sticks to material, even if the steel moves relative to its
// chassis. Window tears remove faces but preserve their vertex indices.
struct FPanelGrip {
    int Layer=INDEX_NONE,A=0,B=0,C=0,First=INDEX_NONE;
    V Weights,Origin;
    FQuat Orientation;
};

static double FindPanelSeat(Skin* Hull,V Probe,FPanelGrip* Seat)
{
    double Best=DBL_MAX;
    for(int i=4*FWheel::Sections;i<Hull->GetNumSections();i++) {
        const auto* Panel=Hull->GetProcMeshSection(i);
        if(!Panel||Panel->SectionLocalBox.ComputeSquaredDistanceToPoint(Probe)>=Best) continue;
        const auto& Id=Panel->ProcIndexBuffer;
        const auto& P=Panel->ProcVertexBuffer;
        for(int j=0;j<Id.Num();j+=3) {
            const V A=P[Id[j]].Position,B=P[Id[j+1]].Position,C=P[Id[j+2]].Position;
            if(((B-A)^(C-A)).SizeSquared()<1.e-10) continue;
            const V Closest=FMath::ClosestPointOnTriangleToPoint(Probe,A,B,C);
            const double Gap=V::DistSquared(Probe,Closest);
            if(Gap>=Best) continue;
            Best=Gap;
            if(Seat) {
                Seat->Layer=i;Seat->First=j;
                Seat->A=Id[j]; Seat->B=Id[j+1]; Seat->C=Id[j+2];
                Seat->Origin=Closest;
                Seat->Weights=FMath::ComputeBaryCentric2D(Closest,A,B,C);
                Seat->Orientation=FRotationMatrix::MakeFromXY(B-A,C-A).ToQuat();
            }
        }
    }
    return FMath::Sqrt(Best);
}

double FCoachwork::SurfaceGap(Skin* Hull,V WorldPoint,FCreature::FFleshSeat* Seat)
{
    FPanelGrip Grip;
    const V Probe=Hull->GetComponentTransform().InverseTransformPosition(WorldPoint);
    const double Gap=FindPanelSeat(Hull,Probe,Seat?&Grip:nullptr);
    if(Seat&&Grip.Layer!=INDEX_NONE) Seat->Bind(Hull,Grip.Layer,Grip.First,Grip.Weights);
    return Gap;
}

void FStreet::VehicleContact(UPrimitiveComponent* Body,V Point,V Impulse,double MinDent)
{
    auto* Vehicle=Coachwork.Find(Body);
    if(!Vehicle) return;
    auto& Car=*Vehicle;
    // Plastic yield is based on energy per unit mass. Rolling resistance
    // and ordinary suspension forces do not permanently crease a panel.
    double Delta=Impulse.Size()/(Car.Mass*Tune.VehicleWeight);
    if(Delta<Tune.CarYield) return;
    const auto& CarFrame=Body->GetComponentTransform();
    V Local=CarFrame.InverseTransformPosition(Point);
    V Normal=CarFrame.InverseTransformVectorNoScale(Impulse.GetSafeNormal());
    // Opposite collision reports can refer to either face of a contact.
    if((Normal|Local)>0) Normal=-Normal;
    const double Depth=FMath::Min(Car.Extent.Z*.69,FMath::Sqrt(Delta*Delta-FMath::Square(double(Tune.CarYield)))*Tune.CarDent);
    // Keep a crease local to its row of panels. Cover at least a
    // full cage interval so even a hit between nodes reaches steel.
    const double Bay=2.*Car.Extent.X/(FCoachwork::NX-1);
    const double Radius=FMath::Max3(Bay,Car.Extent.Y*.97,99.)+Depth*.81;
    const double Limit=Car.Extent.Z*.83;
    double Peak=0;
    for(int k=0;k<FCoachwork::Count;k++) {
        const V Rest=Car.Rest(k);
        const V Before=Car.Destination(k);
        const V Offset=Rest+Before-Local;
        const double Falloff=FMath::Max(0.,1.-Offset.SizeSquared()/(Radius*Radius));
        if(Falloff<=0) continue;
        const V Rim=V::VectorPlaneProject(Offset,Normal)/Radius;
        const V Crumple=Normal*(1.-.41*Rim.SizeSquared())+Rim*.19;
        // Opposing contacts cannot inflate a crushed panel or push a
        // cage layer past the chassis centre. Consume the remaining travel.
        V Change=Crumple*(Depth*Falloff*Falloff);
        for(int d=0;d<3;d++) {
            double Reach=FMath::Max(0.,FMath::Abs(Rest[d])*.74-FMath::Abs(Before[d]));
            if(Change[d]*Rest[d]>=0) Change[d]=0;
            else Change[d]=FMath::Clamp(Change[d],-Reach,Reach);
        }
        Change=Change.GetClampedToMaxSize(FMath::Max(0.,Limit-Before.Size()));
        if(Change.SizeSquared()<FMath::Square(MinDent)) continue;
        if(!Car.Denting()) {
            Car.ShedArea=0.;
            Car.FoldTarget.Append(Car.Offsets,FCoachwork::Count);
        }
        Car.FoldTarget[k]=Before+Change;
        Peak=FMath::Max(Peak,Change.Size());
    }
    if(Peak==0) return;
    Dirty=true;
    const double Stroke=FMath::Min(double(Tune.FoldTime),2.*Peak/Delta);
    Car.FoldLeft=FMath::Max(Car.FoldLeft,Stroke);
    Car.Crush=FMath::Min(1.,Car.Crush+Peak/(Car.Extent.Z*1.04));
    if(Peak>7.5) {
        // Small dents ring. A deep crease also buckles the sheet.
        const double Buckle=FMath::SmoothStep(7.5,31.,Peak);
        Sound(TEXT("metal1"),Point,.48f+.28f*Buckle);
        if(Buckle>0.) Sound(TEXT("buckle1"),Point,Buckle);
        UE_LOG(LogTemp,Display,TEXT("Bodywork dent %s, %.1f cm, accumulated %.2f"),*Car.Model,Peak,Car.Crush);
    }
}

namespace {
// Reduce a patch of bodywork to support points on the rendered skin.
// Keep separate left, centre and right sections at each bumper so a
// central crease can recede without a convex bridge across both lamps.
struct FPanelSupports {
    static constexpr int Count=26+5*4+8+4;
    V Corner[Count];
    double Value[Count];
    FPanelSupports() {for(auto& Amount:Value) Amount=-DBL_MAX;}
    void Include(V At) {
        int i=0;
        auto Support=[&](double Far) {
            if(Far>Value[i]) {Corner[i]=At;Value[i]=Far;}
            ++i;
        };
        for(int x=-1;x<=1;x++) for(int y=-1;y<=1;y++) for(int z=-1;z<=1;z++) {
            if(!x&&!y&&!z) continue;
            Support(At.X*x+At.Y*y+At.Z*z);
        }
        // A shallow roll under the painted door turns toward the
        // rubbing strip before it reaches the floor. Keep the two
        // ends of that lower shoulder in each bay's collision hull.
        for(double Y:{-At.Y,At.Y}) {
            Support(24.*Y-At.Z+.1*At.X);
            Support(24.*Y-At.Z-.1*At.X);
        }
        // A single support at the crown misses the long, shallow
        // roof curve and the roll into the windshield. Sample those
        // slopes on the upper panels without changing the sill or
        // adding collision shapes to the suspension.
        if(At.Z<=0.) return;
        // The shoulder above the glass and the shallow crown meet the
        // vertical and horizontal sections within five degrees. Without
        // supports there, cooking can join opposite corners diagonally.
        for(double Y:{-At.Y,At.Y}) {
            Support(24.*Y+At.Z);
            // Pick up the belt line where the doors turn into glass.
            Support(7.*Y+At.Z);
        }
        for(double X:{-At.X,At.X}) {
            Support(X+12.*At.Z);
            Support(X+3.*At.Z);
            for(double Y:{-At.Y,At.Y}) {
                Support(X+Y+8.*At.Z);
                Support(3.*X+Y+4.*At.Z);
                Support(4.*(X+Y)+5.*At.Z);
                Support(6.*X+Y+At.Z);
                // Cover both ends of a nearly level belt line so the
                // sill still seats on the door after coplanar merging.
                Support(7.*Y+At.Z+.1*X);
            }
        }
    }
    void Merge(const FPanelSupports& Other) {
        // Keep the first corner on a tie, exactly as Include does.
        for(int i=0;i<Count;i++) if(Other.Value[i]>Value[i]) {
            Value[i]=Other.Value[i];
            Corner[i]=Other.Corner[i];
        }
    }
    void Emit(TArray<TArray<V>>& Shapes) const {
        if(Value[0]==-DBL_MAX) return;
        TArray<V> Hull;
        for(int i=0;i<Count;++i) if(Value[i]>-DBL_MAX) Hull.AddUnique(Corner[i]);
        if(Hull.Num()>=4) Shapes.Add(MoveTemp(Hull));
    }
};

// The three fleet meshes use the same stalk, housing and lens on
// different doors. Locate them from the outer edge of the first trim
// sheet in the rest scan. The stem itself reaches 30 cm inboard.
// The bracket folds with the door. Its separate shells must leave
// the clearance above and below the stalk open.
struct FWingMirror {
    V Pivot;
    int32 Trim;
    FWingMirror(const TArray<FScan>& Body,int First,const FCoachwork& Car) {
        Trim=INDEX_NONE;
        Pivot=V::ZeroVector;
        for(int i=First;i<Body.Num();++i) if(Body[i].Material==3) {
            for(V At:Body[i].P) if(At.Y*100.>Pivot.Y) Pivot=At*100.;
            if(Pivot.Y>Car.Extent.Y+12.) {
                Trim=i;
                Pivot.Y-=20.;
                Pivot.Z-=Car.Extent.Z+1.;
            }
            break;
        }
    }
    bool Member(int32 Id,const FScan& Scan,V Base) const {
        if(Trim==INDEX_NONE||(Id!=Trim&&Scan.Material!=0)) return false;
        return FMath::Abs(Base.X-Pivot.X)<9.&&FMath::Abs(Base.Y)>Pivot.Y-11.&&
               Base.Z>Pivot.Z-10.&&Base.Z<Pivot.Z+23.;
    }
    V Fold(V Base,const FCoachwork& Car) const {
        const double Side=FMath::Sign(Base.Y);
        const V Hinge(Pivot.X,Side*Pivot.Y,Pivot.Z);
        const V Shift=Car.Sample(Hinge);
        const double Bend=FMath::SmoothStep(.0,16.,-Side*Shift.Y);
        return Hinge+Shift+FQuat(Up,Side*Bend*1.17).RotateVector(Base-Hinge);
    }
};

// Clip at the shared cross sections. Assigning a triangle only to
// the span containing its centre would leave gaps in a long door.
void FitBodyPanels(Skin* Hull,int First,FCoachwork& Car,const TArray<TBitArray<>>& Mirrors) {
    constexpr int Bays=(FCoachwork::NX-1)/2;
    // A waist pressed farther in than both adjoining rows cannot
    // support a shoulder on the chord from the sill to the window.
    // Cut that bay once at the waist, from the current offsets so a
    // partial fold and a restored chassis use the same seam.
    constexpr int Row=FCoachwork::NX*FCoachwork::NY;
    constexpr int Panels=Bays+4+(Bays-2);
    bool Creased[Bays]{};
    if(Car.Crush>0.) for(int x=1;x<Bays-1;++x)
        for(int i=2*x;i<=2*x+2;++i) for(int j:{0,FCoachwork::NY-1}) {
            const int k=i+j*FCoachwork::NX+Row*(FCoachwork::NZ/2);
            if(FMath::Abs(Car.Offsets[k].Y)>FMath::Max(FMath::Abs(Car.Offsets[k-Row].Y),
                FMath::Abs(Car.Offsets[k+Row].Y))) Creased[x]=true;
        }
    FPanelSupports Patches[Panels];
    TArray<TArray<V>> Brackets;
    const double Step=2.*Car.Extent.X/Bays;
    const double Width=Car.Extent.Y*2./3.;
    const double Floor=-Car.Extent.Z+FWheel::Stop;
    auto Band=[](double P,double Span,int N) {
        return FMath::Clamp(FMath::FloorToInt(P/Span+.5*N),0,N-1);
    };
    for(int i=First;i<Hull->GetNumSections();i++) {
        const auto* MeshPart=Hull->GetProcMeshSection(i);
        if(!MeshPart) continue;
        const auto& Vertices=MeshPart->ProcVertexBuffer;
        const auto& Indices=MeshPart->ProcIndexBuffer;
        if(Indices.IsEmpty()) continue;
        TMultiMap<V,V> Joined;
        if(!Mirrors[i].IsEmpty()) for(int j=0;j<Indices.Num();j+=3) {
            if(!Mirrors[i][Indices[j]]) continue;
            for(int k=0;k<3;++k) Joined.Add(Vertices[Indices[j+k]].Position,
                Vertices[Indices[j+(k+1)%3]].Position);
        }
        // Each batch reads the exact folded triangles. Only its
        // extreme points per panel need to cross back to the game thread.
        constexpr int Chunk=3*1024;
        const int Ranges=FMath::DivideAndRoundUp(Indices.Num(),Chunk);
        struct FPanelRange { FPanelSupports Parts[Panels]; };
        TArray<FPanelRange> Partial;
        if(Ranges>1) Partial.SetNum(Ranges);
        ParallelFor(TEXT("PanelSupports"),Ranges,1,[&](int Range) {
            auto* Output=Ranges>1?Partial[Range].Parts:Patches;
            TBitArray<TInlineAllocator<512>> Included(false,Vertices.Num());
            const int Stop=FMath::Min(Indices.Num(),(Range+1)*Chunk);
            for(int j=Range*Chunk;j<Stop;j+=3) {
                if(!Mirrors[i].IsEmpty()&&Mirrors[i][Indices[j]]) continue;
                V Points[3];
                FBox Box(ForceInit);
                for(int k=0;k<3;k++) {
                    V P=Vertices[Indices[j+k]].Position;
                    P.Z=FMath::Max(Floor,P.Z);
                    Points[k]=P;
                    Box+=P;
                }
                const int End=Band(Box.Max.X,Step,Bays);
                for(int x=Band(Box.Min.X,Step,Bays);x<=End;x++) {
                    const bool Bumper=x==0||x==Bays-1;
                    const int Across=Creased[x]?2:1;
                    const int Strips=Bumper?3:Creased[x]?2:1;
                    const double Span=Creased[x]?Car.Extent.Z:Width;
                    const int Last=Strips>1?Band(Box.Max[Across],Span,Strips):0;
                    for(int y=Strips>1?Band(Box.Min[Across],Span,Strips):0;y<=Last;y++) {
                        const int Id=x==0?y:x==Bays-1?Bays+1+y:y?Bays+3+x:2+x;
                        auto& Patch=Output[Id];
                        const double Low=y*Span-Car.Extent[Across],High=(y+1)*Span-Car.Extent[Across];
                        // Only points strictly inside one bay can share this
                        // bit. First visits preserve tie order for all
                        // directions. Boundary triangles still contribute
                        // every clipped corner on both sides of the seam.
                        if((x==0||Box.Min.X>x*Step-Car.Extent.X)&&
                           (x==Bays-1||Box.Max.X<(x+1)*Step-Car.Extent.X)&&
                           (y==0||Box.Min[Across]>Low)&&(y+1==Strips||Box.Max[Across]<High)) {
                            for(int k=0;k<3;k++) {
                                const int Vertex=Indices[j+k];
                                if(Included[Vertex]) continue;
                                Included[Vertex]=true;
                                Patch.Include(Points[k]);
                            }
                            continue;
                        }
                        V Poly[2][8];
                        int Side=0,N=3;
                        for(int k=0;k<3;k++) Poly[0][k]=Points[k];
                        auto Clip=[&](int Axis,double Limit,double Sign) {
                            if(N<3) return;
                            V* Input=Poly[Side];
                            V* Output=Poly[1-Side];
                            int Count=0;
                            V A=Input[N-1];
                            double Prev=Sign*(A[Axis]-Limit);
                            for(int k=0;k<N;k++) {
                                const V B=Input[k];
                                const double Now=Sign*(B[Axis]-Limit);
                                if(Prev*Now<0.) Output[Count++]=FMath::Lerp(A,B,Prev/(Prev-Now));
                                if(Now>=0.) Output[Count++]=B;
                                A=B;
                                Prev=Now;
                            }
                            N=Count;
                            Side=1-Side;
                        };
                        if(x>0) Clip(0,x*Step-Car.Extent.X,1.);
                        if(x+1<Bays) Clip(0,(x+1)*Step-Car.Extent.X,-1.);
                        if(y>0) Clip(Across,Low,1.);
                        if(y+1<Strips) Clip(Across,High,-1.);
                        for(int k=0;k<N;k++) Patch.Include(Poly[Side][k]);
                    }
                }
            }
        });
        // The order of completion cannot change the cooked hull, including
        // which end of a level rim supplies an equal support.
        for(const auto& Range:Partial) for(int k=0;k<Panels;k++)
            Patches[k].Merge(Range.Parts[k]);
        // A directed triangle cycle connects all its corners. Walk
        // those cycles by position so UV splits stay welded, while
        // the glass, rounded housing and stem keep independent hulls.
        // Use the folded vertices that went to the renderer above.
        TSet<V> Seen;
        for(const auto& Edge:Joined) {
            if(Seen.Contains(Edge.Key)) continue;
            auto& Member=Brackets.AddDefaulted_GetRef();
            Member.Add(Edge.Key);
            Seen.Add(Edge.Key);
            for(int j=0;j<Member.Num();++j) {
                const V P=Member[j];
                for(auto Link=Joined.CreateConstKeyIterator(P);Link;++Link) {
                    if(Seen.Contains(Link.Value())) continue;
                    Seen.Add(Link.Value());
                    Member.Add(Link.Value());
                }
            }
        }
    }
    TArray<TArray<V>> Shapes;
    for(const auto& Patch:Patches) Patch.Emit(Shapes);
    Shapes.Append(MoveTemp(Brackets));
    // Keep the sidewalls on the same actor as the panels. The suspension
    // sweeps ignore this actor and a side impact acts at the actual axle.
    Car.TyreBegin=Shapes.Num();
    Car.ContactRange.Init();
    for(const auto& Shape:Shapes) for(V P:Shape) Car.ContactRange+=P;
    for(auto& Wheel:Car.Wheels) {
        const V Mount=Wheel.Rest+Car.Sample(Wheel.Rest);
        const double Radius=Wheel.Radius;
        auto& Tyre=Shapes.AddDefaulted_GetRef();
        // Leave the bottom centimetre to the spring, rounding the shoulder
        // down to the bead. Spin does not change this contact section.
        for(int i=0;i<24;i++) {
            double S,C;
            FMath::SinCos(&S,&C,i*(UE_TWO_PI/24.));
            const V Radial(C,0.,S);
            const V Across(0.,FMath::Sign(Wheel.Rest.Y),0.);
            Tyre.Add(Mount+Radial*(Radius-1.)+Wheel.Inside*Across);
            Tyre.Add(Mount+Radial*(Radius-1.)-.75*Wheel.Inside*Across);
            Tyre.Add(Mount+Radial*(Radius*.89)-Wheel.Inside*Across);
            Tyre.Add(Mount+Radial*(Radius*.82)+Wheel.Flank*Across);
            if(Wheel.HubWidth>Wheel.Flank)
                Tyre.Add(Mount+Radial*Wheel.HubRadius+Wheel.HubWidth*Across);
        }
        Car.ContactRange+=FBox(Tyre.GetData(),Tyre.Num()).ExpandBy(Up*FWheel::Stop);
        Wheel.AppliedTravel=Wheel.PreviousTravel=0.;
    }
    // Panel faces carry no triangle collision. Publish the entire new
    // support set in order, just as for a released shop product. Only
    // an identical sequence of local corners can reuse a cooked hull.
    auto* Setup=Hull->GetBodySetup();
    auto& Current=Setup->AggGeom.ConvexElems;
    TArray<FKConvexElem> Next;
    Next.SetNum(Shapes.Num());
    TArray<FKConvexElem*> Changed;
    for(int i=0;i<Shapes.Num();++i) {
        auto& Target=Next[i];
        if(Current.IsValidIndex(i)&&Current[i].GetChaosConvexMesh()&&Current[i].VertexData==Shapes[i]) {
            auto Shared=Current[i].GetChaosConvexMesh();
            Target=Current[i];
            Target.SetConvexMeshObject(MoveTemp(Shared),
                FKConvexElem::EConvexDataUpdateMethod::UpdateConvexDataOnlyIfMissing);
        } else {
            Target.VertexData=MoveTemp(Shapes[i]);
            Changed.Add(&Target);
        }
    }
    CookPanelProfiles(Hull,Changed);
    // The old actor still references its member addresses. Keep them
    // alive through recreation. All new wheel shapes start at rest,
    // then SeatTyres applies the current suspension to this actor.
    Setup->AggGeom.FreeRenderInfo();
    Swap(Current,Next);
    Setup->BodySetupGuid=Setup->AggGeom.MakeDDCKey();
    Hull->RecreatePhysicsState();
}
}

// The same cage drives position, contact and smooth vertex normals.
// Keep the triangle sum and displacement in source order on Windows.
// Other physics routines must retain the engine's floating point mode.
#if defined(_MSC_VER)
#pragma float_control(precise, on, push)
#endif
void FStreet::FitVehicle(Skin* Hull,double Dt)
{
    auto& Car=Coachwork.FindChecked(Hull);
    const bool Folding=Car.Denting()&&Dt>0.;
    const double FoldStep=Folding?FMath::Min(Dt,Car.FoldLeft):0.;
    const double FoldBegin=Stress&&Folding?FPlatformTime::Seconds():0.;
    FPanelGrip Bond;
    if(Folding&&Anchor==Hull) FindPanelSeat(Hull,Hook,&Bond);
    if(Folding) {
        // Constant deceleration brings each panel to rest. The ratio
        // of remaining travel works for arbitrary steps or hit stop.
        const double Left=FMath::Max(0.,Car.FoldLeft-Dt);
        const double Travel=1.-FMath::Square(Left/Car.FoldLeft);
        for(int k=0;k<FCoachwork::Count;k++)
            Car.Offsets[k]=FMath::Lerp(Car.Offsets[k],Car.FoldTarget[k],Travel);
        Car.FoldLeft=Left;
        if(!Left) Car.FoldTarget.Reset();
        if(Car.Fuel<0&&Car.Sample(Car.EnginePoint()).Size()>=Tune.EngineCrush) {
            Car.Fuel=1;
            UE_LOG(LogTemp,Display,TEXT("Engine fire %s at %.3f deformation %.1f cm"),*Car.Model,Time,Car.Sample(Car.EnginePoint()).Size());
        }
        if(CounterRun) UE_LOG(LogTemp,Display,TEXT("Bodywork travel %.3f %s remaining %.4f s"),
            Time,*Car.Model,Car.FoldLeft);
    }
    const auto& Data=LoadScan(Car.Model);
    const FProfileMotion Motion(Hull);
    const auto LocalPoint=[&](V At){return At*100-Up*(Car.Extent.Z+1.);};
    // Each imported wheel has a rim, a tyre and a hub, in varying order.
    // Read the contact radius from the rubber, leaving the wheel independent
    // of later paint deformation and collision recooks.
    int iWheelSection=0;
    for(auto& Wheel:Car.Wheels) {
        if(!Wheel.MeshPart.IsValid()) {
            FBox Tyre(ForceInit);
            for(int j=0;j<FWheel::Sections;++j) {
                const auto& Scan=Data[iWheelSection+j];
                if(Scan.Material==1) for(V At:Scan.P) Tyre+=LocalPoint(At);
            }
            check(Tyre.IsValid&&Tyre.GetExtent().Z>0.);
            Wheel.Rest=Tyre.GetCenter();
            Wheel.Radius=Tyre.GetExtent().Z;
            Wheel.Inside=Tyre.GetExtent().Y;
            // The outer sidewall continues onto the adjoining trim section.
            for(int j=0;j<FWheel::Sections;++j)
                for(V At:Data[iWheelSection+j].P) {
                    const V Offset=LocalPoint(At)-Wheel.Rest;
                    const double RadialSq=Offset.X*Offset.X+Offset.Z*Offset.Z;
                    const double Outside=FMath::Sign(Wheel.Rest.Y)*Offset.Y;
                    if(RadialSq>=FMath::Square(.8*Wheel.Radius))
                        Wheel.Flank=FMath::Max(Wheel.Flank,Outside);
                    // The bolts protrude past the sidewall. Their outer
                    // radius sweeps a ring as the axle turns.
                    if(Outside>=Wheel.HubWidth) {
                        if(Outside>Wheel.HubWidth) Wheel.HubRadius=0.;
                        Wheel.HubWidth=Outside;
                        Wheel.HubRadius=FMath::Max(Wheel.HubRadius,FMath::Sqrt(RadialSq));
                    }
                }
            Wheel.MeshPart=Component<Skin>();
            Wheel.MeshPart->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Wheel.MeshPart->SetGenerateOverlapEvents(false);
            Wheel.MeshPart->AttachToComponent(Hull,FAttachmentTransformRules::KeepRelativeTransform);
            Wheel.MeshPart->SetRelativeLocation(Wheel.Rest);
            for(int j=0;j<FWheel::Sections;++j) {
                const int Key=iWheelSection+j;
                const auto& Scan=Data[Key];
                TArray<V> P;
                P.Reserve(Scan.P.Num());
                for(V At:Scan.P) P.Add(LocalPoint(At)-Wheel.Rest);
                Wheel.MeshPart->CreateMeshSection(j,P,Scan.Index,Scan.N,Scan.UV,Scan.Grain,{},{},{},Scan.Tangents,false);
                Wheel.MeshPart->SetMaterial(j,Hull->GetMaterial(Key));
                // Clear the imported wheel only once. Creating, setting
                // or clearing a PMC section replaces its body aggregate.
                // Keep topology changes before FitBodyPanels. Later
                // dents update vertices and trim glass indices in place.
                if(const auto* Source=Hull->GetProcMeshSection(Key);Source&&!Source->ProcVertexBuffer.IsEmpty())
                    Hull->ClearMeshSection(Key);
            }
        }
        iWheelSection+=FWheel::Sections;
    }
    // A trilinear sample can only touch a displaced node in one of
    // its incident cells. The outermost cells also serve clamped points
    // beyond the cage. Use all offsets, including earlier dents on reload.
    FBox Moved(ForceInit);
    for(int k=0;k<FCoachwork::Count;++k) if(!Car.Offsets[k].IsZero()) Moved+=Car.Rest(k);
    if(Moved.IsValid) {
        const V Cells(FCoachwork::NX-1,FCoachwork::NY-1,FCoachwork::NZ-1);
        Moved=Moved.ExpandBy(Car.Extent*2./Cells+V(.001));
        for(int k=0;k<3;++k) {
            if(Moved.Min[k]<=-Car.Extent[k]) Moved.Min[k]=-DBL_MAX;
            if(Moved.Max[k]>=Car.Extent[k]) Moved.Max[k]=DBL_MAX;
        }
    }
    const FWingMirror Mirror(Data,iWheelSection,Car);
    const V Engine=Car.EnginePoint();
    TArray<TBitArray<>> Mirrors;
    Mirrors.SetNum(Data.Num());
    // The cage and the grip are fixed for this stroke. Each layer owns
    // its mirror mask, its triangle sums and its broken pane indices.
    // Finish them independently, then publish in the original order.
    struct FLayer {
        TArray<V> P,N;
        TArray<FVector2D> EnginePlane,Damage;
        TArray<uint32> Retained;
        TConstArrayView<uint32> PreviousPane;
        struct FCut {int First; double EndArea; V Site; double Stock;};
        TArray<FCut> Departures;
        int Missing=0;
        bool Torn=false;
    };
    TArray<FLayer> Layers;
    Layers.SetNum(Data.Num()-iWheelSection);
    // Published indices stay in scan order and are read only until
    // FoldPanels completes. A restored car has no new fracture event.
    if(Folding) for(int i=iWheelSection;i<Data.Num();++i) if(Data[i].VehicleGlass)
        Layers[i-iWheelSection].PreviousPane=Hull->GetProcMeshSection(i)->ProcIndexBuffer;
    ParallelFor(TEXT("FoldPanels"),Layers.Num(),1,[&](int Slot) {
        const int i=Slot+iWheelSection;
        const auto& Scan=Data[i];
        auto& Sheet=Layers[Slot];
        auto& P=Sheet.P;
        auto& N=Sheet.N;
        auto& EnginePlane=Sheet.EnginePlane;
        auto& Damage=Sheet.Damage;
        if(!Scan.VehicleGlass) {
            EnginePlane.Reserve(Scan.P.Num());
            Damage.Reserve(Scan.P.Num());
        }
        P.Reserve(Scan.P.Num());
        // Preserve the angle-weighted normals across paint, glass and
        // atlas seams. Only a plastically displaced patch needs the new
        // normals of the folded steel. Undamaged cars skip the face pass.
        TArray<uint8> Affected;
        if(Car.Crush>0.) {
            N.Init(V::ZeroVector,Scan.P.Num());
            Affected.SetNumUninitialized(Scan.P.Num());
        }
        for(V At:Scan.P) {
            V Base=LocalPoint(At);
            const bool OnBracket=Mirror.Member(i,Scan,Base);
            if(OnBracket) {
                if(Mirrors[i].IsEmpty()) Mirrors[i].Init(false,Scan.P.Num());
                Mirrors[i][P.Num()]=true;
            }
            const bool Local=Moved.IsValid&&Moved.IsInsideOrOn(Base);
            const V Displacement=Local?Car.Sample(Base):V::ZeroVector;
            const double Buckle=Local?FMath::Min(1.,Displacement.Size()*.041):0.;
            if(!Affected.IsEmpty()) Affected[P.Num()]=Local||OnBracket;
            if(!Scan.VehicleGlass) {
                // Interpolate position before calculating the distance.
                // A broad flat bonnet may have no vertices near the fire.
                // The same heat field reaches the radiator on its way
                // out of the bay. Keep the gradient behind the engine.
                const V Bay=Base-Engine;
                EnginePlane.Emplace(FMath::Min(0.,Bay.X*FMath::Sign(Engine.X)),Bay.Y);
                Damage.Emplace(Bay.Z,Buckle*1.72);
            }
            // The sheet metal folds at short wavelengths across the dent.
            P.Add(OnBracket?Mirror.Fold(Base,Car):!Local?Base:
                Base+Displacement*(1.+.128*Buckle*FMath::Sin(Base.X*.17+Base.Y*.09+Base.Z*.26)));
        }
        if(Car.Crush>0.) for(int k=0;k<Scan.Index.Num();k+=3) {
            int a=Scan.Index[k],b=Scan.Index[k+1],c=Scan.Index[k+2];
            // Keep the complete ordered fan at every moving vertex.
            // An unmoved one has a zero blend with the folded normal.
            if(!(Affected[a]|Affected[b]|Affected[c])) continue;
            V Out=(P[b]-P[a])^(P[c]-P[a]);
            if((Out|Scan.N[a])<0) Out=-Out;
            N[a]+=Out;N[b]+=Out;N[c]+=Out;
        }
        for(int k=0;k<N.Num();k++) {
            if(!Affected[k]) {
                N[k]=Scan.N[k].GetSafeNormal(1.e-6,Scan.N[k]);
                continue;
            }
            const double Dent=V::Distance(P[k],LocalPoint(Scan.P[k]));
            const V Fold=N[k].GetSafeNormal(1.e-6,Scan.N[k]);
            N[k]=FMath::Lerp(Scan.N[k],Fold,FMath::SmoothStep(.04,4.2,Dent)).GetSafeNormal(1.e-6,Scan.N[k]);
        }
        if(Scan.VehicleGlass&&Car.Crush>0) {
            auto& Retained=Sheet.Retained;
            int Old=0;
            const auto Prior=Sheet.PreviousPane;
            Retained.Reserve(Scan.Index.Num());
            for(int j=0;j<Scan.Index.Num();j+=3) {
                int a=Scan.Index[j],b=Scan.Index[j+1],c=Scan.Index[j+2];
                const bool Seated=Old+2<Prior.Num()&&Prior[Old]==uint32(a)&&Prior[Old+1]==uint32(b)&&Prior[Old+2]==uint32(c);
                if(Seated) Old+=3;
                V Base=LocalPoint((Scan.P[a]+Scan.P[b]+Scan.P[c])/3.);
                // The permanent offsets only grow toward the centre.
                // Reconstruct failed patches from them on reload.
                double Tolerance=8.1+4.9*((GetTypeHash(Base)%256)/255.);
                if(Moved.IsValid&&Moved.IsInsideOrOn(Base)&&Car.Sample(Base).SizeSquared()>Tolerance*Tolerance) {
                    if(i==Bond.Layer&&a==Bond.A&&b==Bond.B&&c==Bond.C) Sheet.Torn=true;
                    Sheet.Missing++;
                    if(Seated) {
                        const double Area=.5*((P[b]-P[a])^(P[c]-P[a])).Size();
                        if(Area>UE_KINDA_SMALL_NUMBER) {
                            const double Before=Sheet.Departures.IsEmpty()?0.:Sheet.Departures.Last().EndArea;
                            // The original scan is in metres. A stretched
                            // triangle supplies no more than its intact area.
                            const double Original=5000.*((Scan.P[b]-Scan.P[a])^(Scan.P[c]-Scan.P[a])).Size();
                            Sheet.Departures.Add({j,Before+Area,Base,FMath::Min(Original,Area)});
                        }
                    }
                } else if(a!=b&&a!=c&&b!=c) Retained.Append({uint32(a),uint32(b),uint32(c)});
            }
        }
    });
    for(int i=iWheelSection;i<Data.Num();i++) {
        const auto& Scan=Data[i];
        auto& Sheet=Layers[i-iWheelSection];
        const auto& P=Sheet.P;
        const auto& Normals=Car.Crush>0.?Sheet.N:Scan.N;
        if(Scan.VehicleGlass&&Car.Crush>0) {
            const int Missing=Sheet.Missing;
            auto& Retained=Sheet.Retained;
            const auto& Cuts=Sheet.Departures;
            if(!Cuts.IsEmpty()) {
                double NewArea=0.;
                V AreaMoment=V::ZeroVector;
                for(const auto& Cut:Cuts) {
                    const int j=Cut.First;
                    NewArea+=Cut.Stock;
                    AreaMoment+=(P[Scan.Index[j]]+P[Scan.Index[j+1]]+P[Scan.Index[j+2]])*(Cut.Stock/3.);
                }
                const auto Cue=Car.Shed(NewArea,Tune.GlassCrash);
                if(Cue!=FCoachwork::EPaneSound::Quiet) {
                    const bool Broke=Cue==FCoachwork::EPaneSound::Crash;
                    const V Origin=Hull->GetComponentTransform().TransformPosition(AreaMoment/NewArea);
                    Sound(Broke?TEXT("shatter2"):TEXT("shatter1"),Origin,Broke?1.f:.22f);
                    if(Review) UE_LOG(LogTemp,Display,TEXT("Pane sound %.3f %s new %.2f total %.2f crash %d"),
                        Time,*Car.Model,NewArea,Car.ShedArea,int(Broke));
                }
            }
            if(Cuts.Num()>3) {
                check(FoldStep>0.);
                const auto& BeforePane=Hull->GetProcMeshSection(i)->ProcVertexBuffer;
                // Sample equal portions of this stroke's fractured area.
                // A later impact must not spray the empty centre of a
                // previous hole or throw another pane's worth of glass.
                constexpr double HalfGlass=.2; // 4 mm side glass on the single-surface fleet mesh
                const int Count=FMath::Min(54,Cuts.Num());
                const double Share=Cuts.Last().EndArea/Count;
                // A sample on a large facet can occur twice. Keep one
                // release there. Partition the newly detached glass by
                // proximity on the original sheet, before the fold brings
                // distant parts of the window together.
                struct FFlakeSite {int First; V Site; double Area;};
                TArray<FFlakeSite,TInlineAllocator<54>> BurstSites;
                int Cursor=0;
                for(int k=0;k<Count;k++) {
                    while(Cuts[Cursor].EndArea<(k+.5)*Share) ++Cursor;
                    const auto& Cut=Cuts[Cursor];
                    if(BurstSites.IsEmpty()||BurstSites.Last().First!=Cut.First) BurstSites.Add({Cut.First,Cut.Site,0.});
                }
                for(const auto& Cut:Cuts) {
                    int Closest=0;
                    double Best=V::DistSquared(Cut.Site,BurstSites[0].Site);
                    for(int t=1;t<BurstSites.Num();++t) {
                        const double R2=V::DistSquared(Cut.Site,BurstSites[t].Site);
                        if(R2<Best) {Best=R2;Closest=t;}
                    }
                    BurstSites[Closest].Area+=Cut.Stock;
                }
                const auto& Pose=Hull->GetComponentTransform();
                const V MassCentre=Hull->GetCenterOfMass();
                for(int k=0;k<BurstSites.Num();k++) {
                    const int j=BurstSites[k].First;
                    const V A=P[Scan.Index[j]],B=P[Scan.Index[j+1]],C=P[Scan.Index[j+2]];
                    // Release relative to the moving pane. The last fold
                    // may finish before the end of the simulation step.
                    const V Before=(BeforePane[Scan.Index[j]].Position+BeforePane[Scan.Index[j+1]].Position+
                        BeforePane[Scan.Index[j+2]].Position)/3.;
                    const V Centre=(A+B+C)/3.;
                    const V At=Pose.TransformPosition(Centre);
                    const V Out=Pose.TransformVectorNoScale(((B-A)^(C-A)).GetSafeNormal());
                    const V Speed=Motion.Travel+(Motion.Spin^(At-MassCentre))+
                        Pose.TransformVectorNoScale((Centre-Before)/FoldStep);
                    Eject(At,Speed,1,ESpall::Glass,Out*HalfGlass,BurstSites[k].Area);
                }
                UE_LOG(LogTemp,Display,TEXT("Glazing failed on %s. %d of %d facets lost"),*Car.Model,
                    Missing,Scan.Index.Num()/3);
            }
            Car.LostGlass=Missing;
            // Glass has fixed vertices and no triangle collision. Recreating
            // this section also cooks the old chassis before FitBodyPanels
            // can read the remaining faces and cook the new shape.
            auto* Pane=Hull->GetProcMeshSection(i);
            check(Pane&&!Pane->bEnableCollision&&Pane->ProcVertexBuffer.Num()==P.Num());
            if(Pane->ProcIndexBuffer!=Retained) {
                Pane->ProcIndexBuffer=MoveTemp(Retained);
                Hull->MarkRenderStateDirty();
            }
            Hull->UpdateMeshSection(i,P,Normals,Scan.UV,Scan.Grain,{},{},{},Scan.Tangents);
        } else {
            Hull->UpdateMeshSection(i,P,Normals,Scan.UV,Scan.Grain,Sheet.EnginePlane,Sheet.Damage,{},Scan.Tangents);
            if(!Scan.VehicleGlass) {
                // Painted inserts and trim have their own material slots.
                // Keep those finishes while applying the same temperature
                // field to every opaque section of this vehicle.
                auto& Coat=Car.Paint.FindOrAdd(Scan.Material);
                if(!Coat) {
                    Mat* Common=CastChecked<Mat>(Hull->GetMaterial(i));
                    Coat=Mat::Create(Surface(Car.Model)->Parent,Pawn);
                    Coat->CopyParameterOverrides(Common);
                    // The two shell layers per model from CoachPanels carry
                    // the rain mask with the moving and dented sheet. Glass
                    // has its own film and the cabin keeps its dry finish.
                    const int Id=Scan.Material;
                    if(Id==2||Id==4||Id==6||Id==7||Id==8||Id==9) {
                        Pawn->Assets.Add(Coat);
                        const float DryRough=Common->K2_GetScalarParameterValue(TEXT("Rough"));
                        Exteriors.Add_GetRef({Coat,DryRough,false}).Moisten(Wet);
                    }
                }
                Hull->SetMaterial(i,Coat);
            }
        }
        if(i==Bond.Layer) {
            const V A=P[Bond.A],B=P[Bond.B],C=P[Bond.C];
            if(Sheet.Torn||((B-A)^(C-A)).SizeSquared()<1.e-10) {
                FFractureBond::Release(*this);
            } else {
                // Carry the pressure point and its original normal
                // together. A deforming door can also twist the stalk.
                const FQuat Turn=FRotationMatrix::MakeFromXY(B-A,C-A).ToQuat()*Bond.Orientation.Inverse();
                Hook=A*Bond.Weights.X+B*Bond.Weights.Y+C*Bond.Weights.Z+Turn.RotateVector(Hook-Bond.Origin);
                Strand.ContactNormal=Turn.RotateVector(Strand.ContactNormal);
            }
        }
    }
    Layers.Empty();
    if(Car.Fuel>0.f) {
        // Seat the vent once per panel refit, on the same triangles
        // that receive a hook. The collision cage bridges concavities.
        const V Grille(FMath::Sign(Engine.X)*Car.Extent.X,0.,-Engine.Z);
        FPanelGrip Vent;
        FindPanelSeat(Hull,Grille+Car.Sample(Grille)+V::ForwardVector*(FMath::Sign(Engine.X)*8.),&Vent);
        check(Vent.Layer!=INDEX_NONE);
        Car.Radiator=Vent.Origin;
    }
    Car.SpreadSoot();
    const double PanelStart=Stress&&Folding?FPlatformTime::Seconds():0.;
    FitBodyPanels(Hull,iWheelSection,Car,Mirrors);
    if(Stress&&Folding) UE_LOG(LogTemp,Display,TEXT("Folded panel support %d %s %.3f ms, skin and glazing %.3f ms"),
        Frame,*Car.Model,(FPlatformTime::Seconds()-PanelStart)*1000.,(PanelStart-FoldBegin)*1000.);
    Solid(Hull,true,Car.Mass*Tune.VehicleWeight);
    if(auto* Body=Hull->GetBodyInstance();Body&&Body->IsValidBodyInstance()) {
        Body->SetMaxDepenetrationVelocity(185.f);
        Car.SeatTyres(Hull);
    }
    Motion.Restore(Hull);
}
#if defined(_MSC_VER)
#pragma float_control(pop)
#endif
