#include "Simulation.h"
#include "Async/ParallelFor.h"

namespace
{
struct FLip {
    V Foot,Current,Flow,Outward;
    double Height,Supply,Incident;
    int Edge;
};
// The last third of the profile turns through almost half a circle.
// Spend more samples there and across the long silhouette of each cell.
constexpr double FrontProfile[]={0.,.18,.32,.44,.54,.625,.69,.74,.78,.821,.865,.91,.957,1.};
constexpr int MaxSections=252, FrontRows=UE_ARRAY_COUNT(FrontProfile), FrontPoints=7;
constexpr float FrontToeDepth=31.f;
}

// Follow the depth contour of the actual advancing water. Interpolate
// edge crossings so neighbouring segments have exactly the same profile.
// The single-valued bed solver cannot draw the overturning upper lip.
void FFlood::DrawFront(FStreet& S)
{
    if(Seconds>=12.f) {
        if(FrontActive) Sheet->SetMeshSectionVisible(3,false);
        FrontActive=false;
        return;
    }
    TArray<V> Vert,Directions;
    TArray<int32> Faces;
    TArray<FColor> Tint;
    TArray<FVector2D> ST;
    TArray<FProcMeshTangent> FilmAxes;
    FProcMeshVertex* Published=nullptr;
    auto* Existing=Sheet->GetProcMeshSection(3);
    const bool Init=!Existing||Existing->ProcVertexBuffer.IsEmpty();
    const int Capacity=Init?0:Existing->ProcVertexBuffer.Num()/(FrontRows*FrontPoints);
    TMap<int,FLip> Previous,Following;
    TArray<TPair<FLip,FLip>> Contour;
    auto Join=[&](FLip A,FLip B,bool Outward) {
        // Follow the depth contour, even where an impact reverses
        // the flow. Each shared edge has one predecessor and successor.
        if(!Outward) Swap(A,B);
        Previous.Add(B.Edge,A);
        Following.Add(A.Edge,B);
        Contour.Emplace(A,B);
    };
    // Match the material's 0.51 s transport interval. The two
    // overlapping fields move with the fluid between refreshes.
    // Neighbours share the same age and phase on a common edge.
    constexpr double Period=.51;
    const double Age=FMath::Fmod(double(Seconds),Period);
    const double Blend=FMath::SmoothStep(.0,Period,Age);
    auto Encode=[](double Speed) {return uint8(FMath::Clamp(128.+Speed*.127,1.,255.)+.5);};
    auto FilmAxis=[&](int k) -> FProcMeshTangent& {
        return Published?Published[k].Tangent:FilmAxes[k];
    };
    // U and V are the unrolled surface coordinates. Follow +U at
    // fixed V, including on the underside where X may run backwards.
    auto LightFrame=[&](int Before,int After,int Left,int Right,const V& Slope) {
        const auto RunUV=ST[After]-ST[Before],SideUV=ST[Right]-ST[Left];
        const V Run=Vert[After]-Vert[Before],Side=Vert[Right]-Vert[Left];
        const bool Reverse=RunUV.X*SideUV.Y<RunUV.Y*SideUV.X;
        V Axis=V::VectorPlaneProject(Run*SideUV.Y-Side*RunUV.Y,Slope);
        if(Reverse) Axis=-Axis;
        if(Axis.SizeSquared()<1.e-16)
            Axis=V::VectorPlaneProject(Run*RunUV.X+Side*SideUV.X,Slope);
        if(Axis.SizeSquared()<1.e-16)
            Axis=(FMath::Abs(Slope.Z)<.9?Up:V::RightVector)^Slope;
        return FProcMeshTangent(Axis.GetSafeNormal(1.e-16),Reverse);
    };
    auto Strip=[&](int Section) {
        const auto& A=Contour[Section].Key;
        const auto& B=Contour[Section].Value;
        // A cubic spline spans both ends of each cell. The profile,
        // slope and velocity agree on the shared curve. The previous
        // piecewise linear interpolation put a fold on every grid line.
        const auto* Before=Previous.Find(A.Edge);
        const auto* After=Following.Find(B.Edge);
        const FLip& C=Before?*Before:A;
        const FLip& D=After?*After:B;
        // Interpolate the whole pressure sample at each knot. A narrow
        // jet retains its own speed and supply even beside still water.
        // Leave the outline and texture transport on the smooth contour.
        auto Curve=[](double P0,double P1,double P2,double P3) {
            auto Slope=[](double Left,double Right) {
                return Left*Right>0.?2.*Left*Right/(Left+Right):0.;
            };
            const double In=Slope(P1-P0,P2-P1);
            const double Out=Slope(P2-P1,P3-P2);
            return [P1,P2,In,Out](double U,double K) {
                return P1*K*K*(1.+2.*U)+P2*U*U*(1.+2.*K)+U*K*(K*In-U*Out);
            };
        };
        const auto RiseCurve=Curve(C.Height,A.Height,B.Height,D.Height);
        const auto SpeedCurve=Curve(C.Incident,A.Incident,B.Incident,D.Incident);
        const auto SupplyCurve=Curve(C.Supply,A.Supply,B.Supply,D.Supply);
        for(int x=0;x<FrontPoints;x++) {
            const double Ux=double(x)/(FrontPoints-1),Kx=1.-Ux;
            const double C0=Kx*Kx*Kx/6.,C3=Ux*Ux*Ux/6.;
            const double C1=(4.+Ux*Ux*(3.*Ux-6.))/6.;
            const double C2=(4.+Kx*Kx*(3.*Kx-6.))/6.;
            const V Base=C.Foot*C0+A.Foot*C1+B.Foot*C2+D.Foot*C3-Origin;
            const V Forward=Dir(C.Current*C0+A.Current*C1+B.Current*C2+D.Current*C3);
            const double Water=RiseCurve(Ux,Kx);
            const V Flow=C.Flow*C0+A.Flow*C1+B.Flow*C2+D.Flow*C3;
            const V From=Flat(Base)-Flow*Age+Up*((Seconds-Age)*94.);
            const V To=From+(Flow+Up*94.)*Period;
            auto Carried=[&](double Frequency,V Offset) {
                return FMath::Lerp(double(FMath::PerlinNoise3D(From*Frequency+Offset)),
                    double(FMath::PerlinNoise3D(To*Frequency+Offset)),Blend);
            };
            const double Cross=Carried(.0092,V(7,14,31));
            const double Rib=Carried(.0237,V(1,37,8));
            // The whole jumping column rises together. Local shear
            // tears the tip but cannot erase the pressure face.
            const double Ht=Water*FMath::Clamp(.76+.124*Cross+.044*Rib,.39,.94);
            const double FringeHeight=FMath::SmoothStep(-.26,.42,Cross+.61*Rib);
            const double Breakup=FMath::SmoothStep(-.48,.57,Rib+Cross*.51);
            // The contour marks the toe, not the top. The jump starts
            // in the deeper approaching water and folds back into the
            // existing sheet at the toe. Keep both ends submerged.
            // The plunging lip rolls out of the incoming shoulder,
            // not out of the shallow toe. Sample the water feeding it
            // within one cell. A dry wall cannot add pressure head.
            const V Back=Base-Forward*FMath::Min(double(Width),.92*Ht);
            const int Rear=CellAt(Origin+Back);
            const double Shoulder=Rear>=0&&Bed[Rear]<1499.f&&H[Rear]>.04f?
                SurfaceZ(Back,Rear):Base.Z;
            const double Pile=FMath::Clamp(Shoulder-Base.Z,.0,.93*Ht);
            // Tangential drift carries foam along the crest but cannot
            // pay for an outward leap across the depth contour.
            const double Incident=SpeedCurve(Ux,Kx);
            const double Head=FMath::Min(Ht,Incident*Incident/(2.*Gravity));
            // The film coordinate includes arc length. Only the incident
            // component pays the rise. Leave flow along the contour alone.
            const V Outward=Dir(C.Outward*C0+A.Outward*C1+B.Outward*C2+D.Outward*C3);
            const V Paying=Incident>0.?Outward*FMath::Clamp((Flow|Outward)/Incident,0.,1.):V::ZeroVector;
            // Crossing computes the conjugate rise above the toe.
            // The reconstructed shoulder already supplies part of
            // that rise. Count it once when charging the strip below.
            const double Crest=Base.Z+Head;
            // The crest spends part of its incident speed on rise.
            // Only the remainder in excess of the toe's gravity-wave
            // speed can overturn the face. Keep the same strip and
            // close it back into the water when the lip comes down.
            const double Transit=FMath::Sqrt(2.*Head/Gravity);
            const double Run=FMath::Sqrt(FMath::Max(.0,Incident*Incident-2.*Gravity*Head));
            const double Overtake=FMath::Max(.0,Run-FMath::Sqrt(double(FrontToeDepth)*Gravity));
            const double Supply=SupplyCurve(Ux,Kx);
            // Pressure from the banked depth limits the horizontal
            // speed at release. It cannot add to the incident energy.
            // Over the fall this bound is sqrt(2g * Pile) * Transit.
            const double PressureRun=2.*FMath::Sqrt(Pile*Head);
            const double Reach=FMath::Min(FMath::Min3(.74*Ht,.83*Width*Supply,Overtake*Transit),PressureRun);
            // The plunging parcel falls Head*Flight^2. The receiving
            // column can arrest it only over the final vertical depth,
            // independent of how far the launch travels horizontally.
            const double Entry=FMath::Clamp(FrontToeDepth*Supply/FMath::Max(.01,Head),0.,1.);
            const double Brake=FMath::Min(.5,1.-FMath::Sqrt(1.-Entry));
            double Arc=-1.72*Ht;
            const double Strength=FMath::SmoothStep(3.,41.,Ht);
            const double Tear=FMath::SmoothStep(-.16,.65,Rib+.72*Cross);
            for(int y=0;y<FrontRows;y++) {
                const double U=FrontProfile[y];
                const double Lip=FMath::SmoothStep(.73,1.,U);
                const double Rise=6.75*U*U*(1.-U);
                // The descending parcel has fallen 1-Rise of its
                // pressure height. Gravity gives its flight time as
                // sqrt(1-Rise) = (p-1)*sqrt(1+2p), p=1.5*U.
                // Match that tangent on the rising shoulder.
                const double p=1.5*U;
                const double Apex=-Ht*(.17-.095*FringeHeight);
                double Ahead;
                if(p<1.) {
                    Ahead=FMath::Lerp(-1.72*Ht,Apex,Rise)+FMath::Sqrt(3.)*Reach*p*p*(p-1.);
                } else {
                    const double Flight=(p-1.)*FMath::Sqrt(1.+2.*p);
                    const double Arrest=FMath::Max(.0,Flight+Brake-1.);
                    Ahead=Apex+Reach*(Flight-Arrest*Arrest/FMath::Max(.001,Brake));
                }
                const int k=Section*FrontRows*FrontPoints+y*FrontPoints+x;
                V At=Base+Forward*Ahead;
                const int Cell=CellAt(Origin+At);
                const bool Wet=Cell>=0&&H[Cell]>=.04f&&Bed[Cell]<1499.f;
                const double Level=Wet?SurfaceZ(At,Cell):Base.Z;
                // Charge only the missing pressure head above this
                // actual triangle. A rising sheet can swallow the lip.
                const double Lift=Rise*FMath::Clamp(Crest-Level,.0,.68*Head+Pile);
                At.Z=Level+Lift-FMath::Min(4.,Ht*.12);
                Vert[k]=At;
                if(y>0) Arc+=(Vert[k]-Vert[k-FrontPoints]).Size();
                const double Fringe=FMath::SmoothStep(.51,.81,U+.105*Rib)*(.46+.54*FringeHeight);
                const double Foam=FMath::Clamp(.042+Fringe*(.81+.21*Breakup),0.,1.);
                const double Exposure=Wet?FMath::SmoothStep(.0,9.,At.Z-Level):0.;
                const double Alpha=Strength*Exposure*FMath::SmoothStep(.05,.46,U)*
                    (1.-FMath::SmoothStep(.8+.06*FringeHeight,1.,U))*FMath::Lerp(.73+.14*FringeHeight,Tear,Lip);
                // Unroll along the arc so bubbles travel over the
                // crest instead of reversing direction under the lip.
                const V UV=Base+Forward*Arc;
                ST[k]=FVector2D(UV.X,UV.Y)*.0026;
                // Regain speed over the falling face up to the supplied
                // current. Exclude the inset used to hide the seam.
                const double Paid=FMath::Clamp(Level+Lift-Base.Z,.0,Head);
                const double Speed=FMath::Sqrt(FMath::Max(.0,Incident*Incident-2.*Gravity*Paid));
                const V FilmFlow=Flow-Paying*(Incident-Speed);
                Tint[k]=FColor(Foam*255,Encode(FilmFlow.X),Encode(FilmFlow.Y),Alpha*216);
            }
        }
        // The plunging sheet slopes across the wave as well as over
        // the top. Resolve both tangents, sharing the contact normal
        // exactly where the duplicated strip vertices meet.
        const int Start=Section*FrontRows*FrontPoints;
        for(int y=0;y<FrontRows;++y) for(int x=0;x<FrontPoints;++x) {
            const int k=Start+y*FrontPoints+x;
            const V Along=Vert[k+(y+1<FrontRows?FrontPoints:0)]-Vert[k-(y?FrontPoints:0)];
            const V Across=Vert[k+(x+1<FrontPoints?1:0)]-Vert[k-(x?1:0)];
            Directions[k]=(Along^Across).GetSafeNormal(1.e-6,Up);
            FilmAxis(k)=LightFrame(k-(y?FrontPoints:0),k+(y+1<FrontRows?FrontPoints:0),
                k-(x?1:0),k+(x+1<FrontPoints?1:0),Directions[k]);
        }
    };
    constexpr float Level=FrontToeDepth;
    // Adjacent cells share a contour crossing. Only the wet side
    // determines the direction of the pressure trace.
    TMap<int,FLip> Crossed;
    auto Crossing=[&](int a,int b) {
        if(H[a]<Level) Swap(a,b);
        const int Edge=a*Cells+b;
        if(const auto* Known=Crossed.Find(Edge)) return *Known;
        const double T=(H[a]-Level)/(H[a]-H[b]);
        const V X=AtCell(a),Y=AtCell(b);
        // Use the two-dimensional surface gradient at the contour. A
        // per-edge normal alternates 90 degrees on a diagonal and makes
        // a row of isolated humps along an otherwise continuous front.
        auto Slope=[&](int i) {
            const int X0=i%N>0?i-1:i,X1=i%N<N-1?i+1:i;
            const int Y0=i>=N?i-N:i,Y1=i<Cells-N?i+N:i;
            // The outer streets stretch each axis independently. Keep the
            // gradient in world space before interpolating to the toe.
            const V Reach=AtCell(X1+Y1-i)-AtCell(X0+Y0-i);
            return V((H[X0]-H[X1])*(2.*Width/Reach.X),(H[Y0]-H[Y1])*(2.*Width/Reach.Y),0.);
        };
        const V Normal=Dir(FMath::Lerp(Slope(a),Slope(b),T));
        const V Flow=FMath::Lerp(V(Qx[a],Qy[a],0),V(Qx[b],Qy[b],0),T)/Level;
        // Only incident flow raises a jump. Flow along the face
        // still transports the spray and the film around corners.
        const double Speed=FMath::Max(.0,Flow|Normal);
        // A falling column behind a plate cannot support a roller on
        // dry pavement. Integrate outward discharge from the toe over
        // the next cell. The two linear intervals meet continuously
        // as the depth contour crosses a cell centre.
        const int Next=b+(b-a);
        const bool Beyond=Next>=0&&Next<Cells&&FMath::Abs(Next%N-b%N)<=1&&Bed[Next]<1499.f&&
            (Aperture.IsEmpty()||Aperture[Next]>0.f);
        const double FarWeight=.5*T*T;
        const double NearWeight=.5*(1.+T)-FarWeight;
        const double EdgeWeight=.5*(1.-T);
        const double Layer=Level*EdgeWeight+H[b]*NearWeight+(Beyond?H[Next]*FarWeight:0.);
        const V Discharge=Flow*(Level*EdgeWeight)+V(Qx[b],Qy[b],0)*NearWeight+
            (Beyond?V(Qx[Next],Qy[Next],0)*FarWeight:V::ZeroVector);
        // Only co-moving water in the receiving layer can turn up
        // into the jump. Limit its conjugate depth by the supply,
        // and the rise above the toe by the incoming kinetic head.
        const double Moving=FMath::Clamp((Discharge|Normal)/FMath::Max(.01,Speed),.0,FMath::Min(double(Level),Layer));
        const double Jump=.5*(FMath::Sqrt(Moving*(Moving+8.*Speed*Speed/Gravity))-Moving);
        double Rise=FMath::Min3(252.,FMath::Max(.0,Jump-Level),Speed*Speed/(2.*double(Gravity)));
        const V OriginAt=FMath::Lerp(X,Y,T)+Up*(Level+Bed[a]);
        const V Current=FMath::Lerp(Dir(Flow),Normal,.56);
        if(Bed[b]>OriginAt.Z+43||Bed[a]>260||(!Aperture.IsEmpty()&&(Aperture[a]<=0.f||Aperture[b]<=0.f))) Rise=0.;
        if(Rise>=19.) {
            // A depth-averaged aperture can feed the toe through a low
            // gap while a moving plate still cuts off the upper roller.
            // Trace its pressure path back to the shoulder. Only the
            // connected length on this side can support an overhang.
            const V Heading=Dir(Current);
            const V Middle=OriginAt+Up*(.5*Rise);
            const double Lead=FMath::Min(.74*Rise,.83*Width*Moving/Level);
            const auto Stop=S.Trace(Middle+Heading*Lead,Middle-Heading*(1.72*Rise));
            if(Stop.bBlockingHit) Rise=FMath::Min(Rise,FMath::Max(.0,Stop.Distance-Lead)/1.72);
        }
        return Crossed.Add(Edge,FLip{OriginAt,Current,Flow,Normal,Rise,Moving/Level,Speed,Edge});
    };
    for(int y=0;y<N-1;y++) for(int x=0;x<N-1;x++) {
        const int i=y*N+x;
        const int Loop[]={i,i+1,i+1+N,i+N,i};
        if(H[i]<Level&&H[i+1]<Level&&H[i+N]<Level&&H[i+N+1]<Level) continue;
        FLip Edges[4];
        int Hits=0;
        for(int k=0;k<4;k++) {
            int a=Loop[k],b=Loop[k+1];
            if((H[a]>=Level)!=(H[b]>=Level)) Edges[Hits++]=Crossing(a,b);
        }
        const bool Outward=H[i]>=Level;
        if(Hits>=2) Join(Edges[0],Edges[1],Outward);
        if(Hits==4) Join(Edges[2],Edges[3],Outward);
    }
    // Allocate just the contour blocks needed so far, keeping the
    // existing slots through receding water. A quiet edge submits none.
    Contour.RemoveAll([](const auto& Pair) {return FMath::Max(Pair.Key.Height,Pair.Value.Height)<19.;});
    const int Used=FMath::Min(MaxSections,Contour.Num());
    const int Slots=FMath::Min(MaxSections,FMath::Max(Capacity,((Used+31)/32)*32));
    if(Used) {
        const int Count=Slots*FrontRows*FrontPoints;
        Vert.SetNumZeroed(Count);Directions.Init(Up,Count);
        if(Slots!=Capacity) FilmAxes.SetNum(Count);
        else {
            // Use the existing vertex buffer, just like pressure sheets.
            // Workers own disjoint strips until the seam pass.
            Published=Existing->ProcVertexBuffer.GetData();
            for(int i=Used*FrontRows*FrontPoints;i<Count;++i) FilmAxis(i)=FProcMeshTangent();
        }
        ST.SetNumZeroed(Count);Tint.Init(FColor(0,128,128,0),Count);
        // Strips read the same pressure and film arrays. Each writes
        // only its own vertices. Join the normals in contour order.
        ParallelFor(TEXT("WaterFront"),Used,3,Strip);
        TMap<int,int> Boundary;
        auto Stitch=[&](int Edge,int Column) {
            if(const int* Other=Boundary.Find(Edge)) {
                for(int y=0;y<FrontRows;++y) {
                    V& Here=Directions[Column+y*FrontPoints];
                    V& There=Directions[*Other+y*FrontPoints];
                    Here=There=(Here+There).GetSafeNormal(1.e-6,Here);
                    const int k=Column+y*FrontPoints,j=*Other+y*FrontPoints;
                    const bool Begin=Column%FrontPoints==0;
                    const bool OtherBegin=*Other%FrontPoints==0;
                    const int Left=Begin?(OtherBegin?k:j-1):k-1,Right=Begin?k+1:(OtherBegin?j+1:k);
                    FilmAxis(k)=FilmAxis(j)=LightFrame(k-(y?FrontPoints:0),k+(y+1<FrontRows?FrontPoints:0),
                        Left,Right,Here);
                }
            } else Boundary.Add(Edge,Column);
        };
        for(int Section=0;Section<Used;Section++) {
            const int Start=Section*FrontRows*FrontPoints;
            Stitch(Contour[Section].Key.Edge,Start);
            Stitch(Contour[Section].Value.Edge,Start+FrontPoints-1);
        }
    }
    if(!Used) {
        if(FrontActive) Sheet->SetMeshSectionVisible(3,false);
        FrontActive=false;
        return;
    }
    if(Slots!=Capacity) {
        Faces.Reserve(6*Slots*(FrontRows-1)*(FrontPoints-1));
        for(int b=0;b<Slots;b++) for(int y=1;y<FrontRows;y++) for(int x=1;x<FrontPoints;x++) {
            const int k=b*FrontRows*FrontPoints+y*FrontPoints+x;
            Faces.Append({k-FrontPoints-1,k-FrontPoints,k-1,k-FrontPoints,k,k-1});
        }
        Sheet->CreateMeshSection(3,Vert,Faces,Directions,ST,Tint,FilmAxes,false);
    } else Sheet->UpdateMeshSection(3,Vert,Directions,ST,Tint,FilmAxes);
    if(Init) {
        // The bulk already absorbs light along the column. This thin
        // skin adds the reflection and newly entrained air only.
        auto* Water=CastChecked<Mat>(Sheet->GetMaterial(0));
        auto* Front=Mat::Create(Water->Parent,Sheet);
        Front->CopyParameterOverrides(Water);
        Front->SetScalarParameterValue(TEXT("CarryFoam"),0.f);
        Front->SetScalarParameterValue(TEXT("WaterColumn"),0.f);
        Front->SetScalarParameterValue(TEXT("Opacity"),.41f);
        Front->SetScalarParameterValue(TEXT("Atomised"),.42f);
        Front->SetVectorParameterValue(TEXT("Scatter"),FLinearColor(.028f,.039f,.041f));
        Front->SetScalarParameterValue(TEXT("Bubble"),1.62f);
        Sheet->SetMaterial(3,Front);
    }
    if(!FrontActive) Sheet->SetMeshSectionVisible(3,true);
    FrontActive=true;
    if(Used>MaxFront) {
        MaxFront=Used;
        if(S.SurgeRun) UE_LOG(LogTemp,Display,TEXT("Breaking front %d active sections at %.2f seconds"),Used,Seconds);
    }
}
